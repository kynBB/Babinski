using System;
using Babinski.Physics.Character;
using Babinski.Physics.Data;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// 方針1（頭頂部動的集束ベース髪）の Unity コントローラ。
    /// ScalpMeshExtractor（または未配置時は解析的頭楕円球フォールバック）から得た頭皮サンプル点と
    /// 現在の結び目位置（TieFrame）から、頭部 SDF 表面沿いに集束するベース髪ガイドカーブ群を生成・キャッシュする。
    ///
    /// - 結び目位置スライダー（ハイポニー〜ローポニー）や頭部形状変更時のみ頭部ローカル曲線を再計算（毛量変更では再計算しない）。
    /// - 通常フレームは頭ボーン変換のみで GuideNodeGpu バッファへ Zero-GC 転送し、
    ///   ポニーテール本体と完全同一の StrandExpand.compute / RibbonPointGpu / BabinskiHair.shader で描画する。
    /// </summary>
    public sealed class ScalpBaseHairController : MonoBehaviour
    {
        // StandardMotionDriver のダミー頭部定義と一致（HS2 素体未接続時のフォールバック用）
        private static readonly float3 DummyLocalHeadCenter = new float3(0.0f, 0.25f, 0.01f);
        private static readonly float3 DummyLocalHeadRadii = new float3(0.085f, 0.105f, 0.095f);

        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;
        [SerializeField] private ScalpMeshExtractor _scalpExtractor;

        [Header("Base Hair Settings (SI Units)")]
        [SerializeField] private bool _enableBaseHair = true;
        [SerializeField] private bool _enableFrontBangs = true;
        [Range(16, 128)]
        [SerializeField] private int _fallbackScalpSampleCount = 96;
        [Range(500, 4000)]
        [SerializeField] private int _baseHairStrandCount = 3800;
        [Range(0, 2400)]
        [SerializeField] private int _frontBangsStrandCount = 1800;
        [Range(0.001f, 0.015f)]
        [SerializeField] private float _surfaceLoftMeters = 0.0048f;
        [Range(0.0f, 0.012f)]
        [SerializeField] private float _crownLoftBoostMeters = 0.0030f;
        [Range(0.004f, 0.025f)]
        [SerializeField] private float _scalpPatchRadiusMeters = 0.0185f;

        private ScalpSamplePoint[] _activeScalpSamples = Array.Empty<ScalpSamplePoint>();
        private BaseHairGuideNode[] _cachedLocalGuideNodes = Array.Empty<BaseHairGuideNode>();
        private int _cachedCurveCount;
        private int _cachedScalpCurveCount;
        private int _cachedBangsCurveCount;
        private int _cachedNodesPerCurve;
        private float _lastBuiltTieElevationDeg = float.NaN;
        private float3 _lastBuiltHeadCenter;
        private float3 _lastBuiltHeadRadii;
        private bool _lastBuiltEnableBangs;
        private bool _curvesDirty = true;
        private int _curveRebuildCount;
        private bool _loggedStagingOverflow;

        public bool EnableBaseHair
        {
            get => _enableBaseHair;
            set => _enableBaseHair = value;
        }

        public bool EnableFrontBangs
        {
            get => _enableFrontBangs;
            set
            {
                if (_enableFrontBangs != value)
                {
                    _enableFrontBangs = value;
                    _curvesDirty = true;
                }
            }
        }

        public int ScalpCapStrandCount => _enableBaseHair ? math.clamp(_baseHairStrandCount, 500, 4000) : 0;
        public int FrontBangsStrandCount => (_enableBaseHair && _enableFrontBangs) ? math.clamp(_frontBangsStrandCount, 0, 2400) : 0;
        public int ConfiguredScalpCapStrandCount => math.clamp(_baseHairStrandCount, 500, 4000);
        public int ConfiguredFrontBangsStrandCount => _enableFrontBangs ? math.clamp(_frontBangsStrandCount, 0, 2400) : 0;
        public int ConfiguredBaseHairStrandCount => ConfiguredScalpCapStrandCount + ConfiguredFrontBangsStrandCount;
        public int BaseHairStrandCount => _enableBaseHair ? ConfiguredBaseHairStrandCount : 0;
        public int ScalpCapCurveCount => _enableBaseHair ? _cachedScalpCurveCount : 0;
        public int FrontBangsCurveCount => (_enableBaseHair && _enableFrontBangs) ? _cachedBangsCurveCount : 0;
        public int GuideCurveCount => _enableBaseHair ? _cachedCurveCount : 0;
        public int CurveRebuildCount => _curveRebuildCount;
        public bool HasValidCurves => _enableBaseHair && _cachedCurveCount > 0 && _cachedLocalGuideNodes != null && _cachedLocalGuideNodes.Length >= _cachedCurveCount * _cachedNodesPerCurve;

        public void Configure(
            PonytailSimulationRunner runner,
            Hs2CharacterRigBinding rigBinding = null,
            ScalpMeshExtractor scalpExtractor = null)
        {
            _runner = runner;
            if (rigBinding != null) _rigBinding = rigBinding;
            if (scalpExtractor != null) _scalpExtractor = scalpExtractor;
            MarkDirty();
        }

        public void MarkDirty()
        {
            _curvesDirty = true;
        }

        /// <summary>
        /// 結び目高さ・頭部形状・節点数・明示的 dirty フラグに変化があった場合のみ頭部ローカルの集束カーブを再生成する。
        /// 設計書（docs/phase2_rendering_spec.md 第4章）に従い、毛量変更では再計算しない。
        /// </summary>
        public int EnsureGuideCurvesUpToDate(int nodesPerCurve)
        {
            if (!_enableBaseHair)
            {
                return 0;
            }

            ResolveReferences();
            int safeNodes = math.clamp(nodesPerCurve, 4, 64);

            float tieElev = _runner != null ? _runner.TieElevationDegrees : 22.0f;
            GetHeadEllipsoidLocal(out float3 headCenter, out float3 headRadii);

            bool bangsChanged = _lastBuiltEnableBangs != _enableFrontBangs;
            bool layoutChanged = _cachedNodesPerCurve != safeNodes ||
                                 _activeScalpSamples == null || _activeScalpSamples.Length == 0 ||
                                 bangsChanged;
            bool tieChanged = !math.isfinite(_lastBuiltTieElevationDeg) ||
                              math.abs(tieElev - _lastBuiltTieElevationDeg) > 0.05f;
            bool headChanged = math.distancesq(headCenter, _lastBuiltHeadCenter) > 1e-8f ||
                               math.distancesq(headRadii, _lastBuiltHeadRadii) > 1e-8f;

            if (!_curvesDirty && !layoutChanged && !tieChanged && !headChanged && HasValidCurves)
            {
                return _cachedCurveCount;
            }

            if (layoutChanged || headChanged || _curvesDirty)
            {
                RefreshScalpSamples(headCenter, headRadii);
            }

            if (_activeScalpSamples == null || _activeScalpSamples.Length == 0)
            {
                _cachedCurveCount = 0;
                _cachedScalpCurveCount = 0;
                _cachedBangsCurveCount = 0;
                return 0;
            }

            int bangsReserveCurves = _enableFrontBangs ? ProceduralBangsGenerator.DefaultBangsCurveCount : 0;
            int requiredNodes = (_activeScalpSamples.Length + bangsReserveCurves) * safeNodes;
            if (_cachedLocalGuideNodes == null || _cachedLocalGuideNodes.Length < requiredNodes)
            {
                _cachedLocalGuideNodes = new BaseHairGuideNode[requiredNodes];
            }

            // ヘアゴム内径の毛量連動は ProceduralHairTieRenderer / StrandExpand 側で行い、
            // ベース髪ガイドカーブ終端は最小毛量時にもヘアゴム内径内へ収まる固定基準半径を使用する。
            TieFrame headLocalTie = ComputeHeadLocalTieFrame(headCenter, headRadii, tieElev);
            BaseHairGenerationConfig cfg = BaseHairGenerationConfig.Default;
            cfg.HeadCenterLocal = headCenter;
            cfg.HeadRadiiLocal = headRadii;
            cfg.SurfaceLoftMeters = _surfaceLoftMeters;
            cfg.CrownLoftBoostMeters = _crownLoftBoostMeters;
            cfg.ScalpPatchRadiusMeters = _scalpPatchRadiusMeters;
            cfg.NodesPerCurve = safeNodes;

            _cachedScalpCurveCount = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(
                _activeScalpSamples,
                headLocalTie,
                cfg,
                _cachedLocalGuideNodes);

            _cachedBangsCurveCount = _enableFrontBangs
                ? ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(
                    headCenter,
                    headRadii,
                    safeNodes,
                    _cachedLocalGuideNodes,
                    _cachedScalpCurveCount * safeNodes)
                : 0;

            _cachedCurveCount = _cachedScalpCurveCount + _cachedBangsCurveCount;
            _cachedNodesPerCurve = safeNodes;
            _lastBuiltTieElevationDeg = tieElev;
            _lastBuiltHeadCenter = headCenter;
            _lastBuiltHeadRadii = headRadii;
            _lastBuiltEnableBangs = _enableFrontBangs;
            _curvesDirty = false;
            _curveRebuildCount++;

            return _cachedCurveCount;
        }

        /// <summary>
        /// 通常フレーム処理（Zero-GC）: キャッシュ済み頭部ローカル集束カーブを現在の頭部ワールド姿勢へ変換し、
        /// 共通の GuideNodeGpu ステージング配列（ポニーテール本体ガイドの直後）へ書き込む。
        /// </summary>
        public void WriteWorldGuideNodesZeroGc(
            NativeArray<GuideNodeGpu> targetStaging,
            int guideNodeStartOffset,
            ref float3 boundsMin,
            ref float3 boundsMax)
        {
            if (!_enableBaseHair || !HasValidCurves || !targetStaging.IsCreated)
            {
                return;
            }

            GetHeadWorldTransform(out float3 headWorldPos, out quaternion headWorldRot);
            int totalNodes = _cachedCurveCount * _cachedNodesPerCurve;
            if (guideNodeStartOffset < 0 || guideNodeStartOffset + totalNodes > targetStaging.Length)
            {
                if (!_loggedStagingOverflow)
                {
                    _loggedStagingOverflow = true;
                    Debug.LogError(
                        $"[Babinski ScalpBaseHair] GuideNodeGpu staging buffer capacity exceeded: offset={guideNodeStartOffset}, required={totalNodes}, length={targetStaging.Length}.",
                        this);
                }

                Debug.Assert(
                    false,
                    "[Babinski ScalpBaseHair] GuideNodeGpu staging buffer is too small for scalp base hair guide nodes.");
                return;
            }

            _loggedStagingOverflow = false;

            for (int i = 0; i < totalNodes; i++)
            {
                BaseHairGuideNode local = _cachedLocalGuideNodes[i];
                float3 worldPos = headWorldPos + math.mul(headWorldRot, local.LocalPosition);
                quaternion worldRot = math.normalizesafe(math.mul(headWorldRot, local.LocalRotation));

                targetStaging[guideNodeStartOffset + i] = new GuideNodeGpu
                {
                    Position = worldPos,
                    Radius = local.Radius,
                    Rotation = worldRot.value
                };

                boundsMin = math.min(boundsMin, worldPos);
                boundsMax = math.max(boundsMax, worldPos);
            }
        }

        /// <summary>
        /// 現在の頭部楕円球中心のワールド座標を返す（Zero-GC、3D マクロ法線シェーディング用）。
        /// </summary>
        public bool TryGetHeadCenterWorld(out float3 headCenterWorld)
        {
            ResolveReferences();
            GetHeadEllipsoidLocal(out float3 headCenterLocal, out _);
            GetHeadWorldTransform(out float3 headWorldPos, out quaternion headWorldRot);
            headCenterWorld = headWorldPos + math.mul(headWorldRot, headCenterLocal);
            return math.all(math.isfinite(headCenterWorld));
        }

        /// <summary>
        /// 隣接ベース髪ガイド同士を補間するシード生成用に、頭皮サンプル起点のローカル座標配列を返す。
        /// </summary>
        public ScalpSamplePoint[] GetActiveScalpSamples()
        {
            return _activeScalpSamples;
        }

        private void Awake()
        {
            ResolveReferences();
        }

        private void OnValidate()
        {
            _fallbackScalpSampleCount = math.clamp(_fallbackScalpSampleCount, 16, 128);
            _baseHairStrandCount = math.clamp(_baseHairStrandCount, 500, 4000);
            _frontBangsStrandCount = math.clamp(_frontBangsStrandCount, 0, 2400);
            _curvesDirty = true;
        }

        private void ResolveReferences()
        {
            if (_runner == null) _runner = GetComponent<PonytailSimulationRunner>();
            if (_rigBinding == null) _rigBinding = _runner != null ? _runner.CharacterRigBinding : GetComponent<Hs2CharacterRigBinding>();
            if (_scalpExtractor == null) _scalpExtractor = GetComponent<ScalpMeshExtractor>();
        }

        private void RefreshScalpSamples(float3 headCenter, float3 headRadii)
        {
            if (_scalpExtractor != null)
            {
                ScalpSamplePoint[] extracted = _scalpExtractor.GetScalpSamples();
                if (extracted != null && extracted.Length > 0)
                {
                    _activeScalpSamples = extracted;
                    return;
                }
            }

            _activeScalpSamples = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                headCenter,
                headRadii,
                math.clamp(_fallbackScalpSampleCount, 16, 128));
        }

        private void GetHeadEllipsoidLocal(out float3 center, out float3 radii)
        {
            if (_rigBinding != null && _rigBinding.IsBound)
            {
                center = _rigBinding.FitProfile.HeadLocalCenter;
                radii = _rigBinding.FitProfile.HeadRadii;
                return;
            }

            // ダミー頭部 SDF 空間（頭中心原点へローカル化）
            center = float3.zero;
            radii = DummyLocalHeadRadii;
        }

        private TieFrame ComputeHeadLocalTieFrame(float3 headCenter, float3 headRadii, float tieElevDeg)
        {
            if (_rigBinding != null && _rigBinding.IsBound)
            {
                return BodySdfBoneRigBuilder.ComputeHeadLocalTieFrame(_rigBinding.FitProfile, tieElevDeg);
            }

            // StandardMotionDriver のダミー頭部 TieFrame 規約と完全一致させる
            float elevRad = math.radians(math.clamp(tieElevDeg, -25.0f, 50.0f));
            float3 localDir = math.normalize(new float3(0.0f, math.sin(elevRad), -math.cos(elevRad)));
            float surfaceDist = 1.0f / math.length(localDir / headRadii);
            float3 localPos = headCenter + localDir * (surfaceDist + 0.008f);
            quaternion localRot = quaternion.LookRotationSafe(localDir, new float3(0.0f, 1.0f, 0.0f));
            return new TieFrame(localPos, localRot);
        }

        private void GetHeadWorldTransform(out float3 worldPos, out quaternion worldRot)
        {
            if (_rigBinding != null && _rigBinding.IsBound && _rigBinding.HeadBone != null)
            {
                Vector3 p = _rigBinding.HeadBone.position;
                Quaternion q = _rigBinding.HeadBone.rotation;
                worldPos = new float3(p.x, p.y, p.z);
                worldRot = math.normalizesafe(new quaternion(q.x, q.y, q.z, q.w));
                return;
            }

            if (_runner != null)
            {
                // ダミー頭部の中心ワールド位置・回転を LastBodySdfRigPair のプリミティブ0（頭部楕円球）または TieFrame から復元
                BodySdfRigPair rig = _runner.LastBodySdfRigPair;
                if (rig.PrimitiveCount > 0)
                {
                    SdfPrimitivePose headPose = rig.GetPrimitive(0).Curr;
                    // ダミーモードではうなずき回転を TieFrame の向きから抽出して頭部へ反映
                    float tieElevRad = math.radians(math.clamp(_runner.TieElevationDegrees, -25.0f, 50.0f));
                    float3 restTieDir = math.normalize(new float3(0.0f, math.sin(tieElevRad), -math.cos(tieElevRad)));
                    quaternion restTieRot = quaternion.LookRotationSafe(restTieDir, new float3(0.0f, 1.0f, 0.0f));
                    quaternion currTieRot = _runner.CurrentMotionSample.TieFrame.Rotation;
                    worldPos = headPose.Position;
                    worldRot = math.normalizesafe(math.mul(currTieRot, math.conjugate(restTieRot)));
                    return;
                }

                MotionFrameSample sample = _runner.CurrentMotionSample;
                worldPos = sample.BodyRootPosition + math.mul(sample.BodyRootRotation, DummyLocalHeadCenter);
                worldRot = sample.BodyRootRotation;
                return;
            }

            worldPos = float3.zero;
            worldRot = quaternion.identity;
        }
    }
}
