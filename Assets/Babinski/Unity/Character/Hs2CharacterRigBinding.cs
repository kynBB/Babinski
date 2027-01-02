using System;
using System.Collections.Generic;
using Babinski.Physics.Character;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// HS2 素体（1体固定・シンプル衣装・元髪抜き）を Humanoid Animator 経由で接続し、
    /// SI 単位系ガード検証および 8〜10 プリミティブの Smooth-Min ボディ SDF バインディングを行うコンポーネント。
    ///
    /// 素体バイナリアセットは必ず Assets/LocalAssets/（.gitignore 除外）に配置すること。
    /// 本コンポーネントはランタイムの毎フレーム更新でマネージド確保（GC Alloc）を発生させない。
    /// </summary>
    [DefaultExecutionOrder(150)]
    public sealed class Hs2CharacterRigBinding : MonoBehaviour
    {
        private static readonly string[] LegacyHairExcludedTokens =
        {
            "babinski",
            "eyelash",
            "eyebrow",
            "mayuge",
            "matsuge",
            "beard",
            "mustache",
            "body_hair",
            "arm_hair",
            "leg_hair",
            "pubic_hair",
            "underhair"
        };

        private static readonly string[] LegacyHairBoundaryTokens =
        {
            "o_hair",
            "ct_hair",
            "p_cf_hair",
            "cf_o_hair",
            "cm_o_hair",
            "hair_f",
            "hair_b",
            "hair_s",
            "hair_o"
        };

        [Header("Humanoid Target (Imported under Assets/LocalAssets/)")]
        [SerializeField] private Animator _animator;
        [SerializeField] private bool _autoFitSdfOnBind = true;
        [SerializeField] private bool _autoFitHeadFromMesh = false;
        [SerializeField] private bool _autoDisableLegacyHairRenderers = true;

        [Header("SI Unit Scale Guard (m / kg / s)")]
        [SerializeField] private bool _rejectSimulationOnScaleError = true;
        [Tooltip("Optional tip Transform for direct tie-to-tip measurement during BindAndValidate. When unset, ponytail length remains unmeasured until PonytailSimulationRunner supplies an actual measured length.")]
        [SerializeField] private Transform _ponytailTipReference;
        [Tooltip("Configuration reference only (NOT treated as a real-asset measurement during BindAndValidate).")]
        [Range(SiUnitScaleGuard.MinImportPonytailLengthMeters, SiUnitScaleGuard.MaxImportPonytailLengthMeters)]
        [SerializeField] private float _expectedPonytailLengthMeters = 0.40f;
        [Range(0.16f, 0.28f)]
        [SerializeField] private float _fallbackHeadHeightMeters = 0.21f;

        [Header("Tie Placement (High / Low Ponytail)")]
        [Range(-25.0f, 50.0f)]
        [SerializeField] private float _tieElevationDegrees = 22.0f;

        [Header("Smooth-Min Body SDF Fitting (8-10 Primitives, SI Meters)")]
        [Range(0.0f, 0.08f)]
        [SerializeField] private float _smoothMinK = 0.030f;
        [SerializeField] private Vector3 _headLocalCenter = new Vector3(0.0f, 0.095f, 0.012f);
        [SerializeField] private Vector3 _headRadii = new Vector3(0.082f, 0.102f, 0.094f);
        [SerializeField] private float _tieSurfaceMarginMeters = 0.008f;
        [SerializeField] private float _neckRadius = 0.046f;
        [SerializeField] private float _neckMinHalfLength = 0.036f;
        [SerializeField] private float _clavicleInnerRadius = 0.052f;
        [SerializeField] private float _clavicleOuterRadius = 0.045f;
        [SerializeField] private float _clavicleVerticalOffset = 0.012f;
        [SerializeField] private float _clavicleBackOffset = -0.008f;
        [SerializeField] private Vector3 _upperTorsoLocalOffset = new Vector3(0.0f, 0.035f, 0.005f);
        [SerializeField] private Vector3 _upperTorsoRadii = new Vector3(0.128f, 0.125f, 0.095f);
        [SerializeField] private float _lowerTorsoRadius = 0.105f;
        [SerializeField] private float _lowerTorsoHalfLength = 0.095f;
        [SerializeField] private float _upperArmRadius = 0.041f;
        [SerializeField] private float _defaultUpperArmLength = 0.25f;
        [SerializeField] private bool _includeUpperBackScapula = true;
        [SerializeField] private Vector3 _upperBackLocalOffset = new Vector3(0.0f, 0.080f, -0.042f);
        [SerializeField] private Vector3 _upperBackRadii = new Vector3(0.132f, 0.088f, 0.068f);
        [SerializeField] private bool _includePelvisHip = true;
        [SerializeField] private Vector3 _pelvisLocalOffset = new Vector3(0.0f, -0.025f, -0.008f);
        [SerializeField] private Vector3 _pelvisRadii = new Vector3(0.145f, 0.095f, 0.112f);

        // キャッシュ済み Humanoid ボーン参照（毎フレーム GetBoneTransform 呼び出しを回避）
        private Transform _hips;
        private Transform _spine;
        private Transform _chest;
        private Transform _upperChest;
        private Transform _neck;
        private Transform _head;
        private Transform _leftShoulder;
        private Transform _rightShoulder;
        private Transform _leftUpperArm;
        private Transform _rightUpperArm;
        private Transform _leftLowerArm;
        private Transform _rightLowerArm;

        private bool _hasResolvedBones;
        private bool _isBound;
        private int _detectedLegacyHairRendererCount;
        private SiUnitValidationReport _lastScaleReport;
        private BodySdfFitProfile _cachedFitProfile = BodySdfFitProfile.DefaultHs2;
        private Renderer[] _bodyRenderers = Array.Empty<Renderer>();
        private bool _hasMatchedCharacterHairAppearance;
        private StudioHairAppearancePreset _matchedCharacterHairAppearance;
        private string _matchedHairSourceMaterialName = string.Empty;
        private readonly Dictionary<Material, Material> _scalpRuntimeMaterialClones = new Dictionary<Material, Material>();
        private readonly Dictionary<Material, CharacterHairColorMatcher.OriginalScalpMaterialState> _scalpOriginalMaterialStates =
            new Dictionary<Material, CharacterHairColorMatcher.OriginalScalpMaterialState>();

        public Animator TargetAnimator => _animator;
        /// <summary>Humanoid Animator と必須上半身ボーンの解決が完了しているか（SI 検証成否とは分離）。</summary>
        public bool HasResolvedBones => _hasResolvedBones;
        /// <summary>ボーン解決かつ SI 検証（実測毛先長含む）が合格している場合のみ true。</summary>
        public bool IsBound => _isBound;
        /// <summary>素体寸法（身長・頭〜肩・肩幅・頭部高さ）の SI 検証が合格しているか。</summary>
        public bool IsBodyScaleValid => _hasResolvedBones && _lastScaleReport.IsBodyScaleValid;
        /// <summary>実測毛先長が SI レンジ内で検証済みか。</summary>
        public bool IsPonytailLengthVerified => _lastScaleReport.PonytailLengthMeasured && _lastScaleReport.PonytailLengthOk;
        public bool IsScaleValid => _lastScaleReport.IsValid;
        public bool RejectSimulationOnScaleError => _rejectSimulationOnScaleError;
        public bool IsReadyForSimulation => _hasResolvedBones && (_lastScaleReport.IsValid || !_rejectSimulationOnScaleError);
        public SiUnitValidationReport LastScaleReport => _lastScaleReport;
        public int DetectedLegacyHairRendererCount => _detectedLegacyHairRendererCount;
        public Renderer[] BodyRenderers => _bodyRenderers;
        public bool HasMatchedCharacterHairAppearance => _hasMatchedCharacterHairAppearance;
        public StudioHairAppearancePreset MatchedCharacterHairAppearance => _matchedCharacterHairAppearance;
        public string MatchedHairSourceMaterialName => _matchedHairSourceMaterialName;

        public void SetMatchedCharacterHairAppearance(in StudioHairAppearancePreset appearance, string sourceMaterialName)
        {
            _matchedCharacterHairAppearance = appearance.Sanitized();
            _matchedHairSourceMaterialName = sourceMaterialName ?? string.Empty;
            _hasMatchedCharacterHairAppearance = true;
        }

        public bool TryRefreshMatchedCharacterHairAppearance(
            out StudioHairAppearancePreset appearance,
            out string sourceMaterialName)
        {
            GameObject targetRoot = _animator != null ? _animator.gameObject : gameObject;
            if (CharacterHairColorMatcher.TryBuildMatchedAppearance(targetRoot, out appearance, out sourceMaterialName))
            {
                SetMatchedCharacterHairAppearance(appearance, sourceMaterialName);
                return true;
            }

            _hasMatchedCharacterHairAppearance = false;
            _matchedHairSourceMaterialName = string.Empty;
            return false;
        }

        /// <summary>
        /// 可視ボディ上の頭皮サブメッシュ（HairBack 等）を Babinski パレット色へ同期させる。
        /// 元アセットを汚さないようランタイム複製マテリアルを遅延生成する。
        /// </summary>
        public int SyncScalpSubmeshHairColor(Color babinskiBaseColorSrgb)
        {
            return CharacterHairColorMatcher.ApplyHairColorToCharacterScalpSubmeshes(
                _bodyRenderers,
                babinskiBaseColorSrgb,
                restoreOriginal: false,
                _scalpRuntimeMaterialClones,
                _scalpOriginalMaterialStates);
        }

        /// <summary>
        /// SyncScalpSubmeshHairColor で差し替えた頭皮サブメッシュを元のキャラクターマテリアルへ復元する。
        /// </summary>
        public int RestoreOriginalScalpSubmeshHairColor()
        {
            return CharacterHairColorMatcher.ApplyHairColorToCharacterScalpSubmeshes(
                _bodyRenderers,
                Color.white,
                restoreOriginal: true,
                _scalpRuntimeMaterialClones,
                _scalpOriginalMaterialStates);
        }
        public bool AutoFitHeadFromMesh
        {
            get => _autoFitHeadFromMesh;
            set => _autoFitHeadFromMesh = value;
        }

        public void OverrideHeadEllipsoid(Vector3 headLocalCenter, Vector3 headRadii)
        {
            _headLocalCenter = headLocalCenter;
            _headRadii = headRadii;
            SyncFitProfileFromInspector();
        }

        public Transform HipsBone => _hasResolvedBones ? _hips : null;
        public Transform SpineBone => _hasResolvedBones ? _spine : null;
        public Transform ChestBone => _hasResolvedBones ? _chest : null;
        public Transform UpperChestBone => _hasResolvedBones ? _upperChest : null;
        public Transform NeckBone => _hasResolvedBones ? _neck : null;
        public Transform HeadBone => _hasResolvedBones ? _head : null;
        public Transform LeftShoulderBone => _hasResolvedBones ? _leftShoulder : null;
        public Transform RightShoulderBone => _hasResolvedBones ? _rightShoulder : null;
        public Transform LeftUpperArmBone => _hasResolvedBones ? _leftUpperArm : null;
        public Transform RightUpperArmBone => _hasResolvedBones ? _rightUpperArm : null;

        public BodySdfFitProfile FitProfile => _cachedFitProfile;

        public float TieElevationDegrees
        {
            get => _tieElevationDegrees;
            set => _tieElevationDegrees = math.clamp(value, -25.0f, 50.0f);
        }

        public float SmoothMinK
        {
            get => _smoothMinK;
            set
            {
                _smoothMinK = math.clamp(value, 0.0f, 0.08f);
                SyncFitProfileFromInspector();
            }
        }

        public float ExpectedPonytailLengthMeters
        {
            get => _expectedPonytailLengthMeters;
            set => _expectedPonytailLengthMeters = math.clamp(
                value,
                SiUnitScaleGuard.MinImportPonytailLengthMeters,
                SiUnitScaleGuard.MaxImportPonytailLengthMeters);
        }

        public Transform PonytailTipReference
        {
            get => _ponytailTipReference;
            set => _ponytailTipReference = value;
        }

        public void Configure(Animator animator)
        {
            _animator = animator;
            BindAndValidate();
        }

        /// <summary>
        /// Animator の Humanoid ボーンを解決し、元髪チェック・SI 単位系検証（実測ベース）・SDF 初期フィッティングを実行する。
        /// 毛先長の実測源（_ponytailTipReference）が無い構成では素体単独検証のみを行い、
        /// 未実測を「検証済み（IsBound=true）」と扱わない。
        /// </summary>
        public bool BindAndValidate()
        {
            SyncFitProfileFromInspector();
            ClearCachedBoneReferences();
            _hasResolvedBones = false;
            _isBound = false;
            _detectedLegacyHairRendererCount = 0;

            if (_animator == null)
            {
                _animator = GetComponentInChildren<Animator>();
            }

            if (_animator == null || !_animator.isHuman)
            {
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski HS2 Binding] Valid Humanoid Animator not found. Assign an HS2 Humanoid character imported under Assets/LocalAssets/."
                };
                Debug.LogError(_lastScaleReport.SummaryMessage, this);
                return false;
            }

            _hips = _animator.GetBoneTransform(HumanBodyBones.Hips);
            _spine = _animator.GetBoneTransform(HumanBodyBones.Spine);
            _chest = _animator.GetBoneTransform(HumanBodyBones.Chest);
            _upperChest = _animator.GetBoneTransform(HumanBodyBones.UpperChest);
            _neck = _animator.GetBoneTransform(HumanBodyBones.Neck);
            _head = _animator.GetBoneTransform(HumanBodyBones.Head);
            _leftShoulder = _animator.GetBoneTransform(HumanBodyBones.LeftShoulder);
            _rightShoulder = _animator.GetBoneTransform(HumanBodyBones.RightShoulder);
            _leftUpperArm = _animator.GetBoneTransform(HumanBodyBones.LeftUpperArm);
            _rightUpperArm = _animator.GetBoneTransform(HumanBodyBones.RightUpperArm);
            _leftLowerArm = _animator.GetBoneTransform(HumanBodyBones.LeftLowerArm);
            _rightLowerArm = _animator.GetBoneTransform(HumanBodyBones.RightLowerArm);

            if (_hips == null || _spine == null || _chest == null || _neck == null || _head == null ||
                _leftUpperArm == null || _rightUpperArm == null)
            {
                ClearCachedBoneReferences();
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski HS2 Binding] Required Humanoid upper-body bones (Hips/Spine/Chest/Neck/Head/LeftUpperArm/RightUpperArm) are missing."
                };
                Debug.LogError(_lastScaleReport.SummaryMessage, this);
                return false;
            }

            InspectAndFilterRenderers();
            _hasResolvedBones = true;

            SiUnitValidationReport bodyReport = ValidateBodyScaleOnly();
            if (!bodyReport.IsBodyScaleValid)
            {
                _isBound = false;
                Debug.LogError(bodyReport.SummaryMessage, this);
                return false;
            }

            if (_autoFitSdfOnBind && !AutoFitSdfFromCurrentPose())
            {
                _isBound = false;
                return false;
            }

            // AutoFit 後の最新状態に基づいて毛先長実測または素体単独検証を再評価し、レポート整合性を保つ
            SiUnitValidationReport report = TryMeasurePonytailLengthMeters(out float measuredPonytailLength)
                ? ValidateSiScale(measuredPonytailLength)
                : ValidateBodyScaleOnly();

            if (!report.IsValid)
            {
                _isBound = false;
                if (report.ErrorKind == SiScaleErrorKind.PonytailLengthUnmeasured)
                {
                    Debug.LogWarning(
                        $"{report.SummaryMessage} Waiting for actual ponytail length measurement from PonytailSimulationRunner or PonytailTipReference.",
                        this);
                }
                else
                {
                    Debug.LogError(report.SummaryMessage, this);
                }

                return false;
            }

            _isBound = true;
            Debug.Log(report.SummaryMessage, this);
            return true;
        }

        /// <summary>
        /// _ponytailTipReference が設定されている場合、現在の結び目 TieFrame 位置から毛先参照点までの実測距離 [m] を返す。
        /// </summary>
        public bool TryMeasurePonytailLengthMeters(out float measuredLengthMeters)
        {
            if (!_hasResolvedBones || _ponytailTipReference == null)
            {
                measuredLengthMeters = 0.0f;
                return false;
            }

            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            TieFrame tie = EvaluateTieFrame(pose);
            float dist = math.distance(tie.Position, ToFloat3(_ponytailTipReference.position));
            if (!math.isfinite(dist) || dist <= 1e-4f)
            {
                measuredLengthMeters = 0.0f;
                return false;
            }

            measuredLengthMeters = dist;
            return true;
        }

        /// <summary>
        /// 現在のボーン姿勢・バウンディング高さ・実測毛先長から SI 単位系検証を実行する。
        /// 検証失敗時は _isBound を false へ戻す。
        /// </summary>
        public SiUnitValidationReport ValidateSiScale(float measuredPonytailLengthMeters)
        {
            if (!_hasResolvedBones)
            {
                _isBound = false;
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski SI Guard] Cannot validate scale before Humanoid bones are resolved."
                };
                return _lastScaleReport;
            }

            CharacterScaleMetrics metrics = CaptureScaleMetrics(measuredPonytailLengthMeters);
            _lastScaleReport = SiUnitScaleGuard.Validate(metrics, hasMeasuredPonytailLength: true);
            _isBound = _lastScaleReport.IsValid;
            return _lastScaleReport;
        }

        /// <summary>
        /// 実測毛先長が未取得の構成（髪抜き素体単体等）で素体寸法のみ SI 検証する。
        /// 毛先長未実測のため IsValid=false / IsBound=false を維持する。
        /// </summary>
        public SiUnitValidationReport ValidateBodyScaleOnly()
        {
            if (!_hasResolvedBones)
            {
                _isBound = false;
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski SI Guard] Cannot validate body scale before Humanoid bones are resolved."
                };
                return _lastScaleReport;
            }

            CharacterScaleMetrics metrics = CaptureScaleMetrics(measuredPonytailLengthMeters: null);
            _lastScaleReport = SiUnitScaleGuard.ValidateBodyOnly(metrics);
            _isBound = false;
            return _lastScaleReport;
        }

        /// <summary>
        /// Inspector 設定の期待毛先長（_expectedPonytailLengthMeters）に対する事前チェック（設定確認専用）。
        /// 実アセット計測とは別物であり、_isBound / _lastScaleReport を検証済みへ昇格させない。
        /// </summary>
        public SiUnitValidationReport ValidateExpectedPonytailLengthConfiguration()
        {
            if (!_hasResolvedBones)
            {
                return new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski SI Guard] Cannot preview expected ponytail configuration before Humanoid bones are resolved."
                };
            }

            CharacterScaleMetrics metrics = CaptureScaleMetrics(_expectedPonytailLengthMeters);
            SiUnitValidationReport preview = SiUnitScaleGuard.Validate(metrics, hasMeasuredPonytailLength: true);
            preview.PonytailLengthMeasured = false;
            return preview;
        }

        /// <summary>
        /// 現在の Humanoid ボーン間隔から 8〜10 プリミティブ SDF 寸法を自動推定して Inspector 値へ反映する。
        /// 生ボーン距離が SI 妥当域を外れた場合はクランプ隠蔽せずエラー報告して false を返す。
        /// </summary>
        public bool AutoFitSdfFromCurrentPose()
        {
            if (!_hasResolvedBones)
            {
                return false;
            }

            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            BodySdfAutoFitResult fitResult = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(
                pose,
                _smoothMinK,
                _includeUpperBackScapula,
                _includePelvisHip);

            if (!fitResult.IsValid)
            {
                _isBound = false;
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = _lastScaleReport.PonytailLengthMeasured,
                    PonytailLengthOk = _lastScaleReport.PonytailLengthOk,
                    HeightOk = _lastScaleReport.HeightOk,
                    HeadToShoulderOk = _lastScaleReport.HeadToShoulderOk,
                    ShoulderWidthOk = _lastScaleReport.ShoulderWidthOk,
                    HeadHeightOk = _lastScaleReport.HeadHeightOk,
                    ErrorKind = fitResult.ErrorKind,
                    SuggestedScaleFactor = fitResult.ErrorKind == SiScaleErrorKind.CentimeterScaleDetected
                        ? 0.01f
                        : (fitResult.ErrorKind == SiScaleErrorKind.MillimeterScaleDetected ? 0.001f : 1.0f),
                    Measured = _lastScaleReport.Measured,
                    SummaryMessage = fitResult.SummaryMessage
                };
                Debug.LogError(fitResult.SummaryMessage, this);
                return false;
            }

            ApplyFitProfileToInspector(fitResult.Profile);
            if (_autoFitHeadFromMesh)
            {
                TryAutoFitHeadEllipsoidFromBodyMeshes();
            }

            return true;
        }

        /// <summary>
        /// 解決済みの非髪ボディメッシュ（SkinnedMeshRenderer / MeshFilter）から頭ボーンローカル空間の
        /// 頭蓋領域バウンディングを計測し、頭部楕円球 SDF パラメータ（_headLocalCenter / _headRadii）を実メッシュへ合わせる。
        /// バインド時のみ呼ばれるため、毎フレームの LateUpdate では GC Alloc を発生させない。
        /// </summary>
        public bool TryAutoFitHeadEllipsoidFromBodyMeshes()
        {
            if (!_hasResolvedBones || _head == null || _bodyRenderers == null || _bodyRenderers.Length == 0)
            {
                return false;
            }

            int vertexCount = 0;
            float minY = float.PositiveInfinity;
            float maxY = float.NegativeInfinity;
            float minX = float.PositiveInfinity;
            float maxX = float.NegativeInfinity;
            float minZ = float.PositiveInfinity;
            float maxZ = float.NegativeInfinity;
            int upperCount = 0;

            Mesh bakedTemp = null;
            try
            {
                for (int i = 0; i < _bodyRenderers.Length; i++)
                {
                    Renderer r = _bodyRenderers[i];
                    if (r == null || !r.enabled)
                    {
                        continue;
                    }

                    Mesh meshToRead = null;
                    if (r is SkinnedMeshRenderer smr && smr.sharedMesh != null)
                    {
                        if (bakedTemp == null)
                        {
                            bakedTemp = new Mesh { name = "BabinskiHeadFitTemp" };
                        }

                        // useScale=true は Transform スケールを除外した頂点を返すため、localToWorldMatrix で実ワールド座標へ変換する
                        smr.BakeMesh(bakedTemp, true);
                        meshToRead = bakedTemp;
                    }
                    else if (r.TryGetComponent<MeshFilter>(out MeshFilter mf) && mf.sharedMesh != null && mf.sharedMesh.isReadable)
                    {
                        meshToRead = mf.sharedMesh;
                    }

                    if (meshToRead == null || meshToRead.vertexCount <= 0)
                    {
                        continue;
                    }

                    // BodySdfBoneRigBuilder / ScalpBaseHairController はスケール非適用の頭ボーン姿勢（pos + rot * local）で評価するため、
                    // ワールド座標の頭ボーンからの差分を inv(_head.rotation) で戻したメートル単位座標で計測する。
                    Matrix4x4 meshToWorld = r.transform.localToWorldMatrix;
                    Quaternion invHeadRot = Quaternion.Inverse(_head.rotation);
                    Vector3 headWorldPos = _head.position;
                    Vector3[] verts = meshToRead.vertices;
                    for (int v = 0; v < verts.Length; v++)
                    {
                        Vector3 worldV = meshToWorld.MultiplyPoint3x4(verts[v]);
                        Vector3 p = invHeadRot * (worldV - headWorldPos);
                        if (!math.isfinite(p.x) || !math.isfinite(p.y) || !math.isfinite(p.z))
                        {
                            continue;
                        }

                        if (p.y < 0.02f || p.y > 0.30f || Mathf.Abs(p.x) > 0.18f || p.z < -0.20f || p.z > 0.19f)
                        {
                            continue;
                        }

                        vertexCount++;
                        if (p.y < minY) minY = p.y;
                        if (p.y > maxY) maxY = p.y;

                        // 耳・鼻先・顎による横幅膨張を避けるため、頭蓋上部（耳上）寄りで X / Z を計測
                        if (p.y >= 0.095f)
                        {
                            upperCount++;
                            if (p.x < minX) minX = p.x;
                            if (p.x > maxX) maxX = p.x;
                            if (p.z < minZ) minZ = p.z;
                            if (p.z > maxZ) maxZ = p.z;
                        }
                    }
                }
            }
            finally
            {
                if (bakedTemp != null)
                {
                    if (Application.isPlaying)
                    {
                        Destroy(bakedTemp);
                    }
                    else
                    {
                        DestroyImmediate(bakedTemp);
                    }
                }
            }

            if (vertexCount < 40 || upperCount < 24 || maxY <= minY + 0.04f || maxX <= minX + 0.04f || maxZ <= minZ + 0.04f)
            {
                return false;
            }

            // スケール非適用のワールドメートル単位で実頭蓋に一致させ、ベース髪・ヘアゴムが埋没しないよう少し外側へ包む
            Vector3 fittedCenter = new Vector3(
                0.0f,
                Mathf.Clamp(0.5f * (minY + maxY), 0.04f, 0.20f),
                Mathf.Clamp(0.5f * (minZ + maxZ), -0.05f, 0.05f));
            float rawRx = 0.5f * (maxX - minX);
            float rawRy = 0.5f * (maxY - minY);
            float rawRz = 0.5f * (maxZ - minZ);
            Vector3 fittedRadii = new Vector3(
                Mathf.Clamp(rawRx * 1.01f, 0.068f, 0.150f),
                Mathf.Clamp(rawRy * 1.02f, 0.072f, 0.155f),
                Mathf.Clamp(rawRz * 1.01f, 0.072f, 0.155f));

            _headLocalCenter = fittedCenter;
            _headRadii = fittedRadii;
            SyncFitProfileFromInspector();

            Debug.Log(
                $"[Babinski HS2 Binding] Head ellipsoid auto-fitted from body meshes: rawMin=({minX:F4}, {minY:F4}, {minZ:F4}), rawMax=({maxX:F4}, {maxY:F4}, {maxZ:F4}), center=({fittedCenter.x:F4}, {fittedCenter.y:F4}, {fittedCenter.z:F4}), radii=({fittedRadii.x:F4}, {fittedRadii.y:F4}, {fittedRadii.z:F4}), verts={vertexCount}/{upperCount}.",
                this);
            return true;
        }

        /// <summary>
        /// 現フレームの上半身ボーン姿勢スナップショットを取得する（Zero-GC）。
        /// </summary>
        public HumanoidBonePoseSnapshot CapturePoseSnapshot()
        {
            if (!_hasResolvedBones)
            {
                return BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            }

            Transform rootTx = _animator != null ? _animator.transform : transform;
            return new HumanoidBonePoseSnapshot
            {
                RootPosition = ToFloat3(rootTx.position),
                RootRotation = ToQuat(rootTx.rotation),

                HipsPosition = ToFloat3(_hips.position),
                HipsRotation = ToQuat(_hips.rotation),

                SpinePosition = ToFloat3(_spine.position),
                SpineRotation = ToQuat(_spine.rotation),

                ChestPosition = ToFloat3(_chest.position),
                ChestRotation = ToQuat(_chest.rotation),

                HasUpperChest = _upperChest != null,
                UpperChestPosition = _upperChest != null ? ToFloat3(_upperChest.position) : ToFloat3(_chest.position),
                UpperChestRotation = _upperChest != null ? ToQuat(_upperChest.rotation) : ToQuat(_chest.rotation),

                NeckPosition = ToFloat3(_neck.position),
                NeckRotation = ToQuat(_neck.rotation),

                HeadPosition = ToFloat3(_head.position),
                HeadRotation = ToQuat(_head.rotation),

                HasShoulders = _leftShoulder != null && _rightShoulder != null,
                LeftShoulderPosition = _leftShoulder != null ? ToFloat3(_leftShoulder.position) : float3.zero,
                LeftShoulderRotation = _leftShoulder != null ? ToQuat(_leftShoulder.rotation) : quaternion.identity,
                RightShoulderPosition = _rightShoulder != null ? ToFloat3(_rightShoulder.position) : float3.zero,
                RightShoulderRotation = _rightShoulder != null ? ToQuat(_rightShoulder.rotation) : quaternion.identity,

                LeftUpperArmPosition = ToFloat3(_leftUpperArm.position),
                LeftUpperArmRotation = ToQuat(_leftUpperArm.rotation),
                RightUpperArmPosition = ToFloat3(_rightUpperArm.position),
                RightUpperArmRotation = ToQuat(_rightUpperArm.rotation),

                HasLowerArms = _leftLowerArm != null && _rightLowerArm != null,
                LeftLowerArmPosition = _leftLowerArm != null ? ToFloat3(_leftLowerArm.position) : float3.zero,
                RightLowerArmPosition = _rightLowerArm != null ? ToFloat3(_rightLowerArm.position) : float3.zero
            };
        }

        /// <summary>
        /// 前フレーム・現フレームのボーン姿勢スナップショットから Smooth-Min ボディ SDF ペアを構築する（Zero-GC）。
        /// </summary>
        public BodySdfRigPair BuildBodySdfRigPair(
            in HumanoidBonePoseSnapshot prevPose,
            in HumanoidBonePoseSnapshot currPose)
        {
            return BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, _cachedFitProfile);
        }

        /// <summary>
        /// 指定姿勢の頭部楕円球表面上に配置された結び目 TieFrame を算出する（Zero-GC）。
        /// </summary>
        public TieFrame EvaluateTieFrame(in HumanoidBonePoseSnapshot pose)
        {
            return BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose, _cachedFitProfile, _tieElevationDegrees);
        }

        /// <summary>
        /// 頭部ボーンローカル空間の TieFrame を算出する。
        /// </summary>
        public TieFrame EvaluateHeadLocalTieFrame()
        {
            return BodySdfBoneRigBuilder.ComputeHeadLocalTieFrame(_cachedFitProfile, _tieElevationDegrees);
        }

        /// <summary>
        /// レンダラ名が HS2 固有の元髪メッシュらしいかを境界一致で判定する（非頭皮部位・汎用誤一致・Babinski 管理名は除外）。
        /// </summary>
        public static bool IsLikelyLegacyHairName(string objectName)
        {
            if (string.IsNullOrEmpty(objectName))
            {
                return false;
            }

            string lower = objectName.ToLowerInvariant();
            for (int i = 0; i < LegacyHairExcludedTokens.Length; i++)
            {
                if (lower.Contains(LegacyHairExcludedTokens[i]))
                {
                    return false;
                }
            }

            if (lower == "hair" || lower == "hairs")
            {
                return true;
            }

            for (int i = 0; i < LegacyHairBoundaryTokens.Length; i++)
            {
                if (MatchesTokenAtBoundary(lower, LegacyHairBoundaryTokens[i]))
                {
                    return true;
                }
            }

            return MatchesTokenAtBoundary(lower, "hair_") ||
                   MatchesTokenAtBoundary(lower, "hairs") ||
                   MatchesTokenAtBoundary(lower, "hair");
        }

        /// <summary>
        /// 指定 Renderer が HS2 等の元髪メッシュであり、Babinski 自身のコンポーネント管理対象でないかを判定する。
        /// </summary>
        public static bool IsLegacyHairRenderer(Renderer renderer)
        {
            if (renderer == null)
            {
                return false;
            }

            if (HasBabinskiManagedComponent(renderer.gameObject))
            {
                return false;
            }

            return IsLikelyLegacyHairName(renderer.name);
        }

        private static bool MatchesTokenAtBoundary(string lowerText, string token)
        {
            int searchStart = 0;
            while (searchStart <= lowerText.Length - token.Length)
            {
                int idx = lowerText.IndexOf(token, searchStart, StringComparison.Ordinal);
                if (idx < 0)
                {
                    return false;
                }

                bool leftOk = idx == 0 || IsTokenSeparator(lowerText[idx - 1]);
                int endIdx = idx + token.Length;
                bool rightOk = token[token.Length - 1] == '_' ||
                               endIdx == lowerText.Length ||
                               IsTokenSeparator(lowerText[endIdx]) ||
                               char.IsDigit(lowerText[endIdx]);

                if (leftOk && rightOk)
                {
                    return true;
                }

                searchStart = idx + 1;
            }

            return false;
        }

        private static bool IsTokenSeparator(char c)
        {
            return c == '_' || c == '-' || c == '.' || c == ' ' || c == '/';
        }

        private void ClearCachedBoneReferences()
        {
            _hips = null;
            _spine = null;
            _chest = null;
            _upperChest = null;
            _neck = null;
            _head = null;
            _leftShoulder = null;
            _rightShoulder = null;
            _leftUpperArm = null;
            _rightUpperArm = null;
            _leftLowerArm = null;
            _rightLowerArm = null;
            _bodyRenderers = Array.Empty<Renderer>();
        }

        private static bool HasBabinskiManagedComponent(GameObject target)
        {
            if (target == null)
            {
                return false;
            }

            MonoBehaviour[] behaviours = target.GetComponents<MonoBehaviour>();
            for (int i = 0; i < behaviours.Length; i++)
            {
                MonoBehaviour mb = behaviours[i];
                if (mb == null || mb is Hs2CharacterRigBinding)
                {
                    continue;
                }

                string ns = mb.GetType().Namespace;
                if (!string.IsNullOrEmpty(ns) && ns.StartsWith("Babinski.", StringComparison.Ordinal))
                {
                    return true;
                }
            }

            return false;
        }

        private CharacterScaleMetrics CaptureScaleMetrics(float? measuredPonytailLengthMeters)
        {
            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            float boundsHeight = MeasureCharacterBoundsHeight();
            float headHeight = EstimateHeadHeight(boundsHeight);
            return BodySdfBoneRigBuilder.MeasureCharacterScaleMetrics(
                pose,
                boundsHeight,
                headHeight,
                measuredPonytailLengthMeters);
        }

        private void Awake()
        {
            SyncFitProfileFromInspector();
            if (_animator != null || GetComponentInChildren<Animator>() != null)
            {
                BindAndValidate();
            }
        }

        private void OnValidate()
        {
            SyncFitProfileFromInspector();
        }

        private void OnDestroy()
        {
            RestoreOriginalScalpSubmeshHairColor();
            foreach (KeyValuePair<Material, Material> kvp in _scalpRuntimeMaterialClones)
            {
                if (kvp.Value != null)
                {
                    if (Application.isPlaying)
                    {
                        Destroy(kvp.Value);
                    }
                    else
                    {
                        DestroyImmediate(kvp.Value);
                    }
                }
            }

            _scalpRuntimeMaterialClones.Clear();
            _scalpOriginalMaterialStates.Clear();
        }

        private void InspectAndFilterRenderers()
        {
            Transform rootTx = _animator != null ? _animator.transform : transform;
            Renderer[] allRenderers = rootTx.GetComponentsInChildren<Renderer>(includeInactive: true);
            List<Renderer> keptBodyRenderers = new List<Renderer>(allRenderers.Length);

            for (int i = 0; i < allRenderers.Length; i++)
            {
                Renderer r = allRenderers[i];
                if (r == null)
                {
                    continue;
                }

                if (IsLegacyHairRenderer(r))
                {
                    _detectedLegacyHairRendererCount++;
                    if (_autoDisableLegacyHairRenderers && r.enabled)
                    {
                        r.enabled = false;
                        Debug.LogWarning(
                            $"[Babinski HS2 Binding] Legacy hair renderer '{r.name}' was detected and disabled. HS2 character imports should have hair meshes stripped per design_spec_v2.",
                            r);
                    }
                    else
                    {
                        Debug.LogWarning(
                            $"[Babinski HS2 Binding] Legacy hair renderer '{r.name}' detected on HS2 character. Strip or disable original hair cards before running Babinski strands.",
                            r);
                    }

                    continue;
                }

                // Babinski 自身の描画用コンポーネントを持つオブジェクトは元髪として無効化しない（素体身長計測にも混ぜない）
                if (HasBabinskiManagedComponent(r.gameObject))
                {
                    continue;
                }

                keptBodyRenderers.Add(r);
            }

            _bodyRenderers = keptBodyRenderers.ToArray();
        }

        private float MeasureCharacterBoundsHeight()
        {
            bool hasBounds = false;
            Bounds total = default;

            for (int i = 0; i < _bodyRenderers.Length; i++)
            {
                Renderer r = _bodyRenderers[i];
                if (r == null || !r.enabled)
                {
                    continue;
                }

                if (!hasBounds)
                {
                    total = r.bounds;
                    hasBounds = true;
                }
                else
                {
                    total.Encapsulate(r.bounds);
                }
            }

            return hasBounds ? total.size.y : 0.0f;
        }

        private float EstimateHeadHeight(float boundsHeight)
        {
            if (boundsHeight > 0.0f)
            {
                // 人体比率として頭部高さはおおむね全高の 1/7.6 前後（cm/mm 事故時は比例して検知される）
                return boundsHeight * 0.13f;
            }

            return _fallbackHeadHeightMeters;
        }

        private void SyncFitProfileFromInspector()
        {
            BodySdfFitProfile profile = new BodySdfFitProfile
            {
                SmoothMinK = _smoothMinK,
                HeadLocalCenter = ToFloat3(_headLocalCenter),
                HeadRadii = ToFloat3(_headRadii),
                TieSurfaceMarginMeters = _tieSurfaceMarginMeters,
                NeckRadius = _neckRadius,
                NeckMinHalfLength = _neckMinHalfLength,
                ClavicleInnerRadius = _clavicleInnerRadius,
                ClavicleOuterRadius = _clavicleOuterRadius,
                ClavicleVerticalOffset = _clavicleVerticalOffset,
                ClavicleBackOffset = _clavicleBackOffset,
                UpperTorsoLocalOffset = ToFloat3(_upperTorsoLocalOffset),
                UpperTorsoRadii = ToFloat3(_upperTorsoRadii),
                LowerTorsoRadius = _lowerTorsoRadius,
                LowerTorsoHalfLength = _lowerTorsoHalfLength,
                UpperArmRadius = _upperArmRadius,
                DefaultUpperArmLength = _defaultUpperArmLength,
                IncludeUpperBackScapula = _includeUpperBackScapula,
                UpperBackLocalOffset = ToFloat3(_upperBackLocalOffset),
                UpperBackRadii = ToFloat3(_upperBackRadii),
                IncludePelvisHip = _includePelvisHip,
                PelvisLocalOffset = ToFloat3(_pelvisLocalOffset),
                PelvisRadii = ToFloat3(_pelvisRadii)
            };

            _cachedFitProfile = profile.Sanitized();
        }

        private void ApplyFitProfileToInspector(in BodySdfFitProfile fit)
        {
            _smoothMinK = fit.SmoothMinK;
            _headLocalCenter = ToVec3(fit.HeadLocalCenter);
            _headRadii = ToVec3(fit.HeadRadii);
            _tieSurfaceMarginMeters = fit.TieSurfaceMarginMeters;
            _neckRadius = fit.NeckRadius;
            _neckMinHalfLength = fit.NeckMinHalfLength;
            _clavicleInnerRadius = fit.ClavicleInnerRadius;
            _clavicleOuterRadius = fit.ClavicleOuterRadius;
            _clavicleVerticalOffset = fit.ClavicleVerticalOffset;
            _clavicleBackOffset = fit.ClavicleBackOffset;
            _upperTorsoLocalOffset = ToVec3(fit.UpperTorsoLocalOffset);
            _upperTorsoRadii = ToVec3(fit.UpperTorsoRadii);
            _lowerTorsoRadius = fit.LowerTorsoRadius;
            _lowerTorsoHalfLength = fit.LowerTorsoHalfLength;
            _upperArmRadius = fit.UpperArmRadius;
            _defaultUpperArmLength = fit.DefaultUpperArmLength;
            _includeUpperBackScapula = fit.IncludeUpperBackScapula;
            _upperBackLocalOffset = ToVec3(fit.UpperBackLocalOffset);
            _upperBackRadii = ToVec3(fit.UpperBackRadii);
            _includePelvisHip = fit.IncludePelvisHip;
            _pelvisLocalOffset = ToVec3(fit.PelvisLocalOffset);
            _pelvisRadii = ToVec3(fit.PelvisRadii);
            _cachedFitProfile = fit.Sanitized();
        }

        private static float3 ToFloat3(Vector3 v) => new float3(v.x, v.y, v.z);
        private static Vector3 ToVec3(float3 v) => new Vector3(v.x, v.y, v.z);
        private static quaternion ToQuat(Quaternion q) => math.normalizesafe(new quaternion(q.x, q.y, q.z, q.w));
    }
}
