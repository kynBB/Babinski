using System;
using System.Collections.Generic;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// ボディ SDF と実メッシュ頂点の部位別フィット監査統計（SI 単位系 [m]）。
    /// </summary>
    [Serializable]
    public struct BodySdfZoneFitStats
    {
        public string ZoneName;
        public int VertexCount;
        public int ProtrudingVertexCount;
        public float ProtrudingRatio;
        public float MeanSignedDistanceMeters;
        public float P95ProtrusionMeters;
        public float MaxProtrusionMeters;
        public float P95CushionMeters;
        public float MaxCushionMeters;
    }

    /// <summary>
    /// 上半身全体のボディ SDF と実メッシュ頂点のフィット監査レポート（SI 単位系 [m]）。
    /// </summary>
    [Serializable]
    public sealed class BodySdfMeshFitReport
    {
        public int TotalUpperBodyVertices;
        public int ProtrudingVertexCount;
        public float ProtrudingRatio;
        public float P95ProtrusionMeters;
        public float MaxProtrusionMeters;
        public float P95CushionMeters;
        public BodySdfZoneFitStats[] Zones = Array.Empty<BodySdfZoneFitStats>();
    }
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
        [SerializeField] private bool _autoFitUpperBodyFromMesh = false;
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

        public bool AutoFitUpperBodyFromMesh
        {
            get => _autoFitUpperBodyFromMesh;
            set => _autoFitUpperBodyFromMesh = value;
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

            if (_autoFitUpperBodyFromMesh)
            {
                TryAutoFitUpperBodySdfFromBodyMeshes();
            }

            return true;
        }

        /// <summary>
        /// 解決済みの非髪ボディメッシュから上半身各部位（首・左右鎖骨肩・上胴・上背部・下胴・左右上腕・骨盤）の
        /// スケール非依存ワールドメートル頂点を計測し、Smooth-Min SDF 寸法を実メッシュへ自動フィットする。
        /// 頭部楕円球（_headLocalCenter / _headRadii）は変更せず、バインド時のみ実行する（LateUpdate は Zero-GC）。
        /// </summary>
        public bool TryAutoFitUpperBodySdfFromBodyMeshes()
        {
            if (!_hasResolvedBones || _hips == null || _chest == null || _neck == null || _head == null ||
                _leftUpperArm == null || _rightUpperArm == null ||
                _bodyRenderers == null || _bodyRenderers.Length == 0)
            {
                return false;
            }

            const int minZoneVertices = 16;
            List<Vector3> worldVerts = new List<Vector3>(8192);
            CollectUpperBodyWorldVertices(worldVerts, _hips.position.y - 0.14f);
            if (worldVerts.Count < minZoneVertices)
            {
                return false;
            }

            bool anyZoneFitted = false;
            float shoulderSpan = Vector3.Distance(_leftUpperArm.position, _rightUpperArm.position);

            Vector3 torsoAnchorPos = _upperChest != null
                ? Vector3.Lerp(_chest.position, _upperChest.position, 0.45f)
                : _chest.position;
            Quaternion torsoAnchorRot = _upperChest != null ? _upperChest.rotation : _chest.rotation;
            Quaternion invTorsoRot = Quaternion.Inverse(torsoAnchorRot);

            Vector3 upperBackAnchorPos = _upperChest != null ? _upperChest.position : _chest.position;
            Quaternion invUpperBackRot = invTorsoRot;

            Quaternion spineRot = _spine != null ? _spine.rotation : torsoAnchorRot;
            Quaternion invSpineRot = Quaternion.Inverse(spineRot);
            Quaternion invHipsRot = Quaternion.Inverse(_hips.rotation);

            // 1. 首 (slot 1): Neck -> Head + headRot*(0, 0.02, 0)（襟・顎・リボンの混入を抑えるため細めの半径上限と中央寄りパーセンタイルを使用）
            Vector3 neckA = _neck.position;
            Vector3 neckB = _head.position + _head.rotation * new Vector3(0.0f, 0.02f, 0.0f);
            float headJawCutY = _head.position.y + 0.01f;
            Vector3 neckAxis = neckB - neckA;
            float neckLen = neckAxis.magnitude;
            List<float> neckRadii = new List<float>(256);
            if (neckLen > 1e-4f)
            {
                Vector3 neckDir = neckAxis / neckLen;
                for (int i = 0; i < worldVerts.Count; i++)
                {
                    Vector3 v = worldVerts[i];
                    if (v.y > headJawCutY)
                    {
                        continue;
                    }

                    float t = Vector3.Dot(v - neckA, neckDir) / neckLen;
                    if (t < 0.22f || t > 0.85f)
                    {
                        continue;
                    }

                    Vector3 closest = neckA + neckDir * (t * neckLen);
                    float r = Vector3.Distance(v, closest);
                    if (r < 0.068f)
                    {
                        neckRadii.Add(r);
                    }
                }
            }

            if (neckRadii.Count >= minZoneVertices)
            {
                _neckRadius = Mathf.Clamp(ComputePercentile(neckRadii, 0.60f) * 1.03f, 0.028f, 0.056f);
                anyZoneFitted = true;
            }

            // 2. 左右鎖骨〜肩 (slots 2, 3)（胸リボン・襟の前面突出による前方ドリフトを防ぐ）
            Vector3 lShoulderAnchor = _leftShoulder != null
                ? _leftShoulder.position
                : Vector3.Lerp(_neck.position, _leftUpperArm.position, 0.25f);
            Vector3 rShoulderAnchor = _rightShoulder != null
                ? _rightShoulder.position
                : Vector3.Lerp(_neck.position, _rightUpperArm.position, 0.25f);
            Vector3 lClavInnerBase = Vector3.Lerp(_neck.position, lShoulderAnchor, 0.55f);
            Vector3 rClavInnerBase = Vector3.Lerp(_neck.position, rShoulderAnchor, 0.55f);
            Vector3 lClavOuterBase = _leftUpperArm.position;
            Vector3 rClavOuterBase = _rightUpperArm.position;

            List<float> clavOffsetsY = new List<float>(512);
            List<float> clavOffsetsZ = new List<float>(512);
            CollectClavicleOffsets(worldVerts, lClavInnerBase, lClavOuterBase, invTorsoRot, clavOffsetsY, clavOffsetsZ);
            CollectClavicleOffsets(worldVerts, rClavInnerBase, rClavOuterBase, invTorsoRot, clavOffsetsY, clavOffsetsZ);

            if (clavOffsetsY.Count >= minZoneVertices)
            {
                float y15 = ComputePercentile(clavOffsetsY, 0.15f);
                float y85 = ComputePercentile(clavOffsetsY, 0.85f);
                float z50 = ComputePercentile(clavOffsetsZ, 0.50f);
                _clavicleVerticalOffset = Mathf.Clamp(0.5f * (y15 + y85), -0.025f, 0.025f);
                _clavicleBackOffset = Mathf.Clamp(z50, -0.028f, 0.006f);

                Vector3 offsetWorld = torsoAnchorRot * new Vector3(0.0f, _clavicleVerticalOffset, _clavicleBackOffset);
                List<float> clavInnerRadii = new List<float>(256);
                List<float> clavOuterRadii = new List<float>(256);
                CollectClavicleHalfRadii(worldVerts, lClavInnerBase + offsetWorld, lClavOuterBase + offsetWorld * 0.5f, clavInnerRadii, clavOuterRadii);
                CollectClavicleHalfRadii(worldVerts, rClavInnerBase + offsetWorld, rClavOuterBase + offsetWorld * 0.5f, clavInnerRadii, clavOuterRadii);

                if (clavInnerRadii.Count >= minZoneVertices)
                {
                    _clavicleInnerRadius = Mathf.Clamp(ComputePercentile(clavInnerRadii, 0.72f), 0.030f, 0.062f);
                }

                if (clavOuterRadii.Count >= minZoneVertices)
                {
                    _clavicleOuterRadius = Mathf.Clamp(ComputePercentile(clavOuterRadii, 0.72f), 0.026f, 0.054f);
                }

                anyZoneFitted = true;
            }

            // 3. 上胴・胸郭 (slot 4)
            float hipsLocalY = (invTorsoRot * (_hips.position - torsoAnchorPos)).y;
            float neckLocalY = (invTorsoRot * (_neck.position - torsoAnchorPos)).y;
            float torsoBandLo = Mathf.Min(0.5f * hipsLocalY, -0.06f);
            float torsoBandHi = Mathf.Max(neckLocalY - 0.01f, 0.04f);
            float torsoMaxAbsX = Mathf.Max(shoulderSpan * 0.62f, 0.14f);

            List<float> torsoXs = new List<float>(1024);
            List<float> torsoYs = new List<float>(1024);
            List<float> torsoZs = new List<float>(1024);
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 p = invTorsoRot * (worldVerts[i] - torsoAnchorPos);
                if (p.y >= torsoBandLo && p.y <= torsoBandHi && Mathf.Abs(p.x) <= torsoMaxAbsX && Mathf.Abs(p.z) <= 0.22f)
                {
                    torsoXs.Add(p.x);
                    torsoYs.Add(p.y);
                    torsoZs.Add(p.z);
                }
            }

            if (torsoXs.Count >= minZoneVertices)
            {
                float x05 = ComputePercentile(torsoXs, 0.05f);
                float x95 = ComputePercentile(torsoXs, 0.95f);
                float y05 = ComputePercentile(torsoYs, 0.05f);
                float y95 = ComputePercentile(torsoYs, 0.95f);
                float z05 = ComputePercentile(torsoZs, 0.05f);
                float z95 = ComputePercentile(torsoZs, 0.95f);
                _upperTorsoLocalOffset = new Vector3(
                    0.0f,
                    Mathf.Clamp(0.5f * (y05 + y95), -0.12f, 0.12f),
                    Mathf.Clamp(0.5f * (z05 + z95), -0.10f, 0.10f));
                _upperTorsoRadii = new Vector3(
                    Mathf.Clamp(Mathf.Max(Mathf.Abs(x05), Mathf.Abs(x95)) * 1.02f, 0.075f, 0.24f),
                    Mathf.Clamp(0.5f * (y95 - y05) * 1.02f, 0.065f, 0.22f),
                    Mathf.Clamp(0.5f * (z95 - z05) * 1.02f, 0.060f, 0.20f));
                anyZoneFitted = true;
            }

            // 4. 上背部・肩甲骨帯 (slot 8)
            float backNeckLocalY = (invUpperBackRot * (_neck.position - upperBackAnchorPos)).y;
            float backBandHi = Mathf.Max(backNeckLocalY - 0.01f, 0.05f);
            float backMaxAbsX = Mathf.Max(shoulderSpan * 0.65f, 0.14f);

            List<float> backXs = new List<float>(512);
            List<float> backYs = new List<float>(512);
            List<float> backZs = new List<float>(512);
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 p = invUpperBackRot * (worldVerts[i] - upperBackAnchorPos);
                if (p.z <= 0.015f && p.z >= -0.22f && p.y >= -0.09f && p.y <= backBandHi && Mathf.Abs(p.x) <= backMaxAbsX)
                {
                    backXs.Add(p.x);
                    backYs.Add(p.y);
                    backZs.Add(p.z);
                }
            }

            if (backXs.Count >= minZoneVertices)
            {
                float x05 = ComputePercentile(backXs, 0.05f);
                float x95 = ComputePercentile(backXs, 0.95f);
                float y05 = ComputePercentile(backYs, 0.05f);
                float y95 = ComputePercentile(backYs, 0.95f);
                float z05 = ComputePercentile(backZs, 0.05f);
                float z95 = ComputePercentile(backZs, 0.95f);
                _upperBackLocalOffset = new Vector3(
                    0.0f,
                    Mathf.Clamp(0.5f * (y05 + y95), -0.10f, 0.14f),
                    Mathf.Clamp(Mathf.Min(0.5f * (z05 + z95), -0.015f), -0.12f, -0.015f));
                _upperBackRadii = new Vector3(
                    Mathf.Clamp(Mathf.Max(Mathf.Abs(x05), Mathf.Abs(x95)) * 1.03f, 0.075f, 0.21f),
                    Mathf.Clamp(0.5f * (y95 - y05) * 1.04f, 0.055f, 0.18f),
                    Mathf.Clamp(Mathf.Max(0.055f, 0.5f * (z95 - z05) * 1.04f), 0.055f, 0.16f));
                anyZoneFitted = true;
            }

            // 5. 下胴・腰部 (slot 5): Hips -> Chest（裾・プリーツの広がりを抑え胴体コアに沿わせる）
            Vector3 spineA = _hips.position;
            Vector3 spineB = _chest.position;
            Vector3 spineAxis = spineB - spineA;
            float spineLen = spineAxis.magnitude;
            float lowerMaxAbsX = Mathf.Max(shoulderSpan * 0.52f, 0.12f);
            List<float> lowerRadii = new List<float>(512);
            if (spineLen > 1e-4f)
            {
                Vector3 spineDir = spineAxis / spineLen;
                for (int i = 0; i < worldVerts.Count; i++)
                {
                    Vector3 v = worldVerts[i];
                    float t = Vector3.Dot(v - spineA, spineDir) / spineLen;
                    if (t < 0.22f || t > 0.85f)
                    {
                        continue;
                    }

                    Vector3 localP = invSpineRot * (v - spineA);
                    if (Mathf.Abs(localP.x) > lowerMaxAbsX)
                    {
                        continue;
                    }

                    Vector3 closest = spineA + spineDir * (t * spineLen);
                    float r = Vector3.Distance(v, closest);
                    if (r < 0.19f)
                    {
                        lowerRadii.Add(r);
                    }
                }
            }

            if (lowerRadii.Count >= minZoneVertices)
            {
                _lowerTorsoRadius = Mathf.Clamp(ComputePercentile(lowerRadii, 0.78f), 0.065f, 0.140f);
                anyZoneFitted = true;
            }

            // 6. 左右上腕 (slots 6, 7)（半袖のフレア影響を中央値寄りパーセンタイルで抑え、素腕・タイト袖の両方へ適合）
            Vector3 lArmStart = _leftUpperArm.position;
            Vector3 lArmEnd = _leftLowerArm != null
                ? _leftLowerArm.position
                : lArmStart + _leftUpperArm.rotation * new Vector3(-0.03f, -_defaultUpperArmLength, 0.0f);
            Vector3 rArmStart = _rightUpperArm.position;
            Vector3 rArmEnd = _rightLowerArm != null
                ? _rightLowerArm.position
                : rArmStart + _rightUpperArm.rotation * new Vector3(0.03f, -_defaultUpperArmLength, 0.0f);

            List<float> lArmRadii = new List<float>(256);
            List<float> rArmRadii = new List<float>(256);
            CollectArmRadii(worldVerts, lArmStart, lArmEnd, spineA, spineB, lArmRadii);
            CollectArmRadii(worldVerts, rArmStart, rArmEnd, spineA, spineB, rArmRadii);

            bool hasLArm = lArmRadii.Count >= minZoneVertices;
            bool hasRArm = rArmRadii.Count >= minZoneVertices;
            if (hasLArm || hasRArm)
            {
                float armR = (hasLArm && hasRArm)
                    ? 0.5f * (ComputePercentile(lArmRadii, 0.58f) + ComputePercentile(rArmRadii, 0.58f))
                    : (hasLArm ? ComputePercentile(lArmRadii, 0.58f) : ComputePercentile(rArmRadii, 0.58f));
                _upperArmRadius = Mathf.Clamp(armR * 1.04f, 0.024f, 0.062f);
                anyZoneFitted = true;
            }

            // 7. 骨盤・ヒップ帯 (slot 9)
            List<float> pelXs = new List<float>(512);
            List<float> pelYs = new List<float>(512);
            List<float> pelZs = new List<float>(512);
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 p = invHipsRot * (worldVerts[i] - _hips.position);
                if (p.y >= -0.12f && p.y <= 0.06f && Mathf.Abs(p.x) < 0.22f && Mathf.Abs(p.z) < 0.24f)
                {
                    pelXs.Add(p.x);
                    pelYs.Add(p.y);
                    pelZs.Add(p.z);
                }
            }

            if (pelXs.Count >= minZoneVertices)
            {
                float x05 = ComputePercentile(pelXs, 0.05f);
                float x95 = ComputePercentile(pelXs, 0.95f);
                float y05 = ComputePercentile(pelYs, 0.05f);
                float y95 = ComputePercentile(pelYs, 0.95f);
                float z05 = ComputePercentile(pelZs, 0.05f);
                float z95 = ComputePercentile(pelZs, 0.95f);
                _pelvisLocalOffset = new Vector3(
                    0.0f,
                    Mathf.Clamp(0.5f * (y05 + y95), -0.12f, 0.06f),
                    Mathf.Clamp(0.5f * (z05 + z95), -0.08f, 0.08f));
                _pelvisRadii = new Vector3(
                    Mathf.Clamp(Mathf.Max(Mathf.Abs(x05), Mathf.Abs(x95)) * 1.02f, 0.080f, 0.25f),
                    Mathf.Clamp(0.5f * (y95 - y05) * 1.02f, 0.065f, 0.20f),
                    Mathf.Clamp(0.5f * (z95 - z05) * 1.02f, 0.070f, 0.22f));
                anyZoneFitted = true;
            }

            if (!anyZoneFitted)
            {
                return false;
            }

            SyncFitProfileFromInspector();
            Debug.Log(
                $"[Babinski HS2 Binding] Upper-body SDF auto-fitted from meshes (verts={worldVerts.Count}): " +
                $"neckR={_neckRadius:F4}, clavIn/Out={_clavicleInnerRadius:F4}/{_clavicleOuterRadius:F4}, " +
                $"clavOff=({_clavicleVerticalOffset:F4}, {_clavicleBackOffset:F4}), " +
                $"upperTorsoR=({_upperTorsoRadii.x:F4}, {_upperTorsoRadii.y:F4}, {_upperTorsoRadii.z:F4}), " +
                $"upperBackR=({_upperBackRadii.x:F4}, {_upperBackRadii.y:F4}, {_upperBackRadii.z:F4}), " +
                $"lowerTorsoR={_lowerTorsoRadius:F4}, armR={_upperArmRadius:F4}, " +
                $"pelvisR=({_pelvisRadii.x:F4}, {_pelvisRadii.y:F4}, {_pelvisRadii.z:F4}).",
                this);
            return true;
        }

        /// <summary>
        /// 現在の BodySdfFitProfile と解決済みボディメッシュ（上半身）の符号付き距離分布を計測する。
        /// d &gt; 0 が SDF からのメッシュはみ出し（Protrusion）、d &lt; 0 が SDF 外側余白（Cushion）。
        /// </summary>
        public BodySdfMeshFitReport MeasureBodySdfMeshFit()
        {
            BodySdfMeshFitReport report = new BodySdfMeshFitReport();
            if (!_hasResolvedBones || _hips == null || _bodyRenderers == null || _bodyRenderers.Length == 0)
            {
                return report;
            }

            List<Vector3> worldVerts = new List<Vector3>(8192);
            CollectUpperBodyWorldVertices(worldVerts, _hips.position.y - 0.12f);
            if (worldVerts.Count == 0)
            {
                return report;
            }

            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            BodySdfRigPair rigPair = BuildBodySdfRigPair(pose, pose);
            EvaluatedBodySdfRig evalRig = BodySdfEvaluator.Precompute(rigPair, 1.0f, 1.0f);

            string[] zoneNames =
            {
                "Head", "Neck", "LeftClavicle", "RightClavicle",
                "UpperTorso", "LowerTorso", "LeftUpperArm", "RightUpperArm",
                "UpperBack", "Pelvis"
            };
            List<float>[] zoneDists = new List<float>[zoneNames.Length];
            for (int z = 0; z < zoneNames.Length; z++)
            {
                zoneDists[z] = new List<float>(512);
            }

            List<float> allProtrusions = new List<float>(worldVerts.Count);
            List<float> allCushions = new List<float>(worldVerts.Count);
            int totalCount = 0;
            int totalProtruding = 0;
            float maxProtrusion = 0.0f;

            float shoulderSpanAudit = (_leftUpperArm != null && _rightUpperArm != null)
                ? Vector3.Distance(_leftUpperArm.position, _rightUpperArm.position)
                : 0.34f;
            float hipSideCutoff = Mathf.Max(shoulderSpanAudit * 0.72f, 0.20f);
            float hipExcludeHandsY = _hips.position.y + 0.08f;
            Quaternion invHipsAuditRot = Quaternion.Inverse(_hips.rotation);

            for (int i = 0; i < worldVerts.Count; i++)
            {
                // 腰高付近で体側へ垂れ下がった前腕・手は SDF 対象外（8〜10プリミティブ上半身外）のため監査から除外
                Vector3 rawV = worldVerts[i];
                if (rawV.y < hipExcludeHandsY)
                {
                    Vector3 hp = invHipsAuditRot * (rawV - _hips.position);
                    if (Mathf.Abs(hp.x) > hipSideCutoff)
                    {
                        continue;
                    }
                }

                float3 wp = ToFloat3(rawV);
                float d = BodySdfEvaluator.EvaluateDistance(in evalRig, wp);
                if (!math.isfinite(d))
                {
                    continue;
                }

                totalCount++;
                if (d > 0.0f)
                {
                    totalProtruding++;
                    allProtrusions.Add(d);
                    allCushions.Add(0.0f);
                    if (d > maxProtrusion) maxProtrusion = d;
                }
                else
                {
                    allProtrusions.Add(0.0f);
                    allCushions.Add(-d);
                }

                int zoneIdx = ClassifyNearestPrimitiveIndex(in rigPair, wp);
                if ((uint)zoneIdx < (uint)zoneDists.Length)
                {
                    zoneDists[zoneIdx].Add(d);
                }
            }

            report.TotalUpperBodyVertices = totalCount;
            report.ProtrudingVertexCount = totalProtruding;
            report.ProtrudingRatio = totalCount > 0 ? (float)totalProtruding / totalCount : 0.0f;
            report.P95ProtrusionMeters = ComputePercentile(allProtrusions, 0.95f);
            report.MaxProtrusionMeters = maxProtrusion;
            report.P95CushionMeters = ComputePercentile(allCushions, 0.95f);

            List<BodySdfZoneFitStats> zoneStats = new List<BodySdfZoneFitStats>(zoneNames.Length);
            List<float> zProt = new List<float>(256);
            List<float> zCush = new List<float>(256);
            for (int z = 0; z < zoneNames.Length; z++)
            {
                List<float> dists = zoneDists[z];
                if (dists.Count == 0)
                {
                    continue;
                }

                zProt.Clear();
                zCush.Clear();
                int zoneProtrudingCount = 0;
                double sum = 0.0;
                float zMaxProt = 0.0f;
                float zMaxCush = 0.0f;
                for (int k = 0; k < dists.Count; k++)
                {
                    float d = dists[k];
                    sum += d;
                    if (d > 0.0f)
                    {
                        zoneProtrudingCount++;
                        zProt.Add(d);
                        zCush.Add(0.0f);
                        if (d > zMaxProt) zMaxProt = d;
                    }
                    else
                    {
                        float c = -d;
                        zProt.Add(0.0f);
                        zCush.Add(c);
                        if (c > zMaxCush) zMaxCush = c;
                    }
                }

                zoneStats.Add(new BodySdfZoneFitStats
                {
                    ZoneName = zoneNames[z],
                    VertexCount = dists.Count,
                    ProtrudingVertexCount = zoneProtrudingCount,
                    ProtrudingRatio = (float)zoneProtrudingCount / dists.Count,
                    MeanSignedDistanceMeters = (float)(sum / dists.Count),
                    P95ProtrusionMeters = ComputePercentile(zProt, 0.95f),
                    MaxProtrusionMeters = zMaxProt,
                    P95CushionMeters = ComputePercentile(zCush, 0.95f),
                    MaxCushionMeters = zMaxCush
                });
            }

            report.Zones = zoneStats.ToArray();
            return report;
        }

        private void CollectUpperBodyWorldVertices(List<Vector3> outVertices, float minWorldY)
        {
            outVertices.Clear();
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
                            bakedTemp = new Mesh { name = "BabinskiUpperBodyFitTemp" };
                        }

                        // useScale=true は Transform スケールを除外した頂点を返すため、localToWorldMatrix で実ワールドメートル座標へ変換する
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

                    Matrix4x4 meshToWorld = r.transform.localToWorldMatrix;
                    Vector3[] verts = meshToRead.vertices;
                    for (int v = 0; v < verts.Length; v++)
                    {
                        Vector3 worldV = meshToWorld.MultiplyPoint3x4(verts[v]);
                        if (!math.isfinite(worldV.x) || !math.isfinite(worldV.y) || !math.isfinite(worldV.z))
                        {
                            continue;
                        }

                        if (worldV.y < minWorldY)
                        {
                            continue;
                        }

                        outVertices.Add(worldV);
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
        }

        private static void CollectClavicleOffsets(
            List<Vector3> worldVerts,
            Vector3 innerPoint,
            Vector3 outerPoint,
            Quaternion invTorsoRot,
            List<float> outY,
            List<float> outZ)
        {
            Vector3 axis = outerPoint - innerPoint;
            float len = axis.magnitude;
            if (len < 1e-4f)
            {
                return;
            }

            Vector3 dir = axis / len;
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 v = worldVerts[i];
                float t = Vector3.Dot(v - innerPoint, dir) / len;
                if (t < 0.05f || t > 1.05f)
                {
                    continue;
                }

                Vector3 axisPoint = innerPoint + axis * t;
                Vector3 offset = invTorsoRot * (v - axisPoint);
                if (offset.y >= -0.045f && offset.y <= 0.055f && offset.z >= -0.055f && offset.z <= 0.045f)
                {
                    outY.Add(offset.y);
                    outZ.Add(offset.z);
                }
            }
        }

        private static void CollectClavicleHalfRadii(
            List<Vector3> worldVerts,
            Vector3 innerPoint,
            Vector3 outerPoint,
            List<float> outInnerRadii,
            List<float> outOuterRadii)
        {
            Vector3 axis = outerPoint - innerPoint;
            float len = axis.magnitude;
            if (len < 1e-4f)
            {
                return;
            }

            Vector3 dir = axis / len;
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 v = worldVerts[i];
                float t = Vector3.Dot(v - innerPoint, dir) / len;
                if (t < 0.05f || t > 1.05f)
                {
                    continue;
                }

                Vector3 closest = innerPoint + axis * Mathf.Clamp01(t);
                float r = Vector3.Distance(v, closest);
                if (r > 0.080f)
                {
                    continue;
                }

                if (t < 0.50f)
                {
                    outInnerRadii.Add(r);
                }
                else
                {
                    outOuterRadii.Add(r);
                }
            }
        }

        private static void CollectArmRadii(
            List<Vector3> worldVerts,
            Vector3 armStart,
            Vector3 armEnd,
            Vector3 torsoStart,
            Vector3 torsoEnd,
            List<float> outRadii)
        {
            Vector3 axis = armEnd - armStart;
            float len = axis.magnitude;
            if (len < 1e-4f)
            {
                return;
            }

            Vector3 dir = axis / len;
            for (int i = 0; i < worldVerts.Count; i++)
            {
                Vector3 v = worldVerts[i];
                float t = Vector3.Dot(v - armStart, dir) / len;
                if (t < 0.25f || t > 0.90f)
                {
                    continue;
                }

                Vector3 armClosest = armStart + axis * t;
                float armDist = Vector3.Distance(v, armClosest);
                if (armDist >= 0.072f)
                {
                    continue;
                }

                float torsoDist = DistanceToSegment(v, torsoStart, torsoEnd);
                if (armDist < torsoDist)
                {
                    outRadii.Add(armDist);
                }
            }
        }

        private static float DistanceToSegment(Vector3 p, Vector3 a, Vector3 b)
        {
            Vector3 ab = b - a;
            float lenSq = ab.sqrMagnitude;
            if (lenSq < 1e-8f)
            {
                return Vector3.Distance(p, a);
            }

            float t = Mathf.Clamp01(Vector3.Dot(p - a, ab) / lenSq);
            return Vector3.Distance(p, a + ab * t);
        }

        private static int ClassifyNearestPrimitiveIndex(in BodySdfRigPair rigPair, float3 worldPos)
        {
            int count = math.clamp(rigPair.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            int bestIdx = -1;
            float bestDist = float.PositiveInfinity;
            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rigPair.GetPrimitive(i);
                if (prim.Type == SdfPrimitiveType.None)
                {
                    continue;
                }

                float d = BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, prim.Curr, worldPos);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }

            return bestIdx;
        }

        private static float ComputePercentile(List<float> values, float percentile)
        {
            if (values == null || values.Count == 0)
            {
                return 0.0f;
            }

            values.Sort();
            float clamped = Mathf.Clamp01(percentile);
            float idx = clamped * (values.Count - 1);
            int lo = Mathf.FloorToInt(idx);
            int hi = Mathf.Min(lo + 1, values.Count - 1);
            return Mathf.Lerp(values[lo], values[hi], idx - lo);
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

                        // Unity の BakeMesh(mesh, true) は lossyScale を相殺してローカル単位へ戻すため、localToWorldMatrix 乗算で実ワールドメートル座標になる（二重スケールしない）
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
            if (!_hasResolvedBones && (_animator != null || GetComponentInChildren<Animator>() != null))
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
