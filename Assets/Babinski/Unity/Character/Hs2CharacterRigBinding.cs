using System;
using System.Collections.Generic;
using Babinski.Physics.Character;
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
        private static readonly string[] LegacyHairNameTokens =
        {
            "o_hair",
            "ct_hair",
            "hair_f",
            "hair_b",
            "hair_s",
            "hair_o",
            "ponytail",
            "twintail",
            "bangs",
            "ahoge"
        };

        [Header("Humanoid Target (Imported under Assets/LocalAssets/)")]
        [SerializeField] private Animator _animator;
        [SerializeField] private bool _autoFitSdfOnBind = true;
        [SerializeField] private bool _autoDisableLegacyHairRenderers = true;

        [Header("SI Unit Scale Guard (m / kg / s)")]
        [SerializeField] private bool _rejectSimulationOnScaleError = true;
        [Range(0.25f, 0.55f)]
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

        private bool _isBound;
        private int _detectedLegacyHairRendererCount;
        private SiUnitValidationReport _lastScaleReport;
        private BodySdfFitProfile _cachedFitProfile = BodySdfFitProfile.DefaultHs2;
        private Renderer[] _bodyRenderers = Array.Empty<Renderer>();

        public Animator TargetAnimator => _animator;
        public bool IsBound => _isBound;
        public bool IsScaleValid => _lastScaleReport.IsValid;
        public bool RejectSimulationOnScaleError => _rejectSimulationOnScaleError;
        public bool IsReadyForSimulation => _isBound && (!_rejectSimulationOnScaleError || _lastScaleReport.IsValid);
        public SiUnitValidationReport LastScaleReport => _lastScaleReport;
        public int DetectedLegacyHairRendererCount => _detectedLegacyHairRendererCount;
        public Renderer[] BodyRenderers => _bodyRenderers;

        public Transform HipsBone => _hips;
        public Transform SpineBone => _spine;
        public Transform ChestBone => _chest;
        public Transform UpperChestBone => _upperChest;
        public Transform NeckBone => _neck;
        public Transform HeadBone => _head;
        public Transform LeftShoulderBone => _leftShoulder;
        public Transform RightShoulderBone => _rightShoulder;
        public Transform LeftUpperArmBone => _leftUpperArm;
        public Transform RightUpperArmBone => _rightUpperArm;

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
            set => _expectedPonytailLengthMeters = math.clamp(value, 0.20f, 0.65f);
        }

        public void Configure(Animator animator)
        {
            _animator = animator;
            BindAndValidate();
        }

        /// <summary>
        /// Animator の Humanoid ボーンを解決し、元髪チェック・SI 単位系検証・SDF 初期フィッティングを実行する。
        /// </summary>
        public bool BindAndValidate()
        {
            SyncFitProfileFromInspector();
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
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski HS2 Binding] Required Humanoid upper-body bones (Hips/Spine/Chest/Neck/Head/LeftUpperArm/RightUpperArm) are missing."
                };
                Debug.LogError(_lastScaleReport.SummaryMessage, this);
                return false;
            }

            InspectAndFilterRenderers();
            _isBound = true;

            SiUnitValidationReport report = ValidateSiScale(_expectedPonytailLengthMeters);
            if (!report.IsValid)
            {
                Debug.LogError(report.SummaryMessage, this);
                return false;
            }

            if (_autoFitSdfOnBind)
            {
                AutoFitSdfFromCurrentPose();
            }

            Debug.Log(report.SummaryMessage, this);
            return true;
        }

        /// <summary>
        /// 現在のボーン姿勢とバウンディング高さから SI 単位系検証を実行する。
        /// </summary>
        public SiUnitValidationReport ValidateSiScale(float ponytailLengthMeters)
        {
            if (!_isBound)
            {
                _lastScaleReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = "[Babinski SI Guard] Cannot validate scale before Humanoid rig is bound."
                };
                return _lastScaleReport;
            }

            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            float boundsHeight = MeasureCharacterBoundsHeight();
            float headHeight = EstimateHeadHeight(boundsHeight);
            CharacterScaleMetrics metrics = BodySdfBoneRigBuilder.MeasureCharacterScaleMetrics(
                pose,
                boundsHeight,
                headHeight,
                ponytailLengthMeters);

            _lastScaleReport = SiUnitScaleGuard.Validate(metrics);
            return _lastScaleReport;
        }

        /// <summary>
        /// 現在の Humanoid ボーン間隔から 8〜10 プリミティブ SDF 寸法を自動推定して Inspector 値へ反映する。
        /// </summary>
        public void AutoFitSdfFromCurrentPose()
        {
            if (!_isBound)
            {
                return;
            }

            HumanoidBonePoseSnapshot pose = CapturePoseSnapshot();
            BodySdfFitProfile fitted = BodySdfBoneRigBuilder.AutoFitProfileFromPose(
                pose,
                _smoothMinK,
                _includeUpperBackScapula,
                _includePelvisHip);

            ApplyFitProfileToInspector(fitted);
        }

        /// <summary>
        /// 現フレームの上半身ボーン姿勢スナップショットを取得する（Zero-GC）。
        /// </summary>
        public HumanoidBonePoseSnapshot CapturePoseSnapshot()
        {
            if (!_isBound)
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
        /// レンダラ名が HS2 等の元髪メッシュらしいかを判定する（髪抜きチェック用）。
        /// </summary>
        public static bool IsLikelyLegacyHairName(string objectName)
        {
            if (string.IsNullOrEmpty(objectName))
            {
                return false;
            }

            string lower = objectName.ToLowerInvariant();
            if (lower.Contains("eyelash") || lower.Contains("eyebrow") || lower.Contains("mayuge") || lower.Contains("matsuge"))
            {
                return false;
            }

            for (int i = 0; i < LegacyHairNameTokens.Length; i++)
            {
                if (lower.Contains(LegacyHairNameTokens[i]))
                {
                    return true;
                }
            }

            return lower == "hair" || lower.StartsWith("hair_") || lower.EndsWith("_hair");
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

                if (IsLikelyLegacyHairName(r.name))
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
