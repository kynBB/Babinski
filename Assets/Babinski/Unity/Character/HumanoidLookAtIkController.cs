using Babinski.Physics.Character;
using Babinski.Unity.Harness;
using Babinski.Unity.UI;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// Humanoid 素体上でマウス追従 LookAt IK（目線 -> 頭 -> 首の自然な連動）を
    /// LateUpdate の物理サブステップ直前に評価・適用するコントローラ。
    ///
    /// - IMGUI Event 経由でマウス座標を取得するため New Input System 専用環境でも例外を発生させない。
    /// - PonytailSimulationRunner がアクティブな構成では Runner.LateUpdate から明示順序
    ///   （StandardMotion -> LookAt IK -> TieFrame/SDF 取得 -> Physics）で呼び出され、
    ///   単独フォールバック LateUpdate は無効化されるため 1 フレーム遅延や順序破壊が発生しない。
    /// </summary>
    [DefaultExecutionOrder(210)]
    public sealed class HumanoidLookAtIkController : MonoBehaviour
    {
        [Header("References")]
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;
        [SerializeField] private HumanoidStandardMotionDriver _humanoidMotionDriver;
        [SerializeField] private PonytailSimulationRunner _simulationRunner;
        [SerializeField] private Camera _targetCamera;
        [SerializeField] private KpiHudOverlay _hudOverlay;
        [SerializeField] private DebugOrbitCamera _orbitCamera;
        [SerializeField] private Transform _overrideLookTarget;

        [Header("LookAt IK Controls")]
        [SerializeField] private bool _lookAtEnabled = true;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _blendWeight = 1.0f;
        [Range(0.5f, 6.0f)]
        [SerializeField] private float _gazePlaneDistanceMeters = 1.8f;
        [Tooltip("標準テスト動作（Idle 以外）の実行中は LookAt を自動抑止し、プリセット動作と競合させない。")]
        [SerializeField] private bool _yieldDuringActiveMotionPreset = true;
        [SerializeField] private bool _ignoreMouseWhileOrbitDragging = true;

        [Header("Anatomical Coordination (Eye -> Head -> Neck)")]
        [Range(0.0f, 45.0f)]
        [SerializeField] private float _maxNeckYawDegrees = 28.0f;
        [Range(0.0f, 65.0f)]
        [SerializeField] private float _maxHeadYawDegrees = 46.0f;
        [Range(0.0f, 35.0f)]
        [SerializeField] private float _maxEyeYawDegrees = 26.0f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _neckShare = 0.35f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _headShare = 0.65f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _eyeLeadWeight = 0.95f;
        [Range(2.0f, 40.0f)]
        [SerializeField] private float _eyeResponsiveness = 26.0f;
        [Range(2.0f, 25.0f)]
        [SerializeField] private float _headResponsiveness = 11.0f;
        [Range(2.0f, 20.0f)]
        [SerializeField] private float _neckResponsiveness = 7.5f;

        private Transform _leftEyeBone;
        private Transform _rightEyeBone;
        private bool _hasCapturedRestPose;
        private bool _hasResolvedEyeBones;
        private Animator _resolvedEyeAnimator;
        private Quaternion _restNeckLocalRot = Quaternion.identity;
        private Quaternion _restHeadLocalRot = Quaternion.identity;
        private Quaternion _restLeftEyeLocalRot = Quaternion.identity;
        private Quaternion _restRightEyeLocalRot = Quaternion.identity;

        private LookAtIkState _ikState = LookAtIkState.Zero;
        private LookAtIkOutput _lastOutput;
        private Vector2 _lastValidGuiMousePos;
        private bool _hasValidMouseSample;
        private bool _isPointerDraggingCamera;
        private int _activeOrbitDragButton = -1;
        private bool _externalSuppression;
        private int _lastEvaluatedFrame = -1;

        public bool LookAtEnabled
        {
            get => _lookAtEnabled;
            set => _lookAtEnabled = value;
        }

        public float BlendWeight
        {
            get => _blendWeight;
            set => _blendWeight = math.clamp(value, 0.0f, 1.0f);
        }

        /// <summary>
        /// 外部モード（Phase 4 の頭ドラッグ等）から LookAt IK を一時的に排他抑止するためのフック。
        /// </summary>
        public bool ExternalSuppression
        {
            get => _externalSuppression;
            set => _externalSuppression = value;
        }

        public LookAtIkOutput LastOutput => _lastOutput;
        public bool HasBoundRig => _rigBinding != null && _rigBinding.IsBound;
        public bool HasCapturedRestPose => _hasCapturedRestPose;
        public bool HasResolvedEyeBones => _hasResolvedEyeBones;
        public Transform LeftEyeBone => _leftEyeBone;
        public Transform RightEyeBone => _rightEyeBone;
        public bool IsEffectivelyActive => ComputeEffectiveWeight() > 1e-4f;

        public void SetSimulationRunner(PonytailSimulationRunner runner)
        {
            _simulationRunner = runner;
        }

        public void SetHumanoidMotionDriver(HumanoidStandardMotionDriver humanoidMotionDriver)
        {
            _humanoidMotionDriver = humanoidMotionDriver;
        }

        public void Configure(
            Hs2CharacterRigBinding rigBinding,
            HumanoidStandardMotionDriver humanoidMotionDriver = null,
            Camera targetCamera = null,
            KpiHudOverlay hudOverlay = null,
            DebugOrbitCamera orbitCamera = null,
            PonytailSimulationRunner simulationRunner = null)
        {
            bool rigChanged = rigBinding != _rigBinding;
            _rigBinding = rigBinding;
            if (humanoidMotionDriver != null)
            {
                _humanoidMotionDriver = humanoidMotionDriver;
            }

            if (targetCamera != null)
            {
                _targetCamera = targetCamera;
            }

            if (hudOverlay != null)
            {
                _hudOverlay = hudOverlay;
            }

            if (orbitCamera != null)
            {
                _orbitCamera = orbitCamera;
            }
            else if (_orbitCamera == null && _targetCamera != null)
            {
                _orbitCamera = _targetCamera.GetComponent<DebugOrbitCamera>();
            }

            if (simulationRunner != null)
            {
                _simulationRunner = simulationRunner;
            }

            if (rigChanged)
            {
                _hasCapturedRestPose = false;
                _hasResolvedEyeBones = false;
                _resolvedEyeAnimator = null;
                _leftEyeBone = null;
                _rightEyeBone = null;
                _restLeftEyeLocalRot = Quaternion.identity;
                _restRightEyeLocalRot = Quaternion.identity;
            }

            ResolveEyeBones();
        }

        public void ResetLookAt()
        {
            _ikState = LookAtIkState.Zero;
            _lastOutput = default;
            _lastEvaluatedFrame = -1;
            if (_hasCapturedRestPose && !IsBasePoseDrivenExternally())
            {
                if (_rigBinding != null)
                {
                    if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot;
                    if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot;
                }

                if (_leftEyeBone != null) _leftEyeBone.localRotation = _restLeftEyeLocalRot;
                if (_rightEyeBone != null) _rightEyeBone.localRotation = _restRightEyeLocalRot;
            }
        }

        /// <summary>
        /// LateUpdate の物理サブステップ直前に呼び出し、目線 -> 頭 -> 首の LookAt IK 姿勢をボーンへ確定する。
        /// </summary>
        public void EvaluateAndApplyBeforePhysics(float deltaTime, bool forceApply = false)
        {
            if (_rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            int frame = Time.frameCount;
            if (!forceApply && _lastEvaluatedFrame == frame)
            {
                return;
            }

            if (!_hasCapturedRestPose ||
                !_hasResolvedEyeBones ||
                _resolvedEyeAnimator != _rigBinding.TargetAnimator)
            {
                ResolveEyeBones();
                if (!_hasCapturedRestPose)
                {
                    return;
                }
            }

            float effectiveWeight = ComputeEffectiveWeight();
            float3 targetDirBodyLocal = ComputeTargetDirectionBodyLocal();

            LookAtIkConfig config = BuildIkConfig();
            _lastOutput = LookAtIkSolver.Step(ref _ikState, targetDirBodyLocal, deltaTime, config, effectiveWeight);

            ApplyOutputToBones(_lastOutput, applyEyeRotation: effectiveWeight > 1e-4f);
            _lastEvaluatedFrame = frame;
        }

        private void Awake()
        {
            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }

            if (_humanoidMotionDriver == null)
            {
                _humanoidMotionDriver = GetComponent<HumanoidStandardMotionDriver>();
            }

            if (_simulationRunner == null)
            {
                _simulationRunner = GetComponent<PonytailSimulationRunner>();
            }

            if (_targetCamera == null)
            {
                _targetCamera = Camera.main;
            }

            if (_orbitCamera == null && _targetCamera != null)
            {
                _orbitCamera = _targetCamera.GetComponent<DebugOrbitCamera>();
            }

            ResolveEyeBones();
        }

        private void OnGUI()
        {
            Event e = Event.current;
            if (e == null)
            {
                return;
            }

            // オービット操作対象ボタン（右ボタン、および AllowLeftDragOrbit 有効時の左ボタン）のみをカメラドラッグ抑止対象にする
            bool isOrbitButton = e.button == 1 || (e.button == 0 && _orbitCamera != null && _orbitCamera.AllowLeftDragOrbit);
            if (e.type == EventType.MouseDown && isOrbitButton)
            {
                bool overHud = _hudOverlay != null && _hudOverlay.IsPointerOverHud(e.mousePosition);
                if (!overHud)
                {
                    _isPointerDraggingCamera = true;
                    _activeOrbitDragButton = e.button;
                }
            }
            else if (e.type == EventType.MouseUp && e.button == _activeOrbitDragButton)
            {
                _isPointerDraggingCamera = false;
                _activeOrbitDragButton = -1;
            }

            if (e.type == EventType.MouseMove || (e.type == EventType.Repaint && _hasValidMouseSample))
            {
                bool overHud = _hudOverlay != null && _hudOverlay.IsPointerOverHud(e.mousePosition);
                if (!overHud && (!_ignoreMouseWhileOrbitDragging || !_isPointerDraggingCamera))
                {
                    _lastValidGuiMousePos = e.mousePosition;
                    _hasValidMouseSample = true;
                }
            }
        }

        private void LateUpdate()
        {
            // PonytailSimulationRunner が存在する構成では Runner 側の明示順序
            // （StandardMotion -> LookAt IK -> TieFrame/SDF -> Physics）へ一本化し、フォールバックを実行しない。
            if (_simulationRunner != null && _simulationRunner.isActiveAndEnabled)
            {
                return;
            }

            EvaluateAndApplyBeforePhysics(Time.deltaTime);
        }

        private float ComputeEffectiveWeight()
        {
            if (!_lookAtEnabled || _externalSuppression)
            {
                return 0.0f;
            }

            if (_yieldDuringActiveMotionPreset &&
                _humanoidMotionDriver != null &&
                _humanoidMotionDriver.IsActiveNonIdlePreset)
            {
                return 0.0f;
            }

            return math.saturate(_blendWeight);
        }

        private float3 ComputeTargetDirectionBodyLocal()
        {
            Transform chestRef = _rigBinding.UpperChestBone != null
                ? _rigBinding.UpperChestBone
                : (_rigBinding.ChestBone != null ? _rigBinding.ChestBone : _rigBinding.transform);
            Transform headBone = _rigBinding.HeadBone != null ? _rigBinding.HeadBone : chestRef;

            Vector3 headCenterW = headBone.TransformPoint(new Vector3(
                _rigBinding.FitProfile.HeadLocalCenter.x,
                _rigBinding.FitProfile.HeadLocalCenter.y,
                _rigBinding.FitProfile.HeadLocalCenter.z));

            Vector3 targetWorldPos;
            if (_overrideLookTarget != null)
            {
                targetWorldPos = _overrideLookTarget.position;
            }
            else if (_hasValidMouseSample)
            {
                Camera cam = _targetCamera != null ? _targetCamera : Camera.main;
                if (cam == null)
                {
                    return new float3(0.0f, 0.0f, 1.0f);
                }

                // IMGUI は左上原点、Camera.ScreenPointToRay は左下原点のため Y 反転
                Vector3 screenPos = new Vector3(
                    _lastValidGuiMousePos.x,
                    Screen.height - _lastValidGuiMousePos.y,
                    0.0f);
                Ray ray = cam.ScreenPointToRay(screenPos);

                // キャラクター頭部の前方 _gazePlaneDistanceMeters にある視線面へレイを交差させる
                Vector3 bodyForward = chestRef.forward;
                Vector3 planeAnchor = headCenterW + bodyForward * math.max(0.5f, _gazePlaneDistanceMeters);
                Plane gazePlane = new Plane(-bodyForward, planeAnchor);

                if (gazePlane.Raycast(ray, out float enter) && enter > 0.05f && enter < 25.0f)
                {
                    targetWorldPos = ray.GetPoint(enter);
                }
                else
                {
                    float fallbackDist = Vector3.Distance(cam.transform.position, headCenterW) + _gazePlaneDistanceMeters;
                    targetWorldPos = ray.GetPoint(math.clamp(fallbackDist, 0.5f, 8.0f));
                }
            }
            else
            {
                return new float3(0.0f, 0.0f, 1.0f);
            }

            Vector3 dirWorld = targetWorldPos - headCenterW;
            if (dirWorld.sqrMagnitude < 1e-6f)
            {
                return new float3(0.0f, 0.0f, 1.0f);
            }

            Vector3 dirLocal = Quaternion.Inverse(chestRef.rotation) * dirWorld.normalized;
            return new float3(dirLocal.x, dirLocal.y, dirLocal.z);
        }

        private void ApplyOutputToBones(in LookAtIkOutput output, bool applyEyeRotation)
        {
            bool basePoseDrivenExternally = IsBasePoseDrivenExternally();

            if (_rigBinding.NeckBone != null)
            {
                Quaternion baseNeck = basePoseDrivenExternally ? _rigBinding.NeckBone.localRotation : _restNeckLocalRot;
                _rigBinding.NeckBone.localRotation = baseNeck * ToUnityQuat(output.NeckLocalDelta);
            }

            if (_rigBinding.HeadBone != null)
            {
                Quaternion baseHead = basePoseDrivenExternally ? _rigBinding.HeadBone.localRotation : _restHeadLocalRot;
                _rigBinding.HeadBone.localRotation = baseHead * ToUnityQuat(output.HeadLocalDelta);
            }

            // effectiveWeight == 0（抑止時）は外部駆動中なら目ボーンへ書き込まず外部アニメを保護し、
            // 外部駆動が無い構成では前回の IK 回転が残らないよう静止基準姿勢へ戻す。
            if (applyEyeRotation)
            {
                if (_leftEyeBone != null)
                {
                    Quaternion baseLeftEye = basePoseDrivenExternally ? _leftEyeBone.localRotation : _restLeftEyeLocalRot;
                    _leftEyeBone.localRotation = baseLeftEye * ToUnityQuat(output.LeftEyeLocalDelta);
                }

                if (_rightEyeBone != null)
                {
                    Quaternion baseRightEye = basePoseDrivenExternally ? _rightEyeBone.localRotation : _restRightEyeLocalRot;
                    _rightEyeBone.localRotation = baseRightEye * ToUnityQuat(output.RightEyeLocalDelta);
                }
            }
            else if (!basePoseDrivenExternally)
            {
                if (_leftEyeBone != null) _leftEyeBone.localRotation = _restLeftEyeLocalRot;
                if (_rightEyeBone != null) _rightEyeBone.localRotation = _restRightEyeLocalRot;
            }
        }

        private bool IsBasePoseDrivenExternally()
        {
            bool hasMotionDriver = _humanoidMotionDriver != null && _humanoidMotionDriver.enabled;
            bool hasAnimatorController = _rigBinding != null &&
                                         _rigBinding.TargetAnimator != null &&
                                         _rigBinding.TargetAnimator.isActiveAndEnabled &&
                                         _rigBinding.TargetAnimator.runtimeAnimatorController != null;
            return hasMotionDriver || hasAnimatorController;
        }

        private void ResolveEyeBones()
        {
            if (_rigBinding == null)
            {
                return;
            }

            // 1. 首・頭の静止基準姿勢は Humanoid 目ボーン解決とは独立して初回のみ記録する（IK 適用後の再取得・ドリフト防止）
            if (!_hasCapturedRestPose && (_rigBinding.NeckBone != null || _rigBinding.HeadBone != null))
            {
                if (_rigBinding.NeckBone != null) _restNeckLocalRot = _rigBinding.NeckBone.localRotation;
                if (_rigBinding.HeadBone != null) _restHeadLocalRot = _rigBinding.HeadBone.localRotation;
                _hasCapturedRestPose = true;
            }

            // 2. 目ボーンの解決フラグは首・頭 rest 取得フラグから分離し、
            //    初回に TargetAnimator が null / 非 Humanoid だった場合でも後から Humanoid 構成になった際に再解決できるようにする。
            Animator targetAnimator = _rigBinding.TargetAnimator;
            if (targetAnimator == null || !targetAnimator.isHuman)
            {
                if (_hasResolvedEyeBones || _resolvedEyeAnimator != null)
                {
                    _hasResolvedEyeBones = false;
                    _resolvedEyeAnimator = null;
                    _leftEyeBone = null;
                    _rightEyeBone = null;
                    _restLeftEyeLocalRot = Quaternion.identity;
                    _restRightEyeLocalRot = Quaternion.identity;
                }

                return;
            }

            if (_hasResolvedEyeBones && _resolvedEyeAnimator == targetAnimator)
            {
                return;
            }

            _leftEyeBone = targetAnimator.GetBoneTransform(HumanBodyBones.LeftEye);
            _rightEyeBone = targetAnimator.GetBoneTransform(HumanBodyBones.RightEye);
            _restLeftEyeLocalRot = _leftEyeBone != null ? _leftEyeBone.localRotation : Quaternion.identity;
            _restRightEyeLocalRot = _rightEyeBone != null ? _rightEyeBone.localRotation : Quaternion.identity;
            _resolvedEyeAnimator = targetAnimator;
            _hasResolvedEyeBones = true;
        }

        private LookAtIkConfig BuildIkConfig()
        {
            LookAtIkConfig cfg = LookAtIkConfig.Default;
            cfg.MaxNeckYawDegrees = _maxNeckYawDegrees;
            cfg.MaxHeadYawDegrees = _maxHeadYawDegrees;
            cfg.MaxEyeYawDegrees = _maxEyeYawDegrees;
            cfg.NeckShareOfGaze = _neckShare;
            cfg.HeadShareOfGaze = _headShare;
            cfg.EyeLeadWeight = _eyeLeadWeight;
            cfg.EyeResponsiveness = _eyeResponsiveness;
            cfg.HeadResponsiveness = _headResponsiveness;
            cfg.NeckResponsiveness = _neckResponsiveness;
            return cfg;
        }

        private static Quaternion ToUnityQuat(quaternion q)
        {
            quaternion n = math.normalizesafe(q);
            return new Quaternion(n.value.x, n.value.y, n.value.z, n.value.w);
        }
    }
}
