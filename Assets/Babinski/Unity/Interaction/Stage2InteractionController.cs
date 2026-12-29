using Babinski.Physics.Character;
using Babinski.Physics.Data;
using Babinski.Physics.Interaction;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Babinski.Unity.UI;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Interaction
{
    /// <summary>
    /// 頭ドラッグモードの操作軸サブモード。
    /// </summary>
    public enum HeadDragControlMode
    {
        /// <summary>首・頭の回旋（Yaw / Pitch、Shift 併用で Bob &amp; Tilt）。</summary>
        RotateYawPitch = 0,

        /// <summary>上下左右のスウェイ振り＋ロール傾き（手動 8 の字共振誘発など）。</summary>
        BobAndTilt = 1
    }

    /// <summary>
    /// Stage 2 リアルタイム監視用の不変テレメトリスナップショット（Zero-GC）。
    /// </summary>
    public struct Stage2TelemetrySnapshot
    {
        public Stage2InteractionMode Mode;

        public bool IsGrabHolding;
        public bool AllGrabPinsSlipped;
        public int GrabSlotCount;
        public int GrabHoldingCount;
        public int GrabSlippedCount;
        public float PeakGrabTensionNewtons;
        public float MaxGrabTensionNewtons;

        public bool IsStrokeActive;
        public StrokeSphereSizePreset StrokePreset;
        public float StrokeRadiusMeters;
        public float3 StrokeSphereCenter;

        public bool IsHeadDragging;
        public float3 HeadAnglesDeg;
        public float HeadAngularSpeedDegPerSec;
        public float HeadAngularAccelDegPerSecSq;
        public bool HeadSpeedClamped;
        public bool HeadAccelClamped;
    }

    /// <summary>
    /// Stage 2「直接触って遊べる」3大インタラクション（掴み＆すり抜け・撫で／かき分け・頭ドラッグ振り）を
    /// 統合制御する Unity コントローラ（IMGUI Event ベース / New Input System 安全 / Zero-GC）。
    ///
    /// - モード切替（Observe / Grab / Stroke / HeadDrag）に応じて DebugOrbitCamera の左ドラッグ＋Shift+ホイール、
    ///   HumanoidLookAtIkController、HumanoidStandardMotionDriver と自動的に排他協調する。
    /// - PonytailSimulationRunner.LateUpdate から物理サブステップ直前に明示評価されるため 1 フレーム遅延ゼロ。
    /// </summary>
    [DefaultExecutionOrder(165)]
    public sealed class Stage2InteractionController : MonoBehaviour
    {
        private const float MinStrokeRadiusMeters = 0.015f;
        private const float MaxStrokeRadiusMeters = 0.090f;
        private const float MaxStrokeFriction = 0.85f;
        private const float MinDragPlaneRayDistanceMeters = 0.05f;
        private const float MaxDragPlaneRayDistanceMeters = 20.0f;
        private const string UnknownModeDisplayName = "不明";

        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;
        [SerializeField] private HumanoidStandardMotionDriver _humanoidMotionDriver;
        [SerializeField] private HumanoidLookAtIkController _lookAtIkController;
        [SerializeField] private DebugOrbitCamera _orbitCamera;
        [SerializeField] private Camera _targetCamera;
        [SerializeField] private KpiHudOverlay _hudOverlay;

        [Header("Interaction Mode")]
        [SerializeField] private Stage2InteractionMode _mode = Stage2InteractionMode.Observe;

        [Header("1. Grab & Tension Slip")]
        [Range(0.02f, 0.15f)]
        [SerializeField] private float _grabPickRadiusMeters = 0.065f;
        [Range(1, Stage2Input.MaxGrabPins)]
        [SerializeField] private int _grabClusterPinCount = 4;
        [Range(0.015f, 0.08f)]
        [SerializeField] private float _grabClusterRadiusMeters = 0.042f;
        [Range(0.0005f, 0.02f)]
        [SerializeField] private float _grabCompliance = 0.003f;
        [Range(0.3f, 5.0f)]
        [SerializeField] private float _grabMaxTensionNewtons = 1.5f;
        [Range(0.5f, 6.0f)]
        [SerializeField] private float _grabMaxTargetSpeedMetersPerSec = 3.8f;

        [Header("2. Stroke & Part (Invisible Dynamic Sphere)")]
        [SerializeField] private StrokeSphereSizePreset _strokeSizePreset = StrokeSphereSizePreset.Palm;
        [Range(MinStrokeRadiusMeters, MaxStrokeRadiusMeters)]
        [SerializeField] private float _strokeRadiusMeters = 0.055f;
        [Range(0.0f, MaxStrokeFriction)]
        [SerializeField] private float _strokeFriction = 0.42f;
        [Range(0.5f, 5.5f)]
        [SerializeField] private float _strokeMaxSpeedMetersPerSec = 3.2f;
        [Range(-0.25f, 0.25f)]
        [SerializeField] private float _strokeDepthOffsetMeters = 0.0f;

        [Header("3. Direct Head Drag (Clamped Angular Velocity & Accel)")]
        [SerializeField] private HeadDragControlMode _headDragControlMode = HeadDragControlMode.RotateYawPitch;
        [SerializeField] private bool _headAutoReturnOnRelease = true;
        [Range(180.0f, 720.0f)]
        [SerializeField] private float _headMaxAngularSpeedDegPerSec = 540.0f;
        [Range(1200.0f, 7500.0f)]
        [SerializeField] private float _headMaxAngularAccelDegPerSecSq = 4500.0f;
        [Range(0.15f, 0.85f)]
        [SerializeField] private float _headDragAngleSensitivity = 0.40f;
        [Range(0.0001f, 0.0012f)]
        [SerializeField] private float _headDragLinearSensitivity = 0.00045f;

        // 入力状態（IMGUI OnGUI -> LateUpdate 橋渡し）
        // 物理ドラッグ（Grab/Stroke）と頭ドラッグ（HeadDrag）のワンショット解放フラグを分離し、
        // EvaluateAndApplyHeadDragBeforePhysics と BuildStage2InputForStep の呼び出し順依存・二重消費を排除する。
        private bool _isLeftDragging;
        private Vector2 _currentGuiMousePos;
        private bool _hasGuiMousePos;
        private bool _pendingGrabPick;
        private Vector2 _pendingGrabPickPos;
        private bool _pendingStrokeBegin;
        private Vector2 _pendingStrokeBeginPos;
        private bool _pendingPhysicsDragRelease;
        private bool _pendingHeadDragRelease;

        // 1. 掴み状態
        private GrabPinCluster _grabCluster = GrabPinCluster.Empty;
        private bool _isGrabActive;
        private bool _grabReleasedBySlip;
        private Vector3 _grabPlaneNormal = Vector3.back;
        private Vector3 _grabPlanePoint = new Vector3(0.0f, 1.35f, 0.0f);

        // 2. 撫で球体状態
        private DynamicSphereMotionState _sphereMotionState = DynamicSphereMotionState.Inactive;
        private Vector3 _strokePlaneNormal = Vector3.back;
        private Vector3 _strokePlaneBasePoint = new Vector3(0.0f, 1.35f, 0.0f);

        // 3. 頭ドラッグ状態
        private HeadDragState _headDragState = HeadDragState.Zero;
        private HeadDragOutput _lastHeadDragOutput;
        private float3 _headTargetAnglesDeg;
        private float3 _headTargetLinearOffsetMeters;

        // 頭ドラッグ絶対合成用の静止基準姿勢（主経路・フォールバック経路で共通利用し、複数回適用時の累積を防止）
        private bool _hasRestPose;
        private Transform _restRootTransform;
        private Vector3 _restRootLocalPos;
        private Quaternion _restRootLocalRot = Quaternion.identity;
        private Quaternion _restSpineLocalRot = Quaternion.identity;
        private Quaternion _restChestLocalRot = Quaternion.identity;
        private Quaternion _restNeckLocalRot = Quaternion.identity;
        private Quaternion _restHeadLocalRot = Quaternion.identity;

        private Stage2Input _lastStage2Input = Stage2Input.Empty;
        private Stage2TelemetrySnapshot _telemetry;

        public Stage2InteractionMode Mode
        {
            get => _mode;
            set => SetMode(value);
        }

        public bool IsHeadDragControllingPose => _mode == Stage2InteractionMode.HeadDrag;
        public HeadDragOutput LastHeadDragOutput => _lastHeadDragOutput;
        public Stage2Input LastStage2Input => _lastStage2Input;
        public Stage2TelemetrySnapshot Telemetry => _telemetry;

        public int GrabClusterPinCount
        {
            get => _grabClusterPinCount;
            set => _grabClusterPinCount = math.clamp(value, 1, Stage2Input.MaxGrabPins);
        }

        public float GrabCompliance
        {
            get => _grabCompliance;
            set => _grabCompliance = math.clamp(value, 0.0005f, 0.02f);
        }

        public float GrabMaxTensionNewtons
        {
            get => _grabMaxTensionNewtons;
            set => _grabMaxTensionNewtons = math.clamp(value, 0.3f, 5.0f);
        }

        public StrokeSphereSizePreset StrokeSizePreset => _strokeSizePreset;

        public float StrokeRadiusMeters
        {
            get => _strokeRadiusMeters;
            set
            {
                float clamped = math.clamp(value, MinStrokeRadiusMeters, MaxStrokeRadiusMeters);
                if (math.abs(clamped - _strokeRadiusMeters) > 1e-4f)
                {
                    _strokeRadiusMeters = clamped;
                    _strokeSizePreset = StrokeSphereSizePreset.Custom;
                }
            }
        }

        public float StrokeFriction
        {
            get => _strokeFriction;
            set => _strokeFriction = math.clamp(value, 0.0f, MaxStrokeFriction);
        }

        public float StrokeDepthOffsetMeters
        {
            get => _strokeDepthOffsetMeters;
            set => _strokeDepthOffsetMeters = math.clamp(value, -0.25f, 0.25f);
        }

        public HeadDragControlMode HeadDragControl
        {
            get => _headDragControlMode;
            set => _headDragControlMode = value;
        }

        public bool HeadAutoReturnOnRelease
        {
            get => _headAutoReturnOnRelease;
            set => _headAutoReturnOnRelease = value;
        }

        public float HeadMaxAngularSpeedDegPerSec
        {
            get => _headMaxAngularSpeedDegPerSec;
            set => _headMaxAngularSpeedDegPerSec = math.clamp(value, 180.0f, 720.0f);
        }

        public float HeadMaxAngularAccelDegPerSecSq
        {
            get => _headMaxAngularAccelDegPerSecSq;
            set => _headMaxAngularAccelDegPerSecSq = math.clamp(value, 1200.0f, 7500.0f);
        }

        public void Configure(
            PonytailSimulationRunner runner,
            Hs2CharacterRigBinding rigBinding = null,
            HumanoidStandardMotionDriver humanoidMotionDriver = null,
            HumanoidLookAtIkController lookAtIkController = null,
            DebugOrbitCamera orbitCamera = null,
            Camera targetCamera = null,
            KpiHudOverlay hudOverlay = null)
        {
            _runner = runner;
            if (rigBinding != null)
            {
                if (_rigBinding != rigBinding)
                {
                    _hasRestPose = false;
                }

                _rigBinding = rigBinding;
            }

            if (humanoidMotionDriver != null) _humanoidMotionDriver = humanoidMotionDriver;
            if (lookAtIkController != null) _lookAtIkController = lookAtIkController;
            if (orbitCamera != null) _orbitCamera = orbitCamera;
            if (targetCamera != null) _targetCamera = targetCamera;
            if (hudOverlay != null) _hudOverlay = hudOverlay;

            SyncStrokePresetParameters();
            CaptureRestPoseIfNeeded();
            SyncExclusivityFlags();
        }

        /// <summary>
        /// インタラクションモードを切り替え、カメラ・LookAt IK・標準プリセットとの排他制御を同期する。
        /// </summary>
        public void SetMode(Stage2InteractionMode nextMode)
        {
            if (_mode == nextMode)
            {
                SyncExclusivityFlags();
                return;
            }

            Stage2InteractionMode prevMode = _mode;
            CancelActiveDragInteractions();

            if (prevMode == Stage2InteractionMode.HeadDrag)
            {
                ResetHeadDragPose(restoreHumanoidRestPose: true);
            }

            _mode = nextMode;

            if (_mode == Stage2InteractionMode.HeadDrag)
            {
                // プリセットや LookAt IK の途中姿勢を基準姿勢として誤記録しないよう、先にニュートラルへ戻してから基準姿勢を確保する
                if (_humanoidMotionDriver != null)
                {
                    _humanoidMotionDriver.ResetToRestPose();
                }

                if (_lookAtIkController != null)
                {
                    _lookAtIkController.ResetLookAt();
                }

                CaptureRestPoseIfNeeded();
                ResetHeadDragPose(restoreHumanoidRestPose: true);
            }

            SyncExclusivityFlags();
            RefreshNonPhysicsTelemetry();
        }

        /// <summary>
        /// 撫で球体サイズを「指」または「手のひら」プリセットへ切り替える。
        /// </summary>
        public void SetStrokeSizePreset(StrokeSphereSizePreset preset)
        {
            _strokeSizePreset = preset;
            SyncStrokePresetParameters();
        }

        /// <summary>
        /// 頭ドラッグ姿勢をニュートラル中央へ滑らかに戻す（immediate=true でボーン姿勢も含めて即時リセット）。
        /// </summary>
        public void CenterHeadDrag(bool immediate = false)
        {
            _headTargetAnglesDeg = float3.zero;
            _headTargetLinearOffsetMeters = float3.zero;
            if (immediate)
            {
                ResetHeadDragPose(restoreHumanoidRestPose: true);
            }
        }

        /// <summary>
        /// シミュレーションリセット時にすべての掴み・撫で・頭ドラッグ状態および保留中入力フラグ群を明示的に初期化する。
        /// </summary>
        public void ResetInteractionState()
        {
            ClearPendingInputFlags();
            CancelActiveDragInteractions();
            ResetHeadDragPose(restoreHumanoidRestPose: false);
            _lastStage2Input = Stage2Input.Empty;
            SyncExclusivityFlags();
            RefreshNonPhysicsTelemetry();
        }

        /// <summary>
        /// PonytailSimulationRunner.LateUpdate の物理サブステップ直前に呼び出され、
        /// HeadDrag モード時の頭部姿勢（角速度・角加速度クランプ済み）をボーンへ確定する。
        /// </summary>
        public void EvaluateAndApplyHeadDragBeforePhysics(float simDt)
        {
            SyncExclusivityFlags();

            if (_mode != Stage2InteractionMode.HeadDrag)
            {
                return;
            }

            if (_pendingHeadDragRelease)
            {
                _isLeftDragging = false;
                _pendingHeadDragRelease = false;
            }

            HeadDragConfig cfg = BuildHeadDragConfig();
            HeadDragInput input = new HeadDragInput
            {
                TargetAnglesDeg = _headTargetAnglesDeg,
                TargetLinearOffsetMeters = _headTargetLinearOffsetMeters,
                IsDragging = _isLeftDragging,
                AutoReturnOnRelease = _headAutoReturnOnRelease
            };

            _lastHeadDragOutput = HeadDragSolver.Step(ref _headDragState, input, simDt, cfg);

            // 自動復帰中は内部ターゲットも現在姿勢へ同期させ、次回の掴み直しで急ジャンプしないようにする
            if (!_isLeftDragging && _headAutoReturnOnRelease)
            {
                _headTargetAnglesDeg = _headDragState.AnglesDeg;
                _headTargetLinearOffsetMeters = _headDragState.LinearOffsetMeters;
            }

            ApplyHeadDragToHumanoidRig(_lastHeadDragOutput);
            UpdateHeadTelemetry(_lastHeadDragOutput);
        }

        /// <summary>
        /// 物理サブステップ直前に呼び出し、現在フレームの GrabPin / DynamicSphere を詰めた Stage2Input を生成する（Zero-GC）。
        /// </summary>
        public Stage2Input BuildStage2InputForStep(
            float simDt,
            PonytailState state,
            in BodySdfRigPair bodySdfRigPair)
        {
            SyncExclusivityFlags();

            // 物理ドラッグ（Grab/Stroke）専用の解放フラグのみを消費し、HeadDrag 側の入力・解放状態へは一切干渉しない
            if (_pendingPhysicsDragRelease)
            {
                CancelPhysicsDragInteractionsOnly();
                _pendingPhysicsDragRelease = false;
            }

            Stage2Input input = Stage2Input.Empty;
            Camera cam = ResolveCamera();

            if (_mode == Stage2InteractionMode.Grab && state != null && state.IsCreated)
            {
                UpdateGrabInput(simDt, state, cam, ref input);
            }
            else if (_mode == Stage2InteractionMode.Stroke && state != null && state.IsCreated)
            {
                UpdateStrokeInput(simDt, state, bodySdfRigPair, cam, ref input);
            }
            else
            {
                _pendingGrabPick = false;
                _pendingStrokeBegin = false;
                _isGrabActive = false;
                DynamicSphereDriver.End(ref _sphereMotionState);
            }

            _lastStage2Input = input;
            RefreshNonPhysicsTelemetry();
            return input;
        }

        /// <summary>
        /// 物理サブステップ直後に呼び出し、XPBD 累積ラグランジュ乗数から算出された実張力とすり抜け状態を反映する。
        /// 責務分担:
        /// - 物理層（Stage2Constraints）: 複数ピンのうち一部のみすり抜けた間は Active=true を維持しつつ、
        ///   すり抜け済みスロット（GrabPinSlipped[p]!=0）を個別スキップし、Active=false を受けるとフラグをクリアする。
        /// - コントローラ層（本クラス）: 全ピンがすり抜けた時点（holding == 0）で直ちに _isGrabActive = false として
        ///   以降の Active=true 再送を停止し、再把持・再すり抜けチャタリングを防ぐ（再掴みは次回の新規クリックで開始）。
        /// </summary>
        public void SyncPostStepTelemetry(PonytailState state)
        {
            if (state == null || !state.IsCreated || !_isGrabActive || !_grabCluster.HasSelection)
            {
                _telemetry.IsGrabHolding = false;
                _telemetry.AllGrabPinsSlipped = _grabReleasedBySlip && _isLeftDragging;
                _telemetry.GrabSlotCount = _grabReleasedBySlip && _isLeftDragging ? _telemetry.GrabSlotCount : 0;
                _telemetry.GrabHoldingCount = 0;
                _telemetry.GrabSlippedCount = _grabReleasedBySlip && _isLeftDragging ? _telemetry.GrabSlippedCount : 0;
                _telemetry.PeakGrabTensionNewtons = 0.0f;
                _telemetry.MaxGrabTensionNewtons = _grabMaxTensionNewtons;
                return;
            }

            int count = math.clamp(_grabCluster.Count, 0, Stage2Input.MaxGrabPins);
            int holding = 0;
            int slipped = 0;
            float peakTension = 0.0f;

            for (int p = 0; p < count; p++)
            {
                float t = state.GrabPinTensionsNewtons[p];
                if (math.isfinite(t))
                {
                    peakTension = math.max(peakTension, t);
                }

                if (state.GrabPinSlipped[p] != 0)
                {
                    slipped++;
                }
                else
                {
                    holding++;
                }
            }

            bool allSlipped = count > 0 && holding == 0;
            _telemetry.GrabSlotCount = count;
            _telemetry.GrabHoldingCount = holding;
            _telemetry.GrabSlippedCount = slipped;
            _telemetry.PeakGrabTensionNewtons = peakTension;
            _telemetry.MaxGrabTensionNewtons = _grabMaxTensionNewtons;
            _telemetry.IsGrabHolding = holding > 0;
            _telemetry.AllGrabPinsSlipped = allSlipped;

            if (allSlipped)
            {
                // 全ピンすり抜け確定: 次フレーム以降の Active=true 再送を止め、物理側のすり抜け状態をクリーンに解放させる
                _isGrabActive = false;
                _grabReleasedBySlip = true;
                _grabCluster = GrabPinCluster.Empty;
            }
        }

        /// <summary>
        /// モード表示名を定数文字列で返す（未定義 enum 値を含め完全 Zero-GC）。
        /// </summary>
        public static string GetModeDisplayName(Stage2InteractionMode mode)
        {
            switch (mode)
            {
                case Stage2InteractionMode.Observe: return "観察";
                case Stage2InteractionMode.Grab: return "掴む";
                case Stage2InteractionMode.Stroke: return "撫でる";
                case Stage2InteractionMode.HeadDrag: return "頭を振る";
                default: return UnknownModeDisplayName;
            }
        }

        private void Awake()
        {
            if (_runner == null) _runner = GetComponent<PonytailSimulationRunner>();
            if (_rigBinding == null) _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            if (_humanoidMotionDriver == null) _humanoidMotionDriver = GetComponent<HumanoidStandardMotionDriver>();
            if (_lookAtIkController == null) _lookAtIkController = GetComponent<HumanoidLookAtIkController>();
            if (_hudOverlay == null) _hudOverlay = GetComponent<KpiHudOverlay>();
            if (_targetCamera == null) _targetCamera = Camera.main;
            if (_orbitCamera == null && _targetCamera != null) _orbitCamera = _targetCamera.GetComponent<DebugOrbitCamera>();

            SyncStrokePresetParameters();
            CaptureRestPoseIfNeeded();
            SyncExclusivityFlags();
        }

        private void OnValidate()
        {
            SyncStrokePresetParameters();
        }

        private void OnDisable()
        {
            CancelActiveDragInteractions();
            if (_orbitCamera != null) _orbitCamera.ExternalSuppressLeftDragOrbit = false;
            if (_lookAtIkController != null) _lookAtIkController.ExternalSuppression = false;
            if (_humanoidMotionDriver != null) _humanoidMotionDriver.ExternalSuppression = false;
        }

        private void OnGUI()
        {
            Event e = Event.current;
            if (e == null || _mode == Stage2InteractionMode.Observe)
            {
                return;
            }

            bool overHud = _hudOverlay != null && _hudOverlay.IsPointerOverHud(e.mousePosition);

            // 撫でモード時は Shift + マウスホイールでドラッグ面奥行きを微調整（通常ホイールはカメラズームを維持）
            if (_mode == Stage2InteractionMode.Stroke && e.type == EventType.ScrollWheel && e.shift && !overHud)
            {
                _strokeDepthOffsetMeters = math.clamp(_strokeDepthOffsetMeters - e.delta.y * 0.015f, -0.25f, 0.25f);
                e.Use();
                return;
            }

            if (e.type == EventType.MouseDown && e.button == 0)
            {
                if (overHud)
                {
                    return;
                }

                _isLeftDragging = true;
                _currentGuiMousePos = e.mousePosition;
                _hasGuiMousePos = true;
                _pendingPhysicsDragRelease = false;
                _pendingHeadDragRelease = false;

                if (_mode == Stage2InteractionMode.Grab)
                {
                    _pendingGrabPick = true;
                    _pendingGrabPickPos = e.mousePosition;
                }
                else if (_mode == Stage2InteractionMode.Stroke)
                {
                    _pendingStrokeBegin = true;
                    _pendingStrokeBeginPos = e.mousePosition;
                }
                else if (_mode == Stage2InteractionMode.HeadDrag)
                {
                    // 現在のクランプ済み姿勢からドラッグを開始しジャンプを防ぐ
                    _headTargetAnglesDeg = _headDragState.AnglesDeg;
                    _headTargetLinearOffsetMeters = _headDragState.LinearOffsetMeters;
                }

                e.Use();
            }
            else if (e.type == EventType.MouseDrag && e.button == 0 && _isLeftDragging)
            {
                _currentGuiMousePos = e.mousePosition;
                _hasGuiMousePos = true;

                if (_mode == Stage2InteractionMode.HeadDrag)
                {
                    AccumulateHeadDragInput(e.delta, e.shift);
                }

                e.Use();
            }
            else if ((e.type == EventType.MouseUp && e.button == 0) || e.type == EventType.MouseLeaveWindow)
            {
                if (_isLeftDragging)
                {
                    _isLeftDragging = false;
                    if (_mode == Stage2InteractionMode.HeadDrag)
                    {
                        _pendingHeadDragRelease = true;
                    }
                    else
                    {
                        _pendingPhysicsDragRelease = true;
                    }

                    if (e.type == EventType.MouseUp)
                    {
                        e.Use();
                    }
                }
            }
        }

        private void UpdateGrabInput(float simDt, PonytailState state, Camera cam, ref Stage2Input input)
        {
            if (cam == null)
            {
                return;
            }

            if (_pendingGrabPick)
            {
                _pendingGrabPick = false;
                Ray ray = ScreenRayFromGuiPos(cam, _pendingGrabPickPos);
                GrabPickHit hit = Stage2RayPicker.PickClosestNode(
                    state,
                    ToFloat3(ray.origin),
                    ToFloat3(ray.direction),
                    _grabPickRadiusMeters);

                if (hit.Valid)
                {
                    state.ClearGrabPinSlipFlags();
                    _grabReleasedBySlip = false;
                    _grabCluster = Stage2RayPicker.BuildPinchCluster(
                        state,
                        hit,
                        _grabClusterPinCount,
                        _grabClusterRadiusMeters);
                    _grabPlaneNormal = -cam.transform.forward;
                    _grabPlanePoint = ToVec3(hit.NodeWorldPos);
                    _isGrabActive = _grabCluster.HasSelection;
                }
                else
                {
                    _grabReleasedBySlip = false;
                    _grabCluster = GrabPinCluster.Empty;
                    _isGrabActive = false;
                }
            }

            if (!_isGrabActive || !_grabCluster.HasSelection)
            {
                // 未把持または全ピンすり抜け後は全スロット Active=false の空入力を送る
                _grabCluster.WriteToStage2Input(
                    ref input,
                    _grabCompliance,
                    _grabMaxTensionNewtons,
                    active: false);
                return;
            }

            float3 desiredAnchor = _grabCluster.AnchorWorldPos;
            if (_hasGuiMousePos && TryProjectGuiPointToPlane(cam, _currentGuiMousePos, _grabPlaneNormal, _grabPlanePoint, out Vector3 hitPoint))
            {
                desiredAnchor = ToFloat3(hitPoint);
            }

            _grabCluster.PrevAnchorWorldPos = _grabCluster.AnchorWorldPos;
            _grabCluster.AnchorWorldPos = Stage2RayPicker.StepGrabAnchor(
                _grabCluster.AnchorWorldPos,
                desiredAnchor,
                simDt,
                _grabMaxTargetSpeedMetersPerSec);

            _grabCluster.WriteToStage2Input(
                ref input,
                _grabCompliance,
                _grabMaxTensionNewtons,
                active: true);
        }

        private void UpdateStrokeInput(
            float simDt,
            PonytailState state,
            in BodySdfRigPair bodySdfRigPair,
            Camera cam,
            ref Stage2Input input)
        {
            if (cam == null)
            {
                return;
            }

            DynamicSphereMotionConfig cfg = BuildStrokeSphereConfig();

            if (_pendingStrokeBegin)
            {
                _pendingStrokeBegin = false;
                Ray ray = ScreenRayFromGuiPos(cam, _pendingStrokeBeginPos);
                GrabPickHit nearHit = Stage2RayPicker.PickClosestNode(
                    state,
                    ToFloat3(ray.origin),
                    ToFloat3(ray.direction),
                    maxPickRadiusMeters: 0.18f);

                float3 fallbackTie = _runner != null
                    ? _runner.CurrentMotionSample.TieFrame.Position
                    : new float3(0.0f, 1.35f, 0.0f);
                float3 anchorPos = nearHit.Valid
                    ? nearHit.NodeWorldPos
                    : Stage2RayPicker.ComputeBundleCentroid(state, fallbackTie);

                _strokePlaneNormal = -cam.transform.forward;
                _strokePlaneBasePoint = ToVec3(anchorPos);

                Vector3 effectivePlanePoint = _strokePlaneBasePoint + cam.transform.forward * _strokeDepthOffsetMeters;
                float3 startWorldPos = anchorPos;
                if (TryProjectGuiPointToPlane(cam, _pendingStrokeBeginPos, _strokePlaneNormal, effectivePlanePoint, out Vector3 worldPt))
                {
                    startWorldPos = ToFloat3(worldPt);
                }

                DynamicSphereDriver.Begin(ref _sphereMotionState, startWorldPos, cfg, bodySdfRigPair);
            }

            if (!_isLeftDragging || !_sphereMotionState.IsActive)
            {
                DynamicSphereDriver.End(ref _sphereMotionState);
                return;
            }

            Vector3 planePoint = _strokePlaneBasePoint + cam.transform.forward * _strokeDepthOffsetMeters;
            float3 targetWorldPos = _sphereMotionState.CurrCenter;
            if (_hasGuiMousePos && TryProjectGuiPointToPlane(cam, _currentGuiMousePos, _strokePlaneNormal, planePoint, out Vector3 draggedPt))
            {
                targetWorldPos = ToFloat3(draggedPt);
            }

            DynamicSphereInput sphereInput = DynamicSphereDriver.Step(
                ref _sphereMotionState,
                targetWorldPos,
                simDt,
                cfg,
                bodySdfRigPair);

            input.SetDynamicSphere(0, sphereInput);
        }

        private void AccumulateHeadDragInput(Vector2 guiDelta, bool shiftHeld)
        {
            HeadDragConfig cfg = BuildHeadDragConfig();
            Camera cam = ResolveCamera();

            // 視線方向と素体正面の内積で前側／後側からのドラッグ感（Pitch・Roll 符号）を自然整合させる
            float frontSign = 1.0f;
            Vector3 chestForward = Vector3.forward;
            Quaternion invChestRot = Quaternion.identity;

            if (_rigBinding != null && _rigBinding.IsBound)
            {
                Transform chestRef = _rigBinding.UpperChestBone != null
                    ? _rigBinding.UpperChestBone
                    : (_rigBinding.ChestBone != null ? _rigBinding.ChestBone : _rigBinding.transform);
                chestForward = chestRef.forward;
                invChestRot = Quaternion.Inverse(chestRef.rotation);
            }

            if (cam != null)
            {
                frontSign = Vector3.Dot(cam.transform.forward, chestForward) >= 0.0f ? -1.0f : 1.0f;
            }

            bool bobTiltMode = _headDragControlMode == HeadDragControlMode.BobAndTilt || shiftHeld;
            if (!bobTiltMode)
            {
                // 画面上の可視頭部を手で掴んで回す直感符号:
                // 右ドラッグ(+dx) -> -Yaw（正面からは顔が右へ、背後からは後頭部が右へ）
                // 下ドラッグ(+dy) -> 正面からは +Pitch（うつむき）、背後からは -Pitch（顎上げ）
                float dYaw = -guiDelta.x * _headDragAngleSensitivity;
                float dPitch = frontSign * guiDelta.y * _headDragAngleSensitivity;

                _headTargetAnglesDeg.y = math.clamp(_headTargetAnglesDeg.y + dYaw, -cfg.MaxYawDegrees, cfg.MaxYawDegrees);
                _headTargetAnglesDeg.x = math.clamp(_headTargetAnglesDeg.x + dPitch, -cfg.MaxPitchUpDegrees, cfg.MaxPitchDownDegrees);
            }
            else
            {
                // ロール傾き＋上下左右のスウェイ振り（手動 8 の字共振や肩振り実験向け）
                float dRoll = frontSign * guiDelta.x * (_headDragAngleSensitivity * 0.65f);
                _headTargetAnglesDeg.z = math.clamp(_headTargetAnglesDeg.z + dRoll, -cfg.MaxRollDegrees, cfg.MaxRollDegrees);

                Vector3 worldDrag = cam != null
                    ? (cam.transform.right * guiDelta.x - cam.transform.up * guiDelta.y) * _headDragLinearSensitivity
                    : new Vector3(guiDelta.x, -guiDelta.y, 0.0f) * _headDragLinearSensitivity;

                Vector3 localDrag = invChestRot * worldDrag;
                float3 nextOffset = _headTargetLinearOffsetMeters + new float3(localDrag.x, localDrag.y, localDrag.z);
                float maxLen = cfg.MaxLinearOffsetMeters;
                float lenSq = math.lengthsq(nextOffset);
                if (maxLen <= 1e-6f)
                {
                    nextOffset = float3.zero;
                }
                else if (lenSq > maxLen * maxLen)
                {
                    nextOffset *= maxLen * math.rsqrt(lenSq);
                }

                _headTargetLinearOffsetMeters = nextOffset;
            }
        }

        private void ApplyHeadDragToHumanoidRig(in HeadDragOutput output)
        {
            if (_rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            // 主経路（HumanoidStandardMotionDriver 有無を問わず）すべてを「静止基準姿勢 × 絶対デルタ」の絶対合成に統一する。
            // EvaluateAndApplyHeadDragBeforePhysics が同一フレーム内やサブステップ毎に繰り返し呼ばれても
            // デルタが累積（rest * delta^N）せず、常に冪等な姿勢適用を保証する。
            CaptureRestPoseIfNeeded();

            HumanoidMotionPoseDelta delta = output.HumanoidDelta;
            Vector3 rootOffset = ToVec3(delta.RootPositionOffset);
            Quaternion chestDelta = ToUnityQuat(delta.ChestRotationDelta);
            Quaternion neckDelta = ToUnityQuat(delta.NeckRotationDelta);
            Quaternion headDelta = ToUnityQuat(delta.HeadRotationDelta);

            if (_restRootTransform != null)
            {
                _restRootTransform.localPosition = _restRootLocalPos + rootOffset;
                _restRootTransform.localRotation = _restRootLocalRot;
            }

            if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot;
            if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot * chestDelta;
            if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot * neckDelta;
            if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot * headDelta;
        }

        private void CaptureRestPoseIfNeeded()
        {
            if (_hasRestPose || _rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            _restRootTransform = _rigBinding.TargetAnimator != null
                ? _rigBinding.TargetAnimator.transform
                : _rigBinding.transform;

            if (_restRootTransform != null)
            {
                _restRootLocalPos = _restRootTransform.localPosition;
                _restRootLocalRot = _restRootTransform.localRotation;
            }

            if (_rigBinding.SpineBone != null) _restSpineLocalRot = _rigBinding.SpineBone.localRotation;
            if (_rigBinding.ChestBone != null) _restChestLocalRot = _rigBinding.ChestBone.localRotation;
            if (_rigBinding.NeckBone != null) _restNeckLocalRot = _rigBinding.NeckBone.localRotation;
            if (_rigBinding.HeadBone != null) _restHeadLocalRot = _rigBinding.HeadBone.localRotation;
            _hasRestPose = true;
        }

        private void ResetHeadDragPose(bool restoreHumanoidRestPose)
        {
            _headDragState = HeadDragState.Zero;
            _headTargetAnglesDeg = float3.zero;
            _headTargetLinearOffsetMeters = float3.zero;
            _lastHeadDragOutput = HeadDragSolver.BuildOutput(_headDragState, BuildHeadDragConfig());

            if (restoreHumanoidRestPose)
            {
                if (_hasRestPose && _rigBinding != null && _rigBinding.IsBound)
                {
                    if (_restRootTransform != null)
                    {
                        _restRootTransform.localPosition = _restRootLocalPos;
                        _restRootTransform.localRotation = _restRootLocalRot;
                    }

                    if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot;
                    if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot;
                    if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot;
                    if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot;
                }
                else if (_humanoidMotionDriver != null)
                {
                    _humanoidMotionDriver.ResetToRestPose();
                }
            }

            UpdateHeadTelemetry(_lastHeadDragOutput);
        }

        private void ClearPendingInputFlags()
        {
            _isLeftDragging = false;
            _pendingGrabPick = false;
            _pendingStrokeBegin = false;
            _pendingPhysicsDragRelease = false;
            _pendingHeadDragRelease = false;
        }

        private void CancelPhysicsDragInteractionsOnly()
        {
            if (_mode != Stage2InteractionMode.HeadDrag)
            {
                _isLeftDragging = false;
            }

            _pendingGrabPick = false;
            _pendingStrokeBegin = false;
            _isGrabActive = false;
            _grabReleasedBySlip = false;
            _grabCluster = GrabPinCluster.Empty;
            DynamicSphereDriver.End(ref _sphereMotionState);
        }

        private void CancelActiveDragInteractions()
        {
            ClearPendingInputFlags();
            _isGrabActive = false;
            _grabReleasedBySlip = false;
            _grabCluster = GrabPinCluster.Empty;
            DynamicSphereDriver.End(ref _sphereMotionState);
        }

        private void SyncStrokePresetParameters()
        {
            if (_strokeSizePreset == StrokeSphereSizePreset.Finger || _strokeSizePreset == StrokeSphereSizePreset.Palm)
            {
                _strokeRadiusMeters = DynamicSphereDriver.GetPresetRadiusMeters(_strokeSizePreset);
                _strokeFriction = DynamicSphereDriver.GetPresetFriction(_strokeSizePreset);
            }
            else
            {
                _strokeRadiusMeters = math.clamp(_strokeRadiusMeters, MinStrokeRadiusMeters, MaxStrokeRadiusMeters);
                _strokeFriction = math.clamp(_strokeFriction, 0.0f, MaxStrokeFriction);
            }
        }

        private void SyncExclusivityFlags()
        {
            bool nonObserve = _mode != Stage2InteractionMode.Observe;
            bool headDragMode = _mode == Stage2InteractionMode.HeadDrag;

            if (_orbitCamera != null)
            {
                // Observe 以外のモード中は左ドラッグオービットおよび Shift+ホイール（Stroke 奥行き調整用）を譲歩させる
                _orbitCamera.ExternalSuppressLeftDragOrbit = nonObserve;
            }

            if (_lookAtIkController != null)
            {
                _lookAtIkController.ExternalSuppression = headDragMode;
            }

            if (_humanoidMotionDriver != null)
            {
                _humanoidMotionDriver.ExternalSuppression = headDragMode;
            }
        }

        private void RefreshNonPhysicsTelemetry()
        {
            _telemetry.Mode = _mode;
            _telemetry.IsStrokeActive = _sphereMotionState.IsActive;
            _telemetry.StrokePreset = _strokeSizePreset;
            _telemetry.StrokeRadiusMeters = _strokeRadiusMeters;
            _telemetry.StrokeSphereCenter = _sphereMotionState.CurrCenter;
            _telemetry.IsHeadDragging = _mode == Stage2InteractionMode.HeadDrag && _isLeftDragging;
            _telemetry.MaxGrabTensionNewtons = _grabMaxTensionNewtons;
        }

        private void UpdateHeadTelemetry(in HeadDragOutput output)
        {
            _telemetry.IsHeadDragging = _mode == Stage2InteractionMode.HeadDrag && _isLeftDragging;
            _telemetry.HeadAnglesDeg = output.AnglesDeg;
            _telemetry.HeadAngularSpeedDegPerSec = output.AngularSpeedDegPerSec;
            _telemetry.HeadAngularAccelDegPerSecSq = output.AngularAccelDegPerSecSq;
            _telemetry.HeadSpeedClamped = output.WasAngularSpeedClamped;
            _telemetry.HeadAccelClamped = output.WasAngularAccelClamped;
        }

        private DynamicSphereMotionConfig BuildStrokeSphereConfig()
        {
            DynamicSphereMotionConfig cfg = _strokeSizePreset == StrokeSphereSizePreset.Finger
                ? DynamicSphereMotionConfig.Finger
                : DynamicSphereMotionConfig.Palm;

            cfg.RadiusMeters = _strokeRadiusMeters;
            cfg.Friction = _strokeFriction;
            cfg.MaxSpeedMetersPerSec = _strokeMaxSpeedMetersPerSec;
            return cfg.Sanitized();
        }

        private HeadDragConfig BuildHeadDragConfig()
        {
            HeadDragConfig cfg = HeadDragConfig.Default;
            cfg.MaxAngularSpeedDegPerSec = _headMaxAngularSpeedDegPerSec;
            cfg.MaxAngularAccelDegPerSecSq = _headMaxAngularAccelDegPerSecSq;
            return cfg.Sanitized();
        }

        private Camera ResolveCamera()
        {
            if (_targetCamera != null)
            {
                return _targetCamera;
            }

            _targetCamera = Camera.main;
            return _targetCamera;
        }

        private static Ray ScreenRayFromGuiPos(Camera cam, Vector2 guiMousePos)
        {
            // IMGUI は左上原点、Camera.ScreenPointToRay は左下原点のため Y を反転する
            Vector3 screenPos = new Vector3(guiMousePos.x, Screen.height - guiMousePos.y, 0.0f);
            return cam.ScreenPointToRay(screenPos);
        }

        private static bool TryProjectGuiPointToPlane(
            Camera cam,
            Vector2 guiMousePos,
            Vector3 planeNormal,
            Vector3 planePoint,
            out Vector3 worldPoint)
        {
            Ray ray = ScreenRayFromGuiPos(cam, guiMousePos);
            Plane plane = new Plane(planeNormal, planePoint);
            if (plane.Raycast(ray, out float enter) &&
                enter > MinDragPlaneRayDistanceMeters &&
                enter < MaxDragPlaneRayDistanceMeters)
            {
                worldPoint = ray.GetPoint(enter);
                return true;
            }

            worldPoint = planePoint;
            return false;
        }

        private static float3 ToFloat3(Vector3 v) => new float3(v.x, v.y, v.z);
        private static Vector3 ToVec3(float3 v) => new Vector3(v.x, v.y, v.z);

        private static Quaternion ToUnityQuat(quaternion q)
        {
            quaternion n = math.normalizesafe(q);
            return new Quaternion(n.value.x, n.value.y, n.value.z, n.value.w);
        }
    }
}
