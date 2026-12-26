using System.Diagnostics;
using Babinski.Physics.Character;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Interaction;
using Babinski.Physics.Solver;
using Babinski.Unity.Character;
using Babinski.Unity.Interaction;
using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Harness
{
    /// <summary>
    /// リアルタイム KPI HUD 向けの不変スナップショット。
    /// </summary>
    public struct RuntimeKpiSnapshot
    {
        public float SmoothedFps;
        public float PhysicsStepMilliseconds;
        public int LastSubstepCount;
        public float MaxLengthErrorRatio;
        public float EstimatedNaturalPeriodSeconds;
        public double TotalSimulatedTime;
        public bool IsAllFinite;
        public int RodCount;
        public int SegmentsPerRod;
    }

    /// <summary>
    /// LateUpdate ベースの 1 フレーム遅延ゼロ物理同期ブリッジ。
    /// FixedUpdate には置かず、Animator / IK / StandardMotionDriver 姿勢確定直後に
    /// 前フレーム -> 現フレームの TieFrame・BodySDF をサブステップ補間しながら実行する。
    /// </summary>
    [DefaultExecutionOrder(200)]
    public sealed class PonytailSimulationRunner : MonoBehaviour
    {
        private const int PeriodHistoryCapacity = 360;
        private const float PeriodSampleInterval = 1.0f / 60.0f;
        private const float SingleFrameStepDt = 1.0f / 60.0f;
        private const float ReferenceLengthMeters = 0.40f;

        [Header("References")]
        [SerializeField] private StandardMotionDriver _motionDriver;
        [SerializeField] private Hs2CharacterRigBinding _characterRigBinding;
        [SerializeField] private HumanoidStandardMotionDriver _humanoidMotionDriver;
        [SerializeField] private HumanoidLookAtIkController _lookAtIkController;
        [SerializeField] private Stage2InteractionController _stage2Controller;
        [SerializeField] private Transform _externalTieTransform;

        [Header("Topology (Rebuilt on Reset)")]
        [Range(1, 24)]
        [SerializeField] private int _rodCount = 16;
        [Range(8, 32)]
        [SerializeField] private int _segmentsPerRod = 20;

        [Header("Hair Profile (SI Units)")]
        [Range(0.20f, 0.65f)]
        [SerializeField] private float _lengthMeters = 0.40f;
        [Range(0.03f, 0.25f)]
        [SerializeField] private float _totalMassKg = 0.090f;
        [SerializeField] private bool _scaleMassWithLength = true;
        [Range(0.2f, 3.0f)]
        [SerializeField] private float _stiffnessScale = 1.0f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _wetness = 0.0f;
        [Range(0.005f, 0.025f)]
        [SerializeField] private float _tieDiskRadiusMeters = 0.0111f;

        [Header("Collision & Wind")]
        [SerializeField] private bool _enableBodySdf = true;
        [SerializeField] private bool _applyHs2ShoulderTuningOnRigBind = true;
        [Range(0.0f, 1.2f)]
        [SerializeField] private float _bodyStaticFriction = 0.48f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _bodyDynamicFriction = 0.28f;
        [Range(0.0f, 0.01f)]
        [SerializeField] private float _bodySurfaceClearanceMeters = 0.002f;
        [SerializeField] private bool _enableSegmentMidpointSdfProjection = true;
        [Range(0.0f, 12.0f)]
        [SerializeField] private float _windSpeedMetersPerSec = 0.0f;
        [Range(-180.0f, 180.0f)]
        [SerializeField] private float _windAzimuthDegrees = 90.0f;
        [Range(0.0f, 4.0f)]
        [SerializeField] private float _windTurbulenceAmplitude = 0.0f;
        [Range(0.2f, 4.0f)]
        [SerializeField] private float _windTurbulenceFrequency = 1.2f;

        [Header("Playback Control")]
        [Range(0.05f, 1.0f)]
        [SerializeField] private float _timeScale = 1.0f;
        [SerializeField] private bool _isPaused = false;

        private PonytailSolver _solver;
        private MotionFrameSample _prevMotionSample;
        private MotionFrameSample _currMotionSample;
        private HumanoidBonePoseSnapshot _prevBonePose;
        private HumanoidBonePoseSnapshot _currBonePose;
        private bool _hasBonePoseSnapshot;
        private bool _loggedScaleGuardBlock;
        private BodySdfRigPair _lastBodySdfRigPair;
        private WindField _lastWindField;
        private Stage2Input _lastStage2Input;
        private float _motionTime;
        private bool _hasInitializedPose;

        private float _gustRemainingSeconds;
        private float _gustDurationSeconds;
        private float _gustPeakBoostMetersPerSec;

        private int _pendingFrameSteps;
        private int _pendingSingleSubsteps;
        private bool _pendingFigureEightPerturbation;

        // リアルタイム KPI 計測用（Zero-GC）
        private readonly Stopwatch _stepStopwatch = new Stopwatch();
        private readonly float[] _tipLateralHistory = new float[PeriodHistoryCapacity];
        private int _historyHead;
        private int _historyCount;
        private float _historySampleAccumulator;
        private float _smoothedFrameDt = 1.0f / 60.0f;
        private RuntimeKpiSnapshot _latestKpi;

        public PonytailSolver Solver => _solver;
        public PonytailState State => _solver != null && !_solver.IsDisposed ? _solver.State : null;
        public StandardMotionDriver MotionDriver => _motionDriver;
        public Hs2CharacterRigBinding CharacterRigBinding => _characterRigBinding;
        public HumanoidStandardMotionDriver HumanoidMotionDriver => _humanoidMotionDriver;
        public HumanoidLookAtIkController LookAtIkController => _lookAtIkController;
        public Stage2InteractionController Stage2Controller => _stage2Controller;
        public bool IsUsingCharacterRig => _characterRigBinding != null && _characterRigBinding.IsBound;
        public MotionPreset ActiveMotionPreset
        {
            get
            {
                if (IsUsingCharacterRig && _humanoidMotionDriver != null)
                {
                    return _humanoidMotionDriver.Preset;
                }

                return _motionDriver != null ? _motionDriver.Preset : MotionPreset.Idle;
            }
        }
        public MotionFrameSample CurrentMotionSample => _currMotionSample;
        public BodySdfRigPair LastBodySdfRigPair => _lastBodySdfRigPair;
        public WindField LastWindField => _lastWindField;
        public Stage2Input LastStage2Input => _lastStage2Input;
        public RuntimeKpiSnapshot LatestKpi => _latestKpi;
        public bool IsGustActive => _gustRemainingSeconds > 0.0f;

        public int RodCount => _rodCount;
        public int SegmentsPerRod => _segmentsPerRod;

        public float LengthMeters
        {
            get => _lengthMeters;
            set
            {
                float clamped = math.clamp(value, 0.20f, 0.65f);
                if (math.abs(clamped - _lengthMeters) > 1e-5f)
                {
                    _lengthMeters = clamped;
                    ApplyRuntimeProfile();
                }
            }
        }

        public float StiffnessScale
        {
            get => _stiffnessScale;
            set
            {
                float clamped = math.clamp(value, 0.2f, 3.0f);
                if (math.abs(clamped - _stiffnessScale) > 1e-5f)
                {
                    _stiffnessScale = clamped;
                    ApplyRuntimeProfile();
                }
            }
        }

        public float Wetness
        {
            get => _wetness;
            set
            {
                float clamped = math.clamp(value, 0.0f, 1.0f);
                if (math.abs(clamped - _wetness) > 1e-5f)
                {
                    _wetness = clamped;
                    ApplyRuntimeProfile();
                }
            }
        }

        public float TieDiskRadiusMeters
        {
            get => _tieDiskRadiusMeters;
            set
            {
                float clamped = math.clamp(value, 0.005f, 0.025f);
                if (math.abs(clamped - _tieDiskRadiusMeters) > 1e-4f)
                {
                    _tieDiskRadiusMeters = clamped;
                    ApplyRuntimeProfile();
                }
            }
        }

        public bool EnableBodySdf
        {
            get => _enableBodySdf;
            set => _enableBodySdf = value;
        }

        public float BodyStaticFriction
        {
            get => _bodyStaticFriction;
            set
            {
                float clamped = math.clamp(value, 0.0f, 1.2f);
                if (math.abs(clamped - _bodyStaticFriction) > 1e-4f)
                {
                    _bodyStaticFriction = clamped;
                    _bodyDynamicFriction = math.min(_bodyDynamicFriction, _bodyStaticFriction);
                    ApplyRuntimeSolverConfig();
                }
            }
        }

        public float BodyDynamicFriction
        {
            get => _bodyDynamicFriction;
            set
            {
                float clamped = math.clamp(value, 0.0f, _bodyStaticFriction);
                if (math.abs(clamped - _bodyDynamicFriction) > 1e-4f)
                {
                    _bodyDynamicFriction = clamped;
                    ApplyRuntimeSolverConfig();
                }
            }
        }

        public float BodySurfaceClearanceMeters
        {
            get => _bodySurfaceClearanceMeters;
            set
            {
                float clamped = math.clamp(value, 0.0f, 0.01f);
                if (math.abs(clamped - _bodySurfaceClearanceMeters) > 1e-5f)
                {
                    _bodySurfaceClearanceMeters = clamped;
                    ApplyRuntimeSolverConfig();
                }
            }
        }

        public bool EnableSegmentMidpointSdfProjection
        {
            get => _enableSegmentMidpointSdfProjection;
            set
            {
                if (_enableSegmentMidpointSdfProjection != value)
                {
                    _enableSegmentMidpointSdfProjection = value;
                    ApplyRuntimeSolverConfig();
                }
            }
        }

        public float BodySmoothMinK
        {
            get
            {
                if (IsUsingCharacterRig)
                {
                    return _characterRigBinding.SmoothMinK;
                }

                return _motionDriver != null ? _motionDriver.SmoothMinK : 0.03f;
            }
            set
            {
                float clamped = math.clamp(value, 0.0f, 0.08f);
                if (_characterRigBinding != null)
                {
                    _characterRigBinding.SmoothMinK = clamped;
                }

                if (_motionDriver != null)
                {
                    _motionDriver.SmoothMinK = clamped;
                }
            }
        }

        public void ApplyHs2ShoulderCollisionTuning()
        {
            BodyCollisionTuningProfile tuned = BodyCollisionTuningProfile.Hs2ShoulderTuned;
            _bodyStaticFriction = tuned.BodyStaticFriction;
            _bodyDynamicFriction = tuned.BodyDynamicFriction;
            _bodySurfaceClearanceMeters = tuned.BodySurfaceClearanceMeters;
            _enableSegmentMidpointSdfProjection = tuned.EnableSegmentMidpointSdfProjection;
            BodySmoothMinK = tuned.SmoothMinK;
            ApplyRuntimeSolverConfig();
        }

        public float WindSpeedMetersPerSec
        {
            get => _windSpeedMetersPerSec;
            set => _windSpeedMetersPerSec = math.clamp(value, 0.0f, 12.0f);
        }

        public float WindAzimuthDegrees
        {
            get => _windAzimuthDegrees;
            set => _windAzimuthDegrees = math.clamp(value, -180.0f, 180.0f);
        }

        public float WindTurbulenceAmplitude
        {
            get => _windTurbulenceAmplitude;
            set => _windTurbulenceAmplitude = math.clamp(value, 0.0f, 4.0f);
        }

        public float WindTurbulenceFrequency
        {
            get => _windTurbulenceFrequency;
            set => _windTurbulenceFrequency = math.clamp(value, 0.2f, 4.0f);
        }

        public float TieElevationDegrees
        {
            get
            {
                if (_characterRigBinding != null && _characterRigBinding.IsBound)
                {
                    return _characterRigBinding.TieElevationDegrees;
                }

                return _motionDriver != null ? _motionDriver.TieElevationDegrees : 22.0f;
            }
            set
            {
                float clamped = math.clamp(value, -25.0f, 50.0f);
                if (_characterRigBinding != null)
                {
                    _characterRigBinding.TieElevationDegrees = clamped;
                }

                if (_motionDriver != null)
                {
                    _motionDriver.TieElevationDegrees = clamped;
                }
            }
        }

        /// <summary>
        /// 現在の風向へ一時的な滑らかガスト（突風パルス）を WindField へ注入する（Zero-GC）。
        /// </summary>
        public void TriggerWindGust(float peakBoostMetersPerSec = 4.5f, float durationSeconds = 0.90f)
        {
            _gustPeakBoostMetersPerSec = math.clamp(peakBoostMetersPerSec, 0.5f, 12.0f);
            _gustDurationSeconds = math.clamp(durationSeconds, 0.15f, 4.0f);
            _gustRemainingSeconds = _gustDurationSeconds;
        }

        /// <summary>風速・乱流・進行中ガストをすべて無風状態へ戻す。</summary>
        public void ClearWind()
        {
            _windSpeedMetersPerSec = 0.0f;
            _windTurbulenceAmplitude = 0.0f;
            _gustRemainingSeconds = 0.0f;
            _lastWindField = WindField.Calm;
        }

        public float TimeScale
        {
            get => _timeScale;
            set => _timeScale = math.clamp(value, 0.05f, 1.0f);
        }

        public bool IsPaused
        {
            get => _isPaused;
            set => _isPaused = value;
        }

        public void SetMotionDriver(StandardMotionDriver driver)
        {
            _motionDriver = driver;
        }

        public void SetCharacterRigBinding(Hs2CharacterRigBinding binding)
        {
            _characterRigBinding = binding;
            _hasBonePoseSnapshot = false;
            _loggedScaleGuardBlock = false;
            if (_applyHs2ShoulderTuningOnRigBind && binding != null && binding.IsBound)
            {
                ApplyHs2ShoulderCollisionTuning();
            }
        }

        public void SetHumanoidControllers(
            HumanoidStandardMotionDriver humanoidMotionDriver,
            HumanoidLookAtIkController lookAtIkController)
        {
            _humanoidMotionDriver = humanoidMotionDriver;
            _lookAtIkController = lookAtIkController;
        }

        public void SetStage2Controller(Stage2InteractionController controller)
        {
            _stage2Controller = controller;
        }

        public void SelectMotionPreset(MotionPreset preset, bool resetSimulation = true)
        {
            if (preset != MotionPreset.Idle &&
                _stage2Controller != null &&
                _stage2Controller.Mode == Stage2InteractionMode.HeadDrag)
            {
                _stage2Controller.SetMode(Stage2InteractionMode.Observe);
            }

            if (_motionDriver != null)
            {
                _motionDriver.Preset = preset;
            }

            if (_humanoidMotionDriver != null)
            {
                _humanoidMotionDriver.Preset = preset;
            }

            if (resetSimulation)
            {
                ResetSimulation(applyFigureEightPerturbation: preset == MotionPreset.FigureEightJogging);
            }
            else if (preset == MotionPreset.FigureEightJogging)
            {
                _pendingFigureEightPerturbation = true;
            }
        }

        public void RequestSingleFrameStep()
        {
            _isPaused = true;
            _pendingFrameSteps++;
        }

        public void RequestSingleSubstep()
        {
            _isPaused = true;
            _pendingSingleSubsteps++;
        }

        public void ResetSimulation(bool applyFigureEightPerturbation = false)
        {
            EnsureSolverCreated();

            _motionTime = 0.0f;
            _gustRemainingSeconds = 0.0f;
            _lastWindField = WindField.Calm;
            _lastStage2Input = Stage2Input.Empty;
            _pendingFrameSteps = 0;
            _pendingSingleSubsteps = 0;
            _historyHead = 0;
            _historyCount = 0;
            _historySampleAccumulator = 0.0f;

            if (_stage2Controller != null)
            {
                _stage2Controller.ResetInteractionState();
            }

            if (_humanoidMotionDriver != null)
            {
                _humanoidMotionDriver.ResetToRestPose();
                _humanoidMotionDriver.EvaluateAndApplyBeforePhysics(0.0f, forceApply: true);
            }

            if (_lookAtIkController != null)
            {
                _lookAtIkController.ResetLookAt();
            }

            _currMotionSample = EvaluateCurrentPose(0.0f, captureFreshBonePose: true);
            _prevMotionSample = _currMotionSample;
            if (_hasBonePoseSnapshot)
            {
                _prevBonePose = _currBonePose;
            }

            _lastBodySdfRigPair = BuildBodySdfRigPair(_prevMotionSample, _currMotionSample);

            _solver.UpdateConfig(BuildSolverConfig());
            _solver.UpdateProfile(BuildHairProfile(), _currMotionSample.TieFrame);
            _solver.Reset(_currMotionSample.TieFrame);
            _hasInitializedPose = true;

            // 8の字パラメトリック共振プリセット開始時は重力静定後の 1mm 微小横摂動を予約する
            _pendingFigureEightPerturbation = applyFigureEightPerturbation ||
                                              ActiveMotionPreset == MotionPreset.FigureEightJogging;

            UpdateKpiSnapshot(0.0f, 0);
        }

        private void Awake()
        {
            if (_motionDriver == null)
            {
                _motionDriver = GetComponent<StandardMotionDriver>();
            }

            if (_characterRigBinding == null)
            {
                _characterRigBinding = GetComponent<Hs2CharacterRigBinding>();
            }

            if (_humanoidMotionDriver == null)
            {
                _humanoidMotionDriver = GetComponent<HumanoidStandardMotionDriver>();
            }

            if (_lookAtIkController == null)
            {
                _lookAtIkController = GetComponent<HumanoidLookAtIkController>();
            }

            if (_stage2Controller == null)
            {
                _stage2Controller = GetComponent<Stage2InteractionController>();
            }

            EnsureSolverCreated();
        }

        private void Start()
        {
            if (!_hasInitializedPose)
            {
                ResetSimulation();
            }
        }

        private void OnValidate()
        {
            _bodyStaticFriction = math.clamp(_bodyStaticFriction, 0.0f, 1.2f);
            _bodyDynamicFriction = math.clamp(_bodyDynamicFriction, 0.0f, _bodyStaticFriction);
            _bodySurfaceClearanceMeters = math.clamp(_bodySurfaceClearanceMeters, 0.0f, 0.01f);

            if (Application.isPlaying && _solver != null && !_solver.IsDisposed)
            {
                ApplyRuntimeProfile();
                ApplyRuntimeSolverConfig();
            }
        }

        private void LateUpdate()
        {
            EnsureSolverCreated();
            if (!_hasInitializedPose)
            {
                ResetSimulation();
            }

            float rawUnscaledDt = Time.unscaledDeltaTime;
            if (rawUnscaledDt > 1e-5f && rawUnscaledDt < 0.5f)
            {
                _smoothedFrameDt = math.lerp(_smoothedFrameDt, rawUnscaledDt, 0.1f);
            }

            if (_characterRigBinding != null && _characterRigBinding.IsBound && !_characterRigBinding.IsReadyForSimulation)
            {
                if (!_loggedScaleGuardBlock)
                {
                    _loggedScaleGuardBlock = true;
                    Debug.LogError(
                        $"[Babinski Runner] Simulation halted by SI unit scale guard: {_characterRigBinding.LastScaleReport.SummaryMessage}",
                        this);
                }

                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            _loggedScaleGuardBlock = false;

            bool runSingleSubstep = _pendingSingleSubsteps > 0;
            bool runSingleFrame = !runSingleSubstep && _pendingFrameSteps > 0;

            if (_isPaused && !runSingleSubstep && !runSingleFrame)
            {
                // 一時停止中でも結び目高さスライダー変更時にベース髪・ヘアゴム・ガイドロッド根元が破綻なく連動するように更新
                PrepareHumanoidPoseBeforePhysics(_motionTime, 0.0f);
                MotionFrameSample prevPaused = _currMotionSample;
                _currMotionSample = EvaluateCurrentPose(_motionTime, captureFreshBonePose: true);
                if (_hasBonePoseSnapshot)
                {
                    _prevBonePose = _currBonePose;
                }

                if (math.distancesq(prevPaused.TieFrame.Position, _currMotionSample.TieFrame.Position) > 1e-8f)
                {
                    RigidShiftRodsToMatchTieFrame(prevPaused.TieFrame, _currMotionSample.TieFrame);
                    _prevMotionSample = _currMotionSample;
                }

                _lastBodySdfRigPair = BuildBodySdfRigPair(_currMotionSample, _currMotionSample);
                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            // 8の字ジョギングモード初回は重力下で静定させたうえで 1mm 微小横摂動を付与する
            if (_pendingFigureEightPerturbation && _motionTime <= 1e-6f)
            {
                _pendingFigureEightPerturbation = false;
                PreSettleAndPerturbForFigureEight();
            }

            float simDt;
            if (runSingleSubstep)
            {
                _pendingSingleSubsteps--;
                simDt = _solver.Config.FixedSubstepDt;
            }
            else if (runSingleFrame)
            {
                _pendingFrameSteps--;
                simDt = SingleFrameStepDt * _timeScale;
            }
            else
            {
                simDt = math.min(Time.deltaTime, 0.05f) * _timeScale;
            }

            _motionTime += simDt;
            if (_gustRemainingSeconds > 0.0f)
            {
                _gustRemainingSeconds = math.max(0.0f, _gustRemainingSeconds - simDt);
            }

            // 1 フレーム遅延ゼロ保証:
            // Animator -> HumanoidStandardMotion -> HumanoidLookAtIK -> TieFrame / BodySDF 取得 -> Physics Substeps
            PrepareHumanoidPoseBeforePhysics(_motionTime, simDt);
            _currMotionSample = EvaluateCurrentPose(_motionTime, captureFreshBonePose: true);

            TieFramePair tiePair = new TieFramePair(_prevMotionSample.TieFrame, _currMotionSample.TieFrame);
            BodySdfRigPair bodySdf = BuildBodySdfRigPair(_prevMotionSample, _currMotionSample);
            _lastBodySdfRigPair = bodySdf;
            WindField wind = BuildWindField();
            _lastWindField = wind;
            Stage2Input stage2 = _stage2Controller != null
                ? _stage2Controller.BuildStage2InputForStep(simDt, _solver.State, bodySdf)
                : Stage2Input.Empty;
            _lastStage2Input = stage2;

            _stepStopwatch.Restart();
            int executedSubsteps;
            if (runSingleSubstep)
            {
                _solver.StepSubsteps(1, _solver.Config.FixedSubstepDt, tiePair, bodySdf, wind, stage2);
                executedSubsteps = 1;
            }
            else
            {
                executedSubsteps = _solver.StepFrame(simDt, tiePair, bodySdf, wind, stage2);
            }

            _stepStopwatch.Stop();
            float stepMs = (float)_stepStopwatch.Elapsed.TotalMilliseconds;

            if (_stage2Controller != null)
            {
                _stage2Controller.SyncPostStepTelemetry(_solver.State);
            }

            RecordTipLateralHistory(simDt);
            UpdateKpiSnapshot(stepMs, executedSubsteps);

            _prevMotionSample = _currMotionSample;
            if (_hasBonePoseSnapshot)
            {
                _prevBonePose = _currBonePose;
            }
        }

        private void OnDestroy()
        {
            if (_solver != null)
            {
                _solver.Dispose();
                _solver = null;
            }
        }

        private void EnsureSolverCreated()
        {
            if (_solver != null && !_solver.IsDisposed)
            {
                return;
            }

            HairProfile profile = BuildHairProfile();
            SolverConfig config = BuildSolverConfig();
            MotionFrameSample initial = EvaluateCurrentPose(0.0f, captureFreshBonePose: true);

            _solver = new PonytailSolver(profile, config, initial.TieFrame, Allocator.Persistent);
            _currMotionSample = initial;
            _prevMotionSample = initial;
            if (_hasBonePoseSnapshot)
            {
                _prevBonePose = _currBonePose;
            }

            _lastBodySdfRigPair = BuildBodySdfRigPair(initial, initial);
        }

        private void ApplyRuntimeProfile()
        {
            if (_solver == null || _solver.IsDisposed)
            {
                return;
            }

            _solver.UpdateProfile(BuildHairProfile(), _currMotionSample.TieFrame);
        }

        private void ApplyRuntimeSolverConfig()
        {
            if (_solver == null || _solver.IsDisposed)
            {
                return;
            }

            _solver.UpdateConfig(BuildSolverConfig());
        }

        private SolverConfig BuildSolverConfig()
        {
            SolverConfig config = SolverConfig.Default;
            config.BodyStaticFriction = _bodyStaticFriction;
            config.BodyDynamicFriction = math.min(_bodyDynamicFriction, _bodyStaticFriction);
            config.BodySurfaceClearanceMeters = _bodySurfaceClearanceMeters;
            config.EnableSegmentMidpointSdfProjection = _enableSegmentMidpointSdfProjection;
            return config.Sanitized();
        }

        /// <summary>
        /// 物理サブステップ直前に Humanoid / ダミー頭部の姿勢をモード優先順位に従って確定する。
        /// 優先順位（上位モードが下位モードを排他抑止する）:
        ///   1. Stage 2 頭ドラッグ（HeadDrag モード）: 標準プリセット動作および LookAt IK の双方を排他抑止し、
        ///      頭ドラッグドライバの絶対デルタ姿勢のみを適用する（CharacterRig 経路・非 CharacterRig 経路の双方で有効）。
        ///   2. 標準テスト動作プリセット（Idle 以外）: LookAt IK より優先される（LookAt 側が自動譲歩）。
        ///   3. LookAt IK（観察・掴む・撫でるモードかつ Idle 時）: 静止基準姿勢上へ目線→頭→首の連動を適用する。
        /// </summary>
        private void PrepareHumanoidPoseBeforePhysics(float simTime, float ikDeltaTime)
        {
            bool headDragActive = _stage2Controller != null && _stage2Controller.IsHeadDragControllingPose;

            if (headDragActive)
            {
                // 優先順位 1: 頭ドラッグ有効時は標準プリセット動作および LookAt IK の適用をスキップする。
                // CharacterRig 経路では静止基準姿勢に対する絶対合成でボーン姿勢を確定し、
                // 非 CharacterRig 経路では後続の EvaluateCurrentPose が StandardMotionDriver.EvaluatePoseWithHeadDrag へ排他分岐する。
                _stage2Controller.EvaluateAndApplyHeadDragBeforePhysics(ikDeltaTime);
                return;
            }

            if (IsUsingCharacterRig)
            {
                // 優先順位 2: 標準テスト動作プリセット（Idle 時は静止基準姿勢へ戻す）
                if (_humanoidMotionDriver != null)
                {
                    _humanoidMotionDriver.EvaluateAndApplyBeforePhysics(simTime, forceApply: true);
                }

                // 優先順位 3: LookAt IK（頭ドラッグ無効時のみ適用）
                if (_lookAtIkController != null)
                {
                    _lookAtIkController.EvaluateAndApplyBeforePhysics(ikDeltaTime, forceApply: true);
                }
            }
        }

        private void RigidShiftRodsToMatchTieFrame(in TieFrame fromTie, in TieFrame toTie)
        {
            if (_solver == null || _solver.IsDisposed)
            {
                return;
            }

            PonytailState state = _solver.State;
            quaternion invFrom = math.conjugate(math.normalizesafe(fromTie.Rotation));
            quaternion deltaRot = math.normalizesafe(math.mul(toTie.Rotation, invFrom));

            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                float3 rel = state.Positions[i] - fromTie.Position;
                float3 nextPos = toTie.Position + math.mul(deltaRot, rel);
                state.Positions[i] = nextPos;
                state.PrevPositions[i] = nextPos;
            }

            for (int j = 0; j < state.TotalSegmentCount; j++)
            {
                quaternion nextQ = math.normalizesafe(math.mul(deltaRot, state.Orientations[j]));
                state.Orientations[j] = nextQ;
                state.PrevOrientations[j] = nextQ;
            }
        }

        private HairProfile BuildHairProfile()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = math.clamp(_rodCount, 1, 24);
            profile.SegmentsPerRod = math.clamp(_segmentsPerRod, 4, 32);
            profile.LengthMeters = math.clamp(_lengthMeters, 0.20f, 0.65f);

            // design_spec_v2 §3.3: 長さ変更時はセグメント長 l と総質量 M_total を比例更新する
            float lengthRatio = _scaleMassWithLength ? (profile.LengthMeters / ReferenceLengthMeters) : 1.0f;
            profile.TotalMassKg = math.clamp(_totalMassKg * lengthRatio, 0.02f, 0.30f);

            profile.StiffnessScale = math.clamp(_stiffnessScale, 0.2f, 3.0f);
            profile.Wetness = math.clamp(_wetness, 0.0f, 1.0f);
            profile.TieDiskRadiusMeters = math.clamp(_tieDiskRadiusMeters, 0.005f, 0.025f);
            return profile;
        }

        private WindField BuildWindField()
        {
            float azRad = math.radians(_windAzimuthDegrees);
            float3 dir = new float3(math.sin(azRad), 0.0f, math.cos(azRad));

            float gustEnvelope = 0.0f;
            if (_gustRemainingSeconds > 0.0f && _gustDurationSeconds > 1e-4f)
            {
                float progress = 1.0f - math.saturate(_gustRemainingSeconds / _gustDurationSeconds);
                gustEnvelope = math.sin(math.PI * progress);
            }

            float effectiveSpeed = _windSpeedMetersPerSec + _gustPeakBoostMetersPerSec * gustEnvelope;
            float effectiveTurbulence = _windTurbulenceAmplitude + (_gustPeakBoostMetersPerSec * 0.35f) * gustEnvelope;

            return new WindField
            {
                BaseVelocity = dir * effectiveSpeed,
                TurbulenceAmplitude = effectiveTurbulence,
                TurbulenceFrequency = math.clamp(_windTurbulenceFrequency, 0.2f, 4.0f),
                Time = (float)_solver.TotalSimulatedTime
            };
        }

        private MotionFrameSample EvaluateCurrentPose(float simTime, bool captureFreshBonePose = false)
        {
            if (_characterRigBinding != null && _characterRigBinding.IsBound)
            {
                if (captureFreshBonePose || !_hasBonePoseSnapshot)
                {
                    _currBonePose = _characterRigBinding.CapturePoseSnapshot();
                    if (!_hasBonePoseSnapshot)
                    {
                        _prevBonePose = _currBonePose;
                        _hasBonePoseSnapshot = true;
                    }
                }

                TieFrame tie = _characterRigBinding.EvaluateTieFrame(_currBonePose);
                return new MotionFrameSample
                {
                    BodyRootPosition = _currBonePose.ChestPosition,
                    BodyRootRotation = _currBonePose.ChestRotation,
                    TieFrame = tie
                };
            }

            if (_externalTieTransform != null)
            {
                Vector3 p = _externalTieTransform.position;
                Quaternion q = _externalTieTransform.rotation;
                TieFrame tie = new TieFrame(new float3(p.x, p.y, p.z), new quaternion(q.x, q.y, q.z, q.w));
                return new MotionFrameSample
                {
                    BodyRootPosition = tie.Position + new float3(0.0f, -0.25f, 0.10f),
                    BodyRootRotation = quaternion.identity,
                    TieFrame = tie
                };
            }

            if (_motionDriver != null)
            {
                if (_stage2Controller != null && _stage2Controller.IsHeadDragControllingPose)
                {
                    return _motionDriver.EvaluatePoseWithHeadDrag(_stage2Controller.LastHeadDragOutput);
                }

                return _motionDriver.EvaluatePose(simTime);
            }

            return StandardMotionDriver.EvaluatePose(MotionPreset.Idle, simTime);
        }

        private BodySdfRigPair BuildBodySdfRigPair(in MotionFrameSample prev, in MotionFrameSample curr)
        {
            if (!_enableBodySdf)
            {
                return BodySdfRigPair.Empty;
            }

            if (_characterRigBinding != null && _characterRigBinding.IsBound && _hasBonePoseSnapshot)
            {
                return _characterRigBinding.BuildBodySdfRigPair(_prevBonePose, _currBonePose);
            }

            if (_motionDriver != null)
            {
                return _motionDriver.BuildBodySdfRigPair(prev, curr);
            }

            return BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                prev.BodyRootPosition,
                prev.BodyRootRotation,
                curr.BodyRootPosition,
                curr.BodyRootRotation,
                0.03f);
        }

        private void PreSettleAndPerturbForFigureEight()
        {
            if (_solver == null || _solver.IsDisposed)
            {
                return;
            }

            float dt = _solver.Config.FixedSubstepDt;
            TieFrame tie = _currMotionSample.TieFrame;
            TieFramePair stationary = TieFramePair.Stationary(tie);
            BodySdfRigPair stationarySdf = BuildBodySdfRigPair(_currMotionSample, _currMotionSample);

            // 0.8 秒分だけ重力下で自然静定させたあと、1 mm 相当の微小横回転摂動を与える
            int settleSteps = (int)math.round(0.8f / dt);
            _solver.StepSubsteps(settleSteps, dt, stationary, stationarySdf, WindField.Calm, Stage2Input.Empty);

            int tipIdx = _solver.State.GetNodeIndex(0, _solver.State.SegmentsPerRod);
            float dropY = math.max(0.08f, tie.Position.y - _solver.State.Positions[tipIdx].y);
            float tiltRad = math.atan2(0.001f, dropY);
            quaternion tilt = quaternion.RotateZ(tiltRad);

            for (int i = 0; i < _solver.State.TotalNodeCount; i++)
            {
                float3 rotated = tie.Position + math.mul(tilt, _solver.State.Positions[i] - tie.Position);
                _solver.State.Positions[i] = rotated;
                _solver.State.PrevPositions[i] = rotated;
                _solver.State.Velocities[i] = float3.zero;
            }

            for (int j = 0; j < _solver.State.TotalSegmentCount; j++)
            {
                quaternion rotatedQ = math.normalizesafe(math.mul(tilt, _solver.State.Orientations[j]));
                _solver.State.Orientations[j] = rotatedQ;
                _solver.State.PrevOrientations[j] = rotatedQ;
                _solver.State.AngularVelocities[j] = float3.zero;
            }
        }

        private void RecordTipLateralHistory(float simDt)
        {
            if (_solver == null || _solver.IsDisposed || simDt <= 0.0f)
            {
                return;
            }

            _historySampleAccumulator += simDt;
            if (_historySampleAccumulator < PeriodSampleInterval)
            {
                return;
            }

            _historySampleAccumulator %= PeriodSampleInterval;

            // 全ロッド毛先重心の結び目ローカル X 変位を記録
            float3 tipSum = float3.zero;
            for (int r = 0; r < _solver.State.RodCount; r++)
            {
                tipSum += _solver.State.Positions[_solver.State.GetNodeIndex(r, _solver.State.SegmentsPerRod)];
            }

            float3 tipMean = tipSum / math.max(1, _solver.State.RodCount);
            float3 relWorld = tipMean - _currMotionSample.TieFrame.Position;
            float3 relLocal = math.mul(math.conjugate(_currMotionSample.TieFrame.Rotation), relWorld);

            _tipLateralHistory[_historyHead] = relLocal.x;
            _historyHead = (_historyHead + 1) % PeriodHistoryCapacity;
            if (_historyCount < PeriodHistoryCapacity)
            {
                _historyCount++;
            }
        }

        private float EstimateLivePeriodSeconds()
        {
            if (_historyCount < 20)
            {
                return float.NaN;
            }

            int start = (_historyHead - _historyCount + PeriodHistoryCapacity) % PeriodHistoryCapacity;
            float minVal = float.PositiveInfinity;
            float maxVal = float.NegativeInfinity;

            for (int k = 0; k < _historyCount; k++)
            {
                float v = _tipLateralHistory[(start + k) % PeriodHistoryCapacity];
                minVal = math.min(minVal, v);
                maxVal = math.max(maxVal, v);
            }

            // 実質静止している場合は周期未検出扱い
            if (maxVal - minVal < 0.004f)
            {
                return float.NaN;
            }

            float center = 0.5f * (minVal + maxVal);
            double firstCross = -1.0;
            double lastCross = -1.0;
            int crossings = 0;

            for (int k = 0; k < _historyCount - 1; k++)
            {
                float y0 = _tipLateralHistory[(start + k) % PeriodHistoryCapacity] - center;
                float y1 = _tipLateralHistory[(start + k + 1) % PeriodHistoryCapacity] - center;
                if (y0 <= 0.0f && y1 > 0.0f)
                {
                    float denom = y1 - y0;
                    double frac = denom > 1e-9f ? (double)(-y0) / denom : 0.0;
                    double tCross = (k + frac) * PeriodSampleInterval;
                    if (crossings == 0 || (tCross - lastCross) >= 0.20)
                    {
                        if (crossings == 0)
                        {
                            firstCross = tCross;
                        }

                        lastCross = tCross;
                        crossings++;
                    }
                }
            }

            return crossings >= 2 ? (float)((lastCross - firstCross) / (crossings - 1)) : float.NaN;
        }

        private void UpdateKpiSnapshot(float stepMs, int executedSubsteps)
        {
            if (_solver == null || _solver.IsDisposed)
            {
                return;
            }

            PonytailState state = _solver.State;
            _latestKpi = new RuntimeKpiSnapshot
            {
                SmoothedFps = _smoothedFrameDt > 1e-5f ? 1.0f / _smoothedFrameDt : 0.0f,
                PhysicsStepMilliseconds = stepMs,
                LastSubstepCount = executedSubsteps,
                MaxLengthErrorRatio = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, _solver.Profile.LengthMeters),
                EstimatedNaturalPeriodSeconds = EstimateLivePeriodSeconds(),
                TotalSimulatedTime = _solver.TotalSimulatedTime,
                IsAllFinite = PhysicsKpiMetrics.AreAllValuesFinite(state),
                RodCount = state.RodCount,
                SegmentsPerRod = state.SegmentsPerRod
            };
        }
    }
}
