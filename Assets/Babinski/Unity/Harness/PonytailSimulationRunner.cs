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
using UnityEngine.Serialization;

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

        /// <summary>設計上の結び目〜毛先長レンジ下限 [m]（SI 単位系ガード・UI 入力・ランナークランプ共通の単一ソース）。</summary>
        public const float MinLengthMeters = SiUnitScaleGuard.MinImportPonytailLengthMeters;

        /// <summary>設計上の結び目〜毛先長レンジ上限 [m]（SI 単位系ガード・UI 入力・ランナークランプ共通の単一ソース）。</summary>
        public const float MaxLengthMeters = SiUnitScaleGuard.MaxImportPonytailLengthMeters;

        [Header("References")]
        [SerializeField] private StandardMotionDriver _motionDriver;
        [SerializeField] private Hs2CharacterRigBinding _characterRigBinding;
        [SerializeField] private HumanoidStandardMotionDriver _humanoidMotionDriver;
        [SerializeField] private HumanoidLookAtIkController _lookAtIkController;
        [SerializeField] private Stage2InteractionController _stage2Controller;
        [SerializeField] private Transform _externalTieTransform;

        [Header("Topology (Rebuilt on Reset)")]
        [Range(StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount)]
        [SerializeField] private int _rodCount = 16;
        [Range(8, 32)]
        [SerializeField] private int _segmentsPerRod = 20;

        [Header("Hair Profile (SI Units)")]
        [Range(MinLengthMeters, MaxLengthMeters)]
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
        [FormerlySerializedAs("_enableBodySdf")]
        [SerializeField] private bool _enableBodySdfCollision = true;
        [SerializeField] private bool _applyHs2ShoulderTuningOnRigBind = true;
        // 仕様既定値（design_spec_v2 §3.3: mu_s = 0.45, mu_d = 0.30, clearance = 0.0, midpoint = false）を維持。
        // Hs2ShoulderTuned（0.48 / 0.28）は _applyHs2ShoulderTuningOnRigBind 等の明示条件でのみ適用する。
        [Range(0.0f, 1.2f)]
        [SerializeField] private float _bodyStaticFriction = 0.45f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _bodyDynamicFriction = 0.30f;
        [Range(0.0f, 0.01f)]
        [SerializeField] private float _bodySurfaceClearanceMeters = 0.0f;
        [SerializeField] private bool _enableSegmentMidpointSdfProjection = false;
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
        private TieFrame _lastAppliedTieFrame;
        private HumanoidBonePoseSnapshot _prevBonePose;
        private HumanoidBonePoseSnapshot _currBonePose;
        private bool _hasBonePoseSnapshot;
        private bool _loggedScaleGuardBlock;
        private bool _wasBlockedByScaleGuard;
        private BodySdfRigPair _lastBodySdfRigPair;
        private float _lastBodySdfEvalTau = 1.0f;
        private WindField _lastWindField;
        private Stage2Input _lastStage2Input;
        private float _motionTime;
        private float _unconsumedMotionDt;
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
        public bool IsUsingCharacterRig => _characterRigBinding != null && _characterRigBinding.IsReadyForSimulation;
        private bool HasActiveHumanoidMotionDriver =>
            _humanoidMotionDriver != null &&
            _humanoidMotionDriver.enabled &&
            (IsUsingCharacterRig || _humanoidMotionDriver.HasBoundRig);
        private bool HasActiveLookAtIkController =>
            _lookAtIkController != null &&
            _lookAtIkController.enabled &&
            (IsUsingCharacterRig || _lookAtIkController.HasBoundRig);
        public MotionPreset ActiveMotionPreset
        {
            get
            {
                if (HasActiveHumanoidMotionDriver)
                {
                    return _humanoidMotionDriver.Preset;
                }

                return _motionDriver != null ? _motionDriver.Preset : MotionPreset.Idle;
            }
        }
        public MotionFrameSample CurrentMotionSample => _currMotionSample;
        public BodySdfRigPair LastBodySdfRigPair => _lastBodySdfRigPair;
        public float LastBodySdfEvalTau => _lastBodySdfEvalTau;
        public WindField LastWindField => _lastWindField;
        public Stage2Input LastStage2Input => _lastStage2Input;
        public RuntimeKpiSnapshot LatestKpi => _latestKpi;
        public bool IsGustActive => _gustRemainingSeconds > 0.0f;

        public int RodCount
        {
            get => _rodCount;
            set
            {
                int clamped = math.clamp(value, StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount);
                if (clamped != _rodCount)
                {
                    _rodCount = clamped;
                    ApplyRuntimeSolverConfig();
                    ApplyRuntimeProfile();
                }
            }
        }
        public int SegmentsPerRod => _segmentsPerRod;

        public float LengthMeters
        {
            get => _lengthMeters;
            set
            {
                if (_characterRigBinding != null &&
                    _characterRigBinding.RejectSimulationOnScaleError &&
                    !IsPonytailLengthInSiRange(value))
                {
                    // HS2 リグ接続時は設計レンジ外（0.25 - 0.55 m 外）や非有限値を黙ってクランプも保持もせず、直前の有効値を維持したまま SI ガード経由で検知のみ行う
                    if (_characterRigBinding.HasResolvedBones)
                    {
                        _characterRigBinding.ValidateSiScale(value);
                    }

                    _loggedScaleGuardBlock = false;
                    LogScaleGuardBlockOnce();
                    return;
                }

                float clamped = math.clamp(value, MinLengthMeters, MaxLengthMeters);
                if (!math.isfinite(_lengthMeters) || math.abs(clamped - _lengthMeters) > 1e-5f)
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

        /// <summary>
        /// 物理ソルバへのボディ SDF 衝突入力の有効／無効を制御する（可視化トグルとは独立）。
        /// </summary>
        public bool EnableBodySdfCollision
        {
            get => _enableBodySdfCollision;
            set => _enableBodySdfCollision = value;
        }

        /// <summary>後方互換エイリアス（物理衝突入力の制御のみを行い、表示状態は変更しない）。</summary>
        public bool EnableBodySdf
        {
            get => _enableBodySdfCollision;
            set => _enableBodySdfCollision = value;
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
                if (_characterRigBinding != null && _characterRigBinding.HasResolvedBones)
                {
                    return _characterRigBinding.SmoothMinK;
                }

                return _motionDriver != null ? _motionDriver.SmoothMinK : 0.03f;
            }
            set
            {
                float clamped = math.clamp(value, 0.0f, 0.08f);
                bool changed = math.abs(clamped - BodySmoothMinK) > 1e-5f;
                if (_characterRigBinding != null)
                {
                    _characterRigBinding.SmoothMinK = clamped;
                }

                if (_motionDriver != null)
                {
                    _motionDriver.SmoothMinK = clamped;
                }

                if (changed)
                {
                    ApplyRuntimeSolverConfig();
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
                if (_characterRigBinding != null && _characterRigBinding.HasResolvedBones)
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
            _lastBodySdfRigPair = BodySdfRigPair.Empty;
            _lastBodySdfEvalTau = 1.0f;
            _loggedScaleGuardBlock = false;
            _wasBlockedByScaleGuard = false;
            _hasInitializedPose = false;
            if (_applyHs2ShoulderTuningOnRigBind && binding != null && (binding.IsReadyForSimulation || binding.IsBodyScaleValid))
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
            if (_lookAtIkController != null)
            {
                _lookAtIkController.SetSimulationRunner(this);
            }
        }

        /// <summary>
        /// 現在のガイドロッド群から実際の結び目〜毛先弧長 [m]（全ロッド平均）を実測する（Zero-GC）。
        /// </summary>
        public static float MeasureActualPonytailLengthMeters(PonytailState state)
        {
            if (state == null || !state.IsCreated || state.RodCount <= 0 || state.SegmentsPerRod <= 0)
            {
                return 0.0f;
            }

            float totalArcLength = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                float rodLength = 0.0f;
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int idxA = state.GetNodeIndex(r, j);
                    int idxB = idxA + 1;
                    rodLength += math.distance(state.Positions[idxA], state.Positions[idxB]);
                }

                totalArcLength += rodLength;
            }

            return totalArcLength / state.RodCount;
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

            if (HasActiveHumanoidMotionDriver)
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

        /// <summary>
        /// 一時停止状態で指定固定刻み幅 <paramref name="fixedDeltaTime"/> だけ 1 フレーム分の物理ステップと
        /// 内部姿勢キャッシュ（<see cref="CurrentMotionSample"/>・<see cref="LastBodySdfRigPair"/>・KPI）を同期更新する。
        /// 検証リプレイ CLI でフレームレート揺らぎを排除し、ヘアゴム・ベース髪・GPU 展開と完全同期させるために使用する。
        /// </summary>
        public int StepPausedFrame(float fixedDeltaTime)
        {
            if (fixedDeltaTime <= 0.0f || !math.isfinite(fixedDeltaTime) || !EnsureSolverCreated())
            {
                return 0;
            }

            if (!_hasInitializedPose)
            {
                ResetSimulation();
                if (!_hasInitializedPose)
                {
                    return 0;
                }
            }

            MotionFrameSample candidateSample = EvaluateCurrentPose(_motionTime + fixedDeltaTime, captureFreshBonePose: true);
            TieFramePair tiePair = new TieFramePair(_prevMotionSample.TieFrame, candidateSample.TieFrame);
            BodySdfRigPair visualBodySdf = BuildVisualBodySdfRigPair(_prevMotionSample, candidateSample);
            BodySdfRigPair solverBodySdf = _enableBodySdfCollision ? visualBodySdf : BodySdfRigPair.Empty;
            WindField wind = BuildWindField();
            _lastWindField = wind;
            _lastStage2Input = Stage2Input.Empty;

            _stepStopwatch.Restart();
            int executedSubsteps = _solver.StepFrame(fixedDeltaTime, tiePair, solverBodySdf, wind, Stage2Input.Empty);
            _stepStopwatch.Stop();
            float stepMs = (float)_stepStopwatch.Elapsed.TotalMilliseconds;

            if (executedSubsteps > 0)
            {
                _motionTime += fixedDeltaTime;
                _unconsumedMotionDt = 0.0f;
                _prevMotionSample = candidateSample;
                _currMotionSample = candidateSample;
                _lastAppliedTieFrame = candidateSample.TieFrame;
                if (_hasBonePoseSnapshot)
                {
                    _prevBonePose = _currBonePose;
                }

                _lastBodySdfRigPair = visualBodySdf;
                _lastBodySdfEvalTau = 1.0f;
                RecordTipLateralHistory(fixedDeltaTime);
            }

            UpdateKpiSnapshot(stepMs, executedSubsteps);
            return executedSubsteps;
        }

        public void ResetSimulation(bool applyFigureEightPerturbation = false)
        {
            if (!EnsureSolverCreated())
            {
                _hasInitializedPose = false;
                _hasBonePoseSnapshot = false;
                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            _motionTime = 0.0f;
            _unconsumedMotionDt = 0.0f;
            _gustRemainingSeconds = 0.0f;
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

            if (HasActiveHumanoidMotionDriver)
            {
                _humanoidMotionDriver.ResetToRestPose();
                _humanoidMotionDriver.EvaluateAndApplyBeforePhysics(0.0f, forceApply: true);
            }

            if (HasActiveLookAtIkController)
            {
                _lookAtIkController.ResetLookAt();
            }

            _currMotionSample = EvaluateCurrentPose(0.0f, captureFreshBonePose: true);
            _prevMotionSample = _currMotionSample;
            _lastAppliedTieFrame = _currMotionSample.TieFrame;
            if (_hasBonePoseSnapshot)
            {
                _prevBonePose = _currBonePose;
            }

            _lastBodySdfRigPair = BuildVisualBodySdfRigPair(_prevMotionSample, _currMotionSample);
            _lastBodySdfEvalTau = 1.0f;

            _solver.UpdateConfig(BuildSolverConfig());
            _solver.UpdateProfile(BuildHairProfile(), _currMotionSample.TieFrame);
            _solver.Reset(_currMotionSample.TieFrame);
            // 定常風パラメータはリセット後も保持し、実状態と一致する WindField を反映する（無風化は ClearWind を使用）
            _lastWindField = BuildWindField();

            if (!ValidateRigWithMeasuredPonytailIfAttached())
            {
                _hasInitializedPose = false;
                _hasBonePoseSnapshot = false;
                _wasBlockedByScaleGuard = true;
                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            _hasInitializedPose = true;
            _wasBlockedByScaleGuard = false;
            _loggedScaleGuardBlock = false;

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

            if (_lookAtIkController != null)
            {
                _lookAtIkController.SetSimulationRunner(this);
            }

            if (_applyHs2ShoulderTuningOnRigBind &&
                _characterRigBinding != null &&
                (_characterRigBinding.IsReadyForSimulation || _characterRigBinding.IsBodyScaleValid))
            {
                ApplyHs2ShoulderCollisionTuning();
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

            if (Application.isPlaying)
            {
                ApplyRuntimeProfile();
                ApplyRuntimeSolverConfig();
            }
        }

        private void LateUpdate()
        {
            float rawUnscaledDt = Time.unscaledDeltaTime;
            if (rawUnscaledDt > 1e-5f && rawUnscaledDt < 0.5f)
            {
                _smoothedFrameDt = math.lerp(_smoothedFrameDt, rawUnscaledDt, 0.1f);
            }

            if (!EnsureSolverCreated())
            {
                _hasBonePoseSnapshot = false;
                _wasBlockedByScaleGuard = true;
                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            if (_wasBlockedByScaleGuard)
            {
                // ガード遮断中に古い prev スナップショットが残るのを防ぐため、解除直後は最新姿勢へ再同期・リセットする
                _wasBlockedByScaleGuard = false;
                _loggedScaleGuardBlock = false;
                ResetSimulation();
                return;
            }

            _loggedScaleGuardBlock = false;
            if (!_hasInitializedPose)
            {
                ResetSimulation();
                if (!_hasInitializedPose)
                {
                    return;
                }
            }

            bool runSingleSubstep = _pendingSingleSubsteps > 0;
            bool runSingleFrame = !runSingleSubstep && _pendingFrameSteps > 0;

            if (_isPaused && !runSingleSubstep && !runSingleFrame)
            {
                // 一時停止中でも結び目高さ・風スライダー変更時にベース髪・ヘアゴム・ガイドロッド根元・可視化用 SDF・風状態が破綻なく連動するように更新
                PrepareHumanoidPoseBeforePhysics(_motionTime, 0.0f);
                _currMotionSample = EvaluateCurrentPose(_motionTime, captureFreshBonePose: true);
                if (_hasBonePoseSnapshot)
                {
                    _prevBonePose = _currBonePose;
                }

                // _prevMotionSample は毎フレーム最新へ同期して再開時の stale 差分によるジャンプを防ぎ、
                // 剛体シフトの実行可否は最後に適用した TieFrame との位置・回転差分で別途ゲートする。
                _prevMotionSample = _currMotionSample;

                if (HasTieFrameChanged(_lastAppliedTieFrame, _currMotionSample.TieFrame))
                {
                    RigidShiftRodsToMatchTieFrame(_lastAppliedTieFrame, _currMotionSample.TieFrame);
                    _lastAppliedTieFrame = _currMotionSample.TieFrame;
                }

                _lastBodySdfRigPair = BuildVisualBodySdfRigPair(_currMotionSample, _currMotionSample);
                _lastBodySdfEvalTau = 1.0f;
                _lastWindField = BuildWindField();
                UpdateKpiSnapshot(0.0f, 0);
                return;
            }

            // 8の字ジョギングモード初回は重力下で静定させたうえで 1mm 微小横摂動を付与する
            if (_pendingFigureEightPerturbation && _motionTime <= 1e-6f)
            {
                _pendingFigureEightPerturbation = false;
                PreSettleAndPerturbForFigureEight();
            }

            float fixedDt = _solver.Config.FixedSubstepDt;
            float simDt;
            float candidateMotionTime;
            float consumedHistoryDt;

            if (runSingleSubstep)
            {
                _pendingSingleSubsteps--;
                simDt = fixedDt;
                candidateMotionTime = _motionTime + simDt;
                consumedHistoryDt = simDt;
            }
            else if (runSingleFrame)
            {
                _pendingFrameSteps--;
                // 低速スローモーション時でもコマ送りが 0 サブステップにならないよう最低 1 サブステップ分を保証する
                simDt = math.max(SingleFrameStepDt * _timeScale, fixedDt);
                candidateMotionTime = _motionTime + _unconsumedMotionDt + simDt;
                consumedHistoryDt = _unconsumedMotionDt + simDt;
            }
            else
            {
                simDt = math.min(Time.deltaTime, 0.05f) * _timeScale;
                candidateMotionTime = _motionTime + _unconsumedMotionDt + simDt;
                consumedHistoryDt = _unconsumedMotionDt + simDt;
            }

            if (_gustRemainingSeconds > 0.0f)
            {
                _gustRemainingSeconds = math.max(0.0f, _gustRemainingSeconds - simDt);
            }

            // 1 フレーム遅延ゼロ保証:
            // Animator -> HumanoidStandardMotion -> HumanoidLookAtIK -> TieFrame / BodySDF 取得 -> Physics Substeps
            PrepareHumanoidPoseBeforePhysics(candidateMotionTime, simDt);
            MotionFrameSample candidateSample = EvaluateCurrentPose(candidateMotionTime, captureFreshBonePose: true);
            TieFramePair tiePair = new TieFramePair(_prevMotionSample.TieFrame, candidateSample.TieFrame);
            BodySdfRigPair visualBodySdf = BuildVisualBodySdfRigPair(_prevMotionSample, candidateSample);
            BodySdfRigPair solverBodySdf = _enableBodySdfCollision ? visualBodySdf : BodySdfRigPair.Empty;
            WindField wind = BuildWindField();
            _lastWindField = wind;
            Stage2Input stage2 = _stage2Controller != null
                ? _stage2Controller.BuildStage2InputForStep(simDt, _solver.State, solverBodySdf)
                : Stage2Input.Empty;
            _lastStage2Input = stage2;

            _stepStopwatch.Restart();
            int executedSubsteps;
            if (runSingleSubstep)
            {
                _solver.StepSubsteps(1, fixedDt, tiePair, solverBodySdf, wind, stage2);
                executedSubsteps = 1;
            }
            else
            {
                executedSubsteps = _solver.StepFrame(simDt, tiePair, solverBodySdf, wind, stage2);
            }

            _stepStopwatch.Stop();
            float stepMs = (float)_stepStopwatch.Elapsed.TotalMilliseconds;

            if (_stage2Controller != null)
            {
                _stage2Controller.SyncPostStepTelemetry(_solver.State);
            }

            if (executedSubsteps > 0)
            {
                // サブステップが実行された場合にのみモーション時刻・補間基準サンプルを前進させる
                _motionTime = candidateMotionTime;
                if (!runSingleSubstep)
                {
                    _unconsumedMotionDt = 0.0f;
                }

                _prevMotionSample = candidateSample;
                _currMotionSample = candidateSample;
                _lastAppliedTieFrame = candidateSample.TieFrame;
                if (_hasBonePoseSnapshot)
                {
                    _prevBonePose = _currBonePose;
                }

                _lastBodySdfRigPair = visualBodySdf;
                _lastBodySdfEvalTau = 1.0f;

                RecordTipLateralHistory(consumedHistoryDt);
            }
            else
            {
                // 0 サブステップのフレームでは未消費の補間区間を捨てずに次フレームへ持ち越す
                _unconsumedMotionDt += simDt;
            }

            UpdateKpiSnapshot(stepMs, executedSubsteps);
        }

        private void OnDestroy()
        {
            if (_solver != null)
            {
                _solver.Dispose();
                _solver = null;
            }
        }

        private bool EnsureSolverCreated()
        {
            if (_characterRigBinding != null)
            {
                // クランプ前に _lengthMeters の SI レンジ外を検知し、設計外値の隠蔽を防ぐ
                if (_characterRigBinding.HasResolvedBones && !IsPonytailLengthInSiRange(_lengthMeters))
                {
                    _characterRigBinding.ValidateSiScale(_lengthMeters);
                    if (!_characterRigBinding.IsReadyForSimulation)
                    {
                        LogScaleGuardBlockOnce();
                        return false;
                    }
                }

                bool canAttemptPonytailMeasurement =
                    _characterRigBinding.HasResolvedBones &&
                    _characterRigBinding.IsBodyScaleValid &&
                    !_characterRigBinding.LastScaleReport.PonytailLengthMeasured;

                if (!_characterRigBinding.IsReadyForSimulation && !canAttemptPonytailMeasurement)
                {
                    LogScaleGuardBlockOnce();
                    return false;
                }
            }

            if (_solver == null || _solver.IsDisposed)
            {
                HairProfile profile = BuildHairProfile();
                SolverConfig config = BuildSolverConfig();
                MotionFrameSample initial = EvaluateInitialPoseForBootstrap();

                _solver = new PonytailSolver(profile, config, initial.TieFrame, Allocator.Persistent);
                _currMotionSample = initial;
                _prevMotionSample = initial;
                _lastAppliedTieFrame = initial.TieFrame;
                if (_hasBonePoseSnapshot)
                {
                    _prevBonePose = _currBonePose;
                }

                if (!ValidateRigWithMeasuredPonytailIfAttached())
                {
                    _solver.Dispose();
                    _solver = null;
                    _hasBonePoseSnapshot = false;
                    _hasInitializedPose = false;
                    return false;
                }

                _lastBodySdfRigPair = BuildVisualBodySdfRigPair(initial, initial);
                _lastBodySdfEvalTau = 1.0f;
                return true;
            }

            if (_characterRigBinding != null && !_characterRigBinding.IsReadyForSimulation)
            {
                if (_characterRigBinding.IsBodyScaleValid && !_characterRigBinding.LastScaleReport.PonytailLengthMeasured)
                {
                    ValidateRigWithMeasuredPonytailIfAttached();
                }

                if (!_characterRigBinding.IsReadyForSimulation)
                {
                    LogScaleGuardBlockOnce();
                    return false;
                }
            }

            return true;
        }

        private MotionFrameSample EvaluateInitialPoseForBootstrap()
        {
            if (_characterRigBinding != null && _characterRigBinding.HasResolvedBones)
            {
                _currBonePose = _characterRigBinding.CapturePoseSnapshot();
                _prevBonePose = _currBonePose;
                _hasBonePoseSnapshot = true;
                TieFrame tie = _characterRigBinding.EvaluateTieFrame(_currBonePose);
                return new MotionFrameSample
                {
                    BodyRootPosition = _currBonePose.ChestPosition,
                    BodyRootRotation = _currBonePose.ChestRotation,
                    HeadLocalRotation = quaternion.identity,
                    TieFrame = tie
                };
            }

            return EvaluateCurrentPose(0.0f, captureFreshBonePose: true);
        }

        private bool ValidateRigWithMeasuredPonytailIfAttached()
        {
            if (_characterRigBinding == null)
            {
                return true;
            }

            if (_characterRigBinding.HasResolvedBones && !IsPonytailLengthInSiRange(_lengthMeters))
            {
                _characterRigBinding.ValidateSiScale(_lengthMeters);
            }
            else if (_solver != null && !_solver.IsDisposed && _characterRigBinding.HasResolvedBones)
            {
                float measuredLength = MeasureActualPonytailLengthMeters(_solver.State);
                _characterRigBinding.ValidateSiScale(measuredLength);
            }

            if (!_characterRigBinding.IsReadyForSimulation)
            {
                LogScaleGuardBlockOnce();
                return false;
            }

            return true;
        }

        private void LogScaleGuardBlockOnce()
        {
            if (_loggedScaleGuardBlock || _characterRigBinding == null)
            {
                return;
            }

            _loggedScaleGuardBlock = true;
            UnityEngine.Debug.LogError(
                $"[Babinski Runner] Simulation halted by SI unit scale guard: {_characterRigBinding.LastScaleReport.SummaryMessage}",
                this);
        }

        private void ApplyRuntimeProfile()
        {
            if (_characterRigBinding != null && _characterRigBinding.HasResolvedBones && !IsPonytailLengthInSiRange(_lengthMeters))
            {
                _characterRigBinding.ValidateSiScale(_lengthMeters);
                if (!_characterRigBinding.IsReadyForSimulation)
                {
                    _loggedScaleGuardBlock = false;
                    LogScaleGuardBlockOnce();
                    return;
                }
            }

            if (_solver == null || _solver.IsDisposed)
            {
                // 毛先長不正でソルバ未生成状態だった場合、長さ変更時に再実測できるよう未実測状態へ戻す
                if (_characterRigBinding != null &&
                    _characterRigBinding.HasResolvedBones &&
                    _characterRigBinding.IsBodyScaleValid &&
                    _characterRigBinding.LastScaleReport.ErrorKind == SiScaleErrorKind.InvalidPonytailLength)
                {
                    _characterRigBinding.ValidateBodyScaleOnly();
                }

                return;
            }

            int prevRods = _solver.Profile.RodCount;
            int prevSegs = _solver.Profile.SegmentsPerRod;
            _solver.UpdateProfile(BuildHairProfile(), _currMotionSample.TieFrame);
            if (_solver.Profile.RodCount != prevRods || _solver.Profile.SegmentsPerRod != prevSegs)
            {
                _lastAppliedTieFrame = _currMotionSample.TieFrame;
            }

            if (_characterRigBinding != null && _characterRigBinding.HasResolvedBones)
            {
                float measuredLength = MeasureActualPonytailLengthMeters(_solver.State);
                _characterRigBinding.ValidateSiScale(measuredLength);
            }
        }

        private static bool IsPonytailLengthInSiRange(float value)
        {
            return math.isfinite(value) && value >= MinLengthMeters && value <= MaxLengthMeters;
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
            int clampedRods = math.clamp(_rodCount, StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount);
            HairBundlePhysicsSpec.Default.ApplyToSolverConfig(ref config, clampedRods);
            config.BodyStaticFriction = _bodyStaticFriction;
            config.BodyDynamicFriction = math.min(_bodyDynamicFriction, _bodyStaticFriction);
            config.SmoothMinK = BodySmoothMinK;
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

            // 優先順位 2: 標準テスト動作プリセット（Idle 時は静止基準姿勢へ戻す）
            if (HasActiveHumanoidMotionDriver)
            {
                _humanoidMotionDriver.EvaluateAndApplyBeforePhysics(simTime, forceApply: true);
            }

            // 優先順位 3: LookAt IK（頭ドラッグ無効時のみ適用）
            if (HasActiveLookAtIkController)
            {
                _lookAtIkController.EvaluateAndApplyBeforePhysics(ikDeltaTime, forceApply: true);
            }
        }

        internal static bool HasTieFrameChanged(in TieFrame fromTie, in TieFrame toTie)
        {
            if (math.distancesq(fromTie.Position, toTie.Position) > 1e-8f)
            {
                return true;
            }

            quaternion qFrom = math.normalizesafe(fromTie.Rotation);
            quaternion qTo = math.normalizesafe(toTie.Rotation);
            float dot = math.dot(qFrom.value, qTo.value);
            float4 qDiff = dot >= 0.0f ? (qFrom.value - qTo.value) : (qFrom.value + qTo.value);
            return math.lengthsq(qDiff) > 2.5e-7f;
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
            int clampedRods = math.clamp(_rodCount, StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount);
            int clampedSegs = math.clamp(_segmentsPerRod, 4, 32);
            // 設計の結び目〜毛先長レンジ（0.25 - 0.55 m）へ揃える（HairProfile.Sanitized 側は合成テスト用に広めの安全下限を保持）
            float clampedLength = math.clamp(_lengthMeters, MinLengthMeters, MaxLengthMeters);
            float clampedWetness = math.clamp(_wetness, 0.0f, 1.0f);

            HairProfile profile = HairBundlePhysicsSpec.Default.ToHairProfile(
                clampedRods,
                clampedSegs,
                clampedLength,
                clampedWetness);

            // design_spec_v2 §3.3: 長さ変更時はセグメント長 l と総質量 M_total を比例更新する
            float lengthRatio = _scaleMassWithLength ? (profile.LengthMeters / ReferenceLengthMeters) : 1.0f;
            profile.TotalMassKg = math.clamp(_totalMassKg * lengthRatio, 0.02f, 0.30f);

            profile.StiffnessScale = math.clamp(_stiffnessScale, 0.2f, 3.0f);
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
            // 風速がほぼ 0（無風かつガスト非発火）のときは乱流振幅を 0 に抑える
            float effectiveTurbulence = effectiveSpeed > 0.01f
                ? _windTurbulenceAmplitude + (_gustPeakBoostMetersPerSec * 0.35f) * gustEnvelope
                : 0.0f;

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
            if (IsUsingCharacterRig)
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
                    HeadLocalRotation = quaternion.identity,
                    TieFrame = tie
                };
            }

            if (_characterRigBinding != null)
            {
                // 未検証または SI 検証失敗の HS2 リグが接続されている間はダミーリグへフォールバックせず現在姿勢を維持する
                return _currMotionSample;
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
                    HeadLocalRotation = quaternion.identity,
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

        private BodySdfRigPair BuildVisualBodySdfRigPair(in MotionFrameSample prev, in MotionFrameSample curr)
        {
            if (IsUsingCharacterRig && _hasBonePoseSnapshot)
            {
                return _characterRigBinding.BuildBodySdfRigPair(_prevBonePose, _currBonePose);
            }

            if (_characterRigBinding != null)
            {
                return BodySdfRigPair.Empty;
            }

            if (_motionDriver != null)
            {
                return _motionDriver.BuildBodySdfRigPair(prev, curr);
            }

            return StandardMotionDriver.BuildUpperBodySdfRigPair(prev, curr, 0.03f);
        }

        private BodySdfRigPair BuildSolverBodySdfRigPair(in MotionFrameSample prev, in MotionFrameSample curr)
        {
            if (!_enableBodySdfCollision)
            {
                return BodySdfRigPair.Empty;
            }

            return BuildVisualBodySdfRigPair(prev, curr);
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
            BodySdfRigPair stationarySdf = BuildSolverBodySdfRigPair(_currMotionSample, _currMotionSample);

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
