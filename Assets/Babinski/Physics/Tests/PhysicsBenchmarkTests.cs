using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// 確定設計仕様書 v2 第4章・AGENTS.md 第2章に定める NUnit 物理検証ベンチマーク 4本および KPI 検証スイート。
    /// すべて UnityEngine 非依存・完全合成フィクスチャで決定論的に実行される。
    /// </summary>
    public sealed class PhysicsBenchmarkTests
    {
        private const float GravityMagnitude = 9.81f;

        /// <summary>
        /// Test 1（垂下鎖の固有周期）:
        /// R=1, L=0.40 m、一様密度・曲げ剛性ゼロ・空気抵抗ゼロ・初期角 5° 解放で、
        /// 1次固有周期 T1 がベッセル解析解 5.225 * sqrt(L / g) の ±3% 以内であること。
        /// </summary>
        [Test]
        public void Test1_HangingChain_FirstNaturalPeriodWithin3PercentOfBesselAnalytic()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f;
            profile.MassTipRatio = 1.0f;
            profile.BendingStiffnessRoot = 0.0f;
            profile.BendingStiffnessTip = 0.0f;
            profile.Wetness = 0.0f;

            SolverConfig config = SolverConfig.Default;
            config.FixedSubstepDt = 1.0f / 960.0f;
            config.ConstraintIterations = 2;
            config.Gravity = new float3(0.0f, -GravityMagnitude, 0.0f);
            config.ConstraintDampingBeta = 0.0f;
            config.DragLinearNormal = 0.0f;
            config.DragLinearTangent = 0.0f;
            config.DragQuadNormal = 0.0f;
            config.DragQuadTangent = 0.0f;

            float initialAngleRad = math.radians(5.0f);
            float3 initialDir = new float3(math.sin(initialAngleRad), -math.cos(initialAngleRad), 0.0f);
            quaternion initialRot = quaternion.LookRotationSafe(initialDir, new float3(0.0f, 0.0f, 1.0f));
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), initialRot);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            float dt = config.FixedSubstepDt;
            int totalSteps = (int)math.round(6.0f / dt); // 約 5.7 周期分
            float[] tipX = new float[totalSteps];

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

            for (int k = 0; k < totalSteps; k++)
            {
                solver.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                tipX[k] = solver.State.Positions[tipIdx].x - tie.Position.x;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), "Hanging chain produced non-finite state.");

            float measuredPeriod = PhysicsKpiMetrics.EstimateFundamentalPeriodSeconds(tipX, dt, 0.0f, 0.50f);
            float analyticPeriod = 5.225f * math.sqrt(profile.LengthMeters / GravityMagnitude);
            float relError = math.abs(measuredPeriod - analyticPeriod) / analyticPeriod;

            Assert.IsTrue(math.isfinite(measuredPeriod), "Failed to detect oscillation period for hanging chain.");
            Assert.LessOrEqual(
                relError,
                0.03f,
                $"Hanging chain T1={measuredPeriod:F4}s vs analytic={analyticPeriod:F4}s (relError={relError:P2} > 3%).");
        }

        /// <summary>
        /// Test 2（急振り返りの非伸縮性）:
        /// 0.2 秒で 90° 急旋回・急停止させた全サブステップにおいて、全ロッドの全長相対誤差が 0.5% 未満であること。
        /// </summary>
        [Test]
        public void Test2_Sudden90DegreeTurn_InextensibilityBelowHalfPercentAcrossAllSubsteps()
        {
            HairProfile profile = HairProfile.Default; // R=16, N=20, L=0.40 m
            SolverConfig config = SolverConfig.Default; // dt = 1/960 s
            float dt = config.FixedSubstepDt;
            const float headRadius = 0.10f;
            const float turnDuration = 0.20f;
            const float totalDuration = 0.60f; // 0.20 s 急旋回 + 0.40 s 急停止ホールド

            TieFrame initialTie = MakeHeadOrbitalTie(0.0f, headRadius);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Temp);

            int totalSubsteps = (int)math.round(totalDuration / dt);
            float maxLengthError = 0.0f;
            int worstSubstep = -1;

            TieFrame prevTie = initialTie;
            for (int k = 1; k <= totalSubsteps; k++)
            {
                float t = k * dt;
                float progress = math.clamp(t / turnDuration, 0.0f, 1.0f);
                float yawRad = progress * (0.5f * math.PI);
                TieFrame currTie = MakeHeadOrbitalTie(yawRad, headRadius);
                TieFramePair pair = new TieFramePair(prevTie, currTie);

                solver.StepSubsteps(1, dt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"Non-finite state at substep {k}.");

                float stepErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters);
                if (stepErr > maxLengthError)
                {
                    maxLengthError = stepErr;
                    worstSubstep = k;
                }

                prevTie = currTie;
            }

            Assert.Less(
                maxLengthError,
                0.005f,
                $"Inextensibility violated: max length error={maxLengthError:P3} at substep {worstSubstep} (>= 0.5%).");
        }

        /// <summary>
        /// Test 3（タイムステップ収束性）:
        /// dt = 1/480, 1/960, 1/1920 s で同一動的モーションを実行し、
        /// 毛先軌跡 L2 誤差が単調減少し、1/960 と 1/1920 の差が 3 mm (0.003 m) 以内であること。
        /// </summary>
        [Test]
        public void Test3_TimestepConvergence_TipTrajectoryL2MonotonicAndWithin3mm()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig baseConfig = SolverConfig.Default;

            const float frameDt = 1.0f / 60.0f;
            const int frameCount = 36; // 0.60 s の動的旋回＋重力落下モーション

            float3[] traj480 = SimulateTipTrajectory(profile, baseConfig, substepsPerFrame: 8, frameDt, frameCount);
            float3[] traj960 = SimulateTipTrajectory(profile, baseConfig, substepsPerFrame: 16, frameDt, frameCount);
            float3[] traj1920 = SimulateTipTrajectory(profile, baseConfig, substepsPerFrame: 32, frameDt, frameCount);
            float3[] traj3840Ref = SimulateTipTrajectory(profile, baseConfig, substepsPerFrame: 64, frameDt, frameCount);

            float err480VsRef = PhysicsKpiMetrics.ComputeTrajectoryL2Error(traj480, traj3840Ref);
            float err960VsRef = PhysicsKpiMetrics.ComputeTrajectoryL2Error(traj960, traj3840Ref);
            float err1920VsRef = PhysicsKpiMetrics.ComputeTrajectoryL2Error(traj1920, traj3840Ref);

            float diff480To960 = PhysicsKpiMetrics.ComputeTrajectoryL2Error(traj480, traj960);
            float diff960To1920 = PhysicsKpiMetrics.ComputeTrajectoryL2Error(traj960, traj1920);

            Assert.Less(
                err960VsRef,
                err480VsRef,
                $"Expected monotonic convergence vs 1/3840 ref: err960={err960VsRef:F6}m >= err480={err480VsRef:F6}m.");
            Assert.Less(
                err1920VsRef,
                err960VsRef,
                $"Expected monotonic convergence vs 1/3840 ref: err1920={err1920VsRef:F6}m >= err960={err960VsRef:F6}m.");
            Assert.Less(
                diff960To1920,
                diff480To960,
                $"Expected Cauchy convergence: diff(960,1920)={diff960To1920:F6}m >= diff(480,960)={diff480To960:F6}m.");
            Assert.LessOrEqual(
                diff960To1920,
                0.003f,
                $"Tip trajectory L2 difference between 1/960 and 1/1920 was {diff960To1920 * 1000f:F2} mm (> 3 mm).");
        }

        /// <summary>
        /// Test 4（8の字パラメトリック共振）:
        /// 純粋な上下正弦振動（2.6 Hz・片振幅 0.04 m）＋開始時のみ横 1 mm 摂動で、
        /// 左右へ定常片振幅 0.08 m 以上の安定した 8 の字（2:1 分数調波）スイングへ自然遷移すること。
        /// </summary>
        [Test]
        public void Test4_FigureEightParametricResonance_PureVerticalExcitationGrowsLateralSwing()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            const float driveFrequencyHz = 2.6f;
            const float verticalHalfAmplitude = 0.04f;
            const float initialLateralPerturbationMeters = 0.001f; // 1 mm
            const float totalExcitationSeconds = 10.0f;
            const float steadyStartSeconds = 6.0f;

            TieFrame baseTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(baseTie);

            using var solver = new PonytailSolver(profile, config, baseTie, Allocator.Temp);

            // 重力下で静定させてから、初期 1 mm の微小横摂動のみを与える（伸縮ショックなしの微小 Z 軸回転）
            int settleSteps = (int)math.round(1.5f / dt);
            solver.StepSubsteps(settleSteps, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);
            float tipDropY = math.max(0.05f, baseTie.Position.y - solver.State.Positions[tipIdx].y);
            float tiltAngleRad = math.atan2(initialLateralPerturbationMeters, tipDropY);
            PhysicsKpiMeasurer.ApplyRigidLateralTiltAroundTie(solver.State, baseTie.Position, tiltAngleRad);

            float actualInitialTipX = math.abs(solver.State.Positions[tipIdx].x - baseTie.Position.x);
            Assert.AreEqual(initialLateralPerturbationMeters, actualInitialTipX, 1.5e-4f, "Initial perturbation must be 1 mm.");

            // 純粋な上下正弦振動のみを印加（横方向強制入力は厳密にゼロ）
            int totalSteps = (int)math.round(totalExcitationSeconds / dt);
            int steadyStartIndex = (int)math.round(steadyStartSeconds / dt);
            float[] tipLateralX = new float[totalSteps];
            float omega = 2.0f * math.PI * driveFrequencyHz;
            float maxSteadyLengthError = 0.0f;

            TieFrame prevTie = baseTie;
            for (int k = 0; k < totalSteps; k++)
            {
                float t = (k + 1) * dt;
                float dy = verticalHalfAmplitude * math.sin(omega * t);
                TieFrame currTie = new TieFrame(baseTie.Position + new float3(0.0f, dy, 0.0f), baseTie.Rotation);
                TieFramePair pair = new TieFramePair(prevTie, currTie);

                solver.StepSubsteps(1, dt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                tipLateralX[k] = solver.State.Positions[tipIdx].x - baseTie.Position.x;

                if (k >= steadyStartIndex)
                {
                    Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"Non-finite state during resonance at step {k}.");
                    maxSteadyLengthError = math.max(
                        maxSteadyLengthError,
                        PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
                }

                prevTie = currTie;
            }

            LateralSwingStats stats = PhysicsKpiMetrics.MeasureSteadyStateLateralSwing(tipLateralX, dt, steadyStartIndex, 0.30f);

            Assert.GreaterOrEqual(
                stats.HalfAmplitude,
                0.08f,
                $"Parametric resonance steady lateral half-amplitude was {stats.HalfAmplitude * 100f:F2} cm (< 8 cm).");
            Assert.Greater(stats.PositiveHalfAmplitude, 0.05f, "Steady swing must cross well into +X.");
            Assert.Greater(stats.NegativeHalfAmplitude, 0.05f, "Steady swing must cross well into -X.");
            Assert.Greater(stats.Max, 0.05f, "Steady swing must cross well into +X.");
            Assert.Less(stats.Min, -0.05f, "Steady swing must cross well into -X.");
            Assert.IsTrue(math.isfinite(stats.EstimatedPeriodSeconds), "Failed to detect steady lateral period.");
            Assert.That(
                stats.EstimatedPeriodSeconds,
                Is.InRange(0.55f, 1.00f),
                $"Expected 2:1 subharmonic figure-eight lateral period near {2.0f / driveFrequencyHz:F3}s, got {stats.EstimatedPeriodSeconds:F3}s.");
            Assert.Less(maxSteadyLengthError, 0.005f, $"Steady resonance length error was {maxSteadyLengthError:P3}.");
        }

        /// <summary>
        /// KPI 信号解析ヘルパー自体が解析波形（正弦波・減衰余弦波・遅延パルス）に対して正確に動作することを検証する。
        /// </summary>
        [Test]
        public void PhysicsKpiMetrics_SignalAnalyzersMatchAnalyticWaveforms()
        {
            const float dt = 1.0f / 500.0f;
            const int n = 3000; // 6.0 s

            // 1. 既知周期 T = 0.80 s の正弦波
            float[] sine = new float[n];
            for (int i = 0; i < n; i++)
            {
                sine[i] = math.sin(2.0f * math.PI * (i * dt) / 0.80f);
            }

            float estPeriod = PhysicsKpiMetrics.EstimateFundamentalPeriodSeconds(sine, dt, 0.0f, 0.20f);
            Assert.AreEqual(0.80f, estPeriod, 0.005f);

            // 2. 既知減衰率（e^(-t / tau) が t = ln(10) * tau ≈ 2.3026 s で 10% になる波形、tau = 1.0 s）
            float[] damped = new float[n];
            float[] dampedSlow = new float[n];
            float[] pureExp = new float[n];
            for (int i = 0; i < n; i++)
            {
                float t = i * dt;
                float env = math.exp(-t);
                damped[i] = env * math.cos(2.0f * math.PI * 1.5f * t);
                dampedSlow[i] = env * math.cos(2.0f * math.PI * 1.0f * t);
                pureExp[i] = env;
            }

            float decay10 = PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(damped, dt, 0.10f, 0.0f);
            float decay10Slow = PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(dampedSlow, dt, 0.10f, 0.0f);
            float decay10Exp = PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(pureExp, dt, 0.10f, 0.0f);
            Assert.AreEqual(2.3026f, decay10, 0.03f, $"Peak-envelope decay time mismatch: got {decay10:F4}s vs 2.3026s.");
            Assert.AreEqual(2.3026f, decay10Slow, 0.03f, $"Peak-envelope decay time (1 Hz) mismatch: got {decay10Slow:F4}s vs 2.3026s.");
            Assert.AreEqual(2.3026f, decay10Exp, 0.01f, $"Pure exponential decay time mismatch: got {decay10Exp:F4}s vs 2.3026s.");

            // 3. 既知遅延 0.080 s のシフト済みガウスパルス（非ゼロ初期オフセット付きでも正確に推定できること）
            float[] rootPulse = new float[500];
            float[] tipPulse = new float[500];
            float[] rootOffsetPulse = new float[500];
            float[] tipOffsetPulse = new float[500];
            for (int i = 0; i < 500; i++)
            {
                float t = i * dt;
                float uRoot = (t - 0.10f) / 0.02f;
                float uTip = (t - 0.18f) / 0.02f;
                rootPulse[i] = math.exp(-0.5f * uRoot * uRoot);
                tipPulse[i] = 0.7f * math.exp(-0.5f * uTip * uTip);
                rootOffsetPulse[i] = 2.5f + rootPulse[i];
                tipOffsetPulse[i] = -1.2f + tipPulse[i];
            }

            float onsetDelay = PhysicsKpiMetrics.EstimateOnsetPropagationDelaySeconds(rootPulse, tipPulse, dt, 0.20f);
            float xcorrDelay = PhysicsKpiMetrics.EstimateCrossCorrelationLagSeconds(rootPulse, tipPulse, dt, 0.30f);
            float onsetDelayWithOffset = PhysicsKpiMetrics.EstimateOnsetPropagationDelaySeconds(rootOffsetPulse, tipOffsetPulse, dt, 0.20f);
            float xcorrDelayWithOffset = PhysicsKpiMetrics.EstimateCrossCorrelationLagSeconds(rootOffsetPulse, tipOffsetPulse, dt, 0.30f);
            Assert.AreEqual(0.080f, onsetDelay, 0.004f);
            Assert.AreEqual(0.080f, xcorrDelay, 0.004f);
            Assert.AreEqual(0.080f, onsetDelayWithOffset, 0.004f);
            Assert.AreEqual(0.080f, xcorrDelayWithOffset, 0.004f);

            // 4. 非対称な左右スイング波形に対して左右別の片振幅を正確に分離できること
            float[] asymmetricSwing = new float[600];
            for (int i = 0; i < asymmetricSwing.Length; i++)
            {
                float s = math.sin(2.0f * math.PI * (i * dt) / 0.60f);
                asymmetricSwing[i] = s >= 0.0f ? 0.12f * s : 0.07f * s;
            }

            LateralSwingStats asymStats = PhysicsKpiMetrics.MeasureSteadyStateLateralSwing(asymmetricSwing, dt, 0, 0.20f);
            Assert.AreEqual(0.12f, asymStats.PositiveHalfAmplitude, 1e-3f);
            Assert.AreEqual(0.07f, asymStats.NegativeHalfAmplitude, 1e-3f);
            Assert.AreEqual(0.095f, asymStats.HalfAmplitude, 1e-3f);
        }

        /// <summary>
        /// 実物レンジ KPI 計測ヘルパーが既定ポニーテール設定で有限かつ物理的に妥当な KPI 値を返すことを検証する。
        /// </summary>
        [Test]
        public void PhysicsKpiMeasurer_StandardDefaultProfile_ProducesFinitePhysicalRangeKpis()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;

            PonytailKpiReport report = PhysicsKpiMeasurer.MeasureStandardPonytailKpis(profile, config);

            Assert.IsTrue(report.IsAllFinite, "Standard KPI measurement produced non-finite state or KPI.");
            Assert.IsTrue(math.isfinite(report.MaxLengthErrorRatio), "MaxLengthErrorRatio must be finite.");
            Assert.Less(report.MaxLengthErrorRatio, 0.005f, $"KPI run length error was {report.MaxLengthErrorRatio:P3}.");
            Assert.IsTrue(math.isfinite(report.NaturalPeriodSeconds), "NaturalPeriodSeconds must be finite.");
            Assert.That(report.NaturalPeriodSeconds, Is.InRange(0.45f, 1.60f));
            Assert.IsTrue(math.isfinite(report.DecayTimeTo10PercentSeconds), "DecayTimeTo10PercentSeconds must be finite.");
            Assert.Greater(report.DecayTimeTo10PercentSeconds, 0.20f);
            Assert.IsTrue(math.isfinite(report.OnsetPropagationDelaySeconds), "OnsetPropagationDelaySeconds must be finite.");
            Assert.That(report.OnsetPropagationDelaySeconds, Is.InRange(0.002f, 0.35f));
            Assert.IsTrue(math.isfinite(report.CrossCorrelationDelaySeconds), "CrossCorrelationDelaySeconds must be finite.");
        }

        /// <summary>
        /// 仕様書 §4.2 の実物レンジ KPI（固有周期 0.80-1.05 s、10% 減衰時間 2.0-3.5 s、伝播遅延 40-100 ms）を
        /// 合格条件として強制するテスト。
        /// </summary>
        [Test]
        public void PhysicsKpiMeasurer_StandardDefaultProfile_MeetsSpecSection42RealWorldKpiRanges()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;

            PonytailKpiReport report = PhysicsKpiMeasurer.MeasureStandardPonytailKpis(profile, config);

            Assert.IsTrue(report.IsAllFinite, "Section 4.2 KPI run produced non-finite state or KPI.");
            Assert.IsTrue(math.isfinite(report.MaxLengthErrorRatio), "MaxLengthErrorRatio must be finite.");
            Assert.Less(report.MaxLengthErrorRatio, 0.005f, $"KPI run length error was {report.MaxLengthErrorRatio:P3}.");

            Assert.IsTrue(math.isfinite(report.NaturalPeriodSeconds), "NaturalPeriodSeconds must be finite.");
            Assert.That(
                report.NaturalPeriodSeconds,
                Is.InRange(0.80f, 1.05f),
                $"Spec §4.2 natural period must be in [0.80, 1.05] s, got {report.NaturalPeriodSeconds:F4} s.");

            Assert.IsTrue(math.isfinite(report.DecayTimeTo10PercentSeconds), "DecayTimeTo10PercentSeconds must be finite.");
            Assert.That(
                report.DecayTimeTo10PercentSeconds,
                Is.InRange(2.0f, 3.5f),
                $"Spec §4.2 10% decay time must be in [2.0, 3.5] s, got {report.DecayTimeTo10PercentSeconds:F4} s.");

            Assert.IsTrue(math.isfinite(report.OnsetPropagationDelaySeconds), "OnsetPropagationDelaySeconds must be finite.");
            Assert.That(
                report.OnsetPropagationDelaySeconds,
                Is.InRange(0.040f, 0.100f),
                $"Spec §4.2 propagation delay must be in [0.040, 0.100] s, got {report.OnsetPropagationDelaySeconds * 1000f:F2} ms.");

            Assert.IsTrue(math.isfinite(report.CrossCorrelationDelaySeconds), "CrossCorrelationDelaySeconds must be finite.");
        }

        [Test]
        public void PhysicsKpiMeasurer_CreateSingleRepresentativeRodProfile_UsesSanitizedTotalMass()
        {
            HairProfile invalidBundle = HairProfile.Default;
            invalidBundle.RodCount = 16;
            invalidBundle.TotalMassKg = -5.0f;

            HairProfile single = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(invalidBundle);
            Assert.AreEqual(1, single.RodCount);
            Assert.IsTrue(math.isfinite(single.TotalMassKg));
            Assert.Greater(single.TotalMassKg, 0.0f);
        }

        private static float3[] SimulateTipTrajectory(
            in HairProfile profile,
            in SolverConfig baseConfig,
            int substepsPerFrame,
            float frameDt,
            int frameCount)
        {
            SolverConfig config = baseConfig;
            config.FixedSubstepDt = frameDt / substepsPerFrame;
            const float headRadius = 0.10f;

            TieFrame initialTie = MakeHeadOrbitalTie(0.0f, headRadius);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Temp);
            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

            float3[] trajectory = new float3[frameCount];
            TieFrame prevTie = initialTie;

            for (int f = 0; f < frameCount; f++)
            {
                float t = (f + 1) * frameDt;
                float u = math.clamp(t / 0.30f, 0.0f, 1.0f);
                // 滑らかな 60° 旋回（3u^2 - 2u^3）＋ 0.30 s 以降の停止減衰
                float smooth = u * u * (3.0f - 2.0f * u);
                float yawRad = smooth * math.radians(60.0f);

                TieFrame currTie = MakeHeadOrbitalTie(yawRad, headRadius);
                TieFramePair pair = new TieFramePair(prevTie, currTie);

                solver.StepSubsteps(substepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"Non-finite state at frame {f}, substeps={substepsPerFrame}.");

                trajectory[f] = solver.State.Positions[tipIdx];
                prevTie = currTie;
            }

            return trajectory;
        }

        private static TieFrame MakeHeadOrbitalTie(float yawRadians, float headRadius)
        {
            quaternion rot = quaternion.RotateY(yawRadians);
            float3 pos = new float3(0.0f, 1.5f, 0.0f) + math.mul(rot, new float3(0.0f, 0.0f, headRadius));
            return new TieFrame(pos, rot);
        }
    }
}
