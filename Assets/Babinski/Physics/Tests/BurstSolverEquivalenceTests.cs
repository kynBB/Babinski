using System;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Interaction;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// BurstCompile 対応 <see cref="PonytailSubstepBurstJob"/> と既存マネージドソルバ（<see cref="SolverExecutionMode.Managed"/>）の
    /// 数値等価性・Job スケジュール安全性・例外契約・主要物理ベンチマーク整合を検証する NUnit スイート。
    /// すべて完全合成フィクスチャのみで決定論的に実行される。
    /// </summary>
    public sealed class BurstSolverEquivalenceTests
    {
        private const float PositionToleranceMeters = 1.0e-4f;
        private const float VelocityToleranceMetersPerSec = 2.0e-3f;
        private const float OrientationDotMin = 0.99995f;
        private const float AngularVelocityToleranceRadPerSec = 1.0e-2f;

        [Test]
        public void BurstJob_DefaultModeIsBurstAndAcceptsTempAllocatorWithoutError()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 12;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(profile, SolverConfig.Default, tie, Allocator.Temp);

            // Issue #102: 既定 ExecutionMode を BurstParallelFor へ切替（RodCount=4 は ParallelFor 経路で実行）
            Assert.AreEqual(SolverExecutionMode.BurstParallelFor, solver.ExecutionMode);
            Assert.DoesNotThrow(() =>
                solver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
            Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, solver.LastBurstParallelDispatchPath);
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.AreEqual(16, solver.LastSubstepCount);

            // Allocator.TempJob も Job 安全な Persistent へ昇格され、複数フレーム寿命で問題なく動作することを確認
            using var tempJobSolver = new PonytailSolver(profile, SolverConfig.Default, tie, Allocator.TempJob);
            Assert.AreEqual(SolverExecutionMode.BurstParallelFor, tempJobSolver.ExecutionMode);
            Assert.DoesNotThrow(() =>
                tempJobSolver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
            Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, tempJobSolver.LastBurstParallelDispatchPath);
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(tempJobSolver.State));
            Assert.AreEqual(16, tempJobSolver.LastSubstepCount);
        }

        [Test]
        public void DefaultExecutionMode_IsBurstParallelFor_DispatchesParallelAndFallbackAndMatchesBurstJobBitExact()
        {
            bool prevDebugger = JobsUtility.JobDebuggerEnabled;
            try
            {
                JobsUtility.JobDebuggerEnabled = true;

                SolverConfig config = SolverConfig.Default;
                const float frameDt = 1.0f / 60.0f;
                TieFrame startTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
                TieFrame endTie = new TieFrame(new float3(0.05f, 1.51f, -0.03f), quaternion.RotateY(math.radians(24.0f)));
                TieFramePair tiePair = new TieFramePair(startTie, endTie);
                BodySdfRigPair bodyRig = BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                    new float3(0.0f, 1.25f, 0.08f),
                    quaternion.identity,
                    new float3(0.03f, 1.26f, 0.06f),
                    quaternion.RotateY(math.radians(15.0f)));

                // 1. 並列既定経路 (16x20 >= MinParallelForRodCount) vs 明示 BurstJob の 0-ULP ビット完全一致
                HairProfile parallelProfile = HairProfile.Default;
                parallelProfile.RodCount = 16;
                parallelProfile.SegmentsPerRod = 20;

                using (var defaultSolver = new PonytailSolver(parallelProfile, config, startTie, Allocator.Persistent))
                using (var explicitBurstJob = new PonytailSolver(parallelProfile, config, startTie, Allocator.Persistent, SolverExecutionMode.BurstJob))
                {
                    Assert.AreEqual(SolverExecutionMode.BurstParallelFor, defaultSolver.ExecutionMode);
                    Assert.AreEqual(SolverExecutionMode.BurstJob, explicitBurstJob.ExecutionMode);

                    for (int f = 0; f < 8; f++)
                    {
                        WindField wind = new WindField
                        {
                            BaseVelocity = new float3(1.2f, -0.2f, -0.6f),
                            TurbulenceAmplitude = 0.5f,
                            TurbulenceFrequency = 1.5f,
                            Time = f * frameDt
                        };

                        int stepsDefault = defaultSolver.StepFrame(frameDt, tiePair, bodyRig, wind, Stage2Input.Empty);
                        int stepsBurst = explicitBurstJob.StepFrame(frameDt, tiePair, bodyRig, wind, Stage2Input.Empty);
                        Assert.AreEqual(stepsBurst, stepsDefault);
                        Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, defaultSolver.LastBurstParallelDispatchPath);
                        Assert.AreEqual(BurstParallelDispatchPath.None, explicitBurstJob.LastBurstParallelDispatchPath);
                    }

                    AssertSolversBitExact(explicitBurstJob, defaultSolver, "DefaultParallel16x20_vs_BurstJob");
                }

                // 2. フォールバック既定経路 (3x12 < MinParallelForRodCount) vs 明示 BurstJob の 0-ULP ビット完全一致 + UpdateProfile 遷移 (3 -> 4 -> 3)
                HairProfile profile3 = HairProfile.Default;
                profile3.RodCount = PonytailSolver.MinParallelForRodCount - 1;
                profile3.SegmentsPerRod = 12;

                HairProfile profile4 = HairProfile.Default;
                profile4.RodCount = PonytailSolver.MinParallelForRodCount;
                profile4.SegmentsPerRod = 12;

                using (var fallbackDefault = new PonytailSolver(profile3, config, startTie, Allocator.Persistent))
                using (var fallbackBurstJob = new PonytailSolver(profile3, config, startTie, Allocator.Persistent, SolverExecutionMode.BurstJob))
                {
                    Assert.AreEqual(SolverExecutionMode.BurstParallelFor, fallbackDefault.ExecutionMode);
                    Assert.AreEqual(SolverExecutionMode.BurstJob, fallbackBurstJob.ExecutionMode);

                    for (int f = 0; f < 8; f++)
                    {
                        WindField wind = new WindField
                        {
                            BaseVelocity = new float3(-0.8f, 0.1f, 0.5f),
                            TurbulenceAmplitude = 0.35f,
                            TurbulenceFrequency = 1.3f,
                            Time = f * frameDt
                        };

                        int stepsDefault = fallbackDefault.StepFrame(frameDt, tiePair, bodyRig, wind, Stage2Input.Empty);
                        int stepsBurst = fallbackBurstJob.StepFrame(frameDt, tiePair, bodyRig, wind, Stage2Input.Empty);
                        Assert.AreEqual(stepsBurst, stepsDefault);
                        Assert.AreEqual(BurstParallelDispatchPath.SingleJobFallback, fallbackDefault.LastBurstParallelDispatchPath);
                        Assert.AreEqual(BurstParallelDispatchPath.None, fallbackBurstJob.LastBurstParallelDispatchPath);
                    }

                    AssertSolversBitExact(fallbackBurstJob, fallbackDefault, "DefaultFallback3x12_vs_BurstJob");

                    // UpdateProfile 遷移: 3 -> 4 -> 3
                    fallbackDefault.UpdateProfile(profile4, startTie);
                    Assert.AreEqual(BurstParallelDispatchPath.None, fallbackDefault.LastBurstParallelDispatchPath);
                    fallbackDefault.StepFrame(frameDt, tiePair, bodyRig, WindField.Calm, Stage2Input.Empty);
                    Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, fallbackDefault.LastBurstParallelDispatchPath);

                    fallbackDefault.UpdateProfile(profile3, startTie);
                    Assert.AreEqual(BurstParallelDispatchPath.None, fallbackDefault.LastBurstParallelDispatchPath);
                    fallbackDefault.StepFrame(frameDt, tiePair, bodyRig, WindField.Calm, Stage2Input.Empty);
                    Assert.AreEqual(BurstParallelDispatchPath.SingleJobFallback, fallbackDefault.LastBurstParallelDispatchPath);
                }

                // 3. 既定 BurstParallelFor における不正コンプライアンス例外契約（並列・フォールバック双方で LastBurstParallelDispatchPath 非汚染）
                AssertDefaultInvalidComplianceDoesNotPolluteDispatchPath(profile4, config, startTie, tiePair, "Parallel4");
                AssertDefaultInvalidComplianceDoesNotPolluteDispatchPath(profile3, config, startTie, tiePair, "Fallback3");
            }
            finally
            {
                JobsUtility.JobDebuggerEnabled = prevDebugger;
            }
        }

        [Test]
        public void BurstJob_MatchesManaged_SingleRodGravityAndTurbulentWind()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            profile.Wetness = 0.25f;
            profile.RestDarbouxCurvature = new float3(0.35f, -0.20f, 0.15f);

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.RotateX(math.radians(-12.0f)));
            TieFramePair stationary = TieFramePair.Stationary(tie);

            using var managedSolver = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstSolver = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.BurstJob);

            const float frameDt = 1.0f / 60.0f;
            for (int f = 0; f < 30; f++)
            {
                WindField wind = new WindField
                {
                    BaseVelocity = new float3(2.8f, -0.4f, 1.1f),
                    TurbulenceAmplitude = 1.35f,
                    TurbulenceFrequency = 1.7f,
                    Time = f * frameDt
                };

                int stepsM = managedSolver.StepFrame(frameDt, stationary, BodySdfRigPair.Empty, wind, Stage2Input.Empty);
                int stepsB = burstSolver.StepFrame(frameDt, stationary, BodySdfRigPair.Empty, wind, Stage2Input.Empty);
                Assert.AreEqual(stepsM, stepsB);
            }

            AssertStatesEquivalent(managedSolver, burstSolver, "SingleRodGravityAndTurbulentWind");
        }

        [Test]
        public void BurstJob_MatchesManaged_16RodBundleSudden90TurnWith10PrimitiveBodySdfAndTempCustomOffsets()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile profile = HairProfile.Default; // R=16, N=20, L=0.40 m
            profile.Wetness = 0.40f;

            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config); // midpoint SDF + clearance + friction

            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            // Allocator.Temp のカスタム根元オフセットでも BurstJob が例外なく動作し Managed と一致することを検証
            var customOffsets = new NativeArray<float3>(profile.RodCount, Allocator.Temp);
            try
            {
                for (int r = 0; r < profile.RodCount; r++)
                {
                    float angle = (r / (float)profile.RodCount) * (2.0f * math.PI);
                    float rad = 0.004f + 0.006f * ((r % 3) / 2.0f);
                    customOffsets[r] = new float3(math.cos(angle) * rad, math.sin(angle) * rad, 0.0f);
                }

                using var managedSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.Managed);
                using var burstSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
                managedSolver.Reset(initialTie, customOffsets);
                burstSolver.Reset(initialTie, customOffsets);

                const float frameDt = 1.0f / 60.0f;
                HumanoidBonePoseSnapshot prevPose = restPose;
                TieFrame prevTie = initialTie;

                for (int f = 1; f <= 45; f++)
                {
                    float simTime = f * frameDt;
                    HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                    HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                    TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);

                    TieFramePair tiePair = new TieFramePair(prevTie, currTie, customOffsets);
                    BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                    managedSolver.StepFrame(frameDt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);
                    burstSolver.StepFrame(frameDt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);

                    prevPose = currPose;
                    prevTie = currTie;
                }

                AssertStatesEquivalent(managedSolver, burstSolver, "16RodBundleSudden90TurnWithBodySdf");
            }
            finally
            {
                if (customOffsets.IsCreated)
                {
                    customOffsets.Dispose();
                }
            }
        }

        [Test]
        public void BurstJob_MatchesManaged_Stage2GrabPinSlipAndDynamicSphere()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);
            BodySdfRigPair bodyRig = BodySdfBoneRigBuilder.BuildRigPair(restPose, restPose, fit);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = 6;
            profile.SegmentsPerRod = 16;
            profile.LengthMeters = 0.36f;

            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);

            TieFrame tie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 15.0f);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            using var managedSolver = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstSolver = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.BurstJob);

            const float frameDt = 1.0f / 60.0f;

            // 1. 初期静定（0.8 s = 48 フレーム: PR #51/#57 物理下で6本束がクラスタ半径内へ落ち着くまで並走）
            for (int f = 0; f < 48; f++)
            {
                managedSolver.StepFrame(frameDt, stationary, bodyRig, WindField.Calm, Stage2Input.Empty);
                burstSolver.StepFrame(frameDt, stationary, bodyRig, WindField.Calm, Stage2Input.Empty);
            }

            // 2. Stage 2 掴みクラスタ（保持 -> 張力超過すり抜け）＋ 動的球体かき分けを同一入力で並走比較
            int pickNode = 12;
            float3 samplePos = managedSolver.State.Positions[managedSolver.State.GetNodeIndex(0, pickNode)];
            GrabPickHit hit = Stage2RayPicker.PickClosestNode(
                managedSolver.State,
                samplePos + new float3(0.40f, 0.0f, 0.0f),
                new float3(-1.0f, 0.0f, 0.0f),
                0.08f);
            Assert.IsTrue(hit.Valid);

            GrabPinCluster cluster = Stage2RayPicker.BuildPinchCluster(managedSolver.State, hit, maxClusterPins: 4, clusterRadiusMeters: 0.06f);
            Assert.GreaterOrEqual(cluster.Count, 2);

            float3 gentleGoal = tie.Position + new float3(0.10f, -0.16f, -0.14f);
            float3 slipGoal = tie.Position + new float3(0.85f, 0.10f, -0.10f);
            float3 sphereStart = samplePos + new float3(-0.07f, 0.02f, -0.02f);
            float3 sphereEnd = samplePos + new float3(0.06f, 0.02f, -0.02f);

            for (int f = 1; f <= 36; f++)
            {
                bool slipPhase = f > 18;
                float3 goal = slipPhase ? slipGoal : gentleGoal;

                cluster.PrevAnchorWorldPos = cluster.AnchorWorldPos;
                cluster.AnchorWorldPos = Stage2RayPicker.StepGrabAnchor(cluster.AnchorWorldPos, goal, frameDt, maxSpeedMetersPerSec: 4.5f);

                Stage2Input stage2 = Stage2Input.Empty;
                cluster.WriteToStage2Input(ref stage2, compliance: slipPhase ? 0.001f : 0.003f, maxTensionNewtons: 1.5f, active: true);

                float uPrev = math.saturate((f - 1) / 36.0f);
                float uCurr = math.saturate(f / 36.0f);
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = math.lerp(sphereStart, sphereEnd, uPrev),
                    CurrCenter = math.lerp(sphereStart, sphereEnd, uCurr),
                    Radius = 0.024f,
                    Friction = 0.30f,
                    Active = true
                });

                managedSolver.StepFrame(frameDt, stationary, bodyRig, WindField.Calm, stage2);
                burstSolver.StepFrame(frameDt, stationary, bodyRig, WindField.Calm, stage2);
            }

            AssertStatesEquivalent(managedSolver, burstSolver, "Stage2GrabPinSlipAndDynamicSphere");

            // すり抜けフラグと張力テレメトリも完全一致すること
            int slippedBurst = 0;
            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                Assert.AreEqual(
                    managedSolver.State.GrabPinSlipped[p],
                    burstSolver.State.GrabPinSlipped[p],
                    $"GrabPinSlipped[{p}] mismatch between Managed and BurstJob.");
                Assert.AreEqual(
                    managedSolver.State.GrabPinTensionsNewtons[p],
                    burstSolver.State.GrabPinTensionsNewtons[p],
                    5.0e-3f,
                    $"GrabPinTensionsNewtons[{p}] mismatch between Managed and BurstJob.");

                if (burstSolver.State.GrabPinSlipped[p] != 0)
                {
                    slippedBurst++;
                }
            }

            Assert.Greater(slippedBurst, 0, "Slip phase should actually trigger tension slip in both solvers.");
        }

        [Test]
        public void BurstJob_ScheduleCompleteOnWorkerThread_MatchesRunAndManaged()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 12;

            SolverConfig config = SolverConfig.Default;
            TieFrame startTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFrame endTie = new TieFrame(new float3(0.08f, 1.52f, -0.04f), quaternion.RotateY(math.radians(35.0f)));
            TieFramePair tiePair = new TieFramePair(startTie, endTie);
            BodySdfRigPair bodyRig = BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                new float3(0.0f, 1.25f, 0.08f),
                quaternion.identity,
                new float3(0.04f, 1.26f, 0.06f),
                quaternion.RotateY(math.radians(20.0f)));
            WindField wind = new WindField
            {
                BaseVelocity = new float3(1.5f, 0.0f, -0.8f),
                TurbulenceAmplitude = 0.6f,
                TurbulenceFrequency = 1.4f,
                Time = 0.2f
            };

            using var managedSolver = new PonytailSolver(profile, config, startTie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var runSolver = new PonytailSolver(profile, config, startTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var scheduledSolver = new PonytailSolver(profile, config, startTie, Allocator.Persistent, SolverExecutionMode.BurstJob);

            const int substeps = 16;
            float dt = config.FixedSubstepDt;

            managedSolver.StepSubsteps(substeps, dt, tiePair, bodyRig, wind, Stage2Input.Empty);
            runSolver.StepSubsteps(substeps, dt, tiePair, bodyRig, wind, Stage2Input.Empty);

            PonytailSubstepBurstJob job = scheduledSolver.CreateSubstepBurstJob(substeps, dt, tiePair, bodyRig, wind, Stage2Input.Empty);
            JobHandle handle = job.Schedule();
            handle.Complete();

            AssertStateBuffersEquivalent(managedSolver.State, scheduledSolver.State, "ScheduleComplete_vs_Managed");
            AssertStateBuffersEquivalent(runSolver.State, scheduledSolver.State, "ScheduleComplete_vs_Run");
        }

        [Test]
        public void BurstJob_ZeroStiffnessInfiniteRootComplianceAndNaNComplianceGuard_MatchManaged()
        {
            HairProfile chainProfile = HairProfile.Default;
            chainProfile.RodCount = 1;
            chainProfile.SegmentsPerRod = 20;
            chainProfile.MassTipRatio = 1.0f;
            chainProfile.BendingStiffnessRoot = 0.0f;
            chainProfile.BendingStiffnessTip = 0.0f;

            SolverConfig freePivotConfig = SolverConfig.Default;
            freePivotConfig.RootOrientationCompliance = float.PositiveInfinity;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            using var managedSolver = new PonytailSolver(chainProfile, freePivotConfig, tie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstSolver = new PonytailSolver(chainProfile, freePivotConfig, tie, Allocator.Persistent, SolverExecutionMode.BurstJob);

            managedSolver.StepSubsteps(480, freePivotConfig.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            burstSolver.StepSubsteps(480, freePivotConfig.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            AssertStatesEquivalent(managedSolver, burstSolver, "ZeroStiffnessInfiniteRootCompliance");

            // NaN / NegativeInfinity コンプライアンスは BurstJob 経路でも Managed と同様に ArgumentException で拒否すること
            burstSolver.State.BendCompliances[0] = float.NaN;
            Assert.Throws<ArgumentException>(() =>
                burstSolver.StepSubsteps(1, freePivotConfig.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));

            burstSolver.State.ApplyProfileParameters(chainProfile);
            burstSolver.State.TwistCompliances[0] = float.NegativeInfinity;
            Assert.Throws<ArgumentException>(() =>
                burstSolver.StepSubsteps(1, freePivotConfig.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
        }

        [Test]
        public void BurstJob_RootOrientationComplianceSanitizeAndDirectRejectionContract_MatchManaged()
        {
            // Issue #67 / PR #37 §7 旧 m-6 回帰:
            // 1. SolverConfig.Sanitized() 経由の公開エントリでは NaN / -Infinity が既定値化され、
            //    負の有限値は MinRootOrientationCompliance へクランプ、+Infinity は自由ヒンジとして保持される。
            // 2. Sanitized() をバイパスする直接呼び出し層（Managed SolveBendTwistAndRootTridiagonal /
            //    Burst 事前検証 ValidateCompliancesForBurstJob）では NaN / -Infinity を ArgumentException で拒否する。
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 8;

            TieFrame prevTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFrame currTie = new TieFrame(new float3(0.02f, 1.5f, -0.01f), quaternion.RotateX(math.radians(25.0f)));
            TieFramePair tiePair = new TieFramePair(prevTie, currTie);
            float dt = SolverConfig.Default.FixedSubstepDt;

            float[] badCompliances = { float.NaN, float.NegativeInfinity };
            using var defaultRefSolver = new PonytailSolver(profile, SolverConfig.Default, prevTie, Allocator.Persistent, SolverExecutionMode.Managed);
            defaultRefSolver.StepSubsteps(16, dt, tiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            foreach (float badValue in badCompliances)
            {
                SolverConfig badConfig = SolverConfig.Default;
                badConfig.RootOrientationCompliance = badValue;

                using var managedSolver = new PonytailSolver(profile, badConfig, prevTie, Allocator.Persistent, SolverExecutionMode.Managed);
                using var burstSolver = new PonytailSolver(profile, badConfig, prevTie, Allocator.Persistent, SolverExecutionMode.BurstJob);

                Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, managedSolver.Config.RootOrientationCompliance);
                Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, burstSolver.Config.RootOrientationCompliance);

                Assert.DoesNotThrow(() => managedSolver.StepSubsteps(16, dt, tiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                Assert.DoesNotThrow(() => burstSolver.StepSubsteps(16, dt, tiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                AssertStatesEquivalent(managedSolver, burstSolver, $"SanitizedRootCompliance_{badValue}");
                AssertStatesEquivalent(defaultRefSolver, burstSolver, $"SanitizedRootComplianceMatchesDefault_{badValue}");

                // UpdateConfig 経由でも同様に既定値化され等価実行できること
                managedSolver.UpdateConfig(badConfig);
                burstSolver.UpdateConfig(badConfig);
                Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, managedSolver.Config.RootOrientationCompliance);
                Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, burstSolver.Config.RootOrientationCompliance);
                Assert.DoesNotThrow(() => managedSolver.StepSubsteps(4, dt, tiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                Assert.DoesNotThrow(() => burstSolver.StepSubsteps(4, dt, tiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                AssertStatesEquivalent(managedSolver, burstSolver, $"UpdateConfigSanitizedRootCompliance_{badValue}");
            }

            // 負の有限値は MinRootOrientationCompliance へクランプ、+Infinity は保持される
            SolverConfig negFiniteConfig = SolverConfig.Default;
            negFiniteConfig.RootOrientationCompliance = -1.0f;
            using (var managedNeg = new PonytailSolver(profile, negFiniteConfig, prevTie, Allocator.Persistent, SolverExecutionMode.Managed))
            using (var burstNeg = new PonytailSolver(profile, negFiniteConfig, prevTie, Allocator.Persistent, SolverExecutionMode.BurstJob))
            {
                Assert.AreEqual(SolverConfig.MinRootOrientationCompliance, managedNeg.Config.RootOrientationCompliance);
                Assert.AreEqual(SolverConfig.MinRootOrientationCompliance, burstNeg.Config.RootOrientationCompliance);
            }

            SolverConfig posInfConfig = SolverConfig.Default;
            posInfConfig.RootOrientationCompliance = float.PositiveInfinity;
            using (var managedInf = new PonytailSolver(profile, posInfConfig, prevTie, Allocator.Persistent, SolverExecutionMode.Managed))
            using (var burstInf = new PonytailSolver(profile, posInfConfig, prevTie, Allocator.Persistent, SolverExecutionMode.BurstJob))
            {
                Assert.IsTrue(float.IsPositiveInfinity(managedInf.Config.RootOrientationCompliance));
                Assert.IsTrue(float.IsPositiveInfinity(burstInf.Config.RootOrientationCompliance));
            }

            // Sanitized() バイパス時の直接拒否契約（Managed / Burst 事前検証とも NaN / -Infinity を ArgumentException で拒否）
            using var directState = new PonytailState(profile, Allocator.Temp);
            directState.ResetPose(prevTie);
            foreach (float badValue in badCompliances)
            {
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(directState, 0, currTie.Rotation, prevTie.Rotation, badValue, 0.0f, dt));
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(directState, 0, currTie.Rotation, prevTie.Rotation, badValue, 0.0f, 0.0f));
                Assert.Throws<ArgumentException>(() =>
                    PonytailSolver.ValidateCompliancesForBurstJob(directState, badValue));
            }

            Assert.DoesNotThrow(() => PonytailSolver.ValidateCompliancesForBurstJob(directState, SolverConfig.Default.RootOrientationCompliance));
            Assert.DoesNotThrow(() => PonytailSolver.ValidateCompliancesForBurstJob(directState, float.PositiveInfinity));
        }

        [Test]
        public void BurstJob_CustomAndShortRodRootOffsets_BoundaryAndActualRootPlacement_MatchManaged()
        {
            // Issue #67 / PR #37 §7 旧 m-8 補強:
            // - 短い RodRootOffsets（Length=0 / Length=2 < RodCount=4）は Managed / BurstJob 双方で ArgumentException を送出
            // - カスタム RodRootOffsets が Managed / BurstJob 双方の根元位置へ実反映され、既定配置と有意に異なること
            // - 長すぎる RodRootOffsets（Length=6 > RodCount=4）は先頭 RodCount 要素のみ採用し末尾センチネルを無視すること
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 8;

            SolverConfig config = SolverConfig.Default;
            TieFrame prevTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFrame currTie = new TieFrame(new float3(0.05f, 1.52f, -0.03f), quaternion.RotateY(math.radians(30.0f)));
            const float frameDt = 1.0f / 60.0f;
            float dt = config.FixedSubstepDt;

            using var managedSolver = new PonytailSolver(profile, config, prevTie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstSolver = new PonytailSolver(profile, config, prevTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var defaultSolver = new PonytailSolver(profile, config, prevTie, Allocator.Persistent, SolverExecutionMode.Managed);

            // 1. 短い RodRootOffsets 境界（Length = 0 および Length = 2 < RodCount）
            int[] shortLengths = { 0, 2 };
            foreach (int shortLen in shortLengths)
            {
                var shortOffsets = new NativeArray<float3>(shortLen, Allocator.Temp);
                try
                {
                    TieFramePair shortPair = new TieFramePair(prevTie, currTie, shortOffsets);
                    Assert.Throws<ArgumentException>(() => managedSolver.Reset(prevTie, shortOffsets));
                    Assert.Throws<ArgumentException>(() => burstSolver.Reset(prevTie, shortOffsets));
                    Assert.Throws<ArgumentException>(() => managedSolver.StepFrame(frameDt, shortPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                    Assert.Throws<ArgumentException>(() => burstSolver.StepFrame(frameDt, shortPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                    Assert.Throws<ArgumentException>(() => managedSolver.StepSubsteps(1, dt, shortPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                    Assert.Throws<ArgumentException>(() => burstSolver.StepSubsteps(1, dt, shortPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                    Assert.Throws<ArgumentException>(() => burstSolver.CreateSubstepBurstJob(1, dt, shortPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                }
                finally
                {
                    if (shortOffsets.IsCreated)
                    {
                        shortOffsets.Dispose();
                    }
                }
            }

            // 2. カスタム RodRootOffsets の実反映と等価性（既定配置から >= 0.03 m 変位）
            var customOffsets = new NativeArray<float3>(profile.RodCount, Allocator.Temp);
            try
            {
                for (int r = 0; r < profile.RodCount; r++)
                {
                    customOffsets[r] = managedSolver.State.DefaultRodRootOffsets[r] + new float3(0.03f, -0.02f * (r % 2 == 0 ? 1.0f : -1.0f), 0.01f * r);
                }

                managedSolver.Reset(prevTie, customOffsets);
                burstSolver.Reset(prevTie, customOffsets);
                defaultSolver.Reset(prevTie);

                TieFramePair customPair = new TieFramePair(prevTie, currTie, customOffsets);
                TieFramePair defaultPair = new TieFramePair(prevTie, currTie);

                for (int f = 0; f < 10; f++)
                {
                    managedSolver.StepFrame(frameDt, customPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    burstSolver.StepFrame(frameDt, customPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    defaultSolver.StepFrame(frameDt, defaultPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                }

                for (int r = 0; r < profile.RodCount; r++)
                {
                    int n0 = managedSolver.State.GetNodeIndex(r, 0);
                    float3 expectedRoot = currTie.TransformPoint(customOffsets[r]);
                    float3 defaultRoot = currTie.TransformPoint(managedSolver.State.DefaultRodRootOffsets[r]);

                    Assert.Greater(math.distance(expectedRoot, defaultRoot), 0.02f, $"Rod {r} custom offset must meaningfully differ from default.");
                    Assert.LessOrEqual(math.distance(managedSolver.State.Positions[n0], expectedRoot), 1.0e-6f, $"Rod {r} Managed root did not reflect custom offset.");
                    Assert.LessOrEqual(math.distance(burstSolver.State.Positions[n0], expectedRoot), 1.0e-6f, $"Rod {r} BurstJob root did not reflect custom offset.");
                    Assert.Greater(math.distance(burstSolver.State.Positions[n0], defaultSolver.State.Positions[n0]), 0.02f, $"Rod {r} BurstJob root must differ from default-offset run.");
                }

                AssertStatesEquivalent(managedSolver, burstSolver, "CustomRodRootOffsetsActualReflection");
            }
            finally
            {
                if (customOffsets.IsCreated)
                {
                    customOffsets.Dispose();
                }
            }

            // 3. 余長 RodRootOffsets（Length = 6 > RodCount = 4、末尾センチネル無視）
            var longOffsets = new NativeArray<float3>(profile.RodCount + 2, Allocator.Temp);
            try
            {
                for (int r = 0; r < profile.RodCount; r++)
                {
                    longOffsets[r] = managedSolver.State.DefaultRodRootOffsets[r] + new float3(-0.025f, 0.015f, 0.005f * r);
                }

                longOffsets[profile.RodCount] = new float3(100.0f, 100.0f, 100.0f);
                longOffsets[profile.RodCount + 1] = new float3(-100.0f, -100.0f, -100.0f);

                managedSolver.Reset(prevTie, longOffsets);
                burstSolver.Reset(prevTie, longOffsets);
                TieFramePair longPair = new TieFramePair(prevTie, currTie, longOffsets);

                Assert.DoesNotThrow(() => managedSolver.StepSubsteps(4, dt, longPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
                Assert.DoesNotThrow(() => burstSolver.StepSubsteps(4, dt, longPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));

                for (int r = 0; r < profile.RodCount; r++)
                {
                    int n0 = managedSolver.State.GetNodeIndex(r, 0);
                    float3 expectedRoot = currTie.TransformPoint(longOffsets[r]);
                    Assert.LessOrEqual(math.distance(managedSolver.State.Positions[n0], expectedRoot), 1.0e-6f);
                    Assert.LessOrEqual(math.distance(burstSolver.State.Positions[n0], expectedRoot), 1.0e-6f);
                }

                AssertStatesEquivalent(managedSolver, burstSolver, "OverLengthRodRootOffsetsIgnoredSentinels");
            }
            finally
            {
                if (longOffsets.IsCreated)
                {
                    longOffsets.Dispose();
                }
            }
        }

        private static void AssertStatesEquivalent(PonytailSolver expectedManaged, PonytailSolver actualBurst, string scenario)
        {
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(expectedManaged.State), $"{scenario}: Managed state non-finite.");
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(actualBurst.State), $"{scenario}: BurstJob state non-finite.");
            Assert.AreEqual(expectedManaged.TotalSimulatedTime, actualBurst.TotalSimulatedTime, 1.0e-9, $"{scenario}: TotalSimulatedTime mismatch.");
            Assert.AreEqual(expectedManaged.LastSubstepCount, actualBurst.LastSubstepCount, $"{scenario}: LastSubstepCount mismatch.");
            Assert.LessOrEqual(
                math.distance(expectedManaged.LastEvaluatedTieFrame.Position, actualBurst.LastEvaluatedTieFrame.Position),
                1.0e-6f,
                $"{scenario}: LastEvaluatedTieFrame.Position mismatch.");
            Assert.GreaterOrEqual(
                math.abs(math.dot(expectedManaged.LastEvaluatedTieFrame.Rotation.value, actualBurst.LastEvaluatedTieFrame.Rotation.value)),
                0.99999f,
                $"{scenario}: LastEvaluatedTieFrame.Rotation mismatch.");

            AssertStateBuffersEquivalent(expectedManaged.State, actualBurst.State, scenario);
        }

        private static void AssertStateBuffersEquivalent(PonytailState expected, PonytailState actual, string scenario)
        {
            Assert.AreEqual(expected.TotalNodeCount, actual.TotalNodeCount);
            Assert.AreEqual(expected.TotalSegmentCount, actual.TotalSegmentCount);

            float maxPosDiff = 0.0f;
            float maxVelDiff = 0.0f;
            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                maxPosDiff = math.max(maxPosDiff, math.distance(expected.Positions[i], actual.Positions[i]));
                maxVelDiff = math.max(maxVelDiff, math.distance(expected.Velocities[i], actual.Velocities[i]));
            }

            float minRotDot = 1.0f;
            float maxAngVelDiff = 0.0f;
            for (int j = 0; j < expected.TotalSegmentCount; j++)
            {
                float dot = math.abs(math.dot(expected.Orientations[j].value, actual.Orientations[j].value));
                minRotDot = math.min(minRotDot, dot);
                maxAngVelDiff = math.max(maxAngVelDiff, math.distance(expected.AngularVelocities[j], actual.AngularVelocities[j]));
            }

            Assert.LessOrEqual(maxPosDiff, PositionToleranceMeters, $"{scenario}: max position diff={maxPosDiff:E3} m exceeded {PositionToleranceMeters:E1} m.");
            Assert.LessOrEqual(maxVelDiff, VelocityToleranceMetersPerSec, $"{scenario}: max velocity diff={maxVelDiff:E3} m/s exceeded {VelocityToleranceMetersPerSec:E1} m/s.");
            Assert.GreaterOrEqual(minRotDot, OrientationDotMin, $"{scenario}: min orientation |dot|={minRotDot:F6} fell below {OrientationDotMin:F5}.");
            Assert.LessOrEqual(maxAngVelDiff, AngularVelocityToleranceRadPerSec, $"{scenario}: max angular velocity diff={maxAngVelDiff:E3} rad/s exceeded {AngularVelocityToleranceRadPerSec:E1} rad/s.");
        }

        private static void AssertDefaultInvalidComplianceDoesNotPolluteDispatchPath(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame startTie,
            in TieFramePair tiePair,
            string label)
        {
            SolverConfig localConfig = config;
            TieFramePair localTiePair = tiePair;
            using var solver = new PonytailSolver(profile, localConfig, startTie, Allocator.Persistent);
            Assert.AreEqual(SolverExecutionMode.BurstParallelFor, solver.ExecutionMode, label);

            solver.Reset(startTie);
            Assert.AreEqual(BurstParallelDispatchPath.None, solver.LastBurstParallelDispatchPath, label);
            solver.State.BendCompliances[0] = float.NaN;
            Assert.Throws<ArgumentException>(() =>
                solver.StepSubsteps(1, localConfig.FixedSubstepDt, localTiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty),
                $"{label}: NaN BendCompliance should throw ArgumentException.");
            Assert.AreEqual(BurstParallelDispatchPath.None, solver.LastBurstParallelDispatchPath,
                $"{label}: LastBurstParallelDispatchPath must remain None after NaN ArgumentException.");

            solver.State.ApplyProfileParameters(profile);
            solver.Reset(startTie);
            Assert.AreEqual(BurstParallelDispatchPath.None, solver.LastBurstParallelDispatchPath, label);
            solver.State.TwistCompliances[0] = float.NegativeInfinity;
            Assert.Throws<ArgumentException>(() =>
                solver.StepSubsteps(1, localConfig.FixedSubstepDt, localTiePair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty),
                $"{label}: -Infinity TwistCompliance should throw ArgumentException.");
            Assert.AreEqual(BurstParallelDispatchPath.None, solver.LastBurstParallelDispatchPath,
                $"{label}: LastBurstParallelDispatchPath must remain None after -Infinity ArgumentException.");
        }

        private static void AssertSolversBitExact(PonytailSolver expected, PonytailSolver actual, string scenario)
        {
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(expected.State), $"{scenario}: expected state non-finite.");
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(actual.State), $"{scenario}: actual state non-finite.");
            Assert.AreEqual(expected.TotalSimulatedTime, actual.TotalSimulatedTime, $"{scenario}: TotalSimulatedTime mismatch.");
            Assert.AreEqual(expected.LastSubstepCount, actual.LastSubstepCount, $"{scenario}: LastSubstepCount mismatch.");

            FinalConstraintViolations ev = expected.LastFinalViolations;
            FinalConstraintViolations av = actual.LastFinalViolations;
            Assert.AreEqual(math.asuint(ev.MaxRodTotalLengthRelError), math.asuint(av.MaxRodTotalLengthRelError), $"{scenario}: MaxRodTotalLengthRelError");
            Assert.AreEqual(math.asuint(ev.MaxSegmentLengthRelError), math.asuint(av.MaxSegmentLengthRelError), $"{scenario}: MaxSegmentLengthRelError");
            Assert.AreEqual(math.asuint(ev.MaxBodySdfNodePenetration), math.asuint(av.MaxBodySdfNodePenetration), $"{scenario}: MaxBodySdfNodePenetration");
            Assert.AreEqual(math.asuint(ev.MaxBodySdfMidpointPenetration), math.asuint(av.MaxBodySdfMidpointPenetration), $"{scenario}: MaxBodySdfMidpointPenetration");
            Assert.AreEqual(math.asuint(ev.MaxDynamicSpherePenetration), math.asuint(av.MaxDynamicSpherePenetration), $"{scenario}: MaxDynamicSpherePenetration");
            Assert.AreEqual(math.asuint(ev.MaxRepulsionOverlapRatio), math.asuint(av.MaxRepulsionOverlapRatio), $"{scenario}: MaxRepulsionOverlapRatio");
            Assert.AreEqual(ev.HasLengthViolation, av.HasLengthViolation, $"{scenario}: HasLengthViolation");
            Assert.AreEqual(ev.HasBodySdfViolation, av.HasBodySdfViolation, $"{scenario}: HasBodySdfViolation");
            Assert.AreEqual(ev.HasDynamicSphereViolation, av.HasDynamicSphereViolation, $"{scenario}: HasDynamicSphereViolation");
            Assert.AreEqual(ev.HasRepulsionViolation, av.HasRepulsionViolation, $"{scenario}: HasRepulsionViolation");

            PonytailState es = expected.State;
            PonytailState aState = actual.State;
            Assert.AreEqual(es.TotalNodeCount, aState.TotalNodeCount, $"{scenario}: TotalNodeCount");
            Assert.AreEqual(es.TotalSegmentCount, aState.TotalSegmentCount, $"{scenario}: TotalSegmentCount");

            for (int i = 0; i < es.TotalNodeCount; i++)
            {
                AssertFloat3BitExact(es.Positions[i], aState.Positions[i], $"{scenario}: Positions[{i}]");
                AssertFloat3BitExact(es.Velocities[i], aState.Velocities[i], $"{scenario}: Velocities[{i}]");
            }

            for (int j = 0; j < es.TotalSegmentCount; j++)
            {
                AssertFloat4BitExact(es.Orientations[j].value, aState.Orientations[j].value, $"{scenario}: Orientations[{j}]");
                AssertFloat3BitExact(es.AngularVelocities[j], aState.AngularVelocities[j], $"{scenario}: AngularVelocities[{j}]");
            }
        }

        private static void AssertFloat3BitExact(float3 expected, float3 actual, string label)
        {
            Assert.AreEqual(math.asuint(expected.x), math.asuint(actual.x), $"{label}.x");
            Assert.AreEqual(math.asuint(expected.y), math.asuint(actual.y), $"{label}.y");
            Assert.AreEqual(math.asuint(expected.z), math.asuint(actual.z), $"{label}.z");
        }

        private static void AssertFloat4BitExact(float4 expected, float4 actual, string label)
        {
            Assert.AreEqual(math.asuint(expected.x), math.asuint(actual.x), $"{label}.x");
            Assert.AreEqual(math.asuint(expected.y), math.asuint(actual.y), $"{label}.y");
            Assert.AreEqual(math.asuint(expected.z), math.asuint(actual.z), $"{label}.z");
            Assert.AreEqual(math.asuint(expected.w), math.asuint(actual.w), $"{label}.w");
        }
    }
}
