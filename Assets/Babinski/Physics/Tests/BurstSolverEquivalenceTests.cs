using System;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Interaction;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Jobs;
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

            Assert.AreEqual(SolverExecutionMode.BurstJob, solver.ExecutionMode);
            Assert.DoesNotThrow(() =>
                solver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.AreEqual(16, solver.LastSubstepCount);

            // Allocator.TempJob も Job 安全な Persistent へ昇格され、複数フレーム寿命で問題なく動作することを確認
            using var tempJobSolver = new PonytailSolver(profile, SolverConfig.Default, tie, Allocator.TempJob);
            Assert.AreEqual(SolverExecutionMode.BurstJob, tempJobSolver.ExecutionMode);
            Assert.DoesNotThrow(() =>
                tempJobSolver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(tempJobSolver.State));
            Assert.AreEqual(16, tempJobSolver.LastSubstepCount);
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
    }
}
