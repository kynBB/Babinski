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
    /// Issue #114: 校正済み根元曲げ剛性（EI_total,root = 4.8e-3 N·m² / EI_total,tip = 3.2e-4 N·m²）と
    /// 弾性ヘアゴム相当の根元姿勢コンプライアンス（6.0 (N·m)^-1）を検証する Pure Physics NUnit スイート。
    /// </summary>
    public sealed class RootStiffnessCalibrationTests
    {
        private const int SubstepsPerFrame = 16;

        [Test]
        public void CalibratedRootStiffnessAndCompliance_MatchesHumanHairSpecAndZeroUlpAt16Rods()
        {
            HairBundlePhysicsSpec spec = HairBundlePhysicsSpec.Default;
            HairProfile derived = spec.ToHairProfile(HairBundlePhysicsSpec.ReferenceRodCount);
            HairProfile defaultProfile = HairProfile.Default;
            SolverConfig cfg = SolverConfig.Default;

            Assert.AreEqual(math.asuint(4.8e-3f), math.asuint(spec.TotalBendingStiffnessRoot));
            Assert.AreEqual(math.asuint(3.2e-4f), math.asuint(spec.TotalBendingStiffnessTip));
            Assert.AreEqual(math.asuint(6.0f), math.asuint(spec.BundleRootOrientationCompliance));

            // 16 本換算で 2 の冪除算のため 0-ULP ビット完全一致
            Assert.AreEqual(math.asuint(3.0e-4f), math.asuint(derived.BendingStiffnessRoot));
            Assert.AreEqual(math.asuint(2.0e-5f), math.asuint(derived.BendingStiffnessTip));
            Assert.AreEqual(math.asuint(defaultProfile.BendingStiffnessRoot), math.asuint(derived.BendingStiffnessRoot));
            Assert.AreEqual(math.asuint(defaultProfile.BendingStiffnessTip), math.asuint(derived.BendingStiffnessTip));
            Assert.AreEqual(math.asuint(96.0f), math.asuint(cfg.RootOrientationCompliance));

            // 旧過剛値（1.92e-2 N·m² / 6.25e-7）から明確に実物側へ緩和されていること
            Assert.Less(spec.TotalBendingStiffnessRoot, 1.92e-2f * 0.30f);
            Assert.Greater(spec.BundleRootOrientationCompliance, 1.0f);
        }

        [Test]
        public void StaticGravityDroop_From22DegTie_EliminatesFountainArchVsLegacy()
        {
            HairBundlePhysicsSpec legacySpec = HairBundlePhysicsSpec.Default;
            legacySpec.TotalBendingStiffnessRoot = 1.92e-2f;
            legacySpec.TotalBendingStiffnessTip = 4.8e-4f;
            legacySpec.BundleRootOrientationCompliance = 6.25e-7f;

            HairBundlePhysicsSpec calibratedSpec = HairBundlePhysicsSpec.Default;

            MeasureStaticDroop22(in legacySpec, 16, out float legacyArchCm, out float legacyExitDeg, out float legacyTipElev);
            MeasureStaticDroop22(in calibratedSpec, 16, out float calArchCm, out float calExitDeg, out float calTipElev);

            Assert.Less(calArchCm, 1.2f, $"Calibrated arch height should stay below 1.2 cm (got {calArchCm:F2} cm).");
            Assert.Less(calArchCm, legacyArchCm * 0.50f, $"Calibrated arch ({calArchCm:F2} cm) must be < 50% of legacy ({legacyArchCm:F2} cm).");
            Assert.Less(calExitDeg, 0.0f, $"Calibrated root exit angle should droop downward (got {calExitDeg:+0.0;-0.0;0.0} deg, legacy={legacyExitDeg:+0.0;-0.0;0.0} deg).");
            Assert.Less(calTipElev, legacyTipElev - 5.0f, $"Calibrated tip should hang lower than legacy (cal={calTipElev:F1} deg, legacy={legacyTipElev:F1} deg).");
        }

        [Test]
        public void RootStiffnessAndCompliance_RodCountInvariance_16_32_64_128()
        {
            int[] counts = { 16, 32, 64, 128 };
            float[] tipElevs = new float[counts.Length];
            float3[] tipCentroids = new float3[counts.Length];
            HairBundlePhysicsSpec spec = HairBundlePhysicsSpec.Default;

            for (int c = 0; c < counts.Length; c++)
            {
                int r = counts[c];
                HairProfile profile = spec.ToHairProfile(r, segmentsPerRod: 20);
                SolverConfig cfg = SolverConfig.Default;
                spec.ApplyToSolverConfig(ref cfg, r);
                TieFrame tie = CreatePlus22BackTieFrame();
                TieFramePair stationary = TieFramePair.Stationary(tie);

                using var solver = new PonytailSolver(profile, cfg, tie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
                float maxLenErr = 0.0f;
                for (int f = 0; f < 45; f++)
                {
                    solver.StepSubsteps(SubstepsPerFrame, cfg.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"Non-finite state at R={r}, f={f}");
                    maxLenErr = math.max(maxLenErr, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
                }

                Assert.Less(maxLenErr, 0.005f, $"R={r} exceeded 0.5% length error: {maxLenErr:P3}");

                float3 meanTip = float3.zero;
                for (int i = 0; i < r; i++)
                {
                    meanTip += solver.State.Positions[solver.State.GetNodeIndex(i, profile.SegmentsPerRod)];
                }
                meanTip /= r;
                float3 v = meanTip - tie.Position;
                tipElevs[c] = math.degrees(math.atan2(v.y, math.max(1.0e-5f, math.length(v.xz))));
                tipCentroids[c] = meanTip;
            }

            for (int c = 1; c < counts.Length; c++)
            {
                Assert.LessOrEqual(
                    math.abs(tipElevs[c] - tipElevs[0]),
                    4.0f,
                    $"Tip elevation diverged at R={counts[c]} ({tipElevs[c]:F2} vs R=16 {tipElevs[0]:F2} deg).");
                Assert.LessOrEqual(
                    math.distance(tipCentroids[c], tipCentroids[0]),
                    0.04f,
                    $"Tip centroid diverged at R={counts[c]} ({math.distance(tipCentroids[c], tipCentroids[0]):F3} m vs R=16).");
            }
        }

        [Test]
        public void RootStiffnessAndCompliance_ManagedBurstJobBurstParallelFor_BitExactZeroUlp()
        {
            HairProfile profile = HairProfile.Default;
            SolverConfig config = SolverConfig.Default;
            TieFrame tie0 = CreatePlus22BackTieFrame();

            using var managed = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstJob = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var parallelFor = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);

            TieFrame prev = tie0;
            for (int f = 1; f <= 4; f++)
            {
                quaternion rot = math.mul(quaternion.RotateY(math.radians(f * 10.0f)), tie0.Rotation);
                TieFrame curr = new TieFrame(tie0.Position + new float3(0.01f * f, 0.0f, 0.0f), rot);
                TieFramePair pair = new TieFramePair(prev, curr);

                managed.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                burstJob.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                parallelFor.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                prev = curr;
            }

            AssertStateBitExact(managed.State, burstJob.State, "Managed vs BurstJob");
            AssertStateBitExact(burstJob.State, parallelFor.State, "BurstJob vs BurstParallelFor");
        }

        private static TieFrame CreatePlus22BackTieFrame()
        {
            quaternion rot = quaternion.AxisAngle(new float3(1.0f, 0.0f, 0.0f), math.radians(-22.0f));
            rot = math.mul(quaternion.RotateY(math.PI), rot);
            return new TieFrame(new float3(0.0f, 1.5f, 0.0f), rot);
        }

        private static void MeasureStaticDroop22(
            in HairBundlePhysicsSpec spec,
            int rodCount,
            out float archHeightCm,
            out float exitAngleDeg,
            out float tipElevDeg)
        {
            HairProfile profile = spec.ToHairProfile(rodCount);
            SolverConfig config = SolverConfig.Default;
            spec.ApplyToSolverConfig(ref config, rodCount);
            TieFrame tie = CreatePlus22BackTieFrame();
            TieFramePair stationary = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            int settleSteps = (int)math.round(1.2f / config.FixedSubstepDt);
            for (int f = 0; f < settleSteps / SubstepsPerFrame; f++)
            {
                solver.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            }

            float maxY = float.NegativeInfinity;
            float3 meanSeg1 = float3.zero;
            float3 meanTip = float3.zero;
            for (int r = 0; r < rodCount; r++)
            {
                for (int i = 0; i < solver.State.NodesPerRod; i++)
                {
                    maxY = math.max(maxY, solver.State.Positions[solver.State.GetNodeIndex(r, i)].y);
                }
                meanSeg1 += solver.State.Positions[solver.State.GetNodeIndex(r, 1)];
                meanTip += solver.State.Positions[solver.State.GetNodeIndex(r, profile.SegmentsPerRod)];
            }
            meanSeg1 /= rodCount;
            meanTip /= rodCount;

            archHeightCm = (maxY - tie.Position.y) * 100.0f;
            float3 vExit = meanSeg1 - tie.Position;
            exitAngleDeg = math.degrees(math.atan2(vExit.y, math.max(1.0e-5f, math.length(vExit.xz))));
            float3 vTip = meanTip - tie.Position;
            tipElevDeg = math.degrees(math.atan2(vTip.y, math.max(1.0e-5f, math.length(vTip.xz))));
        }

        private static void AssertStateBitExact(PonytailState expected, PonytailState actual, string label)
        {
            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.AreEqual(math.asuint(expected.Positions[i].x), math.asuint(actual.Positions[i].x), $"{label} pos.x[{i}]");
                Assert.AreEqual(math.asuint(expected.Positions[i].y), math.asuint(actual.Positions[i].y), $"{label} pos.y[{i}]");
                Assert.AreEqual(math.asuint(expected.Positions[i].z), math.asuint(actual.Positions[i].z), $"{label} pos.z[{i}]");
                Assert.AreEqual(math.asuint(expected.Velocities[i].x), math.asuint(actual.Velocities[i].x), $"{label} vel.x[{i}]");
                Assert.AreEqual(math.asuint(expected.Velocities[i].y), math.asuint(actual.Velocities[i].y), $"{label} vel.y[{i}]");
                Assert.AreEqual(math.asuint(expected.Velocities[i].z), math.asuint(actual.Velocities[i].z), $"{label} vel.z[{i}]");
            }

            for (int j = 0; j < expected.TotalSegmentCount; j++)
            {
                Assert.AreEqual(math.asuint(expected.Orientations[j].value.x), math.asuint(actual.Orientations[j].value.x), $"{label} ori.x[{j}]");
                Assert.AreEqual(math.asuint(expected.Orientations[j].value.y), math.asuint(actual.Orientations[j].value.y), $"{label} ori.y[{j}]");
                Assert.AreEqual(math.asuint(expected.Orientations[j].value.z), math.asuint(actual.Orientations[j].value.z), $"{label} ori.z[{j}]");
                Assert.AreEqual(math.asuint(expected.Orientations[j].value.w), math.asuint(actual.Orientations[j].value.w), $"{label} ori.w[{j}]");
                Assert.AreEqual(math.asuint(expected.AngularVelocities[j].x), math.asuint(actual.AngularVelocities[j].x), $"{label} ang.x[{j}]");
                Assert.AreEqual(math.asuint(expected.AngularVelocities[j].y), math.asuint(actual.AngularVelocities[j].y), $"{label} ang.y[{j}]");
                Assert.AreEqual(math.asuint(expected.AngularVelocities[j].z), math.asuint(actual.AngularVelocities[j].z), $"{label} ang.z[{j}]");
            }
        }
    }
}
