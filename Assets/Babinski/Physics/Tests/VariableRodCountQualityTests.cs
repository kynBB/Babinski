using System;
using System.Diagnostics;
using System.Text;
using Babinski.Physics.Character;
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
    /// Issue #115: ガイドロッド本数の可変品質化（束全体正本パラメータ・本数非依存スケーリング・
    /// 品質プリセット・JSON 往復・スケーリング計測）を検証する Pure Physics NUnit スイート。
    /// </summary>
    public sealed class VariableRodCountQualityTests
    {
        private const float FrameDt = 1.0f / 60.0f;
        private const int SubstepsPerFrame = 16;

        [Test]
        public void HairBundlePhysicsSpec_DefaultAt16Rods_MatchesLegacyExactZeroUlp()
        {
            HairBundlePhysicsSpec spec = HairBundlePhysicsSpec.Default;
            HairProfile derived = spec.ToHairProfile(HairBundlePhysicsSpec.ReferenceRodCount);
            HairProfile legacy = HairProfile.Default;

            Assert.AreEqual(16, derived.RodCount);
            Assert.AreEqual(20, derived.SegmentsPerRod);
            Assert.AreEqual(math.asuint(0.090f), math.asuint(derived.TotalMassKg));
            Assert.AreEqual(math.asuint(0.25f), math.asuint(derived.MassTipRatio));
            Assert.AreEqual(math.asuint(1.2e-3f), math.asuint(derived.BendingStiffnessRoot));
            Assert.AreEqual(math.asuint(3.0e-5f), math.asuint(derived.BendingStiffnessTip));
            Assert.AreEqual(math.asuint(0.008f), math.asuint(derived.RootRadiusMeters));
            Assert.AreEqual(math.asuint(0.015f), math.asuint(derived.MidRadiusMeters));
            Assert.AreEqual(math.asuint(0.012f), math.asuint(derived.TipRadiusMeters));
            Assert.AreEqual(math.asuint(legacy.BendingStiffnessRoot), math.asuint(derived.BendingStiffnessRoot));

            SolverConfig cfg = SolverConfig.Default;
            SolverConfig derivedCfg = cfg;
            spec.ApplyToSolverConfig(ref derivedCfg, HairBundlePhysicsSpec.ReferenceRodCount);
            Assert.AreEqual(math.asuint(1.0e-5f), math.asuint(derivedCfg.RootOrientationCompliance));
            Assert.AreEqual(math.asuint(5.0e-4f), math.asuint(derivedCfg.RodRepulsionCompliance));
            Assert.AreEqual(math.asuint(cfg.RootOrientationCompliance), math.asuint(derivedCfg.RootOrientationCompliance));
            Assert.AreEqual(math.asuint(cfg.RodRepulsionCompliance), math.asuint(derivedCfg.RodRepulsionCompliance));

            // Roundtrip FromPerRodProfiles preserves bundle-aggregate values
            HairBundlePhysicsSpec roundtrip = HairBundlePhysicsSpec.FromPerRodProfiles(in derived, in derivedCfg);
            Assert.AreEqual(spec.TotalBendingStiffnessRoot, roundtrip.TotalBendingStiffnessRoot, 1e-6f);
            Assert.AreEqual(spec.TotalBendingStiffnessTip, roundtrip.TotalBendingStiffnessTip, 1e-7f);
            Assert.AreEqual(spec.EffectiveBundleRadiusMidMeters, roundtrip.EffectiveBundleRadiusMidMeters, 1e-6f);
            Assert.AreEqual(spec.BundleRootOrientationCompliance, roundtrip.BundleRootOrientationCompliance, 1e-9f);
            Assert.AreEqual(spec.BundleRodRepulsionCompliance, roundtrip.BundleRodRepulsionCompliance, 1e-8f);
        }

        [TestCase(1)]
        [TestCase(4)]
        [TestCase(16)]
        [TestCase(32)]
        [TestCase(64)]
        [TestCase(128)]
        public void HairBundlePhysicsSpec_PreservesBundleAggregatesAcrossRodCounts(int rodCount)
        {
            HairBundlePhysicsSpec spec = HairBundlePhysicsSpec.Default;
            HairProfile profile = spec.ToHairProfile(rodCount);
            SolverConfig config = SolverConfig.Default;
            spec.ApplyToSolverConfig(ref config, rodCount);

            float r = rodCount;
            Assert.AreEqual(spec.TotalMassKg, profile.TotalMassKg, 1e-6f);
            Assert.AreEqual(spec.TotalBendingStiffnessRoot, profile.BendingStiffnessRoot * r, 1e-5f);
            Assert.AreEqual(spec.TotalBendingStiffnessTip, profile.BendingStiffnessTip * r, 1e-6f);
            Assert.AreEqual(spec.EffectiveBundleRadiusRootMeters * spec.EffectiveBundleRadiusRootMeters, r * profile.RootRadiusMeters * profile.RootRadiusMeters, 1e-6f);
            Assert.AreEqual(spec.EffectiveBundleRadiusMidMeters * spec.EffectiveBundleRadiusMidMeters, r * profile.MidRadiusMeters * profile.MidRadiusMeters, 1e-6f);
            Assert.AreEqual(spec.EffectiveBundleRadiusTipMeters * spec.EffectiveBundleRadiusTipMeters, r * profile.TipRadiusMeters * profile.TipRadiusMeters, 1e-6f);
            Assert.AreEqual(spec.BundleRootOrientationCompliance, config.RootOrientationCompliance / r, 1e-8f);
            Assert.AreEqual(spec.BundleRodRepulsionCompliance, config.RodRepulsionCompliance / r, 1e-7f);

            // Free-hinge +Infinity must be preserved across rod counts
            HairBundlePhysicsSpec freeHinge = spec;
            freeHinge.BundleRootOrientationCompliance = float.PositiveInfinity;
            SolverConfig freeCfg = SolverConfig.Default;
            freeHinge.ApplyToSolverConfig(ref freeCfg, rodCount);
            Assert.IsTrue(float.IsPositiveInfinity(freeCfg.RootOrientationCompliance));

            // WithScaledRodCount matches spec derivation
            HairProfile scaled = HairProfile.Default.WithScaledRodCount(rodCount);
            Assert.AreEqual(profile.BendingStiffnessRoot, scaled.BendingStiffnessRoot, 1e-7f);
            Assert.AreEqual(profile.MidRadiusMeters, scaled.MidRadiusMeters, 1e-7f);
        }

        [Test]
        public void GuideRodQualityPreset_And_StudioPresetJsonRoundTrip_SupportUpTo128Rods()
        {
            Assert.AreEqual(128, StudioPhysicsPreset.MaxRodCount);
            Assert.AreEqual(16, GuideRodQualityPresetUtility.GetRodCount(GuideRodQualityPreset.Standard16));
            Assert.AreEqual(32, GuideRodQualityPresetUtility.GetRodCount(GuideRodQualityPreset.High32));
            Assert.AreEqual(64, GuideRodQualityPresetUtility.GetRodCount(GuideRodQualityPreset.Ultra64));
            Assert.AreEqual(128, GuideRodQualityPresetUtility.GetRodCount(GuideRodQualityPreset.Extreme128));
            Assert.AreEqual(GuideRodQualityPreset.Ultra64, GuideRodQualityPresetUtility.FromRodCount(64));
            Assert.AreEqual(GuideRodQualityPreset.Custom, GuideRodQualityPresetUtility.FromRodCount(24));

            int[] testCounts = { 16, 32, 64, 128 };
            for (int i = 0; i < testCounts.Length; i++)
            {
                StudioPreset preset = StudioPreset.Default;
                preset.Physics.RodCount = testCounts[i];

                string json = StudioPresetJsonSerializer.Serialize(preset, validateBeforeSerialize: true, prettyPrint: false);
                Assert.IsTrue(StudioPresetJsonSerializer.TryDeserialize(json, out StudioPreset loaded, out StudioPresetValidationResult val));
                Assert.IsTrue(val.IsValid, val.SummaryMessage);
                Assert.AreEqual(testCounts[i], loaded.Physics.RodCount);

                HairProfile hp = loaded.Physics.ToHairProfile(HairProfile.Default, loaded.TiePlacement.TieDiskRadiusMeters);
                SolverConfig sc = SolverConfig.Default;
                loaded.Physics.ApplyToSolverConfig(ref sc, loaded.BodySdfFit.SmoothMinK);
                Assert.AreEqual(testCounts[i], hp.RodCount);
                Assert.AreEqual(HairBundlePhysicsSpec.Default.TotalBendingStiffnessRoot, hp.BendingStiffnessRoot * testCounts[i], 1e-5f);
                Assert.AreEqual(HairBundlePhysicsSpec.Default.BundleRootOrientationCompliance, sc.RootOrientationCompliance / testCounts[i], 1e-8f);
            }

            StudioPreset tooMany = StudioPreset.Default;
            tooMany.Physics.RodCount = 129;
            Assert.IsFalse(StudioPresetValidator.Validate(tooMany).IsValid);
        }

        [Test]
        public void BurstParallelFor_At32And64Rods_MatchesBurstJobBitExact()
        {
            int[] counts = { 32, 64 };
            for (int c = 0; c < counts.Length; c++)
            {
                int rodCount = counts[c];
                HairProfile profile = HairBundlePhysicsSpec.Default.ToHairProfile(rodCount, segmentsPerRod: 16);
                SolverConfig config = SolverConfig.Default;
                HairBundlePhysicsSpec.Default.ApplyToSolverConfig(ref config, rodCount);

                TieFrame tie0 = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
                using var bj = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstJob);
                using var pf = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
                pf.ParallelForBatchCount = 4;

                TieFrame prev = tie0;
                for (int f = 1; f <= 4; f++)
                {
                    float yaw = math.radians(f * 10.0f);
                    TieFrame curr = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.RotateY(yaw));
                    TieFramePair pair = new TieFramePair(prev, curr);
                    bj.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    pf.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    prev = curr;
                }

                Assert.AreEqual(bj.State.TotalNodeCount, pf.State.TotalNodeCount, $"R={rodCount} TotalNodeCount mismatch");
                Assert.AreEqual(bj.State.TotalSegmentCount, pf.State.TotalSegmentCount, $"R={rodCount} TotalSegmentCount mismatch");
                for (int i = 0; i < bj.State.TotalNodeCount; i++)
                {
                    Assert.AreEqual(math.asuint(bj.State.Positions[i].x), math.asuint(pf.State.Positions[i].x), $"R={rodCount} pos.x[{i}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Positions[i].y), math.asuint(pf.State.Positions[i].y), $"R={rodCount} pos.y[{i}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Positions[i].z), math.asuint(pf.State.Positions[i].z), $"R={rodCount} pos.z[{i}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Velocities[i].x), math.asuint(pf.State.Velocities[i].x), $"R={rodCount} vel.x[{i}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Velocities[i].y), math.asuint(pf.State.Velocities[i].y), $"R={rodCount} vel.y[{i}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Velocities[i].z), math.asuint(pf.State.Velocities[i].z), $"R={rodCount} vel.z[{i}] mismatch");
                }
                for (int j = 0; j < bj.State.TotalSegmentCount; j++)
                {
                    Assert.AreEqual(math.asuint(bj.State.Orientations[j].value.x), math.asuint(pf.State.Orientations[j].value.x), $"R={rodCount} ori.x[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Orientations[j].value.y), math.asuint(pf.State.Orientations[j].value.y), $"R={rodCount} ori.y[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Orientations[j].value.z), math.asuint(pf.State.Orientations[j].value.z), $"R={rodCount} ori.z[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.Orientations[j].value.w), math.asuint(pf.State.Orientations[j].value.w), $"R={rodCount} ori.w[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.AngularVelocities[j].x), math.asuint(pf.State.AngularVelocities[j].x), $"R={rodCount} ang.x[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.AngularVelocities[j].y), math.asuint(pf.State.AngularVelocities[j].y), $"R={rodCount} ang.y[{j}] mismatch");
                    Assert.AreEqual(math.asuint(bj.State.AngularVelocities[j].z), math.asuint(pf.State.AngularVelocities[j].z), $"R={rodCount} ang.z[{j}] mismatch");
                }
            }
        }

        [Test]
        public void MacroscopicMotion_Across16To128Rods_RemainsFiniteInextensibleAndConsistent()
        {
            int[] counts = { 16, 32, 64, 128 };
            float3[] tipAtEnd = new float3[counts.Length];
            float[] elevAtEnd = new float[counts.Length];
            float[] spreadAtEnd = new float[counts.Length];
            StringBuilder sb = new StringBuilder(1024);
            sb.AppendLine("=== Issue #115 Macroscopic Consistency (SuddenTurn90, 20f) ===");
            sb.AppendLine("| RodCount | MaxLenErr | TipElevDeg | TipSpread(cm) | TipCentroid(x,y,z) |");
            sb.AppendLine("|---:|---:|---:|---:|---|");

            for (int c = 0; c < counts.Length; c++)
            {
                int r = counts[c];
                HairProfile profile = HairBundlePhysicsSpec.Default.ToHairProfile(r, segmentsPerRod: 20);
                SolverConfig config = SolverConfig.Default;
                HairBundlePhysicsSpec.Default.ApplyToSolverConfig(ref config, r);
                TieFrame tie0 = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);

                using var solver = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
                TieFrame prev = tie0;
                float maxLenErr = 0.0f;
                for (int f = 1; f <= 20; f++)
                {
                    float t = math.clamp(f * FrameDt / 0.20f, 0.0f, 1.0f);
                    float yaw = t * 0.5f * math.PI;
                    quaternion rot = quaternion.RotateY(yaw);
                    TieFrame curr = new TieFrame(new float3(0.0f, 1.5f, 0.0f) + math.mul(rot, new float3(0.0f, 0.0f, 0.10f)), rot);
                    solver.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, new TieFramePair(prev, curr), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"Non-finite state at R={r}, f={f}");
                    maxLenErr = math.max(maxLenErr, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
                    prev = curr;
                }

                Assert.Less(maxLenErr, 0.005f, $"R={r} exceeded 0.5% length error: {maxLenErr:P3}");

                float3 meanTip = float3.zero;
                for (int i = 0; i < r; i++)
                {
                    meanTip += solver.State.Positions[solver.State.GetNodeIndex(i, profile.SegmentsPerRod)];
                }
                meanTip /= r;
                float maxSpread = 0.0f;
                for (int i = 0; i < r; i++)
                {
                    maxSpread = math.max(maxSpread, math.distance(solver.State.Positions[solver.State.GetNodeIndex(i, profile.SegmentsPerRod)], meanTip));
                }

                float3 vec = meanTip - prev.Position;
                float horiz = math.sqrt(vec.x * vec.x + vec.z * vec.z);
                float elevDeg = math.degrees(math.atan2(vec.y, math.max(1e-5f, horiz)));
                tipAtEnd[c] = meanTip;
                elevAtEnd[c] = elevDeg;
                spreadAtEnd[c] = maxSpread;
                sb.AppendLine($"| {r} | {maxLenErr:P3} | {elevDeg:+0.0;-0.0;0.0} | {maxSpread * 100f:F1} | ({meanTip.x:F3},{meanTip.y:F3},{meanTip.z:F3}) |");
            }

            TestContext.Out.WriteLine(sb.ToString());

            // Cross-count macroscopic consistency vs reference 16-rod run
            // Measured baseline: centroid <= ~3.8 cm, elevation <= ~2.2 deg, spread ratio in [0.75, 1.35]
            for (int c = 1; c < counts.Length; c++)
            {
                float centroidDist = math.distance(tipAtEnd[0], tipAtEnd[c]);
                float elevDiff = math.abs(elevAtEnd[0] - elevAtEnd[c]);
                float spreadRatio = spreadAtEnd[c] / math.max(1e-4f, spreadAtEnd[0]);
                Assert.LessOrEqual(centroidDist, 0.06f, $"R={counts[c]} tip centroid diverged from R=16 by {centroidDist:F3} m (> 0.06 m).");
                Assert.LessOrEqual(elevDiff, 5.0f, $"R={counts[c]} tip elevation diverged from R=16 by {elevDiff:F2} deg (> 5 deg).");
                Assert.That(spreadRatio, Is.InRange(0.75f, 1.35f), $"R={counts[c]} tip spread ratio vs R=16 out of range: {spreadRatio:F2}.");
            }
        }

        [Test]
        public void RodCountScalingBenchmark_PrintsReferenceTableWithoutTimingAssertions()
        {
            int[] counts = { 16, 32, 64, 128 };
            StringBuilder sb = new StringBuilder(1024);
            sb.AppendLine("=== Issue #115 RodCount Scaling Benchmark (reference only, BurstParallelFor) ===");
            sb.AppendLine($"Environment: {Environment.OSVersion}, LogicalCPUs={Environment.ProcessorCount}");
            sb.AppendLine("| RodCount | Scenario | Median (ms/f) | Mean (ms/f) | P95 (ms/f) | MaxLenErr |");
            sb.AppendLine("|---:|---|---:|---:|---:|---:|");

            for (int c = 0; c < counts.Length; c++)
            {
                int r = counts[c];
                MeasureRow(sb, r, useBodySdf: false, warmupFrames: 5, measureFrames: r >= 128 ? 10 : 20);
                MeasureRow(sb, r, useBodySdf: true, warmupFrames: 5, measureFrames: r >= 128 ? 10 : 20);
            }

            TestContext.Out.WriteLine(sb.ToString());
        }

        private static void MeasureRow(StringBuilder sb, int rodCount, bool useBodySdf, int warmupFrames, int measureFrames)
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);
            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            HairProfile profile = HairBundlePhysicsSpec.Default.ToHairProfile(rodCount, segmentsPerRod: 20, wetness: useBodySdf ? 0.40f : 0.0f);
            SolverConfig config = SolverConfig.Default;
            HairBundlePhysicsSpec.Default.ApplyToSolverConfig(ref config, rodCount);
            if (useBodySdf)
            {
                BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            }

            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            double[] msSamples = new double[measureFrames];
            Stopwatch sw = new Stopwatch();
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;
            float maxLenErr = 0.0f;

            for (int f = 1; f <= warmupFrames + measureFrames; f++)
            {
                float simTime = f * FrameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);
                TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                BodySdfRigPair sdfPair = useBodySdf ? BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit) : BodySdfRigPair.Empty;

                sw.Restart();
                solver.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);
                sw.Stop();

                if (f > warmupFrames)
                {
                    msSamples[f - warmupFrames - 1] = sw.Elapsed.TotalMilliseconds;
                }

                maxLenErr = math.max(maxLenErr, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
                prevPose = currPose;
                prevTie = currTie;
            }

            Array.Sort(msSamples);
            double sum = 0.0;
            for (int i = 0; i < msSamples.Length; i++) sum += msSamples[i];
            double mean = sum / msSamples.Length;
            double med = msSamples[msSamples.Length / 2];
            int p95Idx = math.clamp((int)math.ceil(msSamples.Length * 0.95f) - 1, 0, msSamples.Length - 1);
            double p95 = msSamples[p95Idx];
            string label = useBodySdf ? "Hs2SdfMid" : "NoSdf";
            sb.AppendLine($"| {rodCount} | {label} | {med:F2} | {mean:F2} | {p95:F2} | {maxLenErr:P3} |");
        }
    }
}
