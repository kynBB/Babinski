using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// Issue #113: 実スケール毛束半径および線形運動量保存型の凝集・異方性粘性モデル
    /// （<see cref="HairCohesionViscosity"/>）を検証する Pure Physics NUnit スイート。
    /// </summary>
    public sealed class HairCohesionViscosityTests
    {
        private const float FrameDt = 1.0f / 60.0f;
        private const int SubstepsPerFrame = 16;

        [Test]
        public void RealScaleRadii_DefaultAt16Rods_MatchesPhysicalCrossSectionAndZeroUlpSpec()
        {
            HairBundlePhysicsSpec spec = HairBundlePhysicsSpec.Default;
            HairProfile derived = spec.ToHairProfile(HairBundlePhysicsSpec.ReferenceRodCount);
            HairProfile defaultProfile = HairProfile.Default;

            Assert.AreEqual(math.asuint(0.0112f), math.asuint(spec.EffectiveBundleRadiusRootMeters));
            Assert.AreEqual(math.asuint(0.0192f), math.asuint(spec.EffectiveBundleRadiusMidMeters));
            Assert.AreEqual(math.asuint(0.0128f), math.asuint(spec.EffectiveBundleRadiusTipMeters));

            Assert.AreEqual(math.asuint(0.0028f), math.asuint(derived.RootRadiusMeters));
            Assert.AreEqual(math.asuint(0.0048f), math.asuint(derived.MidRadiusMeters));
            Assert.AreEqual(math.asuint(0.0032f), math.asuint(derived.TipRadiusMeters));

            Assert.AreEqual(math.asuint(defaultProfile.RootRadiusMeters), math.asuint(derived.RootRadiusMeters));
            Assert.AreEqual(math.asuint(defaultProfile.MidRadiusMeters), math.asuint(derived.MidRadiusMeters));
            Assert.AreEqual(math.asuint(defaultProfile.TipRadiusMeters), math.asuint(derived.TipRadiusMeters));

            // 根元総断面積が結び目円盤面積 A_tie 未満であることを確認
            float rootTotalArea = derived.RodCount * math.PI * derived.RootRadiusMeters * derived.RootRadiusMeters;
            float tieDiskArea = math.PI * derived.TieDiskRadiusMeters * derived.TieDiskRadiusMeters;
            Assert.Less(rootTotalArea, tieDiskArea, $"Root total area {rootTotalArea:E3} should be < tie disk area {tieDiskArea:E3}.");
            Assert.Greater(rootTotalArea / tieDiskArea, 0.70f, "Root area fill ratio should stay realistic (~0.87).");
        }

        [Test]
        public void CohesionViscosity_ConservesLinearMomentumPerSlice()
        {
            HairProfile profile = HairProfile.Default;
            SolverConfig config = SolverConfig.Default;
            config.HairCohesionStrength = 400.0f;
            config.HairViscosityRadial = 30.0f;
            config.HairViscosityShear = 10.0f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            PonytailState state = new PonytailState(profile, Allocator.Temp);
            try
            {
                state.ResetPose(tie);
                NativeArray<float3> beforePos = new NativeArray<float3>(state.TotalNodeCount, Allocator.Temp);
                try
                {
                    for (int r = 0; r < state.RodCount; r++)
                    {
                        float angle = r * (2.0f * math.PI / state.RodCount);
                        float3 radial = new float3(math.cos(angle), math.sin(angle), 0.0f);
                        float spread = 0.035f + 0.025f * ((r % 3) * 0.5f);
                        for (int i = 1; i < state.NodesPerRod; i++)
                        {
                            int idx = state.GetNodeIndex(r, i);
                            float3 baseP = state.Positions[idx];
                            float3 prevP = baseP + radial * (spread * 0.5f);
                            float3 currP = baseP + radial * spread + new float3(0.0f, 0.0f, ((r % 2) == 0 ? 0.002f : -0.003f));
                            state.PrevPositions[idx] = prevP;
                            state.Positions[idx] = currP;
                        }
                    }

                    beforePos.CopyFrom(state.Positions);
                    bool moved = HairCohesionViscosity.Apply(state, in profile, in config, config.FixedSubstepDt);
                    Assert.IsTrue(moved, "Expected cohesion/viscosity to move spread rods.");

                    // 固定端 i=0 は厳密に不変
                    for (int r = 0; r < state.RodCount; r++)
                    {
                        int rootIdx = state.GetNodeIndex(r, 0);
                        Assert.AreEqual(beforePos[rootIdx], state.Positions[rootIdx]);
                    }

                    // 各スライス i >= 1 で線形運動量変化 Sum(m_r * delta_r) == 0
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        double3 momentumDelta = double3.zero;
                        for (int r = 0; r < state.RodCount; r++)
                        {
                            int idx = state.GetNodeIndex(r, i);
                            double m = 1.0 / (double)state.InvMasses[idx];
                            double3 d = (double3)state.Positions[idx] - (double3)beforePos[idx];
                            momentumDelta += m * d;
                        }

                        Assert.Less(
                            math.length(momentumDelta),
                            1.0e-6,
                            $"Slice {i} violated momentum conservation: |Sum m*dx| = {math.length(momentumDelta):E3}");
                    }
                }
                finally
                {
                    beforePos.Dispose();
                }
            }
            finally
            {
                state.Dispose();
            }
        }

        [Test]
        public void CohesionViscosity_SingleRod_And_ZeroStrength_AreExactNoOp()
        {
            // 1) RodCount == 1
            HairProfile singleProfile = HairBundlePhysicsSpec.Default.ToHairProfile(1, segmentsPerRod: 10);
            SolverConfig activeCfg = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            PonytailState singleState = new PonytailState(singleProfile, Allocator.Temp);
            try
            {
                singleState.ResetPose(tie);
                NativeArray<float3> before = new NativeArray<float3>(singleState.TotalNodeCount, Allocator.Temp);
                try
                {
                    for (int i = 1; i < singleState.NodesPerRod; i++)
                    {
                        singleState.Positions[i] = singleState.Positions[i] + new float3(0.04f, -0.02f, 0.01f);
                    }
                    before.CopyFrom(singleState.Positions);
                    Assert.IsFalse(HairCohesionViscosity.Apply(singleState, in singleProfile, in activeCfg, activeCfg.FixedSubstepDt));
                    for (int i = 0; i < singleState.TotalNodeCount; i++)
                    {
                        Assert.AreEqual(math.asuint(before[i].x), math.asuint(singleState.Positions[i].x));
                        Assert.AreEqual(math.asuint(before[i].y), math.asuint(singleState.Positions[i].y));
                        Assert.AreEqual(math.asuint(before[i].z), math.asuint(singleState.Positions[i].z));
                    }
                }
                finally
                {
                    before.Dispose();
                }
            }
            finally
            {
                singleState.Dispose();
            }

            // 2) Zero coefficients on 16 rods
            HairProfile bundleProfile = HairProfile.Default;
            SolverConfig zeroCfg = SolverConfig.Default;
            zeroCfg.HairCohesionStrength = 0.0f;
            zeroCfg.HairViscosityRadial = 0.0f;
            zeroCfg.HairViscosityShear = 0.0f;
            PonytailState bundleState = new PonytailState(bundleProfile, Allocator.Temp);
            try
            {
                bundleState.ResetPose(tie);
                NativeArray<float3> before = new NativeArray<float3>(bundleState.TotalNodeCount, Allocator.Temp);
                try
                {
                    for (int r = 0; r < bundleState.RodCount; r++)
                    {
                        int tip = bundleState.GetNodeIndex(r, bundleState.SegmentsPerRod);
                        bundleState.Positions[tip] = bundleState.Positions[tip] + new float3(r * 0.005f, 0.0f, 0.0f);
                    }
                    before.CopyFrom(bundleState.Positions);
                    Assert.IsFalse(HairCohesionViscosity.Apply(bundleState, in bundleProfile, in zeroCfg, zeroCfg.FixedSubstepDt));
                    for (int i = 0; i < bundleState.TotalNodeCount; i++)
                    {
                        Assert.AreEqual(math.asuint(before[i].x), math.asuint(bundleState.Positions[i].x));
                        Assert.AreEqual(math.asuint(before[i].y), math.asuint(bundleState.Positions[i].y));
                        Assert.AreEqual(math.asuint(before[i].z), math.asuint(bundleState.Positions[i].z));
                    }
                }
                finally
                {
                    before.Dispose();
                }
            }
            finally
            {
                bundleState.Dispose();
            }
        }

        [Test]
        public void CohesionViscosity_DeadzonePreservesBundleVolume_And_PullsOutliersInward()
        {
            HairProfile profile = HairProfile.Default;
            SolverConfig config = SolverConfig.Default;
            config.HairCohesionStrength = 600.0f;
            config.HairViscosityRadial = 0.0f;
            config.HairViscosityShear = 0.0f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            PonytailState insideState = new PonytailState(profile, Allocator.Temp);
            PonytailState outlierState = new PonytailState(profile, Allocator.Temp);
            try
            {
                insideState.ResetPose(tie);
                outlierState.ResetPose(tie);

                // ケース A: 全ロッドがデッドゾーン R_rest 内に静止 -> 完全不変
                int midNode = profile.SegmentsPerRod / 2;
                float rRestMid = profile.EvaluateCollisionRadius(0.5f) * math.sqrt(profile.RodCount / 0.78f);
                for (int r = 0; r < insideState.RodCount; r++)
                {
                    float angle = r * (2.0f * math.PI / insideState.RodCount);
                    float3 offset = new float3(math.cos(angle), math.sin(angle), 0.0f) * (rRestMid * 0.5f);
                    for (int i = 1; i < insideState.NodesPerRod; i++)
                    {
                        int idx = insideState.GetNodeIndex(r, i);
                        float3 p = new float3(0.0f, 1.5f, i * insideState.SegmentLength) + offset;
                        insideState.Positions[idx] = p;
                        insideState.PrevPositions[idx] = p;
                    }
                }

                float3 midBeforeInside = insideState.Positions[insideState.GetNodeIndex(0, midNode)];
                // mid slice has zero delta since all rods sit strictly inside deadzone and have zero relDx
                HairCohesionViscosity.Apply(insideState, in profile, in config, config.FixedSubstepDt);
                Assert.AreEqual(midBeforeInside.x, insideState.Positions[insideState.GetNodeIndex(0, midNode)].x, 1e-7f);
                Assert.AreEqual(midBeforeInside.y, insideState.Positions[insideState.GetNodeIndex(0, midNode)].y, 1e-7f);

                // ケース B: 1 本が R_rest < d < R_cut の外れ値 -> 重心方向（内側）へ引き戻される
                for (int r = 0; r < outlierState.RodCount; r++)
                {
                    for (int i = 1; i < outlierState.NodesPerRod; i++)
                    {
                        int idx = outlierState.GetNodeIndex(r, i);
                        float3 p = new float3(0.0f, 1.5f, i * outlierState.SegmentLength);
                        if (r == 0)
                        {
                            p.x += 0.05f;
                        }
                        outlierState.Positions[idx] = p;
                        outlierState.PrevPositions[idx] = p;
                    }
                }

                int outIdx = outlierState.GetNodeIndex(0, midNode);
                float xBefore = outlierState.Positions[outIdx].x;
                Assert.IsTrue(HairCohesionViscosity.Apply(outlierState, in profile, in config, config.FixedSubstepDt));
                Assert.Less(outlierState.Positions[outIdx].x, xBefore, "Outlier rod outside deadzone must be pulled inward.");
            }
            finally
            {
                insideState.Dispose();
                outlierState.Dispose();
            }
        }

        [Test]
        public void CohesionViscosity_ShoulderSplitCutoff_ZeroCrossBundlePull()
        {
            HairProfile profile = HairProfile.Default; // 16 rods -> 8 left, 8 right
            SolverConfig config = SolverConfig.Default;
            config.HairCohesionStrength = 1000.0f;
            config.HairViscosityRadial = 50.0f;
            config.HairViscosityShear = 20.0f;
            config.HairCohesionCutoffMeters = 0.10f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            PonytailState state = new PonytailState(profile, Allocator.Temp);
            try
            {
                state.ResetPose(tie);
                NativeArray<float3> before = new NativeArray<float3>(state.TotalNodeCount, Allocator.Temp);
                try
                {
                    // 左右 2 束を x = -0.11 m と x = +0.11 m（束間 0.22 m > 2 * R_cut = 0.20 m）へ完全分離
                    for (int r = 0; r < state.RodCount; r++)
                    {
                        float clusterX = (r < 8) ? -0.11f : 0.11f;
                        for (int i = 1; i < state.NodesPerRod; i++)
                        {
                            int idx = state.GetNodeIndex(r, i);
                            float3 p = new float3(clusterX, 1.5f, i * state.SegmentLength);
                            state.Positions[idx] = p;
                            state.PrevPositions[idx] = p;
                        }
                    }

                    before.CopyFrom(state.Positions);
                    bool moved = HairCohesionViscosity.Apply(state, in profile, in config, config.FixedSubstepDt);
                    Assert.IsFalse(moved, "Shoulder-split bundles separated by 0.22m must have exact zero cross-bundle pull at R_cut=0.10m.");
                    for (int i = 0; i < state.TotalNodeCount; i++)
                    {
                        Assert.AreEqual(math.asuint(before[i].x), math.asuint(state.Positions[i].x));
                        Assert.AreEqual(math.asuint(before[i].y), math.asuint(state.Positions[i].y));
                        Assert.AreEqual(math.asuint(before[i].z), math.asuint(state.Positions[i].z));
                    }
                }
                finally
                {
                    before.Dispose();
                }
            }
            finally
            {
                state.Dispose();
            }
        }

        [Test]
        public void CohesionViscosity_WetnessIncreasesClumpingAndDamping()
        {
            HairProfile dryProfile = HairProfile.Default;
            dryProfile.Wetness = 0.0f;
            HairProfile wetProfile = dryProfile;
            wetProfile.Wetness = 1.0f;

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);

            float dryInward = MeasureOutlierPull(dryProfile, config, tie);
            float wetInward = MeasureOutlierPull(wetProfile, config, tie);
            Assert.Greater(wetInward, dryInward, $"Wet hair must clump stronger than dry hair (wet={wetInward:E3}, dry={dryInward:E3}).");
        }

        [Test]
        public void CohesionViscosity_ManagedBurstJobBurstParallelFor_BitExactZeroUlp()
        {
            HairProfile profile = HairProfile.Default;
            SolverConfig config = SolverConfig.Default;
            TieFrame tie0 = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);

            using var managed = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.Managed);
            using var burstJob = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var parallelFor = new PonytailSolver(profile, config, tie0, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);

            TieFrame prev = tie0;
            for (int f = 1; f <= 4; f++)
            {
                float yaw = math.radians(f * 12.0f);
                quaternion rot = quaternion.RotateY(yaw);
                TieFrame curr = new TieFrame(new float3(0.0f, 1.5f, 0.0f) + math.mul(rot, new float3(0.0f, 0.0f, 0.04f)), rot);
                TieFramePair pair = new TieFramePair(prev, curr);

                managed.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                burstJob.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                parallelFor.StepSubsteps(SubstepsPerFrame, config.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                prev = curr;
            }

            AssertStateBitExact(managed.State, burstJob.State, "Managed vs BurstJob");
            AssertStateBitExact(burstJob.State, parallelFor.State, "BurstJob vs BurstParallelFor");
        }

        [Test]
        public void CohesionViscosity_MultiRodConsistency_16_32_64()
        {
            int[] counts = { 16, 32, 64 };
            float[] spreads = new float[counts.Length];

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
                spreads[c] = maxSpread;
            }

            for (int c = 1; c < counts.Length; c++)
            {
                float ratio = spreads[c] / math.max(1.0e-4f, spreads[0]);
                Assert.That(ratio, Is.InRange(0.70f, 1.40f), $"Tip spread ratio R={counts[c]} vs R=16 out of range: {ratio:F2} (R16={spreads[0]:F3}, Rc={spreads[c]:F3}).");
            }
        }

        private static float MeasureOutlierPull(in HairProfile profile, in SolverConfig config, in TieFrame tie)
        {
            PonytailState state = new PonytailState(profile, Allocator.Temp);
            try
            {
                state.ResetPose(tie);
                int midNode = profile.SegmentsPerRod / 2;
                for (int r = 0; r < state.RodCount; r++)
                {
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        int idx = state.GetNodeIndex(r, i);
                        float3 p = new float3(0.0f, 1.5f, i * state.SegmentLength);
                        if (r == 0)
                        {
                            p.x += 0.05f;
                        }
                        state.Positions[idx] = p;
                        state.PrevPositions[idx] = p - new float3(r == 0 ? 0.002f : 0.0f, 0.0f, 0.0f);
                    }
                }

                int outIdx = state.GetNodeIndex(0, midNode);
                float xBefore = state.Positions[outIdx].x;
                HairCohesionViscosity.Apply(state, in profile, in config, config.FixedSubstepDt);
                return xBefore - state.Positions[outIdx].x;
            }
            finally
            {
                state.Dispose();
            }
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
