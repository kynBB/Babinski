using System;
using System.Diagnostics;
using System.Text;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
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
    /// Issue #93 PR 93-C Phase 2: 0-ULP 保証 Near-Pair Cache（ロールバック／オーバーフローフォールバック込み）および
    /// 空間ハッシュ衝突削減（4096 バケット）のビット完全一致・安全性・同一マシン相対速度検証テスト。
    /// すべて完全合成フィクスチャのみで決定論的に実行され、時間に基づく合否判定は含まない。
    /// </summary>
    public sealed class RodRepulsionOptimizationTests
    {
        private const float FrameDt = 1.0f / 60.0f;
        private const int SubstepsPerFrame = 16;

        [Test]
        public void NearPairCache_MatchesTwoPassSpatialHashBitExact_OnA1A3A4AndRichFixture()
        {
            StringBuilder sb = new StringBuilder(2048);
            sb.AppendLine("=== Issue #93 PR 93-C Phase 2: NearPairCache Stats (4096 Buckets) ===");

            AssertScenarioBitExact(sb, "A1_16x20_NoSdf_RepON", 16, 20, 0.00f, useBodySdf: false, warmupFrames: 20, measureFrames: 60, expectedPairs: 169, expectedNodes: 66);
            AssertScenarioBitExact(sb, "A3_16x20_Hs2SdfMid_RepON", 16, 20, 0.40f, useBodySdf: true, warmupFrames: 20, measureFrames: 60, expectedPairs: 178, expectedNodes: 63);
            AssertScenarioBitExact(sb, "A4_24x24_Hs2SdfMid_RepON", 24, 24, 0.40f, useBodySdf: true, warmupFrames: 15, measureFrames: 30, expectedPairs: 722, expectedNodes: 228);

            // Rich fixture: HS2 SDF + DynamicSphere + GrabPin across Managed, BurstJob, BurstParallelFor
            AssertRichFixtureBitExact(SolverExecutionMode.Managed, "Rich_Managed");
            AssertRichFixtureBitExact(SolverExecutionMode.BurstJob, "Rich_BurstJob");
            AssertRichFixtureBitExact(SolverExecutionMode.BurstParallelFor, "Rich_BurstParallelFor");

            TestContext.Out.WriteLine(sb.ToString());
        }

        [Test]
        public void NearPairCache_RollbackAndOverflowFallbacks_MatchTwoPassSpatialHashBitExact()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);
            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = 8;
            profile.SegmentsPerRod = 6;
            profile.Wetness = 0.2f;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            // Sub-test A: Heavy penetration forces node displacement > 0.08 * MaxCollisionRadius -> rollback fallback
            using (var refState = new PonytailState(profile, Allocator.Persistent))
            using (var optState = new PonytailState(profile, Allocator.Persistent))
            {
                SetupHeavyOverlapPose(refState, initialTie, 0.1f);
                SetupHeavyOverlapPose(optState, initialTie, 0.1f);

                PonytailStateBuffers refBuf = refState.AsBuffers();
                refBuf.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
                refBuf.EnableRepulsionDiagnostics = 0;

                PonytailStateBuffers optBuf = optState.AsBuffers();
                optBuf.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;
                optBuf.EnableRepulsionDiagnostics = 1;

                bool refMoved = RodRepulsionConstraints.Project(ref refBuf, in profile, in config, dt, 1.0f, reuseSpatialHash: false);
                bool optMoved = RodRepulsionConstraints.Project(ref optBuf, in profile, in config, dt, 1.0f, reuseSpatialHash: false);

                RepulsionPass2StatsNative stats = optState.RepulsionDiagnosticsBuffer[0];
                Assert.Greater(stats.NearPairCacheRollbacks, 0L, "Sub-test A must trigger NearPairCache rollback fallback.");
                Assert.AreEqual(refMoved, optMoved, "Sub-test A: moved return mismatch after rollback.");
                AssertBitExactPositions(refState, optState, "SubTestA_Rollback");
            }

            // Sub-test B: Tiny 2-element pair cache forces overflow fallback
            using (var refState = new PonytailState(profile, Allocator.Persistent))
            using (var optState = new PonytailState(profile, Allocator.Persistent))
            using (var tinyCache = new NativeArray<int2>(2, Allocator.Persistent))
            {
                SetupHeavyOverlapPose(refState, initialTie, 0.8f);
                SetupHeavyOverlapPose(optState, initialTie, 0.8f);

                PonytailStateBuffers refBuf = refState.AsBuffers();
                refBuf.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
                refBuf.EnableRepulsionDiagnostics = 0;

                PonytailStateBuffers optBuf = optState.AsBuffers();
                optBuf.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;
                optBuf.RepulsionPairCache = tinyCache;
                optBuf.EnableRepulsionDiagnostics = 1;

                bool refMoved = RodRepulsionConstraints.Project(ref refBuf, in profile, in config, dt, 0.5f, reuseSpatialHash: false);
                bool optMoved = RodRepulsionConstraints.Project(ref optBuf, in profile, in config, dt, 0.5f, reuseSpatialHash: false);

                RepulsionPass2StatsNative stats = optState.RepulsionDiagnosticsBuffer[0];
                Assert.Greater(stats.NearPairCacheOverflows, 0L, "Sub-test B must trigger NearPairCache overflow fallback.");
                Assert.AreEqual(refMoved, optMoved, "Sub-test B: moved return mismatch after overflow.");
                AssertBitExactPositions(refState, optState, "SubTestB_Overflow");
            }
        }

        [Test]
        public void NearPairCache_BenchmarkA1ToA4_PrintsRelativeSpeedupVsTwoPassSpatialHash()
        {
            StringBuilder sb = new StringBuilder(2048);
            sb.AppendLine("=== Issue #93 PR 93-C Phase 2: TwoPassSpatialHash vs NearPairCache (4096 Buckets) ===");
            sb.AppendLine("NOTE: Same-machine relative comparison. No timing assertions.");
            sb.AppendLine("| Scenario | ExecMode | TwoPassSpatialHash (ms/f) | NearPairCache (ms/f) | Delta (%) | BitExact | endOverlap (pairs/nodes) |");
            sb.AppendLine("|---|---|---:|---:|---:|---|---:|");

            RunBenchmarkRow(sb, "A1_16x20_NoSdf_RepON", 16, 20, 0.00f, useBodySdf: false, warmupFrames: 20, measureFrames: 60, expectedPairs: 169, expectedNodes: 66);
            RunBenchmarkRow(sb, "A3_16x20_Hs2SdfMid_RepON", 16, 20, 0.40f, useBodySdf: true, warmupFrames: 20, measureFrames: 60, expectedPairs: 178, expectedNodes: 63);
            RunBenchmarkRow(sb, "A4_24x24_Hs2SdfMid_RepON", 24, 24, 0.40f, useBodySdf: true, warmupFrames: 15, measureFrames: 30, expectedPairs: 722, expectedNodes: 228);

            TestContext.Out.WriteLine(sb.ToString());
        }

        private static void SetupHeavyOverlapPose(PonytailState state, TieFrame tie, float radialDistScale)
        {
            state.ResetPose(tie);
            float baseRadius = state.CollisionRadii[1];
            float dist = math.max(1.0e-4f, baseRadius * 2.0f * radialDistScale);
            for (int r = 0; r < state.RodCount; r++)
            {
                float angle = r * (2.0f * math.PI / state.RodCount);
                float3 offset = new float3(math.cos(angle) * dist * 0.5f, 0.0f, math.sin(angle) * dist * 0.5f);
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    float3 pos = tie.Position + offset + new float3(0.0f, -i * state.SegmentLength, 0.0f);
                    state.Positions[idx] = pos;
                    state.PrevPositions[idx] = pos;
                }
            }
        }

        private static void AssertScenarioBitExact(
            StringBuilder sb,
            string name,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            int warmupFrames,
            int measureFrames,
            int expectedPairs,
            int expectedNodes)
        {
            SolverExecutionMode[] execModes = { SolverExecutionMode.BurstJob, SolverExecutionMode.BurstParallelFor };
            for (int em = 0; em < execModes.Length; em++)
            {
                SolverExecutionMode mode = execModes[em];
                RunResult refRes = RunScenario(mode, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState refState);
                try
                {
                    RunResult optRes = RunScenario(mode, RepulsionPass2Mode.NearPairCache, collectDiag: mode == SolverExecutionMode.BurstJob, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState optState);
                    try
                    {
                        AssertBitExactState(refState, optState, $"{name}_{mode}");
                        Assert.AreEqual(expectedPairs, optRes.EndOverlapPairs, $"{name}_{mode}: endOverlapPairs");
                        Assert.AreEqual(expectedNodes, optRes.EndOverlapNodes, $"{name}_{mode}: endOverlapNodes");
                        Assert.AreEqual(refRes.EndOverlapPairs, optRes.EndOverlapPairs, $"{name}_{mode}: overlap pair mismatch vs TwoPass");
                        Assert.AreEqual(refRes.EndOverlapNodes, optRes.EndOverlapNodes, $"{name}_{mode}: overlap node mismatch vs TwoPass");

                        if (mode == SolverExecutionMode.BurstJob)
                        {
                            RepulsionPass2StatsNative d = optRes.Stats;
                            Assert.LessOrEqual(d.NearPairCacheRollbacks, d.TotalProjectCalls / 100, $"{name}: rollback rate exceeded 1% ({d.NearPairCacheRollbacks}/{d.TotalProjectCalls}).");
                            Assert.AreEqual(0L, d.NearPairCacheOverflows, $"{name}: expected 0 overflows.");
                            double meanPairs = d.CallsWithAnyOverlap > 0 ? (double)d.NearPairCachePairsSum / d.CallsWithAnyOverlap : 0.0;
                            double collPct = d.Pass1WhileIters > 0 ? (100.0 * d.Pass1BucketCollisions) / d.Pass1WhileIters : 0.0;
                            sb.AppendLine($"[{name}] calls={d.TotalProjectCalls} anyOv={d.CallsWithAnyOverlap} reuse={d.ReuseSpatialHashCalls} nearPairs(mean={meanPairs:F1}, max={d.NearPairCachePairsMax}) bucketCollisions={collPct:F1}% ({d.Pass1BucketCollisions}/{d.Pass1WhileIters}) rollbacks={d.NearPairCacheRollbacks} overflows={d.NearPairCacheOverflows}");
                        }
                    }
                    finally
                    {
                        optState.Dispose();
                    }
                }
                finally
                {
                    refState.Dispose();
                }
            }
        }

        private static void AssertRichFixtureBitExact(SolverExecutionMode execMode, string label)
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = 12;
            profile.SegmentsPerRod = 16;
            profile.LengthMeters = 0.38f;
            profile.Wetness = 0.40f;

            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            using var refSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, execMode);
            using var optSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, execMode);
            refSolver.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
            optSolver.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;

            const int frameCount = 12;
            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;
            float3 sphereStart = initialTie.Position + new float3(-0.08f, -0.18f, -0.10f);
            float3 sphereEnd = initialTie.Position + new float3(0.08f, -0.14f, -0.06f);
            float3 pinBase = refSolver.State.Positions[refSolver.State.GetNodeIndex(1, 6)];

            for (int f = 1; f <= frameCount; f++)
            {
                float simTime = f * FrameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);
                TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                float uPrev = (f - 1) / (float)frameCount;
                float uCurr = f / (float)frameCount;
                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = math.lerp(sphereStart, sphereEnd, uPrev),
                    CurrCenter = math.lerp(sphereStart, sphereEnd, uCurr),
                    Radius = 0.032f,
                    Friction = 0.25f,
                    Active = true
                });
                stage2.SetGrabPin(0, new GrabPinInput
                {
                    RodIndex = 1,
                    NodeIndex = 6,
                    PrevTargetWorldPos = pinBase + new float3(0.0f, 0.0f, uPrev * 0.20f),
                    TargetWorldPos = pinBase + new float3(0.0f, 0.0f, uCurr * 0.20f),
                    InterpolateTarget = true,
                    Compliance = 1.0e-4f,
                    MaxTensionNewtons = 0.02f,
                    Active = true
                });

                refSolver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                optSolver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);

                AssertBitExactState(refSolver.State, optSolver.State, $"{label}_f{f}");

                prevPose = currPose;
                prevTie = currTie;
            }
        }

        private static void RunBenchmarkRow(
            StringBuilder sb,
            string name,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            int warmupFrames,
            int measureFrames,
            int expectedPairs,
            int expectedNodes)
        {
            SolverExecutionMode[] execModes = { SolverExecutionMode.BurstJob, SolverExecutionMode.BurstParallelFor };
            for (int em = 0; em < execModes.Length; em++)
            {
                SolverExecutionMode mode = execModes[em];
                RunResult refRes = RunScenario(mode, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState refState);
                try
                {
                    RunResult optRes = RunScenario(mode, RepulsionPass2Mode.NearPairCache, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState optState);
                    try
                    {
                        AssertBitExactState(refState, optState, $"{name}_{mode}");
                        Assert.AreEqual(expectedPairs, optRes.EndOverlapPairs, $"{name}_{mode}: endOverlapPairs");
                        Assert.AreEqual(expectedNodes, optRes.EndOverlapNodes, $"{name}_{mode}: endOverlapNodes");
                        double pct = (optRes.MedianMs - refRes.MedianMs) / math.max(1.0e-9, refRes.MedianMs) * 100.0;
                        sb.AppendLine($"| {name} | {mode} | {refRes.MedianMs:F3} | {optRes.MedianMs:F3} | {pct:+0.0;-0.0;0.0}% | YES | {optRes.EndOverlapPairs}/{optRes.EndOverlapNodes} |");
                    }
                    finally
                    {
                        optState.Dispose();
                    }
                }
                finally
                {
                    refState.Dispose();
                }
            }
        }

        private struct RunResult
        {
            public double MedianMs;
            public int EndOverlapPairs;
            public int EndOverlapNodes;
            public RepulsionPass2StatsNative Stats;
        }

        private static RunResult RunScenario(
            SolverExecutionMode execMode,
            RepulsionPass2Mode pass2Mode,
            bool collectDiag,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            int warmupFrames,
            int measureFrames,
            out PonytailState snapshotState)
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = rodCount;
            profile.SegmentsPerRod = segsPerRod;
            profile.Wetness = wetness;

            SolverConfig config = SolverConfig.Default;
            if (useBodySdf)
            {
                BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            }

            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, execMode);
            solver.ParallelForBatchCount = 1;
            solver.EnableStep45Diagnostics = false;
            solver.EnableRepulsionDiagnostics = collectDiag;
            solver.RepulsionPass2Mode = pass2Mode;

            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;
            int totalFrames = warmupFrames + measureFrames;
            double[] frameTimesMs = new double[measureFrames];
            Stopwatch sw = new Stopwatch();

            for (int f = 1; f <= totalFrames; f++)
            {
                float simTime = f * FrameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);

                TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                BodySdfRigPair sdfPair = useBodySdf
                    ? BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit)
                    : BodySdfRigPair.Empty;

                if (collectDiag && f == warmupFrames + 1)
                {
                    solver.ResetRepulsionDiagnostics();
                }

                sw.Restart();
                solver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);
                sw.Stop();

                if (f > warmupFrames)
                {
                    frameTimesMs[f - warmupFrames - 1] = sw.Elapsed.TotalMilliseconds;
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"{execMode}/{pass2Mode}: non-finite state.");

            Array.Sort(frameTimesMs);
            double medianMs = (measureFrames % 2 == 1)
                ? frameTimesMs[measureFrames / 2]
                : 0.5 * (frameTimesMs[measureFrames / 2 - 1] + frameTimesMs[measureFrames / 2]);

            ComputeOverlapSnapshot(solver.State, out int overlapPairs, out int overlapNodes);

            snapshotState = new PonytailState(profile, Allocator.Persistent);
            snapshotState.Positions.CopyFrom(solver.State.Positions);
            snapshotState.PrevPositions.CopyFrom(solver.State.PrevPositions);
            snapshotState.Velocities.CopyFrom(solver.State.Velocities);
            snapshotState.Orientations.CopyFrom(solver.State.Orientations);
            snapshotState.PrevOrientations.CopyFrom(solver.State.PrevOrientations);
            snapshotState.AngularVelocities.CopyFrom(solver.State.AngularVelocities);

            return new RunResult
            {
                MedianMs = medianMs,
                EndOverlapPairs = overlapPairs,
                EndOverlapNodes = overlapNodes,
                Stats = collectDiag ? solver.RepulsionDiagnostics : default
            };
        }

        private static void AssertBitExactPositions(PonytailState expected, PonytailState actual, string label)
        {
            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.IsTrue(math.all(math.asuint(expected.Positions[i]) == math.asuint(actual.Positions[i])), $"{label}: Positions[{i}] mismatch.");
            }
        }

        private static void AssertBitExactState(PonytailState expected, PonytailState actual, string label)
        {
            Assert.AreEqual(expected.TotalNodeCount, actual.TotalNodeCount, label);
            Assert.AreEqual(expected.TotalSegmentCount, actual.TotalSegmentCount, label);

            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.IsTrue(math.all(math.asuint(expected.Positions[i]) == math.asuint(actual.Positions[i])), $"{label}: Positions[{i}]");
                Assert.IsTrue(math.all(math.asuint(expected.PrevPositions[i]) == math.asuint(actual.PrevPositions[i])), $"{label}: PrevPositions[{i}]");
                Assert.IsTrue(math.all(math.asuint(expected.Velocities[i]) == math.asuint(actual.Velocities[i])), $"{label}: Velocities[{i}]");
            }

            for (int j = 0; j < expected.TotalSegmentCount; j++)
            {
                Assert.IsTrue(math.all(math.asuint(expected.Orientations[j].value) == math.asuint(actual.Orientations[j].value)), $"{label}: Orientations[{j}]");
                Assert.IsTrue(math.all(math.asuint(expected.PrevOrientations[j].value) == math.asuint(actual.PrevOrientations[j].value)), $"{label}: PrevOrientations[{j}]");
                Assert.IsTrue(math.all(math.asuint(expected.AngularVelocities[j]) == math.asuint(actual.AngularVelocities[j])), $"{label}: AngularVelocities[{j}]");
            }
        }

        private static void ComputeOverlapSnapshot(PonytailState state, out int overlapPairs, out int overlapNodes)
        {
            overlapPairs = 0;
            overlapNodes = 0;
            int totalNodes = state.TotalNodeCount;
            bool[] nodeHit = new bool[totalNodes];
            int nodesPerRod = state.NodesPerRod;

            for (int rodA = 0; rodA < state.RodCount - 1; rodA++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(rodA, i);
                    float rA = state.CollisionRadii[idxA];
                    float wA = state.InvMasses[idxA];
                    double3 xA = (double3)state.Positions[idxA];

                    for (int rodB = rodA + 1; rodB < state.RodCount; rodB++)
                    {
                        for (int j = 0; j < nodesPerRod; j++)
                        {
                            int idxB = state.GetNodeIndex(rodB, j);
                            double wSum = (double)wA + (double)state.InvMasses[idxB];
                            double minDist = (double)rA + (double)state.CollisionRadii[idxB];
                            if (wSum <= 0.0 || minDist <= 0.0)
                            {
                                continue;
                            }

                            double distSq = math.lengthsq((double3)state.Positions[idxB] - xA);
                            if (distSq < minDist * minDist)
                            {
                                overlapPairs++;
                                nodeHit[idxA] = true;
                                nodeHit[idxB] = true;
                            }
                        }
                    }
                }
            }

            for (int i = 0; i < totalNodes; i++)
            {
                if (nodeHit[i])
                {
                    overlapNodes++;
                }
            }
        }
    }
}
