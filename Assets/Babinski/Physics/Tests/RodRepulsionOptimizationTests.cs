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
using Unity.Jobs.LowLevel.Unsafe;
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
        [Timeout(600000)]
        public void NearPairCache_MatchesTwoPassSpatialHashBitExact_OnA1A3A4AndRichFixture()
        {
            bool prevDebugger = JobsUtility.JobDebuggerEnabled;
            try
            {
                JobsUtility.JobDebuggerEnabled = true;

                StringBuilder sb = new StringBuilder(2048);
                sb.AppendLine("=== Issue #93 PR 93-C Phase 2: NearPairCache Stats (4096 Buckets) ===");

                AssertScenarioBitExact(sb, "A1_16x20_NoSdf_RepON", 16, 20, 0.00f, useBodySdf: false, warmupFrames: 20, measureFrames: 60, expectedPairs: 169, expectedNodes: 66);
                AssertScenarioBitExact(sb, "A3_16x20_Hs2SdfMid_RepON", 16, 20, 0.40f, useBodySdf: true, warmupFrames: 20, measureFrames: 60, expectedPairs: 178, expectedNodes: 63);
                AssertScenarioBitExact(sb, "A4_24x24_Hs2SdfMid_RepON", 24, 24, 0.40f, useBodySdf: true, warmupFrames: 15, measureFrames: 30, expectedPairs: 722, expectedNodes: 228);

                // Rich fixture: HS2 SDF + DynamicSphere + GrabPin slip across ALL 8 mode combinations
                // (Managed / BurstJob / BurstParallelFor batch=1 / BurstParallelFor batch=4) x (TwoPassSpatialHash / NearPairCache)
                AssertRichFixtureBitExactAcrossAllModes();

                TestContext.Out.WriteLine(sb.ToString());
            }
            finally
            {
                JobsUtility.JobDebuggerEnabled = prevDebugger;
            }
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
            // Unity IJobParallelFor.Schedule(RodCount, batchCount):
            //   batch=1 schedules 1 rod per chunk (maximum worker parallelism),
            //   batch=4 schedules 4 rods per chunk (multi-rod batching inside a single worker task).
            RunResult bjTwoPass = RunScenario(SolverExecutionMode.BurstJob, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState bjTwoPassState, parallelForBatchCount: 1);
            try
            {
                // 1. BurstJob: TwoPass vs NearPairCache (+ diagnostics baseline)
                RunResult bjCache = RunScenario(SolverExecutionMode.BurstJob, RepulsionPass2Mode.NearPairCache, collectDiag: true, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState bjCacheState, parallelForBatchCount: 1);
                try
                {
                    AssertBitExactState(bjTwoPassState, bjCacheState, $"{name}_BurstJob");
                    Assert.AreEqual(expectedPairs, bjCache.EndOverlapPairs, $"{name}_BurstJob: endOverlapPairs");
                    Assert.AreEqual(expectedNodes, bjCache.EndOverlapNodes, $"{name}_BurstJob: endOverlapNodes");
                    Assert.AreEqual(bjTwoPass.EndOverlapPairs, bjCache.EndOverlapPairs, $"{name}_BurstJob: overlap pair mismatch vs TwoPass");
                    Assert.AreEqual(bjTwoPass.EndOverlapNodes, bjCache.EndOverlapNodes, $"{name}_BurstJob: overlap node mismatch vs TwoPass");

                    RepulsionPass2StatsNative bjStats = bjCache.Stats;
                    Assert.LessOrEqual(bjStats.NearPairCacheRollbacks, bjStats.TotalProjectCalls / 100, $"{name}: rollback rate exceeded 1% ({bjStats.NearPairCacheRollbacks}/{bjStats.TotalProjectCalls}).");
                    Assert.AreEqual(0L, bjStats.NearPairCacheOverflows, $"{name}: expected 0 overflows.");
                    double meanPairs = bjStats.CallsWithAnyOverlap > 0 ? (double)bjStats.NearPairCachePairsSum / bjStats.CallsWithAnyOverlap : 0.0;
                    double collPct = bjStats.Pass1WhileIters > 0 ? (100.0 * bjStats.Pass1BucketCollisions) / bjStats.Pass1WhileIters : 0.0;
                    sb.AppendLine($"[{name}] calls={bjStats.TotalProjectCalls} anyOv={bjStats.CallsWithAnyOverlap} reuse={bjStats.ReuseSpatialHashCalls} nearPairs(mean={meanPairs:F1}, max={bjStats.NearPairCachePairsMax}) bucketCollisions={collPct:F1}% ({bjStats.Pass1BucketCollisions}/{bjStats.Pass1WhileIters}) rollbacks={bjStats.NearPairCacheRollbacks} overflows={bjStats.NearPairCacheOverflows}");

                    // 2. BurstParallelFor (batch=1): within-mode, cross-mode vs BurstJob, and exact RepulsionDiagnostics parity
                    RunResult pf1TwoPass = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pf1TwoPassState, parallelForBatchCount: 1);
                    try
                    {
                        RunResult pf1Cache = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.NearPairCache, collectDiag: true, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pf1CacheState, parallelForBatchCount: 1);
                        try
                        {
                            AssertBitExactState(pf1TwoPassState, pf1CacheState, $"{name}_BurstParallelFor_b1_WithinMode");
                            AssertBitExactState(bjTwoPassState, pf1TwoPassState, $"{name}_BurstParallelFor_b1_TwoPass_Vs_BurstJob");
                            AssertBitExactState(bjTwoPassState, pf1CacheState, $"{name}_BurstParallelFor_b1_Cache_Vs_BurstJob");
                            Assert.AreEqual(expectedPairs, pf1Cache.EndOverlapPairs, $"{name}_BurstParallelFor_b1: endOverlapPairs");
                            Assert.AreEqual(expectedNodes, pf1Cache.EndOverlapNodes, $"{name}_BurstParallelFor_b1: endOverlapNodes");
                            AssertRepulsionStatsExact(in bjStats, in pf1Cache.Stats, $"{name}_BurstParallelFor_b1");
                        }
                        finally
                        {
                            pf1CacheState.Dispose();
                        }
                    }
                    finally
                    {
                        pf1TwoPassState.Dispose();
                    }

                    // 3. BurstParallelFor (batch=4): multi-rod batching within-mode and cross-mode vs BurstJob
                    RunResult pf4TwoPass = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pf4TwoPassState, parallelForBatchCount: 4);
                    try
                    {
                        RunResult pf4Cache = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.NearPairCache, collectDiag: false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pf4CacheState, parallelForBatchCount: 4);
                        try
                        {
                            AssertBitExactState(pf4TwoPassState, pf4CacheState, $"{name}_BurstParallelFor_b4_WithinMode");
                            AssertBitExactState(bjTwoPassState, pf4TwoPassState, $"{name}_BurstParallelFor_b4_TwoPass_Vs_BurstJob");
                            AssertBitExactState(bjTwoPassState, pf4CacheState, $"{name}_BurstParallelFor_b4_Cache_Vs_BurstJob");
                            Assert.AreEqual(expectedPairs, pf4Cache.EndOverlapPairs, $"{name}_BurstParallelFor_b4: endOverlapPairs");
                            Assert.AreEqual(expectedNodes, pf4Cache.EndOverlapNodes, $"{name}_BurstParallelFor_b4: endOverlapNodes");
                        }
                        finally
                        {
                            pf4CacheState.Dispose();
                        }
                    }
                    finally
                    {
                        pf4TwoPassState.Dispose();
                    }
                }
                finally
                {
                    bjCacheState.Dispose();
                }
            }
            finally
            {
                bjTwoPassState.Dispose();
            }
        }

        private static void AssertRichFixtureBitExactAcrossAllModes()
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

            using var mgdTwoPass = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var mgdCache = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var bjTwoPass = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var bjCache = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var pf1TwoPass = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            using var pf1Cache = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            using var pf4TwoPass = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            using var pf4Cache = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);

            mgdTwoPass.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
            mgdCache.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;
            bjTwoPass.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
            bjCache.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;
            pf1TwoPass.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
            pf1Cache.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;
            pf4TwoPass.RepulsionPass2Mode = RepulsionPass2Mode.TwoPassSpatialHash;
            pf4Cache.RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache;

            pf1TwoPass.ParallelForBatchCount = 1;
            pf1Cache.ParallelForBatchCount = 1;
            pf4TwoPass.ParallelForBatchCount = 4;
            pf4Cache.ParallelForBatchCount = 4;

            const int frameCount = 12;
            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;
            float3 sphereStart = initialTie.Position + new float3(-0.08f, -0.18f, -0.10f);
            float3 sphereEnd = initialTie.Position + new float3(0.08f, -0.14f, -0.06f);
            float3 pinBase = mgdTwoPass.State.Positions[mgdTwoPass.State.GetNodeIndex(1, 6)];
            bool sawGrabPinSlip = false;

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

                mgdTwoPass.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                mgdCache.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                bjTwoPass.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                bjCache.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                pf1TwoPass.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                pf1Cache.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                pf4TwoPass.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                pf4Cache.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);

                Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, pf1TwoPass.LastBurstParallelDispatchPath, $"Rich_f{f}: pf1TwoPass dispatch path");
                Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, pf1Cache.LastBurstParallelDispatchPath, $"Rich_f{f}: pf1Cache dispatch path");
                Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, pf4TwoPass.LastBurstParallelDispatchPath, $"Rich_f{f}: pf4TwoPass dispatch path");
                Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, pf4Cache.LastBurstParallelDispatchPath, $"Rich_f{f}: pf4Cache dispatch path");

                if (mgdTwoPass.State.GrabPinSlipped[0] != 0)
                {
                    sawGrabPinSlip = true;
                }

                // Compare ALL 7 other solvers directly against Managed (TwoPassSpatialHash) ground truth
                AssertBitExactSolverFull(mgdTwoPass, mgdCache, $"Rich_MgdCache_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, bjTwoPass, $"Rich_BjTwoPass_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, bjCache, $"Rich_BjCache_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, pf1TwoPass, $"Rich_Pf1TwoPass_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, pf1Cache, $"Rich_Pf1Cache_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, pf4TwoPass, $"Rich_Pf4TwoPass_vs_MgdTwoPass_f{f}");
                AssertBitExactSolverFull(mgdTwoPass, pf4Cache, $"Rich_Pf4Cache_vs_MgdTwoPass_f{f}");

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(sawGrabPinSlip, "Rich fixture must trigger GrabPin slip at least once.");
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
            RunResult bjRef = RunScenario(SolverExecutionMode.BurstJob, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState bjRefState, parallelForBatchCount: 1);
            try
            {
                RunResult bjOpt = RunScenario(SolverExecutionMode.BurstJob, RepulsionPass2Mode.NearPairCache, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState bjOptState, parallelForBatchCount: 1);
                try
                {
                    AssertBitExactState(bjRefState, bjOptState, $"{name}_BurstJob");
                    Assert.AreEqual(expectedPairs, bjOpt.EndOverlapPairs, $"{name}_BurstJob: endOverlapPairs");
                    Assert.AreEqual(expectedNodes, bjOpt.EndOverlapNodes, $"{name}_BurstJob: endOverlapNodes");
                    double bjPct = (bjOpt.MedianMs - bjRef.MedianMs) / math.max(1.0e-9, bjRef.MedianMs) * 100.0;
                    sb.AppendLine($"| {name} | BurstJob | {bjRef.MedianMs:F3} | {bjOpt.MedianMs:F3} | {bjPct:+0.0;-0.0;0.0}% | YES | {bjOpt.EndOverlapPairs}/{bjOpt.EndOverlapNodes} |");

                    RunResult pfRef = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.TwoPassSpatialHash, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pfRefState, parallelForBatchCount: 1);
                    try
                    {
                        RunResult pfOpt = RunScenario(SolverExecutionMode.BurstParallelFor, RepulsionPass2Mode.NearPairCache, false, rodCount, segsPerRod, wetness, useBodySdf, warmupFrames, measureFrames, out PonytailState pfOptState, parallelForBatchCount: 1);
                        try
                        {
                            AssertBitExactState(pfRefState, pfOptState, $"{name}_BurstParallelFor");
                            AssertBitExactState(bjRefState, pfRefState, $"{name}_CrossMode_TwoPass_Pf_vs_Bj");
                            AssertBitExactState(bjRefState, pfOptState, $"{name}_CrossMode_Cache_Pf_vs_Bj");
                            Assert.AreEqual(expectedPairs, pfOpt.EndOverlapPairs, $"{name}_BurstParallelFor: endOverlapPairs");
                            Assert.AreEqual(expectedNodes, pfOpt.EndOverlapNodes, $"{name}_BurstParallelFor: endOverlapNodes");
                            double pfPct = (pfOpt.MedianMs - pfRef.MedianMs) / math.max(1.0e-9, pfRef.MedianMs) * 100.0;
                            sb.AppendLine($"| {name} | BurstParallelFor | {pfRef.MedianMs:F3} | {pfOpt.MedianMs:F3} | {pfPct:+0.0;-0.0;0.0}% | YES | {pfOpt.EndOverlapPairs}/{pfOpt.EndOverlapNodes} |");
                        }
                        finally
                        {
                            pfOptState.Dispose();
                        }
                    }
                    finally
                    {
                        pfRefState.Dispose();
                    }
                }
                finally
                {
                    bjOptState.Dispose();
                }
            }
            finally
            {
                bjRefState.Dispose();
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
            out PonytailState snapshotState,
            int parallelForBatchCount = 1)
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
            solver.ParallelForBatchCount = parallelForBatchCount;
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

                if (execMode == SolverExecutionMode.BurstParallelFor && rodCount >= PonytailSolver.MinParallelForRodCount)
                {
                    Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, solver.LastBurstParallelDispatchPath, $"{execMode}/batch={parallelForBatchCount}/f{f}: unexpected dispatch path.");
                }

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

        private static void AssertRepulsionStatsExact(in RepulsionPass2StatsNative expected, in RepulsionPass2StatsNative actual, string label)
        {
            Assert.AreEqual(expected.TotalProjectCalls, actual.TotalProjectCalls, $"{label}: TotalProjectCalls");
            Assert.AreEqual(expected.CallsWithAnyOverlap, actual.CallsWithAnyOverlap, $"{label}: CallsWithAnyOverlap");
            Assert.AreEqual(expected.ReuseSpatialHashCalls, actual.ReuseSpatialHashCalls, $"{label}: ReuseSpatialHashCalls");
            Assert.AreEqual(expected.Pass1WhileIters, actual.Pass1WhileIters, $"{label}: Pass1WhileIters");
            Assert.AreEqual(expected.Pass1BucketCollisions, actual.Pass1BucketCollisions, $"{label}: Pass1BucketCollisions");
            Assert.AreEqual(expected.NearPairCachePairsSum, actual.NearPairCachePairsSum, $"{label}: NearPairCachePairsSum");
            Assert.AreEqual(expected.NearPairCachePairsMax, actual.NearPairCachePairsMax, $"{label}: NearPairCachePairsMax");
            Assert.AreEqual(expected.NearPairCacheOverflows, actual.NearPairCacheOverflows, $"{label}: NearPairCacheOverflows");
            Assert.AreEqual(expected.NearPairCacheRollbacks, actual.NearPairCacheRollbacks, $"{label}: NearPairCacheRollbacks");
        }

        private static void AssertBitExactSolverFull(PonytailSolver expected, PonytailSolver actual, string label)
        {
            AssertBitExactState(expected.State, actual.State, label);

            for (int i = 0; i < expected.State.TotalNodeCount; i++)
            {
                Assert.AreEqual(expected.State.BodyContactSlotCounts[i], actual.State.BodyContactSlotCounts[i], $"{label}: BodyContactSlotCounts[{i}]");
                int count = expected.State.BodyContactSlotCounts[i];
                int baseIdx = i * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < count; s++)
                {
                    BodyContactFrictionSlot e = expected.State.BodyContactSlots[baseIdx + s];
                    BodyContactFrictionSlot a = actual.State.BodyContactSlots[baseIdx + s];
                    Assert.AreEqual(e.PrimitiveIndex, a.PrimitiveIndex, $"{label}: slot[{i},{s}].PrimitiveIndex");
                    Assert.AreEqual(e.SubKey, a.SubKey, $"{label}: slot[{i},{s}].SubKey");
                    Assert.AreEqual(e.ContactKind, a.ContactKind, $"{label}: slot[{i},{s}].ContactKind");
                    Assert.AreEqual(e.ActiveInCurrentPass, a.ActiveInCurrentPass, $"{label}: slot[{i},{s}].ActiveInCurrentPass");
                    Assert.AreEqual(math.asuint(e.AccumulatedPushout), math.asuint(a.AccumulatedPushout), $"{label}: slot[{i},{s}].AccumulatedPushout");
                    Assert.IsTrue(math.all(math.asuint(e.AccumulatedFrictionApplied) == math.asuint(a.AccumulatedFrictionApplied)), $"{label}: slot[{i},{s}].AccumulatedFrictionApplied");
                    Assert.IsTrue(math.all(math.asuint(e.Normal) == math.asuint(a.Normal)), $"{label}: slot[{i},{s}].Normal");
                    Assert.IsTrue(math.all(math.asuint(e.BodyDisplacement) == math.asuint(a.BodyDisplacement)), $"{label}: slot[{i},{s}].BodyDisplacement");
                }
            }

            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                Assert.AreEqual(math.asuint(expected.State.GrabPinTensionsNewtons[p]), math.asuint(actual.State.GrabPinTensionsNewtons[p]), $"{label}: GrabPinTensionsNewtons[{p}]");
                Assert.AreEqual(expected.State.GrabPinSlipped[p], actual.State.GrabPinSlipped[p], $"{label}: GrabPinSlipped[{p}]");
            }

            FinalConstraintViolations ev = expected.LastFinalViolations;
            FinalConstraintViolations av = actual.LastFinalViolations;
            Assert.AreEqual(math.asuint(ev.MaxRodTotalLengthRelError), math.asuint(av.MaxRodTotalLengthRelError), $"{label}: MaxRodTotalLengthRelError");
            Assert.AreEqual(math.asuint(ev.MaxSegmentLengthRelError), math.asuint(av.MaxSegmentLengthRelError), $"{label}: MaxSegmentLengthRelError");
            Assert.AreEqual(math.asuint(ev.MaxBodySdfNodePenetration), math.asuint(av.MaxBodySdfNodePenetration), $"{label}: MaxBodySdfNodePenetration");
            Assert.AreEqual(math.asuint(ev.MaxBodySdfMidpointPenetration), math.asuint(av.MaxBodySdfMidpointPenetration), $"{label}: MaxBodySdfMidpointPenetration");
            Assert.AreEqual(math.asuint(ev.MaxDynamicSpherePenetration), math.asuint(av.MaxDynamicSpherePenetration), $"{label}: MaxDynamicSpherePenetration");
            Assert.AreEqual(math.asuint(ev.MaxRepulsionOverlapRatio), math.asuint(av.MaxRepulsionOverlapRatio), $"{label}: MaxRepulsionOverlapRatio");
            Assert.AreEqual(ev.HasLengthViolation, av.HasLengthViolation, $"{label}: HasLengthViolation");
            Assert.AreEqual(ev.HasBodySdfViolation, av.HasBodySdfViolation, $"{label}: HasBodySdfViolation");
            Assert.AreEqual(ev.HasDynamicSphereViolation, av.HasDynamicSphereViolation, $"{label}: HasDynamicSphereViolation");
            Assert.AreEqual(ev.HasRepulsionViolation, av.HasRepulsionViolation, $"{label}: HasRepulsionViolation");

            Assert.AreEqual(
                BitConverter.DoubleToInt64Bits(expected.TotalSimulatedTime),
                BitConverter.DoubleToInt64Bits(actual.TotalSimulatedTime),
                $"{label}: TotalSimulatedTime");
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
