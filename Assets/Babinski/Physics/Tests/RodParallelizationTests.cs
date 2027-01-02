using System;
using System.Diagnostics;
using System.Text;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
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
    /// Issue #93 PR 93-B: IJobParallelFor ベースの <see cref="SolverExecutionMode.BurstParallelFor"/> に対する
    /// 0-ULP ビット完全一致・Job Safety Debugger・複数フラッシュ・A1〜A4 相対ベンチマークテスト。
    /// すべて完全合成フィクスチャのみで決定論的に実行され、時間に基づく合否判定は含まない。
    /// </summary>
    public sealed class RodParallelizationTests
    {
        private const float FrameDt = 1.0f / 60.0f;
        private const int SubstepsPerFrame = 16;

        [Test]
        public void BurstParallelFor_MatchesBurstJobBitExact_AcrossBatchCountsAndJobSafetyDebugger()
        {
            bool prevDebugger = JobsUtility.JobDebuggerEnabled;
            try
            {
                JobsUtility.JobDebuggerEnabled = true;

                // 1. 16x20: HS2 SDF + 中点 + DynamicSphere + GrabPin すり抜け + Allocator.Temp CustomRootOffsets + Diagnostics
                int[] batchCounts16 = { 1, 2, 4, 8 };
                for (int b = 0; b < batchCounts16.Length; b++)
                {
                    int batchCount = batchCounts16[b];
                    AssertRichFixtureMatchesBurstJob(
                        rodCount: 16,
                        segsPerRod: 20,
                        constraintIterations: SolverConfig.Default.ConstraintIterations,
                        batchCount: batchCount,
                        frameCount: 16,
                        substepsPerFrame: SubstepsPerFrame,
                        useCustomTempOffsets: true,
                        label: $"16x20_rich_batch{batchCount}");
                }

                // 2. 24x24: HS2 SDF + 中点
                int[] batchCounts24 = { 1, 4 };
                for (int b = 0; b < batchCounts24.Length; b++)
                {
                    int batchCount = batchCounts24[b];
                    AssertRichFixtureMatchesBurstJob(
                        rodCount: 24,
                        segsPerRod: 24,
                        constraintIterations: SolverConfig.Default.ConstraintIterations,
                        batchCount: batchCount,
                        frameCount: 8,
                        substepsPerFrame: SubstepsPerFrame,
                        useCustomTempOffsets: false,
                        label: $"24x24_batch{batchCount}");
                }

                // 3. RodCount = MinParallelForRodCount - 1 (= 3) フォールバック経路
                AssertRichFixtureMatchesBurstJob(
                    rodCount: PonytailSolver.MinParallelForRodCount - 1,
                    segsPerRod: 16,
                    constraintIterations: SolverConfig.Default.ConstraintIterations,
                    batchCount: 1,
                    frameCount: 10,
                    substepsPerFrame: SubstepsPerFrame,
                    useCustomTempOffsets: true,
                    label: "3x16_fallback");

                // 3b. RodCount = MinParallelForRodCount (= 4) 並列ディスパッチ境界（3 -> 4 遷移確認）
                int[] boundaryBatches = { 1, 2 };
                for (int b = 0; b < boundaryBatches.Length; b++)
                {
                    int batchCount = boundaryBatches[b];
                    AssertRichFixtureMatchesBurstJob(
                        rodCount: PonytailSolver.MinParallelForRodCount,
                        segsPerRod: 16,
                        constraintIterations: SolverConfig.Default.ConstraintIterations,
                        batchCount: batchCount,
                        frameCount: 10,
                        substepsPerFrame: SubstepsPerFrame,
                        useCustomTempOffsets: true,
                        label: $"4x16_parallelBoundary_batch{batchCount}");
                }

                // 4. ConstraintIterations = 0 エッジケース
                AssertRichFixtureMatchesBurstJob(
                    rodCount: 8,
                    segsPerRod: 12,
                    constraintIterations: 0,
                    batchCount: 2,
                    frameCount: 8,
                    substepsPerFrame: SubstepsPerFrame,
                    useCustomTempOffsets: false,
                    label: "8x12_iter0");
            }
            finally
            {
                JobsUtility.JobDebuggerEnabled = prevDebugger;
            }
        }

        [Test]
        public void BurstParallelFor_MultiFlushLongSubstepRun_MatchesBurstJobBitExact()
        {
            bool prevDebugger = JobsUtility.JobDebuggerEnabled;
            try
            {
                JobsUtility.JobDebuggerEnabled = true;

                // substepCount = 40 -> MaxQueuedSubstepsPerFlush(16) を跨ぐ 3 フラッシュ (16 + 16 + 8)
                AssertRichFixtureMatchesBurstJob(
                    rodCount: 12,
                    segsPerRod: 16,
                    constraintIterations: SolverConfig.Default.ConstraintIterations,
                    batchCount: 3,
                    frameCount: 4,
                    substepsPerFrame: 40,
                    useCustomTempOffsets: true,
                    label: "12x16_multiFlush40");
            }
            finally
            {
                JobsUtility.JobDebuggerEnabled = prevDebugger;
            }
        }

        [Test]
        public void BurstParallelFor_ClearsGlobalGrabPinAndTailMultipliers_MatchesBurstJobAndManagedBitExact()
        {
            // Direct unit check on ClearGlobalLagrangeMultipliers for LambdaGrabPin and oversized LambdaRootOrientation tail
            NativeArray<float3> oversizedRootLambda = new NativeArray<float3>(6, Allocator.Persistent);
            NativeArray<float> grabLambda = new NativeArray<float>(Stage2Input.MaxGrabPins, Allocator.Persistent);
            try
            {
                for (int r = 0; r < oversizedRootLambda.Length; r++)
                {
                    oversizedRootLambda[r] = new float3(r + 1.0f, r + 2.0f, r + 3.0f);
                }

                for (int p = 0; p < grabLambda.Length; p++)
                {
                    grabLambda[p] = 10.0f + p;
                }

                PonytailStateBuffers tailBuffers = new PonytailStateBuffers
                {
                    RodCount = 4,
                    LambdaRootOrientation = oversizedRootLambda,
                    LambdaGrabPin = grabLambda
                };
                PonytailStateBuffers.ClearGlobalLagrangeMultipliers(ref tailBuffers);

                for (int r = 0; r < 4; r++)
                {
                    Assert.AreEqual(new float3(r + 1.0f, r + 2.0f, r + 3.0f), oversizedRootLambda[r], $"Active rod {r} must be untouched.");
                }

                for (int r = 4; r < oversizedRootLambda.Length; r++)
                {
                    Assert.AreEqual(float3.zero, oversizedRootLambda[r], $"Tail slot {r} must be cleared.");
                }

                for (int p = 0; p < grabLambda.Length; p++)
                {
                    Assert.AreEqual(0u, math.asuint(grabLambda[p]), $"LambdaGrabPin[{p}] must be cleared.");
                }
            }
            finally
            {
                if (oversizedRootLambda.IsCreated)
                {
                    oversizedRootLambda.Dispose();
                }

                if (grabLambda.IsCreated)
                {
                    grabLambda.Dispose();
                }
            }

            // End-to-end check: seed sentinel values into LambdaGrabPin before stepping Managed / BurstJob / BurstParallelFor
            bool prevDebugger = JobsUtility.JobDebuggerEnabled;
            try
            {
                JobsUtility.JobDebuggerEnabled = true;

                HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
                BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

                HairProfile profile = HairProfile.Default;
                profile.RodCount = 8;
                profile.SegmentsPerRod = 12;
                profile.LengthMeters = 0.36f;
                profile.Wetness = 0.40f;

                SolverConfig config = SolverConfig.Default;
                BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
                TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

                using var mgdSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.Managed);
                using var bjSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
                using var pfSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
                pfSolver.ParallelForBatchCount = 2;
                mgdSolver.EnableStep45Diagnostics = true;
                bjSolver.EnableStep45Diagnostics = true;
                pfSolver.EnableStep45Diagnostics = true;

                float dt = config.FixedSubstepDt;
                HumanoidBonePoseSnapshot prevPose = restPose;
                TieFrame prevTie = initialTie;
                float3 pinBase = mgdSolver.State.Positions[mgdSolver.State.GetNodeIndex(1, 5)];
                bool sawSlip = false;

                for (int f = 1; f <= 8; f++)
                {
                    // Inject stale non-zero sentinel values into LambdaGrabPin before every frame
                    for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
                    {
                        float sentinel = (p + 1) * (0.25f * f);
                        mgdSolver.State.LambdaGrabPin[p] = sentinel;
                        bjSolver.State.LambdaGrabPin[p] = sentinel;
                        pfSolver.State.LambdaGrabPin[p] = sentinel;
                    }

                    float simTime = f * FrameDt;
                    HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                    HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                    TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);
                    TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                    BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                    Stage2Input stage2 = Stage2Input.Empty;
                    if (f <= 5)
                    {
                        stage2.SetGrabPin(0, new GrabPinInput
                        {
                            RodIndex = 1,
                            NodeIndex = 5,
                            PrevTargetWorldPos = pinBase + new float3(0.0f, 0.0f, (f - 1) * 0.03f),
                            TargetWorldPos = pinBase + new float3(0.0f, 0.0f, f * 0.03f),
                            InterpolateTarget = true,
                            Compliance = 1.0e-4f,
                            MaxTensionNewtons = 0.015f,
                            Active = true
                        });
                    }

                    mgdSolver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                    bjSolver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                    pfSolver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);

                    Assert.AreEqual(BurstParallelDispatchPath.ParallelFor, pfSolver.LastBurstParallelDispatchPath, $"frame {f}: expected ParallelFor dispatch.");
                    AssertBitExactFull(mgdSolver, bjSolver, $"ClearGlobal_MgdVsBj_f{f}");
                    AssertBitExactFull(mgdSolver, pfSolver, $"ClearGlobal_MgdVsPf_f{f}");

                    for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
                    {
                        Assert.AreEqual(math.asuint(mgdSolver.State.LambdaGrabPin[p]), math.asuint(bjSolver.State.LambdaGrabPin[p]), $"f{f}: Mgd vs Bj LambdaGrabPin[{p}]");
                        Assert.AreEqual(math.asuint(mgdSolver.State.LambdaGrabPin[p]), math.asuint(pfSolver.State.LambdaGrabPin[p]), $"f{f}: Mgd vs Pf LambdaGrabPin[{p}]");
                        if (f > 5)
                        {
                            Assert.AreEqual(0u, math.asuint(pfSolver.State.LambdaGrabPin[p]), $"f{f}: inactive LambdaGrabPin[{p}] must be zero.");
                        }
                    }

                    if (mgdSolver.State.GrabPinSlipped[0] != 0)
                    {
                        sawSlip = true;
                    }

                    prevPose = currPose;
                    prevTie = currTie;
                }

                Assert.IsTrue(sawSlip, "ClearGlobal test should trigger GrabPin slip.");
            }
            finally
            {
                JobsUtility.JobDebuggerEnabled = prevDebugger;
            }
        }

        [Test]
        public void BurstParallelFor_BenchmarkA1ToA4_PrintsRelativeComparisonVsBurstJob()
        {
            StringBuilder sb = new StringBuilder(2048);
            sb.AppendLine("=== Issue #93 PR 93-B: BurstJob vs BurstParallelFor Relative Benchmark (A1-A4) ===");
            sb.AppendLine("NOTE: Same-machine relative comparison against BurstJob baseline. No timing assertions.");
            sb.AppendLine("| Scenario | BurstJob (ms/f) | Parallel batch=1 (ms/f, %) | Parallel batch=2 (ms/f, %) | endOverlap (pairs/nodes) |");
            sb.AppendLine("|---|---:|---:|---:|---:|");

            RunBenchmarkScenario(sb, "A1_16x20_NoSdf_RepON", rodCount: 16, segsPerRod: 20, wetness: 0.00f, useBodySdf: false, enableRepulsion: true, warmupFrames: 20, measureFrames: 60);
            RunBenchmarkScenario(sb, "A2_16x20_NoSdf_RepOFF", rodCount: 16, segsPerRod: 20, wetness: 0.00f, useBodySdf: false, enableRepulsion: false, warmupFrames: 20, measureFrames: 60);
            RunBenchmarkScenario(sb, "A3_16x20_Hs2SdfMid_RepON", rodCount: 16, segsPerRod: 20, wetness: 0.40f, useBodySdf: true, enableRepulsion: true, warmupFrames: 20, measureFrames: 60);
            RunBenchmarkScenario(sb, "A4_24x24_Hs2SdfMid_RepON", rodCount: 24, segsPerRod: 24, wetness: 0.40f, useBodySdf: true, enableRepulsion: true, warmupFrames: 15, measureFrames: 30);

            TestContext.Out.WriteLine(sb.ToString());
        }

        private static void AssertRichFixtureMatchesBurstJob(
            int rodCount,
            int segsPerRod,
            int constraintIterations,
            int batchCount,
            int frameCount,
            int substepsPerFrame,
            bool useCustomTempOffsets,
            string label)
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = rodCount;
            profile.SegmentsPerRod = segsPerRod;
            profile.LengthMeters = 0.38f;
            profile.Wetness = 0.40f;

            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            config.ConstraintIterations = constraintIterations;
            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            using var refSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var parSolver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstParallelFor);
            parSolver.ParallelForBatchCount = batchCount;
            refSolver.EnableStep45Diagnostics = true;
            parSolver.EnableStep45Diagnostics = true;

            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;

            float3 sphereStart = initialTie.Position + new float3(-0.08f, -0.18f, -0.10f);
            float3 sphereEnd = initialTie.Position + new float3(0.08f, -0.14f, -0.06f);
            int targetRod = math.min(1, rodCount - 1);
            int targetNode = math.min(6, segsPerRod);
            float3 pinBase = refSolver.State.Positions[refSolver.State.GetNodeIndex(targetRod, targetNode)];

            bool sawGrabPinSlip = false;

            for (int f = 1; f <= frameCount; f++)
            {
                float simTime = f * FrameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);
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
                    RodIndex = targetRod,
                    NodeIndex = targetNode,
                    PrevTargetWorldPos = pinBase + new float3(0.0f, 0.0f, uPrev * 0.25f),
                    TargetWorldPos = pinBase + new float3(0.0f, 0.0f, uCurr * 0.25f),
                    InterpolateTarget = true,
                    Compliance = 1.0e-4f,
                    MaxTensionNewtons = 0.02f,
                    Active = true
                });

                NativeArray<float3> tempOffsets = default;
                try
                {
                    TieFramePair tiePair;
                    if (useCustomTempOffsets)
                    {
                        tempOffsets = new NativeArray<float3>(rodCount, Allocator.Temp);
                        for (int r = 0; r < rodCount; r++)
                        {
                            float3 baseOff = refSolver.State.DefaultRodRootOffsets[r];
                            float jitter = (r % 2 == 0 ? 1.0f : -1.0f) * 0.0005f;
                            tempOffsets[r] = baseOff + new float3(jitter, 0.0f, 0.0f);
                        }

                        tiePair = new TieFramePair(prevTie, currTie, tempOffsets);
                    }
                    else
                    {
                        tiePair = new TieFramePair(prevTie, currTie);
                    }

                    refSolver.StepSubsteps(substepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                    parSolver.StepSubsteps(substepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                }
                finally
                {
                    if (tempOffsets.IsCreated)
                    {
                        tempOffsets.Dispose();
                    }
                }

                if (refSolver.State.GrabPinSlipped[0] != 0)
                {
                    sawGrabPinSlip = true;
                }

                BurstParallelDispatchPath expectedPath = rodCount < PonytailSolver.MinParallelForRodCount
                    ? BurstParallelDispatchPath.SingleJobFallback
                    : BurstParallelDispatchPath.ParallelFor;
                Assert.AreEqual(expectedPath, parSolver.LastBurstParallelDispatchPath, $"{label}_f{f}: unexpected BurstParallelFor dispatch path.");

                AssertBitExactFull(refSolver, parSolver, $"{label}_f{f}");

                prevPose = currPose;
                prevTie = currTie;
            }

            if (constraintIterations > 0)
            {
                Assert.IsTrue(sawGrabPinSlip, $"{label}: fixture should trigger GrabPin slip at least once.");
            }
        }

        private static void RunBenchmarkScenario(
            StringBuilder sb,
            string name,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            bool enableRepulsion,
            int warmupFrames,
            int measureFrames)
        {
            BenchResult bj = MeasureMode(SolverExecutionMode.BurstJob, 1, rodCount, segsPerRod, wetness, useBodySdf, enableRepulsion, warmupFrames, measureFrames, out PonytailState refState);
            try
            {
                BenchResult pf1 = MeasureMode(SolverExecutionMode.BurstParallelFor, 1, rodCount, segsPerRod, wetness, useBodySdf, enableRepulsion, warmupFrames, measureFrames, out PonytailState pf1State);
                try
                {
                    AssertBitExactSnapshotFull(in bj, refState, in pf1, pf1State, $"{name}_batch1");
                    Assert.AreEqual(bj.EndOverlapPairs, pf1.EndOverlapPairs, $"{name}_batch1: endOverlapPairs mismatch.");
                    Assert.AreEqual(bj.EndOverlapNodes, pf1.EndOverlapNodes, $"{name}_batch1: endOverlapNodes mismatch.");

                    BenchResult pf2 = MeasureMode(SolverExecutionMode.BurstParallelFor, 2, rodCount, segsPerRod, wetness, useBodySdf, enableRepulsion, warmupFrames, measureFrames, out PonytailState pf2State);
                    try
                    {
                        AssertBitExactSnapshotFull(in bj, refState, in pf2, pf2State, $"{name}_batch2");
                        Assert.AreEqual(bj.EndOverlapPairs, pf2.EndOverlapPairs, $"{name}_batch2: endOverlapPairs mismatch.");
                        Assert.AreEqual(bj.EndOverlapNodes, pf2.EndOverlapNodes, $"{name}_batch2: endOverlapNodes mismatch.");

                        double pct1 = (pf1.MedianMs - bj.MedianMs) / math.max(1.0e-9, bj.MedianMs) * 100.0;
                        double pct2 = (pf2.MedianMs - bj.MedianMs) / math.max(1.0e-9, bj.MedianMs) * 100.0;
                        sb.AppendLine($"| {name} | {bj.MedianMs:F3} | {pf1.MedianMs:F3} ({pct1:+0.0;-0.0;0.0}%) | {pf2.MedianMs:F3} ({pct2:+0.0;-0.0;0.0}%) | {bj.EndOverlapPairs}/{bj.EndOverlapNodes} |");
                    }
                    finally
                    {
                        pf2State.Dispose();
                    }
                }
                finally
                {
                    pf1State.Dispose();
                }
            }
            finally
            {
                refState.Dispose();
            }
        }

        private struct BenchResult
        {
            public double MedianMs;
            public int EndOverlapPairs;
            public int EndOverlapNodes;
            public FinalConstraintViolations FinalViolations;
            public double TotalSimulatedTime;
        }

        private static BenchResult MeasureMode(
            SolverExecutionMode mode,
            int batchCount,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            bool enableRepulsion,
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
            if (!enableRepulsion)
            {
                profile.RootRadiusMeters = 0.0f;
                profile.MidRadiusMeters = 0.0f;
                profile.TipRadiusMeters = 0.0f;
            }

            SolverConfig config = SolverConfig.Default;
            if (useBodySdf)
            {
                BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            }

            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, mode);
            solver.ParallelForBatchCount = batchCount;
            solver.EnableStep45Diagnostics = false;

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

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"{mode} batch={batchCount}: non-finite state.");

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
            snapshotState.BodyContactSlotCounts.CopyFrom(solver.State.BodyContactSlotCounts);
            snapshotState.BodyContactSlots.CopyFrom(solver.State.BodyContactSlots);
            snapshotState.GrabPinTensionsNewtons.CopyFrom(solver.State.GrabPinTensionsNewtons);
            snapshotState.GrabPinSlipped.CopyFrom(solver.State.GrabPinSlipped);

            if (mode == SolverExecutionMode.BurstParallelFor)
            {
                BurstParallelDispatchPath expectedPath = rodCount < PonytailSolver.MinParallelForRodCount
                    ? BurstParallelDispatchPath.SingleJobFallback
                    : BurstParallelDispatchPath.ParallelFor;
                Assert.AreEqual(expectedPath, solver.LastBurstParallelDispatchPath, $"{mode} batch={batchCount}: unexpected dispatch path.");
            }

            return new BenchResult
            {
                MedianMs = medianMs,
                EndOverlapPairs = overlapPairs,
                EndOverlapNodes = overlapNodes,
                FinalViolations = solver.LastFinalViolations,
                TotalSimulatedTime = solver.TotalSimulatedTime
            };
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

        private static void AssertBitExactStateOnly(PonytailState expected, PonytailState actual, string label)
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

        private static void AssertBitExactSnapshotFull(
            in BenchResult expectedBench,
            PonytailState expectedState,
            in BenchResult actualBench,
            PonytailState actualState,
            string label)
        {
            AssertBitExactStateOnly(expectedState, actualState, label);
            AssertBitExactAuxiliaryState(expectedState, actualState, label);
            AssertBitExactFinalViolations(in expectedBench.FinalViolations, in actualBench.FinalViolations, label);
            Assert.AreEqual(
                BitConverter.DoubleToInt64Bits(expectedBench.TotalSimulatedTime),
                BitConverter.DoubleToInt64Bits(actualBench.TotalSimulatedTime),
                $"{label}: TotalSimulatedTime");
        }

        private static void AssertBitExactAuxiliaryState(PonytailState expected, PonytailState actual, string label)
        {
            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.AreEqual(expected.BodyContactSlotCounts[i], actual.BodyContactSlotCounts[i], $"{label}: BodyContactSlotCounts[{i}]");
                int count = expected.BodyContactSlotCounts[i];
                int baseIdx = i * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < count; s++)
                {
                    BodyContactFrictionSlot e = expected.BodyContactSlots[baseIdx + s];
                    BodyContactFrictionSlot a = actual.BodyContactSlots[baseIdx + s];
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
                Assert.AreEqual(math.asuint(expected.GrabPinTensionsNewtons[p]), math.asuint(actual.GrabPinTensionsNewtons[p]), $"{label}: GrabPinTensionsNewtons[{p}]");
                Assert.AreEqual(expected.GrabPinSlipped[p], actual.GrabPinSlipped[p], $"{label}: GrabPinSlipped[{p}]");
            }
        }

        private static void AssertBitExactFinalViolations(in FinalConstraintViolations ev, in FinalConstraintViolations av, string label)
        {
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
        }

        private static void AssertBitExactFull(PonytailSolver expected, PonytailSolver actual, string label)
        {
            AssertBitExactStateOnly(expected.State, actual.State, label);
            AssertBitExactAuxiliaryState(expected.State, actual.State, label);

            FinalConstraintViolations ev = expected.LastFinalViolations;
            FinalConstraintViolations av = actual.LastFinalViolations;
            AssertBitExactFinalViolations(in ev, in av, label);

            Step45DiagnosticsNative ed = expected.Step45Diagnostics;
            Step45DiagnosticsNative ad = actual.Step45Diagnostics;
            Assert.IsTrue(ed.EqualsExact(in ad), $"{label}: Step45Diagnostics mismatch.");

            Assert.IsTrue(math.all(math.asuint(expected.LastEvaluatedTieFrame.Position) == math.asuint(actual.LastEvaluatedTieFrame.Position)), $"{label}: LastEvaluatedTieFrame.Position");
            Assert.IsTrue(math.all(math.asuint(expected.LastEvaluatedTieFrame.Rotation.value) == math.asuint(actual.LastEvaluatedTieFrame.Rotation.value)), $"{label}: LastEvaluatedTieFrame.Rotation");
            Assert.AreEqual(
                BitConverter.DoubleToInt64Bits(expected.TotalSimulatedTime),
                BitConverter.DoubleToInt64Bits(actual.TotalSimulatedTime),
                $"{label}: TotalSimulatedTime");
        }
    }
}
