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
using Unity.Jobs;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// Issue #92 Phase 1: Step 4.5 共存保証ループ診断カウンタの等価性・挙動不変性・A1〜A4 内訳計測テスト。
    /// すべて完全合成フィクスチャのみで決定論的に実行され、時間に基づく合否判定は含まない。
    /// </summary>
    public sealed class Step45DiagnosticsTests
    {
        private const float FrameDt = 1.0f / 60.0f;
        private const int SubstepsPerFrame = 16;

        [Test]
        public void Step45Diagnostics_ManagedAndBurstJob_MatchExactlyAndPreserveZeroBehaviorChange()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile profile = HairProfile.Default;
            profile.RodCount = 6;
            profile.SegmentsPerRod = 16;
            profile.LengthMeters = 0.38f;
            profile.Wetness = 0.40f;

            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config);
            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);

            using var burstOff = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var burstOn = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            using var managedOn = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.Managed);
            using var scheduledOn = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);

            burstOff.EnableStep45Diagnostics = false;
            burstOn.EnableStep45Diagnostics = true;
            managedOn.EnableStep45Diagnostics = true;
            scheduledOn.EnableStep45Diagnostics = true;

            const int frameCount = 20;
            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;

            float3 sphereCenterStart = initialTie.Position + new float3(-0.08f, -0.18f, -0.10f);
            float3 sphereCenterEnd = initialTie.Position + new float3(0.08f, -0.14f, -0.06f);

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
                    PrevCenter = math.lerp(sphereCenterStart, sphereCenterEnd, uPrev),
                    CurrCenter = math.lerp(sphereCenterStart, sphereCenterEnd, uCurr),
                    Radius = 0.032f,
                    Friction = 0.25f,
                    Active = true
                });

                burstOff.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                burstOn.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                managedOn.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);

                PonytailSubstepBurstJob job = scheduledOn.CreateSubstepBurstJob(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, stage2);
                JobHandle handle = job.Schedule();
                handle.Complete();

                prevPose = currPose;
                prevTie = currTie;
            }

            // 1. 診断 ON/OFF で全状態・最終違反が 0-ULP ビット完全一致（挙動変更ゼロ）
            AssertBitExactState(burstOff.State, burstOn.State, "BurstOff_vs_BurstOn");
            AssertBitExactViolations(burstOff.LastFinalViolations, burstOn.LastFinalViolations, "BurstOff_vs_BurstOn");

            // 2. 診断 OFF 時は全カウンタが 0
            Step45DiagnosticsNative zeroDiag = default;
            Assert.IsTrue(burstOff.Step45Diagnostics.EqualsExact(in zeroDiag), "Diagnostics must remain zero when disabled.");

            // 3. Managed / BurstJob.Run / BurstJob.Schedule().Complete() で全カウンタが完全一致
            Step45DiagnosticsNative dBurst = burstOn.Step45Diagnostics;
            Step45DiagnosticsNative dManaged = managedOn.Step45Diagnostics;
            Step45DiagnosticsNative dScheduled = scheduledOn.State.Step45DiagnosticsBuffer[0];

            Assert.IsTrue(
                dBurst.EqualsExact(in dManaged),
                $"BurstJob.Run diagnostics diverged from Managed.\nBurst={FormatCompact(in dBurst)}\nManaged={FormatCompact(in dManaged)}");
            Assert.IsTrue(
                dBurst.EqualsExact(in dScheduled),
                $"BurstJob.Run diagnostics diverged from BurstJob.Schedule.\nRun={FormatCompact(in dBurst)}\nScheduled={FormatCompact(in dScheduled)}");

            // 4. 構造不変条件
            AssertStructuralInvariants(in dBurst, frameCount * SubstepsPerFrame, frameCount, "EquivalenceFixture");
            Assert.Greater(dBurst.BodySdfProjectCalls, 0, "Fixture should exercise BodySdf projection.");
            Assert.Greater(dBurst.DynamicSphereProjectCalls, 0, "Fixture should exercise DynamicSphere projection.");

            // 5. ResetStep45Diagnostics で全フィールドがゼロクリアされること
            burstOn.ResetStep45Diagnostics();
            Assert.IsTrue(burstOn.Step45Diagnostics.EqualsExact(in zeroDiag), "ResetStep45Diagnostics must zero all counters.");
        }

        [Test]
        public void Step45Diagnostics_MeasureA1ToA4Scenarios_PrintsDeterministicBreakdown()
        {
            ScenarioReport a1 = MeasureScenario("A1_16x20_NoSdf_RepON", rodCount: 16, segsPerRod: 20, wetness: 0.00f, useBodySdf: false, enableRepulsion: true, warmupFrames: 20, measureFrames: 60);
            ScenarioReport a2 = MeasureScenario("A2_16x20_NoSdf_RepOFF", rodCount: 16, segsPerRod: 20, wetness: 0.00f, useBodySdf: false, enableRepulsion: false, warmupFrames: 20, measureFrames: 60);
            ScenarioReport a3 = MeasureScenario("A3_16x20_Hs2SdfMid_RepON", rodCount: 16, segsPerRod: 20, wetness: 0.40f, useBodySdf: true, enableRepulsion: true, warmupFrames: 20, measureFrames: 60);
            ScenarioReport a4 = MeasureScenario("A4_24x24_Hs2SdfMid_RepON", rodCount: 24, segsPerRod: 24, wetness: 0.40f, useBodySdf: true, enableRepulsion: true, warmupFrames: 15, measureFrames: 30);

            StringBuilder sb = new StringBuilder(4096);
            sb.AppendLine("=== Issue #92 Phase 1: Step 4.5 Diagnostics Breakdown (A1-A4) ===");
            sb.AppendLine("NOTE: Counter values are deterministic and authoritative. Timings are [laptop reference only].");
            AppendScenarioReport(sb, in a1);
            AppendScenarioReport(sb, in a2);
            AppendScenarioReport(sb, in a3);
            AppendScenarioReport(sb, in a4);
            TestContext.Out.WriteLine(sb.ToString());

            // 決定論的アサーションのみ（時間アサーションは行わない）
            Assert.AreEqual(0, a1.Totals.BodySdfProjectCalls);
            Assert.AreEqual(0, a2.Totals.BodySdfProjectCalls);
            Assert.AreEqual(0, a2.Totals.RepulsionProjectCalls);
            Assert.AreEqual(0, a2.Totals.CheckEarlyOutHasExcessiveOverlapCalls);
        }

        private struct ScenarioReport
        {
            public string Name;
            public int WarmupFrames;
            public int MeasureFrames;
            public int EndOverlapPairs;
            public int EndOverlapNodes;
            public double MedianMsPerFrameRef;
            public Step45DiagnosticsNative Totals;
            public Step45DiagnosticsNative MaxPerFrame;
        }

        private static ScenarioReport MeasureScenario(
            string name,
            int rodCount,
            int segsPerRod,
            float wetness,
            bool useBodySdf,
            bool enableRepulsion,
            int warmupFrames,
            int measureFrames)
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
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Persistent, SolverExecutionMode.BurstJob);
            solver.EnableStep45Diagnostics = true;

            float dt = config.FixedSubstepDt;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;
            int totalFrames = warmupFrames + measureFrames;
            double[] frameTimesMs = new double[measureFrames];
            Step45DiagnosticsNative maxPerFrame = default;
            Step45DiagnosticsNative prevDiag = default;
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

                if (f == warmupFrames + 1)
                {
                    solver.ResetStep45Diagnostics();
                    prevDiag = default;
                }

                sw.Restart();
                solver.StepSubsteps(SubstepsPerFrame, dt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);
                sw.Stop();

                if (f > warmupFrames)
                {
                    int idx = f - warmupFrames - 1;
                    frameTimesMs[idx] = sw.Elapsed.TotalMilliseconds;
                    Step45DiagnosticsNative currDiag = solver.Step45Diagnostics;
                    Step45DiagnosticsNative frameDelta = Step45DiagnosticsNative.Subtract(in currDiag, in prevDiag);
                    prevDiag = currDiag;
                    AccumulateMax(ref maxPerFrame, in frameDelta);
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"{name}: non-finite state detected.");
            Step45DiagnosticsNative totals = solver.Step45Diagnostics;
            AssertStructuralInvariants(in totals, measureFrames * SubstepsPerFrame, measureFrames, name);

            Array.Sort(frameTimesMs);
            double medianMs = (measureFrames % 2 == 1)
                ? frameTimesMs[measureFrames / 2]
                : 0.5 * (frameTimesMs[measureFrames / 2 - 1] + frameTimesMs[measureFrames / 2]);

            ComputeOverlapSnapshot(solver.State, out int overlapPairs, out int overlapNodes);

            return new ScenarioReport
            {
                Name = name,
                WarmupFrames = warmupFrames,
                MeasureFrames = measureFrames,
                EndOverlapPairs = overlapPairs,
                EndOverlapNodes = overlapNodes,
                MedianMsPerFrameRef = medianMs,
                Totals = totals,
                MaxPerFrame = maxPerFrame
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

        private static void AccumulateMax(ref Step45DiagnosticsNative max, in Step45DiagnosticsNative d)
        {
            max.TotalSubsteps = math.max(max.TotalSubsteps, d.TotalSubsteps);

            max.InitialCleanSubsteps = math.max(max.InitialCleanSubsteps, d.InitialCleanSubsteps);
            max.InitialLengthViolations = math.max(max.InitialLengthViolations, d.InitialLengthViolations);
            max.InitialBodySdfViolations = math.max(max.InitialBodySdfViolations, d.InitialBodySdfViolations);
            max.InitialDynamicSphereViolations = math.max(max.InitialDynamicSphereViolations, d.InitialDynamicSphereViolations);
            max.InitialRepulsionViolations = math.max(max.InitialRepulsionViolations, d.InitialRepulsionViolations);
            max.InitialLengthOnlySubsteps = math.max(max.InitialLengthOnlySubsteps, d.InitialLengthOnlySubsteps);
            max.InitialRepulsionOnlySubsteps = math.max(max.InitialRepulsionOnlySubsteps, d.InitialRepulsionOnlySubsteps);
            max.InitialBodySdfOnlySubsteps = math.max(max.InitialBodySdfOnlySubsteps, d.InitialBodySdfOnlySubsteps);
            max.InitialMultiViolationSubsteps = math.max(max.InitialMultiViolationSubsteps, d.InitialMultiViolationSubsteps);

            max.MainLoopPassesTotal = math.max(max.MainLoopPassesTotal, d.MainLoopPassesTotal);
            max.MainLoopPassHist0 = math.max(max.MainLoopPassHist0, d.MainLoopPassHist0);
            max.MainLoopPassHist1 = math.max(max.MainLoopPassHist1, d.MainLoopPassHist1);
            max.MainLoopPassHist2 = math.max(max.MainLoopPassHist2, d.MainLoopPassHist2);
            max.MainLoopPassHist3 = math.max(max.MainLoopPassHist3, d.MainLoopPassHist3);
            max.MainLoopPassHist4 = math.max(max.MainLoopPassHist4, d.MainLoopPassHist4);
            max.GuardLoopPassesTotal = math.max(max.GuardLoopPassesTotal, d.GuardLoopPassesTotal);
            max.GuardLoopSubstepsEntered = math.max(max.GuardLoopSubstepsEntered, d.GuardLoopSubstepsEntered);

            max.ExitInitialClean = math.max(max.ExitInitialClean, d.ExitInitialClean);
            max.ExitConvergedMain = math.max(max.ExitConvergedMain, d.ExitConvergedMain);
            max.ExitStalledNoMovement = math.max(max.ExitStalledNoMovement, d.ExitStalledNoMovement);
            max.ExitConvergedGuard = math.max(max.ExitConvergedGuard, d.ExitConvergedGuard);
            max.ExitGuardNoMovement = math.max(max.ExitGuardNoMovement, d.ExitGuardNoMovement);
            max.ExitExhaustedUnresolved = math.max(max.ExitExhaustedUnresolved, d.ExitExhaustedUnresolved);

            max.CheckEarlyOutCalls = math.max(max.CheckEarlyOutCalls, d.CheckEarlyOutCalls);
            max.CheckEarlyOutHasExcessiveOverlapCalls = math.max(max.CheckEarlyOutHasExcessiveOverlapCalls, d.CheckEarlyOutHasExcessiveOverlapCalls);
            max.MeasureFullCalls = math.max(max.MeasureFullCalls, d.MeasureFullCalls);
            max.StrictPolishRodCalls = math.max(max.StrictPolishRodCalls, d.StrictPolishRodCalls);
            max.StrictPolishMovedCalls = math.max(max.StrictPolishMovedCalls, d.StrictPolishMovedCalls);
            max.RepulsionProjectCalls = math.max(max.RepulsionProjectCalls, d.RepulsionProjectCalls);
            max.RepulsionTriggeredByAnyMovedOnlyCalls = math.max(max.RepulsionTriggeredByAnyMovedOnlyCalls, d.RepulsionTriggeredByAnyMovedOnlyCalls);
            max.RepulsionMovedCalls = math.max(max.RepulsionMovedCalls, d.RepulsionMovedCalls);
            max.RepulsionMovedOnlyRootAdjacentCalls = math.max(max.RepulsionMovedOnlyRootAdjacentCalls, d.RepulsionMovedOnlyRootAdjacentCalls);
            max.RepulsionMovedZeroDeltaCalls = math.max(max.RepulsionMovedZeroDeltaCalls, d.RepulsionMovedZeroDeltaCalls);
            max.DynamicSphereProjectCalls = math.max(max.DynamicSphereProjectCalls, d.DynamicSphereProjectCalls);
            max.DynamicSphereTriggeredByAnyMovedOnlyCalls = math.max(max.DynamicSphereTriggeredByAnyMovedOnlyCalls, d.DynamicSphereTriggeredByAnyMovedOnlyCalls);
            max.DynamicSphereActuallyMovedCalls = math.max(max.DynamicSphereActuallyMovedCalls, d.DynamicSphereActuallyMovedCalls);
            max.DynamicSphereZeroMoveForcedAnyMovedCalls = math.max(max.DynamicSphereZeroMoveForcedAnyMovedCalls, d.DynamicSphereZeroMoveForcedAnyMovedCalls);
            max.BodySdfProjectCalls = math.max(max.BodySdfProjectCalls, d.BodySdfProjectCalls);
            max.BodySdfTriggeredByAnyMovedOnlyCalls = math.max(max.BodySdfTriggeredByAnyMovedOnlyCalls, d.BodySdfTriggeredByAnyMovedOnlyCalls);
            max.BodySdfActuallyMovedCalls = math.max(max.BodySdfActuallyMovedCalls, d.BodySdfActuallyMovedCalls);
            max.BodySdfZeroMoveForcedAnyMovedCalls = math.max(max.BodySdfZeroMoveForcedAnyMovedCalls, d.BodySdfZeroMoveForcedAnyMovedCalls);
            max.BodySdfGuardZeroMoveForcedPostMovedCalls = math.max(max.BodySdfGuardZeroMoveForcedPostMovedCalls, d.BodySdfGuardZeroMoveForcedPostMovedCalls);
        }

        private static void AppendScenarioReport(StringBuilder sb, in ScenarioReport r)
        {
            double invFrames = 1.0 / r.MeasureFrames;
            double invSub = 100.0 / r.Totals.TotalSubsteps;
            Step45DiagnosticsNative t = r.Totals;
            Step45DiagnosticsNative m = r.MaxPerFrame;

            sb.AppendLine();
            sb.AppendLine($"[{r.Name}] warmup={r.WarmupFrames}f measure={r.MeasureFrames}f totalSubsteps={t.TotalSubsteps} endOverlapPairs={r.EndOverlapPairs} endOverlapNodes={r.EndOverlapNodes} medianMsRef={r.MedianMsPerFrameRef:F3}ms/f [laptop reference only]");
            sb.AppendLine($"  Initial (% of substeps): Clean={t.InitialCleanSubsteps} ({t.InitialCleanSubsteps * invSub:F1}%) Len={t.InitialLengthViolations} ({t.InitialLengthViolations * invSub:F1}%) Rep={t.InitialRepulsionViolations} ({t.InitialRepulsionViolations * invSub:F1}%) Sdf={t.InitialBodySdfViolations} ({t.InitialBodySdfViolations * invSub:F1}%) Dyn={t.InitialDynamicSphereViolations} ({t.InitialDynamicSphereViolations * invSub:F1}%)");
            sb.AppendLine($"  InitialOnly: LenOnly={t.InitialLengthOnlySubsteps} ({t.InitialLengthOnlySubsteps * invSub:F1}%) RepOnly={t.InitialRepulsionOnlySubsteps} ({t.InitialRepulsionOnlySubsteps * invSub:F1}%) SdfOnly={t.InitialBodySdfOnlySubsteps} ({t.InitialBodySdfOnlySubsteps * invSub:F1}%) Multi={t.InitialMultiViolationSubsteps} ({t.InitialMultiViolationSubsteps * invSub:F1}%)");
            sb.AppendLine($"  MainPasses: total={t.MainLoopPassesTotal} mean/f={t.MainLoopPassesTotal * invFrames:F2} max/f={m.MainLoopPassesTotal} mean/sub={t.MainLoopPassesTotal / (double)t.TotalSubsteps:F3} Hist=[0:{t.MainLoopPassHist0} ({t.MainLoopPassHist0 * invSub:F1}%), 1:{t.MainLoopPassHist1} ({t.MainLoopPassHist1 * invSub:F1}%), 2:{t.MainLoopPassHist2} ({t.MainLoopPassHist2 * invSub:F1}%), 3:{t.MainLoopPassHist3} ({t.MainLoopPassHist3 * invSub:F1}%), 4:{t.MainLoopPassHist4} ({t.MainLoopPassHist4 * invSub:F1}%)]");
            sb.AppendLine($"  GuardPasses: total={t.GuardLoopPassesTotal} mean/f={t.GuardLoopPassesTotal * invFrames:F2} max/f={m.GuardLoopPassesTotal} substepsEntered={t.GuardLoopSubstepsEntered} ({t.GuardLoopSubstepsEntered * invSub:F1}%)");
            sb.AppendLine($"  Exits: Clean={t.ExitInitialClean} ({t.ExitInitialClean * invSub:F1}%) MainConv={t.ExitConvergedMain} ({t.ExitConvergedMain * invSub:F1}%) Stalled={t.ExitStalledNoMovement} ({t.ExitStalledNoMovement * invSub:F1}%) GuardConv={t.ExitConvergedGuard} ({t.ExitConvergedGuard * invSub:F1}%) GuardNoMove={t.ExitGuardNoMovement} ({t.ExitGuardNoMovement * invSub:F1}%) Exhausted={t.ExitExhaustedUnresolved} ({t.ExitExhaustedUnresolved * invSub:F1}%)");
            sb.AppendLine($"  Calls (mean/f | max/f | total):");
            sb.AppendLine($"    CheckEarlyOut={t.CheckEarlyOutCalls * invFrames:F2} | {m.CheckEarlyOutCalls} | {t.CheckEarlyOutCalls}");
            sb.AppendLine($"    CheckEarlyOutOverlap={t.CheckEarlyOutHasExcessiveOverlapCalls * invFrames:F2} | {m.CheckEarlyOutHasExcessiveOverlapCalls} | {t.CheckEarlyOutHasExcessiveOverlapCalls}");
            sb.AppendLine($"    MeasureFull={t.MeasureFullCalls * invFrames:F2} | {m.MeasureFullCalls} | {t.MeasureFullCalls}");
            sb.AppendLine($"    StrictPolishRod={t.StrictPolishRodCalls * invFrames:F2} | {m.StrictPolishRodCalls} | {t.StrictPolishRodCalls} (Moved={t.StrictPolishMovedCalls * invFrames:F2} | {m.StrictPolishMovedCalls} | {t.StrictPolishMovedCalls})");
            sb.AppendLine($"    RepulsionProject={t.RepulsionProjectCalls * invFrames:F2} | {m.RepulsionProjectCalls} | {t.RepulsionProjectCalls} (ByAnyMovedOnly={t.RepulsionTriggeredByAnyMovedOnlyCalls * invFrames:F2} | {m.RepulsionTriggeredByAnyMovedOnlyCalls} | {t.RepulsionTriggeredByAnyMovedOnlyCalls})");
            sb.AppendLine($"    RepulsionMoved={t.RepulsionMovedCalls * invFrames:F2} | {m.RepulsionMovedCalls} | {t.RepulsionMovedCalls} (OnlyLt2={t.RepulsionMovedOnlyRootAdjacentCalls * invFrames:F2} | {m.RepulsionMovedOnlyRootAdjacentCalls} | {t.RepulsionMovedOnlyRootAdjacentCalls}, ZeroDelta={t.RepulsionMovedZeroDeltaCalls * invFrames:F2} | {m.RepulsionMovedZeroDeltaCalls} | {t.RepulsionMovedZeroDeltaCalls})");
            sb.AppendLine($"    DynamicSphereProject={t.DynamicSphereProjectCalls * invFrames:F2} | {m.DynamicSphereProjectCalls} | {t.DynamicSphereProjectCalls} (ByAnyMovedOnly={t.DynamicSphereTriggeredByAnyMovedOnlyCalls}, ActuallyMoved={t.DynamicSphereActuallyMovedCalls}, ZeroMoveForcedAnyMoved={t.DynamicSphereZeroMoveForcedAnyMovedCalls})");
            sb.AppendLine($"    BodySdfProject={t.BodySdfProjectCalls * invFrames:F2} | {m.BodySdfProjectCalls} | {t.BodySdfProjectCalls} (ByAnyMovedOnly={t.BodySdfTriggeredByAnyMovedOnlyCalls * invFrames:F2} | {m.BodySdfTriggeredByAnyMovedOnlyCalls} | {t.BodySdfTriggeredByAnyMovedOnlyCalls})");
            sb.AppendLine($"    BodySdfMoved={t.BodySdfActuallyMovedCalls * invFrames:F2} | {m.BodySdfActuallyMovedCalls} | {t.BodySdfActuallyMovedCalls} (ZeroMoveForcedAnyMoved={t.BodySdfZeroMoveForcedAnyMovedCalls * invFrames:F2} | {m.BodySdfZeroMoveForcedAnyMovedCalls} | {t.BodySdfZeroMoveForcedAnyMovedCalls}, GuardZeroMoveForcedPostMoved={t.BodySdfGuardZeroMoveForcedPostMovedCalls * invFrames:F2} | {m.BodySdfGuardZeroMoveForcedPostMovedCalls} | {t.BodySdfGuardZeroMoveForcedPostMovedCalls})");
        }

        private static void AssertStructuralInvariants(in Step45DiagnosticsNative d, int expectedSubsteps, int expectedFrames, string label)
        {
            Assert.AreEqual(expectedSubsteps, d.TotalSubsteps, $"{label}: TotalSubsteps mismatch.");

            int histSum = d.MainLoopPassHist0 + d.MainLoopPassHist1 + d.MainLoopPassHist2 + d.MainLoopPassHist3 + d.MainLoopPassHist4;
            Assert.AreEqual(d.TotalSubsteps, histSum, $"{label}: MainLoopPassHist sum mismatch.");

            int weightedHist = d.MainLoopPassHist1 + 2 * d.MainLoopPassHist2 + 3 * d.MainLoopPassHist3 + 4 * d.MainLoopPassHist4;
            Assert.AreEqual(d.MainLoopPassesTotal, weightedHist, $"{label}: Weighted histogram must match MainLoopPassesTotal.");

            int exitSum = d.ExitInitialClean + d.ExitConvergedMain + d.ExitStalledNoMovement +
                          d.ExitConvergedGuard + d.ExitGuardNoMovement + d.ExitExhaustedUnresolved;
            Assert.AreEqual(d.TotalSubsteps, exitSum, $"{label}: Exit reason sum mismatch.");
            Assert.AreEqual(d.InitialCleanSubsteps, d.ExitInitialClean, $"{label}: ExitInitialClean must equal InitialCleanSubsteps.");
            Assert.AreEqual(expectedFrames, d.MeasureFullCalls, $"{label}: MeasureFullCalls must equal frame count.");
        }

        private static void AssertBitExactState(PonytailState expected, PonytailState actual, string label)
        {
            Assert.AreEqual(expected.TotalNodeCount, actual.TotalNodeCount, label);
            Assert.AreEqual(expected.TotalSegmentCount, actual.TotalSegmentCount, label);

            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.IsTrue(math.all(math.asuint(expected.Positions[i]) == math.asuint(actual.Positions[i])), $"{label}: Positions[{i}] bit mismatch.");
                Assert.IsTrue(math.all(math.asuint(expected.Velocities[i]) == math.asuint(actual.Velocities[i])), $"{label}: Velocities[{i}] bit mismatch.");
                Assert.IsTrue(math.all(math.asuint(expected.PrevPositions[i]) == math.asuint(actual.PrevPositions[i])), $"{label}: PrevPositions[{i}] bit mismatch.");
            }

            for (int j = 0; j < expected.TotalSegmentCount; j++)
            {
                Assert.IsTrue(math.all(math.asuint(expected.Orientations[j].value) == math.asuint(actual.Orientations[j].value)), $"{label}: Orientations[{j}] bit mismatch.");
                Assert.IsTrue(math.all(math.asuint(expected.AngularVelocities[j]) == math.asuint(actual.AngularVelocities[j])), $"{label}: AngularVelocities[{j}] bit mismatch.");
            }
        }

        private static void AssertBitExactViolations(in FinalConstraintViolations e, in FinalConstraintViolations a, string label)
        {
            Assert.AreEqual(math.asuint(e.MaxRodTotalLengthRelError), math.asuint(a.MaxRodTotalLengthRelError), $"{label}: MaxRodTotalLengthRelError");
            Assert.AreEqual(math.asuint(e.MaxSegmentLengthRelError), math.asuint(a.MaxSegmentLengthRelError), $"{label}: MaxSegmentLengthRelError");
            Assert.AreEqual(math.asuint(e.MaxBodySdfNodePenetration), math.asuint(a.MaxBodySdfNodePenetration), $"{label}: MaxBodySdfNodePenetration");
            Assert.AreEqual(math.asuint(e.MaxBodySdfMidpointPenetration), math.asuint(a.MaxBodySdfMidpointPenetration), $"{label}: MaxBodySdfMidpointPenetration");
            Assert.AreEqual(math.asuint(e.MaxDynamicSpherePenetration), math.asuint(a.MaxDynamicSpherePenetration), $"{label}: MaxDynamicSpherePenetration");
            Assert.AreEqual(math.asuint(e.MaxRepulsionOverlapRatio), math.asuint(a.MaxRepulsionOverlapRatio), $"{label}: MaxRepulsionOverlapRatio");
            Assert.AreEqual(e.HasLengthViolation, a.HasLengthViolation, $"{label}: HasLengthViolation");
            Assert.AreEqual(e.HasBodySdfViolation, a.HasBodySdfViolation, $"{label}: HasBodySdfViolation");
            Assert.AreEqual(e.HasDynamicSphereViolation, a.HasDynamicSphereViolation, $"{label}: HasDynamicSphereViolation");
            Assert.AreEqual(e.HasRepulsionViolation, a.HasRepulsionViolation, $"{label}: HasRepulsionViolation");
        }

        private static string FormatCompact(in Step45DiagnosticsNative d)
        {
            return $"Sub={d.TotalSubsteps} Clean={d.InitialCleanSubsteps} MainPasses={d.MainLoopPassesTotal} GuardPasses={d.GuardLoopPassesTotal} " +
                   $"Exits=({d.ExitInitialClean},{d.ExitConvergedMain},{d.ExitStalledNoMovement},{d.ExitConvergedGuard},{d.ExitGuardNoMovement},{d.ExitExhaustedUnresolved}) " +
                   $"Calls=(EO:{d.CheckEarlyOutCalls},OV:{d.CheckEarlyOutHasExcessiveOverlapCalls},SP:{d.StrictPolishRodCalls}/{d.StrictPolishMovedCalls}," +
                   $"Rep:{d.RepulsionProjectCalls}/{d.RepulsionMovedCalls}/lt2:{d.RepulsionMovedOnlyRootAdjacentCalls}/z:{d.RepulsionMovedZeroDeltaCalls}," +
                   $"Dyn:{d.DynamicSphereProjectCalls}/{d.DynamicSphereActuallyMovedCalls}/zf:{d.DynamicSphereZeroMoveForcedAnyMovedCalls}," +
                   $"Sdf:{d.BodySdfProjectCalls}/{d.BodySdfActuallyMovedCalls}/zf:{d.BodySdfZeroMoveForcedAnyMovedCalls}/gzf:{d.BodySdfGuardZeroMoveForcedPostMovedCalls})";
        }
    }
}
