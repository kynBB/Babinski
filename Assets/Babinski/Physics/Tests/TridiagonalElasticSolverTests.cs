using System;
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
    /// バッチ B（1D 三重対角直接法 Thomas ソルバ: 軸伸縮・曲げねじれ＆根元固定端・高減衰比安定性）の
    /// フォーカス単体回帰テストスイート（完全合成フィクスチャのみ）。
    /// </summary>
    public sealed class TridiagonalElasticSolverTests
    {
        [Test]
        public void SolveAxialStretchTridiagonal_Converges20SegmentStretchedChainInSinglePassWithZeroGc()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f; // l = 0.02 m

            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            // 1. 直線＋20% 一様伸長した 20 節（4:1 質量テーパ）鎖を 1 パスで厳密自然長へ復元すること
            for (int i = 1; i < state.NodesPerRod; i++)
            {
                state.Positions[i] = tie.Position + new float3(0.0f, 0.0f, i * state.SegmentLength * 1.20f);
            }

            float errBefore = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters);
            Assert.Greater(errBefore, 0.19f);

            CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0);

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
            Assert.AreEqual(0.0f, math.distance(tie.Position, state.Positions[0]), 1e-7f, "Pinned root node must not move.");
            float errAfter = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters);
            Assert.Less(errAfter, 1.0e-4f, $"Single Thomas pass must eliminate 20% linear stretch (after={errAfter:P4}).");

            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                float segDist = math.distance(state.Positions[j], state.Positions[j + 1]);
                Assert.AreEqual(state.SegmentLength, segDist, 1.0e-5f, $"Segment {j} length mismatch after single Thomas pass.");
            }

            // 2. 湾曲かつ不均一伸長した鎖でも 1 パスで大幅に誤差が収束し、Zero-GC であること
            for (int i = 1; i < state.NodesPerRod; i++)
            {
                float angle = i * 0.04f;
                float stretch = (i % 2 == 0) ? 1.12f : 1.06f;
                state.Positions[i] = state.Positions[i - 1] +
                    new float3(0.0f, -math.sin(angle), math.cos(angle)) * (state.SegmentLength * stretch);
            }

            float curvedBefore = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters);
            Assert.Greater(curvedBefore, 0.08f);

            // ウォームアップ後に Zero-GC 計測
            CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0);
            float curvedAfter = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters);
            Assert.Less(curvedAfter, 5.0e-3f, $"Curved stretched chain should drop below 0.5% in 1 Thomas pass (after={curvedAfter:P4}).");

            long allocBefore = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 0; k < 16; k++)
            {
                CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0);
            }

            long allocAfter = GC.GetAllocatedBytesForCurrentThread();
            Assert.AreEqual(0L, allocAfter - allocBefore, "SolveAxialStretchTridiagonal hot path must allocate 0 managed bytes.");

            // 3. 両端固定（特異）区間を含んでも NaN を出さず固定節点を動かさないこと
            state.InvMasses[1] = 0.0f;
            float3 pinned1 = tie.Position + new float3(0.0f, 0.0f, state.SegmentLength * 1.5f);
            state.Positions[1] = pinned1;
            CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0);
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
            Assert.AreEqual(0.0f, math.distance(pinned1, state.Positions[1]), 1e-7f);
        }

        [Test]
        public void SolveBendTwistAndRootTridiagonal_Couples20SegmentsInSinglePassAndValidatesCompliances()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f;

            float dt = SolverConfig.Default.FixedSubstepDt;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);

            // 1. 20 節を滑らかに 30° 曲げた姿勢に対し、1 パスで全関節のダルブー曲げ誤差と根元姿勢誤差が減少し有限かつ単位クォータニオンを維持すること
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                state.ResetPose(tie);
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    quaternion qBent = quaternion.RotateX(math.radians(3.0f + j * 1.5f));
                    state.Orientations[j] = qBent;
                    state.PrevOrientations[j] = qBent;
                }

                float errSumBefore = ComputeTotalDarbouxErrorNorm(state, 0, tie.Rotation);
                Assert.Greater(errSumBefore, 0.20f);

                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    state,
                    0,
                    tie.Rotation,
                    tie.Rotation,
                    SolverConfig.Default.RootOrientationCompliance,
                    dampingBeta: 0.0f,
                    dt: dt);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    Assert.AreEqual(1.0f, math.length(state.Orientations[j].value), 1e-5f);
                }

                float errSumAfter = ComputeTotalDarbouxErrorNorm(state, 0, tie.Rotation);
                Assert.Less(errSumAfter, errSumBefore * 0.70f, $"Tridiagonal Bend-Twist+Root must substantially reduce total curvature error in 1 pass (before={errSumBefore:F4}, after={errSumAfter:F4}).");

                // 根元セグメント 0 が TieFrame (+Z) へ強く引き寄せられていること
                float rootAngleBefore = math.radians(3.0f);
                float rootErrAfter = math.length(CosseratMath.ComputeDarbouxError(tie.Rotation, state.Orientations[0], 0.0f, float3.zero));
                Assert.Less(rootErrAfter, rootAngleBefore * 0.5f, "Root segment orientation must clamp toward TieFrame.");
            }

            // 2. RootOrientationCompliance == +Infinity かつ Bend/Twist == +Infinity 時は全姿勢を無改変（自由ヒンジ維持）
            using (var freeState = new PonytailState(profile, Allocator.Temp))
            {
                freeState.ResetPose(tie);
                quaternion tilted = quaternion.RotateX(math.radians(25.0f));
                for (int j = 0; j < freeState.SegmentsPerRod; j++)
                {
                    freeState.Orientations[j] = tilted;
                    freeState.PrevOrientations[j] = tilted;
                    freeState.BendCompliances[j] = float.PositiveInfinity;
                    freeState.TwistCompliances[j] = float.PositiveInfinity;
                }

                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    freeState,
                    0,
                    tie.Rotation,
                    tie.Rotation,
                    float.PositiveInfinity,
                    dampingBeta: 0.045f,
                    dt: dt);

                Assert.Greater(math.abs(math.dot(freeState.Orientations[0].value, tilted.value)), 0.999999f, "+Infinity compliance must leave free hinge orientation untouched.");
            }

            // 3. NaN / -Infinity コンプライアンスの例外契約と、負の有限コンプライアンスの 0 安全クランプ
            using (var guardState = new PonytailState(profile, Allocator.Temp))
            {
                guardState.ResetPose(tie);
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.NaN, 0.045f, dt));
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.NegativeInfinity, 0.045f, dt));

                guardState.BendCompliances[0] = float.NaN;
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, 1e-5f, 0.045f, dt));

                guardState.ApplyProfileParameters(profile);
                guardState.TwistCompliances[0] = float.NegativeInfinity;
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, 1e-5f, 0.045f, dt));

                guardState.ApplyProfileParameters(profile);
                guardState.BendCompliances[0] = -1.0e-2f;
                guardState.Orientations[1] = quaternion.RotateX(math.radians(20.0f));
                guardState.PrevOrientations[1] = guardState.Orientations[1];
                float negBefore = math.length(CosseratMath.ComputeDarbouxError(guardState.Orientations[0], guardState.Orientations[1], guardState.SegmentLength, float3.zero));

                Assert.DoesNotThrow(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, -1.0e-2f, 0.045f, dt));
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(guardState));
                float negAfter = math.length(CosseratMath.ComputeDarbouxError(guardState.Orientations[0], guardState.Orientations[1], guardState.SegmentLength, float3.zero));
                Assert.Less(negAfter, negBefore, "Negative finite compliance must safely clamp to 0 and reduce curvature error.");
            }
        }

        [Test]
        public void SolveBendTwistAndRootTridiagonal_RemainsStableAndMonotonicallyDampsAtHighGamma()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            // 1. 高 gamma（beta = 0.10 s, dt = 1/1920 s => gamma = 192）の直接呼び出しで発散・符号反転せず有限かつ Zero-GC であること
            using (var highGammaState = new PonytailState(profile, Allocator.Temp))
            {
                highGammaState.ResetPose(tie);
                float dtFine = 1.0f / 1920.0f;
                for (int j = 0; j < highGammaState.SegmentsPerRod; j++)
                {
                    highGammaState.PrevOrientations[j] = quaternion.identity;
                    highGammaState.Orientations[j] = quaternion.RotateX(math.radians(2.0f + j * 1.2f));
                }

                // ウォームアップ 1 回後に Zero-GC 計測
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    highGammaState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.10f, dtFine);

                long allocBefore = GC.GetAllocatedBytesForCurrentThread();
                for (int k = 0; k < 8; k++)
                {
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                        highGammaState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.10f, dtFine);
                }

                long allocAfter = GC.GetAllocatedBytesForCurrentThread();
                Assert.AreEqual(0L, allocAfter - allocBefore, "SolveBendTwistAndRootTridiagonal hot path must allocate 0 managed bytes.");
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(highGammaState));
                for (int j = 0; j < highGammaState.SegmentsPerRod; j++)
                {
                    Assert.AreEqual(1.0f, math.length(highGammaState.Orientations[j].value), 1e-5f);
                }
            }

            // 2. 既定 ConstraintDampingBeta (0.045 s) は旧値 (0.004 s) より 30° 解放後の減衰時間を明確に短縮すること
            Assert.AreEqual(0.045f, SolverConfig.Default.ConstraintDampingBeta, 1e-6f);

            SolverConfig lowDampCfg = SolverConfig.Default;
            lowDampCfg.ConstraintDampingBeta = 0.004f;
            SolverConfig defaultDampCfg = SolverConfig.Default; // 0.045f

            float decayLow = Measure30DegReleaseDecaySeconds(profile, lowDampCfg, tie, stationary);
            float decayDefault = Measure30DegReleaseDecaySeconds(profile, defaultDampCfg, tie, stationary);

            Assert.IsTrue(math.isfinite(decayLow), "Low-damping decay time must be finite.");
            Assert.IsTrue(math.isfinite(decayDefault), "Default-damping decay time must be finite.");
            Assert.Less(
                decayDefault,
                decayLow - 0.5f,
                $"Default ConstraintDampingBeta=0.045s must damp 30-deg release significantly faster than 0.004s (default={decayDefault:F3}s vs low={decayLow:F3}s).");
        }

        private static float ComputeTotalDarbouxErrorNorm(PonytailState state, int rodIndex, quaternion tieRot)
        {
            float sum = math.length(CosseratMath.ComputeDarbouxError(tieRot, state.Orientations[state.GetSegmentIndex(rodIndex, 0)], 0.0f, float3.zero));
            for (int j = 0; j < state.SegmentsPerRod - 1; j++)
            {
                int segA = state.GetSegmentIndex(rodIndex, j);
                sum += math.length(CosseratMath.ComputeDarbouxError(
                    state.Orientations[segA],
                    state.Orientations[segA + 1],
                    state.SegmentLength,
                    state.RestDarboux[segA]));
            }

            return sum;
        }

        private static float Measure30DegReleaseDecaySeconds(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame tie,
            in TieFramePair stationary)
        {
            float dt = config.FixedSubstepDt;
            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int settleSteps = (int)math.round(1.5f / dt);
            solver.StepSubsteps(settleSteps, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            PhysicsKpiMeasurer.ApplyRigidLateralTiltAroundTie(solver.State, tie.Position, math.radians(30.0f));

            int measureSteps = (int)math.round(8.0f / dt);
            float[] tipX = new float[measureSteps];
            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

            for (int k = 0; k < measureSteps; k++)
            {
                solver.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                tipX[k] = solver.State.Positions[tipIdx].x - tie.Position.x;
            }

            return PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(tipX, dt, 0.10f, 0.0f);
        }
    }
}
