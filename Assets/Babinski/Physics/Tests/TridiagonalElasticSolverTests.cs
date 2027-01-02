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
    /// バッチ B（倍精度 1D 三重対角直接法: 軸伸縮 Thomas 法・完全 3x3 ブロック対称 SPD 曲げねじれ＆根元 Thomas 法・
    /// 高減衰比安定性・§4.2 KPI 周期／減衰／遅延／波速）のフォーカス単体回帰テストスイート（完全合成フィクスチャのみ）。
    /// </summary>
    public sealed class TridiagonalElasticSolverTests
    {
        [Test]
        public void SolveAxialStretchTridiagonal_Converges20SegmentChainHandlesHighMassRatioAndIsZeroGc()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f; // l = 0.02 m

            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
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

                // ウォームアップ後に Zero-GC 計測（計測区間内は Assert・文字列補間を一切呼ばない）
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

            // 4. §7 回帰: 大きな質量比（w0=0, w1=1e8, w2=1, u0·u1=1）の 2 セグメント根元固定鎖でも
            //    有効ピボット（denom = 1.0）を誤って特異棄却・float32 桁落ちさせず厳密に自然長へ収束させること
            HairProfile twoSegProfile = HairProfile.Default;
            twoSegProfile.RodCount = 1;
            twoSegProfile.SegmentsPerRod = 2;
            twoSegProfile.LengthMeters = 0.04f; // l = 0.02 m

            using (var ratioState = new PonytailState(twoSegProfile, Allocator.Temp))
            {
                ratioState.ResetPose(tie);
                ratioState.InvMasses[0] = 0.0f;
                ratioState.InvMasses[1] = 1.0e8f;
                ratioState.InvMasses[2] = 1.0f;
                ratioState.Positions[1] = tie.Position + new float3(0.0f, 0.0f, 0.024f); // +20%
                ratioState.Positions[2] = tie.Position + new float3(0.0f, 0.0f, 0.050f); // seg1 = 0.026 (+30%)

                CosseratRodConstraints.SolveAxialStretchTridiagonal(ratioState, 0);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(ratioState));
                Assert.AreEqual(0.02f, math.distance(ratioState.Positions[0], ratioState.Positions[1]), 1e-5f, "High mass-ratio seg0 must converge to exact length.");
                Assert.AreEqual(0.02f, math.distance(ratioState.Positions[1], ratioState.Positions[2]), 1e-5f, "High mass-ratio seg1 must not be dropped as singular.");
            }
        }

        [Test]
        public void SolveBendTwistAndRootTridiagonal_Couples3DBendTwistOutperformsGsAndValidatesContracts()
        {
            // 代表 1 本ロッド（総質量 0.090 / 16 kg）で実運転の物理スケールを検証する
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            float dt = SolverConfig.Default.FixedSubstepDt;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);

            // 1. 3D 曲げ＋ねじれ（X/Y 曲げ + Z ねじれ）を与えた 20 節鎖で、
            //    1 パスの完全 3x3 ブロック Thomas 法が単発 GS より大幅にダルブー誤差を低減すること
            using (var triState = new PonytailState(profile, Allocator.Temp))
            using (var gsState = new PonytailState(profile, Allocator.Temp))
            {
                triState.ResetPose(tie);
                gsState.ResetPose(tie);
                for (int j = 0; j < triState.SegmentsPerRod; j++)
                {
                    quaternion qBentTwisted = math.normalizesafe(math.mul(
                        quaternion.RotateX(math.radians(4.0f + j * 2.5f)),
                        math.mul(
                            quaternion.RotateY(math.radians(j * 1.2f)),
                            quaternion.RotateZ(math.radians(j * 3.0f)))));
                    triState.Orientations[j] = qBentTwisted;
                    triState.PrevOrientations[j] = qBentTwisted;
                    gsState.Orientations[j] = qBentTwisted;
                    gsState.PrevOrientations[j] = qBentTwisted;
                }

                float errBefore = ComputeTotalDarbouxErrorNorm(triState, 0, tie.Rotation);
                Assert.Greater(errBefore, 0.50f);

                // 高剛性極限（compliance = 1e-7 -> alphaTilde << w）で 1 パス線形化厳密解と単発 GS の差を直接比較
                for (int j = 0; j < triState.SegmentsPerRod - 1; j++)
                {
                    triState.BendCompliances[j] = 1.0e-7f;
                    triState.TwistCompliances[j] = 1.0e-7f;
                    gsState.BendCompliances[j] = 1.0e-7f;
                    gsState.TwistCompliances[j] = 1.0e-7f;
                }

                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    triState, 0, tie.Rotation, tie.Rotation, 1.0e-7f, dampingBeta: 0.0f, dt: dt);

                CosseratRodConstraints.ProjectRootOrientation(gsState, 0, tie.Rotation, tie.Rotation, 1.0e-7f, 0.0f, dt);
                CosseratRodConstraints.ProjectBendTwistRootToTip(gsState, 0, dt, 0.0f);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(triState));
                for (int j = 0; j < triState.SegmentsPerRod; j++)
                {
                    Assert.AreEqual(1.0f, math.length(triState.Orientations[j].value), 1e-5f);
                }

                float triErrAfter = ComputeTotalDarbouxErrorNorm(triState, 0, tie.Rotation);
                float gsErrAfter = ComputeTotalDarbouxErrorNorm(gsState, 0, tie.Rotation);
                // 小角線形化（1 Newton ステップ）でも非線形残差は初期誤差の 25% 未満へ縮小し、単発 GS の半分以下になる
                Assert.Less(
                    triErrAfter,
                    errBefore * 0.25f,
                    $"Single 3x3 Block Thomas pass must collapse stiff 3D bend-twist curvature error (before={errBefore:F4}, after={triErrAfter:F4}).");
                Assert.Less(
                    triErrAfter,
                    gsErrAfter * 0.5f,
                    $"Single 3x3 Block Thomas pass must substantially outperform single-pass GS (thomas={triErrAfter:F4} vs gs={gsErrAfter:F4}).");
            }

            // 2. RootOrientationCompliance == +Infinity かつ Bend/Twist == +Infinity 時は全セグメント 0..N-1 の姿勢を無改変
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
                    freeState, 0, tie.Rotation, tie.Rotation, float.PositiveInfinity, dampingBeta: 0.024f, dt: dt);

                for (int j = 0; j < freeState.SegmentsPerRod; j++)
                {
                    Assert.Greater(
                        math.abs(math.dot(freeState.Orientations[j].value, tilted.value)),
                        0.999999f,
                        $"+Infinity compliance must leave segment {j} orientation untouched.");
                }
            }

            // 3. NaN / -Infinity コンプライアンスの例外契約（dt <= 0 でも先行検証されること）
            using (var guardState = new PonytailState(profile, Allocator.Temp))
            using (var zeroRefState = new PonytailState(profile, Allocator.Temp))
            {
                guardState.ResetPose(tie);
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.NaN, 0.024f, 0.0f));
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.NegativeInfinity, 0.024f, dt));

                guardState.BendCompliances[0] = float.NaN;
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, 1e-5f, 0.024f, 0.0f));

                guardState.ApplyProfileParameters(profile);
                guardState.TwistCompliances[0] = float.NegativeInfinity;
                Assert.Throws<ArgumentException>(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, 1e-5f, 0.024f, dt));

                // 4a. 負の有限 rootCompliance 単独での 0 クランプ検証（Bend/Twist は無効化）
                //     (i) 無減衰（beta = 0）で 1 パス 90% 超収束（剛クランプ）すること
                //     (ii) 減衰あり（beta = 0.024）でも compliance = -1e-2f が compliance = 0.0f と厳密一致すること
                guardState.ApplyProfileParameters(profile);
                zeroRefState.ApplyProfileParameters(profile);
                for (int j = 0; j < guardState.SegmentsPerRod; j++)
                {
                    guardState.BendCompliances[j] = float.PositiveInfinity;
                    guardState.TwistCompliances[j] = float.PositiveInfinity;
                    zeroRefState.BendCompliances[j] = float.PositiveInfinity;
                    zeroRefState.TwistCompliances[j] = float.PositiveInfinity;
                }

                quaternion tilted20 = quaternion.RotateX(math.radians(20.0f));
                guardState.ResetPose(tie);
                guardState.Orientations[0] = tilted20;
                guardState.PrevOrientations[0] = tilted20;
                float rootBefore = math.length(CosseratMath.ComputeDarbouxError(tie.Rotation, guardState.Orientations[0], 0.0f, float3.zero));
                Assert.DoesNotThrow(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, -1.0e-2f, dampingBeta: 0.0f, dt: dt));
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(guardState));
                float rootAfter = math.length(CosseratMath.ComputeDarbouxError(tie.Rotation, guardState.Orientations[0], 0.0f, float3.zero));
                Assert.Less(rootAfter, rootBefore * 0.1f, "Negative finite rootCompliance must clamp to 0 and strongly clamp root segment at beta=0.");

                guardState.ResetPose(tie);
                zeroRefState.ResetPose(tie);
                guardState.Orientations[0] = tilted20;
                guardState.PrevOrientations[0] = tilted20;
                zeroRefState.Orientations[0] = tilted20;
                zeroRefState.PrevOrientations[0] = tilted20;
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, -1.0e-2f, dampingBeta: 0.024f, dt: dt);
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(zeroRefState, 0, tie.Rotation, tie.Rotation, 0.0f, dampingBeta: 0.024f, dt: dt);
                Assert.Greater(
                    math.abs(math.dot(guardState.Orientations[0].value, zeroRefState.Orientations[0].value)),
                    0.999999f,
                    "Negative finite rootCompliance with damping must match exact 0.0f compliance.");

                // 4b. 負の有限 BendCompliance 単独での 0 クランプ検証（Root は +Infinity で無効化）
                guardState.ApplyProfileParameters(profile);
                zeroRefState.ApplyProfileParameters(profile);
                guardState.ResetPose(tie);
                guardState.BendCompliances[0] = -1.0e-2f;
                guardState.Orientations[1] = tilted20;
                guardState.PrevOrientations[1] = tilted20;
                float bendBefore = math.length(CosseratMath.ComputeDarbouxError(guardState.Orientations[0], guardState.Orientations[1], guardState.SegmentLength, float3.zero));

                Assert.DoesNotThrow(() =>
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.PositiveInfinity, dampingBeta: 0.0f, dt: dt));
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(guardState));
                float bendAfter = math.length(CosseratMath.ComputeDarbouxError(guardState.Orientations[0], guardState.Orientations[1], guardState.SegmentLength, float3.zero));
                Assert.Less(bendAfter, bendBefore * 0.1f, "Negative finite BendCompliance must clamp to 0 independently of root constraint at beta=0.");

                guardState.ResetPose(tie);
                zeroRefState.ResetPose(tie);
                guardState.BendCompliances[0] = -1.0e-2f;
                zeroRefState.BendCompliances[0] = 0.0f;
                guardState.Orientations[1] = tilted20;
                guardState.PrevOrientations[1] = tilted20;
                zeroRefState.Orientations[1] = tilted20;
                zeroRefState.PrevOrientations[1] = tilted20;
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(guardState, 0, tie.Rotation, tie.Rotation, float.PositiveInfinity, dampingBeta: 0.024f, dt: dt);
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(zeroRefState, 0, tie.Rotation, tie.Rotation, float.PositiveInfinity, dampingBeta: 0.024f, dt: dt);
                Assert.Greater(
                    math.abs(math.dot(guardState.Orientations[0].value, zeroRefState.Orientations[0].value)),
                    0.999999f,
                    "Negative finite BendCompliance with damping must match exact 0.0f compliance on seg 0.");
                Assert.Greater(
                    math.abs(math.dot(guardState.Orientations[1].value, zeroRefState.Orientations[1].value)),
                    0.999999f,
                    "Negative finite BendCompliance with damping must match exact 0.0f compliance on seg 1.");
            }
        }

        [Test]
        public void SolveBendTwistAndRootTridiagonal_HighGammaMonotonicallyDampsAndDefaultProfileMeetsKpiWaveMetrics()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            // 1. 高 gamma（beta = 0.10 s, dt = 1/1920 s => gamma = 192）での単調減衰・全関節符号反転なし・Zero-GC 検証
            using (var highGammaState = new PonytailState(profile, Allocator.Temp))
            {
                highGammaState.ResetPose(tie);
                float dtFine = 1.0f / 1920.0f;
                for (int j = 0; j < highGammaState.SegmentsPerRod; j++)
                {
                    highGammaState.PrevOrientations[j] = quaternion.identity;
                    highGammaState.Orientations[j] = quaternion.RotateX(math.radians(2.0f + j * 1.2f));
                }

                float prevErr = ComputeTotalDarbouxErrorNorm(highGammaState, 0, tie.Rotation);
                float initialSignedRootX = CosseratMath.ComputeDarbouxError(tie.Rotation, highGammaState.Orientations[0], 0.0f, float3.zero).x;
                Assert.Greater(initialSignedRootX, 0.0f);

                // ウォームアップ 1 ステップ（JIT・初回初期化を計測外へ分離）
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    highGammaState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.10f, dtFine);
                float afterFirstErr = ComputeTotalDarbouxErrorNorm(highGammaState, 0, tie.Rotation);
                Assert.LessOrEqual(afterFirstErr, prevErr, "High-gamma step 1 must not amplify curvature error.");
                prevErr = afterFirstErr;

                // Zero-GC 計測区間内は Assert・補間文字列評価を一切行わず値型ローカル変数へ記録する
                bool amplified = false;
                float worstDeltaErr = 0.0f;
                int worstDeltaStep = -1;
                float minSignedCurvatureX = float.PositiveInfinity;
                int minSignedStep = -1;

                long allocBefore = GC.GetAllocatedBytesForCurrentThread();
                for (int k = 0; k < 8; k++)
                {
                    for (int j = 0; j < highGammaState.SegmentsPerRod; j++)
                    {
                        highGammaState.PrevOrientations[j] = highGammaState.Orientations[j];
                    }

                    highGammaState.ClearLagrangeMultipliers();
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                        highGammaState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.10f, dtFine);

                    float currErr = ComputeTotalDarbouxErrorNorm(highGammaState, 0, tie.Rotation);
                    float deltaErr = currErr - prevErr;
                    if (deltaErr > worstDeltaErr)
                    {
                        worstDeltaErr = deltaErr;
                        worstDeltaStep = k;
                    }

                    if (deltaErr > 1.0e-5f)
                    {
                        amplified = true;
                    }

                    // 根元および全関節 j=0..N-2 の曲げ X 成分の符号反転（オーバーシュート）有無を追跡
                    float rootX = CosseratMath.ComputeDarbouxError(tie.Rotation, highGammaState.Orientations[0], 0.0f, float3.zero).x;
                    if (rootX < minSignedCurvatureX)
                    {
                        minSignedCurvatureX = rootX;
                        minSignedStep = k;
                    }

                    for (int j = 0; j < highGammaState.SegmentsPerRod - 1; j++)
                    {
                        float jointX = CosseratMath.ComputeDarbouxError(
                            highGammaState.Orientations[j],
                            highGammaState.Orientations[j + 1],
                            highGammaState.SegmentLength,
                            highGammaState.RestDarboux[j]).x;
                        if (jointX < minSignedCurvatureX)
                        {
                            minSignedCurvatureX = jointX;
                            minSignedStep = k;
                        }
                    }

                    prevErr = currErr;
                }

                long allocAfter = GC.GetAllocatedBytesForCurrentThread();

                Assert.AreEqual(0L, allocAfter - allocBefore, "SolveBendTwistAndRootTridiagonal hot path must allocate 0 managed bytes.");
                Assert.IsFalse(amplified, $"High-gamma substep {worstDeltaStep} amplified curvature error by {worstDeltaErr:E3}.");
                Assert.GreaterOrEqual(minSignedCurvatureX, -1.0e-4f, $"High-gamma substep {minSignedStep} overshot/sign-flipped curvature X to {minSignedCurvatureX:F6}.");
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(highGammaState));
                for (int j = 0; j < highGammaState.SegmentsPerRod; j++)
                {
                    Assert.AreEqual(1.0f, math.length(highGammaState.Orientations[j].value), 1e-5f);
                }
            }

            // 2. 既定 ConstraintDampingBeta (0.024 s) の §4.2 KPI（固有周期・10% 減衰・伝播遅延・平均波速）と旧値比短縮を検証
            Assert.AreEqual(0.024f, SolverConfig.Default.ConstraintDampingBeta, 1e-6f);

            SolverConfig lowDampCfg = SolverConfig.Default;
            lowDampCfg.ConstraintDampingBeta = 0.004f;
            SolverConfig defaultDampCfg = SolverConfig.Default; // 0.024f

            float decayLow = Measure30DegReleaseDecaySeconds(profile, lowDampCfg, tie, stationary);
            PonytailKpiReport defaultKpi = PhysicsKpiMeasurer.MeasureStandardPonytailKpis(profile, defaultDampCfg);

            Assert.IsTrue(defaultKpi.IsAllFinite);
            Assert.IsTrue(math.isfinite(decayLow));
            Assert.IsTrue(math.isfinite(defaultKpi.NaturalPeriodSeconds));
            Assert.IsTrue(math.isfinite(defaultKpi.DecayTimeTo10PercentSeconds));
            Assert.IsTrue(math.isfinite(defaultKpi.OnsetPropagationDelaySeconds));

            Assert.That(defaultKpi.NaturalPeriodSeconds, Is.InRange(0.80f, 1.05f), $"T1 out of §4.2 range: {defaultKpi.NaturalPeriodSeconds:F4}s.");
            Assert.That(defaultKpi.DecayTimeTo10PercentSeconds, Is.InRange(2.0f, 3.5f), $"10% decay out of §4.2 range: {defaultKpi.DecayTimeTo10PercentSeconds:F4}s.");
            Assert.That(defaultKpi.OnsetPropagationDelaySeconds, Is.InRange(0.040f, 0.100f), $"Propagation delay out of §4.2 range: {defaultKpi.OnsetPropagationDelaySeconds * 1000f:F2}ms.");
            // 旧値 0.004 s（~6.0 s）から §4.2 上限 3.5 s 以下へ 1.0 s 超の明確な減衰短縮を検証
            Assert.Less(
                defaultKpi.DecayTimeTo10PercentSeconds,
                decayLow - 1.0f,
                $"Default ConstraintDampingBeta=0.024s must damp significantly faster than 0.004s (default={defaultKpi.DecayTimeTo10PercentSeconds:F3}s vs low={decayLow:F3}s).");

            // 3. キモグラフ波動伝播速度（> 1.0 m/s）を併せて検証
            float waveSpeed = MeasurePulseWaveSpeedMetersPerSec(profile, defaultDampCfg, tie, stationary);
            Assert.IsTrue(math.isfinite(waveSpeed));
            Assert.Greater(waveSpeed, 1.0f, $"Kymograph mean wave speed must exceed 1.0 m/s (got {waveSpeed:F3} m/s).");
        }

        [Test]
        public void SolveTridiagonal_FallsBackCleanlyOnMissingScratchAndHandlesExtremeScaleWithoutOverflow()
        {
            // PR #57 §7 回帰:
            // 1. スクラッチ配列の一部が未作成でも例外・無言スキップせず GS フォールバックで確実に制約解決すること
            // 2. float 逆質量和オーバーフロー（wA + wB == Inf）や極大距離（float lengthsq == Inf）でも退化誤認せず有限収束すること
            TieFrame tie = new TieFrame(float3.zero, quaternion.identity);
            HairProfile twoSegProfile = HairProfile.Default;
            twoSegProfile.RodCount = 1;
            twoSegProfile.SegmentsPerRod = 2;
            twoSegProfile.LengthMeters = 0.04f; // l = 0.02 m

            using (var state = new PonytailState(twoSegProfile, Allocator.Temp))
            {
                state.ResetPose(tie);
                state.Positions[1] = new float3(0.0f, 0.0f, 0.024f); // +20%
                state.Positions[2] = new float3(0.0f, 0.0f, 0.048f); // +20%
                float stretchErrBefore = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, twoSegProfile.LengthMeters);

                NativeArray<double> savedDiag = state.StretchScratchDiag;
                try
                {
                    state.StretchScratchDiag = default;
                    Assert.DoesNotThrow(() => CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0));
                }
                finally
                {
                    state.StretchScratchDiag = savedDiag;
                }

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                float stretchErrAfter = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, twoSegProfile.LengthMeters);
                Assert.Less(stretchErrAfter, stretchErrBefore * 0.5f, $"Missing StretchScratchDiag must fall back to GS and reduce stretch error (before={stretchErrBefore:P2}, after={stretchErrAfter:P2}).");

                // Bend-Twist スクラッチ欠落時も GS フォールバックで曲率誤差を低減すること
                state.ResetPose(tie);
                // HairProfile.Default 既定値では 1 サブステップ (dt=1/960) で本線 Block Thomas ですら 0.6820 となるため、
                // 高剛性コンプライアンスを設定して 1 パスでのフォールバック収束を検証する
                state.BendCompliances[0] = 1.0e-7f;
                state.TwistCompliances[0] = 1.0e-7f;
                quaternion tilted = quaternion.RotateX(math.radians(20.0f));
                state.Orientations[0] = tilted;
                state.PrevOrientations[0] = tilted;
                state.Orientations[1] = quaternion.RotateX(math.radians(40.0f));
                state.PrevOrientations[1] = state.Orientations[1];
                float bendErrBefore = ComputeTotalDarbouxErrorNorm(state, 0, tie.Rotation);

                NativeArray<double3x3> savedBendUpper = state.BendScratchUpper;
                try
                {
                    state.BendScratchUpper = default;
                    Assert.DoesNotThrow(() =>
                        CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                            state, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.0f, SolverConfig.Default.FixedSubstepDt));
                }
                finally
                {
                    state.BendScratchUpper = savedBendUpper;
                }

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                float bendErrAfter = ComputeTotalDarbouxErrorNorm(state, 0, tie.Rotation);
                Assert.Less(bendErrAfter, bendErrBefore * 0.6f, $"Missing BendScratchUpper must fall back to GS and reduce curvature error (before={bendErrBefore:F4}, after={bendErrAfter:F4}).");

                // float wA + wB が +Infinity になる極大逆質量（2e38 + 3e38 > float.MaxValue; 等質量 1 パス GS は解析値ちょうど 10% となるため毛先側を軽く設定）でも倍精度 GS フォールバックがスキップせず収束すること
                state.ResetPose(tie);
                state.InvMasses[0] = 0.0f;
                state.InvMasses[1] = 2.0e38f;
                state.InvMasses[2] = 3.0e38f;
                state.Positions[1] = new float3(0.0f, 0.0f, 0.024f);
                state.Positions[2] = new float3(0.0f, 0.0f, 0.048f);

                NativeArray<double> savedRhs = state.StretchScratchRhs;
                try
                {
                    state.StretchScratchRhs = default;
                    CosseratRodConstraints.SolveAxialStretchTridiagonal(state, 0);
                }
                finally
                {
                    state.StretchScratchRhs = savedRhs;
                }

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                float hugeMassErrAfter = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, twoSegProfile.LengthMeters);
                Assert.Less(hugeMassErrAfter, 0.10f, $"GS fallback must not skip correction when float wA+wB overflows (after={hugeMassErrAfter:P2}).");
            }

            // float lengthsq が +Infinity になる極大距離（1e20 m）でも退化誤認せず実方向 (+Z) を保持して収束すること
            HairProfile oneSegProfile = HairProfile.Default;
            oneSegProfile.RodCount = 1;
            oneSegProfile.SegmentsPerRod = 1;
            oneSegProfile.LengthMeters = 0.02f;

            using (var hugeDistState = new PonytailState(oneSegProfile, Allocator.Temp))
            {
                hugeDistState.ResetPose(tie);
                hugeDistState.InvMasses[0] = 0.0f;
                hugeDistState.InvMasses[1] = 1.0f;
                // Director3 を +X へ向けた状態で粒子 1 を +Z 方向 1e20 m へ配置（退化誤認すれば +X へ飛ばされる）
                hugeDistState.Orientations[0] = quaternion.RotateY(math.radians(90.0f));
                hugeDistState.Positions[1] = new float3(0.0f, 0.0f, 1.0e20f);

                CosseratRodConstraints.SolveAxialStretchTridiagonal(hugeDistState, 0);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(hugeDistState));
                Assert.AreEqual(0.0f, hugeDistState.Positions[1].x, 1e-3f, "Large separation overflowing float lengthsq must keep true +Z direction instead of falling back to +X director.");
                Assert.Less(math.abs(hugeDistState.Positions[1].z), 1.0e14f, $"Large separation along +Z must collapse instead of remaining at 1e20 (z={hugeDistState.Positions[1].z:E3}).");
            }
        }

        [Test]
        public void SolveTridiagonal_UsesDisjointPerRodScratchSlicesAndFallsBackConsistentlyOnShortScratch()
        {
            const int rodCount = 4;
            const int segsPerRod = 8;
            const float segLen = 0.02f;
            float dt = SolverConfig.Default.FixedSubstepDt;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);

            HairProfile multiProfile = HairProfile.Default;
            multiProfile.RodCount = rodCount;
            multiProfile.SegmentsPerRod = segsPerRod;
            multiProfile.LengthMeters = segsPerRod * segLen;

            HairProfile singleProfile = multiProfile;
            singleProfile.RodCount = 1;
            singleProfile.TotalMassKg = multiProfile.TotalMassKg / rodCount;

            using var multiState = new PonytailState(multiProfile, Allocator.Temp);
            using var singleState = new PonytailState(singleProfile, Allocator.Temp);

            // 1. 全 10 本のスクラッチバッファ長が TotalSegmentCount であること
            int expectedLen = multiState.TotalSegmentCount;
            Assert.AreEqual(rodCount * segsPerRod, expectedLen);
            Assert.AreEqual(expectedLen, multiState.StretchScratchDirs.Length);
            Assert.AreEqual(expectedLen, multiState.StretchScratchDiag.Length);
            Assert.AreEqual(expectedLen, multiState.StretchScratchUpper.Length);
            Assert.AreEqual(expectedLen, multiState.StretchScratchRhs.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchLower.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchDiag.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchUpper.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchRhs.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchRefRotations.Length);
            Assert.AreEqual(expectedLen, multiState.BendScratchDeltaThetas.Length);

            // 2. 各ロッドへ異なる初期伸長・3D 曲げねじれを設定し、ロッド別スライス非干渉と単一ロッド 0-ULP 一致を検証
            multiState.ResetPose(tie);
            for (int r = 0; r < rodCount; r++)
            {
                float stretchFactor = 1.08f + r * 0.04f;
                int baseNode = multiState.GetNodeIndex(r, 0);
                float3 rootPos = multiState.Positions[baseNode];
                for (int i = 1; i <= segsPerRod; i++)
                {
                    multiState.Positions[baseNode + i] = rootPos + new float3(r * 0.001f * i, 0.0f, i * segLen * stretchFactor);
                }

                for (int j = 0; j < segsPerRod; j++)
                {
                    int segIdx = multiState.GetSegmentIndex(r, j);
                    quaternion q = math.normalizesafe(math.mul(
                        quaternion.RotateX(math.radians(3.0f + r * 5.0f + j * 1.8f)),
                        math.mul(
                            quaternion.RotateY(math.radians(r * 2.0f + j * 0.7f)),
                            quaternion.RotateZ(math.radians(r * 3.0f + j * 2.1f)))));
                    multiState.Orientations[segIdx] = q;
                    multiState.PrevOrientations[segIdx] = q;
                }
            }

            // ロッド 0 実行後にそのスクラッチスライスを退避し、ロッド 1..3 実行後も 0-ULP 不変か確認する
            CosseratRodConstraints.SolveAxialStretchTridiagonal(multiState, 0);
            CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                multiState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.024f, dt);

            var rod0StretchDirs = new float3[segsPerRod];
            var rod0StretchDiag = new double[segsPerRod];
            var rod0StretchUpper = new double[segsPerRod];
            var rod0StretchRhs = new double[segsPerRod];
            var rod0BendLower = new double3x3[segsPerRod];
            var rod0BendDiag = new double3x3[segsPerRod];
            var rod0BendUpper = new double3x3[segsPerRod];
            var rod0BendRhs = new double3[segsPerRod];
            var rod0BendRef = new quaternion[segsPerRod];
            var rod0BendDelta = new float3[segsPerRod];

            for (int j = 0; j < segsPerRod; j++)
            {
                rod0StretchDirs[j] = multiState.StretchScratchDirs[j];
                rod0StretchDiag[j] = multiState.StretchScratchDiag[j];
                rod0StretchUpper[j] = multiState.StretchScratchUpper[j];
                rod0StretchRhs[j] = multiState.StretchScratchRhs[j];
                rod0BendLower[j] = multiState.BendScratchLower[j];
                rod0BendDiag[j] = multiState.BendScratchDiag[j];
                rod0BendUpper[j] = multiState.BendScratchUpper[j];
                rod0BendRhs[j] = multiState.BendScratchRhs[j];
                rod0BendRef[j] = multiState.BendScratchRefRotations[j];
                rod0BendDelta[j] = multiState.BendScratchDeltaThetas[j];
            }

            for (int r = 1; r < rodCount; r++)
            {
                CosseratRodConstraints.SolveAxialStretchTridiagonal(multiState, r);
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    multiState, r, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.024f, dt);
            }

            for (int j = 0; j < segsPerRod; j++)
            {
                Assert.IsTrue(math.all(math.asuint(rod0StretchDirs[j]) == math.asuint(multiState.StretchScratchDirs[j])));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0StretchDiag[j]), BitConverter.DoubleToInt64Bits(multiState.StretchScratchDiag[j]));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0StretchUpper[j]), BitConverter.DoubleToInt64Bits(multiState.StretchScratchUpper[j]));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0StretchRhs[j]), BitConverter.DoubleToInt64Bits(multiState.StretchScratchRhs[j]));
                Assert.IsTrue(math.all(math.asuint(rod0BendDelta[j]) == math.asuint(multiState.BendScratchDeltaThetas[j])));
                Assert.IsTrue(math.all(math.asuint(rod0BendRef[j].value) == math.asuint(multiState.BendScratchRefRotations[j].value)));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendRhs[j].x), BitConverter.DoubleToInt64Bits(multiState.BendScratchRhs[j].x));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendRhs[j].y), BitConverter.DoubleToInt64Bits(multiState.BendScratchRhs[j].y));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendRhs[j].z), BitConverter.DoubleToInt64Bits(multiState.BendScratchRhs[j].z));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendLower[j].c0.x), BitConverter.DoubleToInt64Bits(multiState.BendScratchLower[j].c0.x));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendDiag[j].c0.x), BitConverter.DoubleToInt64Bits(multiState.BendScratchDiag[j].c0.x));
                Assert.AreEqual(BitConverter.DoubleToInt64Bits(rod0BendUpper[j].c0.x), BitConverter.DoubleToInt64Bits(multiState.BendScratchUpper[j].c0.x));
            }

            // 独立単一ロッド版（長さ SegmentsPerRod）との 0-ULP ビット一致を検証
            for (int r = 0; r < rodCount; r++)
            {
                singleState.ResetPose(tie);
                float stretchFactor = 1.08f + r * 0.04f;
                int multiBaseNode = multiState.GetNodeIndex(r, 0);
                float3 rootPos = multiState.Positions[multiBaseNode];
                singleState.Positions[0] = rootPos;
                singleState.PrevPositions[0] = rootPos;
                for (int i = 1; i <= segsPerRod; i++)
                {
                    singleState.Positions[i] = rootPos + new float3(r * 0.001f * i, 0.0f, i * segLen * stretchFactor);
                }

                for (int j = 0; j < segsPerRod; j++)
                {
                    quaternion q = math.normalizesafe(math.mul(
                        quaternion.RotateX(math.radians(3.0f + r * 5.0f + j * 1.8f)),
                        math.mul(
                            quaternion.RotateY(math.radians(r * 2.0f + j * 0.7f)),
                            quaternion.RotateZ(math.radians(r * 3.0f + j * 2.1f)))));
                    singleState.Orientations[j] = q;
                    singleState.PrevOrientations[j] = q;
                }

                CosseratRodConstraints.SolveAxialStretchTridiagonal(singleState, 0);
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    singleState, 0, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.024f, dt);

                for (int i = 0; i <= segsPerRod; i++)
                {
                    Assert.IsTrue(
                        math.all(math.asuint(singleState.Positions[i]) == math.asuint(multiState.Positions[multiBaseNode + i])),
                        $"Rod {r} node {i} position diverged from single-rod execution.");
                }

                for (int j = 0; j < segsPerRod; j++)
                {
                    int multiSeg = multiState.GetSegmentIndex(r, j);
                    Assert.IsTrue(
                        math.all(math.asuint(singleState.Orientations[j].value) == math.asuint(multiState.Orientations[multiSeg].value)),
                        $"Rod {r} seg {j} orientation diverged from single-rod execution.");
                    Assert.IsTrue(
                        math.all(math.asuint(singleState.LambdaStretchShear[j]) == math.asuint(multiState.LambdaStretchShear[multiSeg])),
                        $"Rod {r} seg {j} LambdaStretchShear diverged from single-rod execution.");
                    Assert.IsTrue(
                        math.all(math.asuint(singleState.LambdaBendTwist[j]) == math.asuint(multiState.LambdaBendTwist[multiSeg])),
                        $"Rod {r} seg {j} LambdaBendTwist diverged from single-rod execution.");
                }

                Assert.IsTrue(
                    math.all(math.asuint(singleState.LambdaRootOrientation[0]) == math.asuint(multiState.LambdaRootOrientation[r])),
                    $"Rod {r} LambdaRootOrientation diverged from single-rod execution.");
            }

            // 3. RodCount > 1 で旧サイズ SegmentsPerRod の短いスクラッチが渡された場合、rodIndex = 0 を含む全ロッドで
            //    未確保スクラッチ（default）による GS フォールバックと 0-ULP ビット完全一致し、誤差が厳密減少すること
            using var gsRefState = new PonytailState(multiProfile, Allocator.Temp);
            multiState.ResetPose(tie);
            gsRefState.ResetPose(tie);
            for (int r = 0; r < rodCount; r++)
            {
                int baseNode = multiState.GetNodeIndex(r, 0);
                float3 rootPos = multiState.Positions[baseNode];
                for (int i = 1; i <= segsPerRod; i++)
                {
                    float3 stretched = rootPos + new float3(0.0f, 0.0f, i * segLen * 1.20f);
                    multiState.Positions[baseNode + i] = stretched;
                    gsRefState.Positions[baseNode + i] = stretched;
                }

                for (int j = 0; j < segsPerRod; j++)
                {
                    int segIdx = multiState.GetSegmentIndex(r, j);
                    multiState.BendCompliances[segIdx] = 1.0e-7f;
                    multiState.TwistCompliances[segIdx] = 1.0e-7f;
                    gsRefState.BendCompliances[segIdx] = 1.0e-7f;
                    gsRefState.TwistCompliances[segIdx] = 1.0e-7f;
                    quaternion q = quaternion.RotateX(math.radians(15.0f + j * 2.0f));
                    multiState.Orientations[segIdx] = q;
                    multiState.PrevOrientations[segIdx] = q;
                    gsRefState.Orientations[segIdx] = q;
                    gsRefState.PrevOrientations[segIdx] = q;
                }
            }

            float[] stretchErrBefore = new float[rodCount];
            float[] bendErrBefore = new float[rodCount];
            for (int r = 0; r < rodCount; r++)
            {
                int baseNode = multiState.GetNodeIndex(r, 0);
                stretchErrBefore[r] = math.abs(math.distance(multiState.Positions[baseNode], multiState.Positions[baseNode + segsPerRod]) - multiProfile.LengthMeters);
                bendErrBefore[r] = ComputeTotalDarbouxErrorNorm(multiState, r, tie.Rotation);
            }

            NativeArray<double> savedRefStretchDiag = gsRefState.StretchScratchDiag;
            NativeArray<double3x3> savedRefBendUpper = gsRefState.BendScratchUpper;
            try
            {
                gsRefState.StretchScratchDiag = default;
                gsRefState.BendScratchUpper = default;
                for (int r = 0; r < rodCount; r++)
                {
                    CosseratRodConstraints.SolveAxialStretchTridiagonal(gsRefState, r);
                    CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                        gsRefState, r, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.0f, dt);
                }
            }
            finally
            {
                gsRefState.StretchScratchDiag = savedRefStretchDiag;
                gsRefState.BendScratchUpper = savedRefBendUpper;
            }

            NativeArray<double> savedStretchDiag = multiState.StretchScratchDiag;
            NativeArray<double3x3> savedBendUpper = multiState.BendScratchUpper;
            var shortStretchDiag = new NativeArray<double>(segsPerRod, Allocator.Temp);
            var shortBendUpper = new NativeArray<double3x3>(segsPerRod, Allocator.Temp);
            try
            {
                multiState.StretchScratchDiag = shortStretchDiag;
                multiState.BendScratchUpper = shortBendUpper;

                for (int r = 0; r < rodCount; r++)
                {
                    int rod = r;
                    Assert.DoesNotThrow(() => CosseratRodConstraints.SolveAxialStretchTridiagonal(multiState, rod));
                    Assert.DoesNotThrow(() => CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                        multiState, rod, tie.Rotation, tie.Rotation, SolverConfig.Default.RootOrientationCompliance, 0.0f, dt));
                }
            }
            finally
            {
                multiState.StretchScratchDiag = savedStretchDiag;
                multiState.BendScratchUpper = savedBendUpper;
                shortStretchDiag.Dispose();
                shortBendUpper.Dispose();
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(multiState));
            for (int r = 0; r < rodCount; r++)
            {
                int baseNode = multiState.GetNodeIndex(r, 0);
                for (int i = 0; i <= segsPerRod; i++)
                {
                    int idx = baseNode + i;
                    Assert.IsTrue(
                        math.all(math.asuint(gsRefState.Positions[idx]) == math.asuint(multiState.Positions[idx])),
                        $"Short scratch fallback diverged from default-scratch GS fallback on rod {r} node {i}.");
                }

                for (int j = 0; j < segsPerRod; j++)
                {
                    int segIdx = multiState.GetSegmentIndex(r, j);
                    Assert.IsTrue(
                        math.all(math.asuint(gsRefState.Orientations[segIdx].value) == math.asuint(multiState.Orientations[segIdx].value)),
                        $"Short scratch fallback orientation diverged on rod {r} seg {j}.");
                    Assert.IsTrue(
                        math.all(math.asuint(gsRefState.LambdaStretchShear[segIdx]) == math.asuint(multiState.LambdaStretchShear[segIdx])),
                        $"Short scratch fallback LambdaStretchShear diverged on rod {r} seg {j}.");
                    Assert.IsTrue(
                        math.all(math.asuint(gsRefState.LambdaBendTwist[segIdx]) == math.asuint(multiState.LambdaBendTwist[segIdx])),
                        $"Short scratch fallback LambdaBendTwist diverged on rod {r} seg {j}.");
                }

                Assert.IsTrue(
                    math.all(math.asuint(gsRefState.LambdaRootOrientation[r]) == math.asuint(multiState.LambdaRootOrientation[r])),
                    $"Short scratch fallback LambdaRootOrientation diverged on rod {r}.");

                float stretchAfter = math.abs(math.distance(multiState.Positions[baseNode], multiState.Positions[baseNode + segsPerRod]) - multiProfile.LengthMeters);
                float bendAfter = ComputeTotalDarbouxErrorNorm(multiState, r, tie.Rotation);
                Assert.Less(stretchAfter, stretchErrBefore[r], $"Short stretch scratch GS fallback must reduce error on rod {r}.");
                Assert.Less(bendAfter, bendErrBefore[r], $"Short bend scratch GS fallback must reduce error on rod {r}.");
            }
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

        private static float MeasurePulseWaveSpeedMetersPerSec(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame tie,
            in TieFramePair stationary)
        {
            float dt = config.FixedSubstepDt;
            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            solver.StepSubsteps((int)math.round(1.5f / dt), dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            KymographConfig kymoCfg = KymographConfig.Default;
            kymoCfg.MaxTimeSamples = 256;
            kymoCfg.ArcLengthSamples = 21;
            kymoCfg.SampleIntervalSeconds = 1.0f / 240.0f;
            kymoCfg.RodIndex = 0;
            kymoCfg.AxisMode = KymographAxisMode.WorldAxisRelativeToOrigin;
            kymoCfg.ReferenceOrigin = tie.Position;
            kymoCfg.WorldAxis = new float3(1.0f, 0.0f, 0.0f);
            kymoCfg.UseRingBuffer = false;

            KymographRecorder recorder = new KymographRecorder(kymoCfg);
            recorder.RecordSample(solver.State, tie, 0.0f);

            const float pulseDuration = 0.08f;
            const float pulseAmplitude = 0.03f;
            int measureSteps = (int)math.round(0.60f / dt);
            TieFrame prevTie = tie;

            for (int k = 1; k <= measureSteps; k++)
            {
                float t = k * dt;
                float dx = t <= pulseDuration ? pulseAmplitude * math.sin(math.PI * (t / pulseDuration)) : 0.0f;
                TieFrame currTie = new TieFrame(tie.Position + new float3(dx, 0.0f, 0.0f), tie.Rotation);
                solver.StepSubsteps(1, dt, new TieFramePair(prevTie, currTie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                recorder.TryRecordSampleAtInterval(solver.State, currTie, t);
                prevTie = currTie;
            }

            KymographWaveAnalysis analysis = KymographAnalyzer.Analyze(recorder.BuildSnapshot(), rootArcIndex: 0, onsetThresholdFraction: 0.15f);
            return analysis.MeanWaveSpeedMetersPerSec;
        }
    }
}
