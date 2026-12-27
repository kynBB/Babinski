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
    /// 物理コア安定化修正（接触多重度ヤコビ正規化反発・厳格非伸縮ポリッシュ・累積垂直抗力クーロン摩擦）の
    /// 単体回帰テストスイート（完全合成フィクスチャのみ）。
    /// </summary>
    public sealed class PhysicsCoreStabilityTests
    {
        [Test]
        public void RodRepulsion_JacobiMultiContactScalingPrevents16RodOverlapExplosion()
        {
            HairProfile profile = HairProfile.Default; // 16 rods x 20 segs, MidRadius=0.015 > TieDiskRadius=0.012
            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);

            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            // 初期状態で全ロッドの中腹が TieDiskRadius(0.012m) 内に密集している状態に対し 1 回反発を射影
            float3[] beforePos = new float3[state.TotalNodeCount];
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                beforePos[i] = state.Positions[i];
            }

            float overlapBefore = ComputeTotalPairwiseOverlap(state);

            RodRepulsionConstraints.Project(state, profile, config, config.FixedSubstepDt, relaxation: 0.5f);

            float overlapAfter = ComputeTotalPairwiseOverlap(state);
            float maxSingleSubstepJump = 0.0f;
            int maxObservedContacts = 0;
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                float jump = math.distance(state.Positions[i], beforePos[i]);
                maxSingleSubstepJump = math.max(maxSingleSubstepJump, jump);
                maxObservedContacts = math.max(maxObservedContacts, state.SpatialHashContactCounts[i]);
            }

            Assert.Greater(maxObservedContacts, 4, "Dense 16-rod bundle should register multiple simultaneous overlaps.");
            Assert.Greater(maxSingleSubstepJump, 1.0e-5f, "Repulsion must actually displace overlapping nodes.");
            Assert.Less(
                overlapAfter,
                overlapBefore * 0.97f,
                $"Single repulsion pass must achieve at least 3% overlap reduction so weak repulsion cannot pass (before={overlapBefore:F5}, after={overlapAfter:F5}).");
            Assert.Less(
                maxSingleSubstepJump,
                state.SegmentLength * 0.5f,
                $"Single-substep repulsion jump ({maxSingleSubstepJump:F5} m) must stay well below half segment length ({state.SegmentLength * 0.5f:F5} m).");

            // 追加 24 反復の反発で密集重なりが目標分離量（初期重なりの 35% 以下）まで確実に解消されることを確認
            for (int iter = 0; iter < 24; iter++)
            {
                RodRepulsionConstraints.Project(state, profile, config, config.FixedSubstepDt, relaxation: 0.5f);
            }

            float overlapAfter25 = ComputeTotalPairwiseOverlap(state);
            Assert.Less(
                overlapAfter25,
                overlapBefore * 0.35f,
                $"Multi-pass Jacobi repulsion must reduce dense 16-rod overlap below 35% of initial (before={overlapBefore:F5}, after25={overlapAfter25:F5}).");

            // ClearLagrangeMultipliers が SpatialHashContactCounts および BodyContactSlotCounts の残留値もゼロクリアすることを確認
            state.ClearLagrangeMultipliers();
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                Assert.AreEqual(0, state.SpatialHashContactCounts[i], $"SpatialHashContactCounts[{i}] must be cleared.");
                Assert.AreEqual(0, state.BodyContactSlotCounts[i], $"BodyContactSlotCounts[{i}] must be cleared.");
            }
        }

        [Test]
        public void ProjectDistanceStrictRootToTip_EnforcesExactLengthAndGuardsConvexSdf()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 6;
            profile.LengthMeters = 0.12f; // l = 0.02 m
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            // 半径 0.10 m の球を中心 (0, 1.0, 0) に配置（表面頂点 y = 1.100, contactMargin 境界 y = 1.105）
            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = spherePose,
                Curr = spherePose
            });

            // ケース 1: 球内部を斜めに貫通する過大伸長弦配置（SDF ガードなしの純粋距離射影では確実に球内へ食い込む幾何）
            TieFrame tie = new TieFrame(new float3(0.0f, 1.110f, 0.0f), quaternion.identity);
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                state.ResetPose(tie);

                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    state.Positions[i] = new float3(0.0f, 1.110f - i * 0.025f, i * 0.030f);
                }

                // 事前条件: 実際に複数節点が球内部（d < 0）にあり、純粋距離射影だけでは非貫通にならないことを確認
                float minDistBefore = float.PositiveInfinity;
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    minDistBefore = math.min(minDistBefore, BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, state.Positions[i]));
                }

                Assert.Less(minDistBefore, -0.005f, "Test setup must place nodes genuinely inside the sphere.");
                float3 unguardedNode1 = state.Positions[0] + math.normalize(state.Positions[1] - state.Positions[0]) * state.SegmentLength;
                float unguardedNode1Dist = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, unguardedNode1);
                Assert.Less(
                    unguardedNode1Dist,
                    0.0f,
                    $"Unguarded distance projection must penetrate the sphere so the SDF guard is genuinely exercised (d={unguardedNode1Dist:F5}).");
                Assert.Greater(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters), 0.50f);

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    state,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                float afterErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, profile.LengthMeters);
                Assert.Less(afterErr, 1.0e-4f, $"Strict distance polish must restore exact length (err={afterErr:P4}).");

                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    float d = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, state.Positions[i]);
                    Assert.GreaterOrEqual(
                        d,
                        state.CollisionRadii[i] - 1.0e-4f,
                        $"Node {i} penetrated convex SDF after strict distance polish (d={d:F5}, r={state.CollisionRadii[i]:F5}).");
                }
            }

            // ケース 2: SDF 法線 (0, +1, 0) とセグメント方向 (0, -1, 0) が厳密に反平行になる最悪幾何
            using (var antiState = new PonytailState(profile, Allocator.Temp))
            {
                antiState.ResetPose(tie);
                for (int i = 1; i < antiState.NodesPerRod; i++)
                {
                    // 全節点を球頂点直下へ真っ直ぐ突っ込ませる（node 1 = (0, 1.05, 0), 距離 = 0.06 > l = 0.02, 球内 d = -0.05）
                    antiState.Positions[i] = new float3(0.0f, 1.110f - i * 0.060f, 0.0f);
                }

                float3 unguardedAntiNode1 = antiState.Positions[0] + new float3(0.0f, -antiState.SegmentLength, 0.0f);
                Assert.Less(
                    BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, unguardedAntiNode1),
                    -0.005f,
                    "Antiparallel unguarded projection must lie strictly inside the sphere.");

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    antiState,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(antiState));
                float antiErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(antiState, profile.LengthMeters);
                Assert.Less(antiErr, 1.0e-4f, $"Antiparallel SDF guard must still preserve exact segment length (err={antiErr:P4}).");

                for (int i = 1; i < antiState.NodesPerRod; i++)
                {
                    float d = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, antiState.Positions[i]);
                    Assert.GreaterOrEqual(
                        d,
                        antiState.CollisionRadii[i] - 1.0e-4f,
                        $"Antiparallel node {i} penetrated SDF (d={d:F5}, r={antiState.CollisionRadii[i]:F5}).");
                }
            }
        }

        [Test]
        public void BodySdfCollision_IncrementalCoulombFrictionPreventsDoubleDynamicSubtractionAndHoldsAcrossIterations()
        {
            const float totalPush = 0.002f;
            float3 normal = new float3(0.0f, 1.0f, 0.0f);
            float3 xPrev = float3.zero;
            const float muStatic = 0.45f;
            const float muDynamic = 0.30f;

            // 1. 静止摩擦: iter 0 で貼り付いた後、iter 1 で小さな接線引張が来ても累積垂直抗力コーン内なら完全停止
            float3 appliedStick = float3.zero;
            float3 iter0Stick = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(0.0004f, totalPush, 0.0f),
                xPrev,
                float3.zero,
                normal,
                totalPush,
                ref appliedStick,
                muStatic,
                muDynamic);
            Assert.AreEqual(0.0f, iter0Stick.x, 1e-6f);
            Assert.AreEqual(0.0004f, appliedStick.x, 1e-6f);

            float3 iter1Stick = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(0.0003f, totalPush, 0.0f),
                xPrev,
                float3.zero,
                normal,
                totalPush,
                ref appliedStick,
                muStatic,
                muDynamic);
            Assert.AreEqual(0.0f, iter1Stick.x, 1e-6f, "Sub-cone tangential pull in iter 1 must stay stuck using accumulated normal pushout.");
            Assert.AreEqual(0.0007f, appliedStick.x, 1e-6f);

            // 2. 3次元ベクトル保持: 逆方向および直交方向の接線変位がスカラー加算にならずベクトル合成されること
            float3 iter2Reverse = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(-0.0002f, totalPush, 0.0003f),
                xPrev,
                float3.zero,
                normal,
                totalPush,
                ref appliedStick,
                muStatic,
                muDynamic);
            Assert.AreEqual(0.0f, iter2Reverse.x, 1e-6f);
            Assert.AreEqual(0.0f, iter2Reverse.z, 1e-6f);
            Assert.AreEqual(0.0005f, appliedStick.x, 1e-6f, "Reverse tangential pull must reduce X component of accumulated friction.");
            Assert.AreEqual(0.0003f, appliedStick.z, 1e-6f, "Orthogonal tangential pull must accumulate independently along Z.");

            // 3. 動摩擦: iter 0 で mu_d * totalPush を除去した後、同一 pushout の iter 1 で二重減算されないこと
            float3 appliedSlide = float3.zero;
            float startTang = 0.0012f; // > mu_s * totalPush = 0.0009f
            float3 iter0Slide = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(startTang, totalPush, 0.0f),
                xPrev,
                float3.zero,
                normal,
                totalPush,
                ref appliedSlide,
                muStatic,
                muDynamic);
            float expectedAfterDynamic = startTang - muDynamic * totalPush; // 0.0006 m
            Assert.AreEqual(expectedAfterDynamic, iter0Slide.x, 1e-6f);
            Assert.AreEqual(muDynamic * totalPush, appliedSlide.x, 1e-6f);

            float3 iter1Slide = BodySdfCollision.ApplyCoulombFrictionIncremental(
                iter0Slide,
                xPrev,
                float3.zero,
                normal,
                totalPush,
                ref appliedSlide,
                muStatic,
                muDynamic);
            Assert.AreEqual(expectedAfterDynamic, iter1Slide.x, 1e-6f, "Iter 1 with same pushout must not double-subtract dynamic friction.");
            Assert.AreEqual(muDynamic * totalPush, appliedSlide.x, 1e-6f, "Accumulated dynamic friction must stay exact without double counting.");

            // 4. 静止摩擦 → 動摩擦遷移時の超過摩擦解放（§7 Major 1 回帰: muStatic=1.0, muDynamic=0.1, prev=1.0, maxDynamic=0.11）
            float3 appliedRelease = float3.zero;
            float3 stuckBig = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(1.0f, 1.0f, 0.0f),
                xPrev,
                float3.zero,
                normal,
                1.0f,
                ref appliedRelease,
                1.0f,
                0.1f);
            Assert.AreEqual(0.0f, stuckBig.x, 1e-6f);
            Assert.AreEqual(1.0f, appliedRelease.x, 1e-6f);

            // 次反復で totalPush = 1.1, dxTang = 0.2 -> dxTangOrig = 1.2 > muStatic * 1.1 = 1.1 で動摩擦へ遷移
            // 累積摩擦は 0.1 * 1.1 = 0.11 へ再クランプされ、超過分 0.89 が解放方向へ戻されるため x = 1.2 - 0.11 = 1.09
            float3 releasedSlide = BodySdfCollision.ApplyCoulombFrictionIncremental(
                new float3(0.2f, 1.1f, 0.0f),
                xPrev,
                float3.zero,
                normal,
                1.1f,
                ref appliedRelease,
                1.0f,
                0.1f);
            Assert.AreEqual(1.09f, releasedSlide.x, 1e-5f, "Transition from static to dynamic friction must release excess static stick.");
            Assert.AreEqual(0.11f, appliedRelease.x, 1e-5f, "Accumulated friction must be re-clamped to muDynamic * totalPushout.");

            // 5. 異法線接触（床 +Y と壁 +X）で垂直抗力が別摩擦コーンへ混入しないこと（§7 Major 2 回帰）
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.005f;
            singleRod.MidRadiusMeters = 0.005f;
            singleRod.TipRadiusMeters = 0.005f;

            SolverConfig cornerConfig = SolverConfig.Default;
            cornerConfig.BodyStaticFriction = 0.45f;
            cornerConfig.BodyDynamicFriction = 0.30f;

            // 床面球（頂点 y = 1.0, 法線 +Y）と側面壁球（右端 x = 1.0, 法線 +X）の2接触
            BodySdfRigPair floorRig = BodySdfRigPair.Empty;
            floorRig.SmoothMinK = 0.0f;
            SdfPrimitivePose floorPose = new SdfPrimitivePose(new float3(1.003f, 0.0f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            floorRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });

            BodySdfRigPair wallRig = BodySdfRigPair.Empty;
            wallRig.SmoothMinK = 0.0f;
            SdfPrimitivePose wallPose = new SdfPrimitivePose(new float3(0.0f, 1.005f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            wallRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = wallPose, Curr = wallPose });

            using var cornerState = new PonytailState(singleRod, Allocator.Temp);
            int n1 = cornerState.GetNodeIndex(0, 1);
            int n2 = cornerState.GetNodeIndex(0, 2);
            // n2 は遠くへ退避
            cornerState.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
            cornerState.PrevPositions[n2] = cornerState.Positions[n2];

            // まず床面（法線 +Y）へ大きな押し出し 0.010 m を発生させる
            cornerState.PrevPositions[n1] = new float3(1.003f, 1.005f, 0.0f);
            cornerState.Positions[n1] = new float3(1.003f, 0.995f, 0.0f); // d = -0.005, contactMargin = 0.005 -> pushY = 0.010
            BodySdfCollision.Project(cornerState, floorRig, cornerConfig, 0.0f, 1.0f);
            Assert.AreEqual(0.010f, cornerState.GetTotalBodyAccumulatedPushout(n1), 1e-4f);

            // 次に直交する壁（法線 +X）へ小さな押し出し 0.002 m と Y 方向滑り 0.002 m を与える。
            // 壁の摩擦コーンは mu_s * 0.002 = 0.0009 < 0.002 なので必ず動摩擦（減速 0.30 * 0.002 = 0.0006）で滑るべきであり、
            // 床の pushY = 0.010 が混ざって静止摩擦（0.45 * 0.012 = 0.0054）に化けてはいけない。
            cornerState.PrevPositions[n1] = new float3(1.005f, 1.005f, 0.0f);
            cornerState.Positions[n1] = new float3(1.003f, 1.007f, 0.0f); // 壁押し出し ~0.002 along +X, Y 相対変位 +0.002
            BodySdfCollision.Project(cornerState, wallRig, cornerConfig, 0.0f, 1.0f);

            float remainingSlipY = cornerState.Positions[n1].y - cornerState.PrevPositions[n1].y;
            Assert.Greater(
                remainingSlipY,
                0.0010f,
                $"Orthogonal wall contact must not inherit floor normal pushout into its friction cone (remainingSlipY={remainingSlipY:F5}).");
            Assert.Less(
                remainingSlipY,
                0.0017f,
                $"Wall dynamic friction should still reduce Y slip by ~mu_d * wallPush (remainingSlipY={remainingSlipY:F5}).");
        }

        [Test]
        public void PonytailSolver_16RodBundleAndSudden90TurnStayUnderHalfPercentLengthError()
        {
            HairProfile profile = HairProfile.Default; // 16 rods x 20 segs, L=0.40 m
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;
            const float headRadius = 0.10f;

            TieFrame initialTie = new TieFrame(new float3(0.0f, 1.5f, headRadius), quaternion.identity);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Temp);

            int totalSteps = (int)math.round(0.35f / dt);
            int turnSteps = (int)math.round(0.20f / dt);
            TieFrame prevTie = initialTie;
            float maxLengthError = 0.0f;

            for (int k = 1; k <= totalSteps; k++)
            {
                float progress = math.clamp((float)k / turnSteps, 0.0f, 1.0f);
                quaternion rot = quaternion.RotateY(progress * (0.5f * math.PI));
                TieFrame currTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f) + math.mul(rot, new float3(0.0f, 0.0f, headRadius)), rot);

                solver.StepSubsteps(1, dt, new TieFramePair(prevTie, currTie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
                prevTie = currTie;
            }

            Assert.Less(
                maxLengthError,
                0.005f,
                $"16-rod sudden 90 deg turn length error must stay below 0.5%, got {maxLengthError:P3}.");
        }

        [Test]
        public void PonytailSolver_InextensibilityAndBodySdfNonPenetrationHoldTogetherInFinalState()
        {
            // §7 Major 4 / 残件C 回帰: 非伸縮パス・ロッド間反発・ボディ SDF（中点射影含む）の最終状態共存を検証する
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 12;
            profile.LengthMeters = 0.24f;

            SolverConfig config = SolverConfig.Default;
            config.EnableSegmentMidpointSdfProjection = true;
            float dt = config.FixedSubstepDt;

            BodySdfRigPair bodyRig = BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                new float3(0.0f, 1.30f, 0.0f),
                quaternion.identity,
                new float3(0.0f, 1.30f, 0.0f),
                quaternion.identity,
                smoothMinK: 0.03f);

            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, -0.105f), quaternion.RotateY(math.PI));
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int steps = (int)math.round(0.30f / dt);
            float maxLengthError = 0.0f;
            float worstNodePen = 0.0f;
            float worstMidPen = 0.0f;
            float settledMaxRepulsionOverlapRatio = 0.0f;

            for (int k = 0; k < steps; k++)
            {
                solver.StepSubsteps(1, dt, stationaryTie, bodyRig, WindField.Calm, Stage2Input.Empty);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(bodyRig, 1.0f, solver.State.Positions[idx]);
                        worstNodePen = math.max(worstNodePen, solver.State.CollisionRadii[idx] - d);
                    }

                    for (int i = 0; i < solver.State.SegmentsPerRod; i++)
                    {
                        int idxA = solver.State.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        float3 mid = 0.5f * (solver.State.Positions[idxA] + solver.State.Positions[idxB]);
                        float midMargin = 0.5f * (solver.State.CollisionRadii[idxA] + solver.State.CollisionRadii[idxB]);
                        float dMid = BodySdfEvaluator.EvaluateDistance(bodyRig, 1.0f, mid);
                        worstMidPen = math.max(worstMidPen, midMargin - dMid);
                    }
                }

                // 初期密集が解消した後半ステップで、反発の最終重なりもボディ SDF・非伸縮と同時に抑え込まれていることを確認
                if (k >= steps / 2)
                {
                    settledMaxRepulsionOverlapRatio = math.max(
                        settledMaxRepulsionOverlapRatio,
                        RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(solver.State, minLocalNodeIndex: 2));
                }
            }

            float finalRepulsionOverlapRatio = RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(solver.State, minLocalNodeIndex: 2);

            Assert.Less(maxLengthError, 0.005f, $"Length error with body SDF & midpoint projection was {maxLengthError:P3}.");
            Assert.LessOrEqual(worstNodePen, 1.0e-3f, $"Final state node SDF penetration was {worstNodePen:F5} m.");
            Assert.LessOrEqual(worstMidPen, 2.0e-3f, $"Final state midpoint SDF penetration was {worstMidPen:F5} m.");
            Assert.LessOrEqual(
                settledMaxRepulsionOverlapRatio,
                0.45f,
                $"RodRepulsion overlap ratio in settled state exceeded coexistence bound: {settledMaxRepulsionOverlapRatio:F4}.");
            Assert.LessOrEqual(
                finalRepulsionOverlapRatio,
                0.45f,
                $"Final state RodRepulsion overlap ratio exceeded coexistence bound: {finalRepulsionOverlapRatio:F4}.");
        }

        [Test]
        public void BodySdfEvaluator_StationaryRotatedPrimitiveProducesExactZeroBodyDisplacement()
        {
            // §7 残件A 回帰: 回転済み静止プリミティブ（大半径 R=2.0m）で float32 クォータニオン往復誤差による偽ドリフトが 0 であること
            float theta = math.radians(20.0f);
            float3 slopeNormal = new float3(math.sin(theta), math.cos(theta), 0.0f);
            float3 queryPos = new float3(0.0f, 1.5f, 0.16f);
            float3 cylinderCenter = new float3(0.0f, 1.5f, 0.0f) - slopeNormal * 2.01f;

            BodySdfRigPair rig = BodySdfRigPair.Empty;
            rig.SmoothMinK = 0.0f;
            SdfPrimitivePose pose = new SdfPrimitivePose(
                cylinderCenter,
                quaternion.RotateX(math.radians(90.0f)),
                new float3(2.0f, 1.0f, 0.0f));
            rig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Capsule, Prev = pose, Curr = pose });

            SdfSample sample = BodySdfEvaluator.Evaluate(rig, 0.0f, 1.0f, queryPos);
            Assert.AreEqual(0, sample.DominantPrimitiveIndex);
            Assert.AreEqual(0.0f, sample.BodyDisplacement.x, 0.0f);
            Assert.AreEqual(0.0f, sample.BodyDisplacement.y, 0.0f);
            Assert.AreEqual(0.0f, sample.BodyDisplacement.z, 0.0f);
        }

        [Test]
        public void BodySdfCollision_PerContactSlotsKeepIndependentConesReleaseOnDisappearanceAndHandleInvalidNormals()
        {
            // 1. 不正 normal 早期 return 時に既適用摩擦履歴が解放・ゼロクリアされること（§7 残件B Minor）
            float3 appliedInvalid = new float3(0.002f, 0.0f, -0.001f);
            float3 xBeforeInvalid = new float3(0.010f, 0.005f, 0.020f);
            float3 xAfterInvalid = BodySdfCollision.ApplyCoulombFrictionIncremental(
                xBeforeInvalid,
                float3.zero,
                float3.zero,
                float3.zero, // 不正ゼロ法線
                0.005f,
                ref appliedInvalid,
                0.45f,
                0.30f);
            Assert.AreEqual(0.0f, math.length(appliedInvalid), 1e-7f, "Invalid normal must zero-clear accumulated friction.");
            Assert.AreEqual(0.012f, xAfterInvalid.x, 1e-6f, "Invalid normal must release prior friction back into position.");
            Assert.AreEqual(0.019f, xAfterInvalid.z, 1e-6f, "Invalid normal must release prior Z friction back into position.");

            // 2. 複数プリミティブ（床 prim 0 + 壁 prim 1）での独立スロット保持＆接触消滅時の摩擦解放（§7 残件B 本丸）
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.005f;
            singleRod.MidRadiusMeters = 0.005f;
            singleRod.TipRadiusMeters = 0.005f;

            SolverConfig cfg = SolverConfig.Default;
            cfg.BodyStaticFriction = 0.45f;
            cfg.BodyDynamicFriction = 0.30f;

            // prim 0: 床（頂点 y = 1.000, 法線 +Y）, prim 1: 壁（右端 x = 1.000, 法線 +X）
            BodySdfRigPair twoPrimRig = BodySdfRigPair.Empty;
            twoPrimRig.SmoothMinK = 0.0f;
            SdfPrimitivePose floorPose = new SdfPrimitivePose(new float3(1.005f, 0.0f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            SdfPrimitivePose wallPose = new SdfPrimitivePose(new float3(0.0f, 1.005f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            twoPrimRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });
            twoPrimRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = wallPose, Curr = wallPose });

            using var state = new PonytailState(singleRod, Allocator.Temp);
            int n1 = state.GetNodeIndex(0, 1);
            int n2 = state.GetNodeIndex(0, 2);
            state.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
            state.PrevPositions[n2] = state.Positions[n2];

            // Pass 1: 床 prim 0 へ貫通（pushY = 0.004）＋ Z 方向滑り 0.001（静止摩擦で保持される）
            state.PrevPositions[n1] = new float3(1.005f, 1.005f, 0.0f);
            state.Positions[n1] = new float3(1.005f, 1.001f, 0.001f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);

            Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Floor contact should register 1 contact slot.");
            BodyContactFrictionSlot floorSlot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, 0)];
            Assert.AreEqual(0, floorSlot.PrimitiveIndex);
            Assert.AreEqual(1.0f, math.length(floorSlot.Normal), 1e-5f, "Saved contact normal must be unit normalized.");
            Assert.AreEqual(0.0f, state.Positions[n1].z, 1e-5f, "Floor static friction should hold Z slip.");

            // Pass 2: 床表面に留まったまま壁 prim 1 側へ貫通（pushX = 0.002）-> 2スロットが独立共存すること
            state.Positions[n1] = new float3(1.003f, 1.005f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(2, state.BodyContactSlotCounts[n1], "Floor and wall contacts should coexist as 2 independent slots.");

            // Pass 3: 粒子を両接触面から十分離脱（接触消滅）-> 両スロットが削除され、床の Z 摩擦補正 0.001 が解放されること
            state.Positions[n1] = new float3(1.050f, 1.050f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(0, state.BodyContactSlotCounts[n1], "Disappeared contacts must be cleared from slots.");
            Assert.AreEqual(0.001f, state.Positions[n1].z, 1e-5f, "Disappeared floor contact must release its accumulated Z friction.");

            // 3. セグメント中点接触側の sticky 再適用がノード側と一貫して静止摩擦を保持すること（§7 残件B Minor）
            SolverConfig midCfg = cfg;
            midCfg.EnableSegmentMidpointSdfProjection = true;
            BodySdfRigPair flatFloor = BodySdfRigPair.Empty;
            flatFloor.SmoothMinK = 0.0f;
            SdfPrimitivePose bigFloorPose = new SdfPrimitivePose(new float3(0.0f, -10.0f, 0.0f), quaternion.identity, new float3(10.0f, 10.0f, 10.0f));
            flatFloor.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = bigFloorPose, Curr = bigFloorPose });

            using var midState = new PonytailState(singleRod, Allocator.Temp);
            // 中点のみが床（y = 0, margin = 0.005）に貫通する配置: node1 と node2 を水平に置き、まず中点を 2mm 貫通させる
            midState.InvMasses[midState.GetNodeIndex(0, 1)] = 1.0f;
            midState.InvMasses[midState.GetNodeIndex(0, 2)] = 1.0f;
            midState.PrevPositions[n1] = new float3(0.0f, 0.005f, 0.0f);
            midState.PrevPositions[n2] = new float3(0.0f, 0.005f, 0.02f);
            // 曲線上の端点ではなく、セグメント 1 (n1-n2) の中点が y=0.003（2mm 貫通）、水平 +X に 0.0005m 滑り
            // node1/node2 自体も貫通するが、ここでは Midpoint スロット生成と非貫通 sticky 再適用を確認
            midState.Positions[n1] = new float3(0.0005f, 0.003f, 0.0f);
            midState.Positions[n2] = new float3(0.0005f, 0.003f, 0.02f);
            BodySdfCollision.Project(midState, flatFloor, midCfg, 0.0f, 1.0f);

            bool foundMidpointSlot = false;
            int n1Slots = midState.BodyContactSlotCounts[n1];
            for (int s = 0; s < n1Slots; s++)
            {
                if (midState.BodyContactSlots[midState.GetBodyContactSlotIndex(n1, s)].ContactKind == BodyContactKind.Midpoint)
                {
                    foundMidpointSlot = true;
                }
            }

            Assert.IsTrue(foundMidpointSlot, "Midpoint projection must record an independent Midpoint contact slot.");

            // 非貫通（表面直上 +0.05 mm）かつ微小接線変位 +0.0002 m で再投影 -> Midpoint sticky 再適用で保持されること
            midState.Positions[n1] = new float3(0.0002f, 0.00505f, 0.0f);
            midState.Positions[n2] = new float3(0.0002f, 0.00505f, 0.02f);
            BodySdfCollision.Project(midState, flatFloor, midCfg, 0.0f, 1.0f);
            Assert.AreEqual(0.0f, midState.Positions[n1].x, 1e-5f, "Midpoint sticky reapplication must hold sub-cone tangential slip.");
            Assert.AreEqual(0.0f, midState.Positions[n2].x, 1e-5f, "Midpoint sticky reapplication must hold sub-cone tangential slip on both endpoints.");
        }

        [Test]
        public void ProjectDistanceStrictRootToTip_HandlesFixedNodeBAndPreservesSphereInSdfFallback()
        {
            // §7 残件C 回帰:
            // 1. 掴みピン等で nodeB が固定（InvMass == 0）されていても、nodeA 側と FABRIK 伝播で伸縮誤差を除去できること
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            profile.LengthMeters = 0.08f; // l = 0.02 m
            profile.RootRadiusMeters = 0.004f;
            profile.MidRadiusMeters = 0.004f;
            profile.TipRadiusMeters = 0.004f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                state.ResetPose(tie);

                // node 0 (固定) = (0, 1.5, 0), node 3 を固定（InvMass = 0）して到達可能距離 0.05 m (<= 3 * 0.02 = 0.06 m) に配置
                int n3 = state.GetNodeIndex(0, 3);
                state.InvMasses[n3] = 0.0f;
                float3 pinnedPos = new float3(0.0f, 1.5f, 0.05f);
                state.Positions[n3] = pinnedPos;

                // 途中節点 1, 2 を大きく歪めて伸ばす
                state.Positions[state.GetNodeIndex(0, 1)] = new float3(0.03f, 1.5f, 0.01f);
                state.Positions[state.GetNodeIndex(0, 2)] = new float3(0.04f, 1.5f, 0.02f);

                bool moved = CosseratRodConstraints.ProjectDistanceStrictRootToTip(state, 0);
                Assert.IsTrue(moved, "Fixed-nodeB rod with stretch error must report actual position updates.");
                Assert.AreEqual(pinnedPos.z, state.Positions[n3].z, 1e-7f, "Fixed nodeB must not move.");

                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int idxA = state.GetNodeIndex(0, j);
                    int idxB = idxA + 1;
                    float segDist = math.distance(state.Positions[idxA], state.Positions[idxB]);
                    Assert.AreEqual(
                        state.SegmentLength,
                        segDist,
                        2.0e-4f,
                        $"Segment {j} length must be restored even with fixed nodeB (got {segDist:F5} vs {state.SegmentLength:F5}).");
                }
            }

            // 2. 球面拘束維持フォールバック: 凸球を深く貫通する退化配置でも |xB - xA| == l と d >= r が同時に満たされること
            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.05f, 0.05f, 0.05f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = spherePose, Curr = spherePose });

            TieFrame tightTie = new TieFrame(new float3(0.0f, 1.055f, 0.0f), quaternion.identity); // 球面頂点 +5 mm
            using (var fbState = new PonytailState(profile, Allocator.Temp))
            {
                fbState.ResetPose(tightTie);
                // 全自由節点を球中心 (0, 1.0, 0) へ退化配置
                for (int i = 1; i < fbState.NodesPerRod; i++)
                {
                    fbState.Positions[i] = new float3(0.0f, 1.0f, 0.0f);
                }

                bool moved = CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    fbState,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f);
                Assert.IsTrue(moved);

                for (int j = 0; j < fbState.SegmentsPerRod; j++)
                {
                    int idxA = fbState.GetNodeIndex(0, j);
                    int idxB = idxA + 1;
                    float segDist = math.distance(fbState.Positions[idxA], fbState.Positions[idxB]);
                    Assert.AreEqual(
                        fbState.SegmentLength,
                        segDist,
                        1.0e-4f,
                        $"Sphere-preserving SDF fallback must keep exact segment length on seg {j}.");

                    float dB = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, fbState.Positions[idxB]);
                    Assert.GreaterOrEqual(
                        dB,
                        fbState.CollisionRadii[idxB] - 1.0e-4f,
                        $"Sphere-preserving SDF fallback must guarantee non-penetration on node {idxB} (d={dB:F5}).");
                }
            }
        }

        private static float ComputeTotalPairwiseOverlap(PonytailState state)
        {
            float totalOverlap = 0.0f;
            for (int rA = 0; rA < state.RodCount - 1; rA++)
            {
                for (int rB = rA + 1; rB < state.RodCount; rB++)
                {
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        int idxA = state.GetNodeIndex(rA, i);
                        int idxB = state.GetNodeIndex(rB, i);
                        float minDist = state.CollisionRadii[idxA] + state.CollisionRadii[idxB];
                        float dist = math.distance(state.Positions[idxA], state.Positions[idxB]);
                        if (dist < minDist)
                        {
                            totalOverlap += (minDist - dist);
                        }
                    }
                }
            }

            return totalOverlap;
        }
    }
}
