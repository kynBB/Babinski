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
                overlapBefore,
                $"Repulsion must strictly reduce total pairwise overlap (before={overlapBefore:F5}, after={overlapAfter:F5}).");
            Assert.Less(
                maxSingleSubstepJump,
                state.SegmentLength * 0.5f,
                $"Single-substep repulsion jump ({maxSingleSubstepJump:F5} m) must stay well below half segment length ({state.SegmentLength * 0.5f:F5} m).");

            // ClearLagrangeMultipliers が SpatialHashContactCounts の残留値もゼロクリアすることを確認
            state.ClearLagrangeMultipliers();
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                Assert.AreEqual(0, state.SpatialHashContactCounts[i], $"SpatialHashContactCounts[{i}] must be cleared.");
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
            Assert.AreEqual(0.010f, cornerState.BodyAccumulatedPushout[n1], 1e-4f);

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
            // §7 Major 4 回帰: 非伸縮パスと反発・ボディ SDF（中点射影含む）の実行順序により、
            // 最終状態で非伸縮性・節点非貫通・中点非貫通が同時に満たされることを検証する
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
            }

            Assert.Less(maxLengthError, 0.005f, $"Length error with body SDF & midpoint projection was {maxLengthError:P3}.");
            Assert.LessOrEqual(worstNodePen, 1.0e-3f, $"Final state node SDF penetration was {worstNodePen:F5} m.");
            Assert.LessOrEqual(worstMidPen, 2.0e-3f, $"Final state midpoint SDF penetration was {worstMidPen:F5} m.");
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
