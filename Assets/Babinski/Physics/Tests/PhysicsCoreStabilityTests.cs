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
        public void BodySdfCollision_ReleasePathWithChangedNormalReleasesFullPriorFrictionVector()
        {
            // Issue #53 (PR #51 サイクル3 Part 1 Minor 1) 回帰:
            // totalPushout <= 0 または muStatic <= 0 の解放路で法線が前回接触面から変化していても、
            // safePrevApplied の法線成分を取りこぼさず全成分解放してゼロクリアすることを検証する
            float3 xNew = new float3(0.010f, 0.005f, 0.020f);
            float3 tiltedNormal = math.normalize(new float3(0.0f, 1.0f, 1.0f));

            // ケース A: totalPushout == 0（法線方向正成分を持つ既適用摩擦ベクトル）
            float3 appliedZeroPush = new float3(0.002f, 0.003f, -0.001f);
            float3 expectedZeroPush = xNew + appliedZeroPush;
            float3 resultZeroPush = BodySdfCollision.ApplyCoulombFrictionIncremental(
                xNew,
                float3.zero,
                float3.zero,
                tiltedNormal,
                totalPushout: 0.0f,
                ref appliedZeroPush,
                muStatic: 0.45f,
                muDynamic: 0.30f);

            Assert.AreEqual(0.0f, math.length(appliedZeroPush), 1.0e-7f, "totalPushout <= 0 must zero-clear accumulated friction.");
            Assert.Less(
                math.distance(expectedZeroPush, resultZeroPush),
                1.0e-6f,
                $"totalPushout <= 0 must release full prior friction including normal component (got={resultZeroPush}, expected={expectedZeroPush}).");

            // ケース B: muStatic == 0（法線方向負成分を持つ既適用摩擦ベクトル）
            float3 appliedZeroMu = new float3(0.002f, -0.003f, -0.001f);
            float3 expectedZeroMu = xNew + appliedZeroMu;
            float3 resultZeroMu = BodySdfCollision.ApplyCoulombFrictionIncremental(
                xNew,
                float3.zero,
                float3.zero,
                tiltedNormal,
                totalPushout: 0.005f,
                ref appliedZeroMu,
                muStatic: 0.0f,
                muDynamic: 0.0f);

            Assert.AreEqual(0.0f, math.length(appliedZeroMu), 1.0e-7f, "muStatic <= 0 must zero-clear accumulated friction.");
            Assert.Less(
                math.distance(expectedZeroMu, resultZeroMu),
                1.0e-6f,
                $"muStatic <= 0 must release full prior friction including normal component (got={resultZeroMu}, expected={expectedZeroMu}).");
        }

        [Test]
        public void BodySdfCollision_StickyReapplicationOnRotatingPrimitiveRefreshesBodyDisplacement()
        {
            // Issue #53 (PR #51 サイクル3 Part 1 Minor 2) 回帰:
            // 回転プリミティブ上の sticky 再適用時に古いキャッシュ変位を使わず、現在位置の剛体回転変位へ更新されることを検証する
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.005f;
            singleRod.MidRadiusMeters = 0.005f;
            singleRod.TipRadiusMeters = 0.005f;

            SolverConfig cfg = SolverConfig.Default;
            cfg.BodySurfaceClearanceMeters = 0.0f;
            cfg.BodyStaticFriction = 0.45f;
            cfg.BodyDynamicFriction = 0.30f;

            BodySdfRigPair rotRig = BodySdfRigPair.Empty;
            rotRig.SmoothMinK = 0.0f;
            SdfPrimitivePose prevPose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            SdfPrimitivePose currPose = new SdfPrimitivePose(float3.zero, quaternion.RotateY(0.1f), new float3(1.0f, 1.0f, 1.0f));
            rotRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = prevPose, Curr = currPose });

            using var state = new PonytailState(singleRod, Allocator.Temp);
            int n1 = state.GetNodeIndex(0, 1);
            int n2 = state.GetNodeIndex(0, 2);
            state.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
            state.PrevPositions[n2] = state.Positions[n2];

            // Pass 1: 球面 +Z 側 (0, 0, 1.003) で 2 mm 貫通させ初期スロットを生成
            float3 p1 = new float3(0.0f, 0.0f, 1.003f);
            state.PrevPositions[n1] = p1;
            state.Positions[n1] = p1;
            BodySdfCollision.Project(state, rotRig, cfg, 0.0f, 1.0f);

            Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Rotating sphere contact must create 1 contact slot.");
            float3 cachedDispAfterPass1 = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, 0)].BodyDisplacement;

            // Pass 2: 球面直上 +0.05 mm かつ方位角 0.2 rad (cos 0.2 ≈ 0.980 >= 0.95) へ移動し sticky 再適用を発生させる
            float theta = 0.2f;
            float3 p2 = new float3(math.sin(theta), 0.0f, math.cos(theta)) * 1.00505f;
            float3 expectedDispAtP2 = BodySdfEvaluator.Evaluate(rotRig, 0.0f, 1.0f, p2).BodyDisplacement;
            Assert.Greater(
                math.distance(cachedDispAfterPass1, expectedDispAtP2),
                1.0e-2f,
                "Test geometry must create a clear difference between cached and updated rotating-surface displacements.");

            state.Positions[n1] = p2;
            BodySdfCollision.Project(state, rotRig, cfg, 0.0f, 1.0f);

            Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Sticky contact slot must remain active on rotating sphere.");
            float3 refreshedDispAfterPass2 = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, 0)].BodyDisplacement;
            Assert.Less(
                math.distance(refreshedDispAfterPass2, expectedDispAtP2),
                1.0e-5f,
                $"Sticky reapplication on rotating primitive must refresh BodyDisplacement at queryPos (got={refreshedDispAfterPass2}, expected={expectedDispAtP2}).");
        }

        [Test]
        public void BodySdfCollision_InactiveContactReleaseReverifiesRemainingActiveFrictionCone()
        {
            // Issue #53 (PR #51 サイクル3 Part 1 Minor 3) 回帰:
            // 床＋壁の2接触共存後に壁だけ消滅して床接線方向へ摩擦が解放されたとき、
            // 残存アクティブ床接触のクーロン摩擦コーンが同パス内で即時再検証されることを検証する
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.005f;
            singleRod.MidRadiusMeters = 0.005f;
            singleRod.TipRadiusMeters = 0.005f;

            SolverConfig cfg = SolverConfig.Default;
            cfg.BodySurfaceClearanceMeters = 0.0f;
            cfg.BodyStaticFriction = 0.45f;
            cfg.BodyDynamicFriction = 0.30f;

            // prim 0: 床（x = 1.005 上で表面 y = 1.000, margin 込み y = 1.005）
            // prim 1: 壁（y = 1.00508 上で表面 x = 0.998, margin 込み x = 1.003）
            BodySdfRigPair twoPrimRig = BodySdfRigPair.Empty;
            twoPrimRig.SmoothMinK = 0.0f;
            SdfPrimitivePose floorPose = new SdfPrimitivePose(new float3(1.005f, 0.0f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            SdfPrimitivePose wallPose = new SdfPrimitivePose(new float3(-0.002f, 1.00508f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            twoPrimRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });
            twoPrimRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = wallPose, Curr = wallPose });

            using var state = new PonytailState(singleRod, Allocator.Temp);
            int n1 = state.GetNodeIndex(0, 1);
            int n2 = state.GetNodeIndex(0, 2);
            state.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
            state.PrevPositions[n2] = state.Positions[n2];

            // Pass 1: 床 prim 0 のみへ大きな垂直押し出し pushY = 0.010 m（床の静止摩擦コーン半径 = 0.0045 m）
            state.PrevPositions[n1] = new float3(1.005f, 1.005f, 0.0f);
            state.Positions[n1] = new float3(1.005f, 0.995f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(1, state.BodyContactSlotCounts[n1]);

            // Pass 2: 床 sticky 帯を維持しつつ壁 prim 1 へ貫通 (pushX = 0.002) ＋ Z 滑り +0.0008（壁スロットが Z 摩擦を保持）
            state.Positions[n1] = new float3(1.001f, 1.00508f, 0.0008f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(2, state.BodyContactSlotCounts[n1], "Floor and wall contacts must coexist before wall release.");

            float wallFrictionZ = 0.0f;
            float floorFrictionZBefore = 0.0f;
            for (int s = 0; s < state.BodyContactSlotCounts[n1]; s++)
            {
                BodyContactFrictionSlot slot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, s)];
                if (slot.PrimitiveIndex == 1)
                {
                    wallFrictionZ = slot.AccumulatedFrictionApplied.z;
                }
                else if (slot.PrimitiveIndex == 0)
                {
                    floorFrictionZBefore = slot.AccumulatedFrictionApplied.z;
                }
            }

            Assert.Greater(wallFrictionZ, 0.0005f, "Wall slot must hold the Z friction prior to disappearance.");
            Assert.Less(math.abs(floorFrictionZBefore), 1.0e-4f, "Floor slot should not yet carry Z friction while wall holds it.");

            // Pass 3: 壁から離脱しつつ床 sticky 帯を維持 -> 壁の Z 摩擦解放が同パス内で床の静止摩擦コーンに即時捕捉されること
            state.Positions[n1] = new float3(1.005f, 1.00508f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);

            Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Only the active floor slot must remain after wall disappears.");
            BodyContactFrictionSlot remainingFloorSlot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, 0)];
            Assert.AreEqual(0, remainingFloorSlot.PrimitiveIndex, "Remaining active slot must be floor primitive 0.");
            Assert.AreEqual(
                0.0f,
                state.Positions[n1].z,
                1.0e-4f,
                $"Immediate active-cone re-verification must prevent Z slip after inactive wall friction release (z={state.Positions[n1].z:F6}).");
            Assert.Greater(
                remainingFloorSlot.AccumulatedFrictionApplied.z,
                0.0006f,
                $"Remaining active floor slot must absorb the released tangential Z slip within its static cone (floorFrictionZ={remainingFloorSlot.AccumulatedFrictionApplied.z:F6}).");
        }

        [Test]
        public void BodySdfCollision_InactiveContactReleaseConvergesTwoNonOrthogonalActiveSlotsAndReleasesDegenerateSlot()
        {
            // Issue #53 §7 Round 2 回帰:
            // Case A: 非直交（60°）の2アクティブ接触残存中に第3接触が消滅したとき、
            //         正規化法線の有界反復クランプ＆摩擦コーン再検証により再貫通ゼロかつ両アクティブコーンが同パス内で収束すること。
            // Case B: AccumulatedPushout <= 0 または不正法線＋非ゼロ摩擦の退化スロットが存在しても、
            //         残留摩擦を解放・ゼロクリアしスロットが確実に解消されること。
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.005f;
            singleRod.MidRadiusMeters = 0.005f;
            singleRod.TipRadiusMeters = 0.005f;

            SolverConfig cfg = SolverConfig.Default;
            cfg.BodySurfaceClearanceMeters = 0.0f;
            cfg.BodyStaticFriction = 0.45f;
            cfg.BodyDynamicFriction = 0.30f;
            float contactMargin = 0.005f;

            // Case A: 3つの単位球プリミティブ（SmoothMinK = 0）
            // prim 0: 床（原点で法線 (0, 1, 0)）
            // prim 1: 60°傾斜面（原点で法線 (sin 60°, cos 60°, 0) ≈ (0.8660, 0.5, 0)）
            // prim 2: +Z 壁（z = +0.0005 で表面）
            BodySdfRigPair triRig = BodySdfRigPair.Empty;
            triRig.SmoothMinK = 0.0f;
            float s60 = 0.8660254f;
            float c60 = 0.5f;
            SdfPrimitivePose pose0 = new SdfPrimitivePose(new float3(0.0f, -1.005f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            SdfPrimitivePose pose1 = new SdfPrimitivePose(new float3(-1.005f * s60, -1.005f * c60, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            SdfPrimitivePose pose2 = new SdfPrimitivePose(new float3(0.0f, 0.0f, -1.0055f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            triRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = pose0, Curr = pose0 });
            triRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = pose1, Curr = pose1 });
            triRig.SetPrimitive(2, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = pose2, Curr = pose2 });

            using (var state = new PonytailState(singleRod, Allocator.Temp))
            {
                int n1 = state.GetNodeIndex(0, 1);
                int n2 = state.GetNodeIndex(0, 2);
                state.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
                state.PrevPositions[n2] = state.Positions[n2];

                // Pass 1: prim 0 のみ貫通（prim 1・2 は外側）
                state.PrevPositions[n1] = new float3(0.0001f, 0.0f, 0.0f);
                state.Positions[n1] = new float3(0.004f, -0.004f, 0.0f);
                BodySdfCollision.Project(state, triRig, cfg, 0.0f, 1.0f);
                Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Pass 1 must create prim 0 slot.");

                // Pass 2: prim 1 押し出し後がコーナー (0.00008, 0.00008, 0) へ着地し prim 0 sticky 帯を維持（非直交 2 スロット共存）
                state.Positions[n1] = new float3(-0.002518f, -0.00142f, 0.0f);
                BodySdfCollision.Project(state, triRig, cfg, 0.0f, 1.0f);
                Assert.AreEqual(2, state.BodyContactSlotCounts[n1], "Pass 2 must keep prim 0 and prim 1 coexisting.");

                // Pass 3: prim 0・1 を sticky 帯に保ったまま prim 2（+Z 壁）へ貫通し非ゼロ X 摩擦（-0.0005 m 級）を蓄積させる
                state.Positions[n1] = new float3(-0.00040f, 0.00008f, -0.002f);
                BodySdfCollision.Project(state, triRig, cfg, 0.0f, 1.0f);
                Assert.AreEqual(3, state.BodyContactSlotCounts[n1], "Pass 3 must have 3 coexisting slots before prim 2 disappears.");

                float prim2FrictionLen = 0.0f;
                for (int s = 0; s < state.BodyContactSlotCounts[n1]; s++)
                {
                    BodyContactFrictionSlot slot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, s)];
                    if (slot.PrimitiveIndex == 2)
                    {
                        prim2FrictionLen = math.length(slot.AccumulatedFrictionApplied);
                    }
                }

                Assert.Greater(prim2FrictionLen, 1.0e-4f, "Disappearing prim 2 must hold nonzero friction before release.");

                // Pass 4: prim 2 から離脱（prim 0・1 は sticky 帯維持）-> 非直交 2 スロットが同パス内で収束・非貫通維持
                state.Positions[n1] = new float3(0.00008f, 0.00008f, 0.003f);
                BodySdfCollision.Project(state, triRig, cfg, 0.0f, 1.0f);

                Assert.AreEqual(2, state.BodyContactSlotCounts[n1], "Only the 2 non-orthogonal active slots must survive after prim 2 releases.");
                float finalDist = BodySdfEvaluator.EvaluateDistance(triRig, 1.0f, state.Positions[n1]);
                Assert.GreaterOrEqual(
                    finalDist,
                    contactMargin - 1.0e-5f,
                    $"Converged release with 2 non-orthogonal active slots must not re-penetrate composite SDF (d={finalDist:F6}, margin={contactMargin:F6}).");

                // 残存する両アクティブスロットに対して摩擦再評価してもほぼ不動であることを確認
                for (int s = 0; s < state.BodyContactSlotCounts[n1]; s++)
                {
                    BodyContactFrictionSlot activeSlot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, s)];
                    Assert.IsTrue(activeSlot.PrimitiveIndex == 0 || activeSlot.PrimitiveIndex == 1);
                    float3 probeFriction = activeSlot.AccumulatedFrictionApplied;
                    float3 xReeval = BodySdfCollision.ApplyCoulombFrictionIncremental(
                        state.Positions[n1],
                        state.PrevPositions[n1],
                        activeSlot.BodyDisplacement,
                        activeSlot.Normal,
                        activeSlot.AccumulatedPushout,
                        ref probeFriction,
                        cfg.BodyStaticFriction,
                        cfg.BodyDynamicFriction);
                    Assert.Less(
                        math.distance(state.Positions[n1], xReeval),
                        1.0e-4f,
                        $"Surviving non-orthogonal slot {activeSlot.PrimitiveIndex} cone must already be converged (delta={math.distance(state.Positions[n1], xReeval):F6}).");
                }
            }

            // Case B: 退化スロット（AccumulatedPushout == 0 / 不正法線 float3.zero ＋ 非ゼロ摩擦）が確実に解放・消去されること
            BodySdfRigPair singleFloor = BodySdfRigPair.Empty;
            singleFloor.SmoothMinK = 0.0f;
            singleFloor.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = pose0, Curr = pose0 });

            using (var degState = new PonytailState(singleRod, Allocator.Temp))
            {
                int n1 = degState.GetNodeIndex(0, 1);
                int n2 = degState.GetNodeIndex(0, 2);
                degState.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
                degState.PrevPositions[n2] = degState.Positions[n2];

                float3 startPos = new float3(0.0f, 0.02f, 0.0f);
                float3 staleFriction = new float3(0.0005f, 0.0002f, -0.0001f);
                degState.PrevPositions[n1] = startPos;
                degState.Positions[n1] = startPos;
                degState.BodyContactSlotCounts[n1] = 1;
                degState.BodyContactSlots[degState.GetBodyContactSlotIndex(n1, 0)] = new BodyContactFrictionSlot
                {
                    PrimitiveIndex = 0,
                    SubKey = -1,
                    ContactKind = BodyContactKind.Node,
                    ActiveInCurrentPass = 1,
                    AccumulatedPushout = 0.0f,
                    AccumulatedFrictionApplied = staleFriction,
                    Normal = float3.zero,
                    BodyDisplacement = float3.zero
                };

                BodySdfCollision.Project(degState, singleFloor, cfg, 0.0f, 1.0f);

                Assert.AreEqual(0, degState.BodyContactSlotCounts[n1], "Degenerate slot must be cleared.");
                Assert.Less(
                    math.distance(degState.Positions[n1], startPos + staleFriction),
                    1.0e-6f,
                    $"Degenerate slot must release its full stale friction vector (got={degState.Positions[n1]}, expected={startPos + staleFriction}).");
            }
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
            // 前方風でポニーテールを上半身 SDF へ積極的に押し付け、非貫通検証が vacuous にならないことを保証する
            WindField forwardWind = new WindField { BaseVelocity = new float3(0.0f, 0.0f, 3.5f) };

            int steps = (int)math.round(0.30f / dt);

            // 事前条件: ボディ SDF 無しの同一シナリオでは実際に大きな節点・中点貫通が発生することを確認する
            float unguardedWorstNodePen = 0.0f;
            float unguardedWorstMidPen = 0.0f;
            using (var unguardedSolver = new PonytailSolver(profile, config, tie, Allocator.Temp))
            {
                for (int k = 0; k < steps; k++)
                {
                    unguardedSolver.StepSubsteps(1, dt, stationaryTie, BodySdfRigPair.Empty, forwardWind, Stage2Input.Empty);
                    for (int r = 0; r < unguardedSolver.State.RodCount; r++)
                    {
                        for (int i = 1; i < unguardedSolver.State.NodesPerRod; i++)
                        {
                            int idx = unguardedSolver.State.GetNodeIndex(r, i);
                            float d = BodySdfEvaluator.EvaluateDistance(bodyRig, 1.0f, unguardedSolver.State.Positions[idx]);
                            unguardedWorstNodePen = math.max(unguardedWorstNodePen, unguardedSolver.State.CollisionRadii[idx] - d);
                        }

                        for (int i = 0; i < unguardedSolver.State.SegmentsPerRod; i++)
                        {
                            int idxA = unguardedSolver.State.GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            float3 mid = 0.5f * (unguardedSolver.State.Positions[idxA] + unguardedSolver.State.Positions[idxB]);
                            float midMargin = 0.5f * (unguardedSolver.State.CollisionRadii[idxA] + unguardedSolver.State.CollisionRadii[idxB]);
                            float dMid = BodySdfEvaluator.EvaluateDistance(bodyRig, 1.0f, mid);
                            unguardedWorstMidPen = math.max(unguardedWorstMidPen, midMargin - dMid);
                        }
                    }
                }
            }

            Assert.Greater(
                unguardedWorstNodePen,
                0.01f,
                $"Control run without body SDF must genuinely penetrate bodyRig nodes (got {unguardedWorstNodePen:F5} m).");
            Assert.Greater(
                unguardedWorstMidPen,
                0.01f,
                $"Control run without body SDF must genuinely penetrate bodyRig midpoints (got {unguardedWorstMidPen:F5} m).");

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            float maxLengthError = 0.0f;
            float worstNodePen = 0.0f;
            float worstMidPen = 0.0f;
            float settledMaxRepulsionOverlapRatio = 0.0f;
            int activeBodyContactSubsteps = 0;
            float peakBodyContactPushout = 0.0f;

            for (int k = 0; k < steps; k++)
            {
                solver.StepSubsteps(1, dt, stationaryTie, bodyRig, forwardWind, Stage2Input.Empty);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));

                bool stepHadContact = false;
                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        if (solver.State.BodyContactSlotCounts[idx] > 0)
                        {
                            float push = solver.State.GetTotalBodyAccumulatedPushout(idx);
                            if (push > 0.0f)
                            {
                                stepHadContact = true;
                                peakBodyContactPushout = math.max(peakBodyContactPushout, push);
                            }
                        }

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

                if (stepHadContact)
                {
                    activeBodyContactSubsteps++;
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

            Assert.Greater(
                activeBodyContactSubsteps,
                20,
                $"Guarded run must actually sustain active Body SDF contacts (got {activeBodyContactSubsteps} substeps).");
            Assert.Greater(
                peakBodyContactPushout,
                1.0e-4f,
                $"Guarded run must record genuine SDF contact pushout (got {peakBodyContactPushout:F6} m).");
            Assert.IsTrue(solver.LastFinalViolations.AllSatisfied, "Final step violations must all be satisfied.");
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
            SdfPrimitivePose wallPose = new SdfPrimitivePose(new float3(0.0f, 1.00508f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 1.0f));
            twoPrimRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });
            twoPrimRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = wallPose, Curr = wallPose });

            using var state = new PonytailState(singleRod, Allocator.Temp);
            int n1 = state.GetNodeIndex(0, 1);
            int n2 = state.GetNodeIndex(0, 2);
            state.Positions[n2] = new float3(5.0f, 5.0f, 5.0f);
            state.PrevPositions[n2] = state.Positions[n2];

            // Pass 1: 床 prim 0 へ貫通（pushY = 0.004、壁からは d≈0.005508 > 0.0052 で非接触）＋ Z 方向滑り 0.001（静止摩擦で保持される）
            state.PrevPositions[n1] = new float3(1.0055f, 1.005f, 0.0f);
            state.Positions[n1] = new float3(1.0055f, 1.001f, 0.001f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);

            Assert.AreEqual(1, state.BodyContactSlotCounts[n1], "Floor contact should register 1 contact slot.");
            BodyContactFrictionSlot floorSlot = state.BodyContactSlots[state.GetBodyContactSlotIndex(n1, 0)];
            Assert.AreEqual(0, floorSlot.PrimitiveIndex);
            Assert.AreEqual(1.0f, math.length(floorSlot.Normal), 1e-5f, "Saved contact normal must be unit normalized.");
            Assert.AreEqual(0.0f, state.Positions[n1].z, 1e-5f, "Floor static friction should hold Z slip.");

            // Pass 2: 床の sticky 帯内（d ≈ 0.005080 m = margin +0.080 mm、sticky 上限 -0.120 mm で境界余裕あり）に留まり、
            // かつ床の静止摩擦コーン内（|(-0.0005, 0, 0.001)| = 0.00112 <= 0.45*0.004 = 0.0018）を保ったまま
            // 壁 prim 1 側へ貫通（pushX = 0.002）-> 2スロットが独立共存すること
            state.Positions[n1] = new float3(1.003f, 1.00508f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(2, state.BodyContactSlotCounts[n1], "Floor and wall contacts should coexist as 2 independent slots.");

            // Pass 3: 粒子を両接触面から十分離脱（接触消滅）-> 両スロットが削除され、床の Z 摩擦補正 0.001 が解放されること
            state.Positions[n1] = new float3(1.050f, 1.050f, 0.0f);
            BodySdfCollision.Project(state, twoPrimRig, cfg, 0.0f, 1.0f);
            Assert.AreEqual(0, state.BodyContactSlotCounts[n1], "Disappeared contacts must be cleared from slots.");
            Assert.AreEqual(0.001f, state.Positions[n1].z, 1e-5f, "Disappeared floor contact must release its accumulated Z friction.");

            // 3. セグメント中点接触側の sticky 再適用を Node 側スロットと完全分離して検証（§7 残件B Minor）
            SolverConfig midCfg = cfg;
            midCfg.EnableSegmentMidpointSdfProjection = true;
            BodySdfRigPair ridgeRig = BodySdfRigPair.Empty;
            ridgeRig.SmoothMinK = 0.0f;
            // 凸球稜線（頂点 (0, 0, 0.01), 半径 0.05 m）: 中点のみ貫通し、端点 n1/n2 は 11 mm 以上離隔させる
            SdfPrimitivePose ridgePose = new SdfPrimitivePose(new float3(0.0f, -0.05f, 0.01f), quaternion.identity, new float3(0.05f, 0.05f, 0.05f));
            ridgeRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = ridgePose, Curr = ridgePose });

            using var midState = new PonytailState(singleRod, Allocator.Temp);
            midState.InvMasses[midState.GetNodeIndex(0, 1)] = 1.0f;
            midState.InvMasses[midState.GetNodeIndex(0, 2)] = 1.0f;
            midState.PrevPositions[n1] = new float3(0.0f, 0.005f, -0.03f);
            midState.PrevPositions[n2] = new float3(0.0f, 0.005f, 0.05f);
            // 中点 (0.0005, 0.003, 0.01) は d = 0.003 < 0.005（2 mm 貫通）、n1/n2 は d > 0.016 >> 0.0052（Node 接触なし）
            midState.Positions[n1] = new float3(0.0005f, 0.003f, -0.03f);
            midState.Positions[n2] = new float3(0.0005f, 0.003f, 0.05f);
            BodySdfCollision.Project(midState, ridgeRig, midCfg, 0.0f, 1.0f);

            Assert.AreEqual(1, midState.BodyContactSlotCounts[n1], "Only Midpoint slot must exist on n1 (no Node contact).");
            Assert.AreEqual(
                BodyContactKind.Midpoint,
                midState.BodyContactSlots[midState.GetBodyContactSlotIndex(n1, 0)].ContactKind,
                "n1 slot 0 must be Midpoint.");
            Assert.AreEqual(1, midState.BodyContactSlotCounts[n2], "Only Midpoint slot must exist on n2 (no Node contact).");
            Assert.AreEqual(
                BodyContactKind.Midpoint,
                midState.BodyContactSlots[midState.GetBodyContactSlotIndex(n2, 0)].ContactKind,
                "n2 slot 0 must be Midpoint.");

            // 非貫通（中点が表面直上 +0.05 mm）かつ微小接線変位 +0.0002 m で再投影 -> Midpoint sticky 再適用のみで保持されること
            midState.Positions[n1] = new float3(0.0002f, 0.00505f, -0.03f);
            midState.Positions[n2] = new float3(0.0002f, 0.00505f, 0.05f);
            BodySdfCollision.Project(midState, ridgeRig, midCfg, 0.0f, 1.0f);

            Assert.AreEqual(1, midState.BodyContactSlotCounts[n1], "n1 must retain only its Midpoint slot.");
            Assert.AreEqual(BodyContactKind.Midpoint, midState.BodyContactSlots[midState.GetBodyContactSlotIndex(n1, 0)].ContactKind);
            Assert.AreEqual(1, midState.BodyContactSlotCounts[n2], "n2 must retain only its Midpoint slot.");
            Assert.AreEqual(BodyContactKind.Midpoint, midState.BodyContactSlots[midState.GetBodyContactSlotIndex(n2, 0)].ContactKind);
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
                Assert.AreEqual(
                    0.0f,
                    math.distance(pinnedPos, state.Positions[n3]),
                    1e-7f,
                    "Fixed nodeB must not move in any axis.");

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

        [Test]
        public void PonytailSolver_UnresolvableFixedSegmentViolationIsReportedNotMarkedClean()
        {
            // §7 Major C-1 回帰: 両端固定区間の長さ違反は射影が動けない場合でも clean と偽らず残存違反として記録されること
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 2;
            profile.LengthMeters = 0.04f; // l = 0.02 m

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);

            int n0 = solver.State.GetNodeIndex(0, 0);
            int n1 = solver.State.GetNodeIndex(0, 1);
            solver.State.InvMasses[n0] = 0.0f;
            solver.State.InvMasses[n1] = 0.0f;
            float3 stretchedN1 = solver.State.Positions[n0] + new float3(0.0f, 0.0f, 0.04f); // 100% stretch
            solver.State.Positions[n1] = stretchedN1;
            solver.State.PrevPositions[n1] = stretchedN1;

            solver.StepSubsteps(1, config.FixedSubstepDt, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            Assert.IsFalse(solver.LastFinalViolations.AllSatisfied, "Unresolvable fixed-segment violation must not be reported clean.");
            Assert.IsTrue(solver.LastFinalViolations.HasLengthViolation, "HasLengthViolation must be true for stretched fixed segment.");
            Assert.Greater(solver.LastFinalViolations.MaxSegmentLengthRelError, 0.95f);
        }

        [Test]
        public void PonytailSolver_FinalGuardReevaluatesAllFourViolationsAfterLastProjection()
        {
            // §7 Major C-2 / Issue #53 回帰:
            // 最終ガード後に4違反量（長さ・Body 節点＆中点 SDF・動的球・反発）が最終状態から再計測され、
            // LastFinalViolations と独立ヘルパー計測が一致すること
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 6;
            profile.LengthMeters = 0.12f; // l = 0.02 m
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            SolverConfig config = SolverConfig.Default;
            config.EnableSegmentMidpointSdfProjection = true;
            float dt = config.FixedSubstepDt;

            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = spherePose, Curr = spherePose });

            // Sub-case A: 解消可能（2本 + Body SDF + 中点射影 + 動的球）
            TieFrame tieOk = new TieFrame(new float3(0.0f, 1.12f, 0.0f), quaternion.identity);
            Stage2Input stage2 = Stage2Input.Empty;
            stage2.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = new float3(0.0f, 1.12f, 0.06f),
                CurrCenter = new float3(0.0f, 1.12f, 0.06f),
                Radius = 0.02f,
                Friction = 0.30f,
                Active = true
            });

            using (var solver = new PonytailSolver(profile, config, tieOk, Allocator.Temp))
            {
                solver.StepSubsteps(4, dt, TieFramePair.Stationary(tieOk), sphereRig, WindField.Calm, stage2);

                FinalConstraintViolations v = solver.LastFinalViolations;
                Assert.IsTrue(v.AllSatisfied, "Resolvable coexistence case should satisfy all 4 final constraints.");
                Assert.AreEqual(
                    ComputeIndependentMaxSegmentRelError(solver.State),
                    v.MaxSegmentLengthRelError,
                    1.0e-5f);
                Assert.AreEqual(
                    ComputeIndependentMaxBodyNodePen(solver.State, sphereRig, config),
                    v.MaxBodySdfNodePenetration,
                    1.0e-5f);
                Assert.AreEqual(
                    ComputeIndependentMaxBodyMidpointPen(solver.State, sphereRig, config),
                    v.MaxBodySdfMidpointPenetration,
                    1.0e-5f);
                Assert.AreEqual(
                    ComputeIndependentMaxDynamicSpherePen(solver.State, stage2),
                    v.MaxDynamicSpherePenetration,
                    1.0e-5f);
                Assert.AreEqual(
                    RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(solver.State, 2),
                    v.MaxRepulsionOverlapRatio,
                    1.0e-5f);
            }

            // Sub-case B: 解消不能（固定根元を球内部深くへ埋没、節点＋中点 SDF とも独立比較）
            TieFrame tieBuried = new TieFrame(new float3(0.0f, 1.05f, 0.0f), quaternion.identity);
            using (var buriedSolver = new PonytailSolver(profile, config, tieBuried, Allocator.Temp))
            {
                buriedSolver.StepSubsteps(1, dt, TieFramePair.Stationary(tieBuried), sphereRig, WindField.Calm, Stage2Input.Empty);

                FinalConstraintViolations v = buriedSolver.LastFinalViolations;
                float directNodePen = ComputeIndependentMaxBodyNodePen(buriedSolver.State, sphereRig, config);
                float directMidPen = ComputeIndependentMaxBodyMidpointPen(buriedSolver.State, sphereRig, config);
                float directSegErr = ComputeIndependentMaxSegmentRelError(buriedSolver.State);

                Assert.IsFalse(v.AllSatisfied, "Deeply buried fixed root cannot satisfy both SDF and length simultaneously.");
                Assert.IsTrue(v.HasBodySdfViolation || v.HasLengthViolation);
                Assert.AreEqual(directNodePen, v.MaxBodySdfNodePenetration, 1.0e-5f);
                Assert.AreEqual(directMidPen, v.MaxBodySdfMidpointPenetration, 1.0e-5f);
                Assert.AreEqual(directSegErr, v.MaxSegmentLengthRelError, 1.0e-5f);
            }
        }

        [Test]
        public void ProjectDistanceStrictRootToTip_FixedNodeBSubchainPreservesClosingSegmentLength()
        {
            // §7 Major C-3 回帰: 固定 nodeB 区間を含むサブチェーンで終端区間長が壊れないこと
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 3;
            profile.LengthMeters = 0.06f; // l = 0.02 m

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);

            // Sub-case A: K = 3, 近伸張 D = 0.058 (< 3 * 0.02 = 0.06)
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                state.ResetPose(tie);
                int n3 = state.GetNodeIndex(0, 3);
                state.InvMasses[n3] = 0.0f;
                float3 pinnedPos = new float3(0.0f, 1.5f, 0.058f);
                state.Positions[n3] = pinnedPos;
                state.Positions[state.GetNodeIndex(0, 1)] = new float3(0.02f, 1.5f, 0.015f);
                state.Positions[state.GetNodeIndex(0, 2)] = new float3(-0.02f, 1.5f, 0.045f);

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    state,
                    0,
                    BodySdfRigPair.Empty,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult result);

                Assert.IsTrue(result.LengthSatisfied, $"Near-taut K=3 subchain must converge (maxSegRelErr={result.MaxSegmentRelError:F6}).");
                Assert.Less(result.MaxSegmentRelError, 1.0e-4f);
                Assert.AreEqual(0.0f, math.distance(pinnedPos, state.Positions[n3]), 1e-7f, "Fixed nodeB must not move in any axis.");
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    float dist = math.distance(state.Positions[j], state.Positions[j + 1]);
                    Assert.AreEqual(state.SegmentLength, dist, 1.0e-4f, $"Segment {j} length broken.");
                }
            }

            // Sub-case B: K = 2, 共線初期配置 (0, 1.5, 0) - (0, 1.5, 0.015) - (0, 1.5, 0.03)
            HairProfile profile2 = profile;
            profile2.SegmentsPerRod = 2;
            profile2.LengthMeters = 0.04f; // l = 0.02 m
            using (var state2 = new PonytailState(profile2, Allocator.Temp))
            {
                state2.ResetPose(tie);
                int n2 = state2.GetNodeIndex(0, 2);
                state2.InvMasses[n2] = 0.0f;
                float3 pinnedPos2 = new float3(0.0f, 1.5f, 0.03f);
                state2.Positions[n2] = pinnedPos2;
                state2.Positions[state2.GetNodeIndex(0, 1)] = new float3(0.0f, 1.5f, 0.015f);

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    state2,
                    0,
                    BodySdfRigPair.Empty,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult result2);

                Assert.IsTrue(result2.LengthSatisfied, "Collinear K=2 subchain must solve exactly via circle intersection.");
                Assert.AreEqual(0.0f, math.distance(pinnedPos2, state2.Positions[n2]), 1e-7f);
                Assert.AreEqual(0.02f, math.distance(state2.Positions[0], state2.Positions[1]), 1.0e-4f);
                Assert.AreEqual(0.02f, math.distance(state2.Positions[1], state2.Positions[2]), 1.0e-4f);
            }

            // Sub-case C: 到達不能な固定 nodeB (D = 0.08 > 2 * 0.02 = 0.04)
            using (var unreachable = new PonytailState(profile2, Allocator.Temp))
            {
                unreachable.ResetPose(tie);
                int n2 = unreachable.GetNodeIndex(0, 2);
                unreachable.InvMasses[n2] = 0.0f;
                unreachable.Positions[n2] = new float3(0.0f, 1.5f, 0.08f);

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    unreachable,
                    0,
                    BodySdfRigPair.Empty,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult result3);

                Assert.IsFalse(result3.LengthSatisfied, "Unreachable fixed nodeB must report LengthSatisfied == false.");
                Assert.Greater(result3.MaxSegmentRelError, 0.5f);
            }
        }

        [Test]
        public void PonytailSolver_Step45ChecksNodeSdfWithoutMidpointAndRepulsionWithoutBodyOnPassZero()
        {
            // §7 Major C-4 回帰:
            // Sub-case A: EnableSegmentMidpointSdfProjection = false でも pass 0 で節点 SDF 違反を検証すること
            HairProfile singleProfile = HairProfile.Default;
            singleProfile.RodCount = 1;
            singleProfile.SegmentsPerRod = 4;
            singleProfile.LengthMeters = 0.08f; // l = 0.02 m
            singleProfile.RootRadiusMeters = 0.005f;
            singleProfile.MidRadiusMeters = 0.005f;
            singleProfile.TipRadiusMeters = 0.005f;

            SolverConfig noMidCfg = SolverConfig.Default;
            noMidCfg.EnableSegmentMidpointSdfProjection = false;
            noMidCfg.ConstraintIterations = 1;

            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = spherePose, Curr = spherePose });

            TieFrame tieA = new TieFrame(new float3(0.0f, 1.11f, 0.0f), quaternion.identity);
            using (var solverA = new PonytailSolver(singleProfile, noMidCfg, tieA, Allocator.Temp))
            {
                // 自由節点を球内部へ配置
                for (int i = 1; i < solverA.State.NodesPerRod; i++)
                {
                    solverA.State.Positions[i] = new float3(0.0f, 1.04f, i * 0.02f);
                    solverA.State.PrevPositions[i] = solverA.State.Positions[i];
                }

                solverA.StepSubsteps(1, noMidCfg.FixedSubstepDt, TieFramePair.Stationary(tieA), sphereRig, WindField.Calm, Stage2Input.Empty);

                float directNodePen = ComputeIndependentMaxBodyNodePen(solverA.State, sphereRig, noMidCfg);
                Assert.LessOrEqual(solverA.LastFinalViolations.MaxBodySdfNodePenetration, 5.0e-4f);
                Assert.IsFalse(solverA.LastFinalViolations.HasBodySdfViolation);
                Assert.AreEqual(directNodePen, solverA.LastFinalViolations.MaxBodySdfNodePenetration, 1.0e-5f);
            }

            // Sub-case B: body/dynamic 無しでも pass 0 でロッド間反発を実測・記録すること
            HairProfile bundleProfile = HairProfile.Default;
            bundleProfile.RodCount = 4;
            bundleProfile.SegmentsPerRod = 6;
            bundleProfile.LengthMeters = 0.12f;
            bundleProfile.TieDiskRadiusMeters = 0.002f;

            SolverConfig repCfg = SolverConfig.Default;
            repCfg.ConstraintIterations = 1;

            TieFrame tieB = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using (var solverB = new PonytailSolver(bundleProfile, repCfg, tieB, Allocator.Temp))
            {
                for (int r = 0; r < solverB.State.RodCount; r++)
                {
                    for (int i = 2; i < solverB.State.NodesPerRod; i++)
                    {
                        int idx = solverB.State.GetNodeIndex(r, i);
                        float3 overlapping = tieB.Position + new float3(r * 0.0005f, 0.0f, i * solverB.State.SegmentLength);
                        solverB.State.Positions[idx] = overlapping;
                        solverB.State.PrevPositions[idx] = overlapping;
                    }
                }

                solverB.StepSubsteps(1, repCfg.FixedSubstepDt, TieFramePair.Stationary(tieB), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                float directOverlap = RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(solverB.State, minLocalNodeIndex: 2);
                Assert.Greater(directOverlap, 0.0f, "Overlapping 4-rod fixture should yield measurable repulsion ratio.");
                Assert.AreEqual(directOverlap, solverB.LastFinalViolations.MaxRepulsionOverlapRatio, 1.0e-6f);
                Assert.AreEqual(directOverlap > 0.45f, solverB.LastFinalViolations.HasRepulsionViolation);
            }
        }

        [Test]
        public void ProjectDistanceStrictRootToTip_RigidLiftRepropagatesAndReportsInfeasibleFixedAnchorSdf()
        {
            // §7 Major C-5 回帰: rigidLift 時の前区間再伝播と、固定アンカー埋没時の残存 SDF 違反報告
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 3;
            profile.LengthMeters = 0.06f; // l = 0.02 m
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = spherePose, Curr = spherePose });

            TieFrame buriedTie = new TieFrame(new float3(0.0f, 1.05f, 0.0f), quaternion.identity);

            // Sub-case A: node 0 も可動なら rigidLift が前区間へ再伝播し、長さ・SDF 両立すること
            using (var freeState = new PonytailState(profile, Allocator.Temp))
            {
                freeState.ResetPose(buriedTie);
                freeState.InvMasses[0] = 1.0f;
                for (int i = 0; i < freeState.NodesPerRod; i++)
                {
                    freeState.Positions[i] = new float3(0.0f, 1.04f, i * 0.02f);
                }

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    freeState,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult freeResult);

                Assert.IsTrue(freeResult.LengthSatisfied, $"Free-root rigidLift must keep exact lengths (maxSegRelErr={freeResult.MaxSegmentRelError:F6}).");
                Assert.IsTrue(freeResult.SdfSatisfied, $"Free-root rigidLift must resolve SDF penetration (maxPen={freeResult.MaxResidualSdfPenetration:F5}).");
                for (int j = 0; j < freeState.SegmentsPerRod; j++)
                {
                    Assert.AreEqual(freeState.SegmentLength, math.distance(freeState.Positions[j], freeState.Positions[j + 1]), 1.0e-4f);
                }

                for (int i = 0; i < freeState.NodesPerRod; i++)
                {
                    float d = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, freeState.Positions[i]);
                    Assert.GreaterOrEqual(d, freeState.CollisionRadii[i] - 1.0e-4f);
                }
            }

            // Sub-case B: node 0 が固定で深く埋没 -> 長さは保ちつつ残存 SDF 違反を隠さず報告すること
            using (var fixedRootState = new PonytailState(profile, Allocator.Temp))
            {
                fixedRootState.ResetPose(buriedTie);
                for (int i = 1; i < fixedRootState.NodesPerRod; i++)
                {
                    fixedRootState.Positions[i] = new float3(0.0f, 1.05f, i * 0.02f);
                }

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    fixedRootState,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult fixedRootResult);

                Assert.IsTrue(fixedRootResult.LengthSatisfied, "Fixed buried root must not leave segment 0 stretched by un-repropagated rigidLift.");
                Assert.IsFalse(fixedRootResult.SdfSatisfied, "Fixed buried root must report residual SDF violation.");
                Assert.Greater(fixedRootResult.MaxResidualSdfPenetration, 0.02f);
            }

            // Sub-case C: 固定 nodeB が球中心 (0, 1.0, 0) かつ固定 node 0 も球内 (0, 1.03, 0)（距離 0.03 <= 0.06 で到達可能）
            // -> 可動節点 n1/n2 の到達可能領域全体が球 (R=0.10) 内部のため非貫通不可を報告
            using (var fixedCenterState = new PonytailState(profile, Allocator.Temp))
            {
                fixedCenterState.ResetPose(new TieFrame(new float3(0.0f, 1.03f, 0.0f), quaternion.identity));
                int n3 = fixedCenterState.GetNodeIndex(0, 3);
                fixedCenterState.InvMasses[n3] = 0.0f;
                fixedCenterState.Positions[n3] = new float3(0.0f, 1.0f, 0.0f);

                CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                    fixedCenterState,
                    0,
                    sphereRig,
                    SolverConfig.Default,
                    0.0f,
                    1.0f,
                    out StrictDistanceProjectionResult fixedCenterResult);

                Assert.IsFalse(fixedCenterResult.SdfSatisfied, "Sphere entirely inside SDF around fixed nodeB must not claim SdfSatisfied.");
                Assert.IsFalse(fixedCenterResult.IsFullySatisfied);
                Assert.Greater(fixedCenterResult.MaxResidualSdfPenetration, 0.03f);
            }
        }

        [Test]
        public void PonytailSolver_Step45StrictDistancePolishUsesSplitImpulseWithoutVelocityCatapult()
        {
            // 自由落下（StiffnessScale = 0.3, 初期静止 y = 1.50 m）で Step 4.5 の厳格距離射影が
            // 速度カタパルト（エネルギー注入）を起こして毛先を結び目より上方へ跳ね上げないことを検証する
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f;
            profile.TotalMassKg = 0.090f;
            profile.StiffnessScale = 0.3f;

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            // Phase 1: サイクル1既定条件（20節・ConstraintIterations=2）の自由落下安定性＋速度スパイク検証
            using (var solver = new PonytailSolver(profile, config, tie, Allocator.Temp))
            {
                int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

                float maxTipY = float.NegativeInfinity;
                float3 prevTipVel = float3.zero;
                float maxSingleSubstepUpwardVelJump = 0.0f;
                float maxSingleSubstepTipVelJump = 0.0f;
                for (int k = 0; k < 1440; k++)
                {
                    solver.StepSubsteps(1, config.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                    maxTipY = math.max(maxTipY, solver.State.Positions[tipIdx].y);

                    float3 currTipVel = solver.State.Velocities[tipIdx];
                    maxSingleSubstepUpwardVelJump = math.max(maxSingleSubstepUpwardVelJump, currTipVel.y - prevTipVel.y);
                    maxSingleSubstepTipVelJump = math.max(maxSingleSubstepTipVelJump, math.length(currTipVel - prevTipVel));
                    prevTipVel = currTipVel;
                }

                float finalTipY = solver.State.Positions[tipIdx].y;
                float finalLenErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters);

                Assert.Less(maxSingleSubstepUpwardVelJump, 0.35f, $"Single-substep upward tip velocity jump must not exhibit a catapult spike (maxUpJump={maxSingleSubstepUpwardVelJump:F4} m/s).");
                Assert.Less(maxSingleSubstepTipVelJump, 0.60f, $"Single-substep tip velocity jump must not exhibit a catapult spike (maxJump={maxSingleSubstepTipVelJump:F4} m/s).");
                Assert.LessOrEqual(maxTipY, tie.Position.y + 0.005f, $"Passive gravity drop must never catapult tip above tie root (maxTipY={maxTipY:F5}).");
                Assert.Less(finalTipY, 1.25f, $"Soft rod should settle below y=1.25 m (finalTipY={finalTipY:F5}).");
                Assert.Less(finalLenErr, 0.005f, $"Final relative length error exceeded 0.5%: {finalLenErr:P3}.");
            }

            // Phase 2: 32節・ConstraintIterations=1 で重力下のみでも Step 4.5 厳格距離射影が実発火する条件で、
            // 速度スパイク・カタパルトが発生しないことを直接検証する
            HairProfile longChain = profile;
            longChain.SegmentsPerRod = 32;
            SolverConfig singleIterConfig = config;
            singleIterConfig.ConstraintIterations = 1;

            using (var solver2 = new PonytailSolver(longChain, singleIterConfig, tie, Allocator.Temp))
            {
                int tipIdx2 = solver2.State.GetNodeIndex(0, longChain.SegmentsPerRod);

                float maxTipY2 = float.NegativeInfinity;
                float3 prevTipVel2 = float3.zero;
                float maxSingleSubstepUpwardVelJump2 = 0.0f;
                float maxSingleSubstepTipVelJump2 = 0.0f;
                int strictPolishFireSubsteps = 0;

                // O(N) 三重対角直接法は自由落下のみでは伸びを残さないため、初回サブステップ（k == 0）のみ根元隣接節点（node 1）へ
                // 横方向（+X）の微小 SDF 外乱を与え、seg 0 を Step 4.5 発火閾値（StrictPolishSegmentTriggerRelError = 5.0%）超の
                // +7.1% 伸長させて厳格距離射影を確実に発火させる（k >= 1 は BodySdfRigPair.Empty で純粋自由落下を計測）。
                const float triggerEllipsoidRadiusMeters = 0.020f;
                const float strictSegmentTriggerRelThreshold = 0.050f;
                const float triggerStretchMarginRatio = 0.021f; // 目標 seg 0 伸長比 = 5.0% + 2.1% = 7.1%
                float segLen2 = longChain.LengthMeters / longChain.SegmentsPerRod;
                float targetStretchFactor = 1.0f + strictSegmentTriggerRelThreshold + triggerStretchMarginRatio;
                float requiredLateralPushMeters = segLen2 * math.sqrt(targetStretchFactor * targetStretchFactor - 1.0f);
                int node1Idx = solver2.State.GetNodeIndex(0, 1);
                float node1ContactMargin = solver2.State.CollisionRadii[node1Idx] + singleIterConfig.BodySurfaceClearanceMeters;
                float triggerOffsetX = -(triggerEllipsoidRadiusMeters + node1ContactMargin - requiredLateralPushMeters);

                BodySdfRigPair triggerRig = BodySdfRigPair.Empty;
                triggerRig.SmoothMinK = 0.0f;
                SdfPrimitivePose triggerPose = new SdfPrimitivePose(
                    tie.Position + new float3(triggerOffsetX, 0.0f, segLen2),
                    quaternion.identity,
                    new float3(triggerEllipsoidRadiusMeters, triggerEllipsoidRadiusMeters, triggerEllipsoidRadiusMeters));
                triggerRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = triggerPose, Curr = triggerPose });

                // トリガー球は根元隣接 node 1 専用であり、毛先（tipIdx2）とは十分離隔していて直接衝突しないことを事前確認
                float tipToTriggerDist = math.distance(solver2.State.Positions[tipIdx2], triggerPose.Position);
                Assert.Greater(
                    tipToTriggerDist,
                    triggerEllipsoidRadiusMeters + solver2.State.CollisionRadii[tipIdx2] + 0.10f,
                    "Trigger SDF must remain isolated at root-adjacent node 1 without touching tip node.");

                for (int k = 0; k < 1440; k++)
                {
                    BodySdfRigPair substepRig = k == 0 ? triggerRig : BodySdfRigPair.Empty;
                    solver2.StepSubsteps(1, singleIterConfig.FixedSubstepDt, stationary, substepRig, WindField.Calm, Stage2Input.Empty);
                    Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver2.State));
                    maxTipY2 = math.max(maxTipY2, solver2.State.Positions[tipIdx2].y);

                    float3 currTipVel2 = solver2.State.Velocities[tipIdx2];
                    if (k == 0)
                    {
                        // トリガーサブステップ（k == 0）は外乱衝突による初期速度ベースライン分離のため、
                        // 毛先への Split-Impulse 発火時カタパルト不在を個別検証した上で prevTipVel2 をリセットして本測定（k >= 1）を開始する
                        Assert.Less(currTipVel2.y, 0.35f, $"Trigger substep (k=0) must not catapult tip upward via Step 4.5 (vy={currTipVel2.y:F4} m/s).");
                        Assert.Less(math.length(currTipVel2), 0.60f, $"Trigger substep (k=0) must not inject a tip velocity spike via Step 4.5 (|v|={math.length(currTipVel2):F4} m/s).");
                        prevTipVel2 = currTipVel2;
                    }
                    else
                    {
                        maxSingleSubstepUpwardVelJump2 = math.max(maxSingleSubstepUpwardVelJump2, currTipVel2.y - prevTipVel2.y);
                        maxSingleSubstepTipVelJump2 = math.max(maxSingleSubstepTipVelJump2, math.length(currTipVel2 - prevTipVel2));
                        prevTipVel2 = currTipVel2;
                    }

                    for (int i = 1; i < solver2.State.NodesPerRod; i++)
                    {
                        int idx = solver2.State.GetNodeIndex(0, i);
                        if (math.lengthsq(solver2.State.StrictDistancePositionDeltas[idx]) > 1.0e-12f)
                        {
                            strictPolishFireSubsteps++;
                            break;
                        }
                    }
                }

                float finalTipY2 = solver2.State.Positions[tipIdx2].y;
                float finalLenErr2 = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver2.State, longChain.LengthMeters);

                Assert.Greater(strictPolishFireSubsteps, 0, "Phase 2 (32-seg, 1-iter passive drop): Step 4.5 strict distance polish must actually fire.");
                Assert.Less(maxSingleSubstepUpwardVelJump2, 0.35f, $"Phase 2 single-substep upward tip velocity jump must not exhibit a catapult spike (maxUpJump={maxSingleSubstepUpwardVelJump2:F4} m/s).");
                Assert.Less(maxSingleSubstepTipVelJump2, 0.60f, $"Phase 2 single-substep tip velocity jump must not exhibit a catapult spike (maxJump={maxSingleSubstepTipVelJump2:F4} m/s).");
                Assert.LessOrEqual(maxTipY2, tie.Position.y + 0.005f, $"Phase 2 passive gravity drop must never catapult tip above tie root (maxTipY={maxTipY2:F5}).");
                Assert.Less(finalTipY2, 1.25f, $"Phase 2 soft rod should settle below y=1.25 m (finalTipY={finalTipY2:F5}).");
                Assert.Less(finalLenErr2, 0.005f, $"Phase 2 final relative length error exceeded 0.5%: {finalLenErr2:P3}.");
            }
        }

        [Test]
        public void PonytailSolver_Step45SplitImpulsePreservesZeroVelocityUnderBodyStaticFriction()
        {
            // Step 4.5 の厳格距離射影は呼び出しごとに PrevPositions へ即時 Split-Impulse 分離されるため、
            // 厳格射影による移動を静止摩擦が接線滑りと誤認して引き戻すことも偽の逆向き滑り速度を注入することもない
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            profile.LengthMeters = 0.08f; // l = 0.02 m
            profile.RootRadiusMeters = 0.008f;
            profile.MidRadiusMeters = 0.008f;
            profile.TipRadiusMeters = 0.008f;

            SolverConfig config = SolverConfig.Default;
            config.ConstraintIterations = 1;
            config.Gravity = float3.zero;
            config.BodyStaticFriction = 1.0f;
            config.BodyDynamicFriction = 0.5f;

            // Z 軸方向へ平坦（半径 10 m）な水平床楕円球（頂点 y = 1.500 m, 法線 +Y）
            // Step 4 で自由粒子 1..4 が y = 1.508 m へ押し出されて seg 0 が +7.7% (> 5%) 伸長し、
            // Step 4.5 の厳格距離射影 (-Z 1.67 mm) と静止摩擦評価が確実に発動する幾何
            BodySdfRigPair floorRig = BodySdfRigPair.Empty;
            floorRig.SmoothMinK = 0.0f;
            SdfPrimitivePose floorPose = new SdfPrimitivePose(new float3(0.0f, 0.500f, 0.0f), quaternion.identity, new float3(1.0f, 1.0f, 10.0f));
            floorRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });

            TieFrame tie = new TieFrame(new float3(0.0f, 1.500f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);

            solver.StepSubsteps(1, config.FixedSubstepDt, TieFramePair.Stationary(tie), floorRig, WindField.Calm, Stage2Input.Empty);

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            float maxStrictDeltaZ = 0.0f;
            for (int i = 1; i <= 4; i++)
            {
                int idx = solver.State.GetNodeIndex(0, i);
                maxStrictDeltaZ = math.max(maxStrictDeltaZ, math.abs(solver.State.StrictDistancePositionDeltas[idx].z));
                float3 vel = solver.State.Velocities[idx];
                Assert.Less(
                    math.abs(vel.z),
                    0.05f,
                    $"Node {i}: static friction + split-impulse must not inject a phantom catapult or slip velocity along Z (vz={vel.z:F4} m/s).");
            }

            Assert.Greater(maxStrictDeltaZ, 1.0e-3f, $"Step 4.5 strict distance polish must genuinely fire along Z (maxStrictDeltaZ={maxStrictDeltaZ:F6} m).");
            Assert.IsTrue(solver.LastFinalViolations.AllSatisfied, "Strict polish and body SDF static friction must coexist cleanly in the final state.");
        }

        [Test]
        public void PonytailSolver_Step45SplitImpulseExcludesExactStrictDeltaUnderOpposingNonStrictCorrection()
        {
            // §7 Major 回帰（反例1・反例2）:
            // Step 4.5 内で厳格距離射影後に逆向きの非厳格補正（動的球）がインターリーブし、
            //   反例1: 0 < dot(d45, strictDir) < strictLen
            //   反例2: dot(d45, strictDir) < 0
            // となる場合でも、厳格射影分 dStrict のみが正確に速度算出から除外され、非厳格補正分は完全に保持されることを検証する。
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 2;
            profile.LengthMeters = 0.05f; // l = 0.025 m
            profile.RootRadiusMeters = 0.004f;
            profile.MidRadiusMeters = 0.004f;
            profile.TipRadiusMeters = 0.004f;
            profile.StiffnessScale = 0.0f;

            SolverConfig config = SolverConfig.Default;
            config.ConstraintIterations = 1;
            config.Gravity = float3.zero;
            config.DragLinearNormal = 0.0f;
            config.DragLinearTangent = 0.0f;
            config.DragQuadNormal = 0.0f;
            config.DragQuadTangent = 0.0f;
            config.BodyStaticFriction = 0.0f;
            config.BodyDynamicFriction = 0.0f;
            config.EnableSegmentMidpointSdfProjection = false;

            float dt = config.FixedSubstepDt;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.500f, 0.0f), quaternion.identity);

            float3 x0Node0 = new float3(0.000f, 1.500f, 0.000f);
            float3 x0Node1 = new float3(0.000f, 1.500f, 0.025f);
            float3 x0Node2 = new float3(0.025f, 1.500f, 0.025f);
            // Step 4 終了時点（床 +Y 押し出し y = 1.518, 壁は node 1 のみ接触）の node 2 位置
            float3 x4Node2 = new float3(0.025f, 1.518f, 0.025f);

            BodySdfRigPair bodyRig = BodySdfRigPair.Empty;
            bodyRig.SmoothMinK = 0.0f;
            SdfPrimitivePose floorPose = new SdfPrimitivePose(
                new float3(0.0f, 0.514f, 0.0f),
                quaternion.identity,
                new float3(10.0f, 1.0f, 10.0f));
            SdfPrimitivePose wallPose = new SdfPrimitivePose(
                new float3(-0.100f, 1.518f, 0.025f),
                quaternion.identity,
                new float3(0.102f, 0.102f, 0.102f));
            bodyRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = floorPose, Curr = floorPose });
            bodyRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = wallPose, Curr = wallPose });

            (string label, float3 center, float radius, bool expectNegativeProj)[] cases =
            {
                ("Counterexample1_PartialCancel", new float3(0.030f, 1.518f, 0.029f), 0.008f, false),
                ("Counterexample2_OvershootNegative", new float3(0.027f, 1.518f, 0.030f), 0.013f, true)
            };

            foreach (var tc in cases)
            {
                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = tc.center,
                    CurrCenter = tc.center,
                    Radius = tc.radius,
                    Friction = 0.0f,
                    Active = true
                });

                using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
                int n0 = solver.State.GetNodeIndex(0, 0);
                int n1 = solver.State.GetNodeIndex(0, 1);
                int n2 = solver.State.GetNodeIndex(0, 2);

                solver.State.Positions[n0] = x0Node0;
                solver.State.PrevPositions[n0] = x0Node0;
                solver.State.Positions[n1] = x0Node1;
                solver.State.PrevPositions[n1] = x0Node1;
                solver.State.Positions[n2] = x0Node2;
                solver.State.PrevPositions[n2] = x0Node2;

                quaternion q0 = quaternion.identity;
                quaternion q1 = quaternion.LookRotationSafe(new float3(1.0f, 0.0f, 0.0f), new float3(0.0f, 1.0f, 0.0f));
                solver.State.Orientations[0] = q0;
                solver.State.PrevOrientations[0] = q0;
                solver.State.Orientations[1] = q1;
                solver.State.PrevOrientations[1] = q1;

                solver.StepSubsteps(1, dt, TieFramePair.Stationary(tie), bodyRig, WindField.Calm, stage2);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State), $"{tc.label}: non-finite state.");
                Assert.IsTrue(solver.LastFinalViolations.AllSatisfied, $"{tc.label}: final violations must all be satisfied.");

                float3 dStrict = solver.State.StrictDistancePositionDeltas[n2];
                float strictLen = math.length(dStrict);
                Assert.Greater(strictLen, 5.0e-4f, $"{tc.label}: strict polish must meaningfully displace node 2 (strictLen={strictLen:F6}).");
                float3 strictDir = dStrict / strictLen;

                float3 d45 = solver.State.Positions[n2] - x4Node2;
                float proj = math.dot(d45, strictDir);
                if (tc.expectNegativeProj)
                {
                    Assert.Less(
                        proj,
                        -2.0e-4f,
                        $"{tc.label}: opposing non-strict correction must overtake dStrict (proj={proj:F6}, strictLen={strictLen:F6}).");
                }
                else
                {
                    Assert.Greater(
                        proj,
                        2.0e-4f,
                        $"{tc.label}: net Step 4.5 projection must stay positive (proj={proj:F6}, strictLen={strictLen:F6}).");
                    Assert.Less(
                        proj,
                        strictLen - 2.0e-4f,
                        $"{tc.label}: opposing non-strict correction must partially cancel dStrict (proj={proj:F6}, strictLen={strictLen:F6}).");
                }

                float3 expectedVel = ((solver.State.Positions[n2] - x0Node2) - dStrict) / dt;
                float velError = math.distance(solver.State.Velocities[n2], expectedVel);
                Assert.Less(
                    velError,
                    1.0e-3f,
                    $"{tc.label}: velocity must exclude exact dStrict and preserve non-strict correction (vel={solver.State.Velocities[n2]}, expected={expectedVel}, err={velError:F6}).");
            }
        }

        private static float ComputeIndependentMaxSegmentRelError(PonytailState state)
        {
            float segLen = state.SegmentLength;
            float maxErr = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int idxA = state.GetNodeIndex(r, j);
                    int idxB = idxA + 1;
                    float dist = math.distance(state.Positions[idxA], state.Positions[idxB]);
                    maxErr = math.max(maxErr, math.abs(dist - segLen) / segLen);
                }
            }

            return maxErr;
        }

        private static float ComputeIndependentMaxBodyNodePen(PonytailState state, in BodySdfRigPair rig, in SolverConfig config)
        {
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float maxPen = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float d = BodySdfEvaluator.EvaluateDistance(rig, 1.0f, state.Positions[idx]);
                    maxPen = math.max(maxPen, (state.CollisionRadii[idx] + clearance) - d);
                }
            }

            return maxPen;
        }

        private static float ComputeIndependentMaxBodyMidpointPen(PonytailState state, in BodySdfRigPair rig, in SolverConfig config)
        {
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float maxPen = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 0; i < state.SegmentsPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(r, i);
                    int idxB = idxA + 1;
                    if (state.InvMasses[idxA] + state.InvMasses[idxB] <= 0.0f)
                    {
                        continue;
                    }

                    float3 mid = 0.5f * (state.Positions[idxA] + state.Positions[idxB]);
                    float midMargin = 0.5f * (state.CollisionRadii[idxA] + state.CollisionRadii[idxB]) + clearance;
                    float dMid = BodySdfEvaluator.EvaluateDistance(rig, 1.0f, mid);
                    maxPen = math.max(maxPen, midMargin - dMid);
                }
            }

            return maxPen;
        }

        private static float ComputeIndependentMaxDynamicSpherePen(PonytailState state, in Stage2Input stage2Input)
        {
            double maxPen = 0.0;
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphere(s);
                if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                double3 centerD = (double3)sphere.EvaluateCenter(1.0f);
                if (!math.all(math.isfinite(centerD)))
                {
                    continue;
                }

                double sphereRadiusD = sphere.Radius;
                for (int r = 0; r < state.RodCount; r++)
                {
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        int idx = state.GetNodeIndex(r, i);
                        if (state.InvMasses[idx] <= 0.0f)
                        {
                            continue;
                        }

                        double dist = math.length((double3)state.Positions[idx] - centerD);
                        if (!math.isfinite(dist))
                        {
                            return float.PositiveInfinity;
                        }

                        maxPen = math.max(maxPen, (sphereRadiusD + (double)state.CollisionRadii[idx]) - dist);
                    }

                    for (int i = 0; i < state.SegmentsPerRod; i++)
                    {
                        int idxA = state.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        double wA = state.InvMasses[idxA];
                        double wB = state.InvMasses[idxB];
                        if (wA + wB <= 0.0)
                        {
                            continue;
                        }

                        double3 xA = (double3)state.Positions[idxA];
                        double3 xB = (double3)state.Positions[idxB];
                        double3 seg = xB - xA;
                        double segLenSq = math.lengthsq(seg);
                        double t = segLenSq > 1.0e-12
                            ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                            : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                        double b0 = 1.0 - t;
                        double3 closest = b0 * xA + t * xB;
                        double segRadius = b0 * (double)state.CollisionRadii[idxA] + t * (double)state.CollisionRadii[idxB];
                        double dist = math.length(closest - centerD);
                        if (!math.isfinite(dist))
                        {
                            return float.PositiveInfinity;
                        }

                        maxPen = math.max(maxPen, (sphereRadiusD + segRadius) - dist);
                    }
                }
            }

            return (float)maxPen;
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

        [Test]
        public void MeasureFinalViolations_DynamicSphereSinglePinnedSegment0_MatchesIndependentInManagedAndBurst()
        {
            // Issue #67 / PR #51 §7 Minor 回帰:
            // 片側固定区間（seg 0: wA == 0, wB > 0）にのみ動的球が接触する場合でも、
            // MeasureFinalViolations（Managed / BurstJob）が Stage2Constraints.ProjectDynamicSpheres と同一スコープ（wA + wB > 0）で計測すること。
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            profile.LengthMeters = 0.20f; // l = 0.05 m
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            // Sub-case A: 解消可能な seg 0 中央付近接触（全自由節点は球外）
            float3 centerA = new float3(0.008f, 1.5f, 0.025f);
            float radiusA = 0.012f;
            Stage2Input stage2A = Stage2Input.Empty;
            stage2A.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = centerA,
                CurrCenter = centerA,
                Radius = radiusA,
                Friction = 0.0f,
                Active = true
            });

            using (var managedA = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.Managed))
            using (var burstA = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.BurstJob))
            {
                for (int i = 1; i < managedA.State.NodesPerRod; i++)
                {
                    float minDist = radiusA + managedA.State.CollisionRadii[i];
                    Assert.Greater(math.distance(managedA.State.Positions[i], centerA), minDist, $"Sub-case A pre-step node {i} must be outside dynamic sphere.");
                }

                float prePenA = ComputeIndependentMaxDynamicSpherePen(managedA.State, stage2A);
                Assert.Greater(prePenA, 5.0e-3f, "Sub-case A must start with real seg 0 dynamic sphere penetration.");

                managedA.StepSubsteps(2, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, stage2A);
                burstA.StepSubsteps(2, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, stage2A);

                Assert.IsTrue(managedA.LastFinalViolations.AllSatisfied, "Sub-case A Managed must satisfy all final constraints.");
                Assert.IsTrue(burstA.LastFinalViolations.AllSatisfied, "Sub-case A BurstJob must satisfy all final constraints.");
                Assert.AreEqual(
                    ComputeIndependentMaxDynamicSpherePen(managedA.State, stage2A),
                    managedA.LastFinalViolations.MaxDynamicSpherePenetration,
                    1.0e-5f);
                Assert.AreEqual(
                    ComputeIndependentMaxDynamicSpherePen(burstA.State, stage2A),
                    burstA.LastFinalViolations.MaxDynamicSpherePenetration,
                    1.0e-5f);
                Assert.AreEqual(
                    managedA.LastFinalViolations.MaxDynamicSpherePenetration,
                    burstA.LastFinalViolations.MaxDynamicSpherePenetration,
                    1.0e-5f);
            }

            // Sub-case B: 解消不能な固定根元近傍 seg 0 接触（全自由節点は球外のまま貫通が残留）
            float3 centerB = new float3(0.0f, 1.5f, 0.002f);
            float radiusB = 0.015f;
            Stage2Input stage2B = Stage2Input.Empty;
            stage2B.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = centerB,
                CurrCenter = centerB,
                Radius = radiusB,
                Friction = 0.0f,
                Active = true
            });

            using (var managedB = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.Managed))
            using (var burstB = new PonytailSolver(profile, config, tie, Allocator.Persistent, SolverExecutionMode.BurstJob))
            {
                managedB.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, stage2B);
                burstB.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, stage2B);

                for (int i = 1; i < managedB.State.NodesPerRod; i++)
                {
                    float minDist = radiusB + managedB.State.CollisionRadii[i];
                    Assert.Greater(math.distance(managedB.State.Positions[i], centerB), minDist, $"Sub-case B Managed free node {i} must stay outside dynamic sphere.");
                    Assert.Greater(math.distance(burstB.State.Positions[i], centerB), minDist, $"Sub-case B BurstJob free node {i} must stay outside dynamic sphere.");
                }

                float directPenM = ComputeIndependentMaxDynamicSpherePen(managedB.State, stage2B);
                float directPenB = ComputeIndependentMaxDynamicSpherePen(burstB.State, stage2B);

                Assert.IsFalse(managedB.LastFinalViolations.AllSatisfied, "Sub-case B Managed must detect unresolvable seg 0 dynamic sphere penetration.");
                Assert.IsTrue(managedB.LastFinalViolations.HasDynamicSphereViolation);
                Assert.Greater(managedB.LastFinalViolations.MaxDynamicSpherePenetration, 0.015f);
                Assert.AreEqual(directPenM, managedB.LastFinalViolations.MaxDynamicSpherePenetration, 1.0e-5f);

                Assert.IsFalse(burstB.LastFinalViolations.AllSatisfied, "Sub-case B BurstJob must detect unresolvable seg 0 dynamic sphere penetration.");
                Assert.IsTrue(burstB.LastFinalViolations.HasDynamicSphereViolation);
                Assert.Greater(burstB.LastFinalViolations.MaxDynamicSpherePenetration, 0.015f);
                Assert.AreEqual(directPenB, burstB.LastFinalViolations.MaxDynamicSpherePenetration, 1.0e-5f);

                Assert.AreEqual(
                    managedB.LastFinalViolations.MaxDynamicSpherePenetration,
                    burstB.LastFinalViolations.MaxDynamicSpherePenetration,
                    1.0e-5f);
                Assert.AreEqual(managedB.LastFinalViolations.HasDynamicSphereViolation, burstB.LastFinalViolations.HasDynamicSphereViolation);
            }
        }

        [Test]
        public void MeasureFinalViolations_EarlyOutNeverTruncatesLastFinalViolationsMaximum_InManagedAndBurst()
        {
            // Issue #67 / PR #51 §7 Minor 回帰:
            // Step 4.5 途中判定を early-out 経路へ分離しても、最終確定の LastFinalViolations には
            // 常に全要素走査の厳密最大値が書き込まれ、rod 0 の違反で打ち切られないことを Managed / BurstJob 双方で検証。
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 4;
            profile.LengthMeters = 0.20f; // l = 0.05 m
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            SolverConfig config = SolverConfig.Default;
            config.EnableSegmentMidpointSdfProjection = true;
            float dt = config.FixedSubstepDt;

            // Sub-case A: 長さ違反（rod 0 = 20% > 5% 閾値で early-out 発火、rod 1 = 80% の最大値が LastFinalViolations へ記録されること）
            TieFrame tieLen = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair tieLenPair = TieFramePair.Stationary(tieLen);
            using (var managedLen = new PonytailSolver(profile, config, tieLen, Allocator.Persistent, SolverExecutionMode.Managed))
            using (var burstLen = new PonytailSolver(profile, config, tieLen, Allocator.Persistent, SolverExecutionMode.BurstJob))
            {
                PonytailSolver[] solvers = { managedLen, burstLen };
                foreach (PonytailSolver solver in solvers)
                {
                    int r0n1 = solver.State.GetNodeIndex(0, 1);
                    int r1n1 = solver.State.GetNodeIndex(1, 1);
                    solver.State.InvMasses[r0n1] = 0.0f;
                    solver.State.InvMasses[r1n1] = 0.0f;

                    float3 p0 = solver.State.Positions[solver.State.GetNodeIndex(0, 0)] + new float3(0.0f, 0.0f, 0.06f); // 20% error
                    float3 p1 = solver.State.Positions[solver.State.GetNodeIndex(1, 0)] + new float3(0.0f, 0.0f, 0.09f); // 80% error
                    solver.State.Positions[r0n1] = p0;
                    solver.State.PrevPositions[r0n1] = p0;
                    solver.State.Positions[r1n1] = p1;
                    solver.State.PrevPositions[r1n1] = p1;

                    solver.StepSubsteps(1, dt, tieLenPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                }

                float directErrM = ComputeIndependentMaxSegmentRelError(managedLen.State);
                float directErrB = ComputeIndependentMaxSegmentRelError(burstLen.State);

                Assert.IsTrue(managedLen.LastFinalViolations.HasLengthViolation);
                Assert.Greater(managedLen.LastFinalViolations.MaxSegmentLengthRelError, 0.75f, "Managed must record rod 1 max length error (80%), not rod 0 early-out (20%).");
                Assert.AreEqual(directErrM, managedLen.LastFinalViolations.MaxSegmentLengthRelError, 1.0e-5f);

                Assert.IsTrue(burstLen.LastFinalViolations.HasLengthViolation);
                Assert.Greater(burstLen.LastFinalViolations.MaxSegmentLengthRelError, 0.75f, "BurstJob must record rod 1 max length error (80%), not rod 0 early-out (20%).");
                Assert.AreEqual(directErrB, burstLen.LastFinalViolations.MaxSegmentLengthRelError, 1.0e-5f);

                Assert.AreEqual(
                    managedLen.LastFinalViolations.MaxSegmentLengthRelError,
                    burstLen.LastFinalViolations.MaxSegmentLengthRelError,
                    1.0e-5f);
                Assert.AreEqual(
                    managedLen.LastFinalViolations.MaxRodTotalLengthRelError,
                    burstLen.LastFinalViolations.MaxRodTotalLengthRelError,
                    1.0e-5f);
            }

            // Sub-case B: Body SDF 節点/中点＋動的球（rod 0 が閾値超過の浅い埋没、rod 1 がより深い埋没）
            BodySdfRigPair bodyRig = BodySdfRigPair.Empty;
            bodyRig.SmoothMinK = 0.0f;
            SdfPrimitivePose bodyPose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            bodyRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = bodyPose, Curr = bodyPose });

            Stage2Input stage2 = Stage2Input.Empty;
            stage2.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = new float3(0.0f, 1.0f, 0.0f),
                CurrCenter = new float3(0.0f, 1.0f, 0.0f),
                Radius = 0.095f,
                Friction = 0.0f,
                Active = true
            });

            TieFrame centerTie = new TieFrame(new float3(0.0f, 1.0f, 0.0f), quaternion.identity);
            var offsets = new NativeArray<float3>(2, Allocator.Temp);
            try
            {
                // l = 0.05 m のため、rod 0 (root +0.045) は最遠到達でも球内・動的球内に残留しつつ rod 1 (root +0.015) より常に浅い
                offsets[0] = new float3(0.0f, 0.045f, 0.0f);
                offsets[1] = new float3(0.0f, 0.015f, 0.0f);
                TieFramePair tiePair = TieFramePair.Stationary(centerTie, offsets);

                using (var managedDeep = new PonytailSolver(profile, config, centerTie, Allocator.Persistent, SolverExecutionMode.Managed))
                using (var burstDeep = new PonytailSolver(profile, config, centerTie, Allocator.Persistent, SolverExecutionMode.BurstJob))
                {
                    managedDeep.Reset(centerTie, offsets);
                    burstDeep.Reset(centerTie, offsets);

                    managedDeep.StepSubsteps(2, dt, tiePair, bodyRig, WindField.Calm, stage2);
                    burstDeep.StepSubsteps(2, dt, tiePair, bodyRig, WindField.Calm, stage2);

                    // rod 0 単独でも各閾値を超過し early-out 停止条件を満たすことを確認
                    float rod0NodePen = ComputeMaxRodBodyNodePen(managedDeep.State, 0, bodyRig, config);
                    float rod0MidPen = ComputeMaxRodBodyMidpointPen(managedDeep.State, 0, bodyRig, config);
                    float rod0DynPen = ComputeMaxRodDynamicSpherePen(managedDeep.State, 0, stage2);
                    Assert.Greater(rod0NodePen, 5.0e-4f, "Rod 0 body node penetration must trigger early-out.");
                    Assert.Greater(rod0MidPen, 1.0e-3f, "Rod 0 body midpoint penetration must trigger early-out.");
                    Assert.Greater(rod0DynPen, 5.0e-4f, "Rod 0 dynamic sphere penetration must trigger early-out.");

                    FinalConstraintViolations vm = managedDeep.LastFinalViolations;
                    FinalConstraintViolations vb = burstDeep.LastFinalViolations;

                    // rod 0 で打ち切られず、より深い rod 1 の最大値が厳密に記録されること
                    Assert.Greater(vm.MaxBodySdfNodePenetration, rod0NodePen + 1.0e-3f);
                    Assert.Greater(vm.MaxBodySdfMidpointPenetration, rod0MidPen + 1.0e-3f);
                    Assert.Greater(vm.MaxDynamicSpherePenetration, rod0DynPen + 1.0e-3f);

                    Assert.AreEqual(ComputeIndependentMaxBodyNodePen(managedDeep.State, bodyRig, config), vm.MaxBodySdfNodePenetration, 1.0e-5f);
                    Assert.AreEqual(ComputeIndependentMaxBodyMidpointPen(managedDeep.State, bodyRig, config), vm.MaxBodySdfMidpointPenetration, 1.0e-5f);
                    Assert.AreEqual(ComputeIndependentMaxDynamicSpherePen(managedDeep.State, stage2), vm.MaxDynamicSpherePenetration, 1.0e-5f);
                    Assert.AreEqual(RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(managedDeep.State, 2), vm.MaxRepulsionOverlapRatio, 1.0e-5f);

                    // Managed / BurstJob 完全一致（全 6 float 値＋4 bool フラグ）
                    Assert.AreEqual(vm.MaxRodTotalLengthRelError, vb.MaxRodTotalLengthRelError, 1.0e-5f);
                    Assert.AreEqual(vm.MaxSegmentLengthRelError, vb.MaxSegmentLengthRelError, 1.0e-5f);
                    Assert.AreEqual(vm.MaxBodySdfNodePenetration, vb.MaxBodySdfNodePenetration, 1.0e-5f);
                    Assert.AreEqual(vm.MaxBodySdfMidpointPenetration, vb.MaxBodySdfMidpointPenetration, 1.0e-5f);
                    Assert.AreEqual(vm.MaxDynamicSpherePenetration, vb.MaxDynamicSpherePenetration, 1.0e-5f);
                    Assert.AreEqual(vm.MaxRepulsionOverlapRatio, vb.MaxRepulsionOverlapRatio, 1.0e-5f);
                    Assert.AreEqual(vm.HasLengthViolation, vb.HasLengthViolation);
                    Assert.AreEqual(vm.HasBodySdfViolation, vb.HasBodySdfViolation);
                    Assert.AreEqual(vm.HasDynamicSphereViolation, vb.HasDynamicSphereViolation);
                    Assert.AreEqual(vm.HasRepulsionViolation, vb.HasRepulsionViolation);
                }
            }
            finally
            {
                if (offsets.IsCreated)
                {
                    offsets.Dispose();
                }
            }
        }

        [Test]
        public void ProjectEndpointOntoSphereWithSdfGuard_SurfaceClearEpsilonBoundary_AsymmetricRigidLiftBehavior()
        {
            // Issue #67 / PR #37 §7 Minor 回帰:
            // SurfaceClearEpsilon (1e-6) の意図的非対称性を完全合成フィクスチャで境界検証する。
            // - 0 < pen < 1e-6: Phase 1/2 許容により不要な rigidLift が発火しない
            // - pen > 1e-6: 最終救済ブロック突入後、SurfaceClearEpsilon を差し引かずに厳密な contactMarginD まで rigidLift される
            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose pose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Ellipsoid, Prev = pose, Curr = pose });

            const float segLen = 0.05f;
            const float contactMargin = 0.01f;
            const float tol = 1.0e-6f * segLen;
            float3 fallbackDir = new float3(0.0f, 1.0f, 0.0f);

            // Case 1a: 極点上で 0 < pen < 1e-6 -> rigidLift 非発火
            {
                const float penTarget = 4.0e-7f;
                float3 anchorPos = new float3(0.0f, 0.06f - penTarget, 0.0f);
                float3 currentPos = anchorPos + new float3(0.0f, segLen, 0.0f);
                float penBefore = contactMargin - BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, currentPos);
                Assert.Greater(penBefore, 0.0f, "Case 1a must start with positive penetration.");
                Assert.Less(penBefore, 1.0e-6f, "Case 1a must start below SurfaceClearEpsilon (1e-6).");

                bool moved = CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                    anchorPos, currentPos, fallbackDir, segLen, tol, hasSdf: true, sphereRig, 0.0f, 1.0f, contactMargin,
                    out float3 newPos, out float3 rigidLift);

                Assert.IsTrue(moved);
                Assert.AreEqual(0.0f, math.length(rigidLift), 0.0f, "Case 1a must not trigger rigidLift when 0 < pen < 1e-6.");
                Assert.LessOrEqual(math.abs(math.distance(newPos, anchorPos) - segLen), 1.0e-6f);
                float penAfter = contactMargin - BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, newPos);
                Assert.Greater(penAfter, 0.0f);
                Assert.Less(penAfter, 1.0e-6f);
            }

            // Case 1b: 極点外から 0 < pen < 1e-6 へ収束 -> rigidLift 非発火
            {
                const float penTarget = 4.0e-7f;
                float3 anchorPos = new float3(0.0f, 0.06f - penTarget, 0.0f);
                float dx = 0.015f;
                float dy = math.sqrt(segLen * segLen - dx * dx);
                float3 currentPos = anchorPos + new float3(dx, dy, 0.0f);
                float penBefore = contactMargin - BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, currentPos);
                Assert.Greater(penBefore, 1.0e-3f, "Case 1b must start substantially penetrating off-pole.");

                bool moved = CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                    anchorPos, currentPos, fallbackDir, segLen, tol, hasSdf: true, sphereRig, 0.0f, 1.0f, contactMargin,
                    out float3 newPos, out float3 rigidLift);

                Assert.IsTrue(moved);
                Assert.AreEqual(0.0f, math.length(rigidLift), 0.0f, "Case 1b must not trigger rigidLift once pole clears to < 1e-6.");
                Assert.LessOrEqual(math.abs(math.distance(newPos, anchorPos) - segLen), 1.0e-6f);
                float penAfter = contactMargin - BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, newPos);
                Assert.Less(penAfter, 1.0e-6f);
            }

            // Case 2: pen > 1e-6 -> 最終検証ブロック突入＋1 um を残さない厳密な全量 rigidLift 発火
            float[] overTargets = { 1.5e-6f, 2.5e-6f };
            foreach (float penTarget in overTargets)
            {
                float3 anchorPos = new float3(0.0f, 0.06f - penTarget, 0.0f);
                float3 currentPos = anchorPos + new float3(0.0f, segLen, 0.0f);
                float penBefore = contactMargin - BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, currentPos);
                Assert.Greater(penBefore, 1.0e-6f, $"Case 2 (penTarget={penTarget:E2}) must start strictly above SurfaceClearEpsilon.");

                bool moved = CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                    anchorPos, currentPos, fallbackDir, segLen, tol, hasSdf: true, sphereRig, 0.0f, 1.0f, contactMargin,
                    out float3 newPos, out float3 rigidLift);

                float liftLen = math.length(rigidLift);
                Assert.IsTrue(moved);
                Assert.Greater(liftLen, penTarget - 2.0e-7f, $"Case 2 (penTarget={penTarget:E2}) must push full residualPen without subtracting 1 um.");
                Assert.LessOrEqual(math.abs(liftLen - penBefore), 2.0e-7f, $"Case 2 (penTarget={penTarget:E2}) rigidLift must match full pre-lift penetration.");
                float dAfterLift = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, newPos + rigidLift);
                Assert.GreaterOrEqual(dAfterLift, contactMargin - 1.0e-7f, $"Case 2 (penTarget={penTarget:E2}) lifted endpoint must be non-penetrating.");
                Assert.LessOrEqual(math.abs(math.distance(newPos + rigidLift, anchorPos + rigidLift) - segLen), 1.0e-6f);
            }
        }

        private static float ComputeMaxRodBodyNodePen(PonytailState state, int rodIndex, in BodySdfRigPair rig, in SolverConfig config)
        {
            double clearanceD = math.max(0.0, (double)config.BodySurfaceClearanceMeters);
            double maxPen = 0.0;
            for (int i = 1; i < state.NodesPerRod; i++)
            {
                int idx = state.GetNodeIndex(rodIndex, i);
                if (state.InvMasses[idx] <= 0.0f)
                {
                    continue;
                }

                double contactMargin = (double)state.CollisionRadii[idx] + clearanceD;
                double d = BodySdfEvaluator.EvaluateDistance(rig, 1.0f, state.Positions[idx]);
                maxPen = math.max(maxPen, contactMargin - d);
            }

            return (float)maxPen;
        }

        private static float ComputeMaxRodBodyMidpointPen(PonytailState state, int rodIndex, in BodySdfRigPair rig, in SolverConfig config)
        {
            double clearanceD = math.max(0.0, (double)config.BodySurfaceClearanceMeters);
            double maxPen = 0.0;
            for (int i = 0; i < state.SegmentsPerRod; i++)
            {
                int idxA = state.GetNodeIndex(rodIndex, i);
                int idxB = idxA + 1;
                if ((double)state.InvMasses[idxA] + (double)state.InvMasses[idxB] <= 0.0)
                {
                    continue;
                }

                float3 mid = (float3)(0.5 * ((double3)state.Positions[idxA] + (double3)state.Positions[idxB]));
                double midMargin = 0.5 * ((double)state.CollisionRadii[idxA] + (double)state.CollisionRadii[idxB]) + clearanceD;
                double dMid = BodySdfEvaluator.EvaluateDistance(rig, 1.0f, mid);
                maxPen = math.max(maxPen, midMargin - dMid);
            }

            return (float)maxPen;
        }

        private static float ComputeMaxRodDynamicSpherePen(PonytailState state, int rodIndex, in Stage2Input stage2Input)
        {
            double maxPen = 0.0;
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphere(s);
                if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                double3 centerD = (double3)sphere.EvaluateCenter(1.0f);
                if (!math.all(math.isfinite(centerD)))
                {
                    continue;
                }

                double sphereRadiusD = sphere.Radius;
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(rodIndex, i);
                    if (state.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    double dist = math.length((double3)state.Positions[idx] - centerD);
                    maxPen = math.max(maxPen, (sphereRadiusD + (double)state.CollisionRadii[idx]) - dist);
                }

                for (int i = 0; i < state.SegmentsPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(rodIndex, i);
                    int idxB = idxA + 1;
                    double wA = state.InvMasses[idxA];
                    double wB = state.InvMasses[idxB];
                    if (wA + wB <= 0.0)
                    {
                        continue;
                    }

                    double3 xA = (double3)state.Positions[idxA];
                    double3 xB = (double3)state.Positions[idxB];
                    double3 seg = xB - xA;
                    double segLenSq = math.lengthsq(seg);
                    double t = segLenSq > 1.0e-12
                        ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                        : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                    double b0 = 1.0 - t;
                    double3 closest = b0 * xA + t * xB;
                    double segRadius = b0 * (double)state.CollisionRadii[idxA] + t * (double)state.CollisionRadii[idxB];
                    double dist = math.length(closest - centerD);
                    maxPen = math.max(maxPen, (sphereRadiusD + segRadius) - dist);
                }
            }

            return (float)maxPen;
        }
    }
}
