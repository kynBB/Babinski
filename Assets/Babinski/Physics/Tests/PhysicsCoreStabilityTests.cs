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

            RodRepulsionConstraints.Project(state, profile, config, config.FixedSubstepDt, relaxation: 0.5f);

            float maxSingleSubstepJump = 0.0f;
            int maxObservedContacts = 0;
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                float jump = math.distance(state.Positions[i], beforePos[i]);
                maxSingleSubstepJump = math.max(maxSingleSubstepJump, jump);
                maxObservedContacts = math.max(maxObservedContacts, state.SpatialHashContactCounts[i]);
            }

            Assert.Greater(maxObservedContacts, 4, "Dense 16-rod bundle should register multiple simultaneous overlaps.");
            Assert.Less(
                maxSingleSubstepJump,
                state.SegmentLength * 0.5f,
                $"Single-substep repulsion jump ({maxSingleSubstepJump:F5} m) must stay well below half segment length ({state.SegmentLength * 0.5f:F5} m).");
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

            TieFrame tie = new TieFrame(new float3(0.0f, 1.105f, 0.0f), quaternion.identity);
            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            // 半径 0.10 m の球を原点に置き、ロッドを意図的に大きく引き伸ばした弦配置へ歪ませる
            BodySdfRigPair sphereRig = BodySdfRigPair.Empty;
            sphereRig.SmoothMinK = 0.0f;
            SdfPrimitivePose spherePose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = spherePose,
                Curr = spherePose
            });

            for (int i = 1; i < state.NodesPerRod; i++)
            {
                // 各節を球表面直上かつ過大間隔（2 倍伸び）に配置
                float z = i * 0.04f;
                state.Positions[i] = new float3(0.0f, 1.105f, z);
            }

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
                    state.CollisionRadii[i] - 5.0e-4f,
                    $"Node {i} penetrated convex SDF after strict distance polish (d={d:F5}, r={state.CollisionRadii[i]:F5}).");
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
            float appliedStick = 0.0f;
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
            Assert.AreEqual(0.0004f, appliedStick, 1e-6f);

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
            Assert.AreEqual(0.0007f, appliedStick, 1e-6f);

            // 2. 動摩擦: iter 0 で mu_d * totalPush を除去した後、同一 pushout の iter 1 で二重減算されないこと
            float appliedSlide = 0.0f;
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
            Assert.AreEqual(muDynamic * totalPush, appliedSlide, 1e-6f);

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
    }
}
