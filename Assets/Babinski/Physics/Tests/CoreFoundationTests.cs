using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    public sealed class CoreFoundationTests
    {
        [TestCase(1, 8)]
        [TestCase(1, 20)]
        [TestCase(16, 20)]
        public void PonytailState_InitializesArbitraryTopologyAndStraightRestPose(int rodCount, int segmentsPerRod)
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = rodCount;
            profile.SegmentsPerRod = segmentsPerRod;
            profile.LengthMeters = 0.40f;

            using var state = new PonytailState(profile, Allocator.Temp);

            Assert.IsTrue(state.IsCreated);
            Assert.AreEqual(rodCount, state.RodCount);
            Assert.AreEqual(segmentsPerRod, state.SegmentsPerRod);
            Assert.AreEqual(segmentsPerRod + 1, state.NodesPerRod);
            Assert.AreEqual(rodCount * (segmentsPerRod + 1), state.TotalNodeCount);
            Assert.AreEqual(rodCount * segmentsPerRod, state.TotalSegmentCount);
            Assert.AreEqual(0.40f / segmentsPerRod, state.SegmentLength, 1e-6f);

            for (int r = 0; r < rodCount; r++)
            {
                int rootIdx = state.GetNodeIndex(r, 0);
                int tipIdx = state.GetNodeIndex(r, segmentsPerRod);

                // 第0粒子は固定端（InvMass == 0）
                Assert.AreEqual(0.0f, state.InvMasses[rootIdx], 1e-7f);

                // 無応力直線（+Z方向）に沿って全長 L が一致
                float3 rootToTip = state.Positions[tipIdx] - state.Positions[rootIdx];
                Assert.AreEqual(profile.LengthMeters, math.length(rootToTip), 1e-5f);
                Assert.AreEqual(1.0f, math.dot(math.normalize(rootToTip), new float3(0f, 0f, 1f)), 1e-5f);
            }
        }

        [Test]
        public void PonytailState_MassTaperingConservesTotalMassAndScalesWithWetness()
        {
            HairProfile dryProfile = HairProfile.Default;
            dryProfile.RodCount = 4;
            dryProfile.SegmentsPerRod = 20;
            dryProfile.TotalMassKg = 0.090f;
            dryProfile.MassTipRatio = 0.25f;
            dryProfile.Wetness = 0.0f;

            using var state = new PonytailState(dryProfile, Allocator.Temp);

            float sumMassDry = ComputeTotalMass(state);
            Assert.AreEqual(dryProfile.TotalMassKg, sumMassDry, 1e-5f);

            // 根元側内部粒子の方が毛先側内部粒子より重い（逆質量が小さい）
            int nearRootIdx = state.GetNodeIndex(0, 1);
            int nearTipIdx = state.GetNodeIndex(0, dryProfile.SegmentsPerRod - 1);
            Assert.Less(state.InvMasses[nearRootIdx], state.InvMasses[nearTipIdx]);

            // 湿り気 w = 1.0 で質量 1.6 倍（Zero-GC 再適用）
            HairProfile wetProfile = dryProfile;
            wetProfile.Wetness = 1.0f;
            state.ApplyProfileParameters(wetProfile);

            float sumMassWet = ComputeTotalMass(state);
            Assert.AreEqual(dryProfile.TotalMassKg * 1.6f, sumMassWet, 1e-5f);
        }

        [Test]
        public void PonytailState_StiffnessGradientDecaysAndZeroStiffnessProducesInfinityNotNaN()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;

            using var state = new PonytailState(profile, Allocator.Temp);

            // 根元ほど剛性が高いためコンプライアンスは小さく、毛先へ向かって単調増加する
            float cRoot = state.BendCompliances[state.GetSegmentIndex(0, 0)];
            float cMid = state.BendCompliances[state.GetSegmentIndex(0, 10)];
            float cTip = state.BendCompliances[state.GetSegmentIndex(0, 18)];
            Assert.IsTrue(math.isfinite(cRoot));
            Assert.Less(cRoot, cMid);
            Assert.Less(cMid, cTip);

            // 最終セグメントは次のセグメントを持たないため PositiveInfinity
            Assert.IsTrue(math.isinf(state.BendCompliances[state.GetSegmentIndex(0, 19)]));

            // Test 1（垂下鎖）の剛性ゼロ設定で NaN を発生させず PositiveInfinity になること
            HairProfile zeroStiffness = profile;
            zeroStiffness.BendingStiffnessRoot = 0.0f;
            zeroStiffness.BendingStiffnessTip = 0.0f;
            state.ApplyProfileParameters(zeroStiffness);

            for (int j = 0; j < profile.SegmentsPerRod; j++)
            {
                int segIdx = state.GetSegmentIndex(0, j);
                Assert.IsFalse(math.isnan(state.BendCompliances[segIdx]));
                Assert.IsFalse(math.isnan(state.TwistCompliances[segIdx]));
                Assert.IsTrue(math.isinf(state.BendCompliances[segIdx]));
                Assert.IsTrue(math.isinf(state.TwistCompliances[segIdx]));
            }
        }

        [Test]
        public void TieFramePair_EvaluateRespectsBoundariesAndShortestPathSlerp()
        {
            quaternion qPrev = quaternion.RotateY(math.radians(10.0f));
            quaternion qCurrRaw = quaternion.RotateY(math.radians(70.0f));
            // 意図的に対蹠（符号反転）クォータニオンを渡しても最短経路で補間されること
            quaternion qCurrAntipodal = new quaternion(-qCurrRaw.value);

            var pair = new TieFramePair(
                new TieFrame(new float3(0f, 1f, 0f), qPrev),
                new TieFrame(new float3(1f, 2f, 3f), qCurrAntipodal));

            TieFrame at0 = pair.Evaluate(0.0f);
            TieFrame atHalf = pair.Evaluate(0.5f);
            TieFrame at1 = pair.Evaluate(1.0f);
            TieFrame below0 = pair.Evaluate(-0.5f);
            TieFrame above1 = pair.Evaluate(1.5f);

            AssertFloat3Close(new float3(0f, 1f, 0f), at0.Position, 1e-6f);
            AssertFloat3Close(new float3(0.5f, 1.5f, 1.5f), atHalf.Position, 1e-6f);
            AssertFloat3Close(new float3(1f, 2f, 3f), at1.Position, 1e-6f);
            AssertFloat3Close(at0.Position, below0.Position, 1e-6f);
            AssertFloat3Close(at1.Position, above1.Position, 1e-6f);

            // 中間姿勢の +Z 軸は Y 軸 40 度回転と一致する（長回り 220 度にならない）
            float3 expectedMidForward = math.mul(quaternion.RotateY(math.radians(40.0f)), new float3(0f, 0f, 1f));
            AssertFloat3Close(expectedMidForward, atHalf.ForwardAxis, 1e-4f);
        }

        [Test]
        public void BodySdfRigPair_And_Stage2Input_InterpolateCleanlyAtBoundaries()
        {
            BodySdfRigPair rig = BodySdfRigPair.Empty;
            rig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = new SdfPrimitivePose(new float3(0f, 0f, 0f), quaternion.identity, new float3(0.05f, 0.10f, 0f)),
                Curr = new SdfPrimitivePose(new float3(0f, 0.2f, 0f), quaternion.RotateZ(math.radians(90f)), new float3(0.05f, 0.20f, 0f))
            });

            Assert.AreEqual(1, rig.PrimitiveCount);
            SdfPrimitivePose midPose = rig.EvaluatePrimitive(0, 0.5f);
            AssertFloat3Close(new float3(0f, 0.1f, 0f), midPose.Position, 1e-6f);
            AssertFloat3Close(new float3(0.05f, 0.15f, 0f), midPose.RadiiOrDims, 1e-6f);

            Stage2Input stage2 = Stage2Input.Empty;
            stage2.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = new float3(0f, 0f, 0f),
                CurrCenter = new float3(0.4f, 0f, 0f),
                Radius = 0.04f,
                Friction = 0.3f,
                Active = true
            });

            Assert.AreEqual(1, stage2.DynamicSphereCount);
            AssertFloat3Close(new float3(0.2f, 0f, 0f), stage2.GetDynamicSphere(0).EvaluateCenter(0.5f), 1e-6f);
        }

        [Test]
        public void PonytailSolver_StepFrameAccumulatesClampsAndTracksInterpolatedRoot()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 10;

            SolverConfig config = SolverConfig.Default; // dt = 1/960, max = 32

            TieFrame start = new TieFrame(new float3(0f, 1.5f, 0f), quaternion.identity);
            TieFrame end = new TieFrame(new float3(0.2f, 1.5f, 0f), quaternion.RotateY(math.radians(90f)));
            TieFramePair pair = new TieFramePair(start, end);

            using var solver = new PonytailSolver(profile, config, start, Allocator.Temp);

            // 停止フレーム（dt == 0）は 0 サブステップ
            int zeroSteps = solver.StepFrame(0.0f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(0, zeroSteps);

            // 60fps（1/60 s）で厳密に 16 サブステップ実行され、最終サブステップ tau = 1.0 で根元が end と一致
            int steps60 = solver.StepFrame(1.0f / 60.0f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(16, steps60);
            AssertFloat3Close(end.Position, solver.LastEvaluatedTieFrame.Position, 1e-6f);

            for (int r = 0; r < profile.RodCount; r++)
            {
                float3 expectedRoot = end.TransformPoint(solver.State.DefaultRodRootOffsets[r]);
                AssertFloat3Close(expectedRoot, solver.State.Positions[solver.State.GetNodeIndex(r, 0)], 1e-5f);
            }

            // スパイクフレーム（0.2 s）でも MaxSubstepsPerFrame（32）でクランプされ、残余も発散しない
            int spikeSteps = solver.StepFrame(0.2f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(config.MaxSubstepsPerFrame, spikeSteps);
            Assert.Less(solver.TimeAccumulator, config.FixedSubstepDt);
        }

        [Test]
        public void PonytailSolver_DisposeIsIdempotentAndReleasesState()
        {
            var solver = new PonytailSolver(HairProfile.Default, SolverConfig.Default, TieFrame.Identity, Allocator.Temp);
            PonytailState stateRef = solver.State;

            Assert.IsFalse(solver.IsDisposed);
            Assert.IsTrue(stateRef.IsCreated);

            solver.Dispose();
            Assert.IsTrue(solver.IsDisposed);
            Assert.IsFalse(stateRef.IsCreated);

            // 二重 Dispose でも例外を出さないこと
            Assert.DoesNotThrow(() => solver.Dispose());
        }

        private static float ComputeTotalMass(PonytailState state)
        {
            float total = state.PinnedRootMassPerRod * state.RodCount;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    float invMass = state.InvMasses[state.GetNodeIndex(r, i)];
                    Assert.Greater(invMass, 0.0f);
                    total += 1.0f / invMass;
                }
            }

            return total;
        }

        private static void AssertFloat3Close(float3 expected, float3 actual, float tolerance)
        {
            Assert.AreEqual(expected.x, actual.x, tolerance, $"X mismatch: expected {expected}, actual {actual}");
            Assert.AreEqual(expected.y, actual.y, tolerance, $"Y mismatch: expected {expected}, actual {actual}");
            Assert.AreEqual(expected.z, actual.z, tolerance, $"Z mismatch: expected {expected}, actual {actual}");
        }
    }
}
