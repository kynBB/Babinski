using System;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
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

            // 線密度テーパ w(u) = 1.0 - 0.75 * u（MassTipRatio = 0.25）の形状を複数点・複数セグメント比で数値検証
            Assert.AreEqual(1.0f, dryProfile.EvaluateLinearMassWeight(0.0f), 1e-6f);
            Assert.AreEqual(0.8125f, dryProfile.EvaluateLinearMassWeight(0.25f), 1e-6f);
            Assert.AreEqual(0.625f, dryProfile.EvaluateLinearMassWeight(0.50f), 1e-6f);
            Assert.AreEqual(0.4375f, dryProfile.EvaluateLinearMassWeight(0.75f), 1e-6f);
            Assert.AreEqual(0.25f, dryProfile.EvaluateLinearMassWeight(1.0f), 1e-6f);

            int n = dryProfile.SegmentsPerRod;
            float m1 = 1.0f / state.InvMasses[state.GetNodeIndex(0, 1)];
            float w1 = 1.0f - 0.75f * (1.0f / n);
            int[] sampleInteriorNodes = { 5, 10, 15, 19 };
            for (int k = 0; k < sampleInteriorNodes.Length; k++)
            {
                int node = sampleInteriorNodes[k];
                float mNode = 1.0f / state.InvMasses[state.GetNodeIndex(0, node)];
                float expectedRatio = (1.0f - 0.75f * ((float)node / n)) / w1;
                Assert.AreEqual(expectedRatio, mNode / m1, 1e-5f, $"Node {node} mass ratio mismatch");
            }

            // 端粒子（毛先・根元固定端）は半セグメント分の質量配分となること
            float mTip = 1.0f / state.InvMasses[state.GetNodeIndex(0, n)];
            float expectedTipToNode1Ratio = 0.5f * (1.0f - 0.75f * ((n - 0.5f) / n)) / w1;
            Assert.AreEqual(expectedTipToNode1Ratio, mTip / m1, 1e-5f);

            float expectedRootToNode1Ratio = 0.5f * (1.0f - 0.75f * (0.5f / n)) / w1;
            Assert.AreEqual(expectedRootToNode1Ratio, state.PinnedRootMassPerRod / m1, 1e-5f);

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

            // EI(u) = EI_tip + (EI_root - EI_tip) * exp(-u / 0.22) の実数値と GJ = 0.6 * EI の比を複数 u で検証
            int[] sampleSegments = { 0, 4, 10, 15, 18 };
            for (int k = 0; k < sampleSegments.Length; k++)
            {
                int seg = sampleSegments[k];
                int segIdx = state.GetSegmentIndex(0, seg);
                float uJoint = (float)(seg + 1) / profile.SegmentsPerRod;
                float expectedEi = 3.0e-5f + (1.2e-3f - 3.0e-5f) * math.exp(-uJoint / 0.22f);
                float expectedGj = 0.6f * expectedEi;
                float expectedBendCompliance = state.SegmentLength / expectedEi;
                float expectedTwistCompliance = state.SegmentLength / expectedGj;

                Assert.AreEqual(expectedEi, profile.EvaluateBendingStiffness(uJoint), expectedEi * 1e-5f);
                Assert.AreEqual(expectedBendCompliance, state.BendCompliances[segIdx], expectedBendCompliance * 1e-5f);
                Assert.AreEqual(expectedTwistCompliance, state.TwistCompliances[segIdx], expectedTwistCompliance * 1e-5f);

                // alpha_bend / alpha_twist = (l / EI) / (l / GJ) = GJ / EI = 0.6
                float gjToEiRatio = state.BendCompliances[segIdx] / state.TwistCompliances[segIdx];
                Assert.AreEqual(0.6f, gjToEiRatio, 1e-5f);
            }

            // StiffnessScale = 2.0 でコンプライアンスが厳密に 1/2 になること
            HairProfile stiffProfile = profile;
            stiffProfile.StiffnessScale = 2.0f;
            state.ApplyProfileParameters(stiffProfile);
            Assert.AreEqual(cRoot * 0.5f, state.BendCompliances[state.GetSegmentIndex(0, 0)], cRoot * 1e-5f);
            Assert.AreEqual(cMid * 0.5f, state.BendCompliances[state.GetSegmentIndex(0, 10)], cMid * 1e-5f);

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
        public void TieFrameAndTieFramePair_ZeroOrNonFiniteQuaternionFallsBackToIdentity()
        {
            // 1. TieFrame コンストラクタにゼロクォータニオン（default）や NaN を渡しても quaternion.identity へフォールバックすること
            TieFrame zeroTie = new TieFrame(new float3(0.1f, 1.4f, -0.2f), default);
            Assert.IsTrue(math.all(math.isfinite(zeroTie.Rotation.value)));
            Assert.AreEqual(1.0f, math.length(zeroTie.Rotation.value), 1e-6f);
            Assert.Greater(math.abs(math.dot(zeroTie.Rotation.value, quaternion.identity.value)), 0.99999f);
            AssertFloat3Close(new float3(0f, 0f, 1f), zeroTie.ForwardAxis, 1e-6f);

            TieFrame nanTie = new TieFrame(float3.zero, new quaternion(float.NaN, 0f, 0f, 0f));
            Assert.IsTrue(math.all(math.isfinite(nanTie.Rotation.value)));
            Assert.AreEqual(1.0f, math.length(nanTie.Rotation.value), 1e-6f);
            AssertFloat3Close(new float3(0f, 0f, 1f), nanTie.ForwardAxis, 1e-6f);

            // 2. default(TieFramePair)（両端ゼロクォータニオン）を tau = 0.0 / 0.5 / 1.0 で評価してもすべて identity になること
            TieFramePair defaultPair = default;
            float[] taus = { 0.0f, 0.5f, 1.0f };
            for (int i = 0; i < taus.Length; i++)
            {
                TieFrame eval = defaultPair.Evaluate(taus[i]);
                AssertFloat3Close(float3.zero, eval.Position, 1e-6f);
                Assert.IsTrue(math.all(math.isfinite(eval.Rotation.value)));
                Assert.AreEqual(1.0f, math.length(eval.Rotation.value), 1e-6f);
                Assert.Greater(math.abs(math.dot(eval.Rotation.value, quaternion.identity.value)), 0.99999f);
                AssertFloat3Close(new float3(0f, 0f, 1f), eval.ForwardAxis, 1e-6f);
            }

            // 3. 片側のみゼロクォータニオン（PrevRotation = default, CurrRotation = RotateY(90°)）でも identity 基準で正しく SLERP されること
            TieFramePair halfZeroPair = new TieFramePair
            {
                PrevPosition = new float3(0f, 1f, 0f),
                CurrPosition = new float3(0f, 1f, 1f),
                PrevRotation = default,
                CurrRotation = quaternion.RotateY(math.radians(90.0f))
            };

            TieFrame halfZeroAt0 = halfZeroPair.Evaluate(0.0f);
            TieFrame halfZeroAtHalf = halfZeroPair.Evaluate(0.5f);
            TieFrame halfZeroAt1 = halfZeroPair.Evaluate(1.0f);

            AssertFloat3Close(new float3(0f, 0f, 1f), halfZeroAt0.ForwardAxis, 1e-5f);
            float3 expected45 = math.mul(quaternion.RotateY(math.radians(45.0f)), new float3(0f, 0f, 1f));
            float3 expected90 = math.mul(quaternion.RotateY(math.radians(90.0f)), new float3(0f, 0f, 1f));
            AssertFloat3Close(expected45, halfZeroAtHalf.ForwardAxis, 1e-4f);
            AssertFloat3Close(expected90, halfZeroAt1.ForwardAxis, 1e-4f);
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

        [Test]
        public void PonytailState_SoaArrayLengthsMatchTopologyAndLambdasClearEverySubstep()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 3;
            profile.SegmentsPerRod = 7;
            // 外力ゼロ＋ロッド間反発無効（半径 0）にすることで、制約違反ゼロの 1 サブステップ後に全 λ == 0 を厳密検証する
            profile.RootRadiusMeters = 0.0f;
            profile.MidRadiusMeters = 0.0f;
            profile.TipRadiusMeters = 0.0f;

            int expectedNodes = profile.RodCount * (profile.SegmentsPerRod + 1);
            int expectedSegments = profile.RodCount * profile.SegmentsPerRod;

            SolverConfig zeroGravityConfig = SolverConfig.Default;
            zeroGravityConfig.Gravity = float3.zero;
            using var solver = new PonytailSolver(profile, zeroGravityConfig, TieFrame.Identity, Allocator.Temp);
            PonytailState state = solver.State;

            // 全 SoA 配列の個別長を検証
            Assert.AreEqual(expectedNodes, state.Positions.Length);
            Assert.AreEqual(expectedNodes, state.PrevPositions.Length);
            Assert.AreEqual(expectedNodes, state.Velocities.Length);
            Assert.AreEqual(expectedNodes, state.InvMasses.Length);
            Assert.AreEqual(expectedNodes, state.CollisionRadii.Length);

            Assert.AreEqual(expectedSegments, state.Orientations.Length);
            Assert.AreEqual(expectedSegments, state.PrevOrientations.Length);
            Assert.AreEqual(expectedSegments, state.AngularVelocities.Length);
            Assert.AreEqual(expectedSegments, state.RestDarboux.Length);
            Assert.AreEqual(expectedSegments, state.InvInertias.Length);
            Assert.AreEqual(expectedSegments, state.BendCompliances.Length);
            Assert.AreEqual(expectedSegments, state.TwistCompliances.Length);

            Assert.AreEqual(expectedSegments, state.LambdaStretchShear.Length);
            Assert.AreEqual(expectedSegments, state.LambdaBendTwist.Length);
            Assert.AreEqual(profile.RodCount, state.LambdaRootOrientation.Length);
            Assert.AreEqual(Stage2Input.MaxGrabPins, state.LambdaGrabPin.Length);
            Assert.AreEqual(profile.RodCount, state.DefaultRodRootOffsets.Length);

            // 1. ClearLagrangeMultipliers() 単体のゼロクリア検証
            for (int j = 0; j < expectedSegments; j++)
            {
                state.LambdaStretchShear[j] = new float3(1.5f, -2.5f, 3.5f);
                state.LambdaBendTwist[j] = new float3(-4.0f, 5.0f, -6.0f);
            }

            for (int r = 0; r < profile.RodCount; r++)
            {
                state.LambdaRootOrientation[r] = new float3(0.5f, -0.5f, 0.25f);
            }

            for (int p = 0; p < state.LambdaGrabPin.Length; p++)
            {
                state.LambdaGrabPin[p] = 7.25f + p;
            }

            state.ClearLagrangeMultipliers();
            for (int j = 0; j < expectedSegments; j++)
            {
                AssertFloat3Close(float3.zero, state.LambdaStretchShear[j], 1e-7f);
                AssertFloat3Close(float3.zero, state.LambdaBendTwist[j], 1e-7f);
            }

            for (int r = 0; r < profile.RodCount; r++)
            {
                AssertFloat3Close(float3.zero, state.LambdaRootOrientation[r], 1e-7f);
            }

            for (int p = 0; p < state.LambdaGrabPin.Length; p++)
            {
                Assert.AreEqual(0.0f, state.LambdaGrabPin[p], 1e-7f);
            }

            // 2. 再度非ゼロ値を書き込んでから無重力・無反発 StepSubsteps(1) を実行し、サブステップ開始時クリアを検証
            //    契約突合（Issue #54 / PR #52 §7 Minor 3）:
            //    全 4 種の制約射影はいずれも上書き代入ではなく加算累積（+= / lambda + dLambda）または未実行時保持のため、
            //    平衡状態でもサブステップ冒頭の ClearLagrangeMultipliers() が欠落していれば旧非ゼロ λ が必ず残留する。
            //    （加算方式である前提自体は直後の 3. で直接射影により自己証明する。）
            for (int j = 0; j < expectedSegments; j++)
            {
                state.LambdaStretchShear[j] = new float3(1.5f, -2.5f, 3.5f);
                state.LambdaBendTwist[j] = new float3(-4.0f, 5.0f, -6.0f);
            }

            for (int r = 0; r < profile.RodCount; r++)
            {
                state.LambdaRootOrientation[r] = new float3(0.5f, -0.5f, 0.25f);
            }

            for (int p = 0; p < state.LambdaGrabPin.Length; p++)
            {
                state.LambdaGrabPin[p] = 7.25f + p;
            }

            TieFramePair pair = TieFramePair.Stationary(TieFrame.Identity);
            solver.StepSubsteps(1, zeroGravityConfig.FixedSubstepDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            for (int j = 0; j < expectedSegments; j++)
            {
                AssertFloat3Close(float3.zero, state.LambdaStretchShear[j], 1e-7f);
                AssertFloat3Close(float3.zero, state.LambdaBendTwist[j], 1e-7f);
            }

            for (int r = 0; r < profile.RodCount; r++)
            {
                AssertFloat3Close(float3.zero, state.LambdaRootOrientation[r], 1e-7f);
            }

            for (int p = 0; p < state.LambdaGrabPin.Length; p++)
            {
                Assert.AreEqual(0.0f, state.LambdaGrabPin[p], 1e-7f);
            }

            // 3. 加算方式（未クリア検知力）の自己証明:
            //    ClearLagrangeMultipliers() を呼ばずに平衡状態で各制約射影を直接実行すると、
            //    上書きゼロ化されず旧非ゼロ λ が残留することを確認する（将来の回帰で検証が骨抜きになるのを防止）。
            float dt = zeroGravityConfig.FixedSubstepDt;
            state.LambdaStretchShear[0] = new float3(1.5f, -2.5f, 3.5f);
            state.LambdaBendTwist[0] = new float3(-4.0f, 5.0f, -6.0f);
            state.LambdaRootOrientation[0] = new float3(0.5f, -0.5f, 0.25f);
            state.LambdaGrabPin[0] = 7.25f;

            CosseratRodConstraints.ProjectStretchShearRootToTip(state, 0);
            CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, zeroGravityConfig.ConstraintDampingBeta);
            CosseratRodConstraints.ProjectRootOrientation(
                state,
                0,
                TieFrame.Identity.Rotation,
                TieFrame.Identity.Rotation,
                zeroGravityConfig.RootOrientationCompliance,
                zeroGravityConfig.ConstraintDampingBeta,
                dt);
            Stage2Constraints.ProjectGrabPins(state, Stage2Input.Empty, dt);

            Assert.Greater(math.length(state.LambdaStretchShear[0]), 0.1f, "Stretch-Shear must accumulate (+=) rather than overwrite lambda.");
            Assert.Greater(math.length(state.LambdaBendTwist[0]), 0.01f, "Bend-Twist must accumulate (lambda + dLambda) rather than overwrite lambda.");
            Assert.Greater(math.length(state.LambdaRootOrientation[0]), 0.1f, "RootOrientation must accumulate (lambda + dLambda) rather than overwrite lambda.");
            Assert.AreEqual(7.25f, state.LambdaGrabPin[0], 1e-6f, "Empty GrabPin projection must not silently clear stale lambda without Prepare/Clear.");
        }

        [Test]
        public void HairProfileAndSolverConfig_SanitizedEnforcesBoundsAndFiniteness()
        {
            HairProfile lowProfile = HairProfile.Default;
            lowProfile.StiffnessScale = 0.01f;
            lowProfile.RestDarbouxCurvature = new float3(float.NaN, 1.0f, 0.0f);
            HairProfile lowSanitized = lowProfile.Sanitized();
            Assert.AreEqual(HairProfile.MinStiffnessScale, lowSanitized.StiffnessScale, 1e-6f);
            AssertFloat3Close(float3.zero, lowSanitized.RestDarbouxCurvature, 1e-6f);

            HairProfile highProfile = HairProfile.Default;
            highProfile.StiffnessScale = 10.0f;
            highProfile.RestDarbouxCurvature = new float3(0.0f, float.PositiveInfinity, 0.0f);
            HairProfile highSanitized = highProfile.Sanitized();
            Assert.AreEqual(HairProfile.MaxStiffnessScale, highSanitized.StiffnessScale, 1e-6f);
            AssertFloat3Close(float3.zero, highSanitized.RestDarbouxCurvature, 1e-6f);

            HairProfile validCurvatureProfile = HairProfile.Default;
            validCurvatureProfile.StiffnessScale = float.NaN;
            validCurvatureProfile.RestDarbouxCurvature = new float3(0.5f, -0.25f, 0.1f);
            HairProfile validSanitized = validCurvatureProfile.Sanitized();
            Assert.AreEqual(1.0f, validSanitized.StiffnessScale, 1e-6f);
            AssertFloat3Close(new float3(0.5f, -0.25f, 0.1f), validSanitized.RestDarbouxCurvature, 1e-6f);

            SolverConfig badConfig = SolverConfig.Default;
            badConfig.Gravity = new float3(0.0f, float.NaN, 0.0f);
            badConfig.RootOrientationCompliance = 0.0f;
            SolverConfig sanitizedConfig = badConfig.Sanitized();
            AssertFloat3Close(SolverConfig.Default.Gravity, sanitizedConfig.Gravity, 1e-6f);
            Assert.GreaterOrEqual(sanitizedConfig.RootOrientationCompliance, SolverConfig.MinRootOrientationCompliance);
            Assert.Greater(sanitizedConfig.RootOrientationCompliance, 0.0f);

            SolverConfig infGravityConfig = SolverConfig.Default;
            infGravityConfig.Gravity = new float3(float.NegativeInfinity, -9.81f, 0.0f);
            infGravityConfig.RootOrientationCompliance = float.NaN;
            SolverConfig sanitizedInfConfig = infGravityConfig.Sanitized();
            AssertFloat3Close(SolverConfig.Default.Gravity, sanitizedInfConfig.Gravity, 1e-6f);
            Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, sanitizedInfConfig.RootOrientationCompliance, 1e-9f);

            SolverConfig negInfRootConfig = SolverConfig.Default;
            negInfRootConfig.RootOrientationCompliance = float.NegativeInfinity;
            SolverConfig sanitizedNegInfConfig = negInfRootConfig.Sanitized();
            Assert.AreEqual(SolverConfig.Default.RootOrientationCompliance, sanitizedNegInfConfig.RootOrientationCompliance, 1e-9f);

            SolverConfig freePivotConfig = SolverConfig.Default;
            freePivotConfig.RootOrientationCompliance = float.PositiveInfinity;
            SolverConfig sanitizedFreePivotConfig = freePivotConfig.Sanitized();
            Assert.IsTrue(float.IsPositiveInfinity(sanitizedFreePivotConfig.RootOrientationCompliance));
        }

        [Test]
        public void PonytailSolver_StepFrameHandlesHugeDeltaTimeWithoutIntOverflow()
        {
            SolverConfig config = SolverConfig.Default;
            using var solver = new PonytailSolver(HairProfile.Default, config, TieFrame.Identity, Allocator.Temp);
            TieFramePair pair = TieFramePair.Stationary(TieFrame.Identity);

            int stepsHuge = solver.StepFrame(1.0e9f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(config.MaxSubstepsPerFrame, stepsHuge);
            Assert.IsTrue(math.isfinite(solver.TimeAccumulator));
            Assert.GreaterOrEqual(solver.TimeAccumulator, 0.0f);
            Assert.Less(solver.TimeAccumulator, config.FixedSubstepDt);

            int stepsExtreme = solver.StepFrame(1.0e20f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(config.MaxSubstepsPerFrame, stepsExtreme);
            Assert.IsTrue(math.isfinite(solver.TimeAccumulator));
            Assert.Less(solver.TimeAccumulator, config.FixedSubstepDt);
        }

        [Test]
        public void PonytailSolver_TopologyChangeResetsAccumulatorsAndTieFrame()
        {
            HairProfile initialProfile = HairProfile.Default;
            initialProfile.RodCount = 2;
            initialProfile.SegmentsPerRod = 8;

            using var solver = new PonytailSolver(initialProfile, SolverConfig.Default, TieFrame.Identity, Allocator.Temp);
            TieFramePair pair = TieFramePair.Stationary(new TieFrame(new float3(0.1f, 1.2f, 0.0f), quaternion.identity));
            solver.StepFrame(0.01f, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            Assert.Greater(solver.TimeAccumulator, 0.0f);
            Assert.Greater(solver.TotalSimulatedTime, 0.0);
            Assert.Greater(solver.LastSubstepCount, 0);

            HairProfile resizedProfile = initialProfile;
            resizedProfile.RodCount = 4;
            resizedProfile.SegmentsPerRod = 12;

            TieFrame resetFrame = new TieFrame(new float3(0.5f, 1.6f, -0.2f), quaternion.RotateY(math.radians(30.0f)));
            solver.UpdateProfile(resizedProfile, resetFrame);

            Assert.AreEqual(0.0f, solver.TimeAccumulator, 1e-7f);
            Assert.AreEqual(0.0, solver.TotalSimulatedTime, 1e-9);
            Assert.AreEqual(0, solver.LastSubstepCount);
            AssertFloat3Close(resetFrame.Position, solver.LastEvaluatedTieFrame.Position, 1e-6f);
            Assert.AreEqual(4, solver.State.RodCount);
            Assert.AreEqual(12, solver.State.SegmentsPerRod);
        }

        [Test]
        public void PonytailSolverAndState_ShortCustomRootOffsetsThrowsArgumentException()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 6;

            using var solver = new PonytailSolver(profile, SolverConfig.Default, TieFrame.Identity, Allocator.Temp);
            using var shortOffsets = new NativeArray<float3>(2, Allocator.Temp);

            Assert.Throws<ArgumentException>(() => solver.State.ResetPose(TieFrame.Identity, shortOffsets));

            TieFramePair badPair = TieFramePair.Stationary(TieFrame.Identity, shortOffsets);
            Assert.Throws<ArgumentException>(() =>
                solver.StepSubsteps(1, SolverConfig.Default.FixedSubstepDt, badPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
            Assert.Throws<ArgumentException>(() =>
                solver.StepFrame(1.0f / 60.0f, badPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty));
        }

        [Test]
        public void WindField_EvaluatesBaseVelocityAndDeterministicTurbulence()
        {
            AssertFloat3Close(float3.zero, WindField.Calm.SampleVelocity(new float3(1.0f, 2.0f, 3.0f)), 1e-6f);

            WindField steadyWind = new WindField
            {
                BaseVelocity = new float3(2.5f, -0.5f, 1.25f),
                TurbulenceAmplitude = 0.0f,
                TurbulenceFrequency = 2.0f,
                Time = 0.5f
            };
            AssertFloat3Close(steadyWind.BaseVelocity, steadyWind.SampleVelocity(new float3(0.3f, 1.1f, -0.4f), 0.1f), 1e-6f);

            WindField turbulentWind = new WindField
            {
                BaseVelocity = new float3(1.0f, 0.0f, -0.5f),
                TurbulenceAmplitude = 0.8f,
                TurbulenceFrequency = 1.5f,
                Time = 0.25f
            };

            float3 posA = new float3(0.2f, 1.4f, -0.1f);
            float timeOffset = 0.05f;
            float t = (turbulentWind.Time + timeOffset) * turbulentWind.TurbulenceFrequency * (2.0f * math.PI);
            float3 spatial = posA * 3.1f;
            float3 expectedGust = new float3(
                math.sin(t + spatial.y + spatial.z * 0.7f),
                math.sin(t * 0.73f + spatial.x * 1.1f + 1.3f) * 0.45f,
                math.cos(t * 0.89f + spatial.x * 0.8f - spatial.y * 0.6f));
            float3 expectedVel = turbulentWind.BaseVelocity + expectedGust * turbulentWind.TurbulenceAmplitude;

            float3 actualVelA = turbulentWind.SampleVelocity(posA, timeOffset);
            AssertFloat3Close(expectedVel, actualVelA, 1e-5f);

            // 空間位置・時刻が変わると乱流成分が変化する
            float3 actualVelB = turbulentWind.SampleVelocity(posA + new float3(0.5f, 0.3f, 0.0f), timeOffset);
            float3 actualVelLater = turbulentWind.SampleVelocity(posA, timeOffset + 0.2f);
            Assert.Greater(math.length(actualVelB - actualVelA), 1e-3f);
            Assert.Greater(math.length(actualVelLater - actualVelA), 1e-3f);
        }

        [Test]
        public void BodySdfRigPair_EvaluatePrimitiveValidatesActiveIndexRange()
        {
            BodySdfRigPair emptyRig = BodySdfRigPair.Empty;
            Assert.Throws<ArgumentOutOfRangeException>(() => emptyRig.EvaluatePrimitive(0, 0.5f));
            Assert.Throws<ArgumentOutOfRangeException>(() => emptyRig.EvaluatePrimitive(-1, 0.5f));

            BodySdfRigPair rig = BodySdfRigPair.Empty;
            rig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.1f, 0.1f, 0.1f)),
                Curr = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.1f, 0.1f, 0.1f))
            });

            Assert.DoesNotThrow(() => rig.EvaluatePrimitive(0, 0.5f));
            Assert.Throws<ArgumentOutOfRangeException>(() => rig.EvaluatePrimitive(1, 0.5f));
            Assert.Throws<ArgumentOutOfRangeException>(() => rig.EvaluatePrimitive(BodySdfRigPair.MaxPrimitives - 1, 0.5f));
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
