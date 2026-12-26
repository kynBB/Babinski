using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Interaction;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// Issue #15（Stage 2 直接インタラクション：掴み＆すり抜け・撫で／かき分け・頭ドラッグ振り）の自動検証スイート。
    /// 完全合成フィクスチャ上で以下を検証する:
    /// - レイキャスト最寄り自由節ピッキング＆最大4本つまみクラスタ構築（第0固定根元除外）
    /// - 複数ロッド掴みクラスタのサブステップ補間追従・非伸縮性維持・保持限界超過時の自然すり抜け＆再掴み復帰
    /// - 指球体によるかき分けおよび手のひら球体による肩前運びでのボディ SDF 貫通ゼロ・速度クランプ・非伸縮性
    /// - 頭ドラッグドライバの角速度・角加速度ハードクランプ・可動域ガード・NaN 耐性・1フレーム遅延ゼロ同期
    /// </summary>
    public sealed class Phase4Stage2InteractionTests
    {
        [Test]
        public void Stage2RayPicker_SelectsClosestFreeNodeAndPinchClusterIgnoringPinnedRoot()
        {
            HairProfile profile = HairProfile.Default; // R=16, N=20, L=0.40 m
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, -0.10f), quaternion.LookRotationSafe(new float3(0.0f, 0.0f, -1.0f), new float3(0.0f, 1.0f, 0.0f)));
            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            // 1. 固定根元（第0粒子）へまっすぐレイを撃っても第0粒子は選ばれず、必ず自由節（i >= 1）が選ばれること
            float3 rootPos = state.Positions[state.GetNodeIndex(0, 0)];
            float3 rayOrigin = rootPos + new float3(0.40f, 0.0f, 0.0f);
            float3 rayDir = new float3(-1.0f, 0.0f, 0.0f);
            GrabPickHit rootRayHit = Stage2RayPicker.PickClosestNode(state, rayOrigin, rayDir, maxPickRadiusMeters: 0.06f);

            Assert.IsTrue(rootRayHit.Valid);
            Assert.GreaterOrEqual(rootRayHit.NodeIndex, 1, "Pinned root node (index 0) must never be picked.");

            // 2. 中腹ノード狙いで最寄り自由節を選び、近接最大4本の異なるロッドからなるつまみクラスタを構築できること
            int targetNode = profile.SegmentsPerRod / 2;
            float3 midPos = state.Positions[state.GetNodeIndex(0, targetNode)];
            GrabPickHit midHit = Stage2RayPicker.PickClosestNode(
                state,
                midPos + new float3(0.50f, 0.0f, 0.0f),
                new float3(-1.0f, 0.0f, 0.0f),
                maxPickRadiusMeters: 0.06f);

            Assert.IsTrue(midHit.Valid);
            Assert.LessOrEqual(midHit.DistanceToRay, 0.03f);

            GrabPinCluster cluster = Stage2RayPicker.BuildPinchCluster(state, midHit, maxClusterPins: 4, clusterRadiusMeters: 0.04f);
            Assert.AreEqual(4, cluster.Count, "Dense 16-rod bundle should yield 4 distinct rods in pinch cluster.");

            cluster.GetSlot(0, out int r0, out int n0, out float3 off0);
            cluster.GetSlot(1, out int r1, out int n1, out float3 _);
            cluster.GetSlot(2, out int r2, out int n2, out float3 _);
            cluster.GetSlot(3, out int r3, out int n3, out float3 _);

            Assert.AreEqual(midHit.RodIndex, r0);
            Assert.AreEqual(midHit.NodeIndex, n0);
            Assert.AreEqual(0.0f, math.length(off0), 1e-6f);
            Assert.AreNotEqual(r0, r1);
            Assert.AreNotEqual(r0, r2);
            Assert.AreNotEqual(r1, r2);
            Assert.AreNotEqual(r2, r3);
            Assert.GreaterOrEqual(n1, 1);
            Assert.GreaterOrEqual(n2, 1);
            Assert.GreaterOrEqual(n3, 1);

            // 3. NaN レイや遠く外れたレイは安全に未ヒットを返すこと
            GrabPickHit missHit = Stage2RayPicker.PickClosestNode(state, new float3(5.0f, 5.0f, 5.0f), new float3(0.0f, 1.0f, 0.0f), 0.05f);
            Assert.IsFalse(missHit.Valid);

            GrabPickHit nanHit = Stage2RayPicker.PickClosestNode(state, new float3(float.NaN, 0.0f, 0.0f), new float3(0.0f, 0.0f, -1.0f), 0.05f);
            Assert.IsFalse(nanHit.Valid);
        }

        [Test]
        public void Stage2GrabCluster_InterpolatedPullLiftsSmoothlyAndSlipsFreeAboveMaxTension()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 6;
            profile.SegmentsPerRod = 16;
            profile.LengthMeters = 0.36f;

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            const float frameDt = 1.0f / 60.0f;

            // 重力下で静定
            for (int f = 0; f < 30; f++)
            {
                solver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            }

            // 中腹〜毛先寄りの節をレイピックして 4 本クラスタで掴む
            int pickNode = 13;
            float3 targetSample = solver.State.Positions[solver.State.GetNodeIndex(0, pickNode)];
            GrabPickHit hit = Stage2RayPicker.PickClosestNode(
                solver.State,
                targetSample + new float3(0.40f, 0.0f, 0.0f),
                new float3(-1.0f, 0.0f, 0.0f),
                maxPickRadiusMeters: 0.06f);
            Assert.IsTrue(hit.Valid);

            GrabPinCluster cluster = Stage2RayPicker.BuildPinchCluster(solver.State, hit, maxClusterPins: 4, clusterRadiusMeters: 0.06f);
            Assert.GreaterOrEqual(cluster.Count, 2);

            float initialY = cluster.AnchorWorldPos.y;
            float3 gentleLiftGoal = tie.Position + new float3(0.14f, -0.14f, 0.14f);
            float maxLengthError = 0.0f;

            // 1. 届く範囲へ滑らかに持ち上げる -> 保持したまま持ち上がり、すり抜けない
            for (int f = 0; f < 28; f++)
            {
                cluster.PrevAnchorWorldPos = cluster.AnchorWorldPos;
                cluster.AnchorWorldPos = Stage2RayPicker.StepGrabAnchor(cluster.AnchorWorldPos, gentleLiftGoal, frameDt, maxSpeedMetersPerSec: 3.5f);

                Stage2Input stage2 = Stage2Input.Empty;
                cluster.WriteToStage2Input(ref stage2, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);

                solver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
            }

            cluster.GetSlot(0, out int primaryRod, out int primaryNode, out _);
            float liftedY = solver.State.Positions[solver.State.GetNodeIndex(primaryRod, primaryNode)].y;
            Assert.Greater(liftedY, initialY + 0.05f, "Grab cluster should lift ponytail smoothly within reach.");
            Assert.AreEqual(0, solver.State.GrabPinSlipped[0], "Gentle lift within reach must not slip.");

            // 2. 全長 L=0.36 m を大きく超える位置（距離 0.90 m）へ強く引っ張る -> 張力超過ですり抜け解除
            float3 overstretchGoal = tie.Position + new float3(0.90f, 0.10f, 0.0f);
            for (int f = 0; f < 24; f++)
            {
                cluster.PrevAnchorWorldPos = cluster.AnchorWorldPos;
                cluster.AnchorWorldPos = Stage2RayPicker.StepGrabAnchor(cluster.AnchorWorldPos, overstretchGoal, frameDt, maxSpeedMetersPerSec: 4.5f);

                Stage2Input stage2 = Stage2Input.Empty;
                cluster.WriteToStage2Input(ref stage2, compliance: 0.001f, maxTensionNewtons: 1.5f, active: true);

                solver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
            }

            int slippedCount = 0;
            for (int p = 0; p < cluster.Count; p++)
            {
                if (solver.State.GrabPinSlipped[p] != 0)
                {
                    slippedCount++;
                }
            }

            Assert.AreEqual(cluster.Count, slippedCount, "All overstretched grab pins should slip free above MaxTensionNewtons.");
            Assert.Less(maxLengthError, 0.005f, $"Grab & slip must preserve inextensibility (<0.5%), measured {maxLengthError:P3}.");

            // 3. 離す（Stage2Input.Empty）と全スロットのすり抜けフラグがリセットされ再掴み可能に戻る
            solver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            for (int p = 0; p < cluster.Count; p++)
            {
                Assert.AreEqual(0, solver.State.GrabPinSlipped[p]);
            }
        }

        [Test]
        public void Stage2DynamicSphere_FingerPartsAndPalmCarriesHairOverShoulderWithoutBodyPenetration()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);
            BodySdfRigPair bodyRig = BodySdfBoneRigBuilder.BuildRigPair(restPose, restPose, fit);

            HairProfile hairProfile = HairProfile.Default;
            hairProfile.RodCount = 6;
            hairProfile.SegmentsPerRod = 18;
            hairProfile.LengthMeters = 0.42f;

            SolverConfig solverConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref solverConfig);

            TieFrame tie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, tieElevationDegrees: 10.0f);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(hairProfile, solverConfig, tie, Allocator.Temp);
            const float frameDt = 1.0f / 60.0f;

            // 1. 重力下で背中側（-Z）へ自然垂下させる
            for (int f = 0; f < 35; f++)
            {
                solver.StepFrame(frameDt, stationaryTie, bodyRig, WindField.Calm, Stage2Input.Empty);
            }

            int lowerMidNode = (hairProfile.SegmentsPerRod * 2) / 3;
            float3 centroidBefore = ComputeNodeCentroid(solver.State, lowerMidNode);

            // 2. 指プリセット球体（r=2.2cm）で毛束中央を横切るように割り・かき分け操作
            DynamicSphereMotionConfig fingerCfg = DynamicSphereMotionConfig.Finger;
            DynamicSphereMotionState sphereState = DynamicSphereMotionState.Inactive;
            float3 fingerStart = centroidBefore + new float3(0.0f, 0.02f, -0.06f);
            float3 fingerEnd = centroidBefore + new float3(0.0f, 0.02f, 0.02f);
            DynamicSphereDriver.Begin(ref sphereState, fingerStart, fingerCfg, bodyRig);

            float maxBodyPenetration = 0.0f;
            float maxLengthError = 0.0f;

            for (int f = 1; f <= 16; f++)
            {
                float u = f / 16.0f;
                float3 desired = math.lerp(fingerStart, fingerEnd, u);
                DynamicSphereInput sphereInput = DynamicSphereDriver.Step(ref sphereState, desired, frameDt, fingerCfg, bodyRig);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, sphereInput);

                solver.StepFrame(frameDt, stationaryTie, bodyRig, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters));
                maxBodyPenetration = math.max(maxBodyPenetration, MeasureMaxBodyPenetration(solver.State, bodyRig, 1.0f));
            }

            // 3. 手のひらプリセット球体（r=5.5cm）へ切り替え、背中側から右肩越しに前方（+X, +Z）へ毛束を運ぶ
            DynamicSphereMotionConfig palmCfg = DynamicSphereMotionConfig.Palm;
            float3 palmStart = centroidBefore + new float3(-0.04f, 0.04f, -0.06f);
            float3 palmMid = new float3(0.14f, centroidBefore.y + 0.04f, -0.06f);
            float3 palmFront = new float3(0.16f, centroidBefore.y - 0.02f, 0.08f);

            DynamicSphereDriver.Begin(ref sphereState, palmStart, palmCfg, bodyRig);

            for (int f = 1; f <= 48; f++)
            {
                float u = f / 48.0f;
                float3 desired = u < 0.5f
                    ? math.lerp(palmStart, palmMid, u * 2.0f)
                    : math.lerp(palmMid, palmFront, (u - 0.5f) * 2.0f);

                DynamicSphereInput sphereInput = DynamicSphereDriver.Step(ref sphereState, desired, frameDt, palmCfg, bodyRig);
                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, sphereInput);

                solver.StepFrame(frameDt, stationaryTie, bodyRig, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters));
                maxBodyPenetration = math.max(maxBodyPenetration, MeasureMaxBodyPenetration(solver.State, bodyRig, 1.0f));
            }

            float3 centroidAfter = ComputeNodeCentroid(solver.State, lowerMidNode);

            Assert.Greater(
                centroidAfter.x,
                centroidBefore.x + 0.03f,
                $"Palm sweep should carry ponytail laterally toward right shoulder (beforeX={centroidBefore.x:F4}, afterX={centroidAfter.x:F4}).");
            Assert.Greater(
                centroidAfter.z,
                centroidBefore.z + 0.02f,
                $"Palm sweep should bring ponytail forward toward +Z over the shoulder (beforeZ={centroidBefore.z:F4}, afterZ={centroidAfter.z:F4}).");
            Assert.LessOrEqual(
                maxBodyPenetration,
                1.5e-3f,
                $"Body SDF penetration must stay near zero even when sweeping hair over shoulder with palm sphere: {maxBodyPenetration:F5} m.");
            Assert.Less(maxLengthError, 0.005f, $"Dynamic sphere interaction length error exceeded 0.5%: {maxLengthError:P3}.");
        }

        [Test]
        public void HeadDragSolver_ClampsAngularVelocityAndAccelerationUnderViolentInput()
        {
            HeadDragConfig cfg = HeadDragConfig.Default;
            HeadDragState state = HeadDragState.Zero;
            const float frameDt = 1.0f / 60.0f;

            bool observedSpeedClamp = false;
            bool observedAccelClamp = false;

            // 1. 毎フレーム +1000 deg / -1000 deg へ極端なステップ反転入力を与え続ける
            for (int f = 0; f < 60; f++)
            {
                float sign = (f % 4 < 2) ? 1.0f : -1.0f;
                HeadDragInput violent = new HeadDragInput
                {
                    TargetAnglesDeg = new float3(sign * 500.0f, sign * 1000.0f, sign * 300.0f),
                    TargetLinearOffsetMeters = new float3(sign * 2.0f, sign * 2.0f, 0.0f),
                    IsDragging = true,
                    AutoReturnOnRelease = true
                };

                HeadDragOutput output = HeadDragSolver.Step(ref state, violent, frameDt, cfg);

                Assert.IsTrue(math.all(math.isfinite(output.AnglesDeg)));
                Assert.IsTrue(math.all(math.isfinite(output.TotalHeadRotationDelta.value)));
                Assert.IsTrue(math.all(math.isfinite(output.RootPositionOffset)));

                // 解剖学的可動域上限
                Assert.LessOrEqual(math.abs(output.AnglesDeg.y), cfg.MaxYawDegrees + 1e-3f);
                Assert.GreaterOrEqual(output.AnglesDeg.x, -cfg.MaxPitchUpDegrees - 1e-3f);
                Assert.LessOrEqual(output.AnglesDeg.x, cfg.MaxPitchDownDegrees + 1e-3f);
                Assert.LessOrEqual(math.abs(output.AnglesDeg.z), cfg.MaxRollDegrees + 1e-3f);
                Assert.LessOrEqual(math.length(output.RootPositionOffset), cfg.MaxLinearOffsetMeters + 1e-4f);

                // 角速度・角加速度ハードクランプ
                Assert.LessOrEqual(output.AngularSpeedDegPerSec, cfg.MaxAngularSpeedDegPerSec + 1e-2f);
                Assert.LessOrEqual(output.AngularAccelDegPerSecSq, cfg.MaxAngularAccelDegPerSecSq + 1.0f);
                Assert.LessOrEqual(output.LinearSpeedMetersPerSec, cfg.MaxLinearSpeedMetersPerSec + 1e-3f);

                observedSpeedClamp |= output.WasAngularSpeedClamped;
                observedAccelClamp |= output.WasAngularAccelClamped;
            }

            Assert.IsTrue(observedAccelClamp, "Violent reversals must engage angular acceleration clamp.");
            Assert.IsTrue(observedSpeedClamp || math.length(state.AngularVelocityDegPerSec) <= cfg.MaxAngularSpeedDegPerSec);

            // 2. NaN 入力でも有限状態を維持すること
            HeadDragInput nanInput = new HeadDragInput
            {
                TargetAnglesDeg = new float3(float.NaN, float.PositiveInfinity, float.NegativeInfinity),
                TargetLinearOffsetMeters = new float3(float.NaN, 0.0f, 0.0f),
                IsDragging = true,
                AutoReturnOnRelease = true
            };
            HeadDragOutput nanOut = HeadDragSolver.Step(ref state, nanInput, frameDt, cfg);
            Assert.IsTrue(math.all(math.isfinite(nanOut.AnglesDeg)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.TotalHeadRotationDelta.value)));

            // 3. ドラッグ解除（AutoReturnOnRelease=true）で滑らかにニュートラルへ復帰すること
            HeadDragInput releaseInput = new HeadDragInput
            {
                TargetAnglesDeg = state.AnglesDeg,
                TargetLinearOffsetMeters = state.LinearOffsetMeters,
                IsDragging = false,
                AutoReturnOnRelease = true
            };

            HeadDragOutput released = nanOut;
            for (int f = 0; f < 90; f++)
            {
                released = HeadDragSolver.Step(ref state, releaseInput, frameDt, cfg);
            }

            Assert.Less(math.length(released.AnglesDeg), 1.0f, "Head should smoothly return to neutral after release.");
            Assert.Less(math.length(released.RootPositionOffset), 0.002f);
        }

        [Test]
        public void HeadDragIntegratedWithSolver_ViolentShakeMaintainsNumericalStabilityAndZeroLag()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile hairProfile = HairProfile.Default; // 16 rods x 20 segs
            SolverConfig solverConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref solverConfig);

            TieFrame prevTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);
            HumanoidBonePoseSnapshot prevPose = restPose;

            using var solver = new PonytailSolver(hairProfile, solverConfig, prevTie, Allocator.Temp);

            HeadDragConfig headCfg = HeadDragConfig.Default;
            HeadDragState headState = HeadDragState.Zero;

            const float frameDt = 1.0f / 60.0f;
            float maxLengthError = 0.0f;
            float maxBodyPenetration = 0.0f;

            // 激しい左右首振り＋上下スウェイ（2.5 Hz 連続急反転）を 1.2 秒間実行
            for (int f = 1; f <= 72; f++)
            {
                float t = f * frameDt;
                float s = math.sin(2.0f * math.PI * 2.5f * t);
                HeadDragInput dragInput = new HeadDragInput
                {
                    TargetAnglesDeg = new float3(30.0f * math.cos(2.0f * math.PI * 1.8f * t), s >= 0.0f ? 75.0f : -75.0f, 18.0f * s),
                    TargetLinearOffsetMeters = new float3(0.04f * s, 0.04f * math.sin(2.0f * math.PI * 2.6f * t), 0.0f),
                    IsDragging = true,
                    AutoReturnOnRelease = true
                };

                HeadDragOutput headOut = HeadDragSolver.Step(ref headState, dragInput, frameDt, headCfg);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, headOut.HumanoidDelta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);

                TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                solver.StepFrame(frameDt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters));
                maxBodyPenetration = math.max(maxBodyPenetration, MeasureMaxBodyPenetration(solver.State, sdfPair, 1.0f));

                // 1 フレーム遅延ゼロ検証：全ガイドロッド根元が現在フレーム TieFrame に厳密一致
                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    float3 expectedRoot = currTie.TransformPoint(solver.State.DefaultRodRootOffsets[r]);
                    float3 actualRoot = solver.State.Positions[solver.State.GetNodeIndex(r, 0)];
                    Assert.LessOrEqual(math.distance(expectedRoot, actualRoot), 1e-4f, "HeadDrag must maintain zero 1-frame lag at TieFrame.");
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.Less(maxLengthError, 0.005f, $"Violent head drag length error exceeded 0.5%: {maxLengthError:P3}");
            Assert.LessOrEqual(maxBodyPenetration, 1.5e-3f, $"Violent head drag body penetration exceeded tolerance: {maxBodyPenetration:F5} m");
        }

        private static float3 ComputeNodeCentroid(PonytailState state, int localNodeIndex)
        {
            float3 sum = float3.zero;
            for (int r = 0; r < state.RodCount; r++)
            {
                sum += state.Positions[state.GetNodeIndex(r, localNodeIndex)];
            }

            return sum / math.max(1, state.RodCount);
        }

        private static float MeasureMaxBodyPenetration(PonytailState state, in BodySdfRigPair rig, float tau)
        {
            float maxPen = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    float d = BodySdfEvaluator.EvaluateDistance(rig, tau, state.Positions[idx]);
                    maxPen = math.max(maxPen, state.CollisionRadii[idx] - d);
                }
            }

            return maxPen;
        }
    }
}
