using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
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
    /// - 頭ドラッグドライバの角速度・角加速度ハードクランプ・実角度差分整合・境界テレメトリ整合・可動域ガード・NaN 耐性・1フレーム遅延ゼロ同期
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

            // 2. M1: 中腹ノード（rod 0, targetNode）を正確に狙うレイで最寄り自由節そのものが選ばれること
            int targetNode = profile.SegmentsPerRod / 2;
            float3 midPos = state.Positions[state.GetNodeIndex(0, targetNode)];
            GrabPickHit midHit = Stage2RayPicker.PickClosestNode(
                state,
                midPos + new float3(0.50f, 0.0f, 0.0f),
                new float3(-1.0f, 0.0f, 0.0f),
                maxPickRadiusMeters: 0.06f);

            Assert.IsTrue(midHit.Valid);
            Assert.AreEqual(0, midHit.RodIndex, "Ray aimed directly through rod 0 must pick rod 0.");
            Assert.AreEqual(targetNode, midHit.NodeIndex, "Ray aimed directly through targetNode must pick targetNode.");
            Assert.LessOrEqual(midHit.DistanceToRay, 1e-4f, "Direct ray hit should have near-zero distance to ray.");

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
            Assert.AreNotEqual(r0, r3);
            Assert.AreNotEqual(r1, r2);
            Assert.AreNotEqual(r1, r3);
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

            // 重力下で十分静定（1.5 s）させてから摘み持ち上げを開始し、落下途中の初撃過張力による誤スリップを防ぐ
            for (int f = 0; f < 90; f++)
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
            // initialY (~1.29 m) より +11 cm 高い y = 1.40 m へ、保持限界（1.5 N）内で滑らかに持ち上げる
            float3 gentleLiftGoal = tie.Position + new float3(0.14f, -0.10f, 0.14f);
            float maxLengthError = 0.0f;

            // 1. 届く範囲へ滑らかに（0.7 m/s）持ち上げる -> 全スロット保持したまま持ち上がり、1 本もすり抜けない
            for (int f = 0; f < 40; f++)
            {
                cluster.PrevAnchorWorldPos = cluster.AnchorWorldPos;
                cluster.AnchorWorldPos = Stage2RayPicker.StepGrabAnchor(cluster.AnchorWorldPos, gentleLiftGoal, frameDt, maxSpeedMetersPerSec: 0.7f);

                Stage2Input stage2 = Stage2Input.Empty;
                cluster.WriteToStage2Input(ref stage2, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);

                solver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters));
            }

            cluster.GetSlot(0, out int primaryRod, out int primaryNode, out _);
            float liftedY = solver.State.Positions[solver.State.GetNodeIndex(primaryRod, primaryNode)].y;
            Assert.Greater(liftedY, initialY + 0.05f, "Grab cluster should lift ponytail smoothly within reach.");
            // M1: 全アクティブスロットがすり抜けていないことを検証
            for (int p = 0; p < cluster.Count; p++)
            {
                Assert.AreEqual(0, solver.State.GrabPinSlipped[p], $"Gentle lift within reach must not slip slot {p}.");
            }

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

            // 1. 重力下で背中側（-Z）へ十分静定（3.0 s）させてから固定軌跡の指掃引を開始する
            for (int f = 0; f < 180; f++)
            {
                solver.StepFrame(frameDt, stationaryTie, bodyRig, WindField.Calm, Stage2Input.Empty);
            }

            int lowerMidNode = (hairProfile.SegmentsPerRod * 2) / 3;
            float3 centroidBefore = ComputeNodeCentroid(solver.State, lowerMidNode);

            // 2. 指プリセット球体（r=2.2cm）を毛束外表面の -X 側 5mm 外側から固定 Y-Z 座標上で +X 側へ掃引し、
            //    初期スポーン貫通の速度キックやフィードバック追従なしで毛束を進行方向（+X）へ押し分けられることを検証する
            DynamicSphereMotionConfig fingerCfg = DynamicSphereMotionConfig.Finger;
            DynamicSphereMotionState sphereState = DynamicSphereMotionState.Inactive;
            float fingerStartX = math.min(
                centroidBefore.x - 0.055f,
                ComputeClearLeftSpawnX(solver.State, centroidBefore.y, centroidBefore.z, fingerCfg.RadiusMeters, clearanceMeters: 0.005f));
            float3 fingerStart = new float3(fingerStartX, centroidBefore.y, centroidBefore.z);
            float3 fingerEnd = centroidBefore + new float3(0.030f, 0.0f, 0.0f);
            DynamicSphereDriver.Begin(ref sphereState, fingerStart, fingerCfg, bodyRig);

            float maxBodyPenetration = 0.0f;
            float maxLengthError = 0.0f;
            float fingerMaxStepAllowed = fingerCfg.Sanitized().MaxSpeedMetersPerSec * frameDt + 1e-5f;

            for (int f = 1; f <= 16; f++)
            {
                float u = f / 16.0f;
                float3 desired = math.lerp(fingerStart, fingerEnd, u);
                DynamicSphereInput sphereInput = DynamicSphereDriver.Step(ref sphereState, desired, frameDt, fingerCfg, bodyRig);
                Assert.LessOrEqual(
                    math.distance(sphereInput.CurrCenter, sphereInput.PrevCenter),
                    fingerMaxStepAllowed,
                    "Finger dynamic sphere displacement must respect MaxSpeedMetersPerSec clamp.");

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, sphereInput);

                solver.StepFrame(frameDt, stationaryTie, bodyRig, WindField.Calm, stage2);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters));
                maxBodyPenetration = math.max(maxBodyPenetration, MeasureMaxBodyPenetration(solver.State, bodyRig, 1.0f));
            }

            float3 centroidAfterFinger = ComputeNodeCentroid(solver.State, lowerMidNode);
            Assert.Greater(
                centroidAfterFinger.x,
                centroidBefore.x + 0.015f,
                $"Finger sweep should displace hair nodes along +X travel direction (beforeX={centroidBefore.x:F4}, afterFingerX={centroidAfterFinger.x:F4}).");

            // 3. M2: 手のひら開始直前の重心（centroidBeforePalm）を基準に、手のひらプリセット球体（r=5.5cm）を
            //        毛束外表面の -X 側 5mm 外側から開始して（初期スポーン貫通キックを防止）
            //        lowerMidNode の到達圏内（0.28 m）に沿って右肩越しへ横（+X）かつ前方（+Z）へ毛束を運べることを検証する
            float3 centroidBeforePalm = centroidAfterFinger;
            DynamicSphereMotionConfig palmCfg = DynamicSphereMotionConfig.Palm;
            float palmStartY = centroidBeforePalm.y;
            float palmStartZ = centroidBeforePalm.z - 0.025f;
            float palmStartX = math.min(
                centroidBeforePalm.x - 0.070f,
                ComputeClearLeftSpawnX(solver.State, palmStartY, palmStartZ, palmCfg.RadiusMeters, clearanceMeters: 0.005f));
            float3 palmStart = new float3(palmStartX, palmStartY, palmStartZ);
            float3 palmMid = new float3(centroidBeforePalm.x + 0.045f, centroidBeforePalm.y + 0.02f, centroidBeforePalm.z + 0.005f);
            float3 palmFront = new float3(centroidBeforePalm.x + 0.075f, centroidBeforePalm.y + 0.03f, centroidBeforePalm.z + 0.045f);
            float palmMaxStepAllowed = palmCfg.Sanitized().MaxSpeedMetersPerSec * frameDt + 1e-5f;

            DynamicSphereDriver.Begin(ref sphereState, palmStart, palmCfg, bodyRig);

            for (int f = 1; f <= 20; f++)
            {
                float u = f / 20.0f;
                float3 desired = u < 0.5f
                    ? math.lerp(palmStart, palmMid, u * 2.0f)
                    : math.lerp(palmMid, palmFront, (u - 0.5f) * 2.0f);

                DynamicSphereInput sphereInput = DynamicSphereDriver.Step(ref sphereState, desired, frameDt, palmCfg, bodyRig);
                Assert.LessOrEqual(
                    math.distance(sphereInput.CurrCenter, sphereInput.PrevCenter),
                    palmMaxStepAllowed,
                    "Palm dynamic sphere displacement must respect MaxSpeedMetersPerSec clamp.");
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
                centroidBeforePalm.x + 0.03f,
                $"Palm sweep should carry ponytail laterally toward right shoulder relative to pre-palm centroid (beforePalmX={centroidBeforePalm.x:F4}, afterX={centroidAfter.x:F4}).");
            Assert.Greater(
                centroidAfter.z,
                centroidBeforePalm.z + 0.02f,
                $"Palm sweep should bring ponytail forward toward +Z over the shoulder relative to pre-palm centroid (beforePalmZ={centroidBeforePalm.z:F4}, afterZ={centroidAfter.z:F4}).");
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
            int nonBoundStopFrames = 0;
            float maxMeasuredFrameAngSpeed = 0.0f;
            // prevOutputAngles を原点固定ではなく初期状態（state.AnglesDeg）起点で初期化し、非零初期状態でも初回フレームの出力角度差分が正しく計算されるようにする
            float3 prevOutputAngles = state.AnglesDeg;

            // 1. +1000 deg / -1000 deg への極端なフルスイング反転（15フレーム保持）を与え、角加速度・角速度クランプ双方を発火させる
            for (int f = 0; f < 60; f++)
            {
                float3 prevStateAngles = state.AnglesDeg;
                float3 prevStateAngVel = state.AngularVelocityDegPerSec;

                float sign = (f % 30 < 15) ? 1.0f : -1.0f;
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

                // 角速度・駆動角加速度ハードクランプ（出力メトリクス）
                // 契約: MaxAngularAccelDegPerSecSq は駆動加速度へ適用され、非境界停止フレーム（!WasAngularBoundVelocityZeroed）
                // での実効角加速度を厳密に上界づける。可動域境界での外向き角速度ゼロ化（非弾性停止）は対象外。
                Assert.LessOrEqual(output.AngularSpeedDegPerSec, cfg.MaxAngularSpeedDegPerSec + 1e-2f);
                Assert.LessOrEqual(output.LinearSpeedMetersPerSec, cfg.MaxLinearSpeedMetersPerSec + 1e-3f);

                // Issue #41 回帰: 出力メトリクス任せにせず、前フレーム実角度・実角速度差分との整合を独立検証する
                float measuredStateAngSpeed = math.length(state.AnglesDeg - prevStateAngles) / frameDt;
                float measuredStateAngAccel = math.length(state.AngularVelocityDegPerSec - prevStateAngVel) / frameDt;
                float measuredOutputPitchYawSpeed = math.length(output.AnglesDeg.xy - prevOutputAngles.xy) / frameDt;
                maxMeasuredFrameAngSpeed = math.max(maxMeasuredFrameAngSpeed, measuredStateAngSpeed);

                Assert.LessOrEqual(
                    measuredStateAngSpeed,
                    cfg.MaxAngularSpeedDegPerSec + 1e-2f,
                    $"Actual frame angle delta speed ({measuredStateAngSpeed:F2} deg/s) exceeded clamp at frame {f}.");
                if (!output.WasAngularBoundVelocityZeroed)
                {
                    nonBoundStopFrames++;
                    Assert.LessOrEqual(output.AngularAccelDegPerSecSq, cfg.MaxAngularAccelDegPerSecSq + 1.0f);
                    Assert.LessOrEqual(
                        measuredStateAngAccel,
                        cfg.MaxAngularAccelDegPerSecSq + 1.0f,
                        $"Actual frame angular velocity delta accel ({measuredStateAngAccel:F2} deg/s^2) exceeded clamp at frame {f}.");
                }
                Assert.LessOrEqual(
                    measuredOutputPitchYawSpeed,
                    cfg.MaxAngularSpeedDegPerSec + 1e-2f,
                    $"Actual output pitch/yaw delta speed ({measuredOutputPitchYawSpeed:F2} deg/s) exceeded clamp at frame {f}.");

                prevOutputAngles = output.AnglesDeg;
                observedSpeedClamp |= output.WasAngularSpeedClamped;
                observedAccelClamp |= output.WasAngularAccelClamped;
            }

            // 仕様外のテストカバレッジ下限: 全 60 フレーム（60 Hz で 15 フレーム半周期 × 4 回）のうち
            // 角加速度クランプ検証は非境界停止フレーム（!WasAngularBoundVelocityZeroed）のみが対象となるため、
            // 反転ピーク付近での短時間の境界停止余地（最大 10 フレーム、<= 10 フレーム）を許容しつつ検証が空振りしない >= 50 フレーム（約 83.3% 以上）を要求する。
            Assert.GreaterOrEqual(nonBoundStopFrames, 50, "Majority of violent swing frames must be non-bound-stop frames subject to angular accel clamp.");
            Assert.IsTrue(observedAccelClamp, "Violent reversals must engage angular acceleration clamp.");
            Assert.IsTrue(observedSpeedClamp, "Sustained full-range violent swings must engage angular speed clamp.");
            // 仕様外のテスト活性（非静止）下限: Default 設定（MaxAngularSpeed=540 deg/s, MaxAngularAccel=4500 deg/s^2）では
            // 静止から上限速度到達まで 540/4500 = 0.12 s（約 7.2 フレーム）であり、15 フレーム半周期内で十分到達するため
            // 上限の 50%（270 deg/s）を要求して、動かず上限クランプだけ空振り PASS する退化実装を排除する。
            Assert.Greater(
                maxMeasuredFrameAngSpeed,
                cfg.MaxAngularSpeedDegPerSec * 0.5f,
                $"Actual angle delta speed must reflect genuine swing motion rather than remaining near zero (max={maxMeasuredFrameAngSpeed:F2} deg/s).");

            // 2. M3: NaN 入力でも出力（HumanoidDelta・RootPositionOffset・各回転）および state の角度・並進すべてが有限であること
            HeadDragInput nanInput = new HeadDragInput
            {
                TargetAnglesDeg = new float3(float.NaN, float.PositiveInfinity, float.NegativeInfinity),
                TargetLinearOffsetMeters = new float3(float.NaN, float.PositiveInfinity, float.NegativeInfinity),
                IsDragging = true,
                AutoReturnOnRelease = true
            };
            HeadDragOutput nanOut = HeadDragSolver.Step(ref state, nanInput, frameDt, cfg);
            Assert.IsTrue(math.all(math.isfinite(nanOut.AnglesDeg)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.TotalHeadRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.RootPositionOffset)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.RootPositionOffset)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.RootRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.SpineRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.ChestRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.NeckRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanOut.HumanoidDelta.HeadRotationDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(state.AnglesDeg)));
            Assert.IsTrue(math.all(math.isfinite(state.AngularVelocityDegPerSec)));
            Assert.IsTrue(math.all(math.isfinite(state.LinearOffsetMeters)));
            Assert.IsTrue(math.all(math.isfinite(state.LinearVelocityMetersPerSec)));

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
        public void HeadDragSolver_AngularAccelTelemetryMatchesPostClampVelocityAtBounds()
        {
            // Issue #41 回帰:
            // 可動域境界で ClampAnglesAndVelocityAtBounds が外向き角速度をゼロ化した際、
            // LastAngularAccelDegPerSecSq / AngularAccelDegPerSecSq が並進側と対称に
            // クランプ後の実速度変化 (nextVel - prevVel) / subDt と厳密一致することを検証する。
            HeadDragConfig cfg = HeadDragConfig.Default;
            // 仕様／HeadDragConfig 由来の設定値ではなく、HeadDragSolver.MaxInternalStepSeconds（1/240 s）に合わせて
            // subSteps == 1（subDt == singleSubstepDt）で実行させるための固定刻み幅。
            // 複数サブステップに分かれると後続の境界保持サブステップで LastAngularAccelDegPerSecSq / LastLinearAccelMetersPerSecSq が
            // 0 で上書きされるため単一サブステップを保証している。なお後続アサートの絶対許容（角 1e-2f / 並進 1e-3f）は
            // この 1/240 s 刻みでの出力スケール（約 28,800 deg/s^2 / 約 120 m/s^2）に対する float32 丸めマージン。
            const float singleSubstepDt = 1.0f / 240.0f;

            HeadDragState state = HeadDragState.Zero;
            state.AnglesDeg = new float3(0.0f, cfg.MaxYawDegrees, 0.0f);
            state.AngularVelocityDegPerSec = new float3(0.0f, 120.0f, 0.0f);
            state.LinearOffsetMeters = new float3(cfg.MaxLinearOffsetMeters, 0.0f, 0.0f);
            state.LinearVelocityMetersPerSec = new float3(0.5f, 0.0f, 0.0f);

            HeadDragInput pushIntoBound = new HeadDragInput
            {
                TargetAnglesDeg = new float3(0.0f, cfg.MaxYawDegrees + 50.0f, 0.0f),
                TargetLinearOffsetMeters = new float3(cfg.MaxLinearOffsetMeters + 0.10f, 0.0f, 0.0f),
                IsDragging = true,
                AutoReturnOnRelease = false
            };

            float3 prevAngVel = state.AngularVelocityDegPerSec;
            float3 prevLinVel = state.LinearVelocityMetersPerSec;
            HeadDragOutput clampStep = HeadDragSolver.Step(ref state, pushIntoBound, singleSubstepDt, cfg);

            Assert.AreEqual(cfg.MaxYawDegrees, state.AnglesDeg.y, 1e-5f);
            Assert.AreEqual(0.0f, state.AngularVelocityDegPerSec.y, 1e-6f, "Outward yaw velocity must be clamped to 0 at MaxYawDegrees.");
            Assert.AreEqual(0.0f, state.LinearVelocityMetersPerSec.x, 1e-6f, "Outward linear velocity must be clamped to 0 at MaxLinearOffsetMeters.");

            float expectedYawAccel = (state.AngularVelocityDegPerSec.y - prevAngVel.y) / singleSubstepDt;
            float expectedLinAccel = (state.LinearVelocityMetersPerSec.x - prevLinVel.x) / singleSubstepDt;
            Assert.AreEqual(
                expectedYawAccel,
                state.LastAngularAccelDegPerSecSq.y,
                1e-2f,
                "LastAngularAccelDegPerSecSq must reflect post-clamp velocity change symmetrically with linear acceleration.");
            Assert.AreEqual(
                math.length(state.LastAngularAccelDegPerSecSq),
                clampStep.AngularAccelDegPerSecSq,
                1e-2f,
                "HeadDragOutput.AngularAccelDegPerSecSq must match LastAngularAccelDegPerSecSq magnitude.");
            Assert.IsTrue(clampStep.WasAngularBoundVelocityZeroed, "Bound-stop step must set WasAngularBoundVelocityZeroed.");
            Assert.Greater(
                clampStep.AngularAccelDegPerSecSq,
                cfg.MaxAngularAccelDegPerSecSq,
                "Inelastic bound-stop deceleration is exempt from MaxAngularAccelDegPerSecSq so telemetry matches post-clamp velocity change.");
            Assert.AreEqual(
                expectedLinAccel,
                state.LastLinearAccelMetersPerSecSq.x,
                1e-3f);

            // 境界に張り付き続ける次サブステップでは角・並進ともに速度変化ゼロ -> 実効加速度ゼロとなること
            HeadDragOutput heldStep = HeadDragSolver.Step(ref state, pushIntoBound, singleSubstepDt, cfg);
            Assert.IsFalse(heldStep.WasAngularBoundVelocityZeroed, "Held bound state already has 0 outward velocity.");
            Assert.AreEqual(0.0f, math.length(state.LastAngularAccelDegPerSecSq), 1e-5f, "Held bound state must report 0 angular acceleration.");
            Assert.AreEqual(0.0f, heldStep.AngularAccelDegPerSecSq, 1e-5f, "Held bound output must report 0 angular acceleration.");
            Assert.AreEqual(0.0f, math.length(state.LastLinearAccelMetersPerSecSq), 1e-5f, "Held bound state must report 0 linear acceleration.");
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

        [Test]
        public void Stage2DynamicSphere_CapsuleSegmentClosestPoint_PushesMidpointExactAndBlocksThinFingerTunneling()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 2;
            profile.RootRadiusMeters = 0.005f;
            profile.MidRadiusMeters = 0.005f;
            profile.TipRadiusMeters = 0.005f;

            // 1. 中点（t=0.5）での押し出し量が各端点 2 * pen * wA / (wA + wB) になり、1回射影で中点が厳密に pen だけ動くこと
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                int idx0 = state.GetNodeIndex(0, 0);
                int idxA = state.GetNodeIndex(0, 1);
                int idxB = state.GetNodeIndex(0, 2);
                state.Positions[idx0] = new float3(-1.0f, 1.0f, 0.0f);
                state.PrevPositions[idx0] = state.Positions[idx0];

                float3 xA = new float3(0.0f, 1.0f, 0.0f);
                float3 xB = new float3(0.12f, 1.0f, 0.0f);
                state.Positions[idxA] = xA;
                state.PrevPositions[idxA] = xA;
                state.Positions[idxB] = xB;
                state.PrevPositions[idxB] = xB;

                float wA = state.InvMasses[idxA];
                float wB = state.InvMasses[idxB];
                Assert.Greater(wA, 0.0f);
                Assert.Greater(wB, 0.0f);

                const float sphereRadius = 0.015f;
                const float pen = 0.010f; // minDist = 0.020, dist = 0.010 -> pen = 0.010
                float3 sphereCenter = new float3(0.06f, 0.990f, 0.0f);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = sphereCenter,
                    CurrCenter = sphereCenter,
                    Radius = sphereRadius,
                    Friction = 0.0f,
                    Active = true
                });

                Stage2Constraints.ProjectDynamicSpheres(state, stage2, 0.0f, 1.0f);

                float expectedPushA = 2.0f * pen * wA / (wA + wB);
                float expectedPushB = 2.0f * pen * wB / (wA + wB);
                float3 midAfter = 0.5f * (state.Positions[idxA] + state.Positions[idxB]);

                Assert.AreEqual(xA.y + expectedPushA, state.Positions[idxA].y, 1e-5f, "Endpoint A midpoint push must match 2 * pen * wA / (wA + wB).");
                Assert.AreEqual(xB.y + expectedPushB, state.Positions[idxB].y, 1e-5f, "Endpoint B midpoint push must match 2 * pen * wB / (wA + wB).");
                Assert.AreEqual(1.0f + pen, midAfter.y, 1e-5f, "Segment midpoint must resolve full penetration in a single projection.");
            }

            // 2. 端点・中点のいずれも球外にある 1/4 点（t=0.25）で細い指球が線分へ食い込んでもすり抜けず正確に押し出されること
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                int idx0 = state.GetNodeIndex(0, 0);
                int idxA = state.GetNodeIndex(0, 1);
                int idxB = state.GetNodeIndex(0, 2);
                state.Positions[idx0] = new float3(-1.0f, 1.0f, 0.0f);
                state.PrevPositions[idx0] = state.Positions[idx0];

                float3 xA = new float3(0.0f, 1.0f, 0.0f);
                float3 xB = new float3(0.12f, 1.0f, 0.0f);
                state.Positions[idxA] = xA;
                state.PrevPositions[idxA] = xA;
                state.Positions[idxB] = xB;
                state.PrevPositions[idxB] = xB;

                const float sphereRadius = 0.015f;
                const float minDist = sphereRadius + 0.005f;
                float3 sphereCenter = new float3(0.03f, 0.990f, 0.0f); // t=0.25 の直下 10 mm

                // 端点・中点はすべて球外（旧中点サンプル方式では完全すり抜けになる配置）
                Assert.Greater(math.distance(xA, sphereCenter), minDist);
                Assert.Greater(math.distance(0.5f * (xA + xB), sphereCenter), minDist);
                Assert.Greater(math.distance(xB, sphereCenter), minDist);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = sphereCenter,
                    CurrCenter = sphereCenter,
                    Radius = sphereRadius,
                    Friction = 0.0f,
                    Active = true
                });

                Stage2Constraints.ProjectDynamicSpheres(state, stage2, 0.0f, 1.0f);

                float3 qAfter = math.lerp(state.Positions[idxA], state.Positions[idxB], 0.25f);
                Assert.AreEqual(1.010f, qAfter.y, 1e-5f, "Quarter-point closest contact must resolve full penetration without tunneling.");
                Assert.GreaterOrEqual(math.distance(qAfter, sphereCenter), minDist - 1e-5f);
            }

            // 3. 退化ケース（セグメント長ゼロ: xA == xB）でも NaN にならず安全に押し出されること
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                int idx0 = state.GetNodeIndex(0, 0);
                int idxA = state.GetNodeIndex(0, 1);
                int idxB = state.GetNodeIndex(0, 2);
                state.Positions[idx0] = new float3(-1.0f, 1.0f, 0.0f);
                state.PrevPositions[idx0] = state.Positions[idx0];

                float3 collapsedPos = new float3(0.0f, 1.010f, 0.0f);
                state.Positions[idxA] = collapsedPos;
                state.PrevPositions[idxA] = collapsedPos;
                state.Positions[idxB] = collapsedPos;
                state.PrevPositions[idxB] = collapsedPos;

                const float sphereRadius = 0.015f;
                const float minDist = sphereRadius + 0.005f;
                float3 sphereCenter = new float3(0.0f, 1.0f, 0.0f);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = sphereCenter,
                    CurrCenter = sphereCenter,
                    Radius = sphereRadius,
                    Friction = 0.0f,
                    Active = true
                });

                Stage2Constraints.ProjectDynamicSpheres(state, stage2, 0.0f, 1.0f);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(state));
                Assert.GreaterOrEqual(math.distance(state.Positions[idxA], sphereCenter), minDist - 1e-5f);
                Assert.GreaterOrEqual(math.distance(state.Positions[idxB], sphereCenter), minDist - 1e-5f);
            }
        }

        [Test]
        public void Stage2GrabPinCluster_WriteToStage2Input_ClearsTrailingSlotsOnShrinkAndRelease()
        {
            Stage2Input reusedInput = Stage2Input.Empty;

            // 1. まず 4 スロットすべてを Active=true で埋める
            GrabPinCluster fullCluster = GrabPinCluster.Empty;
            fullCluster.AnchorWorldPos = new float3(0.0f, 1.2f, 0.0f);
            fullCluster.PrevAnchorWorldPos = fullCluster.AnchorWorldPos;
            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                fullCluster.SetSlot(p, p, 5, float3.zero);
            }

            fullCluster.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);
            Assert.AreEqual(4, reusedInput.GrabPinCount);
            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                Assert.IsTrue(reusedInput.GetGrabPin(p).Active);
            }

            // 2. クラスタを 2 本へ縮小して同一 Stage2Input へ上書き -> [2, 4) が必ず Active=false になること
            GrabPinCluster twoCluster = GrabPinCluster.Empty;
            twoCluster.AnchorWorldPos = new float3(0.1f, 1.2f, 0.0f);
            twoCluster.PrevAnchorWorldPos = twoCluster.AnchorWorldPos;
            twoCluster.SetSlot(0, 0, 5, float3.zero);
            twoCluster.SetSlot(1, 1, 5, float3.zero);

            twoCluster.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);
            Assert.AreEqual(2, reusedInput.GrabPinCount);
            Assert.IsTrue(reusedInput.GetGrabPin(0).Active);
            Assert.IsTrue(reusedInput.GetGrabPin(1).Active);
            Assert.IsFalse(reusedInput.GetGrabPin(2).Active, "Shrunk cluster must deactivate unused slot 2.");
            Assert.IsFalse(reusedInput.GetGrabPin(3).Active, "Shrunk cluster must deactivate unused slot 3.");

            // 3. active=false による解放経路 -> 全 4 スロットが Active=false、GrabPinCount == 0 になること
            fullCluster.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);
            Assert.AreEqual(4, reusedInput.GrabPinCount);
            fullCluster.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: false);
            Assert.AreEqual(0, reusedInput.GrabPinCount);
            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                Assert.IsFalse(reusedInput.GetGrabPin(p).Active, $"Release with active=false must deactivate slot {p}.");
            }

            // 4. 空クラスタ（Count == 0）での解放上書き -> 全 4 スロットが Active=false、GrabPinCount == 0 になること
            fullCluster.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);
            GrabPinCluster.Empty.WriteToStage2Input(ref reusedInput, compliance: 0.003f, maxTensionNewtons: 1.5f, active: true);
            Assert.AreEqual(0, reusedInput.GrabPinCount);
            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                Assert.IsFalse(reusedInput.GetGrabPin(p).Active, $"Release with Count==0 must deactivate slot {p}.");
            }
        }

        [Test]
        public void Stage2DynamicSphereDriver_SpeedClampHoldsEvenAfterBodySdfProjection()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);
            BodySdfRigPair bodyRig = BodySdfBoneRigBuilder.BuildRigPair(restPose, restPose, fit);

            DynamicSphereMotionConfig cfg = DynamicSphereMotionConfig.Palm;
            cfg.MaxSpeedMetersPerSec = 1.5f;
            const float frameDt = 1.0f / 60.0f;
            float maxStep = cfg.MaxSpeedMetersPerSec * frameDt;

            DynamicSphereMotionState sphereState = DynamicSphereMotionState.Inactive;
            DynamicSphereDriver.Begin(ref sphereState, new float3(-0.30f, 1.35f, -0.05f), cfg, bodyRig);
            // M4: ドライバが確実にアクティブ化され、極端目標に対して実際に移動した上で速度クランプが効くことを検証
            Assert.IsTrue(sphereState.IsActive, "DynamicSphereDriver.Begin must activate sphere state.");

            float maxObservedMove = 0.0f;
            // ボディ胴体を横切る極端なワープ目標を与え続けても、SDF 押し出し後を含め実効移動量が上限を超えないこと
            for (int f = 0; f < 30; f++)
            {
                float3 extremeTarget = (f % 2 == 0)
                    ? new float3(0.40f, 1.35f, 0.10f)
                    : new float3(-0.40f, 1.35f, -0.10f);

                DynamicSphereInput step = DynamicSphereDriver.Step(ref sphereState, extremeTarget, frameDt, cfg, bodyRig);
                Assert.IsTrue(sphereState.IsActive, $"sphereState must stay active at frame {f}.");
                Assert.IsTrue(step.Active, $"DynamicSphereInput must be active at frame {f}.");

                float actualMove = math.distance(step.CurrCenter, step.PrevCenter);
                maxObservedMove = math.max(maxObservedMove, actualMove);
                Assert.IsTrue(math.all(math.isfinite(step.CurrCenter)));
                Assert.LessOrEqual(
                    actualMove,
                    maxStep + 1e-5f,
                    $"Effective sphere displacement ({actualMove:F5}m) exceeded clamped max step ({maxStep:F5}m) after SDF projection.");
            }

            Assert.Greater(
                maxObservedMove,
                maxStep * 0.5f,
                $"DynamicSphereDriver must actually move toward extreme targets rather than staying stationary (maxObservedMove={maxObservedMove:F5}m, maxStep={maxStep:F5}m).");
        }

        private static float ComputeClearLeftSpawnX(
            PonytailState state,
            float sphereY,
            float sphereZ,
            float sphereRadius,
            float clearanceMeters)
        {
            float clearance = math.max(0.0f, clearanceMeters);
            float safeX = float.PositiveInfinity;

            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    float3 p = state.Positions[idx];
                    float reach = sphereRadius + state.CollisionRadii[idx] + clearance;
                    float dy = p.y - sphereY;
                    float dz = p.z - sphereZ;
                    float yzSq = dy * dy + dz * dz;
                    float reachSq = reach * reach;
                    if (yzSq < reachSq)
                    {
                        safeX = math.min(safeX, p.x - math.sqrt(reachSq - yzSq));
                    }
                }

                for (int i = 0; i < state.SegmentsPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(r, i);
                    int idxB = idxA + 1;
                    float3 xA = state.Positions[idxA];
                    float3 xB = state.Positions[idxB];
                    float rA = state.CollisionRadii[idxA];
                    float rB = state.CollisionRadii[idxB];

                    for (int s = 1; s <= 3; s++)
                    {
                        float t = s * 0.25f;
                        float3 p = math.lerp(xA, xB, t);
                        float rad = math.lerp(rA, rB, t);
                        float reach = sphereRadius + rad + clearance;
                        float dy = p.y - sphereY;
                        float dz = p.z - sphereZ;
                        float yzSq = dy * dy + dz * dz;
                        float reachSq = reach * reach;
                        if (yzSq < reachSq)
                        {
                            safeX = math.min(safeX, p.x - math.sqrt(reachSq - yzSq));
                        }
                    }
                }
            }

            return safeX;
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
