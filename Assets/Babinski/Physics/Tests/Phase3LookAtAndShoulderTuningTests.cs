using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// Issue #13（LookAt IK・標準テスト動作の素体統合と肩乗っかり＆滑り落ちチューニング）の自動検証スイート。
    /// 完全合成 Humanoid ボーン姿勢フィクスチャ上で以下を検証する:
    /// - LookAt IK の目線 -> 頭 -> 首の自然連動・解剖学リミット・角速度クランプ・背後±180°連続性・反対側到達性
    /// - 標準テスト動作（90°急振り返り・うなずき・8の字ジョギング・ジャンプ・肩傾き）の素体統合
    /// - HS2 チューニング済み衝突＆静止／動クーロン摩擦での貫通ゼロ・肩乗っかり保持・傾き滑り落ち・1フレーム遅延ゼロ
    /// </summary>
    public sealed class Phase3LookAtAndShoulderTuningTests
    {
        [Test]
        public void LookAtIkSolver_CoordinatesEyesBeforeHeadBeforeNeckWithinAnatomicalLimits()
        {
            LookAtIkConfig cfg = LookAtIkConfig.Default;
            LookAtIkState state = LookAtIkState.Zero;

            // 右前方 60°・上 15° を向く視線目標
            float3 targetDir = math.normalize(new float3(math.sin(math.radians(60.0f)), math.sin(math.radians(15.0f)), math.cos(math.radians(60.0f))));

            // 1. 初動フレーム（0.03s 後）では眼球が頭・首より速く先行追従すること
            LookAtIkOutput early = LookAtIkSolver.Step(ref state, targetDir, 0.03f, cfg, activeWeight: 1.0f);
            Assert.Greater(early.EyeYawDeg, early.HeadYawDeg * 0.5f, "Eyes should lead rapidly on sudden gaze shift.");
            Assert.Greater(early.HeadYawDeg, early.NeckYawDeg, "Head should respond faster / carry larger share than neck.");

            // 2. 1.2 秒収束後は頭＋首が自然な配分へ収まり、すべての角度が解剖学的上限内であること
            LookAtIkOutput settled = early;
            for (int f = 0; f < 72; f++)
            {
                settled = LookAtIkSolver.Step(ref state, targetDir, 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            }

            Assert.LessOrEqual(math.abs(settled.NeckYawDeg), cfg.MaxNeckYawDegrees + 1e-3f);
            Assert.LessOrEqual(math.abs(settled.HeadYawDeg), cfg.MaxHeadYawDegrees + 1e-3f);
            Assert.LessOrEqual(math.abs(settled.EyeYawDeg), cfg.MaxEyeYawDegrees + 1e-3f);
            Assert.AreEqual(60.0f, settled.NeckYawDeg + settled.HeadYawDeg, 1.5f, "Neck + Head yaw should converge onto 60 deg target.");
            Assert.Greater(settled.HeadYawDeg, settled.NeckYawDeg, "Head should carry larger steady share than neck.");

            // 3. 極端な真後ろターゲット・NaN 入力でも目・首・頭すべてが有限値かつ角速度上限内であること
            LookAtIkState prevState = state;
            LookAtIkOutput extreme = LookAtIkSolver.Step(ref state, new float3(0.0f, 0.0f, -1.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            Assert.IsTrue(math.all(math.isfinite(extreme.HeadLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(extreme.NeckLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(extreme.LeftEyeLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(extreme.RightEyeLocalDelta.value)));
            Assert.LessOrEqual(
                math.abs(extreme.HeadYawDeg - prevState.HeadYawDeg),
                cfg.MaxHeadAngularSpeedDegPerSec * (1.0f / 60.0f) + 1e-3f);

            LookAtIkOutput nanSafe = LookAtIkSolver.Step(ref state, new float3(float.NaN, 0.0f, 1.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            Assert.IsTrue(math.all(math.isfinite(nanSafe.HeadLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanSafe.NeckLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanSafe.LeftEyeLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(nanSafe.RightEyeLocalDelta.value)));

            // 4. M2: LookAtIkSolver.Step の仕様突合（Issue #54 / PR #52 §7 Minor 4）:
            //    cfg.EyeLeadWeight は per-frame の lerp 収束重み（それは EyeResponsiveness の責務）ではなく、
            //    頭＋首の残差 (desiredTotalYawDeg - (Neck + Head)) に乗じる定常目標スケール係数である。
            //    したがって背後クランプ定常時は Neck+Head = maxHeadNeck (74°)、Eye = min(26°, 26° * 0.95) = 24.7°、
            //    定常合計 expectedMaxTotalYaw = 98.7° へ収束する。
            //    実効クランプ境界へ十分到達させた上で真後ろ（±180°境界）を小刻みに連続スイープしてもフリップしないことを検証する。
            float maxCombinedYaw = cfg.MaxNeckYawDegrees + cfg.MaxHeadYawDegrees + cfg.MaxEyeYawDegrees;
            float maxHeadNeckYaw = cfg.MaxNeckYawDegrees + cfg.MaxHeadYawDegrees;
            float expectedMaxTotalYaw = maxHeadNeckYaw + math.min(cfg.MaxEyeYawDegrees, (maxCombinedYaw - maxHeadNeckYaw) * cfg.EyeLeadWeight);
            LookAtIkState rearState = LookAtIkState.Zero;

            // +95° -> +175° へ 120 フレーム（2.0 s）かけて連続到達させ、実効クランプ境界付近に張り付かせる
            for (int f = 0; f < 120; f++)
            {
                float azDeg = math.lerp(95.0f, 175.0f, (float)f / 119.0f);
                LookAtIkSolver.Step(ref rearState, DirectionFromAzimuthDeg(azDeg), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            }

            float totalBeforeRearCross = rearState.NeckYawDeg + rearState.HeadYawDeg + rearState.EyeYawDeg;
            float headNeckBeforeRearCross = rearState.NeckYawDeg + rearState.HeadYawDeg;
            Assert.GreaterOrEqual(totalBeforeRearCross, expectedMaxTotalYaw - 1.5f, $"State must reach right combined yaw clamp boundary (expected >= {expectedMaxTotalYaw - 1.5f:F2}, actual={totalBeforeRearCross:F2}).");
            Assert.LessOrEqual(totalBeforeRearCross, expectedMaxTotalYaw + 0.5f, $"Steady combined yaw must honor EyeLeadWeight steady-state scale (expected <= {expectedMaxTotalYaw + 0.5f:F2}, actual={totalBeforeRearCross:F2}).");
            Assert.GreaterOrEqual(headNeckBeforeRearCross, maxHeadNeckYaw - 2.0f, "Head+Neck must reach right clamp boundary before crossing ±180 deg.");

            float[] rearSweepAzimuths = { 175.0f, 177.0f, 179.0f, 179.5f, -179.5f, -179.0f, -177.0f, -175.0f };
            float prevSweepTotalYaw = totalBeforeRearCross;
            for (int s = 0; s < rearSweepAzimuths.Length; s++)
            {
                float3 sweepDir = DirectionFromAzimuthDeg(rearSweepAzimuths[s]);
                for (int rep = 0; rep < 2; rep++)
                {
                    LookAtIkOutput stepOut = LookAtIkSolver.Step(ref rearState, sweepDir, 1.0f / 60.0f, cfg, activeWeight: 1.0f);
                    float currTotalYaw = stepOut.NeckYawDeg + stepOut.HeadYawDeg + stepOut.EyeYawDeg;
                    Assert.GreaterOrEqual(
                        currTotalYaw,
                        expectedMaxTotalYaw - 2.5f,
                        $"Crossing ±180 deg at azimuth={rearSweepAzimuths[s]} flipped gaze yaw from right clamp (total={currTotalYaw:F2}).");
                    Assert.Less(
                        math.abs(currTotalYaw - prevSweepTotalYaw),
                        2.0f,
                        $"Discontinuous yaw jump across ±180 deg at azimuth={rearSweepAzimuths[s]} (prev={prevSweepTotalYaw:F2}, curr={currTotalYaw:F2}).");
                    prevSweepTotalYaw = currTotalYaw;
                }
            }

            // 5. M1 回帰: 右上限 (+100°) 張り付き状態から反対側の有効目標 (-80° / -79° / -90°) へ連続かつ確実に到達できること
            LookAtIkState stateAtMinus80 = rearState;
            LookAtIkState stateAtMinus79 = rearState;
            LookAtIkOutput outMinus80 = LookAtIkSolver.Step(ref stateAtMinus80, DirectionFromAzimuthDeg(-80.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            LookAtIkOutput outMinus79 = LookAtIkSolver.Step(ref stateAtMinus79, DirectionFromAzimuthDeg(-79.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            float totalMinus80 = outMinus80.NeckYawDeg + outMinus80.HeadYawDeg + outMinus80.EyeYawDeg;
            float totalMinus79 = outMinus79.NeckYawDeg + outMinus79.HeadYawDeg + outMinus79.EyeYawDeg;
            Assert.Less(totalMinus80, prevSweepTotalYaw - 0.5f, "Valid opposite-side target (-80 deg) must turn left instead of sticking at +100 deg.");
            Assert.Less(math.abs(totalMinus80 - totalMinus79), 1.5f, "Adjacent valid targets (-80 deg vs -79 deg) must not jump discontinuously.");

            LookAtIkState oppositeReachState = rearState;
            LookAtIkOutput oppositeSettled = default;
            float3 minus90Dir = DirectionFromAzimuthDeg(-90.0f);
            for (int f = 0; f < 120; f++)
            {
                oppositeSettled = LookAtIkSolver.Step(ref oppositeReachState, minus90Dir, 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            }

            float finalOppositeTotalYaw = oppositeSettled.NeckYawDeg + oppositeSettled.HeadYawDeg + oppositeSettled.EyeYawDeg;
            Assert.AreEqual(
                -90.0f,
                finalOppositeTotalYaw,
                1.5f,
                $"Opposite valid target (-90 deg) must be reachable from +100 deg clamp (got totalYaw={finalOppositeTotalYaw:F2}).");

            // 6. NeckShareOfGaze + HeadShareOfGaze == 0 の設定ミス時は Sanitized() が既定配分へフォールバックすること
            LookAtIkConfig zeroShareCfg = LookAtIkConfig.Default;
            zeroShareCfg.NeckShareOfGaze = 0.0f;
            zeroShareCfg.HeadShareOfGaze = 0.0f;
            LookAtIkConfig sanitizedZeroShare = zeroShareCfg.Sanitized();
            Assert.Greater(sanitizedZeroShare.NeckShareOfGaze + sanitizedZeroShare.HeadShareOfGaze, 0.5f);
        }

        [Test]
        public void StandardMotionKinematics_FigureEightJoggingHasLateralComponentAndApplyDeltaPreservesShoulderRotation()
        {
            float maxAbsX = 0.0f;
            float maxAbsY = 0.0f;
            for (int i = 0; i < 60; i++)
            {
                float t = i * (1.0f / 60.0f);
                HumanoidMotionPoseDelta d = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.FigureEightJogging, t);
                maxAbsX = math.max(maxAbsX, math.abs(d.RootPositionOffset.x));
                maxAbsY = math.max(maxAbsY, math.abs(d.RootPositionOffset.y));
            }

            Assert.Greater(maxAbsX, 0.005f, "FigureEightJogging must include lateral X motion for a figure-eight trajectory.");
            Assert.Greater(maxAbsY, 0.03f, "FigureEightJogging must preserve vertical bounce amplitude.");

            // ApplyDeltaToPose が左右肩の rest 回転を階層変換（chestDelta * restShoulder）で厳密保持すること
            HumanoidBonePoseSnapshot rest = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            rest.LeftShoulderRotation = quaternion.RotateZ(math.radians(15.0f));
            rest.RightShoulderRotation = quaternion.RotateZ(math.radians(-15.0f));

            HumanoidMotionPoseDelta turnDelta = HumanoidMotionPoseDelta.Identity;
            turnDelta.ChestRotationDelta = quaternion.RotateY(math.radians(25.0f));
            HumanoidBonePoseSnapshot posed = StandardMotionKinematics.ApplyDeltaToPose(rest, turnDelta);

            quaternion expectedLeft = math.normalizesafe(math.mul(turnDelta.ChestRotationDelta, rest.LeftShoulderRotation));
            quaternion expectedRight = math.normalizesafe(math.mul(turnDelta.ChestRotationDelta, rest.RightShoulderRotation));

            Assert.Greater(math.abs(math.dot(posed.LeftShoulderRotation.value, expectedLeft.value)), 0.9999f, "Left shoulder rotation must follow chest delta hierarchically.");
            Assert.Greater(math.abs(math.dot(posed.RightShoulderRotation.value, expectedRight.value)), 0.9999f, "Right shoulder rotation must follow chest delta hierarchically.");
            float leftRightDot = math.abs(math.dot(posed.LeftShoulderRotation.value, posed.RightShoulderRotation.value));
            Assert.Less(leftRightDot, 0.99f, "Left and right shoulder rest rotations must remain distinct.");
        }

        [Test]
        public void BodyCollisionTuningAndMidpointProjection_AppliesSmoothMinKAndFullMidpointPushout()
        {
            // M3: SolverConfig.Default 自体の仕様既定値（0.45 / 0.30 / 0.030 m / clearance 0 / midpoint OFF）を直接検証
            SolverConfig defaultCfg = SolverConfig.Default;
            Assert.AreEqual(0.45f, defaultCfg.BodyStaticFriction, 1e-5f, "SolverConfig.Default.BodyStaticFriction must remain 0.45.");
            Assert.AreEqual(0.30f, defaultCfg.BodyDynamicFriction, 1e-5f, "SolverConfig.Default.BodyDynamicFriction must remain 0.30.");
            Assert.AreEqual(0.030f, defaultCfg.SmoothMinK, 1e-5f, "SolverConfig.Default.SmoothMinK must remain 0.030 m.");
            Assert.AreEqual(0.0f, defaultCfg.BodySurfaceClearanceMeters, 1e-6f, "SolverConfig.Default.BodySurfaceClearanceMeters must remain 0.0 m.");
            Assert.IsFalse(defaultCfg.EnableSegmentMidpointSdfProjection, "SolverConfig.Default.EnableSegmentMidpointSdfProjection must remain false.");

            Assert.AreEqual(0.45f, BodyCollisionTuningProfile.Default.BodyStaticFriction, 1e-5f);
            Assert.AreEqual(0.30f, BodyCollisionTuningProfile.Default.BodyDynamicFriction, 1e-5f);
            Assert.AreEqual(0.030f, BodyCollisionTuningProfile.Default.SmoothMinK, 1e-5f);

            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref defaultCfg);
            Assert.AreEqual(0.48f, defaultCfg.BodyStaticFriction, 1e-5f);
            Assert.AreEqual(0.28f, defaultCfg.BodyDynamicFriction, 1e-5f);
            Assert.AreEqual(0.032f, defaultCfg.SmoothMinK, 1e-5f);

            // セグメント中点の押し出しが半減せず、中点が midPen 分だけ押し出されることを単一セグメント＋球 SDF で検証
            HairProfile singleSegProfile = HairProfile.Default;
            singleSegProfile.RodCount = 1;
            singleSegProfile.SegmentsPerRod = 2;
            singleSegProfile.LengthMeters = 0.40f;
            singleSegProfile.RootRadiusMeters = 0.005f;
            singleSegProfile.MidRadiusMeters = 0.005f;
            singleSegProfile.TipRadiusMeters = 0.005f;

            TieFrame tie = new TieFrame(new float3(-0.10f, 1.0f, 0.0f), quaternion.identity);
            using var state = new PonytailState(singleSegProfile, Allocator.Temp);
            state.ResetPose(tie);

            // 自由粒子 1・2 の中点 (0, 0.09, 0) が原点中心・半径 0.10 m の球へ 0.01 m 食い込む弦を配置（端点は球外）
            state.Positions[1] = new float3(-0.10f, 0.09f, 0.0f);
            state.Positions[2] = new float3(0.10f, 0.09f, 0.0f);
            state.PrevPositions[1] = state.Positions[1];
            state.PrevPositions[2] = state.Positions[2];

            BodySdfRigPair sphereRig = new BodySdfRigPair { PrimitiveCount = 0, SmoothMinK = 0.0f };
            SdfPrimitivePose spherePose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.10f, 0.10f, 0.10f));
            sphereRig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = spherePose,
                Curr = spherePose
            });
            Assert.AreEqual(1, sphereRig.PrimitiveCount);

            SolverConfig midCfg = SolverConfig.Default;
            midCfg.EnableSegmentMidpointSdfProjection = true;
            midCfg.BodySurfaceClearanceMeters = 0.0f;
            midCfg.BodyStaticFriction = 0.0f;
            midCfg.BodyDynamicFriction = 0.0f;

            float expectedMargin = 0.5f * (state.CollisionRadii[1] + state.CollisionRadii[2]);
            BodySdfCollision.Project(state, sphereRig, midCfg, 0.0f, 1.0f);

            float3 projectedMid = 0.5f * (state.Positions[1] + state.Positions[2]);
            float postMidDist = BodySdfEvaluator.EvaluateDistance(sphereRig, 1.0f, projectedMid);
            Assert.Greater(projectedMid.y, 0.095f, "Midpoint must actually move outward from initial y=0.09.");
            Assert.GreaterOrEqual(
                postMidDist,
                expectedMargin - 5e-4f,
                $"Segment midpoint should be pushed fully to contact margin (postDist={postMidDist:F5}, margin={expectedMargin:F5}).");
        }

        [Test]
        public void StandardMotionKinematics_SuddenTurn90OnHumanoidRigMaintainsZeroPenetrationAndInextensibility()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile hairProfile = HairProfile.Default;
            SolverConfig solverConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref solverConfig);

            TieFrame initialTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);
            using var solver = new PonytailSolver(hairProfile, solverConfig, initialTie, Allocator.Temp);

            const float frameDt = 1.0f / 60.0f;
            HumanoidBonePoseSnapshot prevPose = restPose;
            TieFrame prevTie = initialTie;

            float maxLengthError = 0.0f;
            float maxPenetration = 0.0f;

            // 90° 急振り返りを含む 1.2 秒間（0.3s 静止 -> 0.2s で 90° 急旋回 -> 0.7s 停止後余韻）を 16 本ロッドで検証
            for (int f = 1; f <= 72; f++)
            {
                float simTime = f * frameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, simTime);
                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);

                TieFramePair tiePair = new TieFramePair(prevTie, currTie);
                BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                solver.StepFrame(frameDt, tiePair, sdfPair, WindField.Calm, Stage2Input.Empty);

                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters));

                // 全ガイドロッド根元が現在フレームの TieFrame へ遅延ゼロで一致していること
                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    float3 expectedRoot = currTie.TransformPoint(solver.State.DefaultRodRootOffsets[r]);
                    float3 actualRoot = solver.State.Positions[solver.State.GetNodeIndex(r, 0)];
                    Assert.LessOrEqual(math.distance(expectedRoot, actualRoot), 1e-4f, "Zero 1-frame lag required at TieFrame root.");
                }

                // ボディ SDF 貫通チェック
                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(sdfPair, 1.0f, solver.State.Positions[idx]);
                        maxPenetration = math.max(maxPenetration, solver.State.CollisionRadii[idx] - d);
                    }
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.Less(maxLengthError, 0.005f, $"SuddenTurn90 length error exceeded 0.5%: {maxLengthError:P3}");
            Assert.LessOrEqual(maxPenetration, 1.5e-3f, $"SuddenTurn90 penetration exceeded tolerance: {maxPenetration:F5} m");
        }

        [Test]
        public void Hs2ShoulderTuning_RestsOnShoulderAtGentleTiltAndSlidesOffAtSteepTilt()
        {
            // 本テストは肩上へ接地・静定済みの定常状態における「8° 緩傾斜での静止摩擦保持」と
            // 「8° -> 42° 連続遷移での肩滑り落ち」を分離検証する。
            // 水平 ResetPose からの初期落下・静定時間自体は別テスト
            // Hs2ShoulderTuning_SettlesFromResetPoseOntoGentleShoulderWithinExpectedTime で独立担保する。
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile hairProfile = HairProfile.Default;
            hairProfile.RodCount = 4;
            hairProfile.SegmentsPerRod = 16;
            hairProfile.LengthMeters = 0.36f;

            SolverConfig tunedConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref tunedConfig);

            const float frameDt = 1.0f / 60.0f;
            HumanoidMotionPoseDelta initialDelta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.ShoulderTiltTest, simTime: 0.0f);
            HumanoidBonePoseSnapshot prevPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, initialDelta);
            TieFrame prevTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(prevPose, fit, tieElevationDegrees: 8.0f);

            // 単一ソルバで「事前静定 -> 緩傾斜(8°)定常保持 -> 急傾斜(42°)へ連続遷移 -> 急傾斜滑り落ち」を通しで検証する
            using var solver = new PonytailSolver(hairProfile, tunedConfig, prevTie, Allocator.Temp);

            float3 gentleTipLocalAtSettle = float3.zero;
            float3 gentleTipLocalEnd = float3.zero;
            int gentleContactNodes = 0;
            float preSettleMaxPenetration = 0.0f;
            float maxPenetration = 0.0f;

            // 事前静定（1.5 s = 90 frames）: 水平 ResetPose から 8° 緩傾斜の肩・上背部 Smooth-Min SDF 上へ接地させ、
            // 過渡落下時のめり込みは本計測の maxPenetration とは別変数 preSettleMaxPenetration で独立監査する
            TieFramePair initialStationaryTie = TieFramePair.Stationary(prevTie);
            BodySdfRigPair initialStationarySdf = BodySdfBoneRigBuilder.BuildRigPair(prevPose, prevPose, fit);
            for (int f = 0; f < 90; f++)
            {
                solver.StepFrame(frameDt, initialStationaryTie, initialStationarySdf, WindField.Calm, Stage2Input.Empty);
                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(initialStationarySdf, 1.0f, solver.State.Positions[idx]);
                        preSettleMaxPenetration = math.max(preSettleMaxPenetration, solver.State.CollisionRadii[idx] - d);
                    }
                }
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.LessOrEqual(preSettleMaxPenetration, 1.5e-3f, $"Shoulder tilt pre-settle penetration exceeded tolerance: {preSettleMaxPenetration:F5} m");

            // 本計測（t = 0.0..4.0 s）:
            // t = 0.0..1.8s (108 frames): 8° 緩傾斜での定常静止摩擦保持（f=72..108 のローカルドリフトを計測）
            // t = 1.8..2.6s (48 frames):  8° -> 42° へ連続遷移
            // t = 2.6..4.0s (84 frames): 42° 急傾斜で静止摩擦コーンを超えて肩から相対滑り落ち
            HumanoidBonePoseSnapshot currPose = prevPose;
            for (int f = 1; f <= 240; f++)
            {
                float simTime = f * frameDt;
                HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.ShoulderTiltTest, simTime);
                currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, tieElevationDegrees: 8.0f);
                BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit);

                solver.StepFrame(frameDt, new TieFramePair(prevTie, currTie), sdfPair, WindField.Calm, Stage2Input.Empty);

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(sdfPair, 1.0f, solver.State.Positions[idx]);
                        maxPenetration = math.max(maxPenetration, solver.State.CollisionRadii[idx] - d);
                    }
                }

                if (f == 72) // t = 1.2s（緩傾斜定常保持スナップショット開始）
                {
                    gentleTipLocalAtSettle = ToTorsoLocal(currPose, ComputeMeanTipPosition(solver.State));
                }
                else if (f == 108) // t = 1.8s（緩傾斜保持終了直前）
                {
                    gentleTipLocalEnd = ToTorsoLocal(currPose, ComputeMeanTipPosition(solver.State));
                    gentleContactNodes = CountBodyContactNodes(solver.State, sdfPair, tunedConfig.BodySurfaceClearanceMeters + 0.005f);
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.LessOrEqual(maxPenetration, 1.5e-3f, $"Shoulder tilt transition penetration exceeded tolerance: {maxPenetration:F5} m");
            Assert.GreaterOrEqual(gentleContactNodes, 2, "Multiple ponytail nodes should rest in contact with shoulder/upper-body SDF during gentle tilt.");

            float3 steepTipLocalEnd = ToTorsoLocal(currPose, ComputeMeanTipPosition(solver.State));
            float gentleHoldDriftLocal = math.distance(gentleTipLocalEnd, gentleTipLocalAtSettle);
            float steepRelativeSlipLocal = math.distance(steepTipLocalEnd, gentleTipLocalEnd);

            Assert.Less(
                gentleHoldDriftLocal,
                0.025f,
                $"Ponytail should stay held by static friction during gentle tilt (local drift={gentleHoldDriftLocal:F4} m).");
            Assert.Greater(
                steepRelativeSlipLocal,
                0.04f,
                $"Transitioning to steep tilt should cause measurable sliding relative to the shoulder/torso frame (slip={steepRelativeSlipLocal:F4} m).");
            Assert.Greater(
                steepRelativeSlipLocal,
                gentleHoldDriftLocal * 2.5f,
                $"Steep-tilt relative slip ({steepRelativeSlipLocal:F4} m) must significantly exceed gentle-hold drift ({gentleHoldDriftLocal:F4} m).");
            Assert.Greater(
                steepTipLocalEnd.x,
                gentleTipLocalEnd.x + 0.03f,
                $"Ponytail tip should slide downhill (+X in torso-local frame) at 42 deg tilt (gentleX={gentleTipLocalEnd.x:F4}, steepX={steepTipLocalEnd.x:F4}).");
        }

        [Test]
        public void Hs2ShoulderTuning_SettlesFromResetPoseOntoGentleShoulderWithinExpectedTime()
        {
            // PR #57 §7 回帰: 事前静定なしの水平 ResetPose から 8° 緩傾斜の肩・上背部 SDF 上へ落下させ、
            // 1.8 s 以内に複数節点が接地し、2.7 s までに静止摩擦保持状態へ静定完了した上で
            // 2.7 s..3.3 s (f=162..198) の全フレームにわたってドリフト・速度・接触節点数を維持することを独立検証する
            // （静定速度の退行やウィンドウ内での再振動・一時離脱・個別節点移動を弾く）。
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile hairProfile = HairProfile.Default;
            hairProfile.RodCount = 4;
            hairProfile.SegmentsPerRod = 16;
            hairProfile.LengthMeters = 0.36f;

            SolverConfig tunedConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref tunedConfig);

            const float frameDt = 1.0f / 60.0f;
            HumanoidMotionPoseDelta gentleDelta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.ShoulderTiltTest, simTime: 0.0f);
            HumanoidBonePoseSnapshot gentlePose = StandardMotionKinematics.ApplyDeltaToPose(restPose, gentleDelta);
            TieFrame gentleTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(gentlePose, fit, tieElevationDegrees: 8.0f);
            TieFramePair stationaryTie = TieFramePair.Stationary(gentleTie);
            BodySdfRigPair stationarySdf = BodySdfBoneRigBuilder.BuildRigPair(gentlePose, gentlePose, fit);

            using var solver = new PonytailSolver(hairProfile, tunedConfig, gentleTie, Allocator.Temp);

            float maxPenetration = 0.0f;
            int contactNodesAt18s = 0;
            int contactNodesAt33s = 0;
            float3 tipLocalAt27s = float3.zero;
            float3 tipLocalAt33s = float3.zero;
            float3 prevTipLocal = float3.zero;
            float maxDriftFrom27s = 0.0f;
            int maxDriftFrame = 162;
            float maxTipSpeedMetersPerSec = 0.0f;
            int maxTipSpeedFrame = 162;
            float maxNodeSpeedMetersPerSec = 0.0f;
            int maxNodeSpeedFrame = 162;
            int maxNodeSpeedRod = 0;
            int maxNodeSpeedNode = 1;
            int minHoldContactNodes = int.MaxValue;
            int minContactFrame = 162;
            float contactTolerance = tunedConfig.BodySurfaceClearanceMeters + 0.005f;
            using var prevNodePositions = new NativeArray<float3>(solver.State.TotalNodeCount, Allocator.Temp);

            for (int f = 1; f <= 198; f++) // t = 0.0..3.3 s（事前静定なし）
            {
                solver.StepFrame(frameDt, stationaryTie, stationarySdf, WindField.Calm, Stage2Input.Empty);

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(stationarySdf, 1.0f, solver.State.Positions[idx]);
                        maxPenetration = math.max(maxPenetration, solver.State.CollisionRadii[idx] - d);
                    }
                }

                if (f == 108) // t = 1.8 s
                {
                    contactNodesAt18s = CountBodyContactNodes(solver.State, stationarySdf, contactTolerance);
                }
                else if (f == 161) // t = 2.7 s 直前（f=161->162 速度算出用の基準フレーム）
                {
                    prevTipLocal = ToTorsoLocal(gentlePose, ComputeMeanTipPosition(solver.State));
                    prevNodePositions.CopyFrom(solver.State.Positions);
                }
                else if (f >= 162) // t = 2.7..3.3 s（静定維持ウィンドウ全フレーム監視）
                {
                    float3 currTipLocal = ToTorsoLocal(gentlePose, ComputeMeanTipPosition(solver.State));
                    if (f == 162)
                    {
                        tipLocalAt27s = currTipLocal;
                    }

                    float driftFrom27s = math.distance(currTipLocal, tipLocalAt27s);
                    if (driftFrom27s > maxDriftFrom27s)
                    {
                        maxDriftFrom27s = driftFrom27s;
                        maxDriftFrame = f;
                    }

                    float tipSpeed = math.distance(currTipLocal, prevTipLocal) / frameDt;
                    if (tipSpeed > maxTipSpeedMetersPerSec)
                    {
                        maxTipSpeedMetersPerSec = tipSpeed;
                        maxTipSpeedFrame = f;
                    }

                    for (int r = 0; r < solver.State.RodCount; r++)
                    {
                        for (int i = 1; i < solver.State.NodesPerRod; i++)
                        {
                            int idx = solver.State.GetNodeIndex(r, i);
                            float nodeSpeed = math.distance(solver.State.Positions[idx], prevNodePositions[idx]) / frameDt;
                            if (nodeSpeed > maxNodeSpeedMetersPerSec)
                            {
                                maxNodeSpeedMetersPerSec = nodeSpeed;
                                maxNodeSpeedFrame = f;
                                maxNodeSpeedRod = r;
                                maxNodeSpeedNode = i;
                            }
                        }
                    }

                    int currContactNodes = CountBodyContactNodes(solver.State, stationarySdf, contactTolerance);
                    if (currContactNodes < minHoldContactNodes)
                    {
                        minHoldContactNodes = currContactNodes;
                        minContactFrame = f;
                    }

                    if (f == 198)
                    {
                        tipLocalAt33s = currTipLocal;
                        contactNodesAt33s = currContactNodes;
                    }

                    prevTipLocal = currTipLocal;
                    prevNodePositions.CopyFrom(solver.State.Positions);
                }
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.LessOrEqual(maxPenetration, 1.5e-3f, $"Un-presettled shoulder drop penetration exceeded tolerance: {maxPenetration:F5} m");
            Assert.GreaterOrEqual(contactNodesAt18s, 2, "Ponytail dropped from ResetPose must establish multi-node shoulder contact within 1.8 s.");
            Assert.GreaterOrEqual(contactNodesAt33s, 2, "Ponytail must retain multi-node shoulder contact once settled.");

            float settledHoldDrift = math.distance(tipLocalAt33s, tipLocalAt27s);
            Assert.Less(
                settledHoldDrift,
                0.025f,
                $"Ponytail dropped from ResetPose must settle into static-friction hold by 2.7 s (2.7s..3.3s drift={settledHoldDrift:F4} m).");
            Assert.Less(
                maxDriftFrom27s,
                0.025f,
                $"Ponytail tip must stay within 0.025 m of 2.7 s position across 2.7s..3.3s (maxDrift={maxDriftFrom27s:F4} m at f={maxDriftFrame}, settledHoldDrift={settledHoldDrift:F4} m).");
            Assert.Less(
                maxTipSpeedMetersPerSec,
                0.04f,
                $"Ponytail mean tip speed must stay settled across 2.7s..3.3s (maxTipSpeed={maxTipSpeedMetersPerSec:F4} m/s at f={maxTipSpeedFrame}, limit={0.04f:F3} m/s).");
            Assert.Less(
                maxNodeSpeedMetersPerSec,
                0.06f,
                $"All movable ponytail nodes must stay settled across 2.7s..3.3s (maxNodeSpeed={maxNodeSpeedMetersPerSec:F4} m/s at f={maxNodeSpeedFrame}, rod={maxNodeSpeedRod}, node={maxNodeSpeedNode}, limit={0.06f:F3} m/s).");
            Assert.GreaterOrEqual(
                minHoldContactNodes,
                2,
                $"Ponytail must continuously maintain at least 2 body contact nodes across 2.7s..3.3s (minContactNodes={minHoldContactNodes} at f={minContactFrame}).");
        }

        [Test]
        public void LookAtIkSweepSynchronizedWithSolver_HasZeroOneFrameRootLag()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose);
            LookAtIkConfig ikCfg = LookAtIkConfig.Default;
            LookAtIkState ikState = LookAtIkState.Zero;

            HairProfile hairProfile = HairProfile.Default;
            hairProfile.RodCount = 4;
            SolverConfig solverConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref solverConfig);

            TieFrame prevTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(restPose, fit, 22.0f);
            HumanoidBonePoseSnapshot prevPose = restPose;

            using var solver = new PonytailSolver(hairProfile, solverConfig, prevTie, Allocator.Temp);

            const float dt = 1.0f / 60.0f;
            for (int f = 1; f <= 40; f++)
            {
                float t = f * dt;
                float gazeAzimuth = math.radians(55.0f * math.sin(2.0f * math.PI * 1.1f * t));
                float3 gazeDir = math.normalize(new float3(math.sin(gazeAzimuth), 0.1f, math.cos(gazeAzimuth)));

                LookAtIkOutput ikOut = LookAtIkSolver.Step(ref ikState, gazeDir, dt, ikCfg, 1.0f);
                HumanoidMotionPoseDelta ikDelta = HumanoidMotionPoseDelta.Identity;
                ikDelta.NeckRotationDelta = ikOut.NeckLocalDelta;
                ikDelta.HeadRotationDelta = ikOut.HeadLocalDelta;

                HumanoidBonePoseSnapshot currPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, ikDelta);
                TieFrame currTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(currPose, fit, 22.0f);

                solver.StepFrame(
                    dt,
                    new TieFramePair(prevTie, currTie),
                    BodySdfBoneRigBuilder.BuildRigPair(prevPose, currPose, fit),
                    WindField.Calm,
                    Stage2Input.Empty);

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    float3 expectedRoot = currTie.TransformPoint(solver.State.DefaultRodRootOffsets[r]);
                    float3 actualRoot = solver.State.Positions[solver.State.GetNodeIndex(r, 0)];
                    Assert.LessOrEqual(math.distance(expectedRoot, actualRoot), 1e-4f, $"Rod {r} must have zero 1-frame lag at TieFrame root.");
                }

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters), 0.005f);
        }

        private static float3 DirectionFromAzimuthDeg(float azimuthDeg)
        {
            float rad = math.radians(azimuthDeg);
            return math.normalize(new float3(math.sin(rad), 0.0f, math.cos(rad)));
        }

        private static float3 ToTorsoLocal(in HumanoidBonePoseSnapshot pose, float3 worldPos)
        {
            float3 refPos = pose.HasUpperChest ? pose.UpperChestPosition : pose.ChestPosition;
            quaternion refRot = math.normalizesafe(pose.HasUpperChest ? pose.UpperChestRotation : pose.ChestRotation);
            return math.mul(math.conjugate(refRot), worldPos - refPos);
        }

        private static int CountBodyContactNodes(PonytailState state, in BodySdfRigPair rigPair, float contactTolerance)
        {
            int count = 0;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    float d = BodySdfEvaluator.EvaluateDistance(rigPair, 1.0f, state.Positions[idx]);
                    if (d <= state.CollisionRadii[idx] + contactTolerance)
                    {
                        count++;
                    }
                }
            }

            return count;
        }

        private static float3 ComputeMeanTipPosition(PonytailState state)
        {
            float3 sum = float3.zero;
            for (int r = 0; r < state.RodCount; r++)
            {
                sum += state.Positions[state.GetNodeIndex(r, state.SegmentsPerRod)];
            }

            return sum / math.max(1, state.RodCount);
        }
    }
}
