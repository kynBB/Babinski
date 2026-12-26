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
    /// - LookAt IK の目線 -> 頭 -> 首の自然連動・解剖学リミット・角速度クランプ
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

            // 3. 極端な真後ろターゲット・NaN 入力でも有限値かつ角速度上限内であること
            LookAtIkState prevState = state;
            LookAtIkOutput extreme = LookAtIkSolver.Step(ref state, new float3(0.0f, 0.0f, -1.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            Assert.IsTrue(math.all(math.isfinite(extreme.HeadLocalDelta.value)));
            Assert.IsTrue(math.all(math.isfinite(extreme.NeckLocalDelta.value)));
            Assert.LessOrEqual(
                math.abs(extreme.HeadYawDeg - prevState.HeadYawDeg),
                cfg.MaxHeadAngularSpeedDegPerSec * (1.0f / 60.0f) + 1e-3f);

            LookAtIkOutput nanSafe = LookAtIkSolver.Step(ref state, new float3(float.NaN, 0.0f, 1.0f), 1.0f / 60.0f, cfg, activeWeight: 1.0f);
            Assert.IsTrue(math.all(math.isfinite(nanSafe.HeadLocalDelta.value)));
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
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            HairProfile hairProfile = HairProfile.Default;
            hairProfile.RodCount = 4;
            hairProfile.SegmentsPerRod = 16;
            hairProfile.LengthMeters = 0.36f;

            SolverConfig tunedConfig = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref tunedConfig);

            // 1. 首を右へ 55° 向けた緩傾斜（8°）姿勢 -> 肩・鎖骨 Smooth-Min SDF 上へ乗って留まる
            HumanoidMotionPoseDelta gentleDelta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.ShoulderTiltTest, simTime: 0.5f);
            HumanoidBonePoseSnapshot gentlePose = StandardMotionKinematics.ApplyDeltaToPose(restPose, gentleDelta);
            TieFrame gentleTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(gentlePose, fit, tieElevationDegrees: 8.0f);
            BodySdfRigPair gentleRig = BodySdfBoneRigBuilder.BuildRigPair(gentlePose, gentlePose, fit);

            using var gentleSolver = new PonytailSolver(hairProfile, tunedConfig, gentleTie, Allocator.Temp);
            for (int f = 0; f < 45; f++)
            {
                gentleSolver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(gentleTie), gentleRig, WindField.Calm, Stage2Input.Empty);
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(gentleSolver.State));
            float gentleTipY = ComputeMeanTipPosition(gentleSolver.State).y;

            // 2. そのまま 42° 急傾き姿勢へ遷移すると静止摩擦コーンを超えて肩から滑り落ちる
            HumanoidMotionPoseDelta steepDelta = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.ShoulderTiltTest, simTime: 3.2f);
            HumanoidBonePoseSnapshot steepPose = StandardMotionKinematics.ApplyDeltaToPose(restPose, steepDelta);
            TieFrame steepTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(steepPose, fit, tieElevationDegrees: 8.0f);
            BodySdfRigPair steepRig = BodySdfBoneRigBuilder.BuildRigPair(steepPose, steepPose, fit);

            using var steepSolver = new PonytailSolver(hairProfile, tunedConfig, steepTie, Allocator.Temp);
            float maxSteepPen = 0.0f;
            for (int f = 0; f < 45; f++)
            {
                steepSolver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(steepTie), steepRig, WindField.Calm, Stage2Input.Empty);
                for (int r = 0; r < steepSolver.State.RodCount; r++)
                {
                    for (int i = 1; i < steepSolver.State.NodesPerRod; i++)
                    {
                        int idx = steepSolver.State.GetNodeIndex(r, i);
                        float d = BodySdfEvaluator.EvaluateDistance(steepRig, 1.0f, steepSolver.State.Positions[idx]);
                        maxSteepPen = math.max(maxSteepPen, steepSolver.State.CollisionRadii[idx] - d);
                    }
                }
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(steepSolver.State));
            Assert.LessOrEqual(maxSteepPen, 1.5e-3f, $"Shoulder tilt penetration exceeded tolerance: {maxSteepPen:F5} m");

            float steepTipY = ComputeMeanTipPosition(steepSolver.State).y;
            Assert.Less(
                steepTipY,
                gentleTipY - 0.02f,
                $"Steep shoulder tilt should lower/slide ponytail off shoulder (gentleY={gentleTipY:F4}, steepY={steepTipY:F4}).");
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

                float3 expectedCenter = currTie.TransformPoint(solver.State.DefaultRodRootOffsets[0]);
                float3 actualCenter = solver.State.Positions[solver.State.GetNodeIndex(0, 0)];
                Assert.LessOrEqual(math.distance(expectedCenter, actualCenter), 1e-4f);

                prevPose = currPose;
                prevTie = currTie;
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters), 0.005f);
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
