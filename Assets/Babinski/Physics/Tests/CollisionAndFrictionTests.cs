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
    /// #5 向けフォーカス単体テスト:
    /// - 解析ボディ SDF（Ellipsoid / Capsule / TaperedCapsule + Polynomial Smooth-Min）
    /// - 肩乗っかり＆傾きによる滑り落ち（静止／動クーロン摩擦・貫通ゼロ）
    /// - 移動するボディ SDF による相対摩擦の引きずり
    /// - 16本ガイドロッドの体積保存反発・安定性・湿り気連動毛束摩擦
    /// - Stage 2 事前フック（掴みピン保持＆張力超過すり抜け、動的インタラクション球のかき分け）
    /// </summary>
    public sealed class CollisionAndFrictionTests
    {
        [Test]
        public void BodySdfEvaluator_PrimitivesAndSmoothMin_ProduceSmoothDistanceAndUnitNormal()
        {
            // 1. 楕円球・カプセル・テーパーカプセル単体距離
            SdfPrimitivePose ellipsoidPose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.10f, 0.20f, 0.15f));
            Assert.AreEqual(0.0f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.Ellipsoid, ellipsoidPose, new float3(0.10f, 0.0f, 0.0f)), 1e-5f);
            Assert.AreEqual(0.05f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.Ellipsoid, ellipsoidPose, new float3(0.0f, 0.25f, 0.0f)), 1e-5f);
            Assert.Less(BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.Ellipsoid, ellipsoidPose, float3.zero), -0.09f);

            SdfPrimitivePose capsulePose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.05f, 0.10f, 0.0f));
            Assert.AreEqual(0.0f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.Capsule, capsulePose, new float3(0.05f, 0.05f, 0.0f)), 1e-5f);
            Assert.AreEqual(0.02f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.Capsule, capsulePose, new float3(0.0f, 0.17f, 0.0f)), 1e-5f);

            SdfPrimitivePose taperedPose = new SdfPrimitivePose(float3.zero, quaternion.identity, new float3(0.08f, 0.04f, 0.10f));
            Assert.AreEqual(0.0f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.TaperedCapsule, taperedPose, new float3(0.0f, -0.18f, 0.0f)), 1e-5f);
            Assert.AreEqual(0.0f, BodySdfEvaluator.EvaluatePrimitiveDistance(SdfPrimitiveType.TaperedCapsule, taperedPose, new float3(0.0f, 0.14f, 0.0f)), 1e-5f);

            // 2. Polynomial Smooth-Min が継ぎ目で厳密に sharp min 未満になり滑らかな単位法線を返すこと
            BodySdfRigPair upperBody = BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                new float3(0.0f, 1.30f, 0.0f),
                quaternion.identity,
                new float3(0.0f, 1.30f, 0.0f),
                quaternion.identity,
                smoothMinK: 0.03f);

            Assert.AreEqual(8, upperBody.PrimitiveCount);

            // 首と右肩の継ぎ目付近（両プリミティブが近接する位置）で評価
            float3 creasePoint = new float3(0.055f, 1.415f, 0.0f);
            SdfSample sample = BodySdfEvaluator.Evaluate(upperBody, 0.0f, 1.0f, creasePoint);

            float sharpMin = float.PositiveInfinity;
            for (int i = 0; i < upperBody.PrimitiveCount; i++)
            {
                BodySdfPrimitivePair prim = upperBody.GetPrimitive(i);
                sharpMin = math.min(sharpMin, BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, prim.Curr, creasePoint));
            }

            Assert.Less(sample.Distance, sharpMin, "Polynomial Smooth-Min should smoothly bridge the neck-shoulder crevice.");
            Assert.AreEqual(1.0f, math.length(sample.Normal), 1e-4f);
            Assert.IsTrue(math.all(math.isfinite(sample.Normal)));

            // 3. 首〜肩の継ぎ目を横断する複数点で距離・法線の連続性を検証
            float3 seamStart = new float3(0.030f, 1.440f, 0.0f);
            float3 seamEnd = new float3(0.090f, 1.390f, 0.0f);
            VerifySeamContinuity(upperBody, seamStart, seamEnd, sampleCount: 13, requireSmoothBlend: true);

            // 4. 2本の交差カプセル継ぎ目でも複数点の距離・法線連続性を検証
            BodySdfRigPair capsuleJunction = BodySdfRigPair.Empty;
            capsuleJunction.SmoothMinK = 0.03f;
            SdfPrimitivePose verticalCap = new SdfPrimitivePose(new float3(0.0f, 0.0f, 0.0f), quaternion.identity, new float3(0.05f, 0.12f, 0.0f));
            SdfPrimitivePose sideCap = new SdfPrimitivePose(new float3(0.08f, 0.04f, 0.0f), quaternion.RotateZ(math.radians(-80.0f)), new float3(0.05f, 0.10f, 0.0f));
            capsuleJunction.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Capsule, Prev = verticalCap, Curr = verticalCap });
            capsuleJunction.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.Capsule, Prev = sideCap, Curr = sideCap });

            VerifySeamContinuity(
                capsuleJunction,
                new float3(0.045f, 0.115f, 0.0f),
                new float3(0.115f, 0.085f, 0.0f),
                sampleCount: 13,
                requireSmoothBlend: true);
        }

        [Test]
        public void BodySdfCollision_PonytailRestsOnShoulderAndSlidesOffWhenTilted()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 12;
            profile.LengthMeters = 0.24f;
            profile.TotalMassKg = 0.090f / 16.0f;
            profile.BendingStiffnessRoot = 2.0e-4f;
            profile.BendingStiffnessTip = 2.0e-5f;

            SolverConfig config = SolverConfig.Default; // mu_s = 0.45 (friction angle ~24.2 deg), mu_d = 0.30
            float dt = config.FixedSubstepDt;

            // ダミーの首＋肩 Smooth-Min SDF（緩傾斜 10° < 24.2° なので静止摩擦で肩の上に留まる）
            // 本テスト専用ヘルパー CreateShoulderRidgeRig を使用して他テストへの影響範囲を完全分離する
            BodySdfRigPair gentleShoulder = CreateShoulderRidgeRig(tiltDegrees: 10.0f);
            BodySdfRigPair steepShoulder = CreateShoulderRidgeRig(tiltDegrees: 42.0f);

            // 肩の稜線（+Z 前方）に沿って毛束を載せる配置とすることで、傾斜方向（+X）への横滑りが
            // 非伸縮拘束の張り切りで塞がれず、静止摩擦（10° 保持 vs mu=0 滑落 vs 42° 滑落）を純粋分離検証する
            TieFrame tie = new TieFrame(new float3(0.03f, 1.415f, -0.04f), quaternion.identity);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            // 1. 緩傾斜の肩へ自然落下させ、貫通ゼロかつ肩上に留まることを確認
            using var gentleSolver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int settleSteps = (int)math.round(1.0f / dt);
            float worstPenetrationGentle = 0.0f;

            for (int k = 0; k < settleSteps; k++)
            {
                gentleSolver.StepSubsteps(1, dt, stationaryTie, gentleShoulder, WindField.Calm, Stage2Input.Empty);
                worstPenetrationGentle = math.max(worstPenetrationGentle, MeasureMaxPenetration(gentleSolver.State, gentleShoulder, 1.0f));
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(gentleSolver.State));
            Assert.LessOrEqual(worstPenetrationGentle, 1.0e-3f, $"Penetration exceeded tolerance on gentle shoulder: {worstPenetrationGentle:F5}m");
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(gentleSolver.State, profile.LengthMeters), 0.005f);

            int tipIdx = gentleSolver.State.GetNodeIndex(0, profile.SegmentsPerRod);
            float3 gentleTipPos = gentleSolver.State.Positions[tipIdx];

            // 2. 摩擦ゼロ設定と比較して、静止摩擦が肩上で毛束をしっかり留めていることを確認
            SolverConfig frictionlessConfig = config;
            frictionlessConfig.BodyStaticFriction = 0.0f;
            frictionlessConfig.BodyDynamicFriction = 0.0f;

            using var slickSolver = new PonytailSolver(profile, frictionlessConfig, tie, Allocator.Temp);
            slickSolver.StepSubsteps(settleSteps, dt, stationaryTie, gentleShoulder, WindField.Calm, Stage2Input.Empty);
            float3 slickTipPos = slickSolver.State.Positions[tipIdx];

            Assert.Greater(
                gentleTipPos.y,
                slickTipPos.y + 0.003f,
                $"Static Coulomb friction should hold hair higher on the 10-deg shoulder (mu_s=0.45 y={gentleTipPos.y:F4} vs slick y={slickTipPos.y:F4}).");

            // 3. 肩を 42° へ傾けると静止摩擦コーンを超えてサラッと滑り落ち、なおかつ貫通ゼロを維持すること
            using var steepSolver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            float worstPenetrationSteep = 0.0f;
            for (int k = 0; k < settleSteps; k++)
            {
                steepSolver.StepSubsteps(1, dt, stationaryTie, steepShoulder, WindField.Calm, Stage2Input.Empty);
                worstPenetrationSteep = math.max(worstPenetrationSteep, MeasureMaxPenetration(steepSolver.State, steepShoulder, 1.0f));
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(steepSolver.State));
            Assert.LessOrEqual(worstPenetrationSteep, 1.0e-3f, $"Penetration exceeded tolerance on tilted shoulder: {worstPenetrationSteep:F5}m");

            float3 steepTipPos = steepSolver.State.Positions[tipIdx];
            Assert.Less(
                steepTipPos.y,
                gentleTipPos.y - 0.025f,
                $"Tilting shoulder to 42 deg should make ponytail slide down/off (gentle y={gentleTipPos.y:F4}, steep y={steepTipPos.y:F4}).");
        }

        [Test]
        public void BodySdfCollision_MovingBodyDragsRestingHairViaRelativeFriction()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 8;
            profile.LengthMeters = 0.16f;
            profile.TotalMassKg = 0.090f / 16.0f;
            profile.BendingStiffnessRoot = 0.0f;
            profile.BendingStiffnessTip = 0.0f;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            // 移動量 0.08 m に対して表面傾斜が実質ゼロ（< 0.2°）となる広い水平テーブル状 SDF の上に載せ、
            // 摩擦ゼロ対照が曲率斜面で滑らない純粋な横摩擦テストにする
            float3 baseCenter = new float3(0.08f, 1.24f, 0.0f);
            float3 radii = new float3(0.60f, 0.06f, 1.50f);
            TieFrame tie = new TieFrame(new float3(0.0f, 1.38f, 0.0f), quaternion.RotateY(math.radians(90.0f)));
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            BodySdfRigPair stationaryPad = CreateSingleEllipsoidRig(baseCenter, baseCenter, radii);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            solver.StepSubsteps((int)math.round(0.4f / dt), dt, stationaryTie, stationaryPad, WindField.Calm, Stage2Input.Empty);

            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);
            float tipZBefore = solver.State.Positions[tipIdx].z;

            // ボディ SDF を +Z 方向へ滑らかに横移動（0.25 s で +0.08 m）
            const float moveDuration = 0.25f;
            const float totalShiftZ = 0.08f;
            int moveSteps = (int)math.round(moveDuration / dt);
            float3 prevCenter = baseCenter;

            for (int k = 1; k <= moveSteps; k++)
            {
                float frac = (float)k / moveSteps;
                float3 currCenter = baseCenter + new float3(0.0f, 0.0f, totalShiftZ * frac);
                BodySdfRigPair movingPad = CreateSingleEllipsoidRig(prevCenter, currCenter, radii);

                solver.StepSubsteps(1, dt, stationaryTie, movingPad, WindField.Calm, Stage2Input.Empty);
                prevCenter = currCenter;
            }

            float tipZAfter = solver.State.Positions[tipIdx].z;
            float dragWithFriction = tipZAfter - tipZBefore;
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));

            // 摩擦なし（mu_s = mu_d = 0）対照: 法線押し出しだけでは +Z 方向への引きずりが起きないことを確認
            SolverConfig frictionlessConfig = config;
            frictionlessConfig.BodyStaticFriction = 0.0f;
            frictionlessConfig.BodyDynamicFriction = 0.0f;

            using var slickSolver = new PonytailSolver(profile, frictionlessConfig, tie, Allocator.Temp);
            slickSolver.StepSubsteps((int)math.round(0.4f / dt), dt, stationaryTie, stationaryPad, WindField.Calm, Stage2Input.Empty);
            float slickTipZBefore = slickSolver.State.Positions[tipIdx].z;

            prevCenter = baseCenter;
            for (int k = 1; k <= moveSteps; k++)
            {
                float frac = (float)k / moveSteps;
                float3 currCenter = baseCenter + new float3(0.0f, 0.0f, totalShiftZ * frac);
                BodySdfRigPair movingPad = CreateSingleEllipsoidRig(prevCenter, currCenter, radii);

                slickSolver.StepSubsteps(1, dt, stationaryTie, movingPad, WindField.Calm, Stage2Input.Empty);
                prevCenter = currCenter;
            }

            float dragWithoutFriction = slickSolver.State.Positions[tipIdx].z - slickTipZBefore;
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(slickSolver.State));
            Assert.Less(
                math.abs(dragWithoutFriction),
                0.005f,
                $"Frictionless control should not drag hair laterally via pushout alone (dz={dragWithoutFriction:F4}m).");
            Assert.Greater(
                dragWithFriction,
                dragWithoutFriction + 0.015f,
                $"Moving SDF body should drag resting hair significantly more with Coulomb friction (mu>0 dz={dragWithFriction:F4}m vs mu=0 dz={dragWithoutFriction:F4}m).");
        }

        [Test]
        public void RodRepulsion_16RodsMaintainVolumeStabilityAndWetnessIncreasesHairFriction()
        {
            // 1. 既定 16 本ガイドロッドを 60fps 相当で 0.5 秒実行し、体積広がり・非伸縮性・安定性を確認
            HairProfile bundleProfile = HairProfile.Default; // R=16, N=20, L=0.40 m
            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var bundleSolver = new PonytailSolver(bundleProfile, config, tie, Allocator.Temp);
            float initialMidSpread = ComputeMeanRadialSpreadAtNode(bundleSolver.State, bundleProfile.SegmentsPerRod / 2);

            const float frameDt = 1.0f / 60.0f;
            float maxLengthError = 0.0f;
            for (int f = 0; f < 30; f++)
            {
                int substeps = bundleSolver.StepFrame(frameDt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                Assert.AreEqual(16, substeps);
                Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(bundleSolver.State));
                maxLengthError = math.max(maxLengthError, PhysicsKpiMetrics.ComputeMaxRelativeLengthError(bundleSolver.State, bundleProfile.LengthMeters));
            }

            float settledMidSpread = ComputeMeanRadialSpreadAtNode(bundleSolver.State, bundleProfile.SegmentsPerRod / 2);
            Assert.Greater(
                settledMidSpread,
                initialMidSpread * 1.4f,
                $"16-rod volume preservation should expand bundle cross-section (initial={initialMidSpread:F4}m, settled={settledMidSpread:F4}m).");
            Assert.Less(maxLengthError, 0.005f, $"16-rod bundle length error was {maxLengthError:P3}.");

            // 2. 湿り気連動の毛束間クーロン摩擦（w=1.0 は w=0.0 より相対接線滑りを強く抑える）
            HairProfile dryTwoRod = HairProfile.Default;
            dryTwoRod.RodCount = 2;
            dryTwoRod.SegmentsPerRod = 6;
            dryTwoRod.LengthMeters = 0.12f;
            dryTwoRod.TieDiskRadiusMeters = 0.006f;
            dryTwoRod.Wetness = 0.0f;

            HairProfile wetTwoRod = dryTwoRod;
            wetTwoRod.Wetness = 1.0f;

            SolverConfig frictionTestConfig = SolverConfig.Default;
            frictionTestConfig.Gravity = float3.zero;
            frictionTestConfig.DragLinearNormal = 0.0f;
            frictionTestConfig.DragLinearTangent = 0.0f;
            frictionTestConfig.DragQuadNormal = 0.0f;
            frictionTestConfig.DragQuadTangent = 0.0f;

            float dryRelSlip = MeasureTwoRodRelativeTangentialSpeedAfterContact(dryTwoRod, frictionTestConfig);
            float wetRelSlip = MeasureTwoRodRelativeTangentialSpeedAfterContact(wetTwoRod, frictionTestConfig);

            Assert.Less(
                wetRelSlip,
                dryRelSlip,
                $"Wetness=1.0 should increase hair-to-hair friction and reduce relative slip (wet={wetRelSlip:F4}, dry={dryRelSlip:F4}).");
        }

        [Test]
        public void Stage2GrabPin_HoldsUnderGentlePullAndSlipsFreeAboveMaxTension()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int tipNode = profile.SegmentsPerRod;
            int tipIdx = solver.State.GetNodeIndex(0, tipNode);

            // 重力下で一度静定させる
            solver.StepSubsteps((int)math.round(0.6f / dt), dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            // 1. 届く範囲へ滑らかに（0.4 s かけて）優しく引っ張る -> 初撃のワープ張力ショックを起こさず保持限界（1.5 N）未満で追従
            //    契約突合（Issue #54 / Stage2Constraints.ProjectGrabPins）:
            //    XPBD 掴みピン張力は F = |λ| / dt^2 = dist / (w * dt^2 + compliance) で評価されるため、
            //    1 サブステップで遠方へ瞬間ワープさせると F >> MaxTensionNewtons となって即すり抜けるのが既知の安全仕様である
            //    （実運転では Stage2RayPicker.StepGrabAnchor の速度クランプ＋InterpolateTarget 補間で連続追従させる。
            //    瞬間ワープ時の過張力スリップ＆上限クランプ仕様自体は専用テスト Stage2GrabPin_InstantTeleportBeyondTensionThreshold_SlipsAndClampsTensionByDesign で直接検証）。
            float3 tipStart = solver.State.Positions[tipIdx];
            float3 gentleTarget = tie.Position + new float3(0.18f, -0.22f, 0.20f);
            int gentleSteps = (int)math.round(0.4f / dt);
            float3 prevTarget = tipStart;

            for (int k = 1; k <= gentleSteps; k++)
            {
                float frac = (float)k / gentleSteps;
                float3 currTarget = math.lerp(tipStart, gentleTarget, frac);
                Stage2Input gentleGrab = Stage2Input.Empty;
                gentleGrab.SetGrabPin(0, new GrabPinInput
                {
                    RodIndex = 0,
                    NodeIndex = tipNode,
                    PrevTargetWorldPos = prevTarget,
                    TargetWorldPos = currTarget,
                    InterpolateTarget = true,
                    Compliance = 5.0e-3f,
                    MaxTensionNewtons = 1.5f,
                    Active = true
                });

                solver.StepSubsteps(1, dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, gentleGrab);
                prevTarget = currTarget;
            }

            Assert.AreEqual(0, solver.State.GrabPinSlipped[0], "Gentle grab within reach must not slip.");
            Assert.Greater(solver.State.GrabPinTensionsNewtons[0], 0.0f);
            Assert.Less(solver.State.GrabPinTensionsNewtons[0], 1.5f);
            Assert.Less(math.distance(solver.State.Positions[tipIdx], gentleTarget), 0.04f);

            // 2. ロッド全長 L=0.40 m を大きく超える位置（距離 0.85 m）へ強引に引っ張る -> 張力超過ですり抜け解除
            float3 overstretchedTarget = tie.Position + new float3(0.85f, 0.0f, 0.0f);
            Stage2Input hardGrab = Stage2Input.Empty;
            hardGrab.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = overstretchedTarget,
                Compliance = 1.0e-3f,
                MaxTensionNewtons = 1.5f,
                Active = true
            });

            solver.StepSubsteps((int)math.round(0.2f / dt), dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, hardGrab);

            Assert.AreEqual(1, solver.State.GrabPinSlipped[0], "Excessive pull beyond rod reach must trigger tension slip release.");
            Assert.AreEqual(1.5f, solver.State.GrabPinTensionsNewtons[0], 1e-4f, "Slip telemetry must record clamped actual tension (MaxTensionNewtons).");
            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, profile.LengthMeters), 0.005f);

            // 3. すり抜け後は Active=true のままでも再吸着せず自然に戻る（毛先がターゲットから離れる）
            float tipXAtRelease = solver.State.Positions[tipIdx].x;
            solver.StepSubsteps((int)math.round(0.3f / dt), dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, hardGrab);
            Assert.AreEqual(1, solver.State.GrabPinSlipped[0]);
            Assert.Less(solver.State.Positions[tipIdx].x, tipXAtRelease - 0.02f, "After slipping, ponytail should swing back freely.");

            // 4. Active=false に戻すとすり抜けフラグがクリアされ、再掴み可能になる
            solver.StepSubsteps(1, dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            Assert.AreEqual(0, solver.State.GrabPinSlipped[0]);
        }

        [Test]
        public void Stage2GrabPin_InstantTeleportBeyondTensionThreshold_SlipsAndClampsTensionByDesign()
        {
            // Issue #54 (PR #52 §7 Minor 2) 契約検証:
            // 単一サブステップの XPBD 掴み張力式 F = dist / (w * dt^2 + compliance) に従い、
            // 理論破断距離 distThreshold = MaxTensionNewtons * (w * dt^2 + compliance) 未満では保持し、
            // 瞬間ワープ入力（dist > distThreshold）では既知仕様どおり即すり抜けかつ張力・変位を MaxTensionNewtons で安全クランプすること。
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;
            float dtSq = dt * dt;

            using var state = new PonytailState(profile, Allocator.Temp);
            int tipNode = profile.SegmentsPerRod;
            int tipIdx = state.GetNodeIndex(0, tipNode);
            float w = state.InvMasses[tipIdx];
            Assert.Greater(w, 0.0f);

            const float compliance = 5.0e-3f;
            const float maxTension = 1.5f;
            float distThreshold = maxTension * (w * dtSq + compliance);
            Assert.Greater(distThreshold, 0.005f);

            // 1. 理論破断距離の 0.5 倍（単一ステップで 0.75 N）-> すり抜けずに保持されること
            float3 posBeforeHold = state.Positions[tipIdx];
            Stage2Input belowThreshold = Stage2Input.Empty;
            belowThreshold.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = posBeforeHold + new float3(distThreshold * 0.5f, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.PrepareGrabPinsForSubstep(state, belowThreshold);
            Stage2Constraints.ProjectGrabPins(state, belowThreshold, dt);

            Assert.AreEqual(0, state.GrabPinSlipped[0], "Single-step pull below distThreshold must remain held.");
            Assert.AreEqual(maxTension * 0.5f, state.GrabPinTensionsNewtons[0], 1e-4f);

            // 2. 理論破断距離の 2.0 倍の瞬間ワープ（理論張力 3.0 N > 1.5 N）-> 設計どおり即すり抜け＋張力・変位クランプ
            float3 posBeforeTeleport = state.Positions[tipIdx];
            Stage2Input instantTeleport = Stage2Input.Empty;
            instantTeleport.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = posBeforeTeleport + new float3(distThreshold * 2.0f, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.PrepareGrabPinsForSubstep(state, instantTeleport);
            Stage2Constraints.ProjectGrabPins(state, instantTeleport, dt);

            float maxClampedDisplacement = w * maxTension * dtSq;
            float actualDisplacement = math.distance(state.Positions[tipIdx], posBeforeTeleport);

            Assert.AreEqual(1, state.GrabPinSlipped[0], "Instant teleport beyond distThreshold must slip immediately by XPBD tension contract.");
            Assert.AreEqual(maxTension, state.GrabPinTensionsNewtons[0], 1e-4f, "Instant teleport slip must clamp recorded tension to MaxTensionNewtons.");
            Assert.AreEqual(maxClampedDisplacement, actualDisplacement, 1e-5f, "Instant teleport slip must clamp position impulse to w * MaxTensionNewtons * dt^2.");
        }

        [Test]
        public void Stage2GrabPin_PrepareResetsLambdaAcrossDeactivateReactivateAndClearsStaleTelemetry()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;
            float dtSq = dt * dt;
            float invDtSq = 1.0f / dtSq;

            using var state = new PonytailState(profile, Allocator.Temp);
            int tipNode = profile.SegmentsPerRod;
            int tipIdx = state.GetNodeIndex(0, tipNode);
            float w = state.InvMasses[tipIdx];
            Assert.Greater(w, 0.0f);

            const float compliance = 1.0e-3f;
            const float maxTension = 1.5f;
            float alphaTilde = compliance * invDtSq;

            // 1. 過大な引っ張りで張力上限を超過させ、LambdaGrabPin[0] に破断時 λ（-maxTension * dt^2）を蓄積させる
            float3 tipStart = state.Positions[tipIdx];
            Stage2Input slipGrab = Stage2Input.Empty;
            slipGrab.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = tipStart + new float3(0.50f, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.PrepareGrabPinsForSubstep(state, slipGrab);
            Stage2Constraints.ProjectGrabPins(state, slipGrab, dt);

            Assert.AreEqual(1, state.GrabPinSlipped[0]);
            Assert.AreEqual(maxTension * dtSq, math.abs(state.LambdaGrabPin[0]), 1e-10f);
            Assert.AreEqual(maxTension, state.GrabPinTensionsNewtons[0], 1e-4f);

            // 2. ClearLagrangeMultipliers を呼ばずに PrepareGrabPinsForSubstep 単体で非アクティブ化しても、
            //    LambdaGrabPin / GrabPinSlipped / GrabPinTensionsNewtons が確実に 0 リセットされること
            Stage2Constraints.PrepareGrabPinsForSubstep(state, Stage2Input.Empty);

            Assert.AreEqual(0.0f, state.LambdaGrabPin[0], 1e-12f, "Deactivating a grab pin must clear LambdaGrabPin.");
            Assert.AreEqual(0, state.GrabPinSlipped[0], "Deactivating a grab pin must clear GrabPinSlipped.");
            Assert.AreEqual(0.0f, state.GrabPinTensionsNewtons[0], 1e-6f, "Deactivating a grab pin must clear GrabPinTensionsNewtons.");

            // 3. 同一スロットを小さな変位で再アクティブ化した際、前回 λ が残留せず張力が 0 から厳密に積み上がること
            float3 posBeforeReactivate = state.Positions[tipIdx];
            const float gentleOffset = 0.002f;
            float expectedLambda = -gentleOffset / (w + alphaTilde);
            float expectedTension = math.abs(expectedLambda) * invDtSq;
            Assert.Greater(expectedTension, 0.01f);
            Assert.Less(expectedTension, maxTension * 0.5f);

            Stage2Input gentleReactivate = Stage2Input.Empty;
            gentleReactivate.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = posBeforeReactivate + new float3(gentleOffset, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.PrepareGrabPinsForSubstep(state, gentleReactivate);
            Stage2Constraints.ProjectGrabPins(state, gentleReactivate, dt);

            Assert.AreEqual(0, state.GrabPinSlipped[0], "Reactivated gentle grab must not slip from stale lambda.");
            Assert.AreEqual(expectedLambda, state.LambdaGrabPin[0], 1e-10f, "Reactivated grab pin must accumulate lambda from 0.");
            Assert.AreEqual(expectedTension, state.GrabPinTensionsNewtons[0], 1e-4f, "Reactivated grab pin tension must build from 0.");

            // 4. 次サブステップで早期 continue 経路（dist <= DistanceEpsilon および無効 NodeIndex）を通っても
            //    前回サブステップの張力テレメトリが stale 残留せず 0 N になること
            Stage2Input zeroDistGrab = Stage2Input.Empty;
            zeroDistGrab.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = state.Positions[tipIdx],
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.PrepareGrabPinsForSubstep(state, zeroDistGrab);
            Stage2Constraints.ProjectGrabPins(state, zeroDistGrab, dt);
            Assert.AreEqual(0.0f, state.LambdaGrabPin[0], 1e-12f);
            Assert.AreEqual(0.0f, state.GrabPinTensionsNewtons[0], 1e-6f, "Zero-distance early continue must not retain stale tension.");

            // 一度張力を発生させた後、無効ターゲット（NodeIndex=0）へ切り替えて早期 continue を踏む
            Stage2Input freshGentle = Stage2Input.Empty;
            freshGentle.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = tipNode,
                TargetWorldPos = state.Positions[tipIdx] + new float3(gentleOffset, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });
            Stage2Constraints.PrepareGrabPinsForSubstep(state, freshGentle);
            Stage2Constraints.ProjectGrabPins(state, freshGentle, dt);
            Assert.Greater(state.GrabPinTensionsNewtons[0], 0.0f);

            Stage2Input invalidNodeGrab = Stage2Input.Empty;
            invalidNodeGrab.SetGrabPin(0, new GrabPinInput
            {
                RodIndex = 0,
                NodeIndex = 0,
                TargetWorldPos = state.Positions[tipIdx] + new float3(0.05f, 0.0f, 0.0f),
                Compliance = compliance,
                MaxTensionNewtons = maxTension,
                Active = true
            });

            Stage2Constraints.ProjectGrabPins(state, invalidNodeGrab, dt);
            Assert.AreEqual(0.0f, state.LambdaGrabPin[0], 1e-12f);
            Assert.AreEqual(0.0f, state.GrabPinTensionsNewtons[0], 1e-6f, "Invalid-node early continue must clear stale tension.");
        }

        [Test]
        public void Stage2DynamicSphere_PushesAndPartsHairStrandsWithoutPenetration()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 12;
            profile.LengthMeters = 0.24f;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            solver.StepSubsteps((int)math.round(0.4f / dt), dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            float3 bundleCenterBefore = ComputeBundleCentroid(solver.State, profile.SegmentsPerRod / 2);

            // 見えない指球体（半径 4 cm）が毛束を -X 側から +X 側へ横切るように撫で押す
            const float sphereRadius = 0.04f;
            float3 startCenter = bundleCenterBefore + new float3(-0.08f, 0.0f, 0.0f);
            float3 endCenter = bundleCenterBefore + new float3(0.08f, 0.0f, 0.0f);

            int sweepSteps = (int)math.round(0.25f / dt);
            float3 prevCenter = startCenter;
            float maxSpherePenetration = 0.0f;

            for (int k = 1; k <= sweepSteps; k++)
            {
                float frac = (float)k / sweepSteps;
                float3 currCenter = math.lerp(startCenter, endCenter, frac);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = prevCenter,
                    CurrCenter = currCenter,
                    Radius = sphereRadius,
                    Friction = 0.35f,
                    Active = true
                });

                solver.StepSubsteps(1, dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, stage2);

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float minDist = sphereRadius + solver.State.CollisionRadii[idx];
                        float dist = math.distance(solver.State.Positions[idx], currCenter);
                        maxSpherePenetration = math.max(maxSpherePenetration, minDist - dist);
                    }
                }

                prevCenter = currCenter;
            }

            float3 bundleCenterAfter = ComputeBundleCentroid(solver.State, profile.SegmentsPerRod / 2);

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.LessOrEqual(maxSpherePenetration, 1.0e-3f, $"Dynamic sphere penetration was {maxSpherePenetration:F5}m.");
            Assert.Greater(
                bundleCenterAfter.x,
                bundleCenterBefore.x + 0.02f,
                $"Dynamic finger sphere should push hair bundle toward +X (before={bundleCenterBefore.x:F4}, after={bundleCenterAfter.x:F4}).");

            // ゼロ摩擦対照 vs 摩擦あり動的球による接線方向（+Z）引きずり量と全サブステップ貫通監査
            float frictionDragZ = MeasureDynamicSphereTangentialDragZ(profile, config, sphereFriction: 0.45f, out float maxPenFriction);
            float zeroFrictionDragZ = MeasureDynamicSphereTangentialDragZ(profile, config, sphereFriction: 0.0f, out float maxPenZero);
            Assert.LessOrEqual(maxPenFriction, 1.0e-3f, $"Frictional grazing sphere penetration was {maxPenFriction:F5}m.");
            Assert.LessOrEqual(maxPenZero, 1.0e-3f, $"Frictionless grazing sphere penetration was {maxPenZero:F5}m.");
            Assert.Greater(
                frictionDragZ,
                zeroFrictionDragZ + 0.004f,
                $"Dynamic sphere with friction must drag hair tangentially more than zero-friction control (mu=0.45 dz={frictionDragZ:F4}m vs mu=0 dz={zeroFrictionDragZ:F4}m).");

            // 動的球の動摩擦比 muDynamic = muStatic * (2/3)（仕様 0.30/0.45）を単一ステップで直接数値検証
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 2;
            singleRod.RootRadiusMeters = 0.01f;
            singleRod.MidRadiusMeters = 0.01f;
            singleRod.TipRadiusMeters = 0.01f;

            using var directState = new PonytailState(singleRod, Allocator.Temp);
            int node0 = directState.GetNodeIndex(0, 0);
            int node1 = directState.GetNodeIndex(0, 1);
            int node2 = directState.GetNodeIndex(0, 2);
            // 隣接ノード node0/node2 を球の上方遠方へ配置して線分が球中心を串刺しにしないようにし、
            // node1 単体の +Y 押し出し (pen = 0.002 m) と +Z 動摩擦ドラッグを純粋に検証する
            directState.Positions[node0] = new float3(-0.20f, 1.20f, 0.0f);
            directState.PrevPositions[node0] = directState.Positions[node0];
            directState.Positions[node1] = new float3(0.0f, 1.058f, 0.0f);
            directState.PrevPositions[node1] = new float3(0.0f, 1.058f, 0.0f);
            directState.Positions[node2] = new float3(0.20f, 1.20f, 0.0f);
            directState.PrevPositions[node2] = directState.Positions[node2];

            Stage2Input directSphere = Stage2Input.Empty;
            directSphere.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = new float3(0.0f, 1.0f, -0.005f),
                CurrCenter = new float3(0.0f, 1.0f, 0.0f),
                Radius = 0.05f, // minDist = 0.06, penetration = 0.002 along +Y
                Friction = 0.45f,
                Active = true
            });

            Stage2Constraints.ProjectDynamicSpheres(directState, directSphere, 0.0f, 1.0f);
            // 動的滑り分岐: dragZ = muDynamic * penetration = (0.45 * 2/3) * 0.002 = 0.0006 m
            float expectedDynamicDragZ = (0.45f * (2.0f / 3.0f)) * 0.002f;
            Assert.AreEqual(1.060f, directState.Positions[node1].y, 1e-6f);
            Assert.AreEqual(expectedDynamicDragZ, directState.Positions[node1].z, 1e-6f);
        }

        [Test]
        public void RodRepulsion_FreeParticleRepelsFromFixedParticleOnOtherRodWithoutMovingFixed()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 4;
            profile.RootRadiusMeters = 0.015f;
            profile.MidRadiusMeters = 0.015f;
            profile.TipRadiusMeters = 0.015f;

            SolverConfig config = SolverConfig.Default;
            config.HairFriction = 0.0f;
            config.RodRepulsionCompliance = 5.0e-4f;
            float dt = config.FixedSubstepDt;
            float alphaTilde = config.RodRepulsionCompliance / (dt * dt);

            // ケース 1: rod 0 の固定粒子（node 0, w=0）に rod 1 の自由粒子（node 1, w>0）が重なる
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                MoveAllNodesFarAway(state);
                int fixedIdx = state.GetNodeIndex(0, 0);
                int freeIdx = state.GetNodeIndex(1, 1);

                float3 fixedPos = new float3(0.0f, 1.5f, 0.0f);
                float3 freeStart = new float3(0.010f, 1.5f, 0.0f); // minDist = 0.030, penetration = 0.020
                state.Positions[fixedIdx] = fixedPos;
                state.PrevPositions[fixedIdx] = fixedPos;
                state.Positions[freeIdx] = freeStart;
                state.PrevPositions[freeIdx] = freeStart;

                float wFree = state.InvMasses[freeIdx];
                float expectedPush = wFree * (0.020f / (wFree + alphaTilde));

                RodRepulsionConstraints.Project(state, profile, config, dt, relaxation: 1.0f);

                Assert.AreEqual(fixedPos.x, state.Positions[fixedIdx].x, 1e-7f, "Fixed particle must not move.");
                Assert.AreEqual(fixedPos.y, state.Positions[fixedIdx].y, 1e-7f);
                Assert.AreEqual(fixedPos.z, state.Positions[fixedIdx].z, 1e-7f);
                Assert.AreEqual(freeStart.x + expectedPush, state.Positions[freeIdx].x, 1e-6f, "Free particle on rod 1 must be repelled from fixed particle on rod 0.");
            }

            // ケース 2: 逆順 — rod 0 の自由粒子（node 1, w>0）に rod 1 の固定粒子（node 0, w=0）が重なる
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                MoveAllNodesFarAway(state);
                int freeIdx = state.GetNodeIndex(0, 1);
                int fixedIdx = state.GetNodeIndex(1, 0);

                float3 freeStart = new float3(-0.010f, 1.5f, 0.0f);
                float3 fixedPos = new float3(0.0f, 1.5f, 0.0f); // minDist = 0.030, penetration = 0.020
                state.Positions[freeIdx] = freeStart;
                state.PrevPositions[freeIdx] = freeStart;
                state.Positions[fixedIdx] = fixedPos;
                state.PrevPositions[fixedIdx] = fixedPos;

                float wFree = state.InvMasses[freeIdx];
                float expectedPush = wFree * (0.020f / (wFree + alphaTilde));

                RodRepulsionConstraints.Project(state, profile, config, dt, relaxation: 1.0f);

                Assert.AreEqual(fixedPos.x, state.Positions[fixedIdx].x, 1e-7f, "Fixed particle must not move.");
                Assert.AreEqual(freeStart.x - expectedPush, state.Positions[freeIdx].x, 1e-6f, "Free particle on rod 0 must be repelled from fixed particle on rod 1.");
            }

            // ケース 3: 固定粒子同士（rod 0 node 0 と rod 1 node 0）はどちらも動かない
            using (var state = new PonytailState(profile, Allocator.Temp))
            {
                MoveAllNodesFarAway(state);
                int fixedA = state.GetNodeIndex(0, 0);
                int fixedB = state.GetNodeIndex(1, 0);
                float3 posA = new float3(-0.002f, 1.5f, 0.0f);
                float3 posB = new float3(0.002f, 1.5f, 0.0f);
                state.Positions[fixedA] = posA;
                state.PrevPositions[fixedA] = posA;
                state.Positions[fixedB] = posB;
                state.PrevPositions[fixedB] = posB;

                RodRepulsionConstraints.Project(state, profile, config, dt, relaxation: 1.0f);

                Assert.AreEqual(posA.x, state.Positions[fixedA].x, 1e-7f);
                Assert.AreEqual(posB.x, state.Positions[fixedB].x, 1e-7f);
            }
        }

        [TestCase(0.0f)]
        [TestCase(0.5f)]
        [TestCase(1.0f)]
        public void RodRepulsion_WetnessHairFrictionMatchesExactFormulaMu015TimesOnePlus25W(float wetness)
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 4;
            profile.RootRadiusMeters = 0.015f;
            profile.MidRadiusMeters = 0.015f;
            profile.TipRadiusMeters = 0.015f;
            profile.Wetness = wetness;

            SolverConfig config = SolverConfig.Default; // HairFriction = 0.15
            Assert.AreEqual(0.15f, config.HairFriction, 1e-6f);
            float dt = config.FixedSubstepDt;

            using var state = new PonytailState(profile, Allocator.Temp);
            MoveAllNodesFarAway(state);

            int idxA = state.GetNodeIndex(0, 2);
            int idxB = state.GetNodeIndex(1, 2);

            // 伸縮・曲げ制約を一切介さず RodRepulsionConstraints.Project のみを直接評価し、
            // 法線押し戻し量 deltaD に対する接線滑り減少量 deltaTang の比が厳密に mu_hair = 0.15*(1+2.5w) と一致することを検証
            float3 xABefore = new float3(-0.005f, 1.5f, 0.0f);
            float3 xBBefore = new float3(0.005f, 1.5f, 0.0f); // dist = 0.010 < minDist = 0.030 (normal = +X)
            float initialTangentialSlip = 0.040f; // 静止摩擦コーン外（動的滑り領域）を保証する十分な相対接線変位

            state.Positions[idxA] = xABefore;
            state.Positions[idxB] = xBBefore;
            state.PrevPositions[idxA] = xABefore + new float3(0.0f, 0.5f * initialTangentialSlip, 0.0f);
            state.PrevPositions[idxB] = xBBefore - new float3(0.0f, 0.5f * initialTangentialSlip, 0.0f);

            RodRepulsionConstraints.Project(state, profile, config, dt, relaxation: 1.0f);

            float3 xAAfter = state.Positions[idxA];
            float3 xBAfter = state.Positions[idxB];

            float normalSeparationIncrease = (xBAfter.x - xBBefore.x) - (xAAfter.x - xABefore.x);
            float remainingTangentialSlip = math.abs((xBAfter.y - state.PrevPositions[idxB].y) - (xAAfter.y - state.PrevPositions[idxA].y));
            float tangentialReduction = initialTangentialSlip - remainingTangentialSlip;

            Assert.Greater(normalSeparationIncrease, 1e-5f);
            float measuredMuHair = tangentialReduction / normalSeparationIncrease;
            float expectedMuHair = 0.15f * (1.0f + 2.5f * wetness);

            Assert.AreEqual(
                expectedMuHair,
                measuredMuHair,
                1e-5f,
                $"Wetness={wetness}: expected mu_hair={expectedMuHair:F5}, measured={measuredMuHair:F5}.");
        }

        [Test]
        public void BodySdfCollision_StaticAndDynamicFrictionThresholdMatchesMuS045AndMuD030()
        {
            SolverConfig config = SolverConfig.Default;
            Assert.AreEqual(0.45f, config.BodyStaticFriction, 1e-6f);
            Assert.AreEqual(0.30f, config.BodyDynamicFriction, 1e-6f);

            // 1. ApplyCoulombFriction の静止／動摩擦分岐境界（theta_s = atan(0.45) = 24.23 deg）を定量検証
            const float pushout = 0.002f;
            float3 normal = new float3(0.0f, 1.0f, 0.0f);
            float3 xPrev = float3.zero;

            // 22 deg (< 24.23 deg): tan(22 deg) = 0.404 <= 0.45 -> 完全静止（接線滑り残存 = 0）
            float tangBelow = pushout * math.tan(math.radians(22.0f));
            float3 resStick = BodySdfCollision.ApplyCoulombFriction(
                new float3(tangBelow, pushout, 0.0f),
                xPrev,
                float3.zero,
                normal,
                pushout,
                config.BodyStaticFriction,
                config.BodyDynamicFriction);
            Assert.AreEqual(0.0f, resStick.x, 1e-6f, "Sub-critical angle (22 deg < 24.2 deg) must stick completely.");

            // 26 deg (> 24.23 deg): tan(26 deg) = 0.488 > 0.45 -> 動摩擦 mu_d = 0.30 分だけ減速して滑る
            float tangAbove = pushout * math.tan(math.radians(26.0f));
            float3 resSlide = BodySdfCollision.ApplyCoulombFriction(
                new float3(tangAbove, pushout, 0.0f),
                xPrev,
                float3.zero,
                normal,
                pushout,
                config.BodyStaticFriction,
                config.BodyDynamicFriction);
            float expectedRemainingSlide = tangAbove - config.BodyDynamicFriction * pushout;
            Assert.AreEqual(expectedRemainingSlide, resSlide.x, 1e-6f, "Super-critical angle (26 deg > 24.2 deg) must transition to mu_d = 0.30.");

            // 2. フルソルバ上で臨界角 24.2 deg を挟む傾斜面（20 deg 保持 vs 29 deg 滑落、さらに mu_d=0.30 vs mu_d=0.45 比較）を検証
            float slideAt20Deg = SimulateInclinedContourSlide(tiltDegrees: 20.0f, muStatic: 0.45f, muDynamic: 0.30f, out float maxPen20);
            float slideAt29Deg = SimulateInclinedContourSlide(tiltDegrees: 29.0f, muStatic: 0.45f, muDynamic: 0.30f, out float maxPen29);
            float slideAt29DegHighDynamic = SimulateInclinedContourSlide(tiltDegrees: 29.0f, muStatic: 0.45f, muDynamic: 0.45f, out float maxPen29High);

            Assert.LessOrEqual(maxPen20, 1.0e-3f);
            Assert.LessOrEqual(maxPen29, 1.0e-3f);
            Assert.LessOrEqual(maxPen29High, 1.0e-3f);

            Assert.Less(slideAt20Deg, 0.002f, $"20 deg (< atan(0.45)=24.2 deg) should stay held by static friction (slide={slideAt20Deg:F4}m).");
            Assert.Greater(slideAt29Deg, 0.025f, $"29 deg (> atan(0.45)=24.2 deg) should break static friction and slide (slide={slideAt29Deg:F4}m).");
            Assert.Greater(
                slideAt29Deg,
                slideAt29DegHighDynamic + 0.008f,
                $"Dynamic friction drop to mu_d=0.30 must slide farther than mu_d=0.45 (mu_d=0.30: {slideAt29Deg:F4}m vs mu_d=0.45: {slideAt29DegHighDynamic:F4}m).");
        }

        private static BodySdfRigPair CreateShoulderRidgeRig(float tiltDegrees)
        {
            BodySdfRigPair rig = BodySdfRigPair.Empty;
            rig.SmoothMinK = 0.03f;

            // 首カプセル（左側 x = -0.14）
            SdfPrimitivePose neckPose = new SdfPrimitivePose(
                new float3(-0.14f, 1.44f, 0.06f),
                quaternion.identity,
                new float3(0.05f, 0.08f, 0.0f));

            rig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = neckPose,
                Curr = neckPose
            });

            // 前後方向（+Z）に長く、Z 軸まわりに -tiltDegrees 回転して +X 方向へ下り傾斜する肩楕円球
            SdfPrimitivePose shoulderPose = new SdfPrimitivePose(
                new float3(0.02f, 1.32f, 0.08f),
                quaternion.RotateZ(math.radians(-tiltDegrees)),
                new float3(0.16f, 0.06f, 0.28f));

            rig.SetPrimitive(1, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = shoulderPose,
                Curr = shoulderPose
            });

            return rig;
        }

        private static BodySdfRigPair CreateSingleEllipsoidRig(float3 prevPos, float3 currPos, float3 radii)
        {
            BodySdfRigPair rig = BodySdfRigPair.Empty;
            rig.SmoothMinK = 0.0f;
            rig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = new SdfPrimitivePose(prevPos, quaternion.identity, radii),
                Curr = new SdfPrimitivePose(currPos, quaternion.identity, radii)
            });
            return rig;
        }

        private static float MeasureMaxPenetration(PonytailState state, in BodySdfRigPair rig, float tau)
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

        private static float ComputeMeanRadialSpreadAtNode(PonytailState state, int localNodeIndex)
        {
            float3 center = ComputeBundleCentroid(state, localNodeIndex);
            float sumDist = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                sumDist += math.distance(state.Positions[state.GetNodeIndex(r, localNodeIndex)], center);
            }

            return sumDist / math.max(1, state.RodCount);
        }

        private static float3 ComputeBundleCentroid(PonytailState state, int localNodeIndex)
        {
            float3 sum = float3.zero;
            for (int r = 0; r < state.RodCount; r++)
            {
                sum += state.Positions[state.GetNodeIndex(r, localNodeIndex)];
            }

            return sum / math.max(1, state.RodCount);
        }

        private static float MeasureTwoRodRelativeTangentialSpeedAfterContact(in HairProfile profile, in SolverConfig config)
        {
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);

            int midNode = profile.SegmentsPerRod / 2;
            int idxA = solver.State.GetNodeIndex(0, midNode);
            int idxB = solver.State.GetNodeIndex(1, midNode);

            // 2本のロッドが重なった状態で逆向きの接線（+Y / -Y）初速を与え、10 サブステップ後の相対接線速度を計測
            solver.State.Positions[idxA] = new float3(-0.003f, 1.5f, midNode * solver.State.SegmentLength);
            solver.State.PrevPositions[idxA] = solver.State.Positions[idxA];
            solver.State.Positions[idxB] = new float3(0.003f, 1.5f, midNode * solver.State.SegmentLength);
            solver.State.PrevPositions[idxB] = solver.State.Positions[idxB];

            solver.State.Velocities[idxA] = new float3(0.0f, 1.5f, 0.0f);
            solver.State.Velocities[idxB] = new float3(0.0f, -1.5f, 0.0f);

            solver.StepSubsteps(10, config.FixedSubstepDt, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            return math.abs(solver.State.Velocities[idxA].y - solver.State.Velocities[idxB].y);
        }

        private static void VerifySeamContinuity(
            in BodySdfRigPair rig,
            float3 startPoint,
            float3 endPoint,
            int sampleCount,
            bool requireSmoothBlend)
        {
            SdfSample prevSample = default;
            float3 prevPoint = float3.zero;
            bool sawStrictBlend = false;

            for (int s = 0; s < sampleCount; s++)
            {
                float u = sampleCount > 1 ? (float)s / (sampleCount - 1) : 0.0f;
                float3 p = math.lerp(startPoint, endPoint, u);
                SdfSample currSample = BodySdfEvaluator.Evaluate(rig, 0.0f, 1.0f, p);

                float sharpMin = float.PositiveInfinity;
                for (int i = 0; i < rig.PrimitiveCount; i++)
                {
                    BodySdfPrimitivePair prim = rig.GetPrimitive(i);
                    sharpMin = math.min(sharpMin, BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, prim.Curr, p));
                }

                Assert.IsTrue(math.isfinite(currSample.Distance), $"Non-finite SDF distance at sample {s}.");
                Assert.IsTrue(math.all(math.isfinite(currSample.Normal)), $"Non-finite SDF normal at sample {s}.");
                Assert.AreEqual(1.0f, math.length(currSample.Normal), 1e-4f, $"Normal must be unit length at sample {s}.");
                Assert.LessOrEqual(currSample.Distance, sharpMin + 1e-5f, $"Smooth-Min distance must not exceed sharp min at sample {s}.");

                if (currSample.Distance < sharpMin - 1e-4f)
                {
                    sawStrictBlend = true;
                }

                if (s > 0)
                {
                    float stepDist = math.distance(p, prevPoint);
                    float dDiff = math.abs(currSample.Distance - prevSample.Distance);
                    Assert.LessOrEqual(dDiff, stepDist + 5e-3f, $"Distance jump across seam between samples {s - 1} and {s}: |dd|={dDiff:F5} > step={stepDist:F5}.");

                    float normalDot = math.dot(prevSample.Normal, currSample.Normal);
                    Assert.Greater(normalDot, 0.85f, $"Normal discontinuity across Smooth-Min seam between samples {s - 1} and {s}: dot={normalDot:F4}.");
                }

                prevSample = currSample;
                prevPoint = p;
            }

            if (requireSmoothBlend)
            {
                Assert.IsTrue(sawStrictBlend, "Seam path should traverse the Smooth-Min blend zone.");
            }
        }

        private static void MoveAllNodesFarAway(PonytailState state)
        {
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 0; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    float3 farPos = new float3(100.0f + r * 10.0f, 100.0f + i * 2.0f, 100.0f);
                    state.Positions[idx] = farPos;
                    state.PrevPositions[idx] = farPos;
                }
            }
        }

        private static float MeasureDynamicSphereTangentialDragZ(
            in HairProfile profile,
            in SolverConfig config,
            float sphereFriction,
            out float maxPenetration)
        {
            float dt = config.FixedSubstepDt;
            // TieFrame を +X 向きにして毛束を z = 0 対称面（X-Y 平面）へ垂らし、下側の支持球（法線 +Y）上へ
            // 重力垂直抗力で載せた状態で純粋な +Z 接線掃引のみを行う（+X 押込の混入を完全排除）
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.RotateY(math.radians(90.0f)));
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            const float sphereRadius = 0.30f;
            float3 startCenter = new float3(0.10f, 1.42f - sphereRadius, 0.0f);
            float3 endCenter = startCenter + new float3(0.0f, 0.0f, 0.08f);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);

            // 1. 摩擦あり／なし対照が厳密に同一の着地姿勢から開始するよう、静止支持球（mu=0）上で 0.6 s 静定させる
            Stage2Input settleSphere = Stage2Input.Empty;
            settleSphere.SetDynamicSphere(0, new DynamicSphereInput
            {
                PrevCenter = startCenter,
                CurrCenter = startCenter,
                Radius = sphereRadius,
                Friction = 0.0f,
                Active = true
            });
            solver.StepSubsteps((int)math.round(0.6f / dt), dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, settleSphere);

            int midNode = profile.SegmentsPerRod / 2;
            float3 bundleBefore = ComputeBundleCentroid(solver.State, midNode);

            // 2. 支持球を純粋に +Z 方向のみへ 0.08 m（0.25 s）掃引し、接線摩擦ドラッグと全サブステップ貫通量を計測する
            int sweepSteps = (int)math.round(0.25f / dt);
            float3 prevCenter = startCenter;
            maxPenetration = 0.0f;

            for (int k = 1; k <= sweepSteps; k++)
            {
                float frac = (float)k / sweepSteps;
                float3 currCenter = math.lerp(startCenter, endCenter, frac);

                Stage2Input stage2 = Stage2Input.Empty;
                stage2.SetDynamicSphere(0, new DynamicSphereInput
                {
                    PrevCenter = prevCenter,
                    CurrCenter = currCenter,
                    Radius = sphereRadius,
                    Friction = sphereFriction,
                    Active = true
                });

                solver.StepSubsteps(1, dt, stationaryTie, BodySdfRigPair.Empty, WindField.Calm, stage2);

                for (int r = 0; r < solver.State.RodCount; r++)
                {
                    for (int i = 1; i < solver.State.NodesPerRod; i++)
                    {
                        int idx = solver.State.GetNodeIndex(r, i);
                        float minDist = sphereRadius + solver.State.CollisionRadii[idx];
                        float dist = math.distance(solver.State.Positions[idx], currCenter);
                        maxPenetration = math.max(maxPenetration, minDist - dist);
                    }
                }

                prevCenter = currCenter;
            }

            float3 bundleAfter = ComputeBundleCentroid(solver.State, midNode);
            return bundleAfter.z - bundleBefore.z;
        }

        private static float SimulateInclinedContourSlide(
            float tiltDegrees,
            float muStatic,
            float muDynamic,
            out float maxPenetration)
        {
            const float contactRadius = 0.01f;
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 8;
            profile.LengthMeters = 0.16f;
            profile.TotalMassKg = 0.090f / 16.0f;
            profile.BendingStiffnessRoot = 0.0f;
            profile.BendingStiffnessTip = 0.0f;
            profile.RootRadiusMeters = contactRadius;
            profile.MidRadiusMeters = contactRadius;
            profile.TipRadiusMeters = contactRadius;

            SolverConfig config = SolverConfig.Default;
            config.BodyStaticFriction = muStatic;
            config.BodyDynamicFriction = muDynamic;
            config.DragLinearNormal = 0.0f;
            config.DragLinearTangent = 0.0f;
            config.DragQuadNormal = 0.0f;
            config.DragQuadTangent = 0.0f;
            float dt = config.FixedSubstepDt;

            // Z 軸に沿う大半径カプセル（R=2.0 m）を傾斜角 tiltDegrees だけ傾けた位置に配置し、
            // 等高線（+Z 方向）に置いたロッドに対して法線が厳密に (sin(theta), cos(theta), 0) になるようにする
            const float cylinderRadius = 2.0f;
            float theta = math.radians(tiltDegrees);
            float3 slopeNormal = new float3(math.sin(theta), math.cos(theta), 0.0f);
            float3 rootPos = new float3(0.0f, 1.5f, 0.0f);
            float3 cylinderCenter = rootPos - slopeNormal * (cylinderRadius + contactRadius);

            BodySdfRigPair inclineRig = BodySdfRigPair.Empty;
            inclineRig.SmoothMinK = 0.0f;
            SdfPrimitivePose cylinderPose = new SdfPrimitivePose(
                cylinderCenter,
                quaternion.RotateX(math.radians(90.0f)),
                new float3(cylinderRadius, 1.0f, 0.0f));
            inclineRig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = cylinderPose,
                Curr = cylinderPose
            });

            TieFrame tie = new TieFrame(rootPos, quaternion.identity); // +Z 軸（水平等高線方向）
            TieFramePair stationaryTie = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);
            int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);
            float3 tipStart = solver.State.Positions[tipIdx];

            int steps = (int)math.round(0.30f / dt);
            maxPenetration = 0.0f;
            for (int k = 0; k < steps; k++)
            {
                solver.StepSubsteps(1, dt, stationaryTie, inclineRig, WindField.Calm, Stage2Input.Empty);
                maxPenetration = math.max(maxPenetration, MeasureMaxPenetration(solver.State, inclineRig, 1.0f));
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            float3 tipEnd = solver.State.Positions[tipIdx];
            float3 downslopeDir = new float3(math.cos(theta), -math.sin(theta), 0.0f);
            return math.dot(tipEnd - tipStart, downslopeDir);
        }
    }
}
