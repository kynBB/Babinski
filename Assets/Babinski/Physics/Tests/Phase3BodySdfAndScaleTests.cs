using System;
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
    /// Issue #12（HS2 素体接続・SI 単位系ガード・Smooth-Min SDF ボディフィッティング・頭皮抽出）の自動検証スイート。
    /// すべてのテストは完全合成フィクスチャのみを使用し、HS2 実アセットへ一切依存しない。
    /// </summary>
    public sealed class Phase3BodySdfAndScaleTests
    {
        [Test]
        public void SiUnitScaleGuard_AcceptsValidSiHumanAndRejectsCmMmAndBadPonytailLengths()
        {
            // 0. DefaultHs2Reference（毛先長未実測）をそのまま単一引数 Validate へ渡しても検証済み（IsValid=true）にならないこと
            CharacterScaleMetrics unmeasuredDefault = CharacterScaleMetrics.DefaultHs2Reference;
            Assert.IsFalse(unmeasuredDefault.HasMeasuredPonytailLength);
            SiUnitValidationReport unmeasuredDefaultReport = SiUnitScaleGuard.Validate(unmeasuredDefault);
            Assert.IsTrue(unmeasuredDefaultReport.IsBodyScaleValid, unmeasuredDefaultReport.SummaryMessage);
            Assert.IsFalse(unmeasuredDefaultReport.PonytailLengthMeasured);
            Assert.IsFalse(unmeasuredDefaultReport.PonytailLengthOk);
            Assert.IsFalse(unmeasuredDefaultReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.PonytailLengthUnmeasured, unmeasuredDefaultReport.ErrorKind);

            // 1. 正常な SI 素体＋実測毛先長（身長 1.62 m、頭〜肩 0.21 m、肩幅 0.34 m、毛長 0.40 m）
            CharacterScaleMetrics valid = CharacterScaleMetrics.DefaultHs2Reference.WithMeasuredPonytailLength(0.40f);
            SiUnitValidationReport validReport = SiUnitScaleGuard.Validate(valid);
            Assert.IsTrue(validReport.IsValid, validReport.SummaryMessage);
            Assert.IsTrue(validReport.PonytailLengthMeasured);
            Assert.AreEqual(SiScaleErrorKind.None, validReport.ErrorKind);
            Assert.AreEqual(1.0f, validReport.SuggestedScaleFactor, 1e-5f);

            // 2. cm スケール事故（身長 162 m = 100 倍）を即エラー検知し補正係数 0.01 を提示
            CharacterScaleMetrics cmMistake = new CharacterScaleMetrics
            {
                HeightMeters = 162.0f,
                HeadToShoulderMeters = 21.0f,
                ShoulderWidthMeters = 34.0f,
                HeadHeightMeters = 21.0f,
                PonytailLengthMeters = 0.40f,
                HasMeasuredPonytailLength = true
            };
            SiUnitValidationReport cmReport = SiUnitScaleGuard.Validate(cmMistake);
            Assert.IsFalse(cmReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.CentimeterScaleDetected, cmReport.ErrorKind);
            Assert.AreEqual(0.01f, cmReport.SuggestedScaleFactor, 1e-5f);
            Assert.Throws<InvalidOperationException>(() => SiUnitScaleGuard.ValidateOrThrow(cmMistake));

            // 3. mm スケール事故（身長 1620 m = 1000 倍）を即エラー検知し補正係数 0.001 を提示
            CharacterScaleMetrics mmMistake = new CharacterScaleMetrics
            {
                HeightMeters = 1620.0f,
                HeadToShoulderMeters = 210.0f,
                ShoulderWidthMeters = 340.0f,
                HeadHeightMeters = 210.0f,
                PonytailLengthMeters = 0.40f,
                HasMeasuredPonytailLength = true
            };
            SiUnitValidationReport mmReport = SiUnitScaleGuard.Validate(mmMistake);
            Assert.IsFalse(mmReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.MillimeterScaleDetected, mmReport.ErrorKind);
            Assert.AreEqual(0.001f, mmReport.SuggestedScaleFactor, 1e-6f);

            // 4. 二重縮小事故（0.0135〜0.0195 m 厳密レンジ）とレンジ外過小値の推奨補正係数が常に正常域 [1.35, 1.95] へ収束すること
            CharacterScaleMetrics tinyMistake = new CharacterScaleMetrics
            {
                HeightMeters = 0.0162f,
                HeadToShoulderMeters = 0.0021f,
                ShoulderWidthMeters = 0.0034f,
                HeadHeightMeters = 0.0021f,
                PonytailLengthMeters = 0.40f,
                HasMeasuredPonytailLength = true
            };
            SiUnitValidationReport tinyReport = SiUnitScaleGuard.Validate(tinyMistake);
            Assert.IsFalse(tinyReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.TooSmall, tinyReport.ErrorKind);
            Assert.AreEqual(100.0f, tinyReport.SuggestedScaleFactor, 1e-3f);

            // 二重縮小レンジ両端（0.0135 m / 0.0195 m）では 100 倍補正で厳密に [1.35, 1.95] m へ収まること
            float[] doubleDownscaleEdges = { SiUnitScaleGuard.MinHeightMeters * 0.01f, SiUnitScaleGuard.MaxHeightMeters * 0.01f };
            for (int i = 0; i < doubleDownscaleEdges.Length; i++)
            {
                CharacterScaleMetrics edge = tinyMistake;
                edge.HeightMeters = doubleDownscaleEdges[i];
                SiUnitValidationReport edgeReport = SiUnitScaleGuard.Validate(edge);
                Assert.IsFalse(edgeReport.IsValid);
                Assert.AreEqual(SiScaleErrorKind.TooSmall, edgeReport.ErrorKind);
                Assert.AreEqual(100.0f, edgeReport.SuggestedScaleFactor, 1e-3f);
                float corrected = edge.HeightMeters * edgeReport.SuggestedScaleFactor;
                Assert.That(corrected, Is.InRange(SiUnitScaleGuard.MinHeightMeters - 1e-4f, SiUnitScaleGuard.MaxHeightMeters + 1e-4f));
            }

            // 二重縮小レンジのすぐ外側（0.011 m / 0.022 m / 0.04 m）は 100 倍で誤誘導せず 1.62 / height を返すこと
            float[] nonDoubleDownscaleSmall = { 0.0110f, 0.0220f, 0.0400f };
            for (int i = 0; i < nonDoubleDownscaleSmall.Length; i++)
            {
                CharacterScaleMetrics generalSmall = tinyMistake;
                generalSmall.HeightMeters = nonDoubleDownscaleSmall[i];
                SiUnitValidationReport generalSmallReport = SiUnitScaleGuard.Validate(generalSmall);
                Assert.IsFalse(generalSmallReport.IsValid);
                Assert.AreEqual(SiScaleErrorKind.TooSmall, generalSmallReport.ErrorKind);
                Assert.AreEqual(1.62f / generalSmall.HeightMeters, generalSmallReport.SuggestedScaleFactor, 1e-2f);
                float corrected = generalSmall.HeightMeters * generalSmallReport.SuggestedScaleFactor;
                Assert.That(corrected, Is.InRange(SiUnitScaleGuard.MinHeightMeters, SiUnitScaleGuard.MaxHeightMeters));
            }

            // 5. 結び目〜毛先長レンジ外（インポート基準 0.25 - 0.55 m 外）を検知
            CharacterScaleMetrics shortTail = valid.WithMeasuredPonytailLength(0.18f);
            SiUnitValidationReport shortReport = SiUnitScaleGuard.Validate(shortTail);
            Assert.IsFalse(shortReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidPonytailLength, shortReport.ErrorKind);

            CharacterScaleMetrics longTail = valid.WithMeasuredPonytailLength(0.70f);
            SiUnitValidationReport longReport = SiUnitScaleGuard.Validate(longTail);
            Assert.IsFalse(longReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidPonytailLength, longReport.ErrorKind);

            // 6. NaN / Infinity の即時拒否
            CharacterScaleMetrics nanMetrics = valid;
            nanMetrics.HeightMeters = float.NaN;
            SiUnitValidationReport nanReport = SiUnitScaleGuard.Validate(nanMetrics);
            Assert.IsFalse(nanReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanReport.ErrorKind);

            // 7. 毛先長未実測（ValidateBodyOnly）では素体合格でも「検証済み（IsValid=true）」と扱わない
            SiUnitValidationReport bodyOnlyReport = SiUnitScaleGuard.ValidateBodyOnly(valid);
            Assert.IsTrue(bodyOnlyReport.IsBodyScaleValid, bodyOnlyReport.SummaryMessage);
            Assert.IsFalse(bodyOnlyReport.PonytailLengthMeasured);
            Assert.IsFalse(bodyOnlyReport.PonytailLengthOk);
            Assert.IsFalse(bodyOnlyReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.PonytailLengthUnmeasured, bodyOnlyReport.ErrorKind);

            // 8. ValidateBodyOnly でも cm スケール事故は即座に不合格とする
            SiUnitValidationReport bodyOnlyCmReport = SiUnitScaleGuard.ValidateBodyOnly(cmMistake);
            Assert.IsFalse(bodyOnlyCmReport.IsBodyScaleValid);
            Assert.IsFalse(bodyOnlyCmReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.CentimeterScaleDetected, bodyOnlyCmReport.ErrorKind);
        }

        [Test]
        public void BodySdfBoneRigBuilder_AutoFitDetectsScaleAccidentsAndSanitizedClampsOffsets()
        {
            HumanoidBonePoseSnapshot validPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 1.0f);

            BodySdfAutoFitResult validFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(validPose);
            Assert.IsTrue(validFit.IsValid, validFit.SummaryMessage);
            Assert.AreEqual(SiScaleErrorKind.None, validFit.ErrorKind);

            // cm スケール事故（100 倍）をクランプで隠蔽せずエラー検知すること
            HumanoidBonePoseSnapshot cmPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 100.0f);
            BodySdfAutoFitResult cmFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(cmPose);
            Assert.IsFalse(cmFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.CentimeterScaleDetected, cmFit.ErrorKind);
            Assert.Throws<InvalidOperationException>(() => BodySdfBoneRigBuilder.AutoFitProfileFromPose(cmPose));

            // mm スケール事故（1000 倍）
            HumanoidBonePoseSnapshot mmPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 1000.0f);
            BodySdfAutoFitResult mmFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(mmPose);
            Assert.IsFalse(mmFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.MillimeterScaleDetected, mmFit.ErrorKind);

            // 極小スケール事故（0.01 倍）
            HumanoidBonePoseSnapshot tinyPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 0.01f);
            BodySdfAutoFitResult tinyFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(tinyPose);
            Assert.IsFalse(tinyFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.TooSmall, tinyFit.ErrorKind);

            // M1: 必須ボーンおよび条件付きボーン（UpperChest / Shoulders）の NaN 検知
            HumanoidBonePoseSnapshot nanPose = validPose;
            nanPose.HeadPosition = new float3(float.NaN, 1.5f, 0.0f);
            BodySdfAutoFitResult nanFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(nanPose);
            Assert.IsFalse(nanFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanFit.ErrorKind);

            HumanoidBonePoseSnapshot nanUpperChest = validPose;
            nanUpperChest.HasUpperChest = true;
            nanUpperChest.UpperChestPosition = new float3(0.0f, float.NaN, 0.0f);
            BodySdfAutoFitResult nanUpperChestFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(nanUpperChest);
            Assert.IsFalse(nanUpperChestFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanUpperChestFit.ErrorKind);

            HumanoidBonePoseSnapshot nanShoulder = validPose;
            nanShoulder.HasShoulders = true;
            nanShoulder.LeftShoulderPosition = new float3(float.NaN, 1.35f, 0.0f);
            BodySdfAutoFitResult nanShoulderFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(nanShoulder);
            Assert.IsFalse(nanShoulderFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanShoulderFit.ErrorKind);

            HumanoidBonePoseSnapshot nanRot = validPose;
            nanRot.HeadRotation = new quaternion(float.NaN, 0.0f, 0.0f, 1.0f);
            BodySdfAutoFitResult nanRotFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(nanRot);
            Assert.IsFalse(nanRotFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanRotFit.ErrorKind);

            // M2: 左右非対称の上腕長異常（左 0.08 m・右 0.22 m → 平均 0.15 m でも片側異常として拒否）
            HumanoidBonePoseSnapshot asymmetricArmPose = validPose;
            asymmetricArmPose.HasLowerArms = true;
            asymmetricArmPose.LeftLowerArmPosition = asymmetricArmPose.LeftUpperArmPosition + new float3(0.0f, -0.08f, 0.0f);
            asymmetricArmPose.RightLowerArmPosition = asymmetricArmPose.RightUpperArmPosition + new float3(0.0f, -0.22f, 0.0f);
            BodySdfAutoFitResult asymmetricArmFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(asymmetricArmPose);
            Assert.IsFalse(asymmetricArmFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidAnatomyRatio, asymmetricArmFit.ErrorKind);

            // M3: Sanitized 上限（0.40 m）を超える上腕長（0.41 m）は黙って丸め込まず拒否し、0.39 m は丸めずに通すこと
            HumanoidBonePoseSnapshot overMaxArmPose = validPose;
            overMaxArmPose.HasLowerArms = true;
            overMaxArmPose.LeftLowerArmPosition = overMaxArmPose.LeftUpperArmPosition + new float3(0.0f, -0.41f, 0.0f);
            overMaxArmPose.RightLowerArmPosition = overMaxArmPose.RightUpperArmPosition + new float3(0.0f, -0.41f, 0.0f);
            BodySdfAutoFitResult overMaxArmFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(overMaxArmPose);
            Assert.IsFalse(overMaxArmFit.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidAnatomyRatio, overMaxArmFit.ErrorKind);

            HumanoidBonePoseSnapshot withinMaxArmPose = validPose;
            withinMaxArmPose.HasLowerArms = true;
            withinMaxArmPose.LeftLowerArmPosition = withinMaxArmPose.LeftUpperArmPosition + new float3(0.0f, -0.39f, 0.0f);
            withinMaxArmPose.RightLowerArmPosition = withinMaxArmPose.RightUpperArmPosition + new float3(0.0f, -0.39f, 0.0f);
            BodySdfAutoFitResult withinMaxArmFit = BodySdfBoneRigBuilder.TryAutoFitProfileFromPose(withinMaxArmPose);
            Assert.IsTrue(withinMaxArmFit.IsValid, withinMaxArmFit.SummaryMessage);
            Assert.AreEqual(0.39f, withinMaxArmFit.Profile.DefaultUpperArmLength, 1e-4f);

            // Sanitized() がオフセット群の NaN / 過大値を有限値・妥当域へクランプすること
            BodySdfFitProfile dirty = BodySdfFitProfile.DefaultHs2;
            dirty.HeadLocalCenter = new float3(float.NaN, 5.0f, -5.0f);
            dirty.ClavicleVerticalOffset = float.PositiveInfinity;
            dirty.ClavicleBackOffset = -10.0f;
            dirty.UpperTorsoLocalOffset = new float3(10.0f, float.NegativeInfinity, 10.0f);
            dirty.UpperBackLocalOffset = new float3(-10.0f, 10.0f, float.NaN);
            dirty.PelvisLocalOffset = new float3(float.NaN, -10.0f, 10.0f);

            BodySdfFitProfile clean = dirty.Sanitized();
            Assert.IsTrue(math.all(math.isfinite(clean.HeadLocalCenter)));
            Assert.That(clean.HeadLocalCenter.x, Is.InRange(-0.15f, 0.15f));
            Assert.That(clean.HeadLocalCenter.y, Is.InRange(-0.05f, 0.25f));
            Assert.That(clean.HeadLocalCenter.z, Is.InRange(-0.15f, 0.15f));
            Assert.That(clean.ClavicleVerticalOffset, Is.InRange(-0.10f, 0.12f));
            Assert.That(clean.ClavicleBackOffset, Is.InRange(-0.12f, 0.10f));
            Assert.That(clean.UpperTorsoLocalOffset.x, Is.InRange(-0.20f, 0.20f));
            Assert.That(clean.UpperTorsoLocalOffset.y, Is.InRange(-0.20f, 0.25f));
            Assert.That(clean.UpperTorsoLocalOffset.z, Is.InRange(-0.20f, 0.20f));
            Assert.That(clean.UpperBackLocalOffset.x, Is.InRange(-0.20f, 0.20f));
            Assert.That(clean.UpperBackLocalOffset.y, Is.InRange(-0.20f, 0.25f));
            Assert.That(clean.UpperBackLocalOffset.z, Is.InRange(-0.25f, 0.15f));
            Assert.That(clean.PelvisLocalOffset.x, Is.InRange(-0.20f, 0.20f));
            Assert.That(clean.PelvisLocalOffset.y, Is.InRange(-0.25f, 0.20f));
            Assert.That(clean.PelvisLocalOffset.z, Is.InRange(-0.20f, 0.20f));
        }

        [Test]
        public void BodySdfBoneRigBuilder_Builds8To10PrimitivesWithSmoothSeamsAndBoneMotionTracking()
        {
            HumanoidBonePoseSnapshot pose0 = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 1.0f);

            // SI 計測メトリクスも合成 Humanoid 素体で PASS することを確認
            CharacterScaleMetrics measured = BodySdfBoneRigBuilder.MeasureCharacterScaleMetrics(
                pose0,
                measuredBoundsHeightMeters: 1.62f,
                measuredHeadHeightMeters: 0.21f,
                measuredPonytailLengthMeters: 0.40f);
            SiUnitValidationReport scaleReport = SiUnitScaleGuard.Validate(measured);
            Assert.IsTrue(scaleReport.IsValid, scaleReport.SummaryMessage);

            // 8 プリミティブ構成（上背部・骨盤なし）
            BodySdfFitProfile fit8 = BodySdfBoneRigBuilder.AutoFitProfileFromPose(pose0, 0.030f, includeUpperBack: false, includePelvis: false);
            BodySdfRigPair rig8 = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose0, fit8);
            Assert.AreEqual(8, rig8.PrimitiveCount);

            // 10 プリミティブ構成（上背部肩甲骨=スロット8＋骨盤=スロット9）
            BodySdfFitProfile fit10 = BodySdfBoneRigBuilder.AutoFitProfileFromPose(pose0, 0.030f, includeUpperBack: true, includePelvis: true);
            BodySdfRigPair rig10 = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose0, fit10);
            Assert.AreEqual(10, rig10.PrimitiveCount);
            Assert.AreEqual(SdfPrimitiveType.Ellipsoid, rig10.GetPrimitive(BodySdfBoneRigBuilder.UpperBackSlotIndex).Type);
            Assert.AreEqual(SdfPrimitiveType.Ellipsoid, rig10.GetPrimitive(BodySdfBoneRigBuilder.PelvisSlotIndex).Type);

            // オプションプリミティブのスロット固定: 上背部無効・骨盤有効でもスロット8を予約し骨盤をスロット9へ配置
            BodySdfFitProfile fitPelvisOnly = BodySdfBoneRigBuilder.AutoFitProfileFromPose(pose0, 0.030f, includeUpperBack: false, includePelvis: true);
            BodySdfRigPair rigPelvisOnly = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose0, fitPelvisOnly);
            Assert.AreEqual(10, rigPelvisOnly.PrimitiveCount);
            Assert.AreEqual(SdfPrimitiveType.None, rigPelvisOnly.GetPrimitive(BodySdfBoneRigBuilder.UpperBackSlotIndex).Type);
            Assert.AreEqual(SdfPrimitiveType.Ellipsoid, rigPelvisOnly.GetPrimitive(BodySdfBoneRigBuilder.PelvisSlotIndex).Type);
            Assert.Less(
                math.distance(rigPelvisOnly.GetPrimitive(BodySdfBoneRigBuilder.PelvisSlotIndex).Curr.Position, pose0.HipsPosition),
                0.15f);

            // 首〜右鎖骨肩の継ぎ目で Polynomial Smooth-Min が sharp min より滑らかに橋渡しすることを確認
            float3 neckShoulderCrease = math.lerp(pose0.NeckPosition, pose0.RightUpperArmPosition, 0.45f) + new float3(0.0f, 0.04f, -0.02f);
            SdfSample smoothSample = BodySdfEvaluator.Evaluate(rig10, 0.0f, 1.0f, neckShoulderCrease);

            float sharpMin = float.PositiveInfinity;
            for (int i = 0; i < rig10.PrimitiveCount; i++)
            {
                BodySdfPrimitivePair prim = rig10.GetPrimitive(i);
                sharpMin = math.min(sharpMin, BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, prim.Curr, neckShoulderCrease));
            }

            Assert.Less(smoothSample.Distance, sharpMin, "Smooth-Min must bridge the bone-bound neck/clavicle seam.");
            Assert.AreEqual(1.0f, math.length(smoothSample.Normal), 1e-4f);
            Assert.IsTrue(math.all(math.isfinite(smoothSample.Normal)));

            // 素体が +X 方向へ 0.04 m 並進＋頭が 20° 回転したとき、BodyDisplacement が正しく追従することを確認
            HumanoidBonePoseSnapshot pose1 = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                new float3(0.04f, 0.0f, 0.0f),
                quaternion.identity,
                uniformScale: 1.0f,
                headDelta: quaternion.RotateY(math.radians(20.0f)));

            BodySdfRigPair movingRig = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose1, fit10);
            float3 shoulderSurfaceSample = pose1.RightUpperArmPosition + new float3(0.0f, 0.06f, 0.0f);
            SdfSample movingSample = BodySdfEvaluator.Evaluate(movingRig, 0.0f, 1.0f, shoulderSurfaceSample);
            Assert.Greater(movingSample.BodyDisplacement.x, 0.025f, "Bone-bound SDF must report body surface displacement for relative Coulomb friction.");

            // TieFrame がハイポニー(+50°)とローポニー(-25°)で頭部楕円球表面 + マージンへ一致することを確認
            TieFrame highTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, 50.0f);
            TieFrame lowTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, -25.0f);
            Assert.Greater(highTie.Position.y, lowTie.Position.y + 0.08f);
            Assert.AreEqual(1.0f, math.length(highTie.ForwardAxis), 1e-4f);
            Assert.Less(highTie.ForwardAxis.z, -0.3f, "Tie normal should point posteriorly (-Z).");

            // 10 プリミティブ SDF 上で 16 本ガイドロッドが安定・貫通ゼロで静定することを確認
            HairProfile hairProfile = HairProfile.Default;
            SolverConfig solverConfig = SolverConfig.Default;
            TieFrame midTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, 22.0f);
            using var solver = new PonytailSolver(hairProfile, solverConfig, midTie, Allocator.Temp);
            Assert.AreEqual(16, solver.State.RodCount);
            TieFramePair stationaryTie = TieFramePair.Stationary(midTie);

            for (int f = 0; f < 25; f++)
            {
                solver.StepFrame(1.0f / 60.0f, stationaryTie, rig10, WindField.Calm, Stage2Input.Empty);
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters), 0.005f);

            float worstPen = 0.0f;
            for (int r = 0; r < solver.State.RodCount; r++)
            {
                for (int i = 1; i < solver.State.NodesPerRod; i++)
                {
                    int idx = solver.State.GetNodeIndex(r, i);
                    float d = BodySdfEvaluator.EvaluateDistance(rig10, 1.0f, solver.State.Positions[idx]);
                    worstPen = math.max(worstPen, solver.State.CollisionRadii[idx] - d);
                }
            }

            Assert.LessOrEqual(worstPen, 1.5e-3f, $"Bone-bound 10-primitive SDF penetration was {worstPen:F5} m.");
        }

        [Test]
        public void ScalpMeshSampler_ExtractsDeterministicSamplesForVertexMaskUvAndGeometricCap()
        {
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            CreateSyntheticUvSphereMesh(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                latSegments: 36,
                lonSegments: 36,
                out float3[] verts,
                out float3[] normals,
                out float2[] uvs,
                out float4[] colors,
                out int[] tris);

            // 1. 頂点カラーマスク抽出（上半分 R=1.0、下半分 R=0.0）
            ScalpExtractionConfig colorCfg = ScalpExtractionConfig.Default;
            colorCfg.MaskMode = ScalpMaskMode.VertexColorChannel;
            colorCfg.VertexColorChannel = 0;
            colorCfg.MaskThreshold = 0.5f;
            colorCfg.TargetSampleCount = 48;

            ScalpSamplePoint[] colorSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, colorCfg);
            ScalpSamplePoint[] colorSamplesRepeat = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, colorCfg);
            Assert.AreEqual(48, colorSamples.Length);
            AssertSamplesIdentical(colorSamples, colorSamplesRepeat, "VertexColorChannel");
            for (int i = 0; i < colorSamples.Length; i++)
            {
                Assert.IsTrue(math.all(math.isfinite(colorSamples[i].LocalPosition)));
                Assert.AreEqual(1.0f, math.length(colorSamples[i].LocalNormal), 1e-4f);
                Assert.GreaterOrEqual(colorSamples[i].LocalPosition.y, fit.HeadLocalCenter.y - 0.02f);
            }

            // 2. UV 矩形マスク抽出（u in [0.20, 0.80], v in [0.55, 1.0]）: U・V 双方のフィルタ適用を検証
            ScalpExtractionConfig uvCfg = ScalpExtractionConfig.Default;
            uvCfg.MaskMode = ScalpMaskMode.UvRect;
            uvCfg.UvMin = new float2(0.20f, 0.55f);
            uvCfg.UvMax = new float2(0.80f, 1.0f);
            uvCfg.TargetSampleCount = 40;

            ScalpSamplePoint[] uvSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, uvCfg);
            ScalpSamplePoint[] uvSamplesRepeat = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, uvCfg);
            Assert.AreEqual(40, uvSamples.Length);
            AssertSamplesIdentical(uvSamples, uvSamplesRepeat, "UvRect");
            float expectedMinUvY = fit.HeadLocalCenter.y + fit.HeadRadii.y * math.sin((0.55f - 0.5f) * math.PI) - 0.01f;
            const float uvBandTolerance = 1.0f / 36.0f + 1e-4f;
            for (int i = 0; i < uvSamples.Length; i++)
            {
                ScalpSamplePoint s = uvSamples[i];
                Assert.IsTrue(math.all(math.isfinite(s.LocalPosition)));
                Assert.AreEqual(1.0f, math.length(s.LocalNormal), 1e-4f);
                Assert.GreaterOrEqual(s.ScalpUv.x, uvCfg.UvMin.x - uvBandTolerance, $"UV sample {i} violated u >= 0.20.");
                Assert.LessOrEqual(s.ScalpUv.x, uvCfg.UvMax.x + uvBandTolerance, $"UV sample {i} violated u <= 0.80.");
                Assert.GreaterOrEqual(s.ScalpUv.y, uvCfg.UvMin.y - uvBandTolerance, $"UV sample {i} violated v >= 0.55.");
                Assert.LessOrEqual(s.ScalpUv.y, uvCfg.UvMax.y + 1e-5f);
                Assert.GreaterOrEqual(s.LocalPosition.y, expectedMinUvY, $"UV sample {i} height did not match v >= 0.55 band.");
                Assert.Greater(math.dot(s.LocalNormal, s.LocalPosition - fit.HeadLocalCenter), 0.0f);
            }

            // 3. M5: 幾何ヘッドキャップ抽出（MinElevationDegrees=10° と 35° の仰角閾値適用を直接検証）
            ScalpExtractionConfig capCfg = ScalpExtractionConfig.Default;
            capCfg.MaskMode = ScalpMaskMode.GeometricHeadCap;
            capCfg.MinElevationDegrees = 10.0f;
            capCfg.TargetSampleCount = 64;

            ScalpSamplePoint[] capSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, capCfg);
            ScalpSamplePoint[] capSamplesRepeat = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, capCfg);
            Assert.AreEqual(64, capSamples.Length);
            AssertSamplesIdentical(capSamples, capSamplesRepeat, "GeometricHeadCap");

            float minElev10 = float.PositiveInfinity;
            float sumElev10 = 0.0f;
            for (int i = 0; i < capSamples.Length; i++)
            {
                ScalpSamplePoint s = capSamples[i];
                Assert.IsTrue(math.all(math.isfinite(s.LocalPosition)));
                Assert.AreEqual(1.0f, math.length(s.LocalNormal), 1e-4f);
                Assert.Greater(s.LocalNormal.y, 0.0f, $"Head cap sample {i} must have upward-pointing normal.");
                Assert.Greater(math.dot(s.LocalNormal, s.LocalPosition - fit.HeadLocalCenter), 0.0f);
                float normalizedEllipsoidRadius = math.length((s.LocalPosition - fit.HeadLocalCenter) / fit.HeadRadii);
                Assert.That(normalizedEllipsoidRadius, Is.InRange(0.95f, 1.02f), $"Head cap sample {i} strayed from head ellipsoid surface.");

                float elevDeg = ComputeEllipsoidElevationDegrees(s.LocalPosition, fit.HeadLocalCenter, fit.HeadRadii);
                minElev10 = math.min(minElev10, elevDeg);
                sumElev10 += elevDeg;
                // 三角形重心判定のため 5° 緯度帯の底辺端まで許容（10° - 4° = 6° 以上を厳格要求）
                Assert.GreaterOrEqual(elevDeg, 6.0f, $"Head cap sample {i} fell below MinElevationDegrees=10 deg band (elev={elevDeg:F2} deg).");
            }

            Assert.Greater(sumElev10 / capSamples.Length, 15.0f, "GeometricHeadCap mean elevation should sit well above 10 deg.");

            ScalpExtractionConfig highCapCfg = capCfg;
            highCapCfg.MinElevationDegrees = 35.0f;
            ScalpSamplePoint[] highCapSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, highCapCfg);
            Assert.AreEqual(64, highCapSamples.Length);

            float minElev35 = float.PositiveInfinity;
            for (int i = 0; i < highCapSamples.Length; i++)
            {
                float elevDeg = ComputeEllipsoidElevationDegrees(highCapSamples[i].LocalPosition, fit.HeadLocalCenter, fit.HeadRadii);
                minElev35 = math.min(minElev35, elevDeg);
                Assert.GreaterOrEqual(elevDeg, 30.0f, $"High cap sample {i} fell below MinElevationDegrees=35 deg band (elev={elevDeg:F2} deg).");
            }

            Assert.Greater(minElev35, minElev10 + 15.0f, $"Raising MinElevationDegrees from 10 to 35 must raise sample floor (min10={minElev10:F2}, min35={minElev35:F2}).");

            // 4. 解析フォールバックサンプラが全領域（生え際・頭頂・側頭・後頭）をカバーし幾何整合（上半球・頭頂は上向き法線）かつ決定論的であることを確認
            ScalpSamplePoint[] synthetic = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(fit.HeadLocalCenter, fit.HeadRadii, 64);
            ScalpSamplePoint[] syntheticRepeat = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(fit.HeadLocalCenter, fit.HeadRadii, 64);
            Assert.AreEqual(64, synthetic.Length);
            AssertSamplesIdentical(synthetic, syntheticRepeat, "SyntheticHeadCap");

            bool hasHairline = false;
            bool hasCrown = false;
            bool hasLeft = false;
            bool hasRight = false;
            bool hasOcciput = false;
            int upperHemisphereCount = 0;

            for (int i = 0; i < synthetic.Length; i++)
            {
                ScalpSamplePoint s = synthetic[i];
                Assert.IsTrue(math.all(math.isfinite(s.LocalPosition)));
                Assert.AreEqual(1.0f, math.length(s.LocalNormal), 1e-4f);
                Assert.Greater(math.dot(s.LocalNormal, s.LocalPosition - fit.HeadLocalCenter), 0.0f);
                float rNorm = math.length((s.LocalPosition - fit.HeadLocalCenter) / fit.HeadRadii);
                Assert.That(rNorm, Is.InRange(0.98f, 1.02f));

                if (s.LocalPosition.y > fit.HeadLocalCenter.y + 1e-4f)
                {
                    upperHemisphereCount++;
                    Assert.Greater(s.LocalNormal.y, 0.0f, $"Upper-hemisphere synthetic scalp sample {i} must have upward normal.");
                }

                if (s.Region == ScalpRegion.Crown)
                {
                    Assert.Greater(s.LocalNormal.y, 0.5f, $"Crown synthetic scalp sample {i} must point strongly upward.");
                }

                switch (s.Region)
                {
                    case ScalpRegion.Hairline: hasHairline = true; break;
                    case ScalpRegion.Crown: hasCrown = true; break;
                    case ScalpRegion.SideLeft: hasLeft = true; break;
                    case ScalpRegion.SideRight: hasRight = true; break;
                    case ScalpRegion.Occiput: hasOcciput = true; break;
                }
            }

            Assert.Greater(upperHemisphereCount, 0, "Synthetic scalp samples should include upper-hemisphere points.");
            Assert.IsTrue(hasHairline, "Synthetic scalp samples should cover hairline.");
            Assert.IsTrue(hasCrown, "Synthetic scalp samples should cover crown.");
            Assert.IsTrue(hasLeft && hasRight, "Synthetic scalp samples should cover both left and right sides.");
            Assert.IsTrue(hasOcciput, "Synthetic scalp samples should cover occiput.");
        }

        [Test]
        public void ScalpMeshSampler_SyntheticHeadCap48Samples_CoversVerticalRangeWithoutCrownOversamplingOrDuplicates()
        {
            // Issue #54 (PR #52 §7 Minor 1) 回帰テスト:
            // - 生成点数 == 48（および 64）の厳密一致と決定論性
            // - 正規化 y レンジ [-0.46, 0.995] の両端被覆と範囲遵守
            // - 頭頂帯 y in [0.85, 0.995] の二重被覆・過密が発生しないこと
            // - 全ペアの最小距離（単位楕円球方向・実 3D 距離）により重複・超近接点が排除されていること
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;

            ScalpSamplePoint[] samples48 = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                targetSampleCount: 48);
            ScalpSamplePoint[] samples48Repeat = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                targetSampleCount: 48);

            Assert.AreEqual(48, samples48.Length, "GenerateSyntheticHeadCapSamples must return exact 48 samples.");
            AssertSamplesIdentical(samples48, samples48Repeat, "SyntheticHeadCap48");

            float minNormY = float.PositiveInfinity;
            float maxNormY = float.NegativeInfinity;
            int crownBandCount = 0;
            bool hasHairline = false;
            bool hasCrown = false;
            bool hasLeft = false;
            bool hasRight = false;
            bool hasOcciput = false;

            float3[] unitDirs = new float3[samples48.Length];
            for (int i = 0; i < samples48.Length; i++)
            {
                ScalpSamplePoint s = samples48[i];
                Assert.IsTrue(math.all(math.isfinite(s.LocalPosition)));
                Assert.AreEqual(1.0f, math.length(s.LocalNormal), 1e-4f);

                float3 rel = (s.LocalPosition - fit.HeadLocalCenter) / fit.HeadRadii;
                float rNorm = math.length(rel);
                Assert.That(rNorm, Is.InRange(0.98f, 1.02f), $"Sample {i} must lie on head ellipsoid surface.");

                unitDirs[i] = rel / rNorm;
                minNormY = math.min(minNormY, unitDirs[i].y);
                maxNormY = math.max(maxNormY, unitDirs[i].y);

                Assert.GreaterOrEqual(unitDirs[i].y, -0.46f - 1e-3f, $"Sample {i} y fell below -0.46 bound ({unitDirs[i].y:F4}).");
                Assert.LessOrEqual(unitDirs[i].y, 0.995f + 1e-3f, $"Sample {i} y exceeded 0.995 bound ({unitDirs[i].y:F4}).");

                if (unitDirs[i].y >= 0.85f)
                {
                    crownBandCount++;
                }

                switch (s.Region)
                {
                    case ScalpRegion.Hairline: hasHairline = true; break;
                    case ScalpRegion.Crown: hasCrown = true; break;
                    case ScalpRegion.SideLeft: hasLeft = true; break;
                    case ScalpRegion.SideRight: hasRight = true; break;
                    case ScalpRegion.Occiput: hasOcciput = true; break;
                }
            }

            // [-0.46, 0.995] の上下端までしっかり被覆されていること
            Assert.LessOrEqual(minNormY, -0.40f, $"48-sample cap must cover lower occiput near y=-0.46 (minNormY={minNormY:F4}).");
            Assert.GreaterOrEqual(maxNormY, 0.95f, $"48-sample cap must cover crown apex near y=0.995 (maxNormY={maxNormY:F4}).");

            // 頭頂帯 y in [0.85, 0.995] の面積比は全頭皮の約 14%（48 点中 ~6.7 点想定）であり、二重被覆による過密がないこと
            Assert.GreaterOrEqual(crownBandCount, 3, $"Crown band y>=0.85 is under-sampled (count={crownBandCount}).");
            Assert.LessOrEqual(crownBandCount, 11, $"Crown band y>=0.85 is over-sampled / double-covered (count={crownBandCount}).");

            // 全ペア最小距離で重複・近接点ゼロを厳密検証
            float minUnitPairDist = float.PositiveInfinity;
            float minWorldPairDist = float.PositiveInfinity;
            for (int i = 0; i < samples48.Length; i++)
            {
                for (int j = i + 1; j < samples48.Length; j++)
                {
                    minUnitPairDist = math.min(minUnitPairDist, math.distance(unitDirs[i], unitDirs[j]));
                    minWorldPairDist = math.min(minWorldPairDist, math.distance(samples48[i].LocalPosition, samples48[j].LocalPosition));
                }
            }

            Assert.GreaterOrEqual(
                minUnitPairDist,
                0.24f,
                $"Minimum unit-sphere pair distance among 48 samples is too small (possible duplicate/cluster): {minUnitPairDist:F4}.");
            Assert.GreaterOrEqual(
                minWorldPairDist,
                0.018f,
                $"Minimum 3D pair distance among 48 samples is too small: {minWorldPairDist:F4} m.");

            Assert.IsTrue(hasHairline && hasCrown && hasLeft && hasRight && hasOcciput, "48 synthetic samples must cover all 5 scalp regions.");
        }

        private static float ComputeEllipsoidElevationDegrees(float3 localPos, float3 headCenter, float3 headRadii)
        {
            float3 rel = math.normalizesafe((localPos - headCenter) / headRadii, new float3(0.0f, 1.0f, 0.0f));
            return math.degrees(math.asin(math.clamp(rel.y, -1.0f, 1.0f)));
        }

        private static void AssertSamplesIdentical(ScalpSamplePoint[] a, ScalpSamplePoint[] b, string modeLabel)
        {
            Assert.AreEqual(a.Length, b.Length, $"{modeLabel}: sample count must be deterministic.");
            for (int i = 0; i < a.Length; i++)
            {
                Assert.AreEqual(a[i].LocalPosition, b[i].LocalPosition, $"{modeLabel}[{i}]: LocalPosition mismatch.");
                Assert.AreEqual(a[i].LocalNormal, b[i].LocalNormal, $"{modeLabel}[{i}]: LocalNormal mismatch.");
                Assert.AreEqual(a[i].ScalpUv, b[i].ScalpUv, $"{modeLabel}[{i}]: ScalpUv mismatch.");
                Assert.AreEqual(a[i].MaskWeight, b[i].MaskWeight, $"{modeLabel}[{i}]: MaskWeight mismatch.");
                Assert.AreEqual(a[i].Region, b[i].Region, $"{modeLabel}[{i}]: Region mismatch.");
            }
        }

        private static void CreateSyntheticUvSphereMesh(
            float3 center,
            float3 radii,
            int latSegments,
            int lonSegments,
            out float3[] vertices,
            out float3[] normals,
            out float2[] uvs,
            out float4[] colors,
            out int[] triangles)
        {
            int vertCount = (latSegments + 1) * (lonSegments + 1);
            vertices = new float3[vertCount];
            normals = new float3[vertCount];
            uvs = new float2[vertCount];
            colors = new float4[vertCount];

            int idx = 0;
            for (int lat = 0; lat <= latSegments; lat++)
            {
                float v = (float)lat / latSegments; // 0 = south pole, 1 = north pole
                float phi = (v - 0.5f) * math.PI;
                float cosPhi = math.cos(phi);
                float sinPhi = math.sin(phi);

                for (int lon = 0; lon <= lonSegments; lon++)
                {
                    float u = (float)lon / lonSegments;
                    float theta = u * 2.0f * math.PI;
                    float3 dir = new float3(math.sin(theta) * cosPhi, sinPhi, math.cos(theta) * cosPhi);

                    vertices[idx] = center + dir * radii;
                    normals[idx] = math.normalizesafe(dir / radii, dir);
                    uvs[idx] = new float2(u, v);
                    colors[idx] = new float4(sinPhi >= 0.0f ? 1.0f : 0.0f, 0.0f, 0.0f, 1.0f);
                    idx++;
                }
            }

            triangles = new int[latSegments * lonSegments * 6];
            int t = 0;
            int stride = lonSegments + 1;
            for (int lat = 0; lat < latSegments; lat++)
            {
                for (int lon = 0; lon < lonSegments; lon++)
                {
                    int i0 = lat * stride + lon;
                    int i1 = i0 + 1;
                    int i2 = i0 + stride;
                    int i3 = i2 + 1;

                    triangles[t++] = i0;
                    triangles[t++] = i2;
                    triangles[t++] = i1;

                    triangles[t++] = i1;
                    triangles[t++] = i2;
                    triangles[t++] = i3;
                }
            }
        }
    }
}
