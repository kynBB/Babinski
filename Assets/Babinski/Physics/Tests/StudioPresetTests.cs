using System;
using System.IO;
using System.Text;
using Babinski.Physics.Character;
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
    /// Babinski スタジオ統合プリセット（物理パラメータ・結び目位置・髪色／質感・HS2 素体 BodySdfFitProfile）の
    /// JSON シリアライズ・厳格バリデーション・復元・安全ファイル I/O を検証する NUnit スイート。
    /// すべてのファイルテストはシステム一時ディレクトリのみで完結し、リポジトリや非公開アセットに触れない。
    /// </summary>
    public sealed class StudioPresetTests
    {
        [Test]
        public void StudioPreset_FullRoundTripJson_PreservesPhysicsHairColorTieAndAll22BodySdfFitFields()
        {
            StudioPreset original = new StudioPreset
            {
                SchemaVersion = StudioPreset.CurrentSchemaVersion,
                PresetName = "シルキー黒髪ハイポニー \"Test\" \\ 1",
                Description = "肩乗っかり調整済み\n2行目メモ",
                CreatedUtcIso8601 = "2026-12-27T06:30:00Z",
                Physics = new StudioPhysicsPreset
                {
                    LengthMeters = 0.47f,
                    TotalMassKg = 0.115f,
                    ScaleMassWithLength = false,
                    StiffnessScale = 1.65f,
                    Wetness = 0.35f,
                    ActiveStrandCount = 10400,
                    RodCount = 20,
                    SegmentsPerRod = 24,
                    BodyStaticFriction = 0.52f,
                    BodyDynamicFriction = 0.27f,
                    BodySurfaceClearanceMeters = 0.003f,
                    EnableSegmentMidpointSdfProjection = true,
                    HairFriction = 0.22f
                },
                TiePlacement = new StudioTiePlacementPreset
                {
                    TieElevationDegrees = 38.5f,
                    TieDiskRadiusMeters = 0.0145f,
                    EnableBaseHair = false,
                    EnableHairTie = true
                },
                HairAppearance = new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.11f, 0.08f, 0.07f, 1.0f),
                    TipColor = new PresetColorRgba(0.24f, 0.16f, 0.12f, 0.98f),
                    PrimarySpecColor = new PresetColorRgba(0.92f, 0.94f, 1.0f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.78f, 0.54f, 0.41f, 1.0f),
                    TransmissionColor = new PresetColorRgba(0.91f, 0.52f, 0.33f, 0.95f),
                    HairTieColor = new PresetColorRgba(0.65f, 0.12f, 0.18f, 1.0f),
                    MinPixelWidth = 1.65f,
                    Opacity = 0.92f
                },
                BodySdfFit = new BodySdfFitProfile
                {
                    SmoothMinK = 0.036f,
                    HeadLocalCenter = new float3(0.003f, 0.098f, 0.015f),
                    HeadRadii = new float3(0.084f, 0.106f, 0.097f),
                    TieSurfaceMarginMeters = 0.011f,
                    NeckRadius = 0.049f,
                    NeckMinHalfLength = 0.039f,
                    ClavicleInnerRadius = 0.055f,
                    ClavicleOuterRadius = 0.047f,
                    ClavicleVerticalOffset = 0.014f,
                    ClavicleBackOffset = -0.011f,
                    UpperTorsoLocalOffset = new float3(0.001f, 0.038f, 0.007f),
                    UpperTorsoRadii = new float3(0.134f, 0.129f, 0.099f),
                    LowerTorsoRadius = 0.111f,
                    LowerTorsoHalfLength = 0.102f,
                    UpperArmRadius = 0.044f,
                    DefaultUpperArmLength = 0.265f,
                    IncludeUpperBackScapula = false,
                    UpperBackLocalOffset = new float3(0.002f, 0.082f, -0.046f),
                    UpperBackRadii = new float3(0.136f, 0.091f, 0.072f),
                    IncludePelvisHip = true,
                    PelvisLocalOffset = new float3(-0.002f, -0.029f, -0.012f),
                    PelvisRadii = new float3(0.149f, 0.098f, 0.116f)
                }
            };

            Assert.IsTrue(
                StudioPresetJsonSerializer.TrySerialize(original, out string json, out StudioPresetValidationResult serVal, validateBeforeSerialize: true, prettyPrint: true),
                serVal.SummaryMessage);
            Assert.IsTrue(serVal.IsValid);
            Assert.IsNotEmpty(json);

            Assert.IsTrue(
                StudioPresetJsonSerializer.TryDeserialize(json, out StudioPreset restored, out StudioPresetValidationResult deserVal, strictValidation: true),
                deserVal.SummaryMessage);
            Assert.IsTrue(deserVal.IsValid);
            Assert.IsFalse(deserVal.HasWarnings);

            // メタデータ
            Assert.AreEqual(original.SchemaVersion, restored.SchemaVersion);
            Assert.AreEqual(original.PresetName, restored.PresetName);
            Assert.AreEqual(original.Description, restored.Description);
            Assert.AreEqual(original.CreatedUtcIso8601, restored.CreatedUtcIso8601);

            // 物理パラメータ全項目
            Assert.AreEqual(original.Physics.LengthMeters, restored.Physics.LengthMeters, 1e-6f);
            Assert.AreEqual(original.Physics.TotalMassKg, restored.Physics.TotalMassKg, 1e-6f);
            Assert.AreEqual(original.Physics.ScaleMassWithLength, restored.Physics.ScaleMassWithLength);
            Assert.AreEqual(original.Physics.StiffnessScale, restored.Physics.StiffnessScale, 1e-6f);
            Assert.AreEqual(original.Physics.Wetness, restored.Physics.Wetness, 1e-6f);
            Assert.AreEqual(original.Physics.ActiveStrandCount, restored.Physics.ActiveStrandCount);
            Assert.AreEqual(original.Physics.RodCount, restored.Physics.RodCount);
            Assert.AreEqual(original.Physics.SegmentsPerRod, restored.Physics.SegmentsPerRod);
            Assert.AreEqual(original.Physics.BodyStaticFriction, restored.Physics.BodyStaticFriction, 1e-6f);
            Assert.AreEqual(original.Physics.BodyDynamicFriction, restored.Physics.BodyDynamicFriction, 1e-6f);
            Assert.AreEqual(original.Physics.BodySurfaceClearanceMeters, restored.Physics.BodySurfaceClearanceMeters, 1e-6f);
            Assert.AreEqual(original.Physics.EnableSegmentMidpointSdfProjection, restored.Physics.EnableSegmentMidpointSdfProjection);
            Assert.AreEqual(original.Physics.HairFriction, restored.Physics.HairFriction, 1e-6f);

            // 結び目位置全項目
            Assert.AreEqual(original.TiePlacement.TieElevationDegrees, restored.TiePlacement.TieElevationDegrees, 1e-6f);
            Assert.AreEqual(original.TiePlacement.TieDiskRadiusMeters, restored.TiePlacement.TieDiskRadiusMeters, 1e-6f);
            Assert.AreEqual(original.TiePlacement.EnableBaseHair, restored.TiePlacement.EnableBaseHair);
            Assert.AreEqual(original.TiePlacement.EnableHairTie, restored.TiePlacement.EnableHairTie);

            // 髪色・質感全項目
            AssertColorClose(original.HairAppearance.BaseColor, restored.HairAppearance.BaseColor, 1e-6f);
            AssertColorClose(original.HairAppearance.TipColor, restored.HairAppearance.TipColor, 1e-6f);
            AssertColorClose(original.HairAppearance.PrimarySpecColor, restored.HairAppearance.PrimarySpecColor, 1e-6f);
            AssertColorClose(original.HairAppearance.SecondarySpecColor, restored.HairAppearance.SecondarySpecColor, 1e-6f);
            AssertColorClose(original.HairAppearance.TransmissionColor, restored.HairAppearance.TransmissionColor, 1e-6f);
            AssertColorClose(original.HairAppearance.HairTieColor, restored.HairAppearance.HairTieColor, 1e-6f);
            Assert.AreEqual(original.HairAppearance.MinPixelWidth, restored.HairAppearance.MinPixelWidth, 1e-6f);
            Assert.AreEqual(original.HairAppearance.Opacity, restored.HairAppearance.Opacity, 1e-6f);

            // BodySdfFitProfile 全 22 フィールド
            BodySdfFitProfile a = original.BodySdfFit;
            BodySdfFitProfile b = restored.BodySdfFit;
            Assert.AreEqual(a.SmoothMinK, b.SmoothMinK, 1e-6f);
            AssertFloat3Close(a.HeadLocalCenter, b.HeadLocalCenter, 1e-6f);
            AssertFloat3Close(a.HeadRadii, b.HeadRadii, 1e-6f);
            Assert.AreEqual(a.TieSurfaceMarginMeters, b.TieSurfaceMarginMeters, 1e-6f);
            Assert.AreEqual(a.NeckRadius, b.NeckRadius, 1e-6f);
            Assert.AreEqual(a.NeckMinHalfLength, b.NeckMinHalfLength, 1e-6f);
            Assert.AreEqual(a.ClavicleInnerRadius, b.ClavicleInnerRadius, 1e-6f);
            Assert.AreEqual(a.ClavicleOuterRadius, b.ClavicleOuterRadius, 1e-6f);
            Assert.AreEqual(a.ClavicleVerticalOffset, b.ClavicleVerticalOffset, 1e-6f);
            Assert.AreEqual(a.ClavicleBackOffset, b.ClavicleBackOffset, 1e-6f);
            AssertFloat3Close(a.UpperTorsoLocalOffset, b.UpperTorsoLocalOffset, 1e-6f);
            AssertFloat3Close(a.UpperTorsoRadii, b.UpperTorsoRadii, 1e-6f);
            Assert.AreEqual(a.LowerTorsoRadius, b.LowerTorsoRadius, 1e-6f);
            Assert.AreEqual(a.LowerTorsoHalfLength, b.LowerTorsoHalfLength, 1e-6f);
            Assert.AreEqual(a.UpperArmRadius, b.UpperArmRadius, 1e-6f);
            Assert.AreEqual(a.DefaultUpperArmLength, b.DefaultUpperArmLength, 1e-6f);
            Assert.AreEqual(a.IncludeUpperBackScapula, b.IncludeUpperBackScapula);
            AssertFloat3Close(a.UpperBackLocalOffset, b.UpperBackLocalOffset, 1e-6f);
            AssertFloat3Close(a.UpperBackRadii, b.UpperBackRadii, 1e-6f);
            Assert.AreEqual(a.IncludePelvisHip, b.IncludePelvisHip);
            AssertFloat3Close(a.PelvisLocalOffset, b.PelvisLocalOffset, 1e-6f);
            AssertFloat3Close(a.PelvisRadii, b.PelvisRadii, 1e-6f);
        }

        [Test]
        public void StudioPreset_AppliesCleanlyToHairProfileSolverConfigAndPonytailSolver()
        {
            StudioPreset preset = StudioPreset.Hs2ShoulderTuned;
            preset.Physics.LengthMeters = 0.48f;
            preset.Physics.ScaleMassWithLength = true;
            preset.Physics.StiffnessScale = 1.4f;
            preset.Physics.Wetness = 0.25f;
            preset.TiePlacement.TieElevationDegrees = 35.0f;

            string json = StudioPresetJsonSerializer.Serialize(preset, validateBeforeSerialize: true, prettyPrint: false);
            Assert.IsTrue(StudioPresetJsonSerializer.TryDeserialize(json, out StudioPreset loaded, out StudioPresetValidationResult val));
            Assert.IsTrue(val.IsValid, val.SummaryMessage);

            HairProfile hairProfile = loaded.Physics.ToHairProfile(HairProfile.Default, loaded.TiePlacement.TieDiskRadiusMeters);
            SolverConfig solverConfig = SolverConfig.Default;
            loaded.Physics.ApplyToSolverConfig(ref solverConfig, loaded.BodySdfFit.SmoothMinK);

            // 長さ比例質量更新（0.090 * 0.48 / 0.40 = 0.108 kg）
            Assert.AreEqual(0.48f, hairProfile.LengthMeters, 1e-5f);
            Assert.AreEqual(0.090f * (0.48f / 0.40f), hairProfile.TotalMassKg, 1e-5f);
            Assert.AreEqual(0.48f, solverConfig.BodyStaticFriction, 1e-5f);
            Assert.AreEqual(0.28f, solverConfig.BodyDynamicFriction, 1e-5f);
            Assert.AreEqual(0.032f, solverConfig.SmoothMinK, 1e-5f);
            Assert.IsTrue(solverConfig.EnableSegmentMidpointSdfProjection);

            // FromProfiles で往復しても基準質量と摩擦が一致
            StudioPhysicsPreset captured = StudioPhysicsPreset.FromProfiles(hairProfile, solverConfig, activeStrandCount: 9500, scaleMassWithLength: true);
            Assert.AreEqual(0.090f, captured.TotalMassKg, 1e-4f);
            Assert.AreEqual(9500, captured.ActiveStrandCount);

            // 復元した BodySdfFitProfile と結び目位置・物理設定で実際に PonytailSolver を 10 フレーム回して安定動作を確認
            HumanoidBonePoseSnapshot pose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfRigPair sdfPair = BodySdfBoneRigBuilder.BuildRigPair(pose, pose, loaded.BodySdfFit);
            TieFrame tie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose, loaded.BodySdfFit, loaded.TiePlacement.TieElevationDegrees);

            using var solver = new PonytailSolver(hairProfile, solverConfig, tie, Allocator.Temp);
            for (int f = 0; f < 10; f++)
            {
                solver.StepFrame(1.0f / 60.0f, TieFramePair.Stationary(tie), sdfPair, WindField.Calm, Stage2Input.Empty);
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters), 0.005f);
        }

        [Test]
        public void StudioPresetValidator_RejectsCmScaleAccidentsOutOfRangeFrictionColorsAndNonFinite()
        {
            // 1. cm スケール事故（LengthMeters=40 m, HeadRadii=8.2 m）を黙ってクランプせず明確に拒否
            StudioPreset cmBroken = StudioPreset.Default;
            cmBroken.Physics.LengthMeters = 40.0f;
            cmBroken.BodySdfFit.HeadRadii = new float3(8.2f, 10.2f, 9.4f);

            StudioPresetValidationResult cmVal = StudioPresetValidator.Validate(cmBroken);
            Assert.IsFalse(cmVal.IsValid);
            Assert.GreaterOrEqual(cmVal.ErrorCount, 4);

            // 2. DynamicFriction > StaticFriction / 未来 SchemaVersion / 色範囲外 / NaN をすべて検知
            StudioPreset bad = StudioPreset.Default;
            bad.SchemaVersion = 99;
            bad.Physics.BodyStaticFriction = 0.30f;
            bad.Physics.BodyDynamicFriction = 0.50f;
            bad.Physics.ActiveStrandCount = 1500;
            bad.TiePlacement.TieElevationDegrees = 75.0f;
            bad.HairAppearance.BaseColor = new PresetColorRgba(1.5f, -0.1f, 0.2f, 1.0f);
            bad.BodySdfFit.NeckRadius = float.NaN;

            StudioPresetValidationResult badVal = StudioPresetValidator.Validate(bad);
            Assert.IsFalse(badVal.IsValid);
            Assert.GreaterOrEqual(badVal.ErrorCount, 6);

            // 3. NaN を含むプリセットは validateBeforeSerialize=false でもシリアライズ拒否（RFC 8259 保護）
            Assert.IsFalse(StudioPresetJsonSerializer.TrySerialize(bad, out _, out StudioPresetValidationResult serRes, validateBeforeSerialize: false));
            Assert.IsFalse(serRes.IsValid);
            Assert.Throws<InvalidOperationException>(() => StudioPresetJsonSerializer.Serialize(bad, validateBeforeSerialize: false));
        }

        [Test]
        public void StudioPresetValidator_IndividualBoundaryChecks_CoverAllSiRangesAndAll22BodySdfFitFields()
        {
            // Minor 11: メタデータ・物理 SI レンジ・結び目・髪色質感・BodySdfFitProfile 全 22 項目を個別に下限／上限／超過検証する
            Assert.IsTrue(StudioPresetValidator.Validate(StudioPreset.Default).IsValid);

            // 1. メタデータ境界
            StudioPreset badVer0 = StudioPreset.Default;
            badVer0.SchemaVersion = 0;
            AssertSingleErrorAt(StudioPresetValidator.Validate(badVer0), "schemaVersion");

            StudioPreset badVer2 = StudioPreset.Default;
            badVer2.SchemaVersion = StudioPreset.CurrentSchemaVersion + 1;
            AssertSingleErrorAt(StudioPresetValidator.Validate(badVer2), "schemaVersion");

            StudioPreset emptyName = StudioPreset.Default;
            emptyName.PresetName = "   ";
            AssertSingleErrorAt(StudioPresetValidator.Validate(emptyName), "presetName");

            StudioPreset maxName = StudioPreset.Default;
            maxName.PresetName = new string('A', StudioPreset.MaxPresetNameLength);
            Assert.IsTrue(StudioPresetValidator.Validate(maxName).IsValid);
            maxName.PresetName = new string('A', StudioPreset.MaxPresetNameLength + 1);
            AssertSingleErrorAt(StudioPresetValidator.Validate(maxName), "presetName");

            StudioPreset maxDesc = StudioPreset.Default;
            maxDesc.Description = new string('B', StudioPreset.MaxDescriptionLength);
            Assert.IsTrue(StudioPresetValidator.Validate(maxDesc).IsValid);
            maxDesc.Description = new string('B', StudioPreset.MaxDescriptionLength + 1);
            AssertSingleErrorAt(StudioPresetValidator.Validate(maxDesc), "description");

            StudioPreset maxTs = StudioPreset.Default;
            maxTs.CreatedUtcIso8601 = new string('C', StudioPreset.MaxTimestampLength);
            Assert.IsTrue(StudioPresetValidator.Validate(maxTs).IsValid);
            maxTs.CreatedUtcIso8601 = new string('C', StudioPreset.MaxTimestampLength + 1);
            AssertSingleErrorAt(StudioPresetValidator.Validate(maxTs), "createdUtcIso8601");

            // 2. 物理パラメータ（SI レンジ）
            AssertFloatBoundary("physics.lengthMeters", StudioPhysicsPreset.MinLengthMeters, StudioPhysicsPreset.MaxLengthMeters, (p, v) => { p.Physics.LengthMeters = v; return p; });
            AssertFloatBoundary("physics.totalMassKg", StudioPhysicsPreset.MinTotalMassKg, StudioPhysicsPreset.MaxTotalMassKg, (p, v) => { p.Physics.TotalMassKg = v; return p; });
            AssertFloatBoundary("physics.stiffnessScale", StudioPhysicsPreset.MinStiffnessScale, StudioPhysicsPreset.MaxStiffnessScale, (p, v) => { p.Physics.StiffnessScale = v; return p; });
            AssertFloatBoundary("physics.wetness", 0.0f, 1.0f, (p, v) => { p.Physics.Wetness = v; return p; });
            AssertIntBoundary("physics.activeStrandCount", StudioPhysicsPreset.MinActiveStrandCount, StudioPhysicsPreset.MaxActiveStrandCount, (p, v) => { p.Physics.ActiveStrandCount = v; return p; });
            AssertIntBoundary("physics.rodCount", StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount, (p, v) => { p.Physics.RodCount = v; return p; });
            AssertIntBoundary("physics.segmentsPerRod", StudioPhysicsPreset.MinSegmentsPerRod, StudioPhysicsPreset.MaxSegmentsPerRod, (p, v) => { p.Physics.SegmentsPerRod = v; return p; });
            AssertFloatBoundary("physics.bodySurfaceClearanceMeters", StudioPhysicsPreset.MinBodyClearanceMeters, StudioPhysicsPreset.MaxBodyClearanceMeters, (p, v) => { p.Physics.BodySurfaceClearanceMeters = v; return p; });
            AssertFloatBoundary("physics.hairFriction", StudioPhysicsPreset.MinHairFriction, StudioPhysicsPreset.MaxHairFriction, (p, v) => { p.Physics.HairFriction = v; return p; });

            // 摩擦係数の上下限および Dynamic <= Static 制約
            StudioPreset fricMin = StudioPreset.Default;
            fricMin.Physics.BodyStaticFriction = StudioPhysicsPreset.MinBodyFriction;
            fricMin.Physics.BodyDynamicFriction = StudioPhysicsPreset.MinBodyFriction;
            Assert.IsTrue(StudioPresetValidator.Validate(fricMin).IsValid);

            StudioPreset fricMax = StudioPreset.Default;
            fricMax.Physics.BodyStaticFriction = StudioPhysicsPreset.MaxBodyFriction;
            fricMax.Physics.BodyDynamicFriction = StudioPhysicsPreset.MaxBodyFriction;
            Assert.IsTrue(StudioPresetValidator.Validate(fricMax).IsValid);

            StudioPreset staticLow = fricMin;
            staticLow.Physics.BodyStaticFriction = StudioPhysicsPreset.MinBodyFriction - 1e-3f;
            AssertHasErrorPath(StudioPresetValidator.Validate(staticLow), "physics.bodyStaticFriction");

            StudioPreset staticHigh = fricMax;
            staticHigh.Physics.BodyStaticFriction = StudioPhysicsPreset.MaxBodyFriction + 1e-3f;
            AssertSingleErrorAt(StudioPresetValidator.Validate(staticHigh), "physics.bodyStaticFriction");

            StudioPreset dynLow = fricMin;
            dynLow.Physics.BodyDynamicFriction = StudioPhysicsPreset.MinBodyFriction - 1e-3f;
            AssertSingleErrorAt(StudioPresetValidator.Validate(dynLow), "physics.bodyDynamicFriction");

            StudioPreset dynHigh = fricMax;
            dynHigh.Physics.BodyDynamicFriction = StudioPhysicsPreset.MaxBodyFriction + 1e-3f;
            AssertHasErrorPath(StudioPresetValidator.Validate(dynHigh), "physics.bodyDynamicFriction");

            StudioPreset dynGtStatic = StudioPreset.Default;
            dynGtStatic.Physics.BodyStaticFriction = 0.40f;
            dynGtStatic.Physics.BodyDynamicFriction = 0.401f;
            AssertSingleErrorAt(StudioPresetValidator.Validate(dynGtStatic), "physics.bodyDynamicFriction");

            // 3. 結び目配置パラメータ
            AssertFloatBoundary("tiePlacement.tieElevationDegrees", StudioTiePlacementPreset.MinTieElevationDegrees, StudioTiePlacementPreset.MaxTieElevationDegrees, (p, v) => { p.TiePlacement.TieElevationDegrees = v; return p; });
            AssertFloatBoundary("tiePlacement.tieDiskRadiusMeters", StudioTiePlacementPreset.MinTieDiskRadiusMeters, StudioTiePlacementPreset.MaxTieDiskRadiusMeters, (p, v) => { p.TiePlacement.TieDiskRadiusMeters = v; return p; });

            // 4. 髪色・質感パラメータ
            AssertColorBoundary("hairAppearance.baseColor", (p, c) => { p.HairAppearance.BaseColor = c; return p; });
            AssertColorBoundary("hairAppearance.tipColor", (p, c) => { p.HairAppearance.TipColor = c; return p; });
            AssertColorBoundary("hairAppearance.primarySpecColor", (p, c) => { p.HairAppearance.PrimarySpecColor = c; return p; });
            AssertColorBoundary("hairAppearance.secondarySpecColor", (p, c) => { p.HairAppearance.SecondarySpecColor = c; return p; });
            AssertColorBoundary("hairAppearance.transmissionColor", (p, c) => { p.HairAppearance.TransmissionColor = c; return p; });
            AssertColorBoundary("hairAppearance.hairTieColor", (p, c) => { p.HairAppearance.HairTieColor = c; return p; });
            AssertFloatBoundary("hairAppearance.minPixelWidth", StudioHairAppearancePreset.MinPixelWidthLimit, StudioHairAppearancePreset.MaxPixelWidthLimit, (p, v) => { p.HairAppearance.MinPixelWidth = v; return p; });
            AssertFloatBoundary("hairAppearance.opacity", StudioHairAppearancePreset.MinOpacityLimit, StudioHairAppearancePreset.MaxOpacityLimit, (p, v) => { p.HairAppearance.Opacity = v; return p; });

            // 5. BodySdfFitProfile 全 22 項目（数値・float3 20 項目＋bool 2 項目）
            AssertFloatBoundary("bodySdfFit.smoothMinK", 0.0f, 0.08f, (p, v) => { p.BodySdfFit.SmoothMinK = v; return p; });
            AssertFloat3Boundary("bodySdfFit.headLocalCenter", new float3(-0.15f, -0.05f, -0.15f), new float3(0.15f, 0.25f, 0.15f), (p, v) => { p.BodySdfFit.HeadLocalCenter = v; return p; });
            AssertFloat3Boundary("bodySdfFit.headRadii", new float3(0.05f), new float3(0.16f), (p, v) => { p.BodySdfFit.HeadRadii = v; return p; });
            AssertFloatBoundary("bodySdfFit.tieSurfaceMarginMeters", 0.0f, 0.03f, (p, v) => { p.BodySdfFit.TieSurfaceMarginMeters = v; return p; });
            AssertFloatBoundary("bodySdfFit.neckRadius", 0.025f, 0.08f, (p, v) => { p.BodySdfFit.NeckRadius = v; return p; });
            AssertFloatBoundary("bodySdfFit.neckMinHalfLength", 0.015f, 0.10f, (p, v) => { p.BodySdfFit.NeckMinHalfLength = v; return p; });
            AssertFloatBoundary("bodySdfFit.clavicleInnerRadius", 0.025f, 0.09f, (p, v) => { p.BodySdfFit.ClavicleInnerRadius = v; return p; });
            AssertFloatBoundary("bodySdfFit.clavicleOuterRadius", 0.022f, 0.08f, (p, v) => { p.BodySdfFit.ClavicleOuterRadius = v; return p; });
            AssertFloatBoundary("bodySdfFit.clavicleVerticalOffset", -0.10f, 0.12f, (p, v) => { p.BodySdfFit.ClavicleVerticalOffset = v; return p; });
            AssertFloatBoundary("bodySdfFit.clavicleBackOffset", -0.12f, 0.10f, (p, v) => { p.BodySdfFit.ClavicleBackOffset = v; return p; });
            AssertFloat3Boundary("bodySdfFit.upperTorsoLocalOffset", new float3(-0.20f, -0.20f, -0.20f), new float3(0.20f, 0.25f, 0.20f), (p, v) => { p.BodySdfFit.UpperTorsoLocalOffset = v; return p; });
            AssertFloat3Boundary("bodySdfFit.upperTorsoRadii", new float3(0.06f), new float3(0.25f), (p, v) => { p.BodySdfFit.UpperTorsoRadii = v; return p; });
            AssertFloatBoundary("bodySdfFit.lowerTorsoRadius", 0.06f, 0.22f, (p, v) => { p.BodySdfFit.LowerTorsoRadius = v; return p; });
            AssertFloatBoundary("bodySdfFit.lowerTorsoHalfLength", 0.04f, 0.22f, (p, v) => { p.BodySdfFit.LowerTorsoHalfLength = v; return p; });
            AssertFloatBoundary("bodySdfFit.upperArmRadius", 0.02f, 0.08f, (p, v) => { p.BodySdfFit.UpperArmRadius = v; return p; });
            AssertFloatBoundary("bodySdfFit.defaultUpperArmLength", BodySdfFitProfile.MinDefaultUpperArmLengthMeters, BodySdfFitProfile.MaxDefaultUpperArmLengthMeters, (p, v) => { p.BodySdfFit.DefaultUpperArmLength = v; return p; });
            AssertFloat3Boundary("bodySdfFit.upperBackLocalOffset", new float3(-0.20f, -0.20f, -0.25f), new float3(0.20f, 0.25f, 0.15f), (p, v) => { p.BodySdfFit.UpperBackLocalOffset = v; return p; });
            AssertFloat3Boundary("bodySdfFit.upperBackRadii", new float3(0.05f), new float3(0.22f), (p, v) => { p.BodySdfFit.UpperBackRadii = v; return p; });
            AssertFloat3Boundary("bodySdfFit.pelvisLocalOffset", new float3(-0.20f, -0.25f, -0.20f), new float3(0.20f, 0.20f, 0.20f), (p, v) => { p.BodySdfFit.PelvisLocalOffset = v; return p; });
            AssertFloat3Boundary("bodySdfFit.pelvisRadii", new float3(0.07f), new float3(0.26f), (p, v) => { p.BodySdfFit.PelvisRadii = v; return p; });

            StudioPreset boolToggle = StudioPreset.Default;
            boolToggle.BodySdfFit.IncludeUpperBackScapula = false;
            boolToggle.BodySdfFit.IncludePelvisHip = false;
            Assert.IsTrue(StudioPresetValidator.Validate(boolToggle).IsValid);
            boolToggle.BodySdfFit.IncludeUpperBackScapula = true;
            boolToggle.BodySdfFit.IncludePelvisHip = true;
            Assert.IsTrue(StudioPresetValidator.Validate(boolToggle).IsValid);
        }

        [Test]
        public void StudioPresetJsonSerializer_StrictRejectsMissingAndOutOfRangeWhileLenientSanitizesWithWarnings()
        {
            // 必須セクション欠落＋範囲外値（tieElevationDegrees=80, lengthMeters=0.90）＋Hex色指定を含む JSON
            const string partialJson = @"{
  ""schemaVersion"": 1,
  ""presetName"": ""Partial Preset"",
  ""physics"": {
    ""lengthMeters"": 0.90,
    ""wetness"": 0.4
  },
  ""tiePlacement"": {
    ""tieElevationDegrees"": 80.0
  },
  ""hairAppearance"": {
    ""baseColor"": ""#336699FF""
  }
}";

            // strictValidation = true: 必須欠落・範囲外を拒否
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(partialJson, out _, out StudioPresetValidationResult strictVal, strictValidation: true));
            Assert.IsFalse(strictVal.IsValid);
            Assert.Greater(strictVal.ErrorCount, 0);

            // strictValidation = false: 既定値補完＋安全レンジへサニタイズ＋警告記録
            Assert.IsTrue(StudioPresetJsonSerializer.TryDeserialize(partialJson, out StudioPreset recovered, out StudioPresetValidationResult lenientVal, strictValidation: false), lenientVal.SummaryMessage);
            Assert.IsTrue(lenientVal.IsValid);
            Assert.IsTrue(lenientVal.HasWarnings);
            Assert.AreEqual(StudioPhysicsPreset.MaxLengthMeters, recovered.Physics.LengthMeters, 1e-5f);
            Assert.AreEqual(0.4f, recovered.Physics.Wetness, 1e-5f);
            Assert.AreEqual(StudioTiePlacementPreset.MaxTieElevationDegrees, recovered.TiePlacement.TieElevationDegrees, 1e-5f);
            Assert.AreEqual(0x33 / 255.0f, recovered.HairAppearance.BaseColor.R, 1e-5f);
            Assert.AreEqual(0x66 / 255.0f, recovered.HairAppearance.BaseColor.G, 1e-5f);
            Assert.AreEqual(0x99 / 255.0f, recovered.HairAppearance.BaseColor.B, 1e-5f);
            Assert.IsTrue(StudioPresetValidator.Validate(recovered).IsValid);

            // ただし型不一致・未来スキーマは lenient モードでも必ず拒否すること
            const string wrongTypeJson = @"{ ""schemaVersion"": 1, ""physics"": { ""activeStrandCount"": 8000.5 } }";
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(wrongTypeJson, out _, out StudioPresetValidationResult typeVal, strictValidation: false));
            Assert.IsFalse(typeVal.IsValid);

            const string futureVersionJson = @"{ ""schemaVersion"": 2 }";
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(futureVersionJson, out _, out StudioPresetValidationResult verVal, strictValidation: false));
            Assert.IsFalse(verVal.IsValid);
        }

        [Test]
        public void StudioPresetJsonSerializer_RejectsMalformedJsonDuplicateKeysTrailingGarbageAndDeepNesting()
        {
            string[] badJsonInputs =
            {
                "",
                "   ",
                "[]",
                "{ \"schemaVersion\": 1 } trailing",
                "{ \"schemaVersion\": 01 }",
                "{ \"schemaVersion\": 1, \"schemaVersion\": 1 }",
                "{ \"schemaVersion\": 1, \"physics\": { \"lengthMeters\": NaN } }",
                "{ \"schemaVersion\": 1, \"physics\": { \"lengthMeters\": 1e500 } }",
                "{ \"schemaVersion\": 1, \"presetName\": \"unterminated }",
                "{ \"schemaVersion\": 1, \"presetName\": \"bad\\xescape\" }",
                new string('{', 40) + new string('}', 40)
            };

            for (int i = 0; i < badJsonInputs.Length; i++)
            {
                bool ok = StudioPresetJsonSerializer.TryDeserialize(badJsonInputs[i], out _, out StudioPresetValidationResult val, strictValidation: false);
                Assert.IsFalse(ok, $"Malformed JSON case #{i} must be rejected: {badJsonInputs[i]}");
                Assert.IsFalse(val.IsValid, $"Malformed JSON case #{i} must report IsValid=false.");
            }
        }

        [Test]
        public void StudioPresetJsonSerializer_RejectsValidDeepNestedJsonExceedingMaxDepth()
        {
            // Minor 10: 構文上正当なキー付き JSON でネスト深度上限（MaxNestingDepth = 32）境界そのものを厳密検証
            string validDepth32Obj = BuildNestedObjectJson(StudioPresetJsonSerializer.MaxNestingDepth, leafJson: "1");
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(validDepth32Obj, out _, out StudioPresetValidationResult depth32Val, strictValidation: false));
            Assert.IsFalse(depth32Val.ParseFailed, $"Syntactically valid depth-{StudioPresetJsonSerializer.MaxNestingDepth} JSON must pass parser (fail only on missing schemaVersion).");

            string overDepth33Obj = BuildNestedObjectJson(StudioPresetJsonSerializer.MaxNestingDepth + 1, leafJson: "1");
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(overDepth33Obj, out _, out StudioPresetValidationResult depth33ObjVal, strictValidation: false));
            Assert.IsTrue(depth33ObjVal.ParseFailed);
            StringAssert.Contains("nesting depth", depth33ObjVal.SummaryMessage);

            // 空オブジェクト終端の深度 33 も上限超過で拒否されること
            string overDepth33EmptyObj = BuildNestedObjectJson(StudioPresetJsonSerializer.MaxNestingDepth, leafJson: "{}");
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(overDepth33EmptyObj, out _, out StudioPresetValidationResult depth33EmptyVal, strictValidation: false));
            Assert.IsTrue(depth33EmptyVal.ParseFailed);
            StringAssert.Contains("nesting depth", depth33EmptyVal.SummaryMessage);

            // 正当なネスト配列の深度 33 も上限超過で拒否されること
            string overDepth33Arr = new string('[', StudioPresetJsonSerializer.MaxNestingDepth + 1) + "1" + new string(']', StudioPresetJsonSerializer.MaxNestingDepth + 1);
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(overDepth33Arr, out _, out StudioPresetValidationResult depth33ArrVal, strictValidation: false));
            Assert.IsTrue(depth33ArrVal.ParseFailed);
            StringAssert.Contains("nesting depth", depth33ArrVal.SummaryMessage);
        }

        [Test]
        public void StudioPresetJsonSerializer_OptOutSchemaCheckUnknownKeysBomAndSurrogates_MatchContracts()
        {
            // 1. Minor 1: validateBeforeSerialize: false でも SchemaVersion 不一致を拒否（「書けるが読めない」JSON を防止）
            StudioPreset wrongSchema = StudioPreset.Default;
            wrongSchema.SchemaVersion = StudioPreset.CurrentSchemaVersion + 1;
            Assert.IsFalse(StudioPresetJsonSerializer.TrySerialize(wrongSchema, out _, out StudioPresetValidationResult badSchemaRes, validateBeforeSerialize: false));
            AssertSingleErrorAt(badSchemaRes, "schemaVersion");

            StudioPreset zeroSchema = StudioPreset.Default;
            zeroSchema.SchemaVersion = 0;
            Assert.IsFalse(StudioPresetJsonSerializer.TrySerialize(zeroSchema, out _, out StudioPresetValidationResult zeroSchemaRes, validateBeforeSerialize: false));
            AssertSingleErrorAt(zeroSchemaRes, "schemaVersion");

            // SchemaVersion が一致し全値が有限なら、範囲外値でも opt-out シリアライズは成功する
            StudioPreset outOfRangeFinite = StudioPreset.Default;
            outOfRangeFinite.Physics.LengthMeters = 5.0f;
            Assert.IsTrue(StudioPresetJsonSerializer.TrySerialize(outOfRangeFinite, out string optOutJson, out StudioPresetValidationResult optOutRes, validateBeforeSerialize: false));
            Assert.IsTrue(optOutRes.IsValid);
            Assert.IsNotEmpty(optOutJson);

            // 2. Minor 2: strict モードはルート・各セクション・float3・color の未知プロパティを拒否し、lenient は警告無視
            string validCompact = StudioPresetJsonSerializer.Serialize(StudioPreset.Default, validateBeforeSerialize: true, prettyPrint: false);
            (string injectedJson, string expectedUnknownPath)[] unknownKeyCases =
            {
                (InjectKeyAfter(validCompact, "\"schemaVersion\":1,", "\"unknownRoot\":123,"), "unknownRoot"),
                (InjectKeyAfter(validCompact, "\"physics\":{", "\"unknownPhysics\":1.0,"), "physics.unknownPhysics"),
                (InjectKeyAfter(validCompact, "\"tiePlacement\":{", "\"unknownTie\":true,"), "tiePlacement.unknownTie"),
                (InjectKeyAfter(validCompact, "\"hairAppearance\":{", "\"unknownApp\":\"x\","), "hairAppearance.unknownApp"),
                (InjectKeyAfter(validCompact, "\"bodySdfFit\":{", "\"unknownSdf\":0.5,"), "bodySdfFit.unknownSdf"),
                (InjectKeyAfter(validCompact, "\"headRadii\":{", "\"w\":1.0,"), "bodySdfFit.headRadii.w"),
                (InjectKeyAfter(validCompact, "\"baseColor\":{", "\"extra\":1.0,"), "hairAppearance.baseColor.extra")
            };

            for (int i = 0; i < unknownKeyCases.Length; i++)
            {
                string caseJson = unknownKeyCases[i].injectedJson;
                string expectedPath = unknownKeyCases[i].expectedUnknownPath;

                Assert.IsFalse(
                    StudioPresetJsonSerializer.TryDeserialize(caseJson, out _, out StudioPresetValidationResult strictUnknownVal, strictValidation: true),
                    $"Strict mode must reject unknown property '{expectedPath}'.");
                AssertSingleErrorAt(strictUnknownVal, expectedPath);

                Assert.IsTrue(
                    StudioPresetJsonSerializer.TryDeserialize(caseJson, out _, out StudioPresetValidationResult lenientUnknownVal, strictValidation: false),
                    $"Lenient mode must accept JSON with unknown property '{expectedPath}' as warning.");
                Assert.IsTrue(lenientUnknownVal.IsValid);
                Assert.IsTrue(lenientUnknownVal.HasWarnings);
            }

            // 3. Minor 3: 文字列先頭の UTF-8 BOM (U+FEFF) は受理し、BOM 単独や文書途中の BOM は拒否
            Assert.IsTrue(
                StudioPresetJsonSerializer.TryDeserialize("\uFEFF" + validCompact, out StudioPreset bomLoaded, out StudioPresetValidationResult bomVal, strictValidation: true),
                bomVal.SummaryMessage);
            Assert.IsTrue(bomVal.IsValid);
            Assert.AreEqual(StudioPreset.Default.PresetName, bomLoaded.PresetName);

            Assert.IsTrue(
                StudioPresetJsonSerializer.TryDeserialize("\uFEFF  \n" + validCompact, out _, out StudioPresetValidationResult bomWsVal, strictValidation: true),
                bomWsVal.SummaryMessage);

            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize("\uFEFF", out _, out StudioPresetValidationResult bomOnlyVal, strictValidation: false));
            Assert.IsTrue(bomOnlyVal.ParseFailed);

            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize("{ \uFEFF \"schemaVersion\": 1 }", out _, out StudioPresetValidationResult midBomVal, strictValidation: false));
            Assert.IsTrue(midBomVal.ParseFailed);

            // 4. Minor 4: 単独サロゲート拒否・正当サロゲートペア受理・U+2028/U+2029 および単独サロゲートのエスケープ
            string[] badSurrogateAndHexInputs =
            {
                "{ \"schemaVersion\": 1, \"presetName\": \"\\uD800\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"\\uDC00\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"\\uDC00\\uD800\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"\\uD83D\\u0041\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"\\u 041\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"bad" + '\uD800' + "\" }",
                "{ \"schemaVersion\": 1, \"presetName\": \"bad" + '\uDC00' + "\" }"
            };

            for (int i = 0; i < badSurrogateAndHexInputs.Length; i++)
            {
                Assert.IsFalse(
                    StudioPresetJsonSerializer.TryDeserialize(badSurrogateAndHexInputs[i], out _, out StudioPresetValidationResult badSurVal, strictValidation: false),
                    $"Invalid surrogate/hex case #{i} must be rejected.");
                Assert.IsTrue(badSurVal.ParseFailed);
            }

            // 正当なサロゲートペアエスケープ \uD83D\uDE00 は正しくデコードされること
            const string validEscapedPairJson = "{ \"schemaVersion\": 1, \"presetName\": \"Smile \\uD83D\\uDE00\" }";
            Assert.IsTrue(
                StudioPresetJsonSerializer.TryDeserialize(validEscapedPairJson, out StudioPreset pairPreset, out StudioPresetValidationResult pairVal, strictValidation: false),
                pairVal.SummaryMessage);
            Assert.AreEqual("Smile \uD83D\uDE00", pairPreset.PresetName);

            // U+2028 / U+2029 のエスケープ出力と往復復元、および正当サロゲートペアの往復保持
            StudioPreset unicodePreset = StudioPreset.Default;
            unicodePreset.PresetName = "Ribbon \uD83C\uDF80";
            unicodePreset.Description = "LineSep\u2028ParaSep\u2029End";
            string unicodeJson = StudioPresetJsonSerializer.Serialize(unicodePreset, validateBeforeSerialize: true, prettyPrint: false);
            StringAssert.Contains("\\u2028", unicodeJson);
            StringAssert.Contains("\\u2029", unicodeJson);
            Assert.IsFalse(unicodeJson.Contains("\u2028"), "Raw U+2028 must be escaped in serialized JSON.");
            Assert.IsFalse(unicodeJson.Contains("\u2029"), "Raw U+2029 must be escaped in serialized JSON.");

            Assert.IsTrue(
                StudioPresetJsonSerializer.TryDeserialize(unicodeJson, out StudioPreset unicodeRestored, out StudioPresetValidationResult unicodeVal, strictValidation: true),
                unicodeVal.SummaryMessage);
            Assert.AreEqual(unicodePreset.PresetName, unicodeRestored.PresetName);
            Assert.AreEqual(unicodePreset.Description, unicodeRestored.Description);

            // 単独サロゲートを WriteEscapedString が \uXXXX へエスケープすること（生の不正 UTF-16 を出力しない）
            StudioPreset loneSurrogatePreset = StudioPreset.Default;
            loneSurrogatePreset.Description = "Hi" + '\uD800' + "Lo" + '\uDC00';
            Assert.IsTrue(StudioPresetJsonSerializer.TrySerialize(loneSurrogatePreset, out string loneJson, out _, validateBeforeSerialize: true, prettyPrint: false));
            StringAssert.Contains("\\uD800", loneJson);
            StringAssert.Contains("\\uDC00", loneJson);
            Assert.IsFalse(StudioPresetJsonSerializer.TryDeserialize(loneJson, out _, out StudioPresetValidationResult loneDeserVal, strictValidation: false));
            Assert.IsTrue(loneDeserVal.ParseFailed);
        }

        [Test]
        public void PresetColorRgba_HexRoundTripAndInvalidInputs()
        {
            PresetColorRgba original = new PresetColorRgba(0.2f, 0.4f, 0.8f, 0.6f);
            string hex = original.ToHexRgba();
            Assert.IsTrue(PresetColorRgba.TryParseHex(hex, out PresetColorRgba parsed));
            AssertColorClose(original, parsed, 1.0f / 255.0f + 1e-5f);

            string hexRgb = original.ToHexRgb();
            Assert.AreEqual(7, hexRgb.Length);
            Assert.IsTrue(PresetColorRgba.TryParseHex(hexRgb, out PresetColorRgba parsedRgb));
            Assert.AreEqual(original.R, parsedRgb.R, 1.0f / 255.0f + 1e-5f);
            Assert.AreEqual(original.G, parsedRgb.G, 1.0f / 255.0f + 1e-5f);
            Assert.AreEqual(original.B, parsedRgb.B, 1.0f / 255.0f + 1e-5f);
            Assert.AreEqual(1.0f, parsedRgb.A, 1e-5f);

            Assert.IsTrue(PresetColorRgba.TryParseHex("FF8000", out PresetColorRgba rgbOnly));
            Assert.AreEqual(1.0f, rgbOnly.R, 1e-5f);
            Assert.AreEqual(128.0f / 255.0f, rgbOnly.G, 1e-5f);
            Assert.AreEqual(0.0f, rgbOnly.B, 1e-5f);
            Assert.AreEqual(1.0f, rgbOnly.A, 1e-5f);

            Assert.IsFalse(PresetColorRgba.TryParseHex("#12345", out _));
            Assert.IsFalse(PresetColorRgba.TryParseHex("#GGGGGG", out _));
            Assert.IsFalse(PresetColorRgba.TryParseHex("#12 3456", out _));
            Assert.IsFalse(PresetColorRgba.TryParseHex("", out _));
        }

        [Test]
        public void StudioPresetFileStore_AtomicSaveOverwriteLoadAndListInTempDirectory()
        {
            string tempDir = Path.Combine(Path.GetTempPath(), "BabinskiPresetTest_" + Guid.NewGuid().ToString("N"));
            try
            {
                StudioPreset presetA = StudioPreset.Default;
                presetA.PresetName = "Preset Alpha";
                presetA.Physics.LengthMeters = 0.35f;

                Assert.IsTrue(
                    StudioPresetFileStore.SaveToDirectory(tempDir, "alpha", presetA, out string savedAlpha, out StudioPresetValidationResult saveValA),
                    saveValA.SummaryMessage);
                Assert.IsTrue(File.Exists(savedAlpha));
                Assert.IsTrue(savedAlpha.EndsWith("alpha.json", StringComparison.OrdinalIgnoreCase));

                // 2 つ目を保存し、さらに 1 つ目を原子的に上書き
                StudioPreset presetB = StudioPreset.Hs2ShoulderTuned;
                Assert.IsTrue(
                    StudioPresetFileStore.SaveToDirectory(tempDir, "beta.json", presetB, out string savedBeta, out StudioPresetValidationResult saveValB),
                    saveValB.SummaryMessage);
                Assert.IsTrue(File.Exists(savedBeta));

                presetA.Physics.LengthMeters = 0.51f;
                presetA.TiePlacement.TieElevationDegrees = -15.0f;
                Assert.IsTrue(
                    StudioPresetFileStore.SaveToDirectory(tempDir, "alpha", presetA, out string overwrittenAlpha, out StudioPresetValidationResult overwriteVal),
                    overwriteVal.SummaryMessage);
                Assert.AreEqual(savedAlpha, overwrittenAlpha);

                // 一時ファイル (.tmp) が残っていないこと
                Assert.AreEqual(0, Directory.GetFiles(tempDir, "*.tmp").Length, "Atomic save must not leave stray .tmp files.");

                // 読込一致検証
                Assert.IsTrue(
                    StudioPresetFileStore.TryLoadFromDirectory(tempDir, "alpha", out StudioPreset loadedA, out StudioPresetValidationResult loadValA),
                    loadValA.SummaryMessage);
                Assert.AreEqual(0.51f, loadedA.Physics.LengthMeters, 1e-6f);
                Assert.AreEqual(-15.0f, loadedA.TiePlacement.TieElevationDegrees, 1e-6f);

                // 一覧取得が決定論的ソート順で .json 2 件を返すこと
                string[] listed = StudioPresetFileStore.ListPresetFiles(tempDir);
                Assert.AreEqual(2, listed.Length);
                Assert.AreEqual("alpha.json", Path.GetFileName(listed[0]));
                Assert.AreEqual("beta.json", Path.GetFileName(listed[1]));
            }
            finally
            {
                if (Directory.Exists(tempDir))
                {
                    Directory.Delete(tempDir, recursive: true);
                }
            }
        }

        [Test]
        public void StudioPresetFileStore_RejectsPathTraversalReservedNamesNonJsonAndOversizedFiles()
        {
            string tempDir = Path.Combine(Path.GetTempPath(), "BabinskiPresetSecurity_" + Guid.NewGuid().ToString("N"));
            try
            {
                Directory.CreateDirectory(tempDir);

                string[] unsafeNames =
                {
                    "",
                    "   ",
                    "../escape.json",
                    "..\\escape.json",
                    "sub/nested.json",
                    "sub\\nested.json",
                    Path.Combine(tempDir, "abs.json"),
                    "CON",
                    "CON.json",
                    "CON.foo.json",
                    "nul.json",
                    "NUL.bar.baz.json",
                    "com1.extra.json",
                    "LPT9.test.json",
                    "bad.txt",
                    "trailing.",
                    "bad:name.json",
                    "bad*name.json"
                };

                for (int i = 0; i < unsafeNames.Length; i++)
                {
                    Assert.IsFalse(
                        StudioPresetFileStore.ResolveSafePresetPath(tempDir, unsafeNames[i], out _, out string err),
                        $"Unsafe preset name #{i} ('{unsafeNames[i]}') must be rejected.");
                    Assert.IsNotEmpty(err);
                }

                // 1 MiB 超過ファイルの読込を拒否すること
                string oversizedPath = Path.Combine(tempDir, "oversized.json");
                File.WriteAllText(oversizedPath, new string(' ', (int)StudioPresetFileStore.MaxPresetFileBytes + 64));
                Assert.IsFalse(StudioPresetFileStore.TryLoadFromFile(oversizedPath, out _, out StudioPresetValidationResult sizeVal));
                Assert.IsFalse(sizeVal.IsValid);

                // 存在しないファイル・非 .json パスの読込を拒否すること
                Assert.IsFalse(StudioPresetFileStore.TryLoadFromFile(Path.Combine(tempDir, "missing.json"), out _, out _));
                Assert.IsFalse(StudioPresetFileStore.TryLoadFromFile(Path.Combine(tempDir, "wrong.txt"), out _, out _));
            }
            finally
            {
                if (Directory.Exists(tempDir))
                {
                    Directory.Delete(tempDir, recursive: true);
                }
            }
        }

        private static string BuildNestedObjectJson(int depth, string leafJson)
        {
            StringBuilder sb = new StringBuilder(depth * 6 + leafJson.Length);
            for (int i = 0; i < depth; i++)
            {
                sb.Append("{\"a\":");
            }

            sb.Append(leafJson);
            for (int i = 0; i < depth; i++)
            {
                sb.Append('}');
            }

            return sb.ToString();
        }

        private static string InjectKeyAfter(string json, string anchor, string keyValueWithComma)
        {
            int idx = json.IndexOf(anchor, StringComparison.Ordinal);
            Assert.GreaterOrEqual(idx, 0, $"Anchor '{anchor}' not found in serialized preset JSON.");
            return json.Insert(idx + anchor.Length, keyValueWithComma);
        }

        private static void AssertSingleErrorAt(StudioPresetValidationResult result, string expectedPath)
        {
            Assert.IsFalse(result.IsValid, $"Expected validation error at '{expectedPath}', but passed.");
            Assert.AreEqual(1, result.ErrorCount, $"Expected exactly 1 error at '{expectedPath}', got {result.SummaryMessage}");
            Assert.AreEqual(expectedPath, result.Issues[0].Path);
        }

        private static void AssertHasErrorPath(StudioPresetValidationResult result, string expectedPath)
        {
            Assert.IsFalse(result.IsValid, $"Expected validation error at '{expectedPath}', but passed.");
            for (int i = 0; i < result.Issues.Count; i++)
            {
                if (result.Issues[i].Severity == StudioPresetValidationSeverity.Error &&
                    result.Issues[i].Path == expectedPath)
                {
                    return;
                }
            }

            Assert.Fail($"Expected error at path '{expectedPath}', got {result.SummaryMessage}");
        }

        private static void AssertFloatBoundary(
            string path,
            float min,
            float max,
            Func<StudioPreset, float, StudioPreset> mutator)
        {
            float delta = math.max(1e-4f, (max - min) * 1e-3f);
            StudioPreset basePreset = StudioPreset.Default;

            StudioPresetValidationResult minRes = StudioPresetValidator.Validate(mutator(basePreset, min));
            Assert.IsTrue(minRes.IsValid, $"Min boundary failed for {path} ({min}): {minRes.SummaryMessage}");

            StudioPresetValidationResult maxRes = StudioPresetValidator.Validate(mutator(basePreset, max));
            Assert.IsTrue(maxRes.IsValid, $"Max boundary failed for {path} ({max}): {maxRes.SummaryMessage}");

            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, min - delta)), path);
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, max + delta)), path);
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, float.NaN)), path);
        }

        private static void AssertIntBoundary(
            string path,
            int min,
            int max,
            Func<StudioPreset, int, StudioPreset> mutator)
        {
            StudioPreset basePreset = StudioPreset.Default;

            StudioPresetValidationResult minRes = StudioPresetValidator.Validate(mutator(basePreset, min));
            Assert.IsTrue(minRes.IsValid, $"Min boundary failed for {path} ({min}): {minRes.SummaryMessage}");

            StudioPresetValidationResult maxRes = StudioPresetValidator.Validate(mutator(basePreset, max));
            Assert.IsTrue(maxRes.IsValid, $"Max boundary failed for {path} ({max}): {maxRes.SummaryMessage}");

            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, min - 1)), path);
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, max + 1)), path);
        }

        private static void AssertFloat3Boundary(
            string basePath,
            float3 min,
            float3 max,
            Func<StudioPreset, float3, StudioPreset> mutator)
        {
            StudioPreset basePreset = StudioPreset.Default;
            float3 mid = (min + max) * 0.5f;
            float3 delta = math.max(new float3(1e-4f), (max - min) * 1e-3f);

            Assert.IsTrue(StudioPresetValidator.Validate(mutator(basePreset, min)).IsValid, $"Min float3 failed for {basePath}");
            Assert.IsTrue(StudioPresetValidator.Validate(mutator(basePreset, max)).IsValid, $"Max float3 failed for {basePath}");

            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(min.x - delta.x, mid.y, mid.z))), basePath + ".x");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(max.x + delta.x, mid.y, mid.z))), basePath + ".x");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(mid.x, min.y - delta.y, mid.z))), basePath + ".y");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(mid.x, max.y + delta.y, mid.z))), basePath + ".y");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(mid.x, mid.y, min.z - delta.z))), basePath + ".z");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new float3(mid.x, mid.y, max.z + delta.z))), basePath + ".z");
        }

        private static void AssertColorBoundary(
            string basePath,
            Func<StudioPreset, PresetColorRgba, StudioPreset> mutator)
        {
            StudioPreset basePreset = StudioPreset.Default;
            Assert.IsTrue(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.0f, 0.0f, 0.0f, 0.0f))).IsValid, $"Min color failed for {basePath}");
            Assert.IsTrue(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(1.0f, 1.0f, 1.0f, 1.0f))).IsValid, $"Max color failed for {basePath}");

            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(-1e-3f, 0.5f, 0.5f, 0.5f))), basePath + ".r");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(1.001f, 0.5f, 0.5f, 0.5f))), basePath + ".r");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, -1e-3f, 0.5f, 0.5f))), basePath + ".g");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, 1.001f, 0.5f, 0.5f))), basePath + ".g");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, 0.5f, -1e-3f, 0.5f))), basePath + ".b");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, 0.5f, 1.001f, 0.5f))), basePath + ".b");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, 0.5f, 0.5f, -1e-3f))), basePath + ".a");
            AssertSingleErrorAt(StudioPresetValidator.Validate(mutator(basePreset, new PresetColorRgba(0.5f, 0.5f, 0.5f, 1.001f))), basePath + ".a");
        }

        private static void AssertFloat3Close(float3 expected, float3 actual, float tol)
        {
            Assert.AreEqual(expected.x, actual.x, tol);
            Assert.AreEqual(expected.y, actual.y, tol);
            Assert.AreEqual(expected.z, actual.z, tol);
        }

        private static void AssertColorClose(in PresetColorRgba expected, in PresetColorRgba actual, float tol)
        {
            Assert.AreEqual(expected.R, actual.R, tol);
            Assert.AreEqual(expected.G, actual.G, tol);
            Assert.AreEqual(expected.B, actual.B, tol);
            Assert.AreEqual(expected.A, actual.A, tol);
        }
    }
}
