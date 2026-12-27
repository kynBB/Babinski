using System;
using System.IO;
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
        public void PresetColorRgba_HexRoundTripAndInvalidInputs()
        {
            PresetColorRgba original = new PresetColorRgba(0.2f, 0.4f, 0.8f, 0.6f);
            string hex = original.ToHexRgba();
            Assert.IsTrue(PresetColorRgba.TryParseHex(hex, out PresetColorRgba parsed));
            AssertColorClose(original, parsed, 1.0f / 255.0f + 1e-5f);

            Assert.IsTrue(PresetColorRgba.TryParseHex("FF8000", out PresetColorRgba rgbOnly));
            Assert.AreEqual(1.0f, rgbOnly.R, 1e-5f);
            Assert.AreEqual(128.0f / 255.0f, rgbOnly.G, 1e-5f);
            Assert.AreEqual(0.0f, rgbOnly.B, 1e-5f);
            Assert.AreEqual(1.0f, rgbOnly.A, 1e-5f);

            Assert.IsFalse(PresetColorRgba.TryParseHex("#12345", out _));
            Assert.IsFalse(PresetColorRgba.TryParseHex("#GGGGGG", out _));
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
                    "nul.json",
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
