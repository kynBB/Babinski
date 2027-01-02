using System;
using System.IO;
using Babinski.Physics.Config;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.UI
{
    /// <summary>
    /// 組み込み髪色パレットと <see cref="StudioPresetFileStore"/>（Pure C# JSON 保存・読込）を
    /// Unity スタジオ各コンポーネントへ接続するブリッジ。
    /// </summary>
    public static class StudioPresetBridge
    {
        public readonly struct HairColorPaletteEntry
        {
            public readonly string DisplayName;
            public readonly StudioHairAppearancePreset Appearance;

            public HairColorPaletteEntry(string displayName, StudioHairAppearancePreset appearance)
            {
                DisplayName = displayName;
                Appearance = appearance;
            }
        }

        public static readonly HairColorPaletteEntry[] BuiltInHairPalettes =
        {
            new HairColorPaletteEntry(
                "Black",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.09f, 0.065f, 0.055f, 1.0f),
                    TipColor = new PresetColorRgba(0.14f, 0.095f, 0.075f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(0.95f, 0.96f, 1.0f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.85f, 0.62f, 0.48f, 1.0f),
                    TransmissionColor = new PresetColorRgba(0.95f, 0.58f, 0.36f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.14f, 0.13f, 0.18f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                }),
            new HairColorPaletteEntry(
                "Chestnut",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.24f, 0.13f, 0.075f, 1.0f),
                    TipColor = new PresetColorRgba(0.38f, 0.21f, 0.11f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(1.0f, 0.96f, 0.90f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.92f, 0.64f, 0.38f, 1.0f),
                    TransmissionColor = new PresetColorRgba(1.0f, 0.62f, 0.30f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.28f, 0.12f, 0.12f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                }),
            new HairColorPaletteEntry(
                "Blonde",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.58f, 0.44f, 0.22f, 1.0f),
                    TipColor = new PresetColorRgba(0.82f, 0.69f, 0.40f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(1.0f, 0.99f, 0.92f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.98f, 0.84f, 0.50f, 1.0f),
                    TransmissionColor = new PresetColorRgba(1.0f, 0.86f, 0.48f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.22f, 0.30f, 0.48f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                }),
            new HairColorPaletteEntry(
                "Auburn",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.34f, 0.10f, 0.06f, 1.0f),
                    TipColor = new PresetColorRgba(0.56f, 0.18f, 0.09f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(1.0f, 0.93f, 0.88f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.96f, 0.50f, 0.32f, 1.0f),
                    TransmissionColor = new PresetColorRgba(1.0f, 0.42f, 0.20f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.16f, 0.18f, 0.14f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                }),
            new HairColorPaletteEntry(
                "Silver",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.52f, 0.55f, 0.62f, 1.0f),
                    TipColor = new PresetColorRgba(0.76f, 0.79f, 0.86f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(1.0f, 1.0f, 1.0f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.78f, 0.84f, 0.98f, 1.0f),
                    TransmissionColor = new PresetColorRgba(0.82f, 0.88f, 1.0f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.18f, 0.20f, 0.30f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                }),
            new HairColorPaletteEntry(
                "Sakura",
                new StudioHairAppearancePreset
                {
                    BaseColor = new PresetColorRgba(0.68f, 0.42f, 0.48f, 1.0f),
                    TipColor = new PresetColorRgba(0.90f, 0.66f, 0.72f, 1.0f),
                    PrimarySpecColor = new PresetColorRgba(1.0f, 0.96f, 0.98f, 1.0f),
                    SecondarySpecColor = new PresetColorRgba(0.98f, 0.72f, 0.80f, 1.0f),
                    TransmissionColor = new PresetColorRgba(1.0f, 0.76f, 0.84f, 1.0f),
                    HairTieColor = new PresetColorRgba(0.42f, 0.16f, 0.24f, 1.0f),
                    MinPixelWidth = 1.25f,
                    Opacity = 1.0f
                })
        };

        public static string DefaultPresetDirectory =>
            Path.Combine(Application.persistentDataPath, "BabinskiPresets");

        public static void ApplyHairAppearance(
            in StudioHairAppearancePreset rawAppearance,
            BabinskiHairRenderer hairRenderer,
            ProceduralHairTieRenderer hairTie)
        {
            StudioHairAppearancePreset a = rawAppearance.Sanitized();
            if (hairRenderer != null)
            {
                hairRenderer.BaseColor = ToUnityColor(a.BaseColor);
                hairRenderer.TipColor = ToUnityColor(a.TipColor);
                hairRenderer.PrimarySpecColor = ToUnityColor(a.PrimarySpecColor);
                hairRenderer.SecondarySpecColor = ToUnityColor(a.SecondarySpecColor);
                hairRenderer.TransmissionColor = ToUnityColor(a.TransmissionColor);
                hairRenderer.MinPixelWidth = a.MinPixelWidth;
                hairRenderer.Opacity = a.Opacity;
            }

            if (hairTie != null)
            {
                hairTie.HairTieColor = ToUnityColor(a.HairTieColor);
            }
        }

        public static StudioPreset CaptureCurrentPreset(
            string presetName,
            PonytailSimulationRunner runner,
            StrandExpandController strandExpand,
            BabinskiHairRenderer hairRenderer,
            ScalpBaseHairController baseHair,
            ProceduralHairTieRenderer hairTie)
        {
            StudioPreset preset = StudioPreset.Default;
            preset.PresetName = string.IsNullOrWhiteSpace(presetName) ? "Custom" : presetName.Trim();
            preset.CreatedUtcIso8601 = DateTime.UtcNow.ToString("o");

            if (runner != null)
            {
                preset.Physics.LengthMeters = runner.LengthMeters;
                preset.Physics.StiffnessScale = runner.StiffnessScale;
                preset.Physics.Wetness = runner.Wetness;
                preset.Physics.RodCount = runner.RodCount;
                preset.Physics.SegmentsPerRod = runner.SegmentsPerRod;
                preset.Physics.BodyStaticFriction = runner.BodyStaticFriction;
                preset.Physics.BodyDynamicFriction = runner.BodyDynamicFriction;
                preset.Physics.BodySurfaceClearanceMeters = runner.BodySurfaceClearanceMeters;
                preset.Physics.EnableSegmentMidpointSdfProjection = runner.EnableSegmentMidpointSdfProjection;

                preset.TiePlacement.TieElevationDegrees = runner.TieElevationDegrees;
                preset.TiePlacement.TieDiskRadiusMeters = runner.TieDiskRadiusMeters;
                preset.BodySdfFit.SmoothMinK = runner.BodySmoothMinK;
            }

            if (strandExpand != null)
            {
                preset.Physics.ActiveStrandCount = strandExpand.ActiveStrandCount;
            }

            if (baseHair != null)
            {
                preset.TiePlacement.EnableBaseHair = baseHair.EnableBaseHair;
            }

            if (hairTie != null)
            {
                preset.TiePlacement.EnableHairTie = hairTie.RenderEnabled;
                preset.HairAppearance.HairTieColor = FromUnityColor(hairTie.HairTieColor);
            }

            if (hairRenderer != null)
            {
                preset.HairAppearance.BaseColor = FromUnityColor(hairRenderer.BaseColor);
                preset.HairAppearance.TipColor = FromUnityColor(hairRenderer.TipColor);
                preset.HairAppearance.PrimarySpecColor = FromUnityColor(hairRenderer.PrimarySpecColor);
                preset.HairAppearance.SecondarySpecColor = FromUnityColor(hairRenderer.SecondarySpecColor);
                preset.HairAppearance.TransmissionColor = FromUnityColor(hairRenderer.TransmissionColor);
                preset.HairAppearance.MinPixelWidth = hairRenderer.MinPixelWidth;
                preset.HairAppearance.Opacity = hairRenderer.Opacity;
            }

            return preset.Sanitized();
        }

        public static void ApplyPreset(
            in StudioPreset rawPreset,
            PonytailSimulationRunner runner,
            StrandExpandController strandExpand,
            BabinskiHairRenderer hairRenderer,
            ScalpBaseHairController baseHair,
            ProceduralHairTieRenderer hairTie)
        {
            StudioPreset p = rawPreset.Sanitized();

            if (runner != null)
            {
                runner.RodCount = p.Physics.RodCount;
                runner.LengthMeters = p.Physics.LengthMeters;
                runner.StiffnessScale = p.Physics.StiffnessScale;
                runner.Wetness = p.Physics.Wetness;
                runner.BodyStaticFriction = p.Physics.BodyStaticFriction;
                runner.BodyDynamicFriction = p.Physics.BodyDynamicFriction;
                runner.BodySurfaceClearanceMeters = p.Physics.BodySurfaceClearanceMeters;
                runner.EnableSegmentMidpointSdfProjection = p.Physics.EnableSegmentMidpointSdfProjection;
                runner.BodySmoothMinK = p.BodySdfFit.SmoothMinK;
                runner.TieElevationDegrees = p.TiePlacement.TieElevationDegrees;
                runner.TieDiskRadiusMeters = p.TiePlacement.TieDiskRadiusMeters;
            }

            if (strandExpand != null)
            {
                strandExpand.ActiveStrandCount = math.clamp(
                    p.Physics.ActiveStrandCount,
                    StrandExpandController.MinActiveStrands,
                    strandExpand.MaxStrandCount);
                strandExpand.Wetness = p.Physics.Wetness;
            }

            if (hairRenderer != null)
            {
                hairRenderer.Wetness = p.Physics.Wetness;
            }

            if (baseHair != null)
            {
                baseHair.EnableBaseHair = p.TiePlacement.EnableBaseHair;
            }

            if (hairTie != null)
            {
                hairTie.RenderEnabled = p.TiePlacement.EnableHairTie;
            }

            ApplyHairAppearance(p.HairAppearance, hairRenderer, hairTie);
        }

        public static bool SavePresetToDirectory(
            string directory,
            string presetName,
            in StudioPreset preset,
            out string savedPath,
            out string statusMessage)
        {
            if (StudioPresetFileStore.SaveToDirectory(
                    directory,
                    presetName,
                    preset,
                    out savedPath,
                    out StudioPresetValidationResult validation,
                    validateBeforeSave: true,
                    prettyPrint: true))
            {
                statusMessage = $"Saved: {Path.GetFileName(savedPath)}";
                return true;
            }

            statusMessage = validation.Issues.Count > 0
                ? $"Save failed: {validation.Issues[0].Message}"
                : "Save failed.";
            return false;
        }

        public static bool LoadPresetFromDirectory(
            string directory,
            string presetNameOrFile,
            out StudioPreset preset,
            out string statusMessage)
        {
            if (StudioPresetFileStore.TryLoadFromDirectory(
                    directory,
                    presetNameOrFile,
                    out preset,
                    out StudioPresetValidationResult validation,
                    strictValidation: true))
            {
                statusMessage = $"Loaded: {preset.PresetName}";
                return true;
            }

            statusMessage = validation.Issues.Count > 0
                ? $"Load failed: {validation.Issues[0].Message}"
                : "Load failed.";
            return false;
        }

        public static string[] ListPresetNames(string directory)
        {
            if (string.IsNullOrWhiteSpace(directory) || !Directory.Exists(directory))
            {
                return Array.Empty<string>();
            }

            string[] files = StudioPresetFileStore.ListPresetFiles(directory);
            string[] names = new string[files.Length];
            for (int i = 0; i < files.Length; i++)
            {
                names[i] = Path.GetFileNameWithoutExtension(files[i]);
            }

            return names;
        }

        private static Color ToUnityColor(in PresetColorRgba c)
        {
            return new Color(c.R, c.G, c.B, c.A);
        }

        private static PresetColorRgba FromUnityColor(Color c)
        {
            return new PresetColorRgba(
                math.isfinite(c.r) ? math.clamp(c.r, 0.0f, 1.0f) : 0.0f,
                math.isfinite(c.g) ? math.clamp(c.g, 0.0f, 1.0f) : 0.0f,
                math.isfinite(c.b) ? math.clamp(c.b, 0.0f, 1.0f) : 0.0f,
                math.isfinite(c.a) ? math.clamp(c.a, 0.0f, 1.0f) : 1.0f);
        }
    }
}
