using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Babinski.Physics.Character;
using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// プリセット用の Pure C# RGBA カラー値型（UnityEngine.Color 非依存、各成分 [0, 1]）。
    /// </summary>
    public struct PresetColorRgba : IEquatable<PresetColorRgba>
    {
        public float R;
        public float G;
        public float B;
        public float A;

        public PresetColorRgba(float r, float g, float b, float a = 1.0f)
        {
            R = r;
            G = g;
            B = b;
            A = a;
        }

        public bool IsValid =>
            math.isfinite(R) && R >= 0.0f && R <= 1.0f &&
            math.isfinite(G) && G >= 0.0f && G <= 1.0f &&
            math.isfinite(B) && B >= 0.0f && B <= 1.0f &&
            math.isfinite(A) && A >= 0.0f && A <= 1.0f;

        public float4 ToFloat4() => new float4(R, G, B, A);

        public static PresetColorRgba FromFloat4(float4 v) => new PresetColorRgba(v.x, v.y, v.z, v.w);

        public PresetColorRgba Sanitized(in PresetColorRgba fallback)
        {
            return new PresetColorRgba(
                math.isfinite(R) ? math.clamp(R, 0.0f, 1.0f) : math.clamp(fallback.R, 0.0f, 1.0f),
                math.isfinite(G) ? math.clamp(G, 0.0f, 1.0f) : math.clamp(fallback.G, 0.0f, 1.0f),
                math.isfinite(B) ? math.clamp(B, 0.0f, 1.0f) : math.clamp(fallback.B, 0.0f, 1.0f),
                math.isfinite(A) ? math.clamp(A, 0.0f, 1.0f) : math.clamp(fallback.A, 0.0f, 1.0f));
        }

        public string ToHexRgb()
        {
            byte r = ToByte(R);
            byte g = ToByte(G);
            byte b = ToByte(B);
            return string.Format(CultureInfo.InvariantCulture, "#{0:X2}{1:X2}{2:X2}", r, g, b);
        }

        public string ToHexRgba()
        {
            byte r = ToByte(R);
            byte g = ToByte(G);
            byte b = ToByte(B);
            byte a = ToByte(A);
            return string.Format(CultureInfo.InvariantCulture, "#{0:X2}{1:X2}{2:X2}{3:X2}", r, g, b, a);
        }

        /// <summary>
        /// #RRGGBB または #RRGGBBAA（先頭 # 任意、内部空白不可）を厳格パースする。
        /// </summary>
        public static bool TryParseHex(string hex, out PresetColorRgba color)
        {
            color = default;
            if (string.IsNullOrWhiteSpace(hex))
            {
                return false;
            }

            string trimmed = hex.Trim();
            if (trimmed.StartsWith("#", StringComparison.Ordinal))
            {
                trimmed = trimmed.Substring(1);
            }

            if (trimmed.Length != 6 && trimmed.Length != 8)
            {
                return false;
            }

            if (!TryParseHexByte(trimmed, 0, out byte r) ||
                !TryParseHexByte(trimmed, 2, out byte g) ||
                !TryParseHexByte(trimmed, 4, out byte b))
            {
                return false;
            }

            byte a = 255;
            if (trimmed.Length == 8 && !TryParseHexByte(trimmed, 6, out a))
            {
                return false;
            }

            const float inv255 = 1.0f / 255.0f;
            color = new PresetColorRgba(r * inv255, g * inv255, b * inv255, a * inv255);
            return true;
        }

        public bool Equals(PresetColorRgba other)
        {
            return R.Equals(other.R) && G.Equals(other.G) && B.Equals(other.B) && A.Equals(other.A);
        }

        public override bool Equals(object obj) => obj is PresetColorRgba other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = R.GetHashCode();
                hash = (hash * 397) ^ G.GetHashCode();
                hash = (hash * 397) ^ B.GetHashCode();
                hash = (hash * 397) ^ A.GetHashCode();
                return hash;
            }
        }

        private static byte ToByte(float v)
        {
            float safe = math.isfinite(v) ? math.clamp(v, 0.0f, 1.0f) : 0.0f;
            return (byte)math.clamp((int)math.round(safe * 255.0f), 0, 255);
        }

        private static bool TryParseHexByte(string text, int startIndex, out byte value)
        {
            value = 0;
            if (!TryHexDigit(text[startIndex], out int hi) || !TryHexDigit(text[startIndex + 1], out int lo))
            {
                return false;
            }

            value = (byte)((hi << 4) | lo);
            return true;
        }

        private static bool TryHexDigit(char c, out int digit)
        {
            if (c >= '0' && c <= '9') { digit = c - '0'; return true; }
            if (c >= 'a' && c <= 'f') { digit = c - 'a' + 10; return true; }
            if (c >= 'A' && c <= 'F') { digit = c - 'A' + 10; return true; }
            digit = 0;
            return false;
        }
    }

    /// <summary>
    /// PC 性能に応じて切り替えるガイドロッド本数の品質プリセット。
    /// </summary>
    public enum GuideRodQualityPreset : byte
    {
        Standard16 = 0,
        High32 = 1,
        Ultra64 = 2,
        Extreme128 = 3,
        Custom = 255
    }

    /// <summary>
    /// <see cref="GuideRodQualityPreset"/> とガイドロッド本数の相互変換ヘルパー（Zero-GC）。
    /// </summary>
    public static class GuideRodQualityPresetUtility
    {
        public static readonly int[] StandardRodCounts = { 16, 32, 64, 128 };

        public static readonly GuideRodQualityPreset[] StandardPresets =
        {
            GuideRodQualityPreset.Standard16,
            GuideRodQualityPreset.High32,
            GuideRodQualityPreset.Ultra64,
            GuideRodQualityPreset.Extreme128
        };

        public static int GetRodCount(GuideRodQualityPreset preset)
        {
            switch (preset)
            {
                case GuideRodQualityPreset.Standard16: return 16;
                case GuideRodQualityPreset.High32: return 32;
                case GuideRodQualityPreset.Ultra64: return 64;
                case GuideRodQualityPreset.Extreme128: return 128;
                default: return HairBundlePhysicsSpec.ReferenceRodCount;
            }
        }

        public static GuideRodQualityPreset FromRodCount(int rodCount)
        {
            switch (rodCount)
            {
                case 16: return GuideRodQualityPreset.Standard16;
                case 32: return GuideRodQualityPreset.High32;
                case 64: return GuideRodQualityPreset.Ultra64;
                case 128: return GuideRodQualityPreset.Extreme128;
                default: return GuideRodQualityPreset.Custom;
            }
        }

        public static string GetDisplayName(GuideRodQualityPreset preset)
        {
            switch (preset)
            {
                case GuideRodQualityPreset.Standard16: return "16";
                case GuideRodQualityPreset.High32: return "32";
                case GuideRodQualityPreset.Ultra64: return "64";
                case GuideRodQualityPreset.Extreme128: return "128";
                default: return "Custom";
            }
        }
    }

    /// <summary>
    /// Babinski スタジオの物理パラメータプリセット（すべて SI 単位系: m / kg / s）。
    /// </summary>
    public struct StudioPhysicsPreset
    {
        public const float MinLengthMeters = SiUnitScaleGuard.MinImportPonytailLengthMeters;
        public const float MaxLengthMeters = SiUnitScaleGuard.MaxImportPonytailLengthMeters;
        public const float ReferenceLengthMeters = 0.40f;

        public const float MinTotalMassKg = 0.02f;
        public const float MaxTotalMassKg = 0.30f;

        public const float MinStiffnessScale = HairProfile.MinStiffnessScale;
        public const float MaxStiffnessScale = HairProfile.MaxStiffnessScale;

        public const int MinActiveStrandCount = 2000;
        public const int MaxActiveStrandCount = 12000;

        public const int MinRodCount = 1;
        public const int MaxRodCount = 128;

        public const int MinSegmentsPerRod = 4;
        public const int MaxSegmentsPerRod = 32;

        public const float MinBodyFriction = 0.0f;
        public const float MaxBodyFriction = 1.2f;
        public const float MinBodyClearanceMeters = 0.0f;
        public const float MaxBodyClearanceMeters = 0.015f;
        public const float MinHairFriction = 0.0f;
        public const float MaxHairFriction = 1.0f;

        public float LengthMeters;
        public float TotalMassKg;
        public bool ScaleMassWithLength;
        public float StiffnessScale;
        public float Wetness;
        public int ActiveStrandCount;
        public int RodCount;
        public int SegmentsPerRod;
        public float BodyStaticFriction;
        public float BodyDynamicFriction;
        public float BodySurfaceClearanceMeters;
        public bool EnableSegmentMidpointSdfProjection;
        public float HairFriction;

        public static StudioPhysicsPreset Default => new StudioPhysicsPreset
        {
            LengthMeters = HairProfile.Default.LengthMeters,
            TotalMassKg = HairProfile.Default.TotalMassKg,
            ScaleMassWithLength = true,
            StiffnessScale = HairProfile.Default.StiffnessScale,
            Wetness = HairProfile.Default.Wetness,
            ActiveStrandCount = 8000,
            RodCount = HairProfile.Default.RodCount,
            SegmentsPerRod = HairProfile.Default.SegmentsPerRod,
            BodyStaticFriction = SolverConfig.Default.BodyStaticFriction,
            BodyDynamicFriction = SolverConfig.Default.BodyDynamicFriction,
            BodySurfaceClearanceMeters = SolverConfig.Default.BodySurfaceClearanceMeters,
            EnableSegmentMidpointSdfProjection = SolverConfig.Default.EnableSegmentMidpointSdfProjection,
            HairFriction = SolverConfig.Default.HairFriction
        };

        public StudioPhysicsPreset Sanitized()
        {
            StudioPhysicsPreset d = Default;
            StudioPhysicsPreset p = this;
            p.LengthMeters = SanitizeFloat(p.LengthMeters, MinLengthMeters, MaxLengthMeters, d.LengthMeters);
            p.TotalMassKg = SanitizeFloat(p.TotalMassKg, MinTotalMassKg, MaxTotalMassKg, d.TotalMassKg);
            p.StiffnessScale = SanitizeFloat(p.StiffnessScale, MinStiffnessScale, MaxStiffnessScale, d.StiffnessScale);
            p.Wetness = SanitizeFloat(p.Wetness, 0.0f, 1.0f, d.Wetness);
            p.ActiveStrandCount = math.clamp(p.ActiveStrandCount, MinActiveStrandCount, MaxActiveStrandCount);
            p.RodCount = math.clamp(p.RodCount, MinRodCount, MaxRodCount);
            p.SegmentsPerRod = math.clamp(p.SegmentsPerRod, MinSegmentsPerRod, MaxSegmentsPerRod);
            p.BodyStaticFriction = SanitizeFloat(p.BodyStaticFriction, MinBodyFriction, MaxBodyFriction, d.BodyStaticFriction);
            p.BodyDynamicFriction = SanitizeFloat(p.BodyDynamicFriction, MinBodyFriction, p.BodyStaticFriction, math.min(d.BodyDynamicFriction, p.BodyStaticFriction));
            p.BodySurfaceClearanceMeters = SanitizeFloat(p.BodySurfaceClearanceMeters, MinBodyClearanceMeters, MaxBodyClearanceMeters, d.BodySurfaceClearanceMeters);
            p.HairFriction = SanitizeFloat(p.HairFriction, MinHairFriction, MaxHairFriction, d.HairFriction);
            return p;
        }

        /// <summary>
        /// 物理プリセットと結び目ディスク半径から <see cref="HairProfile"/> を構築する。
        /// </summary>
        public HairProfile ToHairProfile(in HairProfile baseProfile, float tieDiskRadiusMeters)
        {
            StudioPhysicsPreset p = Sanitized();
            HairProfile result = baseProfile.WithScaledRodCount(p.RodCount);
            result.SegmentsPerRod = p.SegmentsPerRod;
            result.LengthMeters = p.LengthMeters;

            float lengthRatio = p.ScaleMassWithLength ? (p.LengthMeters / ReferenceLengthMeters) : 1.0f;
            result.TotalMassKg = math.clamp(p.TotalMassKg * lengthRatio, MinTotalMassKg, MaxTotalMassKg);
            result.StiffnessScale = p.StiffnessScale;
            result.Wetness = p.Wetness;
            if (math.isfinite(tieDiskRadiusMeters))
            {
                result.TieDiskRadiusMeters = math.clamp(
                    tieDiskRadiusMeters,
                    StudioTiePlacementPreset.MinTieDiskRadiusMeters,
                    StudioTiePlacementPreset.MaxTieDiskRadiusMeters);
            }

            return result.Sanitized();
        }

        /// <summary>
        /// 物理プリセットの摩擦・クリアランス・SmoothMinK および本数非依存コンプライアンスを <see cref="SolverConfig"/> へ反映する。
        /// </summary>
        public void ApplyToSolverConfig(ref SolverConfig config, float smoothMinK)
        {
            StudioPhysicsPreset p = Sanitized();
            config = config.WithScaledRodCount(p.RodCount, HairBundlePhysicsSpec.ReferenceRodCount);
            config.BodyStaticFriction = p.BodyStaticFriction;
            config.BodyDynamicFriction = p.BodyDynamicFriction;
            config.BodySurfaceClearanceMeters = p.BodySurfaceClearanceMeters;
            config.EnableSegmentMidpointSdfProjection = p.EnableSegmentMidpointSdfProjection;
            config.HairFriction = p.HairFriction;
            if (math.isfinite(smoothMinK))
            {
                config.SmoothMinK = math.clamp(smoothMinK, 0.0f, 0.08f);
            }

            config = config.Sanitized();
        }

        /// <summary>
        /// 稼働中の <see cref="HairProfile"/>・<see cref="SolverConfig"/>・毛量からプリセットを生成する。
        /// 基準長換算後の質量が [MinTotalMassKg, MaxTotalMassKg] を超える境界ケースでは、
        /// 往復等価性を保つため自動的に <see cref="ScaleMassWithLength"/> を false にして実質量を保持する。
        /// </summary>
        public static StudioPhysicsPreset FromProfiles(
            in HairProfile hair,
            in SolverConfig solver,
            int activeStrandCount = 8000,
            bool scaleMassWithLength = true)
        {
            HairProfile cleanHair = hair.Sanitized();
            SolverConfig cleanSolver = solver.Sanitized();
            float clampedLength = math.clamp(cleanHair.LengthMeters, MinLengthMeters, MaxLengthMeters);
            bool effectiveScale = scaleMassWithLength;
            float baseMass = cleanHair.TotalMassKg;

            if (effectiveScale)
            {
                float candidateBase = cleanHair.TotalMassKg * (ReferenceLengthMeters / clampedLength);
                if (!math.isfinite(candidateBase) || candidateBase < MinTotalMassKg || candidateBase > MaxTotalMassKg)
                {
                    effectiveScale = false;
                }
                else
                {
                    baseMass = candidateBase;
                }
            }

            return new StudioPhysicsPreset
            {
                LengthMeters = clampedLength,
                TotalMassKg = baseMass,
                ScaleMassWithLength = effectiveScale,
                StiffnessScale = cleanHair.StiffnessScale,
                Wetness = cleanHair.Wetness,
                ActiveStrandCount = activeStrandCount,
                RodCount = cleanHair.RodCount,
                SegmentsPerRod = cleanHair.SegmentsPerRod,
                BodyStaticFriction = cleanSolver.BodyStaticFriction,
                BodyDynamicFriction = cleanSolver.BodyDynamicFriction,
                BodySurfaceClearanceMeters = cleanSolver.BodySurfaceClearanceMeters,
                EnableSegmentMidpointSdfProjection = cleanSolver.EnableSegmentMidpointSdfProjection,
                HairFriction = cleanSolver.HairFriction
            }.Sanitized();
        }

        private static float SanitizeFloat(float value, float min, float max, float fallback)
        {
            return math.isfinite(value) ? math.clamp(value, min, max) : math.clamp(fallback, min, max);
        }
    }

    /// <summary>
    /// 結び目位置（ハイポニー〜ローポニー）およびベース髪・ヘアゴムの配置プリセット。
    /// </summary>
    public struct StudioTiePlacementPreset
    {
        public const float MinTieElevationDegrees = -25.0f;
        public const float MaxTieElevationDegrees = 50.0f;
        public const float MinTieDiskRadiusMeters = 0.005f;
        public const float MaxTieDiskRadiusMeters = 0.025f;

        /// <summary>結び目仰角 [deg]（-25° ローポニー 〜 +50° ハイポニー、既定 22°）。</summary>
        public float TieElevationDegrees;

        /// <summary>結び目円盤上のガイドロッド配置半径 [m]（既定 0.0111 m）。</summary>
        public float TieDiskRadiusMeters;

        /// <summary>頭頂部ベース髪（方針1）の表示有効化。</summary>
        public bool EnableBaseHair;

        /// <summary>プロシージャルヘアゴム（可変トーラス）の表示有効化。</summary>
        public bool EnableHairTie;

        public static StudioTiePlacementPreset Default => new StudioTiePlacementPreset
        {
            TieElevationDegrees = 22.0f,
            TieDiskRadiusMeters = 0.0111f,
            EnableBaseHair = true,
            EnableHairTie = true
        };

        public StudioTiePlacementPreset Sanitized()
        {
            StudioTiePlacementPreset d = Default;
            StudioTiePlacementPreset p = this;
            p.TieElevationDegrees = math.isfinite(p.TieElevationDegrees)
                ? math.clamp(p.TieElevationDegrees, MinTieElevationDegrees, MaxTieElevationDegrees)
                : d.TieElevationDegrees;
            p.TieDiskRadiusMeters = math.isfinite(p.TieDiskRadiusMeters)
                ? math.clamp(p.TieDiskRadiusMeters, MinTieDiskRadiusMeters, MaxTieDiskRadiusMeters)
                : d.TieDiskRadiusMeters;
            return p;
        }
    }

    /// <summary>
    /// 髪色（根元・毛先・Kajiya-Kay デュアルスペキュラ・Marschner 透過・ヘアゴム色）とリボン質感プリセット。
    /// BabinskiHairRenderer / ProceduralHairTieRenderer の既定値と完全一致。
    /// </summary>
    public struct StudioHairAppearancePreset
    {
        public const float MinPixelWidthLimit = 0.25f;
        public const float MaxPixelWidthLimit = 3.0f;
        public const float MinOpacityLimit = 0.1f;
        public const float MaxOpacityLimit = 1.0f;

        public PresetColorRgba BaseColor;
        public PresetColorRgba TipColor;
        public PresetColorRgba PrimarySpecColor;
        public PresetColorRgba SecondarySpecColor;
        public PresetColorRgba TransmissionColor;
        public PresetColorRgba HairTieColor;
        public float MinPixelWidth;
        public float Opacity;

        public static StudioHairAppearancePreset Default => new StudioHairAppearancePreset
        {
            BaseColor = new PresetColorRgba(0.09f, 0.065f, 0.055f, 1.0f),
            TipColor = new PresetColorRgba(0.14f, 0.095f, 0.075f, 1.0f),
            PrimarySpecColor = new PresetColorRgba(0.95f, 0.96f, 1.0f, 1.0f),
            SecondarySpecColor = new PresetColorRgba(0.85f, 0.62f, 0.48f, 1.0f),
            TransmissionColor = new PresetColorRgba(0.95f, 0.58f, 0.36f, 1.0f),
            HairTieColor = new PresetColorRgba(0.14f, 0.13f, 0.18f, 1.0f),
            MinPixelWidth = 1.25f,
            Opacity = 1.0f
        };

        public StudioHairAppearancePreset Sanitized()
        {
            StudioHairAppearancePreset d = Default;
            StudioHairAppearancePreset p = this;
            p.BaseColor = p.BaseColor.Sanitized(d.BaseColor);
            p.TipColor = p.TipColor.Sanitized(d.TipColor);
            p.PrimarySpecColor = p.PrimarySpecColor.Sanitized(d.PrimarySpecColor);
            p.SecondarySpecColor = p.SecondarySpecColor.Sanitized(d.SecondarySpecColor);
            p.TransmissionColor = p.TransmissionColor.Sanitized(d.TransmissionColor);
            p.HairTieColor = p.HairTieColor.Sanitized(d.HairTieColor);
            p.MinPixelWidth = math.isfinite(p.MinPixelWidth)
                ? math.clamp(p.MinPixelWidth, MinPixelWidthLimit, MaxPixelWidthLimit)
                : d.MinPixelWidth;
            p.Opacity = math.isfinite(p.Opacity)
                ? math.clamp(p.Opacity, MinOpacityLimit, MaxOpacityLimit)
                : d.Opacity;
            return p;
        }
    }

    /// <summary>
    /// Babinski スタジオの統合プリセット（物理パラメータ・結び目位置・髪色／質感・HS2 素体 BodySdfFitProfile）。
    /// </summary>
    public struct StudioPreset
    {
        public const int CurrentSchemaVersion = 1;
        public const int MaxPresetNameLength = 128;
        public const int MaxDescriptionLength = 512;
        public const int MaxTimestampLength = 64;

        public int SchemaVersion;
        public string PresetName;
        public string Description;
        public string CreatedUtcIso8601;

        public StudioPhysicsPreset Physics;
        public StudioTiePlacementPreset TiePlacement;
        public StudioHairAppearancePreset HairAppearance;
        public BodySdfFitProfile BodySdfFit;

        public static StudioPreset Default => new StudioPreset
        {
            SchemaVersion = CurrentSchemaVersion,
            PresetName = "Default",
            Description = "Babinski SI standard ponytail studio preset.",
            CreatedUtcIso8601 = string.Empty,
            Physics = StudioPhysicsPreset.Default,
            TiePlacement = StudioTiePlacementPreset.Default,
            HairAppearance = StudioHairAppearancePreset.Default,
            BodySdfFit = BodySdfFitProfile.DefaultHs2
        };

        /// <summary>
        /// HS2 素体の肩乗っかり＆滑り落ちチューニング（BodyCollisionTuningProfile.Hs2ShoulderTuned）を反映したプリセット。
        /// </summary>
        public static StudioPreset Hs2ShoulderTuned
        {
            get
            {
                StudioPreset preset = Default;
                preset.PresetName = "HS2 Shoulder Tuned";
                preset.Description = "HS2 character preset with shoulder resting/sliding friction and midpoint anti-clip.";
                BodyCollisionTuningProfile tuned = BodyCollisionTuningProfile.Hs2ShoulderTuned;
                preset.Physics.BodyStaticFriction = tuned.BodyStaticFriction;
                preset.Physics.BodyDynamicFriction = tuned.BodyDynamicFriction;
                preset.Physics.BodySurfaceClearanceMeters = tuned.BodySurfaceClearanceMeters;
                preset.Physics.EnableSegmentMidpointSdfProjection = tuned.EnableSegmentMidpointSdfProjection;
                preset.BodySdfFit.SmoothMinK = tuned.SmoothMinK;
                return preset;
            }
        }

        public StudioPreset Sanitized()
        {
            StudioPreset p = this;
            p.SchemaVersion = CurrentSchemaVersion;
            p.PresetName = SanitizeText(p.PresetName, MaxPresetNameLength, "Default", allowEmpty: false);
            p.Description = SanitizeText(p.Description, MaxDescriptionLength, string.Empty, allowEmpty: true);
            p.CreatedUtcIso8601 = SanitizeText(p.CreatedUtcIso8601, MaxTimestampLength, string.Empty, allowEmpty: true);
            p.Physics = p.Physics.Sanitized();
            p.TiePlacement = p.TiePlacement.Sanitized();
            p.HairAppearance = p.HairAppearance.Sanitized();
            p.BodySdfFit = p.BodySdfFit.Sanitized();
            return p;
        }

        internal static string SanitizeText(string raw, int maxLength, string fallback, bool allowEmpty)
        {
            if (string.IsNullOrEmpty(raw))
            {
                return allowEmpty ? string.Empty : fallback;
            }

            StringBuilder sb = new StringBuilder(math.min(raw.Length, maxLength));
            for (int i = 0; i < raw.Length && sb.Length < maxLength; i++)
            {
                char ch = raw[i];
                if (ch < 0x20 && ch != '\t')
                {
                    continue;
                }

                if (char.IsHighSurrogate(ch))
                {
                    if (i + 1 < raw.Length && char.IsLowSurrogate(raw[i + 1]) && sb.Length + 1 < maxLength)
                    {
                        sb.Append(ch);
                        sb.Append(raw[++i]);
                    }

                    continue;
                }

                if (char.IsLowSurrogate(ch))
                {
                    continue;
                }

                sb.Append(ch);
            }

            string cleaned = sb.ToString().Trim();
            if (cleaned.Length == 0)
            {
                return allowEmpty ? string.Empty : fallback;
            }

            return cleaned;
        }
    }

    public enum StudioPresetValidationSeverity : byte
    {
        Warning = 0,
        Error = 1
    }

    public readonly struct StudioPresetValidationIssue
    {
        public readonly StudioPresetValidationSeverity Severity;
        public readonly string Path;
        public readonly string Message;

        public StudioPresetValidationIssue(StudioPresetValidationSeverity severity, string path, string message)
        {
            Severity = severity;
            Path = path ?? string.Empty;
            Message = message ?? string.Empty;
        }

        public override string ToString()
        {
            string tag = Severity == StudioPresetValidationSeverity.Error ? "ERROR" : "WARN";
            return string.IsNullOrEmpty(Path) ? $"[{tag}] {Message}" : $"[{tag}] {Path}: {Message}";
        }
    }

    /// <summary>
    /// プリセットの検証・デシリアライズ結果レポート。
    /// </summary>
    public sealed class StudioPresetValidationResult
    {
        private readonly List<StudioPresetValidationIssue> _issues = new List<StudioPresetValidationIssue>();

        public bool ParseFailed { get; internal set; }
        public int ErrorCount { get; private set; }
        public int WarningCount { get; private set; }
        public bool IsValid => !ParseFailed && ErrorCount == 0;
        public bool HasWarnings => WarningCount > 0;
        public IReadOnlyList<StudioPresetValidationIssue> Issues => _issues;

        public string SummaryMessage
        {
            get
            {
                if (IsValid && !HasWarnings)
                {
                    return "[Babinski Preset] PASS";
                }

                StringBuilder sb = new StringBuilder();
                sb.Append(IsValid ? "[Babinski Preset] PASS WITH WARNINGS" : "[Babinski Preset] FAILED");
                sb.Append(" (errors=").Append(ErrorCount).Append(", warnings=").Append(WarningCount).Append(')');
                int previewCount = math.min(_issues.Count, 5);
                for (int i = 0; i < previewCount; i++)
                {
                    sb.Append(" | ").Append(_issues[i].ToString());
                }

                if (_issues.Count > previewCount)
                {
                    sb.Append(" | ... (+").Append(_issues.Count - previewCount).Append(" more)");
                }

                return sb.ToString();
            }
        }

        internal void AddError(string path, string message)
        {
            _issues.Add(new StudioPresetValidationIssue(StudioPresetValidationSeverity.Error, path, message));
            ErrorCount++;
        }

        internal void AddWarning(string path, string message)
        {
            _issues.Add(new StudioPresetValidationIssue(StudioPresetValidationSeverity.Warning, path, message));
            WarningCount++;
        }
    }

    /// <summary>
    /// <see cref="StudioPreset"/> の全フィールド（スキーマ・SI 物理レンジ・結び目・髪色・BodySdfFitProfile 全 22 項目）を
    /// クランプ隠蔽せずに厳格検証するバリデータ（Pure C# / UnityEngine 非依存）。
    /// </summary>
    public static class StudioPresetValidator
    {
        public static StudioPresetValidationResult Validate(in StudioPreset preset)
        {
            StudioPresetValidationResult result = new StudioPresetValidationResult();
            ValidateInto(preset, result);
            return result;
        }

        internal static void ValidateInto(in StudioPreset preset, StudioPresetValidationResult result)
        {
            // 1. メタデータ・スキーマバージョン
            if (preset.SchemaVersion != StudioPreset.CurrentSchemaVersion)
            {
                result.AddError(
                    "schemaVersion",
                    $"Unsupported schemaVersion {preset.SchemaVersion} (expected {StudioPreset.CurrentSchemaVersion}).");
            }

            if (string.IsNullOrWhiteSpace(preset.PresetName))
            {
                result.AddError("presetName", "PresetName must not be empty.");
            }
            else if (preset.PresetName.Length > StudioPreset.MaxPresetNameLength)
            {
                result.AddError(
                    "presetName",
                    $"PresetName length {preset.PresetName.Length} exceeds limit {StudioPreset.MaxPresetNameLength}.");
            }

            if (preset.Description != null && preset.Description.Length > StudioPreset.MaxDescriptionLength)
            {
                result.AddError(
                    "description",
                    $"Description length {preset.Description.Length} exceeds limit {StudioPreset.MaxDescriptionLength}.");
            }

            if (preset.CreatedUtcIso8601 != null && preset.CreatedUtcIso8601.Length > StudioPreset.MaxTimestampLength)
            {
                result.AddError(
                    "createdUtcIso8601",
                    $"CreatedUtcIso8601 length {preset.CreatedUtcIso8601.Length} exceeds limit {StudioPreset.MaxTimestampLength}.");
            }

            // 2. 物理パラメータ（SI 単位系レンジ）
            ValidateRange(result, "physics.lengthMeters", preset.Physics.LengthMeters, StudioPhysicsPreset.MinLengthMeters, StudioPhysicsPreset.MaxLengthMeters);
            ValidateRange(result, "physics.totalMassKg", preset.Physics.TotalMassKg, StudioPhysicsPreset.MinTotalMassKg, StudioPhysicsPreset.MaxTotalMassKg);
            ValidateRange(result, "physics.stiffnessScale", preset.Physics.StiffnessScale, StudioPhysicsPreset.MinStiffnessScale, StudioPhysicsPreset.MaxStiffnessScale);
            ValidateRange(result, "physics.wetness", preset.Physics.Wetness, 0.0f, 1.0f);
            ValidateIntRange(result, "physics.activeStrandCount", preset.Physics.ActiveStrandCount, StudioPhysicsPreset.MinActiveStrandCount, StudioPhysicsPreset.MaxActiveStrandCount);
            ValidateIntRange(result, "physics.rodCount", preset.Physics.RodCount, StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount);
            ValidateIntRange(result, "physics.segmentsPerRod", preset.Physics.SegmentsPerRod, StudioPhysicsPreset.MinSegmentsPerRod, StudioPhysicsPreset.MaxSegmentsPerRod);
            ValidateRange(result, "physics.bodyStaticFriction", preset.Physics.BodyStaticFriction, StudioPhysicsPreset.MinBodyFriction, StudioPhysicsPreset.MaxBodyFriction);
            ValidateRange(result, "physics.bodyDynamicFriction", preset.Physics.BodyDynamicFriction, StudioPhysicsPreset.MinBodyFriction, StudioPhysicsPreset.MaxBodyFriction);
            if (math.isfinite(preset.Physics.BodyStaticFriction) &&
                math.isfinite(preset.Physics.BodyDynamicFriction) &&
                preset.Physics.BodyDynamicFriction > preset.Physics.BodyStaticFriction)
            {
                result.AddError(
                    "physics.bodyDynamicFriction",
                    $"BodyDynamicFriction ({preset.Physics.BodyDynamicFriction:F3}) must not exceed BodyStaticFriction ({preset.Physics.BodyStaticFriction:F3}).");
            }

            ValidateRange(result, "physics.bodySurfaceClearanceMeters", preset.Physics.BodySurfaceClearanceMeters, StudioPhysicsPreset.MinBodyClearanceMeters, StudioPhysicsPreset.MaxBodyClearanceMeters);
            ValidateRange(result, "physics.hairFriction", preset.Physics.HairFriction, StudioPhysicsPreset.MinHairFriction, StudioPhysicsPreset.MaxHairFriction);

            // 3. 結び目位置パラメータ
            ValidateRange(result, "tiePlacement.tieElevationDegrees", preset.TiePlacement.TieElevationDegrees, StudioTiePlacementPreset.MinTieElevationDegrees, StudioTiePlacementPreset.MaxTieElevationDegrees);
            ValidateRange(result, "tiePlacement.tieDiskRadiusMeters", preset.TiePlacement.TieDiskRadiusMeters, StudioTiePlacementPreset.MinTieDiskRadiusMeters, StudioTiePlacementPreset.MaxTieDiskRadiusMeters);

            // 4. 髪色・質感パラメータ
            ValidateColor(result, "hairAppearance.baseColor", preset.HairAppearance.BaseColor);
            ValidateColor(result, "hairAppearance.tipColor", preset.HairAppearance.TipColor);
            ValidateColor(result, "hairAppearance.primarySpecColor", preset.HairAppearance.PrimarySpecColor);
            ValidateColor(result, "hairAppearance.secondarySpecColor", preset.HairAppearance.SecondarySpecColor);
            ValidateColor(result, "hairAppearance.transmissionColor", preset.HairAppearance.TransmissionColor);
            ValidateColor(result, "hairAppearance.hairTieColor", preset.HairAppearance.HairTieColor);
            ValidateRange(result, "hairAppearance.minPixelWidth", preset.HairAppearance.MinPixelWidth, StudioHairAppearancePreset.MinPixelWidthLimit, StudioHairAppearancePreset.MaxPixelWidthLimit);
            ValidateRange(result, "hairAppearance.opacity", preset.HairAppearance.Opacity, StudioHairAppearancePreset.MinOpacityLimit, StudioHairAppearancePreset.MaxOpacityLimit);

            // 5. HS2 素体 BodySdfFitProfile（BodySdfFitProfile.Sanitized() の SI 厳密レンジと 1:1 整合）
            BodySdfFitProfile sdf = preset.BodySdfFit;
            ValidateRange(result, "bodySdfFit.smoothMinK", sdf.SmoothMinK, 0.0f, 0.08f);
            ValidateFloat3Range(result, "bodySdfFit.headLocalCenter", sdf.HeadLocalCenter, new float3(-0.15f, -0.05f, -0.15f), new float3(0.15f, 0.25f, 0.15f));
            ValidateFloat3Range(result, "bodySdfFit.headRadii", sdf.HeadRadii, new float3(0.05f), new float3(0.16f));
            ValidateRange(result, "bodySdfFit.tieSurfaceMarginMeters", sdf.TieSurfaceMarginMeters, 0.0f, 0.03f);
            ValidateRange(result, "bodySdfFit.neckRadius", sdf.NeckRadius, 0.025f, 0.08f);
            ValidateRange(result, "bodySdfFit.neckMinHalfLength", sdf.NeckMinHalfLength, 0.015f, 0.10f);
            ValidateRange(result, "bodySdfFit.clavicleInnerRadius", sdf.ClavicleInnerRadius, 0.025f, 0.09f);
            ValidateRange(result, "bodySdfFit.clavicleOuterRadius", sdf.ClavicleOuterRadius, 0.022f, 0.08f);
            ValidateRange(result, "bodySdfFit.clavicleVerticalOffset", sdf.ClavicleVerticalOffset, -0.10f, 0.12f);
            ValidateRange(result, "bodySdfFit.clavicleBackOffset", sdf.ClavicleBackOffset, -0.12f, 0.10f);
            ValidateFloat3Range(result, "bodySdfFit.upperTorsoLocalOffset", sdf.UpperTorsoLocalOffset, new float3(-0.20f, -0.20f, -0.20f), new float3(0.20f, 0.25f, 0.20f));
            ValidateFloat3Range(result, "bodySdfFit.upperTorsoRadii", sdf.UpperTorsoRadii, new float3(0.06f), new float3(0.25f));
            ValidateRange(result, "bodySdfFit.lowerTorsoRadius", sdf.LowerTorsoRadius, 0.06f, 0.22f);
            ValidateRange(result, "bodySdfFit.lowerTorsoHalfLength", sdf.LowerTorsoHalfLength, 0.04f, 0.22f);
            ValidateRange(result, "bodySdfFit.upperArmRadius", sdf.UpperArmRadius, 0.02f, 0.08f);
            ValidateRange(result, "bodySdfFit.defaultUpperArmLength", sdf.DefaultUpperArmLength, BodySdfFitProfile.MinDefaultUpperArmLengthMeters, BodySdfFitProfile.MaxDefaultUpperArmLengthMeters);
            ValidateFloat3Range(result, "bodySdfFit.upperBackLocalOffset", sdf.UpperBackLocalOffset, new float3(-0.20f, -0.20f, -0.25f), new float3(0.20f, 0.25f, 0.15f));
            ValidateFloat3Range(result, "bodySdfFit.upperBackRadii", sdf.UpperBackRadii, new float3(0.05f), new float3(0.22f));
            ValidateFloat3Range(result, "bodySdfFit.pelvisLocalOffset", sdf.PelvisLocalOffset, new float3(-0.20f, -0.25f, -0.20f), new float3(0.20f, 0.20f, 0.20f));
            ValidateFloat3Range(result, "bodySdfFit.pelvisRadii", sdf.PelvisRadii, new float3(0.07f), new float3(0.26f));
        }

        private static void ValidateRange(StudioPresetValidationResult result, string path, float value, float min, float max)
        {
            if (!math.isfinite(value))
            {
                result.AddError(path, $"Value must be finite (got {value}).");
                return;
            }

            if (value < min || value > max)
            {
                result.AddError(
                    path,
                    string.Format(CultureInfo.InvariantCulture, "Value {0:G6} is outside valid SI range [{1:G6}, {2:G6}].", value, min, max));
            }
        }

        private static void ValidateIntRange(StudioPresetValidationResult result, string path, int value, int min, int max)
        {
            if (value < min || value > max)
            {
                result.AddError(
                    path,
                    string.Format(CultureInfo.InvariantCulture, "Value {0} is outside valid range [{1}, {2}].", value, min, max));
            }
        }

        private static void ValidateFloat3Range(StudioPresetValidationResult result, string path, float3 value, float3 min, float3 max)
        {
            ValidateRange(result, path + ".x", value.x, min.x, max.x);
            ValidateRange(result, path + ".y", value.y, min.y, max.y);
            ValidateRange(result, path + ".z", value.z, min.z, max.z);
        }

        private static void ValidateColor(StudioPresetValidationResult result, string path, in PresetColorRgba color)
        {
            ValidateRange(result, path + ".r", color.R, 0.0f, 1.0f);
            ValidateRange(result, path + ".g", color.G, 0.0f, 1.0f);
            ValidateRange(result, path + ".b", color.B, 0.0f, 1.0f);
            ValidateRange(result, path + ".a", color.A, 0.0f, 1.0f);
        }
    }
}
