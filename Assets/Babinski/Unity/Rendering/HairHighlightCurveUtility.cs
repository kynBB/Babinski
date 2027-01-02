using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// アニメ調ハイライト（ツヤ帯）カスタムカーブの組み込みプリセット。
    /// <see cref="LegacyDefault"/> は <see cref="HairHighlightCurveConfig.Blend"/> == 0 となり、
    /// 従来の Kajiya-Kay スペキュラをビットレベル相当でそのまま再現する。
    /// </summary>
    public enum HairHighlightCurvePreset
    {
        LegacyDefault = 0,
        AnimeCelBand = 1,
        SoftSilkGlow = 2,
        DoubleRingAnime = 3,
        Custom = 4
    }

    /// <summary>
    /// アニメ調ハイライト（ツヤ帯）の位置・幅・柔らかさ・強度・LUT 使用有無を表すパラメータ群。
    /// </summary>
    public struct HairHighlightCurveConfig
    {
        /// <summary>従来 Kajiya-Kay（0.0）とカスタムカーブ（1.0）のブレンド率。</summary>
        public float Blend;

        /// <summary>接線方向のハイライト帯シフト量 [-0.5, 0.5]。</summary>
        public float PositionOffset;

        /// <summary>ハイライト帯の半幅 [0.04, 0.75]（|dotTH| 空間）。</summary>
        public float BandWidth;

        /// <summary>縁の柔らかさ／3タップ LUT ブラー幅 [0.01, 1.0]。</summary>
        public float Softness;

        /// <summary>カスタムカーブ出力の強度倍率 [0.0, 2.5]。</summary>
        public float IntensityScale;

        /// <summary>セカンダリスペキュラへカスタムカーブを混ぜる比率 [0.0, 1.0]。</summary>
        public float SecondaryCurveMix;

        /// <summary>true のとき 1D LUT テクスチャを使用し、false のときパラメトリック減衰を使用する。</summary>
        public bool UseCurveTexture;

        public HairHighlightCurveConfig Sanitized()
        {
            return new HairHighlightCurveConfig
            {
                Blend = SanitizeRange(Blend, 0.0f, 1.0f, 0.0f),
                PositionOffset = SanitizeRange(PositionOffset, -0.5f, 0.5f, 0.0f),
                BandWidth = SanitizeRange(BandWidth, 0.04f, 0.75f, 0.24f),
                Softness = SanitizeRange(Softness, 0.01f, 1.0f, 0.35f),
                IntensityScale = SanitizeRange(IntensityScale, 0.0f, 2.5f, 1.0f),
                SecondaryCurveMix = SanitizeRange(SecondaryCurveMix, 0.0f, 1.0f, 0.5f),
                UseCurveTexture = UseCurveTexture
            };
        }

        private static float SanitizeRange(float value, float min, float max, float fallback)
        {
            if (float.IsNaN(value) || float.IsInfinity(value))
            {
                return fallback;
            }

            return math.clamp(value, min, max);
        }
    }

    /// <summary>
    /// アニメ調ハイライト（ツヤ帯）カスタムカーブのプリセット生成および LUT ベイクユーティリティ。
    /// </summary>
    public static class HairHighlightCurveUtility
    {
        public const int DefaultLutResolution = 128;

        public static HairHighlightCurveConfig GetPresetConfig(HairHighlightCurvePreset preset)
        {
            switch (preset)
            {
                case HairHighlightCurvePreset.AnimeCelBand:
                    return new HairHighlightCurveConfig
                    {
                        Blend = 1.0f,
                        PositionOffset = -0.04f,
                        BandWidth = 0.22f,
                        Softness = 0.12f,
                        IntensityScale = 1.35f,
                        SecondaryCurveMix = 0.70f,
                        UseCurveTexture = true
                    };

                case HairHighlightCurvePreset.SoftSilkGlow:
                    return new HairHighlightCurveConfig
                    {
                        Blend = 1.0f,
                        PositionOffset = 0.02f,
                        BandWidth = 0.44f,
                        Softness = 0.85f,
                        IntensityScale = 1.05f,
                        SecondaryCurveMix = 0.55f,
                        UseCurveTexture = true
                    };

                case HairHighlightCurvePreset.DoubleRingAnime:
                    return new HairHighlightCurveConfig
                    {
                        Blend = 1.0f,
                        PositionOffset = -0.02f,
                        BandWidth = 0.36f,
                        Softness = 0.18f,
                        IntensityScale = 1.30f,
                        SecondaryCurveMix = 0.65f,
                        UseCurveTexture = true
                    };

                case HairHighlightCurvePreset.Custom:
                    return new HairHighlightCurveConfig
                    {
                        Blend = 1.0f,
                        PositionOffset = 0.0f,
                        BandWidth = 0.26f,
                        Softness = 0.30f,
                        IntensityScale = 1.15f,
                        SecondaryCurveMix = 0.50f,
                        UseCurveTexture = true
                    };

                case HairHighlightCurvePreset.LegacyDefault:
                default:
                    return new HairHighlightCurveConfig
                    {
                        Blend = 0.0f,
                        PositionOffset = 0.0f,
                        BandWidth = 0.24f,
                        Softness = 0.35f,
                        IntensityScale = 1.0f,
                        SecondaryCurveMix = 0.5f,
                        UseCurveTexture = false
                    };
            }
        }

        /// <summary>
        /// 横軸 u = 0（ハイライト帯の外縁）→ u = 1（ピーク中心）、縦軸 = 減衰値 [0, 1] の既定カーブを構築する。
        /// </summary>
        public static AnimationCurve BuildPresetCurve(HairHighlightCurvePreset preset)
        {
            switch (preset)
            {
                case HairHighlightCurvePreset.AnimeCelBand:
                    return new AnimationCurve(
                        new Keyframe(0.00f, 0.00f, 0.0f, 0.0f),
                        new Keyframe(0.52f, 0.00f, 0.0f, 4.0f),
                        new Keyframe(0.64f, 0.92f, 4.0f, 0.6f),
                        new Keyframe(0.76f, 1.00f, 0.0f, 0.0f),
                        new Keyframe(1.00f, 1.00f, 0.0f, 0.0f));

                case HairHighlightCurvePreset.SoftSilkGlow:
                    return new AnimationCurve(
                        new Keyframe(0.00f, 0.00f, 0.0f, 0.5f),
                        new Keyframe(0.20f, 0.12f, 0.8f, 1.0f),
                        new Keyframe(0.50f, 0.52f, 1.3f, 1.3f),
                        new Keyframe(0.78f, 0.88f, 0.9f, 0.6f),
                        new Keyframe(1.00f, 1.00f, 0.2f, 0.0f));

                case HairHighlightCurvePreset.DoubleRingAnime:
                    return new AnimationCurve(
                        new Keyframe(0.00f, 0.00f, 0.0f, 0.0f),
                        new Keyframe(0.22f, 0.00f, 0.0f, 5.0f),
                        new Keyframe(0.36f, 0.78f, 2.0f, 0.0f),
                        new Keyframe(0.48f, 0.74f, 0.0f, -4.0f),
                        new Keyframe(0.62f, 0.12f, -1.5f, 4.0f),
                        new Keyframe(0.76f, 0.95f, 3.0f, 0.3f),
                        new Keyframe(0.88f, 1.00f, 0.0f, 0.0f),
                        new Keyframe(1.00f, 1.00f, 0.0f, 0.0f));

                case HairHighlightCurvePreset.Custom:
                    return new AnimationCurve(
                        new Keyframe(0.00f, 0.00f, 0.0f, 0.0f),
                        new Keyframe(0.35f, 0.18f, 1.0f, 1.2f),
                        new Keyframe(0.70f, 0.82f, 1.2f, 0.7f),
                        new Keyframe(1.00f, 1.00f, 0.0f, 0.0f));

                case HairHighlightCurvePreset.LegacyDefault:
                default:
                    return new AnimationCurve(
                        new Keyframe(0.00f, 0.00f, 0.0f, 0.1f),
                        new Keyframe(0.50f, 0.15f, 0.6f, 1.0f),
                        new Keyframe(0.80f, 0.62f, 1.8f, 1.8f),
                        new Keyframe(1.00f, 1.00f, 0.5f, 0.0f));
            }
        }

        public static void BakeCurveToLinearBuffer(AnimationCurve curve, float[] destination)
        {
            if (destination == null || destination.Length == 0)
            {
                return;
            }

            bool hasCurve = curve != null && curve.length > 0;
            int len = destination.Length;
            float invLast = len > 1 ? 1.0f / (len - 1) : 0.0f;

            for (int i = 0; i < len; i++)
            {
                float t = i * invLast;
                float val;
                if (hasCurve)
                {
                    val = curve.Evaluate(t);
                    if (float.IsNaN(val) || float.IsInfinity(val))
                    {
                        val = 0.0f;
                    }
                }
                else
                {
                    val = t * t * (3.0f - 2.0f * t);
                }

                destination[i] = math.clamp(val, 0.0f, 1.0f);
            }
        }

        /// <summary>
        /// 既存バッファ（scratchPixels）を再利用して 1D LUT テクスチャへ Zero-GC ベイクする。
        /// </summary>
        public static void BakeCurveToTexture(AnimationCurve curve, Texture2D lutTexture, Color[] scratchPixels)
        {
            if (lutTexture == null || scratchPixels == null || scratchPixels.Length == 0)
            {
                return;
            }

            int width = lutTexture.width;
            if (width <= 0 || scratchPixels.Length < width)
            {
                return;
            }

            bool hasCurve = curve != null && curve.length > 0;
            float invLast = width > 1 ? 1.0f / (width - 1) : 0.0f;

            for (int i = 0; i < width; i++)
            {
                float t = i * invLast;
                float val;
                if (hasCurve)
                {
                    val = curve.Evaluate(t);
                    if (float.IsNaN(val) || float.IsInfinity(val))
                    {
                        val = 0.0f;
                    }
                }
                else
                {
                    val = t * t * (3.0f - 2.0f * t);
                }

                float c = math.clamp(val, 0.0f, 1.0f);
                scratchPixels[i] = new Color(c, c, c, 1.0f);
            }

            lutTexture.SetPixels(0, 0, width, 1, scratchPixels);
            lutTexture.Apply(updateMipmaps: false, makeNoLongerReadable: false);
        }

        public static AnimationCurve CloneCurveOrNull(AnimationCurve source)
        {
            if (source == null || source.length == 0)
            {
                return null;
            }

            Keyframe[] keys = source.keys;
            return new AnimationCurve(keys);
        }
    }
}
