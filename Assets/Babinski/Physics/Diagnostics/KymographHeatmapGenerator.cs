using System;
using System.Globalization;
using System.Text;
using Unity.Mathematics;

namespace Babinski.Physics.Diagnostics
{
    /// <summary>
    /// キモグラフ（符号付き横変位）の発散カラーマップ種別。
    /// </summary>
    public enum KymographColormap : byte
    {
        /// <summary>負＝深青、0＝白、正＝深赤（論文・物理検証標準）。</summary>
        BlueWhiteRed = 0,

        /// <summary>負＝シアン、0＝黒、正＝オレンジ（暗背景スタジオ HUD 向け）。</summary>
        CyanBlackOrange = 1,

        /// <summary>負＝黒、0＝中灰、正＝白（モノクロ比較向け）。</summary>
        GrayscaleSigned = 2
    }

    /// <summary>
    /// キモグラフ・ヒートマップ画像データ生成オプション。
    /// </summary>
    public struct KymographHeatmapOptions
    {
        /// <summary>出力幅（時間軸ピクセル数）。0 以下で snapshot.TimeCount をそのまま使用。</summary>
        public int OutputWidth;

        /// <summary>出力高さ（弧長軸ピクセル数）。0 以下で snapshot.ArcSampleCount をそのまま使用。</summary>
        public int OutputHeight;

        /// <summary>符号付き横変位の発散カラーマップ。</summary>
        public KymographColormap Colormap;

        /// <summary>カラーマップ飽和スケール [m]（対称レンジ [-scale, +scale]）。0 以下でスナップショット実測最大値から自動設定。</summary>
        public float MaxAbsDisplacementMeters;

        /// <summary>微小波の視認性を高める対称ガンマ指数（sign(v) * |v|^gamma、既定 1.0、範囲 0.25..4.0）。</summary>
        public float Gamma;

        /// <summary>
        /// false（既定）: y=0 が根元 (u=0)、y=height-1 が毛先 (u=1)（トップダウン画像・PPM 出力標準）。
        /// true: y=0 が毛先 (u=1)、y=height-1 が根元 (u=0)（Unity Texture2D ボトムアップ原点で上が根元になる）。
        /// </summary>
        public bool FlipVerticalForUnityTexture;

        public static KymographHeatmapOptions Default => new KymographHeatmapOptions
        {
            OutputWidth = 0,
            OutputHeight = 0,
            Colormap = KymographColormap.BlueWhiteRed,
            MaxAbsDisplacementMeters = 0.0f,
            Gamma = 1.0f,
            FlipVerticalForUnityTexture = false
        };

        public KymographHeatmapOptions Sanitized()
        {
            KymographHeatmapOptions o = this;
            o.OutputWidth = o.OutputWidth > 0 ? math.clamp(o.OutputWidth, 1, 4096) : 0;
            o.OutputHeight = o.OutputHeight > 0 ? math.clamp(o.OutputHeight, 1, 2048) : 0;
            o.MaxAbsDisplacementMeters = (math.isfinite(o.MaxAbsDisplacementMeters) && o.MaxAbsDisplacementMeters > 0.0f)
                ? o.MaxAbsDisplacementMeters
                : 0.0f;
            o.Gamma = math.isfinite(o.Gamma) ? math.clamp(o.Gamma, 0.25f, 4.0f) : 1.0f;
            return o;
        }
    }

    /// <summary>
    /// 生成された RGBA32 ヒートマップ画像データ（Pure C# / UnityEngine 非依存）。
    /// Unity 側では <c>Texture2D.LoadRawTextureData(Rgba32Pixels)</c> でそのままテクスチャ化可能。
    /// </summary>
    public sealed class KymographHeatmapImage
    {
        public int Width { get; }
        public int Height { get; }
        public float EffectiveScaleMeters { get; }
        public byte[] Rgba32Pixels { get; }

        public bool IsValid =>
            Width > 0 &&
            Height > 0 &&
            Rgba32Pixels != null &&
            (long)Width * Height <= int.MaxValue / 4 &&
            Rgba32Pixels.Length == Width * Height * 4;

        public KymographHeatmapImage(int width, int height, float effectiveScaleMeters, byte[] rgba32Pixels)
        {
            Width = width;
            Height = height;
            EffectiveScaleMeters = effectiveScaleMeters;
            Rgba32Pixels = rgba32Pixels ?? Array.Empty<byte>();
        }
    }

    /// <summary>
    /// キモグラフ（時間×弧長×横変位）から発散カラーマップ RGBA32 ヒートマップ画像データおよび
    /// 外部ビューア向け PPM (P6) バイナリを生成する Pure C# コア（UnityEngine 非依存）。
    /// </summary>
    public static class KymographHeatmapGenerator
    {
        private const float MinAutoScaleMeters = 1.0e-5f;

        /// <summary>
        /// 指定スナップショットとオプションに対する出力解像度 (width, height) と必要バイト数 (width * height * 4) を返す。
        /// </summary>
        public static void ResolveDimensions(
            KymographSnapshot snapshot,
            in KymographHeatmapOptions rawOptions,
            out int width,
            out int height,
            out int requiredRgbaBytes)
        {
            if (snapshot == null || snapshot.TimeCount <= 0 || snapshot.ArcSampleCount <= 0)
            {
                width = 0;
                height = 0;
                requiredRgbaBytes = 0;
                return;
            }

            KymographHeatmapOptions opts = rawOptions.Sanitized();
            width = opts.OutputWidth > 0 ? opts.OutputWidth : math.clamp(snapshot.TimeCount, 1, 4096);
            height = opts.OutputHeight > 0 ? opts.OutputHeight : math.clamp(snapshot.ArcSampleCount, 1, 2048);
            requiredRgbaBytes = width * height * 4;
        }

        /// <summary>
        /// キモグラフ・スナップショットから新規 RGBA32 ヒートマップ画像を生成する。
        /// </summary>
        public static KymographHeatmapImage GenerateRgba32(
            KymographSnapshot snapshot,
            in KymographHeatmapOptions rawOptions)
        {
            ResolveDimensions(snapshot, rawOptions, out int width, out int height, out int requiredBytes);
            if (requiredBytes <= 0)
            {
                return new KymographHeatmapImage(0, 0, 0.0f, Array.Empty<byte>());
            }

            byte[] pixels = new byte[requiredBytes];
            RenderRgba32Into(snapshot, rawOptions, pixels, out width, out height, out float scaleMeters);
            return new KymographHeatmapImage(width, height, scaleMeters, pixels);
        }

        /// <summary>
        /// 事前確保済み RGBA32 配列へヒートマップを Zero-GC でインプレース描画する。
        /// </summary>
        public static void RenderRgba32Into(
            KymographSnapshot snapshot,
            in KymographHeatmapOptions rawOptions,
            byte[] destinationRgba32,
            out int width,
            out int height,
            out float effectiveScaleMeters)
        {
            if (snapshot == null)
            {
                throw new ArgumentNullException(nameof(snapshot));
            }

            ResolveDimensions(snapshot, rawOptions, out width, out height, out int requiredBytes);
            if (requiredBytes <= 0)
            {
                throw new ArgumentException("Snapshot must contain at least 1 time sample and 1 arc sample.", nameof(snapshot));
            }

            if (destinationRgba32 == null || destinationRgba32.Length < requiredBytes)
            {
                throw new ArgumentException(
                    $"destinationRgba32 length must be at least {requiredBytes} bytes ({width}x{height}x4).",
                    nameof(destinationRgba32));
            }

            KymographHeatmapOptions opts = rawOptions.Sanitized();
            float autoMax = snapshot.ComputeMaxAbsDisplacement();
            if (!math.isfinite(autoMax))
            {
                autoMax = 0.0f;
            }

            effectiveScaleMeters = opts.MaxAbsDisplacementMeters > 0.0f
                ? opts.MaxAbsDisplacementMeters
                : math.max(MinAutoScaleMeters, autoMax);
            float invScale = 1.0f / effectiveScaleMeters;

            float invW = width > 1 ? 1.0f / (width - 1) : 0.0f;
            float invH = height > 1 ? 1.0f / (height - 1) : 0.0f;
            bool applyGamma = math.abs(opts.Gamma - 1.0f) > 1.0e-4f;

            for (int y = 0; y < height; y++)
            {
                float uArc = opts.FlipVerticalForUnityTexture
                    ? (1.0f - y * invH)
                    : (y * invH);
                int rowByteBase = y * width * 4;

                for (int x = 0; x < width; x++)
                {
                    float uTime = x * invW;
                    float disp = snapshot.SampleBilinear(uTime, uArc);
                    float signedNorm = math.isfinite(disp) ? math.clamp(disp * invScale, -1.0f, 1.0f) : 0.0f;

                    if (applyGamma && signedNorm != 0.0f)
                    {
                        signedNorm = math.sign(signedNorm) * math.pow(math.abs(signedNorm), opts.Gamma);
                    }

                    MapSignedValueToRgba32(signedNorm, opts.Colormap, out byte r, out byte g, out byte b, out byte a);
                    int p = rowByteBase + x * 4;
                    destinationRgba32[p] = r;
                    destinationRgba32[p + 1] = g;
                    destinationRgba32[p + 2] = b;
                    destinationRgba32[p + 3] = a;
                }
            }
        }

        /// <summary>
        /// 正規化符号付き値 <paramref name="normalizedSigned"/> in [-1, 1] を指定発散カラーマップの RGBA32 へ変換する（Zero-GC）。
        /// </summary>
        public static void MapSignedValueToRgba32(
            float normalizedSigned,
            KymographColormap colormap,
            out byte r,
            out byte g,
            out byte b,
            out byte a)
        {
            float v = math.isfinite(normalizedSigned) ? math.clamp(normalizedSigned, -1.0f, 1.0f) : 0.0f;
            float3 rgb;

            switch (colormap)
            {
                case KymographColormap.BlueWhiteRed:
                {
                    float3 negColor = new float3(0.08f, 0.24f, 0.78f);
                    float3 zeroColor = new float3(1.0f, 1.0f, 1.0f);
                    float3 posColor = new float3(0.82f, 0.12f, 0.12f);
                    rgb = v < 0.0f
                        ? math.lerp(zeroColor, negColor, -v)
                        : math.lerp(zeroColor, posColor, v);
                    break;
                }

                case KymographColormap.CyanBlackOrange:
                {
                    float3 negColor = new float3(0.10f, 0.85f, 0.95f);
                    float3 zeroColor = new float3(0.0f, 0.0f, 0.0f);
                    float3 posColor = new float3(1.0f, 0.55f, 0.10f);
                    rgb = v < 0.0f
                        ? math.lerp(zeroColor, negColor, -v)
                        : math.lerp(zeroColor, posColor, v);
                    break;
                }

                case KymographColormap.GrayscaleSigned:
                default:
                {
                    float gray = 0.5f + 0.5f * v;
                    rgb = new float3(gray, gray, gray);
                    break;
                }
            }

            r = ToByte(rgb.x);
            g = ToByte(rgb.y);
            b = ToByte(rgb.z);
            a = 255;
        }

        /// <summary>
        /// RGBA32 画素配列を外部ツールでそのまま閲覧・PNG 変換できる標準 PPM (P6 binary) バイト列へエンコードする（Pure C#）。
        /// </summary>
        public static byte[] EncodePpmP6(byte[] rgba32Pixels, int width, int height)
        {
            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(width <= 0 ? nameof(width) : nameof(height), "Image dimensions must be positive.");
            }

            // 乗算前に除算でオーバーフローを完全防止
            if (width > (int.MaxValue / 4) / height)
            {
                throw new ArgumentOutOfRangeException(nameof(width), "Image dimensions exceed supported buffer size.");
            }

            int pixelCount = width * height;
            int requiredRgba = pixelCount * 4;
            if (rgba32Pixels == null || rgba32Pixels.Length < requiredRgba)
            {
                throw new ArgumentException($"rgba32Pixels length must be at least {requiredRgba} bytes.", nameof(rgba32Pixels));
            }

            string headerText = string.Format(CultureInfo.InvariantCulture, "P6\n{0} {1}\n255\n", width, height);
            byte[] headerBytes = Encoding.ASCII.GetBytes(headerText);
            long totalOutputLong = headerBytes.Length + (long)pixelCount * 3L;
            if (totalOutputLong > int.MaxValue)
            {
                throw new ArgumentOutOfRangeException(nameof(width), "Encoded PPM size exceeds supported buffer size.");
            }

            byte[] output = new byte[(int)totalOutputLong];
            Buffer.BlockCopy(headerBytes, 0, output, 0, headerBytes.Length);

            int dst = headerBytes.Length;
            for (int i = 0; i < pixelCount; i++)
            {
                int src = i * 4;
                output[dst++] = rgba32Pixels[src];
                output[dst++] = rgba32Pixels[src + 1];
                output[dst++] = rgba32Pixels[src + 2];
            }

            return output;
        }

        private static byte ToByte(float value01)
        {
            return (byte)math.clamp((int)math.round(math.saturate(value01) * 255.0f), 0, 255);
        }
    }
}
