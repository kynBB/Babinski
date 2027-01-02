using System;
using System.Collections.Generic;

namespace Babinski.Unity.Editor.Gif
{
    /// <summary>
    /// GIF89a 用のグローバル 256 色パレット量子化器（実色最大 255 色 + 透過予約インデックス 255）。
    /// - ユニーク色が 255 色以下の場合は完全無劣化の厳密辞書マッピング（RGB555 丸めなし）を使用する。
    /// - 256 色以上の場合は加重 Median Cut で 255 色を生成し、RGB555（32,768 エントリ）キャッシュで高速変換する。
    /// </summary>
    public sealed class GifQuantizer
    {
        public const byte TransparentIndex = 255;
        public const int MaxColorCount = 255;
        public const int PaletteTableByteLength = 256 * 3;

        private const int MaxSampleFrames = 12;
        private const int LargeSampleStride = 4;
        private const long FullScanPixelBudget = 65536L;
        private const int Rgb555CacheSize = 1 << 15;

        private static readonly int[] Bayer4x4 =
        {
             0,  8,  2, 10,
            12,  4, 14,  6,
             3, 11,  1,  9,
            15,  7, 13,  5
        };

        private readonly byte[] _globalColorTable;
        private readonly byte[] _paletteR;
        private readonly byte[] _paletteG;
        private readonly byte[] _paletteB;
        private readonly Dictionary<int, byte> _exactLookup;
        private readonly byte[] _rgb555Cache;

        public byte[] GlobalColorTable => _globalColorTable;
        public int ActiveColorCount { get; }
        public bool IsExactPalette { get; }

        private GifQuantizer(
            byte[] globalColorTable,
            byte[] paletteR,
            byte[] paletteG,
            byte[] paletteB,
            int activeColorCount,
            bool isExactPalette,
            Dictionary<int, byte> exactLookup)
        {
            _globalColorTable = globalColorTable;
            _paletteR = paletteR;
            _paletteG = paletteG;
            _paletteB = paletteB;
            ActiveColorCount = activeColorCount;
            IsExactPalette = isExactPalette;
            _exactLookup = exactLookup;

            if (!isExactPalette)
            {
                _rgb555Cache = new byte[Rgb555CacheSize];
                for (int i = 0; i < _rgb555Cache.Length; i++)
                {
                    _rgb555Cache[i] = TransparentIndex;
                }
            }
        }

        private struct ColorWeightEntry
        {
            public byte R;
            public byte G;
            public byte B;
            public int Weight;
        }

        private struct ColorBucket
        {
            public int Start;
            public int Length;
            public long TotalWeight;
            public int LargestRange;
            public int LargestChannel; // 0=R, 1=G, 2=B
        }

        private sealed class ChannelComparer : IComparer<ColorWeightEntry>
        {
            public int Channel;

            public int Compare(ColorWeightEntry a, ColorWeightEntry b)
            {
                switch (Channel)
                {
                    case 0: return a.R.CompareTo(b.R);
                    case 1: return a.G.CompareTo(b.G);
                    default: return a.B.CompareTo(b.B);
                }
            }
        }

        /// <summary>
        /// RGB24 フレーム群からグローバルパレット（実色最大 255 色 + index 255 透過予約）を構築する。
        /// </summary>
        public static GifQuantizer BuildGlobalPalette(IReadOnlyList<byte[]> rgb24Frames, int width, int height)
        {
            if (rgb24Frames == null)
            {
                throw new ArgumentNullException(nameof(rgb24Frames));
            }

            if (rgb24Frames.Count == 0)
            {
                throw new ArgumentException("At least one RGB24 frame is required.", nameof(rgb24Frames));
            }

            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(
                    width <= 0 ? nameof(width) : nameof(height),
                    "Frame dimensions must be positive.");
            }

            int pixelCount = checked(width * height);
            int expectedByteLength = checked(pixelCount * 3);
            for (int f = 0; f < rgb24Frames.Count; f++)
            {
                byte[] frame = rgb24Frames[f];
                if (frame == null || frame.Length != expectedByteLength)
                {
                    throw new ArgumentException(
                        $"Frame {f} has invalid RGB24 length (expected {expectedByteLength}).",
                        nameof(rgb24Frames));
                }
            }

            Dictionary<int, int> histogram = new Dictionary<int, int>(4096);
            long totalPixelsAllFrames = (long)pixelCount * rgb24Frames.Count;
            bool isFullScan = totalPixelsAllFrames <= FullScanPixelBudget;

            if (isFullScan)
            {
                for (int f = 0; f < rgb24Frames.Count; f++)
                {
                    AccumulateFrame(histogram, rgb24Frames[f], width, height, stride: 1);
                }
            }
            else
            {
                int frameCount = rgb24Frames.Count;
                int sampleCount = Math.Min(MaxSampleFrames, frameCount);
                int prevFrameIndex = -1;

                for (int s = 0; s < sampleCount; s++)
                {
                    int frameIndex = sampleCount == 1
                        ? 0
                        : (int)Math.Round(s * (double)(frameCount - 1) / (sampleCount - 1));
                    if (frameIndex == prevFrameIndex)
                    {
                        continue;
                    }

                    prevFrameIndex = frameIndex;
                    AccumulateFrame(histogram, rgb24Frames[frameIndex], width, height, stride: LargeSampleStride);
                }
            }

            byte[] gct = new byte[PaletteTableByteLength];
            // インデックス 255 は透過専用（黒で予約）
            gct[TransparentIndex * 3] = 0;
            gct[TransparentIndex * 3 + 1] = 0;
            gct[TransparentIndex * 3 + 2] = 0;

            if (histogram.Count <= MaxColorCount)
            {
                int count = histogram.Count;
                byte[] pR = new byte[count];
                byte[] pG = new byte[count];
                byte[] pB = new byte[count];
                Dictionary<int, byte> exactMap = new Dictionary<int, byte>(count);

                int idx = 0;
                foreach (KeyValuePair<int, int> kv in histogram)
                {
                    int packed = kv.Key;
                    byte r = (byte)((packed >> 16) & 0xFF);
                    byte g = (byte)((packed >> 8) & 0xFF);
                    byte b = (byte)(packed & 0xFF);

                    pR[idx] = r;
                    pG[idx] = g;
                    pB[idx] = b;
                    gct[idx * 3] = r;
                    gct[idx * 3 + 1] = g;
                    gct[idx * 3 + 2] = b;
                    exactMap[packed] = (byte)idx;
                    idx++;
                }

                // 大規模入力（間引きサンプリング）時は未サンプル色が 255 色超になり得るため IsExactPalette は false とする
                return new GifQuantizer(gct, pR, pG, pB, count, isExactPalette: isFullScan, exactMap);
            }

            ColorWeightEntry[] entries = new ColorWeightEntry[histogram.Count];
            int entryIdx = 0;
            foreach (KeyValuePair<int, int> kv in histogram)
            {
                int packed = kv.Key;
                entries[entryIdx++] = new ColorWeightEntry
                {
                    R = (byte)((packed >> 16) & 0xFF),
                    G = (byte)((packed >> 8) & 0xFF),
                    B = (byte)(packed & 0xFF),
                    Weight = kv.Value
                };
            }

            List<ColorBucket> buckets = new List<ColorBucket>(MaxColorCount)
            {
                CreateBucket(entries, 0, entries.Length)
            };

            ChannelComparer comparer = new ChannelComparer();
            while (buckets.Count < MaxColorCount)
            {
                int bestIndex = -1;
                int bestRange = -1;
                long bestWeight = -1;
                int bestLength = -1;

                for (int i = 0; i < buckets.Count; i++)
                {
                    ColorBucket bucket = buckets[i];
                    if (bucket.Length < 2)
                    {
                        continue;
                    }

                    if (bucket.LargestRange > bestRange ||
                        (bucket.LargestRange == bestRange && bucket.TotalWeight > bestWeight) ||
                        (bucket.LargestRange == bestRange && bucket.TotalWeight == bestWeight && bucket.Length > bestLength))
                    {
                        bestIndex = i;
                        bestRange = bucket.LargestRange;
                        bestWeight = bucket.TotalWeight;
                        bestLength = bucket.Length;
                    }
                }

                if (bestIndex < 0)
                {
                    break;
                }

                ColorBucket target = buckets[bestIndex];
                comparer.Channel = target.LargestChannel;
                Array.Sort(entries, target.Start, target.Length, comparer);

                long halfWeight = target.TotalWeight / 2;
                long runningWeight = 0;
                int splitOffset = 1;
                for (int i = 0; i < target.Length - 1; i++)
                {
                    runningWeight += entries[target.Start + i].Weight;
                    splitOffset = i + 1;
                    if (runningWeight >= halfWeight)
                    {
                        break;
                    }
                }

                ColorBucket left = CreateBucket(entries, target.Start, splitOffset);
                ColorBucket right = CreateBucket(entries, target.Start + splitOffset, target.Length - splitOffset);
                buckets[bestIndex] = left;
                buckets.Add(right);
            }

            int paletteCount = buckets.Count;
            byte[] palR = new byte[paletteCount];
            byte[] palG = new byte[paletteCount];
            byte[] palB = new byte[paletteCount];
            Dictionary<int, byte> exactPaletteLookup = new Dictionary<int, byte>(paletteCount);

            for (int i = 0; i < paletteCount; i++)
            {
                ColorBucket bucket = buckets[i];
                double sumR = 0.0;
                double sumG = 0.0;
                double sumB = 0.0;
                double sumW = 0.0;

                int end = bucket.Start + bucket.Length;
                for (int j = bucket.Start; j < end; j++)
                {
                    double w = entries[j].Weight;
                    sumR += entries[j].R * w;
                    sumG += entries[j].G * w;
                    sumB += entries[j].B * w;
                    sumW += w;
                }

                byte r = ClampToByte(sumW > 0.0 ? Math.Round(sumR / sumW) : 0.0);
                byte g = ClampToByte(sumW > 0.0 ? Math.Round(sumG / sumW) : 0.0);
                byte b = ClampToByte(sumW > 0.0 ? Math.Round(sumB / sumW) : 0.0);

                palR[i] = r;
                palG[i] = g;
                palB[i] = b;
                gct[i * 3] = r;
                gct[i * 3 + 1] = g;
                gct[i * 3 + 2] = b;

                int packed = (r << 16) | (g << 8) | b;
                if (!exactPaletteLookup.ContainsKey(packed))
                {
                    exactPaletteLookup[packed] = (byte)i;
                }
            }

            return new GifQuantizer(gct, palR, palG, palB, paletteCount, isExactPalette: false, exactLookup: exactPaletteLookup);
        }

        /// <summary>
        /// RGB 色をグローバルパレットのインデックス（0..ActiveColorCount-1）へ変換する。
        /// 透過インデックス 255 を返すことはない。
        /// 非 exact パスでもパレット完全一致辞書を先に照会し、RGB555 バケット丸めによる近接パレット色の潰れを防ぐ。
        /// </summary>
        public byte MapColor(byte r, byte g, byte b)
        {
            int packed = (r << 16) | (g << 8) | b;
            if (_exactLookup != null && _exactLookup.TryGetValue(packed, out byte exactIdx))
            {
                return exactIdx;
            }

            if (IsExactPalette)
            {
                return FindNearestPaletteIndex(r, g, b);
            }

            int key = ((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3);
            byte cached = _rgb555Cache[key];
            if (cached != TransparentIndex)
            {
                return cached;
            }

            byte centerR = (byte)(((r >> 3) << 3) | 4);
            byte centerG = (byte)(((g >> 3) << 3) | 4);
            byte centerB = (byte)(((b >> 3) << 3) | 4);
            byte nearest = FindNearestPaletteIndex(centerR, centerG, centerB);
            _rgb555Cache[key] = nearest;
            return nearest;
        }

        /// <summary>
        /// RGB24 フレーム（左上原点）をパレットインデックス配列（左上原点）へ量子化する。
        /// </summary>
        public void QuantizeFrame(byte[] rgb24, int width, int height, byte[] destIndices, bool useOrderedDither = false)
        {
            if (rgb24 == null) throw new ArgumentNullException(nameof(rgb24));
            if (destIndices == null) throw new ArgumentNullException(nameof(destIndices));
            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(
                    width <= 0 ? nameof(width) : nameof(height),
                    "Frame dimensions must be positive.");
            }

            int pixelCount = checked(width * height);
            int expectedRgbBytes = checked(pixelCount * 3);
            if (rgb24.Length != expectedRgbBytes)
            {
                throw new ArgumentException($"Expected RGB24 length {expectedRgbBytes}, got {rgb24.Length}.", nameof(rgb24));
            }

            if (destIndices.Length < pixelCount)
            {
                throw new ArgumentException($"Destination buffer too small (expected >= {pixelCount}).", nameof(destIndices));
            }

            if (!useOrderedDither)
            {
                for (int i = 0, src = 0; i < pixelCount; i++, src += 3)
                {
                    destIndices[i] = MapColor(rgb24[src], rgb24[src + 1], rgb24[src + 2]);
                }

                return;
            }

            for (int y = 0; y < height; y++)
            {
                int rowOffset = y * width;
                int bayerRow = (y & 3) << 2;
                for (int x = 0; x < width; x++)
                {
                    int idx = rowOffset + x;
                    int src = idx * 3;
                    float offset = Bayer4x4[bayerRow | (x & 3)] - 7.5f;

                    byte r = ClampToByte(Math.Round(rgb24[src] + offset));
                    byte g = ClampToByte(Math.Round(rgb24[src + 1] + offset));
                    byte b = ClampToByte(Math.Round(rgb24[src + 2] + offset));
                    destIndices[idx] = MapColor(r, g, b);
                }
            }
        }

        private byte FindNearestPaletteIndex(byte r, byte g, byte b)
        {
            int bestIdx = 0;
            int bestDistSq = int.MaxValue;
            int count = ActiveColorCount;

            for (int i = 0; i < count; i++)
            {
                int dr = r - _paletteR[i];
                int dg = g - _paletteG[i];
                int db = b - _paletteB[i];
                int distSq = dr * dr + dg * dg + db * db;
                if (distSq < bestDistSq)
                {
                    bestDistSq = distSq;
                    bestIdx = i;
                    if (distSq == 0)
                    {
                        break;
                    }
                }
            }

            return (byte)bestIdx;
        }

        private static void AccumulateFrame(Dictionary<int, int> histogram, byte[] rgb24, int width, int height, int stride)
        {
            for (int y = 0; y < height; y += stride)
            {
                int rowBase = y * width * 3;
                for (int x = 0; x < width; x += stride)
                {
                    int src = rowBase + x * 3;
                    int packed = (rgb24[src] << 16) | (rgb24[src + 1] << 8) | rgb24[src + 2];
                    if (histogram.TryGetValue(packed, out int count))
                    {
                        histogram[packed] = count + 1;
                    }
                    else
                    {
                        histogram[packed] = 1;
                    }
                }
            }
        }

        private static ColorBucket CreateBucket(ColorWeightEntry[] entries, int start, int length)
        {
            int minR = 255, maxR = 0;
            int minG = 255, maxG = 0;
            int minB = 255, maxB = 0;
            long totalWeight = 0;

            int end = start + length;
            for (int i = start; i < end; i++)
            {
                ColorWeightEntry e = entries[i];
                if (e.R < minR) minR = e.R;
                if (e.R > maxR) maxR = e.R;
                if (e.G < minG) minG = e.G;
                if (e.G > maxG) maxG = e.G;
                if (e.B < minB) minB = e.B;
                if (e.B > maxB) maxB = e.B;
                totalWeight += e.Weight;
            }

            int rRange = maxR - minR;
            int gRange = maxG - minG;
            int bRange = maxB - minB;

            int largestRange = rRange;
            int largestChannel = 0;
            if (gRange > largestRange)
            {
                largestRange = gRange;
                largestChannel = 1;
            }

            if (bRange > largestRange)
            {
                largestRange = bRange;
                largestChannel = 2;
            }

            return new ColorBucket
            {
                Start = start,
                Length = length,
                TotalWeight = totalWeight,
                LargestRange = largestRange,
                LargestChannel = largestChannel
            };
        }

        private static byte ClampToByte(double value)
        {
            if (value <= 0.0) return 0;
            if (value >= 255.0) return 255;
            return (byte)value;
        }
    }
}
