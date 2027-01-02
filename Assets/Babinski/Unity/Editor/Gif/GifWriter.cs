using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text;
using Unity.Collections;
using UnityEngine;

namespace Babinski.Unity.Editor.Gif
{
    /// <summary>
    /// 前フレームからの変化領域バウンディングボックス。
    /// </summary>
    public readonly struct GifDiffRect
    {
        public readonly int Left;
        public readonly int Top;
        public readonly int Width;
        public readonly int Height;
        public readonly bool HasChanges;

        public GifDiffRect(int left, int top, int width, int height, bool hasChanges)
        {
            Left = left;
            Top = top;
            Width = width;
            Height = height;
            HasChanges = hasChanges;
        }
    }

    /// <summary>
    /// GIF エンコード処理の結果メトリクス。
    /// </summary>
    public struct GifEncodeResult
    {
        public int Width;
        public int Height;
        public int Fps;
        public int FrameCount;
        public int PaletteColorCount;
        public long FileSizeBytes;
        public long EncodeMilliseconds;
    }

    /// <summary>
    /// 純 C# 製アニメーション GIF89a ライター。
    /// グローバル 256 色パレット（透過インデックス 255）、Netscape 2.0 無限ループ拡張、
    /// フレーム間差分クロップ矩形＋非変更ピクセル透過最適化（Disposal=1）を備える。
    /// </summary>
    public static class GifWriter
    {
        private static readonly byte[] HeaderBytes = Encoding.ASCII.GetBytes("GIF89a");
        private static readonly byte[] NetscapeExtensionBytes =
        {
            0x21, 0xFF, 0x0B,
            (byte)'N', (byte)'E', (byte)'T', (byte)'S', (byte)'C', (byte)'A', (byte)'P', (byte)'E', (byte)'2', (byte)'.', (byte)'0',
            0x03, 0x01, 0x00, 0x00, 0x00
        };

        /// <summary>
        /// 累積誤差拡散（1/100 秒単位）で各フレームの GIF Delay Time 配列を算出する。
        /// 25fps は全フレーム 4（40ms）、20fps は全フレーム 5（50ms）、30fps は 30 フレーム合計 100（1.00s）になる。
        /// </summary>
        public static int[] ComputeFrameDelaysCentiseconds(int frameCount, int fps)
        {
            if (frameCount <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(frameCount), "Frame count must be positive.");
            }

            if (fps <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(fps), "FPS must be positive.");
            }

            int[] delays = new int[frameCount];
            for (int i = 0; i < frameCount; i++)
            {
                int prevCs = (int)Math.Round(i * 100.0 / fps);
                int nextCs = (int)Math.Round((i + 1) * 100.0 / fps);
                delays[i] = Math.Max(2, nextCs - prevCs);
            }

            return delays;
        }

        /// <summary>
        /// 前フレームと現フレームのインデックス配列から、変化ピクセルを囲む最小矩形を返す。
        /// 全ピクセル一致時は (0, 0, 1, 1, HasChanges=false) を返す。
        /// </summary>
        public static GifDiffRect ComputeDiffRect(byte[] prevIndices, byte[] currIndices, int width, int height)
        {
            if (prevIndices == null) throw new ArgumentNullException(nameof(prevIndices));
            if (currIndices == null) throw new ArgumentNullException(nameof(currIndices));
            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(
                    width <= 0 ? nameof(width) : nameof(height),
                    "Frame dimensions must be positive.");
            }

            int pixelCount = checked(width * height);
            if (prevIndices.Length < pixelCount || currIndices.Length < pixelCount)
            {
                throw new ArgumentException("Index buffers are smaller than width * height.");
            }

            int minX = width;
            int minY = height;
            int maxX = -1;
            int maxY = -1;

            for (int y = 0; y < height; y++)
            {
                int row = y * width;
                for (int x = 0; x < width; x++)
                {
                    int idx = row + x;
                    if (currIndices[idx] != prevIndices[idx])
                    {
                        if (x < minX) minX = x;
                        if (x > maxX) maxX = x;
                        if (y < minY) minY = y;
                        if (y > maxY) maxY = y;
                    }
                }
            }

            if (maxX < minX || maxY < minY)
            {
                return new GifDiffRect(0, 0, 1, 1, hasChanges: false);
            }

            return new GifDiffRect(minX, minY, maxX - minX + 1, maxY - minY + 1, hasChanges: true);
        }

        /// <summary>
        /// 差分矩形内のインデックスパッチを構築する。前フレームと同一ピクセルは透過インデックス 255 へ置換する。
        /// </summary>
        public static void BuildDiffPatch(
            byte[] prevIndices,
            byte[] currIndices,
            int frameWidth,
            in GifDiffRect rect,
            byte[] patchBuffer)
        {
            if (prevIndices == null) throw new ArgumentNullException(nameof(prevIndices));
            if (currIndices == null) throw new ArgumentNullException(nameof(currIndices));
            if (patchBuffer == null) throw new ArgumentNullException(nameof(patchBuffer));

            if (!rect.HasChanges)
            {
                if (patchBuffer.Length < 1)
                {
                    throw new ArgumentException("Patch buffer must hold at least 1 byte.", nameof(patchBuffer));
                }

                patchBuffer[0] = GifQuantizer.TransparentIndex;
                return;
            }

            int patchLen = checked(rect.Width * rect.Height);
            if (patchBuffer.Length < patchLen)
            {
                throw new ArgumentException($"Patch buffer too small (expected >= {patchLen}).", nameof(patchBuffer));
            }

            int dst = 0;
            int endY = rect.Top + rect.Height;
            for (int y = rect.Top; y < endY; y++)
            {
                int src = y * frameWidth + rect.Left;
                for (int x = 0; x < rect.Width; x++)
                {
                    byte curr = currIndices[src];
                    patchBuffer[dst++] = curr == prevIndices[src] ? GifQuantizer.TransparentIndex : curr;
                    src++;
                }
            }
        }

        /// <summary>
        /// Unity ReadPixels 由来（左下原点 RGBA32）の画素配列を GIF ラスタ順（左上原点 RGB24）へ上下反転コピーする。
        /// </summary>
        public static byte[] FlipVerticalRgba32ToRgb24(Color32[] pixels, int width, int height)
        {
            if (pixels == null) throw new ArgumentNullException(nameof(pixels));
            int pixelCount = checked(width * height);
            if (pixels.Length < pixelCount)
            {
                throw new ArgumentException($"Pixel array too small (expected >= {pixelCount}).", nameof(pixels));
            }

            byte[] rgb24 = new byte[checked(pixelCount * 3)];
            for (int dstY = 0; dstY < height; dstY++)
            {
                int srcRow = (height - 1 - dstY) * width;
                int dst = dstY * width * 3;
                for (int x = 0; x < width; x++)
                {
                    Color32 c = pixels[srcRow + x];
                    rgb24[dst++] = c.r;
                    rgb24[dst++] = c.g;
                    rgb24[dst++] = c.b;
                }
            }

            return rgb24;
        }

        /// <summary>
        /// Texture2D.GetRawTextureData&lt;Color32&gt;()（左下原点 RGBA32）を GIF ラスタ順（左上原点 RGB24）へ上下反転コピーする。
        /// </summary>
        public static void CopyFlipVerticalRgba32ToRgb24(NativeArray<Color32> pixels, int width, int height, byte[] destRgb24)
        {
            if (destRgb24 == null) throw new ArgumentNullException(nameof(destRgb24));
            int pixelCount = checked(width * height);
            int expectedBytes = checked(pixelCount * 3);
            if (!pixels.IsCreated || pixels.Length < pixelCount)
            {
                throw new ArgumentException($"NativeArray too small (expected >= {pixelCount}).", nameof(pixels));
            }

            if (destRgb24.Length != expectedBytes)
            {
                throw new ArgumentException($"Destination RGB24 length mismatch (expected {expectedBytes}).", nameof(destRgb24));
            }

            for (int dstY = 0; dstY < height; dstY++)
            {
                int srcRow = (height - 1 - dstY) * width;
                int dst = dstY * width * 3;
                for (int x = 0; x < width; x++)
                {
                    Color32 c = pixels[srcRow + x];
                    destRgb24[dst++] = c.r;
                    destRgb24[dst++] = c.g;
                    destRgb24[dst++] = c.b;
                }
            }
        }

        /// <summary>
        /// RGB24 フレーム群（左上原点）をアニメーション GIF89a としてストリームへ書き出す。
        /// </summary>
        public static GifEncodeResult EncodeToStream(
            Stream output,
            int width,
            int height,
            int fps,
            IReadOnlyList<byte[]> rgb24Frames,
            bool useOrderedDither = false)
        {
            if (output == null) throw new ArgumentNullException(nameof(output));
            if (width <= 0 || width > ushort.MaxValue)
            {
                throw new ArgumentOutOfRangeException(nameof(width), "GIF width must be in 1..65535.");
            }

            if (height <= 0 || height > ushort.MaxValue)
            {
                throw new ArgumentOutOfRangeException(nameof(height), "GIF height must be in 1..65535.");
            }

            if (fps <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(fps), "GIF FPS must be positive.");
            }

            if (rgb24Frames == null || rgb24Frames.Count == 0)
            {
                throw new ArgumentException("At least one RGB24 frame is required.", nameof(rgb24Frames));
            }

            Stopwatch sw = Stopwatch.StartNew();
            long startPos = output.CanSeek ? output.Position : 0;

            GifQuantizer quantizer = GifQuantizer.BuildGlobalPalette(rgb24Frames, width, height);
            int[] delays = ComputeFrameDelaysCentiseconds(rgb24Frames.Count, fps);

            // Header
            output.Write(HeaderBytes, 0, HeaderBytes.Length);

            // Logical Screen Descriptor
            WriteUInt16LE(output, (ushort)width);
            WriteUInt16LE(output, (ushort)height);
            output.WriteByte(0xF7); // GCT Flag=1, ColorRes=7 (8bit), Sort=0, GCT Size=7 (256 colors)
            output.WriteByte(0x00); // Background Color Index
            output.WriteByte(0x00); // Pixel Aspect Ratio

            // Global Color Table (256 * 3 = 768 bytes)
            output.Write(quantizer.GlobalColorTable, 0, GifQuantizer.PaletteTableByteLength);

            // Netscape 2.0 Application Extension (infinite loop)
            output.Write(NetscapeExtensionBytes, 0, NetscapeExtensionBytes.Length);

            int pixelCount = checked(width * height);
            byte[] prevIndices = new byte[pixelCount];
            byte[] currIndices = new byte[pixelCount];
            byte[] patchBuffer = new byte[pixelCount];
            GifLzwEncoder lzw = new GifLzwEncoder();

            for (int f = 0; f < rgb24Frames.Count; f++)
            {
                quantizer.QuantizeFrame(rgb24Frames[f], width, height, currIndices, useOrderedDither);

                int delayCs = Math.Min(delays[f], ushort.MaxValue);
                if (f == 0)
                {
                    WriteGraphicControlExtension(output, delayCs, useTransparency: false);
                    WriteImageDescriptor(output, 0, 0, width, height);
                    lzw.Encode(output, currIndices, 0, pixelCount);
                }
                else
                {
                    GifDiffRect rect = ComputeDiffRect(prevIndices, currIndices, width, height);
                    BuildDiffPatch(prevIndices, currIndices, width, rect, patchBuffer);

                    WriteGraphicControlExtension(output, delayCs, useTransparency: true);
                    WriteImageDescriptor(output, rect.Left, rect.Top, rect.Width, rect.Height);
                    lzw.Encode(output, patchBuffer, 0, rect.Width * rect.Height);
                }

                // prevIndices が常に合成済みキャンバス全体を表すようにスワップ
                byte[] swap = prevIndices;
                prevIndices = currIndices;
                currIndices = swap;
            }

            // Trailer
            output.WriteByte(0x3B);
            output.Flush();
            sw.Stop();

            long writtenBytes = output.CanSeek ? (output.Position - startPos) : 0;
            return new GifEncodeResult
            {
                Width = width,
                Height = height,
                Fps = fps,
                FrameCount = rgb24Frames.Count,
                PaletteColorCount = quantizer.ActiveColorCount,
                FileSizeBytes = writtenBytes,
                EncodeMilliseconds = sw.ElapsedMilliseconds
            };
        }

        /// <summary>
        /// RGB24 フレーム群（左上原点）をアニメーション GIF89a ファイルとして保存する。
        /// </summary>
        public static GifEncodeResult EncodeToFile(
            string filePath,
            int width,
            int height,
            int fps,
            IReadOnlyList<byte[]> rgb24Frames,
            bool useOrderedDither = false)
        {
            if (string.IsNullOrWhiteSpace(filePath))
            {
                throw new ArgumentException("Output GIF file path is empty.", nameof(filePath));
            }

            string fullPath = Path.GetFullPath(filePath);
            string dir = Path.GetDirectoryName(fullPath);
            if (!string.IsNullOrEmpty(dir))
            {
                Directory.CreateDirectory(dir);
            }

            GifEncodeResult result;
            using (FileStream fs = new FileStream(fullPath, FileMode.Create, FileAccess.Write, FileShare.None, bufferSize: 65536))
            {
                result = EncodeToStream(fs, width, height, fps, rgb24Frames, useOrderedDither);
            }

            result.FileSizeBytes = new FileInfo(fullPath).Length;
            return result;
        }

        private static void WriteGraphicControlExtension(Stream output, int delayCentiseconds, bool useTransparency)
        {
            output.WriteByte(0x21); // Extension Introducer
            output.WriteByte(0xF9); // Graphic Control Label
            output.WriteByte(0x04); // Block Size
            output.WriteByte(useTransparency ? (byte)0x05 : (byte)0x04); // Disposal=1 (Do not dispose), Transparent flag
            WriteUInt16LE(output, (ushort)delayCentiseconds);
            output.WriteByte(GifQuantizer.TransparentIndex);
            output.WriteByte(0x00); // Block Terminator
        }

        private static void WriteImageDescriptor(Stream output, int left, int top, int width, int height)
        {
            output.WriteByte(0x2C); // Image Separator
            WriteUInt16LE(output, (ushort)left);
            WriteUInt16LE(output, (ushort)top);
            WriteUInt16LE(output, (ushort)width);
            WriteUInt16LE(output, (ushort)height);
            output.WriteByte(0x00); // Packed: no Local Color Table, not interlaced
        }

        private static void WriteUInt16LE(Stream output, ushort value)
        {
            output.WriteByte((byte)(value & 0xFF));
            output.WriteByte((byte)((value >> 8) & 0xFF));
        }
    }
}
