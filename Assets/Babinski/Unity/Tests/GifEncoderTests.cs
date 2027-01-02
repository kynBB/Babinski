using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using Babinski.Unity.Editor.Gif;
using NUnit.Framework;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// 純 C# GIF89a エンコーダ（量子化・LZW 圧縮・差分クロップ透過・コンテナ構造・Round-trip 復元）の EditMode テスト。
    /// </summary>
    public sealed class GifEncoderTests
    {
        [Test]
        public void GifWriter_MinimalTwoFrameGif_WritesValidGif89aHeaderNetscapeLoopAndTrailer()
        {
            byte[] frame0 = CreateSolidRgb24(2, 2, 255, 0, 0);
            byte[] frame1 = CreateSolidRgb24(2, 2, 0, 0, 255);

            byte[] gif;
            GifEncodeResult result;
            using (MemoryStream ms = new MemoryStream())
            {
                result = GifWriter.EncodeToStream(ms, 2, 2, 25, new[] { frame0, frame1 });
                gif = ms.ToArray();
            }

            Assert.AreEqual(2, result.Width);
            Assert.AreEqual(2, result.Height);
            Assert.AreEqual(25, result.Fps);
            Assert.AreEqual(2, result.FrameCount);
            Assert.AreEqual(2, result.PaletteColorCount);
            Assert.AreEqual(gif.Length, result.FileSizeBytes);

            Assert.Greater(gif.Length, 6 + 7 + 768 + 19 + 1);
            Assert.AreEqual("GIF89a", Encoding.ASCII.GetString(gif, 0, 6));
            Assert.AreEqual(0x3B, gif[gif.Length - 1]);

            // Logical Screen Descriptor: 2x2, GCT=1 (256 colors)
            Assert.AreEqual(2, ReadUInt16LE(gif, 6));
            Assert.AreEqual(2, ReadUInt16LE(gif, 8));
            Assert.AreEqual(0xF7, gif[10]);

            // Netscape 2.0 Application Extension (GCT 直後)
            int extOffset = 13 + 768;
            Assert.AreEqual(0x21, gif[extOffset]);
            Assert.AreEqual(0xFF, gif[extOffset + 1]);
            Assert.AreEqual(0x0B, gif[extOffset + 2]);
            Assert.AreEqual("NETSCAPE2.0", Encoding.ASCII.GetString(gif, extOffset + 3, 11));
            Assert.AreEqual(0x03, gif[extOffset + 14]);
            Assert.AreEqual(0x01, gif[extOffset + 15]);
            Assert.AreEqual(0x00, ReadUInt16LE(gif, extOffset + 16)); // infinite loop
            Assert.AreEqual(0x00, gif[extOffset + 18]);
        }

        [Test]
        public void GifLzwEncoder_RoundTrip_SolidGradientAndRandomNoiseWithDictionaryResets()
        {
            GifLzwEncoder encoder = new GifLzwEncoder();

            // (a) 1 pixel
            AssertLzwRoundTrip(encoder, new byte[] { 42 }, expectDictionaryReset: false);

            // (b) solid 64x64
            byte[] solid = new byte[64 * 64];
            for (int i = 0; i < solid.Length; i++) solid[i] = 7;
            AssertLzwRoundTrip(encoder, solid, expectDictionaryReset: false);

            // (c) multi-ramp gradient
            byte[] gradient = new byte[128 * 64];
            for (int i = 0; i < gradient.Length; i++)
            {
                gradient[i] = (byte)((i * 3 + (i / 128) * 11) % 255);
            }
            AssertLzwRoundTrip(encoder, gradient, expectDictionaryReset: false);

            // (d) large pseudo-random buffer forcing multiple 4096-code Clear resets
            byte[] noise = new byte[40000];
            System.Random rng = new System.Random(104104);
            for (int i = 0; i < noise.Length; i++)
            {
                noise[i] = (byte)rng.Next(0, 255);
            }
            AssertLzwRoundTrip(encoder, noise, expectDictionaryReset: true);
        }

        [Test]
        public void GifQuantizer_ExactUpTo255Colors_ZeroErrorIncludingCloseRgb555Neighbors()
        {
            const int width = 16;
            const int height = 16; // 256 px -> 255 unique colors (last repeated)
            byte[] frame = new byte[width * height * 3];

            for (int i = 0; i < width * height; i++)
            {
                int colorId = Math.Min(i, 254);
                byte r;
                byte g;
                byte b;
                if (colorId == 0) { r = 10; g = 0; b = 0; }
                else if (colorId == 1) { r = 11; g = 0; b = 0; } // same RGB555 bucket as (10,0,0)!
                else if (colorId == 2) { r = 10; g = 1; b = 0; }
                else
                {
                    r = (byte)((colorId * 37) & 0xFF);
                    g = (byte)((colorId * 73) & 0xFF);
                    b = (byte)((colorId * 19) & 0xFF);
                }

                frame[i * 3] = r;
                frame[i * 3 + 1] = g;
                frame[i * 3 + 2] = b;
            }

            GifQuantizer quantizer = GifQuantizer.BuildGlobalPalette(new[] { frame }, width, height);
            Assert.IsTrue(quantizer.IsExactPalette);
            Assert.LessOrEqual(quantizer.ActiveColorCount, GifQuantizer.MaxColorCount);

            byte[] indices = new byte[width * height];
            quantizer.QuantizeFrame(frame, width, height, indices, useOrderedDither: false);

            for (int i = 0; i < width * height; i++)
            {
                byte idx = indices[i];
                Assert.Less(idx, GifQuantizer.TransparentIndex, "Quantized color must never use reserved transparent index 255.");
                Assert.AreEqual(frame[i * 3], quantizer.GlobalColorTable[idx * 3], $"R mismatch at px {i}");
                Assert.AreEqual(frame[i * 3 + 1], quantizer.GlobalColorTable[idx * 3 + 1], $"G mismatch at px {i}");
                Assert.AreEqual(frame[i * 3 + 2], quantizer.GlobalColorTable[idx * 3 + 2], $"B mismatch at px {i}");
            }
        }

        [Test]
        public void GifQuantizer_Over1000Colors_ProducesAtMost255ActiveColorsPlusTransparent()
        {
            const int width = 64;
            const int height = 32; // 2048 unique RGB colors
            byte[] frame = new byte[width * height * 3];

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    int src = (y * width + x) * 3;
                    frame[src] = (byte)(x * 4);
                    frame[src + 1] = (byte)(y * 8);
                    frame[src + 2] = (byte)((x * 3 + y * 5) & 0xFF);
                }
            }

            GifQuantizer quantizer = GifQuantizer.BuildGlobalPalette(new[] { frame }, width, height);
            Assert.IsFalse(quantizer.IsExactPalette);
            Assert.LessOrEqual(quantizer.ActiveColorCount, GifQuantizer.MaxColorCount);
            Assert.AreEqual(GifQuantizer.PaletteTableByteLength, quantizer.GlobalColorTable.Length);

            byte[] indices = new byte[width * height];
            quantizer.QuantizeFrame(frame, width, height, indices, useOrderedDither: false);
            for (int i = 0; i < indices.Length; i++)
            {
                Assert.Less(indices[i], quantizer.ActiveColorCount);
            }
        }

        [Test]
        public void GifQuantizer_NonExact256Grayscale_PreservesExactPaletteHitsWithoutRgb555Collapse()
        {
            const int width = 16;
            const int height = 16; // 256 unique grayscale levels (0..255)
            byte[] frame = new byte[width * height * 3];
            for (int i = 0; i < 256; i++)
            {
                byte v = (byte)i;
                frame[i * 3] = v;
                frame[i * 3 + 1] = v;
                frame[i * 3 + 2] = v;
            }

            GifQuantizer quantizer = GifQuantizer.BuildGlobalPalette(new[] { frame }, width, height);
            Assert.IsFalse(quantizer.IsExactPalette);
            Assert.AreEqual(GifQuantizer.MaxColorCount, quantizer.ActiveColorCount);

            byte[] gct = quantizer.GlobalColorTable;
            for (int i = 0; i < quantizer.ActiveColorCount; i++)
            {
                byte pr = gct[i * 3];
                byte pg = gct[i * 3 + 1];
                byte pb = gct[i * 3 + 2];
                byte mapped = quantizer.MapColor(pr, pg, pb);
                Assert.AreEqual(pr, gct[mapped * 3], $"R collapsed for palette index {i}");
                Assert.AreEqual(pg, gct[mapped * 3 + 1], $"G collapsed for palette index {i}");
                Assert.AreEqual(pb, gct[mapped * 3 + 2], $"B collapsed for palette index {i}");
            }
        }

        [Test]
        public void GifWriter_ComputeDiffRectAndPatch_IdenticalAndLocalizedChangeFrames()
        {
            const int width = 8;
            const int height = 6;
            byte[] prev = new byte[width * height];
            byte[] curr = new byte[width * height];
            for (int i = 0; i < prev.Length; i++)
            {
                prev[i] = 3;
                curr[i] = 3;
            }

            // Identical frames -> 1x1 transparent dummy rect
            GifDiffRect sameRect = GifWriter.ComputeDiffRect(prev, curr, width, height);
            Assert.IsFalse(sameRect.HasChanges);
            Assert.AreEqual(0, sameRect.Left);
            Assert.AreEqual(0, sameRect.Top);
            Assert.AreEqual(1, sameRect.Width);
            Assert.AreEqual(1, sameRect.Height);

            byte[] dummyPatch = new byte[1];
            GifWriter.BuildDiffPatch(prev, curr, width, sameRect, dummyPatch);
            Assert.AreEqual(GifQuantizer.TransparentIndex, dummyPatch[0]);

            // Localized changes at (2, 1) and (5, 4)
            curr[1 * width + 2] = 9;
            curr[4 * width + 5] = 12;

            GifDiffRect diffRect = GifWriter.ComputeDiffRect(prev, curr, width, height);
            Assert.IsTrue(diffRect.HasChanges);
            Assert.AreEqual(2, diffRect.Left);
            Assert.AreEqual(1, diffRect.Top);
            Assert.AreEqual(4, diffRect.Width); // x: 2..5
            Assert.AreEqual(4, diffRect.Height); // y: 1..4

            byte[] patch = new byte[diffRect.Width * diffRect.Height];
            GifWriter.BuildDiffPatch(prev, curr, width, diffRect, patch);

            Assert.AreEqual(9, patch[0]); // (2, 1)
            Assert.AreEqual(12, patch[patch.Length - 1]); // (5, 4)
            for (int i = 1; i < patch.Length - 1; i++)
            {
                Assert.AreEqual(GifQuantizer.TransparentIndex, patch[i], $"Unchanged pixel at patch[{i}] must be transparent.");
            }
        }

        [Test]
        public void GifWriter_ComputeFrameDelaysCentiseconds_ExactFor25And20AndAccumulatesExactOneSecondFor30Fps()
        {
            int[] d25 = GifWriter.ComputeFrameDelaysCentiseconds(75, 25);
            Assert.AreEqual(75, d25.Length);
            for (int i = 0; i < d25.Length; i++) Assert.AreEqual(4, d25[i]);

            int[] d20 = GifWriter.ComputeFrameDelaysCentiseconds(40, 20);
            Assert.AreEqual(40, d20.Length);
            for (int i = 0; i < d20.Length; i++) Assert.AreEqual(5, d20[i]);

            int[] d30 = GifWriter.ComputeFrameDelaysCentiseconds(30, 30);
            Assert.AreEqual(30, d30.Length);
            int sum30 = 0;
            for (int i = 0; i < d30.Length; i++)
            {
                Assert.IsTrue(d30[i] == 3 || d30[i] == 4);
                sum30 += d30[i];
            }
            Assert.AreEqual(100, sum30);
        }

        [Test]
        public void GifWriter_FullTwoFrameCompositeRoundTrip_MatchesExpectedTopDownPixelsAfterVerticalFlip()
        {
            const int width = 4;
            const int height = 4;

            // Unity ReadPixels layout: bottom-up (y=0 is bottom row, y=3 is top row)
            Color32 red = new Color32(255, 0, 0, 255);
            Color32 blue = new Color32(0, 0, 255, 255);
            Color32 green = new Color32(0, 255, 0, 255);

            Color32[] src0 = new Color32[width * height];
            Color32[] src1 = new Color32[width * height];
            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    // Top row in Unity (y=3) is red; lower rows are blue
                    Color32 c = y == 3 ? red : blue;
                    src0[y * width + x] = c;
                    src1[y * width + x] = c;
                }
            }

            // Frame 1 changes one pixel at Unity (x=1, y=0) [bottom row] -> GIF top-down (x=1, y=3)
            src1[0 * width + 1] = green;

            byte[] f0 = GifWriter.FlipVerticalRgba32ToRgb24(src0, width, height);
            byte[] f1 = GifWriter.FlipVerticalRgba32ToRgb24(src1, width, height);

            byte[] gif;
            using (MemoryStream ms = new MemoryStream())
            {
                GifWriter.EncodeToStream(ms, width, height, 25, new[] { f0, f1 });
                gif = ms.ToArray();
            }

            List<Color32[]> decodedFrames = DecodeGifCompositeFrames(gif, out int decodedW, out int decodedH);
            Assert.AreEqual(width, decodedW);
            Assert.AreEqual(height, decodedH);
            Assert.AreEqual(2, decodedFrames.Count);

            // Top row (GIF y=0) must be red, bottom rows blue
            for (int x = 0; x < width; x++)
            {
                AssertRgbEqual(red, decodedFrames[0][0 * width + x], $"Frame0 top row x={x}");
                AssertRgbEqual(blue, decodedFrames[0][3 * width + x], $"Frame0 bottom row x={x}");
            }

            // Frame 1 must preserve red top row and have green strictly at GIF (x=1, y=3)
            for (int x = 0; x < width; x++)
            {
                AssertRgbEqual(red, decodedFrames[1][0 * width + x], $"Frame1 top row x={x}");
            }

            AssertRgbEqual(green, decodedFrames[1][3 * width + 1], "Frame1 changed bottom pixel");
            AssertRgbEqual(blue, decodedFrames[1][3 * width + 0], "Frame1 unchanged bottom pixel");
        }

        private static void AssertLzwRoundTrip(GifLzwEncoder encoder, byte[] input, bool expectDictionaryReset)
        {
            byte[] encoded;
            using (MemoryStream ms = new MemoryStream())
            {
                encoder.Encode(ms, input, 0, input.Length);
                encoded = ms.ToArray();
            }

            Assert.GreaterOrEqual(encoded.Length, 3);
            Assert.AreEqual(GifLzwEncoder.MinCodeSize, encoded[0]);
            Assert.AreEqual(0x00, encoded[encoded.Length - 1], "LZW stream must end with 0x00 block terminator.");

            byte[] decoded = DecodeGifLzw(encoded, 0, out int endOffset, out int clearResetCount);
            Assert.AreEqual(encoded.Length, endOffset);
            Assert.AreEqual(input, decoded);

            if (expectDictionaryReset)
            {
                Assert.Greater(clearResetCount, 0, "Expected at least one mid-stream ClearCode reset for large random input.");
            }
        }

        private static byte[] CreateSolidRgb24(int width, int height, byte r, byte g, byte b)
        {
            byte[] data = new byte[width * height * 3];
            for (int i = 0; i < data.Length; i += 3)
            {
                data[i] = r;
                data[i + 1] = g;
                data[i + 2] = b;
            }
            return data;
        }

        private static int ReadUInt16LE(byte[] data, int offset)
        {
            return data[offset] | (data[offset + 1] << 8);
        }

        private static void AssertRgbEqual(Color32 expected, Color32 actual, string label)
        {
            Assert.AreEqual(expected.r, actual.r, $"R mismatch: {label}");
            Assert.AreEqual(expected.g, actual.g, $"G mismatch: {label}");
            Assert.AreEqual(expected.b, actual.b, $"B mismatch: {label}");
        }

        private static List<Color32[]> DecodeGifCompositeFrames(byte[] gif, out int width, out int height)
        {
            Assert.AreEqual("GIF89a", Encoding.ASCII.GetString(gif, 0, 6));
            width = ReadUInt16LE(gif, 6);
            height = ReadUInt16LE(gif, 8);
            byte packed = gif[10];
            bool hasGct = (packed & 0x80) != 0;
            Assert.IsTrue(hasGct);
            int gctSize = 1 << ((packed & 0x07) + 1);

            int pos = 13;
            byte[] gct = new byte[gctSize * 3];
            Buffer.BlockCopy(gif, pos, gct, 0, gct.Length);
            pos += gct.Length;

            Color32[] canvas = new Color32[width * height];
            List<Color32[]> frames = new List<Color32[]>();
            bool useTransparent = false;
            byte transparentIdx = 0;

            while (pos < gif.Length)
            {
                byte introducer = gif[pos++];
                if (introducer == 0x3B)
                {
                    break;
                }

                if (introducer == 0x21)
                {
                    byte label = gif[pos++];
                    if (label == 0xF9)
                    {
                        byte blockSize = gif[pos++];
                        Assert.AreEqual(4, blockSize);
                        byte gcePacked = gif[pos++];
                        int disposal = (gcePacked >> 2) & 0x07;
                        Assert.AreEqual(1, disposal);
                        useTransparent = (gcePacked & 0x01) != 0;
                        pos += 2; // delay
                        transparentIdx = gif[pos++];
                        Assert.AreEqual(0x00, gif[pos++]);
                    }
                    else
                    {
                        while (true)
                        {
                            int subLen = gif[pos++];
                            if (subLen == 0) break;
                            pos += subLen;
                        }
                    }
                }
                else if (introducer == 0x2C)
                {
                    int left = ReadUInt16LE(gif, pos);
                    int top = ReadUInt16LE(gif, pos + 2);
                    int rectW = ReadUInt16LE(gif, pos + 4);
                    int rectH = ReadUInt16LE(gif, pos + 6);
                    byte imgPacked = gif[pos + 8];
                    Assert.AreEqual(0x00, imgPacked);
                    pos += 9;

                    byte[] indices = DecodeGifLzw(gif, pos, out int nextPos, out _);
                    pos = nextPos;
                    Assert.AreEqual(rectW * rectH, indices.Length);

                    int src = 0;
                    for (int y = 0; y < rectH; y++)
                    {
                        for (int x = 0; x < rectW; x++)
                        {
                            byte idx = indices[src++];
                            if (useTransparent && idx == transparentIdx)
                            {
                                continue;
                            }

                            int cOff = idx * 3;
                            canvas[(top + y) * width + (left + x)] = new Color32(gct[cOff], gct[cOff + 1], gct[cOff + 2], 255);
                        }
                    }

                    Color32[] snapshot = new Color32[canvas.Length];
                    Array.Copy(canvas, snapshot, canvas.Length);
                    frames.Add(snapshot);
                    useTransparent = false;
                }
                else
                {
                    Assert.Fail($"Unexpected GIF block introducer 0x{introducer:X2} at offset {pos - 1}.");
                }
            }

            return frames;
        }

        private static byte[] DecodeGifLzw(byte[] data, int startOffset, out int endOffset, out int midStreamClearCount)
        {
            int pos = startOffset;
            int minCodeSize = data[pos++];
            int clearCode = 1 << minCodeSize;
            int eoiCode = clearCode + 1;

            List<byte> compressed = new List<byte>();
            while (true)
            {
                int blockLen = data[pos++];
                if (blockLen == 0)
                {
                    break;
                }

                Assert.GreaterOrEqual(blockLen, 1);
                Assert.LessOrEqual(blockLen, 255);
                for (int i = 0; i < blockLen; i++)
                {
                    compressed.Add(data[pos++]);
                }
            }

            endOffset = pos;

            List<byte[]> dictionary = new List<byte[]>(4096);
            ResetDecoderDictionary(dictionary, clearCode);
            int codeSize = minCodeSize + 1;

            int bitPos = 0;
            int totalBits = compressed.Count * 8;
            List<byte> output = new List<byte>();
            byte[] prevEntry = null;
            bool sawInitialClear = false;
            midStreamClearCount = 0;

            while (bitPos + codeSize <= totalBits)
            {
                int code = ReadBits(compressed, ref bitPos, codeSize);
                if (code == clearCode)
                {
                    if (sawInitialClear)
                    {
                        midStreamClearCount++;
                    }
                    sawInitialClear = true;
                    ResetDecoderDictionary(dictionary, clearCode);
                    codeSize = minCodeSize + 1;
                    prevEntry = null;
                    continue;
                }

                if (code == eoiCode)
                {
                    break;
                }

                byte[] entry;
                if (code < dictionary.Count)
                {
                    entry = dictionary[code];
                }
                else if (code == dictionary.Count && prevEntry != null)
                {
                    entry = new byte[prevEntry.Length + 1];
                    Buffer.BlockCopy(prevEntry, 0, entry, 0, prevEntry.Length);
                    entry[prevEntry.Length] = prevEntry[0];
                }
                else
                {
                    throw new InvalidDataException($"Invalid LZW code {code} (dictCount={dictionary.Count}, codeSize={codeSize}).");
                }

                output.AddRange(entry);

                if (prevEntry != null && dictionary.Count < 4096)
                {
                    byte[] newEntry = new byte[prevEntry.Length + 1];
                    Buffer.BlockCopy(prevEntry, 0, newEntry, 0, prevEntry.Length);
                    newEntry[prevEntry.Length] = entry[0];
                    dictionary.Add(newEntry);

                    if (dictionary.Count == (1 << codeSize) && codeSize < 12)
                    {
                        codeSize++;
                    }
                }

                prevEntry = entry;
            }

            return output.ToArray();
        }

        private static void ResetDecoderDictionary(List<byte[]> dictionary, int clearCode)
        {
            dictionary.Clear();
            for (int i = 0; i < clearCode; i++)
            {
                dictionary.Add(new[] { (byte)i });
            }
            dictionary.Add(Array.Empty<byte>()); // Clear
            dictionary.Add(Array.Empty<byte>()); // EOI
        }

        private static int ReadBits(List<byte> bytes, ref int bitPos, int count)
        {
            int value = 0;
            for (int i = 0; i < count; i++)
            {
                int byteIdx = bitPos >> 3;
                int bitIdx = bitPos & 7;
                int bit = (bytes[byteIdx] >> bitIdx) & 1;
                value |= bit << i;
                bitPos++;
            }
            return value;
        }
    }
}
