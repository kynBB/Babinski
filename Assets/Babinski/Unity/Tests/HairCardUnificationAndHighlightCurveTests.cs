using System.Collections.Generic;
using System.Runtime.InteropServices;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Unity.Editor;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// Issue #111（ポニーテール毛束カード統合造形）および
    /// Issue #112（アニメ調ハイライトカスタムカーブ）の EditMode 検証テスト。
    /// </summary>
    public sealed class HairCardUnificationAndHighlightCurveTests
    {
        private const string StrandExpandComputeAssetPath = "Assets/Babinski/Unity/Shaders/StrandExpand.compute";

        [Test]
        public void HairGpuStructs_StridesMatchHlslLayout()
        {
            Assert.AreEqual(GuideNodeGpu.StrideBytes, Marshal.SizeOf<GuideNodeGpu>());
            Assert.AreEqual(32, GuideNodeGpu.StrideBytes);

            Assert.AreEqual(StrandSeedGpu.StrideBytes, Marshal.SizeOf<StrandSeedGpu>());
            Assert.AreEqual(48, StrandSeedGpu.StrideBytes);

            Assert.AreEqual(RibbonPointGpu.StrideBytes, Marshal.SizeOf<RibbonPointGpu>());
            Assert.AreEqual(32, RibbonPointGpu.StrideBytes);

            Assert.AreEqual(BundleSpineNodeGpu.StrideBytes, Marshal.SizeOf<BundleSpineNodeGpu>());
            Assert.AreEqual(32, BundleSpineNodeGpu.StrideBytes);

            // ストランド特性ビットフラグが互いに重複しないこと
            uint[] flags =
            {
                StrandSeedGpu.FlagFlyaway,
                StrandSeedGpu.FlagBangs,
                StrandSeedGpu.FlagShellCard,
                StrandSeedGpu.FlagCoreBridge
            };
            uint union = 0u;
            for (int i = 0; i < flags.Length; i++)
            {
                Assert.AreNotEqual(0u, flags[i]);
                Assert.AreEqual(0u, union & flags[i], $"Bit flag index {i} overlaps previous flags.");
                union |= flags[i];
            }
        }

        [TestCase(1, 2000)]
        [TestCase(2, 8000)]
        [TestCase(16, 2000)]
        [TestCase(16, 8000)]
        [TestCase(16, 12000)]
        public void StrandSeedGenerator_PonytailSeeds_StratifiesRolesAndBridgesTwoNeighborsSafely(int rodCount, int count)
        {
            NativeArray<StrandSeedGpu> seeds = new NativeArray<StrandSeedGpu>(count, Allocator.Temp);
            NativeArray<float3> rootOffsets = new NativeArray<float3>(rodCount, Allocator.Temp);
            try
            {
                for (int r = 0; r < rodCount; r++)
                {
                    float angle = (r / (float)rodCount) * (2.0f * math.PI);
                    rootOffsets[r] = new float3(math.cos(angle) * 0.012f, math.sin(angle) * 0.012f, 0.0f);
                }

                StrandSeedGenerator.GeneratePonytailSeedsSlice(seeds, 0, count, rodCount, rootOffsets, flyawayRatio: 0.045f);

                int shellCount = 0;
                int coreCount = 0;
                int lockCount = 0;
                int flyawayCount = 0;
                HashSet<uint> neighborsOfZero = new HashSet<uint>();

                for (int i = 0; i < count; i++)
                {
                    StrandSeedGpu s = seeds[i];
                    Assert.AreEqual(StrandSeedGpu.RegionPonytail, s.RegionFlag);
                    Assert.Less(s.PrimaryGuideId, (uint)rodCount);
                    Assert.Less(s.SecondaryGuideId, (uint)rodCount);
                    Assert.IsTrue(float.IsFinite(s.LengthScale) && s.LengthScale >= 0.80f && s.LengthScale <= 1.05f);
                    Assert.IsTrue(float.IsFinite(s.WidthScale) && s.WidthScale >= 0.50f && s.WidthScale <= 1.50f);

                    if ((s.StrandFlags & StrandSeedGpu.FlagFlyaway) != 0u) flyawayCount++;
                    else if ((s.StrandFlags & StrandSeedGpu.FlagShellCard) != 0u) shellCount++;
                    else if ((s.StrandFlags & StrandSeedGpu.FlagCoreBridge) != 0u) coreCount++;
                    else lockCount++;

                    if (s.PrimaryGuideId == 0u && s.SecondaryGuideId != 0u)
                    {
                        neighborsOfZero.Add(s.SecondaryGuideId);
                    }
                }

                Assert.Greater(flyawayCount, count / 40);
                Assert.Greater(shellCount, count / 4, "Shell cards should represent ~40% of ponytail strands.");
                Assert.Greater(coreCount, count / 5, "Core bridge cards should represent ~30% of ponytail strands.");
                Assert.Greater(lockCount, count / 5, "Sculpted locks should represent ~30% of ponytail strands.");

                if (rodCount == 1)
                {
                    Assert.AreEqual(0, neighborsOfZero.Count);
                }
                else if (rodCount == 2)
                {
                    Assert.AreEqual(1, neighborsOfZero.Count);
                }
                else
                {
                    Assert.AreEqual(2, neighborsOfZero.Count, "Rod 0 should bridge to exactly 2 distinct nearest neighbors.");
                }
            }
            finally
            {
                rootOffsets.Dispose();
                seeds.Dispose();
            }
        }

        [Test]
        public void StrandExpandController_ComputeBundleSpineZeroGc_TracksCentroidResistsOutlierAndZeroReallocOnVolumeSweep()
        {
            HairProfile profile = HairProfile.Default;
            PonytailState state = new PonytailState(in profile, Allocator.Temp);
            NativeArray<BundleSpineNodeGpu> spineTight = new NativeArray<BundleSpineNodeGpu>(profile.SegmentsPerRod + 1, Allocator.Temp);
            NativeArray<BundleSpineNodeGpu> spineOutlier = new NativeArray<BundleSpineNodeGpu>(profile.SegmentsPerRod + 1, Allocator.Temp);
            NativeArray<BundleSpineNodeGpu> spineFanned = new NativeArray<BundleSpineNodeGpu>(profile.SegmentsPerRod + 1, Allocator.Temp);
            try
            {
                int rods = state.RodCount;
                int nodes = state.NodesPerRod;

                // 1. 密集した縦垂れ束
                for (int r = 0; r < rods; r++)
                {
                    float a = (r / (float)rods) * (2.0f * math.PI);
                    for (int i = 0; i < nodes; i++)
                    {
                        float y = 1.5f - i * 0.02f;
                        state.Positions[state.GetNodeIndex(r, i)] = new float3(math.cos(a) * 0.01f, y, math.sin(a) * 0.01f);
                    }
                }

                Assert.IsTrue(StrandExpandController.ComputeBundleSpineZeroGc(state, spineTight));
                for (int i = 0; i < nodes; i++)
                {
                    Assert.IsTrue(math.all(math.isfinite(spineTight[i].Center)));
                    Assert.IsTrue(math.all(math.isfinite(spineTight[i].Tangent)));
                    Assert.AreEqual(1.0f, math.length(spineTight[i].Tangent), 1e-3f);
                    Assert.Less(math.length(spineTight[i].Center.xz), 0.005f);
                    Assert.Less(spineTight[i].Tangent.y, -0.95f);
                    Assert.GreaterOrEqual(spineTight[i].Radius, 0.008f);
                }

                // 2. 1 本だけ大きく外れ値（+0.50m X）へ飛んでも Huber 重みで中心線が引きずられにくいこと
                int tipIdx = state.GetNodeIndex(0, nodes - 1);
                state.Positions[tipIdx] = new float3(0.50f, 1.5f - (nodes - 1) * 0.02f, 0.0f);
                Assert.IsTrue(StrandExpandController.ComputeBundleSpineZeroGc(state, spineOutlier));
                float naiveMeanX = 0.50f / rods;
                Assert.Less(spineOutlier[nodes - 1].Center.x, naiveMeanX * 0.70f, "Huber weighting must resist a single outlier rod.");

                // 3. 全体を大きく広げたとき Spread が増加すること
                for (int r = 0; r < rods; r++)
                {
                    float a = (r / (float)rods) * (2.0f * math.PI);
                    for (int i = 0; i < nodes; i++)
                    {
                        float y = 1.5f - i * 0.02f;
                        float rad = 0.01f + (i / (float)(nodes - 1)) * 0.12f;
                        state.Positions[state.GetNodeIndex(r, i)] = new float3(math.cos(a) * rad, y, math.sin(a) * rad);
                    }
                }

                Assert.IsTrue(StrandExpandController.ComputeBundleSpineZeroGc(state, spineFanned));
                Assert.Greater(spineFanned[nodes - 1].Radius, spineTight[nodes - 1].Radius + 0.05f);
                Assert.Greater(spineFanned[nodes - 1].Spread, spineTight[nodes - 1].Spread + 0.5f);
            }
            finally
            {
                spineFanned.Dispose();
                spineOutlier.Dispose();
                spineTight.Dispose();
                state.Dispose();
            }

            if (!SystemInfo.supportsComputeShaders)
            {
                return;
            }

            ComputeShader cs = AssetDatabase.LoadAssetAtPath<ComputeShader>(StrandExpandComputeAssetPath);
            Assert.IsNotNull(cs);

            GameObject go = new GameObject("Babinski_BundleSpineZeroReallocTest");
            PonytailSimulationRunner runner = null;
            StrandExpandController expand = null;
            try
            {
                StandardMotionDriver driver = go.AddComponent<StandardMotionDriver>();
                runner = go.AddComponent<PonytailSimulationRunner>();
                expand = go.AddComponent<StrandExpandController>();
                runner.SetMotionDriver(driver);
                runner.ResetSimulation();
                expand.Configure(runner, cs, null);

                Assert.IsTrue(expand.ExecuteExpand());
                Assert.IsNotNull(expand.BundleSpineBuffer);
                Assert.IsTrue(expand.BundleSpineBuffer.IsValid());
                Assert.AreEqual(runner.State.NodesPerRod, expand.BundleSpineNodeCount);

                int baselineReallocs = expand.BufferReallocationCount;
                int[] volumes = { 2000, 12000, 4000, 8000 };
                for (int i = 0; i < volumes.Length; i++)
                {
                    expand.ActiveStrandCount = volumes[i];
                    Assert.IsTrue(expand.ExecuteExpand());
                    Assert.AreEqual(baselineReallocs, expand.BufferReallocationCount, $"Buffer reallocated at volume={volumes[i]}.");
                }
            }
            finally
            {
                if (expand != null) expand.ReleaseBuffers();
                if (runner != null && runner.Solver != null) runner.Solver.Dispose();
                Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void HairHighlightCurveUtility_PresetsSanitizationAndLutBaking()
        {
            Assert.AreEqual(0.0f, HairHighlightCurveUtility.GetPresetConfig(HairHighlightCurvePreset.LegacyDefault).Blend, 1e-6f);
            Assert.AreEqual(1.0f, HairHighlightCurveUtility.GetPresetConfig(HairHighlightCurvePreset.AnimeCelBand).Blend, 1e-6f);
            Assert.AreEqual(1.0f, HairHighlightCurveUtility.GetPresetConfig(HairHighlightCurvePreset.SoftSilkGlow).Blend, 1e-6f);
            Assert.AreEqual(1.0f, HairHighlightCurveUtility.GetPresetConfig(HairHighlightCurvePreset.DoubleRingAnime).Blend, 1e-6f);

            HairHighlightCurveConfig dirty = new HairHighlightCurveConfig
            {
                Blend = float.NaN,
                PositionOffset = float.PositiveInfinity,
                BandWidth = -2.0f,
                Softness = 0.0f,
                IntensityScale = 99.0f,
                SecondaryCurveMix = float.NegativeInfinity,
                UseCurveTexture = true
            };
            HairHighlightCurveConfig clean = dirty.Sanitized();
            Assert.AreEqual(0.0f, clean.Blend, 1e-6f);
            Assert.AreEqual(0.0f, clean.PositionOffset, 1e-6f);
            Assert.AreEqual(0.04f, clean.BandWidth, 1e-6f);
            Assert.AreEqual(0.01f, clean.Softness, 1e-6f);
            Assert.AreEqual(2.5f, clean.IntensityScale, 1e-6f);
            Assert.AreEqual(0.5f, clean.SecondaryCurveMix, 1e-6f);

            float[] buf = new float[HairHighlightCurveUtility.DefaultLutResolution];

            // null カーブは滑らかなフォールバック
            HairHighlightCurveUtility.BakeCurveToLinearBuffer(null, buf);
            Assert.AreEqual(0.0f, buf[0], 1e-4f);
            Assert.AreEqual(1.0f, buf[buf.Length - 1], 1e-4f);

            // SoftSilkGlow は単調増加・滑らか
            HairHighlightCurveUtility.BakeCurveToLinearBuffer(HairHighlightCurveUtility.BuildPresetCurve(HairHighlightCurvePreset.SoftSilkGlow), buf);
            for (int i = 1; i < buf.Length; i++)
            {
                Assert.GreaterOrEqual(buf[i] + 1e-3f, buf[i - 1], $"SoftSilkGlow should stay smooth/monotonic at {i}.");
            }

            // AnimeCelBand は鋭い立ち上がりステップ
            HairHighlightCurveUtility.BakeCurveToLinearBuffer(HairHighlightCurveUtility.BuildPresetCurve(HairHighlightCurvePreset.AnimeCelBand), buf);
            Assert.Less(buf[(int)(0.45f * (buf.Length - 1))], 0.05f);
            Assert.Greater(buf[(int)(0.76f * (buf.Length - 1))], 0.90f);

            // DoubleRingAnime は 2 つの山と中間の谷（バイモーダル）
            HairHighlightCurveUtility.BakeCurveToLinearBuffer(HairHighlightCurveUtility.BuildPresetCurve(HairHighlightCurvePreset.DoubleRingAnime), buf);
            float peak1 = buf[(int)(0.40f * (buf.Length - 1))];
            float valley = buf[(int)(0.62f * (buf.Length - 1))];
            float peak2 = buf[(int)(0.88f * (buf.Length - 1))];
            Assert.Greater(peak1, valley + 0.35f, "DoubleRingAnime must have a clear first ring peak.");
            Assert.Greater(peak2, valley + 0.50f, "DoubleRingAnime must have a clear second ring peak.");

            // LUT テクスチャベイク検証
            Texture2D tex = new Texture2D(HairHighlightCurveUtility.DefaultLutResolution, 1, TextureFormat.RGBA32, mipChain: false, linear: true);
            Color[] scratch = new Color[HairHighlightCurveUtility.DefaultLutResolution];
            try
            {
                HairHighlightCurveUtility.BakeCurveToTexture(
                    HairHighlightCurveUtility.BuildPresetCurve(HairHighlightCurvePreset.AnimeCelBand),
                    tex,
                    scratch);
                Color pLow = tex.GetPixel(10, 0);
                Color pHigh = tex.GetPixel(110, 0);
                Assert.Less(pLow.r, 0.05f);
                Assert.Greater(pHigh.r, 0.90f);
            }
            finally
            {
                Object.DestroyImmediate(tex);
            }
        }

        [Test]
        public void BabinskiHairRenderer_HighlightCurveDefaultsToLegacyAndLifecycleIsClean()
        {
            GameObject go = new GameObject("Babinski_HighlightCurveLifecycleTest");
            try
            {
                BabinskiHairRenderer renderer = go.AddComponent<BabinskiHairRenderer>();
                Assert.AreEqual(HairHighlightCurvePreset.LegacyDefault, renderer.HighlightCurvePreset);
                Assert.AreEqual(0.0f, renderer.HighlightCurveBlend, 1e-6f);
                Assert.IsFalse(renderer.UseHighlightCurveTexture);

                renderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.DoubleRingAnime);
                Assert.AreEqual(HairHighlightCurvePreset.DoubleRingAnime, renderer.HighlightCurvePreset);
                Assert.AreEqual(1.0f, renderer.HighlightCurveBlend, 1e-6f);
                Assert.IsTrue(renderer.UseHighlightCurveTexture);
                Assert.IsNotNull(renderer.HighlightCurve);

                // null カスタムカーブも例外無く安全に扱えること
                renderer.SetCustomHighlightCurve(null, new HairHighlightCurveConfig
                {
                    Blend = 0.75f,
                    BandWidth = 0.30f,
                    Softness = 0.40f,
                    IntensityScale = 1.2f,
                    SecondaryCurveMix = 0.6f,
                    UseCurveTexture = false
                });
                Assert.AreEqual(HairHighlightCurvePreset.Custom, renderer.HighlightCurvePreset);
                Assert.AreEqual(0.75f, renderer.HighlightCurveBlend, 1e-6f);
                Assert.IsNull(renderer.HighlightCurve);

                // LegacyDefault へ戻すと Blend == 0 へ復帰すること
                renderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.LegacyDefault);
                Assert.AreEqual(HairHighlightCurvePreset.LegacyDefault, renderer.HighlightCurvePreset);
                Assert.AreEqual(0.0f, renderer.HighlightCurveBlend, 1e-6f);
            }
            finally
            {
                Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void BabinskiRenderComparisonCli_ParseCommandLineArgs_ParsesAndClamps()
        {
            RenderComparisonOptions defaults = BabinskiRenderComparisonCli.ParseCommandLineArgs(null);
            Assert.AreEqual("Logs/BabinskiRenderComparison", defaults.OutputDirectory);
            Assert.AreEqual(1280, defaults.Width);
            Assert.AreEqual(720, defaults.Height);

            RenderComparisonOptions parsed = BabinskiRenderComparisonCli.ParseCommandLineArgs(new[]
            {
                "-babinskiCompareOutDir=Logs/CustomCmp",
                "-babinskiWidth", "1920",
                "-babinskiHeight=1080",
                "-babinskiSettleSeconds=2.5",
                "-babinskiTimeoutSeconds=300"
            });
            Assert.IsTrue(string.IsNullOrEmpty(defaults.ValidationError));
            Assert.IsTrue(string.IsNullOrEmpty(parsed.ValidationError));
            Assert.AreEqual("Logs/CustomCmp", parsed.OutputDirectory);
            Assert.AreEqual(1920, parsed.Width);
            Assert.AreEqual(1080, parsed.Height);
            Assert.AreEqual(2.5f, parsed.SettleSeconds, 1e-4f);
            Assert.AreEqual(300.0, parsed.TimeoutSeconds, 1e-4);

            RenderComparisonOptions invalid = BabinskiRenderComparisonCli.ParseCommandLineArgs(new[]
            {
                "-babinskiOutDir=Logs/AliasCmp",
                "-babinskiWidth=10",
                "-babinskiHeight=9999",
                "-babinskiSettleSeconds=NaN",
                "-babinskiTimeoutSeconds=1"
            });
            Assert.AreEqual("Logs/AliasCmp", invalid.OutputDirectory);
            Assert.IsFalse(string.IsNullOrEmpty(invalid.ValidationError), "Invalid/out-of-range CLI arguments must populate ValidationError.");
            StringAssert.Contains("-babinskiWidth", invalid.ValidationError);
            StringAssert.Contains("-babinskiHeight", invalid.ValidationError);
            StringAssert.Contains("-babinskiSettleSeconds", invalid.ValidationError);
            StringAssert.Contains("-babinskiTimeoutSeconds", invalid.ValidationError);

            RenderComparisonOptions typoAndConflict = BabinskiRenderComparisonCli.ParseCommandLineArgs(new[]
            {
                "-babinskiCompareOutDir=Logs/A",
                "-babinskiOutDir=Logs/B",
                "-babinskiWidht=800"
            });
            Assert.IsFalse(string.IsNullOrEmpty(typoAndConflict.ValidationError), "Unknown -babinski* flags and conflicting outDir flags must populate ValidationError.");
            StringAssert.Contains("-babinskiWidht", typoAndConflict.ValidationError);
            StringAssert.Contains("Duplicate or conflicting", typoAndConflict.ValidationError);
        }
    }
}
