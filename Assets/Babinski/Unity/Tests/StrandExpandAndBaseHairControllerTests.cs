using System.Reflection;
using Babinski.Physics.Character;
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
    /// Phase 3（Issue #14）Unity 層ストランド展開・頭頂部ベース髪コントローラの回帰検証テスト。
    /// - M1: シード／リボンバッファの固定レイアウト [0, allocatedBase) = ベース髪、[allocatedBase, +max) = ポニーテールに対し、
    ///   ベース髪の有効・無効によらず StrandStartOffset が常に allocatedBase と一致し、
    ///   ベース髪ディスパッチ・ポニーテールディスパッチ・単一描画範囲が重複・範囲外アクセスなしに整合すること。
    /// - M2: 毛量変更（ActiveStrandCount 切替）でベース髪ガイドカーブ再計算および GPU バッファ再確保が発生せず、
    ///   結び目高さ変更・明示的 MarkDirty 時のみガイドカーブが再計算されること。
    /// </summary>
    public sealed class StrandExpandAndBaseHairControllerTests
    {
        private const string StrandExpandComputeAssetPath = "Assets/Babinski/Unity/Shaders/StrandExpand.compute";

        [TestCase(true, 2000)]
        [TestCase(true, 8000)]
        [TestCase(true, 12000)]
        [TestCase(false, 2000)]
        [TestCase(false, 8000)]
        [TestCase(false, 12000)]
        public void StrandExpandController_DispatchLayout_KeepsPonytailOffsetAtAllocatedBaseAndCoversSeedsWithoutOverlap(
            bool baseHairEnabled,
            int activePonytailStrands)
        {
            const int rodCount = 16;
            const int allocatedBaseStrands = 2400;
            const int maxPonytailStrands = StrandExpandController.MaxSupportedStrands;
            const int totalCapacity = allocatedBaseStrands + maxPonytailStrands;

            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            ScalpSamplePoint[] scalpSamples = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                targetSampleCount: 48);

            StrandDispatchLayout layout = StrandExpandController.ComputeDispatchLayout(
                allocatedBaseStrandCount: allocatedBaseStrands,
                allocatedBaseGuideCount: scalpSamples.Length,
                baseHairEnabled: baseHairEnabled,
                activePonytailStrands: activePonytailStrands,
                maxPonytailStrands: maxPonytailStrands);

            // M1: ポニーテール側開始オフセットはベース髪の有効・無効によらず常に allocatedBaseStrands で固定
            Assert.AreEqual(allocatedBaseStrands, layout.PonytailDispatchOffset);
            Assert.AreEqual(activePonytailStrands, layout.PonytailDispatchCount);

            if (baseHairEnabled)
            {
                Assert.AreEqual(0, layout.BaseHairDispatchOffset);
                Assert.AreEqual(allocatedBaseStrands, layout.BaseHairDispatchCount);
                Assert.AreEqual(0, layout.RenderStartOffset);
                Assert.AreEqual(allocatedBaseStrands + activePonytailStrands, layout.RenderStrandCount);
            }
            else
            {
                Assert.AreEqual(0, layout.BaseHairDispatchOffset);
                Assert.AreEqual(0, layout.BaseHairDispatchCount);
                Assert.AreEqual(allocatedBaseStrands, layout.RenderStartOffset);
                Assert.AreEqual(activePonytailStrands, layout.RenderStrandCount);
            }

            // 描画範囲・両ディスパッチ範囲は確保容量内に厳密に収まること
            Assert.LessOrEqual(layout.BaseHairDispatchOffset + layout.BaseHairDispatchCount, allocatedBaseStrands);
            Assert.LessOrEqual(layout.PonytailDispatchOffset + layout.PonytailDispatchCount, totalCapacity);
            Assert.LessOrEqual(layout.RenderStartOffset + layout.RenderStrandCount, totalCapacity);

            // ベース髪領域とポニーテール領域が重複せず、実シードバッファの regionFlag / GuideId 契約と一致すること
            using NativeArray<StrandSeedGpu> seeds = new NativeArray<StrandSeedGpu>(totalCapacity, Allocator.Temp);
            NativeArray<float3> rootOffsets = new NativeArray<float3>(rodCount, Allocator.Temp);
            try
            {
                for (int r = 0; r < rodCount; r++)
                {
                    float angle = (r / (float)rodCount) * (2.0f * math.PI);
                    rootOffsets[r] = new float3(math.cos(angle) * 0.008f, math.sin(angle) * 0.008f, 0.0f);
                }

                StrandSeedGenerator.GenerateScalpBaseSeeds(seeds, 0, allocatedBaseStrands, rodCount, scalpSamples);
                StrandSeedGenerator.GeneratePonytailSeedsSlice(seeds, allocatedBaseStrands, maxPonytailStrands, rodCount, rootOffsets);

                if (layout.BaseHairDispatchCount > 0)
                {
                    int baseEnd = layout.BaseHairDispatchOffset + layout.BaseHairDispatchCount;
                    Assert.LessOrEqual(baseEnd, layout.PonytailDispatchOffset, "Base hair dispatch range must not overlap ponytail range.");

                    for (int i = layout.BaseHairDispatchOffset; i < baseEnd; i++)
                    {
                        Assert.AreEqual(StrandSeedGpu.RegionScalpBase, seeds[i].RegionFlag, $"Expected scalp base seed at index {i}.");
                        Assert.GreaterOrEqual(seeds[i].PrimaryGuideId, (uint)rodCount);
                        Assert.Less(seeds[i].PrimaryGuideId, (uint)(rodCount + scalpSamples.Length));
                    }
                }

                int ponytailEnd = layout.PonytailDispatchOffset + layout.PonytailDispatchCount;
                for (int i = layout.PonytailDispatchOffset; i < ponytailEnd; i++)
                {
                    Assert.AreEqual(StrandSeedGpu.RegionPonytail, seeds[i].RegionFlag, $"Expected ponytail seed at index {i}.");
                    Assert.Less(seeds[i].PrimaryGuideId, (uint)rodCount);
                }
            }
            finally
            {
                rootOffsets.Dispose();
            }
        }

        [Test]
        public void StrandExpandController_StrandStartOffset_RemainsAllocatedBaseRegardlessOfEnableBaseHair()
        {
            GameObject go = new GameObject("Babinski_StrandStartOffsetTest");
            StrandExpandController expand = null;
            PonytailSimulationRunner runner = null;
            try
            {
                StandardMotionDriver motionDriver = go.AddComponent<StandardMotionDriver>();
                runner = go.AddComponent<PonytailSimulationRunner>();
                ScalpBaseHairController baseHair = go.AddComponent<ScalpBaseHairController>();
                expand = go.AddComponent<StrandExpandController>();

                runner.SetMotionDriver(motionDriver);
                baseHair.Configure(runner);
                expand.Configure(runner, null, baseHair);

                const int allocatedBase = 2400;
                const int allocatedGuides = 48;
                const int allocatedMax = 12000;

                SetPrivateField(expand, "_allocatedBaseStrandCount", allocatedBase);
                SetPrivateField(expand, "_allocatedBaseGuideCount", allocatedGuides);
                SetPrivateField(expand, "_allocatedMaxStrands", allocatedMax);

                expand.ActiveStrandCount = 8000;

                // ベース髪有効時でも StrandStartOffset は allocatedBase と一致すること
                baseHair.EnableBaseHair = true;
                Assert.AreEqual(allocatedBase, expand.BaseHairStrandCount);
                Assert.AreEqual(allocatedBase, expand.StrandStartOffset);
                Assert.AreEqual(0, expand.RenderStrandStartOffset);
                Assert.AreEqual(allocatedBase + 8000, expand.TotalRenderedStrandCount);

                // ベース髪無効時も StrandStartOffset は allocatedBase のまま変化せず、描画開始のみスキップすること
                baseHair.EnableBaseHair = false;
                Assert.AreEqual(0, expand.BaseHairStrandCount);
                Assert.AreEqual(allocatedBase, expand.StrandStartOffset);
                Assert.AreEqual(allocatedBase, expand.RenderStrandStartOffset);
                Assert.AreEqual(8000, expand.TotalRenderedStrandCount);
            }
            finally
            {
                if (expand != null) expand.ReleaseBuffers();
                if (runner != null && runner.Solver != null) runner.Solver.Dispose();
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void ScalpBaseHairController_EnsureGuideCurvesUpToDate_IgnoresVolumeChangesAndRebuildsOnlyOnTieOrDirty()
        {
            // M2: API 契約検証 — EnsureGuideCurvesUpToDate が単一 int 引数かつパラメータ名が nodesPerCurve であり、
            // activeStrandCount などの毛量パラメータを受け取らないことを厳密検証する。
            MethodInfo ensureMethod = typeof(ScalpBaseHairController).GetMethod(nameof(ScalpBaseHairController.EnsureGuideCurvesUpToDate));
            Assert.IsNotNull(ensureMethod);
            ParameterInfo[] parameters = ensureMethod.GetParameters();
            Assert.AreEqual(1, parameters.Length, "EnsureGuideCurvesUpToDate must take only nodesPerCurve and must not accept active strand count.");
            Assert.AreEqual(typeof(int), parameters[0].ParameterType);
            Assert.AreEqual("nodesPerCurve", parameters[0].Name, "EnsureGuideCurvesUpToDate parameter must be nodesPerCurve, not activeStrandCount.");

            GameObject go = new GameObject("Babinski_BaseHairVolumeNoRebuildTest");
            PonytailSimulationRunner runner = null;
            StrandExpandController expand = null;
            try
            {
                StandardMotionDriver motionDriver = go.AddComponent<StandardMotionDriver>();
                runner = go.AddComponent<PonytailSimulationRunner>();
                ScalpBaseHairController baseHair = go.AddComponent<ScalpBaseHairController>();
                expand = go.AddComponent<StrandExpandController>();

                runner.SetMotionDriver(motionDriver);
                runner.ResetSimulation();
                baseHair.Configure(runner);
                expand.Configure(runner, null, baseHair);

                int nodesPerRod = runner.State.NodesPerRod;

                // 初回生成
                int initialCurveCount = baseHair.EnsureGuideCurvesUpToDate(nodesPerRod);
                Assert.Greater(initialCurveCount, 0);
                Assert.AreEqual(1, baseHair.CurveRebuildCount);

                // 毛量スライダー全域（2,000〜12,000）を変更してもガイドカーブ再計算・バッファ再確保は一切起きないこと
                int[] volumeSweep = { 2000, 4500, 8000, 12000, 3000, 10000 };
                int initialReallocs = expand.BufferReallocationCount;
                for (int i = 0; i < volumeSweep.Length; i++)
                {
                    expand.ActiveStrandCount = volumeSweep[i];
                    int curveCount = baseHair.EnsureGuideCurvesUpToDate(nodesPerRod);
                    Assert.AreEqual(initialCurveCount, curveCount);
                    Assert.AreEqual(1, baseHair.CurveRebuildCount, $"Volume change to {volumeSweep[i]} must not rebuild base hair guide curves.");
                    Assert.AreEqual(initialReallocs, expand.BufferReallocationCount, $"Volume change to {volumeSweep[i]} must not trigger buffer reallocation.");
                }

                // 結び目高さ変更時のみ再計算が走ること
                runner.TieElevationDegrees = 45.0f;
                int afterTieChange = baseHair.EnsureGuideCurvesUpToDate(nodesPerRod);
                Assert.AreEqual(initialCurveCount, afterTieChange);
                Assert.AreEqual(2, baseHair.CurveRebuildCount, "Tie elevation change must trigger base hair guide curve rebuild.");

                // 同一条件での再呼び出しでは再計算されないこと
                Assert.AreEqual(initialCurveCount, baseHair.EnsureGuideCurvesUpToDate(nodesPerRod));
                Assert.AreEqual(2, baseHair.CurveRebuildCount);

                // 明示的 dirty フラグ（MarkDirty）でのみ再計算されること
                baseHair.MarkDirty();
                Assert.AreEqual(initialCurveCount, baseHair.EnsureGuideCurvesUpToDate(nodesPerRod));
                Assert.AreEqual(3, baseHair.CurveRebuildCount);
            }
            finally
            {
                if (expand != null) expand.ReleaseBuffers();
                if (runner != null && runner.Solver != null) runner.Solver.Dispose();
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void StrandExpandController_ExecuteExpand_ZeroReallocationAndZeroGuideRebuildAcrossVolumeSweep()
        {
            if (!SystemInfo.supportsComputeShaders)
            {
                Assert.Ignore("Compute shaders are not supported on the current test device.");
                return;
            }

            ComputeShader computeShader = AssetDatabase.LoadAssetAtPath<ComputeShader>(StrandExpandComputeAssetPath);
            Assert.IsNotNull(computeShader, $"ComputeShader asset must exist at {StrandExpandComputeAssetPath}.");

            GameObject go = new GameObject("Babinski_ExecuteExpandVolumeTest");
            PonytailSimulationRunner runner = null;
            StrandExpandController expand = null;
            try
            {
                StandardMotionDriver motionDriver = go.AddComponent<StandardMotionDriver>();
                runner = go.AddComponent<PonytailSimulationRunner>();
                ScalpBaseHairController baseHair = go.AddComponent<ScalpBaseHairController>();
                expand = go.AddComponent<StrandExpandController>();

                runner.SetMotionDriver(motionDriver);
                runner.ResetSimulation();
                baseHair.Configure(runner);
                expand.Configure(runner, computeShader, baseHair);

                Assert.IsTrue(expand.ExecuteExpand(), "Initial ExecuteExpand should succeed.");

                int expectedAllocatedBase = baseHair.ConfiguredBaseHairStrandCount;
                int baselineReallocs = expand.BufferReallocationCount;
                int baselineRebuilds = baseHair.CurveRebuildCount;

                Assert.Greater(baselineReallocs, 0);
                Assert.AreEqual(1, baselineRebuilds);
                Assert.AreEqual(expectedAllocatedBase, expand.StrandStartOffset);
                Assert.AreEqual(expectedAllocatedBase, expand.BaseHairStrandCount);
                Assert.AreEqual(0, expand.RenderStrandStartOffset);

                // 毛量変更でガイドカーブ再計算ゼロ・GPU バッファ再確保ゼロを維持すること
                int[] volumeSweep = { 2000, 6000, 12000, 8000 };
                for (int i = 0; i < volumeSweep.Length; i++)
                {
                    expand.ActiveStrandCount = volumeSweep[i];
                    Assert.IsTrue(expand.ExecuteExpand());
                    Assert.AreEqual(baselineRebuilds, baseHair.CurveRebuildCount, $"Guide curves rebuilt on volume={volumeSweep[i]}.");
                    Assert.AreEqual(baselineReallocs, expand.BufferReallocationCount, $"GPU buffers reallocated on volume={volumeSweep[i]}.");
                    Assert.AreEqual(expectedAllocatedBase, expand.StrandStartOffset);
                    Assert.AreEqual(expectedAllocatedBase + volumeSweep[i], expand.TotalRenderedStrandCount);
                }

                // 結び目高さ変更時はガイドカーブのみ再計算され、ガイド本数が不変のため GPU バッファ再確保は発生しないこと
                runner.TieElevationDegrees = -10.0f;
                Assert.IsTrue(expand.ExecuteExpand());
                Assert.AreEqual(baselineRebuilds + 1, baseHair.CurveRebuildCount);
                Assert.AreEqual(baselineReallocs, expand.BufferReallocationCount);
            }
            finally
            {
                if (expand != null) expand.ReleaseBuffers();
                if (runner != null && runner.Solver != null) runner.Solver.Dispose();
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        private static void SetPrivateField(object target, string fieldName, object value)
        {
            FieldInfo field = target.GetType().GetField(fieldName, BindingFlags.NonPublic | BindingFlags.Instance);
            Assert.IsNotNull(field, $"Private field '{fieldName}' not found on {target.GetType().Name}.");
            field.SetValue(target, value);
        }
    }
}
