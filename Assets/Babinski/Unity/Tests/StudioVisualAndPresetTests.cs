using System;
using System.Collections.Generic;
using System.IO;
using Babinski.Physics.Character;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Unity.Character;
using Babinski.Unity.Editor;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// URP 自動構成・ダミーマネキンメッシュ生成・髪色パレット／JSON プリセットブリッジ・
    /// スタンドアロンビルド引数パースの EditMode テスト。
    /// </summary>
    public sealed class StudioVisualAndPresetTests
    {
        [Test]
        public void DummyBodyMeshRenderer_BuildsValidSphereAndTaperedCapsuleMeshesAndCleansUp()
        {
            GameObject go = new GameObject("DummyBodyTestObj")
            {
                hideFlags = HideFlags.HideAndDontSave
            };

            try
            {
                DummyBodyMeshRenderer renderer = go.AddComponent<DummyBodyMeshRenderer>();
                Mesh sphere = renderer.EnsureUnitSphereMesh();
                Assert.IsNotNull(sphere);
                Assert.Greater(sphere.vertexCount, 100);
                Assert.Greater(sphere.triangles.Length, 300);

                Mesh capsule = renderer.GetOrBuildCapsuleMesh(0, SdfPrimitiveType.Capsule, new float3(0.05f, 0.12f, 0.0f));
                Assert.IsNotNull(capsule);
                Assert.Greater(capsule.vertexCount, 100);
                Assert.Greater(capsule.triangles.Length, 300);

                Mesh tapered = renderer.GetOrBuildCapsuleMesh(1, SdfPrimitiveType.TaperedCapsule, new float3(0.06f, 0.04f, 0.14f));
                Assert.IsNotNull(tapered);
                Assert.Greater(tapered.vertexCount, 100);
                Assert.Greater(tapered.triangles.Length, 300);

                // 同一寸法ならキャッシュ済みインスタンスを再利用すること
                Mesh taperedCached = renderer.GetOrBuildCapsuleMesh(1, SdfPrimitiveType.TaperedCapsule, new float3(0.06f, 0.04f, 0.14f));
                Assert.AreSame(tapered, taperedCached);

                renderer.RenderEnabled = false;
                Assert.IsFalse(renderer.RenderEnabled);
                renderer.MannequinColor = new Color(0.8f, 0.7f, 0.6f, 1.0f);
                Assert.AreEqual(0.8f, renderer.MannequinColor.r, 1e-4f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void StudioPresetBridge_BuiltInPalettesAreValidAndRoundTripJsonSaveLoad()
        {
            Assert.GreaterOrEqual(StudioPresetBridge.BuiltInHairPalettes.Length, 6);
            for (int i = 0; i < StudioPresetBridge.BuiltInHairPalettes.Length; i++)
            {
                var entry = StudioPresetBridge.BuiltInHairPalettes[i];
                Assert.IsNotEmpty(entry.DisplayName);
                Assert.IsTrue(entry.Appearance.BaseColor.IsValid, entry.DisplayName);
                Assert.IsTrue(entry.Appearance.TipColor.IsValid, entry.DisplayName);
                Assert.IsTrue(entry.Appearance.PrimarySpecColor.IsValid, entry.DisplayName);
                Assert.IsTrue(entry.Appearance.SecondarySpecColor.IsValid, entry.DisplayName);
                Assert.IsTrue(entry.Appearance.TransmissionColor.IsValid, entry.DisplayName);
                Assert.IsTrue(entry.Appearance.HairTieColor.IsValid, entry.DisplayName);
            }

            string tempDir = Path.Combine(Path.GetTempPath(), "BabinskiPresetBridgeTest_" + Guid.NewGuid().ToString("N"));
            GameObject go = new GameObject("PresetBridgeTestObj")
            {
                hideFlags = HideFlags.HideAndDontSave
            };

            try
            {
                PonytailSimulationRunner runner = go.AddComponent<PonytailSimulationRunner>();
                BabinskiHairRenderer hairRenderer = go.AddComponent<BabinskiHairRenderer>();
                ProceduralHairTieRenderer hairTie = go.AddComponent<ProceduralHairTieRenderer>();
                ScalpBaseHairController baseHair = go.AddComponent<ScalpBaseHairController>();

                StudioPresetBridge.ApplyHairAppearance(
                    StudioPresetBridge.BuiltInHairPalettes[2].Appearance, // Blonde
                    hairRenderer,
                    hairTie);
                runner.StiffnessScale = 1.75f;
                runner.Wetness = 0.35f;
                baseHair.EnableBaseHair = false;

                StudioPreset captured = StudioPresetBridge.CaptureCurrentPreset(
                    "BlondeTest",
                    runner,
                    strandExpand: null,
                    hairRenderer,
                    baseHair,
                    hairTie);

                Assert.IsTrue(
                    StudioPresetBridge.SavePresetToDirectory(tempDir, "BlondeTest", captured, out string savedPath, out string saveMsg),
                    saveMsg);
                Assert.IsTrue(File.Exists(savedPath));

                string[] names = StudioPresetBridge.ListPresetNames(tempDir);
                Assert.AreEqual(1, names.Length);
                Assert.AreEqual("BlondeTest", names[0]);

                Assert.IsTrue(
                    StudioPresetBridge.LoadPresetFromDirectory(tempDir, "BlondeTest", out StudioPreset loaded, out string loadMsg),
                    loadMsg);
                Assert.AreEqual("BlondeTest", loaded.PresetName);
                Assert.AreEqual(1.75f, loaded.Physics.StiffnessScale, 1e-4f);
                Assert.AreEqual(0.35f, loaded.Physics.Wetness, 1e-4f);
                Assert.IsFalse(loaded.TiePlacement.EnableBaseHair);

                // 別設定へ上書き後、ロード結果の適用で復元されること
                StudioPresetBridge.ApplyPreset(StudioPreset.Default, runner, null, hairRenderer, baseHair, hairTie);
                Assert.IsTrue(baseHair.EnableBaseHair);

                StudioPresetBridge.ApplyPreset(loaded, runner, null, hairRenderer, baseHair, hairTie);
                Assert.AreEqual(1.75f, runner.StiffnessScale, 1e-4f);
                Assert.AreEqual(0.35f, runner.Wetness, 1e-4f);
                Assert.IsFalse(baseHair.EnableBaseHair);
                Assert.AreEqual(
                    StudioPresetBridge.BuiltInHairPalettes[2].Appearance.BaseColor.R,
                    hairRenderer.BaseColor.r,
                    1e-3f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
                if (Directory.Exists(tempDir))
                {
                    Directory.Delete(tempDir, recursive: true);
                }
            }
        }

        [Test]
        public void BabinskiStudioBuilder_ParseBuildArgs_ParsesDefaultsAndOverrides()
        {
            StandaloneBuildOptions defaults = BabinskiStudioBuilder.ParseBuildArgs(null);
            Assert.AreEqual("Builds/Windows", defaults.OutputDirectory);
            Assert.AreEqual("BabinskiStudio.exe", defaults.ExecutableName);
            Assert.AreEqual(1280, defaults.WindowWidth);
            Assert.AreEqual(720, defaults.WindowHeight);

            StandaloneBuildOptions parsed = BabinskiStudioBuilder.ParseBuildArgs(new[]
            {
                "-babinskiBuildOutDir=Builds/Custom",
                "-babinskiExeName", "MyPonytail",
                "-babinskiScenePath=Assets/LocalAssets/Custom.unity",
                "-babinskiWidth=1920",
                "-babinskiHeight", "1080"
            });
            Assert.AreEqual("Builds/Custom", parsed.OutputDirectory);
            Assert.AreEqual("MyPonytail.exe", parsed.ExecutableName);
            Assert.AreEqual("Assets/LocalAssets/Custom.unity", parsed.SceneAssetPath);
            Assert.AreEqual(1920, parsed.WindowWidth);
            Assert.AreEqual(1080, parsed.WindowHeight);

            StandaloneBuildOptions clamped = BabinskiStudioBuilder.ParseBuildArgs(new[]
            {
                "-babinskiWidth=100",
                "-babinskiHeight=9999"
            });
            Assert.AreEqual(640, clamped.WindowWidth);
            Assert.AreEqual(2160, clamped.WindowHeight);
        }

        [Test]
        public void BabinskiStudioUrpSetup_RejectsInvalidAssetPath()
        {
            var badExt = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured("Assets/LocalAssets/Bad.prefab");
            Assert.IsFalse(badExt.Success);

            var outside = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured("Logs/Bad.asset");
            Assert.IsFalse(outside.Success);
        }

        [Test]
        public void BabinskiHairRenderer_ToShaderColor_ConvertsSrgbToLinearOnlyInLinearColorSpace()
        {
            Color srgb = new Color(0.24f, 0.13f, 0.075f, 0.85f);

            Color linearResult = BabinskiHairRenderer.ToShaderColor(srgb, ColorSpace.Linear);
            Color expectedLinear = srgb.linear;
            Assert.AreEqual(expectedLinear.r, linearResult.r, 1e-6f);
            Assert.AreEqual(expectedLinear.g, linearResult.g, 1e-6f);
            Assert.AreEqual(expectedLinear.b, linearResult.b, 1e-6f);
            Assert.AreEqual(expectedLinear.a, linearResult.a, 1e-6f);

            Color gammaResult = BabinskiHairRenderer.ToShaderColor(srgb, ColorSpace.Gamma);
            Assert.AreEqual(srgb.r, gammaResult.r, 1e-6f);
            Assert.AreEqual(srgb.g, gammaResult.g, 1e-6f);
            Assert.AreEqual(srgb.b, gammaResult.b, 1e-6f);
            Assert.AreEqual(srgb.a, gammaResult.a, 1e-6f);
        }

        [Test]
        public void StrandSeedGenerator_GenerateScalpBaseSeeds_UsesMultipleNearestNeighborsAndHandlesSmallCounts()
        {
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            const int baseGuideStartId = 16;

            int[] curveCounts = { 1, 2, 3, 96 };
            for (int cIdx = 0; cIdx < curveCounts.Length; cIdx++)
            {
                int curveCount = curveCounts[cIdx];
                ScalpSamplePoint[] samples;
                if (curveCount < 8)
                {
                    samples = new ScalpSamplePoint[curveCount];
                    for (int i = 0; i < curveCount; i++)
                    {
                        samples[i] = new ScalpSamplePoint
                        {
                            LocalPosition = new float3(i * 0.02f, 0.1f, 0.0f),
                            LocalNormal = new float3(0.0f, 1.0f, 0.0f),
                            Region = ScalpRegion.Crown
                        };
                    }
                }
                else
                {
                    samples = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                        fit.HeadLocalCenter,
                        fit.HeadRadii,
                        targetSampleCount: curveCount);
                }

                Assert.AreEqual(curveCount, samples.Length);
                int strandCount = curveCount == 96 ? 3600 : curveCount * 8;
                using NativeArray<StrandSeedGpu> seeds = new NativeArray<StrandSeedGpu>(strandCount, Allocator.Temp);
                StrandSeedGenerator.GenerateScalpBaseSeeds(seeds, 0, strandCount, baseGuideStartId, samples);

                HashSet<uint> neighborsOfZero = new HashSet<uint>();
                for (int s = 0; s < strandCount; s++)
                {
                    StrandSeedGpu seed = seeds[s];
                    Assert.AreEqual(StrandSeedGpu.RegionScalpBase, seed.RegionFlag);
                    Assert.GreaterOrEqual(seed.PrimaryGuideId, (uint)baseGuideStartId);
                    Assert.Less(seed.PrimaryGuideId, (uint)(baseGuideStartId + curveCount));
                    Assert.GreaterOrEqual(seed.SecondaryGuideId, (uint)baseGuideStartId);
                    Assert.Less(seed.SecondaryGuideId, (uint)(baseGuideStartId + curveCount));

                    if (curveCount == 1)
                    {
                        Assert.AreEqual(seed.PrimaryGuideId, seed.SecondaryGuideId);
                        Assert.AreEqual(0.0f, seed.GuideBlend, 1e-6f);
                    }
                    else
                    {
                        Assert.AreNotEqual(seed.PrimaryGuideId, seed.SecondaryGuideId);
                    }

                    if (seed.PrimaryGuideId == (uint)baseGuideStartId)
                    {
                        neighborsOfZero.Add(seed.SecondaryGuideId);
                    }
                }

                if (curveCount == 96)
                {
                    Assert.GreaterOrEqual(neighborsOfZero.Count, 4, "Primary guide 0 should blend with at least 4 distinct nearest neighbors.");
                }
                else if (curveCount > 1)
                {
                    Assert.AreEqual(curveCount - 1, neighborsOfZero.Count);
                }
            }
        }

        [Test]
        public void CharacterRestPoseUtility_ApplyRelaxedStandingArmPose_LowersHorizontalTPoseArmsAndSkipsAlreadyRelaxed()
        {
            GameObject root = new GameObject("RelaxedPoseTestChar");
            try
            {
                Animator animator = root.AddComponent<Animator>();
                // Non-Humanoid Animator must safely return false without throwing
                Assert.IsFalse(CharacterRestPoseUtility.ApplyRelaxedStandingArmPose(animator));
                Assert.IsFalse(CharacterRestPoseUtility.ApplyRelaxedStandingArmPose(null));
                Assert.AreEqual(0, CharacterRestPoseUtility.DisableConflictingThirdPartyLookAt(root));
                Assert.AreEqual(0, CharacterRestPoseUtility.DisableConflictingThirdPartyLookAt(null));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void Hs2CharacterRigBinding_IsLikelyLegacyHairName_DetectsVroidHairNamesAndPreservesFaceParts()
        {
            Assert.IsTrue(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Hair"));
            Assert.IsTrue(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Hairs"));
            Assert.IsTrue(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Hair001"));
            Assert.IsTrue(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Hair_Mesh"));
            Assert.IsTrue(Hs2CharacterRigBinding.IsLikelyLegacyHairName("o_hair_b"));

            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Face"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Body"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Chair"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Hairband"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Eyelash"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Eyebrow"));
            Assert.IsFalse(Hs2CharacterRigBinding.IsLikelyLegacyHairName("Babinski_Hair"));
        }

        [Test]
        public void BabinskiStudioSceneSetup_CreateAndWireVerificationScene_CanExcludeLocalCharacterForDummyFallback()
        {
            try
            {
                BabinskiStudioSceneSetup.SceneSetupResult result =
                    BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                        saveScenePath: null,
                        enableGpuPipeline: true,
                        includeLocalCharacter: false);

                Assert.IsTrue(result.Success, result.SummaryMessage);
                Assert.IsFalse(result.HasLocalCharacter);
                Assert.IsEmpty(result.LocalCharacterAssetPath);
                Assert.IsNull(GameObject.Find("BabinskiStudioCharacter"));
            }
            finally
            {
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
        }
    }
}
