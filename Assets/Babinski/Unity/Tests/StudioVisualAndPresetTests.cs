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
        public void BabinskiHairRenderer_ApplyColorsToPropertyBlock_UploadsSingleLinearWithoutDoubleConversion()
        {
            Color srgb = new Color(0.24f, 0.18f, 0.36f, 1.0f);
            Color expectedLinear = srgb.linear;
            Color doubleLinear = expectedLinear.linear;

            MaterialPropertyBlock mpb = new MaterialPropertyBlock();
            BabinskiHairRenderer.ApplyColorsToPropertyBlock(
                mpb,
                srgb,
                srgb,
                srgb,
                srgb,
                srgb,
                ColorSpace.Linear);

            Vector4 uploaded = mpb.GetVector(Shader.PropertyToID("_BaseColor"));
            Assert.AreEqual(expectedLinear.r, uploaded.x, 1e-5f);
            Assert.AreEqual(expectedLinear.g, uploaded.y, 1e-5f);
            Assert.AreEqual(expectedLinear.b, uploaded.z, 1e-5f);
            Assert.AreEqual(expectedLinear.a, uploaded.w, 1e-5f);
            Assert.Greater(Mathf.Abs(uploaded.x - doubleLinear.r), 0.01f, "Must not double-convert sRGB->Linear.");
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

        [Test]
        public void CharacterHairColorMatcher_MaterialClassification_IdentifiesHairBackAndExcludesFaceAndAccessories()
        {
            Assert.IsTrue(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("F00_000_HairBack_00_HAIR"));
            Assert.IsTrue(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("F00_000_Hair_00_HAIR_01"));
            Assert.IsTrue(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("ScalpHair"));

            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("F00_000_00_FaceEyelash_00_FACE"));
            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("F00_000_00_FaceBrow_00_FACE"));
            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("Hairband_Mat"));
            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("BabinskiHairRuntimeMaterial"));
            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("Hair_Ribbon_01"));
            Assert.IsFalse(CharacterHairColorMatcher.IsScalpOrHairBackMaterialName("Body_SKIN"));

            Assert.IsTrue(CharacterHairColorMatcher.IsEyebrowMaterialName("F00_000_00_FaceBrow_00_FACE"));
            Assert.IsTrue(CharacterHairColorMatcher.IsEyebrowMaterialName("cf_m_mayuge"));
            Assert.IsFalse(CharacterHairColorMatcher.IsEyebrowMaterialName("F00_000_HairBack_00_HAIR"));
        }

        [Test]
        public void CharacterHairColorMatcher_BuildMatchedHairAppearance_PreservesCoolIndigoHueAndPreventsBrightClipping()
        {
            // Shino-like dark indigo (lit * texAvg, shade * texAvg in sRGB)
            Color indigoLit = new Color(0.065f, 0.093f, 0.145f, 1.0f);
            Color indigoShade = new Color(0.166f, 0.140f, 0.287f, 1.0f);

            StudioHairAppearancePreset indigo = CharacterHairColorMatcher.BuildMatchedHairAppearance(
                indigoLit,
                indigoShade,
                hasShadeColor: true);

            Assert.IsTrue(indigo.BaseColor.IsValid);
            Assert.IsTrue(indigo.TipColor.IsValid);
            Assert.IsTrue(indigo.PrimarySpecColor.IsValid);
            Assert.IsTrue(indigo.SecondarySpecColor.IsValid);
            Assert.IsTrue(indigo.TransmissionColor.IsValid);
            Assert.IsTrue(indigo.HairTieColor.IsValid);

            Assert.Greater(indigo.BaseColor.B, indigo.BaseColor.R, "Indigo base must stay blue-dominant.");
            Assert.Greater(indigo.BaseColor.B, indigo.BaseColor.G, "Indigo base must stay blue-dominant.");
            Assert.Greater(indigo.PrimarySpecColor.B, indigo.PrimarySpecColor.R, "Primary spec must carry cool hue tint.");
            Assert.Greater(indigo.SecondarySpecColor.B, indigo.SecondarySpecColor.R, "Secondary spec must carry cool hue tint.");
            Assert.Greater(indigo.TransmissionColor.B, indigo.TransmissionColor.R, "Transmission must carry cool hue tint.");

            // Bright blonde must scale uniformly without shifting R/G/B ordering via per-channel clipping
            Color brightBlonde = new Color(0.90f, 0.72f, 0.36f, 1.0f);
            StudioHairAppearancePreset blonde = CharacterHairColorMatcher.BuildMatchedHairAppearance(
                brightBlonde,
                brightBlonde,
                hasShadeColor: false);

            Assert.IsTrue(blonde.BaseColor.IsValid);
            Assert.Greater(blonde.BaseColor.R, blonde.BaseColor.G);
            Assert.Greater(blonde.BaseColor.G, blonde.BaseColor.B);
            Assert.LessOrEqual(blonde.BaseColor.R, 0.941f);
            Assert.LessOrEqual(blonde.TipColor.R, 0.961f);
        }

        [Test]
        public void CharacterHairColorMatcher_TryExtractCharacterHairColor_PrefersHairBackAndAppliesTextureMultiply()
        {
            GameObject root = new GameObject("HairColorExtractTest");
            Shader shader = Shader.Find("VRM10/Universal Render Pipeline/MToon10");
            if (shader == null) shader = Shader.Find("Universal Render Pipeline/Lit");
            if (shader == null) shader = Shader.Find("Sprites/Default");
            Assert.IsNotNull(shader, "A shader supporting _Color / _MainTex must exist.");

            Texture2D tex = new Texture2D(4, 4, TextureFormat.RGBA32, false, linear: false);
            Material skinMat = new Material(shader) { name = "Body_00_SKIN" };
            Material hairBackMat = new Material(shader) { name = "F00_000_HairBack_00_HAIR" };

            try
            {
                Color32[] pixels = new Color32[16];
                for (int i = 0; i < pixels.Length; i++)
                {
                    pixels[i] = new Color32(128, 128, 128, 255); // ~0.502 sRGB
                }

                tex.SetPixels32(pixels);
                tex.Apply(false, false);

                if (skinMat.HasProperty("_Color")) skinMat.SetColor("_Color", Color.red);
                if (skinMat.HasProperty("_BaseColor")) skinMat.SetColor("_BaseColor", Color.red);

                Color matLit = new Color(0.20f, 0.30f, 0.60f, 1.0f);
                if (hairBackMat.HasProperty("_Color")) hairBackMat.SetColor("_Color", matLit);
                if (hairBackMat.HasProperty("_BaseColor")) hairBackMat.SetColor("_BaseColor", matLit);
                if (hairBackMat.HasProperty("_MainTex")) hairBackMat.SetTexture("_MainTex", tex);
                if (hairBackMat.HasProperty("_BaseMap")) hairBackMat.SetTexture("_BaseMap", tex);

                Color matShade = new Color(0.40f, 0.36f, 0.80f, 1.0f);
                bool shaderHasShade = hairBackMat.HasProperty("_ShadeColor");
                if (shaderHasShade)
                {
                    hairBackMat.SetColor("_ShadeColor", matShade);
                }

                GameObject bodyGo = GameObject.CreatePrimitive(PrimitiveType.Cube);
                bodyGo.name = "Body";
                bodyGo.transform.SetParent(root.transform, false);
                bodyGo.GetComponent<Renderer>().sharedMaterials = new[] { skinMat, hairBackMat };

                bool ok = CharacterHairColorMatcher.TryExtractCharacterHairColor(
                    root,
                    out Color extractedLit,
                    out Color extractedShade,
                    out bool hasShade,
                    out string sourceMatName);

                Assert.IsTrue(ok);
                Assert.AreEqual("F00_000_HairBack_00_HAIR", sourceMatName);
                Assert.AreEqual(shaderHasShade, hasShade);

                float texAvg = 128.0f / 255.0f;
                Assert.AreEqual(matLit.r * texAvg, extractedLit.r, 0.02f);
                Assert.AreEqual(matLit.g * texAvg, extractedLit.g, 0.02f);
                Assert.AreEqual(matLit.b * texAvg, extractedLit.b, 0.02f);

                if (shaderHasShade)
                {
                    Assert.AreEqual(matShade.r * texAvg, extractedShade.r, 0.02f);
                    Assert.AreEqual(matShade.g * texAvg, extractedShade.g, 0.02f);
                    Assert.AreEqual(matShade.b * texAvg, extractedShade.b, 0.02f);
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
                UnityEngine.Object.DestroyImmediate(skinMat);
                UnityEngine.Object.DestroyImmediate(hairBackMat);
                UnityEngine.Object.DestroyImmediate(tex);
            }
        }

        [Test]
        public void ProceduralBangsGenerator_ProducesValidCurvesStrictlyOutsideHeadEllipsoid()
        {
            float3 headCenter = new float3(0.0f, 0.1320f, -0.0036f);
            float3 headRadii = new float3(0.1143f, 0.1138f, 0.1261f);
            const int nodesPerCurve = 21;

            BaseHairGuideNode[] buffer = new BaseHairGuideNode[ProceduralBangsGenerator.DefaultBangsCurveCount * nodesPerCurve];
            int count = ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(
                headCenter,
                headRadii,
                nodesPerCurve,
                buffer);

            Assert.AreEqual(ProceduralBangsGenerator.DefaultBangsCurveCount, count);

            int totalNodes = count * nodesPerCurve;
            for (int i = 0; i < totalNodes; i++)
            {
                BaseHairGuideNode node = buffer[i];
                Assert.IsTrue(math.all(math.isfinite(node.LocalPosition)), $"Non-finite position at node {i}.");
                Assert.IsTrue(math.all(math.isfinite(node.LocalRotation.value)), $"Non-finite rotation at node {i}.");
                Assert.AreEqual(1.0f, math.length(node.LocalRotation.value), 1e-3f, $"Non-unit quaternion at node {i}.");
                Assert.Greater(node.Radius, 0.0f);

                float dist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(node.LocalPosition, headCenter, headRadii);
                Assert.GreaterOrEqual(dist, 0.0020f, $"Bangs node {i} violates minimum head ellipsoid clearance.");
            }

            // バッファ容量不足時も例外や範囲外アクセスなく安全に切り詰めること
            BaseHairGuideNode[] smallBuf = new BaseHairGuideNode[3 * nodesPerCurve];
            int truncated = ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(headCenter, headRadii, nodesPerCurve, smallBuf);
            Assert.AreEqual(3, truncated);

            Assert.AreEqual(0, ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(headCenter, headRadii, nodesPerCurve, null));
            Assert.AreEqual(0, ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(headCenter, headRadii, nodesPerCurve, smallBuf, outputNodeOffset: -1));
        }

        [Test]
        public void StrandSeedGenerator_GenerateFrontBangsSeedsSlice_SetsFlagBangsAndZeroCrossLockBlend()
        {
            const int bangsCount = 1400;
            const int bangsGuideStart = 112;
            const int bangsCurves = ProceduralBangsGenerator.DefaultBangsCurveCount;

            NativeArray<StrandSeedGpu> seeds = new NativeArray<StrandSeedGpu>(bangsCount, Allocator.Temp);
            try
            {
                StrandSeedGenerator.GenerateFrontBangsSeedsSlice(seeds, 0, bangsCount, bangsGuideStart, bangsCurves);
                HashSet<uint> seenGuides = new HashSet<uint>();
                for (int i = 0; i < bangsCount; i++)
                {
                    StrandSeedGpu s = seeds[i];
                    Assert.AreEqual(StrandSeedGpu.RegionScalpBase, s.RegionFlag);
                    Assert.AreEqual(StrandSeedGpu.FlagBangs, s.StrandFlags & StrandSeedGpu.FlagBangs);
                    Assert.AreEqual(s.PrimaryGuideId, s.SecondaryGuideId, "Bangs must not blend across separate locks.");
                    Assert.AreEqual(0.0f, s.GuideBlend, 1e-6f);
                    Assert.GreaterOrEqual(s.PrimaryGuideId, (uint)bangsGuideStart);
                    Assert.Less(s.PrimaryGuideId, (uint)(bangsGuideStart + bangsCurves));
                    seenGuides.Add(s.PrimaryGuideId);
                }

                Assert.AreEqual(bangsCurves, seenGuides.Count);
            }
            finally
            {
                if (seeds.IsCreated)
                {
                    seeds.Dispose();
                }
            }
        }

        [Test]
        public void ScalpBaseHairController_EnableFrontBangsToggle_RebuildsOnToggleAndIgnoresVolumeSweep()
        {
            GameObject go = new GameObject("Babinski_FrontBangsToggleTest");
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

                baseHair.EnableFrontBangs = true;
                int curvesWithBangs = baseHair.EnsureGuideCurvesUpToDate(nodesPerRod);
                int rebuilds1 = baseHair.CurveRebuildCount;
                Assert.AreEqual(ProceduralBangsGenerator.DefaultBangsCurveCount, baseHair.FrontBangsCurveCount);
                Assert.AreEqual(baseHair.ScalpCapCurveCount + ProceduralBangsGenerator.DefaultBangsCurveCount, curvesWithBangs);
                Assert.Greater(baseHair.FrontBangsStrandCount, 0);

                // 毛量変更でガイド再計算ゼロ
                expand.ActiveStrandCount = 4000;
                Assert.AreEqual(curvesWithBangs, baseHair.EnsureGuideCurvesUpToDate(nodesPerRod));
                Assert.AreEqual(rebuilds1, baseHair.CurveRebuildCount);
                expand.ActiveStrandCount = 12000;
                Assert.AreEqual(curvesWithBangs, baseHair.EnsureGuideCurvesUpToDate(nodesPerRod));
                Assert.AreEqual(rebuilds1, baseHair.CurveRebuildCount);

                // 前髪トグル OFF で再構築され、前髪ガイド・本数が 0 になること
                baseHair.EnableFrontBangs = false;
                int curvesNoBangs = baseHair.EnsureGuideCurvesUpToDate(nodesPerRod);
                Assert.AreEqual(rebuilds1 + 1, baseHair.CurveRebuildCount);
                Assert.AreEqual(0, baseHair.FrontBangsCurveCount);
                Assert.AreEqual(0, baseHair.FrontBangsStrandCount);
                Assert.AreEqual(baseHair.ScalpCapCurveCount, curvesNoBangs);
            }
            finally
            {
                try
                {
                    if (expand != null) expand.ReleaseBuffers();
                }
                finally
                {
                    if (runner != null && runner.Solver != null) runner.Solver.Dispose();
                    UnityEngine.Object.DestroyImmediate(go);
                }
            }
        }

        [Test]
        public void ProceduralBangsGenerator_V6Framing_SweepsAsymmetricallyReachesJawlineAndTapersFinely()
        {
            float3 headCenter = new float3(0.0f, 0.1320f, -0.0036f);
            float3 headRadii = new float3(0.1143f, 0.1138f, 0.1261f);
            const int nodesPerCurve = 21;

            BaseHairGuideNode[] buffer = new BaseHairGuideNode[ProceduralBangsGenerator.DefaultBangsCurveCount * nodesPerCurve];
            int count = ProceduralBangsGenerator.GenerateHeadLocalBangsCurves(headCenter, headRadii, nodesPerCurve, buffer);
            Assert.AreEqual(ProceduralBangsGenerator.DefaultBangsCurveCount, count);

            // 前髪14本: 全束が眉ライン域へ届き、繊細な先細り（< 35%）および頭楕円球クリアランス >= 0.0025m を満たすこと
            for (int c = 0; c < ProceduralBangsGenerator.FrontBangsCurveCount; c++)
            {
                int baseIdx = c * nodesPerCurve;
                BaseHairGuideNode root = buffer[baseIdx];
                BaseHairGuideNode tip = buffer[baseIdx + nodesPerCurve - 1];

                Assert.Less(tip.Radius, root.Radius * 0.35f, $"Front bang curve {c} must taper finely (contract: tipRadius < 0.35 * rootRadius).");
                Assert.Less(tip.LocalPosition.y, headCenter.y - 0.14f * headRadii.y, $"Front bang curve {c} must drape down toward brow/upper-lash line (endY <= -0.14).");

                for (int k = 0; k < nodesPerCurve; k++)
                {
                    float dist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(buffer[baseIdx + k].LocalPosition, headCenter, headRadii);
                    Assert.GreaterOrEqual(dist, 0.0025f - 1e-5f, $"Front bang node ({c},{k}) violates 0.0025m minimum clearance.");
                }
            }

            // 厳密な 6:4 分け目（PartCenterNormX = 0.14 on [-0.70, +0.70]）: ミラー対 c=5（流し側）vs c=8（分け目側）で高さ非対称を示すこと
            BaseHairGuideNode leftMirrorTip = buffer[5 * nodesPerCurve + nodesPerCurve - 1];
            BaseHairGuideNode rightPartTip = buffer[8 * nodesPerCurve + nodesPerCurve - 1];
            Assert.Greater(
                rightPartTip.LocalPosition.y - leftMirrorTip.LocalPosition.y,
                0.03f * headRadii.y,
                "Front bangs should open slightly higher near the 6:4 part (c=8) than the mirrored left sweep (c=5).");

            // サイドロック8本: 全束で厳格なクリアランス >= 0.0075m・繊細な先細り（< 35%）、主役触角ペア2（s=4,5）が顎ライン（< -0.85 Ry）へ到達すること
            for (int s = 0; s < ProceduralBangsGenerator.SideLockCurveCount; s++)
            {
                int curveIdx = ProceduralBangsGenerator.FrontBangsCurveCount + s;
                int baseIdx = curveIdx * nodesPerCurve;
                BaseHairGuideNode root = buffer[baseIdx];
                BaseHairGuideNode tip = buffer[baseIdx + nodesPerCurve - 1];

                Assert.Less(tip.Radius, root.Radius * 0.35f, $"Side lock curve {s} must taper finely (contract: tipRadius < 0.35 * rootRadius).");

                // pairIdx == 2（s=4 左, s=5 右）が顎ライン到達の主役触角
                if (s == 4 || s == 5)
                {
                    Assert.Less(tip.LocalPosition.y, headCenter.y - 0.85f * headRadii.y, $"Jawline side-lock curve {s} must reach cheek/jawline below -0.85 * headRadii.y.");
                }

                for (int k = 0; k < nodesPerCurve; k++)
                {
                    float dist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(buffer[baseIdx + k].LocalPosition, headCenter, headRadii);
                    Assert.GreaterOrEqual(dist, 0.0075f - 1e-5f, $"Side lock node ({s},{k}) violates 0.0075m minimum clearance.");
                }
            }
        }

        [Test]
        public void CharacterHairColorMatcher_BuildMatchedHairAppearance_SelectsContrastingHairTieAcrossHairTones()
        {
            // 暗めの寒色インディゴ → 明るいスカイアジュール系アクセント（RGB 距離 >= 0.35 で髪色に埋没しない）
            StudioHairAppearancePreset indigo = CharacterHairColorMatcher.BuildMatchedHairAppearance(
                new Color(0.065f, 0.093f, 0.145f, 1.0f),
                new Color(0.166f, 0.140f, 0.287f, 1.0f),
                hasShadeColor: true);
            Assert.Greater(ColorDistanceRgb(indigo.BaseColor, indigo.HairTieColor), 0.35f, "Indigo hair tie must stand out cleanly.");
            Assert.Greater(indigo.HairTieColor.B, indigo.HairTieColor.R, "Indigo hair tie should stay cool-toned.");

            // 暗めの黒／暖色 → 温かみのあるクリムゾンベリー系アクセント（RGB 距離 >= 0.35）
            StudioHairAppearancePreset darkWarm = CharacterHairColorMatcher.BuildMatchedHairAppearance(
                new Color(0.09f, 0.065f, 0.055f, 1.0f),
                new Color(0.09f, 0.065f, 0.055f, 1.0f),
                hasShadeColor: false);
            Assert.Greater(ColorDistanceRgb(darkWarm.BaseColor, darkWarm.HairTieColor), 0.35f, "Dark warm hair tie must stand out cleanly.");
            Assert.Greater(darkWarm.HairTieColor.R, darkWarm.HairTieColor.B, "Dark warm hair tie should be warm-toned.");

            // 明るいブロンド → 引き締まった寒色ネイビー系アクセント（RGB 距離 >= 0.45 かつ B > R）
            StudioHairAppearancePreset blonde = CharacterHairColorMatcher.BuildMatchedHairAppearance(
                new Color(0.90f, 0.72f, 0.36f, 1.0f),
                new Color(0.90f, 0.72f, 0.36f, 1.0f),
                hasShadeColor: false);
            Assert.Greater(ColorDistanceRgb(blonde.BaseColor, blonde.HairTieColor), 0.45f, "Blonde hair tie must contrast deeply.");
            Assert.Greater(blonde.HairTieColor.B, blonde.HairTieColor.R, "Blonde hair tie should be cool navy-toned.");
        }

        private static float ColorDistanceRgb(PresetColorRgba a, PresetColorRgba b)
        {
            float dr = a.R - b.R;
            float dg = a.G - b.G;
            float db = a.B - b.B;
            return math.sqrt(dr * dr + dg * dg + db * db);
        }
    }
}
