using Babinski.Unity.Editor;
using Babinski.Unity.Harness;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// Unity CLI 検証シーン自動生成およびスクリーンショット撮影ユーティリティの EditMode テスト。
    /// </summary>
    public sealed class BabinskiStudioCliTests
    {
        [Test]
        public void ParseCommandLineArgs_ParsesEqualsAndSeparateFormsAndAppliesDefaults()
        {
            CaptureCliOptions defaults = BabinskiStudioCli.ParseCommandLineArgs(null);
            Assert.AreEqual("Logs/BabinskiVerification", defaults.OutputDirectory);
            Assert.AreEqual(BabinskiStudioSceneSetup.DefaultVerificationScenePath, defaults.SceneAssetPath);
            Assert.AreEqual(1280, defaults.Width);
            Assert.AreEqual(720, defaults.Height);
            Assert.AreEqual(MotionPreset.SuddenTurn90, defaults.MotionPreset);
            Assert.IsFalse(defaults.UseExistingScene);
            Assert.IsFalse(defaults.AllowCpuFallback);
            Assert.IsFalse(defaults.ShowHud);

            string[] args =
            {
                "-batchmode",
                "-babinskiOutDir=Logs/CustomOut",
                "-babinskiScenePath", "Assets/LocalAssets/CustomStudio.unity",
                "-babinskiWidth=1920",
                "-babinskiHeight", "1080",
                "-babinskiSettleSeconds=1.8",
                "-babinskiMotionPreset=FigureEightJogging",
                "-babinskiMotionSampleSeconds=2.5",
                "-babinskiTimeoutSeconds=240",
                "-babinskiUseExistingScene",
                "-babinskiAllowCpuFallback=true",
                "-babinskiShowHud=false"
            };

            CaptureCliOptions parsed = BabinskiStudioCli.ParseCommandLineArgs(args);
            Assert.AreEqual("Logs/CustomOut", parsed.OutputDirectory);
            Assert.AreEqual("Assets/LocalAssets/CustomStudio.unity", parsed.SceneAssetPath);
            Assert.AreEqual(1920, parsed.Width);
            Assert.AreEqual(1080, parsed.Height);
            Assert.AreEqual(1.8f, parsed.SettleSeconds, 1e-4f);
            Assert.AreEqual(MotionPreset.FigureEightJogging, parsed.MotionPreset);
            Assert.AreEqual(2.5f, parsed.MotionSampleSeconds, 1e-4f);
            Assert.AreEqual(240.0, parsed.TimeoutSeconds, 1e-4);
            Assert.IsTrue(parsed.UseExistingScene);
            Assert.IsTrue(parsed.AllowCpuFallback);
            Assert.IsFalse(parsed.ShowHud);
        }

        [Test]
        public void ParseCommandLineArgs_ClampsOutOfRangeValuesAndIgnoresInvalidMotionPreset()
        {
            string[] args =
            {
                "-babinskiWidth=50",
                "-babinskiHeight=99999",
                "-babinskiSettleSeconds=-5",
                "-babinskiMotionSampleSeconds=999",
                "-babinskiTimeoutSeconds=1",
                "-babinskiMotionPreset=NotARealPreset"
            };

            CaptureCliOptions parsed = BabinskiStudioCli.ParseCommandLineArgs(args);
            Assert.AreEqual(320, parsed.Width);
            Assert.AreEqual(2160, parsed.Height);
            Assert.AreEqual(0.1f, parsed.SettleSeconds, 1e-4f);
            Assert.AreEqual(10.0f, parsed.MotionSampleSeconds, 1e-4f);
            Assert.AreEqual(15.0, parsed.TimeoutSeconds, 1e-4);
            Assert.AreEqual(MotionPreset.SuddenTurn90, parsed.MotionPreset);
        }

        [Test]
        public void ValidateSceneAssetPath_AcceptsValidAssetsPathAndRejectsTraversalOrOutsideAssets()
        {
            Assert.IsTrue(
                BabinskiStudioSceneSetup.ValidateSceneAssetPath(
                    "Assets/LocalAssets/BabinskiVerificationStudio.unity",
                    out string normalized,
                    out string err),
                err);
            Assert.AreEqual("Assets/LocalAssets/BabinskiVerificationStudio.unity", normalized);

            Assert.IsTrue(
                BabinskiStudioSceneSetup.ValidateSceneAssetPath(
                    @"Assets\LocalAssets\Sub\Test.unity",
                    out string normalizedWin,
                    out string winErr),
                winErr);
            Assert.AreEqual("Assets/LocalAssets/Sub/Test.unity", normalizedWin);

            Assert.IsFalse(BabinskiStudioSceneSetup.ValidateSceneAssetPath("", out _, out _));
            Assert.IsFalse(BabinskiStudioSceneSetup.ValidateSceneAssetPath("Logs/Outside.unity", out _, out _));
            Assert.IsFalse(BabinskiStudioSceneSetup.ValidateSceneAssetPath("Assets/LocalAssets/../Escape.unity", out _, out _));
            Assert.IsFalse(BabinskiStudioSceneSetup.ValidateSceneAssetPath("Assets/LocalAssets/NotAScene.prefab", out _, out _));
            Assert.IsFalse(BabinskiStudioSceneSetup.ValidateSceneAssetPath("Assets/.unity", out _, out _));
        }

        [Test]
        public void AnalyzeCapturedPixels_DetectsFlatBlankImagesAndValidatesSilhouetteContrast()
        {
            Color32[] flatBlack = new Color32[64];
            for (int i = 0; i < flatBlack.Length; i++)
            {
                flatBlack[i] = new Color32(0, 0, 0, 255);
            }

            PixelAnalysisResult flatRes = BabinskiStudioCli.AnalyzeCapturedPixels(flatBlack);
            Assert.IsTrue(flatRes.IsFlatImage);
            Assert.IsFalse(BabinskiStudioCli.ValidateShotPixels("white_lines", isSilhouette: false, flatRes, out string flatWarn));
            Assert.IsNotEmpty(flatWarn);

            // 白背景 80% + 黒シルエット前景 20% の有効シルエット画像
            Color32[] silhouette = new Color32[100];
            for (int i = 0; i < 80; i++) silhouette[i] = new Color32(255, 255, 255, 255);
            for (int i = 80; i < 100; i++) silhouette[i] = new Color32(0, 0, 0, 255);

            PixelAnalysisResult silRes = BabinskiStudioCli.AnalyzeCapturedPixels(silhouette);
            Assert.IsFalse(silRes.IsFlatImage);
            Assert.AreEqual(0.80f, silRes.BrightPixelRatio, 1e-4f);
            Assert.AreEqual(0.20f, silRes.DarkPixelRatio, 1e-4f);
            Assert.IsTrue(BabinskiStudioCli.ValidateShotPixels("bw_silhouette", isSilhouette: true, silRes, out string silWarn), silWarn);

            // 暗背景＋明線（シルエットモードなのに白背景になっていない異常）はシルエット検証で失敗すること
            Color32[] inverted = new Color32[100];
            for (int i = 0; i < 95; i++) inverted[i] = new Color32(15, 15, 20, 255);
            for (int i = 95; i < 100; i++) inverted[i] = new Color32(240, 240, 245, 255);

            PixelAnalysisResult invRes = BabinskiStudioCli.AnalyzeCapturedPixels(inverted);
            Assert.IsFalse(invRes.IsFlatImage);
            Assert.IsTrue(BabinskiStudioCli.ValidateShotPixels("white_lines", isSilhouette: false, invRes, out _));
            Assert.IsFalse(BabinskiStudioCli.ValidateShotPixels("bw_silhouette", isSilhouette: true, invRes, out string invWarn));
            Assert.IsNotEmpty(invWarn);
        }

        [Test]
        public void CreateAndWireVerificationScene_CreatesCameraLightsAndWiresBootstrapShaders()
        {
            try
            {
                BabinskiStudioSceneSetup.SceneSetupResult result =
                    BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                        saveScenePath: null,
                        enableGpuPipeline: true);

                Assert.IsTrue(result.Success, result.SummaryMessage);
                Assert.IsNotNull(result.MainCamera);
                Assert.AreEqual("MainCamera", result.MainCamera.tag);
                Assert.IsNotNull(result.Bootstrap);
                Assert.IsTrue(result.HasComputeShader, "StrandExpand.compute must be resolved.");
                Assert.IsTrue(result.HasHairShader, "BabinskiHair.shader must be resolved.");

                SerializedObject serialized = new SerializedObject(result.Bootstrap);
                Assert.AreEqual(result.MainCamera, serialized.FindProperty("_targetCamera").objectReferenceValue);
                Assert.IsTrue(serialized.FindProperty("_enableGpuStrandPipeline").boolValue);
                Assert.IsNotNull(serialized.FindProperty("_strandExpandCompute").objectReferenceValue);
                Assert.IsNotNull(serialized.FindProperty("_hairRibbonShader").objectReferenceValue);
            }
            finally
            {
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
        }
    }
}
