using System;
using System.Text.RegularExpressions;
using Babinski.Physics.Config;
using Babinski.Unity.Editor;
using Babinski.Unity.Harness;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.TestTools;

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
            Assert.AreEqual(1.2f, defaults.SettleSeconds, 1e-4f);
            Assert.AreEqual(MotionPreset.SuddenTurn90, defaults.MotionPreset);
            Assert.AreEqual(0.52f, defaults.MotionSampleSeconds, 1e-4f);
            Assert.AreEqual(180.0, defaults.TimeoutSeconds, 1e-4);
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

            CaptureCliOptions undefinedNumericPreset = BabinskiStudioCli.ParseCommandLineArgs(new[] { "-babinskiMotionPreset=999" });
            Assert.AreEqual(MotionPreset.SuddenTurn90, undefinedNumericPreset.MotionPreset);
        }

        [Test]
        public void ParseCommandLineArgs_BooleanSeparateFormsUpperClampsAndInvalidWarnings_MatchContracts()
        {
            // 1. ブールフラグ分離形式（false / true / 0 / 1）の正しい消費と上書き、および連続独立フラグの非誤消費
            string[] separateBoolArgs =
            {
                "-babinskiAllowCpuFallback", "true",
                "-babinskiAllowCpuFallback", "false",
                "-babinskiShowHud", "true",
                "-babinskiUseExistingScene", "1",
                "-babinskiUseExistingScene", "0"
            };
            CaptureCliOptions sepBools = BabinskiStudioCli.ParseCommandLineArgs(separateBoolArgs);
            Assert.IsFalse(sepBools.AllowCpuFallback, "Separate '-babinskiAllowCpuFallback false' must consume 'false' and disable the flag.");
            Assert.IsTrue(sepBools.ShowHud, "Separate '-babinskiShowHud true' must enable HUD.");
            Assert.IsFalse(sepBools.UseExistingScene, "Separate '-babinskiUseExistingScene 0' must disable UseExistingScene.");

            CaptureCliOptions standaloneFlags = BabinskiStudioCli.ParseCommandLineArgs(new[]
            {
                "-babinskiUseExistingScene",
                "-babinskiShowHud"
            });
            Assert.IsTrue(standaloneFlags.UseExistingScene);
            Assert.IsTrue(standaloneFlags.ShowHud);

            // 2. 逆側境界クランプおよび分離形式の負数（-5）消費
            string[] otherBoundsArgs =
            {
                "-babinskiWidth", "99999",
                "-babinskiHeight", "50",
                "-babinskiSettleSeconds", "-5",
                "-babinskiMotionSampleSeconds", "0.01",
                "-babinskiTimeoutSeconds", "9999"
            };
            CaptureCliOptions otherBounds = BabinskiStudioCli.ParseCommandLineArgs(otherBoundsArgs);
            Assert.AreEqual(3840, otherBounds.Width);
            Assert.AreEqual(240, otherBounds.Height);
            Assert.AreEqual(0.1f, otherBounds.SettleSeconds, 1e-4f);
            Assert.AreEqual(0.1f, otherBounds.MotionSampleSeconds, 1e-4f);
            Assert.AreEqual(600.0, otherBounds.TimeoutSeconds, 1e-4);

            // 3. 不正ブール・不正数値・欠落値では既定値を維持しつつ警告ログを出力すること
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiAllowCpuFallback"));
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiWidth"));
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiHeight"));
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiSettleSeconds"));
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiMotionSampleSeconds"));
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiTimeoutSeconds"));
            LogAssert.Expect(LogType.Warning, new Regex(@"Missing or empty value for -babinskiWidth"));

            CaptureCliOptions invalidParsed = BabinskiStudioCli.ParseCommandLineArgs(new[]
            {
                "-babinskiAllowCpuFallback=maybe",
                "-babinskiWidth=abc",
                "-babinskiHeight=12.5",
                "-babinskiSettleSeconds=NaN",
                "-babinskiMotionSampleSeconds=Infinity",
                "-babinskiTimeoutSeconds=bad",
                "-babinskiWidth"
            });

            Assert.IsFalse(invalidParsed.AllowCpuFallback);
            Assert.AreEqual(1280, invalidParsed.Width);
            Assert.AreEqual(720, invalidParsed.Height);
            Assert.AreEqual(1.2f, invalidParsed.SettleSeconds, 1e-4f);
            Assert.AreEqual(0.52f, invalidParsed.MotionSampleSeconds, 1e-4f);
            Assert.AreEqual(180.0, invalidParsed.TimeoutSeconds, 1e-4);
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

            string[] invalidPaths =
            {
                "",
                "Logs/Outside.unity",
                "Assets/LocalAssets/../Escape.unity",
                "Assets/LocalAssets/NotAScene.prefab",
                "Assets/.unity",
                // Windows 末尾空白・末尾ドット・空セグメント
                "Assets/LocalAssets/.. /Escape.unity",
                "Assets/LocalAssets/. /Escape.unity",
                "Assets/LocalAssets/Sub /Test.unity",
                "Assets/LocalAssets/Sub./Test.unity",
                "Assets/LocalAssets/Test .unity",
                "Assets/LocalAssets/Test..unity",
                "Assets/LocalAssets/Test.unity ",
                " Assets/LocalAssets/Test.unity",
                "Assets//LocalAssets/Test.unity",
                // 不正文字
                "Assets/LocalAssets/Bad:Name.unity",
                "Assets/LocalAssets/Bad*Name.unity",
                "Assets/LocalAssets/Bad?Name.unity",
                "Assets/LocalAssets/Bad<Name>.unity",
                "Assets/LocalAssets/Bad|Name.unity",
                "Assets/LocalAssets/Bad\"Name.unity",
                "Assets/LocalAssets/Bad\tName.unity",
                // Windows 予約デバイス名（単一・複数ドット・フォルダ名）
                "Assets/LocalAssets/CON.unity",
                "Assets/LocalAssets/CON.foo.unity",
                "Assets/LocalAssets/NUL.unity",
                "Assets/CON/Test.unity",
                "Assets/LocalAssets/com1.extra.unity"
            };

            for (int i = 0; i < invalidPaths.Length; i++)
            {
                Assert.IsFalse(
                    BabinskiStudioSceneSetup.ValidateSceneAssetPath(invalidPaths[i], out _, out string invalidErr),
                    $"Invalid scene path #{i} ('{invalidPaths[i]}') must be rejected.");
                Assert.IsNotEmpty(invalidErr);
            }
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
                Assert.IsTrue(result.MainCamera.allowMSAA);
                Assert.AreEqual(38.0f, result.MainCamera.fieldOfView, 1e-4f);
                Assert.AreEqual(0.05f, result.MainCamera.nearClipPlane, 1e-4f);
                Assert.AreEqual(50.0f, result.MainCamera.farClipPlane, 1e-4f);
                Assert.IsNotNull(result.Bootstrap);
                Assert.IsTrue(result.HasComputeShader, "StrandExpand.compute must be resolved.");
                Assert.IsTrue(result.HasHairShader, "BabinskiHair.shader must be resolved.");

                GameObject keyGo = GameObject.Find("Key Directional Light");
                GameObject rimGo = GameObject.Find("Rim Directional Light");
                Assert.IsNotNull(keyGo, "Key Directional Light must be created.");
                Assert.IsNotNull(rimGo, "Rim Directional Light must be created.");

                Light keyLight = keyGo.GetComponent<Light>();
                Light rimLight = rimGo.GetComponent<Light>();
                Assert.IsNotNull(keyLight);
                Assert.IsNotNull(rimLight);
                Assert.AreEqual(LightType.Directional, keyLight.type);
                Assert.AreEqual(1.35f, keyLight.intensity, 1e-4f);
                Assert.AreEqual(LightShadows.Soft, keyLight.shadows);
                Assert.AreEqual(LightType.Directional, rimLight.type);
                Assert.AreEqual(0.85f, rimLight.intensity, 1e-4f);
                Assert.AreEqual(LightShadows.None, rimLight.shadows);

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

        [Test]
        public void BabinskiStudioSceneSetup_RejectsMissingOrMismatchedSerializedPropertiesAndInvalidSavePaths()
        {
            try
            {
                // 1. 不正パスは即座に Success=false で拒否すること
                BabinskiStudioSceneSetup.SceneSetupResult badPathResult =
                    BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                        saveScenePath: "Assets/LocalAssets/.. /Escape.unity",
                        enableGpuPipeline: true);
                Assert.IsFalse(badPathResult.Success);
                Assert.IsNotEmpty(badPathResult.SummaryMessage);

                // 2. SerializedProperty 未検出・型不一致は false＋エラー文で失敗を報告すること
                BabinskiStudioSceneSetup.SceneSetupResult valid =
                    BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                        saveScenePath: null,
                        enableGpuPipeline: true);
                Assert.IsTrue(valid.Success, valid.SummaryMessage);

                SerializedObject serialized = new SerializedObject(valid.Bootstrap);

                LogAssert.Expect(LogType.Warning, new Regex(@"_nonExistentObjectProp"));
                Assert.IsFalse(BabinskiStudioSceneSetup.TrySetObjectReference(serialized, "_nonExistentObjectProp", null, out string missingObjErr));
                Assert.IsNotEmpty(missingObjErr);

                LogAssert.Expect(LogType.Warning, new Regex(@"_nonExistentBoolProp"));
                Assert.IsFalse(BabinskiStudioSceneSetup.TrySetBoolValue(serialized, "_nonExistentBoolProp", true, out string missingBoolErr));
                Assert.IsNotEmpty(missingBoolErr);

                LogAssert.Expect(LogType.Warning, new Regex(@"_targetCamera"));
                Assert.IsFalse(BabinskiStudioSceneSetup.TrySetBoolValue(serialized, "_targetCamera", true, out string wrongTypeBoolErr));
                Assert.IsNotEmpty(wrongTypeBoolErr);

                LogAssert.Expect(LogType.Warning, new Regex(@"_enableGpuStrandPipeline"));
                Assert.IsFalse(BabinskiStudioSceneSetup.TrySetObjectReference(serialized, "_enableGpuStrandPipeline", null, out string wrongTypeObjErr));
                Assert.IsNotEmpty(wrongTypeObjErr);
            }
            finally
            {
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
        }

        [Test]
        public void ResolveCaptureMsaaSamples_AndRenderPipelineDescription_MatchEnvironmentContracts()
        {
            Assert.AreEqual(1, BabinskiStudioCli.ResolveCaptureMsaaSamples(128, 72, requestedMsaa: 1));
            Assert.AreEqual(1, BabinskiStudioCli.ResolveCaptureMsaaSamples(128, 72, requestedMsaa: 0));

            RenderTextureDescriptor probeDesc = new RenderTextureDescriptor(128, 72, RenderTextureFormat.ARGB32, 24)
            {
                msaaSamples = 4,
                sRGB = QualitySettings.activeColorSpace == ColorSpace.Linear,
                useMipMap = false,
                autoGenerateMips = false
            };
            int hwSupported = SystemInfo.GetRenderTextureSupportedMSAASampleCount(probeDesc);
            int expected4x = hwSupported >= 4 ? 4 : (hwSupported >= 2 ? 2 : 1);
            int resolved4x = BabinskiStudioCli.ResolveCaptureMsaaSamples(128, 72, requestedMsaa: 4);
            Assert.AreEqual(expected4x, resolved4x, $"ResolveCaptureMsaaSamples(4) must match hardware capability (supported={hwSupported}).");

            string rpDesc = BabinskiStudioCli.DescribeActiveRenderPipeline(out bool isSrp);
            Assert.IsNotEmpty(rpDesc);
            Assert.AreEqual(GraphicsSettings.currentRenderPipeline != null, isSrp);
        }

        [Test]
        public void BabinskiCliCaptureHook_CanBeAttachedAsRuntimeComponent()
        {
            Assert.AreEqual(
                "Babinski.Unity",
                typeof(BabinskiCliCaptureHook).Assembly.GetName().Name,
                "BabinskiCliCaptureHook must live in the runtime Babinski.Unity assembly so AddComponent succeeds in Play Mode.");

            DefaultExecutionOrder orderAttr = (DefaultExecutionOrder)Attribute.GetCustomAttribute(
                typeof(BabinskiCliCaptureHook),
                typeof(DefaultExecutionOrder));
            Assert.IsNotNull(orderAttr, "BabinskiCliCaptureHook must declare [DefaultExecutionOrder(1000)].");
            Assert.AreEqual(1000, orderAttr.order);

            GameObject go = new GameObject("BabinskiHookAttachCheck")
            {
                hideFlags = HideFlags.HideAndDontSave
            };
            try
            {
                BabinskiCliCaptureHook hook = go.AddComponent<BabinskiCliCaptureHook>();
                Assert.IsNotNull(hook, "AddComponent<BabinskiCliCaptureHook>() must succeed (must not be an Editor-only script).");
                hook.SetCallback(() => { });
                hook.ClearCallback();
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void BabinskiHairShader_CompilesWithoutErrors()
        {
            Shader hairShader = AssetDatabase.LoadAssetAtPath<Shader>(BabinskiStudioSceneSetup.HairRibbonShaderAssetPath);
            Assert.IsNotNull(hairShader, $"Hair shader asset not found at '{BabinskiStudioSceneSetup.HairRibbonShaderAssetPath}'.");
            Assert.IsFalse(
                ShaderUtil.ShaderHasError(hairShader),
                "BabinskiHair.shader must compile without shader errors (e.g. URP 17 HLSL symbol collisions).");
        }

        [Test]
        public void CaptureCameraToTexture2D_ValidatesArguments()
        {
            Assert.Throws<ArgumentNullException>(() =>
                BabinskiStudioCli.CaptureCameraToTexture2D(null, 128, 72, requestedMsaa: 1, out _));

            GameObject camGo = new GameObject("BabinskiArgCheckCam");
            try
            {
                Camera cam = camGo.AddComponent<Camera>();
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BabinskiStudioCli.CaptureCameraToTexture2D(cam, 0, 72, requestedMsaa: 1, out _));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BabinskiStudioCli.CaptureCameraToTexture2D(cam, 128, -1, requestedMsaa: 1, out _));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(camGo);
            }
        }

        [Test]
        public void CaptureCameraToTexture2D_MsaaAndNonMsaaResolve_CapturesWhiteClearAndBlackGeometryWithoutFlatBlack()
        {
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                Assert.Ignore("GraphicsDeviceType.Null (-nographics) cannot render to RenderTexture.");
                return;
            }

            GameObject camGo = null;
            GameObject quadGo = null;
            Material blackMat = null;
            Texture2D tex4x = null;
            Texture2D tex1x = null;
            RenderTexture prevActive = RenderTexture.active;

            try
            {
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

                camGo = new GameObject("BabinskiCaptureTestCamera");
                Camera cam = camGo.AddComponent<Camera>();
                cam.transform.position = Vector3.zero;
                cam.transform.rotation = Quaternion.identity;
                cam.fieldOfView = 60.0f;
                cam.nearClipPlane = 0.1f;
                cam.farClipPlane = 20.0f;
                cam.clearFlags = CameraClearFlags.SolidColor;
                cam.backgroundColor = Color.white;
                cam.allowMSAA = true;

                quadGo = GameObject.CreatePrimitive(PrimitiveType.Quad);
                quadGo.transform.position = new Vector3(0.0f, 0.0f, 2.0f);
                quadGo.transform.localScale = new Vector3(1.5f, 1.5f, 1.0f);

                Shader shader = Shader.Find("Sprites/Default");
                if (shader == null) shader = Shader.Find("Hidden/Internal-Colored");
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Unlit");
                Assert.IsNotNull(shader, "A built-in/URP compatible unlit shader must exist for capture verification.");

                blackMat = new Material(shader) { hideFlags = HideFlags.HideAndDontSave };
                if (blackMat.HasProperty("_Color")) blackMat.SetColor("_Color", Color.black);
                if (blackMat.HasProperty("_BaseColor")) blackMat.SetColor("_BaseColor", Color.black);
                quadGo.GetComponent<Renderer>().sharedMaterial = blackMat;

                // 1. MSAA 経路の直接検証（GPU が 4x/2x MSAA 対応なら実際に >1x MSAA Resolve 経路を通過したことを厳格 assert）
                int expectedMsaa = BabinskiStudioCli.ResolveCaptureMsaaSamples(128, 72, requestedMsaa: 4);
                tex4x = BabinskiStudioCli.CaptureCameraToTexture2D(cam, 128, 72, requestedMsaa: 4, out int actual4x);
                Assert.IsNotNull(tex4x);
                Assert.AreEqual(expectedMsaa, actual4x, $"CaptureCameraToTexture2D must execute with expected MSAA sample count ({expectedMsaa}x).");
                if (expectedMsaa > 1)
                {
                    Assert.Greater(actual4x, 1, "Hardware supports MSAA; capture must actually exercise the MSAA resolve path.");
                }

                Assert.AreEqual(128, tex4x.width);
                Assert.AreEqual(72, tex4x.height);
                Assert.IsNull(cam.targetTexture, "Camera.targetTexture must be restored after capture.");
                Assert.IsTrue(cam.allowMSAA, "Camera.allowMSAA must be restored after capture.");
                Assert.AreEqual(prevActive, RenderTexture.active, "RenderTexture.active must be restored after capture.");

                PixelAnalysisResult analysis4x = BabinskiStudioCli.AnalyzeCapturedPixels(tex4x.GetPixels32());
                Assert.IsFalse(analysis4x.IsFlatImage, $"MSAA ({actual4x}x) capture must not be flat/blank (luma {analysis4x.MinLuminance:F3}..{analysis4x.MaxLuminance:F3}).");
                Assert.Greater(analysis4x.MaxLuminance, 0.90f, "White clear background must read back bright (not black 0.0).");
                Assert.Greater(analysis4x.BrightPixelRatio, 0.30f, $"Expected white background ratio > 30%, got {analysis4x.BrightPixelRatio:P2}.");
                Assert.Greater(analysis4x.DarkPixelRatio, 0.05f, $"Expected black quad foreground ratio > 5%, got {analysis4x.DarkPixelRatio:P2}.");

                // 2. 1x 非 MSAA 直描画（リトライ経路と同一）
                tex1x = BabinskiStudioCli.CaptureCameraToTexture2D(cam, 128, 72, requestedMsaa: 1, out int actual1x);
                Assert.IsNotNull(tex1x);
                Assert.AreEqual(1, actual1x);
                Assert.IsNull(cam.targetTexture);
                Assert.IsTrue(cam.allowMSAA);
                Assert.AreEqual(prevActive, RenderTexture.active);

                PixelAnalysisResult analysis1x = BabinskiStudioCli.AnalyzeCapturedPixels(tex1x.GetPixels32());
                Assert.IsFalse(analysis1x.IsFlatImage, $"1x non-MSAA capture must not be flat/blank (luma {analysis1x.MinLuminance:F3}..{analysis1x.MaxLuminance:F3}).");
                Assert.Greater(analysis1x.MaxLuminance, 0.90f, "White clear background must read back bright in 1x non-MSAA path.");
                Assert.Greater(analysis1x.BrightPixelRatio, 0.30f);
                Assert.Greater(analysis1x.DarkPixelRatio, 0.05f);
            }
            finally
            {
                RenderTexture.active = prevActive;
                if (tex4x != null) UnityEngine.Object.DestroyImmediate(tex4x);
                if (tex1x != null) UnityEngine.Object.DestroyImmediate(tex1x);
                if (blackMat != null) UnityEngine.Object.DestroyImmediate(blackMat);
                if (quadGo != null) UnityEngine.Object.DestroyImmediate(quadGo);
                if (camGo != null) UnityEngine.Object.DestroyImmediate(camGo);
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
        }

        [Test]
        public void ParseCommandLineArgs_GifOptionsDefaultsAreDisabledAndParsesAllGifFlags()
        {
            CaptureCliOptions defaults = BabinskiStudioCli.ParseCommandLineArgs(null);
            Assert.IsFalse(defaults.CaptureGif);
            Assert.IsFalse(defaults.GifOnly);
            Assert.IsFalse(BabinskiStudioCli.IsGifCaptureRequested(defaults));
            Assert.AreEqual(25, defaults.GifFps);
            Assert.AreEqual(3.0f, defaults.GifDurationSeconds, 1e-4f);
            Assert.AreEqual(1280, defaults.GifWidth);
            Assert.AreEqual(720, defaults.GifHeight);
            Assert.AreEqual(string.Empty, defaults.GifFileName);
            Assert.AreEqual(string.Empty, defaults.GifCamera);
            Assert.Less(defaults.GifPreRollSeconds, 0.0f);
            Assert.AreEqual("motion_SuddenTurn90.gif", BabinskiStudioCli.ResolveGifFileName(defaults));

            string[] args =
            {
                "-babinskiCaptureGif",
                "-babinskiGifOnly=true",
                "-babinskiGifFps=20",
                "-babinskiGifDuration", "2.5",
                "-babinskiGifWidth=960",
                "-babinskiGifHeight", "540",
                "-babinskiGifFileName=custom_turn.gif",
                "-babinskiGifCamera=ThreeQuarter",
                "-babinskiGifPreRollSeconds=1.5",
                "-babinskiMotionPreset=JumpLanding"
            };

            CaptureCliOptions parsed = BabinskiStudioCli.ParseCommandLineArgs(args);
            Assert.IsTrue(parsed.CaptureGif);
            Assert.IsTrue(parsed.GifOnly);
            Assert.IsTrue(BabinskiStudioCli.IsGifCaptureRequested(parsed));
            Assert.AreEqual(20, parsed.GifFps);
            Assert.AreEqual(2.5f, parsed.GifDurationSeconds, 1e-4f);
            Assert.AreEqual(960, parsed.GifWidth);
            Assert.AreEqual(540, parsed.GifHeight);
            Assert.AreEqual("custom_turn.gif", parsed.GifFileName);
            Assert.AreEqual("custom_turn.gif", BabinskiStudioCli.ResolveGifFileName(parsed));
            Assert.AreEqual("ThreeQuarter", parsed.GifCamera);
            Assert.AreEqual(1.5f, parsed.GifPreRollSeconds, 1e-4f);
            Assert.IsTrue(BabinskiStudioCli.ValidateGifOptions(parsed, out string err), err);

            CaptureCliOptions autoName = parsed;
            autoName.GifFileName = string.Empty;
            Assert.AreEqual("motion_JumpLanding.gif", BabinskiStudioCli.ResolveGifFileName(autoName));
        }

        [Test]
        public void ValidateGifOptions_RejectsOutOfRangeValuesExcessiveFramesPathTraversalAndInvalidCamera()
        {
            // Non-GIF options ignore invalid unused GIF parameters
            CaptureCliOptions disabled = CaptureCliOptions.Default;
            disabled.GifFps = 99;
            Assert.IsTrue(BabinskiStudioCli.ValidateGifOptions(disabled, out _));

            // FPS out of range
            CaptureCliOptions badFpsLow = CaptureCliOptions.Default;
            badFpsLow.GifOnly = true;
            badFpsLow.GifFps = 9;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badFpsLow, out _));

            CaptureCliOptions badFpsHigh = CaptureCliOptions.Default;
            badFpsHigh.GifOnly = true;
            badFpsHigh.GifFps = 31;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badFpsHigh, out _));

            // Duration out of range (below min 0.5s / above max 10.0s)
            CaptureCliOptions badDur = CaptureCliOptions.Default;
            badDur.GifOnly = true;
            badDur.GifDurationSeconds = 0.2f;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badDur, out _));

            CaptureCliOptions badDurHigh = CaptureCliOptions.Default;
            badDurHigh.GifOnly = true;
            badDurHigh.GifDurationSeconds = 10.5f;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badDurHigh, out _));

            CaptureCliOptions badWidth = CaptureCliOptions.Default;
            badWidth.GifOnly = true;
            badWidth.GifWidth = 200;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badWidth, out _));

            CaptureCliOptions badHeight = CaptureCliOptions.Default;
            badHeight.GifOnly = true;
            badHeight.GifHeight = 1440;
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badHeight, out _));

            // Unparseable numeric value flagged during CLI parsing
            LogAssert.Expect(LogType.Warning, new Regex(@"-babinskiGifFps"));
            CaptureCliOptions unparseableFps = BabinskiStudioCli.ParseCommandLineArgs(new[] { "-babinskiGifOnly", "-babinskiGifFps=abc" });
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(unparseableFps, out _));

            // File name traversal / invalid extension / Windows reserved name
            string[] badNames =
            {
                "../escape.gif",
                "sub/out.gif",
                @"sub\out.gif",
                "out.png",
                "CON.gif",
                "CON.extra.gif",
                "bad:name.gif",
                "trailing.gif "
            };
            for (int i = 0; i < badNames.Length; i++)
            {
                CaptureCliOptions badNameOpt = CaptureCliOptions.Default;
                badNameOpt.GifOnly = true;
                badNameOpt.GifFileName = badNames[i];
                Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badNameOpt, out _), $"Expected rejection for '{badNames[i]}'.");
            }

            // Camera preset validation
            CaptureCliOptions validDefaultCam = CaptureCliOptions.Default;
            validDefaultCam.GifOnly = true;
            validDefaultCam.GifCamera = "Default";
            Assert.IsTrue(BabinskiStudioCli.ValidateGifOptions(validDefaultCam, out string camErr), camErr);

            CaptureCliOptions badCam = CaptureCliOptions.Default;
            badCam.GifOnly = true;
            badCam.GifCamera = "NotACamera";
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(badCam, out _));

            CaptureCliOptions numericCam = CaptureCliOptions.Default;
            numericCam.GifOnly = true;
            numericCam.GifCamera = "1";
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(numericCam, out _));

            CaptureCliOptions commaCam = CaptureCliOptions.Default;
            commaCam.GifOnly = true;
            commaCam.GifCamera = "Side, ThreeQuarter";
            Assert.IsFalse(BabinskiStudioCli.ValidateGifOptions(commaCam, out _));
        }

        [Test]
        public void ComputeGifSimulationStepping_NeverExceedsPhysicsMaxSubstepWindowForAllValidFps()
        {
            SolverConfig defaultCfg = SolverConfig.Default;
            float maxPhysicsWindowSec = defaultCfg.MaxSubstepsPerFrame * defaultCfg.FixedSubstepDt;
            const float runnerDtClampSec = 0.05f;

            for (int fps = 10; fps <= 30; fps++)
            {
                BabinskiStudioCli.ComputeGifSimulationStepping(fps, out int captureFramerate, out int intervalFrames);
                Assert.GreaterOrEqual(intervalFrames, 2, $"fps={fps}");
                Assert.AreEqual(fps * intervalFrames, captureFramerate, $"fps={fps}");
                Assert.GreaterOrEqual(captureFramerate, 48, $"fps={fps} captureFramerate={captureFramerate}");
                Assert.LessOrEqual(captureFramerate, 72, $"fps={fps} captureFramerate={captureFramerate}");

                float simDt = 1.0f / captureFramerate;
                Assert.LessOrEqual(simDt, maxPhysicsWindowSec + 1e-6f, $"fps={fps} simDt={simDt}");
                Assert.LessOrEqual(simDt, runnerDtClampSec, $"fps={fps} simDt={simDt}");
            }
        }

        [Test]
        public void VerificationCaptureReport_JsonUtilityRoundTrip_PreservesGifPathAndMetadata()
        {
            VerificationCaptureReport original = new VerificationCaptureReport
            {
                Status = "PASS",
                ExitCode = 0,
                MotionPreset = "SuddenTurn90",
                GifPath = "output/motion_SuddenTurn90.gif",
                GifInfo = new GifCaptureMetadata
                {
                    Enabled = true,
                    FileName = "motion_SuddenTurn90.gif",
                    FilePath = "output/motion_SuddenTurn90.gif",
                    Width = 1280,
                    Height = 720,
                    Fps = 25,
                    FrameCount = 75,
                    DurationSeconds = 3.0f,
                    FileSizeBytes = 2345678L,
                    EncodeMilliseconds = 1420L,
                    CameraPreset = "Default",
                    CaptureMsaaSamples = 4,
                    PaletteColorCount = 255
                }
            };

            string json = JsonUtility.ToJson(original);
            VerificationCaptureReport roundTripped = JsonUtility.FromJson<VerificationCaptureReport>(json);

            Assert.AreEqual(original.GifPath, roundTripped.GifPath);
            Assert.IsTrue(roundTripped.GifInfo.Enabled);
            Assert.AreEqual("motion_SuddenTurn90.gif", roundTripped.GifInfo.FileName);
            Assert.AreEqual(1280, roundTripped.GifInfo.Width);
            Assert.AreEqual(720, roundTripped.GifInfo.Height);
            Assert.AreEqual(25, roundTripped.GifInfo.Fps);
            Assert.AreEqual(75, roundTripped.GifInfo.FrameCount);
            Assert.AreEqual(3.0f, roundTripped.GifInfo.DurationSeconds, 1e-4f);
            Assert.AreEqual(2345678L, roundTripped.GifInfo.FileSizeBytes);
            Assert.AreEqual(1420L, roundTripped.GifInfo.EncodeMilliseconds);
            Assert.AreEqual("Default", roundTripped.GifInfo.CameraPreset);
            Assert.AreEqual(4, roundTripped.GifInfo.CaptureMsaaSamples);
            Assert.AreEqual(255, roundTripped.GifInfo.PaletteColorCount);
        }
    }
}
