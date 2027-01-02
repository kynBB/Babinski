using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// CLI 引数で指定された Babinski 検証スクリーンショット撮影ジョブ設定。
    /// </summary>
    [Serializable]
    public struct CaptureCliOptions
    {
        public string OutputDirectory;
        public string SceneAssetPath;
        public int Width;
        public int Height;
        public float SettleSeconds;
        public MotionPreset MotionPreset;
        public float MotionSampleSeconds;
        public double TimeoutSeconds;
        public bool UseExistingScene;
        public bool AllowCpuFallback;
        public bool ShowHud;

        public static CaptureCliOptions Default => new CaptureCliOptions
        {
            OutputDirectory = "Logs/BabinskiVerification",
            SceneAssetPath = BabinskiStudioSceneSetup.DefaultVerificationScenePath,
            Width = 1280,
            Height = 720,
            SettleSeconds = 1.2f,
            MotionPreset = MotionPreset.SuddenTurn90,
            MotionSampleSeconds = 0.52f,
            TimeoutSeconds = 180.0,
            UseExistingScene = false,
            AllowCpuFallback = false,
            ShowHud = false
        };
    }

    /// <summary>
    /// 撮影した PNG の画素統計（真っ黒／単色ブランク画像の自動検知および白黒シルエットコントラスト確認用）。
    /// </summary>
    [Serializable]
    public struct PixelAnalysisResult
    {
        public int PixelCount;
        public float MinLuminance;
        public float MaxLuminance;
        public float MeanLuminance;
        public float BrightPixelRatio;
        public float DarkPixelRatio;
        public bool IsFlatImage;
    }

    [Serializable]
    public sealed class CapturedShotReport
    {
        public string ShotId;
        public string FileName;
        public string FullPath;
        public bool Captured;
        public bool Skipped;
        public int Width;
        public int Height;
        public float SimulatedTimeSeconds;
        public bool UsedFallbackRender;
        public int CaptureMsaaSamples;
        public bool UsedNonMsaaRetry;
        public string CapturePath;
        public string CameraClearFlags;
        public string CameraBackgroundHex;
        public PixelAnalysisResult Pixels;
        public string Warning;
    }

    [Serializable]
    public sealed class VerificationCaptureReport
    {
        public string Status;
        public int ExitCode;
        public string ErrorMessage;
        public string UnityVersion;
        public string GraphicsDeviceName;
        public string GraphicsDeviceType;
        public bool SupportsComputeShaders;
        public string ActiveRenderPipeline;
        public bool IsSrpActive;
        public string ColorSpace;
        public string ScenePath;
        public string OutputDirectory;
        public string MotionPreset;
        public int RodCount;
        public int SegmentsPerRod;
        public float MaxLengthErrorRatio;
        public bool IsAllFinite;
        public int ActiveStrandCount;
        public int BaseHairStrandCount;
        public int BufferReallocationCount;
        public bool GpuStrandOutputValid;
        public List<CapturedShotReport> Shots = new List<CapturedShotReport>();
    }

    /// <summary>
    /// Unity CLI（-batchmode、-quit なし）および Editor メニューから
    /// 「検証シーン自動生成 -> Play 起動 -> 白い線／GPU ストランド／白黒シルエット（静止＋動作中）の撮影 ->
    ///   capture_report.json 出力 -> Play 終了（ネイティブ解放）-> プロセス終了」を一括実行する自動化ドライバ。
    ///
    /// - Play 突入時の Domain Reload を跨ぐ状態は UnityEditor.SessionState で保持する。
    /// - -nographics 環境は即時検知して非ゼロ終了（exit code 2）し、空白画像の偽陽性やハングを防ぐ。
    /// - BabinskiCliCaptureHook（LateUpdate order 1000）から動的描画キューが生きた同一フレーム内で
    ///   Camera.Render() を同期実行し、完了後に MSAA 時は ResolveAntiAliasedSurface(resolveRt) で
    ///   非 MSAA RenderTexture へ単一解決してから ReadPixels する。
    ///   これにより -batchmode（GameView 非表示）および D3D11/D3D12 の MSAA RT 直接 ReadPixels 真っ黒化を回避する。
    /// </summary>
    [InitializeOnLoad]
    public static class BabinskiStudioCli
    {
        private const string SessionPrefix = "BabinskiStudioCli.";
        private const string KeyActive = SessionPrefix + "Active";
        private const string KeyOptionsJson = SessionPrefix + "OptionsJson";
        private const string KeyStartUtcTicks = SessionPrefix + "StartUtcTicks";
        private const string KeyExitOnComplete = SessionPrefix + "ExitOnComplete";
        private const string KeySavedRunInBackground = SessionPrefix + "SavedRunInBackground";
        private const string KeyHasPendingBatchExit = SessionPrefix + "HasPendingBatchExit";
        private const string KeyPendingBatchExitCode = SessionPrefix + "PendingBatchExitCode";
        private const string KeyExitRequestedUtcTicks = SessionPrefix + "ExitRequestedUtcTicks";

        private const int MaxSettleFrames = 600;
        private const int StallCheckFrames = 60;
        private const int ModeWarmupFrames = 2;
        private const int RenderCallbackTimeoutFrames = 5;
        private const double EditModeExitFallbackSeconds = 10.0;

        private enum CapturePhase
        {
            Idle = 0,
            WaitingForPlayMode = 1,
            InitializingScene = 2,
            SettlingIdle = 3,
            CapturingStaticShots = 4,
            SettlingMotion = 5,
            CapturingMotionShots = 6,
            Finishing = 7
        }

        private enum ShotKind
        {
            WhiteLines = 0,
            GpuStrands = 1,
            BwSilhouette = 2,
            GpuStrandsMotion = 3,
            BwSilhouetteMotion = 4
        }

        private readonly struct ShotSpec
        {
            public readonly ShotKind Kind;
            public readonly string ShotId;
            public readonly string FileName;
            public readonly bool RequiresGpuStrands;
            public readonly bool IsSilhouette;

            public ShotSpec(ShotKind kind, string shotId, string fileName, bool requiresGpuStrands, bool isSilhouette)
            {
                Kind = kind;
                ShotId = shotId;
                FileName = fileName;
                RequiresGpuStrands = requiresGpuStrands;
                IsSilhouette = isSilhouette;
            }
        }

        private static readonly ShotSpec[] StaticShots =
        {
            new ShotSpec(ShotKind.WhiteLines, "white_lines", "01_white_lines.png", requiresGpuStrands: false, isSilhouette: false),
            new ShotSpec(ShotKind.GpuStrands, "gpu_strands", "02_gpu_strands.png", requiresGpuStrands: true, isSilhouette: false),
            new ShotSpec(ShotKind.BwSilhouette, "bw_silhouette", "03_bw_silhouette.png", requiresGpuStrands: true, isSilhouette: true)
        };

        private static readonly ShotSpec[] MotionShots =
        {
            new ShotSpec(ShotKind.GpuStrandsMotion, "gpu_strands_motion", "04_gpu_strands_motion.png", requiresGpuStrands: true, isSilhouette: false),
            new ShotSpec(ShotKind.BwSilhouetteMotion, "bw_silhouette_motion", "05_bw_silhouette_motion.png", requiresGpuStrands: true, isSilhouette: true)
        };

        // Play Mode 内のアクティブ実行状態（Domain Reload 後に SessionState から再初期化）
        private static bool _hooksRegistered;
        private static CapturePhase _phase = CapturePhase.Idle;
        private static CaptureCliOptions _options;
        private static long _startUtcTicks;
        private static bool _exitOnComplete;

        private static PonytailSimulationRunner _runner;
        private static RodDebugVisualizer _visualizer;
        private static BabinskiHairRenderer _hairRenderer;
        private static StrandExpandController _strandExpand;
        private static ScalpBaseHairController _baseHair;
        private static ProceduralHairTieRenderer _hairTie;
        private static DummyBodyMeshRenderer _dummyBody;
        private static DebugOrbitCamera _orbitCamera;
        private static KpiHudOverlay _hud;
        private static Camera _captureCamera;
        private static BabinskiCliCaptureHook _captureHook;

        private static int _phaseStartFrame;
        private static int _currentShotIndex;
        private static bool _shotModeApplied;
        private static int _shotModeAppliedFrame;
        private static bool _captureArmed;
        private static bool _pendingHookCapture;
        private static int _captureArmedFrame;
        private static bool _captureCompletedThisShot;
        private static bool _retryWithNonMsaaRequested;
        private static int _captureAttemptCount;
        private static ShotSpec _activeShotSpec;

        private static VerificationCaptureReport _report;

        static BabinskiStudioCli()
        {
            if (SessionState.GetBool(KeyActive, false) || SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                RestoreStateFromSession();
                RegisterEditorHooks();
            }
        }

        /// <summary>
        /// Unity CLI エントリポイント 1: 検証シーンを自動生成・保存するのみ（-quit 併用可）。
        /// 例: Unity.exe -batchmode -quit -projectPath . -executeMethod Babinski.Unity.Editor.BabinskiStudioCli.SetupVerificationScene
        /// </summary>
        public static void SetupVerificationScene()
        {
            CaptureCliOptions opts = ParseCommandLineArgs(Environment.GetCommandLineArgs());
            if (!opts.AllowCpuFallback)
            {
                BabinskiStudioUrpSetup.UrpSetupResult urpResult = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured();
                if (!urpResult.Success)
                {
                    Debug.LogError(urpResult.SummaryMessage);
                    if (Application.isBatchMode)
                    {
                        EditorApplication.Exit(1);
                    }
                    return;
                }

                Debug.Log(urpResult.SummaryMessage);
            }

            BabinskiStudioSceneSetup.SceneSetupResult result = BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                saveScenePath: opts.SceneAssetPath,
                enableGpuPipeline: !opts.AllowCpuFallback);

            if (result.Success)
            {
                Debug.Log(result.SummaryMessage);
            }
            else
            {
                Debug.LogError(result.SummaryMessage);
            }

            if (Application.isBatchMode)
            {
                EditorApplication.Exit(result.Success ? 0 : 1);
            }
        }

        /// <summary>
        /// Unity CLI エントリポイント 2: 検証シーン自動生成 -> Play 起動 -> 各種モードのスクリーンショット撮影を一括実行する。
        /// 注意: Play Mode 遷移と非同期フレーム進行を待つため、CLI 実行時は -quit を付けずに起動すること（完了時に自動終了）。
        /// </summary>
        public static void CaptureVerificationScreenshots()
        {
            CaptureCliOptions opts = ParseCommandLineArgs(Environment.GetCommandLineArgs());
            StartCaptureJob(opts, exitOnComplete: Application.isBatchMode);
        }

        [MenuItem("Babinski/Studio/Capture Verification Screenshots (Play Mode)")]
        public static void CaptureVerificationScreenshotsMenu()
        {
            StartCaptureJob(CaptureCliOptions.Default, exitOnComplete: false);
        }

        /// <summary>
        /// コマンドライン引数配列（-key=value および -key value 双方に対応）をパースして検証済みオプションを返す。
        /// ブールフラグの分離形式（例: -babinskiAllowCpuFallback false）も正しく消費し、不正値や欠落時は警告ログを出力して既定／現在値を維持する。
        /// </summary>
        public static CaptureCliOptions ParseCommandLineArgs(string[] args)
        {
            CaptureCliOptions opts = CaptureCliOptions.Default;
            if (args == null || args.Length == 0)
            {
                return opts;
            }

            for (int i = 0; i < args.Length; i++)
            {
                string raw = args[i];
                if (string.IsNullOrEmpty(raw) || raw[0] != '-')
                {
                    continue;
                }

                string key;
                string value = null;
                int eq = raw.IndexOf('=');
                if (eq > 0)
                {
                    key = raw.Substring(0, eq);
                    value = raw.Substring(eq + 1);
                }
                else
                {
                    key = raw;
                }

                if (key.Equals("-babinskiUseExistingScene", StringComparison.OrdinalIgnoreCase))
                {
                    opts.UseExistingScene = ConsumeBoolFlag(args, ref i, value, key, opts.UseExistingScene);
                    continue;
                }

                if (key.Equals("-babinskiAllowCpuFallback", StringComparison.OrdinalIgnoreCase))
                {
                    opts.AllowCpuFallback = ConsumeBoolFlag(args, ref i, value, key, opts.AllowCpuFallback);
                    continue;
                }

                if (key.Equals("-babinskiShowHud", StringComparison.OrdinalIgnoreCase))
                {
                    opts.ShowHud = ConsumeBoolFlag(args, ref i, value, key, opts.ShowHud);
                    continue;
                }

                bool isOutDir = key.Equals("-babinskiOutDir", StringComparison.OrdinalIgnoreCase);
                bool isScenePath = !isOutDir && key.Equals("-babinskiScenePath", StringComparison.OrdinalIgnoreCase);
                bool isWidth = !isOutDir && !isScenePath && key.Equals("-babinskiWidth", StringComparison.OrdinalIgnoreCase);
                bool isHeight = !isOutDir && !isScenePath && !isWidth && key.Equals("-babinskiHeight", StringComparison.OrdinalIgnoreCase);
                bool isSettle = !isOutDir && !isScenePath && !isWidth && !isHeight && key.Equals("-babinskiSettleSeconds", StringComparison.OrdinalIgnoreCase);
                bool isMotionSample = !isOutDir && !isScenePath && !isWidth && !isHeight && !isSettle && key.Equals("-babinskiMotionSampleSeconds", StringComparison.OrdinalIgnoreCase);
                bool isTimeout = !isOutDir && !isScenePath && !isWidth && !isHeight && !isSettle && !isMotionSample && key.Equals("-babinskiTimeoutSeconds", StringComparison.OrdinalIgnoreCase);
                bool isMotionPreset = !isOutDir && !isScenePath && !isWidth && !isHeight && !isSettle && !isMotionSample && !isTimeout && key.Equals("-babinskiMotionPreset", StringComparison.OrdinalIgnoreCase);

                if (!isOutDir && !isScenePath && !isWidth && !isHeight && !isSettle && !isMotionSample && !isTimeout && !isMotionPreset)
                {
                    continue;
                }

                bool isNumericOption = isWidth || isHeight || isSettle || isMotionSample || isTimeout;
                if (value == null && i + 1 < args.Length && !string.IsNullOrEmpty(args[i + 1]))
                {
                    string nextToken = args[i + 1];
                    if (nextToken[0] != '-' || (isNumericOption && LooksLikeNegativeNumber(nextToken)))
                    {
                        value = args[++i];
                    }
                }

                if (string.IsNullOrWhiteSpace(value))
                {
                    Debug.LogWarning($"[Babinski Studio CLI] Missing or empty value for {key}. Keeping default/current value.");
                    continue;
                }

                if (isOutDir)
                {
                    opts.OutputDirectory = value.Trim();
                }
                else if (isScenePath)
                {
                    opts.SceneAssetPath = value.Trim();
                }
                else if (isWidth)
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int w))
                    {
                        opts.Width = Mathf.Clamp(w, 320, 3840);
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiWidth value '{value}'. Keeping {opts.Width.ToString(CultureInfo.InvariantCulture)}.");
                    }
                }
                else if (isHeight)
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int h))
                    {
                        opts.Height = Mathf.Clamp(h, 240, 2160);
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiHeight value '{value}'. Keeping {opts.Height.ToString(CultureInfo.InvariantCulture)}.");
                    }
                }
                else if (isSettle)
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float sec) &&
                        !float.IsNaN(sec) && !float.IsInfinity(sec))
                    {
                        opts.SettleSeconds = Mathf.Clamp(sec, 0.1f, 10.0f);
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiSettleSeconds value '{value}'. Keeping {opts.SettleSeconds.ToString(CultureInfo.InvariantCulture)}.");
                    }
                }
                else if (isMotionSample)
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float msec) &&
                        !float.IsNaN(msec) && !float.IsInfinity(msec))
                    {
                        opts.MotionSampleSeconds = Mathf.Clamp(msec, 0.1f, 10.0f);
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiMotionSampleSeconds value '{value}'. Keeping {opts.MotionSampleSeconds.ToString(CultureInfo.InvariantCulture)}.");
                    }
                }
                else if (isTimeout)
                {
                    if (double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double tsec) &&
                        !double.IsNaN(tsec) && !double.IsInfinity(tsec))
                    {
                        opts.TimeoutSeconds = Math.Max(15.0, Math.Min(600.0, tsec));
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiTimeoutSeconds value '{value}'. Keeping {opts.TimeoutSeconds.ToString(CultureInfo.InvariantCulture)}.");
                    }
                }
                else if (isMotionPreset)
                {
                    if (Enum.TryParse(value, ignoreCase: true, out MotionPreset parsedPreset) &&
                        Enum.IsDefined(typeof(MotionPreset), parsedPreset))
                    {
                        opts.MotionPreset = parsedPreset;
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid -babinskiMotionPreset value '{value}'. Using default '{opts.MotionPreset}'.");
                    }
                }
            }

            return opts;
        }

        /// <summary>
        /// 現在アクティブなレンダーパイプライン（URP 等の SRP か Built-in RP か）を診断文字列として返す。
        /// </summary>
        public static string DescribeActiveRenderPipeline(out bool isSrpActive)
        {
            RenderPipelineAsset activeRp = GraphicsSettings.currentRenderPipeline;
            if (activeRp != null)
            {
                isSrpActive = true;
                return $"{activeRp.GetType().Name} ({activeRp.name})";
            }

            isSrpActive = false;
            return "Built-in (GraphicsSettings.currentRenderPipeline is null)";
        }

        /// <summary>
        /// 指定解像度・要求 MSAA サンプル数を GPU 対応値（4 / 2 / 1）へ正規化する。
        /// 実 RT 生成と同じ解像度で照会し、サイズ差異によるサポート判定ズレを防ぐ。
        /// </summary>
        public static int ResolveCaptureMsaaSamples(int width, int height, int requestedMsaa)
        {
            if (requestedMsaa <= 1)
            {
                return 1;
            }

            int safeWidth = Mathf.Max(1, width);
            int safeHeight = Mathf.Max(1, height);
            RenderTextureDescriptor desc = new RenderTextureDescriptor(safeWidth, safeHeight, RenderTextureFormat.ARGB32, 24)
            {
                msaaSamples = requestedMsaa,
                sRGB = QualitySettings.activeColorSpace == ColorSpace.Linear,
                useMipMap = false,
                autoGenerateMips = false
            };

            int supported = SystemInfo.GetRenderTextureSupportedMSAASampleCount(desc);
            if (supported <= 1)
            {
                return 1;
            }

            if (requestedMsaa >= 4 && supported >= 4)
            {
                return 4;
            }

            if (requestedMsaa >= 2 && supported >= 2)
            {
                return 2;
            }

            return 1;
        }

        /// <summary>
        /// 指定カメラを同期的に RenderTexture へ描画し、Camera.Render() 完了後に
        /// MSAA 時は ResolveAntiAliasedSurface(resolveRt) で非 MSAA RenderTexture へ単一解決してから sRGB Texture2D へ読み戻す。
        /// 呼び出し側のカメラ targetTexture / allowMSAA および RenderTexture.active は例外時も含め確実に復元する。
        /// 返却された Texture2D の破棄責務は呼び出し側にある。
        /// </summary>
        public static Texture2D CaptureCameraToTexture2D(
            Camera cam,
            int width,
            int height,
            int requestedMsaa,
            out int actualMsaaSamples)
        {
            actualMsaaSamples = 1;
            if (cam == null)
            {
                throw new ArgumentNullException(nameof(cam));
            }

            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(
                    width <= 0 ? nameof(width) : nameof(height),
                    "Capture dimensions must be positive.");
            }

            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                throw new InvalidOperationException("Cannot capture camera output with GraphicsDeviceType.Null (-nographics).");
            }

            bool useSrgb = QualitySettings.activeColorSpace == ColorSpace.Linear;
            int msaa = ResolveCaptureMsaaSamples(width, height, requestedMsaa);
            actualMsaaSamples = msaa;

            RenderTextureDescriptor captureDesc = new RenderTextureDescriptor(width, height, RenderTextureFormat.ARGB32, 24)
            {
                msaaSamples = msaa,
                sRGB = useSrgb,
                useMipMap = false,
                autoGenerateMips = false
            };

            RenderTexture captureRt = null;
            RenderTexture resolveRt = null;
            Texture2D tex = null;
            bool returned = false;
            RenderTexture prevActive = RenderTexture.active;
            RenderTexture savedCameraTarget = cam.targetTexture;
            bool savedAllowMsaa = cam.allowMSAA;

            try
            {
                captureRt = new RenderTexture(captureDesc)
                {
                    name = "BabinskiCliCaptureRT"
                };
                if (!captureRt.Create())
                {
                    throw new InvalidOperationException($"Failed to create capture RenderTexture ({width}x{height}, msaa={msaa}, sRGB={useSrgb}).");
                }

                actualMsaaSamples = captureRt.antiAliasing;

                // 1. カメラへ captureRt をバインドし、Camera.Render() を完全に完了させてからターゲットを復元する
                //    setter 例外時も含め復元漏れしないよう代入を try 内へ収める
                try
                {
                    cam.targetTexture = captureRt;
                    cam.allowMSAA = actualMsaaSamples > 1;
                    cam.Render();
                }
                finally
                {
                    cam.targetTexture = savedCameraTarget;
                    cam.allowMSAA = savedAllowMsaa;
                }

                // 2. D3D11/D3D12 での MSAA RT 直接 ReadPixels 真っ黒化を避けるため、
                //    Camera.Render() 完了後に同一 graphicsFormat の非 MSAA RT へ単一 Resolve する
                RenderTexture readSource = captureRt;
                if (actualMsaaSamples > 1)
                {
                    RenderTextureDescriptor resolveDesc = new RenderTextureDescriptor(width, height, captureRt.graphicsFormat, 0)
                    {
                        msaaSamples = 1,
                        useMipMap = false,
                        autoGenerateMips = false
                    };
                    resolveRt = new RenderTexture(resolveDesc)
                    {
                        name = "BabinskiCliResolveRT"
                    };
                    if (!resolveRt.Create())
                    {
                        throw new InvalidOperationException($"Failed to create resolve RenderTexture ({width}x{height}, msaa=1, format={captureRt.graphicsFormat}).");
                    }

                    RenderTexture.active = null;
                    captureRt.ResolveAntiAliasedSurface(resolveRt);
                    readSource = resolveRt;
                }

                // 3. 非 MSAA サーフェスから sRGB Texture2D へ読み戻す
                RenderTexture.active = readSource;
                tex = new Texture2D(width, height, TextureFormat.RGBA32, mipChain: false, linear: false);
                tex.ReadPixels(new Rect(0.0f, 0.0f, width, height), 0, 0, recalculateMipMaps: false);
                tex.Apply(updateMipmaps: false, makeNoLongerReadable: false);

                returned = true;
                return tex;
            }
            finally
            {
                RenderTexture.active = prevActive;

                if (!returned && tex != null)
                {
                    UnityEngine.Object.DestroyImmediate(tex);
                }

                if (resolveRt != null)
                {
                    resolveRt.Release();
                    UnityEngine.Object.DestroyImmediate(resolveRt);
                }

                if (captureRt != null)
                {
                    captureRt.Release();
                    UnityEngine.Object.DestroyImmediate(captureRt);
                }
            }
        }

        /// <summary>
        /// 取得した画素配列から輝度レンジ・明暗比率・単色ブランク判定を算出する（純粋関数）。
        /// </summary>
        public static PixelAnalysisResult AnalyzeCapturedPixels(Color32[] pixels)
        {
            if (pixels == null || pixels.Length == 0)
            {
                return new PixelAnalysisResult
                {
                    PixelCount = 0,
                    MinLuminance = 0.0f,
                    MaxLuminance = 0.0f,
                    MeanLuminance = 0.0f,
                    BrightPixelRatio = 0.0f,
                    DarkPixelRatio = 0.0f,
                    IsFlatImage = true
                };
            }

            float minLuma = float.PositiveInfinity;
            float maxLuma = float.NegativeInfinity;
            double lumaSum = 0.0;
            int brightCount = 0;
            int darkCount = 0;

            const float inv255 = 1.0f / 255.0f;
            for (int i = 0; i < pixels.Length; i++)
            {
                Color32 c = pixels[i];
                float luma = (0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b) * inv255;
                if (luma < minLuma) minLuma = luma;
                if (luma > maxLuma) maxLuma = luma;
                lumaSum += luma;

                if (luma >= 0.90f) brightCount++;
                if (luma <= 0.15f) darkCount++;
            }

            float invCount = 1.0f / pixels.Length;
            float range = maxLuma - minLuma;

            return new PixelAnalysisResult
            {
                PixelCount = pixels.Length,
                MinLuminance = minLuma,
                MaxLuminance = maxLuma,
                MeanLuminance = (float)(lumaSum * invCount),
                BrightPixelRatio = brightCount * invCount,
                DarkPixelRatio = darkCount * invCount,
                IsFlatImage = range < 0.02f
            };
        }

        /// <summary>
        /// 撮影画像の画素統計が最低限の描画成立条件（単色ブランクでないこと、シルエット時は白背景＋黒前景の両立）を満たすか判定する。
        /// </summary>
        public static bool ValidateShotPixels(
            string shotId,
            bool isSilhouette,
            in PixelAnalysisResult analysis,
            out string warning)
        {
            warning = string.Empty;

            if (analysis.PixelCount <= 0 || analysis.IsFlatImage)
            {
                warning = $"Shot '{shotId}' appears flat/blank (luma range {analysis.MinLuminance:F3}..{analysis.MaxLuminance:F3}).";
                return false;
            }

            if (isSilhouette)
            {
                if (analysis.BrightPixelRatio < 0.10f || analysis.DarkPixelRatio < 0.002f)
                {
                    warning =
                        $"Silhouette shot '{shotId}' lacks expected white-BG/black-FG contrast (bright={analysis.BrightPixelRatio:P2}, dark={analysis.DarkPixelRatio:P2}).";
                    return false;
                }
            }

            return true;
        }

        private static void StartCaptureJob(CaptureCliOptions opts, bool exitOnComplete)
        {
            ClearSessionState();
            _options = opts;
            _exitOnComplete = exitOnComplete;
            _startUtcTicks = DateTime.UtcNow.Ticks;

            if (string.IsNullOrWhiteSpace(opts.OutputDirectory))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, "Output directory is empty.");
                return;
            }

            try
            {
                Directory.CreateDirectory(opts.OutputDirectory);
            }
            catch (Exception ex)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, $"Failed to create output directory '{opts.OutputDirectory}': {ex.Message}");
                return;
            }

            // -nographics 実行時は GPU コンテキストが無くスクリーンショットが必ず空になるため即時失敗させる
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                WriteFailureAndExitNow(
                    opts,
                    exitOnComplete,
                    exitCode: 2,
                    "Screenshot capture requires a GPU graphics device. Re-run Unity CLI without '-nographics'.");
                return;
            }

            if (opts.UseExistingScene)
            {
                if (!BabinskiStudioSceneSetup.ValidateSceneAssetPath(opts.SceneAssetPath, out string validatedPath, out string pathErr))
                {
                    WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, $"Invalid existing scene path: {pathErr}");
                    return;
                }

                if (!File.Exists(validatedPath))
                {
                    WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, $"Requested existing scene not found: '{validatedPath}'.");
                    return;
                }

                EditorSceneManager.OpenScene(validatedPath, OpenSceneMode.Single);
            }
            else
            {
                if (!opts.AllowCpuFallback)
                {
                    BabinskiStudioUrpSetup.UrpSetupResult urpResult = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured();
                    if (!urpResult.Success)
                    {
                        WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, urpResult.SummaryMessage);
                        return;
                    }

                    Debug.Log(urpResult.SummaryMessage);
                }

                BabinskiStudioSceneSetup.SceneSetupResult setup = BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                    saveScenePath: opts.SceneAssetPath,
                    enableGpuPipeline: !opts.AllowCpuFallback);

                if (!setup.Success)
                {
                    WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, setup.SummaryMessage);
                    return;
                }

                Debug.Log(setup.SummaryMessage);
            }

            // Domain Reload を跨いで Play Mode 内で自動継続できるよう SessionState へ保存
            SessionState.SetBool(KeyActive, true);
            SessionState.SetString(KeyOptionsJson, JsonUtility.ToJson(opts));
            SessionState.SetString(KeyStartUtcTicks, _startUtcTicks.ToString(CultureInfo.InvariantCulture));
            SessionState.SetBool(KeyExitOnComplete, exitOnComplete);
            SessionState.SetBool(KeySavedRunInBackground, Application.runInBackground);
            SessionState.SetBool(KeyHasPendingBatchExit, false);

            _phase = CapturePhase.WaitingForPlayMode;
            RegisterEditorHooks();

            Application.runInBackground = true;
            EditorApplication.isPaused = false;

            if (!EditorApplication.isPlaying)
            {
                EditorApplication.isPlaying = true;
            }
        }

        private static void RestoreStateFromSession()
        {
            string json = SessionState.GetString(KeyOptionsJson, string.Empty);
            _options = string.IsNullOrEmpty(json)
                ? CaptureCliOptions.Default
                : JsonUtility.FromJson<CaptureCliOptions>(json);

            string ticksStr = SessionState.GetString(KeyStartUtcTicks, string.Empty);
            if (!long.TryParse(ticksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out _startUtcTicks))
            {
                _startUtcTicks = DateTime.UtcNow.Ticks;
            }

            _exitOnComplete = SessionState.GetBool(KeyExitOnComplete, Application.isBatchMode);
            _phase = SessionState.GetBool(KeyActive, false)
                ? CapturePhase.WaitingForPlayMode
                : CapturePhase.Idle;
        }

        private static void RegisterEditorHooks()
        {
            if (_hooksRegistered)
            {
                return;
            }

            _hooksRegistered = true;
            EditorApplication.update += OnEditorUpdate;
            EditorApplication.playModeStateChanged += OnPlayModeStateChanged;
        }

        private static void UnregisterEditorHooks()
        {
            if (!_hooksRegistered)
            {
                return;
            }

            _hooksRegistered = false;
            EditorApplication.update -= OnEditorUpdate;
            EditorApplication.playModeStateChanged -= OnPlayModeStateChanged;
        }

        private static void OnPlayModeStateChanged(PlayModeStateChange state)
        {
            if (state == PlayModeStateChange.EnteredEditMode)
            {
                if (SessionState.GetBool(KeyHasPendingBatchExit, false))
                {
                    int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                    ClearSessionState();
                    UnregisterEditorHooks();
                    EditorApplication.Exit(exitCode);
                    return;
                }
            }

            if (state == PlayModeStateChange.ExitingPlayMode)
            {
                // Play Mode 終了時はフェーズを問わずグローバルシルエットフラグ・表示状態・撮影リソースを確実に解放する
                ReleaseCaptureResources();
                ResetVisualOverrides();

                if (SessionState.GetBool(KeyActive, false) && _phase != CapturePhase.Finishing)
                {
                    RestoreRunInBackground();

                    if (_exitOnComplete)
                    {
                        // バッチ実行中に予期せず Play Mode が終了した場合は、レポートを保存して EditMode 復帰後に exitCode=1 で終了する
                        if (_report == null)
                        {
                            _report = CreateInitialReport(_options);
                        }

                        _report.Status = "FAILED";
                        _report.ExitCode = 1;
                        _report.ErrorMessage = $"Play Mode exited unexpectedly before the capture job completed (phase: {_phase}).";
                        WriteReportFile(_options.OutputDirectory, _report);

                        SessionState.SetBool(KeyActive, false);
                        SessionState.SetBool(KeyHasPendingBatchExit, true);
                        SessionState.SetInt(KeyPendingBatchExitCode, 1);
                        SessionState.SetString(KeyExitRequestedUtcTicks, DateTime.UtcNow.Ticks.ToString(CultureInfo.InvariantCulture));
                        _phase = CapturePhase.Idle;
                    }
                    else
                    {
                        // ユーザー手動停止など予期せぬ Play Mode 終了時はクリーン中断して SessionState を消す
                        ClearSessionState();
                        UnregisterEditorHooks();
                        _phase = CapturePhase.Idle;
                    }

                    Debug.LogWarning("[Babinski Studio CLI] Capture job aborted because Play Mode exited early.");
                }
            }
        }

        private static void OnEditorUpdate()
        {
            try
            {
                // Play Mode 終了後の安全終了待ちチェック
                if (SessionState.GetBool(KeyHasPendingBatchExit, false))
                {
                    if (!EditorApplication.isPlaying)
                    {
                        int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                        ClearSessionState();
                        UnregisterEditorHooks();
                        EditorApplication.Exit(exitCode);
                        return;
                    }

                    string exitTicksStr = SessionState.GetString(KeyExitRequestedUtcTicks, string.Empty);
                    if (long.TryParse(exitTicksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long exitTicks))
                    {
                        double waitSec = TimeSpan.FromTicks(DateTime.UtcNow.Ticks - exitTicks).TotalSeconds;
                        if (waitSec > EditModeExitFallbackSeconds)
                        {
                            int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                            ClearSessionState();
                            UnregisterEditorHooks();
                            EditorApplication.Exit(exitCode);
                        }
                    }

                    return;
                }

                if (!SessionState.GetBool(KeyActive, false) || _phase == CapturePhase.Idle)
                {
                    UnregisterEditorHooks();
                    return;
                }

                double elapsedSeconds = TimeSpan.FromTicks(DateTime.UtcNow.Ticks - _startUtcTicks).TotalSeconds;
                if (elapsedSeconds > _options.TimeoutSeconds)
                {
                    FailJob(exitCode: 1, $"Capture job timed out after {elapsedSeconds:F1} s in phase '{_phase}'.");
                    return;
                }

                switch (_phase)
                {
                    case CapturePhase.WaitingForPlayMode:
                        if (EditorApplication.isPlaying && Application.isPlaying)
                        {
                            _phase = CapturePhase.InitializingScene;
                        }
                        break;

                    case CapturePhase.InitializingScene:
                        InitializePlayModeReferences();
                        break;

                    case CapturePhase.SettlingIdle:
                        StepSettlingIdle();
                        break;

                    case CapturePhase.CapturingStaticShots:
                        StepShotSequence(StaticShots, nextPhase: CapturePhase.SettlingMotion);
                        break;

                    case CapturePhase.SettlingMotion:
                        StepSettlingMotion();
                        break;

                    case CapturePhase.CapturingMotionShots:
                        StepShotSequence(MotionShots, nextPhase: CapturePhase.Finishing);
                        break;

                    case CapturePhase.Finishing:
                        CompleteJobSuccessOrFail();
                        break;
                }
            }
            catch (Exception ex)
            {
                FailJob(exitCode: 1, $"Unhandled exception in BabinskiStudioCli ({_phase}): {ex}");
            }
        }

        private static void InitializePlayModeReferences()
        {
            _runner = FindFirstComponent<PonytailSimulationRunner>();
            _visualizer = FindFirstComponent<RodDebugVisualizer>();
            _hairRenderer = FindFirstComponent<BabinskiHairRenderer>();
            _strandExpand = FindFirstComponent<StrandExpandController>();
            _baseHair = FindFirstComponent<ScalpBaseHairController>();
            _hairTie = FindFirstComponent<ProceduralHairTieRenderer>();
            _dummyBody = FindFirstComponent<DummyBodyMeshRenderer>();
            _orbitCamera = FindFirstComponent<DebugOrbitCamera>();
            _hud = FindFirstComponent<KpiHudOverlay>();
            _captureCamera = Camera.main != null ? Camera.main : FindFirstComponent<Camera>();

            if (_runner == null || _visualizer == null || _captureCamera == null)
            {
                FailJob(
                    exitCode: 1,
                    $"Required scene components missing in Play Mode (runner={_runner != null}, visualizer={_visualizer != null}, camera={_captureCamera != null}).");
                return;
            }

            if (_hud != null)
            {
                _hud.ShowControls = _options.ShowHud;
                _hud.ShowKpiHud = _options.ShowHud;
            }

            if (_orbitCamera != null)
            {
                _orbitCamera.FollowTiePosition = false;
                _orbitCamera.ResetCamera();
            }

            _report = CreateInitialReport(_options);
            Debug.Log(
                $"[Babinski Studio CLI] RenderPipeline={_report.ActiveRenderPipeline}, IsSRP={_report.IsSrpActive}, ColorSpace={_report.ColorSpace}, Device={_report.GraphicsDeviceName} ({_report.GraphicsDeviceType}).");
            if (!_report.IsSrpActive && !_options.AllowCpuFallback)
            {
                Debug.LogWarning(
                    "[Babinski Studio CLI] GraphicsSettings.currentRenderPipeline is null (Built-in Render Pipeline active). " +
                    "BabinskiHair.shader targets 'UniversalPipeline' (URP) and will not render GPU hair strands unless a URP Asset is assigned in Project Settings > Graphics / Quality.");
            }

            _runner.IsPaused = false;
            _runner.TimeScale = 1.0f;
            _runner.SelectMotionPreset(MotionPreset.Idle, resetSimulation: true);

            _phaseStartFrame = Time.frameCount;
            _phase = CapturePhase.SettlingIdle;
        }

        private static void EnsureCaptureHookAttached()
        {
            if (_captureHook != null)
            {
                _captureHook.SetCallback(OnHookLateUpdate);
                return;
            }

            GameObject hookGo = new GameObject("BabinskiCliCaptureHook")
            {
                hideFlags = HideFlags.HideAndDontSave
            };
            _captureHook = hookGo.AddComponent<BabinskiCliCaptureHook>();
            if (_captureHook == null)
            {
                UnityEngine.Object.DestroyImmediate(hookGo);
                throw new InvalidOperationException(
                    "Failed to attach BabinskiCliCaptureHook to capture GameObject. Ensure BabinskiCliCaptureHook resides in a runtime assembly outside Editor folders.");
            }

            _captureHook.SetCallback(OnHookLateUpdate);
        }

        private static void StepSettlingIdle()
        {
            int elapsedFrames = Time.frameCount - _phaseStartFrame;
            double simTime = _runner.LatestKpi.TotalSimulatedTime;

            if (elapsedFrames >= StallCheckFrames && simTime <= 1e-6)
            {
                FailJob(exitCode: 1, $"Simulation did not advance during idle settle after {elapsedFrames} frames.");
                return;
            }

            if (simTime >= _options.SettleSeconds && elapsedFrames >= 10)
            {
                // 3 種類の静止ショットを同一フレーム姿勢で 1:1 比較できるよう一時停止する
                _runner.IsPaused = true;
                _currentShotIndex = 0;
                _shotModeApplied = false;
                _captureArmed = false;
                _pendingHookCapture = false;
                _phase = CapturePhase.CapturingStaticShots;
                return;
            }

            if (elapsedFrames >= MaxSettleFrames)
            {
                FailJob(exitCode: 1, $"Idle settle reached frame cap ({MaxSettleFrames}) at {simTime:F3} s simulated time before reaching target {_options.SettleSeconds:F3} s.");
            }
        }

        private static void StepSettlingMotion()
        {
            if (_phaseStartFrame < 0)
            {
                _runner.IsPaused = false;
                _runner.TimeScale = 1.0f;
                _runner.SelectMotionPreset(_options.MotionPreset, resetSimulation: true);
                if (_visualizer != null)
                {
                    _visualizer.ClearTrailHistory();
                }

                if (_orbitCamera != null)
                {
                    _orbitCamera.ResetCamera();
                }

                _phaseStartFrame = Time.frameCount;
                return;
            }

            int elapsedFrames = Time.frameCount - _phaseStartFrame;
            double simTime = _runner.LatestKpi.TotalSimulatedTime;

            if (elapsedFrames >= StallCheckFrames && simTime <= 1e-6)
            {
                FailJob(exitCode: 1, $"Simulation did not advance during motion preset '{_options.MotionPreset}' after {elapsedFrames} frames.");
                return;
            }

            if (simTime >= _options.MotionSampleSeconds && elapsedFrames >= 8)
            {
                // 動作ピークフレームで一時停止し、GPU ストランドと白黒シルエットを同一姿勢で並置比較撮影する
                _runner.IsPaused = true;
                _currentShotIndex = 0;
                _shotModeApplied = false;
                _captureArmed = false;
                _pendingHookCapture = false;
                _phase = CapturePhase.CapturingMotionShots;
                return;
            }

            if (elapsedFrames >= MaxSettleFrames)
            {
                FailJob(exitCode: 1, $"Motion settle reached frame cap ({MaxSettleFrames}) at {simTime:F3} s simulated time before reaching target {_options.MotionSampleSeconds:F3} s.");
            }
        }

        private static void StepShotSequence(ShotSpec[] shots, CapturePhase nextPhase)
        {
            if (_currentShotIndex >= shots.Length)
            {
                _phaseStartFrame = -1;
                _phase = nextPhase;
                return;
            }

            ShotSpec spec = shots[_currentShotIndex];

            if (!_shotModeApplied)
            {
                bool gpuAvailable = _hairRenderer != null && _strandExpand != null && SystemInfo.supportsComputeShaders;
                if (spec.RequiresGpuStrands && !gpuAvailable)
                {
                    if (_options.AllowCpuFallback)
                    {
                        _report.Shots.Add(new CapturedShotReport
                        {
                            ShotId = spec.ShotId,
                            FileName = spec.FileName,
                            FullPath = string.Empty,
                            Captured = false,
                            Skipped = true,
                            CapturePath = "Skipped",
                            Warning = "GPU strand pipeline unavailable and -babinskiAllowCpuFallback was specified."
                        });
                        _currentShotIndex++;
                        return;
                    }

                    FailJob(
                        exitCode: 1,
                        $"Shot '{spec.ShotId}' requires GPU strand pipeline, but compute/renderer is unavailable (supportsCompute={SystemInfo.supportsComputeShaders}, expand={_strandExpand != null}, hairRenderer={_hairRenderer != null}).");
                    return;
                }

                ApplyShotVisualMode(spec.Kind);
                _shotModeApplied = true;
                _shotModeAppliedFrame = Time.frameCount;
                _captureArmed = false;
                _pendingHookCapture = false;
                _captureCompletedThisShot = false;
                _retryWithNonMsaaRequested = false;
                _captureAttemptCount = 0;
                return;
            }

            // モード切替後の LateUpdate（Runner -> StrandExpand -> HairTie -> HairRenderer -> Visualizer）確定を 2 フレーム待つ
            if (!_captureArmed)
            {
                if (Time.frameCount < _shotModeAppliedFrame + ModeWarmupFrames)
                {
                    return;
                }

                if (spec.RequiresGpuStrands && (_strandExpand == null || !_strandExpand.HasValidOutput))
                {
                    FailJob(exitCode: 1, $"StrandExpandController.HasValidOutput is false before capturing '{spec.ShotId}'.");
                    return;
                }

                ArmCameraCapture(spec);
                return;
            }

            if (_captureCompletedThisShot)
            {
                // per-shot でフックと撮影状態を明示解放し、次ショットへの残留を防ぐ
                ReleaseCaptureResources();
                _shotModeApplied = false;
                _currentShotIndex++;
                return;
            }

            // 万一 LateUpdate(1000) フックが制限フレーム内に発火しなかった場合の最終フォールバック
            if (Time.frameCount >= _captureArmedFrame + RenderCallbackTimeoutFrames)
            {
                _pendingHookCapture = false;
                bool alreadyRetryingNonMsaa = _retryWithNonMsaaRequested;
                int requestedMsaa = alreadyRetryingNonMsaa ? 1 : 4;
                string fallbackPath = alreadyRetryingNonMsaa
                    ? "EditorUpdateFallback_1xMsaaRetry"
                    : "EditorUpdateFallback";

                ExecuteSynchronizedShotCapture(
                    requestedMsaa,
                    usedFallback: true,
                    usedNonMsaaRetry: alreadyRetryingNonMsaa,
                    capturePath: fallbackPath,
                    allowImmediateNonMsaaRetry: !alreadyRetryingNonMsaa);

                // 初回 MSAA フォールバックが flat で 1x リトライを要求した場合のみ 1 回だけ追加実行する（二重 1x 実行しない）
                if (!_captureCompletedThisShot && !alreadyRetryingNonMsaa && _retryWithNonMsaaRequested)
                {
                    ExecuteSynchronizedShotCapture(
                        requestedMsaa: 1,
                        usedFallback: true,
                        usedNonMsaaRetry: true,
                        capturePath: "EditorUpdateFallback_1xMsaaRetry",
                        allowImmediateNonMsaaRetry: false);
                }

                bool completed = _captureCompletedThisShot;
                ReleaseCaptureResources();
                _shotModeApplied = false;

                if (!completed)
                {
                    FailJob(exitCode: 1, $"Fallback capture failed to complete shot '{spec.ShotId}'.");
                    return;
                }

                _currentShotIndex++;
            }
        }

        private static void ApplyShotVisualMode(ShotKind kind)
        {
            switch (kind)
            {
                case ShotKind.WhiteLines:
                    if (_hairRenderer != null)
                    {
                        _hairRenderer.SilhouetteMode = false;
                        _hairRenderer.RenderEnabled = false;
                    }

                    if (_baseHair != null)
                    {
                        _baseHair.EnableBaseHair = false;
                    }

                    if (_hairTie != null)
                    {
                        _hairTie.RenderEnabled = false;
                    }

                    if (_dummyBody != null)
                    {
                        _dummyBody.RenderEnabled = false;
                    }

                    _visualizer.ManageCameraBackground = true;
                    _visualizer.WhiteBackgroundSilhouette = false;
                    _visualizer.ShowGuideRods = true;
                    _visualizer.ShowBodySdf = true;
                    _visualizer.ShowTipTrails = true;
                    _visualizer.ShowMaterialFrames = false;
                    _visualizer.ShowTieFrame = false;

                    _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                    _captureCamera.backgroundColor = new Color(0.07f, 0.08f, 0.10f, 1.0f);
                    break;

                case ShotKind.GpuStrands:
                case ShotKind.GpuStrandsMotion:
                    _visualizer.ManageCameraBackground = false;
                    _visualizer.ShowGuideRods = false;
                    _visualizer.ShowBodySdf = false;
                    _visualizer.ShowTipTrails = false;
                    _visualizer.WhiteBackgroundSilhouette = false;

                    if (_hairRenderer != null)
                    {
                        _hairRenderer.SilhouetteMode = false;
                        _hairRenderer.RenderEnabled = true;
                    }

                    if (_baseHair != null)
                    {
                        _baseHair.EnableBaseHair = true;
                    }

                    if (_hairTie != null)
                    {
                        _hairTie.RenderEnabled = true;
                    }

                    if (_dummyBody != null)
                    {
                        _dummyBody.RenderEnabled = true;
                    }

                    _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                    _captureCamera.backgroundColor = BabinskiStudioSceneSetup.DefaultStudioBackgroundColor;
                    break;

                case ShotKind.BwSilhouette:
                case ShotKind.BwSilhouetteMotion:
                    _visualizer.ManageCameraBackground = false;
                    _visualizer.ShowGuideRods = false;
                    _visualizer.ShowBodySdf = false;
                    _visualizer.ShowTipTrails = false;
                    _visualizer.WhiteBackgroundSilhouette = true;

                    if (_baseHair != null)
                    {
                        _baseHair.EnableBaseHair = true;
                    }

                    if (_hairTie != null)
                    {
                        _hairTie.RenderEnabled = true;
                    }

                    if (_dummyBody != null)
                    {
                        _dummyBody.RenderEnabled = true;
                    }

                    if (_hairRenderer != null)
                    {
                        _hairRenderer.RenderEnabled = true;
                        _hairRenderer.SilhouetteMode = true;
                    }

                    _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                    _captureCamera.backgroundColor = Color.white;
                    break;
            }
        }

        private static void ArmCameraCapture(ShotSpec spec)
        {
            ReleaseCaptureResources();
            EnsureCaptureHookAttached();

            _activeShotSpec = spec;
            _captureCompletedThisShot = false;
            _captureArmed = true;
            _pendingHookCapture = true;
            _retryWithNonMsaaRequested = false;
            _captureAttemptCount = 0;
            _captureArmedFrame = Time.frameCount;
        }

        private static void OnHookLateUpdate()
        {
            if (!_captureArmed || !_pendingHookCapture || _captureCompletedThisShot || _captureCamera == null)
            {
                return;
            }

            string shotLabel = string.IsNullOrEmpty(_activeShotSpec.ShotId) ? "unknown" : _activeShotSpec.ShotId;
            try
            {
                _pendingHookCapture = false;
                bool isRetry = _retryWithNonMsaaRequested;
                int requestedMsaa = isRetry ? 1 : 4;
                string capturePath = isRetry ? "LateUpdateHook_1xMsaaRetry" : "LateUpdateHook";

                ExecuteSynchronizedShotCapture(
                    requestedMsaa,
                    usedFallback: false,
                    usedNonMsaaRetry: isRetry,
                    capturePath: capturePath,
                    allowImmediateNonMsaaRetry: false);
            }
            catch (Exception ex)
            {
                FailJob(exitCode: 1, $"Unhandled exception during LateUpdate capture ({shotLabel}): {ex}");
            }
        }

        private static void ExecuteSynchronizedShotCapture(
            int requestedMsaa,
            bool usedFallback,
            bool usedNonMsaaRetry,
            string capturePath,
            bool allowImmediateNonMsaaRetry)
        {
            if (_captureCamera == null || _captureCompletedThisShot)
            {
                return;
            }

            _captureAttemptCount++;
            Texture2D tex = null;
            try
            {
                tex = CaptureCameraToTexture2D(
                    _captureCamera,
                    _options.Width,
                    _options.Height,
                    requestedMsaa,
                    out int actualMsaa);

                Color32[] pixels = tex.GetPixels32();
                PixelAnalysisResult analysis = AnalyzeCapturedPixels(pixels);

                // 初回の MSAA RT 撮影が flat/blank だった場合のみ、1x 非 MSAA 直描画へ 1 回だけリトライする
                // （flat/blank 自己検査および FAILED 意味論は一切緩和しない）
                if (analysis.IsFlatImage && actualMsaa > 1 && !usedNonMsaaRetry && _captureAttemptCount == 1)
                {
                    Debug.LogWarning(
                        $"[Babinski Studio CLI] Shot '{_activeShotSpec.ShotId}' captured flat with {actualMsaa}x MSAA (luma {analysis.MinLuminance:F3}..{analysis.MaxLuminance:F3}). Retrying once with 1x non-MSAA RT.");
                    _retryWithNonMsaaRequested = true;
                    if (!allowImmediateNonMsaaRetry)
                    {
                        _pendingHookCapture = true;
                        _captureArmedFrame = Time.frameCount;
                    }

                    return;
                }

                ValidateShotPixels(_activeShotSpec.ShotId, _activeShotSpec.IsSilhouette, analysis, out string warning);
                if (!string.IsNullOrEmpty(warning) && _activeShotSpec.RequiresGpuStrands && _report != null && !_report.IsSrpActive)
                {
                    warning += " [Diagnosis: ActiveRenderPipeline is Built-in (GraphicsSettings.currentRenderPipeline is null); BabinskiHair.shader requires URP.]";
                }

                byte[] pngBytes = tex.EncodeToPNG();
                string fullPath = Path.GetFullPath(Path.Combine(_options.OutputDirectory, _activeShotSpec.FileName));
                File.WriteAllBytes(fullPath, pngBytes);

                string bgHex = "#" + ColorUtility.ToHtmlStringRGBA(_captureCamera.backgroundColor);

                _report.Shots.Add(new CapturedShotReport
                {
                    ShotId = _activeShotSpec.ShotId,
                    FileName = _activeShotSpec.FileName,
                    FullPath = fullPath,
                    Captured = true,
                    Skipped = false,
                    Width = tex.width,
                    Height = tex.height,
                    SimulatedTimeSeconds = (float)_runner.LatestKpi.TotalSimulatedTime,
                    UsedFallbackRender = usedFallback,
                    CaptureMsaaSamples = actualMsaa,
                    UsedNonMsaaRetry = usedNonMsaaRetry,
                    CapturePath = capturePath,
                    CameraClearFlags = _captureCamera.clearFlags.ToString(),
                    CameraBackgroundHex = bgHex,
                    Pixels = analysis,
                    Warning = warning
                });

                if (string.IsNullOrEmpty(warning))
                {
                    Debug.Log(
                        $"[Babinski Studio CLI] Captured '{_activeShotSpec.FileName}' -> {fullPath} " +
                        $"(path={capturePath}, msaa={actualMsaa}x, luma {analysis.MinLuminance:F2}..{analysis.MaxLuminance:F2}, mean={analysis.MeanLuminance:F2}).");
                }
                else
                {
                    Debug.LogWarning(
                        $"[Babinski Studio CLI] Captured '{_activeShotSpec.FileName}' with warning (path={capturePath}, msaa={actualMsaa}x): {warning}");
                }

                _captureCompletedThisShot = true;
            }
            finally
            {
                if (tex != null)
                {
                    UnityEngine.Object.DestroyImmediate(tex);
                }
            }
        }

        private static void ReleaseCaptureResources()
        {
            _captureArmed = false;
            _pendingHookCapture = false;
            _retryWithNonMsaaRequested = false;

            if (_captureHook != null)
            {
                _captureHook.ClearCallback();
                if (_captureHook.gameObject != null)
                {
                    UnityEngine.Object.DestroyImmediate(_captureHook.gameObject);
                }

                _captureHook = null;
            }
        }

        private static void ResetVisualOverrides()
        {
            if (_hairRenderer != null)
            {
                _hairRenderer.SilhouetteMode = false;
            }

            if (_baseHair != null)
            {
                _baseHair.EnableBaseHair = true;
            }

            BabinskiHairRenderer.SetGlobalSilhouetteFlag(false);
        }

        private static void CompleteJobSuccessOrFail()
        {
            RuntimeKpiSnapshot kpi = _runner != null ? _runner.LatestKpi : default;
            _report.RodCount = kpi.RodCount;
            _report.SegmentsPerRod = kpi.SegmentsPerRod;
            _report.MaxLengthErrorRatio = kpi.MaxLengthErrorRatio;
            _report.IsAllFinite = kpi.IsAllFinite;

            if (_strandExpand != null)
            {
                _report.ActiveStrandCount = _strandExpand.ActiveStrandCount;
                _report.BaseHairStrandCount = _strandExpand.BaseHairStrandCount;
                _report.BufferReallocationCount = _strandExpand.BufferReallocationCount;
                _report.GpuStrandOutputValid = _strandExpand.HasValidOutput;
            }

            // シルエットフラグおよびベース髪表示状態を必ず既定へ戻してから終了
            ResetVisualOverrides();

            List<string> failures = new List<string>();
            if (!kpi.IsAllFinite)
            {
                failures.Add("Simulation KPI reported non-finite state.");
            }

            // 期待する全 5 ShotId の過不足・重複を厳密検査する
            HashSet<string> expectedIds = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < StaticShots.Length; i++) expectedIds.Add(StaticShots[i].ShotId);
            for (int i = 0; i < MotionShots.Length; i++) expectedIds.Add(MotionShots[i].ShotId);

            HashSet<string> seenIds = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < _report.Shots.Count; i++)
            {
                CapturedShotReport shot = _report.Shots[i];
                if (!seenIds.Add(shot.ShotId))
                {
                    failures.Add($"Duplicate shot entry recorded for '{shot.ShotId}'.");
                }

                if (shot.Captured && !string.IsNullOrEmpty(shot.Warning))
                {
                    failures.Add(shot.Warning);
                }
                else if (!shot.Captured && !shot.Skipped)
                {
                    failures.Add($"Shot '{shot.ShotId}' was neither captured nor skipped.");
                }
            }

            foreach (string expectedId in expectedIds)
            {
                if (!seenIds.Contains(expectedId))
                {
                    failures.Add($"Expected shot '{expectedId}' is missing from capture_report.json.");
                }
            }

            if (failures.Count > 0)
            {
                _report.Status = "FAILED";
                _report.ExitCode = 1;
                _report.ErrorMessage = string.Join(" | ", failures);
                if (!WriteReportFile(_options.OutputDirectory, _report))
                {
                    Debug.LogError("[Babinski Studio CLI] Failed to persist capture_report.json for failed verification job.");
                }

                Debug.LogError($"[Babinski Studio CLI] Verification capture finished with failures: {_report.ErrorMessage}");
                FinishAndScheduleExit(exitCode: 1);
            }
            else
            {
                _report.Status = "PASS";
                _report.ExitCode = 0;
                _report.ErrorMessage = string.Empty;
                if (!WriteReportFile(_options.OutputDirectory, _report))
                {
                    _report.Status = "FAILED";
                    _report.ExitCode = 1;
                    _report.ErrorMessage = "Failed to write capture_report.json.";
                    WriteReportFile(_options.OutputDirectory, _report);
                    Debug.LogError($"[Babinski Studio CLI] Verification capture failed because capture_report.json could not be written to '{_options.OutputDirectory}'.");
                    FinishAndScheduleExit(exitCode: 1);
                    return;
                }

                Debug.Log($"[Babinski Studio CLI] Verification capture PASS ({_report.Shots.Count} shots written to '{Path.GetFullPath(_options.OutputDirectory)}').");
                FinishAndScheduleExit(exitCode: 0);
            }
        }

        private static void FailJob(int exitCode, string errorMessage)
        {
            ReleaseCaptureResources();
            ResetVisualOverrides();

            if (_report == null)
            {
                _report = CreateInitialReport(_options);
            }

            _report.Status = "FAILED";
            _report.ExitCode = exitCode;
            _report.ErrorMessage = errorMessage;
            if (!WriteReportFile(_options.OutputDirectory, _report))
            {
                Debug.LogError("[Babinski Studio CLI] Failed to persist capture_report.json during FailJob.");
            }

            Debug.LogError($"[Babinski Studio CLI] {errorMessage}");
            FinishAndScheduleExit(exitCode);
        }

        private static void FinishAndScheduleExit(int exitCode)
        {
            ReleaseCaptureResources();
            RestoreRunInBackground();

            bool shouldExitBatch = _exitOnComplete;
            SessionState.SetBool(KeyActive, false);
            _phase = CapturePhase.Idle;

            if (shouldExitBatch)
            {
                SessionState.SetBool(KeyHasPendingBatchExit, true);
                SessionState.SetInt(KeyPendingBatchExitCode, exitCode);
                SessionState.SetString(KeyExitRequestedUtcTicks, DateTime.UtcNow.Ticks.ToString(CultureInfo.InvariantCulture));
            }
            else
            {
                ClearSessionState();
                UnregisterEditorHooks();
            }

            if (EditorApplication.isPlaying)
            {
                // Play Mode を正常終了させて PonytailSolver / GraphicsBuffer の OnDestroy 解放を確実に通す
                EditorApplication.isPlaying = false;
            }
            else if (shouldExitBatch)
            {
                ClearSessionState();
                UnregisterEditorHooks();
                EditorApplication.Exit(exitCode);
            }
        }

        private static void WriteFailureAndExitNow(CaptureCliOptions opts, bool exitOnComplete, int exitCode, string errorMessage)
        {
            ResetVisualOverrides();
            VerificationCaptureReport report = CreateInitialReport(opts);
            report.Status = "FAILED";
            report.ExitCode = exitCode;
            report.ErrorMessage = errorMessage;
            if (!WriteReportFile(opts.OutputDirectory, report))
            {
                Debug.LogError("[Babinski Studio CLI] Failed to persist capture_report.json during WriteFailureAndExitNow.");
            }

            Debug.LogError($"[Babinski Studio CLI] {errorMessage}");
            ClearSessionState();
            UnregisterEditorHooks();

            if (exitOnComplete)
            {
                EditorApplication.Exit(exitCode);
            }
        }

        private static VerificationCaptureReport CreateInitialReport(in CaptureCliOptions opts)
        {
            string rpLabel = DescribeActiveRenderPipeline(out bool isSrpActive);
            return new VerificationCaptureReport
            {
                Status = "RUNNING",
                ExitCode = 0,
                ErrorMessage = string.Empty,
                UnityVersion = Application.unityVersion,
                GraphicsDeviceName = SystemInfo.graphicsDeviceName,
                GraphicsDeviceType = SystemInfo.graphicsDeviceType.ToString(),
                SupportsComputeShaders = SystemInfo.supportsComputeShaders,
                ActiveRenderPipeline = rpLabel,
                IsSrpActive = isSrpActive,
                ColorSpace = QualitySettings.activeColorSpace.ToString(),
                ScenePath = opts.SceneAssetPath,
                OutputDirectory = string.IsNullOrWhiteSpace(opts.OutputDirectory) ? string.Empty : Path.GetFullPath(opts.OutputDirectory),
                MotionPreset = opts.MotionPreset.ToString(),
                Shots = new List<CapturedShotReport>()
            };
        }

        private static bool WriteReportFile(string outDir, VerificationCaptureReport report)
        {
            if (string.IsNullOrWhiteSpace(outDir) || report == null)
            {
                return false;
            }

            try
            {
                Directory.CreateDirectory(outDir);
                string reportPath = Path.Combine(outDir, "capture_report.json");
                File.WriteAllText(reportPath, JsonUtility.ToJson(report, prettyPrint: true));
                return true;
            }
            catch (Exception ex)
            {
                Debug.LogError($"[Babinski Studio CLI] Failed to write capture_report.json: {ex.Message}");
                return false;
            }
        }

        private static void RestoreRunInBackground()
        {
            if (SessionState.GetBool(KeyActive, false))
            {
                Application.runInBackground = SessionState.GetBool(KeySavedRunInBackground, false);
            }
        }

        private static void ClearSessionState()
        {
            SessionState.EraseBool(KeyActive);
            SessionState.EraseString(KeyOptionsJson);
            SessionState.EraseString(KeyStartUtcTicks);
            SessionState.EraseBool(KeyExitOnComplete);
            SessionState.EraseBool(KeySavedRunInBackground);
            SessionState.EraseBool(KeyHasPendingBatchExit);
            SessionState.EraseInt(KeyPendingBatchExitCode);
            SessionState.EraseString(KeyExitRequestedUtcTicks);
        }

        private static bool ConsumeBoolFlag(string[] args, ref int index, string inlineValue, string key, bool currentValue)
        {
            if (inlineValue != null)
            {
                if (TryParseStrictBool(inlineValue, out bool parsedInline))
                {
                    return parsedInline;
                }

                Debug.LogWarning($"[Babinski Studio CLI] Ignoring invalid boolean value '{inlineValue}' for {key}. Keeping '{currentValue}'.");
                return currentValue;
            }

            if (index + 1 < args.Length && TryParseStrictBool(args[index + 1], out bool parsedNext))
            {
                index++;
                return parsedNext;
            }

            return true;
        }

        private static bool TryParseStrictBool(string raw, out bool value)
        {
            value = false;
            if (string.IsNullOrWhiteSpace(raw))
            {
                return false;
            }

            string trimmed = raw.Trim();
            if (trimmed.Equals("true", StringComparison.OrdinalIgnoreCase) || trimmed == "1")
            {
                value = true;
                return true;
            }

            if (trimmed.Equals("false", StringComparison.OrdinalIgnoreCase) || trimmed == "0")
            {
                value = false;
                return true;
            }

            return false;
        }

        private static bool LooksLikeNegativeNumber(string token)
        {
            if (string.IsNullOrEmpty(token) || token.Length < 2 || token[0] != '-')
            {
                return false;
            }

            char second = token[1];
            return (second >= '0' && second <= '9') || second == '.';
        }

        private static T FindFirstComponent<T>() where T : UnityEngine.Object
        {
#if UNITY_2022_2_OR_NEWER
            return UnityEngine.Object.FindFirstObjectByType<T>();
#else
            return UnityEngine.Object.FindObjectOfType<T>();
#endif
        }
    }
}
