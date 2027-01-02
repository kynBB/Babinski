using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Babinski.Unity.Editor.Gif;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using Unity.Collections;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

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
        public bool CaptureGif;
        public bool GifOnly;
        public int GifFps;
        public float GifDurationSeconds;
        public int GifWidth;
        public int GifHeight;
        public string GifFileName;
        public string GifCamera;
        public float GifPreRollSeconds;
        public string GifValidationError;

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
            ShowHud = false,
            CaptureGif = false,
            GifOnly = false,
            GifFps = 25,
            GifDurationSeconds = 3.0f,
            GifWidth = 1280,
            GifHeight = 720,
            GifFileName = string.Empty,
            GifCamera = string.Empty,
            GifPreRollSeconds = -1.0f,
            GifValidationError = string.Empty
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
    public struct GifCaptureMetadata
    {
        public bool Enabled;
        public string FileName;
        public string FilePath;
        public int Width;
        public int Height;
        public int Fps;
        public int FrameCount;
        public float DurationSeconds;
        public long FileSizeBytes;
        public long EncodeMilliseconds;
        public string CameraPreset;
        public int CaptureMsaaSamples;
        public int PaletteColorCount;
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
        public string GifPath;
        public GifCaptureMetadata GifInfo;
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
        private const int MinGifFps = 10;
        private const int MaxGifFps = 30;
        private const float MinGifDurationSeconds = 0.5f;
        private const float MaxGifDurationSeconds = 10.0f;
        private const int MinGifWidth = 320;
        private const int MaxGifWidth = 1920;
        private const int MinGifHeight = 240;
        private const int MaxGifHeight = 1080;
        private const int MaxGifTotalFrames = 300;
        private const float MaxGifPreRollSeconds = 10.0f;
        private const float MinGifSimFramerate = 48.0f;

        private static readonly HashSet<string> WindowsReservedNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
        {
            "CON", "PRN", "AUX", "NUL",
            "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
            "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
        };

        private enum CapturePhase
        {
            Idle = 0,
            WaitingForPlayMode = 1,
            InitializingScene = 2,
            SettlingIdle = 3,
            CapturingStaticShots = 4,
            SettlingMotion = 5,
            CapturingMotionShots = 6,
            Finishing = 7,
            PreparingMotionGif = 8,
            CapturingMotionGif = 9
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

        private static bool _hasSavedCaptureFramerate;
        private static int _savedCaptureFramerate;
        private static UniversalAdditionalCameraData _gifCameraData;
        private static bool _gifOverrodeTaa;
        private static AntialiasingMode _gifSavedAntialiasingMode;
        private static RenderTexture _gifCaptureRt;
        private static RenderTexture _gifResolveRt;
        private static Texture2D _gifReadTex;
        private static int _gifActualMsaaSamples = 1;
        private static bool _gifRequiresGpuStrands;
        private static int _gifSimFramerate;
        private static int _gifCaptureIntervalFrames = 1;
        private static int _gifPreRollFrames;
        private static int _gifTargetFrameCount;
        private static int _gifHookTickCount;
        private static int _gifLastHookTickCount;
        private static int _gifLastHookProgressFrame;
        private static bool _gifCaptureCompleted;
        private static bool _gifRetriedNonMsaa;
        private static string _gifCameraPresetLabel = "Default";
        private static List<byte[]> _gifFrames;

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

                if (key.Equals("-babinskiCaptureGif", StringComparison.OrdinalIgnoreCase))
                {
                    opts.CaptureGif = ConsumeBoolFlag(args, ref i, value, key, opts.CaptureGif);
                    continue;
                }

                if (key.Equals("-babinskiGifOnly", StringComparison.OrdinalIgnoreCase))
                {
                    opts.GifOnly = ConsumeBoolFlag(args, ref i, value, key, opts.GifOnly);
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
                bool isGifFps = key.Equals("-babinskiGifFps", StringComparison.OrdinalIgnoreCase);
                bool isGifDuration = key.Equals("-babinskiGifDuration", StringComparison.OrdinalIgnoreCase);
                bool isGifWidth = key.Equals("-babinskiGifWidth", StringComparison.OrdinalIgnoreCase);
                bool isGifHeight = key.Equals("-babinskiGifHeight", StringComparison.OrdinalIgnoreCase);
                bool isGifFileName = key.Equals("-babinskiGifFileName", StringComparison.OrdinalIgnoreCase);
                bool isGifCamera = key.Equals("-babinskiGifCamera", StringComparison.OrdinalIgnoreCase);
                bool isGifPreRoll = key.Equals("-babinskiGifPreRollSeconds", StringComparison.OrdinalIgnoreCase);

                bool isGifOption = isGifFps || isGifDuration || isGifWidth || isGifHeight || isGifFileName || isGifCamera || isGifPreRoll;
                if (!isOutDir && !isScenePath && !isWidth && !isHeight && !isSettle && !isMotionSample && !isTimeout && !isMotionPreset && !isGifOption)
                {
                    continue;
                }

                bool isNumericOption = isWidth || isHeight || isSettle || isMotionSample || isTimeout || isGifFps || isGifDuration || isGifWidth || isGifHeight || isGifPreRoll;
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
                    string msg = $"Missing or empty value for {key}.";
                    Debug.LogWarning($"[Babinski Studio CLI] {msg} Keeping default/current value.");
                    if (isGifOption)
                    {
                        AppendGifValidationError(ref opts, msg);
                    }
                    continue;
                }

                if (isGifFps)
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int gifFps))
                    {
                        opts.GifFps = gifFps;
                    }
                    else
                    {
                        string msg = $"Invalid -babinskiGifFps value '{value}'.";
                        Debug.LogWarning($"[Babinski Studio CLI] {msg}");
                        AppendGifValidationError(ref opts, msg);
                    }
                    continue;
                }

                if (isGifDuration)
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float gifDur) &&
                        !float.IsNaN(gifDur) && !float.IsInfinity(gifDur))
                    {
                        opts.GifDurationSeconds = gifDur;
                    }
                    else
                    {
                        string msg = $"Invalid -babinskiGifDuration value '{value}'.";
                        Debug.LogWarning($"[Babinski Studio CLI] {msg}");
                        AppendGifValidationError(ref opts, msg);
                    }
                    continue;
                }

                if (isGifWidth)
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int gifW))
                    {
                        opts.GifWidth = gifW;
                    }
                    else
                    {
                        string msg = $"Invalid -babinskiGifWidth value '{value}'.";
                        Debug.LogWarning($"[Babinski Studio CLI] {msg}");
                        AppendGifValidationError(ref opts, msg);
                    }
                    continue;
                }

                if (isGifHeight)
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int gifH))
                    {
                        opts.GifHeight = gifH;
                    }
                    else
                    {
                        string msg = $"Invalid -babinskiGifHeight value '{value}'.";
                        Debug.LogWarning($"[Babinski Studio CLI] {msg}");
                        AppendGifValidationError(ref opts, msg);
                    }
                    continue;
                }

                if (isGifFileName)
                {
                    opts.GifFileName = value.Trim();
                    continue;
                }

                if (isGifCamera)
                {
                    opts.GifCamera = value.Trim();
                    continue;
                }

                if (isGifPreRoll)
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float preRoll) &&
                        !float.IsNaN(preRoll) && !float.IsInfinity(preRoll))
                    {
                        opts.GifPreRollSeconds = preRoll;
                    }
                    else
                    {
                        string msg = $"Invalid -babinskiGifPreRollSeconds value '{value}'.";
                        Debug.LogWarning($"[Babinski Studio CLI] {msg}");
                        AppendGifValidationError(ref opts, msg);
                    }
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

        private static PixelAnalysisResult AnalyzeCapturedPixels(NativeArray<Color32> pixels)
        {
            if (!pixels.IsCreated || pixels.Length == 0)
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

        /// <summary>
        /// GIF 書き出しモードが有効かどうかを返す。
        /// </summary>
        public static bool IsGifCaptureRequested(in CaptureCliOptions opts)
        {
            return opts.CaptureGif || opts.GifOnly;
        }

        /// <summary>
        /// GIF 出力ファイル名（パス区切り・トラバーサル・Windows 予約語・不正拡張子を拒否）を検証する。
        /// </summary>
        public static bool ValidateGifFileName(string rawFileName, out string normalizedFileName, out string error)
        {
            normalizedFileName = string.Empty;
            error = string.Empty;

            if (string.IsNullOrWhiteSpace(rawFileName))
            {
                error = "GIF file name is empty.";
                return false;
            }

            if (rawFileName[0] == ' ' || rawFileName[rawFileName.Length - 1] == ' ' || rawFileName[rawFileName.Length - 1] == '.')
            {
                error = $"GIF file name must not have leading/trailing whitespace or a trailing dot: '{rawFileName}'.";
                return false;
            }

            if (rawFileName.Contains("/") || rawFileName.Contains("\\") || rawFileName.Contains(".."))
            {
                error = $"GIF file name must be a plain file name without path separators or traversal: '{rawFileName}'.";
                return false;
            }

            for (int i = 0; i < rawFileName.Length; i++)
            {
                char ch = rawFileName[i];
                if (ch < 0x20 || ch == ':' || ch == '*' || ch == '?' || ch == '<' || ch == '>' || ch == '|' || ch == '"')
                {
                    error = $"GIF file name contains an invalid character: '{rawFileName}'.";
                    return false;
                }
            }

            if (!rawFileName.EndsWith(".gif", StringComparison.OrdinalIgnoreCase))
            {
                error = $"GIF file name must end with '.gif': '{rawFileName}'.";
                return false;
            }

            string stem = rawFileName.Substring(0, rawFileName.Length - 4);
            if (string.IsNullOrEmpty(stem) || stem[stem.Length - 1] == ' ' || stem[stem.Length - 1] == '.')
            {
                error = $"GIF file name has an invalid stem: '{rawFileName}'.";
                return false;
            }

            int firstDot = rawFileName.IndexOf('.');
            string deviceToken = firstDot > 0 ? rawFileName.Substring(0, firstDot) : rawFileName;
            if (WindowsReservedNames.Contains(deviceToken))
            {
                error = $"GIF file name uses a reserved Windows device name: '{rawFileName}'.";
                return false;
            }

            normalizedFileName = rawFileName;
            return true;
        }

        /// <summary>
        /// 明示指定があればその GIF ファイル名を、未指定なら motion_{MotionPreset}.gif を返す。
        /// </summary>
        public static string ResolveGifFileName(in CaptureCliOptions opts)
        {
            return string.IsNullOrEmpty(opts.GifFileName)
                ? $"motion_{opts.MotionPreset}.gif"
                : opts.GifFileName;
        }

        /// <summary>
        /// GIF 書き出しオプション一式の整合性・安全上限を検証する。GIF 無効時は常に true を返す。
        /// </summary>
        public static bool ValidateGifOptions(in CaptureCliOptions opts, out string error)
        {
            error = string.Empty;
            if (!IsGifCaptureRequested(opts))
            {
                return true;
            }

            if (!string.IsNullOrEmpty(opts.GifValidationError))
            {
                error = opts.GifValidationError;
                return false;
            }

            if (opts.GifFps < MinGifFps || opts.GifFps > MaxGifFps)
            {
                error = $"Invalid -babinskiGifFps ({opts.GifFps}). Allowed range is {MinGifFps}..{MaxGifFps}.";
                return false;
            }

            if (float.IsNaN(opts.GifDurationSeconds) || float.IsInfinity(opts.GifDurationSeconds) ||
                opts.GifDurationSeconds < MinGifDurationSeconds || opts.GifDurationSeconds > MaxGifDurationSeconds)
            {
                error = $"Invalid -babinskiGifDuration ({opts.GifDurationSeconds}). Allowed range is {MinGifDurationSeconds:F1}..{MaxGifDurationSeconds:F1} seconds.";
                return false;
            }

            if (opts.GifWidth < MinGifWidth || opts.GifWidth > MaxGifWidth)
            {
                error = $"Invalid -babinskiGifWidth ({opts.GifWidth}). Allowed range is {MinGifWidth}..{MaxGifWidth}.";
                return false;
            }

            if (opts.GifHeight < MinGifHeight || opts.GifHeight > MaxGifHeight)
            {
                error = $"Invalid -babinskiGifHeight ({opts.GifHeight}). Allowed range is {MinGifHeight}..{MaxGifHeight}.";
                return false;
            }

            int totalFrames = Mathf.RoundToInt(opts.GifDurationSeconds * opts.GifFps);
            if (totalFrames < 2 || totalFrames > MaxGifTotalFrames)
            {
                error = $"Requested GIF frame count ({totalFrames} = {opts.GifDurationSeconds:F2}s * {opts.GifFps}fps) is out of range (2..{MaxGifTotalFrames}).";
                return false;
            }

            if (float.IsNaN(opts.GifPreRollSeconds) || float.IsInfinity(opts.GifPreRollSeconds) ||
                opts.GifPreRollSeconds > MaxGifPreRollSeconds)
            {
                error = $"Invalid -babinskiGifPreRollSeconds ({opts.GifPreRollSeconds}). Must be finite and <= {MaxGifPreRollSeconds:F1} seconds (negative = auto).";
                return false;
            }

            if (!string.IsNullOrEmpty(opts.GifFileName) && !ValidateGifFileName(opts.GifFileName, out _, out string nameErr))
            {
                error = nameErr;
                return false;
            }

            if (!string.IsNullOrWhiteSpace(opts.GifCamera) &&
                !opts.GifCamera.Trim().Equals("Default", StringComparison.OrdinalIgnoreCase))
            {
                if (!TryParseCameraViewPresetName(opts.GifCamera, out _))
                {
                    error = $"Invalid -babinskiGifCamera value '{opts.GifCamera}'. Use 'Default' or a CameraViewPreset name (Back, Side, ThreeQuarter, Front, Top).";
                    return false;
                }
            }

            return true;
        }

        private static bool TryParseCameraViewPresetName(string raw, out CameraViewPreset preset)
        {
            preset = CameraViewPreset.Back;
            if (string.IsNullOrWhiteSpace(raw))
            {
                return false;
            }

            string trimmed = raw.Trim();
            string[] names = Enum.GetNames(typeof(CameraViewPreset));
            for (int i = 0; i < names.Length; i++)
            {
                if (trimmed.Equals(names[i], StringComparison.OrdinalIgnoreCase))
                {
                    preset = (CameraViewPreset)Enum.Parse(typeof(CameraViewPreset), names[i]);
                    return true;
                }
            }

            return false;
        }

        /// <summary>
        /// SolverConfig.Default の 1 フレームあたり最大サブステップ枠（32/960 = 1/30s）および
        /// PonytailSimulationRunner の dt 上限（0.05s）を超えないよう、
        /// 物理シミュレーション用 Time.captureFramerate と撮影間引き間隔を算出する。
        /// </summary>
        public static void ComputeGifSimulationStepping(int gifFps, out int captureFramerate, out int captureIntervalFrames)
        {
            int clampedFps = Mathf.Clamp(gifFps, MinGifFps, MaxGifFps);
            captureIntervalFrames = Mathf.Max(2, Mathf.CeilToInt(MinGifSimFramerate / clampedFps));
            captureFramerate = clampedFps * captureIntervalFrames;
        }

        /// <summary>
        /// 録画開始前にモーションと物理を 1 周期静定させるためのプリセット別デフォルトプレロール秒数を返す。
        /// </summary>
        public static float ResolveDefaultGifPreRollSeconds(MotionPreset preset)
        {
            switch (preset)
            {
                case MotionPreset.SuddenTurn90: return 2.6f;
                case MotionPreset.JumpLanding: return 1.8f;
                case MotionPreset.Idle: return 1.2f;
                case MotionPreset.Nodding: return 2.0f / 1.35f;
                case MotionPreset.FigureEightJogging: return 0.0f;
                case MotionPreset.ShoulderTiltTest: return 1.2f;
                default: return 1.2f;
            }
        }

        private static void AppendGifValidationError(ref CaptureCliOptions opts, string message)
        {
            if (string.IsNullOrEmpty(opts.GifValidationError))
            {
                opts.GifValidationError = message;
            }
            else
            {
                opts.GifValidationError = opts.GifValidationError + "; " + message;
            }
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

            if (!ValidateGifOptions(opts, out string gifErr))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, exitCode: 1, gifErr);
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
                        StepShotSequence(
                            MotionShots,
                            nextPhase: IsGifCaptureRequested(_options)
                                ? CapturePhase.PreparingMotionGif
                                : CapturePhase.Finishing);
                        break;

                    case CapturePhase.PreparingMotionGif:
                        StepPreparingMotionGif();
                        break;

                    case CapturePhase.CapturingMotionGif:
                        StepCapturingMotionGif();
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

            if (_options.GifOnly)
            {
                _phaseStartFrame = -1;
                _phase = CapturePhase.PreparingMotionGif;
                return;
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

            ReleaseGifResources();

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

        private static void StepPreparingMotionGif()
        {
            bool gpuAvailable = _hairRenderer != null && _strandExpand != null && SystemInfo.supportsComputeShaders;
            if (!gpuAvailable && !_options.AllowCpuFallback)
            {
                FailJob(
                    exitCode: 1,
                    $"GIF capture requires GPU strand pipeline, but compute/renderer is unavailable (supportsCompute={SystemInfo.supportsComputeShaders}, expand={_strandExpand != null}, hairRenderer={_hairRenderer != null}).");
                return;
            }

            ReleaseCaptureResources();

            _gifRequiresGpuStrands = gpuAvailable;
            ApplyShotVisualMode(gpuAvailable ? ShotKind.GpuStrands : ShotKind.WhiteLines);

            _gifCameraPresetLabel = "Default";
            if (_orbitCamera != null)
            {
                _orbitCamera.FollowTiePosition = false;
                _orbitCamera.ResetCamera();
                ApplyGifCameraPresetIfSpecified(_options.GifCamera, out _gifCameraPresetLabel);
            }

            // TAA が有効だと静止背景が毎フレーム揺れて差分透過が効かなくなるため、録画中のみ無効化して復元する
            _gifCameraData = _captureCamera != null ? _captureCamera.GetComponent<UniversalAdditionalCameraData>() : null;
            _gifOverrodeTaa = false;
            if (_gifCameraData != null && _gifCameraData.antialiasing == AntialiasingMode.TemporalAntiAliasing)
            {
                _gifSavedAntialiasingMode = _gifCameraData.antialiasing;
                _gifCameraData.antialiasing = AntialiasingMode.None;
                _gifOverrodeTaa = true;
            }

            ComputeGifSimulationStepping(_options.GifFps, out _gifSimFramerate, out _gifCaptureIntervalFrames);
            if (!_hasSavedCaptureFramerate)
            {
                _savedCaptureFramerate = Time.captureFramerate;
                _hasSavedCaptureFramerate = true;
            }

            Time.captureFramerate = _gifSimFramerate;

            if (!AllocateGifRenderTargets(_options.GifWidth, _options.GifHeight, requestedMsaa: 4, out string rtErr))
            {
                FailJob(exitCode: 1, rtErr);
                return;
            }

            float preRollSec = _options.GifPreRollSeconds >= 0.0f
                ? _options.GifPreRollSeconds
                : ResolveDefaultGifPreRollSeconds(_options.MotionPreset);
            _gifPreRollFrames = Mathf.Max(ModeWarmupFrames, Mathf.RoundToInt(preRollSec * _gifSimFramerate));
            _gifTargetFrameCount = Mathf.RoundToInt(_options.GifDurationSeconds * _options.GifFps);
            _gifHookTickCount = 0;
            _gifLastHookTickCount = 0;
            _gifLastHookProgressFrame = Time.frameCount;
            _gifCaptureCompleted = false;
            _gifRetriedNonMsaa = false;
            _gifFrames = new List<byte[]>(_gifTargetFrameCount);

            _runner.IsPaused = false;
            _runner.TimeScale = 1.0f;
            _runner.SelectMotionPreset(_options.MotionPreset, resetSimulation: true);
            if (_visualizer != null)
            {
                _visualizer.ClearTrailHistory();
            }

            Debug.Log(
                $"[Babinski Studio CLI] Starting GIF capture: preset={_options.MotionPreset}, {_options.GifWidth}x{_options.GifHeight}, " +
                $"fps={_options.GifFps}, frames={_gifTargetFrameCount}, simHz={_gifSimFramerate}, interval={_gifCaptureIntervalFrames}, " +
                $"preRoll={preRollSec:F2}s ({_gifPreRollFrames}f), camera={_gifCameraPresetLabel}, msaa={_gifActualMsaaSamples}x.");

            EnsureGifCaptureHookAttached();
            _phase = CapturePhase.CapturingMotionGif;
        }

        private static void StepCapturingMotionGif()
        {
            if (_gifCaptureCompleted)
            {
                _phase = CapturePhase.Finishing;
                return;
            }

            if (_gifHookTickCount != _gifLastHookTickCount)
            {
                _gifLastHookTickCount = _gifHookTickCount;
                _gifLastHookProgressFrame = Time.frameCount;
                return;
            }

            int stalledFrames = Time.frameCount - _gifLastHookProgressFrame;
            if (stalledFrames >= StallCheckFrames)
            {
                FailJob(exitCode: 1, $"GIF capture hook stalled at tick {_gifHookTickCount} after {stalledFrames} frames.");
            }
        }

        private static void EnsureGifCaptureHookAttached()
        {
            if (_captureHook != null)
            {
                _captureHook.SetCallback(OnGifHookLateUpdate);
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
                    "Failed to attach BabinskiCliCaptureHook for GIF capture.");
            }

            _captureHook.SetCallback(OnGifHookLateUpdate);
        }

        private static void OnGifHookLateUpdate()
        {
            if (_gifCaptureCompleted || _captureCamera == null || _gifFrames == null)
            {
                return;
            }

            try
            {
                _gifHookTickCount++;
                if (_gifHookTickCount <= _gifPreRollFrames)
                {
                    return;
                }

                if (_gifRequiresGpuStrands && (_strandExpand == null || !_strandExpand.HasValidOutput))
                {
                    FailJob(exitCode: 1, $"StrandExpandController.HasValidOutput is false during GIF capture (tick={_gifHookTickCount}).");
                    return;
                }

                int recTick = _gifHookTickCount - _gifPreRollFrames - 1;
                if (recTick % _gifCaptureIntervalFrames != 0)
                {
                    return;
                }

                byte[] frameRgb24 = CaptureGifFrameRgb24(checkBlankFrame: _gifFrames.Count == 0, out bool wasFlat);
                if (_gifFrames.Count == 0 && wasFlat)
                {
                    if (_gifActualMsaaSamples > 1 && !_gifRetriedNonMsaa)
                    {
                        Debug.LogWarning(
                            $"[Babinski Studio CLI] GIF frame 0 captured flat with {_gifActualMsaaSamples}x MSAA. Retrying once with 1x non-MSAA RT.");
                        _gifRetriedNonMsaa = true;
                        ReleaseGifRenderTargetsOnly();
                        if (!AllocateGifRenderTargets(_options.GifWidth, _options.GifHeight, requestedMsaa: 1, out string retryRtErr))
                        {
                            FailJob(exitCode: 1, retryRtErr);
                            return;
                        }

                        frameRgb24 = CaptureGifFrameRgb24(checkBlankFrame: true, out wasFlat);
                    }

                    if (wasFlat)
                    {
                        FailJob(exitCode: 1, "GIF frame 0 captured flat/blank after rendering.");
                        return;
                    }
                }

                _gifFrames.Add(frameRgb24);

                if (_gifFrames.Count >= _gifTargetFrameCount)
                {
                    FinishGifCaptureAndEncode();
                }
            }
            catch (Exception ex)
            {
                FailJob(exitCode: 1, $"Unhandled exception during GIF LateUpdate capture: {ex}");
            }
        }

        private static byte[] CaptureGifFrameRgb24(bool checkBlankFrame, out bool isFlat)
        {
            isFlat = false;
            int width = _options.GifWidth;
            int height = _options.GifHeight;

            RenderTexture prevActive = RenderTexture.active;
            RenderTexture savedCameraTarget = _captureCamera.targetTexture;
            bool savedAllowMsaa = _captureCamera.allowMSAA;

            try
            {
                try
                {
                    _captureCamera.targetTexture = _gifCaptureRt;
                    _captureCamera.allowMSAA = _gifActualMsaaSamples > 1;
                    _captureCamera.Render();
                }
                finally
                {
                    _captureCamera.targetTexture = savedCameraTarget;
                    _captureCamera.allowMSAA = savedAllowMsaa;
                }

                RenderTexture readSource = _gifCaptureRt;
                if (_gifActualMsaaSamples > 1 && _gifResolveRt != null)
                {
                    RenderTexture.active = null;
                    _gifCaptureRt.ResolveAntiAliasedSurface(_gifResolveRt);
                    readSource = _gifResolveRt;
                }

                RenderTexture.active = readSource;
                _gifReadTex.ReadPixels(new Rect(0.0f, 0.0f, width, height), 0, 0, recalculateMipMaps: false);

                NativeArray<Color32> raw = _gifReadTex.GetRawTextureData<Color32>();
                if (checkBlankFrame)
                {
                    PixelAnalysisResult analysis = AnalyzeCapturedPixels(raw);
                    isFlat = analysis.IsFlatImage;
                    if (isFlat)
                    {
                        return null;
                    }
                }

                byte[] rgb24 = new byte[width * height * 3];
                GifWriter.CopyFlipVerticalRgba32ToRgb24(raw, width, height, rgb24);
                return rgb24;
            }
            finally
            {
                RenderTexture.active = prevActive;
            }
        }

        private static void FinishGifCaptureAndEncode()
        {
            if (_runner != null)
            {
                _runner.IsPaused = true;
            }

            List<byte[]> framesToEncode = _gifFrames;
            _gifFrames = null;
            int msaaUsed = _gifActualMsaaSamples;
            string cameraLabel = _gifCameraPresetLabel;

            // エンコード前にフック・RT・TAA・Time.captureFramerate を解放復元する
            ReleaseCaptureResources();

            string fileName = ResolveGifFileName(_options);
            string fullPath = Path.GetFullPath(Path.Combine(_options.OutputDirectory, fileName));

            GifEncodeResult encodeResult;
            try
            {
                encodeResult = GifWriter.EncodeToFile(
                    fullPath,
                    _options.GifWidth,
                    _options.GifHeight,
                    _options.GifFps,
                    framesToEncode);
            }
            finally
            {
                if (framesToEncode != null)
                {
                    framesToEncode.Clear();
                }
            }

            if (_report == null)
            {
                _report = CreateInitialReport(_options);
            }

            _report.GifPath = fullPath;
            _report.GifInfo = new GifCaptureMetadata
            {
                Enabled = true,
                FileName = fileName,
                FilePath = fullPath,
                Width = encodeResult.Width,
                Height = encodeResult.Height,
                Fps = encodeResult.Fps,
                FrameCount = encodeResult.FrameCount,
                DurationSeconds = encodeResult.Fps > 0 ? (float)encodeResult.FrameCount / encodeResult.Fps : 0.0f,
                FileSizeBytes = encodeResult.FileSizeBytes,
                EncodeMilliseconds = encodeResult.EncodeMilliseconds,
                CameraPreset = cameraLabel,
                CaptureMsaaSamples = msaaUsed,
                PaletteColorCount = encodeResult.PaletteColorCount
            };

            Debug.Log(
                $"[Babinski Studio CLI] Encoded GIF '{fileName}' -> {fullPath} " +
                $"({encodeResult.Width}x{encodeResult.Height}, {encodeResult.FrameCount}f @ {encodeResult.Fps}fps, " +
                $"{encodeResult.FileSizeBytes / (1024.0 * 1024.0):F2} MB, colors={encodeResult.PaletteColorCount}, encode={encodeResult.EncodeMilliseconds} ms).");

            _gifCaptureCompleted = true;
        }

        private static bool AllocateGifRenderTargets(int width, int height, int requestedMsaa, out string error)
        {
            error = string.Empty;
            ReleaseGifRenderTargetsOnly();

            bool useSrgb = QualitySettings.activeColorSpace == ColorSpace.Linear;
            int msaa = ResolveCaptureMsaaSamples(width, height, requestedMsaa);
            RenderTextureDescriptor captureDesc = new RenderTextureDescriptor(width, height, RenderTextureFormat.ARGB32, 24)
            {
                msaaSamples = msaa,
                sRGB = useSrgb,
                useMipMap = false,
                autoGenerateMips = false
            };

            _gifCaptureRt = new RenderTexture(captureDesc)
            {
                name = "BabinskiCliGifCaptureRT"
            };
            if (!_gifCaptureRt.Create())
            {
                ReleaseGifRenderTargetsOnly();
                error = $"Failed to create GIF capture RenderTexture ({width}x{height}, msaa={msaa}, sRGB={useSrgb}).";
                return false;
            }

            _gifActualMsaaSamples = _gifCaptureRt.antiAliasing;
            if (_gifActualMsaaSamples > 1)
            {
                RenderTextureDescriptor resolveDesc = new RenderTextureDescriptor(width, height, _gifCaptureRt.graphicsFormat, 0)
                {
                    msaaSamples = 1,
                    useMipMap = false,
                    autoGenerateMips = false
                };
                _gifResolveRt = new RenderTexture(resolveDesc)
                {
                    name = "BabinskiCliGifResolveRT"
                };
                if (!_gifResolveRt.Create())
                {
                    ReleaseGifRenderTargetsOnly();
                    error = $"Failed to create GIF resolve RenderTexture ({width}x{height}, msaa=1, format={_gifCaptureRt.graphicsFormat}).";
                    return false;
                }
            }

            _gifReadTex = new Texture2D(width, height, TextureFormat.RGBA32, mipChain: false, linear: false);
            return true;
        }

        private static void ReleaseGifRenderTargetsOnly()
        {
            if (_gifReadTex != null)
            {
                UnityEngine.Object.DestroyImmediate(_gifReadTex);
                _gifReadTex = null;
            }

            if (_gifResolveRt != null)
            {
                _gifResolveRt.Release();
                UnityEngine.Object.DestroyImmediate(_gifResolveRt);
                _gifResolveRt = null;
            }

            if (_gifCaptureRt != null)
            {
                _gifCaptureRt.Release();
                UnityEngine.Object.DestroyImmediate(_gifCaptureRt);
                _gifCaptureRt = null;
            }
        }

        private static void ReleaseGifResources()
        {
            ReleaseGifRenderTargetsOnly();

            if (_gifFrames != null)
            {
                _gifFrames.Clear();
                _gifFrames = null;
            }

            if (_gifOverrodeTaa)
            {
                if (_gifCameraData != null)
                {
                    _gifCameraData.antialiasing = _gifSavedAntialiasingMode;
                }

                _gifOverrodeTaa = false;
            }

            _gifCameraData = null;

            if (_hasSavedCaptureFramerate)
            {
                Time.captureFramerate = _savedCaptureFramerate;
                _hasSavedCaptureFramerate = false;
            }
        }

        private static void ApplyGifCameraPresetIfSpecified(string cameraOption, out string label)
        {
            label = "Default";
            if (string.IsNullOrWhiteSpace(cameraOption))
            {
                return;
            }

            string trimmed = cameraOption.Trim();
            if (trimmed.Equals("Default", StringComparison.OrdinalIgnoreCase))
            {
                return;
            }

            if (!TryParseCameraViewPresetName(trimmed, out CameraViewPreset preset))
            {
                return;
            }

            float yaw;
            float pitch;
            float dist;
            switch (preset)
            {
                case CameraViewPreset.Back:
                    yaw = 180.0f; pitch = 10.0f; dist = 1.05f;
                    break;
                case CameraViewPreset.Side:
                    yaw = 90.0f; pitch = 8.0f; dist = 1.10f;
                    break;
                case CameraViewPreset.ThreeQuarter:
                    yaw = 140.0f; pitch = 14.0f; dist = 1.15f;
                    break;
                case CameraViewPreset.Front:
                    yaw = 0.0f; pitch = 10.0f; dist = 1.15f;
                    break;
                case CameraViewPreset.Top:
                    yaw = 180.0f; pitch = 68.0f; dist = 1.15f;
                    break;
                default:
                    return;
            }

            SerializedObject so = new SerializedObject(_orbitCamera);
            SerializedProperty targetProp = so.FindProperty("_targetPosition");
            Vector3 targetPos = targetProp != null ? targetProp.vector3Value : new Vector3(0.0f, 1.38f, -0.08f);
            _orbitCamera.ConfigureInitialView(targetPos, yaw, pitch, dist);
            label = preset.ToString();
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

            if (!_options.GifOnly)
            {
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
            }

            if (IsGifCaptureRequested(_options))
            {
                if (!_report.GifInfo.Enabled || string.IsNullOrEmpty(_report.GifPath))
                {
                    failures.Add("GIF export was requested, but no GIF output was recorded.");
                }
                else if (!File.Exists(_report.GifPath) || _report.GifInfo.FileSizeBytes <= 0)
                {
                    failures.Add($"Recorded GIF file is missing or empty: '{_report.GifPath}'.");
                }
                else if (_report.GifInfo.FrameCount < 2)
                {
                    failures.Add($"Recorded GIF has fewer than 2 frames ({_report.GifInfo.FrameCount}).");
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

                Debug.Log($"[Babinski Studio CLI] Verification capture PASS ({_report.Shots.Count} shots, gif={_report.GifInfo.Enabled}, output='{Path.GetFullPath(_options.OutputDirectory)}').");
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
                Shots = new List<CapturedShotReport>(),
                GifPath = string.Empty,
                GifInfo = default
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
