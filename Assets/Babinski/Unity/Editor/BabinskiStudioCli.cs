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
    /// - URP の Linear 色空間・4x MSAA（Alpha-to-Coverage）に対応した RenderTexture へ描画・ReadPixels するため、
    ///   ウィンドウ非表示の -batchmode でも Game ビューと同等の PNG を確実に出力する。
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
        private static DebugOrbitCamera _orbitCamera;
        private static KpiHudOverlay _hud;
        private static Camera _captureCamera;

        private static int _phaseStartFrame;
        private static int _currentShotIndex;
        private static bool _shotModeApplied;
        private static int _shotModeAppliedFrame;
        private static bool _captureArmed;
        private static int _captureArmedFrame;
        private static bool _captureCompletedThisShot;
        private static bool _captureUsedFallback;
        private static bool _syncRetryRequested;
        private static bool _isRetryReadback;
        private static ShotSpec _activeShotSpec;

        private static RenderTexture _captureRt;
        private static RenderTexture _savedCameraTarget;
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
                    opts.UseExistingScene = ParseBoolOrTrue(value);
                    continue;
                }

                if (key.Equals("-babinskiAllowCpuFallback", StringComparison.OrdinalIgnoreCase))
                {
                    opts.AllowCpuFallback = ParseBoolOrTrue(value);
                    continue;
                }

                if (key.Equals("-babinskiShowHud", StringComparison.OrdinalIgnoreCase))
                {
                    opts.ShowHud = ParseBoolOrTrue(value);
                    continue;
                }

                if (value == null && i + 1 < args.Length && !string.IsNullOrEmpty(args[i + 1]) && args[i + 1][0] != '-')
                {
                    value = args[++i];
                }

                if (string.IsNullOrWhiteSpace(value))
                {
                    continue;
                }

                if (key.Equals("-babinskiOutDir", StringComparison.OrdinalIgnoreCase))
                {
                    opts.OutputDirectory = value.Trim();
                }
                else if (key.Equals("-babinskiScenePath", StringComparison.OrdinalIgnoreCase))
                {
                    opts.SceneAssetPath = value.Trim();
                }
                else if (key.Equals("-babinskiWidth", StringComparison.OrdinalIgnoreCase))
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int w))
                    {
                        opts.Width = Mathf.Clamp(w, 320, 3840);
                    }
                }
                else if (key.Equals("-babinskiHeight", StringComparison.OrdinalIgnoreCase))
                {
                    if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int h))
                    {
                        opts.Height = Mathf.Clamp(h, 240, 2160);
                    }
                }
                else if (key.Equals("-babinskiSettleSeconds", StringComparison.OrdinalIgnoreCase))
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float sec) &&
                        !float.IsNaN(sec) && !float.IsInfinity(sec))
                    {
                        opts.SettleSeconds = Mathf.Clamp(sec, 0.1f, 10.0f);
                    }
                }
                else if (key.Equals("-babinskiMotionSampleSeconds", StringComparison.OrdinalIgnoreCase))
                {
                    if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float msec) &&
                        !float.IsNaN(msec) && !float.IsInfinity(msec))
                    {
                        opts.MotionSampleSeconds = Mathf.Clamp(msec, 0.1f, 10.0f);
                    }
                }
                else if (key.Equals("-babinskiTimeoutSeconds", StringComparison.OrdinalIgnoreCase))
                {
                    if (double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double tsec) &&
                        !double.IsNaN(tsec) && !double.IsInfinity(tsec))
                    {
                        opts.TimeoutSeconds = Math.Max(15.0, Math.Min(600.0, tsec));
                    }
                }
                else if (key.Equals("-babinskiMotionPreset", StringComparison.OrdinalIgnoreCase))
                {
                    if (Enum.TryParse(value, ignoreCase: true, out MotionPreset parsedPreset))
                    {
                        opts.MotionPreset = parsedPreset;
                    }
                }
            }

            return opts;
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

            if (state == PlayModeStateChange.ExitingPlayMode && SessionState.GetBool(KeyActive, false) && _phase != CapturePhase.Finishing)
            {
                ReleaseCaptureResources();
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

            _runner.IsPaused = false;
            _runner.TimeScale = 1.0f;
            _runner.SelectMotionPreset(MotionPreset.Idle, resetSimulation: true);

            _phaseStartFrame = Time.frameCount;
            _phase = CapturePhase.SettlingIdle;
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
                _captureCompletedThisShot = false;
                _captureUsedFallback = false;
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
                ReleaseCaptureResources();
                _shotModeApplied = false;
                _captureArmed = false;
                _syncRetryRequested = false;
                _isRetryReadback = false;
                _currentShotIndex++;
                return;
            }

            // 通常の Play Mode 描画ループでコールバックが発火しなかった場合のフォールバック
            if (_syncRetryRequested || Time.frameCount >= _captureArmedFrame + RenderCallbackTimeoutFrames)
            {
                _syncRetryRequested = false;
                _captureUsedFallback = true;
                _isRetryReadback = true;
                // ReadRenderTextureAndSave の finally で復元されたターゲットを再バインドする
                if (_captureCamera != null && _captureRt != null)
                {
                    _captureCamera.targetTexture = _captureRt;
                }
                _captureCamera.Render();
                if (!_captureCompletedThisShot)
                {
                    ReadRenderTextureAndSave(_captureCamera);
                }
                _isRetryReadback = false;

                ReleaseCaptureResources();
                _shotModeApplied = false;
                _captureArmed = false;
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

                    if (_hairTie != null)
                    {
                        _hairTie.RenderEnabled = false;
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

                    _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                    _captureCamera.backgroundColor = new Color(0.08f, 0.09f, 0.12f, 1.0f);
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

            _activeShotSpec = spec;
            _captureCompletedThisShot = false;
            _captureArmed = true;
            _captureArmedFrame = Time.frameCount;
            _syncRetryRequested = false;
            _isRetryReadback = false;

            // URP の Alpha-to-Coverage（4x MSAA）と Linear 色空間 -> sRGB 出力の双方を厳密に合わせる
            RenderTextureDescriptor desc = new RenderTextureDescriptor(_options.Width, _options.Height, RenderTextureFormat.ARGB32, 24)
            {
                msaaSamples = 4,
                sRGB = QualitySettings.activeColorSpace == ColorSpace.Linear
            };
            int supportedMsaa = SystemInfo.GetRenderTextureSupportedMSAASampleCount(desc);
            desc.msaaSamples = supportedMsaa >= 4 ? 4 : (supportedMsaa >= 2 ? 2 : 1);

            _captureRt = new RenderTexture(desc)
            {
                name = "BabinskiCliCaptureRT"
            };
            _captureRt.Create();

            _savedCameraTarget = _captureCamera.targetTexture;
            _captureCamera.targetTexture = _captureRt;

            RenderPipelineManager.endCameraRendering += OnEndCameraRendering;
            Camera.onPostRender += OnBuiltInPostRender;
        }

        private static void OnEndCameraRendering(ScriptableRenderContext context, Camera renderedCamera)
        {
            if (!_captureArmed || _captureCompletedThisShot || renderedCamera != _captureCamera)
            {
                return;
            }

            ReadRenderTextureAndSave(renderedCamera);
        }

        private static void OnBuiltInPostRender(Camera renderedCamera)
        {
            if (!_captureArmed || _captureCompletedThisShot || renderedCamera != _captureCamera)
            {
                return;
            }

            ReadRenderTextureAndSave(renderedCamera);
        }

        private static void ReadRenderTextureAndSave(Camera cam)
        {
            if (_captureRt == null || _captureCompletedThisShot)
            {
                return;
            }

            RenderTexture prevActive = RenderTexture.active;
            Texture2D tex = null;
            try
            {
                if (_captureRt.antiAliasing > 1)
                {
                    _captureRt.ResolveAntiAliasedSurface();
                }

                RenderTexture.active = _captureRt;
                tex = new Texture2D(_captureRt.width, _captureRt.height, TextureFormat.RGBA32, mipChain: false);
                tex.ReadPixels(new Rect(0.0f, 0.0f, _captureRt.width, _captureRt.height), 0, 0, recalculateMipMaps: false);
                tex.Apply(updateMipmaps: false, makeNoLongerReadable: false);

                Color32[] pixels = tex.GetPixels32();
                PixelAnalysisResult analysis = AnalyzeCapturedPixels(pixels);
                if (analysis.IsFlatImage && !_isRetryReadback)
                {
                    _syncRetryRequested = true;
                    return;
                }

                ValidateShotPixels(_activeShotSpec.ShotId, _activeShotSpec.IsSilhouette, analysis, out string warning);

                byte[] pngBytes = tex.EncodeToPNG();
                string fullPath = Path.GetFullPath(Path.Combine(_options.OutputDirectory, _activeShotSpec.FileName));
                File.WriteAllBytes(fullPath, pngBytes);

                _report.Shots.Add(new CapturedShotReport
                {
                    ShotId = _activeShotSpec.ShotId,
                    FileName = _activeShotSpec.FileName,
                    FullPath = fullPath,
                    Captured = true,
                    Skipped = false,
                    Width = _captureRt.width,
                    Height = _captureRt.height,
                    SimulatedTimeSeconds = (float)_runner.LatestKpi.TotalSimulatedTime,
                    UsedFallbackRender = _captureUsedFallback,
                    Pixels = analysis,
                    Warning = warning
                });

                if (string.IsNullOrEmpty(warning))
                {
                    Debug.Log($"[Babinski Studio CLI] Captured '{_activeShotSpec.FileName}' -> {fullPath} (luma {analysis.MinLuminance:F2}..{analysis.MaxLuminance:F2}, mean={analysis.MeanLuminance:F2}).");
                }
                else
                {
                    Debug.LogWarning($"[Babinski Studio CLI] Captured '{_activeShotSpec.FileName}' with warning: {warning}");
                }

                _captureCompletedThisShot = true;
            }
            finally
            {
                RenderTexture.active = prevActive;
                if (tex != null)
                {
                    UnityEngine.Object.DestroyImmediate(tex);
                }

                if (cam != null && cam.targetTexture == _captureRt)
                {
                    cam.targetTexture = _savedCameraTarget;
                }
            }
        }

        private static void ReleaseCaptureResources()
        {
            RenderPipelineManager.endCameraRendering -= OnEndCameraRendering;
            Camera.onPostRender -= OnBuiltInPostRender;

            if (_captureCamera != null && _captureRt != null && _captureCamera.targetTexture == _captureRt)
            {
                _captureCamera.targetTexture = _savedCameraTarget;
            }

            if (_captureRt != null)
            {
                _captureRt.Release();
                UnityEngine.Object.DestroyImmediate(_captureRt);
                _captureRt = null;
            }

            _savedCameraTarget = null;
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

            // シルエットフラグを必ずオフへ戻してから終了
            if (_hairRenderer != null)
            {
                _hairRenderer.SilhouetteMode = false;
            }

            BabinskiHairRenderer.SetGlobalSilhouetteFlag(false);

            List<string> failures = new List<string>();
            if (!kpi.IsAllFinite)
            {
                failures.Add("Simulation KPI reported non-finite state.");
            }

            for (int i = 0; i < _report.Shots.Count; i++)
            {
                CapturedShotReport shot = _report.Shots[i];
                if (shot.Captured && !string.IsNullOrEmpty(shot.Warning))
                {
                    failures.Add(shot.Warning);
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
            return new VerificationCaptureReport
            {
                Status = "RUNNING",
                ExitCode = 0,
                ErrorMessage = string.Empty,
                UnityVersion = Application.unityVersion,
                GraphicsDeviceName = SystemInfo.graphicsDeviceName,
                GraphicsDeviceType = SystemInfo.graphicsDeviceType.ToString(),
                SupportsComputeShaders = SystemInfo.supportsComputeShaders,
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

        private static bool ParseBoolOrTrue(string value)
        {
            if (string.IsNullOrWhiteSpace(value))
            {
                return true;
            }

            if (bool.TryParse(value, out bool parsed))
            {
                return parsed;
            }

            return value == "1";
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
