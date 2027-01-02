using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering.Universal;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// Issue #111 / #112 の多角度・ハイライトカーブ比較キャプチャ CLI オプション。
    /// </summary>
    [Serializable]
    public struct RenderComparisonOptions
    {
        public string OutputDirectory;
        public string SceneAssetPath;
        public int Width;
        public int Height;
        public float SettleSeconds;
        public double TimeoutSeconds;
        public string ValidationError;

        public static RenderComparisonOptions Default => new RenderComparisonOptions
        {
            OutputDirectory = "Logs/BabinskiRenderComparison",
            SceneAssetPath = BabinskiStudioSceneSetup.DefaultVerificationScenePath,
            Width = 1280,
            Height = 720,
            SettleSeconds = 1.2f,
            TimeoutSeconds = 180.0,
            ValidationError = string.Empty
        };
    }

    [Serializable]
    public sealed class PixelDiffMetrics
    {
        public string ReferenceShotId = string.Empty;
        public int PixelCount;
        public int MaxChannelDiff;
        public float MeanAbsDiffNormalized;
        public float ChangedPixelRatio;
    }

    [Serializable]
    public sealed class RenderComparisonShotRecord
    {
        public string ShotId = string.Empty;
        public string FileName = string.Empty;
        public string FullPath = string.Empty;
        public string HighlightPreset = string.Empty;
        public bool Captured;
        public int Width;
        public int Height;
        public int CaptureMsaaSamples;
        public string CapturePath = string.Empty;
        public PixelAnalysisResult Pixels;
        public PixelDiffMetrics DiffVsLegacy;
        public string Warning = string.Empty;
    }

    [Serializable]
    public sealed class RenderComparisonReport
    {
        public string Status = "RUNNING";
        public int ExitCode;
        public string ErrorMessage = string.Empty;
        public string UnityVersion = string.Empty;
        public string GraphicsDeviceName = string.Empty;
        public string ActiveRenderPipeline = string.Empty;
        public string ColorSpace = string.Empty;
        public string OutputDirectory = string.Empty;
        public bool IsAllFinite;
        public int LegacyEquivalenceMaxChannelDiff = -1;
        public float LegacyEquivalenceMeanAbsDiff = -1.0f;
        public List<RenderComparisonShotRecord> Shots = new List<RenderComparisonShotRecord>();
    }

    /// <summary>
    /// 同一の静定済み Idle ポーズ上で、
    /// - 多角度（Front3/4, Side, Back3/4, BackCloseUp）
    /// - #112 ハイライトカーブ比較（LegacyDefault, LegacyVerify[Blend=0 + 極端カスタムカーブ], AnimeCelBand, SoftSilkGlow, DoubleRingAnime）
    /// の計 9 枚を決定論的に撮影し、ピクセル差分検証・render_comparison_report.json 出力を行う再利用可能なドライバ。
    /// </summary>
    [InitializeOnLoad]
    public static class BabinskiRenderComparisonCli
    {
        private const string SessionPrefix = "BabinskiRenderComparisonCli.";
        private const string KeyActive = SessionPrefix + "Active";
        private const string KeyOptionsJson = SessionPrefix + "OptionsJson";
        private const string KeyStartUtcTicks = SessionPrefix + "StartUtcTicks";
        private const string KeyExitOnComplete = SessionPrefix + "ExitOnComplete";
        private const string KeySavedRunInBackground = SessionPrefix + "SavedRunInBackground";
        private const string KeyHasPendingBatchExit = SessionPrefix + "HasPendingBatchExit";
        private const string KeyPendingBatchExitCode = SessionPrefix + "PendingBatchExitCode";
        private const string KeyExitRequestedUtcTicks = SessionPrefix + "ExitRequestedUtcTicks";

        private const int MaxSettleFrames = 600;
        private const int ModeWarmupFrames = 3;
        private const int RenderCallbackTimeoutFrames = 5;
        private const double EditModeExitFallbackSeconds = 10.0;
        private const int ExpectedShotCount = 9;

        private enum JobPhase
        {
            Idle = 0,
            WaitingForPlayMode = 1,
            Initializing = 2,
            SettlingIdle = 3,
            CapturingShots = 4,
            Finishing = 5
        }

        private enum HighlightModeKind
        {
            LegacyDefault = 0,
            LegacyVerifyRadicalCurveAtZeroBlend = 1,
            AnimeCelBand = 2,
            SoftSilkGlow = 3,
            DoubleRingAnime = 4
        }

        private readonly struct ComparisonShotSpec
        {
            public readonly string ShotId;
            public readonly string FileName;
            public readonly float YawDeg;
            public readonly float PitchDeg;
            public readonly float DistanceMeters;
            public readonly Vector3 TargetOffset;
            public readonly HighlightModeKind HighlightMode;
            public readonly bool CompareAgainstLegacy;

            public ComparisonShotSpec(
                string shotId,
                string fileName,
                float yawDeg,
                float pitchDeg,
                float distanceMeters,
                Vector3 targetOffset,
                HighlightModeKind highlightMode,
                bool compareAgainstLegacy)
            {
                ShotId = shotId;
                FileName = fileName;
                YawDeg = yawDeg;
                PitchDeg = pitchDeg;
                DistanceMeters = distanceMeters;
                TargetOffset = targetOffset;
                HighlightMode = highlightMode;
                CompareAgainstLegacy = compareAgainstLegacy;
            }
        }

        private static readonly ComparisonShotSpec[] Shots =
        {
            new ComparisonShotSpec("angle_front34", "01_angle_front34.png", 135.0f, 8.0f, 1.20f, new Vector3(0.0f, -0.08f, -0.02f), HighlightModeKind.LegacyDefault, false),
            new ComparisonShotSpec("angle_side", "02_angle_side.png", 90.0f, 6.0f, 1.15f, new Vector3(0.0f, -0.08f, -0.02f), HighlightModeKind.LegacyDefault, false),
            new ComparisonShotSpec("angle_back34", "03_angle_back34.png", 35.0f, 8.0f, 1.18f, new Vector3(0.0f, -0.08f, -0.02f), HighlightModeKind.LegacyDefault, false),
            new ComparisonShotSpec("angle_back_closeup", "04_angle_back_closeup.png", 50.0f, 10.0f, 0.78f, new Vector3(0.0f, -0.08f, -0.08f), HighlightModeKind.LegacyDefault, false),
            new ComparisonShotSpec("highlight_0_legacy_default", "05_highlight_0_legacy_default.png", 132.0f, 12.0f, 0.86f, new Vector3(0.0f, -0.02f, -0.04f), HighlightModeKind.LegacyDefault, false),
            new ComparisonShotSpec("highlight_0_legacy_verify", "06_highlight_0_legacy_verify.png", 132.0f, 12.0f, 0.86f, new Vector3(0.0f, -0.02f, -0.04f), HighlightModeKind.LegacyVerifyRadicalCurveAtZeroBlend, true),
            new ComparisonShotSpec("highlight_1_anime_cel", "07_highlight_1_anime_cel.png", 132.0f, 12.0f, 0.86f, new Vector3(0.0f, -0.02f, -0.04f), HighlightModeKind.AnimeCelBand, true),
            new ComparisonShotSpec("highlight_2_soft_silk", "08_highlight_2_soft_silk.png", 132.0f, 12.0f, 0.86f, new Vector3(0.0f, -0.02f, -0.04f), HighlightModeKind.SoftSilkGlow, true),
            new ComparisonShotSpec("highlight_3_double_ring", "09_highlight_3_double_ring.png", 132.0f, 12.0f, 0.86f, new Vector3(0.0f, -0.02f, -0.04f), HighlightModeKind.DoubleRingAnime, true)
        };

        private static bool _hooksRegistered;
        private static JobPhase _phase = JobPhase.Idle;
        private static RenderComparisonOptions _options;
        private static long _startUtcTicks;
        private static bool _exitOnComplete;

        private static PonytailSimulationRunner _runner;
        private static Hs2CharacterRigBinding _rigBinding;
        private static RodDebugVisualizer _visualizer;
        private static BabinskiHairRenderer _hairRenderer;
        private static ScalpBaseHairController _baseHair;
        private static ProceduralHairTieRenderer _hairTie;
        private static DummyBodyMeshRenderer _dummyBody;
        private static DebugOrbitCamera _orbitCamera;
        private static KpiHudOverlay _hud;
        private static Camera _captureCamera;
        private static UniversalAdditionalCameraData _cameraData;
        private static bool _overrodeTaa;
        private static AntialiasingMode _savedAntialiasing;
        private static bool _savedOrbitCameraEnabled;
        private static BabinskiCliCaptureHook _captureHook;

        private static int _phaseStartFrame;
        private static int _shotIndex;
        private static bool _shotModeApplied;
        private static int _shotModeAppliedFrame;
        private static bool _captureArmed;
        private static bool _pendingHookCapture;
        private static int _captureArmedFrame;
        private static bool _captureCompletedThisShot;
        private static ComparisonShotSpec _activeShot;
        private static Color32[] _legacyReferencePixels;
        private static RenderComparisonReport _report;

        static BabinskiRenderComparisonCli()
        {
            if (SessionState.GetBool(KeyActive, false) || SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                RestoreStateFromSession();
                RegisterEditorHooks();
            }
        }

        public static void RunRenderComparison()
        {
            RenderComparisonOptions opts = ParseCommandLineArgs(Environment.GetCommandLineArgs());
            StartJob(opts, exitOnComplete: Application.isBatchMode);
        }

        [MenuItem("Babinski/Studio/Run Render Comparison Capture (Play Mode)")]
        public static void RunRenderComparisonMenu()
        {
            StartJob(RenderComparisonOptions.Default, exitOnComplete: false);
        }

        /// <summary>
        /// CLI 引数（-babinskiCompareOutDir / -babinskiOutDir / -babinskiScenePath / -babinskiWidth / -babinskiHeight / -babinskiSettleSeconds / -babinskiTimeoutSeconds）をパースする純粋関数。
        /// </summary>
        public static RenderComparisonOptions ParseCommandLineArgs(string[] args)
        {
            RenderComparisonOptions opts = RenderComparisonOptions.Default;
            if (args == null || args.Length == 0)
            {
                return opts;
            }

            bool seenOutDir = false;
            bool seenScene = false;
            bool seenWidth = false;
            bool seenHeight = false;
            bool seenSettle = false;
            bool seenTimeout = false;

            for (int i = 0; i < args.Length; i++)
            {
                string raw = args[i];
                if (string.IsNullOrEmpty(raw) || raw[0] != '-')
                {
                    continue;
                }

                string key = raw;
                string value = null;
                int eq = raw.IndexOf('=');
                if (eq > 0)
                {
                    key = raw.Substring(0, eq);
                    value = raw.Substring(eq + 1);
                }

                bool isOutDir = key.Equals("-babinskiCompareOutDir", StringComparison.OrdinalIgnoreCase) ||
                                key.Equals("-babinskiOutDir", StringComparison.OrdinalIgnoreCase);
                bool isScene = !isOutDir && key.Equals("-babinskiScenePath", StringComparison.OrdinalIgnoreCase);
                bool isWidth = !isOutDir && !isScene && key.Equals("-babinskiWidth", StringComparison.OrdinalIgnoreCase);
                bool isHeight = !isOutDir && !isScene && !isWidth && key.Equals("-babinskiHeight", StringComparison.OrdinalIgnoreCase);
                bool isSettle = !isOutDir && !isScene && !isWidth && !isHeight && key.Equals("-babinskiSettleSeconds", StringComparison.OrdinalIgnoreCase);
                bool isTimeout = !isOutDir && !isScene && !isWidth && !isHeight && !isSettle && key.Equals("-babinskiTimeoutSeconds", StringComparison.OrdinalIgnoreCase);

                if (!isOutDir && !isScene && !isWidth && !isHeight && !isSettle && !isTimeout)
                {
                    if (key.StartsWith("-babinski", StringComparison.OrdinalIgnoreCase))
                    {
                        AppendValidationError(ref opts, $"Unknown Babinski CLI argument '{key}'.");
                    }

                    continue;
                }

                bool isNumeric = isWidth || isHeight || isSettle || isTimeout;
                if (value == null && i + 1 < args.Length && !string.IsNullOrEmpty(args[i + 1]))
                {
                    string next = args[i + 1];
                    if (next[0] != '-' || (isNumeric && next.Length >= 2 && ((next[1] >= '0' && next[1] <= '9') || next[1] == '.')))
                    {
                        value = args[++i];
                    }
                }

                if (string.IsNullOrWhiteSpace(value))
                {
                    AppendValidationError(ref opts, $"Missing or empty value for {key}.");
                    continue;
                }

                if (isOutDir)
                {
                    if (seenOutDir)
                    {
                        AppendValidationError(ref opts, $"Duplicate or conflicting output directory argument '{key}'.");
                    }
                    else
                    {
                        seenOutDir = true;
                        opts.OutputDirectory = value.Trim();
                    }
                }
                else if (isScene)
                {
                    if (seenScene)
                    {
                        AppendValidationError(ref opts, $"Duplicate argument '{key}'.");
                    }
                    else
                    {
                        seenScene = true;
                        opts.SceneAssetPath = value.Trim();
                    }
                }
                else if (isWidth)
                {
                    if (seenWidth)
                    {
                        AppendValidationError(ref opts, $"Duplicate argument '{key}'.");
                    }
                    else if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int w) && w >= 320 && w <= 3840)
                    {
                        seenWidth = true;
                        opts.Width = w;
                    }
                    else
                    {
                        AppendValidationError(ref opts, $"Invalid {key} value '{value}'. Allowed range is 320..3840.");
                    }
                }
                else if (isHeight)
                {
                    if (seenHeight)
                    {
                        AppendValidationError(ref opts, $"Duplicate argument '{key}'.");
                    }
                    else if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int h) && h >= 240 && h <= 2160)
                    {
                        seenHeight = true;
                        opts.Height = h;
                    }
                    else
                    {
                        AppendValidationError(ref opts, $"Invalid {key} value '{value}'. Allowed range is 240..2160.");
                    }
                }
                else if (isSettle)
                {
                    if (seenSettle)
                    {
                        AppendValidationError(ref opts, $"Duplicate argument '{key}'.");
                    }
                    else if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float settle) &&
                        float.IsFinite(settle) && settle >= 0.2f && settle <= 10.0f)
                    {
                        seenSettle = true;
                        opts.SettleSeconds = settle;
                    }
                    else
                    {
                        AppendValidationError(ref opts, $"Invalid {key} value '{value}'. Allowed range is 0.2..10.0.");
                    }
                }
                else if (isTimeout)
                {
                    if (seenTimeout)
                    {
                        AppendValidationError(ref opts, $"Duplicate argument '{key}'.");
                    }
                    else if (double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double timeout) &&
                        double.IsFinite(timeout) && timeout >= 30.0 && timeout <= 600.0)
                    {
                        seenTimeout = true;
                        opts.TimeoutSeconds = timeout;
                    }
                    else
                    {
                        AppendValidationError(ref opts, $"Invalid {key} value '{value}'. Allowed range is 30.0..600.0.");
                    }
                }
            }

            return opts;
        }

        private static void AppendValidationError(ref RenderComparisonOptions opts, string message)
        {
            opts.ValidationError = string.IsNullOrEmpty(opts.ValidationError)
                ? message
                : opts.ValidationError + " | " + message;
        }

        private static void StartJob(RenderComparisonOptions opts, bool exitOnComplete)
        {
            if (SessionState.GetBool(KeyActive, false) || _phase != JobPhase.Idle)
            {
                Debug.LogError("[Babinski RenderCompare] A render comparison job is already running. Ignoring re-entrant StartJob call.");
                return;
            }

            if (!string.IsNullOrEmpty(opts.ValidationError))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, $"Invalid CLI arguments: {opts.ValidationError}");
                return;
            }

            if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 2, "Render comparison requires a real GPU (-nographics is not supported).");
                return;
            }

            if (string.IsNullOrWhiteSpace(opts.OutputDirectory))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, "Output directory is empty.");
                return;
            }

            try
            {
                Directory.CreateDirectory(opts.OutputDirectory);
            }
            catch (Exception ex)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, $"Failed to create output directory '{opts.OutputDirectory}': {ex.Message}");
                return;
            }

            BabinskiStudioUrpSetup.UrpSetupResult urpResult = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured();
            if (!urpResult.Success)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, urpResult.SummaryMessage);
                return;
            }

            BabinskiStudioSceneSetup.SceneSetupResult sceneResult = BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                saveScenePath: opts.SceneAssetPath,
                enableGpuPipeline: true);
            if (!sceneResult.Success)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, sceneResult.SummaryMessage);
                return;
            }

            if (!string.IsNullOrEmpty(sceneResult.SavedScenePath))
            {
                EditorSceneManager.OpenScene(sceneResult.SavedScenePath, OpenSceneMode.Single);
            }

            _options = opts;
            _exitOnComplete = exitOnComplete;
            _startUtcTicks = DateTime.UtcNow.Ticks;
            _phase = JobPhase.WaitingForPlayMode;
            _legacyReferencePixels = null;

            SessionState.SetBool(KeyActive, true);
            SessionState.SetString(KeyOptionsJson, JsonUtility.ToJson(opts));
            SessionState.SetString(KeyStartUtcTicks, _startUtcTicks.ToString(CultureInfo.InvariantCulture));
            SessionState.SetBool(KeyExitOnComplete, exitOnComplete);
            SessionState.SetBool(KeySavedRunInBackground, Application.runInBackground);
            SessionState.EraseBool(KeyHasPendingBatchExit);

            Application.runInBackground = true;
            RegisterEditorHooks();
            EditorApplication.isPlaying = true;
        }

        private static void RestoreStateFromSession()
        {
            string json = SessionState.GetString(KeyOptionsJson, string.Empty);
            if (string.IsNullOrEmpty(json))
            {
                _options = RenderComparisonOptions.Default;
            }
            else
            {
                try
                {
                    _options = JsonUtility.FromJson<RenderComparisonOptions>(json);
                }
                catch (Exception ex)
                {
                    Debug.LogWarning($"[Babinski RenderCompare] Failed to restore options from SessionState: {ex.Message}. Using defaults.");
                    _options = RenderComparisonOptions.Default;
                }
            }

            _exitOnComplete = SessionState.GetBool(KeyExitOnComplete, false);
            string ticksStr = SessionState.GetString(KeyStartUtcTicks, string.Empty);
            _startUtcTicks = long.TryParse(ticksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long ticks)
                ? ticks
                : DateTime.UtcNow.Ticks;
            _phase = SessionState.GetBool(KeyActive, false) ? JobPhase.WaitingForPlayMode : JobPhase.Idle;
        }

        private static void RegisterEditorHooks()
        {
            if (_hooksRegistered) return;
            EditorApplication.update += OnEditorUpdate;
            _hooksRegistered = true;
        }

        private static void UnregisterEditorHooks()
        {
            if (!_hooksRegistered) return;
            EditorApplication.update -= OnEditorUpdate;
            _hooksRegistered = false;
        }

        private static void OnEditorUpdate()
        {
            try
            {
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
                    bool ticksValid = long.TryParse(exitTicksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long exitTicks);
                    if (!ticksValid || TimeSpan.FromTicks(DateTime.UtcNow.Ticks - exitTicks).TotalSeconds > EditModeExitFallbackSeconds)
                    {
                        int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                        ClearSessionState();
                        UnregisterEditorHooks();
                        EditorApplication.Exit(exitCode);
                    }

                    return;
                }

                if (!SessionState.GetBool(KeyActive, false) || _phase == JobPhase.Idle)
                {
                    UnregisterEditorHooks();
                    return;
                }

                double elapsed = TimeSpan.FromTicks(DateTime.UtcNow.Ticks - _startUtcTicks).TotalSeconds;
                if (elapsed > _options.TimeoutSeconds)
                {
                    FailJob(1, $"Render comparison timed out after {elapsed:F1}s in phase '{_phase}'.");
                    return;
                }

                switch (_phase)
                {
                    case JobPhase.WaitingForPlayMode:
                        if (EditorApplication.isPlaying && Application.isPlaying)
                        {
                            _phase = JobPhase.Initializing;
                        }
                        break;

                    case JobPhase.Initializing:
                        InitializePlayModeReferences();
                        break;

                    case JobPhase.SettlingIdle:
                        StepSettlingIdle();
                        break;

                    case JobPhase.CapturingShots:
                        StepShotSequence();
                        break;

                    case JobPhase.Finishing:
                        CompleteJob();
                        break;
                }
            }
            catch (Exception ex)
            {
                FailJob(1, $"Unhandled exception in BabinskiRenderComparisonCli ({_phase}): {ex}");
            }
        }

        private static void InitializePlayModeReferences()
        {
            _runner = FindFirstComponent<PonytailSimulationRunner>();
            _rigBinding = FindFirstComponent<Hs2CharacterRigBinding>();
            _visualizer = FindFirstComponent<RodDebugVisualizer>();
            _hairRenderer = FindFirstComponent<BabinskiHairRenderer>();
            _baseHair = FindFirstComponent<ScalpBaseHairController>();
            _hairTie = FindFirstComponent<ProceduralHairTieRenderer>();
            _dummyBody = FindFirstComponent<DummyBodyMeshRenderer>();
            _orbitCamera = FindFirstComponent<DebugOrbitCamera>();
            _hud = FindFirstComponent<KpiHudOverlay>();
            _captureCamera = Camera.main != null ? Camera.main : FindFirstComponent<Camera>();

            if (_runner == null || _hairRenderer == null || _captureCamera == null)
            {
                FailJob(1, $"Required components missing (runner={_runner != null}, hairRenderer={_hairRenderer != null}, cam={_captureCamera != null}).");
                return;
            }

            if (_hud != null)
            {
                _hud.ShowControls = false;
                _hud.ShowKpiHud = false;
            }

            if (_orbitCamera != null)
            {
                _savedOrbitCameraEnabled = _orbitCamera.enabled;
                _orbitCamera.enabled = false;
            }

            // 決定論的なピクセル比較のため、撮影中のみ TAA を無効化して終了時に復元する
            _cameraData = _captureCamera.GetComponent<UniversalAdditionalCameraData>();
            _overrodeTaa = false;
            if (_cameraData != null && _cameraData.antialiasing == AntialiasingMode.TemporalAntiAliasing)
            {
                _savedAntialiasing = _cameraData.antialiasing;
                _cameraData.antialiasing = AntialiasingMode.None;
                _overrodeTaa = true;
            }

            _report = CreateInitialReport(_options);

            _runner.IsPaused = false;
            _runner.TimeScale = 1.0f;
            _runner.SelectMotionPreset(MotionPreset.Idle, resetSimulation: true);
            _phaseStartFrame = Time.frameCount;
            _phase = JobPhase.SettlingIdle;
        }

        private static void StepSettlingIdle()
        {
            int elapsedFrames = Time.frameCount - _phaseStartFrame;
            double simTime = _runner.LatestKpi.TotalSimulatedTime;

            if (simTime >= _options.SettleSeconds && elapsedFrames >= 10)
            {
                _runner.IsPaused = true;
                _shotIndex = 0;
                _shotModeApplied = false;
                _captureArmed = false;
                _pendingHookCapture = false;
                _phase = JobPhase.CapturingShots;
                return;
            }

            int maxSettleFrames = Mathf.Max(MaxSettleFrames, Mathf.CeilToInt(_options.SettleSeconds * 240.0f) + 120);
            if (elapsedFrames >= maxSettleFrames)
            {
                FailJob(1, $"Idle settle reached frame cap ({maxSettleFrames}) at {simTime:F3}s.");
            }
        }

        private static void StepShotSequence()
        {
            if (_shotIndex >= Shots.Length)
            {
                _phase = JobPhase.Finishing;
                return;
            }

            ComparisonShotSpec spec = Shots[_shotIndex];
            if (!_shotModeApplied)
            {
                ApplyCameraAndHighlightMode(spec);
                _shotModeApplied = true;
                _shotModeAppliedFrame = Time.frameCount;
                _captureArmed = false;
                _pendingHookCapture = false;
                _captureCompletedThisShot = false;
                return;
            }

            if (!_captureArmed)
            {
                if (Time.frameCount < _shotModeAppliedFrame + ModeWarmupFrames)
                {
                    return;
                }

                ArmCapture(spec);
                return;
            }

            if (_captureCompletedThisShot)
            {
                ReleaseCaptureHook();
                _shotModeApplied = false;
                _shotIndex++;
                return;
            }

            if (Time.frameCount >= _captureArmedFrame + RenderCallbackTimeoutFrames)
            {
                _pendingHookCapture = false;
                ExecuteShotCapture(usedFallback: true, capturePath: "EditorUpdateFallback");
                bool ok = _captureCompletedThisShot;
                ReleaseCaptureHook();
                _shotModeApplied = false;
                if (!ok)
                {
                    FailJob(1, $"Failed to capture '{spec.ShotId}'.");
                    return;
                }

                _shotIndex++;
            }
        }

        private static void ApplyCameraAndHighlightMode(in ComparisonShotSpec spec)
        {
            Vector3 headPos = (_rigBinding != null && _rigBinding.HeadBone != null)
                ? _rigBinding.HeadBone.position
                : new Vector3(0.0f, 1.56f, 0.0f);
            Vector3 targetPos = headPos + spec.TargetOffset;
            Quaternion viewRot = Quaternion.Euler(spec.PitchDeg, spec.YawDeg, 0.0f);
            Vector3 camPos = targetPos + viewRot * new Vector3(0.0f, 0.0f, -spec.DistanceMeters);
            _captureCamera.transform.position = camPos;
            Vector3 viewFwd = (targetPos - camPos).normalized;
            Vector3 safeUp = Mathf.Abs(Vector3.Dot(viewFwd, Vector3.up)) > 0.99f ? Vector3.forward : Vector3.up;
            _captureCamera.transform.LookAt(targetPos, safeUp);

            if (_visualizer != null)
            {
                _visualizer.ManageCameraBackground = false;
                _visualizer.ShowGuideRods = false;
                _visualizer.ShowBodySdf = false;
                _visualizer.ShowTipTrails = false;
                _visualizer.ShowTieFrame = false;
                _visualizer.WhiteBackgroundSilhouette = false;
            }

            if (_baseHair != null) _baseHair.EnableBaseHair = true;
            if (_hairTie != null) _hairTie.RenderEnabled = true;
            if (_dummyBody != null) _dummyBody.RenderEnabled = true;

            _captureCamera.clearFlags = CameraClearFlags.SolidColor;
            _captureCamera.backgroundColor = BabinskiStudioSceneSetup.DefaultStudioBackgroundColor;

            _hairRenderer.SilhouetteMode = false;
            _hairRenderer.RenderEnabled = true;

            switch (spec.HighlightMode)
            {
                case HighlightModeKind.LegacyDefault:
                    _hairRenderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.LegacyDefault);
                    break;

                case HighlightModeKind.LegacyVerifyRadicalCurveAtZeroBlend:
                    _hairRenderer.SetCustomHighlightCurve(
                        HairHighlightCurveUtility.BuildPresetCurve(HairHighlightCurvePreset.AnimeCelBand),
                        new HairHighlightCurveConfig
                        {
                            Blend = 0.0f,
                            PositionOffset = -0.25f,
                            BandWidth = 0.50f,
                            Softness = 0.05f,
                            IntensityScale = 2.5f,
                            SecondaryCurveMix = 1.0f,
                            UseCurveTexture = true
                        });
                    break;

                case HighlightModeKind.AnimeCelBand:
                    _hairRenderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.AnimeCelBand);
                    break;

                case HighlightModeKind.SoftSilkGlow:
                    _hairRenderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.SoftSilkGlow);
                    break;

                case HighlightModeKind.DoubleRingAnime:
                    _hairRenderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.DoubleRingAnime);
                    break;
            }
        }

        private static void ArmCapture(in ComparisonShotSpec spec)
        {
            ReleaseCaptureHook();
            GameObject hookGo = new GameObject("BabinskiRenderCompareHook") { hideFlags = HideFlags.HideAndDontSave };
            _captureHook = hookGo.AddComponent<BabinskiCliCaptureHook>();
            _captureHook.SetCallback(OnHookLateUpdate);

            _activeShot = spec;
            _captureCompletedThisShot = false;
            _captureArmed = true;
            _pendingHookCapture = true;
            _captureArmedFrame = Time.frameCount;
        }

        private static void OnHookLateUpdate()
        {
            if (!_captureArmed || !_pendingHookCapture || _captureCompletedThisShot || _captureCamera == null) return;
            try
            {
                _pendingHookCapture = false;
                ExecuteShotCapture(usedFallback: false, capturePath: "LateUpdateHook");
            }
            catch (Exception ex)
            {
                FailJob(1, $"Capture error on '{_activeShot.ShotId}': {ex}");
            }
        }

        private static void ExecuteShotCapture(bool usedFallback, string capturePath)
        {
            if (_captureCamera == null || _captureCompletedThisShot) return;

            Texture2D tex = null;
            try
            {
                tex = BabinskiStudioCli.CaptureCameraToTexture2D(
                    _captureCamera,
                    _options.Width,
                    _options.Height,
                    requestedMsaa: 4,
                    out int actualMsaa);

                Color32[] pixels = tex.GetPixels32();
                PixelAnalysisResult analysis = BabinskiStudioCli.AnalyzeCapturedPixels(pixels);
                BabinskiStudioCli.ValidateShotPixels(_activeShot.ShotId, isSilhouette: false, analysis, out string warning);

                PixelDiffMetrics diff = null;
                if (_activeShot.ShotId == "highlight_0_legacy_default")
                {
                    _legacyReferencePixels = pixels;
                }
                else if (_activeShot.CompareAgainstLegacy && _legacyReferencePixels != null && _legacyReferencePixels.Length == pixels.Length)
                {
                    diff = ComputePixelDiff("highlight_0_legacy_default", _legacyReferencePixels, pixels);
                    if (_activeShot.HighlightMode == HighlightModeKind.LegacyVerifyRadicalCurveAtZeroBlend)
                    {
                        _report.LegacyEquivalenceMaxChannelDiff = diff.MaxChannelDiff;
                        _report.LegacyEquivalenceMeanAbsDiff = diff.MeanAbsDiffNormalized;
                    }
                }

                string fullPath = Path.GetFullPath(Path.Combine(_options.OutputDirectory, _activeShot.FileName));
                File.WriteAllBytes(fullPath, tex.EncodeToPNG());

                _report.Shots.Add(new RenderComparisonShotRecord
                {
                    ShotId = _activeShot.ShotId,
                    FileName = _activeShot.FileName,
                    FullPath = fullPath,
                    HighlightPreset = _activeShot.HighlightMode.ToString(),
                    Captured = true,
                    Width = tex.width,
                    Height = tex.height,
                    CaptureMsaaSamples = actualMsaa,
                    CapturePath = capturePath,
                    Pixels = analysis,
                    DiffVsLegacy = diff,
                    Warning = warning
                });

                string diffInfo = diff != null
                    ? $", maxChDiff={diff.MaxChannelDiff}, meanAbs={diff.MeanAbsDiffNormalized:F6}, changed={diff.ChangedPixelRatio:P2}"
                    : string.Empty;
                Debug.Log($"[Babinski RenderCompare] Captured '{_activeShot.FileName}' (msaa={actualMsaa}x, usedFallback={usedFallback}{diffInfo}).");
                _captureCompletedThisShot = true;
            }
            finally
            {
                if (tex != null) UnityEngine.Object.DestroyImmediate(tex);
            }
        }

        private static PixelDiffMetrics ComputePixelDiff(string refShotId, Color32[] reference, Color32[] current)
        {
            int count = reference.Length;
            int maxDiff = 0;
            double absSum = 0.0;
            int changedCount = 0;

            for (int i = 0; i < count; i++)
            {
                int dr = Math.Abs(reference[i].r - current[i].r);
                int dg = Math.Abs(reference[i].g - current[i].g);
                int db = Math.Abs(reference[i].b - current[i].b);
                int localMax = Math.Max(dr, Math.Max(dg, db));
                if (localMax > maxDiff) maxDiff = localMax;
                absSum += (dr + dg + db) / (3.0 * 255.0);
                if (localMax >= 4) changedCount++;
            }

            return new PixelDiffMetrics
            {
                ReferenceShotId = refShotId,
                PixelCount = count,
                MaxChannelDiff = maxDiff,
                MeanAbsDiffNormalized = count > 0 ? (float)(absSum / count) : 0.0f,
                ChangedPixelRatio = count > 0 ? (float)changedCount / count : 0.0f
            };
        }

        private static void CompleteJob()
        {
            RestoreCameraOverrides();
            _legacyReferencePixels = null;
            if (_hairRenderer != null)
            {
                _hairRenderer.ApplyHighlightCurvePreset(HairHighlightCurvePreset.LegacyDefault);
            }

            _report.IsAllFinite = _runner != null && _runner.LatestKpi.IsAllFinite;

            List<string> failures = new List<string>();
            if (!_report.IsAllFinite)
            {
                failures.Add("Simulation KPI reported non-finite state.");
            }

            if (_report.Shots.Count != ExpectedShotCount)
            {
                failures.Add($"Expected exactly {ExpectedShotCount} comparison shots, got {_report.Shots.Count}.");
            }

            HashSet<string> seen = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < _report.Shots.Count; i++)
            {
                RenderComparisonShotRecord s = _report.Shots[i];
                if (s == null || string.IsNullOrEmpty(s.ShotId))
                {
                    failures.Add($"Shot entry at index {i} has a null or empty ShotId.");
                    continue;
                }

                if (!seen.Add(s.ShotId)) failures.Add($"Duplicate shot id '{s.ShotId}'.");
                if (!s.Captured || !string.IsNullOrEmpty(s.Warning)) failures.Add($"Shot '{s.ShotId}' failed/warned: {s.Warning}");

                if (s.ShotId == "highlight_0_legacy_verify")
                {
                    if (s.DiffVsLegacy == null)
                    {
                        failures.Add("Missing legacy equivalence diff metrics.");
                    }
                    else if (!float.IsFinite(s.DiffVsLegacy.MeanAbsDiffNormalized) ||
                             s.DiffVsLegacy.MeanAbsDiffNormalized < 0.0f ||
                             s.DiffVsLegacy.MeanAbsDiffNormalized > 1.0f ||
                             s.DiffVsLegacy.MaxChannelDiff < 0 ||
                             s.DiffVsLegacy.MaxChannelDiff > 255)
                    {
                        failures.Add($"Legacy equivalence diff metrics invalid: maxChDiff={s.DiffVsLegacy.MaxChannelDiff}, meanAbs={s.DiffVsLegacy.MeanAbsDiffNormalized}.");
                    }
                    // GPU ドライバ間の 1-LSB 丸め差は許容しつつ、実シェーダ分岐ズレは即座に検知する閾値
                    else if (s.DiffVsLegacy.MaxChannelDiff > 1 || s.DiffVsLegacy.MeanAbsDiffNormalized >= 0.0005f)
                    {
                        failures.Add($"Legacy equivalence failed: maxChDiff={s.DiffVsLegacy.MaxChannelDiff}, meanAbs={s.DiffVsLegacy.MeanAbsDiffNormalized:F6}.");
                    }
                }
                else if (s.ShotId.StartsWith("highlight_", StringComparison.Ordinal) && s.ShotId != "highlight_0_legacy_default")
                {
                    if (s.DiffVsLegacy == null ||
                        !float.IsFinite(s.DiffVsLegacy.ChangedPixelRatio) ||
                        s.DiffVsLegacy.ChangedPixelRatio < 0.0f ||
                        s.DiffVsLegacy.ChangedPixelRatio > 1.0f)
                    {
                        failures.Add($"Highlight curve shot '{s.ShotId}' produced invalid ChangedPixelRatio.");
                    }
                    else if (s.DiffVsLegacy.ChangedPixelRatio <= 0.005f)
                    {
                        failures.Add($"Highlight curve shot '{s.ShotId}' did not produce visible change (changedRatio={s.DiffVsLegacy.ChangedPixelRatio:P3}).");
                    }
                }
            }

            for (int i = 0; i < Shots.Length; i++)
            {
                if (!seen.Contains(Shots[i].ShotId))
                {
                    failures.Add($"Required comparison shot '{Shots[i].ShotId}' is missing.");
                }
            }

            if (failures.Count > 0)
            {
                _report.Status = "FAILED";
                _report.ExitCode = 1;
                _report.ErrorMessage = string.Join(" | ", failures);
                WriteReportFile(_options.OutputDirectory, _report);
                Debug.LogError($"[Babinski RenderCompare] FAILED: {_report.ErrorMessage}");
                FinishAndScheduleExit(1);
            }
            else
            {
                _report.Status = "PASS";
                _report.ExitCode = 0;
                _report.ErrorMessage = string.Empty;
                if (!WriteReportFile(_options.OutputDirectory, _report))
                {
                    Debug.LogError("[Babinski RenderCompare] FAILED: Could not write render_comparison_report.json.");
                    FinishAndScheduleExit(1);
                    return;
                }

                Debug.Log($"[Babinski RenderCompare] PASS ({_report.Shots.Count} shots, legacyMaxDiff={_report.LegacyEquivalenceMaxChannelDiff} -> '{Path.GetFullPath(_options.OutputDirectory)}').");
                FinishAndScheduleExit(0);
            }
        }

        private static void FailJob(int exitCode, string errorMessage)
        {
            ReleaseCaptureHook();
            RestoreCameraOverrides();
            _legacyReferencePixels = null;

            if (_report == null) _report = CreateInitialReport(_options);
            _report.Status = "FAILED";
            _report.ExitCode = exitCode;
            _report.ErrorMessage = errorMessage;
            WriteReportFile(_options.OutputDirectory, _report);
            Debug.LogError($"[Babinski RenderCompare] {errorMessage}");
            FinishAndScheduleExit(exitCode);
        }

        private static void FinishAndScheduleExit(int exitCode)
        {
            ReleaseCaptureHook();
            RestoreRunInBackground();

            bool shouldExitBatch = _exitOnComplete;
            SessionState.SetBool(KeyActive, false);
            _phase = JobPhase.Idle;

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
                EditorApplication.isPlaying = false;
            }
            else if (shouldExitBatch)
            {
                ClearSessionState();
                UnregisterEditorHooks();
                EditorApplication.Exit(exitCode);
            }
        }

        private static void WriteFailureAndExitNow(RenderComparisonOptions opts, bool exitOnComplete, int exitCode, string errorMessage)
        {
            RenderComparisonReport report = CreateInitialReport(opts);
            report.Status = "FAILED";
            report.ExitCode = exitCode;
            report.ErrorMessage = errorMessage;
            WriteReportFile(opts.OutputDirectory, report);
            Debug.LogError($"[Babinski RenderCompare] {errorMessage}");
            ClearSessionState();
            UnregisterEditorHooks();
            if (exitOnComplete) EditorApplication.Exit(exitCode);
        }

        private static RenderComparisonReport CreateInitialReport(in RenderComparisonOptions opts)
        {
            string rpLabel = BabinskiStudioCli.DescribeActiveRenderPipeline(out _);
            return new RenderComparisonReport
            {
                Status = "RUNNING",
                UnityVersion = Application.unityVersion,
                GraphicsDeviceName = SystemInfo.graphicsDeviceName,
                ActiveRenderPipeline = rpLabel,
                ColorSpace = QualitySettings.activeColorSpace.ToString(),
                OutputDirectory = string.IsNullOrWhiteSpace(opts.OutputDirectory) ? string.Empty : Path.GetFullPath(opts.OutputDirectory)
            };
        }

        private static bool WriteReportFile(string outDir, RenderComparisonReport report)
        {
            if (string.IsNullOrWhiteSpace(outDir) || report == null) return false;
            try
            {
                Directory.CreateDirectory(outDir);
                File.WriteAllText(Path.Combine(outDir, "render_comparison_report.json"), JsonUtility.ToJson(report, prettyPrint: true));
                return true;
            }
            catch (Exception ex)
            {
                Debug.LogError($"[Babinski RenderCompare] Failed to write render_comparison_report.json: {ex.Message}");
                return false;
            }
        }

        private static void RestoreCameraOverrides()
        {
            if (_overrodeTaa)
            {
                if (_cameraData != null)
                {
                    _cameraData.antialiasing = _savedAntialiasing;
                }

                _overrodeTaa = false;
            }

            if (_orbitCamera != null)
            {
                _orbitCamera.enabled = _savedOrbitCameraEnabled;
            }
        }

        private static void ReleaseCaptureHook()
        {
            _captureArmed = false;
            _pendingHookCapture = false;
            if (_captureHook != null)
            {
                _captureHook.ClearCallback();
                if (_captureHook.gameObject != null) UnityEngine.Object.DestroyImmediate(_captureHook.gameObject);
                _captureHook = null;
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
