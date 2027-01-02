using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Data;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// 汎用素体フィット検証（BabinskiBodyFitVerifier）の CLI オプション。
    /// </summary>
    [Serializable]
    public struct BodyFitVerifyOptions
    {
        public string OutputDirectory;
        public string SceneAssetPath;
        public int Width;
        public int Height;
        public double TimeoutSeconds;

        public static BodyFitVerifyOptions Default => new BodyFitVerifyOptions
        {
            OutputDirectory = "Logs/BabinskiBodyFit",
            SceneAssetPath = BabinskiStudioSceneSetup.DefaultVerificationScenePath,
            Width = 1280,
            Height = 720,
            TimeoutSeconds = 240.0
        };
    }

    [Serializable]
    public struct BodyFitProfileSnapshot
    {
        public float SmoothMinK;
        public Vector3 HeadLocalCenter;
        public Vector3 HeadRadii;
        public float NeckRadius;
        public float ClavicleInnerRadius;
        public float ClavicleOuterRadius;
        public float ClavicleVerticalOffset;
        public float ClavicleBackOffset;
        public Vector3 UpperTorsoLocalOffset;
        public Vector3 UpperTorsoRadii;
        public float LowerTorsoRadius;
        public float LowerTorsoHalfLength;
        public float UpperArmRadius;
        public Vector3 UpperBackLocalOffset;
        public Vector3 UpperBackRadii;
        public Vector3 PelvisLocalOffset;
        public Vector3 PelvisRadii;

        public static BodyFitProfileSnapshot FromProfile(in BodySdfFitProfile p)
        {
            return new BodyFitProfileSnapshot
            {
                SmoothMinK = p.SmoothMinK,
                HeadLocalCenter = new Vector3(p.HeadLocalCenter.x, p.HeadLocalCenter.y, p.HeadLocalCenter.z),
                HeadRadii = new Vector3(p.HeadRadii.x, p.HeadRadii.y, p.HeadRadii.z),
                NeckRadius = p.NeckRadius,
                ClavicleInnerRadius = p.ClavicleInnerRadius,
                ClavicleOuterRadius = p.ClavicleOuterRadius,
                ClavicleVerticalOffset = p.ClavicleVerticalOffset,
                ClavicleBackOffset = p.ClavicleBackOffset,
                UpperTorsoLocalOffset = new Vector3(p.UpperTorsoLocalOffset.x, p.UpperTorsoLocalOffset.y, p.UpperTorsoLocalOffset.z),
                UpperTorsoRadii = new Vector3(p.UpperTorsoRadii.x, p.UpperTorsoRadii.y, p.UpperTorsoRadii.z),
                LowerTorsoRadius = p.LowerTorsoRadius,
                LowerTorsoHalfLength = p.LowerTorsoHalfLength,
                UpperArmRadius = p.UpperArmRadius,
                UpperBackLocalOffset = new Vector3(p.UpperBackLocalOffset.x, p.UpperBackLocalOffset.y, p.UpperBackLocalOffset.z),
                UpperBackRadii = new Vector3(p.UpperBackRadii.x, p.UpperBackRadii.y, p.UpperBackRadii.z),
                PelvisLocalOffset = new Vector3(p.PelvisLocalOffset.x, p.PelvisLocalOffset.y, p.PelvisLocalOffset.z),
                PelvisRadii = new Vector3(p.PelvisRadii.x, p.PelvisRadii.y, p.PelvisRadii.z)
            };
        }
    }

    [Serializable]
    public sealed class ScalpFitSummary
    {
        public string RendererName = string.Empty;
        public int SubmeshIndex = -1;
        public bool IsUsingSyntheticFallback;
        public int SampleCount;
        public int HairlineCount;
        public int CrownCount;
        public int SideLeftCount;
        public int SideRightCount;
        public int OcciputCount;
        public float MinEllipsoidDistanceMeters;
        public float MaxEllipsoidDistanceMeters;
        public string LastError = string.Empty;
    }

    [Serializable]
    public sealed class BodyFitScenarioResult
    {
        public string ScenarioId = string.Empty;
        public float TieElevationDegrees;
        public float LengthMeters;
        public string MotionPreset = string.Empty;
        public float SampleTimeSeconds;
        public float MaxLengthErrorRatio;
        public bool IsAllFinite;
        public float MinSdfDistanceNodesMeters;
        public float MinSdfDistanceMidpointsMeters;
        public int ContactNodeCount;
        public int RealMeshPenetratingNodes;
        public float MaxRealMeshPenetrationMeters;
        public string DeepestPenetrationContext = string.Empty;
    }

    [Serializable]
    public sealed class BodyFitVerificationReport
    {
        public string Status = "RUNNING";
        public int ExitCode;
        public string ErrorMessage = string.Empty;
        public string UnityVersion = string.Empty;
        public string GraphicsDeviceName = string.Empty;
        public string ActiveRenderPipeline = string.Empty;
        public string ColorSpace = string.Empty;
        public string CharacterAssetPath = string.Empty;
        public string OutputDirectory = string.Empty;
        public float CharacterUniformScale = 1.0f;
        public string ScaleGuardSummary = string.Empty;
        public bool IsScaleValid;
        public BodySdfMeshFitReport BeforeUpperBodyFit = new BodySdfMeshFitReport();
        public BodySdfMeshFitReport AfterUpperBodyFit = new BodySdfMeshFitReport();
        public BodyFitProfileSnapshot FittedProfile;
        public ScalpFitSummary ScalpFit = new ScalpFitSummary();
        public List<BodyFitScenarioResult> Scenarios = new List<BodyFitScenarioResult>();
        public List<CapturedShotReport> Shots = new List<CapturedShotReport>();
    }

    /// <summary>
    /// 現在のローカル素体（HS2Body 優先、無ければ Character 配下の VRM 等）に対して
    /// 1) 骨ベース vs メッシュ準拠 Body SDF の Before/After 監査
    /// 2) 頭皮実メッシュ抽出レポート
    /// 3) 多角度 SDF ワイヤフレーム撮影（fit_01..03）
    /// 4) 6 シナリオ（高／中／低長・急旋回・肩傾き・8の字ジョギング）衝突・実メッシュ貫通監査 & 撮影（fit_04..06）
    /// を一括実行し body_fit_report.json へ出力する再利用可能な検証ドライバ。
    /// </summary>
    [InitializeOnLoad]
    public static class BabinskiBodyFitVerifier
    {
        private const string SessionPrefix = "BabinskiBodyFitVerifier.";
        private const string KeyActive = SessionPrefix + "Active";
        private const string KeyOptionsJson = SessionPrefix + "OptionsJson";
        private const string KeyStartUtcTicks = SessionPrefix + "StartUtcTicks";
        private const string KeyExitOnComplete = SessionPrefix + "ExitOnComplete";
        private const string KeySavedRunInBackground = SessionPrefix + "SavedRunInBackground";
        private const string KeyHasPendingBatchExit = SessionPrefix + "HasPendingBatchExit";
        private const string KeyPendingBatchExitCode = SessionPrefix + "PendingBatchExitCode";
        private const string KeyExitRequestedUtcTicks = SessionPrefix + "ExitRequestedUtcTicks";
        private const string KeyCharacterAssetPath = SessionPrefix + "CharacterAssetPath";

        private const int MaxSettleFrames = 600;
        private const int ModeWarmupFrames = 2;
        private const int RenderCallbackTimeoutFrames = 5;
        private const double EditModeExitFallbackSeconds = 10.0;

        private enum VerifyPhase
        {
            Idle = 0,
            WaitingForPlayMode = 1,
            Initializing = 2,
            RunningStaticAudit = 3,
            CapturingSdfShots = 4,
            RunningScenarios = 5,
            Finishing = 6
        }

        private readonly struct SdfShotSpec
        {
            public readonly string ShotId;
            public readonly string FileName;
            public readonly float YawDeg;
            public readonly float PitchDeg;
            public readonly float DistanceMeters;
            public readonly Vector3 TargetOffset;

            public SdfShotSpec(string shotId, string fileName, float yawDeg, float pitchDeg, float distanceMeters, Vector3 targetOffset)
            {
                ShotId = shotId;
                FileName = fileName;
                YawDeg = yawDeg;
                PitchDeg = pitchDeg;
                DistanceMeters = distanceMeters;
                TargetOffset = targetOffset;
            }
        }

        private readonly struct ScenarioSpec
        {
            public readonly string ScenarioId;
            public readonly float TieElevationDegrees;
            public readonly float LengthMeters;
            public readonly MotionPreset Preset;
            public readonly float TargetSimSeconds;
            public readonly string Shot1Id;
            public readonly string Shot1FileName;
            public readonly float Shot1Yaw;
            public readonly float Shot1Pitch;
            public readonly float Shot1Dist;
            public readonly string Shot2Id;
            public readonly string Shot2FileName;
            public readonly float Shot2Yaw;
            public readonly float Shot2Pitch;
            public readonly float Shot2Dist;

            public ScenarioSpec(
                string scenarioId,
                float tieElevationDegrees,
                float lengthMeters,
                MotionPreset preset,
                float targetSimSeconds,
                string shot1Id = null,
                string shot1FileName = null,
                float shot1Yaw = 32.0f,
                float shot1Pitch = 6.0f,
                float shot1Dist = 1.32f,
                string shot2Id = null,
                string shot2FileName = null,
                float shot2Yaw = 90.0f,
                float shot2Pitch = 4.0f,
                float shot2Dist = 1.30f)
            {
                ScenarioId = scenarioId;
                TieElevationDegrees = tieElevationDegrees;
                LengthMeters = lengthMeters;
                Preset = preset;
                TargetSimSeconds = targetSimSeconds;
                Shot1Id = shot1Id;
                Shot1FileName = shot1FileName;
                Shot1Yaw = shot1Yaw;
                Shot1Pitch = shot1Pitch;
                Shot1Dist = shot1Dist;
                Shot2Id = shot2Id;
                Shot2FileName = shot2FileName;
                Shot2Yaw = shot2Yaw;
                Shot2Pitch = shot2Pitch;
                Shot2Dist = shot2Dist;
            }
        }

        private readonly struct PendingShotItem
        {
            public readonly string ShotId;
            public readonly string FileName;
            public readonly float YawDeg;
            public readonly float PitchDeg;
            public readonly float DistanceMeters;
            public readonly Vector3 TargetOffset;
            public readonly bool ShowGpuHair;

            public PendingShotItem(
                string shotId,
                string fileName,
                float yawDeg,
                float pitchDeg,
                float distanceMeters,
                Vector3 targetOffset,
                bool showGpuHair)
            {
                ShotId = shotId;
                FileName = fileName;
                YawDeg = yawDeg;
                PitchDeg = pitchDeg;
                DistanceMeters = distanceMeters;
                TargetOffset = targetOffset;
                ShowGpuHair = showGpuHair;
            }
        }

        private struct BakedTriangle
        {
            public Vector3 V0;
            public Vector3 V1;
            public Vector3 V2;
            public Vector3 Normal;
            public Vector3 BoundsMin;
            public Vector3 BoundsMax;
            public string Context;
        }

        private static readonly SdfShotSpec[] SdfShots =
        {
            new SdfShotSpec("fit_sdf_front34", "fit_01_sdf_front34.png", 135.0f, 6.0f, 1.28f, new Vector3(0.0f, -0.14f, 0.0f)),
            new SdfShotSpec("fit_sdf_side", "fit_02_sdf_side.png", 90.0f, 4.0f, 1.25f, new Vector3(0.0f, -0.14f, 0.0f)),
            new SdfShotSpec("fit_sdf_back34", "fit_03_sdf_back34.png", 32.0f, 6.0f, 1.28f, new Vector3(0.0f, -0.14f, 0.0f))
        };

        private static readonly ScenarioSpec[] Scenarios =
        {
            new ScenarioSpec("HighIdle", 30.0f, 0.40f, MotionPreset.Idle, 1.0f),
            new ScenarioSpec("MidIdle", 22.0f, 0.40f, MotionPreset.Idle, 1.0f),
            new ScenarioSpec(
                "LowLongIdle",
                -15.0f,
                0.52f,
                MotionPreset.Idle,
                1.2f,
                shot1Id: "fit_low_long_back34",
                shot1FileName: "fit_04_low_long_back34.png",
                shot1Yaw: 32.0f,
                shot1Pitch: 6.0f,
                shot1Dist: 1.32f,
                shot2Id: "fit_low_long_side",
                shot2FileName: "fit_05_low_long_side.png",
                shot2Yaw: 90.0f,
                shot2Pitch: 4.0f,
                shot2Dist: 1.30f),
            new ScenarioSpec(
                "LowLongTurn90",
                -15.0f,
                0.52f,
                MotionPreset.SuddenTurn90,
                0.52f,
                shot1Id: "fit_shoulder_motion_34",
                shot1FileName: "fit_06_shoulder_motion_34.png",
                shot1Yaw: 128.0f,
                shot1Pitch: 6.0f,
                shot1Dist: 1.36f),
            new ScenarioSpec("ShoulderTilt", -15.0f, 0.52f, MotionPreset.ShoulderTiltTest, 0.85f),
            new ScenarioSpec("JoggingFigure8", 22.0f, 0.40f, MotionPreset.FigureEightJogging, 0.90f)
        };

        private static bool _hooksRegistered;
        private static VerifyPhase _phase = VerifyPhase.Idle;
        private static BodyFitVerifyOptions _options;
        private static long _startUtcTicks;
        private static bool _exitOnComplete;
        private static string _characterAssetPath = string.Empty;

        private static PonytailSimulationRunner _runner;
        private static Hs2CharacterRigBinding _rigBinding;
        private static ScalpMeshExtractor _scalpExtractor;
        private static RodDebugVisualizer _visualizer;
        private static BabinskiHairRenderer _hairRenderer;
        private static StrandExpandController _strandExpand;
        private static ScalpBaseHairController _baseHair;
        private static ProceduralHairTieRenderer _hairTie;
        private static DummyBodyMeshRenderer _dummyBody;
        private static DebugOrbitCamera _orbitCamera;
        private static bool _savedOrbitCameraEnabled;
        private static KpiHudOverlay _hud;
        private static Camera _captureCamera;
        private static BabinskiCliCaptureHook _captureHook;

        private static BodyFitVerificationReport _report;
        private static int _sdfShotIndex;
        private static int _scenarioIndex;
        private static bool _scenarioStarted;
        private static bool _scenarioMeasured;
        private static int _scenarioStartFrame;
        private static readonly List<PendingShotItem> _scenarioShotQueue = new List<PendingShotItem>(2);
        private static int _scenarioShotIdx;

        private static bool _shotModeApplied;
        private static int _shotModeAppliedFrame;
        private static bool _captureArmed;
        private static bool _pendingHookCapture;
        private static int _captureArmedFrame;
        private static bool _captureCompletedThisShot;
        private static PendingShotItem _activeShot;

        static BabinskiBodyFitVerifier()
        {
            if (SessionState.GetBool(KeyActive, false) || SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                RestoreStateFromSession();
                RegisterEditorHooks();
            }
        }

        /// <summary>
        /// Unity CLI エントリポイント（-batchmode、-quit なし）。
        /// </summary>
        public static void RunBodyFitVerification()
        {
            BodyFitVerifyOptions opts = ParseCommandLineArgs(Environment.GetCommandLineArgs());
            StartVerificationJob(opts, exitOnComplete: Application.isBatchMode);
        }

        [MenuItem("Babinski/Studio/Run Character Body Fit Verification (Play Mode)")]
        public static void RunBodyFitVerificationMenu()
        {
            StartVerificationJob(BodyFitVerifyOptions.Default, exitOnComplete: false);
        }

        /// <summary>
        /// CLI 引数（-babinskiFitOutDir / -babinskiScenePath / -babinskiWidth / -babinskiHeight / -babinskiTimeoutSeconds）をパースする純粋関数。
        /// </summary>
        public static BodyFitVerifyOptions ParseCommandLineArgs(string[] args)
        {
            BodyFitVerifyOptions opts = BodyFitVerifyOptions.Default;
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

                string key = raw;
                string value = null;
                int eq = raw.IndexOf('=');
                if (eq > 0)
                {
                    key = raw.Substring(0, eq);
                    value = raw.Substring(eq + 1);
                }

                bool isOutDir = key.Equals("-babinskiFitOutDir", StringComparison.OrdinalIgnoreCase);
                bool isScene = !isOutDir && key.Equals("-babinskiScenePath", StringComparison.OrdinalIgnoreCase);
                bool isWidth = !isOutDir && !isScene && key.Equals("-babinskiWidth", StringComparison.OrdinalIgnoreCase);
                bool isHeight = !isOutDir && !isScene && !isWidth && key.Equals("-babinskiHeight", StringComparison.OrdinalIgnoreCase);
                bool isTimeout = !isOutDir && !isScene && !isWidth && !isHeight && key.Equals("-babinskiTimeoutSeconds", StringComparison.OrdinalIgnoreCase);

                if (!isOutDir && !isScene && !isWidth && !isHeight && !isTimeout)
                {
                    continue;
                }

                bool isNumeric = isWidth || isHeight || isTimeout;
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
                    continue;
                }

                if (isOutDir)
                {
                    opts.OutputDirectory = value.Trim();
                }
                else if (isScene)
                {
                    opts.SceneAssetPath = value.Trim();
                }
                else if (isWidth && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int w))
                {
                    opts.Width = Mathf.Clamp(w, 320, 3840);
                }
                else if (isHeight && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int h))
                {
                    opts.Height = Mathf.Clamp(h, 240, 2160);
                }
                else if (isTimeout &&
                         double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double t) &&
                         !double.IsNaN(t) && !double.IsInfinity(t))
                {
                    opts.TimeoutSeconds = Math.Max(30.0, Math.Min(600.0, t));
                }
            }

            return opts;
        }

        private static void StartVerificationJob(BodyFitVerifyOptions opts, bool exitOnComplete)
        {
            ClearSessionState();
            _options = opts;
            _exitOnComplete = exitOnComplete;
            _startUtcTicks = DateTime.UtcNow.Ticks;

            try
            {
                Directory.CreateDirectory(opts.OutputDirectory);
            }
            catch (Exception ex)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, $"Failed to create output directory '{opts.OutputDirectory}': {ex.Message}");
                return;
            }

            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 2, "Body fit verification requires a GPU graphics device (no -nographics).");
                return;
            }

            BabinskiStudioUrpSetup.UrpSetupResult urpResult = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured();
            if (!urpResult.Success)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, urpResult.SummaryMessage);
                return;
            }

            BabinskiStudioSceneSetup.SceneSetupResult setup = BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                saveScenePath: opts.SceneAssetPath,
                enableGpuPipeline: true);
            if (!setup.Success)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, setup.SummaryMessage);
                return;
            }

            if (!setup.HasLocalCharacter)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, "No local Humanoid character found under Assets/LocalAssets/HS2Body or Assets/LocalAssets/Character.");
                return;
            }

            _characterAssetPath = setup.LocalCharacterAssetPath;

            SessionState.SetBool(KeyActive, true);
            SessionState.SetString(KeyOptionsJson, JsonUtility.ToJson(opts));
            SessionState.SetString(KeyStartUtcTicks, _startUtcTicks.ToString(CultureInfo.InvariantCulture));
            SessionState.SetBool(KeyExitOnComplete, exitOnComplete);
            SessionState.SetBool(KeySavedRunInBackground, Application.runInBackground);
            SessionState.SetBool(KeyHasPendingBatchExit, false);
            SessionState.SetString(KeyCharacterAssetPath, _characterAssetPath);

            _phase = VerifyPhase.WaitingForPlayMode;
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
            _options = string.IsNullOrEmpty(json) ? BodyFitVerifyOptions.Default : JsonUtility.FromJson<BodyFitVerifyOptions>(json);

            string ticksStr = SessionState.GetString(KeyStartUtcTicks, string.Empty);
            if (!long.TryParse(ticksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out _startUtcTicks))
            {
                _startUtcTicks = DateTime.UtcNow.Ticks;
            }

            _exitOnComplete = SessionState.GetBool(KeyExitOnComplete, Application.isBatchMode);
            _characterAssetPath = SessionState.GetString(KeyCharacterAssetPath, string.Empty);
            _phase = SessionState.GetBool(KeyActive, false) ? VerifyPhase.WaitingForPlayMode : VerifyPhase.Idle;
        }

        private static void RegisterEditorHooks()
        {
            if (_hooksRegistered) return;
            _hooksRegistered = true;
            EditorApplication.update += OnEditorUpdate;
            EditorApplication.playModeStateChanged += OnPlayModeStateChanged;
        }

        private static void UnregisterEditorHooks()
        {
            if (!_hooksRegistered) return;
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
                }
            }
            else if (state == PlayModeStateChange.ExitingPlayMode)
            {
                ReleaseCaptureResources();
                RestoreOrbitCamera();
                if (SessionState.GetBool(KeyActive, false) && _phase != VerifyPhase.Finishing)
                {
                    RestoreRunInBackground();
                    FailJob(1, $"Play Mode exited unexpectedly during phase '{_phase}'.");
                }
            }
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
                    if (long.TryParse(exitTicksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long exitTicks))
                    {
                        if (TimeSpan.FromTicks(DateTime.UtcNow.Ticks - exitTicks).TotalSeconds > EditModeExitFallbackSeconds)
                        {
                            int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                            ClearSessionState();
                            UnregisterEditorHooks();
                            EditorApplication.Exit(exitCode);
                        }
                    }

                    return;
                }

                if (!SessionState.GetBool(KeyActive, false) || _phase == VerifyPhase.Idle)
                {
                    UnregisterEditorHooks();
                    return;
                }

                double elapsed = TimeSpan.FromTicks(DateTime.UtcNow.Ticks - _startUtcTicks).TotalSeconds;
                if (elapsed > _options.TimeoutSeconds)
                {
                    FailJob(1, $"Body fit verification timed out after {elapsed:F1} s in phase '{_phase}'.");
                    return;
                }

                switch (_phase)
                {
                    case VerifyPhase.WaitingForPlayMode:
                        if (EditorApplication.isPlaying && Application.isPlaying)
                        {
                            _phase = VerifyPhase.Initializing;
                        }
                        break;

                    case VerifyPhase.Initializing:
                        InitializePlayModeReferences();
                        break;

                    case VerifyPhase.RunningStaticAudit:
                        RunStaticAuditAndPrepareSdfShots();
                        break;

                    case VerifyPhase.CapturingSdfShots:
                        StepSdfShotSequence();
                        break;

                    case VerifyPhase.RunningScenarios:
                        StepScenarioSequence();
                        break;

                    case VerifyPhase.Finishing:
                        CompleteJob();
                        break;
                }
            }
            catch (Exception ex)
            {
                FailJob(1, $"Unhandled exception in BabinskiBodyFitVerifier ({_phase}): {ex}");
            }
        }

        private static void InitializePlayModeReferences()
        {
            _runner = FindFirstComponent<PonytailSimulationRunner>();
            _rigBinding = FindFirstComponent<Hs2CharacterRigBinding>();
            _scalpExtractor = FindFirstComponent<ScalpMeshExtractor>();
            _visualizer = FindFirstComponent<RodDebugVisualizer>();
            _hairRenderer = FindFirstComponent<BabinskiHairRenderer>();
            _strandExpand = FindFirstComponent<StrandExpandController>();
            _baseHair = FindFirstComponent<ScalpBaseHairController>();
            _hairTie = FindFirstComponent<ProceduralHairTieRenderer>();
            _dummyBody = FindFirstComponent<DummyBodyMeshRenderer>();
            _orbitCamera = FindFirstComponent<DebugOrbitCamera>();
            _hud = FindFirstComponent<KpiHudOverlay>();
            _captureCamera = Camera.main != null ? Camera.main : FindFirstComponent<Camera>();

            if (_runner == null || _rigBinding == null || _visualizer == null || _captureCamera == null)
            {
                FailJob(1, $"Required components missing (runner={_runner != null}, rig={_rigBinding != null}, vis={_visualizer != null}, cam={_captureCamera != null}).");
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

            _report = CreateInitialReport(_options, _characterAssetPath);
            if (_rigBinding.TargetAnimator != null)
            {
                _report.CharacterUniformScale = _rigBinding.TargetAnimator.transform.localScale.x;
            }

            _phase = VerifyPhase.RunningStaticAudit;
        }

        private static void RunStaticAuditAndPrepareSdfShots()
        {
            // 1. Before: 骨ベースのみ（_autoFitUpperBodyFromMesh = false）で再フィット・計測
            _rigBinding.AutoFitUpperBodyFromMesh = false;
            _rigBinding.AutoFitSdfFromCurrentPose();
            _report.BeforeUpperBodyFit = _rigBinding.MeasureBodySdfMeshFit();

            // 2. After: メッシュ準拠フィッティング（_autoFitUpperBodyFromMesh = true）で再フィット・計測
            _rigBinding.AutoFitUpperBodyFromMesh = true;
            _rigBinding.AutoFitSdfFromCurrentPose();
            _report.AfterUpperBodyFit = _rigBinding.MeasureBodySdfMeshFit();
            _report.FittedProfile = BodyFitProfileSnapshot.FromProfile(_rigBinding.FitProfile);

            // 3. 頭皮抽出サマリ
            _report.ScalpFit = EvaluateScalpSummary();
            _report.ScaleGuardSummary = _rigBinding.LastScaleReport.SummaryMessage;
            _report.IsScaleValid = _rigBinding.IsBodyScaleValid;

            // 4. 静止 SDF ワイヤフレーム撮影準備
            _runner.IsPaused = false;
            _runner.TimeScale = 1.0f;
            _runner.TieElevationDegrees = 22.0f;
            _runner.LengthMeters = 0.40f;
            _runner.SelectMotionPreset(MotionPreset.Idle, resetSimulation: true);
            _runner.IsPaused = true;

            _sdfShotIndex = 0;
            _shotModeApplied = false;
            _captureArmed = false;
            _pendingHookCapture = false;
            _phase = VerifyPhase.CapturingSdfShots;
        }

        private static ScalpFitSummary EvaluateScalpSummary()
        {
            ScalpFitSummary summary = new ScalpFitSummary();
            if (_scalpExtractor == null)
            {
                summary.LastError = "ScalpMeshExtractor component not found.";
                return summary;
            }

            ScalpSamplePoint[] samples = _scalpExtractor.ExtractNow();
            summary.RendererName = _scalpExtractor.SkinnedHeadRenderer != null ? _scalpExtractor.SkinnedHeadRenderer.name : string.Empty;
            summary.SubmeshIndex = _scalpExtractor.SubmeshIndex;
            summary.IsUsingSyntheticFallback = _scalpExtractor.IsUsingSyntheticFallback;
            summary.SampleCount = samples != null ? samples.Length : 0;
            summary.LastError = _scalpExtractor.LastExtractionError;

            if (samples == null || samples.Length == 0)
            {
                return summary;
            }

            float3 hc = _scalpExtractor.HeadCenterLocal;
            float3 hr = _scalpExtractor.HeadRadiiLocal;
            float minD = float.PositiveInfinity;
            float maxD = float.NegativeInfinity;
            for (int i = 0; i < samples.Length; i++)
            {
                switch (samples[i].Region)
                {
                    case ScalpRegion.Hairline: summary.HairlineCount++; break;
                    case ScalpRegion.Crown: summary.CrownCount++; break;
                    case ScalpRegion.SideLeft: summary.SideLeftCount++; break;
                    case ScalpRegion.SideRight: summary.SideRightCount++; break;
                    case ScalpRegion.Occiput: summary.OcciputCount++; break;
                }

                float d = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(samples[i].LocalPosition, hc, hr);
                if (!math.isfinite(d))
                {
                    summary.LastError = string.IsNullOrEmpty(summary.LastError)
                        ? $"Non-finite scalp ellipsoid distance at sample {i}."
                        : summary.LastError;
                    continue;
                }

                if (d < minD) minD = d;
                if (d > maxD) maxD = d;
            }

            summary.MinEllipsoidDistanceMeters = float.IsInfinity(minD) ? 0.0f : minD;
            summary.MaxEllipsoidDistanceMeters = float.IsInfinity(maxD) ? 0.0f : maxD;
            return summary;
        }

        private static void StepSdfShotSequence()
        {
            if (_sdfShotIndex >= SdfShots.Length)
            {
                _scenarioIndex = 0;
                _scenarioStarted = false;
                _scenarioMeasured = false;
                _scenarioShotQueue.Clear();
                _scenarioShotIdx = 0;
                _phase = VerifyPhase.RunningScenarios;
                return;
            }

            SdfShotSpec spec = SdfShots[_sdfShotIndex];
            PendingShotItem item = new PendingShotItem(
                spec.ShotId,
                spec.FileName,
                spec.YawDeg,
                spec.PitchDeg,
                spec.DistanceMeters,
                spec.TargetOffset,
                showGpuHair: false);

            if (StepSingleShot(item))
            {
                _sdfShotIndex++;
            }
        }

        private static void StepScenarioSequence()
        {
            if (_scenarioIndex >= Scenarios.Length)
            {
                _phase = VerifyPhase.Finishing;
                return;
            }

            ScenarioSpec scenario = Scenarios[_scenarioIndex];

            if (!_scenarioStarted)
            {
                _runner.IsPaused = false;
                _runner.TimeScale = 1.0f;
                _runner.TieElevationDegrees = scenario.TieElevationDegrees;
                _runner.LengthMeters = scenario.LengthMeters;
                _runner.SelectMotionPreset(scenario.Preset, resetSimulation: true);
                if (_baseHair != null)
                {
                    _baseHair.EnableBaseHair = true;
                }

                _scenarioStartFrame = Time.frameCount;
                _scenarioStarted = true;
                _scenarioMeasured = false;
                _scenarioShotQueue.Clear();
                _scenarioShotIdx = 0;
                return;
            }

            if (!_scenarioMeasured)
            {
                int elapsedFrames = Time.frameCount - _scenarioStartFrame;
                double simTime = _runner.LatestKpi.TotalSimulatedTime;
                if (simTime < scenario.TargetSimSeconds && elapsedFrames < MaxSettleFrames)
                {
                    return;
                }

                _runner.IsPaused = true;
                BodyFitScenarioResult res = MeasureActiveScenario(scenario);
                _report.Scenarios.Add(res);
                _scenarioMeasured = true;

                if (!string.IsNullOrEmpty(scenario.Shot1Id))
                {
                    _scenarioShotQueue.Add(new PendingShotItem(
                        scenario.Shot1Id,
                        scenario.Shot1FileName,
                        scenario.Shot1Yaw,
                        scenario.Shot1Pitch,
                        scenario.Shot1Dist,
                        new Vector3(0.0f, -0.14f, 0.0f),
                        showGpuHair: true));
                }

                if (!string.IsNullOrEmpty(scenario.Shot2Id))
                {
                    _scenarioShotQueue.Add(new PendingShotItem(
                        scenario.Shot2Id,
                        scenario.Shot2FileName,
                        scenario.Shot2Yaw,
                        scenario.Shot2Pitch,
                        scenario.Shot2Dist,
                        new Vector3(0.0f, -0.14f, 0.0f),
                        showGpuHair: true));
                }

                _shotModeApplied = false;
                _captureArmed = false;
                _pendingHookCapture = false;
                return;
            }

            if (_scenarioShotIdx < _scenarioShotQueue.Count)
            {
                if (StepSingleShot(_scenarioShotQueue[_scenarioShotIdx]))
                {
                    _scenarioShotIdx++;
                }

                return;
            }

            _scenarioIndex++;
            _scenarioStarted = false;
        }

        private static bool StepSingleShot(in PendingShotItem item)
        {
            if (!_shotModeApplied)
            {
                ApplyCameraAndVisualMode(item);
                _shotModeApplied = true;
                _shotModeAppliedFrame = Time.frameCount;
                _captureArmed = false;
                _pendingHookCapture = false;
                _captureCompletedThisShot = false;
                return false;
            }

            if (!_captureArmed)
            {
                if (Time.frameCount < _shotModeAppliedFrame + ModeWarmupFrames)
                {
                    return false;
                }

                ArmCapture(item);
                return false;
            }

            if (_captureCompletedThisShot)
            {
                ReleaseCaptureResources();
                _shotModeApplied = false;
                return true;
            }

            if (Time.frameCount >= _captureArmedFrame + RenderCallbackTimeoutFrames)
            {
                _pendingHookCapture = false;
                ExecuteShotCapture(usedFallback: true, capturePath: "EditorUpdateFallback");
                bool ok = _captureCompletedThisShot;
                ReleaseCaptureResources();
                _shotModeApplied = false;
                if (!ok)
                {
                    FailJob(1, $"Failed to capture '{item.ShotId}'.");
                }

                return ok;
            }

            return false;
        }

        private static void ApplyCameraAndVisualMode(in PendingShotItem item)
        {
            Vector3 headPos = _rigBinding.HeadBone != null ? _rigBinding.HeadBone.position : new Vector3(0.0f, 1.63f, 0.0f);
            Vector3 targetPos = headPos + item.TargetOffset;
            Quaternion viewRot = Quaternion.Euler(item.PitchDeg, item.YawDeg, 0.0f);
            Vector3 camPos = targetPos + viewRot * new Vector3(0.0f, 0.0f, -item.DistanceMeters);
            _captureCamera.transform.position = camPos;
            Vector3 viewFwd = (targetPos - camPos).normalized;
            Vector3 safeUp = Mathf.Abs(Vector3.Dot(viewFwd, Vector3.up)) > 0.99f ? Vector3.forward : Vector3.up;
            _captureCamera.transform.LookAt(targetPos, safeUp);

            if (item.ShowGpuHair)
            {
                _visualizer.ManageCameraBackground = false;
                _visualizer.ShowGuideRods = false;
                _visualizer.ShowBodySdf = false;
                _visualizer.ShowTipTrails = false;
                _visualizer.ShowTieFrame = false;
                _visualizer.WhiteBackgroundSilhouette = false;

                if (_hairRenderer != null)
                {
                    _hairRenderer.SilhouetteMode = false;
                    _hairRenderer.RenderEnabled = true;
                }

                if (_baseHair != null) _baseHair.EnableBaseHair = true;
                if (_hairTie != null) _hairTie.RenderEnabled = true;
                if (_dummyBody != null) _dummyBody.RenderEnabled = true;

                _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                _captureCamera.backgroundColor = BabinskiStudioSceneSetup.DefaultStudioBackgroundColor;
            }
            else
            {
                if (_hairRenderer != null)
                {
                    _hairRenderer.SilhouetteMode = false;
                    _hairRenderer.RenderEnabled = false;
                }

                if (_baseHair != null) _baseHair.EnableBaseHair = false;
                if (_hairTie != null) _hairTie.RenderEnabled = false;
                if (_dummyBody != null) _dummyBody.RenderEnabled = false;

                _visualizer.ManageCameraBackground = true;
                _visualizer.WhiteBackgroundSilhouette = false;
                _visualizer.ShowGuideRods = true;
                _visualizer.ShowBodySdf = true;
                _visualizer.ShowTipTrails = false;
                _visualizer.ShowMaterialFrames = false;
                _visualizer.ShowTieFrame = true;

                _captureCamera.clearFlags = CameraClearFlags.SolidColor;
                _captureCamera.backgroundColor = new Color(0.08f, 0.10f, 0.13f, 1.0f);
            }
        }

        private static BodyFitScenarioResult MeasureActiveScenario(in ScenarioSpec scenario)
        {
            RuntimeKpiSnapshot kpi = _runner.LatestKpi;
            BodyFitScenarioResult res = new BodyFitScenarioResult
            {
                ScenarioId = scenario.ScenarioId,
                TieElevationDegrees = scenario.TieElevationDegrees,
                LengthMeters = scenario.LengthMeters,
                MotionPreset = scenario.Preset.ToString(),
                SampleTimeSeconds = (float)kpi.TotalSimulatedTime,
                MaxLengthErrorRatio = kpi.MaxLengthErrorRatio,
                IsAllFinite = kpi.IsAllFinite,
                MinSdfDistanceNodesMeters = float.PositiveInfinity,
                MinSdfDistanceMidpointsMeters = float.PositiveInfinity
            };

            PonytailState state = _runner.State;
            if (state == null || !state.IsCreated)
            {
                res.MinSdfDistanceNodesMeters = 0.0f;
                res.MinSdfDistanceMidpointsMeters = 0.0f;
                return res;
            }

            BodySdfRigPair rigPair = _runner.LastBodySdfRigPair;
            EvaluatedBodySdfRig evalRig = BodySdfEvaluator.Precompute(rigPair, 1.0f, 1.0f);

            List<BakedTriangle> tris = BakeUpperBodyTriangles(_rigBinding);

            for (int r = 0; r < state.RodCount; r++)
            {
                for (int j = 1; j < state.NodesPerRod; j++)
                {
                    int idx = state.GetNodeIndex(r, j);
                    float3 p = state.Positions[idx];
                    float d = BodySdfEvaluator.EvaluateDistance(in evalRig, p);
                    if (!float.IsFinite(d))
                    {
                        res.IsAllFinite = false;
                        continue;
                    }

                    if (d < res.MinSdfDistanceNodesMeters) res.MinSdfDistanceNodesMeters = d;
                    if (d < 0.015f) res.ContactNodeCount++;

                    if (tris.Count > 0)
                    {
                        Vector3 pv = new Vector3(p.x, p.y, p.z);
                        if (TryMeasureSignedDistanceToMesh(pv, tris, out float signedDist, out string hitCtx, out Vector3 closestPt, out Vector3 faceN))
                        {
                            if (signedDist < -0.002f)
                            {
                                res.RealMeshPenetratingNodes++;
                                float pen = -signedDist;
                                if (pen > res.MaxRealMeshPenetrationMeters)
                                {
                                    res.MaxRealMeshPenetrationMeters = pen;
                                    res.DeepestPenetrationContext =
                                        $"{hitCtx} (rod={r}, node={j}, d={signedDist:F4}m, p={pv.ToString("F3")}, q={closestPt.ToString("F3")}, n={faceN.ToString("F2")})";
                                }
                            }
                        }
                    }
                }

                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int idxA = state.GetNodeIndex(r, j);
                    float3 mid = 0.5f * (state.Positions[idxA] + state.Positions[idxA + 1]);
                    float dMid = BodySdfEvaluator.EvaluateDistance(in evalRig, mid);
                    if (!float.IsFinite(dMid))
                    {
                        res.IsAllFinite = false;
                        continue;
                    }

                    if (dMid < res.MinSdfDistanceMidpointsMeters) res.MinSdfDistanceMidpointsMeters = dMid;
                }
            }

            if (float.IsPositiveInfinity(res.MinSdfDistanceNodesMeters)) res.MinSdfDistanceNodesMeters = 0.0f;
            if (float.IsPositiveInfinity(res.MinSdfDistanceMidpointsMeters)) res.MinSdfDistanceMidpointsMeters = 0.0f;
            return res;
        }

        private static List<BakedTriangle> BakeUpperBodyTriangles(Hs2CharacterRigBinding rig)
        {
            List<BakedTriangle> result = new List<BakedTriangle>(4096);
            if (rig == null || rig.HipsBone == null || rig.BodyRenderers == null)
            {
                return result;
            }

            float minY = rig.HipsBone.position.y - 0.14f;
            Mesh bakedTemp = null;
            try
            {
                Renderer[] renderers = rig.BodyRenderers;
                for (int i = 0; i < renderers.Length; i++)
                {
                    Renderer r = renderers[i];
                    if (r == null || !r.enabled) continue;

                    Mesh mesh = null;
                    if (r is SkinnedMeshRenderer smr && smr.sharedMesh != null)
                    {
                        if (bakedTemp == null) bakedTemp = new Mesh { name = "BabinskiFitAuditBakedTemp" };
                        // useScale=true は Unity 内部で lossyScale を相殺してベイクするため、後段の localToWorldMatrix 乗算で実ワールドメートル座標になる（二重スケールしない）
                        smr.BakeMesh(bakedTemp, true);
                        mesh = bakedTemp;
                    }
                    else if (r.TryGetComponent<MeshFilter>(out MeshFilter mf) && mf.sharedMesh != null && mf.sharedMesh.isReadable)
                    {
                        mesh = mf.sharedMesh;
                    }

                    if (mesh == null || mesh.vertexCount == 0) continue;

                    Matrix4x4 l2w = r.transform.localToWorldMatrix;
                    Vector3[] rawV = mesh.vertices;
                    Vector3[] worldV = new Vector3[rawV.Length];
                    for (int v = 0; v < rawV.Length; v++)
                    {
                        worldV[v] = l2w.MultiplyPoint3x4(rawV[v]);
                    }

                    Material[] mats = r.sharedMaterials;
                    int subCount = mesh.subMeshCount;
                    for (int s = 0; s < subCount; s++)
                    {
                        string matName = (mats != null && s < mats.Length && mats[s] != null) ? mats[s].name : $"sub{s}";
                        string ctx = $"{r.name}:{matName}";
                        int[] tris = mesh.GetTriangles(s);
                        for (int t = 0; t + 2 < tris.Length; t += 3)
                        {
                            int i0 = tris[t];
                            int i1 = tris[t + 1];
                            int i2 = tris[t + 2];
                            if ((uint)i0 >= (uint)worldV.Length || (uint)i1 >= (uint)worldV.Length || (uint)i2 >= (uint)worldV.Length) continue;

                            Vector3 a = worldV[i0];
                            Vector3 b = worldV[i1];
                            Vector3 c = worldV[i2];
                            if (a.y < minY && b.y < minY && c.y < minY) continue;

                            Vector3 faceCross = Vector3.Cross(b - a, c - a);
                            if (faceCross.sqrMagnitude < 1e-12f) continue;
                            // 裾や折り返しエッジの頂点法線反転による誤判定を防ぐため、幾何学的面法線を使用する
                            Vector3 n = faceCross.normalized;

                            Vector3 bMin = Vector3.Min(a, Vector3.Min(b, c));
                            Vector3 bMax = Vector3.Max(a, Vector3.Max(b, c));
                            result.Add(new BakedTriangle
                            {
                                V0 = a,
                                V1 = b,
                                V2 = c,
                                Normal = n,
                                BoundsMin = bMin,
                                BoundsMax = bMax,
                                Context = ctx
                            });
                        }
                    }
                }
            }
            finally
            {
                if (bakedTemp != null)
                {
                    if (Application.isPlaying) UnityEngine.Object.Destroy(bakedTemp);
                    else UnityEngine.Object.DestroyImmediate(bakedTemp);
                }
            }

            return result;
        }

        private static bool TryMeasureSignedDistanceToMesh(
            Vector3 p,
            List<BakedTriangle> tris,
            out float signedDistance,
            out string hitContext,
            out Vector3 closestPoint,
            out Vector3 hitNormal)
        {
            // 近傍 32mm 以内の表層貫通を高解像度検出し、32mm 超の深い貫通は全節点に対する MinSdfDistanceNodesMeters 監査で補完する
            const float searchRadius = 0.032f;
            float bestDistSq = searchRadius * searchRadius;
            bool found = false;
            signedDistance = 0.0f;
            hitContext = string.Empty;
            closestPoint = Vector3.zero;
            hitNormal = Vector3.zero;

            for (int i = 0; i < tris.Count; i++)
            {
                BakedTriangle tri = tris[i];
                if (p.x < tri.BoundsMin.x - searchRadius || p.x > tri.BoundsMax.x + searchRadius ||
                    p.y < tri.BoundsMin.y - searchRadius || p.y > tri.BoundsMax.y + searchRadius ||
                    p.z < tri.BoundsMin.z - searchRadius || p.z > tri.BoundsMax.z + searchRadius)
                {
                    continue;
                }

                Vector3 q = ClosestPointOnTriangle(p, tri.V0, tri.V1, tri.V2);
                Vector3 diff = p - q;
                float dSq = diff.sqrMagnitude;
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    float dist = Mathf.Sqrt(dSq);
                    float sign = Vector3.Dot(diff, tri.Normal) >= 0.0f ? 1.0f : -1.0f;
                    signedDistance = dist * sign;
                    hitContext = tri.Context;
                    closestPoint = q;
                    hitNormal = tri.Normal;
                    found = true;
                }
            }

            return found;
        }

        private static Vector3 ClosestPointOnTriangle(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 ab = b - a;
            Vector3 ac = c - a;
            Vector3 ap = p - a;
            float d1 = Vector3.Dot(ab, ap);
            float d2 = Vector3.Dot(ac, ap);
            if (d1 <= 0.0f && d2 <= 0.0f) return a;

            Vector3 bp = p - b;
            float d3 = Vector3.Dot(ab, bp);
            float d4 = Vector3.Dot(ac, bp);
            if (d3 >= 0.0f && d4 <= d3) return b;

            float vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
            {
                float v = d1 / (d1 - d3);
                return a + v * ab;
            }

            Vector3 cp = p - c;
            float d5 = Vector3.Dot(ab, cp);
            float d6 = Vector3.Dot(ac, cp);
            if (d6 >= 0.0f && d5 <= d6) return c;

            float vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
            {
                float w = d2 / (d2 - d6);
                return a + w * ac;
            }

            float va = d3 * d6 - d5 * d4;
            if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
            {
                float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return b + w * (c - b);
            }

            float denomSum = va + vb + vc;
            if (denomSum <= 1e-12f || !float.IsFinite(denomSum))
            {
                Vector3 qAb = ClosestPointOnSegment(p, a, b);
                Vector3 qBc = ClosestPointOnSegment(p, b, c);
                Vector3 qCa = ClosestPointOnSegment(p, c, a);
                float dAb = (p - qAb).sqrMagnitude;
                float dBc = (p - qBc).sqrMagnitude;
                float dCa = (p - qCa).sqrMagnitude;
                if (dAb <= dBc && dAb <= dCa) return qAb;
                return dBc <= dCa ? qBc : qCa;
            }

            float denom = 1.0f / denomSum;
            float vBary = vb * denom;
            float wBary = vc * denom;
            return a + ab * vBary + ac * wBary;
        }

        private static Vector3 ClosestPointOnSegment(Vector3 p, Vector3 a, Vector3 b)
        {
            Vector3 ab = b - a;
            float lenSq = ab.sqrMagnitude;
            if (lenSq <= 1e-12f || !float.IsFinite(lenSq)) return a;
            float t = Mathf.Clamp01(Vector3.Dot(p - a, ab) / lenSq);
            return a + ab * t;
        }

        private static void ArmCapture(in PendingShotItem item)
        {
            ReleaseCaptureResources();
            GameObject hookGo = new GameObject("BabinskiBodyFitCaptureHook") { hideFlags = HideFlags.HideAndDontSave };
            _captureHook = hookGo.AddComponent<BabinskiCliCaptureHook>();
            _captureHook.SetCallback(OnHookLateUpdate);

            _activeShot = item;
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

                PixelAnalysisResult analysis = BabinskiStudioCli.AnalyzeCapturedPixels(tex.GetPixels32());
                BabinskiStudioCli.ValidateShotPixels(_activeShot.ShotId, isSilhouette: false, analysis, out string warning);

                string fullPath = Path.GetFullPath(Path.Combine(_options.OutputDirectory, _activeShot.FileName));
                File.WriteAllBytes(fullPath, tex.EncodeToPNG());

                _report.Shots.Add(new CapturedShotReport
                {
                    ShotId = _activeShot.ShotId,
                    FileName = _activeShot.FileName,
                    FullPath = fullPath,
                    Captured = true,
                    Width = tex.width,
                    Height = tex.height,
                    SimulatedTimeSeconds = (float)_runner.LatestKpi.TotalSimulatedTime,
                    UsedFallbackRender = usedFallback,
                    CaptureMsaaSamples = actualMsaa,
                    CapturePath = capturePath,
                    CameraClearFlags = _captureCamera.clearFlags.ToString(),
                    CameraBackgroundHex = "#" + ColorUtility.ToHtmlStringRGBA(_captureCamera.backgroundColor),
                    Pixels = analysis,
                    Warning = warning
                });

                Debug.Log($"[Babinski BodyFit] Captured '{_activeShot.FileName}' -> {fullPath} (msaa={actualMsaa}x, luma {analysis.MinLuminance:F2}..{analysis.MaxLuminance:F2}).");
                _captureCompletedThisShot = true;
            }
            finally
            {
                if (tex != null) UnityEngine.Object.DestroyImmediate(tex);
            }
        }

        private static void CompleteJob()
        {
            RestoreOrbitCamera();

            List<string> failures = new List<string>();
            HashSet<string> seenShotIds = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < _report.Shots.Count; i++)
            {
                CapturedShotReport s = _report.Shots[i];
                if (!seenShotIds.Add(s.ShotId))
                {
                    failures.Add($"Duplicate shot id '{s.ShotId}'.");
                }

                if (!s.Captured || !string.IsNullOrEmpty(s.Warning))
                {
                    failures.Add($"Shot '{s.ShotId}' warning: {s.Warning}");
                }
            }

            if (_report.Shots.Count != 6)
            {
                failures.Add($"Expected exactly 6 fit verification shots, got {_report.Shots.Count}.");
            }

            if (_report.Scenarios.Count != Scenarios.Length)
            {
                failures.Add($"Expected exactly {Scenarios.Length} scenarios, got {_report.Scenarios.Count}.");
            }

            if (_report.ScalpFit != null)
            {
                if (!string.IsNullOrEmpty(_report.ScalpFit.LastError))
                {
                    failures.Add($"ScalpFit error: {_report.ScalpFit.LastError}");
                }

                if (!float.IsFinite(_report.ScalpFit.MinEllipsoidDistanceMeters) ||
                    !float.IsFinite(_report.ScalpFit.MaxEllipsoidDistanceMeters))
                {
                    failures.Add("ScalpFit reported non-finite ellipsoid distance bounds.");
                }
            }

            int scenarioCheckCount = Math.Min(_report.Scenarios.Count, Scenarios.Length);
            for (int i = 0; i < scenarioCheckCount; i++)
            {
                BodyFitScenarioResult sc = _report.Scenarios[i];
                if (!sc.IsAllFinite) failures.Add($"Scenario '{sc.ScenarioId}' produced non-finite state.");
                if (!float.IsFinite(sc.SampleTimeSeconds) || sc.SampleTimeSeconds < Scenarios[i].TargetSimSeconds - 1e-3f)
                {
                    failures.Add($"Scenario '{sc.ScenarioId}' sampled invalid/early ({sc.SampleTimeSeconds:F3}s < {Scenarios[i].TargetSimSeconds:F3}s).");
                }

                if (!float.IsFinite(sc.MaxLengthErrorRatio) || sc.MaxLengthErrorRatio >= 0.005f)
                {
                    failures.Add($"Scenario '{sc.ScenarioId}' MaxLengthErrorRatio={sc.MaxLengthErrorRatio:F5} exceeds 0.005.");
                }

                if (sc.RealMeshPenetratingNodes != 0)
                {
                    failures.Add($"Scenario '{sc.ScenarioId}' detected {sc.RealMeshPenetratingNodes} real-mesh penetrating nodes ({sc.DeepestPenetrationContext}).");
                }
            }

            if (failures.Count > 0)
            {
                _report.Status = "FAILED";
                _report.ExitCode = 1;
                _report.ErrorMessage = string.Join(" | ", failures);
                WriteReportFile(_options.OutputDirectory, _report);
                Debug.LogError($"[Babinski BodyFit] FAILED: {_report.ErrorMessage}");
                FinishAndScheduleExit(1);
            }
            else
            {
                _report.Status = "PASS";
                _report.ExitCode = 0;
                _report.ErrorMessage = string.Empty;
                if (!WriteReportFile(_options.OutputDirectory, _report))
                {
                    Debug.LogError("[Babinski BodyFit] FAILED: Could not persist body_fit_report.json.");
                    FinishAndScheduleExit(1);
                    return;
                }

                Debug.Log($"[Babinski BodyFit] PASS ({_report.Shots.Count} shots, {_report.Scenarios.Count} scenarios -> '{Path.GetFullPath(_options.OutputDirectory)}').");
                FinishAndScheduleExit(0);
            }
        }

        private static void FailJob(int exitCode, string errorMessage)
        {
            ReleaseCaptureResources();
            RestoreOrbitCamera();

            if (_report == null) _report = CreateInitialReport(_options, _characterAssetPath);
            _report.Status = "FAILED";
            _report.ExitCode = exitCode;
            _report.ErrorMessage = errorMessage;
            WriteReportFile(_options.OutputDirectory, _report);
            Debug.LogError($"[Babinski BodyFit] {errorMessage}");
            FinishAndScheduleExit(exitCode);
        }

        private static void FinishAndScheduleExit(int exitCode)
        {
            ReleaseCaptureResources();
            RestoreRunInBackground();

            bool shouldExitBatch = _exitOnComplete;
            SessionState.SetBool(KeyActive, false);
            _phase = VerifyPhase.Idle;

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

        private static void WriteFailureAndExitNow(BodyFitVerifyOptions opts, bool exitOnComplete, int exitCode, string errorMessage)
        {
            BodyFitVerificationReport report = CreateInitialReport(opts, string.Empty);
            report.Status = "FAILED";
            report.ExitCode = exitCode;
            report.ErrorMessage = errorMessage;
            WriteReportFile(opts.OutputDirectory, report);
            Debug.LogError($"[Babinski BodyFit] {errorMessage}");
            ClearSessionState();
            UnregisterEditorHooks();
            if (exitOnComplete) EditorApplication.Exit(exitCode);
        }

        private static BodyFitVerificationReport CreateInitialReport(in BodyFitVerifyOptions opts, string charPath)
        {
            string rpLabel = BabinskiStudioCli.DescribeActiveRenderPipeline(out _);
            return new BodyFitVerificationReport
            {
                Status = "RUNNING",
                UnityVersion = Application.unityVersion,
                GraphicsDeviceName = SystemInfo.graphicsDeviceName,
                ActiveRenderPipeline = rpLabel,
                ColorSpace = QualitySettings.activeColorSpace.ToString(),
                CharacterAssetPath = charPath ?? string.Empty,
                OutputDirectory = string.IsNullOrWhiteSpace(opts.OutputDirectory) ? string.Empty : Path.GetFullPath(opts.OutputDirectory)
            };
        }

        private static bool WriteReportFile(string outDir, BodyFitVerificationReport report)
        {
            if (string.IsNullOrWhiteSpace(outDir) || report == null) return false;
            try
            {
                Directory.CreateDirectory(outDir);
                File.WriteAllText(Path.Combine(outDir, "body_fit_report.json"), JsonUtility.ToJson(report, prettyPrint: true));
                return true;
            }
            catch (Exception ex)
            {
                Debug.LogError($"[Babinski BodyFit] Failed to write body_fit_report.json: {ex.Message}");
                return false;
            }
        }

        private static void RestoreOrbitCamera()
        {
            if (_orbitCamera != null)
            {
                _orbitCamera.enabled = _savedOrbitCameraEnabled;
            }
        }

        private static void ReleaseCaptureResources()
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
            SessionState.EraseString(KeyCharacterAssetPath);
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
