using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Unity.Character;
using Babinski.Unity.Editor.Gif;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using Unity.Collections;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace Babinski.Unity.Editor
{
    public enum ReplayCameraMode
    {
        SideProfileFollow = 0,
        FrontThreeQuarter = 1,
        BackThreeQuarter = 2
    }

    public enum ReplayRenderMode
    {
        GpuStrands = 0,
        WhiteLines = 1
    }

    [Serializable]
    public struct TrajectoryReplayOptions
    {
        public string CsvPath;
        public string OutputDirectory;
        public string GifFileName;
        public string SceneAssetPath;
        public int RodCount;
        public int GifFps;
        public int SimHz;
        public int Width;
        public int Height;
        public float PreRollSeconds;
        public float ExtraTailSeconds;
        public bool SaveFrames;
        public ReplayCameraMode CameraMode;
        public ReplayRenderMode RenderMode;
        public double TimeoutSeconds;

        public static TrajectoryReplayOptions Default => new TrajectoryReplayOptions
        {
            CsvPath = string.Empty,
            OutputDirectory = "Logs/BabinskiReplay",
            GifFileName = "replay.gif",
            SceneAssetPath = BabinskiStudioSceneSetup.DefaultVerificationScenePath,
            RodCount = HairBundlePhysicsSpec.ReferenceRodCount,
            GifFps = 30,
            SimHz = 60,
            Width = 960,
            Height = 540,
            PreRollSeconds = 1.0f,
            ExtraTailSeconds = 0.25f,
            SaveFrames = true,
            CameraMode = ReplayCameraMode.SideProfileFollow,
            RenderMode = ReplayRenderMode.GpuStrands,
            TimeoutSeconds = 300.0
        };
    }

    [Serializable]
    public struct ReplayFrameTelemetry
    {
        public int FrameIndex;
        public float SimTime;
        public float HeadX;
        public float HeadY;
        public float HeadZ;
        public float TieX;
        public float TieY;
        public float TieZ;
        public float TipX;
        public float TipY;
        public float TipZ;
        public float TipLagBackMeters;
        public float TipElevDeg;
        public float TipSpreadRadiusMeters;
        public float MidSpreadRadiusMeters;
        public float RootSpreadRadiusMeters;
        public float MaxLengthErrorRatio;
        public float PhysicsStepMs;
        public bool IsAllFinite;
    }

    [Serializable]
    public sealed class TrajectoryReplayReport
    {
        public string Status = "RUNNING";
        public string ErrorMessage = string.Empty;
        public string CameraMode = string.Empty;
        public string RenderMode = string.Empty;
        public int RodCount;
        public int SegmentsPerRod;
        public int Width;
        public int Height;
        public int GifFps;
        public int SimHz;
        public int FrameCount;
        public float ReplayDurationSeconds;
        public string GifPath = string.Empty;
        public long GifSizeBytes;
        public bool AllFinite = true;
        public float MaxLengthErrorRatioOverall;
        public float MaxTipSpreadRadiusMeters;
        public float MinTipElevDeg;
        public float MaxTipElevDeg;
        public float MedianPhysicsMs;
        public float MeanPhysicsMs;
        public float P95PhysicsMs;
        public List<ReplayFrameTelemetry> Frames = new List<ReplayFrameTelemetry>();
    }

    /// <summary>
    /// Issue #110 実写軌道 CSV（ref583 / ref782 等）を同一入力で Babinski へリプレイし、
    /// GIF89a・フレーム PNG・テレメトリ JSON（TipLag / TipElevDeg / TipSpread / MidSpread / RootSpread / 物理時間）を
    /// 決定論的に出力する再利用可能な検証 CLI（Issues #113 / #114 / #115 共用）。
    /// </summary>
    [InitializeOnLoad]
    public static class BabinskiTrajectoryReplayCli
    {
        private const string SessionPrefix = "BabinskiTrajectoryReplayCli.";
        private const string KeyActive = SessionPrefix + "Active";
        private const string KeyOptionsJson = SessionPrefix + "OptionsJson";
        private const string KeyStartUtcTicks = SessionPrefix + "StartUtcTicks";
        private const string KeyExitOnComplete = SessionPrefix + "ExitOnComplete";
        private const string KeySavedRunInBackground = SessionPrefix + "SavedRunInBackground";
        private const string KeyHasPendingBatchExit = SessionPrefix + "HasPendingBatchExit";
        private const string KeyPendingBatchExitCode = SessionPrefix + "PendingBatchExitCode";
        private const string KeyExitRequestedUtcTicks = SessionPrefix + "ExitRequestedUtcTicks";

        private const int WarmupSkipFrames = 2;
        private const int RenderCallbackTimeoutFrames = 5;
        private const double EditModeExitFallbackSeconds = 10.0;

        private struct TrajectorySample
        {
            public float Time;
            public float DxForward;
            public float DyUp;
            public float DzLateral;
            public float SpinePitchDeg;
            public float NeckPitchDeg;
            public float HeadPitchDeg;
            public float HeadYawDeg;
        }

        private enum ReplayPhase
        {
            Idle = 0,
            WaitingForPlayMode = 1,
            Initializing = 2,
            RunningReplay = 3,
            EncodingGif = 4,
            Finishing = 5
        }

        private static ReplayPhase _phase = ReplayPhase.Idle;
        private static TrajectoryReplayOptions _options = TrajectoryReplayOptions.Default;
        private static TrajectoryReplayReport _report;
        private static List<TrajectorySample> _samples = new List<TrajectorySample>();
        private static bool _exitOnComplete;
        private static DateTime _startUtc;
        private static int _waitFrames;
        private static bool _capturePending;
        private static bool _captureCompleted;
        private static int _pendingCaptureIndex;
        private static float _pendingCaptureSimTime;
        private static readonly Action CachedCaptureCallback = OnCaptureHookFired;
        private static int _pendingSimFrames;
        private static int _simStepIndex;
        private static int _preRollSteps;
        private static int _totalReplaySteps;
        private static int _capturedGifFrames;
        private static float _nextGifTime;
        private static float _replayEndTime;

        private static PonytailSimulationRunner _runner;
        private static Hs2CharacterRigBinding _rig;
        private static HumanoidStandardMotionDriver _humanoidMotion;
        private static HumanoidLookAtIkController _lookAt;
        private static StrandExpandController _strandExpand;
        private static BabinskiHairRenderer _hairRenderer;
        private static RodDebugVisualizer _visualizer;
        private static KpiHudOverlay _hud;
        private static DebugOrbitCamera _orbitCam;
        private static Camera _camera;
        private static BabinskiCliCaptureHook _hook;

        private static Transform _rootTransform;
        private static Vector3 _restRootPos;
        private static Quaternion _restRootRot = Quaternion.identity;
        private static Quaternion _restSpineRot = Quaternion.identity;
        private static Quaternion _restChestRot = Quaternion.identity;
        private static Quaternion _restNeckRot = Quaternion.identity;
        private static Quaternion _restHeadRot = Quaternion.identity;

        private static bool _savedTaaModified;
        private static AntialiasingMode _savedAntialiasing;
        private static float _lastPhysicsStepMs;
        private static readonly System.Diagnostics.Stopwatch _physicsStopwatch = new System.Diagnostics.Stopwatch();
        private static List<byte[]> _gifFramesRgb24 = new List<byte[]>();
        private static List<float> _physicsMsSamples = new List<float>();

        static BabinskiTrajectoryReplayCli()
        {
            EditorApplication.update -= OnEditorUpdate;
            EditorApplication.playModeStateChanged -= OnPlayModeStateChanged;

            if (SessionState.GetBool(KeyActive, false) || SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                EditorApplication.update += OnEditorUpdate;
                EditorApplication.playModeStateChanged += OnPlayModeStateChanged;
            }
        }

        public static TrajectoryReplayOptions ParseCommandLineArgs(string[] args)
        {
            TrajectoryReplayOptions opts = TrajectoryReplayOptions.Default;
            if (args == null)
            {
                if (opts.GifFps > opts.SimHz)
            {
                opts.GifFps = opts.SimHz;
            }

            return opts;
            }

            for (int i = 0; i < args.Length; i++)
            {
                string raw = args[i];
                if (string.IsNullOrEmpty(raw))
                {
                    continue;
                }

                if (TryGetArgValue(args, ref i, "-babinskiReplayCsv", out string csv))
                {
                    opts.CsvPath = csv;
                }
                else if (TryGetArgValue(args, ref i, "-babinskiOutputDir", out string outDir))
                {
                    opts.OutputDirectory = outDir;
                }
                else if (TryGetArgValue(args, ref i, "-babinskiOutDir", out string outDirAlt))
                {
                    opts.OutputDirectory = outDirAlt;
                }
                else if (TryGetArgValue(args, ref i, "-babinskiGifFileName", out string gifName))
                {
                    opts.GifFileName = gifName;
                }
                else if (TryGetArgValue(args, ref i, "-babinskiScenePath", out string scenePath))
                {
                    opts.SceneAssetPath = scenePath;
                }
                else if (TryGetArgValue(args, ref i, "-babinskiRodCount", out string rodStr) &&
                         int.TryParse(rodStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int rodCount))
                {
                    opts.RodCount = math.clamp(rodCount, StudioPhysicsPreset.MinRodCount, StudioPhysicsPreset.MaxRodCount);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiGifFps", out string fpsStr) &&
                         int.TryParse(fpsStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int fps))
                {
                    opts.GifFps = math.clamp(fps, 10, 60);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiSimHz", out string simStr) &&
                         int.TryParse(simStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int simHz))
                {
                    opts.SimHz = math.clamp(simHz, 30, 120);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiWidth", out string wStr) &&
                         int.TryParse(wStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int width))
                {
                    opts.Width = math.clamp(width, 320, 1920);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiHeight", out string hStr) &&
                         int.TryParse(hStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int height))
                {
                    opts.Height = math.clamp(height, 240, 1080);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiPreRollSeconds", out string preStr) &&
                         float.TryParse(preStr, NumberStyles.Float, CultureInfo.InvariantCulture, out float preRoll))
                {
                    opts.PreRollSeconds = math.clamp(preRoll, 0.0f, 5.0f);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiExtraTailSeconds", out string tailStr) &&
                         float.TryParse(tailStr, NumberStyles.Float, CultureInfo.InvariantCulture, out float tail))
                {
                    opts.ExtraTailSeconds = math.clamp(tail, 0.0f, 3.0f);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiSaveFrames", out string saveStr))
                {
                    opts.SaveFrames = !string.Equals(saveStr, "false", StringComparison.OrdinalIgnoreCase) &&
                                      !string.Equals(saveStr, "0", StringComparison.Ordinal);
                }
                else if (TryGetArgValue(args, ref i, "-babinskiCameraMode", out string camStr))
                {
                    if (Enum.TryParse(camStr, ignoreCase: true, out ReplayCameraMode camMode))
                    {
                        opts.CameraMode = camMode;
                    }
                }
                else if (TryGetArgValue(args, ref i, "-babinskiRenderMode", out string renderStr))
                {
                    if (Enum.TryParse(renderStr, ignoreCase: true, out ReplayRenderMode renderMode))
                    {
                        opts.RenderMode = renderMode;
                    }
                }
                else if (TryGetArgValue(args, ref i, "-babinskiTimeoutSeconds", out string tStr) &&
                         double.TryParse(tStr, NumberStyles.Float, CultureInfo.InvariantCulture, out double timeoutSec))
                {
                    opts.TimeoutSeconds = math.clamp(timeoutSec, 30.0, 1200.0);
                }
            }

            if (opts.GifFps > opts.SimHz)
            {
                opts.GifFps = opts.SimHz;
            }

            return opts;
        }

        public static void RunReplayCapture()
        {
            TrajectoryReplayOptions opts = ParseCommandLineArgs(Environment.GetCommandLineArgs());
            bool exitOnComplete = Application.isBatchMode;

            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 2, "Replay CLI requires GPU rendering (do not pass -nographics).");
                return;
            }

            if (string.IsNullOrWhiteSpace(opts.CsvPath) || !File.Exists(opts.CsvPath))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, $"Replay CSV file not found: '{opts.CsvPath}'.");
                return;
            }

            if (string.IsNullOrWhiteSpace(opts.GifFileName) ||
                opts.GifFileName.IndexOfAny(new[] { '/', '\\' }) >= 0 ||
                opts.GifFileName.Contains(".."))
            {
                WriteFailureAndExitNow(opts, exitOnComplete, 1, $"Invalid GIF file name: '{opts.GifFileName}'.");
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

            Directory.CreateDirectory(opts.OutputDirectory);
            SessionState.SetBool(KeySavedRunInBackground, Application.runInBackground);
            Application.runInBackground = true;

            _options = opts;
            _exitOnComplete = exitOnComplete;
            _startUtc = DateTime.UtcNow;
            _phase = ReplayPhase.WaitingForPlayMode;
            _waitFrames = 0;

            SessionState.SetBool(KeyActive, true);
            SessionState.SetString(KeyOptionsJson, JsonUtility.ToJson(opts));
            SessionState.SetString(KeyStartUtcTicks, _startUtc.Ticks.ToString(CultureInfo.InvariantCulture));
            SessionState.SetBool(KeyExitOnComplete, exitOnComplete);
            SessionState.SetBool(KeyHasPendingBatchExit, false);

            EditorApplication.update -= OnEditorUpdate;
            EditorApplication.update += OnEditorUpdate;
            EditorApplication.playModeStateChanged -= OnPlayModeStateChanged;
            EditorApplication.playModeStateChanged += OnPlayModeStateChanged;

            if (!EditorApplication.isPlaying)
            {
                EditorApplication.isPlaying = true;
            }
        }

        private static void OnPlayModeStateChanged(PlayModeStateChange state)
        {
            if (state == PlayModeStateChange.EnteredEditMode && SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                ClearSessionState();
                EditorApplication.update -= OnEditorUpdate;
                EditorApplication.playModeStateChanged -= OnPlayModeStateChanged;
                EditorApplication.Exit(exitCode);
            }
        }

        private static void OnEditorUpdate()
        {
            if (SessionState.GetBool(KeyHasPendingBatchExit, false))
            {
                if (EditorApplication.isPlaying)
                {
                    return;
                }

                string exitTicksStr = SessionState.GetString(KeyExitRequestedUtcTicks, string.Empty);
                if (long.TryParse(exitTicksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long exitTicks))
                {
                    if ((DateTime.UtcNow - new DateTime(exitTicks, DateTimeKind.Utc)).TotalSeconds >= EditModeExitFallbackSeconds)
                    {
                        int exitCode = SessionState.GetInt(KeyPendingBatchExitCode, 0);
                        ClearSessionState();
                        EditorApplication.update -= OnEditorUpdate;
                        EditorApplication.playModeStateChanged -= OnPlayModeStateChanged;
                        EditorApplication.Exit(exitCode);
                    }
                }

                return;
            }

            if (!SessionState.GetBool(KeyActive, false))
            {
                EditorApplication.update -= OnEditorUpdate;
                return;
            }

            if (_phase == ReplayPhase.Idle)
            {
                RestoreFromSessionState();
            }

            if ((DateTime.UtcNow - _startUtc).TotalSeconds > _options.TimeoutSeconds)
            {
                FailJob(1, $"Trajectory replay timed out after {_options.TimeoutSeconds:F0}s.");
                return;
            }

            switch (_phase)
            {
                case ReplayPhase.WaitingForPlayMode:
                    if (EditorApplication.isPlaying)
                    {
                        _phase = ReplayPhase.Initializing;
                        _waitFrames = 0;
                    }
                    break;

                case ReplayPhase.Initializing:
                    _waitFrames++;
                    if (_waitFrames >= WarmupSkipFrames)
                    {
                        TryInitializeScene();
                    }
                    break;

                case ReplayPhase.RunningReplay:
                    PumpReplayFrame();
                    break;

                case ReplayPhase.EncodingGif:
                    EncodeGifAndFinish();
                    break;
            }
        }

        private static void TryInitializeScene()
        {
            try
            {
                _samples = LoadTrajectoryCsv(_options.CsvPath);
                if (_samples.Count < 2)
                {
                    FailJob(1, $"Trajectory CSV has fewer than 2 samples: '{_options.CsvPath}'.");
                    return;
                }

                _runner = UnityEngine.Object.FindFirstObjectByType<PonytailSimulationRunner>();
                _rig = UnityEngine.Object.FindFirstObjectByType<Hs2CharacterRigBinding>();
                _humanoidMotion = UnityEngine.Object.FindFirstObjectByType<HumanoidStandardMotionDriver>();
                _lookAt = UnityEngine.Object.FindFirstObjectByType<HumanoidLookAtIkController>();
                _strandExpand = UnityEngine.Object.FindFirstObjectByType<StrandExpandController>();
                _hairRenderer = UnityEngine.Object.FindFirstObjectByType<BabinskiHairRenderer>();
                _visualizer = UnityEngine.Object.FindFirstObjectByType<RodDebugVisualizer>();
                _hud = UnityEngine.Object.FindFirstObjectByType<KpiHudOverlay>();
                _orbitCam = UnityEngine.Object.FindFirstObjectByType<DebugOrbitCamera>();
                _camera = Camera.main;

                if (_runner == null || _camera == null)
                {
                    FailJob(1, "Missing PonytailSimulationRunner or MainCamera in verification scene.");
                    return;
                }

                if (_hud != null)
                {
                    _hud.ShowControls = false;
                    _hud.ShowKpiHud = false;
                }

                if (_orbitCam != null)
                {
                    _orbitCam.enabled = false;
                }

                if (_humanoidMotion != null)
                {
                    _humanoidMotion.enabled = false;
                }

                if (_lookAt != null)
                {
                    _lookAt.enabled = false;
                }

                // Disable TAA cleanly for deterministic single-frame captures
                UniversalAdditionalCameraData urpCamData = _camera.GetComponent<UniversalAdditionalCameraData>();
                if (urpCamData != null && urpCamData.antialiasing == AntialiasingMode.TemporalAntiAliasing)
                {
                    _savedAntialiasing = urpCamData.antialiasing;
                    _savedTaaModified = true;
                    urpCamData.antialiasing = AntialiasingMode.None;
                }

                ApplyRenderMode(_options.RenderMode);

                // Configure RodCount via #115 rod-count-independent parameterization
                _runner.RodCount = _options.RodCount;
                _runner.IsPaused = true;

                // Capture rest pose from character rig
                if (_rig != null && _rig.IsBound)
                {
                    _rootTransform = _rig.TargetAnimator != null ? _rig.TargetAnimator.transform : _rig.transform;
                    _restRootPos = _rootTransform.localPosition;
                    _restRootRot = _rootTransform.localRotation;
                    if (_rig.SpineBone != null) _restSpineRot = _rig.SpineBone.localRotation;
                    if (_rig.ChestBone != null) _restChestRot = _rig.ChestBone.localRotation;
                    if (_rig.NeckBone != null) _restNeckRot = _rig.NeckBone.localRotation;
                    if (_rig.HeadBone != null) _restHeadRot = _rig.HeadBone.localRotation;
                }

                ApplySamplePose(_samples[0]);
                _runner.ResetSimulation();

                _simStepIndex = 0;
                _preRollSteps = Mathf.Max(0, Mathf.RoundToInt(_options.PreRollSeconds * _options.SimHz));
                _replayEndTime = _samples[_samples.Count - 1].Time + _options.ExtraTailSeconds;
                _totalReplaySteps = Mathf.Max(2, Mathf.CeilToInt(_replayEndTime * _options.SimHz) + 1);
                _capturedGifFrames = 0;
                _nextGifTime = 0.0f;
                _gifFramesRgb24.Clear();
                _physicsMsSamples.Clear();
                _pendingSimFrames = 0;
                _capturePending = false;
                _captureCompleted = false;

                if (_options.SaveFrames)
                {
                    Directory.CreateDirectory(Path.Combine(_options.OutputDirectory, "frames"));
                }

                _report = new TrajectoryReplayReport
                {
                    Status = "RUNNING",
                    CameraMode = _options.CameraMode.ToString(),
                    RenderMode = _options.RenderMode.ToString(),
                    RodCount = _runner.RodCount,
                    SegmentsPerRod = _runner.SegmentsPerRod,
                    Width = _options.Width,
                    Height = _options.Height,
                    GifFps = _options.GifFps,
                    SimHz = _options.SimHz,
                    ReplayDurationSeconds = _replayEndTime,
                    MinTipElevDeg = float.PositiveInfinity,
                    MaxTipElevDeg = float.NegativeInfinity
                };

                _hook = _runner.gameObject.GetComponent<BabinskiCliCaptureHook>();
                if (_hook == null)
                {
                    _hook = _runner.gameObject.AddComponent<BabinskiCliCaptureHook>();
                }

                // Pre-roll synchronously under initial pose so replay starts from gravity equilibrium
                float fixedFrameDt = 1.0f / _options.SimHz;
                for (int i = 0; i < _preRollSteps; i++)
                {
                    ApplySamplePose(_samples[0]);
                    _runner.StepPausedFrame(fixedFrameDt);
                }

                _phase = ReplayPhase.RunningReplay;
            }
            catch (Exception ex)
            {
                FailJob(1, $"Initialization failed: {ex.GetType().Name}: {ex.Message}");
            }
        }

        private static void PumpReplayFrame()
        {
            if (_capturePending)
            {
                if (_captureCompleted)
                {
                    _capturePending = false;
                    _captureCompleted = false;
                    _simStepIndex++;
                    if (_simStepIndex >= _totalReplaySteps)
                    {
                        _phase = ReplayPhase.EncodingGif;
                    }
                }
                else
                {
                    _pendingSimFrames++;
                    if (_pendingSimFrames > RenderCallbackTimeoutFrames)
                    {
                        FailJob(1, "Capture hook timed out while rendering replay frame.");
                    }
                }

                return;
            }

            float fixedFrameDt = 1.0f / _options.SimHz;
            float simTime = _simStepIndex * fixedFrameDt;
            TrajectorySample sample = EvaluateSampleAt(simTime);
            ApplySamplePose(sample);

            _physicsStopwatch.Restart();
            _runner.StepPausedFrame(fixedFrameDt);
            _physicsStopwatch.Stop();
            _lastPhysicsStepMs = (float)_physicsStopwatch.Elapsed.TotalMilliseconds;

            // Audit finiteness and max length error on EVERY simulation step (not only GIF-captured frames)
            PonytailState stepState = _runner.State;
            if (stepState != null && stepState.IsCreated)
            {
                bool stepFinite = PhysicsKpiMetrics.AreAllValuesFinite(stepState);
                float stepLenErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(stepState, _runner.Solver.Profile.LengthMeters);
                if (!stepFinite || !math.isfinite(stepLenErr))
                {
                    _report.AllFinite = false;
                }
                else
                {
                    _report.MaxLengthErrorRatioOverall = math.max(_report.MaxLengthErrorRatioOverall, stepLenErr);
                }
            }

            UpdateCameraForSample();

            bool shouldCaptureNow = simTime + 1e-5f >= _nextGifTime;
            if (!shouldCaptureNow)
            {
                _simStepIndex++;
                if (_simStepIndex >= _totalReplaySteps)
                {
                    _phase = ReplayPhase.EncodingGif;
                }

                return;
            }

            int captureIdx = _capturedGifFrames;
            float captureSimTime = simTime;
            _nextGifTime += 1.0f / _options.GifFps;
            _capturedGifFrames++;

            _pendingCaptureIndex = captureIdx;
            _pendingCaptureSimTime = captureSimTime;
            _capturePending = true;
            _captureCompleted = false;
            _pendingSimFrames = 0;

            _hook.SetCallback(CachedCaptureCallback);
        }

        private static void OnCaptureHookFired()
        {
            if (_hook != null)
            {
                _hook.ClearCallback();
            }

            CaptureCurrentFrame(_pendingCaptureIndex, _pendingCaptureSimTime);
            _captureCompleted = true;
        }

        private static void CaptureCurrentFrame(int frameIndex, float simTime)
        {
            Texture2D tex = null;
            try
            {
                PonytailState state = _runner.State;
                float physMs = _lastPhysicsStepMs;
                _physicsMsSamples.Add(physMs);

                ReplayFrameTelemetry telemetry = ComputeTelemetry(state, _rig, _runner.CurrentMotionSample.TieFrame, frameIndex, simTime, physMs);
                _report.Frames.Add(telemetry);
                if (!telemetry.IsAllFinite ||
                    !math.isfinite(telemetry.MaxLengthErrorRatio) ||
                    !math.isfinite(telemetry.TipSpreadRadiusMeters) ||
                    !math.isfinite(telemetry.TipElevDeg))
                {
                    _report.AllFinite = false;
                }
                else
                {
                    _report.MaxLengthErrorRatioOverall = math.max(_report.MaxLengthErrorRatioOverall, telemetry.MaxLengthErrorRatio);
                    _report.MaxTipSpreadRadiusMeters = math.max(_report.MaxTipSpreadRadiusMeters, telemetry.TipSpreadRadiusMeters);
                    _report.MinTipElevDeg = math.min(_report.MinTipElevDeg, telemetry.TipElevDeg);
                    _report.MaxTipElevDeg = math.max(_report.MaxTipElevDeg, telemetry.TipElevDeg);
                }

                tex = BabinskiStudioCli.CaptureCameraToTexture2D(_camera, _options.Width, _options.Height, requestedMsaa: 1, out _);
                NativeArray<Color32> raw = tex.GetRawTextureData<Color32>();
                byte[] rgb24 = new byte[_options.Width * _options.Height * 3];
                GifWriter.CopyFlipVerticalRgba32ToRgb24(raw, _options.Width, _options.Height, rgb24);
                _gifFramesRgb24.Add(rgb24);

                if (_options.SaveFrames)
                {
                    string pngPath = Path.Combine(_options.OutputDirectory, "frames", $"frame_{frameIndex:D4}.png");
                    byte[] pngBytes = tex.EncodeToPNG();
                    File.WriteAllBytes(pngPath, pngBytes);
                }
            }
            catch (Exception ex)
            {
                FailJob(1, $"Frame capture failed at frame {frameIndex}: {ex.GetType().Name}: {ex.Message}");
            }
            finally
            {
                if (tex != null)
                {
                    UnityEngine.Object.DestroyImmediate(tex);
                }
            }
        }

        private static void EncodeGifAndFinish()
        {
            try
            {
                if (_gifFramesRgb24.Count < 2)
                {
                    FailJob(1, $"Replay produced fewer than 2 GIF frames ({_gifFramesRgb24.Count}).");
                    return;
                }

                string gifPath = Path.Combine(_options.OutputDirectory, _options.GifFileName);
                GifEncodeResult enc = GifWriter.EncodeToFile(gifPath, _options.Width, _options.Height, _options.GifFps, _gifFramesRgb24);

                _report.GifPath = Path.GetFullPath(gifPath);
                _report.GifSizeBytes = enc.FileSizeBytes;
                _report.FrameCount = _gifFramesRgb24.Count;
                ComputePhysicsStats(_physicsMsSamples, out float med, out float mean, out float p95);
                _report.MedianPhysicsMs = med;
                _report.MeanPhysicsMs = mean;
                _report.P95PhysicsMs = p95;

                bool metricsFinite =
                    _report.AllFinite &&
                    math.isfinite(_report.MaxLengthErrorRatioOverall) &&
                    math.isfinite(_report.MaxTipSpreadRadiusMeters) &&
                    math.isfinite(_report.MinTipElevDeg) &&
                    math.isfinite(_report.MaxTipElevDeg);

                if (!metricsFinite)
                {
                    FailJob(1, "Replay produced non-finite simulation state or metrics.");
                    return;
                }

                _report.Status = "PASS";
                string jsonPath = Path.Combine(_options.OutputDirectory, "replay_telemetry.json");
                File.WriteAllText(jsonPath, JsonUtility.ToJson(_report, prettyPrint: true));

                Debug.Log(
                    $"[Babinski Replay CLI] PASS rods={_report.RodCount} frames={_report.FrameCount} " +
                    $"maxTipSpread={_report.MaxTipSpreadRadiusMeters * 100f:F1}cm " +
                    $"elev=[{_report.MinTipElevDeg:+0.0;-0.0;0.0}..{_report.MaxTipElevDeg:+0.0;-0.0;0.0}]deg " +
                    $"maxLenErr={_report.MaxLengthErrorRatioOverall:P3} physMed={_report.MedianPhysicsMs:F2}ms");

                FinishAndScheduleExit(0);
            }
            catch (Exception ex)
            {
                FailJob(1, $"GIF encode failed: {ex.GetType().Name}: {ex.Message}");
            }
        }

        private static ReplayFrameTelemetry ComputeTelemetry(
            PonytailState state,
            Hs2CharacterRigBinding rig,
            in TieFrame tie,
            int frameIndex,
            float simTime,
            float physMs)
        {
            float3 headPos = rig != null && rig.HeadBone != null
                ? (float3)rig.HeadBone.position
                : tie.Position;
            int rods = state.RodCount;
            int segs = state.SegmentsPerRod;
            int midLocal = segs / 2;
            int rootLocal = math.min(2, segs);

            float3 rootSum = float3.zero;
            float3 midSum = float3.zero;
            float3 tipSum = float3.zero;
            for (int r = 0; r < rods; r++)
            {
                rootSum += state.Positions[state.GetNodeIndex(r, rootLocal)];
                midSum += state.Positions[state.GetNodeIndex(r, midLocal)];
                tipSum += state.Positions[state.GetNodeIndex(r, segs)];
            }

            float invR = 1.0f / math.max(1, rods);
            float3 rootMean = rootSum * invR;
            float3 midMean = midSum * invR;
            float3 tipMean = tipSum * invR;

            float maxRootSpread = 0.0f;
            float maxMidSpread = 0.0f;
            float maxTipSpread = 0.0f;
            for (int r = 0; r < rods; r++)
            {
                maxRootSpread = math.max(maxRootSpread, math.distance(state.Positions[state.GetNodeIndex(r, rootLocal)], rootMean));
                maxMidSpread = math.max(maxMidSpread, math.distance(state.Positions[state.GetNodeIndex(r, midLocal)], midMean));
                maxTipSpread = math.max(maxTipSpread, math.distance(state.Positions[state.GetNodeIndex(r, segs)], tipMean));
            }

            float3 vec = tipMean - tie.Position;
            float horiz = math.sqrt(vec.x * vec.x + vec.z * vec.z);
            float elevDeg = math.degrees(math.atan2(vec.y, math.max(1e-5f, horiz)));
            float tipLagBack = tie.Position.z - tipMean.z;
            float lenErr = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, _runner.Solver.Profile.LengthMeters);
            bool finite = PhysicsKpiMetrics.AreAllValuesFinite(state);

            return new ReplayFrameTelemetry
            {
                FrameIndex = frameIndex,
                SimTime = simTime,
                HeadX = headPos.x,
                HeadY = headPos.y,
                HeadZ = headPos.z,
                TieX = tie.Position.x,
                TieY = tie.Position.y,
                TieZ = tie.Position.z,
                TipX = tipMean.x,
                TipY = tipMean.y,
                TipZ = tipMean.z,
                TipLagBackMeters = tipLagBack,
                TipElevDeg = elevDeg,
                TipSpreadRadiusMeters = maxTipSpread,
                MidSpreadRadiusMeters = maxMidSpread,
                RootSpreadRadiusMeters = maxRootSpread,
                MaxLengthErrorRatio = lenErr,
                PhysicsStepMs = physMs,
                IsAllFinite = finite
            };
        }

        private static void ApplyRenderMode(ReplayRenderMode mode)
        {
            bool whiteLines = mode == ReplayRenderMode.WhiteLines;
            if (_visualizer != null)
            {
                _visualizer.ShowGuideRods = whiteLines;
                _visualizer.ShowBodySdf = whiteLines;
                _visualizer.ShowTipTrails = whiteLines;
                _visualizer.WhiteBackgroundSilhouette = false;
                _visualizer.ManageCameraBackground = whiteLines;
            }

            if (_hairRenderer != null)
            {
                _hairRenderer.RenderEnabled = !whiteLines;
                _hairRenderer.SilhouetteMode = false;
            }

            if (_camera != null && !whiteLines)
            {
                _camera.clearFlags = CameraClearFlags.SolidColor;
                _camera.backgroundColor = BabinskiStudioSceneSetup.DefaultStudioBackgroundColor;
            }
        }

        private static void ApplySamplePose(in TrajectorySample s)
        {
            if (_rootTransform != null)
            {
                // Forward in BabinskiStudio matches +Z
                _rootTransform.localPosition = _restRootPos + new Vector3(s.DzLateral, s.DyUp, s.DxForward);
                _rootTransform.localRotation = _restRootRot;
            }

            if (_rig != null && _rig.IsBound)
            {
                if (_rig.SpineBone != null)
                {
                    _rig.SpineBone.localRotation = _restSpineRot * Quaternion.Euler(s.SpinePitchDeg, 0.0f, 0.0f);
                }

                if (_rig.ChestBone != null)
                {
                    _rig.ChestBone.localRotation = _restChestRot;
                }

                if (_rig.NeckBone != null)
                {
                    _rig.NeckBone.localRotation = _restNeckRot * Quaternion.Euler(s.NeckPitchDeg, 0.0f, 0.0f);
                }

                if (_rig.HeadBone != null)
                {
                    _rig.HeadBone.localRotation = _restHeadRot * Quaternion.Euler(s.HeadPitchDeg, s.HeadYawDeg, 0.0f);
                }
            }
        }

        private static void UpdateCameraForSample()
        {
            if (_camera == null)
            {
                return;
            }

            Vector3 headPos = _rig != null && _rig.HeadBone != null
                ? _rig.HeadBone.position
                : (Vector3)_runner.CurrentMotionSample.TieFrame.Position;
            Vector3 pivot = headPos + new Vector3(0.0f, -0.05f, -0.14f);

            switch (_options.CameraMode)
            {
                case ReplayCameraMode.SideProfileFollow:
                    _camera.transform.position = pivot + new Vector3(1.12f, 0.02f, -0.06f);
                    _camera.transform.LookAt(pivot, Vector3.up);
                    break;

                case ReplayCameraMode.FrontThreeQuarter:
                    _camera.transform.position = pivot + new Vector3(0.58f, 0.06f, 0.72f);
                    _camera.transform.LookAt(headPos + new Vector3(0.0f, -0.08f, -0.08f), Vector3.up);
                    break;

                case ReplayCameraMode.BackThreeQuarter:
                default:
                    _camera.transform.position = pivot + new Vector3(0.62f, 0.08f, -0.78f);
                    _camera.transform.LookAt(pivot, Vector3.up);
                    break;
            }
        }

        private static List<TrajectorySample> LoadTrajectoryCsv(string path)
        {
            string[] lines = File.ReadAllLines(path);
            List<TrajectorySample> list = new List<TrajectorySample>(lines.Length);
            if (lines.Length < 2)
            {
                return list;
            }

            string[] headers = lines[0].Split(',');
            Dictionary<string, int> col = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < headers.Length; i++)
            {
                col[headers[i].Trim()] = i;
            }

            if (!col.ContainsKey("t_phys"))
            {
                throw new InvalidDataException($"Trajectory CSV is missing required 't_phys' column: '{path}'.");
            }

            float prevTime = float.NegativeInfinity;
            for (int row = 1; row < lines.Length; row++)
            {
                string line = lines[row].Trim();
                if (string.IsNullOrEmpty(line))
                {
                    continue;
                }

                string[] parts = line.Split(',');
                if (!TryReadCol(parts, col, "t_phys", out float sampleTime))
                {
                    throw new InvalidDataException($"Trajectory CSV row {row + 1} has missing or non-finite 't_phys'.");
                }

                if (sampleTime < prevTime)
                {
                    throw new InvalidDataException($"Trajectory CSV timestamps must be monotonically non-decreasing (row {row + 1}: {sampleTime} < {prevTime}).");
                }

                prevTime = sampleTime;
                TrajectorySample s = new TrajectorySample
                {
                    Time = sampleTime,
                    DxForward = ReadOptionalColStrict(parts, col, "dx_forward_m", row + 1, path),
                    DyUp = ReadOptionalColStrict(parts, col, "dy_up_m", row + 1, path),
                    DzLateral = ReadOptionalColStrict(parts, col, "dz_lateral_m", row + 1, path),
                    SpinePitchDeg = ReadOptionalColStrict(parts, col, "spine_pitch_deg", row + 1, path),
                    NeckPitchDeg = ReadOptionalColStrict(parts, col, "neck_pitch_deg", row + 1, path),
                    HeadPitchDeg = ReadOptionalColStrict(parts, col, "head_pitch_deg", row + 1, path),
                    HeadYawDeg = ReadOptionalColStrict(parts, col, "head_yaw_deg", row + 1, path)
                };
                list.Add(s);
            }

            return list;
        }

        private static bool TryReadCol(string[] parts, Dictionary<string, int> col, string name, out float value)
        {
            if (col.TryGetValue(name, out int idx) && idx >= 0 && idx < parts.Length &&
                float.TryParse(parts[idx].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out float parsed) &&
                math.isfinite(parsed))
            {
                value = parsed;
                return true;
            }

            value = 0.0f;
            return false;
        }

        private static float ReadOptionalColStrict(string[] parts, Dictionary<string, int> col, string name, int rowNumber, string path)
        {
            if (!col.TryGetValue(name, out int idx))
            {
                return 0.0f;
            }

            if (idx < 0 || idx >= parts.Length)
            {
                throw new InvalidDataException($"Trajectory CSV '{path}' row {rowNumber} is missing value for column '{name}'.");
            }

            string token = parts[idx].Trim();
            if (string.IsNullOrEmpty(token))
            {
                throw new InvalidDataException($"Trajectory CSV '{path}' row {rowNumber} has empty value for column '{name}'.");
            }

            if (!float.TryParse(token, NumberStyles.Float, CultureInfo.InvariantCulture, out float parsed) || !math.isfinite(parsed))
            {
                throw new InvalidDataException($"Trajectory CSV '{path}' row {rowNumber} has non-finite or invalid value '{token}' for column '{name}'.");
            }

            return parsed;
        }

        private static TrajectorySample EvaluateSampleAt(float t)
        {
            if (_samples == null || _samples.Count == 0)
            {
                return default;
            }

            if (t <= _samples[0].Time)
            {
                return _samples[0];
            }

            int last = _samples.Count - 1;
            if (t >= _samples[last].Time)
            {
                return _samples[last];
            }

            int lo = 0;
            int hi = last;
            while (hi - lo > 1)
            {
                int mid = (lo + hi) / 2;
                if (_samples[mid].Time <= t) lo = mid;
                else hi = mid;
            }

            TrajectorySample a = _samples[lo];
            TrajectorySample b = _samples[hi];
            float denom = math.max(1e-6f, b.Time - a.Time);
            float u = math.saturate((t - a.Time) / denom);

            return new TrajectorySample
            {
                Time = t,
                DxForward = math.lerp(a.DxForward, b.DxForward, u),
                DyUp = math.lerp(a.DyUp, b.DyUp, u),
                DzLateral = math.lerp(a.DzLateral, b.DzLateral, u),
                SpinePitchDeg = math.lerp(a.SpinePitchDeg, b.SpinePitchDeg, u),
                NeckPitchDeg = math.lerp(a.NeckPitchDeg, b.NeckPitchDeg, u),
                HeadPitchDeg = math.lerp(a.HeadPitchDeg, b.HeadPitchDeg, u),
                HeadYawDeg = math.lerp(a.HeadYawDeg, b.HeadYawDeg, u)
            };
        }

        private static void ComputePhysicsStats(List<float> samples, out float median, out float mean, out float p95)
        {
            if (samples == null || samples.Count == 0)
            {
                median = 0.0f;
                mean = 0.0f;
                p95 = 0.0f;
                return;
            }

            float[] sorted = samples.ToArray();
            Array.Sort(sorted);
            double sum = 0.0;
            for (int i = 0; i < sorted.Length; i++)
            {
                sum += sorted[i];
            }

            mean = (float)(sum / sorted.Length);
            median = sorted[sorted.Length / 2];
            int p95Idx = math.clamp((int)math.ceil(sorted.Length * 0.95f) - 1, 0, sorted.Length - 1);
            p95 = sorted[p95Idx];
        }

        private static void RestoreCameraSettings()
        {
            if (_savedTaaModified && _camera != null)
            {
                UniversalAdditionalCameraData urpCamData = _camera.GetComponent<UniversalAdditionalCameraData>();
                if (urpCamData != null)
                {
                    urpCamData.antialiasing = _savedAntialiasing;
                }

                _savedTaaModified = false;
            }
        }

        private static void FailJob(int exitCode, string message)
        {
            if (_hook != null)
            {
                _hook.ClearCallback();
            }

            RestoreCameraSettings();
            if (_report == null)
            {
                _report = new TrajectoryReplayReport();
            }

            _report.Status = "FAILED";
            _report.ErrorMessage = message;
            TryWriteReport();
            Debug.LogError($"[Babinski Replay CLI] {message}");
            FinishAndScheduleExit(exitCode);
        }

        private static void FinishAndScheduleExit(int exitCode)
        {
            if (_hook != null)
            {
                _hook.ClearCallback();
            }

            RestoreCameraSettings();
            Application.runInBackground = SessionState.GetBool(KeySavedRunInBackground, false);
            bool shouldExitBatch = _exitOnComplete;
            SessionState.SetBool(KeyActive, false);
            _phase = ReplayPhase.Idle;

            if (shouldExitBatch)
            {
                SessionState.SetBool(KeyHasPendingBatchExit, true);
                SessionState.SetInt(KeyPendingBatchExitCode, exitCode);
                SessionState.SetString(KeyExitRequestedUtcTicks, DateTime.UtcNow.Ticks.ToString(CultureInfo.InvariantCulture));
            }
            else
            {
                ClearSessionState();
            }

            if (EditorApplication.isPlaying)
            {
                EditorApplication.isPlaying = false;
            }
            else if (shouldExitBatch)
            {
                ClearSessionState();
                EditorApplication.Exit(exitCode);
            }
        }

        private static void WriteFailureAndExitNow(TrajectoryReplayOptions opts, bool exitOnComplete, int exitCode, string message)
        {
            _options = opts;
            _report = new TrajectoryReplayReport
            {
                Status = "FAILED",
                ErrorMessage = message
            };
            TryWriteReport();
            Debug.LogError($"[Babinski Replay CLI] {message}");
            ClearSessionState();
            if (exitOnComplete)
            {
                EditorApplication.Exit(exitCode);
            }
        }

        private static void TryWriteReport()
        {
            try
            {
                if (!string.IsNullOrWhiteSpace(_options.OutputDirectory))
                {
                    Directory.CreateDirectory(_options.OutputDirectory);
                    File.WriteAllText(
                        Path.Combine(_options.OutputDirectory, "replay_telemetry.json"),
                        JsonUtility.ToJson(_report, prettyPrint: true));
                }
            }
            catch
            {
                // Ignore secondary persistence error during abort path.
            }
        }

        private static void RestoreFromSessionState()
        {
            string json = SessionState.GetString(KeyOptionsJson, string.Empty);
            if (!string.IsNullOrEmpty(json))
            {
                _options = JsonUtility.FromJson<TrajectoryReplayOptions>(json);
            }

            _exitOnComplete = SessionState.GetBool(KeyExitOnComplete, Application.isBatchMode);
            string ticksStr = SessionState.GetString(KeyStartUtcTicks, string.Empty);
            _startUtc = long.TryParse(ticksStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long ticks)
                ? new DateTime(ticks, DateTimeKind.Utc)
                : DateTime.UtcNow;
            _phase = EditorApplication.isPlaying ? ReplayPhase.Initializing : ReplayPhase.WaitingForPlayMode;
        }

        private static void ClearSessionState()
        {
            SessionState.EraseBool(KeyActive);
            SessionState.EraseString(KeyOptionsJson);
            SessionState.EraseString(KeyStartUtcTicks);
            SessionState.EraseBool(KeyExitOnComplete);
            SessionState.EraseBool(KeyHasPendingBatchExit);
            SessionState.EraseInt(KeyPendingBatchExitCode);
            SessionState.EraseString(KeyExitRequestedUtcTicks);
        }

        private static bool TryGetArgValue(string[] args, ref int index, string flag, out string value)
        {
            string current = args[index];
            string prefix = flag + "=";
            if (current.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
            {
                value = current.Substring(prefix.Length);
                return true;
            }

            if (string.Equals(current, flag, StringComparison.OrdinalIgnoreCase) && index + 1 < args.Length)
            {
                index++;
                value = args[index];
                return true;
            }

            value = string.Empty;
            return false;
        }
    }
}
