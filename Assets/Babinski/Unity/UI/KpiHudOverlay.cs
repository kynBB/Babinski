using System;
using System.Text;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Interaction;
using Babinski.Unity.Harness;
using Babinski.Unity.Interaction;
using Babinski.Unity.Rendering;
using Babinski.Unity.Visualization;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.UI
{
    /// <summary>
    /// Stage 1 展示・検証スタジオ用の軽量 IMGUI オーバーレイ UI。
    /// 外部 UI アセット・Legacy Input Manager に依存せず以下をリアルタイム統合制御する:
    /// - 自由オービットカメラ制御（プリセット・Follow Tie・リセット）
    /// - 再生制御（スローモーション 1x / 0.5x / 0.25x / 0.1x、一時停止＋1フレーム／1サブステップコマ送り）
    /// - 環境制御（風向・風速・ガスト／乱流振幅＆周波数・突風パルス -> WindField）
    /// - 必須の物理スライダー5種（長さ・毛量・硬さ・湿り気・結び目位置 -> Physics + Compute Shader + Hair Shader）
    /// - 検証・可視化トグル（ガイドロッド・SDF ボディ・毛先トレイル・白黒シルエットモード・リアルタイム KPI HUD）
    /// </summary>
    public sealed class KpiHudOverlay : MonoBehaviour
    {
        private const int SliderSlotTimeScale = 0;
        private const int SliderSlotLength = 1;
        private const int SliderSlotVolume = 2;
        private const int SliderSlotStiffness = 3;
        private const int SliderSlotWetness = 4;
        private const int SliderSlotTieHeight = 5;
        private const int SliderSlotWindDir = 6;
        private const int SliderSlotWindSpeed = 7;
        private const int SliderSlotTurbulence = 8;
        private const int SliderSlotTurbFreq = 9;
        private const int SliderSlotBodyStaticFriction = 10;
        private const int SliderSlotBodyDynamicFriction = 11;
        private const int SliderSlotBodySmoothMinK = 12;
        private const int SliderSlotGrabSlipTension = 13;
        private const int SliderSlotGrabPinchRods = 14;
        private const int SliderSlotGrabCompliance = 15;
        private const int SliderSlotStrokeRadius = 16;
        private const int SliderSlotStrokeFriction = 17;
        private const int SliderSlotStrokePlaneDepth = 18;
        private const int SliderSlotHeadMaxAngularSpeed = 19;
        private const int SliderSlotHeadMaxAngularAccel = 20;
        private const int SliderSlotCount = 21;

        private const string PeriodSettlingText = "Est. Period T1: -- (settling / static)";
        private const string PlaybackPausedText = "Playback: PAUSED  [Space/N/R/B/K/H]";

        private static readonly float[] SlowMoPresets = { 1.0f, 0.5f, 0.25f, 0.1f };
        private static readonly string[] SlowMoPresetLabels = { "1x", "0.5x", "0.25x", "0.1x" };
        private static readonly MotionPreset[] MotionPresets =
        {
            MotionPreset.Idle,
            MotionPreset.SuddenTurn90,
            MotionPreset.Nodding,
            MotionPreset.FigureEightJogging,
            MotionPreset.JumpLanding,
            MotionPreset.ShoulderTiltTest
        };
        private static readonly string[] MotionPresetLabels =
        {
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.Idle),
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.SuddenTurn90),
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.Nodding),
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.FigureEightJogging),
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.JumpLanding),
            StandardMotionDriver.GetPresetDisplayName(MotionPreset.ShoulderTiltTest)
        };

        private static readonly Color OkColor = new Color(0.55f, 1.0f, 0.65f);
        private static readonly Color ErrorColor = new Color(1.0f, 0.45f, 0.45f);
        private static readonly Color NonFiniteColor = new Color(1.0f, 0.35f, 0.35f);
        private static readonly Color SelectedSlowMoColor = new Color(0.65f, 0.9f, 1.0f);
        private static readonly Color SelectedPresetColor = new Color(0.65f, 1.0f, 0.75f);
        private static readonly Color ActiveAmberColor = new Color(1.0f, 0.85f, 0.45f);
        private static readonly Stage2InteractionMode[] InteractionModes =
        {
            Stage2InteractionMode.Observe,
            Stage2InteractionMode.Grab,
            Stage2InteractionMode.Stroke,
            Stage2InteractionMode.HeadDrag
        };
        private static readonly string[] InteractionModeButtonLabels =
        {
            "観察 (1)",
            "掴む (2)",
            "撫でる (3)",
            "頭を振る (4)"
        };
        private static readonly string[] GuideRodQualityLabels =
        {
            "16",
            "32",
            "64",
            "128"
        };

        private struct SliderLabelCache
        {
            public GUIContent Content;
            public long LastQuantized;
            public bool LastFinite;
            public bool Initialized;
        }

        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private RodDebugVisualizer _visualizer;
        [SerializeField] private DebugOrbitCamera _orbitCamera;
        [SerializeField] private StrandExpandController _strandExpand;
        [SerializeField] private BabinskiHairRenderer _hairRenderer;
        [SerializeField] private ScalpBaseHairController _baseHairController;
        [SerializeField] private ProceduralHairTieRenderer _hairTieRenderer;
        [SerializeField] private Stage2InteractionController _stage2Controller;
        [SerializeField] private DummyBodyMeshRenderer _dummyBodyRenderer;

        [SerializeField] private bool _showControls = true;
        [SerializeField] private bool _showKpiHud = true;

        private string _presetNameInput = "Custom";
        private string _presetStatusMessage = string.Empty;
        private string[] _savedPresetNames = Array.Empty<string>();
        private bool _presetListLoaded;
        private int _selectedHairPaletteIndex = 0;
        private bool _hairPaletteSelectionInitialized;

        private Rect _kpiRect = new Rect(12.0f, 12.0f, 315.0f, 272.0f);
        private Rect _controlRect = new Rect(0.0f, 12.0f, 348.0f, 740.0f);
        private Rect _showHudToggleRect = new Rect(0.0f, 12.0f, 122.0f, 26.0f);
        private Vector2 _scrollPos;

        // OnGUI の毎フレーム GC Alloc を防ぐためのキャッシュ群
        private readonly StringBuilder _sb = new StringBuilder(128);
        private readonly SliderLabelCache[] _sliderCaches = new SliderLabelCache[SliderSlotCount];
        private GUISkin _cachedSkin;
        private GUIStyle _richLabelStyle;
        private GUILayoutOption[] _resetButtonOptions;
        private GUILayoutOption[] _calmWindButtonOptions;
        private GUILayoutOption[] _sliderLabelOptions;

        private GUIContent _kpiFpsTimeContent;
        private GUIContent _kpiPhysicsContent;
        private GUIContent _kpiTopologyContent;
        private GUIContent _kpiStretchContent;
        private GUIContent _kpiPeriodContent;
        private GUIContent _kpiStateFiniteOkContent;
        private GUIContent _kpiStateNonFiniteContent;
        private GUIContent _kpiRigDummyContent;
        private GUIContent _kpiRigHs2OkContent;
        private GUIContent _kpiRigHs2BlockedContent;
        private GUIContent _kpiPlaybackContent;

        private bool _kpiInitialized;
        private bool _lastFpsFinite;
        private long _lastFpsTenths;
        private bool _lastTimeFinite;
        private long _lastTimeHundredths;
        private bool _lastPhysFinite;
        private long _lastPhysHundredths;
        private int _lastSubstepCount;
        private int _lastRodCount;
        private int _lastSegmentsPerRod;
        private bool _lastStretchFinite;
        private long _lastStretchThousandthsPct;
        private bool _lastPeriodFinite;
        private long _lastPeriodMillis;
        private bool _lastIsPaused;
        private int _lastTimeScaleHundredths;

        public bool ShowControls
        {
            get => _showControls;
            set => _showControls = value;
        }

        public bool ShowKpiHud
        {
            get => _showKpiHud;
            set => _showKpiHud = value;
        }

        public void Configure(
            PonytailSimulationRunner runner,
            RodDebugVisualizer visualizer,
            DebugOrbitCamera orbitCamera = null)
        {
            _runner = runner;
            _visualizer = visualizer;
            _orbitCamera = orbitCamera;
        }

        public void Configure(
            PonytailSimulationRunner runner,
            RodDebugVisualizer visualizer,
            DebugOrbitCamera orbitCamera,
            StrandExpandController strandExpand,
            BabinskiHairRenderer hairRenderer,
            ScalpBaseHairController baseHairController = null,
            ProceduralHairTieRenderer hairTieRenderer = null,
            Stage2InteractionController stage2Controller = null,
            DummyBodyMeshRenderer dummyBodyRenderer = null)
        {
            _runner = runner;
            _visualizer = visualizer;
            _orbitCamera = orbitCamera;
            _strandExpand = strandExpand;
            _hairRenderer = hairRenderer;
            if (baseHairController != null) _baseHairController = baseHairController;
            if (hairTieRenderer != null) _hairTieRenderer = hairTieRenderer;
            if (stage2Controller != null) _stage2Controller = stage2Controller;
            if (dummyBodyRenderer != null) _dummyBodyRenderer = dummyBodyRenderer;
        }

        /// <summary>
        /// 指定 IMGUI 座標（左上原点）が HUD パネル上にあるかを返す（カメラドラッグとの誤爆防止用）。
        /// </summary>
        public bool IsPointerOverHud(Vector2 guiMousePos)
        {
            UpdatePanelRects();

            if (_showKpiHud && _kpiRect.Contains(guiMousePos))
            {
                return true;
            }

            if (_showControls)
            {
                return _controlRect.Contains(guiMousePos);
            }

            return _showHudToggleRect.Contains(guiMousePos);
        }

        private void Awake()
        {
            if (_runner == null)
            {
                _runner = GetComponent<PonytailSimulationRunner>();
            }

            if (_visualizer == null)
            {
                _visualizer = GetComponent<RodDebugVisualizer>();
            }

            if (_strandExpand == null)
            {
                _strandExpand = GetComponent<StrandExpandController>();
            }

            if (_hairRenderer == null)
            {
                _hairRenderer = GetComponent<BabinskiHairRenderer>();
            }

            if (_baseHairController == null)
            {
                _baseHairController = GetComponent<ScalpBaseHairController>();
            }

            if (_hairTieRenderer == null)
            {
                _hairTieRenderer = GetComponent<ProceduralHairTieRenderer>();
            }

            if (_stage2Controller == null)
            {
                _stage2Controller = GetComponent<Stage2InteractionController>();
            }

            if (_dummyBodyRenderer == null)
            {
                _dummyBodyRenderer = GetComponent<DummyBodyMeshRenderer>();
            }
        }

        private void OnGUI()
        {
            if (_runner == null)
            {
                return;
            }

            EnsureGuiCachesInitialized();
            Event currentEvent = Event.current;
            HandleKeyboardShortcuts(currentEvent);

            bool isRepaint = currentEvent != null && currentEvent.type == EventType.Repaint;

            UpdatePanelRects();
            if (_showKpiHud)
            {
                DrawKpiPanel(isRepaint);
            }

            if (_showControls)
            {
                DrawControlPanel(isRepaint);
            }
            else
            {
                if (GUI.Button(_showHudToggleRect, "Show Studio (H)"))
                {
                    _showControls = true;
                }
            }
        }

        private void UpdatePanelRects()
        {
            _controlRect.x = math.max(324.0f, Screen.width - _controlRect.width - 12.0f);
            _controlRect.height = math.min(760.0f, math.max(260.0f, Screen.height - 24.0f));
            _showHudToggleRect.x = math.max(12.0f, Screen.width - _showHudToggleRect.width - 12.0f);
            _showHudToggleRect.y = 12.0f;
        }

        private void EnsureGuiCachesInitialized()
        {
            if (_kpiFpsTimeContent == null)
            {
                _kpiFpsTimeContent = new GUIContent();
                _kpiPhysicsContent = new GUIContent();
                _kpiTopologyContent = new GUIContent();
                _kpiStretchContent = new GUIContent();
                _kpiPeriodContent = new GUIContent(PeriodSettlingText);
                _kpiStateFiniteOkContent = new GUIContent("State: FINITE OK");
                _kpiStateNonFiniteContent = new GUIContent("State: NON-FINITE DETECTED!");
                _kpiRigDummyContent = new GUIContent("Rig: Dummy Upper Body SDF");
                _kpiRigHs2OkContent = new GUIContent("Rig: HS2 Humanoid (SI OK)");
                _kpiRigHs2BlockedContent = new GUIContent("Rig: HS2 Humanoid (SI BLOCKED)");
                _kpiPlaybackContent = new GUIContent(PlaybackPausedText);

                for (int i = 0; i < SliderSlotCount; i++)
                {
                    _sliderCaches[i].Content = new GUIContent();
                }
            }

            if (_resetButtonOptions == null)
            {
                _resetButtonOptions = new[] { GUILayout.Width(84.0f) };
            }

            if (_calmWindButtonOptions == null)
            {
                _calmWindButtonOptions = new[] { GUILayout.Width(96.0f) };
            }

            if (_sliderLabelOptions == null)
            {
                _sliderLabelOptions = new[] { GUILayout.Width(148.0f) };
            }
        }

        private void HandleKeyboardShortcuts(Event e)
        {
            if (e == null || e.type != EventType.KeyDown)
            {
                return;
            }

            switch (e.keyCode)
            {
                case KeyCode.Space:
                    _runner.IsPaused = !_runner.IsPaused;
                    e.Use();
                    break;

                case KeyCode.N:
                    _runner.RequestSingleFrameStep();
                    e.Use();
                    break;

                case KeyCode.R:
                    _runner.ResetSimulation();
                    if (_visualizer != null)
                    {
                        _visualizer.ClearTrailHistory();
                    }

                    e.Use();
                    break;

                case KeyCode.H:
                    _showControls = !_showControls;
                    e.Use();
                    break;

                case KeyCode.K:
                    _showKpiHud = !_showKpiHud;
                    e.Use();
                    break;

                case KeyCode.B:
                    SetUnifiedSilhouetteMode(!GetUnifiedSilhouetteMode());
                    e.Use();
                    break;

                case KeyCode.Alpha1:
                    if (_stage2Controller != null)
                    {
                        _stage2Controller.SetMode(Stage2InteractionMode.Observe);
                        e.Use();
                    }
                    break;

                case KeyCode.Alpha2:
                    if (_stage2Controller != null)
                    {
                        _stage2Controller.SetMode(Stage2InteractionMode.Grab);
                        e.Use();
                    }
                    break;

                case KeyCode.Alpha3:
                    if (_stage2Controller != null)
                    {
                        _stage2Controller.SetMode(Stage2InteractionMode.Stroke);
                        e.Use();
                    }
                    break;

                case KeyCode.Alpha4:
                    if (_stage2Controller != null)
                    {
                        _stage2Controller.SetMode(Stage2InteractionMode.HeadDrag);
                        e.Use();
                    }
                    break;
            }
        }

        private void DrawKpiPanel(bool isRepaint)
        {
            RuntimeKpiSnapshot kpi = _runner.LatestKpi;
            if (!_kpiInitialized || isRepaint)
            {
                RefreshKpiLabels(kpi, _runner.IsPaused, _runner.TimeScale, forceRebuild: !_kpiInitialized);
                _kpiInitialized = true;
            }

            GUILayout.BeginArea(_kpiRect, "Babinski Stage 1 KPI", GUI.skin.window);

            GUILayout.Label(_kpiFpsTimeContent);
            GUILayout.Label(_kpiPhysicsContent);
            GUILayout.Label(_kpiTopologyContent);

            if (_strandExpand != null)
            {
                string gpuState = _strandExpand.HasValidOutput ? "ACTIVE" : "NO COMPUTE";
                int baseCount = _strandExpand.BaseHairStrandCount;
                string baseSuffix = baseCount > 0 ? $" + {baseCount:N0} base" : string.Empty;
                GUILayout.Label(
                    $"GPU Strands: {_strandExpand.ActiveStrandCount:N0}{baseSuffix} x {_strandExpand.SegmentsPerStrand} ({gpuState}, reallocs:{_strandExpand.BufferReallocationCount})");
            }

            Color prevColor = GUI.color;
            bool lengthOk = math.isfinite(kpi.MaxLengthErrorRatio) && kpi.MaxLengthErrorRatio < 0.005f;
            GUI.color = lengthOk ? OkColor : ErrorColor;
            GUILayout.Label(_kpiStretchContent);
            GUI.color = prevColor;

            GUILayout.Label(_kpiPeriodContent);

            WindField wind = _runner.LastWindField;
            float windMag = math.length(wind.BaseVelocity);
            string gustLabel = _runner.IsGustActive ? " [GUST]" : string.Empty;
            GUILayout.Label($"Wind: {windMag:F1} m/s  Turb: {wind.TurbulenceAmplitude:F2} m/s{gustLabel}");

            GUI.color = kpi.IsAllFinite ? OkColor : NonFiniteColor;
            GUILayout.Label(kpi.IsAllFinite ? _kpiStateFiniteOkContent : _kpiStateNonFiniteContent);
            GUI.color = prevColor;

            GUIContent rigContent;
            if (_runner.CharacterRigBinding != null)
            {
                rigContent = _runner.CharacterRigBinding.IsScaleValid
                    ? _kpiRigHs2OkContent
                    : _kpiRigHs2BlockedContent;
            }
            else
            {
                rigContent = _kpiRigDummyContent;
            }

            GUILayout.Label(rigContent);

            if (_stage2Controller != null)
            {
                Stage2TelemetrySnapshot t = _stage2Controller.Telemetry;
                string modeName = Stage2InteractionController.GetModeDisplayName(t.Mode);
                if (t.Mode == Stage2InteractionMode.Grab)
                {
                    string grabDetail = t.AllGrabPinsSlipped
                        ? "SLIPPED!"
                        : (t.IsGrabHolding
                            ? $"HOLD {t.GrabHoldingCount}/{t.GrabSlotCount} ({t.PeakGrabTensionNewtons:F2}/{t.MaxGrabTensionNewtons:F1} N)"
                            : "Ready");
                    GUI.color = t.AllGrabPinsSlipped ? ErrorColor : (t.IsGrabHolding ? ActiveAmberColor : prevColor);
                    GUILayout.Label($"Mode: {modeName}  [{grabDetail}]");
                    GUI.color = prevColor;
                }
                else if (t.Mode == Stage2InteractionMode.HeadDrag)
                {
                    string clampTag = (t.HeadSpeedClamped || t.HeadAccelClamped) ? " CLAMP" : string.Empty;
                    GUILayout.Label($"Mode: {modeName}  |w|={t.HeadAngularSpeedDegPerSec:F0} deg/s{clampTag}");
                }
                else if (t.Mode == Stage2InteractionMode.Stroke)
                {
                    string strokeState = t.IsStrokeActive ? "ACTIVE" : "Ready";
                    GUILayout.Label($"Mode: {modeName}  r={t.StrokeRadiusMeters * 100.0f:F1}cm [{strokeState}]");
                }
                else
                {
                    GUILayout.Label($"Mode: {modeName}  [1/2/3/4]");
                }
            }

            GUILayout.Label(_kpiPlaybackContent);

            GUILayout.EndArea();
        }

        private void RefreshKpiLabels(in RuntimeKpiSnapshot kpi, bool isPaused, float timeScale, bool forceRebuild)
        {
            bool fpsFinite = math.isfinite(kpi.SmoothedFps);
            long fpsTenths = fpsFinite ? (long)math.round(math.clamp(kpi.SmoothedFps, -1.0e6f, 1.0e6f) * 10.0f) : 0L;

            double simTime = kpi.TotalSimulatedTime;
            bool timeFinite = !double.IsNaN(simTime) && !double.IsInfinity(simTime);
            long timeHundredths = 0L;
            if (timeFinite)
            {
                if (simTime < -1.0e9) simTime = -1.0e9;
                else if (simTime > 1.0e9) simTime = 1.0e9;
                timeHundredths = (long)System.Math.Round(simTime * 100.0);
            }

            if (forceRebuild ||
                fpsFinite != _lastFpsFinite ||
                fpsTenths != _lastFpsTenths ||
                timeFinite != _lastTimeFinite ||
                timeHundredths != _lastTimeHundredths)
            {
                _lastFpsFinite = fpsFinite;
                _lastFpsTenths = fpsTenths;
                _lastTimeFinite = timeFinite;
                _lastTimeHundredths = timeHundredths;

                _sb.Clear();
                _sb.Append("FPS: ");
                if (fpsFinite) AppendFixed(_sb, fpsTenths, 1);
                else _sb.Append("NaN");
                _sb.Append("   Time: ");
                if (timeFinite) AppendFixed(_sb, timeHundredths, 2);
                else _sb.Append("NaN");
                _sb.Append(" s");
                _kpiFpsTimeContent.text = _sb.ToString();
            }

            bool physFinite = math.isfinite(kpi.PhysicsStepMilliseconds);
            long physHundredths = physFinite ? (long)math.round(math.clamp(kpi.PhysicsStepMilliseconds, -1.0e6f, 1.0e6f) * 100.0f) : 0L;
            if (forceRebuild ||
                physFinite != _lastPhysFinite ||
                physHundredths != _lastPhysHundredths ||
                kpi.LastSubstepCount != _lastSubstepCount)
            {
                _lastPhysFinite = physFinite;
                _lastPhysHundredths = physHundredths;
                _lastSubstepCount = kpi.LastSubstepCount;

                _sb.Clear();
                _sb.Append("Physics: ");
                if (physFinite) AppendFixed(_sb, physHundredths, 2);
                else _sb.Append("NaN");
                _sb.Append(" ms (");
                _sb.Append(kpi.LastSubstepCount);
                _sb.Append(" substeps)");
                _kpiPhysicsContent.text = _sb.ToString();
            }

            if (forceRebuild || kpi.RodCount != _lastRodCount || kpi.SegmentsPerRod != _lastSegmentsPerRod)
            {
                _lastRodCount = kpi.RodCount;
                _lastSegmentsPerRod = kpi.SegmentsPerRod;

                _sb.Clear();
                _sb.Append("Guides: ");
                _sb.Append(kpi.RodCount);
                _sb.Append(" rods x ");
                _sb.Append(kpi.SegmentsPerRod);
                _sb.Append(" segs");
                _kpiTopologyContent.text = _sb.ToString();
            }

            bool stretchFinite = math.isfinite(kpi.MaxLengthErrorRatio);
            long stretchThousandthsPct = stretchFinite
                ? (long)math.round(math.clamp(kpi.MaxLengthErrorRatio * 100.0f, -1.0e6f, 1.0e6f) * 1000.0f)
                : 0L;
            if (forceRebuild ||
                stretchFinite != _lastStretchFinite ||
                stretchThousandthsPct != _lastStretchThousandthsPct)
            {
                _lastStretchFinite = stretchFinite;
                _lastStretchThousandthsPct = stretchThousandthsPct;

                _sb.Clear();
                _sb.Append("Stretch Error: ");
                if (stretchFinite) AppendFixed(_sb, stretchThousandthsPct, 3);
                else _sb.Append("NaN");
                _sb.Append("%  (target < 0.5%)");
                _kpiStretchContent.text = _sb.ToString();
            }

            bool periodFinite = math.isfinite(kpi.EstimatedNaturalPeriodSeconds);
            long periodMillis = periodFinite
                ? (long)math.round(math.clamp(kpi.EstimatedNaturalPeriodSeconds, -1.0e6f, 1.0e6f) * 1000.0f)
                : 0L;
            if (forceRebuild ||
                periodFinite != _lastPeriodFinite ||
                (periodFinite && periodMillis != _lastPeriodMillis))
            {
                _lastPeriodFinite = periodFinite;
                _lastPeriodMillis = periodMillis;

                if (!periodFinite)
                {
                    _kpiPeriodContent.text = PeriodSettlingText;
                }
                else
                {
                    _sb.Clear();
                    _sb.Append("Est. Period T1: ");
                    AppendFixed(_sb, periodMillis, 3);
                    _sb.Append(" s");
                    _kpiPeriodContent.text = _sb.ToString();
                }
            }

            int timeScaleHundredths = math.isfinite(timeScale)
                ? (int)math.round(math.clamp(timeScale, 0.0f, 100.0f) * 100.0f)
                : 100;
            if (forceRebuild ||
                isPaused != _lastIsPaused ||
                (!isPaused && timeScaleHundredths != _lastTimeScaleHundredths))
            {
                _lastIsPaused = isPaused;
                _lastTimeScaleHundredths = timeScaleHundredths;

                if (isPaused)
                {
                    _kpiPlaybackContent.text = PlaybackPausedText;
                }
                else
                {
                    _sb.Clear();
                    _sb.Append("Playback: PLAY ");
                    AppendTrimmedTwoDecimals(_sb, timeScaleHundredths);
                    _sb.Append("x  [Space/N/R/B/K/H]");
                    _kpiPlaybackContent.text = _sb.ToString();
                }
            }
        }

        private void DrawControlPanel(bool isRepaint)
        {
            GUIStyle richLabel = GetRichLabelStyle();

            GUILayout.BeginArea(_controlRect, "Babinski Stage 1+2 Studio", GUI.skin.window);
            _scrollPos = GUILayout.BeginScrollView(_scrollPos);

            DrawInteractionModeSection(richLabel, isRepaint);
            GUILayout.Space(8.0f);

            DrawPlaybackSection(richLabel, isRepaint);
            GUILayout.Space(8.0f);

            DrawPhysicsSlidersSection(richLabel, isRepaint);
            GUILayout.Space(8.0f);

            DrawAppearanceAndPresetsSection(richLabel);
            GUILayout.Space(8.0f);

            DrawWindEnvironmentSection(richLabel, isRepaint);
            GUILayout.Space(8.0f);

            DrawMotionPresetSection(richLabel, isRepaint);
            GUILayout.Space(8.0f);

            DrawVisualizationSection(richLabel);
            GUILayout.Space(8.0f);

            DrawCameraSection(richLabel);

            GUILayout.Space(6.0f);
            if (GUILayout.Button("Hide Studio Panel (H)"))
            {
                _showControls = false;
            }

            GUILayout.EndScrollView();
            GUILayout.EndArea();
        }

        private void DrawInteractionModeSection(GUIStyle richLabel, bool isRepaint)
        {
            if (_stage2Controller == null)
            {
                return;
            }

            GUILayout.Label("<b>0. Stage 2 Interaction Mode (LMB / RMB Orbit)</b>", richLabel);
            Stage2InteractionMode currentMode = _stage2Controller.Mode;

            GUILayout.BeginHorizontal();
            for (int i = 0; i < InteractionModes.Length; i++)
            {
                Stage2InteractionMode m = InteractionModes[i];
                Color prev = GUI.color;
                if (m == currentMode)
                {
                    GUI.color = m == Stage2InteractionMode.Observe ? SelectedSlowMoColor : ActiveAmberColor;
                }

                if (GUILayout.Button(InteractionModeButtonLabels[i]))
                {
                    _stage2Controller.SetMode(m);
                }

                GUI.color = prev;
            }

            GUILayout.EndHorizontal();

            Stage2TelemetrySnapshot t = _stage2Controller.Telemetry;
            if (currentMode == Stage2InteractionMode.Grab)
            {
                _stage2Controller.GrabMaxTensionNewtons = DrawLabeledSlider(
                    SliderSlotGrabSlipTension,
                    "Slip Tension",
                    _stage2Controller.GrabMaxTensionNewtons,
                    0.3f,
                    5.0f,
                    2,
                    " N",
                    isRepaint);
                float pinCount = DrawLabeledSlider(
                    SliderSlotGrabPinchRods,
                    "Pinch Rods",
                    _stage2Controller.GrabClusterPinCount,
                    1.0f,
                    Stage2Input.MaxGrabPins,
                    0,
                    "",
                    isRepaint);
                _stage2Controller.GrabClusterPinCount = (int)math.round(pinCount);
                _stage2Controller.GrabCompliance = DrawLabeledSlider(
                    SliderSlotGrabCompliance,
                    "Grab Softness",
                    _stage2Controller.GrabCompliance,
                    0.0005f,
                    0.02f,
                    4,
                    "",
                    isRepaint);

                Color prev = GUI.color;
                if (t.AllGrabPinsSlipped)
                {
                    GUI.color = ErrorColor;
                    GUILayout.Label($"Status: SLIPPED (Peak {t.PeakGrabTensionNewtons:F2} N) - Release LMB to re-grab");
                }
                else if (t.IsGrabHolding)
                {
                    GUI.color = SelectedPresetColor;
                    GUILayout.Label($"Status: HOLDING {t.GrabHoldingCount}/{t.GrabSlotCount} rods  Tension: {t.PeakGrabTensionNewtons:F2} / {t.MaxGrabTensionNewtons:F2} N");
                }
                else
                {
                    GUILayout.Label("Status: LMB drag on ponytail to grab & pull");
                }

                GUI.color = prev;
            }
            else if (currentMode == Stage2InteractionMode.Stroke)
            {
                GUILayout.BeginHorizontal();
                Color prev = GUI.color;
                if (_stage2Controller.StrokeSizePreset == StrokeSphereSizePreset.Finger) GUI.color = SelectedPresetColor;
                if (GUILayout.Button("指 / Finger (2.2cm)"))
                {
                    _stage2Controller.SetStrokeSizePreset(StrokeSphereSizePreset.Finger);
                }

                GUI.color = prev;
                if (_stage2Controller.StrokeSizePreset == StrokeSphereSizePreset.Palm) GUI.color = SelectedPresetColor;
                if (GUILayout.Button("手のひら / Palm (5.5cm)"))
                {
                    _stage2Controller.SetStrokeSizePreset(StrokeSphereSizePreset.Palm);
                }

                GUI.color = prev;
                GUILayout.EndHorizontal();

                _stage2Controller.StrokeRadiusMeters = DrawLabeledSlider(
                    SliderSlotStrokeRadius,
                    "Sphere Radius",
                    _stage2Controller.StrokeRadiusMeters * 100.0f,
                    1.5f,
                    9.0f,
                    1,
                    " cm",
                    isRepaint) * 0.01f;
                _stage2Controller.StrokeFriction = DrawLabeledSlider(
                    SliderSlotStrokeFriction,
                    "Hand Friction",
                    _stage2Controller.StrokeFriction,
                    0.0f,
                    0.85f,
                    2,
                    "",
                    isRepaint);
                _stage2Controller.StrokeDepthOffsetMeters = DrawLabeledSlider(
                    SliderSlotStrokePlaneDepth,
                    "Plane Depth",
                    _stage2Controller.StrokeDepthOffsetMeters * 100.0f,
                    -25.0f,
                    25.0f,
                    0,
                    " cm",
                    isRepaint) * 0.01f;
                GUILayout.Label("LMB drag: push/part/carry over shoulder (Shift+Wheel: depth)");
            }
            else if (currentMode == Stage2InteractionMode.HeadDrag)
            {
                GUILayout.BeginHorizontal();
                Color prev = GUI.color;
                if (_stage2Controller.HeadDragControl == HeadDragControlMode.RotateYawPitch) GUI.color = SelectedPresetColor;
                if (GUILayout.Button("Yaw / Pitch"))
                {
                    _stage2Controller.HeadDragControl = HeadDragControlMode.RotateYawPitch;
                }

                GUI.color = prev;
                if (_stage2Controller.HeadDragControl == HeadDragControlMode.BobAndTilt) GUI.color = SelectedPresetColor;
                if (GUILayout.Button("Bob / Tilt"))
                {
                    _stage2Controller.HeadDragControl = HeadDragControlMode.BobAndTilt;
                }

                GUI.color = prev;
                if (GUILayout.Button("Center", GUILayout.Width(64.0f)))
                {
                    _stage2Controller.CenterHeadDrag(immediate: false);
                }

                GUILayout.EndHorizontal();

                _stage2Controller.HeadAutoReturnOnRelease = GUILayout.Toggle(
                    _stage2Controller.HeadAutoReturnOnRelease,
                    "Auto-Return to Neutral on Release");
                _stage2Controller.HeadMaxAngularSpeedDegPerSec = DrawLabeledSlider(
                    SliderSlotHeadMaxAngularSpeed,
                    "Max Ang Speed",
                    _stage2Controller.HeadMaxAngularSpeedDegPerSec,
                    180.0f,
                    720.0f,
                    0,
                    " deg/s",
                    isRepaint);
                _stage2Controller.HeadMaxAngularAccelDegPerSecSq = DrawLabeledSlider(
                    SliderSlotHeadMaxAngularAccel,
                    "Max Ang Accel",
                    _stage2Controller.HeadMaxAngularAccelDegPerSecSq,
                    1200.0f,
                    7500.0f,
                    0,
                    " deg/s2",
                    isRepaint);

                string clampNote = (t.HeadSpeedClamped || t.HeadAccelClamped) ? " [CLAMPED]" : string.Empty;
                GUILayout.Label(
                    $"Head: Y={t.HeadAnglesDeg.y:F0} P={t.HeadAnglesDeg.x:F0} R={t.HeadAnglesDeg.z:F0} deg  |w|={t.HeadAngularSpeedDegPerSec:F0}{clampNote}");
                GUILayout.Label("Exclusive with LookAt IK & Motion Presets (Shift+Drag: Bob/Tilt)");
            }
            else
            {
                GUILayout.Label("Observe: LMB/RMB orbit camera, LookAt IK & presets active");
            }
        }

        private void DrawPlaybackSection(GUIStyle richLabel, bool isRepaint)
        {
            GUILayout.Label("<b>1. Playback Control</b>", richLabel);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(_runner.IsPaused ? "Resume (Space)" : "Pause (Space)"))
            {
                _runner.IsPaused = !_runner.IsPaused;
            }

            if (GUILayout.Button("Reset (R)", _resetButtonOptions))
            {
                _runner.ResetSimulation();
                if (_visualizer != null)
                {
                    _visualizer.ClearTrailHistory();
                }
            }

            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Step +1 Frame (N)"))
            {
                _runner.RequestSingleFrameStep();
            }

            if (GUILayout.Button("Step +1 Substep"))
            {
                _runner.RequestSingleSubstep();
            }

            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            for (int i = 0; i < SlowMoPresets.Length; i++)
            {
                float scale = SlowMoPresets[i];
                bool selected = !_runner.IsPaused && math.abs(_runner.TimeScale - scale) < 0.01f;
                Color prev = GUI.color;
                if (selected)
                {
                    GUI.color = SelectedSlowMoColor;
                }

                if (GUILayout.Button(SlowMoPresetLabels[i]))
                {
                    _runner.TimeScale = scale;
                    _runner.IsPaused = false;
                }

                GUI.color = prev;
            }

            GUILayout.EndHorizontal();

            _runner.TimeScale = DrawLabeledSlider(
                SliderSlotTimeScale,
                "Time Scale",
                _runner.TimeScale,
                0.05f,
                1.0f,
                2,
                "x",
                isRepaint);
        }

        private void DrawPhysicsSlidersSection(GUIStyle richLabel, bool isRepaint)
        {
            GUILayout.Label("<b>2. Hair Physics Sliders (5 Core)</b>", richLabel);

            // 1. 長さ（0.25 - 0.55 m: 設計の結び目〜毛先長レンジに揃え、l と M_total を比例更新）
            _runner.LengthMeters = DrawLabeledSlider(
                SliderSlotLength,
                "Length",
                _runner.LengthMeters,
                PonytailSimulationRunner.MinLengthMeters,
                PonytailSimulationRunner.MaxLengthMeters,
                2,
                " m",
                isRepaint);

            // 2. 毛量（2,000 - 12,000 本: GPU バッファ再確保ゼロで activeStrandCount 切替）
            if (_strandExpand != null)
            {
                float nextStrands = DrawLabeledSlider(
                    SliderSlotVolume,
                    "Volume",
                    _strandExpand.ActiveStrandCount,
                    StrandExpandController.MinActiveStrands,
                    _strandExpand.MaxStrandCount,
                    0,
                    " str",
                    isRepaint);
                int quantized = (int)(math.round(nextStrands / 100.0f) * 100.0f);
                _strandExpand.ActiveStrandCount = math.clamp(
                    quantized,
                    StrandExpandController.MinActiveStrands,
                    _strandExpand.MaxStrandCount);
            }

            // 3. 硬さ（0.2x - 3.0x）
            _runner.StiffnessScale = DrawLabeledSlider(
                SliderSlotStiffness,
                "Stiffness",
                _runner.StiffnessScale,
                0.2f,
                3.0f,
                2,
                "x",
                isRepaint);

            // 4. 湿り気（0.0 - 1.0: 物理コア + Compute クランピング + シェーダ艶を同時連動）
            float nextWetness = DrawLabeledSlider(
                SliderSlotWetness,
                "Wetness",
                _runner.Wetness,
                0.0f,
                1.0f,
                2,
                "",
                isRepaint);
            if (math.abs(nextWetness - _runner.Wetness) > 1e-4f)
            {
                _runner.Wetness = nextWetness;
                if (_strandExpand != null)
                {
                    _strandExpand.Wetness = nextWetness;
                }

                if (_hairRenderer != null)
                {
                    _hairRenderer.Wetness = nextWetness;
                }
            }

            // 5. 結び目位置（ハイポニー〜ローポニー）
            if (_runner.MotionDriver != null || _runner.IsUsingCharacterRig)
            {
                _runner.TieElevationDegrees = DrawLabeledSlider(
                    SliderSlotTieHeight,
                    "Tie Height",
                    _runner.TieElevationDegrees,
                    -25.0f,
                    50.0f,
                    0,
                    " deg",
                    isRepaint);
            }

            // 6. ガイドロッド品質プリセット（PC 性能に応じた本数可変切替・束全体物理量保存）
            GUILayout.Space(2.0f);
            GUILayout.Label("Guide Rods (Quality):", richLabel);
            GUILayout.BeginHorizontal();
            int currentRodCount = _runner.RodCount;
            int[] rodPresets = GuideRodQualityPresetUtility.StandardRodCounts;
            for (int i = 0; i < rodPresets.Length; i++)
            {
                int count = rodPresets[i];
                Color prev = GUI.color;
                if (currentRodCount == count)
                {
                    GUI.color = SelectedPresetColor;
                }

                if (GUILayout.Button(GuideRodQualityLabels[i]))
                {
                    _runner.RodCount = count;
                    if (_visualizer != null)
                    {
                        _visualizer.ClearTrailHistory();
                    }
                }

                GUI.color = prev;
            }

            GUILayout.EndHorizontal();
        }

        private void DrawAppearanceAndPresetsSection(GUIStyle richLabel)
        {
            GUILayout.Label("<b>2.5 Hair Color & Studio Presets</b>", richLabel);

            var rig = _runner != null ? _runner.CharacterRigBinding : null;
            bool hasModelMatch = rig != null && rig.HasMatchedCharacterHairAppearance;
            if (!_hairPaletteSelectionInitialized)
            {
                _hairPaletteSelectionInitialized = true;
                if (hasModelMatch)
                {
                    _selectedHairPaletteIndex = -1;
                }
            }

            if (_hairRenderer != null || _hairTieRenderer != null)
            {
                if (hasModelMatch)
                {
                    Color prevMatch = GUI.color;
                    if (_selectedHairPaletteIndex == -1)
                    {
                        GUI.color = SelectedPresetColor;
                    }

                    if (GUILayout.Button("Match Model"))
                    {
                        _selectedHairPaletteIndex = -1;
                        StudioPresetBridge.ApplyHairAppearance(rig.MatchedCharacterHairAppearance, _hairRenderer, _hairTieRenderer);
                        SyncCharacterScalpColorWithRefresh(Color.white, restoreOriginal: true);
                        _presetStatusMessage = $"Color: Match Model ({rig.MatchedHairSourceMaterialName})";
                    }

                    GUI.color = prevMatch;
                }

                var palettes = StudioPresetBridge.BuiltInHairPalettes;
                int cols = 3;
                for (int rowStart = 0; rowStart < palettes.Length; rowStart += cols)
                {
                    GUILayout.BeginHorizontal();
                    for (int c = 0; c < cols && (rowStart + c) < palettes.Length; c++)
                    {
                        int idx = rowStart + c;
                        Color prev = GUI.color;
                        if (idx == _selectedHairPaletteIndex)
                        {
                            GUI.color = SelectedPresetColor;
                        }

                        if (GUILayout.Button(palettes[idx].DisplayName))
                        {
                            _selectedHairPaletteIndex = idx;
                            StudioPresetBridge.ApplyHairAppearance(palettes[idx].Appearance, _hairRenderer, _hairTieRenderer);
                            if (_hairRenderer != null)
                            {
                                SyncCharacterScalpColorWithRefresh(_hairRenderer.BaseColor, restoreOriginal: false);
                            }

                            _presetStatusMessage = $"Color: {palettes[idx].DisplayName}";
                        }

                        GUI.color = prev;
                    }

                    GUILayout.EndHorizontal();
                }
            }

            GUILayout.Space(3.0f);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Preset: Default"))
            {
                StudioPreset def = StudioPreset.Default;
                StudioPresetBridge.ApplyPreset(def, _runner, _strandExpand, _hairRenderer, _baseHairController, _hairTieRenderer);
                _selectedHairPaletteIndex = 0;
                if (_hairRenderer != null)
                {
                    SyncCharacterScalpColorWithRefresh(_hairRenderer.BaseColor, restoreOriginal: false);
                }

                _presetStatusMessage = "Applied: Default";
            }

            if (GUILayout.Button("Preset: HS2 Shoulder"))
            {
                StudioPreset tuned = StudioPreset.Hs2ShoulderTuned;
                StudioPresetBridge.ApplyPreset(tuned, _runner, _strandExpand, _hairRenderer, _baseHairController, _hairTieRenderer);
                _selectedHairPaletteIndex = -2;
                if (_hairRenderer != null)
                {
                    SyncCharacterScalpColorWithRefresh(_hairRenderer.BaseColor, restoreOriginal: false);
                }

                _presetStatusMessage = "Applied: HS2 Shoulder";
            }

            GUILayout.EndHorizontal();

            if (!_presetListLoaded)
            {
                _presetListLoaded = true;
                _savedPresetNames = StudioPresetBridge.ListPresetNames(StudioPresetBridge.DefaultPresetDirectory);
            }

            GUILayout.BeginHorizontal();
            _presetNameInput = GUILayout.TextField(_presetNameInput ?? "Custom", 48);
            if (GUILayout.Button("Save JSON", GUILayout.Width(76.0f)))
            {
                StudioPreset current = StudioPresetBridge.CaptureCurrentPreset(
                    _presetNameInput,
                    _runner,
                    _strandExpand,
                    _hairRenderer,
                    _baseHairController,
                    _hairTieRenderer);
                StudioPresetBridge.SavePresetToDirectory(
                    StudioPresetBridge.DefaultPresetDirectory,
                    _presetNameInput,
                    current,
                    out _,
                    out _presetStatusMessage);
                _savedPresetNames = StudioPresetBridge.ListPresetNames(StudioPresetBridge.DefaultPresetDirectory);
            }

            if (GUILayout.Button("Refresh", GUILayout.Width(58.0f)))
            {
                _savedPresetNames = StudioPresetBridge.ListPresetNames(StudioPresetBridge.DefaultPresetDirectory);
                _presetStatusMessage = $"{_savedPresetNames.Length} preset(s)";
            }

            GUILayout.EndHorizontal();

            if (_savedPresetNames != null && _savedPresetNames.Length > 0)
            {
                int displayCount = math.min(_savedPresetNames.Length, 4);
                for (int i = 0; i < displayCount; i++)
                {
                    string presetName = _savedPresetNames[i];
                    if (GUILayout.Button($"Load: {presetName}"))
                    {
                        if (StudioPresetBridge.LoadPresetFromDirectory(
                                StudioPresetBridge.DefaultPresetDirectory,
                                presetName,
                                out StudioPreset loaded,
                                out _presetStatusMessage))
                        {
                            StudioPresetBridge.ApplyPreset(loaded, _runner, _strandExpand, _hairRenderer, _baseHairController, _hairTieRenderer);
                            _selectedHairPaletteIndex = -2;
                            if (_hairRenderer != null)
                            {
                                SyncCharacterScalpColorWithRefresh(_hairRenderer.BaseColor, restoreOriginal: false);
                            }

                            _presetNameInput = loaded.PresetName;
                        }
                    }
                }
            }

            if (!string.IsNullOrEmpty(_presetStatusMessage))
            {
                GUILayout.Label(_presetStatusMessage);
            }
        }

        private void SyncCharacterScalpColorWithRefresh(Color babinskiBaseSrgb, bool restoreOriginal)
        {
            var rig = _runner != null ? _runner.CharacterRigBinding : null;
            if (rig == null || !rig.HasResolvedBones)
            {
                return;
            }

            bool wasSilhouette = _hairRenderer != null && _hairRenderer.SilhouetteMode;
            if (wasSilhouette)
            {
                _hairRenderer.SetCharacterRenderersForSilhouette(null);
            }

            if (restoreOriginal)
            {
                rig.RestoreOriginalScalpSubmeshHairColor();
            }
            else
            {
                rig.SyncScalpSubmeshHairColor(babinskiBaseSrgb);
            }

            if (wasSilhouette && _hairRenderer != null)
            {
                _hairRenderer.SetCharacterRenderersForSilhouette(rig.BodyRenderers);
            }
        }

        private void DrawWindEnvironmentSection(GUIStyle richLabel, bool isRepaint)
        {
            GUILayout.Label("<b>3. Environment (WindField)</b>", richLabel);

            _runner.WindAzimuthDegrees = DrawLabeledSlider(
                SliderSlotWindDir,
                "Wind Dir",
                _runner.WindAzimuthDegrees,
                -180.0f,
                180.0f,
                0,
                " deg",
                isRepaint);
            _runner.WindSpeedMetersPerSec = DrawLabeledSlider(
                SliderSlotWindSpeed,
                "Wind Speed",
                _runner.WindSpeedMetersPerSec,
                0.0f,
                12.0f,
                1,
                " m/s",
                isRepaint);
            _runner.WindTurbulenceAmplitude = DrawLabeledSlider(
                SliderSlotTurbulence,
                "Gust / Turb",
                _runner.WindTurbulenceAmplitude,
                0.0f,
                4.0f,
                2,
                " m/s",
                isRepaint);
            _runner.WindTurbulenceFrequency = DrawLabeledSlider(
                SliderSlotTurbFreq,
                "Turb Freq",
                _runner.WindTurbulenceFrequency,
                0.2f,
                4.0f,
                2,
                " Hz",
                isRepaint);

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Trigger Gust Pulse"))
            {
                _runner.TriggerWindGust(4.5f, 0.90f);
            }

            if (GUILayout.Button("Calm Wind", _calmWindButtonOptions))
            {
                _runner.ClearWind();
            }

            GUILayout.EndHorizontal();
        }

        private void DrawMotionPresetSection(GUIStyle richLabel, bool isRepaint)
        {
            if (_runner.MotionDriver == null && !_runner.IsUsingCharacterRig)
            {
                return;
            }

            GUILayout.Label("<b>4. Standard Motion & LookAt IK</b>", richLabel);

            if (_runner.LookAtIkController != null)
            {
                bool prevLookAt = _runner.LookAtIkController.LookAtEnabled;
                bool suppressed = _runner.LookAtIkController.ExternalSuppression;
                string lookAtLabel = suppressed
                    ? "Mouse LookAt IK (Suppressed by Head Drag)"
                    : "Mouse LookAt IK (Eye -> Head -> Neck)";
                bool nextLookAt = GUILayout.Toggle(prevLookAt, lookAtLabel);
                if (nextLookAt != prevLookAt)
                {
                    _runner.LookAtIkController.LookAtEnabled = nextLookAt;
                    if (nextLookAt && _stage2Controller != null && _stage2Controller.Mode == Stage2InteractionMode.HeadDrag)
                    {
                        _stage2Controller.SetMode(Stage2InteractionMode.Observe);
                    }
                }
            }

            MotionPreset active = _runner.ActiveMotionPreset;
            for (int i = 0; i < MotionPresets.Length; i++)
            {
                MotionPreset preset = MotionPresets[i];
                Color prev = GUI.color;
                if (preset == active)
                {
                    GUI.color = SelectedPresetColor;
                }

                if (GUILayout.Button(MotionPresetLabels[i]))
                {
                    _runner.SelectMotionPreset(preset, resetSimulation: true);
                    if (_visualizer != null)
                    {
                        _visualizer.ClearTrailHistory();
                    }
                }

                GUI.color = prev;
            }

            GUILayout.Space(4.0f);
            GUILayout.Label("<i>Shoulder / Body Collision Tuning</i>", richLabel);
            _runner.BodyStaticFriction = DrawLabeledSlider(
                SliderSlotBodyStaticFriction,
                "Static mu_s",
                _runner.BodyStaticFriction,
                0.0f,
                1.0f,
                2,
                "",
                isRepaint);
            _runner.BodyDynamicFriction = DrawLabeledSlider(
                SliderSlotBodyDynamicFriction,
                "Dynamic mu_d",
                _runner.BodyDynamicFriction,
                0.0f,
                _runner.BodyStaticFriction,
                2,
                "",
                isRepaint);
            _runner.BodySmoothMinK = DrawLabeledSlider(
                SliderSlotBodySmoothMinK,
                "Smooth-Min k",
                _runner.BodySmoothMinK,
                0.0f,
                0.06f,
                3,
                " m",
                isRepaint);
            _runner.EnableSegmentMidpointSdfProjection = GUILayout.Toggle(
                _runner.EnableSegmentMidpointSdfProjection,
                "Segment Midpoint Anti-Clip");
        }

        private void DrawVisualizationSection(GUIStyle richLabel)
        {
            GUILayout.Label("<b>5. Verification & Visualization</b>", richLabel);

            if (_hairRenderer != null)
            {
                _hairRenderer.RenderEnabled = GUILayout.Toggle(_hairRenderer.RenderEnabled, "Hair Strands (URP Ribbon)");
                _hairRenderer.UseIndirectDraw = GUILayout.Toggle(_hairRenderer.UseIndirectDraw, "Use Indirect Draw (RenderPrimitivesIndirect)");
            }

            if (_baseHairController != null)
            {
                _baseHairController.EnableBaseHair = GUILayout.Toggle(_baseHairController.EnableBaseHair, "Scalp Base Hair (Unified Ribbon)");
                _baseHairController.EnableFrontBangs = GUILayout.Toggle(_baseHairController.EnableFrontBangs, "Front Bangs & Side Locks");
            }

            if (_hairTieRenderer != null)
            {
                _hairTieRenderer.RenderEnabled = GUILayout.Toggle(_hairTieRenderer.RenderEnabled, "Procedural Hair Tie (Torus)");
            }

            if (_dummyBodyRenderer != null)
            {
                _dummyBodyRenderer.RenderEnabled = GUILayout.Toggle(_dummyBodyRenderer.RenderEnabled, "Dummy Mannequin Body");
            }

            if (_visualizer != null)
            {
                _visualizer.ShowGuideRods = GUILayout.Toggle(_visualizer.ShowGuideRods, "Guide Rods (Lines)");
                _visualizer.ShowMaterialFrames = GUILayout.Toggle(_visualizer.ShowMaterialFrames, "Material Frames (Twist d1/d2)");
                _visualizer.ShowBodySdf = GUILayout.Toggle(_visualizer.ShowBodySdf, "SDF Body Wireframe");
                _visualizer.ShowTipTrails = GUILayout.Toggle(_visualizer.ShowTipTrails, "Tip Trails");
                _visualizer.ShowTieFrame = GUILayout.Toggle(_visualizer.ShowTieFrame, "TieFrame Axes");
                _visualizer.ShowStage2Gizmos = GUILayout.Toggle(_visualizer.ShowStage2Gizmos, "Stage 2 Interaction Guides");
            }

            _runner.EnableBodySdfCollision = GUILayout.Toggle(_runner.EnableBodySdfCollision, "Enable Body Smooth-Min SDF Collision");

            bool prevSil = GetUnifiedSilhouetteMode();
            bool nextSil = GUILayout.Toggle(prevSil, "B/W Silhouette Mode (B)");
            if (nextSil != prevSil)
            {
                SetUnifiedSilhouetteMode(nextSil);
            }

            _showKpiHud = GUILayout.Toggle(_showKpiHud, "Realtime KPI HUD (K)");
        }

        private void DrawCameraSection(GUIStyle richLabel)
        {
            if (_orbitCamera == null)
            {
                return;
            }

            GUILayout.Label("<b>6. Free Orbit Camera (Drag / Wheel)</b>", richLabel);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Back")) _orbitCamera.SetPresetView(CameraViewPreset.Back);
            if (GUILayout.Button("Side")) _orbitCamera.SetPresetView(CameraViewPreset.Side);
            if (GUILayout.Button("3/4")) _orbitCamera.SetPresetView(CameraViewPreset.ThreeQuarter);
            if (GUILayout.Button("Front")) _orbitCamera.SetPresetView(CameraViewPreset.Front);
            if (GUILayout.Button("Top")) _orbitCamera.SetPresetView(CameraViewPreset.Top);
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            _orbitCamera.FollowTiePosition = GUILayout.Toggle(_orbitCamera.FollowTiePosition, "Follow Tie");
            _orbitCamera.AllowLeftDragOrbit = GUILayout.Toggle(_orbitCamera.AllowLeftDragOrbit, "LMB Orbit");
            if (GUILayout.Button("Reset Cam", _resetButtonOptions))
            {
                _orbitCamera.ResetCamera();
            }

            GUILayout.EndHorizontal();
        }

        private bool GetUnifiedSilhouetteMode()
        {
            if (_hairRenderer != null)
            {
                return _hairRenderer.SilhouetteMode;
            }

            return _visualizer != null && _visualizer.WhiteBackgroundSilhouette;
        }

        private void SetUnifiedSilhouetteMode(bool enabled)
        {
            if (_hairRenderer != null)
            {
                _hairRenderer.SilhouetteMode = enabled;
            }
            else
            {
                BabinskiHairRenderer.SetGlobalSilhouetteFlag(enabled);
            }

            if (_visualizer != null)
            {
                _visualizer.WhiteBackgroundSilhouette = enabled;
            }
        }

        private float DrawLabeledSlider(
            int slotIndex,
            string label,
            float value,
            float min,
            float max,
            int decimals,
            string unit,
            bool isRepaint)
        {
            ref SliderLabelCache cache = ref _sliderCaches[slotIndex];
            bool finite = math.isfinite(value);
            float scale = decimals == 0 ? 1.0f : (decimals == 1 ? 10.0f : (decimals == 2 ? 100.0f : (decimals == 3 ? 1000.0f : 10000.0f)));
            long quantized = finite ? (long)math.round(math.clamp(value, -1.0e6f, 1.0e6f) * scale) : 0L;

            if (!cache.Initialized || (isRepaint && (cache.LastFinite != finite || cache.LastQuantized != quantized)))
            {
                cache.Initialized = true;
                cache.LastFinite = finite;
                cache.LastQuantized = quantized;

                _sb.Clear();
                _sb.Append(label);
                _sb.Append(": ");
                if (finite) AppendFixed(_sb, quantized, decimals);
                else _sb.Append("NaN");
                _sb.Append(unit);
                cache.Content.text = _sb.ToString();
            }

            GUILayout.BeginHorizontal();
            GUILayout.Label(cache.Content, _sliderLabelOptions);
            float next = GUILayout.HorizontalSlider(value, min, max);
            GUILayout.EndHorizontal();
            return next;
        }

        private GUIStyle GetRichLabelStyle()
        {
            GUISkin skin = GUI.skin;
            if (_richLabelStyle == null || _cachedSkin != skin)
            {
                _cachedSkin = skin;
                _richLabelStyle = new GUIStyle(skin.label)
                {
                    richText = true
                };
            }

            return _richLabelStyle;
        }

        private static void AppendFixed(StringBuilder sb, long scaledValue, int decimals)
        {
            if (scaledValue < 0L)
            {
                sb.Append('-');
                scaledValue = -scaledValue;
            }

            if (decimals <= 0)
            {
                sb.Append(scaledValue);
                return;
            }

            long divisor = 1L;
            for (int i = 0; i < decimals; i++)
            {
                divisor *= 10L;
            }

            long whole = scaledValue / divisor;
            long frac = scaledValue % divisor;
            sb.Append(whole);
            sb.Append('.');

            long pad = divisor / 10L;
            while (pad > 1L && frac < pad)
            {
                sb.Append('0');
                pad /= 10L;
            }

            sb.Append(frac);
        }

        private static void AppendTrimmedTwoDecimals(StringBuilder sb, int hundredths)
        {
            if (hundredths < 0)
            {
                sb.Append('-');
                hundredths = -hundredths;
            }

            int whole = hundredths / 100;
            int frac = hundredths % 100;
            sb.Append(whole);

            if (frac == 0)
            {
                return;
            }

            sb.Append('.');
            if (frac % 10 == 0)
            {
                sb.Append(frac / 10);
            }
            else
            {
                if (frac < 10)
                {
                    sb.Append('0');
                }

                sb.Append(frac);
            }
        }
    }
}
