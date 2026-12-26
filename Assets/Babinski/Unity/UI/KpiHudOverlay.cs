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
        private static readonly float[] SlowMoPresets = { 1.0f, 0.5f, 0.25f, 0.1f };
        private static readonly string[] SlowMoLabels = { "1x", "0.5x", "0.25x", "0.1x" };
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
        private static readonly Color WarnColor = new Color(1.0f, 0.45f, 0.45f);
        private static readonly Color ErrorColor = new Color(1.0f, 0.35f, 0.35f);
        private static readonly Color ActiveBlueColor = new Color(0.65f, 0.9f, 1.0f);
        private static readonly Color ActiveGreenColor = new Color(0.65f, 1.0f, 0.75f);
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

        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private RodDebugVisualizer _visualizer;
        [SerializeField] private DebugOrbitCamera _orbitCamera;
        [SerializeField] private StrandExpandController _strandExpand;
        [SerializeField] private BabinskiHairRenderer _hairRenderer;
        [SerializeField] private ScalpBaseHairController _baseHairController;
        [SerializeField] private ProceduralHairTieRenderer _hairTieRenderer;
        [SerializeField] private Stage2InteractionController _stage2Controller;

        [SerializeField] private bool _showControls = true;
        [SerializeField] private bool _showKpiHud = true;

        private Rect _kpiRect = new Rect(12.0f, 12.0f, 315.0f, 272.0f);
        private Rect _controlRect = new Rect(0.0f, 12.0f, 348.0f, 740.0f);
        private Vector2 _scrollPos;
        private GUIStyle _cachedRichLabelStyle;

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
            Stage2InteractionController stage2Controller = null)
        {
            _runner = runner;
            _visualizer = visualizer;
            _orbitCamera = orbitCamera;
            _strandExpand = strandExpand;
            _hairRenderer = hairRenderer;
            if (baseHairController != null) _baseHairController = baseHairController;
            if (hairTieRenderer != null) _hairTieRenderer = hairTieRenderer;
            if (stage2Controller != null) _stage2Controller = stage2Controller;
        }

        /// <summary>
        /// 指定 IMGUI 座標（左上原点）が HUD パネル上にあるかを返す（カメラドラッグとの誤爆防止用）。
        /// </summary>
        public bool IsPointerOverHud(Vector2 guiMousePos)
        {
            if (_showKpiHud && _kpiRect.Contains(guiMousePos))
            {
                return true;
            }

            return _showControls && _controlRect.Contains(guiMousePos);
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
        }

        private void OnGUI()
        {
            if (_runner == null)
            {
                return;
            }

            EnsureStyles();
            HandleKeyboardShortcuts(Event.current);

            if (_showKpiHud)
            {
                DrawKpiPanel();
            }

            _controlRect.x = math.max(324.0f, Screen.width - _controlRect.width - 12.0f);
            _controlRect.height = math.min(760.0f, math.max(260.0f, Screen.height - 24.0f));

            if (_showControls)
            {
                DrawControlPanel();
            }
            else
            {
                Rect toggleRect = new Rect(Screen.width - 134.0f, 12.0f, 122.0f, 26.0f);
                if (GUI.Button(toggleRect, "Show Studio (H)"))
                {
                    _showControls = true;
                }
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

        private void DrawKpiPanel()
        {
            RuntimeKpiSnapshot kpi = _runner.LatestKpi;

            GUILayout.BeginArea(_kpiRect, "Babinski Stage 1 KPI", GUI.skin.window);

            GUILayout.Label($"FPS: {kpi.SmoothedFps:F1}   Time: {kpi.TotalSimulatedTime:F2} s");
            GUILayout.Label($"Physics: {kpi.PhysicsStepMilliseconds:F2} ms ({kpi.LastSubstepCount} substeps)");
            GUILayout.Label($"Guides: {kpi.RodCount} rods x {kpi.SegmentsPerRod} segs");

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
            GUI.color = lengthOk ? OkColor : WarnColor;
            GUILayout.Label($"Stretch Error: {kpi.MaxLengthErrorRatio * 100.0f:F3}%  (target < 0.5%)");
            GUI.color = prevColor;

            string periodText = math.isfinite(kpi.EstimatedNaturalPeriodSeconds)
                ? $"{kpi.EstimatedNaturalPeriodSeconds:F3} s"
                : "-- (settling / static)";
            GUILayout.Label($"Est. Period T1: {periodText}");

            WindField wind = _runner.LastWindField;
            float windMag = math.length(wind.BaseVelocity);
            string gustLabel = _runner.IsGustActive ? " [GUST]" : string.Empty;
            GUILayout.Label($"Wind: {windMag:F1} m/s  Turb: {wind.TurbulenceAmplitude:F2} m/s{gustLabel}");

            GUI.color = kpi.IsAllFinite ? OkColor : ErrorColor;
            GUILayout.Label(kpi.IsAllFinite ? "State: FINITE OK" : "State: NON-FINITE DETECTED!");
            GUI.color = prevColor;

            string rigLabel = _runner.IsUsingCharacterRig
                ? (_runner.CharacterRigBinding.IsScaleValid ? "HS2 Humanoid (SI OK)" : "HS2 Humanoid (SI BLOCKED)")
                : "Dummy Upper Body SDF";
            GUILayout.Label($"Rig: {rigLabel}");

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
                    GUI.color = t.AllGrabPinsSlipped ? WarnColor : (t.IsGrabHolding ? ActiveAmberColor : prevColor);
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

            string playState = _runner.IsPaused ? "PAUSED" : $"PLAY {_runner.TimeScale:0.##}x";
            GUILayout.Label($"Playback: {playState}  [Space/N/R/B/K/H]");

            GUILayout.EndArea();
        }

        private void DrawControlPanel()
        {
            GUILayout.BeginArea(_controlRect, "Babinski Stage 1+2 Studio", GUI.skin.window);
            _scrollPos = GUILayout.BeginScrollView(_scrollPos);

            DrawInteractionModeSection();
            GUILayout.Space(8.0f);

            DrawPlaybackSection();
            GUILayout.Space(8.0f);

            DrawPhysicsSlidersSection();
            GUILayout.Space(8.0f);

            DrawWindEnvironmentSection();
            GUILayout.Space(8.0f);

            DrawMotionPresetSection();
            GUILayout.Space(8.0f);

            DrawVisualizationSection();
            GUILayout.Space(8.0f);

            DrawCameraSection();

            GUILayout.Space(6.0f);
            if (GUILayout.Button("Hide Studio Panel (H)"))
            {
                _showControls = false;
            }

            GUILayout.EndScrollView();
            GUILayout.EndArea();
        }

        private void DrawInteractionModeSection()
        {
            if (_stage2Controller == null)
            {
                return;
            }

            GUILayout.Label("<b>0. Stage 2 Interaction Mode (LMB / RMB Orbit)</b>", _cachedRichLabelStyle);
            Stage2InteractionMode currentMode = _stage2Controller.Mode;

            GUILayout.BeginHorizontal();
            for (int i = 0; i < InteractionModes.Length; i++)
            {
                Stage2InteractionMode m = InteractionModes[i];
                Color prev = GUI.color;
                if (m == currentMode)
                {
                    GUI.color = m == Stage2InteractionMode.Observe ? ActiveBlueColor : ActiveAmberColor;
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
                    "Slip Tension",
                    _stage2Controller.GrabMaxTensionNewtons,
                    0.3f,
                    5.0f,
                    "F2",
                    " N");
                float pinCount = DrawLabeledSlider(
                    "Pinch Rods",
                    _stage2Controller.GrabClusterPinCount,
                    1.0f,
                    Stage2Input.MaxGrabPins,
                    "F0",
                    "");
                _stage2Controller.GrabClusterPinCount = (int)math.round(pinCount);
                _stage2Controller.GrabCompliance = DrawLabeledSlider(
                    "Grab Softness",
                    _stage2Controller.GrabCompliance,
                    0.0005f,
                    0.02f,
                    "F4",
                    "");

                Color prev = GUI.color;
                if (t.AllGrabPinsSlipped)
                {
                    GUI.color = WarnColor;
                    GUILayout.Label($"Status: SLIPPED (Peak {t.PeakGrabTensionNewtons:F2} N) - Release LMB to re-grab");
                }
                else if (t.IsGrabHolding)
                {
                    GUI.color = ActiveGreenColor;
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
                if (_stage2Controller.StrokeSizePreset == StrokeSphereSizePreset.Finger) GUI.color = ActiveGreenColor;
                if (GUILayout.Button("指 / Finger (2.2cm)"))
                {
                    _stage2Controller.SetStrokeSizePreset(StrokeSphereSizePreset.Finger);
                }

                GUI.color = prev;
                if (_stage2Controller.StrokeSizePreset == StrokeSphereSizePreset.Palm) GUI.color = ActiveGreenColor;
                if (GUILayout.Button("手のひら / Palm (5.5cm)"))
                {
                    _stage2Controller.SetStrokeSizePreset(StrokeSphereSizePreset.Palm);
                }

                GUI.color = prev;
                GUILayout.EndHorizontal();

                _stage2Controller.StrokeRadiusMeters = DrawLabeledSlider(
                    "Sphere Radius",
                    _stage2Controller.StrokeRadiusMeters * 100.0f,
                    1.5f,
                    9.0f,
                    "F1",
                    " cm") * 0.01f;
                _stage2Controller.StrokeFriction = DrawLabeledSlider(
                    "Hand Friction",
                    _stage2Controller.StrokeFriction,
                    0.0f,
                    0.85f,
                    "F2",
                    "");
                _stage2Controller.StrokeDepthOffsetMeters = DrawLabeledSlider(
                    "Plane Depth",
                    _stage2Controller.StrokeDepthOffsetMeters * 100.0f,
                    -25.0f,
                    25.0f,
                    "F0",
                    " cm") * 0.01f;
                GUILayout.Label("LMB drag: push/part/carry over shoulder (Shift+Wheel: depth)");
            }
            else if (currentMode == Stage2InteractionMode.HeadDrag)
            {
                GUILayout.BeginHorizontal();
                Color prev = GUI.color;
                if (_stage2Controller.HeadDragControl == HeadDragControlMode.RotateYawPitch) GUI.color = ActiveGreenColor;
                if (GUILayout.Button("Yaw / Pitch"))
                {
                    _stage2Controller.HeadDragControl = HeadDragControlMode.RotateYawPitch;
                }

                GUI.color = prev;
                if (_stage2Controller.HeadDragControl == HeadDragControlMode.BobAndTilt) GUI.color = ActiveGreenColor;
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
                    "Max Ang Speed",
                    _stage2Controller.HeadMaxAngularSpeedDegPerSec,
                    180.0f,
                    720.0f,
                    "F0",
                    " deg/s");
                _stage2Controller.HeadMaxAngularAccelDegPerSecSq = DrawLabeledSlider(
                    "Max Ang Accel",
                    _stage2Controller.HeadMaxAngularAccelDegPerSecSq,
                    1200.0f,
                    7500.0f,
                    "F0",
                    " deg/s2");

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

        private void DrawPlaybackSection()
        {
            GUILayout.Label("<b>1. Playback Control</b>", _cachedRichLabelStyle);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(_runner.IsPaused ? "Resume (Space)" : "Pause (Space)"))
            {
                _runner.IsPaused = !_runner.IsPaused;
            }

            if (GUILayout.Button("Reset (R)", GUILayout.Width(84.0f)))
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
                    GUI.color = ActiveBlueColor;
                }

                if (GUILayout.Button(SlowMoLabels[i]))
                {
                    _runner.TimeScale = scale;
                    _runner.IsPaused = false;
                }

                GUI.color = prev;
            }

            GUILayout.EndHorizontal();

            _runner.TimeScale = DrawLabeledSlider("Time Scale", _runner.TimeScale, 0.05f, 1.0f, "F2", "x");
        }

        private void DrawPhysicsSlidersSection()
        {
            GUILayout.Label("<b>2. Hair Physics Sliders (5 Core)</b>", _cachedRichLabelStyle);

            // 1. 長さ（0.20 - 0.65 m: l と M_total を比例更新）
            _runner.LengthMeters = DrawLabeledSlider("Length", _runner.LengthMeters, 0.20f, 0.65f, "F2", " m");

            // 2. 毛量（2,000 - 12,000 本: GPU バッファ再確保ゼロで activeStrandCount 切替）
            if (_strandExpand != null)
            {
                float nextStrands = DrawLabeledSlider(
                    "Volume",
                    _strandExpand.ActiveStrandCount,
                    StrandExpandController.MinActiveStrands,
                    _strandExpand.MaxStrandCount,
                    "F0",
                    " str");
                int quantized = (int)(math.round(nextStrands / 100.0f) * 100.0f);
                _strandExpand.ActiveStrandCount = math.clamp(
                    quantized,
                    StrandExpandController.MinActiveStrands,
                    _strandExpand.MaxStrandCount);
            }

            // 3. 硬さ（0.2x - 3.0x）
            _runner.StiffnessScale = DrawLabeledSlider("Stiffness", _runner.StiffnessScale, 0.2f, 3.0f, "F2", "x");

            // 4. 湿り気（0.0 - 1.0: 物理コア + Compute クランピング + シェーダ艶を同時連動）
            float nextWetness = DrawLabeledSlider("Wetness", _runner.Wetness, 0.0f, 1.0f, "F2", "");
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
                    "Tie Height",
                    _runner.TieElevationDegrees,
                    -25.0f,
                    50.0f,
                    "F0",
                    " deg");
            }
        }

        private void DrawWindEnvironmentSection()
        {
            GUILayout.Label("<b>3. Environment (WindField)</b>", _cachedRichLabelStyle);

            _runner.WindAzimuthDegrees = DrawLabeledSlider("Wind Dir", _runner.WindAzimuthDegrees, -180.0f, 180.0f, "F0", " deg");
            _runner.WindSpeedMetersPerSec = DrawLabeledSlider("Wind Speed", _runner.WindSpeedMetersPerSec, 0.0f, 12.0f, "F1", " m/s");
            _runner.WindTurbulenceAmplitude = DrawLabeledSlider("Gust / Turb", _runner.WindTurbulenceAmplitude, 0.0f, 4.0f, "F2", " m/s");
            _runner.WindTurbulenceFrequency = DrawLabeledSlider("Turb Freq", _runner.WindTurbulenceFrequency, 0.2f, 4.0f, "F2", " Hz");

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Trigger Gust Pulse"))
            {
                _runner.TriggerWindGust(4.5f, 0.90f);
            }

            if (GUILayout.Button("Calm Wind", GUILayout.Width(96.0f)))
            {
                _runner.ClearWind();
            }

            GUILayout.EndHorizontal();
        }

        private void DrawMotionPresetSection()
        {
            if (_runner.MotionDriver == null && !_runner.IsUsingCharacterRig)
            {
                return;
            }

            GUILayout.Label("<b>4. Standard Motion & LookAt IK</b>", _cachedRichLabelStyle);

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
                    GUI.color = ActiveGreenColor;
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
            GUILayout.Label("<i>Shoulder / Body Collision Tuning</i>", _cachedRichLabelStyle);
            _runner.BodyStaticFriction = DrawLabeledSlider("Static mu_s", _runner.BodyStaticFriction, 0.0f, 1.0f, "F2", "");
            _runner.BodyDynamicFriction = DrawLabeledSlider("Dynamic mu_d", _runner.BodyDynamicFriction, 0.0f, _runner.BodyStaticFriction, "F2", "");
            _runner.BodySmoothMinK = DrawLabeledSlider("Smooth-Min k", _runner.BodySmoothMinK, 0.0f, 0.06f, "F3", " m");
            _runner.EnableSegmentMidpointSdfProjection = GUILayout.Toggle(
                _runner.EnableSegmentMidpointSdfProjection,
                "Segment Midpoint Anti-Clip");
        }

        private void DrawVisualizationSection()
        {
            GUILayout.Label("<b>5. Verification & Visualization</b>", _cachedRichLabelStyle);

            if (_hairRenderer != null)
            {
                _hairRenderer.RenderEnabled = GUILayout.Toggle(_hairRenderer.RenderEnabled, "Hair Strands (URP Ribbon)");
                _hairRenderer.UseIndirectDraw = GUILayout.Toggle(_hairRenderer.UseIndirectDraw, "Use Indirect Draw (RenderPrimitivesIndirect)");
            }

            if (_baseHairController != null)
            {
                _baseHairController.EnableBaseHair = GUILayout.Toggle(_baseHairController.EnableBaseHair, "Scalp Base Hair (Unified Ribbon)");
            }

            if (_hairTieRenderer != null)
            {
                _hairTieRenderer.RenderEnabled = GUILayout.Toggle(_hairTieRenderer.RenderEnabled, "Procedural Hair Tie (Torus)");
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

            _runner.EnableBodySdf = GUILayout.Toggle(_runner.EnableBodySdf, "Enable Body Smooth-Min SDF Collision");

            bool prevSil = GetUnifiedSilhouetteMode();
            bool nextSil = GUILayout.Toggle(prevSil, "B/W Silhouette Mode (B)");
            if (nextSil != prevSil)
            {
                SetUnifiedSilhouetteMode(nextSil);
            }

            _showKpiHud = GUILayout.Toggle(_showKpiHud, "Realtime KPI HUD (K)");
        }

        private void DrawCameraSection()
        {
            if (_orbitCamera == null)
            {
                return;
            }

            GUILayout.Label("<b>6. Free Orbit Camera (Drag / Wheel)</b>", _cachedRichLabelStyle);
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
            if (GUILayout.Button("Reset Cam", GUILayout.Width(84.0f)))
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

        private void EnsureStyles()
        {
            if (_cachedRichLabelStyle == null)
            {
                _cachedRichLabelStyle = new GUIStyle(GUI.skin.label)
                {
                    richText = true
                };
            }
        }

        private static float DrawLabeledSlider(string label, float value, float min, float max, string format, string unit)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label($"{label}: {value.ToString(format)}{unit}", GUILayout.Width(148.0f));
            float next = GUILayout.HorizontalSlider(value, min, max);
            GUILayout.EndHorizontal();
            return next;
        }
    }
}
