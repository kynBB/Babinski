using Babinski.Unity.Harness;
using Babinski.Unity.Visualization;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.UI
{
    /// <summary>
    /// Phase 1 デバッグハーネス用の軽量 IMGUI オーバーレイ。
    /// 外部 UI アセット・Legacy Input Manager に依存せず、リアルタイム KPI・スロー再生・
    /// コマ送り・標準テスト動作切替・簡易物理スライダー・可視化トグルを提供する。
    /// </summary>
    public sealed class KpiHudOverlay : MonoBehaviour
    {
        private static readonly float[] SlowMoPresets = { 1.0f, 0.5f, 0.25f, 0.1f };
        private static readonly MotionPreset[] MotionPresets =
        {
            MotionPreset.Idle,
            MotionPreset.SuddenTurn90,
            MotionPreset.Nodding,
            MotionPreset.FigureEightJogging,
            MotionPreset.JumpLanding,
            MotionPreset.ShoulderTiltTest
        };

        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private RodDebugVisualizer _visualizer;
        [SerializeField] private DebugOrbitCamera _orbitCamera;
        [SerializeField] private bool _showControls = true;

        private Rect _kpiRect = new Rect(12.0f, 12.0f, 290.0f, 185.0f);
        private Rect _controlRect = new Rect(0.0f, 12.0f, 320.0f, 640.0f);
        private Vector2 _scrollPos;

        public void Configure(PonytailSimulationRunner runner, RodDebugVisualizer visualizer, DebugOrbitCamera orbitCamera = null)
        {
            _runner = runner;
            _visualizer = visualizer;
            _orbitCamera = orbitCamera;
        }

        /// <summary>
        /// 指定 IMGUI 座標（左上原点）が HUD パネル上にあるかを返す（カメラドラッグとの誤爆防止用）。
        /// </summary>
        public bool IsPointerOverHud(Vector2 guiMousePos)
        {
            if (_kpiRect.Contains(guiMousePos))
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
        }

        private void OnGUI()
        {
            if (_runner == null)
            {
                return;
            }

            HandleKeyboardShortcuts(Event.current);

            DrawKpiPanel();

            _controlRect.x = math.max(312.0f, Screen.width - _controlRect.width - 12.0f);
            _controlRect.height = math.min(680.0f, math.max(240.0f, Screen.height - 24.0f));

            if (_showControls)
            {
                DrawControlPanel();
            }
            else
            {
                Rect toggleRect = new Rect(Screen.width - 128.0f, 12.0f, 116.0f, 26.0f);
                if (GUI.Button(toggleRect, "Show HUD (H)"))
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
            }
        }

        private void DrawKpiPanel()
        {
            RuntimeKpiSnapshot kpi = _runner.LatestKpi;

            GUILayout.BeginArea(_kpiRect, "Babinski Phase 1 KPI", GUI.skin.window);

            GUILayout.Label($"FPS: {kpi.SmoothedFps:F1}   Time: {kpi.TotalSimulatedTime:F2} s");
            GUILayout.Label($"Physics: {kpi.PhysicsStepMilliseconds:F2} ms ({kpi.LastSubstepCount} substeps)");
            GUILayout.Label($"Topology: {kpi.RodCount} rods x {kpi.SegmentsPerRod} segs");

            Color prevColor = GUI.color;
            bool lengthOk = math.isfinite(kpi.MaxLengthErrorRatio) && kpi.MaxLengthErrorRatio < 0.005f;
            GUI.color = lengthOk ? new Color(0.55f, 1.0f, 0.65f) : new Color(1.0f, 0.45f, 0.45f);
            GUILayout.Label($"Stretch Error: {kpi.MaxLengthErrorRatio * 100.0f:F3}%  (target < 0.5%)");
            GUI.color = prevColor;

            string periodText = math.isfinite(kpi.EstimatedNaturalPeriodSeconds)
                ? $"{kpi.EstimatedNaturalPeriodSeconds:F3} s"
                : "-- (settling / static)";
            GUILayout.Label($"Est. Period T1: {periodText}");

            GUI.color = kpi.IsAllFinite ? new Color(0.55f, 1.0f, 0.65f) : new Color(1.0f, 0.35f, 0.35f);
            GUILayout.Label(kpi.IsAllFinite ? "State: FINITE OK" : "State: NON-FINITE DETECTED!");
            GUI.color = prevColor;

            string playState = _runner.IsPaused ? "PAUSED" : $"PLAY {_runner.TimeScale:0.##}x";
            GUILayout.Label($"Playback: {playState}  [Space/N/R/H]");

            GUILayout.EndArea();
        }

        private void DrawControlPanel()
        {
            GUILayout.BeginArea(_controlRect, "Phase 1 Debug Harness", GUI.skin.window);
            _scrollPos = GUILayout.BeginScrollView(_scrollPos);

            // 1. 再生制御
            GUILayout.Label("<b>Playback Control</b>", RichLabelStyle());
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
                    GUI.color = new Color(0.65f, 0.9f, 1.0f);
                }

                if (GUILayout.Button($"{scale:0.##}x"))
                {
                    _runner.TimeScale = scale;
                    _runner.IsPaused = false;
                }

                GUI.color = prev;
            }

            GUILayout.EndHorizontal();

            GUILayout.Space(8.0f);

            // 2. 標準テスト動作プリセット
            if (_runner.MotionDriver != null)
            {
                GUILayout.Label("<b>Standard Motion Presets</b>", RichLabelStyle());
                MotionPreset active = _runner.MotionDriver.Preset;
                for (int i = 0; i < MotionPresets.Length; i++)
                {
                    MotionPreset preset = MotionPresets[i];
                    Color prev = GUI.color;
                    if (preset == active)
                    {
                        GUI.color = new Color(0.65f, 1.0f, 0.75f);
                    }

                    if (GUILayout.Button(StandardMotionDriver.GetPresetDisplayName(preset)))
                    {
                        _runner.SelectMotionPreset(preset, resetSimulation: true);
                        if (_visualizer != null)
                        {
                            _visualizer.ClearTrailHistory();
                        }
                    }

                    GUI.color = prev;
                }

                GUILayout.Space(8.0f);
            }

            // 3. 簡易物理スライダー
            GUILayout.Label("<b>Hair & Environment Sliders</b>", RichLabelStyle());

            _runner.LengthMeters = DrawLabeledSlider("Length", _runner.LengthMeters, 0.20f, 0.65f, "F2", " m");
            _runner.StiffnessScale = DrawLabeledSlider("Stiffness", _runner.StiffnessScale, 0.2f, 3.0f, "F2", "x");
            _runner.Wetness = DrawLabeledSlider("Wetness", _runner.Wetness, 0.0f, 1.0f, "F2", "");

            if (_runner.MotionDriver != null)
            {
                _runner.MotionDriver.TieElevationDegrees = DrawLabeledSlider(
                    "Tie Height",
                    _runner.MotionDriver.TieElevationDegrees,
                    -25.0f,
                    50.0f,
                    "F0",
                    " deg");
            }

            _runner.WindSpeedMetersPerSec = DrawLabeledSlider("Wind Speed", _runner.WindSpeedMetersPerSec, 0.0f, 10.0f, "F1", " m/s");
            _runner.WindAzimuthDegrees = DrawLabeledSlider("Wind Dir", _runner.WindAzimuthDegrees, -180.0f, 180.0f, "F0", " deg");
            _runner.WindTurbulenceAmplitude = DrawLabeledSlider("Turbulence", _runner.WindTurbulenceAmplitude, 0.0f, 3.0f, "F2", " m/s");

            _runner.EnableBodySdfCollision = GUILayout.Toggle(_runner.EnableBodySdfCollision, "Enable Body SDF Collision");

            GUILayout.Space(8.0f);

            // 4. 可視化トグル
            if (_visualizer != null)
            {
                GUILayout.Label("<b>Visualization</b>", RichLabelStyle());
                _visualizer.ShowGuideRods = GUILayout.Toggle(_visualizer.ShowGuideRods, "Guide Rods (White Lines)");
                _visualizer.ShowMaterialFrames = GUILayout.Toggle(_visualizer.ShowMaterialFrames, "Material Frames (Twist d1/d2)");
                _visualizer.ShowBodySdf = GUILayout.Toggle(_visualizer.ShowBodySdf, "Body Smooth-Min SDF Wireframe");
                _visualizer.ShowTipTrails = GUILayout.Toggle(_visualizer.ShowTipTrails, "Tip Trails");
                _visualizer.ShowTieFrame = GUILayout.Toggle(_visualizer.ShowTieFrame, "TieFrame Axes");
                _visualizer.WhiteBackgroundSilhouette = GUILayout.Toggle(_visualizer.WhiteBackgroundSilhouette, "White BG / Black Lines Mode");
            }

            // 5. カメラ視点プリセット
            if (_orbitCamera != null)
            {
                GUILayout.Space(8.0f);
                GUILayout.Label("<b>Camera Presets (RMB Orbit / Wheel)</b>", RichLabelStyle());
                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Back")) _orbitCamera.SetViewAngles(180.0f, 10.0f, 1.05f);
                if (GUILayout.Button("Side")) _orbitCamera.SetViewAngles(90.0f, 8.0f, 1.10f);
                if (GUILayout.Button("3/4")) _orbitCamera.SetViewAngles(140.0f, 14.0f, 1.15f);
                GUILayout.EndHorizontal();
            }

            GUILayout.Space(6.0f);
            if (GUILayout.Button("Hide HUD (H)"))
            {
                _showControls = false;
            }

            GUILayout.EndScrollView();
            GUILayout.EndArea();
        }

        private static float DrawLabeledSlider(string label, float value, float min, float max, string format, string unit)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label($"{label}: {value.ToString(format)}{unit}", GUILayout.Width(135.0f));
            float next = GUILayout.HorizontalSlider(value, min, max);
            GUILayout.EndHorizontal();
            return next;
        }

        private static GUIStyle RichLabelStyle()
        {
            GUIStyle style = new GUIStyle(GUI.skin.label)
            {
                richText = true
            };
            return style;
        }
    }
}
