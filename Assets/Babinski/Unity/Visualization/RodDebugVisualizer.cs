using System.Collections.Generic;
using Babinski.Physics.Data;
using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Visualization
{
    /// <summary>
    /// ガイドロッド（白い線）・マテリアルフレーム（ねじれ）・Smooth-Min SDF ボディ・毛先トレイルを
    /// 動的 Line Mesh + Graphics.DrawMesh で描画する URP / Built-in 両対応デバッグビジュアライザ。
    /// Game ビューと Scene ビューの両方で「白い線だけでポニーテールに見える」確認を行える。
    /// </summary>
    [DefaultExecutionOrder(250)]
    public sealed class RodDebugVisualizer : MonoBehaviour
    {
        private const int TrailCapacity = 96;
        private const int CircleSegments = 20;

        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private Camera _targetCamera;
        [SerializeField] private Shader _lineShader;

        [Header("Visibility Toggles")]
        [SerializeField] private bool _showGuideRods = true;
        [SerializeField] private bool _showMaterialFrames = false;
        [SerializeField] private bool _showBodySdf = true;
        [SerializeField] private bool _showTipTrails = true;
        [SerializeField] private bool _showTieFrame = false;
        [SerializeField] private bool _showStage2Gizmos = true;
        [SerializeField] private bool _whiteBackgroundSilhouette = false;
        [SerializeField] private bool _manageCameraBackground = true;

        [Header("Dimensions")]
        [SerializeField] private float _materialFrameAxisLength = 0.016f;
        [SerializeField] private float _tieFrameAxisLength = 0.05f;
        [SerializeField] private bool _trailCenterRodOnly = false;

        private Mesh _lineMesh;
        private Material _lineMaterial;

        private readonly List<Vector3> _vertices = new List<Vector3>(8192);
        private readonly List<Color32> _colors = new List<Color32>(8192);
        private readonly List<int> _indices = new List<int>(8192);

        private Vector3[] _trailBuffer;
        private int _trailRodCount;
        private int _trailHead;
        private int _trailCount;

        public bool ShowGuideRods
        {
            get => _showGuideRods;
            set => _showGuideRods = value;
        }

        public bool ShowMaterialFrames
        {
            get => _showMaterialFrames;
            set => _showMaterialFrames = value;
        }

        public bool ShowBodySdf
        {
            get => _showBodySdf;
            set => _showBodySdf = value;
        }

        public bool ShowTipTrails
        {
            get => _showTipTrails;
            set => _showTipTrails = value;
        }

        public bool ShowTieFrame
        {
            get => _showTieFrame;
            set => _showTieFrame = value;
        }

        public bool ShowStage2Gizmos
        {
            get => _showStage2Gizmos;
            set => _showStage2Gizmos = value;
        }

        public bool ManageCameraBackground
        {
            get => _manageCameraBackground;
            set => _manageCameraBackground = value;
        }

        public bool WhiteBackgroundSilhouette
        {
            get => _whiteBackgroundSilhouette;
            set
            {
                _whiteBackgroundSilhouette = value;
                SyncCameraBackground();
            }
        }

        public void SetRunner(PonytailSimulationRunner runner)
        {
            _runner = runner;
        }

        public void SetTargetCamera(Camera targetCamera)
        {
            _targetCamera = targetCamera;
            SyncCameraBackground();
        }

        public void SetLineShader(Shader lineShader)
        {
            if (_lineShader == lineShader)
            {
                return;
            }

            _lineShader = lineShader;
            if (_lineMaterial != null)
            {
                if (Application.isPlaying) Destroy(_lineMaterial);
                else DestroyImmediate(_lineMaterial);
                _lineMaterial = null;
            }
        }

        public void ClearTrailHistory()
        {
            _trailHead = 0;
            _trailCount = 0;
        }

        private void Awake()
        {
            if (_runner == null)
            {
                _runner = GetComponent<PonytailSimulationRunner>();
            }

            if (_targetCamera == null)
            {
                _targetCamera = Camera.main;
            }

            InitializeRenderResources();
            SyncCameraBackground();
        }

        private void LateUpdate()
        {
            if (_runner == null || _runner.State == null || !_runner.State.IsCreated)
            {
                return;
            }

            if (_lineMesh == null || _lineMaterial == null)
            {
                InitializeRenderResources();
            }

            PonytailState state = _runner.State;
            RecordTipTrails(state);
            RebuildLineMesh(state);

            if (_indices.Count > 0 && _lineMaterial != null)
            {
                Graphics.DrawMesh(_lineMesh, Matrix4x4.identity, _lineMaterial, gameObject.layer);
            }
        }

        private void OnDestroy()
        {
            if (_lineMesh != null)
            {
                Destroy(_lineMesh);
                _lineMesh = null;
            }

            if (_lineMaterial != null)
            {
                Destroy(_lineMaterial);
                _lineMaterial = null;
            }
        }

        private void OnDrawGizmos()
        {
            if (!Application.isPlaying || _runner == null || _runner.State == null || !_runner.State.IsCreated)
            {
                return;
            }

            // Scene ビューでの選択・視認補助として結び目球体のみ Gizmo 描画（本体線は Graphics.DrawMesh で共通表示）
            if (_showTieFrame)
            {
                float3 tiePos = _runner.CurrentMotionSample.TieFrame.Position;
                Gizmos.color = Color.yellow;
                Gizmos.DrawWireSphere(ToVec3(tiePos), 0.014f);
            }
        }

        private void InitializeRenderResources()
        {
            if (_lineMesh == null)
            {
                _lineMesh = new Mesh
                {
                    name = "BabinskiDebugLines",
                    indexFormat = IndexFormat.UInt32
                };
                _lineMesh.MarkDynamic();
                _lineMesh.bounds = new Bounds(new Vector3(0.0f, 1.3f, 0.0f), new Vector3(10.0f, 10.0f, 10.0f));
            }

            if (_lineMaterial == null)
            {
                Shader shader = _lineShader;
                if (shader == null)
                {
                    shader = Shader.Find("Sprites/Default");
                }
                if (shader == null)
                {
                    shader = Shader.Find("Hidden/Internal-Colored");
                }

                if (shader == null)
                {
                    shader = Shader.Find("Universal Render Pipeline/Unlit");
                }

                if (shader != null)
                {
                    _lineMaterial = new Material(shader)
                    {
                        hideFlags = HideFlags.HideAndDontSave
                    };
                    if (_lineMaterial.HasProperty("_Color"))
                    {
                        _lineMaterial.SetColor("_Color", Color.white);
                    }
                }
            }
        }

        private void SyncCameraBackground()
        {
            if (!_manageCameraBackground)
            {
                return;
            }

            Camera cam = ResolveTargetCamera();
            if (cam == null)
            {
                return;
            }

            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = _whiteBackgroundSilhouette
                ? Color.white
                : new Color(0.07f, 0.08f, 0.10f, 1.0f);
        }

        private Camera ResolveTargetCamera()
        {
            if (_targetCamera != null)
            {
                return _targetCamera;
            }

            Camera mainCam = Camera.main;
            if (mainCam != null)
            {
                _targetCamera = mainCam;
                return _targetCamera;
            }

            if (Camera.allCamerasCount > 0)
            {
                Camera[] allCams = Camera.allCameras;
                for (int i = 0; i < allCams.Length; i++)
                {
                    if (allCams[i] != null)
                    {
                        _targetCamera = allCams[i];
                        return _targetCamera;
                    }
                }
            }

            return null;
        }

        private void RecordTipTrails(PonytailState state)
        {
            int rodCount = state.RodCount;
            if (_trailBuffer == null || _trailRodCount != rodCount)
            {
                _trailRodCount = rodCount;
                _trailBuffer = new Vector3[rodCount * TrailCapacity];
                _trailHead = 0;
                _trailCount = 0;
            }

            // サブステップが未進行のフレーム（一時停止中・低速スローモーションの 0 サブステップ等）は同一点を重複追加しない
            if (_runner.LatestKpi.LastSubstepCount <= 0)
            {
                return;
            }

            for (int r = 0; r < rodCount; r++)
            {
                float3 tip = state.Positions[state.GetNodeIndex(r, state.SegmentsPerRod)];
                _trailBuffer[r * TrailCapacity + _trailHead] = ToVec3(tip);
            }

            _trailHead = (_trailHead + 1) % TrailCapacity;
            if (_trailCount < TrailCapacity)
            {
                _trailCount++;
            }
        }

        private void RebuildLineMesh(PonytailState state)
        {
            _vertices.Clear();
            _colors.Clear();
            _indices.Clear();

            Color32 rodColor = _whiteBackgroundSilhouette
                ? new Color32(0, 0, 0, 255)
                : new Color32(248, 248, 250, 255);

            Color32 rodTipColor = _whiteBackgroundSilhouette
                ? new Color32(0, 0, 0, 255)
                : new Color32(215, 232, 255, 255);

            if (_showGuideRods)
            {
                AppendGuideRods(state, rodColor, rodTipColor);
            }

            if (_showMaterialFrames)
            {
                AppendMaterialFrames(state);
            }

            if (_showTipTrails && _trailCount >= 2)
            {
                AppendTipTrails();
            }

            if (_showBodySdf)
            {
                Color32 sdfColor = _whiteBackgroundSilhouette
                    ? new Color32(0, 0, 0, 255)
                    : new Color32(70, 195, 225, 180);
                AppendBodySdf(_runner.LastBodySdfRigPair, _runner.LastBodySdfEvalTau, sdfColor);
            }

            if (_showTieFrame)
            {
                AppendTieFrameAxes(_runner.CurrentMotionSample.TieFrame);
            }

            if (_showStage2Gizmos && !_whiteBackgroundSilhouette)
            {
                AppendStage2Gizmos(state, _runner.LastStage2Input);
            }

            _lineMesh.Clear(keepVertexLayout: true);
            if (_vertices.Count == 0)
            {
                return;
            }

            _lineMesh.SetVertices(_vertices);
            _lineMesh.SetColors(_colors);
            _lineMesh.SetIndices(_indices, MeshTopology.Lines, 0, calculateBounds: false);
            _lineMesh.bounds = new Bounds(ToVec3(_runner.CurrentMotionSample.TieFrame.Position), new Vector3(8.0f, 8.0f, 8.0f));
        }

        private void AppendGuideRods(PonytailState state, Color32 rootColor, Color32 tipColor)
        {
            int segs = state.SegmentsPerRod;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int j = 0; j < segs; j++)
                {
                    int idxA = state.GetNodeIndex(r, j);
                    int idxB = idxA + 1;

                    float t0 = (float)j / segs;
                    float t1 = (float)(j + 1) / segs;

                    AddLine(
                        ToVec3(state.Positions[idxA]),
                        ToVec3(state.Positions[idxB]),
                        Color32.Lerp(rootColor, tipColor, t0),
                        Color32.Lerp(rootColor, tipColor, t1));
                }
            }
        }

        private void AppendMaterialFrames(PonytailState state)
        {
            Color32 d1Color = new Color32(255, 85, 85, 255);
            Color32 d2Color = new Color32(85, 235, 120, 255);
            float axisLen = math.max(0.002f, _materialFrameAxisLength);

            for (int r = 0; r < state.RodCount; r++)
            {
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int nodeA = state.GetNodeIndex(r, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(r, j);

                    float3 mid = 0.5f * (state.Positions[nodeA] + state.Positions[nodeB]);
                    quaternion q = state.Orientations[segIdx];
                    float3 d1 = math.mul(q, new float3(1.0f, 0.0f, 0.0f)) * axisLen;
                    float3 d2 = math.mul(q, new float3(0.0f, 1.0f, 0.0f)) * axisLen;

                    Vector3 origin = ToVec3(mid);
                    AddLine(origin, ToVec3(mid + d1), d1Color, d1Color);
                    AddLine(origin, ToVec3(mid + d2), d2Color, d2Color);
                }
            }
        }

        private void AppendTipTrails()
        {
            int rodLimit = _trailCenterRodOnly ? 1 : _trailRodCount;
            int start = (_trailHead - _trailCount + TrailCapacity) % TrailCapacity;

            for (int r = 0; r < rodLimit; r++)
            {
                int rowOffset = r * TrailCapacity;
                for (int k = 0; k < _trailCount - 1; k++)
                {
                    int idx0 = rowOffset + (start + k) % TrailCapacity;
                    int idx1 = rowOffset + (start + k + 1) % TrailCapacity;

                    float alpha = (float)(k + 1) / _trailCount;
                    byte a = (byte)math.clamp((int)(alpha * 220.0f), 12, 220);

                    Color32 c = _whiteBackgroundSilhouette
                        ? new Color32(80, 80, 80, a)
                        : new Color32(255, 195, 70, a);

                    AddLine(_trailBuffer[idx0], _trailBuffer[idx1], c, c);
                }
            }
        }

        private void AppendTieFrameAxes(in TieFrame tieFrame)
        {
            float len = math.max(0.01f, _tieFrameAxisLength);
            Vector3 p = ToVec3(tieFrame.Position);
            Vector3 xEnd = ToVec3(tieFrame.TransformPoint(new float3(len, 0.0f, 0.0f)));
            Vector3 yEnd = ToVec3(tieFrame.TransformPoint(new float3(0.0f, len, 0.0f)));
            Vector3 zEnd = ToVec3(tieFrame.TransformPoint(new float3(0.0f, 0.0f, len)));

            AddLine(p, xEnd, new Color32(255, 60, 60, 255), new Color32(255, 60, 60, 255));
            AddLine(p, yEnd, new Color32(60, 255, 90, 255), new Color32(60, 255, 90, 255));
            AddLine(p, zEnd, new Color32(80, 160, 255, 255), new Color32(80, 160, 255, 255));
        }

        private void AppendStage2Gizmos(PonytailState state, in Stage2Input stage2Input)
        {
            // 1. 掴みピン制約のターゲットと張力ゲージ色付きテザー
            int pinCount = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);
            for (int p = 0; p < pinCount; p++)
            {
                GrabPinInput pin = stage2Input.GetGrabPin(p);
                if (!pin.Active)
                {
                    continue;
                }

                if (pin.RodIndex < 0 || pin.RodIndex >= state.RodCount ||
                    pin.NodeIndex <= 0 || pin.NodeIndex >= state.NodesPerRod)
                {
                    continue;
                }

                bool slipped = state.GrabPinSlipped[p] != 0;
                float tension = state.GrabPinTensionsNewtons[p];
                float ratio = pin.MaxTensionNewtons > 1e-4f
                    ? math.saturate(tension / pin.MaxTensionNewtons)
                    : 0.0f;

                Color32 color;
                if (slipped)
                {
                    color = new Color32(150, 150, 160, 140);
                }
                else if (ratio < 0.5f)
                {
                    color = Color32.Lerp(new Color32(80, 240, 140, 255), new Color32(255, 220, 75, 255), ratio * 2.0f);
                }
                else
                {
                    color = Color32.Lerp(new Color32(255, 220, 75, 255), new Color32(255, 70, 70, 255), (ratio - 0.5f) * 2.0f);
                }

                int nodeIdx = state.GetNodeIndex(pin.RodIndex, pin.NodeIndex);
                Vector3 nodePos = ToVec3(state.Positions[nodeIdx]);
                Vector3 targetPos = ToVec3(pin.TargetWorldPos);

                AddLine(nodePos, targetPos, color, color);
                AppendSmallCross(targetPos, 0.011f, color);
            }

            // 2. 撫でる・かき分ける動的インタラクション球のデバッグガイド（不可視コリジョンの確認用ワイヤ）
            int sphereCount = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            Color32 sphereColor = new Color32(140, 225, 255, 165);
            for (int s = 0; s < sphereCount; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphere(s);
                if (!sphere.Active || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                float3 r = new float3(sphere.Radius, sphere.Radius, sphere.Radius);
                AppendWireEllipsoid(sphere.CurrCenter, quaternion.identity, r, sphereColor);
            }
        }

        private void AppendSmallCross(Vector3 center, float halfSize, Color32 color)
        {
            AddLine(center + new Vector3(-halfSize, 0.0f, 0.0f), center + new Vector3(halfSize, 0.0f, 0.0f), color, color);
            AddLine(center + new Vector3(0.0f, -halfSize, 0.0f), center + new Vector3(0.0f, halfSize, 0.0f), color, color);
            AddLine(center + new Vector3(0.0f, 0.0f, -halfSize), center + new Vector3(0.0f, 0.0f, halfSize), color, color);
        }

        private void AppendBodySdf(in BodySdfRigPair rig, float evalTau, Color32 color)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            float tau = math.clamp(evalTau, 0.0f, 1.0f);
            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitive(i);
                SdfPrimitivePose pose = prim.Evaluate(tau);

                switch (prim.Type)
                {
                    case SdfPrimitiveType.Ellipsoid:
                        AppendWireEllipsoid(pose.Position, pose.Rotation, pose.RadiiOrDims, color);
                        break;

                    case SdfPrimitiveType.Capsule:
                        AppendWireCapsule(pose.Position, pose.Rotation, pose.RadiiOrDims.x, pose.RadiiOrDims.x, pose.RadiiOrDims.y, color);
                        break;

                    case SdfPrimitiveType.TaperedCapsule:
                        AppendWireCapsule(pose.Position, pose.Rotation, pose.RadiiOrDims.x, pose.RadiiOrDims.y, pose.RadiiOrDims.z, color);
                        break;
                }
            }
        }

        private void AppendWireEllipsoid(float3 center, quaternion rot, float3 radii, Color32 color)
        {
            AppendEllipseRing(center, rot, new float3(radii.x, 0.0f, 0.0f), new float3(0.0f, radii.y, 0.0f), float3.zero, color);
            AppendEllipseRing(center, rot, new float3(0.0f, radii.y, 0.0f), new float3(0.0f, 0.0f, radii.z), float3.zero, color);
            AppendEllipseRing(center, rot, new float3(radii.x, 0.0f, 0.0f), new float3(0.0f, 0.0f, radii.z), float3.zero, color);
        }

        private void AppendWireCapsule(float3 center, quaternion rot, float radiusA, float radiusB, float halfLength, Color32 color)
        {
            float3 bottomCenter = new float3(0.0f, -halfLength, 0.0f);
            float3 topCenter = new float3(0.0f, halfLength, 0.0f);

            // 両端の水平リング
            AppendEllipseRing(center, rot, new float3(radiusA, 0.0f, 0.0f), new float3(0.0f, 0.0f, radiusA), bottomCenter, color);
            AppendEllipseRing(center, rot, new float3(radiusB, 0.0f, 0.0f), new float3(0.0f, 0.0f, radiusB), topCenter, color);

            // 両端の半球キャップ輪郭（2直交面）
            AppendHalfArc(center, rot, new float3(radiusA, 0.0f, 0.0f), new float3(0.0f, -radiusA, 0.0f), bottomCenter, color);
            AppendHalfArc(center, rot, new float3(0.0f, 0.0f, radiusA), new float3(0.0f, -radiusA, 0.0f), bottomCenter, color);
            AppendHalfArc(center, rot, new float3(radiusB, 0.0f, 0.0f), new float3(0.0f, radiusB, 0.0f), topCenter, color);
            AppendHalfArc(center, rot, new float3(0.0f, 0.0f, radiusB), new float3(0.0f, radiusB, 0.0f), topCenter, color);

            // 側面 4 母線
            AddLocalLine(center, rot, bottomCenter + new float3(radiusA, 0.0f, 0.0f), topCenter + new float3(radiusB, 0.0f, 0.0f), color);
            AddLocalLine(center, rot, bottomCenter + new float3(-radiusA, 0.0f, 0.0f), topCenter + new float3(-radiusB, 0.0f, 0.0f), color);
            AddLocalLine(center, rot, bottomCenter + new float3(0.0f, 0.0f, radiusA), topCenter + new float3(0.0f, 0.0f, radiusB), color);
            AddLocalLine(center, rot, bottomCenter + new float3(0.0f, 0.0f, -radiusA), topCenter + new float3(0.0f, 0.0f, -radiusB), color);
        }

        private void AppendEllipseRing(float3 center, quaternion rot, float3 axisU, float3 axisV, float3 localOffset, Color32 color)
        {
            float step = (2.0f * math.PI) / CircleSegments;
            float3 prevLocal = localOffset + axisU;

            for (int i = 1; i <= CircleSegments; i++)
            {
                float angle = i * step;
                float3 currLocal = localOffset + axisU * math.cos(angle) + axisV * math.sin(angle);
                AddLocalLine(center, rot, prevLocal, currLocal, color);
                prevLocal = currLocal;
            }
        }

        private void AppendHalfArc(float3 center, quaternion rot, float3 axisU, float3 axisPeak, float3 localOffset, Color32 color)
        {
            const int arcSteps = CircleSegments / 2;
            float step = math.PI / arcSteps;
            float3 prevLocal = localOffset + axisU;

            for (int i = 1; i <= arcSteps; i++)
            {
                float angle = i * step;
                float3 currLocal = localOffset + axisU * math.cos(angle) + axisPeak * math.sin(angle);
                AddLocalLine(center, rot, prevLocal, currLocal, color);
                prevLocal = currLocal;
            }
        }

        private void AddLocalLine(float3 center, quaternion rot, float3 localA, float3 localB, Color32 color)
        {
            Vector3 worldA = ToVec3(center + math.mul(rot, localA));
            Vector3 worldB = ToVec3(center + math.mul(rot, localB));
            AddLine(worldA, worldB, color, color);
        }

        private void AddLine(Vector3 a, Vector3 b, Color32 colorA, Color32 colorB)
        {
            int baseIdx = _vertices.Count;
            _vertices.Add(a);
            _vertices.Add(b);
            _colors.Add(colorA);
            _colors.Add(colorB);
            _indices.Add(baseIdx);
            _indices.Add(baseIdx + 1);
        }

        private static Vector3 ToVec3(float3 v)
        {
            return new Vector3(v.x, v.y, v.z);
        }
    }
}
