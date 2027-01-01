using Babinski.Physics.Character;
using Babinski.Physics.Data;
using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// TieFrame 追従のプロシージャルヘアゴム（毛量スライダー連動の可変トーラス）レンダラ。
    ///
    /// - LateUpdate で PonytailSimulationRunner の最新 TieFrame へ遅延ゼロで追従描画する。
    /// - 毛量スライダー（ActiveStrandCount: 2,000〜12,000本）が変化した瞬間のみトーラス頂点を
    ///   同一 Mesh へインプレース更新し、通常フレームの GC Alloc ゼロを維持する。
    /// - 白黒シルエットモード（BabinskiHairRenderer.SilhouetteMode）と連動して完全黒表示へ切り替わる。
    /// </summary>
    [DefaultExecutionOrder(228)]
    public sealed class ProceduralHairTieRenderer : MonoBehaviour
    {
        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private StrandExpandController _expandController;
        [SerializeField] private BabinskiHairRenderer _hairRenderer;
        [SerializeField] private Material _hairTieMaterialOverride;
        [SerializeField] private Shader _litShader;
        [SerializeField] private Shader _silhouetteShader;

        [Header("Hair Tie Geometry (SI Units)")]
        [SerializeField] private bool _renderEnabled = true;
        [Range(0.008f, 0.030f)]
        [SerializeField] private float _baseInnerRadiusMeters = 0.0135f;
        [Range(0.002f, 0.015f)]
        [SerializeField] private float _tubeMinorRadiusMeters = 0.0055f;
        [Range(-0.015f, 0.015f)]
        [SerializeField] private float _axialOffsetMeters = -0.0015f;
        [Range(0.0f, 0.003f)]
        [SerializeField] private float _scrunchieRippleAmplitudeMeters = 0.0007f;
        [Range(0, 21)]
        [SerializeField] private int _scrunchieRippleCount = 12;
        [Range(12, 64)]
        [SerializeField] private int _radialSegments = 48;
        [Range(8, 24)]
        [SerializeField] private int _tubeSegments = 14;

        [Header("Appearance")]
        [SerializeField] private Color _hairTieColor = new Color(0.14f, 0.13f, 0.18f, 1.0f);
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _smoothness = 0.25f;
        [SerializeField] private bool _castShadows = true;
        [SerializeField] private bool _receiveShadows = true;

        private Mesh _torusMesh;
        private Material _runtimeMaterial;
        private Material _silhouetteMaterial;
        private bool _runtimeShaderLookupAttempted;
        private bool _silhouetteShaderLookupAttempted;
        private float3[] _mathVertices;
        private float3[] _mathNormals;
        private float2[] _mathUvs;
        private int[] _triangles;
        private Vector3[] _unityVertices;
        private Vector3[] _unityNormals;
        private Vector2[] _unityUvs;
        private int _builtRadialSegments = -1;
        private int _builtTubeSegments = -1;
        private int _builtStrandCount = -1;
        private int _bufferReallocationCount;
        private bool _meshDirty = true;
        private float _currentInnerRadiusMeters;

        public bool RenderEnabled
        {
            get => _renderEnabled;
            set => _renderEnabled = value;
        }

        public Color HairTieColor
        {
            get => _hairTieColor;
            set
            {
                _hairTieColor = value;
                UpdateMaterialColor();
            }
        }

        public float CurrentInnerRadiusMeters => _currentInnerRadiusMeters;
        public int BufferReallocationCount => _bufferReallocationCount;

        public void Configure(
            PonytailSimulationRunner runner,
            StrandExpandController expandController = null,
            BabinskiHairRenderer hairRenderer = null)
        {
            _runner = runner;
            if (expandController != null) _expandController = expandController;
            if (hairRenderer != null) _hairRenderer = hairRenderer;
            _meshDirty = true;
        }

        public void SetShaders(Shader litShader, Shader silhouetteShader)
        {
            if (litShader != null && _litShader != litShader)
            {
                _litShader = litShader;
                _runtimeShaderLookupAttempted = false;
                if (_runtimeMaterial != null)
                {
                    if (Application.isPlaying) Destroy(_runtimeMaterial);
                    else DestroyImmediate(_runtimeMaterial);
                    _runtimeMaterial = null;
                }
            }

            if (silhouetteShader != null && _silhouetteShader != silhouetteShader)
            {
                _silhouetteShader = silhouetteShader;
                _silhouetteShaderLookupAttempted = false;
                if (_silhouetteMaterial != null)
                {
                    if (Application.isPlaying) Destroy(_silhouetteMaterial);
                    else DestroyImmediate(_silhouetteMaterial);
                    _silhouetteMaterial = null;
                }
            }
        }

        private void Awake()
        {
            ResolveReferences();
            EnsureRenderResources();
        }

        private void OnValidate()
        {
            _baseInnerRadiusMeters = math.clamp(_baseInnerRadiusMeters, 0.008f, 0.030f);
            _tubeMinorRadiusMeters = math.clamp(_tubeMinorRadiusMeters, 0.002f, 0.015f);
            _axialOffsetMeters = math.clamp(_axialOffsetMeters, -0.015f, 0.015f);
            _scrunchieRippleAmplitudeMeters = math.clamp(_scrunchieRippleAmplitudeMeters, 0.0f, 0.003f);
            _radialSegments = math.clamp(_radialSegments, 12, 64);
            _scrunchieRippleCount = math.clamp(_scrunchieRippleCount, 0, _radialSegments / 3);
            _tubeSegments = math.clamp(_tubeSegments, 8, 24);
            _meshDirty = true;
            UpdateMaterialColor();
        }

        private void LateUpdate()
        {
            if (!_renderEnabled || _runner == null)
            {
                return;
            }

            EnsureRenderResources();
            if (_torusMesh == null)
            {
                return;
            }

            int activeStrands = _expandController != null
                ? _expandController.ActiveStrandCount
                : HairTieParams.Default.ActiveStrandCount;

            if (_meshDirty || _builtStrandCount != activeStrands)
            {
                RebuildTorusMesh(activeStrands);
            }

            bool isSilhouette = _hairRenderer != null && _hairRenderer.SilhouetteMode;
            Material activeMat = isSilhouette ? _silhouetteMaterial : ResolveStandardMaterial();
            if (activeMat == null)
            {
                return;
            }

            TieFrame tie = _runner.CurrentMotionSample.TieFrame;
            Vector3 pos = new Vector3(tie.Position.x, tie.Position.y, tie.Position.z);
            quaternion q = math.normalizesafe(tie.Rotation);
            Quaternion rot = new Quaternion(q.value.x, q.value.y, q.value.z, q.value.w);
            Matrix4x4 trs = Matrix4x4.TRS(pos, rot, Vector3.one);

            RenderParams renderParams = new RenderParams(activeMat)
            {
                shadowCastingMode = _castShadows ? ShadowCastingMode.On : ShadowCastingMode.Off,
                receiveShadows = _receiveShadows,
                layer = gameObject.layer
            };

            Graphics.RenderMesh(renderParams, _torusMesh, 0, trs);
        }

        private void OnDestroy()
        {
            if (_torusMesh != null)
            {
                Destroy(_torusMesh);
                _torusMesh = null;
            }

            if (_runtimeMaterial != null)
            {
                Destroy(_runtimeMaterial);
                _runtimeMaterial = null;
            }

            if (_silhouetteMaterial != null)
            {
                Destroy(_silhouetteMaterial);
                _silhouetteMaterial = null;
            }

            _builtRadialSegments = -1;
            _builtTubeSegments = -1;
            _builtStrandCount = -1;
            _runtimeShaderLookupAttempted = false;
            _silhouetteShaderLookupAttempted = false;
        }

        private void ResolveReferences()
        {
            if (_runner == null) _runner = GetComponent<PonytailSimulationRunner>();
            if (_expandController == null) _expandController = GetComponent<StrandExpandController>();
            if (_hairRenderer == null) _hairRenderer = GetComponent<BabinskiHairRenderer>();
        }

        private void EnsureRenderResources()
        {
            if (_torusMesh == null)
            {
                _torusMesh = new Mesh
                {
                    name = "BabinskiProceduralHairTie"
                };
                _torusMesh.MarkDynamic();
                _builtRadialSegments = -1;
                _builtTubeSegments = -1;
                _meshDirty = true;
            }

            if (_hairTieMaterialOverride == null && _runtimeMaterial == null && !_runtimeShaderLookupAttempted)
            {
                _runtimeShaderLookupAttempted = true;
                Shader shader = _litShader;
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Lit");
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Simple Lit");
                if (shader == null) shader = Shader.Find("Standard");
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Unlit");

                if (shader != null)
                {
                    _runtimeMaterial = new Material(shader)
                    {
                        name = "BabinskiHairTieRuntimeMaterial",
                        hideFlags = HideFlags.HideAndDontSave
                    };
                    UpdateMaterialColor();
                }
            }

            if (_silhouetteMaterial == null && !_silhouetteShaderLookupAttempted)
            {
                _silhouetteShaderLookupAttempted = true;
                Shader silShader = _silhouetteShader;
                if (silShader == null) silShader = Shader.Find(BabinskiHairRenderer.SilhouetteBlackShaderName);
                if (silShader == null) silShader = Shader.Find("Universal Render Pipeline/Unlit");
                if (silShader != null)
                {
                    _silhouetteMaterial = new Material(silShader)
                    {
                        name = "BabinskiHairTieSilhouetteMaterial",
                        hideFlags = HideFlags.HideAndDontSave
                    };
                    if (_silhouetteMaterial.HasProperty("_SilhouetteColor"))
                    {
                        _silhouetteMaterial.SetColor("_SilhouetteColor", Color.black);
                    }
                    else if (_silhouetteMaterial.HasProperty("_BaseColor"))
                    {
                        _silhouetteMaterial.SetColor("_BaseColor", Color.black);
                    }
                }
            }
        }

        private Material ResolveStandardMaterial()
        {
            return _hairTieMaterialOverride != null ? _hairTieMaterialOverride : _runtimeMaterial;
        }

        private void UpdateMaterialColor()
        {
            if (_runtimeMaterial == null)
            {
                return;
            }

            if (_runtimeMaterial.HasProperty("_BaseColor"))
            {
                _runtimeMaterial.SetColor("_BaseColor", _hairTieColor);
            }
            else if (_runtimeMaterial.HasProperty("_Color"))
            {
                _runtimeMaterial.SetColor("_Color", _hairTieColor);
            }

            if (_runtimeMaterial.HasProperty("_Smoothness"))
            {
                _runtimeMaterial.SetFloat("_Smoothness", _smoothness);
            }
        }

        private void RebuildTorusMesh(int activeStrandCount)
        {
            HairTieParams sanitized = new HairTieParams
            {
                ActiveStrandCount = activeStrandCount,
                ReferenceStrandCount = 8000,
                BaseInnerRadiusMeters = _baseInnerRadiusMeters,
                TubeMinorRadiusMeters = _tubeMinorRadiusMeters,
                AxialOffsetMeters = _axialOffsetMeters,
                ScrunchieRippleAmplitudeMeters = _scrunchieRippleAmplitudeMeters,
                ScrunchieRippleCount = _scrunchieRippleCount,
                RadialSegments = _radialSegments,
                TubeSegments = _tubeSegments
            }.Sanitized();

            HairTieGeometry.GetTorusMeshCounts(sanitized, out int vertCount, out int triIndexCount);

            _currentInnerRadiusMeters = HairTieGeometry.ComputeInnerRadiusMeters(
                sanitized.ActiveStrandCount,
                sanitized.BaseInnerRadiusMeters,
                sanitized.ReferenceStrandCount);

            bool topologyChanged =
                _builtRadialSegments != sanitized.RadialSegments ||
                _builtTubeSegments != sanitized.TubeSegments ||
                _mathVertices == null || _mathVertices.Length != vertCount ||
                _mathNormals == null || _mathNormals.Length != vertCount ||
                _mathUvs == null || _mathUvs.Length != vertCount ||
                _triangles == null || _triangles.Length != triIndexCount ||
                _unityVertices == null || _unityVertices.Length != vertCount ||
                _unityNormals == null || _unityNormals.Length != vertCount ||
                _unityUvs == null || _unityUvs.Length != vertCount;

            if (topologyChanged)
            {
                _mathVertices = new float3[vertCount];
                _mathNormals = new float3[vertCount];
                _mathUvs = new float2[vertCount];
                _triangles = new int[triIndexCount];
                _unityVertices = new Vector3[vertCount];
                _unityNormals = new Vector3[vertCount];
                _unityUvs = new Vector2[vertCount];
                _bufferReallocationCount++;
            }

            // 毛量スライダー操作時は事前確保済み配列へインプレース上書きし、GC Alloc・再確保ゼロを維持する。
            HairTieGeometry.FillTorusMeshData(
                sanitized,
                _mathVertices,
                _mathNormals,
                topologyChanged ? _mathUvs : null,
                topologyChanged ? _triangles : null);

            for (int i = 0; i < vertCount; i++)
            {
                float3 v = _mathVertices[i];
                float3 n = _mathNormals[i];
                _unityVertices[i] = new Vector3(v.x, v.y, v.z);
                _unityNormals[i] = new Vector3(n.x, n.y, n.z);
                if (topologyChanged)
                {
                    float2 uv = _mathUvs[i];
                    _unityUvs[i] = new Vector2(uv.x, uv.y);
                }
            }

            if (topologyChanged)
            {
                _torusMesh.Clear();
                _torusMesh.vertices = _unityVertices;
                _torusMesh.normals = _unityNormals;
                _torusMesh.uv = _unityUvs;
                _torusMesh.triangles = _triangles;
                _builtRadialSegments = sanitized.RadialSegments;
                _builtTubeSegments = sanitized.TubeSegments;
            }
            else
            {
                _torusMesh.vertices = _unityVertices;
                _torusMesh.normals = _unityNormals;
            }

            _torusMesh.RecalculateBounds();
            _builtStrandCount = activeStrandCount;
            _meshDirty = false;
        }
    }
}
