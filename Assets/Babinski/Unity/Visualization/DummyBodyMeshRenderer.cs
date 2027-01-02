using System.Runtime.CompilerServices;
using Babinski.Physics.Data;
using Babinski.Unity.Harness;
using Babinski.Unity.Rendering;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Rendering;

[assembly: InternalsVisibleTo("Babinski.Unity.Tests")]

namespace Babinski.Unity.Visualization
{
    /// <summary>
    /// ダミー上半身 Smooth-Min SDF（BodySdfRigPair）を滑らかなマット質マネキンメッシュとして描画する Zero-GC ビジュアライザ。
    /// - HS2 実素体接続時（IsUsingCharacterRig == true）は自動的に非表示となる。
    /// - 髪との食い込み／Z-fighting を避けるため、SDF 半径をわずかに内側（0.992 倍）へオフセットする。
    /// - 白黒シルエットモード（BabinskiHairRenderer.SilhouetteMode）時は黒一色マテリアルへ自動切替する。
    /// - 初回構築後はメッシュとマテリアルを再利用し、毎フレームの GC Alloc ゼロを維持する。
    /// </summary>
    [DefaultExecutionOrder(225)]
    public sealed class DummyBodyMeshRenderer : MonoBehaviour
    {
        private const float SurfaceInsetScale = 0.992f;
        private const int SphereLatSegments = 20;
        private const int SphereLonSegments = 28;
        private const int CapsuleRadialSegments = 24;
        private const int CapsuleCapRings = 8;

        private struct CachedPrimitiveMesh
        {
            public Mesh Mesh;
            public SdfPrimitiveType Type;
            public float3 RadiiOrDims;
            public bool Valid;
        }

        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private BabinskiHairRenderer _hairRenderer;

        [Header("Rendering")]
        [SerializeField] private bool _renderEnabled = true;
        [SerializeField] private Color _mannequinColor = new Color(0.82f, 0.77f, 0.73f, 1.0f);
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _smoothness = 0.20f;
        [SerializeField] private bool _castShadows = true;
        [SerializeField] private bool _receiveShadows = true;

        [Header("Shaders (Optional Explicit Wiring for Standalone Builds)")]
        [SerializeField] private Shader _litShader;
        [SerializeField] private Shader _silhouetteShader;

        private Mesh _unitSphereMesh;
        private readonly CachedPrimitiveMesh[] _primitiveMeshes = new CachedPrimitiveMesh[BodySdfRigPair.MaxPrimitives];
        private Material _runtimeMaterial;
        private Material _silhouetteMaterial;
        private bool _litShaderLookupAttempted;
        private bool _silShaderLookupAttempted;

        public bool RenderEnabled
        {
            get => _renderEnabled;
            set => _renderEnabled = value;
        }

        public Color MannequinColor
        {
            get => _mannequinColor;
            set
            {
                _mannequinColor = value;
                UpdateMaterialProperties();
            }
        }

        public float Smoothness
        {
            get => _smoothness;
            set
            {
                _smoothness = math.clamp(value, 0.0f, 1.0f);
                UpdateMaterialProperties();
            }
        }

        public void Configure(
            PonytailSimulationRunner runner,
            BabinskiHairRenderer hairRenderer = null,
            Shader litShader = null,
            Shader silhouetteShader = null)
        {
            _runner = runner;
            if (hairRenderer != null)
            {
                _hairRenderer = hairRenderer;
            }

            if (litShader != null)
            {
                SetLitShader(litShader);
            }

            if (silhouetteShader != null)
            {
                SetSilhouetteShader(silhouetteShader);
            }
        }

        public void SetLitShader(Shader shader)
        {
            if (_litShader == shader && _runtimeMaterial != null)
            {
                return;
            }

            _litShader = shader;
            _litShaderLookupAttempted = false;
            if (_runtimeMaterial != null)
            {
                DestroyObjectSafe(_runtimeMaterial);
                _runtimeMaterial = null;
            }
        }

        public void SetSilhouetteShader(Shader shader)
        {
            if (_silhouetteShader == shader && _silhouetteMaterial != null)
            {
                return;
            }

            _silhouetteShader = shader;
            _silShaderLookupAttempted = false;
            if (_silhouetteMaterial != null)
            {
                DestroyObjectSafe(_silhouetteMaterial);
                _silhouetteMaterial = null;
            }
        }

        private void Awake()
        {
            ResolveReferences();
            EnsureResources();
        }

        private void OnValidate()
        {
            _smoothness = math.clamp(_smoothness, 0.0f, 1.0f);
            UpdateMaterialProperties();
        }

        private void LateUpdate()
        {
            if (!_renderEnabled || _runner == null || _runner.IsUsingCharacterRig)
            {
                return;
            }

            BodySdfRigPair rig = _runner.LastBodySdfRigPair;
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            if (count <= 0)
            {
                return;
            }

            EnsureResources();
            bool isSilhouette = _hairRenderer != null && _hairRenderer.SilhouetteMode;
            Material activeMat = isSilhouette ? _silhouetteMaterial : _runtimeMaterial;
            if (activeMat == null)
            {
                return;
            }

            float tau = math.clamp(_runner.LastBodySdfEvalTau, 0.0f, 1.0f);
            RenderParams renderParams = new RenderParams(activeMat)
            {
                shadowCastingMode = _castShadows ? ShadowCastingMode.On : ShadowCastingMode.Off,
                receiveShadows = _receiveShadows,
                layer = gameObject.layer
            };

            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitive(i);
                SdfPrimitivePose pose = prim.Evaluate(tau);
                Vector3 pos = new Vector3(pose.Position.x, pose.Position.y, pose.Position.z);
                quaternion q = math.normalizesafe(pose.Rotation);
                Quaternion rot = new Quaternion(q.value.x, q.value.y, q.value.z, q.value.w);

                if (prim.Type == SdfPrimitiveType.Ellipsoid)
                {
                    if (_unitSphereMesh == null)
                    {
                        continue;
                    }

                    float3 safeRadii = math.max(pose.RadiiOrDims * SurfaceInsetScale, new float3(1e-4f));
                    Matrix4x4 trs = Matrix4x4.TRS(pos, rot, new Vector3(safeRadii.x, safeRadii.y, safeRadii.z));
                    Graphics.RenderMesh(renderParams, _unitSphereMesh, 0, trs);
                }
                else if (prim.Type == SdfPrimitiveType.Capsule || prim.Type == SdfPrimitiveType.TaperedCapsule)
                {
                    Mesh capMesh = GetOrBuildCapsuleMesh(i, prim.Type, pose.RadiiOrDims);
                    if (capMesh != null)
                    {
                        Matrix4x4 trs = Matrix4x4.TRS(pos, rot, Vector3.one);
                        Graphics.RenderMesh(renderParams, capMesh, 0, trs);
                    }
                }
            }
        }

        private void OnDestroy()
        {
            if (_unitSphereMesh != null)
            {
                DestroyObjectSafe(_unitSphereMesh);
                _unitSphereMesh = null;
            }

            for (int i = 0; i < _primitiveMeshes.Length; i++)
            {
                if (_primitiveMeshes[i].Mesh != null)
                {
                    DestroyObjectSafe(_primitiveMeshes[i].Mesh);
                }

                _primitiveMeshes[i] = default;
            }

            if (_runtimeMaterial != null)
            {
                DestroyObjectSafe(_runtimeMaterial);
                _runtimeMaterial = null;
            }

            if (_silhouetteMaterial != null)
            {
                DestroyObjectSafe(_silhouetteMaterial);
                _silhouetteMaterial = null;
            }

            _litShaderLookupAttempted = false;
            _silShaderLookupAttempted = false;
        }

        /// <summary>
        /// 指定プリミティブ種別・寸法に対応するキャッシュ済みカプセル／テーパーカプセルメッシュを取得または構築する。
        /// </summary>
        internal Mesh GetOrBuildCapsuleMesh(int slotIndex, SdfPrimitiveType type, float3 radiiOrDims)
        {
            if (slotIndex < 0 || slotIndex >= _primitiveMeshes.Length)
            {
                return null;
            }

            ref CachedPrimitiveMesh cached = ref _primitiveMeshes[slotIndex];
            if (cached.Valid &&
                cached.Mesh != null &&
                cached.Type == type &&
                math.distancesq(cached.RadiiOrDims, radiiOrDims) <= 1e-8f)
            {
                return cached.Mesh;
            }

            float radiusA;
            float radiusB;
            float halfLength;
            if (type == SdfPrimitiveType.TaperedCapsule)
            {
                radiusA = math.max(1e-4f, radiiOrDims.x * SurfaceInsetScale);
                radiusB = math.max(1e-4f, radiiOrDims.y * SurfaceInsetScale);
                halfLength = math.max(0.0f, radiiOrDims.z);
            }
            else
            {
                radiusA = math.max(1e-4f, radiiOrDims.x * SurfaceInsetScale);
                radiusB = radiusA;
                halfLength = math.max(0.0f, radiiOrDims.y);
            }

            if (cached.Mesh == null)
            {
                cached.Mesh = new Mesh
                {
                    name = $"BabinskiDummyBodyPrim_{slotIndex}"
                };
            }

            PopulateTaperedCapsuleMesh(cached.Mesh, radiusA, radiusB, halfLength, CapsuleRadialSegments, CapsuleCapRings);
            cached.Type = type;
            cached.RadiiOrDims = radiiOrDims;
            cached.Valid = true;
            return cached.Mesh;
        }

        internal Mesh EnsureUnitSphereMesh()
        {
            if (_unitSphereMesh == null)
            {
                _unitSphereMesh = BuildUnitSphereMesh(SphereLatSegments, SphereLonSegments);
            }

            return _unitSphereMesh;
        }

        internal void EnsureResources()
        {
            EnsureUnitSphereMesh();

            if (_runtimeMaterial == null && !_litShaderLookupAttempted)
            {
                _litShaderLookupAttempted = true;
                Shader shader = _litShader;
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Lit");
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Simple Lit");
                if (shader == null) shader = Shader.Find("Standard");
                if (shader == null) shader = Shader.Find("Universal Render Pipeline/Unlit");

                if (shader != null)
                {
                    _runtimeMaterial = new Material(shader)
                    {
                        name = "BabinskiDummyMannequinMaterial",
                        hideFlags = HideFlags.HideAndDontSave
                    };
                    UpdateMaterialProperties();
                }
            }

            if (_silhouetteMaterial == null && !_silShaderLookupAttempted)
            {
                _silShaderLookupAttempted = true;
                Shader silShader = _silhouetteShader;
                if (silShader == null) silShader = Shader.Find(BabinskiHairRenderer.SilhouetteBlackShaderName);
                if (silShader == null) silShader = Shader.Find("Universal Render Pipeline/Unlit");

                if (silShader != null)
                {
                    _silhouetteMaterial = new Material(silShader)
                    {
                        name = "BabinskiDummyMannequinSilhouetteMaterial",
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

        private void ResolveReferences()
        {
            if (_runner == null) _runner = GetComponent<PonytailSimulationRunner>();
            if (_hairRenderer == null) _hairRenderer = GetComponent<BabinskiHairRenderer>();
        }

        private void UpdateMaterialProperties()
        {
            if (_runtimeMaterial == null)
            {
                return;
            }

            if (_runtimeMaterial.HasProperty("_BaseColor"))
            {
                _runtimeMaterial.SetColor("_BaseColor", _mannequinColor);
            }
            else if (_runtimeMaterial.HasProperty("_Color"))
            {
                _runtimeMaterial.SetColor("_Color", _mannequinColor);
            }

            if (_runtimeMaterial.HasProperty("_Smoothness"))
            {
                _runtimeMaterial.SetFloat("_Smoothness", _smoothness);
            }
            else if (_runtimeMaterial.HasProperty("_Glossiness"))
            {
                _runtimeMaterial.SetFloat("_Glossiness", _smoothness);
            }

            if (_runtimeMaterial.HasProperty("_Metallic"))
            {
                _runtimeMaterial.SetFloat("_Metallic", 0.0f);
            }
        }

        private static Mesh BuildUnitSphereMesh(int latSegments, int lonSegments)
        {
            int lat = math.max(8, latSegments);
            int lon = math.max(12, lonSegments);
            int vertCount = (lat + 1) * (lon + 1);
            Vector3[] vertices = new Vector3[vertCount];
            Vector3[] normals = new Vector3[vertCount];
            int[] triangles = new int[lat * lon * 6];

            int v = 0;
            for (int y = 0; y <= lat; y++)
            {
                float vFrac = (float)y / lat;
                float phi = (vFrac - 0.5f) * math.PI;
                float cosPhi = math.cos(phi);
                float sinPhi = math.sin(phi);

                for (int x = 0; x <= lon; x++)
                {
                    float uFrac = (float)x / lon;
                    float theta = uFrac * math.PI * 2.0f;
                    Vector3 n = new Vector3(
                        cosPhi * math.cos(theta),
                        sinPhi,
                        cosPhi * math.sin(theta));
                    vertices[v] = n;
                    normals[v] = n;
                    v++;
                }
            }

            int t = 0;
            int stride = lon + 1;
            for (int y = 0; y < lat; y++)
            {
                for (int x = 0; x < lon; x++)
                {
                    int a = y * stride + x;
                    int b = a + 1;
                    int c = a + stride;
                    int d = c + 1;

                    // Unity 外向き (CW front face)
                    triangles[t++] = a;
                    triangles[t++] = c;
                    triangles[t++] = b;
                    triangles[t++] = b;
                    triangles[t++] = c;
                    triangles[t++] = d;
                }
            }

            Mesh mesh = new Mesh
            {
                name = "BabinskiDummyUnitSphere"
            };
            mesh.vertices = vertices;
            mesh.normals = normals;
            mesh.triangles = triangles;
            mesh.RecalculateBounds();
            return mesh;
        }

        private static void PopulateTaperedCapsuleMesh(
            Mesh mesh,
            float radiusA,
            float radiusB,
            float halfLength,
            int radialSegments,
            int capRings)
        {
            int radial = math.max(12, radialSegments);
            int rings = math.max(4, capRings);

            // テーパーカプセルの厳密な外接接線角（cone slope に合わせて半球接合部の法線を滑らかに保つ）
            float sinSlope = 0.0f;
            if (halfLength > 1e-5f)
            {
                sinSlope = math.clamp((radiusA - radiusB) / (2.0f * halfLength), -0.92f, 0.92f);
            }

            float joinPhi = math.asin(sinSlope);
            int ringCount = (rings + 1) * 2;
            int stride = radial + 1;
            Vector3[] vertices = new Vector3[ringCount * stride];
            Vector3[] normals = new Vector3[ringCount * stride];
            int[] triangles = new int[(ringCount - 1) * radial * 6];

            int ringIndex = 0;

            // 下半球（南極 -PI/2 -> 接合角 joinPhi）
            for (int r = 0; r <= rings; r++)
            {
                float frac = (float)r / rings;
                float phi = math.lerp(-0.5f * math.PI, joinPhi, frac);
                WriteLatitudeRing(vertices, normals, ringIndex++, radial, -halfLength, radiusA, phi);
            }

            // 上半球（接合角 joinPhi -> 北極 +PI/2）
            for (int r = 0; r <= rings; r++)
            {
                float frac = (float)r / rings;
                float phi = math.lerp(joinPhi, 0.5f * math.PI, frac);
                WriteLatitudeRing(vertices, normals, ringIndex++, radial, halfLength, radiusB, phi);
            }

            int t = 0;
            for (int r = 0; r < ringCount - 1; r++)
            {
                for (int s = 0; s < radial; s++)
                {
                    int a = r * stride + s;
                    int b = a + 1;
                    int c = a + stride;
                    int d = c + 1;

                    triangles[t++] = a;
                    triangles[t++] = c;
                    triangles[t++] = b;
                    triangles[t++] = b;
                    triangles[t++] = c;
                    triangles[t++] = d;
                }
            }

            mesh.Clear();
            mesh.vertices = vertices;
            mesh.normals = normals;
            mesh.triangles = triangles;
            mesh.RecalculateBounds();
        }

        private static void WriteLatitudeRing(
            Vector3[] vertices,
            Vector3[] normals,
            int ringIndex,
            int radialSegments,
            float centerY,
            float radius,
            float phi)
        {
            float cosPhi = math.cos(phi);
            float sinPhi = math.sin(phi);
            int baseIdx = ringIndex * (radialSegments + 1);

            for (int s = 0; s <= radialSegments; s++)
            {
                float theta = ((float)s / radialSegments) * math.PI * 2.0f;
                Vector3 n = new Vector3(
                    cosPhi * math.cos(theta),
                    sinPhi,
                    cosPhi * math.sin(theta));
                vertices[baseIdx + s] = new Vector3(0.0f, centerY, 0.0f) + n * radius;
                normals[baseIdx + s] = n;
            }
        }

        private static void DestroyObjectSafe(UnityEngine.Object obj)
        {
            if (obj == null)
            {
                return;
            }

            if (Application.isPlaying)
            {
                Destroy(obj);
            }
            else
            {
                DestroyImmediate(obj);
            }
        }
    }
}
