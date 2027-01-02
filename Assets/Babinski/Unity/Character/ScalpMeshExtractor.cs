using System;
using Babinski.Physics.Character;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// HS2 素体の頭部メッシュ（SkinnedMeshRenderer / MeshFilter）から
    /// UV マスク・頂点カラーマスク・サブメッシュ・幾何キャップを用いて頭皮サンプリング点を抽出するコンポーネント。
    ///
    /// IScalpMeshSource を実装し、Issue #14（頭頂部ベース髪の動的集束ストランド生成）へ
    /// 頭部ボーンローカル空間のサンプリング点群を供給する。
    /// </summary>
    public sealed class ScalpMeshExtractor : MonoBehaviour, IScalpMeshSource
    {
        public const int MinTargetSampleCount = 16;
        public const int MaxTargetSampleCount = 256;

        public enum VertexColorChannel
        {
            Red = 0,
            Green = 1,
            Blue = 2,
            Alpha = 3
        }

        [Header("Source References")]
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;
        [SerializeField] private SkinnedMeshRenderer _skinnedHeadRenderer;
        [SerializeField] private MeshFilter _staticHeadMeshFilter;
        [SerializeField] private Transform _headBoneOverride;
        [SerializeField] private int _submeshIndex = -1;

        [Header("Scalp Mask Criteria")]
        [SerializeField] private ScalpMaskMode _maskMode = ScalpMaskMode.GeometricHeadCap;
        [SerializeField] private VertexColorChannel _vertexColorChannel = VertexColorChannel.Red;
        [Range(0.05f, 1.0f)]
        [SerializeField] private float _maskThreshold = 0.5f;
        [SerializeField] private int _uvChannelIndex = 0;
        [SerializeField] private Rect _scalpUvRect = new Rect(0.0f, 0.5f, 1.0f, 0.5f);
        [Range(-60.0f, 30.0f)]
        [SerializeField] private float _minCapElevationDegrees = -32.0f;
        [Range(0.20f, 1.0f)]
        [SerializeField] private float _maxFrontNormalizedZ = 0.78f;

        [Header("Sampling & Fallback")]
        [Range(MinTargetSampleCount, MaxTargetSampleCount)]
        [SerializeField] private int _targetSampleCount = 64;
        [SerializeField] private bool _fallbackToSyntheticEllipsoid = true;
        [SerializeField] private bool _drawScalpGizmos = false;

        private ScalpSamplePoint[] _cachedSamples = Array.Empty<ScalpSamplePoint>();
        private bool _hasAttemptedExtraction;
        private bool _isUsingSyntheticFallback;
        private string _lastExtractionError = string.Empty;

        public bool HasValidScalpSamples => _cachedSamples != null && _cachedSamples.Length > 0;
        public bool HasAttemptedExtraction => _hasAttemptedExtraction;
        public bool IsUsingSyntheticFallback => _isUsingSyntheticFallback;
        public string LastExtractionError => _lastExtractionError;
        public int SampleCount => _cachedSamples != null ? _cachedSamples.Length : 0;
        public SkinnedMeshRenderer SkinnedHeadRenderer => _skinnedHeadRenderer;
        public int SubmeshIndex => _submeshIndex;

        public void Configure(
            Hs2CharacterRigBinding rigBinding,
            SkinnedMeshRenderer skinnedHeadRenderer,
            int submeshIndex = -1,
            ScalpMaskMode maskMode = ScalpMaskMode.GeometricHeadCap,
            int targetSampleCount = 96)
        {
            _rigBinding = rigBinding;
            _skinnedHeadRenderer = skinnedHeadRenderer;
            _submeshIndex = submeshIndex;
            _maskMode = maskMode;
            _targetSampleCount = math.clamp(targetSampleCount, MinTargetSampleCount, MaxTargetSampleCount);
            InvalidateCache();
        }

        /// <summary>
        /// 非髪 SkinnedMeshRenderer 群から最適な頭皮抽出ソース（HairBack/Scalp サブメッシュ最優先）を探索する。
        /// </summary>
        public static bool TryFindBestScalpMeshSource(
            GameObject characterRoot,
            out SkinnedMeshRenderer renderer,
            out int submeshIndex)
        {
            renderer = null;
            submeshIndex = -1;
            if (characterRoot == null)
            {
                return false;
            }

            SkinnedMeshRenderer[] smrs = characterRoot.GetComponentsInChildren<SkinnedMeshRenderer>(includeInactive: true);
            SkinnedMeshRenderer priority2 = null;
            SkinnedMeshRenderer priority3 = null;

            for (int i = 0; i < smrs.Length; i++)
            {
                SkinnedMeshRenderer smr = smrs[i];
                if (smr == null || smr.sharedMesh == null || Hs2CharacterRigBinding.IsLegacyHairRenderer(smr))
                {
                    continue;
                }

                Mesh mesh = smr.sharedMesh;
                Material[] mats = smr.sharedMaterials;
                if (mats != null)
                {
                    for (int s = 0; s < mats.Length && s < mesh.subMeshCount; s++)
                    {
                        Material mat = mats[s];
                        if (mat == null || string.IsNullOrEmpty(mat.name))
                        {
                            continue;
                        }

                        string lowerMat = mat.name.ToLowerInvariant();
                        if ((lowerMat.Contains("hairback") || lowerMat.Contains("scalp")) &&
                            mesh.GetIndexCount(s) >= 3)
                        {
                            renderer = smr;
                            submeshIndex = s;
                            return true;
                        }
                    }
                }

                string lowerName = smr.name != null ? smr.name.ToLowerInvariant() : string.Empty;
                if (priority2 == null &&
                    (lowerName.Contains("head") || lowerName.Contains("body") || lowerName.Contains("face")))
                {
                    priority2 = smr;
                }

                if (priority3 == null && smr.enabled && mesh.vertexCount > 0)
                {
                    priority3 = smr;
                }
            }

            if (priority2 != null)
            {
                renderer = priority2;
                submeshIndex = -1;
                return true;
            }

            if (priority3 != null)
            {
                renderer = priority3;
                submeshIndex = -1;
                return true;
            }

            return false;
        }

        public float3 HeadCenterLocal => _rigBinding != null
            ? _rigBinding.FitProfile.HeadLocalCenter
            : BodySdfFitProfile.DefaultHs2.HeadLocalCenter;

        public float3 HeadRadiiLocal => _rigBinding != null
            ? _rigBinding.FitProfile.HeadRadii
            : BodySdfFitProfile.DefaultHs2.HeadRadii;

        public ScalpSamplePoint[] GetScalpSamples()
        {
            if (!_hasAttemptedExtraction)
            {
                ExtractNow();
            }

            return _cachedSamples;
        }

        /// <summary>
        /// 抽出済みキャッシュと試行済みフラグをクリアし、次回の GetScalpSamples() で再抽出させる。
        /// </summary>
        public void InvalidateCache()
        {
            _hasAttemptedExtraction = false;
            _isUsingSyntheticFallback = false;
            _lastExtractionError = string.Empty;
            _cachedSamples = Array.Empty<ScalpSamplePoint>();
        }

        /// <summary>
        /// 構成済みメッシュ（またはフォールバック楕円球）から頭皮サンプリング点を再抽出する。
        /// </summary>
        public ScalpSamplePoint[] ExtractNow()
        {
            _hasAttemptedExtraction = true;
            _isUsingSyntheticFallback = false;
            _lastExtractionError = string.Empty;

            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }

            ScalpExtractionConfig config = BuildConfig();
            Mesh sourceMesh = null;
            Transform meshTransform = null;
            Mesh bakedTempMesh = null;

            try
            {
                if (_skinnedHeadRenderer != null && _skinnedHeadRenderer.sharedMesh != null)
                {
                    bakedTempMesh = new Mesh { name = "BabinskiScalpBakedTemp" };
                    // Unity の BakeMesh(mesh, true) は lossyScale を相殺してローカル単位へ戻すため、localToWorldMatrix 乗算で実ワールドメートル座標になる（二重スケールしない）
                    _skinnedHeadRenderer.BakeMesh(bakedTempMesh, true);
                    sourceMesh = bakedTempMesh;
                    meshTransform = _skinnedHeadRenderer.transform;
                }
                else if (_staticHeadMeshFilter != null && _staticHeadMeshFilter.sharedMesh != null)
                {
                    sourceMesh = _staticHeadMeshFilter.sharedMesh;
                    meshTransform = _staticHeadMeshFilter.transform;
                }

                if (sourceMesh != null && !sourceMesh.isReadable)
                {
                    _lastExtractionError =
                        $"[Babinski ScalpMeshExtractor] Mesh '{sourceMesh.name}' is not readable (Read/Write disabled in Model Importer). Enable Read/Write to extract real scalp samples.";
                    Debug.LogError(_lastExtractionError, this);
                    _cachedSamples = Array.Empty<ScalpSamplePoint>();
                }
                else if (sourceMesh != null && sourceMesh.vertexCount > 0)
                {
                    _cachedSamples = ExtractFromUnityMesh(sourceMesh, meshTransform, config);
                }
                else
                {
                    _cachedSamples = Array.Empty<ScalpSamplePoint>();
                }

                if ((_cachedSamples == null || _cachedSamples.Length == 0) && _fallbackToSyntheticEllipsoid)
                {
                    _isUsingSyntheticFallback = true;
                    _cachedSamples = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                        config.HeadCenterLocal,
                        config.HeadRadiiLocal,
                        config.TargetSampleCount,
                        config.SeedSalt);
                }
            }
            finally
            {
                if (bakedTempMesh != null)
                {
                    if (Application.isPlaying)
                    {
                        Destroy(bakedTempMesh);
                    }
                    else
                    {
                        DestroyImmediate(bakedTempMesh);
                    }
                }
            }

            return _cachedSamples;
        }

        private void Awake()
        {
            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }
        }

        private ScalpExtractionConfig BuildConfig()
        {
            return new ScalpExtractionConfig
            {
                MaskMode = _maskMode,
                VertexColorChannel = (int)_vertexColorChannel,
                MaskThreshold = math.clamp(_maskThreshold, 0.01f, 1.0f),
                UvMin = new float2(_scalpUvRect.xMin, _scalpUvRect.yMin),
                UvMax = new float2(_scalpUvRect.xMax, _scalpUvRect.yMax),
                HeadCenterLocal = HeadCenterLocal,
                HeadRadiiLocal = HeadRadiiLocal,
                MinElevationDegrees = _minCapElevationDegrees,
                MaxFrontNormalizedZ = _maxFrontNormalizedZ,
                TargetSampleCount = math.clamp(_targetSampleCount, MinTargetSampleCount, MaxTargetSampleCount),
                SeedSalt = 0x5CA19001u
            };
        }

        private ScalpSamplePoint[] ExtractFromUnityMesh(
            Mesh mesh,
            Transform meshTransform,
            in ScalpExtractionConfig config)
        {
            if (mesh == null || !mesh.isReadable)
            {
                return Array.Empty<ScalpSamplePoint>();
            }

            Transform headBone = ResolveHeadBone();
            bool hasSpaceTransform = headBone != null && meshTransform != null;
            Matrix4x4 meshToWorld = Matrix4x4.identity;
            Matrix4x4 meshNormalMatrix = Matrix4x4.identity;
            Quaternion invHeadRot = Quaternion.identity;
            Vector3 headWorldPos = Vector3.zero;
            if (hasSpaceTransform)
            {
                // BodySdfBoneRigBuilder / ScalpBaseHairController はスケール非適用の頭ボーン姿勢（pos + rot * local）で評価する
                meshToWorld = meshTransform.localToWorldMatrix;
                meshNormalMatrix = Mathf.Abs(meshToWorld.determinant) > 1e-12f
                    ? meshToWorld.inverse.transpose
                    : meshToWorld;
                invHeadRot = Quaternion.Inverse(headBone.rotation);
                headWorldPos = headBone.position;
            }
            else
            {
                string reason = headBone == null ? "head bone is unresolved" : "mesh Transform is null";
                _lastExtractionError =
                    $"[Babinski ScalpMeshExtractor] Cannot convert mesh '{mesh.name}' into head-bone local space because {reason}. Falling back to identity transform; assign Hs2CharacterRigBinding or HeadBoneOverride.";
                Debug.LogWarning(_lastExtractionError, this);
            }

            Vector3[] rawVerts = mesh.vertices;
            Vector3[] rawNormals = mesh.normals;
            Color[] rawColors = mesh.colors;

            int vCount = rawVerts.Length;
            float3[] localVerts = new float3[vCount];
            float3[] localNormals = rawNormals != null && rawNormals.Length == vCount ? new float3[vCount] : null;
            float4[] colors = rawColors != null && rawColors.Length == vCount ? new float4[vCount] : null;

            for (int i = 0; i < vCount; i++)
            {
                Vector3 p;
                if (hasSpaceTransform)
                {
                    Vector3 worldV = meshToWorld.MultiplyPoint3x4(rawVerts[i]);
                    p = invHeadRot * (worldV - headWorldPos);
                }
                else
                {
                    p = rawVerts[i];
                }

                localVerts[i] = new float3(p.x, p.y, p.z);

                if (localNormals != null)
                {
                    Vector3 n;
                    if (hasSpaceTransform)
                    {
                        Vector3 worldN = meshNormalMatrix.MultiplyVector(rawNormals[i]);
                        n = (invHeadRot * worldN).normalized;
                    }
                    else
                    {
                        n = rawNormals[i].normalized;
                    }

                    localNormals[i] = new float3(n.x, n.y, n.z);
                }

                if (colors != null)
                {
                    Color c = rawColors[i];
                    colors[i] = new float4(c.r, c.g, c.b, c.a);
                }
            }

            float2[] uvs = null;
            var uvList = new System.Collections.Generic.List<Vector2>(vCount);
            mesh.GetUVs(math.clamp(_uvChannelIndex, 0, 7), uvList);
            if (uvList.Count == vCount)
            {
                uvs = new float2[vCount];
                for (int i = 0; i < vCount; i++)
                {
                    uvs[i] = new float2(uvList[i].x, uvList[i].y);
                }
            }

            int[] triangles = (_submeshIndex >= 0 && _submeshIndex < mesh.subMeshCount)
                ? mesh.GetTriangles(_submeshIndex)
                : mesh.triangles;

            return ScalpMeshSampler.ExtractSamples(localVerts, localNormals, uvs, colors, triangles, config);
        }

        private Transform ResolveHeadBone()
        {
            if (_headBoneOverride != null)
            {
                return _headBoneOverride;
            }

            return _rigBinding != null ? _rigBinding.HeadBone : null;
        }

        private void OnDrawGizmosSelected()
        {
            if (!_drawScalpGizmos || _cachedSamples == null || _cachedSamples.Length == 0)
            {
                return;
            }

            Transform headBone = ResolveHeadBone();
            Vector3 headPos = headBone != null ? headBone.position : transform.position;
            Quaternion headRot = headBone != null ? headBone.rotation : transform.rotation;

            for (int i = 0; i < _cachedSamples.Length; i++)
            {
                ScalpSamplePoint sample = _cachedSamples[i];
                Gizmos.color = GetRegionGizmoColor(sample.Region);
                Vector3 posW = headPos + headRot * new Vector3(sample.LocalPosition.x, sample.LocalPosition.y, sample.LocalPosition.z);
                Vector3 normW = (headRot * new Vector3(sample.LocalNormal.x, sample.LocalNormal.y, sample.LocalNormal.z)).normalized;
                Gizmos.DrawSphere(posW, 0.0035f);
                Gizmos.DrawLine(posW, posW + normW * 0.012f);
            }
        }

        private static Color GetRegionGizmoColor(ScalpRegion region)
        {
            switch (region)
            {
                case ScalpRegion.Hairline: return Color.yellow;
                case ScalpRegion.Crown: return Color.cyan;
                case ScalpRegion.SideLeft: return Color.green;
                case ScalpRegion.SideRight: return Color.magenta;
                case ScalpRegion.Occiput: return new Color(1.0f, 0.55f, 0.15f);
                default: return Color.white;
            }
        }
    }
}
