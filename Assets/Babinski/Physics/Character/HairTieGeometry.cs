using System;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// TieFrame 追従プロシージャルヘアゴム（毛量スライダー連動の可変トーラス）の形状パラメータ（SI 単位系 [m]）。
    /// </summary>
    public struct HairTieParams
    {
        /// <summary>現在のポニーテール毛量（ストランド本数、2,000 - 12,000）。</summary>
        public int ActiveStrandCount;

        /// <summary>基準毛量（8,000 本）。</summary>
        public int ReferenceStrandCount;

        /// <summary>基準毛量時のヘアゴム内径 [m]（結び目束半径を確実に内包）。</summary>
        public float BaseInnerRadiusMeters;

        /// <summary>ヘアゴム断面のチューブ半径 [m]。</summary>
        public float TubeMinorRadiusMeters;

        /// <summary>TieFrame ローカル +Z 軸に沿った軸方向オフセット [m]。</summary>
        public float AxialOffsetMeters;

        /// <summary>布ゴム・シュシュ風の微細なギャザー凹凸振幅 [m]。</summary>
        public float ScrunchieRippleAmplitudeMeters;

        /// <summary>周方向の凹凸波数。</summary>
        public int ScrunchieRippleCount;

        /// <summary>トーラス主周方向の分割数。</summary>
        public int RadialSegments;

        /// <summary>トーラス断面チューブ方向の分割数。</summary>
        public int TubeSegments;

        public static HairTieParams Default => new HairTieParams
        {
            ActiveStrandCount = 8000,
            ReferenceStrandCount = 8000,
            BaseInnerRadiusMeters = 0.0135f,
            TubeMinorRadiusMeters = 0.0055f,
            AxialOffsetMeters = -0.0015f,
            ScrunchieRippleAmplitudeMeters = 0.0007f,
            ScrunchieRippleCount = 12,
            RadialSegments = 48,
            TubeSegments = 14
        };

        public HairTieParams Sanitized()
        {
            HairTieParams p = this;
            p.ActiveStrandCount = math.clamp(p.ActiveStrandCount, 500, 24000);
            p.ReferenceStrandCount = math.max(1000, p.ReferenceStrandCount);
            p.BaseInnerRadiusMeters = math.clamp(p.BaseInnerRadiusMeters, 0.006f, 0.040f);
            p.TubeMinorRadiusMeters = math.clamp(p.TubeMinorRadiusMeters, 0.0015f, 0.018f);
            p.AxialOffsetMeters = math.clamp(p.AxialOffsetMeters, -0.020f, 0.020f);

            // 実効内径（innerRadius - rippleAmp）が常に ComputeBundleDiskRadiusMeters（0.82 * innerRadius）を
            // 厳密に上回り、かつ自己交差・チューブ半径のクランプ不連続を防ぐため内径とチューブ半径の双方で制限する。
            float innerRadius = HairTieGeometry.ComputeInnerRadiusMeters(
                p.ActiveStrandCount,
                p.BaseInnerRadiusMeters,
                p.ReferenceStrandCount);
            float maxRippleByTube = math.min(
                p.TubeMinorRadiusMeters * 0.45f,
                math.max(0.0f, p.TubeMinorRadiusMeters - 0.0005f));
            float maxRippleByInner = innerRadius * 0.12f;
            float maxRipple = math.min(maxRippleByTube, maxRippleByInner);
            float rawRipple = math.isfinite(p.ScrunchieRippleAmplitudeMeters) ? p.ScrunchieRippleAmplitudeMeters : 0.0f;
            p.ScrunchieRippleAmplitudeMeters = math.clamp(rawRipple, 0.0f, maxRipple);

            p.RadialSegments = math.clamp(p.RadialSegments, 8, 64);
            p.TubeSegments = math.clamp(p.TubeSegments, 6, 32);

            // 頂点位置と解析法線の位相エイリアシング（全頂点で sin(k*phi)=0 となる等）を防ぐため、
            // 1 波あたり最低 3 頂点以上（RadialSegments >= 3 * ScrunchieRippleCount）を構造的に強制する。
            int maxRippleCount = math.min(32, p.RadialSegments / 3);
            p.ScrunchieRippleCount = math.clamp(p.ScrunchieRippleCount, 0, maxRippleCount);
            return p;
        }
    }

    /// <summary>
    /// 毛量スライダー連動の可変トーラス・プロシージャルヘアゴムの純粋 C# ジオメトリ生成器（UnityEngine 非依存）。
    /// TieFrame ローカル座標系（+Z 軸を毛束の立ち上がり方向、XY 平面をゴム輪面）で頂点・法線・UV・三角形を生成する。
    /// </summary>
    public static class HairTieGeometry
    {
        /// <summary>
        /// 毛量（ストランド本数）から断面積比例則 sqrt(N / N_ref) でヘアゴム内径 [m] を算出する。
        /// </summary>
        public static float ComputeInnerRadiusMeters(
            int activeStrandCount,
            float baseInnerRadiusMeters = 0.0135f,
            int referenceStrandCount = 8000)
        {
            float safeBase = math.clamp(baseInnerRadiusMeters, 0.006f, 0.040f);
            float ratio = (float)math.max(500, activeStrandCount) / math.max(1000, referenceStrandCount);
            float scale = math.clamp(math.sqrt(ratio), 0.74f, 1.32f);
            return safeBase * scale;
        }

        /// <summary>
        /// 毛量に応じたベース髪・ガイドロッド根元の推奨収束ディスク半径 [m] を返す（常にヘアゴム実効内径より小さく保つ）。
        /// </summary>
        public static float ComputeBundleDiskRadiusMeters(
            int activeStrandCount,
            float baseInnerRadiusMeters = 0.0135f,
            int referenceStrandCount = 8000)
        {
            return ComputeInnerRadiusMeters(activeStrandCount, baseInnerRadiusMeters, referenceStrandCount) * 0.82f;
        }

        /// <summary>
        /// 指定パラメータ（Sanitized 適用後）に対するトーラス頂点数および三角形インデックス数を返す。
        /// </summary>
        public static void GetTorusMeshCounts(
            in HairTieParams rawParams,
            out int vertexCount,
            out int triangleIndexCount)
        {
            HairTieParams p = rawParams.Sanitized();
            vertexCount = (p.RadialSegments + 1) * (p.TubeSegments + 1);
            triangleIndexCount = p.RadialSegments * p.TubeSegments * 6;
        }

        /// <summary>
        /// TieFrame ローカル空間の可変トーラス・メッシュデータ（頂点・単位法線・UV・三角形インデックス）を生成する。
        /// </summary>
        public static void GenerateTorusMeshData(
            in HairTieParams rawParams,
            out float3[] vertices,
            out float3[] normals,
            out float2[] uvs,
            out int[] triangles)
        {
            GetTorusMeshCounts(rawParams, out int vertCount, out int triIndexCount);
            vertices = new float3[vertCount];
            normals = new float3[vertCount];
            uvs = new float2[vertCount];
            triangles = new int[triIndexCount];
            FillTorusMeshData(rawParams, vertices, normals, uvs, triangles);
        }

        /// <summary>
        /// 事前確保済み配列へ TieFrame ローカル空間の可変トーラス頂点・単位法線（および任意で UV・三角形インデックス）を
        /// Zero-GC でインプレース上書きする。
        /// </summary>
        public static void FillTorusMeshData(
            in HairTieParams rawParams,
            float3[] vertices,
            float3[] normals,
            float2[] uvs = null,
            int[] triangles = null)
        {
            HairTieParams p = rawParams.Sanitized();
            float innerRadius = ComputeInnerRadiusMeters(p.ActiveStrandCount, p.BaseInnerRadiusMeters, p.ReferenceStrandCount);
            float tubeRadius = p.TubeMinorRadiusMeters;
            float majorRadius = innerRadius + tubeRadius;

            int radialCount = p.RadialSegments;
            int tubeCount = p.TubeSegments;
            int vertCount = (radialCount + 1) * (tubeCount + 1);
            int triIndexCount = radialCount * tubeCount * 6;

            if (vertices == null || vertices.Length < vertCount)
            {
                throw new ArgumentException($"vertices array length must be at least {vertCount}.", nameof(vertices));
            }

            if (normals == null || normals.Length < vertCount)
            {
                throw new ArgumentException($"normals array length must be at least {vertCount}.", nameof(normals));
            }

            if (uvs != null && uvs.Length < vertCount)
            {
                throw new ArgumentException($"uvs array length must be at least {vertCount}.", nameof(uvs));
            }

            if (triangles != null && triangles.Length < triIndexCount)
            {
                throw new ArgumentException($"triangles array length must be at least {triIndexCount}.", nameof(triangles));
            }

            const float twoPi = 2.0f * math.PI;
            int vIdx = 0;
            bool writeUvs = uvs != null;
            bool hasRipple = p.ScrunchieRippleCount > 0 && p.ScrunchieRippleAmplitudeMeters > 0.0f;

            for (int i = 0; i <= radialCount; i++)
            {
                float u = (float)i / radialCount;
                float phi = u * twoPi;
                float cosPhi = math.cos(phi);
                float sinPhi = math.sin(phi);

                float3 radialDir = new float3(cosPhi, sinPhi, 0.0f);
                float3 phiTangent = new float3(-sinPhi, cosPhi, 0.0f);

                float ripple = 0.0f;
                float dRippleDPhi = 0.0f;
                if (hasRipple)
                {
                    float rippleArg = phi * p.ScrunchieRippleCount;
                    ripple = p.ScrunchieRippleAmplitudeMeters * math.sin(rippleArg);
                    dRippleDPhi = p.ScrunchieRippleAmplitudeMeters * p.ScrunchieRippleCount * math.cos(rippleArg);
                }

                float localTubeR = tubeRadius + ripple;
                float3 ringCenter = radialDir * majorRadius + new float3(0.0f, 0.0f, p.AxialOffsetMeters);

                for (int j = 0; j <= tubeCount; j++)
                {
                    float v = (float)j / tubeCount;
                    float theta = v * twoPi;
                    float cosTheta = math.cos(theta);
                    float sinTheta = math.sin(theta);

                    float3 tubeRadial = radialDir * cosTheta + new float3(0.0f, 0.0f, sinTheta);
                    float3 pos = ringCenter + tubeRadial * localTubeR;

                    // 変位後曲面 P(phi, theta) = (R + r(phi)cos(theta)) e_r + (z0 + r(phi)sin(theta)) e_z の
                    // 接線ベクトル外積 P_phi x P_theta / r(phi) = (R + r(phi)cos(theta)) * tubeRadial - r'(phi) * e_phi
                    float ringRadiusAtVertex = majorRadius + localTubeR * cosTheta;
                    float3 normal = math.normalizesafe(ringRadiusAtVertex * tubeRadial - dRippleDPhi * phiTangent, tubeRadial);

                    vertices[vIdx] = pos;
                    normals[vIdx] = normal;
                    if (writeUvs)
                    {
                        uvs[vIdx] = new float2(u, v);
                    }

                    vIdx++;
                }
            }

            if (triangles != null)
            {
                int tIdx = 0;
                int ringStride = tubeCount + 1;

                for (int i = 0; i < radialCount; i++)
                {
                    for (int j = 0; j < tubeCount; j++)
                    {
                        int a = i * ringStride + j;
                        int b = (i + 1) * ringStride + j;
                        int c = (i + 1) * ringStride + (j + 1);
                        int d = i * ringStride + (j + 1);

                        triangles[tIdx++] = a;
                        triangles[tIdx++] = b;
                        triangles[tIdx++] = c;

                        triangles[tIdx++] = a;
                        triangles[tIdx++] = c;
                        triangles[tIdx++] = d;
                    }
                }
            }
        }
    }
}
