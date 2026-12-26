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
            RadialSegments = 24,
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
            p.ScrunchieRippleAmplitudeMeters = math.clamp(p.ScrunchieRippleAmplitudeMeters, 0.0f, p.TubeMinorRadiusMeters * 0.45f);
            p.ScrunchieRippleCount = math.clamp(p.ScrunchieRippleCount, 0, 32);
            p.RadialSegments = math.clamp(p.RadialSegments, 8, 64);
            p.TubeSegments = math.clamp(p.TubeSegments, 6, 32);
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
        /// 毛量に応じたベース髪・ガイドロッド根元の推奨収束ディスク半径 [m] を返す（常にヘアゴム内径より小さく保つ）。
        /// </summary>
        public static float ComputeBundleDiskRadiusMeters(
            int activeStrandCount,
            float baseInnerRadiusMeters = 0.0135f,
            int referenceStrandCount = 8000)
        {
            return ComputeInnerRadiusMeters(activeStrandCount, baseInnerRadiusMeters, referenceStrandCount) * 0.82f;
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
            HairTieParams p = rawParams.Sanitized();
            float innerRadius = ComputeInnerRadiusMeters(p.ActiveStrandCount, p.BaseInnerRadiusMeters, p.ReferenceStrandCount);
            float tubeRadius = p.TubeMinorRadiusMeters;
            float majorRadius = innerRadius + tubeRadius;

            int radialCount = p.RadialSegments;
            int tubeCount = p.TubeSegments;
            int vertCount = (radialCount + 1) * (tubeCount + 1);

            vertices = new float3[vertCount];
            normals = new float3[vertCount];
            uvs = new float2[vertCount];

            const float twoPi = 2.0f * math.PI;
            int vIdx = 0;

            for (int i = 0; i <= radialCount; i++)
            {
                float u = (float)i / radialCount;
                float phi = u * twoPi;
                float cosPhi = math.cos(phi);
                float sinPhi = math.sin(phi);

                float3 radialDir = new float3(cosPhi, sinPhi, 0.0f);
                float ripple = p.ScrunchieRippleCount > 0
                    ? p.ScrunchieRippleAmplitudeMeters * math.sin(phi * p.ScrunchieRippleCount)
                    : 0.0f;
                float localTubeR = math.max(0.001f, tubeRadius + ripple);
                float3 ringCenter = radialDir * majorRadius + new float3(0.0f, 0.0f, p.AxialOffsetMeters);

                for (int j = 0; j <= tubeCount; j++)
                {
                    float v = (float)j / tubeCount;
                    float theta = v * twoPi;
                    float cosTheta = math.cos(theta);
                    float sinTheta = math.sin(theta);

                    float3 normal = math.normalize(radialDir * cosTheta + new float3(0.0f, 0.0f, sinTheta));
                    float3 pos = ringCenter + normal * localTubeR;

                    vertices[vIdx] = pos;
                    normals[vIdx] = normal;
                    uvs[vIdx] = new float2(u, v);
                    vIdx++;
                }
            }

            int triIndexCount = radialCount * tubeCount * 6;
            triangles = new int[triIndexCount];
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
