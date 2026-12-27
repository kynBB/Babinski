using System;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// 頭皮サンプリング点の解剖学的領域区分（Issue #14 の動的集束ベース髪ルート計画で使用）。
    /// </summary>
    public enum ScalpRegion : byte
    {
        Unknown = 0,
        Hairline = 1,
        Crown = 2,
        SideLeft = 3,
        SideRight = 4,
        Occiput = 5
    }

    /// <summary>
    /// 頭皮メッシュの抽出方式。
    /// </summary>
    public enum ScalpMaskMode : byte
    {
        VertexColorChannel = 0,
        UvRect = 1,
        GeometricHeadCap = 2,
        VertexColorAndUv = 3
    }

    /// <summary>
    /// 頭部ボーンローカル空間で表現された単一の頭皮サンプリング点（SI 単位系 [m]）。
    /// </summary>
    public struct ScalpSamplePoint
    {
        public float3 LocalPosition;
        public float3 LocalNormal;
        public float2 ScalpUv;
        public float MaskWeight;
        public ScalpRegion Region;
    }

    /// <summary>
    /// 頭皮メッシュ（UV / 頂点カラーマスク / 幾何キャップ）からのサンプリング抽出設定。
    /// </summary>
    public struct ScalpExtractionConfig
    {
        public ScalpMaskMode MaskMode;

        /// <summary>VertexColorChannel 使用時のチャンネル番号（0:R, 1:G, 2:B, 3:A）。</summary>
        public int VertexColorChannel;
        public float MaskThreshold;

        /// <summary>UV マスク矩形（UvRect / VertexColorAndUv で使用）。</summary>
        public float2 UvMin;
        public float2 UvMax;

        /// <summary>頭部ボーンローカル空間の頭楕円球パラメータ（領域分類・幾何キャップ抽出用）。</summary>
        public float3 HeadCenterLocal;
        public float3 HeadRadiiLocal;

        /// <summary>幾何キャップ抽出時の最低仰角 [deg]（顔面・顎を除外）。</summary>
        public float MinElevationDegrees;
        /// <summary>顔面（+Z 側）除外用の正規化 Z 上限（前額生え際まで許可）。</summary>
        public float MaxFrontNormalizedZ;

        /// <summary>抽出目標サンプル点数。</summary>
        public int TargetSampleCount;
        public uint SeedSalt;

        public static ScalpExtractionConfig Default => new ScalpExtractionConfig
        {
            MaskMode = ScalpMaskMode.VertexColorChannel,
            VertexColorChannel = 0,
            MaskThreshold = 0.5f,
            UvMin = new float2(0.0f, 0.5f),
            UvMax = new float2(1.0f, 1.0f),
            HeadCenterLocal = BodySdfFitProfile.DefaultHs2.HeadLocalCenter,
            HeadRadiiLocal = BodySdfFitProfile.DefaultHs2.HeadRadii,
            MinElevationDegrees = -32.0f,
            MaxFrontNormalizedZ = 0.78f,
            TargetSampleCount = 64,
            SeedSalt = 0x5CA19001u
        };
    }

    /// <summary>
    /// 頭皮サンプリングデータ供給インターフェース（Issue #14 のベース髪生成器が参照する抽象契約）。
    /// </summary>
    public interface IScalpMeshSource
    {
        bool HasValidScalpSamples { get; }
        int SampleCount { get; }
        float3 HeadCenterLocal { get; }
        float3 HeadRadiiLocal { get; }

        /// <summary>
        /// 抽出済みの頭部ボーンローカル頭皮サンプル配列を返す。
        /// </summary>
        ScalpSamplePoint[] GetScalpSamples();
    }

    /// <summary>
    /// 頭皮メッシュ（頂点配列・法線・UV・頂点カラー・三角形インデックス）から
    /// 面積重み付き・決定論的に頭皮サンプル点を抽出する純粋 C# サンプラ（UnityEngine 非依存）。
    /// </summary>
    public static class ScalpMeshSampler
    {
        /// <summary>
        /// 頭部ローカル空間へ変換済みのメッシュデータから頭皮サンプリング点を抽出する。
        /// </summary>
        public static ScalpSamplePoint[] ExtractSamples(
            float3[] localVertices,
            float3[] localNormals,
            float2[] uvs,
            float4[] vertexColors,
            int[] triangles,
            in ScalpExtractionConfig config)
        {
            if (localVertices == null || triangles == null || localVertices.Length == 0 || triangles.Length < 3)
            {
                return Array.Empty<ScalpSamplePoint>();
            }

            int targetCount = math.max(1, config.TargetSampleCount);
            int triCount = triangles.Length / 3;
            bool hasNormals = localNormals != null && localNormals.Length == localVertices.Length;
            bool hasUvs = uvs != null && uvs.Length == localVertices.Length;
            bool hasColors = vertexColors != null && vertexColors.Length == localVertices.Length;

            float[] cumulativeAreas = new float[triCount];
            int[] validTriIndices = new int[triCount];
            float[] validTriWeights = new float[triCount];
            int validCount = 0;
            float totalArea = 0.0f;

            for (int t = 0; t < triCount; t++)
            {
                int i0 = triangles[t * 3];
                int i1 = triangles[t * 3 + 1];
                int i2 = triangles[t * 3 + 2];
                if ((uint)i0 >= (uint)localVertices.Length ||
                    (uint)i1 >= (uint)localVertices.Length ||
                    (uint)i2 >= (uint)localVertices.Length)
                {
                    continue;
                }

                float3 v0 = localVertices[i0];
                float3 v1 = localVertices[i1];
                float3 v2 = localVertices[i2];
                float area = 0.5f * math.length(math.cross(v1 - v0, v2 - v0));
                if (area <= 1e-9f || !math.isfinite(area))
                {
                    continue;
                }

                float3 centroid = (v0 + v1 + v2) * (1.0f / 3.0f);
                float2 uvCenter = hasUvs ? (uvs[i0] + uvs[i1] + uvs[i2]) * (1.0f / 3.0f) : float2.zero;
                float4 colorCenter = hasColors ? (vertexColors[i0] + vertexColors[i1] + vertexColors[i2]) * (1.0f / 3.0f) : float4.zero;

                float maskWeight = EvaluateTriangleMaskWeight(
                    centroid,
                    uvCenter,
                    colorCenter,
                    hasUvs,
                    hasColors,
                    config);

                if (maskWeight <= 0.0f)
                {
                    continue;
                }

                totalArea += area * maskWeight;
                validTriIndices[validCount] = t;
                validTriWeights[validCount] = maskWeight;
                cumulativeAreas[validCount] = totalArea;
                validCount++;
            }

            if (validCount == 0 || totalArea <= 1e-9f)
            {
                return Array.Empty<ScalpSamplePoint>();
            }

            ScalpSamplePoint[] results = new ScalpSamplePoint[targetCount];
            float3 headCenter = config.HeadCenterLocal;
            float3 headRadii = math.max(config.HeadRadiiLocal, new float3(0.03f));

            for (int s = 0; s < targetCount; s++)
            {
                // 面積の層化サンプリングで頭皮全体へ均一に分布させる
                uint h0 = Hash((uint)s ^ config.SeedSalt);
                uint h1 = Hash(h0 ^ 0x9E3779B9u);
                uint h2 = Hash(h1 ^ 0x85EBCA6Bu);

                float stratumU = (s + HashToUnitFloat(h0)) / targetCount;
                float areaTarget = stratumU * totalArea;
                int slot = BinarySearchCumulative(cumulativeAreas, validCount, areaTarget);
                int triIdx = validTriIndices[slot];

                int i0 = triangles[triIdx * 3];
                int i1 = triangles[triIdx * 3 + 1];
                int i2 = triangles[triIdx * 3 + 2];

                // 三角形内一様重心座標
                float r1 = math.sqrt(HashToUnitFloat(h1));
                float r2 = HashToUnitFloat(h2);
                float w0 = 1.0f - r1;
                float w1 = r1 * (1.0f - r2);
                float w2 = r1 * r2;

                float3 pos = localVertices[i0] * w0 + localVertices[i1] * w1 + localVertices[i2] * w2;
                float3 fallbackNormal = math.normalizesafe(
                    math.cross(localVertices[i1] - localVertices[i0], localVertices[i2] - localVertices[i0]),
                    math.normalizesafe(pos - headCenter, new float3(0.0f, 1.0f, 0.0f)));

                float3 normal = hasNormals
                    ? math.normalizesafe(localNormals[i0] * w0 + localNormals[i1] * w1 + localNormals[i2] * w2, fallbackNormal)
                    : fallbackNormal;

                // 法線が頭部中心から内側を向いていた場合は外向きへ補正
                if (math.dot(normal, pos - headCenter) < 0.0f)
                {
                    normal = -normal;
                }

                float2 uv = hasUvs
                    ? uvs[i0] * w0 + uvs[i1] * w1 + uvs[i2] * w2
                    : ComputeSphericalScalpUv(pos, headCenter, headRadii);

                results[s] = new ScalpSamplePoint
                {
                    LocalPosition = pos,
                    LocalNormal = normal,
                    ScalpUv = uv,
                    MaskWeight = validTriWeights[slot],
                    Region = ClassifyRegion(pos, headCenter, headRadii)
                };
            }

            return results;
        }

        /// <summary>
        /// 実メッシュ未配置時・単体テスト用の解析的頭楕円球キャップ頭皮サンプルを生成する。
        /// 生え際（前額）・頭頂・左右側頭部・後頭部をバランス良くカバーする。
        /// </summary>
        public static ScalpSamplePoint[] GenerateSyntheticHeadCapSamples(
            float3 headCenterLocal,
            float3 headRadiiLocal,
            int targetSampleCount = 64,
            uint seedSalt = 0x5CA19001u)
        {
            int count = math.max(8, targetSampleCount);
            float3 radii = math.max(headRadiiLocal, new float3(0.03f));
            ScalpSamplePoint[] samples = new ScalpSamplePoint[count];

            const float goldenAngle = 2.39996323f;
            int generated = 0;
            int attempt = 0;

            while (generated < count && attempt < count * 8)
            {
                uint h = Hash((uint)attempt ^ seedSalt);
                // u が 1.0 を超えても frac で頭頂〜後頭部うなじ帯を巡回させ、y < -0.48 への張り付き打ち切りを防ぐ
                float u = math.frac((attempt + 0.5f) / (count * 1.45f));
                attempt++;

                // 半球上部〜後頭部うなじ（-0.46 <= y <= 0.995）をカバーする Fibonacci 球面サンプリング
                float y = math.clamp(1.0f - u * 1.46f, -0.46f, 0.995f);
                float ringR = math.sqrt(math.max(0.0f, 1.0f - y * y));
                float theta = attempt * goldenAngle + (HashToUnitFloat(h) - 0.5f) * 0.12f;
                float x = math.sin(theta) * ringR;
                float z = math.cos(theta) * ringR;

                // 顔面（前側 +Z かつ眉ラインより下）を除外して生え際・こめかみ・後頭部の自然な輪郭を形成
                float hairlineMinY = math.lerp(-0.48f, 0.42f, math.smoothstep(-0.20f, 0.72f, z));
                if (y < hairlineMinY || z > 0.80f)
                {
                    continue;
                }

                float3 unitDir = math.normalize(new float3(x, y, z));
                float3 localPos = headCenterLocal + unitDir * radii;
                float3 localNormal = math.normalizesafe(unitDir / radii, unitDir);

                samples[generated] = new ScalpSamplePoint
                {
                    LocalPosition = localPos,
                    LocalNormal = localNormal,
                    ScalpUv = ComputeSphericalScalpUv(localPos, headCenterLocal, radii),
                    MaskWeight = 1.0f,
                    Region = ClassifyRegion(localPos, headCenterLocal, radii)
                };
                generated++;
            }

            if (generated < count)
            {
                Array.Resize(ref samples, generated);
            }

            return samples;
        }

        /// <summary>
        /// 頭部ローカル座標を楕円球正規化座標系で解剖学的領域（生え際／頭頂／左右側頭／後頭）へ分類する。
        /// </summary>
        public static ScalpRegion ClassifyRegion(float3 localPos, float3 headCenterLocal, float3 headRadiiLocal)
        {
            float3 radii = math.max(headRadiiLocal, new float3(0.03f));
            float3 rel = math.normalizesafe((localPos - headCenterLocal) / radii, new float3(0.0f, 1.0f, 0.0f));

            if (rel.y >= 0.68f)
            {
                return ScalpRegion.Crown;
            }

            if (rel.z >= 0.35f)
            {
                return ScalpRegion.Hairline;
            }

            if (rel.z <= -0.35f)
            {
                return ScalpRegion.Occiput;
            }

            return rel.x < 0.0f ? ScalpRegion.SideLeft : ScalpRegion.SideRight;
        }

        private static float EvaluateTriangleMaskWeight(
            float3 centroid,
            float2 uvCenter,
            float4 colorCenter,
            bool hasUvs,
            bool hasColors,
            in ScalpExtractionConfig config)
        {
            float colorWeight = 1.0f;
            if (config.MaskMode == ScalpMaskMode.VertexColorChannel || config.MaskMode == ScalpMaskMode.VertexColorAndUv)
            {
                if (!hasColors)
                {
                    return 0.0f;
                }

                float channelValue = ExtractChannel(colorCenter, config.VertexColorChannel);
                if (channelValue < config.MaskThreshold)
                {
                    return 0.0f;
                }

                colorWeight = math.saturate(channelValue);
            }

            if (config.MaskMode == ScalpMaskMode.UvRect || config.MaskMode == ScalpMaskMode.VertexColorAndUv)
            {
                if (!hasUvs)
                {
                    return 0.0f;
                }

                if (uvCenter.x < config.UvMin.x || uvCenter.x > config.UvMax.x ||
                    uvCenter.y < config.UvMin.y || uvCenter.y > config.UvMax.y)
                {
                    return 0.0f;
                }
            }

            if (config.MaskMode == ScalpMaskMode.GeometricHeadCap)
            {
                float3 radii = math.max(config.HeadRadiiLocal, new float3(0.03f));
                float3 rel = math.normalizesafe((centroid - config.HeadCenterLocal) / radii, float3.zero);
                float elevDeg = math.degrees(math.asin(math.clamp(rel.y, -1.0f, 1.0f)));
                float frontMinY = math.lerp(-0.45f, 0.35f, math.smoothstep(-0.15f, 0.72f, rel.z));
                if (elevDeg < config.MinElevationDegrees || rel.y < frontMinY || rel.z > config.MaxFrontNormalizedZ)
                {
                    return 0.0f;
                }
            }

            return colorWeight;
        }

        private static float ExtractChannel(float4 color, int channel)
        {
            switch (channel)
            {
                case 0: return color.x;
                case 1: return color.y;
                case 2: return color.z;
                case 3: return color.w;
                default: return color.x;
            }
        }

        private static float2 ComputeSphericalScalpUv(float3 pos, float3 headCenter, float3 headRadii)
        {
            float3 rel = math.normalizesafe((pos - headCenter) / headRadii, new float3(0.0f, 1.0f, 0.0f));
            float u = math.atan2(rel.x, -rel.z) / (2.0f * math.PI) + 0.5f;
            float v = math.asin(math.clamp(rel.y, -1.0f, 1.0f)) / math.PI + 0.5f;
            return new float2(math.saturate(u), math.saturate(v));
        }

        private static int BinarySearchCumulative(float[] cumulative, int count, float target)
        {
            int lo = 0;
            int hi = count - 1;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (cumulative[mid] < target)
                {
                    lo = mid + 1;
                }
                else
                {
                    hi = mid;
                }
            }

            return lo;
        }

        private static uint Hash(uint x)
        {
            x ^= x >> 16;
            x *= 0x7FEB352Du;
            x ^= x >> 15;
            x *= 0x846CA68Bu;
            x ^= x >> 16;
            return x;
        }

        private static float HashToUnitFloat(uint h)
        {
            return (h & 0x00FFFFFFu) * (1.0f / 16777216.0f);
        }
    }
}
