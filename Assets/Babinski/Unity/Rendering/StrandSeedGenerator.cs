using Babinski.Physics.Character;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// ガイドロッド配置から決定論的かつ空間均等な StrandSeedGpu 配列を生成するユーティリティ。
    /// 先頭から任意の activeStrandCount（2,000〜12,000）を切り出しても、全ガイドロッドと
    /// ほつれ毛（3〜6%）が偏りなく分布する層化（Stratified / Interleaved）順で並べる。
    /// </summary>
    public static class StrandSeedGenerator
    {
        private const float GoldenAngleRadians = 2.39996323f; // pi * (3 - sqrt(5))
        private const float TwoPi = 6.28318530718f;

        /// <summary>
        /// 指定した最大ストランド本数分の StrandSeedGpu を Zero-GC で出力配列へ書き込む。
        /// </summary>
        public static void GeneratePonytailSeeds(
            NativeArray<StrandSeedGpu> outputSeeds,
            int rodCount,
            NativeArray<float3> rodRootOffsets,
            float flyawayRatio = 0.045f,
            uint seedSalt = 0x51A7D00Du)
        {
            if (!outputSeeds.IsCreated || outputSeeds.Length == 0)
            {
                return;
            }

            GeneratePonytailSeedsSlice(
                outputSeeds,
                0,
                outputSeeds.Length,
                rodCount,
                rodRootOffsets,
                flyawayRatio,
                seedSalt);
        }

        /// <summary>
        /// 出力配列の指定スライス [startIndex, startIndex + count) へポニーテール本体の StrandSeedGpu を書き込む。
        /// </summary>
        public static void GeneratePonytailSeedsSlice(
            NativeArray<StrandSeedGpu> outputSeeds,
            int startIndex,
            int count,
            int rodCount,
            NativeArray<float3> rodRootOffsets,
            float flyawayRatio = 0.045f,
            uint seedSalt = 0x51A7D00Du)
        {
            if (!outputSeeds.IsCreated || count <= 0 || startIndex < 0 || startIndex + count > outputSeeds.Length)
            {
                return;
            }

            int safeRodCount = math.max(1, rodCount);
            float clampedFlyawayRatio = math.clamp(flyawayRatio, 0.03f, 0.06f);
            bool hasRootOffsets = rodRootOffsets.IsCreated && rodRootOffsets.Length >= safeRodCount;

            // 各ガイドロッドに最も近い隣接ガイドロッド（補間用）を事前決定（NativeArray<int> Temp で Zero-GC）
            NativeArray<int> nearestNeighbor = new NativeArray<int>(safeRodCount, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            try
            {
                for (int r = 0; r < safeRodCount; r++)
                {
                    if (safeRodCount == 1)
                    {
                        nearestNeighbor[r] = 0;
                        continue;
                    }

                    if (!hasRootOffsets)
                    {
                        nearestNeighbor[r] = (r + 1) % safeRodCount;
                        continue;
                    }

                    float3 origin = rodRootOffsets[r];
                    int bestIdx = (r + 1) % safeRodCount;
                    float bestDistSq = float.PositiveInfinity;

                    for (int other = 0; other < safeRodCount; other++)
                    {
                        if (other == r)
                        {
                            continue;
                        }

                        float distSq = math.lengthsq(rodRootOffsets[other] - origin);
                        if (distSq < bestDistSq)
                        {
                            bestDistSq = distSq;
                            bestIdx = other;
                        }
                    }

                    nearestNeighbor[r] = bestIdx;
                }

                // 層化ラウンドロビンで先頭 N 本（2,000〜12,000）を常に均等分布させる
                int totalStrands = count;
                int strandsPerRod = (totalStrands + safeRodCount - 1) / safeRodCount;

                for (int s = 0; s < totalStrands; s++)
                {
                    int layerIndex = s / safeRodCount;
                    int rodSlot = s % safeRodCount;

                    // 層ごとに開始ロッドを互いに素なオフセットでずらし、先頭切り出しの空間バイアスを抑える
                    int primaryRod = (rodSlot + layerIndex * 7) % safeRodCount;
                    int secondaryRod = nearestNeighbor[primaryRod];

                    uint h0 = Hash((uint)s ^ seedSalt);
                    uint h1 = Hash(h0 ^ 0x9E3779B9u);
                    uint h2 = Hash(h1 ^ 0x85EBCA6Bu);
                    uint h3 = Hash(h2 ^ 0xC2B2AE35u);

                    float u0 = HashToUnitFloat(h0);
                    float u1 = HashToUnitFloat(h1);
                    float u2 = HashToUnitFloat(h2);
                    float u3 = HashToUnitFloat(h3);
                    float u4 = HashToUnitFloat(Hash(h3 ^ 0x27D4EB2Fu));
                    float u5 = HashToUnitFloat(Hash(h0 ^ 0x165667B1u));

                    // ほつれ毛（Flyaway: 3〜6%）も先頭任意本数で均一比率になるよう Van der Corput / ハッシュで判定
                    float flyawaySample = RadicalInverseBase2((uint)(s + 1));
                    bool isFlyaway = flyawaySample < clampedFlyawayRatio;

                    // ガイド断面（単位円盤）内の Vogel 螺旋＋微小ジッタ配置
                    float radialRank = (layerIndex + 0.5f) / math.max(1, strandsPerRod);
                    float diskRadius = math.sqrt(math.clamp(radialRank * 0.85f + u0 * 0.15f, 0.0f, 1.0f));
                    if (isFlyaway)
                    {
                        // ほつれ毛は毛束外周寄りへ配置
                        diskRadius = math.lerp(0.72f, 1.0f, u0);
                    }

                    float diskAngle = (layerIndex * GoldenAngleRadians) + (u1 - 0.5f) * 0.45f;
                    float2 localOffset = new float2(math.cos(diskAngle), math.sin(diskAngle)) * diskRadius;

                    // 隣接ガイドへのブレンド重み（乾燥時に自然な連続ボリュームを形成）
                    float guideBlend = safeRodCount > 1
                        ? (isFlyaway ? math.lerp(0.0f, 0.12f, u2) : math.lerp(0.05f, 0.42f, u2))
                        : 0.0f;

                    // 毛先の自然な不揃いとレイヤー（外周側をわずかに短くして柔らかい毛先シルエットを作る）
                    float lengthScale = isFlyaway
                        ? math.lerp(0.86f, 1.03f, u3)
                        : math.clamp(math.lerp(0.84f, 1.04f, u3) - diskRadius * 0.04f, 0.82f, 1.04f);

                    // 主束への引き寄せ強度（ほつれ毛は弱め）
                    float clumpWeight = isFlyaway
                        ? math.lerp(0.15f, 0.35f, u4)
                        : math.lerp(0.65f, 1.35f, u4);

                    // 微うねり位相・振幅
                    float frizzPhase = u5 * TwoPi;
                    float frizzAmp = isFlyaway
                        ? math.lerp(1.15f, 1.85f, u1)
                        : math.lerp(0.45f, 1.25f, u1);

                    // リボン幅の個体差（ほつれ毛はやや細め）
                    float widthScale = isFlyaway
                        ? math.lerp(0.65f, 0.85f, u2)
                        : math.lerp(0.82f, 1.18f, u2);

                    outputSeeds[startIndex + s] = new StrandSeedGpu
                    {
                        PrimaryGuideId = (uint)primaryRod,
                        SecondaryGuideId = (uint)secondaryRod,
                        GuideBlend = guideBlend,
                        LengthScale = lengthScale,
                        RootLocalOffset = localOffset,
                        ClumpWeight = clumpWeight,
                        FrizzPhase = frizzPhase,
                        FrizzAmp = frizzAmp,
                        RegionFlag = StrandSeedGpu.RegionPonytail,
                        StrandFlags = isFlyaway ? StrandSeedGpu.FlagFlyaway : 0u,
                        WidthScale = widthScale
                    };
                }
            }
            finally
            {
                nearestNeighbor.Dispose();
            }
        }

        /// <summary>
        /// 頭頂部ベース髪（RegionScalpBase）用の StrandSeedGpu を出力配列スライスへ決定論的に生成する。
        /// 頭皮サンプル間の最近傍ガイドと滑らかに補間し、生え際〜結び目まで隙間なく覆う。
        /// </summary>
        public static void GenerateScalpBaseSeeds(
            NativeArray<StrandSeedGpu> outputSeeds,
            int startIndex,
            int count,
            int baseGuideStartId,
            ScalpSamplePoint[] scalpSamples,
            uint seedSalt = 0xBA5E4A1Du)
        {
            if (!outputSeeds.IsCreated || count <= 0 || startIndex < 0 || startIndex + count > outputSeeds.Length)
            {
                return;
            }

            int curveCount = scalpSamples != null ? scalpSamples.Length : 0;
            if (curveCount <= 0)
            {
                return;
            }

            const int maxNeighbors = 4;
            int neighborCount = math.min(maxNeighbors, curveCount - 1);
            NativeArray<int> nearestNeighbors = new NativeArray<int>(curveCount * maxNeighbors, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            try
            {
                for (int c = 0; c < curveCount; c++)
                {
                    int rowBase = c * maxNeighbors;
                    if (neighborCount <= 0)
                    {
                        nearestNeighbors[rowBase + 0] = c;
                        nearestNeighbors[rowBase + 1] = c;
                        nearestNeighbors[rowBase + 2] = c;
                        nearestNeighbors[rowBase + 3] = c;
                        continue;
                    }

                    float3 pos = scalpSamples[c].LocalPosition;
                    int idx0 = c, idx1 = c, idx2 = c, idx3 = c;
                    float d0 = float.PositiveInfinity;
                    float d1 = float.PositiveInfinity;
                    float d2 = float.PositiveInfinity;
                    float d3 = float.PositiveInfinity;

                    for (int other = 0; other < curveCount; other++)
                    {
                        if (other == c)
                        {
                            continue;
                        }

                        float distSq = math.distancesq(scalpSamples[other].LocalPosition, pos);
                        if (distSq < d0)
                        {
                            d3 = d2; idx3 = idx2;
                            d2 = d1; idx2 = idx1;
                            d1 = d0; idx1 = idx0;
                            d0 = distSq; idx0 = other;
                        }
                        else if (distSq < d1)
                        {
                            d3 = d2; idx3 = idx2;
                            d2 = d1; idx2 = idx1;
                            d1 = distSq; idx1 = other;
                        }
                        else if (distSq < d2)
                        {
                            d3 = d2; idx3 = idx2;
                            d2 = distSq; idx2 = other;
                        }
                        else if (distSq < d3)
                        {
                            d3 = distSq; idx3 = other;
                        }
                    }

                    nearestNeighbors[rowBase + 0] = idx0;
                    nearestNeighbors[rowBase + 1] = neighborCount > 1 ? idx1 : idx0;
                    nearestNeighbors[rowBase + 2] = neighborCount > 2 ? idx2 : idx0;
                    nearestNeighbors[rowBase + 3] = neighborCount > 3 ? idx3 : idx0;
                }

                for (int s = 0; s < count; s++)
                {
                    int curveLocal = s % curveCount;
                    int layer = s / curveCount;
                    int neighborLocal = neighborCount > 0
                        ? nearestNeighbors[curveLocal * maxNeighbors + (layer % neighborCount)]
                        : curveLocal;

                    uint h0 = Hash((uint)s ^ seedSalt);
                    uint h1 = Hash(h0 ^ 0x9E3779B9u);
                    uint h2 = Hash(h1 ^ 0x85EBCA6Bu);
                    uint h3 = Hash(h2 ^ 0xC2B2AE35u);

                    float u0 = HashToUnitFloat(h0);
                    float u1 = HashToUnitFloat(h1);
                    float u2 = HashToUnitFloat(h2);
                    float u3 = HashToUnitFloat(h3);

                    // 頭表接線方向（X）へ広く・法線方向（Y）へ薄く分布させ、頭皮の透けを抑える
                    float2 localOffset = new float2((u0 * 2.0f - 1.0f), (u1 * 2.0f - 1.0f) * 0.45f);
                    float guideBlend = neighborCount > 0 ? math.lerp(0.0f, 0.65f, u2) : 0.0f;

                    outputSeeds[startIndex + s] = new StrandSeedGpu
                    {
                        PrimaryGuideId = (uint)(baseGuideStartId + curveLocal),
                        SecondaryGuideId = (uint)(baseGuideStartId + neighborLocal),
                        GuideBlend = guideBlend,
                        LengthScale = 1.0f,
                        RootLocalOffset = localOffset,
                        ClumpWeight = math.lerp(0.55f, 1.10f, u3),
                        FrizzPhase = u1 * TwoPi,
                        FrizzAmp = math.lerp(0.30f, 0.85f, u2),
                        RegionFlag = StrandSeedGpu.RegionScalpBase,
                        StrandFlags = 0u,
                        WidthScale = math.lerp(0.92f, 1.24f, u0)
                    };
                }
            }
            finally
            {
                nearestNeighbors.Dispose();
            }
        }

        /// <summary>
        /// 前髪・サイドバング（RegionScalpBase | FlagBangs）用の StrandSeedGpu を出力配列スライスへ決定論的に生成する。
        /// 毛束間の空間をまたぐ補間膜が出ないよう PrimaryGuideId == SecondaryGuideId（GuideBlend = 0）で各束に独立配置する。
        /// </summary>
        public static void GenerateFrontBangsSeedsSlice(
            NativeArray<StrandSeedGpu> outputSeeds,
            int startIndex,
            int count,
            int bangsGuideStartId,
            int bangsCurveCount,
            uint seedSalt = 0xB4A95001u)
        {
            if (!outputSeeds.IsCreated || count <= 0 || bangsCurveCount <= 0 ||
                startIndex < 0 || startIndex > outputSeeds.Length || count > outputSeeds.Length - startIndex)
            {
                return;
            }

            int strandsPerLock = (count + bangsCurveCount - 1) / bangsCurveCount;
            for (int s = 0; s < count; s++)
            {
                int lockLocal = s % bangsCurveCount;
                int layer = s / bangsCurveCount;
                uint guideId = (uint)(bangsGuideStartId + lockLocal);

                uint h0 = Hash((uint)s ^ seedSalt);
                uint h1 = Hash(h0 ^ 0x9E3779B9u);
                uint h2 = Hash(h1 ^ 0x85EBCA6Bu);
                uint h3 = Hash(h2 ^ 0xC2B2AE35u);

                float u0 = HashToUnitFloat(h0);
                float u1 = HashToUnitFloat(h1);
                float u2 = HashToUnitFloat(h2);
                float u3 = HashToUnitFloat(h3);

                // 層化横分布で束幅内を均一に埋め、厚み方向（Y）のばらつきを抑えて滑らかなアニメ調毛束にする
                float stratumX = ((layer + u0) / math.max(1, strandsPerLock)) * 2.0f - 1.0f;
                float edgeSoften = 1.0f - 0.14f * stratumX * stratumX;
                float yArch = math.sqrt(math.max(0.0f, 1.0f - stratumX * stratumX)) * 0.50f + (u1 - 0.5f) * 0.24f;
                float2 localOffset = new float2(stratumX * edgeSoften, math.clamp(yArch, -0.35f, 0.90f));

                float lengthScale = math.lerp(0.90f, 1.03f, u2) - math.abs(stratumX) * 0.07f;
                lengthScale = math.clamp(lengthScale, 0.84f, 1.04f);

                outputSeeds[startIndex + s] = new StrandSeedGpu
                {
                    PrimaryGuideId = guideId,
                    SecondaryGuideId = guideId,
                    GuideBlend = 0.0f,
                    LengthScale = lengthScale,
                    RootLocalOffset = localOffset,
                    ClumpWeight = math.lerp(0.85f, 1.35f, u3),
                    FrizzPhase = u1 * TwoPi,
                    FrizzAmp = math.lerp(0.25f, 0.70f, u0),
                    RegionFlag = StrandSeedGpu.RegionScalpBase,
                    StrandFlags = StrandSeedGpu.FlagBangs,
                    WidthScale = math.lerp(0.85f, 1.15f, u3)
                };
            }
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

        private static float RadicalInverseBase2(uint bits)
        {
            bits = (bits << 16) | (bits >> 16);
            bits = ((bits & 0x55555555u) << 1) | ((bits & 0xAAAAAAAAu) >> 1);
            bits = ((bits & 0x33333333u) << 2) | ((bits & 0xCCCCCCCCu) >> 2);
            bits = ((bits & 0x0F0F0F0Fu) << 4) | ((bits & 0xF0F0F0F0u) >> 4);
            bits = ((bits & 0x00FF00FFu) << 8) | ((bits & 0xFF00FF00u) >> 8);
            return bits * 2.3283064365386963e-10f;
        }
    }
}
