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
                int totalStrands = outputSeeds.Length;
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

                    // 毛先の自然な不揃い [0.88, 1.04]
                    float lengthScale = isFlyaway
                        ? math.lerp(0.88f, 1.02f, u3)
                        : math.lerp(0.90f, 1.04f, u3);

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

                    outputSeeds[s] = new StrandSeedGpu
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
