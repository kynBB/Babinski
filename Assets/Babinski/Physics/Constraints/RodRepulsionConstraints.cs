using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// ガイドロッド間（16〜24本）のソフト体積保存反発（半径テーパ r(u)）と
    /// 湿り気連動・運動量保存型の毛束間クーロン摩擦。
    /// 固定サイズ空間ハッシュ（PonytailState 事前確保バッファ）と
    /// 接触多重度によるヤコビ正規化（多本数密集時の反発発散防止）により完全 Zero-GC で実行する。
    /// </summary>
    public static class RodRepulsionConstraints
    {
        private const float MinCellSize = 0.01f;
        private const float DistanceEpsilon = 1.0e-7f;
        private const float TangentialEpsilon = 1.0e-9f;
        private const int HashMask = PonytailState.SpatialHashBucketCount - 1;

        /// <summary>
        /// 全ガイドロッド間のソフト反発および毛束間クーロン摩擦を射影する。
        /// 単一ペア接触（contactCount == 1）では指定 relaxation とコンプライアンスを厳密保持し、
        /// 16〜24 本束の多重接触時は最大接触多重度で反発係数をソフト化して爆発を防ぐ。
        /// </summary>
        public static void Project(
            PonytailState state,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation = 0.5f)
        {
            if (state.RodCount < 2 || state.MaxCollisionRadius <= 0.0f)
            {
                return;
            }

            float cellSize = math.max(MinCellSize, 2.0f * state.MaxCollisionRadius);
            float invCellSize = 1.0f / cellSize;

            // 空間ハッシュヘッドと接触多重度カウンタを初期化（Zero-GC）
            for (int b = 0; b < PonytailState.SpatialHashBucketCount; b++)
            {
                state.SpatialHashHeads[b] = -1;
            }

            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                state.SpatialHashContactCounts[i] = 0;
            }

            // 固定粒子（InvMass == 0）を含む全粒子を空間ハッシュへ登録し、自由粒子と他ロッド固定粒子間の反発を成立させる
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 0; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    int3 cell = (int3)math.floor(state.Positions[nodeIdx] * invCellSize);
                    state.SpatialHashCellCoords[nodeIdx] = cell;
                    int bucket = HashCell(cell);
                    state.SpatialHashNext[nodeIdx] = state.SpatialHashHeads[bucket];
                    state.SpatialHashHeads[bucket] = nodeIdx;
                }
            }

            int nodesPerRod = state.NodesPerRod;

            // Pass 1: 各粒子の同時オーバーラップ多重度をカウント（多本数密集時の過大押し出し・連鎖爆発を防止）
            for (int rodA = 0; rodA < state.RodCount - 1; rodA++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(rodA, i);
                    float wA = state.InvMasses[idxA];
                    float rA = state.CollisionRadii[idxA];
                    float3 xA = state.Positions[idxA];
                    int3 baseCell = state.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = state.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = state.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;

                                    if (rodB > rodA && math.all(state.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        float wSum = wA + state.InvMasses[idxB];
                                        float minDist = rA + state.CollisionRadii[idxB];
                                        if (wSum > 0.0f && minDist > 0.0f)
                                        {
                                            float distSq = math.lengthsq(state.Positions[idxB] - xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                state.SpatialHashContactCounts[idxA]++;
                                                state.SpatialHashContactCounts[idxB]++;
                                            }
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            float alphaTilde = math.max(0.0f, config.RodRepulsionCompliance) / (dt * dt);
            float muHair = math.max(0.0f, config.HairFriction) * profile.EffectiveHairCohesionScale;
            float baseRelax = math.clamp(relaxation, 0.05f, 1.0f);

            // Pass 2: 接触多重度で正規化したソフト反発と運動量保存クーロン摩擦を射影
            for (int rodA = 0; rodA < state.RodCount - 1; rodA++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(rodA, i);
                    float wA = state.InvMasses[idxA];
                    int countA = state.SpatialHashContactCounts[idxA];
                    if (countA <= 0)
                    {
                        continue;
                    }

                    int3 baseCell = state.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = state.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = state.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;

                                    if (rodB > rodA && math.all(state.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        int contactMult = math.max(1, math.max(countA, state.SpatialHashContactCounts[idxB]));
                                        float effectiveRelax = baseRelax / contactMult;
                                        ResolveNodePair(state, idxA, idxB, rodA, rodB, wA, alphaTilde, muHair, effectiveRelax);
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }
        }

        private static void ResolveNodePair(
            PonytailState state,
            int idxA,
            int idxB,
            int rodA,
            int rodB,
            float wA,
            float alphaTilde,
            float muHair,
            float relaxation)
        {
            float wB = state.InvMasses[idxB];
            float wSum = wA + wB;
            if (wSum <= 0.0f)
            {
                return;
            }

            float minDist = state.CollisionRadii[idxA] + state.CollisionRadii[idxB];
            if (minDist <= 0.0f)
            {
                return;
            }

            float3 xA = state.Positions[idxA];
            float3 xB = state.Positions[idxB];
            float3 delta = xB - xA;
            float distSq = math.lengthsq(delta);

            if (distSq >= minDist * minDist)
            {
                return;
            }

            float dist;
            float3 normal;
            if (distSq > DistanceEpsilon * DistanceEpsilon)
            {
                dist = math.sqrt(distSq);
                normal = delta / dist;
            }
            else
            {
                // 完全重複時はロッド番号差に基づく決定論的方向へ分離（NaN 防止）
                dist = 0.0f;
                float angle = (rodA * 1.6180339f + rodB * 2.3999632f);
                normal = math.normalize(new float3(math.cos(angle), 0.1f, math.sin(angle)));
            }

            float penetration = minDist - dist;
            float denom = wSum + alphaTilde;
            if (denom <= 1.0e-20f)
            {
                return;
            }

            // ソフト体積保存反発（XPBD × 接触多重度ヤコビ正規化）
            float dLambda = (penetration / denom) * relaxation;
            float3 pushA = -wA * dLambda * normal;
            float3 pushB = wB * dLambda * normal;

            xA += pushA;
            xB += pushB;

            // 毛束間クーロン摩擦（湿り気連動・運動量保存配分）
            if (muHair > 0.0f)
            {
                float deltaD = wSum * dLambda;
                float3 dxA = xA - state.PrevPositions[idxA];
                float3 dxB = xB - state.PrevPositions[idxB];
                float3 dxRel = dxB - dxA;
                float3 dxTang = dxRel - math.dot(dxRel, normal) * normal;
                float dTang = math.length(dxTang);

                if (dTang > TangentialEpsilon && deltaD > 0.0f)
                {
                    float scale = math.min(1.0f, (muHair * deltaD) / dTang);
                    float3 corrTang = dxTang * scale;
                    float invWSum = 1.0f / wSum;

                    xA += (wA * invWSum) * corrTang;
                    xB -= (wB * invWSum) * corrTang;
                }
            }

            if (wA > 0.0f)
            {
                state.Positions[idxA] = xA;
            }

            if (wB > 0.0f)
            {
                state.Positions[idxB] = xB;
            }
        }

        private static int HashCell(int3 cell)
        {
            unchecked
            {
                int h = (cell.x * 73856093) ^ (cell.y * 19349663) ^ (cell.z * 83492791);
                return h & HashMask;
            }
        }
    }
}
