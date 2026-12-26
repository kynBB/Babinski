using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// ガイドロッド間（16〜24本）のソフト体積保存反発（半径テーパ r(u)）と
    /// 湿り気連動・運動量保存型の毛束間クーロン摩擦。
    /// 固定サイズ空間ハッシュ（PonytailState 事前確保バッファ）により完全 Zero-GC で実行する。
    /// </summary>
    public static class RodRepulsionConstraints
    {
        private const float MinCellSize = 0.01f;
        private const float DistanceEpsilon = 1.0e-7f;
        private const float TangentialEpsilon = 1.0e-9f;
        private const int HashMask = PonytailState.SpatialHashBucketCount - 1;

        /// <summary>
        /// 全ガイドロッド間のソフト反発および毛束間クーロン摩擦を射影する。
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

            // 空間ハッシュヘッドを -1 で初期化（Zero-GC）
            for (int b = 0; b < PonytailState.SpatialHashBucketCount; b++)
            {
                state.SpatialHashHeads[b] = -1;
            }

            // 全自由粒子を空間ハッシュへ登録
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[nodeIdx] <= 0.0f)
                    {
                        state.SpatialHashNext[nodeIdx] = -1;
                        continue;
                    }

                    int3 cell = (int3)math.floor(state.Positions[nodeIdx] * invCellSize);
                    state.SpatialHashCellCoords[nodeIdx] = cell;
                    int bucket = HashCell(cell);
                    state.SpatialHashNext[nodeIdx] = state.SpatialHashHeads[bucket];
                    state.SpatialHashHeads[bucket] = nodeIdx;
                }
            }

            float alphaTilde = math.max(0.0f, config.RodRepulsionCompliance) / (dt * dt);
            float muHair = math.max(0.0f, config.HairFriction) * profile.EffectiveHairCohesionScale;
            float relax = math.clamp(relaxation, 0.05f, 1.0f);
            int nodesPerRod = state.NodesPerRod;

            // 各自由粒子 A に対し 27 近傍セルを探索し、rodB > rodA のペアのみ 1 回ずつ処理
            for (int rodA = 0; rodA < state.RodCount - 1; rodA++)
            {
                for (int i = 1; i < nodesPerRod; i++)
                {
                    int idxA = state.GetNodeIndex(rodA, i);
                    float wA = state.InvMasses[idxA];
                    if (wA <= 0.0f)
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

                                    // 同一ロッド除外・重複ペア除外・ハッシュ衝突セル除外
                                    if (rodB > rodA && math.all(state.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        ResolveNodePair(state, idxA, idxB, rodA, rodB, wA, alphaTilde, muHair, relax);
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

            // ソフト体積保存反発（XPBD）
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

            state.Positions[idxA] = xA;
            state.Positions[idxB] = xB;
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
