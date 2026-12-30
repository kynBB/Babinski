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
    /// <remarks>
    /// Managed / BurstJob は <c>PonytailStateBuffers</c> 経由で同一の <c>internal static</c> カーネルを共有する。
    /// 将来の性能最適化で精度変更を行う場合は、
    /// <c>BurstSolverEquivalenceTests</c>・<c>CollisionAndFrictionTests</c> および <c>PhysicsCoreStabilityTests</c> を再検証すること。
    /// </remarks>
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
        /// 重なりがゼロの場合は Pass 2 を早期スキップし、実際に位置更新があった場合のみ true を返す。
        /// </summary>
        public static bool Project(
            PonytailState state,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation = 0.5f)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            return Project(ref buffers, in profile, in config, dt, relaxation);
        }

        internal static bool Project(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation = 0.5f)
        {
            if (buffers.RodCount < 2 || buffers.MaxCollisionRadius <= 0.0f)
            {
                return false;
            }

            PopulateSpatialHash(ref buffers);
            for (int i = 0; i < buffers.TotalNodeCount; i++)
            {
                buffers.SpatialHashContactCounts[i] = 0;
            }

            int nodesPerRod = buffers.NodesPerRod;
            bool anyOverlap = false;

            // Pass 1: 各粒子の同時オーバーラップ多重度をカウント（多本数密集時の過大押し出し・連鎖爆発を防止）
            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    float rA = buffers.CollisionRadii[idxA];
                    float3 xA = buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;

                                    if (rodB > rodA && math.all(buffers.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)buffers.InvMasses[idxB];
                                        double minDist = (double)rA + (double)buffers.CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)buffers.Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                buffers.SpatialHashContactCounts[idxA]++;
                                                buffers.SpatialHashContactCounts[idxB]++;
                                                anyOverlap = true;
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

            if (!anyOverlap)
            {
                return false;
            }

            float alphaTilde = (float)(math.max(0.0, (double)config.RodRepulsionCompliance) / ((double)dt * (double)dt));
            float muHair = (float)(math.max(0.0, (double)config.HairFriction) * (double)profile.EffectiveHairCohesionScale);
            float baseRelax = math.clamp(relaxation, 0.05f, 1.0f);
            bool anyMoved = false;

            // Pass 2: 接触多重度で正規化したソフト反発と運動量保存クーロン摩擦を射影
            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    int countA = buffers.SpatialHashContactCounts[idxA];
                    if (countA <= 0)
                    {
                        continue;
                    }

                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;

                                    if (rodB > rodA && math.all(buffers.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        int contactMult = math.max(1, math.max(countA, buffers.SpatialHashContactCounts[idxB]));
                                        float effectiveRelax = baseRelax / contactMult;
                                        if (ResolveNodePair(ref buffers, idxA, idxB, rodA, rodB, wA, alphaTilde, muHair, effectiveRelax))
                                        {
                                            anyMoved = true;
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            return anyMoved;
        }

        /// <summary>
        /// 指定した許容重なり率 maxAllowedOverlapRatio = (minDist - dist) / minDist を超える
        /// ロッド間重なりが（minLocalNodeIndex 以降の自由節点に）存在するかを空間ハッシュで高速判定する。
        /// ComputeMaxPairwiseOverlapRatio と同一の倍精度中間演算を用い、閾値超過ペアを発見した時点で早期終了する。
        /// </summary>
        public static bool HasExcessiveOverlap(
            PonytailState state,
            float maxAllowedOverlapRatio,
            int minLocalNodeIndex = 2)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            return HasExcessiveOverlap(ref buffers, maxAllowedOverlapRatio, minLocalNodeIndex);
        }

        internal static bool HasExcessiveOverlap(
            ref PonytailStateBuffers buffers,
            float maxAllowedOverlapRatio,
            int minLocalNodeIndex = 2)
        {
            if (buffers.RodCount < 2 || buffers.MaxCollisionRadius <= 0.0f)
            {
                return false;
            }

            PopulateSpatialHash(ref buffers);
            int nodesPerRod = buffers.NodesPerRod;
            int startNode = math.clamp(minLocalNodeIndex, 1, nodesPerRod);

            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                for (int i = startNode; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    float rA = buffers.CollisionRadii[idxA];
                    float3 xA = buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;
                                    int localB = idxB - rodB * nodesPerRod;

                                    if (rodB > rodA &&
                                        localB >= startNode &&
                                        math.all(buffers.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)buffers.InvMasses[idxB];
                                        double minDist = (double)rA + (double)buffers.CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)buffers.Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                float ratio = (float)((minDist - math.sqrt(distSq)) / minDist);
                                                if (!math.isfinite(ratio) || ratio > maxAllowedOverlapRatio)
                                                {
                                                    return true;
                                                }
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

            return false;
        }

        /// <summary>
        /// minLocalNodeIndex 以降の異ロッド粒子ペアにおける最大相対重なり率 (minDist - dist) / minDist を計測する。
        /// </summary>
        public static float ComputeMaxPairwiseOverlapRatio(PonytailState state, int minLocalNodeIndex = 1)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            return ComputeMaxPairwiseOverlapRatio(ref buffers, minLocalNodeIndex);
        }

        internal static float ComputeMaxPairwiseOverlapRatio(ref PonytailStateBuffers buffers, int minLocalNodeIndex = 1)
        {
            if (buffers.RodCount < 2 || buffers.MaxCollisionRadius <= 0.0f)
            {
                return 0.0f;
            }

            PopulateSpatialHash(ref buffers);
            int nodesPerRod = buffers.NodesPerRod;
            int startNode = math.clamp(minLocalNodeIndex, 1, nodesPerRod);
            float maxRatio = 0.0f;

            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                for (int i = startNode; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    float rA = buffers.CollisionRadii[idxA];
                    float3 xA = buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int rodB = idxB / nodesPerRod;
                                    int localB = idxB - rodB * nodesPerRod;

                                    if (rodB > rodA &&
                                        localB >= startNode &&
                                        math.all(buffers.SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)buffers.InvMasses[idxB];
                                        double minDist = (double)rA + (double)buffers.CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)buffers.Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                float ratio = (float)((minDist - math.sqrt(distSq)) / minDist);
                                                maxRatio = math.max(maxRatio, ratio);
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

            return maxRatio;
        }

        private static void PopulateSpatialHash(ref PonytailStateBuffers buffers)
        {
            double cellSize = math.max((double)MinCellSize, 2.0 * (double)buffers.MaxCollisionRadius);
            double invCellSize = 1.0 / cellSize;

            for (int b = 0; b < PonytailState.SpatialHashBucketCount; b++)
            {
                buffers.SpatialHashHeads[b] = -1;
            }

            for (int r = 0; r < buffers.RodCount; r++)
            {
                for (int i = 0; i < buffers.NodesPerRod; i++)
                {
                    int nodeIdx = buffers.GetNodeIndex(r, i);
                    int3 cell = (int3)math.floor((double3)buffers.Positions[nodeIdx] * invCellSize);
                    buffers.SpatialHashCellCoords[nodeIdx] = cell;
                    int bucket = HashCell(cell);
                    buffers.SpatialHashNext[nodeIdx] = buffers.SpatialHashHeads[bucket];
                    buffers.SpatialHashHeads[bucket] = nodeIdx;
                }
            }
        }

        private static bool ResolveNodePair(
            ref PonytailStateBuffers buffers,
            int idxA,
            int idxB,
            int rodA,
            int rodB,
            float wA,
            float alphaTilde,
            float muHair,
            float relaxation)
        {
            double wAD = wA;
            double wB = buffers.InvMasses[idxB];
            double wSum = wAD + wB;
            if (wSum <= 0.0)
            {
                return false;
            }

            double minDist = (double)buffers.CollisionRadii[idxA] + (double)buffers.CollisionRadii[idxB];
            if (minDist <= 0.0)
            {
                return false;
            }

            double3 xA = (double3)buffers.Positions[idxA];
            double3 xB = (double3)buffers.Positions[idxB];
            double3 delta = xB - xA;
            double distSq = math.lengthsq(delta);

            if (distSq >= minDist * minDist)
            {
                return false;
            }

            double dist;
            double3 normal;
            if (distSq > (double)DistanceEpsilon * (double)DistanceEpsilon)
            {
                dist = math.sqrt(distSq);
                normal = delta / dist;
            }
            else
            {
                // 完全重複時はロッド番号差に基づく決定論的方向へ分離（NaN 防止）
                dist = 0.0;
                double angle = rodA * 1.6180339 + rodB * 2.3999632;
                double3 rawN = new double3(math.cos(angle), 0.1, math.sin(angle));
                normal = rawN / math.length(rawN);
            }

            double penetration = minDist - dist;
            double denom = wSum + (double)alphaTilde;
            if (denom <= 1.0e-20)
            {
                return false;
            }

            // ソフト体積保存反発（XPBD × 接触多重度ヤコビ正規化）
            double dLambda = (penetration / denom) * (double)relaxation;
            double3 pushA = -wAD * dLambda * normal;
            double3 pushB = wB * dLambda * normal;

            xA += pushA;
            xB += pushB;

            // 毛束間クーロン摩擦（湿り気連動・運動量保存配分）
            double muHairD = muHair;
            if (muHairD > 0.0)
            {
                double deltaD = wSum * dLambda;
                double3 dxA = xA - (double3)buffers.PrevPositions[idxA];
                double3 dxB = xB - (double3)buffers.PrevPositions[idxB];
                double3 dxRel = dxB - dxA;
                double3 dxTang = dxRel - math.dot(dxRel, normal) * normal;
                double dTang = math.length(dxTang);

                if (dTang > TangentialEpsilon && deltaD > 0.0)
                {
                    double scale = math.min(1.0, (muHairD * deltaD) / dTang);
                    double3 corrTang = dxTang * scale;
                    double invWSum = 1.0 / wSum;

                    xA += (wAD * invWSum) * corrTang;
                    xB -= (wB * invWSum) * corrTang;
                }
            }

            if (wAD > 0.0)
            {
                buffers.Positions[idxA] = (float3)xA;
            }

            if (wB > 0.0)
            {
                buffers.Positions[idxB] = (float3)xB;
            }

            return true;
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
