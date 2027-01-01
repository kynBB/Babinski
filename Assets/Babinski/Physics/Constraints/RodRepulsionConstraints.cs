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
            return Project(ref buffers, in profile, in config, dt, relaxation, reuseSpatialHash: false);
        }

        internal static bool Project(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation,
            bool reuseSpatialHash)
        {
            if (buffers.RodCount < 2 || buffers.MaxCollisionRadius <= 0.0f)
            {
                return false;
            }

            bool collectDiag = buffers.EnableRepulsionDiagnostics != 0 &&
                               buffers.RepulsionDiagnosticsBuffer.IsCreated &&
                               buffers.RepulsionDiagnosticsBuffer.Length > 0;
            bool useNearPairCache = buffers.RepulsionPass2Mode == RepulsionPass2Mode.NearPairCache &&
                                    buffers.RepulsionPairCache.IsCreated &&
                                    buffers.RepulsionPairCache.Length > 0 &&
                                    buffers.RepulsionPass2RollbackPositions.IsCreated &&
                                    buffers.RepulsionPass2RollbackPositions.Length >= buffers.TotalNodeCount;

            if (useNearPairCache)
            {
                return ProjectWithNearPairCache(ref buffers, in profile, in config, dt, relaxation, reuseSpatialHash, collectDiag);
            }

            return ProjectTwoPassSpatialHash(ref buffers, in profile, in config, dt, relaxation, reuseSpatialHash, collectDiag);
        }

        private static bool ProjectTwoPassSpatialHash(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation,
            bool reuseSpatialHash,
            bool collectDiag)
        {
            RepulsionPass2StatsNative diag = collectDiag ? buffers.RepulsionDiagnosticsBuffer[0] : default;
            if (collectDiag)
            {
                diag.TotalProjectCalls++;
                if (reuseSpatialHash)
                {
                    diag.ReuseSpatialHashCalls++;
                }
            }

            if (!reuseSpatialHash)
            {
                PopulateSpatialHash(ref buffers);
            }

            for (int i = 0; i < buffers.TotalNodeCount; i++)
            {
                buffers.SpatialHashContactCounts[i] = 0;
            }

            int nodesPerRod = buffers.NodesPerRod;
            bool anyOverlap = false;

            // Pass 1: 各粒子の同時オーバーラップ多重度をカウント（多本数密集時の過大押し出し・連鎖爆発を防止）
            // PopulateSpatialHash は昇順挿入で降順リストを構築するため、idxB >= minIdxB で rodB > rodA を厳密保証できる。
            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                int minIdxB = (rodA + 1) * nodesPerRod;
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    double wAD = buffers.InvMasses[idxA];
                    double rAD = buffers.CollisionRadii[idxA];
                    double3 xAD = (double3)buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];
                    int hxM1 = unchecked((baseCell.x - 1) * 73856093);
                    int hx0 = unchecked(baseCell.x * 73856093);
                    int hxP1 = unchecked((baseCell.x + 1) * 73856093);

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int cellZ = baseCell.z + dz;
                        int hz = unchecked(cellZ * 83492791);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int cellY = baseCell.y + dy;
                            int hyz = unchecked((cellY * 19349663) ^ hz);
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int hx = dx < 0 ? hxM1 : (dx == 0 ? hx0 : hxP1);
                                int bucket = unchecked((hx ^ hyz) & HashMask);
                                int cellX = baseCell.x + dx;
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= minIdxB)
                                {
                                    if (collectDiag)
                                    {
                                        diag.Pass1WhileIters++;
                                    }

                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int3 cellB = buffers.SpatialHashCellCoords[idxB];

                                    if (cellB.x == cellX && cellB.y == cellY && cellB.z == cellZ)
                                    {
                                        double wSum = wAD + (double)buffers.InvMasses[idxB];
                                        double minDist = rAD + (double)buffers.CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)buffers.Positions[idxB] - xAD);
                                            if (distSq < minDist * minDist)
                                            {
                                                buffers.SpatialHashContactCounts[idxA]++;
                                                buffers.SpatialHashContactCounts[idxB]++;
                                                anyOverlap = true;
                                            }
                                        }
                                    }
                                    else if (collectDiag)
                                    {
                                        diag.Pass1BucketCollisions++;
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
                if (collectDiag)
                {
                    buffers.RepulsionDiagnosticsBuffer[0] = diag;
                }

                return false;
            }

            if (collectDiag)
            {
                diag.CallsWithAnyOverlap++;
                buffers.RepulsionDiagnosticsBuffer[0] = diag;
            }

            float alphaTilde = (float)(math.max(0.0, (double)config.RodRepulsionCompliance) / ((double)dt * (double)dt));
            float muHair = (float)(math.max(0.0, (double)config.HairFriction) * (double)profile.EffectiveHairCohesionScale);
            float baseRelax = math.clamp(relaxation, 0.05f, 1.0f);
            return RunPass2SpatialHashFallback(ref buffers, alphaTilde, muHair, baseRelax);
        }

        private static bool ProjectWithNearPairCache(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation,
            bool reuseSpatialHash,
            bool collectDiag)
        {
            RepulsionPass2StatsNative diag = collectDiag ? buffers.RepulsionDiagnosticsBuffer[0] : default;
            if (collectDiag)
            {
                diag.TotalProjectCalls++;
                if (reuseSpatialHash)
                {
                    diag.ReuseSpatialHashCalls++;
                }
            }

            if (!reuseSpatialHash)
            {
                PopulateSpatialHash(ref buffers);
            }

            int totalNodes = buffers.TotalNodeCount;
            for (int i = 0; i < totalNodes; i++)
            {
                buffers.SpatialHashContactCounts[i] = 0;
            }

            // 三角不等式に基づく 0-ULP 保証マージン:
            // Pass 2 で全移動粒子の変位が nodeMaxDisp 以下に収まる限り、
            // dist_pass1 >= minDist + 2 * nodeMaxDisp + 1e-5 のペアは絶対に重ならない。
            // 万一 1 粒子でも nodeMaxDisp を超過または非有限変位が生じた場合は Positions を復元して
            // 厳密 27 近傍 Pass 2 フォールバックを実行する。
            double nodeMaxDisp = math.max(1.0e-5, 0.08 * (double)buffers.MaxCollisionRadius);
            double nodeMaxDispSq = nodeMaxDisp * nodeMaxDisp;
            double pairMargin = 2.0 * nodeMaxDisp + 1.0e-5;

            int cacheCap = buffers.RepulsionPairCache.Length;
            int cachedCount = 0;
            bool overflowed = false;
            int nodesPerRod = buffers.NodesPerRod;
            bool anyOverlap = false;

            // Pass 1: オーバーラップ多重度カウントと同時に Near-Pair Cache を構築（走査順はベースラインと完全同一）
            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                int minIdxB = (rodA + 1) * nodesPerRod;
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    double wAD = buffers.InvMasses[idxA];
                    double rAD = buffers.CollisionRadii[idxA];
                    double3 xAD = (double3)buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];
                    int hxM1 = unchecked((baseCell.x - 1) * 73856093);
                    int hx0 = unchecked(baseCell.x * 73856093);
                    int hxP1 = unchecked((baseCell.x + 1) * 73856093);

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int cellZ = baseCell.z + dz;
                        int hz = unchecked(cellZ * 83492791);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int cellY = baseCell.y + dy;
                            int hyz = unchecked((cellY * 19349663) ^ hz);
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int hx = dx < 0 ? hxM1 : (dx == 0 ? hx0 : hxP1);
                                int bucket = unchecked((hx ^ hyz) & HashMask);
                                int cellX = baseCell.x + dx;
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= minIdxB)
                                {
                                    if (collectDiag)
                                    {
                                        diag.Pass1WhileIters++;
                                    }

                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int3 cellB = buffers.SpatialHashCellCoords[idxB];

                                    if (cellB.x == cellX && cellB.y == cellY && cellB.z == cellZ)
                                    {
                                        double wSum = wAD + (double)buffers.InvMasses[idxB];
                                        double minDist = rAD + (double)buffers.CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)buffers.Positions[idxB] - xAD);
                                            double cacheLimit = minDist + pairMargin;
                                            if (!(distSq >= cacheLimit * cacheLimit))
                                            {
                                                if (!overflowed)
                                                {
                                                    if (cachedCount < cacheCap)
                                                    {
                                                        buffers.RepulsionPairCache[cachedCount++] = new int2(idxA, idxB);
                                                    }
                                                    else
                                                    {
                                                        overflowed = true;
                                                    }
                                                }

                                                if (distSq < minDist * minDist)
                                                {
                                                    buffers.SpatialHashContactCounts[idxA]++;
                                                    buffers.SpatialHashContactCounts[idxB]++;
                                                    anyOverlap = true;
                                                }
                                            }
                                        }
                                    }
                                    else if (collectDiag)
                                    {
                                        diag.Pass1BucketCollisions++;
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
                if (collectDiag)
                {
                    buffers.RepulsionDiagnosticsBuffer[0] = diag;
                }

                return false;
            }

            if (collectDiag)
            {
                diag.CallsWithAnyOverlap++;
            }

            float alphaTilde = (float)(math.max(0.0, (double)config.RodRepulsionCompliance) / ((double)dt * (double)dt));
            float muHair = (float)(math.max(0.0, (double)config.HairFriction) * (double)profile.EffectiveHairCohesionScale);
            float baseRelax = math.clamp(relaxation, 0.05f, 1.0f);

            if (overflowed)
            {
                if (collectDiag)
                {
                    diag.NearPairCacheOverflows++;
                    buffers.RepulsionDiagnosticsBuffer[0] = diag;
                }

                return RunPass2SpatialHashFallback(ref buffers, alphaTilde, muHair, baseRelax);
            }

            // Pass 2 前のスナップショット（変位上限超過時の厳密ロールバック用）
            for (int i = 0; i < totalNodes; i++)
            {
                buffers.RepulsionPass2RollbackPositions[i] = buffers.Positions[i];
            }

            bool anyMoved = false;
            bool exceededMargin = false;
            int lastIdxA = -1;
            int curRodA = 0;
            float curWA = 0.0f;
            int curCountA = 0;

            for (int p = 0; p < cachedCount; p++)
            {
                int2 pair = buffers.RepulsionPairCache[p];
                int idxA = pair.x;
                if (idxA != lastIdxA)
                {
                    lastIdxA = idxA;
                    curRodA = idxA / nodesPerRod;
                    curWA = buffers.InvMasses[idxA];
                    curCountA = buffers.SpatialHashContactCounts[idxA];
                }

                if (curCountA <= 0)
                {
                    continue;
                }

                int idxB = pair.y;
                int countB = buffers.SpatialHashContactCounts[idxB];
                if (ResolveNodePair(ref buffers, idxA, idxB, curRodA, nodesPerRod, curWA, alphaTilde, muHair, baseRelax, curCountA, countB))
                {
                    anyMoved = true;
                    double dispASq = math.lengthsq((double3)buffers.Positions[idxA] - (double3)buffers.RepulsionPass2RollbackPositions[idxA]);
                    double dispBSq = math.lengthsq((double3)buffers.Positions[idxB] - (double3)buffers.RepulsionPass2RollbackPositions[idxB]);
                    if (!math.isfinite(dispASq) || !math.isfinite(dispBSq) || dispASq > nodeMaxDispSq || dispBSq > nodeMaxDispSq)
                    {
                        exceededMargin = true;
                        break;
                    }
                }
            }

            if (exceededMargin)
            {
                for (int i = 0; i < totalNodes; i++)
                {
                    buffers.Positions[i] = buffers.RepulsionPass2RollbackPositions[i];
                }

                if (collectDiag)
                {
                    diag.NearPairCacheRollbacks++;
                    buffers.RepulsionDiagnosticsBuffer[0] = diag;
                }

                return RunPass2SpatialHashFallback(ref buffers, alphaTilde, muHair, baseRelax);
            }

            if (collectDiag)
            {
                diag.NearPairCachePairsSum += cachedCount;
                if (cachedCount > diag.NearPairCachePairsMax)
                {
                    diag.NearPairCachePairsMax = cachedCount;
                }

                buffers.RepulsionDiagnosticsBuffer[0] = diag;
            }

            return anyMoved;
        }

        private static bool RunPass2SpatialHashFallback(
            ref PonytailStateBuffers buffers,
            float alphaTilde,
            float muHair,
            float baseRelax)
        {
            int nodesPerRod = buffers.NodesPerRod;
            bool anyMoved = false;

            // Pass 2: 接触多重度で正規化したソフト反発と運動量保存クーロン摩擦を射影
            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                int minIdxB = (rodA + 1) * nodesPerRod;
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
                    int hxM1 = unchecked((baseCell.x - 1) * 73856093);
                    int hx0 = unchecked(baseCell.x * 73856093);
                    int hxP1 = unchecked((baseCell.x + 1) * 73856093);

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int cellZ = baseCell.z + dz;
                        int hz = unchecked(cellZ * 83492791);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int cellY = baseCell.y + dy;
                            int hyz = unchecked((cellY * 19349663) ^ hz);
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int hx = dx < 0 ? hxM1 : (dx == 0 ? hx0 : hxP1);
                                int bucket = unchecked((hx ^ hyz) & HashMask);
                                int cellX = baseCell.x + dx;
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= minIdxB)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int3 cellB = buffers.SpatialHashCellCoords[idxB];

                                    if (cellB.x == cellX && cellB.y == cellY && cellB.z == cellZ)
                                    {
                                        int countB = buffers.SpatialHashContactCounts[idxB];
                                        if (ResolveNodePair(ref buffers, idxA, idxB, rodA, nodesPerRod, wA, alphaTilde, muHair, baseRelax, countA, countB))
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
            int unusedA = -1;
            int unusedB = -1;
            return HasExcessiveOverlap(ref buffers, maxAllowedOverlapRatio, minLocalNodeIndex, ref unusedA, ref unusedB, out _, out _);
        }

        internal static bool HasExcessiveOverlap(
            ref PonytailStateBuffers buffers,
            float maxAllowedOverlapRatio,
            int minLocalNodeIndex,
            ref int hintIdxA,
            ref int hintIdxB,
            out bool usedHint,
            out bool populatedSpatialHash)
        {
            usedHint = false;
            populatedSpatialHash = false;

            if (buffers.RodCount < 2 || buffers.MaxCollisionRadius <= 0.0f)
            {
                hintIdxA = -1;
                hintIdxB = -1;
                return false;
            }

            int nodesPerRod = buffers.NodesPerRod;
            int startNode = math.clamp(minLocalNodeIndex, 1, nodesPerRod);

            // O(1) 直前違反ペアヒント判定（空間ハッシュ構築前に即時 true を返せる）
            if (hintIdxA >= 0 && hintIdxB >= 0 &&
                hintIdxA < buffers.TotalNodeCount && hintIdxB < buffers.TotalNodeCount)
            {
                int hRodA = hintIdxA / nodesPerRod;
                int hLocalA = hintIdxA - hRodA * nodesPerRod;
                int hRodB = hintIdxB / nodesPerRod;
                int hLocalB = hintIdxB - hRodB * nodesPerRod;
                if (hRodB > hRodA && hLocalA >= startNode && hLocalB >= startNode)
                {
                    float3 hxA = buffers.Positions[hintIdxA];
                    float3 hxB = buffers.Positions[hintIdxB];
                    if (math.all(math.isfinite(hxA)) && math.all(math.isfinite(hxB)))
                    {
                        double wSum = (double)buffers.InvMasses[hintIdxA] + (double)buffers.InvMasses[hintIdxB];
                        double minDist = (double)buffers.CollisionRadii[hintIdxA] + (double)buffers.CollisionRadii[hintIdxB];
                        if (wSum > 0.0 && minDist > 0.0)
                        {
                            double distSq = math.lengthsq((double3)hxB - (double3)hxA);
                            if (distSq < minDist * minDist)
                            {
                                float ratio = (float)((minDist - math.sqrt(distSq)) / minDist);
                                if (!math.isfinite(ratio) || ratio > maxAllowedOverlapRatio)
                                {
                                    usedHint = true;
                                    return true;
                                }
                            }
                        }
                    }
                }
            }

            PopulateSpatialHash(ref buffers);
            populatedSpatialHash = true;

            for (int rodA = 0; rodA < buffers.RodCount - 1; rodA++)
            {
                int minIdxB = (rodA + 1) * nodesPerRod;
                for (int i = startNode; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    float rA = buffers.CollisionRadii[idxA];
                    float3 xA = buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];
                    int hxM1 = unchecked((baseCell.x - 1) * 73856093);
                    int hx0 = unchecked(baseCell.x * 73856093);
                    int hxP1 = unchecked((baseCell.x + 1) * 73856093);

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int cellZ = baseCell.z + dz;
                        int hz = unchecked(cellZ * 83492791);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int cellY = baseCell.y + dy;
                            int hyz = unchecked((cellY * 19349663) ^ hz);
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int hx = dx < 0 ? hxM1 : (dx == 0 ? hx0 : hxP1);
                                int bucket = unchecked((hx ^ hyz) & HashMask);
                                int cellX = baseCell.x + dx;
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= minIdxB)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int3 cellB = buffers.SpatialHashCellCoords[idxB];

                                    if (cellB.x == cellX && cellB.y == cellY && cellB.z == cellZ)
                                    {
                                        int rodB = idxB / nodesPerRod;
                                        int localB = idxB - rodB * nodesPerRod;
                                        if (localB >= startNode)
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
                                                        hintIdxA = idxA;
                                                        hintIdxB = idxB;
                                                        return true;
                                                    }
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

            hintIdxA = -1;
            hintIdxB = -1;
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
                int minIdxB = (rodA + 1) * nodesPerRod;
                for (int i = startNode; i < nodesPerRod; i++)
                {
                    int idxA = buffers.GetNodeIndex(rodA, i);
                    float wA = buffers.InvMasses[idxA];
                    float rA = buffers.CollisionRadii[idxA];
                    float3 xA = buffers.Positions[idxA];
                    int3 baseCell = buffers.SpatialHashCellCoords[idxA];
                    int hxM1 = unchecked((baseCell.x - 1) * 73856093);
                    int hx0 = unchecked(baseCell.x * 73856093);
                    int hxP1 = unchecked((baseCell.x + 1) * 73856093);

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int cellZ = baseCell.z + dz;
                        int hz = unchecked(cellZ * 83492791);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int cellY = baseCell.y + dy;
                            int hyz = unchecked((cellY * 19349663) ^ hz);
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int hx = dx < 0 ? hxM1 : (dx == 0 ? hx0 : hxP1);
                                int bucket = unchecked((hx ^ hyz) & HashMask);
                                int cellX = baseCell.x + dx;
                                int idxB = buffers.SpatialHashHeads[bucket];

                                while (idxB >= minIdxB)
                                {
                                    int nextB = buffers.SpatialHashNext[idxB];
                                    int3 cellB = buffers.SpatialHashCellCoords[idxB];

                                    if (cellB.x == cellX && cellB.y == cellY && cellB.z == cellZ)
                                    {
                                        int rodB = idxB / nodesPerRod;
                                        int localB = idxB - rodB * nodesPerRod;
                                        if (localB >= startNode)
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
            int nodesPerRod,
            float wA,
            float alphaTilde,
            float muHair,
            float baseRelax,
            int countA,
            int countB)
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
                int rodB = idxB / nodesPerRod;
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
            int contactMult = math.max(1, math.max(countA, countB));
            float relaxation = baseRelax / contactMult;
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
