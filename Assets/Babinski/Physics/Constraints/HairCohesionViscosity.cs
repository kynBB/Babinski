using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// ガイドロッド束断面ごとの横方向凝集（デッドゾーン＋スムース切断距離付き）および
    /// 異方性相対速度粘性（半径方向 / せん断方向）を、線形運動量保存・Zero-GC・Burst Strict 互換で適用する。
    ///
    /// 各弧長スライス i = 1..NodesPerRod-1 ごとに、
    /// - 質量加重初期重心 c0 からスムース切断重み s_r = (1 - (d_r / R_cut)^2)^2 を算出
    ///   （肩で左右 0.22 m 以上に分かれた毛束では相互引き込みが厳密にゼロ）
    /// - 半陰解法の無条件安定係数 (k_c * dt^2)/(1 + k_c * dt^2), (gamma * dt)/(1 + gamma * dt) を適用
    /// - パック半径デッドゾーン R_rest(u) = r_rod(u) * sqrt(R / 0.78) * HairCohesionRestRadiusScale により
    ///   ロッド本数非依存かつ自然な体積厚みを保持
    /// - 最後にアクティブ可動ロッド間で質量加重平均変位を減算し、倍精度中間値上で Sum(m_r * netDelta_r) == 0 を保存して float3 へ書き戻す
    /// </summary>
    public static class HairCohesionViscosity
    {
        private const double RootFadeEndU = 0.15;
        private const double PackingFactor = 0.78;
        private const double MinWeightSum = 1.0e-12;
        private const double MinTangentLenSq = 1.0e-12;

        /// <summary>
        /// 全ガイドロッドに対して凝集・異方性粘性補正を 1 パス適用する。
        /// </summary>
        public static bool Apply(
            PonytailState state,
            in HairProfile profile,
            in SolverConfig config,
            float dt)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            return Apply(ref buffers, in profile, in config, dt);
        }

        internal static bool Apply(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt)
        {
            if (buffers.RodCount < 2 ||
                buffers.NodesPerRod < 2 ||
                buffers.SegmentsPerRod < 1 ||
                dt <= 0.0f ||
                !math.isfinite(dt))
            {
                return false;
            }

            if (!buffers.CohesionScratchWeights.IsCreated ||
                buffers.CohesionScratchWeights.Length < buffers.RodCount ||
                !buffers.CohesionScratchDeltas.IsCreated ||
                buffers.CohesionScratchDeltas.Length < buffers.RodCount)
            {
                return false;
            }

            double dtD = dt;
            double wetScale = math.isfinite(profile.EffectiveHairCohesionScale)
                ? math.max(0.0, (double)profile.EffectiveHairCohesionScale)
                : 1.0;
            double kCohesion = math.isfinite(config.HairCohesionStrength)
                ? math.max(0.0, (double)config.HairCohesionStrength) * wetScale
                : 0.0;
            double gRadial = math.isfinite(config.HairViscosityRadial)
                ? math.max(0.0, (double)config.HairViscosityRadial) * wetScale
                : 0.0;
            double gShear = math.isfinite(config.HairViscosityShear)
                ? math.max(0.0, (double)config.HairViscosityShear) * wetScale
                : 0.0;

            if (kCohesion <= 0.0 && gRadial <= 0.0 && gShear <= 0.0)
            {
                return false;
            }

            double kDtSq = kCohesion * dtD * dtD;
            double cFactorBase = kDtSq / (1.0 + kDtSq);
            double gRadDt = gRadial * dtD;
            double vRadFactorBase = gRadDt / (1.0 + gRadDt);
            double gShearDt = gShear * dtD;
            double vShearFactorBase = gShearDt / (1.0 + gShearDt);

            double rCut = math.isfinite(config.HairCohesionCutoffMeters)
                ? math.max(1.0e-3, (double)config.HairCohesionCutoffMeters)
                : 0.10;
            double rCutSq = rCut * rCut;
            double invRCutSq = 1.0 / rCutSq;

            double restRadiusScale = math.isfinite(config.HairCohesionRestRadiusScale)
                ? math.max(0.5, (double)config.HairCohesionRestRadiusScale)
                : 1.0;
            double packedRadiusScale = math.sqrt((double)buffers.RodCount / PackingFactor) * restRadiusScale;

            int rodCount = buffers.RodCount;
            int nodesPerRod = buffers.NodesPerRod;
            int segsPerRod = buffers.SegmentsPerRod;
            bool anyMoved = false;

            for (int i = 1; i < nodesPerRod; i++)
            {
                double u = (double)i / (double)segsPerRod;
                double tFade = math.clamp(u / RootFadeEndU, 0.0, 1.0);
                double rootFade = tFade * tFade * (3.0 - 2.0 * tFade);
                double rRest = math.max(0.0, (double)profile.EvaluateCollisionRadius((float)u)) * packedRadiusScale;

                // Pass 1: 質量加重初期重心 c0
                double sumM0 = 0.0;
                double3 sumPos0 = double3.zero;
                for (int r = 0; r < rodCount; r++)
                {
                    int idx = buffers.GetNodeIndex(r, i);
                    float invM = buffers.InvMasses[idx];
                    if (invM <= 0.0f || !math.isfinite(invM))
                    {
                        continue;
                    }

                    double3 p = buffers.Positions[idx];
                    double3 prevP = buffers.PrevPositions[idx];
                    if (!math.all(math.isfinite(p)) || !math.all(math.isfinite(prevP)))
                    {
                        continue;
                    }

                    double m = 1.0 / (double)invM;
                    sumM0 += m;
                    sumPos0 += m * p;
                }

                if (sumM0 <= 0.0)
                {
                    continue;
                }

                double3 c0 = sumPos0 / sumM0;

                // Pass 2: スムース切断重み s_r・ロバスト重心 c・平均変位 meanDx・単位接線 tHat
                int activeCount = 0;
                double sumW = 0.0;
                double3 sumPosW = double3.zero;
                double3 sumDxW = double3.zero;
                double3 sumTanW = double3.zero;

                for (int r = 0; r < rodCount; r++)
                {
                    int idx = buffers.GetNodeIndex(r, i);
                    float invM = buffers.InvMasses[idx];
                    if (invM <= 0.0f || !math.isfinite(invM))
                    {
                        buffers.CohesionScratchWeights[r] = 0.0;
                        continue;
                    }

                    double3 p = buffers.Positions[idx];
                    double3 prevP = buffers.PrevPositions[idx];
                    if (!math.all(math.isfinite(p)) || !math.all(math.isfinite(prevP)))
                    {
                        buffers.CohesionScratchWeights[r] = 0.0;
                        continue;
                    }

                    double dSq = math.lengthsq(p - c0);
                    if (dSq >= rCutSq)
                    {
                        buffers.CohesionScratchWeights[r] = 0.0;
                        continue;
                    }

                    double t = 1.0 - dSq * invRCutSq;
                    double s = t * t;
                    buffers.CohesionScratchWeights[r] = s;

                    double m = 1.0 / (double)invM;
                    double w = m * s;
                    activeCount++;
                    sumW += w;
                    sumPosW += w * p;
                    sumDxW += w * (p - prevP);

                    double3 prevNodePos = buffers.Positions[buffers.GetNodeIndex(r, i - 1)];
                    if (math.all(math.isfinite(prevNodePos)))
                    {
                        sumTanW += w * (p - prevNodePos);
                    }
                }

                if (activeCount < 2 || sumW <= MinWeightSum)
                {
                    continue;
                }

                double3 c = sumPosW / sumW;
                double3 meanDx = sumDxW / sumW;
                double tanLenSq = math.lengthsq(sumTanW);
                bool hasTan = tanLenSq > MinTangentLenSq;
                double3 tHat = hasTan ? sumTanW / math.sqrt(tanLenSq) : double3.zero;

                // Pass 3: 生の凝集・異方性粘性補正量と運動量総和
                double sumMassActive = 0.0;
                double3 sumMomentumDelta = double3.zero;
                double cBaseFade = cFactorBase * rootFade;
                double vRadBaseFade = vRadFactorBase * rootFade;
                double vShearBaseFade = vShearFactorBase * rootFade;

                for (int r = 0; r < rodCount; r++)
                {
                    double s = buffers.CohesionScratchWeights[r];
                    if (s <= 0.0)
                    {
                        buffers.CohesionScratchDeltas[r] = double3.zero;
                        continue;
                    }

                    int idx = buffers.GetNodeIndex(r, i);
                    float invM = buffers.InvMasses[idx];
                    if (invM <= 0.0f || !math.isfinite(invM))
                    {
                        buffers.CohesionScratchWeights[r] = 0.0;
                        buffers.CohesionScratchDeltas[r] = double3.zero;
                        continue;
                    }

                    double m = 1.0 / (double)invM;
                    if (!math.isfinite(m))
                    {
                        buffers.CohesionScratchWeights[r] = 0.0;
                        buffers.CohesionScratchDeltas[r] = double3.zero;
                        continue;
                    }

                    double3 p = buffers.Positions[idx];
                    double3 prevP = buffers.PrevPositions[idx];
                    double3 delta = double3.zero;

                    if (cBaseFade > 0.0)
                    {
                        double3 offset = p - c;
                        double3 offsetRadial = hasTan
                            ? (offset - math.dot(offset, tHat) * tHat)
                            : offset;
                        double dist = math.length(offsetRadial);
                        if (dist > rRest)
                        {
                            delta -= offsetRadial * (((dist - rRest) * (cBaseFade * s)) / dist);
                        }
                    }

                    double3 relDx = (p - prevP) - meanDx;
                    if (hasTan)
                    {
                        double3 relTan = math.dot(relDx, tHat) * tHat;
                        double3 relRad = relDx - relTan;
                        delta -= relRad * (vRadBaseFade * s) + relTan * (vShearBaseFade * s);
                    }
                    else
                    {
                        delta -= relDx * (vRadBaseFade * s);
                    }

                    buffers.CohesionScratchDeltas[r] = delta;
                    sumMassActive += m;
                    sumMomentumDelta += m * delta;
                }

                if (sumMassActive <= 0.0 || !math.isfinite(sumMassActive))
                {
                    continue;
                }

                // Pass 4: 質量加重平均補正を減算して倍精度中間値上で線形運動量を保存して反映
                double3 meanDelta = sumMomentumDelta / sumMassActive;
                if (!math.all(math.isfinite(meanDelta)))
                {
                    continue;
                }

                for (int r = 0; r < rodCount; r++)
                {
                    if (buffers.CohesionScratchWeights[r] <= 0.0)
                    {
                        continue;
                    }

                    double3 netDelta = buffers.CohesionScratchDeltas[r] - meanDelta;
                    if (!math.all(math.isfinite(netDelta)) || math.lengthsq(netDelta) <= 0.0)
                    {
                        continue;
                    }

                    int idx = buffers.GetNodeIndex(r, i);
                    float3 oldPos = buffers.Positions[idx];
                    float3 newPos = (float3)((double3)oldPos + netDelta);
                    if (math.any(newPos != oldPos))
                    {
                        buffers.Positions[idx] = newPos;
                        anyMoved = true;
                    }
                }
            }

            return anyMoved;
        }
    }
}
