using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// XPBD + Cosserat Rod の基本弾性制約群（UnityEngine 非依存・Zero-GC・Burst 互換）。
    /// - Stretch-Shear: 必ず Root-to-Tip 一方向 Gauss-Seidel、コンプライアンス 0
    /// - Bend-Twist: 離散ダルブーベクトル＋指数剛性勾配＋XPBD 制約内粘性減衰（Kelvin-Voigt）
    /// - Root Orientation: Clamped Cantilever 固定端拘束（曲げ剛性と独立に第0セグメント姿勢を極小コンプライアンスで TieFrame へ拘束）
    /// - Strict Distance Polish: 大せん断・急旋回・衝突押し出し後に全セグメント長を厳密に自然長 l へ収束（SDF 非貫通ガード付き）
    /// </summary>
    public static class CosseratRodConstraints
    {
        private const float DenomEpsilon = 1.0e-20f;
        private const float DistanceDegenerateSq = 1.0e-12f;
        private const float StrictDistanceToleranceRatio = 1.0e-6f;

        /// <summary>
        /// Stretch-Shear 制約を Root-to-Tip 一方向 Gauss-Seidel（コンプライアンス 0）で射影する。
        /// 軸方向（伸縮）と横断方向（せん断）を厳密分離し、伸縮方向の人工的緩和を防ぐ。
        /// </summary>
        public static void ProjectStretchShearRootToTip(PonytailState state, int rodIndex)
        {
            float segmentLength = state.SegmentLength;
            float lSq = segmentLength * segmentLength;

            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                int segIdx = state.GetSegmentIndex(rodIndex, j);

                float wA = state.InvMasses[nodeA];
                float wB = state.InvMasses[nodeB];
                float wQ = state.InvInertias[segIdx];

                float wPosSum = wA + wB;
                float wShearSum = wPosSum + wQ * lSq;
                if (wShearSum <= DenomEpsilon)
                {
                    continue;
                }

                float3 xA = state.Positions[nodeA];
                float3 xB = state.Positions[nodeB];
                quaternion q = state.Orientations[segIdx];
                float3 d3 = CosseratMath.Director3(q);

                // C = (xB - xA) - l * d3  [m]
                float3 c = (xB - xA) - segmentLength * d3;
                float cParallelScalar = math.dot(c, d3);
                float3 cParallel = d3 * cParallelScalar;
                float3 cPerp = c - cParallel;

                // 軸方向は並進のみ（K_parallel = wA + wB）、横断方向は並進＋回転（K_perp = wA + wB + wQ * l^2）
                float3 dLambdaParallel = wPosSum > DenomEpsilon ? -cParallel / wPosSum : float3.zero;
                float3 dLambdaPerp = -cPerp / wShearSum;
                float3 dLambda = dLambdaParallel + dLambdaPerp;

                state.LambdaStretchShear[segIdx] += dLambda;

                if (wA > 0.0f)
                {
                    state.Positions[nodeA] = xA - wA * dLambda;
                }

                if (wB > 0.0f)
                {
                    state.Positions[nodeB] = xB + wB * dLambda;
                }

                if (wQ > 0.0f)
                {
                    // dTheta = wQ * l * (dLambda x d3)  （軸方向成分は外積で厳密にゼロ）
                    float3 dTheta = (wQ * segmentLength) * math.cross(dLambda, d3);
                    state.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(q, dTheta);
                }
            }
        }

        /// <summary>
        /// Bend-Twist 制約を Root-to-Tip 順で射影する。
        /// 指数剛性勾配コンプライアンスと XPBD 制約内粘性減衰（gamma = beta_bt / dt）を適用する。
        /// 制約無効化は <see cref="float.PositiveInfinity"/> のみとし、NaN / -Infinity は無言スキップせず例外で顕在化させる。
        /// 有限の負コンプライアンスは符号反転発散を防ぐため 0 へ安全クランプする。
        /// </summary>
        public static void ProjectBendTwistRootToTip(
            PonytailState state,
            int rodIndex,
            float dt,
            float dampingBeta)
        {
            float segmentLength = state.SegmentLength;
            float invDt = 1.0f / dt;
            float invDtSq = invDt * invDt;
            float gamma = math.max(0.0f, dampingBeta) * invDt;

            int jointCount = state.SegmentsPerRod - 1;
            for (int j = 0; j < jointCount; j++)
            {
                int segA = state.GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                float alphaBend = state.BendCompliances[segA];
                float alphaTwist = state.TwistCompliances[segA];

                if (math.isnan(alphaBend) || float.IsNegativeInfinity(alphaBend))
                {
                    throw new ArgumentException("Bend compliance must not be NaN or NegativeInfinity.", nameof(state));
                }

                if (math.isnan(alphaTwist) || float.IsNegativeInfinity(alphaTwist))
                {
                    throw new ArgumentException("Twist compliance must not be NaN or NegativeInfinity.", nameof(state));
                }

                bool hasBend = !float.IsPositiveInfinity(alphaBend);
                bool hasTwist = !float.IsPositiveInfinity(alphaTwist);

                if (!hasBend && !hasTwist)
                {
                    continue;
                }

                float wA = state.InvInertias[segA];
                float wB = state.InvInertias[segB];
                float wSum = wA + wB;
                if (wSum <= DenomEpsilon)
                {
                    continue;
                }

                quaternion qA = state.Orientations[segA];
                quaternion qB = state.Orientations[segB];
                float3 restDarboux = state.RestDarboux[segA];

                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, segmentLength, restDarboux);
                float3 cPrev = gamma > 0.0f
                    ? CosseratMath.ComputeDarbouxError(state.PrevOrientations[segA], state.PrevOrientations[segB], segmentLength, restDarboux)
                    : c;

                float3 lambda = state.LambdaBendTwist[segA];
                float3 dLambdaLoc = float3.zero;
                float effectiveW = (1.0f + gamma) * wSum;

                if (hasBend)
                {
                    float safeAlphaBend = math.max(0.0f, alphaBend);
                    float alphaTildeBend = safeAlphaBend * invDtSq;
                    float denomBend = effectiveW + alphaTildeBend;
                    if (denomBend > DenomEpsilon)
                    {
                        dLambdaLoc.x = -(c.x + alphaTildeBend * lambda.x + gamma * (c.x - cPrev.x)) / denomBend;
                        dLambdaLoc.y = -(c.y + alphaTildeBend * lambda.y + gamma * (c.y - cPrev.y)) / denomBend;
                    }
                }

                if (hasTwist)
                {
                    float safeAlphaTwist = math.max(0.0f, alphaTwist);
                    float alphaTildeTwist = safeAlphaTwist * invDtSq;
                    float denomTwist = effectiveW + alphaTildeTwist;
                    if (denomTwist > DenomEpsilon)
                    {
                        dLambdaLoc.z = -(c.z + alphaTildeTwist * lambda.z + gamma * (c.z - cPrev.z)) / denomTwist;
                    }
                }

                if (math.lengthsq(dLambdaLoc) <= 0.0f)
                {
                    continue;
                }

                state.LambdaBendTwist[segA] = lambda + dLambdaLoc;

                float3 dLambdaWorld = math.mul(qA, dLambdaLoc);
                if (wA > 0.0f)
                {
                    state.Orientations[segA] = CosseratMath.IntegrateWorldRotation(qA, -wA * dLambdaWorld);
                }

                if (wB > 0.0f)
                {
                    state.Orientations[segB] = CosseratMath.IntegrateWorldRotation(qB, wB * dLambdaWorld);
                }
            }
        }

        /// <summary>
        /// 根元固定端（Clamped Cantilever）：曲げ剛性と独立に、第0セグメント姿勢を極小コンプライアンスで TieFrame へ拘束する。
        /// 拘束無効化は <see cref="float.PositiveInfinity"/> が明示指定された場合のみとし、
        /// NaN / -Infinity は例外を送出、有限の負値は符号反転発散を防ぐため 0 へ安全クランプする。
        /// </summary>
        public static void ProjectRootOrientation(
            PonytailState state,
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float compliance,
            float dampingBeta,
            float dt)
        {
            if (math.isnan(compliance) || float.IsNegativeInfinity(compliance))
            {
                throw new ArgumentException("Root orientation compliance must not be NaN or NegativeInfinity.", nameof(compliance));
            }

            if (float.IsPositiveInfinity(compliance))
            {
                return;
            }

            int seg0 = state.GetSegmentIndex(rodIndex, 0);
            float wQ = state.InvInertias[seg0];
            if (wQ <= DenomEpsilon)
            {
                return;
            }

            float safeCompliance = math.max(0.0f, compliance);
            float invDt = 1.0f / dt;
            float alphaTilde = safeCompliance * invDt * invDt;
            float gamma = math.max(0.0f, dampingBeta) * invDt;
            float denom = (1.0f + gamma) * wQ + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            quaternion qTie = math.normalizesafe(targetRotation);
            quaternion q0 = state.Orientations[seg0];
            float3 c = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
            float3 cPrev = gamma > 0.0f
                ? CosseratMath.ComputeDarbouxError(prevTargetRotation, state.PrevOrientations[seg0], 0.0f, float3.zero)
                : c;

            float3 lambda = state.LambdaRootOrientation[rodIndex];
            float3 dLambdaLoc = -(c + alphaTilde * lambda + gamma * (c - cPrev)) / denom;
            state.LambdaRootOrientation[rodIndex] = lambda + dLambdaLoc;

            float3 dThetaWorld = wQ * math.mul(qTie, dLambdaLoc);
            state.Orientations[seg0] = CosseratMath.IntegrateWorldRotation(q0, dThetaWorld);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（純粋幾何版）: Root-to-Tip 順で全セグメント長を自然長 l へ一致させる。
        /// </summary>
        public static void ProjectDistanceStrictRootToTip(PonytailState state, int rodIndex)
        {
            ProjectDistanceStrictRootToTip(
                state,
                rodIndex,
                BodySdfRigPair.Empty,
                SolverConfig.Default,
                0.0f,
                1.0f);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（ボディ SDF 非貫通ガード付き）:
        /// 大せん断・急旋回・衝突押し出し後に残る |xB - xA| != l の伸びを Root-to-Tip 順で厳密に除去する。
        /// 長さ復元時に凸面 SDF 内側へ入り込む場合は、外向き法線／接線方向へ押し出してから再度距離 l へ正規化する。
        /// 姿勢クォータニオン q は更新しないため、固定端（ProjectRootOrientation）やねじれ解を乱さない。
        /// </summary>
        public static void ProjectDistanceStrictRootToTip(
            PonytailState state,
            int rodIndex,
            in BodySdfRigPair bodySdfRigPair,
            in SolverConfig config,
            float prevTau,
            float currTau)
        {
            float segmentLength = state.SegmentLength;
            if (segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                return;
            }

            bool hasSdf = bodySdfRigPair.PrimitiveCount > 0;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float tol = StrictDistanceToleranceRatio * segmentLength;

            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                if (state.InvMasses[nodeB] <= 0.0f)
                {
                    continue;
                }

                float3 xA = state.Positions[nodeA];
                float3 xB = state.Positions[nodeB];
                float3 delta = xB - xA;
                float distSq = math.lengthsq(delta);

                float3 xBNew;
                if (distSq > DistanceDegenerateSq)
                {
                    float dist = math.sqrt(distSq);
                    if (math.abs(dist - segmentLength) <= tol)
                    {
                        continue;
                    }

                    xBNew = xA + delta * (segmentLength / dist);
                }
                else
                {
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 d3 = CosseratMath.Director3(state.Orientations[segIdx]);
                    xBNew = xA + d3 * segmentLength;
                }

                if (hasSdf)
                {
                    float contactMargin = state.CollisionRadii[nodeB] + clearance;
                    float d = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, xBNew);
                    if (math.isfinite(d) && d < contactMargin)
                    {
                        SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, xBNew);
                        float pen = contactMargin - sample.Distance;
                        if (pen > 0.0f && math.isfinite(pen))
                        {
                            float3 pushed = xBNew + sample.Normal * pen;
                            float3 pDelta = pushed - xA;
                            float pDistSq = math.lengthsq(pDelta);
                            if (pDistSq > DistanceDegenerateSq)
                            {
                                float pDist = math.sqrt(pDistSq);
                                float3 dir = pDelta / pDist;
                                xBNew = xA + dir * segmentLength;

                                // 再正規化後もわずかに内側へ食い込む場合は、球面接線に沿って外向き法線成分へ逃がす
                                float d2 = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, xBNew);
                                if (math.isfinite(d2) && d2 < contactMargin)
                                {
                                    float3 tangentOut = sample.Normal - math.dot(sample.Normal, dir) * dir;
                                    if (math.lengthsq(tangentOut) < 1.0e-8f)
                                    {
                                        float3 refAxis = math.abs(sample.Normal.y) < 0.9f
                                            ? new float3(0.0f, 1.0f, 0.0f)
                                            : new float3(1.0f, 0.0f, 0.0f);
                                        tangentOut = math.cross(sample.Normal, refAxis);
                                    }

                                    tangentOut = math.normalize(tangentOut);
                                    float pen2 = contactMargin - d2;
                                    float3 lifted = xBNew + tangentOut * pen2;
                                    float3 lDelta = lifted - xA;
                                    float lDistSq = math.lengthsq(lDelta);
                                    if (lDistSq > DistanceDegenerateSq)
                                    {
                                        xBNew = xA + lDelta * (segmentLength / math.sqrt(lDistSq));
                                    }
                                }
                            }
                            else
                            {
                                float3 refAxis = math.abs(sample.Normal.y) < 0.9f
                                    ? new float3(0.0f, 1.0f, 0.0f)
                                    : new float3(1.0f, 0.0f, 0.0f);
                                float3 tangent = math.normalize(math.cross(sample.Normal, refAxis));
                                xBNew = xA + tangent * segmentLength;
                            }
                        }
                    }
                }

                state.Positions[nodeB] = xBNew;
            }
        }
    }
}
