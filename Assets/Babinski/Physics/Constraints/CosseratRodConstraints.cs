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
        private const float ParallelNormalToleranceSq = 1.0e-8f;
        private const int MaxSdfGuardIterations = 4;
        private const int MaxFallbackLiftIterations = 4;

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
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        public static bool ProjectDistanceStrictRootToTip(PonytailState state, int rodIndex)
        {
            return ProjectDistanceStrictRootToTip(
                state,
                rodIndex,
                BodySdfRigPair.Empty,
                SolverConfig.Default,
                0.0f,
                1.0f);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（ボディ SDF 非貫通ガード＋固定 nodeB 対応付き）:
        /// 大せん断・急旋回・衝突押し出し後に残る |xB - xA| != l の伸びを Root-to-Tip 順で厳密に除去する。
        /// 固定された nodeB（InvMass <= 0）を含む区間では可動な nodeA 側を球面射影し、必要に応じて Tip-to-Root 伝播する。
        /// 長さ復元時に SDF 内側へ入り込む場合は球面拘束 |x - anchor| = l を保ったまま法線方向へ押し出し、
        /// フォールバックも法線リフト→球面再射影の反復と最終 EvaluateDistance 検証で非伸縮と非貫通を両立させる。
        /// 姿勢クォータニオン q は更新しないため、固定端（ProjectRootOrientation）やねじれ解を乱さない。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        public static bool ProjectDistanceStrictRootToTip(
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
                return false;
            }

            bool hasSdf = bodySdfRigPair.PrimitiveCount > 0;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float tol = StrictDistanceToleranceRatio * segmentLength;
            bool anyMoved = false;
            bool anyFixedNodeBAdjusted = false;

            // Pass 1: Root-to-Tip（通常は nodeB を動かし、nodeB 固定かつ nodeA 可動なら nodeA を動かす）
            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                float wA = state.InvMasses[nodeA];
                float wB = state.InvMasses[nodeB];

                if (wB > 0.0f)
                {
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeA],
                            state.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out float3 rigidLift))
                    {
                        if (wA > 0.0f && math.lengthsq(rigidLift) > 0.0f)
                        {
                            state.Positions[nodeA] = state.Positions[nodeA] + rigidLift;
                            state.Positions[nodeB] = xBNew + rigidLift;
                        }
                        else
                        {
                            state.Positions[nodeB] = xBNew;
                        }

                        anyMoved = true;
                    }
                }
                else if (wA > 0.0f)
                {
                    // 掴みピン等で nodeB が固定されている区間: nodeA を nodeB 中心の半径 l 球面へ射影
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeA] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeB],
                            state.Positions[nodeA],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        state.Positions[nodeA] = xANew;
                        anyMoved = true;
                        anyFixedNodeBAdjusted = true;
                    }
                }
            }

            // 固定 nodeB により途中節点 A を動かした場合のみ、FABRIK 往復（Tip-to-Root + Root-to-Tip、最大 4 回）で
            // 固定端（根元 node 0 および固定 nodeB）間の全区間長さを SDF ガード付きで整合収束させる
            if (anyFixedNodeBAdjusted)
            {
                const int maxFixedNodeFabrikIterations = 4;
                for (int fabrikIter = 0; fabrikIter < maxFixedNodeFabrikIterations; fabrikIter++)
                {
                    bool iterMoved = false;

                    // Tip-to-Root: 各固定 nodeB をアンカーに可動 nodeA を球面射影
                    for (int j = state.SegmentsPerRod - 1; j >= 0; j--)
                    {
                        int nodeA = state.GetNodeIndex(rodIndex, j);
                        int nodeB = nodeA + 1;
                        if (state.InvMasses[nodeA] <= 0.0f)
                        {
                            continue;
                        }

                        int segIdx = state.GetSegmentIndex(rodIndex, j);
                        float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                        float contactMargin = state.CollisionRadii[nodeA] + clearance;

                        if (ProjectEndpointOntoSphereWithSdfGuard(
                                state.Positions[nodeB],
                                state.Positions[nodeA],
                                fallbackDir,
                                segmentLength,
                                tol,
                                hasSdf,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                contactMargin,
                                out float3 xANew,
                                out _))
                        {
                            state.Positions[nodeA] = xANew;
                            iterMoved = true;
                            anyMoved = true;
                        }
                    }

                    // Root-to-Tip: 固定根元 node 0（および途中固定ノード）をアンカーに可動 nodeB を球面射影
                    for (int j = 0; j < state.SegmentsPerRod; j++)
                    {
                        int nodeA = state.GetNodeIndex(rodIndex, j);
                        int nodeB = nodeA + 1;
                        if (state.InvMasses[nodeB] <= 0.0f)
                        {
                            continue;
                        }

                        int segIdx = state.GetSegmentIndex(rodIndex, j);
                        float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                        float contactMargin = state.CollisionRadii[nodeB] + clearance;

                        if (ProjectEndpointOntoSphereWithSdfGuard(
                                state.Positions[nodeA],
                                state.Positions[nodeB],
                                fallbackDir,
                                segmentLength,
                                tol,
                                hasSdf,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                contactMargin,
                                out float3 xBNew,
                                out _))
                        {
                            state.Positions[nodeB] = xBNew;
                            iterMoved = true;
                            anyMoved = true;
                        }
                    }

                    if (!iterMoved)
                    {
                        break;
                    }
                }
            }

            return anyMoved;
        }

        private static bool ProjectEndpointOntoSphereWithSdfGuard(
            float3 anchorPos,
            float3 currentPos,
            float3 fallbackDir,
            float segmentLength,
            float tol,
            bool hasSdf,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            float contactMargin,
            out float3 newPos,
            out float3 rigidLift)
        {
            rigidLift = float3.zero;
            float3 delta = currentPos - anchorPos;
            float distSq = math.lengthsq(delta);

            bool modified = false;
            if (distSq > DistanceDegenerateSq)
            {
                float dist = math.sqrt(distSq);
                if (math.abs(dist - segmentLength) <= tol)
                {
                    newPos = currentPos;
                }
                else
                {
                    newPos = anchorPos + delta * (segmentLength / dist);
                    modified = true;
                }
            }
            else
            {
                float3 safeDir = math.normalizesafe(fallbackDir, new float3(0.0f, 0.0f, 1.0f));
                newPos = anchorPos + safeDir * segmentLength;
                modified = true;
            }

            if (!hasSdf)
            {
                return modified;
            }

            float d = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            if (!math.isfinite(d) || d >= contactMargin)
            {
                return modified;
            }

            modified = true;

            // Phase 1: 球面 |x - anchorPos| = segmentLength 上で SDF 外向き法線成分を pen だけ厳密に増やす閉形式射影
            for (int guardIter = 0; guardIter < MaxSdfGuardIterations; guardIter++)
            {
                SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float pen = contactMargin - sample.Distance;
                if (pen <= 0.0f || !math.isfinite(pen))
                {
                    break;
                }

                float3 n = math.normalizesafe(sample.Normal, new float3(0.0f, 1.0f, 0.0f));
                float3 curDelta = newPos - anchorPos;
                float curDistSq = math.lengthsq(curDelta);
                float3 u = curDistSq > DistanceDegenerateSq
                    ? curDelta / math.sqrt(curDistSq)
                    : n;

                float c = math.dot(u, n);
                float cTarget = c + pen / segmentLength;

                if (cTarget >= 1.0f)
                {
                    newPos = anchorPos + n * segmentLength;
                }
                else
                {
                    float3 tAxis = SelectSphereTangentAxis(u, delta, fallbackDir, n, c);
                    float sinTerm = math.sqrt(math.max(0.0f, 1.0f - cTarget * cTarget));
                    float3 dirNew = math.normalize(cTarget * n + sinTerm * tAxis);
                    newPos = anchorPos + dirNew * segmentLength;
                }

                float dCheck = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
                if (!math.isfinite(dCheck) || dCheck >= contactMargin)
                {
                    return true;
                }
            }

            // Phase 2: 球面拘束を維持するフォールバック（法線リフト後に必ず半径 l 球面へ再射影して反復＋EvaluateDistance 検証）
            float dFallback = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            for (int liftIter = 0; liftIter < MaxFallbackLiftIterations && math.isfinite(dFallback) && dFallback < contactMargin; liftIter++)
            {
                SdfSample liftSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float liftPen = contactMargin - liftSample.Distance;
                if (liftPen <= 0.0f || !math.isfinite(liftPen))
                {
                    break;
                }

                float3 n = math.normalizesafe(liftSample.Normal, new float3(0.0f, 1.0f, 0.0f));
                float3 lifted = newPos + n * liftPen;
                float3 liftDelta = lifted - anchorPos;
                float liftDistSq = math.lengthsq(liftDelta);
                float3 liftDir = liftDistSq > DistanceDegenerateSq
                    ? liftDelta / math.sqrt(liftDistSq)
                    : n;

                float3 candidate = anchorPos + liftDir * segmentLength;
                float dCand = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, candidate);

                // 極点（anchor + n * l）と比較して SDF 距離が大きい球面上の点を採用
                float3 pole = anchorPos + n * segmentLength;
                float dPole = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, pole);

                if (math.isfinite(dPole) && (!math.isfinite(dCand) || dPole > dCand))
                {
                    newPos = pole;
                    dFallback = dPole;
                }
                else
                {
                    newPos = candidate;
                    dFallback = dCand;
                }

                if (!math.isfinite(dFallback) || dFallback >= contactMargin)
                {
                    return true;
                }
            }

            // 最終 EvaluateDistance 検証: 球面上の全点が SDF 内部にある極端配置（anchor 自体が SDF 深くに埋没）では、
            // セグメント長 |xNew - anchorPos| == l を破らない剛体並進リフト量を呼び出し元へ返す
            float dFinal = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            if (math.isfinite(dFinal) && dFinal < contactMargin)
            {
                SdfSample finalSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float finalPen = contactMargin - finalSample.Distance;
                if (finalPen > 0.0f && math.isfinite(finalPen))
                {
                    float3 nFinal = math.normalizesafe(finalSample.Normal, new float3(0.0f, 1.0f, 0.0f));
                    float3 poleFinal = anchorPos + nFinal * segmentLength;
                    float dPoleFinal = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, poleFinal);
                    if (math.isfinite(dPoleFinal) && dPoleFinal > dFinal)
                    {
                        newPos = poleFinal;
                        dFinal = dPoleFinal;
                    }

                    if (dFinal < contactMargin)
                    {
                        rigidLift = nFinal * (contactMargin - dFinal);
                    }
                }
            }

            return true;
        }

        private static float3 SelectSphereTangentAxis(float3 u, float3 origDelta, float3 fallbackDir, float3 n, float c)
        {
            float3 perp = u - c * n;
            float perpSq = math.lengthsq(perp);
            if (perpSq > ParallelNormalToleranceSq)
            {
                return perp / math.sqrt(perpSq);
            }

            float3 origPerp = origDelta - math.dot(origDelta, n) * n;
            float origPerpSq = math.lengthsq(origPerp);
            if (origPerpSq > ParallelNormalToleranceSq)
            {
                return origPerp / math.sqrt(origPerpSq);
            }

            float3 d3Perp = fallbackDir - math.dot(fallbackDir, n) * n;
            float d3PerpSq = math.lengthsq(d3Perp);
            if (d3PerpSq > ParallelNormalToleranceSq)
            {
                return d3Perp / math.sqrt(d3PerpSq);
            }

            float3 refAxis = math.abs(n.y) < 0.9f
                ? new float3(0.0f, 1.0f, 0.0f)
                : new float3(1.0f, 0.0f, 0.0f);
            return math.normalize(math.cross(n, refAxis));
        }
    }
}
