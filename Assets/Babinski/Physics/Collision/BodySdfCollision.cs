using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Collision
{
    /// <summary>
    /// 解析ボディ SDF に対する貫通押し出し＋相対ボディ変位補正付き静止／動クーロン摩擦射影。
    /// </summary>
    public static class BodySdfCollision
    {
        private const float TangentialEpsilon = 1.0e-9f;
        private const float SurfaceStickyToleranceMeters = 2.0e-4f;
        private const float SameContactPlaneCosThreshold = 0.95f;

        /// <summary>
        /// 押し出し量 pushout とボディ表面変位 bodyDisplacement に基づき、
        /// XPBD 位置ベース静止／動クーロン摩擦補正後の粒子位置を返す。
        /// </summary>
        public static float3 ApplyCoulombFriction(
            float3 xNew,
            float3 xPrev,
            float3 bodyDisplacement,
            float3 normal,
            float pushout,
            float muStatic,
            float muDynamic)
        {
            float3 unusedApplied = float3.zero;
            return ApplyCoulombFrictionIncremental(
                xNew,
                xPrev,
                bodyDisplacement,
                normal,
                pushout,
                ref unusedApplied,
                muStatic,
                muDynamic);
        }

        /// <summary>
        /// サブステップ内の累積垂直押し出し量 totalPushout と既適用摩擦補正ベクトル accumulatedFrictionApplied を用いて、
        /// 複数反復（iter = 0..N）を跨いでも二重減算なく静止／動クーロン摩擦を厳密維持する。
        /// 静止摩擦から動摩擦へ遷移した際も累積接線補正を動摩擦上限 μ_d * P へ再クランプし、必要なら解放方向へ補正する。
        /// </summary>
        public static float3 ApplyCoulombFrictionIncremental(
            float3 xNew,
            float3 xPrev,
            float3 bodyDisplacement,
            float3 normal,
            float totalPushout,
            ref float3 accumulatedFrictionApplied,
            float muStatic,
            float muDynamic)
        {
            float3 n = math.normalizesafe(normal);
            if (math.lengthsq(n) <= 0.5f)
            {
                return xNew;
            }

            // 既適用の累積摩擦補正ベクトルを現在の接触接平面へ射影する
            float3 prevTang = accumulatedFrictionApplied - math.dot(accumulatedFrictionApplied, n) * n;

            float effectiveStatic = math.max(0.0f, muStatic);
            float effectiveDynamic = math.clamp(muDynamic, 0.0f, effectiveStatic);

            if (totalPushout <= 0.0f || effectiveStatic <= 0.0f)
            {
                accumulatedFrictionApplied = float3.zero;
                return xNew + prevTang;
            }

            // 前サブステップのボディ表面移動を差し引いた接触面上の相対変位
            float3 dxRel = xNew - (xPrev + bodyDisplacement);
            float3 dxTang = dxRel - math.dot(dxRel, n) * n;

            // 前反復までに除去済みの接線滑りベクトル prevTang を戻した「摩擦なし試行接線変位」
            float3 dxTangOrig = dxTang + prevTang;
            float dTangOrig = math.length(dxTangOrig);

            float3 targetTang;
            if (dTangOrig <= TangentialEpsilon)
            {
                targetTang = float3.zero;
            }
            else if (dTangOrig <= effectiveStatic * totalPushout)
            {
                // 累積垂直抗力に対する静止摩擦コーン内なら相対接線滑りを完全停止（肩に乗った毛束が留まる）
                targetTang = dxTangOrig;
            }
            else if (effectiveDynamic <= 0.0f)
            {
                // 静止摩擦を破り動摩擦が 0 なら既適用の摩擦補正を完全解放
                targetTang = float3.zero;
            }
            else
            {
                // 静止摩擦を超えたら動摩擦上限 μ_d * P へ毎回再クランプ（超過分は解放方向へ戻す）
                float maxFrictionTotal = effectiveDynamic * totalPushout;
                float clampedMag = math.min(maxFrictionTotal, dTangOrig);
                targetTang = dxTangOrig * (clampedMag / dTangOrig);
            }

            float3 deltaTang = targetTang - prevTang;
            accumulatedFrictionApplied = targetTang;
            return xNew - deltaTang;
        }

        /// <summary>
        /// 全ガイドロッドの自由粒子に対し、Smooth-Min ボディ SDF 衝突押し出しと
        /// 累積垂直抗力ベース相対クーロン摩擦を射影する。
        /// </summary>
        public static void Project(
            PonytailState state,
            in BodySdfRigPair rigPair,
            in SolverConfig config,
            float prevTau,
            float currTau)
        {
            if (rigPair.PrimitiveCount <= 0)
            {
                return;
            }

            float muStatic = config.BodyStaticFriction;
            float muDynamic = config.BodyDynamicFriction;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            bool projectMidpoints = config.EnableSegmentMidpointSdfProjection;

            for (int r = 0; r < state.RodCount; r++)
            {
                // 1. セグメント中点の事前押し出し（鎖骨・肩の曲面稜線への弦食い込み防止、任意有効）
                if (projectMidpoints)
                {
                    for (int i = 0; i < state.SegmentsPerRod; i++)
                    {
                        int idxA = state.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        float wA = state.InvMasses[idxA];
                        float wB = state.InvMasses[idxB];
                        float wSum = wA + wB;
                        if (wSum <= 0.0f)
                        {
                            continue;
                        }

                        float3 xA = state.Positions[idxA];
                        float3 xB = state.Positions[idxB];
                        float3 mid = 0.5f * (xA + xB);
                        float midMargin = 0.5f * (state.CollisionRadii[idxA] + state.CollisionRadii[idxB]) + clearance;

                        float dMid = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, mid);
                        if (midMargin - dMid <= 0.0f || !math.isfinite(dMid))
                        {
                            continue;
                        }

                        SdfSample midSample = BodySdfEvaluator.Evaluate(rigPair, prevTau, currTau, mid);
                        float midPen = midMargin - midSample.Distance;
                        if (midPen <= 0.0f || !math.isfinite(midPen))
                        {
                            continue;
                        }

                        float shareA = wA / wSum;
                        float shareB = wB / wSum;

                        // 中点 m = 0.5*(xA + xB) を midPen だけ法線方向へ押し出すため、
                        // XPBD 勾配 (0.5*n, 0.5*n) に従い各端点の押し出し量を 2 * midPen * share とする。
                        if (wA > 0.0f)
                        {
                            float pushA = 2.0f * midPen * shareA;
                            float3 pushedA = xA + midSample.Normal * pushA;
                            ResolveBodyContact(
                                state,
                                idxA,
                                pushedA,
                                midSample.Normal,
                                midSample.BodyDisplacement,
                                pushA,
                                muStatic,
                                muDynamic);
                        }

                        if (wB > 0.0f)
                        {
                            float pushB = 2.0f * midPen * shareB;
                            float3 pushedB = xB + midSample.Normal * pushB;
                            ResolveBodyContact(
                                state,
                                idxB,
                                pushedB,
                                midSample.Normal,
                                midSample.BodyDisplacement,
                                pushB,
                                muStatic,
                                muDynamic);
                        }
                    }
                }

                // 2. 第0粒子は TieFrame 固定端（InvMass == 0）のため自由粒子 1..NodesPerRod-1 へ厳格押し出し＋累積相対クーロン摩擦
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 x = state.Positions[nodeIdx];
                    float contactMargin = state.CollisionRadii[nodeIdx] + clearance;

                    float d = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, x);
                    float penetration = contactMargin - d;
                    if (penetration > 0.0f && math.isfinite(penetration))
                    {
                        SdfSample sample = BodySdfEvaluator.Evaluate(rigPair, prevTau, currTau, x);
                        float exactPenetration = contactMargin - sample.Distance;
                        if (exactPenetration <= 0.0f || !math.isfinite(exactPenetration))
                        {
                            continue;
                        }

                        float3 xPushed = x + sample.Normal * exactPenetration;
                        ResolveBodyContact(
                            state,
                            nodeIdx,
                            xPushed,
                            sample.Normal,
                            sample.BodyDisplacement,
                            exactPenetration,
                            muStatic,
                            muDynamic);
                    }
                    else if (state.BodyAccumulatedPushout[nodeIdx] > 0.0f &&
                             math.isfinite(d) &&
                             (d - contactMargin) <= SurfaceStickyToleranceMeters &&
                             math.lengthsq(state.BodyLastContactNormal[nodeIdx]) > 0.5f)
                    {
                        // iter >= 1 で Stretch-Shear 後に表面直上へ留まっている粒子も、
                        // 同サブステップの前反復で得た累積垂直抗力を忘れず静止／動摩擦コーンを再適用する
                        float3 frictionApplied = state.BodyAccumulatedFrictionApplied[nodeIdx];
                        float3 xFinal = ApplyCoulombFrictionIncremental(
                            x,
                            state.PrevPositions[nodeIdx],
                            state.BodyLastContactDisplacement[nodeIdx],
                            state.BodyLastContactNormal[nodeIdx],
                            state.BodyAccumulatedPushout[nodeIdx],
                            ref frictionApplied,
                            muStatic,
                            muDynamic);

                        state.BodyAccumulatedFrictionApplied[nodeIdx] = frictionApplied;
                        state.Positions[nodeIdx] = xFinal;
                    }
                }
            }
        }

        /// <summary>
        /// 単一接触の摩擦解決を行う。
        /// 前回接触と同一接平面（cosθ >= SameContactPlaneCosThreshold）なら法線射影した累積垂直抗力と
        /// 3次元摩擦補正ベクトルを共有し、異なる法線の接触は別個の摩擦コーンとして独立クランプする。
        /// </summary>
        private static void ResolveBodyContact(
            PonytailState state,
            int nodeIdx,
            float3 xPushed,
            float3 normal,
            float3 bodyDisplacement,
            float pushout,
            float muStatic,
            float muDynamic)
        {
            float prevPush = state.BodyAccumulatedPushout[nodeIdx];
            float3 prevNormal = state.BodyLastContactNormal[nodeIdx];

            if (prevPush <= 0.0f)
            {
                float3 frictionVec = float3.zero;
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    xPushed,
                    state.PrevPositions[nodeIdx],
                    bodyDisplacement,
                    normal,
                    pushout,
                    ref frictionVec,
                    muStatic,
                    muDynamic);

                state.BodyAccumulatedPushout[nodeIdx] = pushout;
                state.BodyAccumulatedFrictionApplied[nodeIdx] = frictionVec;
                state.BodyLastContactNormal[nodeIdx] = normal;
                state.BodyLastContactDisplacement[nodeIdx] = bodyDisplacement;
                state.Positions[nodeIdx] = xFinal;
                return;
            }

            float normalAlign = math.dot(prevNormal, normal);
            if (normalAlign >= SameContactPlaneCosThreshold)
            {
                // 同一接触面上の反復・追加押し出し: 前回法線成分を現法線へ射影して合算する
                float totalPush = prevPush * normalAlign + pushout;
                float3 frictionVec = state.BodyAccumulatedFrictionApplied[nodeIdx];
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    xPushed,
                    state.PrevPositions[nodeIdx],
                    bodyDisplacement,
                    normal,
                    totalPush,
                    ref frictionVec,
                    muStatic,
                    muDynamic);

                state.BodyAccumulatedPushout[nodeIdx] = totalPush;
                state.BodyAccumulatedFrictionApplied[nodeIdx] = frictionVec;
                state.BodyLastContactNormal[nodeIdx] = normal;
                state.BodyLastContactDisplacement[nodeIdx] = bodyDisplacement;
                state.Positions[nodeIdx] = xFinal;
                return;
            }

            // 異なる法線の別接触: 前回接触の垂直抗力や摩擦履歴を混ぜず、この接触単独の摩擦コーンでクランプする
            float3 independentFriction = float3.zero;
            float3 xIndependent = ApplyCoulombFrictionIncremental(
                xPushed,
                state.PrevPositions[nodeIdx],
                bodyDisplacement,
                normal,
                pushout,
                ref independentFriction,
                muStatic,
                muDynamic);

            state.Positions[nodeIdx] = xIndependent;

            if (pushout > prevPush)
            {
                state.BodyAccumulatedPushout[nodeIdx] = pushout;
                state.BodyAccumulatedFrictionApplied[nodeIdx] = independentFriction;
                state.BodyLastContactNormal[nodeIdx] = normal;
                state.BodyLastContactDisplacement[nodeIdx] = bodyDisplacement;
            }
        }
    }
}
