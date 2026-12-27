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
            float unusedApplied = 0.0f;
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
        /// サブステップ内の累積垂直押し出し量 totalPushout と既適用摩擦補正量 accumulatedFrictionApplied を用いて、
        /// 複数反復（iter = 0..N）を跨いでも二重減算なく静止／動クーロン摩擦を厳密維持する。
        /// </summary>
        public static float3 ApplyCoulombFrictionIncremental(
            float3 xNew,
            float3 xPrev,
            float3 bodyDisplacement,
            float3 normal,
            float totalPushout,
            ref float accumulatedFrictionApplied,
            float muStatic,
            float muDynamic)
        {
            if (totalPushout <= 0.0f || (muStatic <= 0.0f && muDynamic <= 0.0f))
            {
                return xNew;
            }

            // 前サブステップのボディ表面移動を差し引いた接触面上の相対変位
            float3 dxRel = xNew - (xPrev + bodyDisplacement);
            float3 dxTang = dxRel - math.dot(dxRel, normal) * normal;
            float dTang = math.length(dxTang);

            if (dTang <= TangentialEpsilon)
            {
                return xNew;
            }

            float effectiveStatic = math.max(0.0f, muStatic);
            float effectiveDynamic = math.clamp(muDynamic, 0.0f, effectiveStatic);
            float prevFriction = math.max(0.0f, accumulatedFrictionApplied);
            float dTangOrig = dTang + prevFriction;

            // 累積垂直抗力に対する静止摩擦コーン内なら相対接線滑りを完全停止（肩に乗った毛束が留まる）
            if (dTangOrig <= effectiveStatic * totalPushout)
            {
                accumulatedFrictionApplied = prevFriction + dTang;
                return xNew - dxTang;
            }

            // 静止摩擦を超えたら動摩擦で滑らかに減速しながら滑り落ちる（サブステップ全体の上限で二重減算防止）
            if (effectiveDynamic <= 0.0f)
            {
                return xNew;
            }

            float maxFrictionTotal = effectiveDynamic * totalPushout;
            float additionalFriction = math.clamp(maxFrictionTotal - prevFriction, 0.0f, dTang);
            if (additionalFriction <= 0.0f)
            {
                return xNew;
            }

            accumulatedFrictionApplied = prevFriction + additionalFriction;
            return xNew - dxTang * (additionalFriction / dTang);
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
                            float totalPushA = state.BodyAccumulatedPushout[idxA] + pushA;
                            float frictionA = state.BodyAccumulatedFrictionApplied[idxA];
                            state.BodyAccumulatedPushout[idxA] = totalPushA;
                            state.BodyLastContactNormal[idxA] = midSample.Normal;
                            state.BodyLastContactDisplacement[idxA] = midSample.BodyDisplacement;

                            state.Positions[idxA] = ApplyCoulombFrictionIncremental(
                                pushedA,
                                state.PrevPositions[idxA],
                                midSample.BodyDisplacement,
                                midSample.Normal,
                                totalPushA,
                                ref frictionA,
                                muStatic,
                                muDynamic);
                            state.BodyAccumulatedFrictionApplied[idxA] = frictionA;
                        }

                        if (wB > 0.0f)
                        {
                            float pushB = 2.0f * midPen * shareB;
                            float3 pushedB = xB + midSample.Normal * pushB;
                            float totalPushB = state.BodyAccumulatedPushout[idxB] + pushB;
                            float frictionB = state.BodyAccumulatedFrictionApplied[idxB];
                            state.BodyAccumulatedPushout[idxB] = totalPushB;
                            state.BodyLastContactNormal[idxB] = midSample.Normal;
                            state.BodyLastContactDisplacement[idxB] = midSample.BodyDisplacement;

                            state.Positions[idxB] = ApplyCoulombFrictionIncremental(
                                pushedB,
                                state.PrevPositions[idxB],
                                midSample.BodyDisplacement,
                                midSample.Normal,
                                totalPushB,
                                ref frictionB,
                                muStatic,
                                muDynamic);
                            state.BodyAccumulatedFrictionApplied[idxB] = frictionB;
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
                        float totalPush = state.BodyAccumulatedPushout[nodeIdx] + exactPenetration;
                        float frictionApplied = state.BodyAccumulatedFrictionApplied[nodeIdx];
                        state.BodyAccumulatedPushout[nodeIdx] = totalPush;
                        state.BodyLastContactNormal[nodeIdx] = sample.Normal;
                        state.BodyLastContactDisplacement[nodeIdx] = sample.BodyDisplacement;

                        float3 xFinal = ApplyCoulombFrictionIncremental(
                            xPushed,
                            state.PrevPositions[nodeIdx],
                            sample.BodyDisplacement,
                            sample.Normal,
                            totalPush,
                            ref frictionApplied,
                            muStatic,
                            muDynamic);

                        state.BodyAccumulatedFrictionApplied[nodeIdx] = frictionApplied;
                        state.Positions[nodeIdx] = xFinal;
                    }
                    else if (state.BodyAccumulatedPushout[nodeIdx] > 0.0f &&
                             math.isfinite(d) &&
                             (d - contactMargin) <= SurfaceStickyToleranceMeters)
                    {
                        // iter >= 1 で Stretch-Shear 後に表面直上へ留まっている粒子も、
                        // 同サブステップの前反復で得た累積垂直抗力を忘れず静止摩擦コーンを再適用する
                        float frictionApplied = state.BodyAccumulatedFrictionApplied[nodeIdx];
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
    }
}
