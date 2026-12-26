using Babinski.Physics.Collision;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// Stage 2 直接インタラクション向けの事前フック制約群（Zero-GC・Burst 互換）。
    /// - 掴みピン制約：XPBD 累積ラグランジュ乗数から実張力 [N] を監視し、閾値超過ですり抜け解除する
    /// - 動的インタラクション球：撫でる・かき分ける操作用の見えない球体 SDF 衝突＋相対クーロン摩擦
    /// </summary>
    public static class Stage2Constraints
    {
        private const float DistanceEpsilon = 1.0e-7f;

        /// <summary>
        /// サブステップ開始時に、非アクティブ化された掴みピンのすり抜けフラグと張力テレメトリをクリアする。
        /// </summary>
        public static void PrepareGrabPinsForSubstep(PonytailState state, in Stage2Input stage2Input)
        {
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);

            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                bool active = p < count && stage2Input.GetGrabPin(p).Active;
                if (!active)
                {
                    state.GrabPinSlipped[p] = 0;
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                }
            }
        }

        /// <summary>
        /// アクティブな掴みピン制約を XPBD で射影し、累積張力 F = |lambda| / dt^2 が
        /// MaxTensionNewtons を超えた場合は指から自然にすり抜け（解除）させる。
        /// </summary>
        public static void ProjectGrabPins(PonytailState state, in Stage2Input stage2Input, float dt)
        {
            ProjectGrabPins(state, stage2Input, dt, 1.0f);
        }

        /// <summary>
        /// サブステップ進行度 currTau で補間された掴みターゲットへ向かって XPBD 掴みピン制約を射影する。
        /// </summary>
        public static void ProjectGrabPins(PonytailState state, in Stage2Input stage2Input, float dt, float currTau)
        {
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);
            if (count <= 0)
            {
                return;
            }

            float dtSq = dt * dt;
            float invDtSq = 1.0f / dtSq;

            for (int p = 0; p < count; p++)
            {
                GrabPinInput pin = stage2Input.GetGrabPin(p);
                if (!pin.Active || state.GrabPinSlipped[p] != 0)
                {
                    continue;
                }

                if (pin.RodIndex < 0 || pin.RodIndex >= state.RodCount ||
                    pin.NodeIndex <= 0 || pin.NodeIndex >= state.NodesPerRod)
                {
                    continue;
                }

                int nodeIdx = state.GetNodeIndex(pin.RodIndex, pin.NodeIndex);
                float w = state.InvMasses[nodeIdx];
                if (w <= 0.0f)
                {
                    continue;
                }

                float3 targetPos = pin.EvaluateTarget(currTau);
                if (!math.all(math.isfinite(targetPos)))
                {
                    continue;
                }

                float3 x = state.Positions[nodeIdx];
                float3 diff = x - targetPos;
                float dist = math.length(diff);
                if (dist <= DistanceEpsilon || !math.isfinite(dist))
                {
                    continue;
                }

                float3 dir = diff / dist;
                float alphaTilde = math.max(0.0f, pin.Compliance) * invDtSq;
                float denom = w + alphaTilde;
                if (denom <= 1.0e-20f)
                {
                    continue;
                }

                float lambda = state.LambdaGrabPin[p];
                float dLambda = -(dist + alphaTilde * lambda) / denom;
                float nextLambda = lambda + dLambda;
                float tensionNewtons = math.abs(nextLambda) * invDtSq;
                state.GrabPinTensionsNewtons[p] = tensionNewtons;

                // 保持限界張力を超えたら指からすり抜け解除する
                if (pin.MaxTensionNewtons > 0.0f && tensionNewtons > pin.MaxTensionNewtons)
                {
                    state.GrabPinSlipped[p] = 1;

                    // 破断瞬間のみ保持上限までにクランプし、以降の反復・サブステップでは完全解放
                    float maxLambda = pin.MaxTensionNewtons * dtSq;
                    float clampedNextLambda = math.clamp(nextLambda, -maxLambda, maxLambda);
                    float clampedDeltaLambda = clampedNextLambda - lambda;
                    state.LambdaGrabPin[p] = clampedNextLambda;
                    state.Positions[nodeIdx] = x + (w * clampedDeltaLambda) * dir;
                    continue;
                }

                state.LambdaGrabPin[p] = nextLambda;
                state.Positions[nodeIdx] = x + (w * dLambda) * dir;
            }
        }

        /// <summary>
        /// 動的インタラクション球（指・手のひら）との衝突押し出しおよび相対クーロン摩擦を射影する。
        /// 細い指球でもセグメント間をすり抜けないよう中点射影＋粒子射影の両方を実行する。
        /// </summary>
        public static void ProjectDynamicSpheres(
            PonytailState state,
            in Stage2Input stage2Input,
            float prevTau,
            float currTau)
        {
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            if (count <= 0)
            {
                return;
            }

            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphere(s);
                if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                float3 prevCenter = sphere.EvaluateCenter(prevTau);
                float3 currCenter = sphere.EvaluateCenter(currTau);
                if (!math.all(math.isfinite(prevCenter)) || !math.all(math.isfinite(currCenter)))
                {
                    continue;
                }

                float3 deltaSphere = currCenter - prevCenter;

                float muStatic = math.max(0.0f, sphere.Friction);
                float muDynamic = muStatic * 0.7f;

                for (int r = 0; r < state.RodCount; r++)
                {
                    // 1. セグメント中点の事前押し出し（細い指球での弦すり抜け防止）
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
                        float midMinDist = sphere.Radius + 0.5f * (state.CollisionRadii[idxA] + state.CollisionRadii[idxB]);
                        float3 midDiff = mid - currCenter;
                        float midDistSq = math.lengthsq(midDiff);
                        if (midDistSq >= midMinDist * midMinDist)
                        {
                            continue;
                        }

                        float midDist = math.sqrt(midDistSq);
                        float3 midNormal = midDist > DistanceEpsilon
                            ? midDiff / midDist
                            : math.normalizesafe(deltaSphere, new float3(0.0f, 1.0f, 0.0f));
                        float midPen = midMinDist - midDist;

                        float shareA = wA / wSum;
                        float shareB = wB / wSum;

                        if (wA > 0.0f)
                        {
                            float pushA = midPen * shareA;
                            state.Positions[idxA] = BodySdfCollision.ApplyCoulombFriction(
                                xA + midNormal * pushA,
                                state.PrevPositions[idxA],
                                deltaSphere,
                                midNormal,
                                pushA,
                                muStatic,
                                muDynamic);
                        }

                        if (wB > 0.0f)
                        {
                            float pushB = midPen * shareB;
                            state.Positions[idxB] = BodySdfCollision.ApplyCoulombFriction(
                                xB + midNormal * pushB,
                                state.PrevPositions[idxB],
                                deltaSphere,
                                midNormal,
                                pushB,
                                muStatic,
                                muDynamic);
                        }
                    }

                    // 2. 自由粒子の厳格押し出し＋相対クーロン摩擦
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        int nodeIdx = state.GetNodeIndex(r, i);
                        if (state.InvMasses[nodeIdx] <= 0.0f)
                        {
                            continue;
                        }

                        float3 x = state.Positions[nodeIdx];
                        float minDist = sphere.Radius + state.CollisionRadii[nodeIdx];
                        float3 diff = x - currCenter;
                        float distSq = math.lengthsq(diff);

                        if (distSq >= minDist * minDist)
                        {
                            continue;
                        }

                        float dist = math.sqrt(distSq);
                        float3 normal = dist > DistanceEpsilon
                            ? diff / dist
                            : math.normalizesafe(deltaSphere, new float3(0.0f, 1.0f, 0.0f));

                        float penetration = minDist - dist;
                        float3 xPushed = x + normal * penetration;
                        state.Positions[nodeIdx] = BodySdfCollision.ApplyCoulombFriction(
                            xPushed,
                            state.PrevPositions[nodeIdx],
                            deltaSphere,
                            normal,
                            penetration,
                            muStatic,
                            muDynamic);
                    }
                }
            }
        }
    }
}
