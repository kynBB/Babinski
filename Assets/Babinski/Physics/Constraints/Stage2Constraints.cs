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
        /// サブステップ開始時に掴みピン制約の内部状態を初期化する。
        /// 標準的な XPBD 運用（PonytailState.ClearLagrangeMultipliers と同方針）に従い、
        /// サブステップ間の warm start は行わず全スロットの LambdaGrabPin を毎サブステップ 0 リセットする。
        /// これにより、張力 F = |lambda| / dt^2 が常に現サブステップの拘束違反のみに対応し、
        /// 非アクティブ化→再アクティブ化時の残留 λ による即すり抜け・過大補正を防ぐ。
        /// また、非アクティブピンはすり抜けフラグと張力テレメトリを 0 クリアし、
        /// 未すり抜けのアクティブピンも張力テレメトリを 0 クリアして早期 continue 時の stale 値を防ぐ
        /// （すり抜け済みのアクティブピンは解放されるまで破断時のクランプ済み張力を保持する）。
        /// </summary>
        public static void PrepareGrabPinsForSubstep(PonytailState state, in Stage2Input stage2Input)
        {
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);

            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                state.LambdaGrabPin[p] = 0.0f;

                bool active = p < count && stage2Input.GetGrabPin(p).Active;
                if (!active)
                {
                    state.GrabPinSlipped[p] = 0;
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                }
                else if (state.GrabPinSlipped[p] == 0)
                {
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
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);
            if (count <= 0 || dt <= 0.0f || !math.isfinite(dt))
            {
                return;
            }

            float dtSq = dt * dt;
            float invDtSq = 1.0f / dtSq;

            for (int p = 0; p < count; p++)
            {
                GrabPinInput pin = stage2Input.GetGrabPin(p);
                if (!pin.Active)
                {
                    state.LambdaGrabPin[p] = 0.0f;
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (state.GrabPinSlipped[p] != 0)
                {
                    continue;
                }

                if (pin.RodIndex < 0 || pin.RodIndex >= state.RodCount ||
                    pin.NodeIndex <= 0 || pin.NodeIndex >= state.NodesPerRod)
                {
                    state.LambdaGrabPin[p] = 0.0f;
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                int nodeIdx = state.GetNodeIndex(pin.RodIndex, pin.NodeIndex);
                float w = state.InvMasses[nodeIdx];
                if (w <= 0.0f)
                {
                    state.LambdaGrabPin[p] = 0.0f;
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                float3 x = state.Positions[nodeIdx];
                float3 diff = x - pin.TargetWorldPos;
                float dist = math.length(diff);
                if (!math.isfinite(dist))
                {
                    state.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (dist <= DistanceEpsilon)
                {
                    // 同サブステップの前反復で収束済みならその累積張力を維持し、初回から目標一致なら 0 N を反映する
                    state.GrabPinTensionsNewtons[p] = math.abs(state.LambdaGrabPin[p]) * invDtSq;
                    continue;
                }

                float3 dir = diff / dist;
                float alphaTilde = math.max(0.0f, pin.Compliance) * invDtSq;
                float denom = w + alphaTilde;
                if (denom <= 1.0e-20f)
                {
                    state.GrabPinTensionsNewtons[p] = math.abs(state.LambdaGrabPin[p]) * invDtSq;
                    continue;
                }

                float lambda = state.LambdaGrabPin[p];
                float dLambda = -(dist + alphaTilde * lambda) / denom;
                float nextLambda = lambda + dLambda;
                float tensionNewtons = math.abs(nextLambda) * invDtSq;

                // 保持限界張力を超えたら指からすり抜け解除する
                if (pin.MaxTensionNewtons > 0.0f && tensionNewtons > pin.MaxTensionNewtons)
                {
                    state.GrabPinSlipped[p] = 1;

                    // 破断瞬間のみ保持上限までにクランプし、以降の反復・サブステップでは完全解放
                    float maxLambda = pin.MaxTensionNewtons * dtSq;
                    float clampedNextLambda = math.clamp(nextLambda, -maxLambda, maxLambda);
                    float clampedDeltaLambda = clampedNextLambda - lambda;
                    state.LambdaGrabPin[p] = clampedNextLambda;
                    state.GrabPinTensionsNewtons[p] = math.abs(clampedNextLambda) * invDtSq;
                    state.Positions[nodeIdx] = x + (w * clampedDeltaLambda) * dir;
                    continue;
                }

                state.LambdaGrabPin[p] = nextLambda;
                state.GrabPinTensionsNewtons[p] = tensionNewtons;
                state.Positions[nodeIdx] = x + (w * dLambda) * dir;
            }
        }

        /// <summary>
        /// 動的インタラクション球（指・手のひら）との衝突押し出しおよび相対クーロン摩擦を射影する。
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
                if (!sphere.Active || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                float3 prevCenter = sphere.EvaluateCenter(prevTau);
                float3 currCenter = sphere.EvaluateCenter(currTau);
                float3 deltaSphere = currCenter - prevCenter;

                float muStatic = math.max(0.0f, sphere.Friction);
                float muDynamic = muStatic * (2.0f / 3.0f);

                for (int r = 0; r < state.RodCount; r++)
                {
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
