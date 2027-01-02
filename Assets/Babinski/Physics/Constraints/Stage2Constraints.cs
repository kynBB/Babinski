using Babinski.Physics.Collision;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// Stage 2 直接インタラクション向けの事前フック制約群（Zero-GC・Burst 互換）。
    /// - 掴みピン制約：XPBD 累積ラグランジュ乗数から実張力 [N] を監視し、閾値超過ですり抜け解除する
    /// - 動的インタラクション球：撫でる・かき分ける操作用の見えない球体 SDF 衝突＋相対クーロン摩擦
    /// </summary>
    /// <remarks>
    /// Managed / BurstJob は <c>PonytailStateBuffers</c> 経由で同一の <c>internal static</c> カーネルを共有する。
    /// 将来の性能最適化で精度変更を行う場合は、
    /// <c>BurstSolverEquivalenceTests</c> および <c>Phase4Stage2InteractionTests</c> を再検証すること。
    /// </remarks>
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
            PonytailStateBuffers buffers = state.AsBuffers();
            PrepareGrabPinsForSubstep(ref buffers, in stage2Input);
        }

        internal static void PrepareGrabPinsForSubstep(ref PonytailStateBuffers buffers, in Stage2Input stage2Input)
        {
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);

            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                buffers.LambdaGrabPin[p] = 0.0f;

                bool active = p < count && stage2Input.GetGrabPinOrDefault(p).Active;
                if (!active)
                {
                    buffers.GrabPinSlipped[p] = 0;
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                }
                else if (buffers.GrabPinSlipped[p] == 0)
                {
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                }
            }
        }

        /// <summary>
        /// アクティブな掴みピン制約を XPBD で射影し、累積張力 F = |lambda| / dt^2 が
        /// MaxTensionNewtons を超えた場合は指から自然にすり抜け（解除）させる。
        /// 後方互換・単体テスト専用オーバーロード（currTau = 1.0f 固定でサブステップ間ターゲット補間をバイパスする）。
        /// 通常ソルバ経路でサブステップ境界補間を適用する場合は 4 引数版
        /// <see cref="ProjectGrabPins(PonytailState, in Stage2Input, float, float)"/> を使用すること。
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
            PonytailStateBuffers buffers = state.AsBuffers();
            ProjectGrabPins(ref buffers, in stage2Input, dt, currTau);
        }

        internal static void ProjectGrabPins(ref PonytailStateBuffers buffers, in Stage2Input stage2Input, float dt, float currTau)
        {
            int count = math.clamp(stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);
            if (count <= 0 || dt <= 0.0f || !math.isfinite(dt))
            {
                return;
            }

            double dtSq = (double)dt * (double)dt;
            double invDtSq = 1.0 / dtSq;

            for (int p = 0; p < count; p++)
            {
                GrabPinInput pin = stage2Input.GetGrabPinOrDefault(p);
                if (!pin.Active)
                {
                    buffers.LambdaGrabPin[p] = 0.0f;
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (buffers.GrabPinSlipped[p] != 0)
                {
                    continue;
                }

                if (pin.RodIndex < 0 || pin.RodIndex >= buffers.RodCount ||
                    pin.NodeIndex <= 0 || pin.NodeIndex >= buffers.NodesPerRod)
                {
                    buffers.LambdaGrabPin[p] = 0.0f;
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                int nodeIdx = buffers.GetNodeIndex(pin.RodIndex, pin.NodeIndex);
                double w = buffers.InvMasses[nodeIdx];
                if (w <= 0.0)
                {
                    buffers.LambdaGrabPin[p] = 0.0f;
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                float3 targetPos = pin.EvaluateTarget(currTau);
                if (!math.all(math.isfinite(targetPos)))
                {
                    continue;
                }

                double3 x = (double3)buffers.Positions[nodeIdx];
                double3 diff = x - (double3)targetPos;
                double dist = math.length(diff);
                if (!math.isfinite(dist))
                {
                    buffers.GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (dist <= DistanceEpsilon)
                {
                    // 同サブステップの前反復で収束済みならその累積張力を維持し、初回から目標一致なら 0 N を反映する
                    buffers.GrabPinTensionsNewtons[p] = (float)(math.abs((double)buffers.LambdaGrabPin[p]) * invDtSq);
                    continue;
                }

                double3 dir = diff / dist;
                double alphaTilde = math.max(0.0, (double)pin.Compliance) * invDtSq;
                double denom = w + alphaTilde;
                if (denom <= 1.0e-20)
                {
                    buffers.GrabPinTensionsNewtons[p] = (float)(math.abs((double)buffers.LambdaGrabPin[p]) * invDtSq);
                    continue;
                }

                double lambda = buffers.LambdaGrabPin[p];
                double dLambda = -(dist + alphaTilde * lambda) / denom;
                double nextLambda = lambda + dLambda;
                double tensionNewtons = math.abs(nextLambda) * invDtSq;

                // 保持限界張力を超えたら指からすり抜け解除する
                double maxTension = pin.MaxTensionNewtons;
                if (maxTension > 0.0 && tensionNewtons > maxTension)
                {
                    buffers.GrabPinSlipped[p] = 1;

                    // 破断瞬間のみ保持上限までにクランプし、以降の反復・サブステップでは完全解放
                    double maxLambda = maxTension * dtSq;
                    double clampedNextLambda = math.clamp(nextLambda, -maxLambda, maxLambda);
                    double clampedDeltaLambda = clampedNextLambda - lambda;
                    buffers.LambdaGrabPin[p] = (float)clampedNextLambda;
                    buffers.GrabPinTensionsNewtons[p] = (float)(math.abs(clampedNextLambda) * invDtSq);
                    buffers.Positions[nodeIdx] = (float3)(x + (w * clampedDeltaLambda) * dir);
                    continue;
                }

                buffers.LambdaGrabPin[p] = (float)nextLambda;
                buffers.GrabPinTensionsNewtons[p] = (float)tensionNewtons;
                buffers.Positions[nodeIdx] = (float3)(x + (w * dLambda) * dir);
            }
        }

        /// <summary>
        /// 動的インタラクション球（指・手のひら）との衝突押し出しおよび相対クーロン摩擦を射影する。
        /// 細い指球でもセグメント間をすり抜けないよう線分上の最近点による capsule-segment 射影＋自由粒子射影を実行する。
        /// なお、片側固定端点（wA &lt;= 0 または wB &lt;= 0）では固定アンカーを動かせないため、可動端の重心重みを b
        /// （wA &lt;= 0 なら b1、wB &lt;= 0 なら b0）とすると、0 &lt; b &lt; 0.25（1 / maxSinglePinnedLeverRatio）かつ
        /// wEff &gt; 1.0e-12 の領域で押し出し量を maxSinglePinnedLeverRatio * pen（4 * pen）へ上限クランプする。
        /// このクランプ時の最近点 q の変位は 4 * b * pen に留まるため残留貫通は (1 - 4 * b) * pen となり、
        /// b → 0+ では残留量は微小ではなく上限が pen へ漸近する。
        /// さらに b = 0 特異点（および wEff = w_movable * b^2 &lt;= 1.0e-12）では射影自体を continue でスキップするため、
        /// 両端とも変位せず残留貫通は pen（100%）そのままとなる（数値発散回避を厳密押し出しより優先する安定性例外仕様）。
        /// </summary>
        public static void ProjectDynamicSpheres(
            PonytailState state,
            in Stage2Input stage2Input,
            float prevTau,
            float currTau)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            ProjectDynamicSpheres(ref buffers, in stage2Input, prevTau, currTau);
        }

        private struct PreparedDynamicSphere
        {
            public double3 CurrCenterD;
            public double3 DeltaSphereD;
            public float3 DeltaSphere;
            public double SphereRadiusD;
            public float MuStatic;
            public float MuDynamic;
        }

        private static bool TryPrepareDynamicSphere(
            in Stage2Input stage2Input,
            int sphereIndex,
            float prevTau,
            float currTau,
            out PreparedDynamicSphere prepared)
        {
            DynamicSphereInput sphere = stage2Input.GetDynamicSphereOrDefault(sphereIndex);
            if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
            {
                prepared = default;
                return false;
            }

            float3 prevCenter = sphere.EvaluateCenter(prevTau);
            float3 currCenter = sphere.EvaluateCenter(currTau);
            if (!math.all(math.isfinite(prevCenter)) || !math.all(math.isfinite(currCenter)))
            {
                prepared = default;
                return false;
            }

            double3 prevCenterD = (double3)prevCenter;
            double3 currCenterD = (double3)currCenter;
            double3 deltaSphereD = currCenterD - prevCenterD;
            double muStaticD = math.max(0.0, (double)sphere.Friction);
            double muDynamicD = muStaticD * (2.0 / 3.0);

            prepared = new PreparedDynamicSphere
            {
                CurrCenterD = currCenterD,
                DeltaSphereD = deltaSphereD,
                DeltaSphere = (float3)deltaSphereD,
                SphereRadiusD = sphere.Radius,
                MuStatic = (float)muStaticD,
                MuDynamic = (float)muDynamicD
            };
            return true;
        }

        internal static bool ProjectDynamicSpheres(
            ref PonytailStateBuffers buffers,
            in Stage2Input stage2Input,
            float prevTau,
            float currTau)
        {
            bool anyMoved = false;
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            if (count <= 0)
            {
                return false;
            }

            for (int s = 0; s < count; s++)
            {
                if (!TryPrepareDynamicSphere(in stage2Input, s, prevTau, currTau, out PreparedDynamicSphere prepared))
                {
                    continue;
                }

                for (int r = 0; r < buffers.RodCount; r++)
                {
                    anyMoved |= ProjectSingleDynamicSphereForRod(
                        ref buffers,
                        r,
                        prepared.CurrCenterD,
                        prepared.DeltaSphereD,
                        prepared.DeltaSphere,
                        prepared.SphereRadiusD,
                        prepared.MuStatic,
                        prepared.MuDynamic);
                }
            }

            return anyMoved;
        }

        internal static bool ProjectDynamicSpheresForRod(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            in Stage2Input stage2Input,
            float prevTau,
            float currTau)
        {
            bool anyMoved = false;
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            if (count <= 0)
            {
                return false;
            }

            for (int s = 0; s < count; s++)
            {
                if (!TryPrepareDynamicSphere(in stage2Input, s, prevTau, currTau, out PreparedDynamicSphere prepared))
                {
                    continue;
                }

                anyMoved |= ProjectSingleDynamicSphereForRod(
                    ref buffers,
                    rodIndex,
                    prepared.CurrCenterD,
                    prepared.DeltaSphereD,
                    prepared.DeltaSphere,
                    prepared.SphereRadiusD,
                    prepared.MuStatic,
                    prepared.MuDynamic);
            }

            return anyMoved;
        }

        private static bool ProjectSingleDynamicSphereForRod(
            ref PonytailStateBuffers buffers,
            int r,
            double3 currCenterD,
            double3 deltaSphereD,
            float3 deltaSphere,
            double sphereRadiusD,
            float muStatic,
            float muDynamic)
        {
            const float degenerateSegLenSq = 1.0e-12f;
            const float maxSinglePinnedLeverRatio = 4.0f;
            bool anyMoved = false;

            // 1. 線分最近点を用いた capsule-segment 射影（細い指球の弦すり抜け防止）
            //    最近点 q = b0 * xA + b1 * xB (b0 = 1 - t, b1 = t, t in [0, 1]) に対し、
            //    XPBD の有効逆質量 wEff = wA * b0^2 + wB * b1^2 を用いて
            //      pushA = pen * (wA * b0 / wEff), pushB = pen * (wB * b1 / wEff)
            //    を配分する（両端可動または片側 pinned で可動端重み b >= 0.25 なら q が厳密に pen だけ動く）。
            //    例外: 片側 pinned で 0 < b < 0.25 かつ wEff > 1.0e-12 の場合は 4 * pen クランプにより
            //    残留貫通は (1 - 4 * b) * pen（b -> 0+ で上限 pen に漸近）。b = 0 特異点および
            //    wEff <= 1.0e-12 では continue でスキップするため残留貫通は pen（100%）となる。
            for (int i = 0; i < buffers.SegmentsPerRod; i++)
            {
                int idxA = buffers.GetNodeIndex(r, i);
                int idxB = buffers.GetNodeIndex(r, i + 1);
                double wA = buffers.InvMasses[idxA];
                double wB = buffers.InvMasses[idxB];
                if (wA + wB <= 0.0)
                {
                    continue;
                }

                double3 xA = (double3)buffers.Positions[idxA];
                double3 xB = (double3)buffers.Positions[idxB];
                double3 seg = xB - xA;
                double segLenSq = math.lengthsq(seg);

                double t;
                if (segLenSq <= degenerateSegLenSq)
                {
                    // 退化ケース（セグメント長ゼロ）: 可動端点側へ安全に重みを寄せる
                    t = wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5);
                }
                else
                {
                    t = math.saturate(math.dot(currCenterD - xA, seg) / segLenSq);
                }

                double b0 = 1.0 - t;
                double b1 = t;
                double3 closest = b0 * xA + b1 * xB;
                double segRadius = b0 * (double)buffers.CollisionRadii[idxA] + b1 * (double)buffers.CollisionRadii[idxB];
                double minDist = sphereRadiusD + segRadius;

                double3 diff = closest - currCenterD;
                double distSq = math.lengthsq(diff);
                if (distSq >= minDist * minDist)
                {
                    continue;
                }

                double wEff = wA * (b0 * b0) + wB * (b1 * b1);
                if (wEff <= 1.0e-12)
                {
                    continue;
                }

                double dist = math.sqrt(distSq);
                double3 normalD = dist > DistanceEpsilon
                    ? diff / dist
                    : CosseratMath.NormalizeVec3D(deltaSphereD, new double3(0.0, 1.0, 0.0));
                float3 normal = (float3)normalD;
                double pen = minDist - dist;
                double invWEff = 1.0 / wEff;

                if (wA > 0.0 && b0 > 0.0)
                {
                    double pushA = pen * (wA * b0 * invWEff);
                    if (wB <= 0.0)
                    {
                        pushA = math.min(pushA, pen * maxSinglePinnedLeverRatio);
                    }

                    float3 oldA = buffers.Positions[idxA];
                    float3 newA = BodySdfCollision.ApplyCoulombFriction(
                        (float3)(xA + normalD * pushA),
                        buffers.PrevPositions[idxA],
                        deltaSphere,
                        normal,
                        (float)pushA,
                        muStatic,
                        muDynamic);
                    buffers.Positions[idxA] = newA;
                    if (math.any(math.asuint(newA) != math.asuint(oldA)))
                    {
                        anyMoved = true;
                    }
                }

                if (wB > 0.0 && b1 > 0.0)
                {
                    double pushB = pen * (wB * b1 * invWEff);
                    if (wA <= 0.0)
                    {
                        pushB = math.min(pushB, pen * maxSinglePinnedLeverRatio);
                    }

                    float3 oldB = buffers.Positions[idxB];
                    float3 newB = BodySdfCollision.ApplyCoulombFriction(
                        (float3)(xB + normalD * pushB),
                        buffers.PrevPositions[idxB],
                        deltaSphere,
                        normal,
                        (float)pushB,
                        muStatic,
                        muDynamic);
                    buffers.Positions[idxB] = newB;
                    if (math.any(math.asuint(newB) != math.asuint(oldB)))
                    {
                        anyMoved = true;
                    }
                }
            }

            // 2. 自由粒子の厳格押し出し＋相対クーロン摩擦
            for (int i = 1; i < buffers.NodesPerRod; i++)
            {
                int nodeIdx = buffers.GetNodeIndex(r, i);
                if (buffers.InvMasses[nodeIdx] <= 0.0f)
                {
                    continue;
                }

                double3 x = (double3)buffers.Positions[nodeIdx];
                double minDist = sphereRadiusD + (double)buffers.CollisionRadii[nodeIdx];
                double3 diff = x - currCenterD;
                double distSq = math.lengthsq(diff);

                if (distSq >= minDist * minDist)
                {
                    continue;
                }

                double dist = math.sqrt(distSq);
                double3 normalD = dist > DistanceEpsilon
                    ? diff / dist
                    : CosseratMath.NormalizeVec3D(deltaSphereD, new double3(0.0, 1.0, 0.0));

                double penetration = minDist - dist;
                float3 oldPos = buffers.Positions[nodeIdx];
                float3 xPushed = (float3)(x + normalD * penetration);
                float3 newPos = BodySdfCollision.ApplyCoulombFriction(
                    xPushed,
                    buffers.PrevPositions[nodeIdx],
                    deltaSphere,
                    (float3)normalD,
                    (float)penetration,
                    muStatic,
                    muDynamic);
                buffers.Positions[nodeIdx] = newPos;
                if (math.any(math.asuint(newPos) != math.asuint(oldPos)))
                {
                    anyMoved = true;
                }
            }

            return anyMoved;
        }
    }
}
