using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Collision
{
    /// <summary>
    /// ボディ SDF 射影結果（移動有無・貫通または非有限値の検出有無・セーフスフィアスキップ数）。
    /// </summary>
    internal struct BodySdfProjectionResult
    {
        public bool AnyMoved;
        public bool AnyPenetrationOrNonFinite;
        public int SafeSphereSkippedNodes;
        public int SafeSphereSkippedMidpoints;
    }

    /// <summary>
    /// 解析ボディ SDF に対する貫通押し出し＋相対ボディ変位補正付き静止／動クーロン摩擦射影。
    /// 接触面（プリミティブ ID・接触経路・正規化法線）ごとに独立した摩擦スロットを保持し、
    /// 複数接触の独立コーン維持・消滅時／法線急変時の摩擦解放・中点接触との一貫した sticky 再適用を実現する。
    /// </summary>
    /// <remarks>
    /// Managed / BurstJob は <c>PonytailStateBuffers</c> 経由で同一の <c>internal static</c> カーネルを共有する。
    /// 将来の性能最適化で精度変更を行う場合は、
    /// <c>BurstSolverEquivalenceTests</c>・<c>CollisionAndFrictionTests</c> および <c>PhysicsCoreStabilityTests</c> を再検証すること。
    /// </remarks>
    public static class BodySdfCollision
    {
        private const float TangentialEpsilon = 1.0e-9f;
        private const float SurfaceStickyToleranceMeters = 2.0e-4f;
        private const float SameContactPlaneCosThreshold = 0.95f;
        private const float ReleaseEpsilonSq = 1.0e-18f;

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
        /// 不正な法線（ゼロ長・NaN・Inf）または totalPushout <= 0・非有限・muStatic <= 0 が渡された場合は、
        /// 法線変化に伴う法線成分の取りこぼしを防ぐため既適用摩擦ベクトルを全成分そのまま解放してゼロクリアする
        /// （接触面非貫通ガードが必要な経路では <see cref="ReleaseFrictionNonPenetrating"/> または合成 SDF 再検証で保護する）。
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
            double3 safePrevApplied = math.all(math.isfinite(accumulatedFrictionApplied))
                ? (double3)accumulatedFrictionApplied
                : double3.zero;

            double3 rawN = (double3)normal;
            double rawNLenSq = math.dot(rawN, rawN);
            if (!math.all(math.isfinite(rawN)) || !math.isfinite(rawNLenSq) || rawNLenSq <= 1.0e-30)
            {
                accumulatedFrictionApplied = float3.zero;
                return (float3)((double3)xNew + safePrevApplied);
            }

            double3 n = rawN / math.sqrt(rawNLenSq);
            double3 xNewD = (double3)xNew;

            double effectiveStatic = math.max(0.0, (double)muStatic);
            double effectiveDynamic = math.clamp((double)muDynamic, 0.0, effectiveStatic);
            double totalPushD = totalPushout;

            if (totalPushD <= 0.0 || !math.isfinite(totalPushD) || effectiveStatic <= 0.0)
            {
                accumulatedFrictionApplied = float3.zero;
                // 法線変化時に既適用摩擦ベクトルの法線成分を落とさないよう、不正法線時と同一の全成分解放契約で戻す
                return (float3)(xNewD + safePrevApplied);
            }

            // 既適用の累積摩擦補正ベクトルを現在の接触接平面へ射影する
            double3 prevTang = safePrevApplied - math.dot(safePrevApplied, n) * n;

            // 前サブステップのボディ表面移動を差し引いた接触面上の相対変位
            double3 dxRel = xNewD - ((double3)xPrev + (double3)bodyDisplacement);
            double3 dxTang = dxRel - math.dot(dxRel, n) * n;

            // 前反復までに除去済みの接線滑りベクトル prevTang を戻した「摩擦なし試行接線変位」
            double3 dxTangOrig = dxTang + prevTang;
            double dTangOrig = math.length(dxTangOrig);

            double3 targetTang;
            if (dTangOrig <= TangentialEpsilon)
            {
                targetTang = double3.zero;
            }
            else if (dTangOrig <= effectiveStatic * totalPushD)
            {
                targetTang = dxTangOrig;
            }
            else if (effectiveDynamic <= 0.0)
            {
                targetTang = double3.zero;
            }
            else
            {
                double maxFrictionTotal = effectiveDynamic * totalPushD;
                double clampedMag = math.min(maxFrictionTotal, dTangOrig);
                targetTang = dxTangOrig * (clampedMag / dTangOrig);
            }

            double3 deltaTang = targetTang - prevTang;
            accumulatedFrictionApplied = (float3)targetTang;
            return (float3)(xNewD - deltaTang);
        }

        /// <summary>
        /// 全ガイドロッドの自由粒子に対し、Smooth-Min ボディ SDF 衝突押し出しと
        /// 接触面別・累積垂直抗力ベース相対クーロン摩擦を射影する。
        /// </summary>
        public static void Project(
            PonytailState state,
            in BodySdfRigPair rigPair,
            in SolverConfig config,
            float prevTau,
            float currTau)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            EvaluatedBodySdfRig evaluatedRig = BodySdfEvaluator.Precompute(in rigPair, prevTau, currTau);
            Project(ref buffers, in evaluatedRig, in config);
        }

        internal static void Project(
            ref PonytailStateBuffers buffers,
            in EvaluatedBodySdfRig evaluatedRig,
            in SolverConfig config)
        {
            Project(ref buffers, in evaluatedRig, in config, useSafeSpheres: false);
        }

        internal static BodySdfProjectionResult Project(
            ref PonytailStateBuffers buffers,
            in EvaluatedBodySdfRig evaluatedRig,
            in SolverConfig config,
            bool useSafeSpheres)
        {
            BodySdfProjectionResult result = default;
            if (evaluatedRig.PrimitiveCount <= 0)
            {
                result.AnyMoved = ReleaseAllBodyContacts(ref buffers);
                return result;
            }

            for (int r = 0; r < buffers.RodCount; r++)
            {
                BodySdfProjectionResult rodRes = ProjectRod(ref buffers, r, in evaluatedRig, in config, useSafeSpheres);
                result.AnyMoved |= rodRes.AnyMoved;
                result.AnyPenetrationOrNonFinite |= rodRes.AnyPenetrationOrNonFinite;
                result.SafeSphereSkippedNodes += rodRes.SafeSphereSkippedNodes;
                result.SafeSphereSkippedMidpoints += rodRes.SafeSphereSkippedMidpoints;
            }

            return result;
        }

        internal static BodySdfProjectionResult ProjectRod(
            ref PonytailStateBuffers buffers,
            int r,
            in EvaluatedBodySdfRig evaluatedRig,
            in SolverConfig config,
            bool useSafeSpheres)
        {
            BodySdfProjectionResult result = default;
            if (evaluatedRig.PrimitiveCount <= 0)
            {
                result.AnyMoved = ReleaseAllBodyContactsForRod(ref buffers, r);
                return result;
            }

            float muStatic = config.BodyStaticFriction;
            float muDynamic = config.BodyDynamicFriction;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            bool projectMidpoints = config.EnableSegmentMidpointSdfProjection;
            double invSafeLip = evaluatedRig.InvSafeLipschitz;
            float4 invalidSphere = new float4(0.0f, 0.0f, 0.0f, -1.0f);
            bool canUseSafeSpheres =
                useSafeSpheres &&
                invSafeLip > 0.0 &&
                buffers.SdfSafeSphereNodes.IsCreated &&
                buffers.SdfSafeSphereNodes.Length >= buffers.TotalNodeCount &&
                (!projectMidpoints || (buffers.SdfSafeSphereMidpoints.IsCreated && buffers.SdfSafeSphereMidpoints.Length >= buffers.TotalSegmentCount));

            // この ProjectRod パスでの接触消滅判定のため、自ロッドの既存アクティブスロットの ActiveInCurrentPass を 0 にリセット
            int nodeStart = r * buffers.NodesPerRod;
            int nodeEnd = nodeStart + buffers.NodesPerRod;
            for (int nodeIdx = nodeStart; nodeIdx < nodeEnd; nodeIdx++)
            {
                int slotCount = buffers.BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < slotCount; s++)
                {
                    BodyContactFrictionSlot slot = buffers.BodyContactSlots[baseIdx + s];
                    slot.ActiveInCurrentPass = 0;
                    buffers.BodyContactSlots[baseIdx + s] = slot;
                }
            }

            // 1. セグメント中点の事前押し出し＋接触面別摩擦（鎖骨・肩の曲面稜線への弦食い込み防止、任意有効）
            if (projectMidpoints)
                {
                    for (int i = 0; i < buffers.SegmentsPerRod; i++)
                    {
                        int idxA = buffers.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        float wA = buffers.InvMasses[idxA];
                        float wB = buffers.InvMasses[idxB];
                        float wSum = wA + wB;
                        if (wSum <= 0.0f)
                        {
                            continue;
                        }

                        float3 xA = buffers.Positions[idxA];
                        float3 xB = buffers.Positions[idxB];
                        float3 mid = (float3)(0.5 * ((double3)xA + (double3)xB));
                        int segIdx = buffers.GetSegmentIndex(r, i);
                        bool noContactSlots = buffers.BodyContactSlotCounts[idxA] == 0 && buffers.BodyContactSlotCounts[idxB] == 0;

                        if (canUseSafeSpheres && noContactSlots)
                        {
                            float4 sphere = buffers.SdfSafeSphereMidpoints[segIdx];
                            if (sphere.w > 0.0f)
                            {
                                double distSq = math.lengthsq((double3)mid - (double3)sphere.xyz);
                                double rSafe = sphere.w;
                                if (distSq < rSafe * rSafe)
                                {
                                    result.SafeSphereSkippedMidpoints++;
                                    continue;
                                }
                            }
                        }

                        float midMargin = (float)(0.5 * ((double)buffers.CollisionRadii[idxA] + (double)buffers.CollisionRadii[idxB]) + (double)clearance);

                        float dMid = BodySdfEvaluator.EvaluateDistance(in evaluatedRig, mid);
                        if (!math.isfinite(dMid))
                        {
                            result.AnyPenetrationOrNonFinite = true;
                            if (canUseSafeSpheres)
                            {
                                buffers.SdfSafeSphereMidpoints[segIdx] = invalidSphere;
                            }

                            continue;
                        }

                        float midPenEst = midMargin - dMid;
                        if (midPenEst > 0.0f)
                        {
                            result.AnyPenetrationOrNonFinite = true;
                            if (canUseSafeSpheres)
                            {
                                buffers.SdfSafeSphereMidpoints[segIdx] = invalidSphere;
                            }

                            SdfSample midSample = BodySdfEvaluator.Evaluate(in evaluatedRig, mid);
                            float midPen = midMargin - midSample.Distance;
                            if (midPen <= 0.0f || !math.isfinite(midPen))
                            {
                                continue;
                            }

                            double shareA = (double)wA / (double)wSum;
                            double shareB = (double)wB / (double)wSum;

                            // 中点 m = 0.5*(xA + xB) を midPen だけ法線方向へ押し出すため、
                            // XPBD 勾配 (0.5*n, 0.5*n) に従い各端点の押し出し量を 2 * midPen * share とする。
                            if (wA > 0.0f)
                            {
                                float pushA = (float)(2.0 * (double)midPen * shareA);
                                float3 pushedA = (float3)((double3)xA + (double3)midSample.Normal * (double)pushA);
                                ResolveBodyContact(
                                    ref buffers,
                                    idxA,
                                    midSample.DominantPrimitiveIndex,
                                    BodyContactKind.Midpoint,
                                    i,
                                    pushedA,
                                    midSample.Normal,
                                    midSample.BodyDisplacement,
                                    pushA,
                                    muStatic,
                                    muDynamic);
                                if (math.any(math.asuint(buffers.Positions[idxA]) != math.asuint(xA)))
                                {
                                    result.AnyMoved = true;
                                }
                            }

                            if (wB > 0.0f)
                            {
                                float pushB = (float)(2.0 * (double)midPen * shareB);
                                float3 pushedB = (float3)((double3)xB + (double3)midSample.Normal * (double)pushB);
                                ResolveBodyContact(
                                    ref buffers,
                                    idxB,
                                    midSample.DominantPrimitiveIndex,
                                    BodyContactKind.Midpoint,
                                    i,
                                    pushedB,
                                    midSample.Normal,
                                    midSample.BodyDisplacement,
                                    pushB,
                                    muStatic,
                                    muDynamic);
                                if (math.any(math.asuint(buffers.Positions[idxB]) != math.asuint(xB)))
                                {
                                    result.AnyMoved = true;
                                }
                            }
                        }
                        else if (((double)dMid - (double)midMargin) <= (double)SurfaceStickyToleranceMeters)
                        {
                            if (canUseSafeSpheres)
                            {
                                buffers.SdfSafeSphereMidpoints[segIdx] = invalidSphere;
                            }

                            // 非貫通だが中点が表面直上にある場合、ノード単体側と同等の sticky 再適用を行い接触経路間の一貫性を保つ
                            if (wA > 0.0f && buffers.BodyContactSlotCounts[idxA] > 0)
                            {
                                float3 beforeA = buffers.Positions[idxA];
                                ReapplyStickyContactsForQuery(
                                    ref buffers,
                                    idxA,
                                    BodyContactKind.Midpoint,
                                    i,
                                    in evaluatedRig,
                                    mid,
                                    midMargin,
                                    muStatic,
                                    muDynamic);
                                if (math.any(math.asuint(buffers.Positions[idxA]) != math.asuint(beforeA)))
                                {
                                    result.AnyMoved = true;
                                }
                            }

                            if (wB > 0.0f && buffers.BodyContactSlotCounts[idxB] > 0)
                            {
                                float3 beforeB = buffers.Positions[idxB];
                                ReapplyStickyContactsForQuery(
                                    ref buffers,
                                    idxB,
                                    BodyContactKind.Midpoint,
                                    i,
                                    in evaluatedRig,
                                    mid,
                                    midMargin,
                                    muStatic,
                                    muDynamic);
                                if (math.any(math.asuint(buffers.Positions[idxB]) != math.asuint(beforeB)))
                                {
                                    result.AnyMoved = true;
                                }
                            }
                        }
                        else if (canUseSafeSpheres)
                        {
                            if (math.all(math.isfinite(mid)))
                            {
                                double excess = (double)dMid - ((double)midMargin + (double)SurfaceStickyToleranceMeters);
                                float safeRad = (float)(excess * invSafeLip);
                                buffers.SdfSafeSphereMidpoints[segIdx] = (math.isfinite(safeRad) && safeRad > 1.0e-6f)
                                    ? new float4(mid, safeRad * 0.999f)
                                    : invalidSphere;
                            }
                            else
                            {
                                buffers.SdfSafeSphereMidpoints[segIdx] = invalidSphere;
                            }
                        }
                    }
                }

                // 2. 第0粒子は TieFrame 固定端（InvMass == 0）のため自由粒子 1..NodesPerRod-1 へ厳格押し出し＋接触面別相対クーロン摩擦
                for (int i = 1; i < buffers.NodesPerRod; i++)
                {
                    int nodeIdx = buffers.GetNodeIndex(r, i);
                    if (buffers.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    int slotCountAtEntry = buffers.BodyContactSlotCounts[nodeIdx];
                    float3 x = buffers.Positions[nodeIdx];
                    if (canUseSafeSpheres && slotCountAtEntry == 0)
                    {
                        float4 sphere = buffers.SdfSafeSphereNodes[nodeIdx];
                        if (sphere.w > 0.0f)
                        {
                            double distSq = math.lengthsq((double3)x - (double3)sphere.xyz);
                            double rSafe = sphere.w;
                            if (distSq < rSafe * rSafe)
                            {
                                result.SafeSphereSkippedNodes++;
                                continue;
                            }
                        }
                    }

                    float3 posBeforeNode = x;
                    float contactMargin = buffers.CollisionRadii[nodeIdx] + clearance;

                    float d = BodySdfEvaluator.EvaluateDistance(in evaluatedRig, x);
                    if (math.isfinite(d))
                    {
                        float penetration = contactMargin - d;
                        if (penetration > 0.0f)
                        {
                            result.AnyPenetrationOrNonFinite = true;
                            if (canUseSafeSpheres)
                            {
                                buffers.SdfSafeSphereNodes[nodeIdx] = invalidSphere;
                            }

                            SdfSample sample = BodySdfEvaluator.Evaluate(in evaluatedRig, x);
                            float exactPenetration = contactMargin - sample.Distance;
                            if (exactPenetration > 0.0f && math.isfinite(exactPenetration))
                            {
                                float3 xPushed = (float3)((double3)x + (double3)sample.Normal * (double)exactPenetration);
                                ResolveBodyContact(
                                    ref buffers,
                                    nodeIdx,
                                    sample.DominantPrimitiveIndex,
                                    BodyContactKind.Node,
                                    -1,
                                    xPushed,
                                    sample.Normal,
                                    sample.BodyDisplacement,
                                    exactPenetration,
                                    muStatic,
                                    muDynamic);

                                // 複数プリミティブ接触（継ぎ目等）で同一ノードに別の Node スロットが併存している場合、
                                // まだ表面直上に留まっている他接触面にも独立に sticky 再適用を行う
                                if (buffers.BodyContactSlotCounts[nodeIdx] > 1)
                                {
                                    ReapplyStickyContactsForQuery(
                                        ref buffers,
                                        nodeIdx,
                                        BodyContactKind.Node,
                                        -1,
                                        in evaluatedRig,
                                        buffers.Positions[nodeIdx],
                                        contactMargin,
                                        muStatic,
                                        muDynamic);
                                }
                            }
                        }
                        else if (slotCountAtEntry > 0 &&
                                 ((double)d - (double)contactMargin) <= (double)SurfaceStickyToleranceMeters)
                        {
                            if (canUseSafeSpheres)
                            {
                                buffers.SdfSafeSphereNodes[nodeIdx] = invalidSphere;
                            }

                            // iter >= 1 で Stretch-Shear 後に表面直上へ留まっている粒子も、
                            // 同サブステップ内で維持されている各接触面の累積垂直抗力を忘れず静止／動摩擦コーンを再適用する
                            ReapplyStickyContactsForQuery(
                                ref buffers,
                                nodeIdx,
                                BodyContactKind.Node,
                                -1,
                                in evaluatedRig,
                                x,
                                contactMargin,
                                muStatic,
                                muDynamic);
                        }
                        else if (canUseSafeSpheres)
                        {
                            double excess = (double)d - ((double)buffers.CollisionRadii[nodeIdx] + (double)clearance + (double)SurfaceStickyToleranceMeters);
                            if (slotCountAtEntry == 0 && excess > 0.0 && math.all(math.isfinite(x)))
                            {
                                float safeRad = (float)(excess * invSafeLip);
                                buffers.SdfSafeSphereNodes[nodeIdx] = (math.isfinite(safeRad) && safeRad > 1.0e-6f)
                                    ? new float4(x, safeRad * 0.999f)
                                    : invalidSphere;
                            }
                            else
                            {
                                buffers.SdfSafeSphereNodes[nodeIdx] = invalidSphere;
                            }
                        }
                    }
                    else
                    {
                        result.AnyPenetrationOrNonFinite = true;
                        if (canUseSafeSpheres)
                        {
                            buffers.SdfSafeSphereNodes[nodeIdx] = invalidSphere;
                        }
                    }

                    // 3. 今パスで消滅した接触スロットの摩擦寄与を解放し、残存アクティブ接触の摩擦コーン整合を同パス内で再検証する
                    if (buffers.BodyContactSlotCounts[nodeIdx] > 0)
                    {
                        ReleaseInactiveContactsForNode(ref buffers, nodeIdx, in evaluatedRig, contactMargin, muStatic, muDynamic);
                    }

                    if (math.any(math.asuint(buffers.Positions[nodeIdx]) != math.asuint(posBeforeNode)))
                    {
                        result.AnyMoved = true;
                    }
                }

            return result;
        }

        /// <summary>
        /// 指定接触（PrimitiveIndex・ContactKind・SubKey・正規化法線）に対する独立クーロン摩擦解決を行う。
        /// - 同一接触面（キー一致かつ cosθ >= SameContactPlaneCosThreshold）: 法線射影した累積垂直抗力と既適用摩擦を継続利用する。
        /// - 同キーで法線が大きく変化した場合: 旧接触の摩擦寄与を非貫通に解放した上で新接触スロットへ置き換える。
        /// - 別プリミティブ／別接触経路: 独立したスロットを確保して別個の摩擦コーンとして解決する（満杯時は最小押し出しスロットを解放置換）。
        /// </summary>
        private static void ResolveBodyContact(
            ref PonytailStateBuffers buffers,
            int nodeIdx,
            int primitiveIndex,
            BodyContactKind contactKind,
            int subKey,
            float3 xPushed,
            float3 rawNormal,
            float3 bodyDisplacement,
            float pushout,
            float muStatic,
            float muDynamic)
        {
            float3 n = CosseratMath.NormalizeVec3DoubleToFloat(rawNormal, float3.zero);
            if (!math.all(math.isfinite(n)) || math.lengthsq(n) <= 0.5f || pushout <= 0.0f || !math.isfinite(pushout))
            {
                buffers.Positions[nodeIdx] = xPushed;
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            int slotCount = buffers.BodyContactSlotCounts[nodeIdx];

            // 1. 同一キー（PrimitiveIndex, ContactKind, SubKey）かつ同一接平面（cosθ >= threshold）の既存スロットを検索
            int sameKeyDifferentNormalSlot = -1;
            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot existing = buffers.BodyContactSlots[baseIdx + s];
                if (existing.PrimitiveIndex == primitiveIndex &&
                    existing.ContactKind == contactKind &&
                    existing.SubKey == subKey)
                {
                    float normalAlign = (float)math.dot((double3)existing.Normal, (double3)n);
                    if (normalAlign >= SameContactPlaneCosThreshold)
                    {
                        float totalPush = (float)((double)existing.AccumulatedPushout * (double)normalAlign + (double)pushout);
                        float3 frictionVec = existing.AccumulatedFrictionApplied;
                        float3 xFinal = ApplyCoulombFrictionIncremental(
                            xPushed,
                            buffers.PrevPositions[nodeIdx],
                            bodyDisplacement,
                            n,
                            totalPush,
                            ref frictionVec,
                            muStatic,
                            muDynamic);

                        existing.AccumulatedPushout = totalPush;
                        existing.AccumulatedFrictionApplied = frictionVec;
                        existing.Normal = n;
                        existing.BodyDisplacement = bodyDisplacement;
                        existing.ActiveInCurrentPass = 1;
                        buffers.BodyContactSlots[baseIdx + s] = existing;
                        buffers.Positions[nodeIdx] = xFinal;
                        return;
                    }

                    sameKeyDifferentNormalSlot = s;
                    break;
                }
            }

            // 2. 同キーで法線が大きく変わった場合: 旧接触の摩擦補正を解放してから新接触として再計算する
            if (sameKeyDifferentNormalSlot >= 0)
            {
                BodyContactFrictionSlot oldSlot = buffers.BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot];
                float3 xReleased = ReleaseFrictionNonPenetrating(xPushed, oldSlot.AccumulatedFrictionApplied, n);

                float3 freshFriction = float3.zero;
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    xReleased,
                    buffers.PrevPositions[nodeIdx],
                    bodyDisplacement,
                    n,
                    pushout,
                    ref freshFriction,
                    muStatic,
                    muDynamic);

                buffers.BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot] = new BodyContactFrictionSlot
                {
                    PrimitiveIndex = primitiveIndex,
                    SubKey = subKey,
                    ContactKind = contactKind,
                    ActiveInCurrentPass = 1,
                    AccumulatedPushout = pushout,
                    AccumulatedFrictionApplied = freshFriction,
                    Normal = n,
                    BodyDisplacement = bodyDisplacement
                };
                buffers.Positions[nodeIdx] = xFinal;
                return;
            }

            // 3. 新規の独立接触面: 空きスロットへ追加（満杯なら非アクティブ優先・最小押し出しスロットの摩擦を解放して置換）
            int targetSlot;
            float3 xStart = xPushed;
            if (slotCount < PonytailState.MaxBodyContactSlotsPerNode)
            {
                targetSlot = slotCount;
                buffers.BodyContactSlotCounts[nodeIdx] = slotCount + 1;
            }
            else
            {
                targetSlot = FindEvictionSlot(ref buffers, baseIdx, slotCount);
                BodyContactFrictionSlot evicted = buffers.BodyContactSlots[baseIdx + targetSlot];
                xStart = ReleaseFrictionNonPenetrating(xStart, evicted.AccumulatedFrictionApplied, n);
            }

            float3 newFriction = float3.zero;
            float3 xResolved = ApplyCoulombFrictionIncremental(
                xStart,
                buffers.PrevPositions[nodeIdx],
                bodyDisplacement,
                n,
                pushout,
                ref newFriction,
                muStatic,
                muDynamic);

            buffers.BodyContactSlots[baseIdx + targetSlot] = new BodyContactFrictionSlot
            {
                PrimitiveIndex = primitiveIndex,
                SubKey = subKey,
                ContactKind = contactKind,
                ActiveInCurrentPass = 1,
                AccumulatedPushout = pushout,
                AccumulatedFrictionApplied = newFriction,
                Normal = n,
                BodyDisplacement = bodyDisplacement
            };
            buffers.Positions[nodeIdx] = xResolved;
        }

        private static void ReapplyStickyContactsForQuery(
            ref PonytailStateBuffers buffers,
            int nodeIdx,
            BodyContactKind contactKind,
            int subKey,
            in EvaluatedBodySdfRig evaluatedRig,
            float3 queryPos,
            float contactMargin,
            float muStatic,
            float muDynamic)
        {
            int slotCount = buffers.BodyContactSlotCounts[nodeIdx];
            if (slotCount <= 0)
            {
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            float smoothMinK = evaluatedRig.SmoothMinK;
            float primStickyLimit = contactMargin + SurfaceStickyToleranceMeters + smoothMinK;
            bool evaluatedSample = false;
            SdfSample currentSample = default;
            float3 currentSampleNormal = float3.zero;

            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot slot = buffers.BodyContactSlots[baseIdx + s];
                if (slot.ActiveInCurrentPass != 0 ||
                    slot.ContactKind != contactKind ||
                    slot.SubKey != subKey ||
                    slot.AccumulatedPushout <= 0.0f)
                {
                    continue;
                }

                float3 n = CosseratMath.NormalizeVec3DoubleToFloat(slot.Normal, float3.zero);
                if (!math.all(math.isfinite(n)) || math.lengthsq(n) <= 0.5f)
                {
                    continue;
                }

                // 該当プリミティブが依然として接触近傍にあることを確認（別プリミティブへ移動済みなら消滅扱いとして後段で解放）
                if (!TryGetNearPrimitive(in evaluatedRig, slot.PrimitiveIndex, queryPos, primStickyLimit, out EvaluatedSdfPrimitive prim))
                {
                    continue;
                }

                // 個別プリミティブ自身の外向き単位法線（コーナー等で合成勾配が斜めに混ざるのを防ぐ）で法線整合を検証する
                float3 primNormal = BodySdfEvaluator.EvaluatePrimitiveNormal(in prim, queryPos);
                float primAlign = math.lengthsq(primNormal) > 0.5f ? (float)math.dot((double3)n, (double3)primNormal) : -1.0f;

                float effectiveAlign = primAlign;
                float3 updatedNormal = primAlign >= SameContactPlaneCosThreshold ? primNormal : n;

                // Smooth-Min 合成ゾーンでは合成法線との整合も許容し、法線急変・リグ切替時は確実に棄却して後段解放する
                if (effectiveAlign < SameContactPlaneCosThreshold && smoothMinK > 1.0e-6f)
                {
                    if (!evaluatedSample)
                    {
                        currentSample = BodySdfEvaluator.Evaluate(in evaluatedRig, queryPos);
                        currentSampleNormal = CosseratMath.NormalizeVec3DoubleToFloat(currentSample.Normal, float3.zero);
                        evaluatedSample = true;
                    }

                    if (currentSample.DominantPrimitiveIndex == slot.PrimitiveIndex &&
                        math.lengthsq(currentSampleNormal) > 0.5f)
                    {
                        float blendedAlign = (float)math.dot((double3)n, (double3)currentSampleNormal);
                        if (blendedAlign > effectiveAlign)
                        {
                            effectiveAlign = blendedAlign;
                            updatedNormal = currentSampleNormal;
                        }
                    }
                }

                if (effectiveAlign < SameContactPlaneCosThreshold)
                {
                    continue;
                }

                n = CosseratMath.NormalizeVec3DoubleToFloat(updatedNormal, n);
                float3 dispQueryPos = contactKind == BodyContactKind.Node ? buffers.Positions[nodeIdx] : queryPos;
                float3 bodyDisp = EvaluateStickyBodyDisplacement(
                    in prim,
                    dispQueryPos,
                    slot.BodyDisplacement);

                float3 frictionApplied = slot.AccumulatedFrictionApplied;
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    buffers.Positions[nodeIdx],
                    buffers.PrevPositions[nodeIdx],
                    bodyDisp,
                    n,
                    slot.AccumulatedPushout,
                    ref frictionApplied,
                    muStatic,
                    muDynamic);

                slot.Normal = n;
                slot.BodyDisplacement = bodyDisp;
                slot.AccumulatedFrictionApplied = frictionApplied;
                slot.ActiveInCurrentPass = 1;
                buffers.BodyContactSlots[baseIdx + s] = slot;
                buffers.Positions[nodeIdx] = xFinal;
            }
        }

        /// <summary>
        /// sticky 再適用時のボディ表面変位を評価する（Burst 互換）。
        /// 接触スロットは毎サブステップ先頭の <c>ClearLagrangeMultipliers</c> で全消去されるため、
        /// 同一サブステップ内の全反復で <c>[prevTau, currTau]</c> は不変であり、
        /// 静止または純粋並進プリミティブではキャッシュ値（初期接触時の Smooth-Min 合成変位を含む）をそのまま厳密再利用できる。
        /// 回転プリミティブでは現在位置 <paramref name="queryPos"/> に対する剛体追従変位を倍精度で再評価して
        /// 摩擦適用後の位置移動による変位ドリフト誤差を防ぐ。
        /// </summary>
        internal static float3 EvaluateStickyBodyDisplacement(
            in EvaluatedSdfPrimitive prim,
            float3 queryPos,
            float3 cachedDisplacement)
        {
            if (prim.Type == SdfPrimitiveType.None || prim.HasRotationDelta == 0)
            {
                return cachedDisplacement;
            }

            double3 relCurr = (double3)queryPos - prim.CurrPosition;
            double3 qXyz = prim.DeltaRot.xyz;
            double qW = prim.DeltaRot.w;
            double3 t = 2.0 * math.cross(qXyz, relCurr);
            double3 rotatedRel = relCurr + qW * t + math.cross(qXyz, t);
            double3 primDisp = prim.PositionDelta + (relCurr - rotatedRel);
            float3 result = (float3)primDisp;
            return math.all(math.isfinite(result)) ? result : cachedDisplacement;
        }

        internal static bool TryGetNearPrimitive(
            in EvaluatedBodySdfRig evaluatedRig,
            int primitiveIndex,
            float3 queryPos,
            float maxDistance,
            out EvaluatedSdfPrimitive prim)
        {
            prim = default;
            if (primitiveIndex < 0 || primitiveIndex >= evaluatedRig.PrimitiveCount)
            {
                return false;
            }

            EvaluatedSdfPrimitive candidate = evaluatedRig.GetPrimitiveOrDefault(primitiveIndex);
            if (candidate.Type == SdfPrimitiveType.None)
            {
                return false;
            }

            float dPrim = BodySdfEvaluator.EvaluatePrimitiveDistance(in candidate, queryPos);
            if (!math.isfinite(dPrim) || dPrim > maxDistance)
            {
                return false;
            }

            prim = candidate;
            return true;
        }

        /// <summary>
        /// 今パスで非アクティブとなった接触スロットの既適用摩擦を解放・圧縮削除する。
        /// 解放ベクトルの接線成分によって残存アクティブ接触の摩擦コーン整合が次パスまで遅延しないよう、
        /// 解放後に残存アクティブスロットへ即時クーロン摩擦再検証を行い、最終的な非貫通を合成 SDF 再検証で担保する。
        /// </summary>
        private static void ReleaseInactiveContactsForNode(
            ref PonytailStateBuffers buffers,
            int nodeIdx,
            in EvaluatedBodySdfRig evaluatedRig,
            float contactMargin,
            float muStatic,
            float muDynamic)
        {
            int slotCount = buffers.BodyContactSlotCounts[nodeIdx];
            if (slotCount <= 0)
            {
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            double3 totalRelease = double3.zero;
            bool anyRemoved = false;

            int writeIdx = 0;
            for (int readIdx = 0; readIdx < slotCount; readIdx++)
            {
                BodyContactFrictionSlot slot = buffers.BodyContactSlots[baseIdx + readIdx];
                if (slot.ActiveInCurrentPass != 0)
                {
                    if (writeIdx != readIdx)
                    {
                        buffers.BodyContactSlots[baseIdx + writeIdx] = slot;
                    }

                    writeIdx++;
                }
                else
                {
                    if (math.all(math.isfinite(slot.AccumulatedFrictionApplied)))
                    {
                        totalRelease += (double3)slot.AccumulatedFrictionApplied;
                    }

                    anyRemoved = true;
                }
            }

            if (!anyRemoved)
            {
                return;
            }

            for (int clearIdx = writeIdx; clearIdx < slotCount; clearIdx++)
            {
                buffers.BodyContactSlots[baseIdx + clearIdx] = BodyContactFrictionSlot.Empty;
            }

            buffers.BodyContactSlotCounts[nodeIdx] = writeIdx;

            if (math.lengthsq(totalRelease) <= ReleaseEpsilonSq)
            {
                return;
            }

            // 残存アクティブ接触面の内側へ再貫通しないよう正規化法線で内向き成分のみクランプして解放する
            // （非直交の複数アクティブ接触残存時は有界反復で収束させ、1 パス順序依存を抑える）
            int clampIters = writeIdx > 1 ? 4 : 1;
            for (int iter = 0; iter < clampIters; iter++)
            {
                bool clamped = false;
                for (int a = 0; a < writeIdx; a++)
                {
                    double3 activeN = CosseratMath.NormalizeVec3D((double3)buffers.BodyContactSlots[baseIdx + a].Normal, double3.zero);
                    if (math.lengthsq(activeN) <= 0.5)
                    {
                        continue;
                    }

                    double inward = math.dot(totalRelease, activeN);
                    if (inward < 0.0)
                    {
                        totalRelease -= inward * activeN;
                        clamped = true;
                    }
                }

                if (!clamped)
                {
                    break;
                }
            }

            if (math.lengthsq(totalRelease) <= ReleaseEpsilonSq)
            {
                return;
            }

            float3 xCandidate = (float3)((double3)buffers.Positions[nodeIdx] + totalRelease);

            // 解放移動で合成 SDF へ再貫通しないことを検証（凹継ぎ目等の安全ガード）
            float dCand = BodySdfEvaluator.EvaluateDistance(in evaluatedRig, xCandidate);
            if (math.isfinite(dCand) && dCand < contactMargin)
            {
                SdfSample candSample = BodySdfEvaluator.Evaluate(in evaluatedRig, xCandidate);
                double candPen = (double)contactMargin - (double)candSample.Distance;
                if (candPen > 0.0 && math.isfinite(candPen))
                {
                    double3 safeN = CosseratMath.NormalizeVec3D((double3)candSample.Normal, double3.zero);
                    xCandidate = (float3)((double3)xCandidate + safeN * candPen);
                }
            }

            // 残存アクティブ接触の摩擦コーンを同パス内で即時再検証し、非アクティブ解放の接線成分によるスリップ漏れを防ぐ
            // （退化押し出し／不正法線スロットもスキップせず ApplyCoulombFrictionIncremental 経由で全成分解放・ゼロクリアする）
            if (writeIdx > 0)
            {
                bool anyActiveReapplied = false;
                int coneIters = writeIdx > 1 ? 4 : 1;
                for (int iter = 0; iter < coneIters; iter++)
                {
                    double3 iterStart = (double3)xCandidate;
                    for (int a = 0; a < writeIdx; a++)
                    {
                        BodyContactFrictionSlot activeSlot = buffers.BodyContactSlots[baseIdx + a];
                        float3 activeN = CosseratMath.NormalizeVec3DoubleToFloat(activeSlot.Normal, float3.zero);
                        bool validNormal = math.all(math.isfinite(activeN)) && math.lengthsq(activeN) > 0.5f;

                        float3 activeFriction = activeSlot.AccumulatedFrictionApplied;
                        xCandidate = ApplyCoulombFrictionIncremental(
                            xCandidate,
                            buffers.PrevPositions[nodeIdx],
                            activeSlot.BodyDisplacement,
                            validNormal ? activeN : float3.zero,
                            activeSlot.AccumulatedPushout,
                            ref activeFriction,
                            muStatic,
                            muDynamic);

                        if (validNormal)
                        {
                            activeSlot.Normal = activeN;
                        }

                        activeSlot.AccumulatedFrictionApplied = activeFriction;
                        buffers.BodyContactSlots[baseIdx + a] = activeSlot;
                        anyActiveReapplied = true;
                    }

                    if (math.lengthsq((double3)xCandidate - iterStart) <= ReleaseEpsilonSq)
                    {
                        break;
                    }
                }

                // 曲面 SDF 上での接線摩擦再適用・退化解放に伴う微小貫通も最終ガードで確実に除去する
                if (anyActiveReapplied)
                {
                    float dAfterReapply = BodySdfEvaluator.EvaluateDistance(in evaluatedRig, xCandidate);
                    if (math.isfinite(dAfterReapply) && dAfterReapply < contactMargin)
                    {
                        SdfSample afterSample = BodySdfEvaluator.Evaluate(in evaluatedRig, xCandidate);
                        double afterPen = (double)contactMargin - (double)afterSample.Distance;
                        if (afterPen > 0.0 && math.isfinite(afterPen))
                        {
                            double3 safeAfterN = CosseratMath.NormalizeVec3D((double3)afterSample.Normal, double3.zero);
                            xCandidate = (float3)((double3)xCandidate + safeAfterN * afterPen);
                        }
                    }
                }
            }

            buffers.Positions[nodeIdx] = xCandidate;
        }

        private static bool ReleaseAllBodyContacts(ref PonytailStateBuffers buffers)
        {
            bool anyMoved = false;
            for (int r = 0; r < buffers.RodCount; r++)
            {
                anyMoved |= ReleaseAllBodyContactsForRod(ref buffers, r);
            }

            return anyMoved;
        }

        private static bool ReleaseAllBodyContactsForRod(ref PonytailStateBuffers buffers, int rodIndex)
        {
            bool anyMoved = false;
            int nodeStart = rodIndex * buffers.NodesPerRod;
            int nodeEnd = nodeStart + buffers.NodesPerRod;
            for (int nodeIdx = nodeStart; nodeIdx < nodeEnd; nodeIdx++)
            {
                int slotCount = buffers.BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                float3 totalRelease = float3.zero;
                for (int s = 0; s < slotCount; s++)
                {
                    float3 f = buffers.BodyContactSlots[baseIdx + s].AccumulatedFrictionApplied;
                    if (math.all(math.isfinite(f)))
                    {
                        totalRelease += f;
                    }

                    buffers.BodyContactSlots[baseIdx + s] = BodyContactFrictionSlot.Empty;
                }

                buffers.BodyContactSlotCounts[nodeIdx] = 0;
                if (buffers.InvMasses[nodeIdx] > 0.0f && math.lengthsq(totalRelease) > ReleaseEpsilonSq)
                {
                    float3 oldPos = buffers.Positions[nodeIdx];
                    float3 newPos = oldPos + totalRelease;
                    buffers.Positions[nodeIdx] = newPos;
                    if (math.any(math.asuint(newPos) != math.asuint(oldPos)))
                    {
                        anyMoved = true;
                    }
                }
            }

            return anyMoved;
        }

        internal static float3 ReleaseFrictionNonPenetrating(float3 xPushed, float3 oldFriction, float3 newNormal)
        {
            double3 fD = (double3)oldFriction;
            if (!math.all(math.isfinite(fD)) || math.lengthsq(fD) <= ReleaseEpsilonSq)
            {
                return xPushed;
            }

            double3 nD = (double3)newNormal;
            double inward = math.dot(fD, nD);
            double3 safeRelease = inward < 0.0 ? (fD - inward * nD) : fD;
            return (float3)((double3)xPushed + safeRelease);
        }

        private static int FindEvictionSlot(ref PonytailStateBuffers buffers, int baseIdx, int slotCount)
        {
            int bestSlot = 0;
            bool bestWasInactive = buffers.BodyContactSlots[baseIdx].ActiveInCurrentPass == 0;
            float bestPush = buffers.BodyContactSlots[baseIdx].AccumulatedPushout;

            for (int s = 1; s < slotCount; s++)
            {
                BodyContactFrictionSlot candidate = buffers.BodyContactSlots[baseIdx + s];
                bool candInactive = candidate.ActiveInCurrentPass == 0;
                if ((candInactive && !bestWasInactive) ||
                    (candInactive == bestWasInactive && candidate.AccumulatedPushout < bestPush))
                {
                    bestSlot = s;
                    bestWasInactive = candInactive;
                    bestPush = candidate.AccumulatedPushout;
                }
            }

            return bestSlot;
        }
    }
}
