using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Collision
{
    /// <summary>
    /// 解析ボディ SDF に対する貫通押し出し＋相対ボディ変位補正付き静止／動クーロン摩擦射影。
    /// 接触面（プリミティブ ID・接触経路・正規化法線）ごとに独立した摩擦スロットを保持し、
    /// 複数接触の独立コーン維持・消滅時／法線急変時の摩擦解放・中点接触との一貫した sticky 再適用を実現する。
    /// </summary>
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
        /// 不正な法線（ゼロ長・NaN・Inf）が渡された場合も、既適用摩擦履歴を解放してゼロクリアする。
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
            float3 safePrevApplied = math.all(math.isfinite(accumulatedFrictionApplied))
                ? accumulatedFrictionApplied
                : float3.zero;

            float3 n = math.normalizesafe(normal);
            if (!math.all(math.isfinite(n)) || math.lengthsq(n) <= 0.5f)
            {
                accumulatedFrictionApplied = float3.zero;
                return xNew + safePrevApplied;
            }

            // 既適用の累積摩擦補正ベクトルを現在の接触接平面へ射影する
            float3 prevTang = safePrevApplied - math.dot(safePrevApplied, n) * n;

            float effectiveStatic = math.max(0.0f, muStatic);
            float effectiveDynamic = math.clamp(muDynamic, 0.0f, effectiveStatic);

            if (totalPushout <= 0.0f || !math.isfinite(totalPushout) || effectiveStatic <= 0.0f)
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
        /// 接触面別・累積垂直抗力ベース相対クーロン摩擦を射影する。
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
                ReleaseAllBodyContacts(state);
                return;
            }

            float muStatic = config.BodyStaticFriction;
            float muDynamic = config.BodyDynamicFriction;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            bool projectMidpoints = config.EnableSegmentMidpointSdfProjection;
            float smoothMinK = math.max(0.0f, rigPair.SmoothMinK);

            // この Project パスでの接触消滅判定のため、既存アクティブスロットの ActiveInCurrentPass を 0 にリセット（O(アクティブ接触数)）
            for (int nodeIdx = 0; nodeIdx < state.TotalNodeCount; nodeIdx++)
            {
                int slotCount = state.BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < slotCount; s++)
                {
                    BodyContactFrictionSlot slot = state.BodyContactSlots[baseIdx + s];
                    slot.ActiveInCurrentPass = 0;
                    state.BodyContactSlots[baseIdx + s] = slot;
                }
            }

            for (int r = 0; r < state.RodCount; r++)
            {
                // 1. セグメント中点の事前押し出し＋接触面別摩擦（鎖骨・肩の曲面稜線への弦食い込み防止、任意有効）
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
                        if (!math.isfinite(dMid))
                        {
                            continue;
                        }

                        float midPenEst = midMargin - dMid;
                        if (midPenEst > 0.0f)
                        {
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
                                    midSample.DominantPrimitiveIndex,
                                    BodyContactKind.Midpoint,
                                    i,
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
                                    midSample.DominantPrimitiveIndex,
                                    BodyContactKind.Midpoint,
                                    i,
                                    pushedB,
                                    midSample.Normal,
                                    midSample.BodyDisplacement,
                                    pushB,
                                    muStatic,
                                    muDynamic);
                            }
                        }
                        else if ((dMid - midMargin) <= SurfaceStickyToleranceMeters)
                        {
                            // 非貫通だが中点が表面直上にある場合、ノード単体側と同等の sticky 再適用を行い接触経路間の一貫性を保つ
                            if (wA > 0.0f && state.BodyContactSlotCounts[idxA] > 0)
                            {
                                ReapplyStickyContactsForQuery(
                                    state,
                                    idxA,
                                    BodyContactKind.Midpoint,
                                    i,
                                    rigPair,
                                    prevTau,
                                    currTau,
                                    mid,
                                    midMargin,
                                    smoothMinK,
                                    muStatic,
                                    muDynamic);
                            }

                            if (wB > 0.0f && state.BodyContactSlotCounts[idxB] > 0)
                            {
                                ReapplyStickyContactsForQuery(
                                    state,
                                    idxB,
                                    BodyContactKind.Midpoint,
                                    i,
                                    rigPair,
                                    prevTau,
                                    currTau,
                                    mid,
                                    midMargin,
                                    smoothMinK,
                                    muStatic,
                                    muDynamic);
                            }
                        }
                    }
                }

                // 2. 第0粒子は TieFrame 固定端（InvMass == 0）のため自由粒子 1..NodesPerRod-1 へ厳格押し出し＋接触面別相対クーロン摩擦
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
                    if (math.isfinite(d))
                    {
                        float penetration = contactMargin - d;
                        if (penetration > 0.0f)
                        {
                            SdfSample sample = BodySdfEvaluator.Evaluate(rigPair, prevTau, currTau, x);
                            float exactPenetration = contactMargin - sample.Distance;
                            if (exactPenetration > 0.0f && math.isfinite(exactPenetration))
                            {
                                float3 xPushed = x + sample.Normal * exactPenetration;
                                ResolveBodyContact(
                                    state,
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
                                if (state.BodyContactSlotCounts[nodeIdx] > 1)
                                {
                                    ReapplyStickyContactsForQuery(
                                        state,
                                        nodeIdx,
                                        BodyContactKind.Node,
                                        -1,
                                        rigPair,
                                        prevTau,
                                        currTau,
                                        state.Positions[nodeIdx],
                                        contactMargin,
                                        smoothMinK,
                                        muStatic,
                                        muDynamic);
                                }
                            }
                        }
                        else if (state.BodyContactSlotCounts[nodeIdx] > 0 &&
                                 (d - contactMargin) <= SurfaceStickyToleranceMeters)
                        {
                            // iter >= 1 で Stretch-Shear 後に表面直上へ留まっている粒子も、
                            // 同サブステップ内で維持されている各接触面の累積垂直抗力を忘れず静止／動摩擦コーンを再適用する
                            ReapplyStickyContactsForQuery(
                                state,
                                nodeIdx,
                                BodyContactKind.Node,
                                -1,
                                rigPair,
                                prevTau,
                                currTau,
                                x,
                                contactMargin,
                                smoothMinK,
                                muStatic,
                                muDynamic);
                        }
                    }

                    // 3. 今パスで消滅した接触スロットの摩擦寄与を解放しスロットを圧縮削除する
                    if (state.BodyContactSlotCounts[nodeIdx] > 0)
                    {
                        ReleaseInactiveContactsForNode(state, nodeIdx, rigPair, prevTau, currTau, contactMargin);
                    }
                }
            }
        }

        /// <summary>
        /// 指定接触（PrimitiveIndex・ContactKind・SubKey・正規化法線）に対する独立クーロン摩擦解決を行う。
        /// - 同一接触面（キー一致かつ cosθ >= SameContactPlaneCosThreshold）: 法線射影した累積垂直抗力と既適用摩擦を継続利用する。
        /// - 同キーで法線が大きく変化した場合: 旧接触の摩擦寄与を非貫通に解放した上で新接触スロットへ置き換える。
        /// - 別プリミティブ／別接触経路: 独立したスロットを確保して別個の摩擦コーンとして解決する（満杯時は最小押し出しスロットを解放置換）。
        /// </summary>
        private static void ResolveBodyContact(
            PonytailState state,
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
            float3 n = math.normalizesafe(rawNormal);
            if (!math.all(math.isfinite(n)) || math.lengthsq(n) <= 0.5f || pushout <= 0.0f || !math.isfinite(pushout))
            {
                state.Positions[nodeIdx] = xPushed;
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            int slotCount = state.BodyContactSlotCounts[nodeIdx];

            // 1. 同一キー（PrimitiveIndex, ContactKind, SubKey）かつ同一接平面（cosθ >= threshold）の既存スロットを検索
            int sameKeyDifferentNormalSlot = -1;
            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot existing = state.BodyContactSlots[baseIdx + s];
                if (existing.PrimitiveIndex == primitiveIndex &&
                    existing.ContactKind == contactKind &&
                    existing.SubKey == subKey)
                {
                    float normalAlign = math.dot(existing.Normal, n);
                    if (normalAlign >= SameContactPlaneCosThreshold)
                    {
                        float totalPush = existing.AccumulatedPushout * normalAlign + pushout;
                        float3 frictionVec = existing.AccumulatedFrictionApplied;
                        float3 xFinal = ApplyCoulombFrictionIncremental(
                            xPushed,
                            state.PrevPositions[nodeIdx],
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
                        state.BodyContactSlots[baseIdx + s] = existing;
                        state.Positions[nodeIdx] = xFinal;
                        return;
                    }

                    sameKeyDifferentNormalSlot = s;
                    break;
                }
            }

            // 2. 同キーで法線が大きく変わった場合: 旧接触の摩擦補正を解放してから新接触として再計算する
            if (sameKeyDifferentNormalSlot >= 0)
            {
                BodyContactFrictionSlot oldSlot = state.BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot];
                float3 xReleased = ReleaseFrictionNonPenetrating(xPushed, oldSlot.AccumulatedFrictionApplied, n);

                float3 freshFriction = float3.zero;
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    xReleased,
                    state.PrevPositions[nodeIdx],
                    bodyDisplacement,
                    n,
                    pushout,
                    ref freshFriction,
                    muStatic,
                    muDynamic);

                state.BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot] = new BodyContactFrictionSlot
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
                state.Positions[nodeIdx] = xFinal;
                return;
            }

            // 3. 新規の独立接触面: 空きスロットへ追加（満杯なら非アクティブ優先・最小押し出しスロットの摩擦を解放して置換）
            int targetSlot;
            float3 xStart = xPushed;
            if (slotCount < PonytailState.MaxBodyContactSlotsPerNode)
            {
                targetSlot = slotCount;
                state.BodyContactSlotCounts[nodeIdx] = slotCount + 1;
            }
            else
            {
                targetSlot = FindEvictionSlot(state, baseIdx, slotCount);
                BodyContactFrictionSlot evicted = state.BodyContactSlots[baseIdx + targetSlot];
                xStart = ReleaseFrictionNonPenetrating(xStart, evicted.AccumulatedFrictionApplied, n);
            }

            float3 newFriction = float3.zero;
            float3 xResolved = ApplyCoulombFrictionIncremental(
                xStart,
                state.PrevPositions[nodeIdx],
                bodyDisplacement,
                n,
                pushout,
                ref newFriction,
                muStatic,
                muDynamic);

            state.BodyContactSlots[baseIdx + targetSlot] = new BodyContactFrictionSlot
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
            state.Positions[nodeIdx] = xResolved;
        }

        private static void ReapplyStickyContactsForQuery(
            PonytailState state,
            int nodeIdx,
            BodyContactKind contactKind,
            int subKey,
            in BodySdfRigPair rigPair,
            float prevTau,
            float currTau,
            float3 queryPos,
            float contactMargin,
            float smoothMinK,
            float muStatic,
            float muDynamic)
        {
            int slotCount = state.BodyContactSlotCounts[nodeIdx];
            if (slotCount <= 0)
            {
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            int activePrimCount = math.clamp(rigPair.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            float primStickyLimit = contactMargin + SurfaceStickyToleranceMeters + smoothMinK;
            bool evaluatedSample = false;
            SdfSample currentSample = default;
            float3 currentSampleNormal = float3.zero;

            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot slot = state.BodyContactSlots[baseIdx + s];
                if (slot.ActiveInCurrentPass != 0 ||
                    slot.ContactKind != contactKind ||
                    slot.SubKey != subKey ||
                    slot.AccumulatedPushout <= 0.0f)
                {
                    continue;
                }

                float3 n = math.normalizesafe(slot.Normal);
                if (!math.all(math.isfinite(n)) || math.lengthsq(n) <= 0.5f)
                {
                    continue;
                }

                // 該当プリミティブが依然として接触近傍にあることを確認（別プリミティブへ移動済みなら消滅扱いとして後段で解放）
                if (!TryGetNearPrimitivePose(rigPair, activePrimCount, slot.PrimitiveIndex, currTau, queryPos, primStickyLimit, out SdfPrimitiveType primType, out SdfPrimitivePose primPose))
                {
                    continue;
                }

                // 個別プリミティブ自身の外向き単位法線（コーナー等で合成勾配が斜めに混ざるのを防ぐ）で法線整合を検証する
                float3 primNormal = BodySdfEvaluator.EvaluatePrimitiveNormal(primType, primPose, queryPos);
                float primAlign = math.lengthsq(primNormal) > 0.5f ? math.dot(n, primNormal) : -1.0f;

                float effectiveAlign = primAlign;
                float3 updatedNormal = primAlign >= SameContactPlaneCosThreshold ? primNormal : n;

                // Smooth-Min 合成ゾーンでは合成法線との整合も許容し、法線急変・リグ切替時は確実に棄却して後段解放する
                if (effectiveAlign < SameContactPlaneCosThreshold && smoothMinK > 1.0e-6f)
                {
                    if (!evaluatedSample)
                    {
                        currentSample = BodySdfEvaluator.Evaluate(rigPair, prevTau, currTau, queryPos);
                        currentSampleNormal = math.normalizesafe(currentSample.Normal);
                        evaluatedSample = true;
                    }

                    if (currentSample.DominantPrimitiveIndex == slot.PrimitiveIndex &&
                        math.lengthsq(currentSampleNormal) > 0.5f)
                    {
                        float blendedAlign = math.dot(n, currentSampleNormal);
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

                n = math.normalizesafe(updatedNormal, n);

                float3 frictionApplied = slot.AccumulatedFrictionApplied;
                float3 xFinal = ApplyCoulombFrictionIncremental(
                    state.Positions[nodeIdx],
                    state.PrevPositions[nodeIdx],
                    slot.BodyDisplacement,
                    n,
                    slot.AccumulatedPushout,
                    ref frictionApplied,
                    muStatic,
                    muDynamic);

                slot.Normal = n;
                slot.AccumulatedFrictionApplied = frictionApplied;
                slot.ActiveInCurrentPass = 1;
                state.BodyContactSlots[baseIdx + s] = slot;
                state.Positions[nodeIdx] = xFinal;
            }
        }

        private static bool TryGetNearPrimitivePose(
            in BodySdfRigPair rigPair,
            int activePrimCount,
            int primitiveIndex,
            float currTau,
            float3 queryPos,
            float maxDistance,
            out SdfPrimitiveType primType,
            out SdfPrimitivePose primPose)
        {
            primType = SdfPrimitiveType.None;
            primPose = default;
            if (primitiveIndex < 0 || primitiveIndex >= activePrimCount)
            {
                return false;
            }

            BodySdfPrimitivePair prim = rigPair.GetPrimitive(primitiveIndex);
            if (prim.Type == SdfPrimitiveType.None)
            {
                return false;
            }

            SdfPrimitivePose pose = prim.Evaluate(currTau);
            float dPrim = BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, pose, queryPos);
            if (!math.isfinite(dPrim) || dPrim > maxDistance)
            {
                return false;
            }

            primType = prim.Type;
            primPose = pose;
            return true;
        }

        private static void ReleaseInactiveContactsForNode(
            PonytailState state,
            int nodeIdx,
            in BodySdfRigPair rigPair,
            float prevTau,
            float currTau,
            float contactMargin)
        {
            int slotCount = state.BodyContactSlotCounts[nodeIdx];
            if (slotCount <= 0)
            {
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            float3 totalRelease = float3.zero;
            bool anyRemoved = false;

            int writeIdx = 0;
            for (int readIdx = 0; readIdx < slotCount; readIdx++)
            {
                BodyContactFrictionSlot slot = state.BodyContactSlots[baseIdx + readIdx];
                if (slot.ActiveInCurrentPass != 0)
                {
                    if (writeIdx != readIdx)
                    {
                        state.BodyContactSlots[baseIdx + writeIdx] = slot;
                    }

                    writeIdx++;
                }
                else
                {
                    if (math.all(math.isfinite(slot.AccumulatedFrictionApplied)))
                    {
                        totalRelease += slot.AccumulatedFrictionApplied;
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
                state.BodyContactSlots[baseIdx + clearIdx] = BodyContactFrictionSlot.Empty;
            }

            state.BodyContactSlotCounts[nodeIdx] = writeIdx;

            if (math.lengthsq(totalRelease) <= ReleaseEpsilonSq)
            {
                return;
            }

            // 残存アクティブ接触面の内側へ再貫通しないよう内向き成分のみクランプして解放する
            for (int a = 0; a < writeIdx; a++)
            {
                float3 activeN = state.BodyContactSlots[baseIdx + a].Normal;
                float inward = math.dot(totalRelease, activeN);
                if (inward < 0.0f)
                {
                    totalRelease -= inward * activeN;
                }
            }

            if (math.lengthsq(totalRelease) <= ReleaseEpsilonSq)
            {
                return;
            }

            float3 xCandidate = state.Positions[nodeIdx] + totalRelease;

            // 解放移動で合成 SDF へ再貫通しないことを最終検証（凹継ぎ目等の安全ガード）
            float dCand = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, xCandidate);
            if (math.isfinite(dCand) && dCand < contactMargin)
            {
                SdfSample candSample = BodySdfEvaluator.Evaluate(rigPair, prevTau, currTau, xCandidate);
                float candPen = contactMargin - candSample.Distance;
                if (candPen > 0.0f && math.isfinite(candPen))
                {
                    xCandidate += math.normalizesafe(candSample.Normal) * candPen;
                }
            }

            state.Positions[nodeIdx] = xCandidate;
        }

        private static void ReleaseAllBodyContacts(PonytailState state)
        {
            for (int nodeIdx = 0; nodeIdx < state.TotalNodeCount; nodeIdx++)
            {
                int slotCount = state.BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                float3 totalRelease = float3.zero;
                for (int s = 0; s < slotCount; s++)
                {
                    float3 f = state.BodyContactSlots[baseIdx + s].AccumulatedFrictionApplied;
                    if (math.all(math.isfinite(f)))
                    {
                        totalRelease += f;
                    }

                    state.BodyContactSlots[baseIdx + s] = BodyContactFrictionSlot.Empty;
                }

                state.BodyContactSlotCounts[nodeIdx] = 0;
                if (state.InvMasses[nodeIdx] > 0.0f && math.lengthsq(totalRelease) > ReleaseEpsilonSq)
                {
                    state.Positions[nodeIdx] += totalRelease;
                }
            }
        }

        private static float3 ReleaseFrictionNonPenetrating(float3 xPushed, float3 oldFriction, float3 newNormal)
        {
            if (!math.all(math.isfinite(oldFriction)) || math.lengthsq(oldFriction) <= ReleaseEpsilonSq)
            {
                return xPushed;
            }

            float inward = math.dot(oldFriction, newNormal);
            float3 safeRelease = inward < 0.0f ? (oldFriction - inward * newNormal) : oldFriction;
            return xPushed + safeRelease;
        }

        private static int FindEvictionSlot(PonytailState state, int baseIdx, int slotCount)
        {
            int bestSlot = 0;
            bool bestWasInactive = state.BodyContactSlots[baseIdx].ActiveInCurrentPass == 0;
            float bestPush = state.BodyContactSlots[baseIdx].AccumulatedPushout;

            for (int s = 1; s < slotCount; s++)
            {
                BodyContactFrictionSlot candidate = state.BodyContactSlots[baseIdx + s];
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
