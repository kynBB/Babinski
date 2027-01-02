using System;
using System.Runtime.CompilerServices;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Data
{
    /// <summary>
    /// ボディ SDF 接触摩擦スロットの接触経路種別。
    /// </summary>
    public enum BodyContactKind : byte
    {
        None = 0,
        Node = 1,
        Midpoint = 2
    }

    /// <summary>
    /// RodRepulsionConstraints.Project の Pass 2 実行方式。
    /// </summary>
    internal enum RepulsionPass2Mode : byte
    {
        NearPairCache = 0,
        TwoPassSpatialHash = 1
    }

    /// <summary>
    /// RodRepulsionConstraints.Project の Pass-2 キャッシュ・衝突統計の累積カウンタ（blittable / Burst 互換）。
    /// </summary>
    internal struct RepulsionPass2StatsNative
    {
        public long TotalProjectCalls;
        public long CallsWithAnyOverlap;
        public long ReuseSpatialHashCalls;
        public long Pass1WhileIters;
        public long Pass1BucketCollisions;
        public long NearPairCachePairsSum;
        public int NearPairCachePairsMax;
        public long NearPairCacheOverflows;
        public long NearPairCacheRollbacks;
    }

    /// <summary>
    /// 1粒子が同一サブステップ内で接触する個別のボディ SDF 接触面（プリミティブ＋接触経路＋法線）ごとの
    /// 累積垂直押し出し量および既適用クーロン摩擦補正ベクトル（Zero-GC / Burst 互換固定スロット要素）。
    /// </summary>
    public struct BodyContactFrictionSlot
    {
        /// <summary>支配的 SDF プリミティブ ID（未使用スロットは -1）。</summary>
        public int PrimitiveIndex;

        /// <summary>中点接触時のローカルセグメント番号（粒子単体接触では -1）。</summary>
        public int SubKey;

        /// <summary>接触経路種別（Node / Midpoint）。</summary>
        public BodyContactKind ContactKind;

        /// <summary>現在の Project パス内で接触が維持・更新されたか（消滅解放の判定用）。</summary>
        public byte ActiveInCurrentPass;

        /// <summary>この接触面に対するサブステップ内累積垂直押し出し量 [m]。</summary>
        public float AccumulatedPushout;

        /// <summary>この接触面が粒子位置へ既適用した累積接線摩擦補正ベクトル [m]。</summary>
        public float3 AccumulatedFrictionApplied;

        /// <summary>保存時に正規化済みの接触外向き単位法線。</summary>
        public float3 Normal;

        /// <summary>接触点におけるボディ表面のサブステップ変位 [m]。</summary>
        public float3 BodyDisplacement;

        public static BodyContactFrictionSlot Empty => new BodyContactFrictionSlot
        {
            PrimitiveIndex = -1,
            SubKey = -1,
            ContactKind = BodyContactKind.None,
            ActiveInCurrentPass = 0,
            AccumulatedPushout = 0.0f,
            AccumulatedFrictionApplied = float3.zero,
            Normal = float3.zero,
            BodyDisplacement = float3.zero
        };
    }

    /// <summary>
    /// FinalConstraintViolations の完全 blittable 表現（NativeArray / Burst IJob 受け渡し用）。
    /// </summary>
    public struct FinalConstraintViolationsNative
    {
        public float MaxRodTotalLengthRelError;
        public float MaxSegmentLengthRelError;
        public float MaxBodySdfNodePenetration;
        public float MaxBodySdfMidpointPenetration;
        public float MaxDynamicSpherePenetration;
        public float MaxRepulsionOverlapRatio;
        public byte HasLengthViolation;
        public byte HasBodySdfViolation;
        public byte HasDynamicSphereViolation;
        public byte HasRepulsionViolation;

        public bool AllSatisfied =>
            HasLengthViolation == 0 &&
            HasBodySdfViolation == 0 &&
            HasDynamicSphereViolation == 0 &&
            HasRepulsionViolation == 0;
    }

    /// <summary>
    /// IJobParallelFor 分割サブステップ間で共有する事前評価キャッシュ（完全 blittable / 1要素バッファ）。
    /// </summary>
    internal struct SubstepEvalCacheNative
    {
        public TieFrame PrevTie;
        public TieFrame CurrTie;
        public EvaluatedBodySdfRig EvaluatedBodySdf;
        public float EffectiveDampingBeta;
        public byte HasBodySdf;
    }

    /// <summary>
    /// ロッド並列 Step 4 ボディ SDF 射影のロッド単位結果（完全 blittable）。
    /// </summary>
    internal struct BodySdfRodResultNative
    {
        public byte AnyMoved;
        public byte AnyPenetrationOrNonFinite;
        public int SafeSphereSkippedNodes;
        public int SafeSphereSkippedMidpoints;
    }

    /// <summary>
    /// Step 4.5 共存保証ループの発火回数・反復分布・終了理由・連鎖空振りを集計する
    /// 完全 blittable 診断カウンタ構造体（Burst 互換 / Zero-GC / allowUnsafeCode=false 準拠）。
    /// </summary>
    public struct Step45DiagnosticsNative
    {
        public int TotalSubsteps;

        // 初回 CheckFinalViolationsEarlyOut 内訳
        public int InitialCleanSubsteps;
        public int InitialLengthViolations;
        public int InitialBodySdfViolations;
        public int InitialDynamicSphereViolations;
        public int InitialRepulsionViolations;
        public int InitialLengthOnlySubsteps;
        public int InitialRepulsionOnlySubsteps;
        public int InitialBodySdfOnlySubsteps;
        public int InitialMultiViolationSubsteps;

        // メイン／ガードループ反復回数・ヒストグラム（0..4）
        public int MainLoopPassesTotal;
        public int MainLoopPassHist0;
        public int MainLoopPassHist1;
        public int MainLoopPassHist2;
        public int MainLoopPassHist3;
        public int MainLoopPassHist4;
        public int GuardLoopPassesTotal;
        public int GuardLoopSubstepsEntered;

        // 終了理由（相互排他、合計 == TotalSubsteps）
        public int ExitInitialClean;
        public int ExitConvergedMain;
        public int ExitStalledNoMovement;
        public int ExitConvergedGuard;
        public int ExitGuardNoMovement;
        public int ExitExhaustedUnresolved;

        // 実呼び出し回数・移動有無・anyMoved 連鎖カウンタ
        public int CheckEarlyOutCalls;
        public int CheckEarlyOutHasExcessiveOverlapCalls;
        public int MeasureFullCalls;
        public int StrictPolishRodCalls;
        public int StrictPolishMovedCalls;
        public int RepulsionProjectCalls;
        public int RepulsionTriggeredByAnyMovedOnlyCalls;
        public int RepulsionMovedCalls;
        public int RepulsionMovedOnlyRootAdjacentCalls;
        public int RepulsionMovedZeroDeltaCalls;
        public int DynamicSphereProjectCalls;
        public int DynamicSphereTriggeredByAnyMovedOnlyCalls;
        public int DynamicSphereActuallyMovedCalls;
        public int DynamicSphereZeroMoveForcedAnyMovedCalls;
        public int BodySdfProjectCalls;
        public int BodySdfTriggeredByAnyMovedOnlyCalls;
        public int BodySdfActuallyMovedCalls;
        public int BodySdfZeroMoveForcedAnyMovedCalls;
        public int BodySdfGuardZeroMoveForcedPostMovedCalls;

        // Phase 2 意味論不変最適化カウンタ
        public int HasExcessiveOverlapHintHits;
        public int RepulsionSpatialHashReused;
        public int BodySdfEarlyOutSkippedByClean;
        public int BodySdfSafeSphereSkippedNodes;
        public int BodySdfSafeSphereSkippedMidpoints;
        public int EarlyOutSafeSphereSkippedNodes;
        public int EarlyOutSafeSphereSkippedMidpoints;
        public int DeadGuardCheckSkipped;

        public void RecordMainLoopPassCount(int passCount)
        {
            switch (passCount)
            {
                case 0: MainLoopPassHist0++; break;
                case 1: MainLoopPassHist1++; break;
                case 2: MainLoopPassHist2++; break;
                case 3: MainLoopPassHist3++; break;
                case 4: MainLoopPassHist4++; break;
            }
        }

        public readonly int GetMainLoopPassHist(int passCount)
        {
            switch (passCount)
            {
                case 0: return MainLoopPassHist0;
                case 1: return MainLoopPassHist1;
                case 2: return MainLoopPassHist2;
                case 3: return MainLoopPassHist3;
                case 4: return MainLoopPassHist4;
                default: return 0;
            }
        }

        public static Step45DiagnosticsNative Subtract(in Step45DiagnosticsNative current, in Step45DiagnosticsNative previous)
        {
            return new Step45DiagnosticsNative
            {
                TotalSubsteps = current.TotalSubsteps - previous.TotalSubsteps,

                InitialCleanSubsteps = current.InitialCleanSubsteps - previous.InitialCleanSubsteps,
                InitialLengthViolations = current.InitialLengthViolations - previous.InitialLengthViolations,
                InitialBodySdfViolations = current.InitialBodySdfViolations - previous.InitialBodySdfViolations,
                InitialDynamicSphereViolations = current.InitialDynamicSphereViolations - previous.InitialDynamicSphereViolations,
                InitialRepulsionViolations = current.InitialRepulsionViolations - previous.InitialRepulsionViolations,
                InitialLengthOnlySubsteps = current.InitialLengthOnlySubsteps - previous.InitialLengthOnlySubsteps,
                InitialRepulsionOnlySubsteps = current.InitialRepulsionOnlySubsteps - previous.InitialRepulsionOnlySubsteps,
                InitialBodySdfOnlySubsteps = current.InitialBodySdfOnlySubsteps - previous.InitialBodySdfOnlySubsteps,
                InitialMultiViolationSubsteps = current.InitialMultiViolationSubsteps - previous.InitialMultiViolationSubsteps,

                MainLoopPassesTotal = current.MainLoopPassesTotal - previous.MainLoopPassesTotal,
                MainLoopPassHist0 = current.MainLoopPassHist0 - previous.MainLoopPassHist0,
                MainLoopPassHist1 = current.MainLoopPassHist1 - previous.MainLoopPassHist1,
                MainLoopPassHist2 = current.MainLoopPassHist2 - previous.MainLoopPassHist2,
                MainLoopPassHist3 = current.MainLoopPassHist3 - previous.MainLoopPassHist3,
                MainLoopPassHist4 = current.MainLoopPassHist4 - previous.MainLoopPassHist4,
                GuardLoopPassesTotal = current.GuardLoopPassesTotal - previous.GuardLoopPassesTotal,
                GuardLoopSubstepsEntered = current.GuardLoopSubstepsEntered - previous.GuardLoopSubstepsEntered,

                ExitInitialClean = current.ExitInitialClean - previous.ExitInitialClean,
                ExitConvergedMain = current.ExitConvergedMain - previous.ExitConvergedMain,
                ExitStalledNoMovement = current.ExitStalledNoMovement - previous.ExitStalledNoMovement,
                ExitConvergedGuard = current.ExitConvergedGuard - previous.ExitConvergedGuard,
                ExitGuardNoMovement = current.ExitGuardNoMovement - previous.ExitGuardNoMovement,
                ExitExhaustedUnresolved = current.ExitExhaustedUnresolved - previous.ExitExhaustedUnresolved,

                CheckEarlyOutCalls = current.CheckEarlyOutCalls - previous.CheckEarlyOutCalls,
                CheckEarlyOutHasExcessiveOverlapCalls = current.CheckEarlyOutHasExcessiveOverlapCalls - previous.CheckEarlyOutHasExcessiveOverlapCalls,
                MeasureFullCalls = current.MeasureFullCalls - previous.MeasureFullCalls,
                StrictPolishRodCalls = current.StrictPolishRodCalls - previous.StrictPolishRodCalls,
                StrictPolishMovedCalls = current.StrictPolishMovedCalls - previous.StrictPolishMovedCalls,
                RepulsionProjectCalls = current.RepulsionProjectCalls - previous.RepulsionProjectCalls,
                RepulsionTriggeredByAnyMovedOnlyCalls = current.RepulsionTriggeredByAnyMovedOnlyCalls - previous.RepulsionTriggeredByAnyMovedOnlyCalls,
                RepulsionMovedCalls = current.RepulsionMovedCalls - previous.RepulsionMovedCalls,
                RepulsionMovedOnlyRootAdjacentCalls = current.RepulsionMovedOnlyRootAdjacentCalls - previous.RepulsionMovedOnlyRootAdjacentCalls,
                RepulsionMovedZeroDeltaCalls = current.RepulsionMovedZeroDeltaCalls - previous.RepulsionMovedZeroDeltaCalls,
                DynamicSphereProjectCalls = current.DynamicSphereProjectCalls - previous.DynamicSphereProjectCalls,
                DynamicSphereTriggeredByAnyMovedOnlyCalls = current.DynamicSphereTriggeredByAnyMovedOnlyCalls - previous.DynamicSphereTriggeredByAnyMovedOnlyCalls,
                DynamicSphereActuallyMovedCalls = current.DynamicSphereActuallyMovedCalls - previous.DynamicSphereActuallyMovedCalls,
                DynamicSphereZeroMoveForcedAnyMovedCalls = current.DynamicSphereZeroMoveForcedAnyMovedCalls - previous.DynamicSphereZeroMoveForcedAnyMovedCalls,
                BodySdfProjectCalls = current.BodySdfProjectCalls - previous.BodySdfProjectCalls,
                BodySdfTriggeredByAnyMovedOnlyCalls = current.BodySdfTriggeredByAnyMovedOnlyCalls - previous.BodySdfTriggeredByAnyMovedOnlyCalls,
                BodySdfActuallyMovedCalls = current.BodySdfActuallyMovedCalls - previous.BodySdfActuallyMovedCalls,
                BodySdfZeroMoveForcedAnyMovedCalls = current.BodySdfZeroMoveForcedAnyMovedCalls - previous.BodySdfZeroMoveForcedAnyMovedCalls,
                BodySdfGuardZeroMoveForcedPostMovedCalls = current.BodySdfGuardZeroMoveForcedPostMovedCalls - previous.BodySdfGuardZeroMoveForcedPostMovedCalls,
                HasExcessiveOverlapHintHits = current.HasExcessiveOverlapHintHits - previous.HasExcessiveOverlapHintHits,
                RepulsionSpatialHashReused = current.RepulsionSpatialHashReused - previous.RepulsionSpatialHashReused,
                BodySdfEarlyOutSkippedByClean = current.BodySdfEarlyOutSkippedByClean - previous.BodySdfEarlyOutSkippedByClean,
                BodySdfSafeSphereSkippedNodes = current.BodySdfSafeSphereSkippedNodes - previous.BodySdfSafeSphereSkippedNodes,
                BodySdfSafeSphereSkippedMidpoints = current.BodySdfSafeSphereSkippedMidpoints - previous.BodySdfSafeSphereSkippedMidpoints,
                EarlyOutSafeSphereSkippedNodes = current.EarlyOutSafeSphereSkippedNodes - previous.EarlyOutSafeSphereSkippedNodes,
                EarlyOutSafeSphereSkippedMidpoints = current.EarlyOutSafeSphereSkippedMidpoints - previous.EarlyOutSafeSphereSkippedMidpoints,
                DeadGuardCheckSkipped = current.DeadGuardCheckSkipped - previous.DeadGuardCheckSkipped
            };
        }

        public readonly bool EqualsExact(in Step45DiagnosticsNative other)
        {
            return TotalSubsteps == other.TotalSubsteps &&

                   InitialCleanSubsteps == other.InitialCleanSubsteps &&
                   InitialLengthViolations == other.InitialLengthViolations &&
                   InitialBodySdfViolations == other.InitialBodySdfViolations &&
                   InitialDynamicSphereViolations == other.InitialDynamicSphereViolations &&
                   InitialRepulsionViolations == other.InitialRepulsionViolations &&
                   InitialLengthOnlySubsteps == other.InitialLengthOnlySubsteps &&
                   InitialRepulsionOnlySubsteps == other.InitialRepulsionOnlySubsteps &&
                   InitialBodySdfOnlySubsteps == other.InitialBodySdfOnlySubsteps &&
                   InitialMultiViolationSubsteps == other.InitialMultiViolationSubsteps &&

                   MainLoopPassesTotal == other.MainLoopPassesTotal &&
                   MainLoopPassHist0 == other.MainLoopPassHist0 &&
                   MainLoopPassHist1 == other.MainLoopPassHist1 &&
                   MainLoopPassHist2 == other.MainLoopPassHist2 &&
                   MainLoopPassHist3 == other.MainLoopPassHist3 &&
                   MainLoopPassHist4 == other.MainLoopPassHist4 &&
                   GuardLoopPassesTotal == other.GuardLoopPassesTotal &&
                   GuardLoopSubstepsEntered == other.GuardLoopSubstepsEntered &&

                   ExitInitialClean == other.ExitInitialClean &&
                   ExitConvergedMain == other.ExitConvergedMain &&
                   ExitStalledNoMovement == other.ExitStalledNoMovement &&
                   ExitConvergedGuard == other.ExitConvergedGuard &&
                   ExitGuardNoMovement == other.ExitGuardNoMovement &&
                   ExitExhaustedUnresolved == other.ExitExhaustedUnresolved &&

                   CheckEarlyOutCalls == other.CheckEarlyOutCalls &&
                   CheckEarlyOutHasExcessiveOverlapCalls == other.CheckEarlyOutHasExcessiveOverlapCalls &&
                   MeasureFullCalls == other.MeasureFullCalls &&
                   StrictPolishRodCalls == other.StrictPolishRodCalls &&
                   StrictPolishMovedCalls == other.StrictPolishMovedCalls &&
                   RepulsionProjectCalls == other.RepulsionProjectCalls &&
                   RepulsionTriggeredByAnyMovedOnlyCalls == other.RepulsionTriggeredByAnyMovedOnlyCalls &&
                   RepulsionMovedCalls == other.RepulsionMovedCalls &&
                   RepulsionMovedOnlyRootAdjacentCalls == other.RepulsionMovedOnlyRootAdjacentCalls &&
                   RepulsionMovedZeroDeltaCalls == other.RepulsionMovedZeroDeltaCalls &&
                   DynamicSphereProjectCalls == other.DynamicSphereProjectCalls &&
                   DynamicSphereTriggeredByAnyMovedOnlyCalls == other.DynamicSphereTriggeredByAnyMovedOnlyCalls &&
                   DynamicSphereActuallyMovedCalls == other.DynamicSphereActuallyMovedCalls &&
                   DynamicSphereZeroMoveForcedAnyMovedCalls == other.DynamicSphereZeroMoveForcedAnyMovedCalls &&
                   BodySdfProjectCalls == other.BodySdfProjectCalls &&
                   BodySdfTriggeredByAnyMovedOnlyCalls == other.BodySdfTriggeredByAnyMovedOnlyCalls &&
                   BodySdfActuallyMovedCalls == other.BodySdfActuallyMovedCalls &&
                   BodySdfZeroMoveForcedAnyMovedCalls == other.BodySdfZeroMoveForcedAnyMovedCalls &&
                   BodySdfGuardZeroMoveForcedPostMovedCalls == other.BodySdfGuardZeroMoveForcedPostMovedCalls &&
                   HasExcessiveOverlapHintHits == other.HasExcessiveOverlapHintHits &&
                   RepulsionSpatialHashReused == other.RepulsionSpatialHashReused &&
                   BodySdfEarlyOutSkippedByClean == other.BodySdfEarlyOutSkippedByClean &&
                   BodySdfSafeSphereSkippedNodes == other.BodySdfSafeSphereSkippedNodes &&
                   BodySdfSafeSphereSkippedMidpoints == other.BodySdfSafeSphereSkippedMidpoints &&
                   EarlyOutSafeSphereSkippedNodes == other.EarlyOutSafeSphereSkippedNodes &&
                   EarlyOutSafeSphereSkippedMidpoints == other.EarlyOutSafeSphereSkippedMidpoints &&
                   DeadGuardCheckSkipped == other.DeadGuardCheckSkipped;
        }
    }

    /// <summary>
    /// <see cref="PonytailState"/> の NativeArray 群とトポロジ値を束ねるアンマネージド軽量ビュー。
    /// Managed / Burst 共通カーネルへ <c>ref</c> 渡しすることで、構造体コピーや防御コピーを抑止しつつ
    /// 単一ソースの物理演算へ接続するための基盤型。
    /// </summary>
    internal struct PonytailStateBuffers
    {
        // トポロジ・形状スカラー
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float SegmentLength;
        public float MaxCollisionRadius;

        // 粒子 SoA バッファ（長さ: TotalNodeCount）
        public NativeArray<float3> Positions;
        public NativeArray<float3> PrevPositions;
        public NativeArray<float3> Velocities;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float> CollisionRadii;
        public NativeArray<float3> Step45SplitImpulseBeforePositions;
        public NativeArray<float3> StrictDistancePositionDeltas;
        [WriteOnly] public NativeArray<FinalConstraintViolationsNative> LastFinalViolationsBuffer;

        // セグメント SoA バッファ（長さ: TotalSegmentCount）
        public NativeArray<quaternion> Orientations;
        public NativeArray<quaternion> PrevOrientations;
        public NativeArray<float3> AngularVelocities;
        [ReadOnly] public NativeArray<float3> RestDarboux;
        [ReadOnly] public NativeArray<float> InvInertias;
        [ReadOnly] public NativeArray<float> BendCompliances;
        [ReadOnly] public NativeArray<float> TwistCompliances;

        // 制約ラグランジュ乗数・ボディ SDF 接触スロット・Stage 2 テレメトリ
        public NativeArray<float3> LambdaStretchShear;
        public NativeArray<float3> LambdaBendTwist;
        public NativeArray<float3> LambdaRootOrientation;
        public NativeArray<float> LambdaGrabPin;
        public NativeArray<BodyContactFrictionSlot> BodyContactSlots;
        public NativeArray<int> BodyContactSlotCounts;
        public NativeArray<float> GrabPinTensionsNewtons;
        public NativeArray<byte> GrabPinSlipped;

        // ロッド間衝突用 Zero-GC 空間ハッシュスクラッチバッファ
        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;
        public NativeArray<int> SpatialHashContactCounts;

        // PR 93-C: ロッド間反発 Near-Pair Cache およびロールバック・統計バッファ
        public NativeArray<int2> RepulsionPairCache;
        public NativeArray<float3> RepulsionPass2RollbackPositions;
        public NativeArray<RepulsionPass2StatsNative> RepulsionDiagnosticsBuffer;
        public RepulsionPass2Mode RepulsionPass2Mode;
        public byte EnableRepulsionDiagnostics;

        // Issue #113: 毛束凝集・粘性 Zero-GC スクラッチバッファ（長さ: RodCount）
        public NativeArray<double> CohesionScratchWeights;
        public NativeArray<double3> CohesionScratchDeltas;

        // ボディ SDF サブステップ内セーフスフィア（xyz=評価点, w=安全半径; w<=0 は無効）
        public NativeArray<float4> SdfSafeSphereNodes;
        public NativeArray<float4> SdfSafeSphereMidpoints;

        // 1D 三重対角直接法用 Zero-GC スクラッチバッファ（長さ: TotalSegmentCount、ロッド別スライス [rodIndex * SegmentsPerRod .. (rodIndex + 1) * SegmentsPerRod - 1]）
        public NativeArray<float3> StretchScratchDirs;
        public NativeArray<double> StretchScratchDiag;
        public NativeArray<double> StretchScratchUpper;
        public NativeArray<double> StretchScratchRhs;
        public NativeArray<double3x3> BendScratchLower;
        public NativeArray<double3x3> BendScratchDiag;
        public NativeArray<double3x3> BendScratchUpper;
        public NativeArray<double3> BendScratchRhs;
        public NativeArray<quaternion> BendScratchRefRotations;
        public NativeArray<float3> BendScratchDeltaThetas;

        // 結び目ローカル根元オフセット（長さ: RodCount）
        [ReadOnly] public NativeArray<float3> RodRootOffsets;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly int GetNodeIndex(int rodIndex, int localNodeIndex)
        {
            return rodIndex * NodesPerRod + localNodeIndex;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly int GetSegmentIndex(int rodIndex, int localSegmentIndex)
        {
            return rodIndex * SegmentsPerRod + localSegmentIndex;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly int GetBodyContactSlotIndex(int nodeIdx, int slotOffset)
        {
            return nodeIdx * PonytailState.MaxBodyContactSlotsPerNode + slotOffset;
        }

        /// <summary>
        /// 指定ロッドに閉じたラグランジュ乗数（<c>LambdaStretchShear</c> / <c>LambdaBendTwist</c> / <c>LambdaRootOrientation[rodIndex]</c>）および
        /// ボディ接触累積履歴・空間ハッシュ接触数・厳格距離デルタを Zero-GC でゼロクリアする共通カーネル（Burst 互換 / 並列安全）。
        /// クロスロッド・グローバルな乗数（<c>LambdaGrabPin</c> および <c>LambdaRootOrientation[RodCount..Length)</c> の末尾領域）は
        /// <see cref="ClearGlobalLagrangeMultipliers"/> で直列にクリアする。
        /// </summary>
        internal static void ClearRodLagrangeMultipliers(ref PonytailStateBuffers buffers, int rodIndex)
        {
            int segStart = rodIndex * buffers.SegmentsPerRod;
            int segEnd = segStart + buffers.SegmentsPerRod;
            for (int j = segStart; j < segEnd; j++)
            {
                buffers.LambdaStretchShear[j] = float3.zero;
                buffers.LambdaBendTwist[j] = float3.zero;
            }

            if (rodIndex >= 0 && rodIndex < buffers.LambdaRootOrientation.Length)
            {
                buffers.LambdaRootOrientation[rodIndex] = float3.zero;
            }

            int nodeStart = rodIndex * buffers.NodesPerRod;
            int nodeEnd = nodeStart + buffers.NodesPerRod;
            for (int i = nodeStart; i < nodeEnd; i++)
            {
                int activeCount = buffers.BodyContactSlotCounts[i];
                if (activeCount > 0)
                {
                    int baseIdx = i * PonytailState.MaxBodyContactSlotsPerNode;
                    int clearLimit = math.min(activeCount, PonytailState.MaxBodyContactSlotsPerNode);
                    for (int s = 0; s < clearLimit; s++)
                    {
                        buffers.BodyContactSlots[baseIdx + s] = BodyContactFrictionSlot.Empty;
                    }

                    buffers.BodyContactSlotCounts[i] = 0;
                }

                buffers.SpatialHashContactCounts[i] = 0;
                buffers.StrictDistancePositionDeltas[i] = float3.zero;
            }
        }

        /// <summary>
        /// ロッド並列処理外（サブステップ前段の直列処理）で、グローバル・クロスロッドなラグランジュ乗数
        /// （<c>LambdaRootOrientation[RodCount..Length)</c> の末尾領域および <c>LambdaGrabPin</c> 全要素）をゼロクリアする共通カーネル。
        /// </summary>
        internal static void ClearGlobalLagrangeMultipliers(ref PonytailStateBuffers buffers)
        {
            if (buffers.LambdaRootOrientation.IsCreated)
            {
                int start = math.max(0, buffers.RodCount);
                for (int r = start; r < buffers.LambdaRootOrientation.Length; r++)
                {
                    buffers.LambdaRootOrientation[r] = float3.zero;
                }
            }

            if (buffers.LambdaGrabPin.IsCreated)
            {
                for (int i = 0; i < buffers.LambdaGrabPin.Length; i++)
                {
                    buffers.LambdaGrabPin[i] = 0.0f;
                }
            }
        }

        /// <summary>
        /// サブステップ開始時に全ラグランジュ乗数およびボディ接触累積履歴を Zero-GC でゼロクリアする共通カーネル（Burst 互換）。
        /// </summary>
        internal static void ClearLagrangeMultipliers(ref PonytailStateBuffers buffers)
        {
            for (int r = 0; r < buffers.RodCount; r++)
            {
                ClearRodLagrangeMultipliers(ref buffers, r);
            }

            ClearGlobalLagrangeMultipliers(ref buffers);
        }

        /// <summary>
        /// 指定ロッドのサブステップ内ボディ SDF セーフスフィアキャッシュを無効化する（w = -1 / 並列安全）。
        /// </summary>
        internal static void InvalidateRodSdfSafeSpheres(ref PonytailStateBuffers buffers, int rodIndex)
        {
            float4 invalid = new float4(0.0f, 0.0f, 0.0f, -1.0f);
            int nodeStart = rodIndex * buffers.NodesPerRod;
            int nodeEnd = nodeStart + buffers.NodesPerRod;
            if (buffers.SdfSafeSphereNodes.IsCreated && nodeEnd <= buffers.SdfSafeSphereNodes.Length)
            {
                for (int i = nodeStart; i < nodeEnd; i++)
                {
                    buffers.SdfSafeSphereNodes[i] = invalid;
                }
            }

            int segStart = rodIndex * buffers.SegmentsPerRod;
            int segEnd = segStart + buffers.SegmentsPerRod;
            if (buffers.SdfSafeSphereMidpoints.IsCreated && segEnd <= buffers.SdfSafeSphereMidpoints.Length)
            {
                for (int j = segStart; j < segEnd; j++)
                {
                    buffers.SdfSafeSphereMidpoints[j] = invalid;
                }
            }
        }

        /// <summary>
        /// サブステップ内のボディ SDF セーフスフィアキャッシュを全無効化する（w = -1）。
        /// </summary>
        internal static void InvalidateSdfSafeSpheres(ref PonytailStateBuffers buffers)
        {
            float4 invalid = new float4(0.0f, 0.0f, 0.0f, -1.0f);
            if (buffers.SdfSafeSphereNodes.IsCreated)
            {
                for (int i = 0; i < buffers.SdfSafeSphereNodes.Length; i++)
                {
                    buffers.SdfSafeSphereNodes[i] = invalid;
                }
            }

            if (buffers.SdfSafeSphereMidpoints.IsCreated)
            {
                for (int j = 0; j < buffers.SdfSafeSphereMidpoints.Length; j++)
                {
                    buffers.SdfSafeSphereMidpoints[j] = invalid;
                }
            }
        }
    }

    /// <summary>
    /// Burst / Zero-GC 前提の SoA（Structure of Arrays）シミュレーション状態コンテナ。
    /// Allocator.Persistent で一度だけ確保し、再利用・明示 Dispose を行う。
    /// </summary>
    public sealed class PonytailState : IDisposable
    {
        public const int SpatialHashBucketCount = 4096;
        public const int MaxBodyContactSlotsPerNode = 4;
        internal const int RepulsionPairCachePerNodeMultiplier = 16;
        internal const int MinRepulsionPairCacheCapacity = 1024;

        private const float StiffnessZeroThreshold = 1.0e-12f;
        private const float MinInertia = 1.0e-10f;
        private const float GoldenAngleRadians = 2.39996323f; // pi * (3 - sqrt(5))

        public int RodCount { get; }
        public int SegmentsPerRod { get; }
        public int NodesPerRod { get; }
        public int TotalNodeCount { get; }
        public int TotalSegmentCount { get; }

        /// <summary>現在の1セグメント自然長 l [m]。</summary>
        public float SegmentLength { get; private set; }

        /// <summary>現在の全粒子中で最大の反発半径 [m]（空間ハッシュセル幅算出用）。</summary>
        public float MaxCollisionRadius { get; private set; }

        /// <summary>1ロッドあたりの根元固定粒子（第0粒子）へ配分された質量 [kg]（総質量監査用）。</summary>
        public float PinnedRootMassPerRod { get; private set; }

        public bool IsCreated { get; private set; }

        // 粒子配列（長さ: TotalNodeCount）
        public NativeArray<float3> Positions;
        public NativeArray<float3> PrevPositions;
        public NativeArray<float3> Velocities;
        public NativeArray<float> InvMasses;
        public NativeArray<float> CollisionRadii;

        // Step 4.5 厳格非伸縮ポリッシュ／ロッド間反発共存用 Split-Impulse スクラッチ／観測バッファ（長さ: TotalNodeCount）
        public NativeArray<float3> Step45SplitImpulseBeforePositions;
        public NativeArray<float3> StrictDistancePositionDeltas;
        // Burst IJob からサブステップ終了時の残存制約違反状態を受け取るための blittable 1要素バッファ
        public NativeArray<FinalConstraintViolationsNative> LastFinalViolationsBuffer;
        // Step 4.5 共存保証ループ診断カウンタ累積バッファ（1要素・読み書き）
        public NativeArray<Step45DiagnosticsNative> Step45DiagnosticsBuffer;
        // IJobParallelFor 分割サブステップ間で共有する事前評価キャッシュ（1要素）とロッド別 Step 4 SDF 結果（長さ: RodCount）
        internal NativeArray<SubstepEvalCacheNative> SubstepEvalCacheBuffer;
        internal NativeArray<BodySdfRodResultNative> PerRodBodySdfResults;

        // セグメント配列（長さ: TotalSegmentCount）
        public NativeArray<quaternion> Orientations;
        public NativeArray<quaternion> PrevOrientations;
        public NativeArray<float3> AngularVelocities;
        public NativeArray<float3> RestDarboux;
        public NativeArray<float> InvInertias;
        public NativeArray<float> BendCompliances;
        public NativeArray<float> TwistCompliances;

        // 制約ラグランジュ乗数配列（サブステップごとにゼロクリア）
        public NativeArray<float3> LambdaStretchShear;
        public NativeArray<float3> LambdaBendTwist;
        public NativeArray<float3> LambdaRootOrientation;
        public NativeArray<float> LambdaGrabPin;

        // ボディ SDF サブステップ内接触面別累積垂直押し出し・摩擦補正履歴
        // （長さ: TotalNodeCount * MaxBodyContactSlotsPerNode および TotalNodeCount、毎サブステップ 0 クリア）
        public NativeArray<BodyContactFrictionSlot> BodyContactSlots;
        public NativeArray<int> BodyContactSlotCounts;

        // Stage 2 掴みピン監視テレメトリ（長さ: Stage2Input.MaxGrabPins）
        public NativeArray<float> GrabPinTensionsNewtons;
        public NativeArray<byte> GrabPinSlipped;

        // ロッド間衝突用 Zero-GC 空間ハッシュスクラッチバッファ
        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;
        public NativeArray<int> SpatialHashContactCounts;

        // PR 93-C: ロッド間反発 Near-Pair Cache およびロールバック・統計バッファ
        internal NativeArray<int2> RepulsionPairCache;
        internal NativeArray<float3> RepulsionPass2RollbackPositions;
        internal NativeArray<RepulsionPass2StatsNative> RepulsionDiagnosticsBuffer;

        // Issue #113: 毛束凝集・粘性 Zero-GC スクラッチバッファ（長さ: RodCount）
        internal NativeArray<double> CohesionScratchWeights;
        internal NativeArray<double3> CohesionScratchDeltas;

        // ボディ SDF サブステップ内セーフスフィア（xyz=評価点, w=安全半径; w<=0 は無効）
        public NativeArray<float4> SdfSafeSphereNodes;
        public NativeArray<float4> SdfSafeSphereMidpoints;

        /// <summary>
        /// 1D 三重対角直接法（軸伸縮スカラー Thomas 法・曲げねじれ＆根元 3x3 ブロック対称 SPD Thomas 法）用 Zero-GC スクラッチバッファ
        /// （長さ: TotalSegmentCount、ロッド別スライス [rodIndex * SegmentsPerRod .. (rodIndex + 1) * SegmentsPerRod - 1]）。
        /// </summary>
        public NativeArray<float3> StretchScratchDirs;
        public NativeArray<double> StretchScratchDiag;
        public NativeArray<double> StretchScratchUpper;
        public NativeArray<double> StretchScratchRhs;
        public NativeArray<double3x3> BendScratchLower;
        public NativeArray<double3x3> BendScratchDiag;
        public NativeArray<double3x3> BendScratchUpper;
        public NativeArray<double3> BendScratchRhs;
        public NativeArray<quaternion> BendScratchRefRotations;
        public NativeArray<float3> BendScratchDeltaThetas;

        // 結び目ローカルの既定根元オフセット配列および Burst IJob 渡し用作業コピー（長さ: RodCount）
        public NativeArray<float3> DefaultRodRootOffsets;
        public NativeArray<float3> WorkingRodRootOffsets;

        public PonytailState(in HairProfile rawProfile, Allocator allocator = Allocator.Persistent)
        {
            HairProfile profile = rawProfile.Sanitized();

            RodCount = profile.RodCount;
            SegmentsPerRod = profile.SegmentsPerRod;
            NodesPerRod = SegmentsPerRod + 1;
            TotalNodeCount = RodCount * NodesPerRod;
            TotalSegmentCount = RodCount * SegmentsPerRod;

            try
            {
                Positions = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                PrevPositions = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                Velocities = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                InvMasses = new NativeArray<float>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                CollisionRadii = new NativeArray<float>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                Step45SplitImpulseBeforePositions = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                StrictDistancePositionDeltas = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                LastFinalViolationsBuffer = new NativeArray<FinalConstraintViolationsNative>(1, allocator, NativeArrayOptions.ClearMemory);
                Step45DiagnosticsBuffer = new NativeArray<Step45DiagnosticsNative>(1, allocator, NativeArrayOptions.ClearMemory);
                SubstepEvalCacheBuffer = new NativeArray<SubstepEvalCacheNative>(1, allocator, NativeArrayOptions.ClearMemory);
                PerRodBodySdfResults = new NativeArray<BodySdfRodResultNative>(RodCount, allocator, NativeArrayOptions.ClearMemory);

                Orientations = new NativeArray<quaternion>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                PrevOrientations = new NativeArray<quaternion>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                AngularVelocities = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                RestDarboux = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                InvInertias = new NativeArray<float>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendCompliances = new NativeArray<float>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                TwistCompliances = new NativeArray<float>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);

                LambdaStretchShear = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                LambdaBendTwist = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                LambdaRootOrientation = new NativeArray<float3>(RodCount, allocator, NativeArrayOptions.ClearMemory);
                LambdaGrabPin = new NativeArray<float>(Stage2Input.MaxGrabPins, allocator, NativeArrayOptions.ClearMemory);

                BodyContactSlots = new NativeArray<BodyContactFrictionSlot>(
                    TotalNodeCount * MaxBodyContactSlotsPerNode,
                    allocator,
                    NativeArrayOptions.ClearMemory);
                BodyContactSlotCounts = new NativeArray<int>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);

                for (int i = 0; i < BodyContactSlots.Length; i++)
                {
                    BodyContactSlots[i] = BodyContactFrictionSlot.Empty;
                }

                GrabPinTensionsNewtons = new NativeArray<float>(Stage2Input.MaxGrabPins, allocator, NativeArrayOptions.ClearMemory);
                GrabPinSlipped = new NativeArray<byte>(Stage2Input.MaxGrabPins, allocator, NativeArrayOptions.ClearMemory);

                SpatialHashHeads = new NativeArray<int>(SpatialHashBucketCount, allocator, NativeArrayOptions.ClearMemory);
                SpatialHashNext = new NativeArray<int>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                SpatialHashCellCoords = new NativeArray<int3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                SpatialHashContactCounts = new NativeArray<int>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);

                int pairCacheCap = math.max(MinRepulsionPairCacheCapacity, TotalNodeCount * RepulsionPairCachePerNodeMultiplier);
                RepulsionPairCache = new NativeArray<int2>(pairCacheCap, allocator, NativeArrayOptions.ClearMemory);
                RepulsionPass2RollbackPositions = new NativeArray<float3>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                RepulsionDiagnosticsBuffer = new NativeArray<RepulsionPass2StatsNative>(1, allocator, NativeArrayOptions.ClearMemory);

                CohesionScratchWeights = new NativeArray<double>(RodCount, allocator, NativeArrayOptions.ClearMemory);
                CohesionScratchDeltas = new NativeArray<double3>(RodCount, allocator, NativeArrayOptions.ClearMemory);

                SdfSafeSphereNodes = new NativeArray<float4>(TotalNodeCount, allocator, NativeArrayOptions.ClearMemory);
                SdfSafeSphereMidpoints = new NativeArray<float4>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);

                StretchScratchDirs = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                StretchScratchDiag = new NativeArray<double>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                StretchScratchUpper = new NativeArray<double>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                StretchScratchRhs = new NativeArray<double>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchLower = new NativeArray<double3x3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchDiag = new NativeArray<double3x3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchUpper = new NativeArray<double3x3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchRhs = new NativeArray<double3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchRefRotations = new NativeArray<quaternion>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);
                BendScratchDeltaThetas = new NativeArray<float3>(TotalSegmentCount, allocator, NativeArrayOptions.ClearMemory);

                for (int j = 0; j < TotalSegmentCount; j++)
                {
                    BendScratchRefRotations[j] = quaternion.identity;
                }

                DefaultRodRootOffsets = new NativeArray<float3>(RodCount, allocator, NativeArrayOptions.ClearMemory);
                WorkingRodRootOffsets = new NativeArray<float3>(RodCount, allocator, NativeArrayOptions.ClearMemory);

                IsCreated = true;

                ApplyProfileParameters(profile);
                ResetPose(TieFrame.Identity);
            }
            catch
            {
                DisposeInternal();
                throw;
            }
        }

        public int GetNodeIndex(int rodIndex, int localNodeIndex)
        {
            return rodIndex * NodesPerRod + localNodeIndex;
        }

        public int GetSegmentIndex(int rodIndex, int localSegmentIndex)
        {
            return rodIndex * SegmentsPerRod + localSegmentIndex;
        }

        public int GetBodyContactSlotIndex(int nodeIdx, int slotOffset)
        {
            return nodeIdx * MaxBodyContactSlotsPerNode + slotOffset;
        }

        /// <summary>
        /// 指定ノードが現在のサブステップ内で保持している全アクティブ接触スロットの累積押し出し量合計を返す。
        /// </summary>
        public float GetTotalBodyAccumulatedPushout(int nodeIdx)
        {
            int count = BodyContactSlotCounts[nodeIdx];
            int baseIdx = nodeIdx * MaxBodyContactSlotsPerNode;
            float sum = 0.0f;
            for (int s = 0; s < count; s++)
            {
                sum += BodyContactSlots[baseIdx + s].AccumulatedPushout;
            }

            return sum;
        }

        /// <summary>
        /// 指定ノードが現在のサブステップ内で保持している全アクティブ接触スロットの既適用摩擦補正ベクトル合計を返す。
        /// </summary>
        public float3 GetTotalBodyAccumulatedFriction(int nodeIdx)
        {
            int count = BodyContactSlotCounts[nodeIdx];
            int baseIdx = nodeIdx * MaxBodyContactSlotsPerNode;
            float3 sum = float3.zero;
            for (int s = 0; s < count; s++)
            {
                sum += BodyContactSlots[baseIdx + s].AccumulatedFrictionApplied;
            }

            return sum;
        }

        /// <summary>
        /// 配列再確保ゼロで、長さ・質量テーパ・半径テーパ・剛性勾配コンプライアンス・既定根元オフセットを更新する。
        /// </summary>
        public void ApplyProfileParameters(in HairProfile rawProfile)
        {
            EnsureCreated();
            HairProfile profile = rawProfile.Sanitized();

            if (profile.RodCount != RodCount || profile.SegmentsPerRod != SegmentsPerRod)
            {
                throw new ArgumentException("RodCount and SegmentsPerRod cannot be changed without reallocating PonytailState.");
            }

            SegmentLength = profile.SegmentLength;
            MaxCollisionRadius = 0.0f;
            float rodMass = profile.EffectiveTotalMassKg / RodCount;

            // 1ロッド内の線密度テーパ重み総和を計算（SI 質量保存）
            float weightSum = 0.0f;
            for (int seg = 0; seg < SegmentsPerRod; seg++)
            {
                float uCenter = (seg + 0.5f) / SegmentsPerRod;
                weightSum += profile.EvaluateLinearMassWeight(uCenter);
            }

            float invWeightSum = 1.0f / math.max(1e-6f, weightSum);

            // 第0粒子（固定端）へ配分される理論質量を記録
            float firstSegMass = rodMass * profile.EvaluateLinearMassWeight(0.5f / SegmentsPerRod) * invWeightSum;
            PinnedRootMassPerRod = 0.5f * firstSegMass;

            // 結び目円盤上の決定論的フィボナッチ（Vogel）サンプリングで既定根元オフセットを生成
            if (RodCount == 1)
            {
                DefaultRodRootOffsets[0] = float3.zero;
            }
            else
            {
                for (int r = 0; r < RodCount; r++)
                {
                    float frac = (r + 0.5f) / RodCount;
                    float radius = profile.TieDiskRadiusMeters * math.sqrt(frac);
                    float theta = r * GoldenAngleRadians;
                    DefaultRodRootOffsets[r] = new float3(radius * math.cos(theta), radius * math.sin(theta), 0.0f);
                }
            }

            for (int r = 0; r < RodCount; r++)
            {
                // 粒子配列（逆質量・反発半径）
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    float uNode = (float)i / SegmentsPerRod;
                    float radius = profile.EvaluateCollisionRadius(uNode);
                    CollisionRadii[nodeIdx] = radius;
                    MaxCollisionRadius = math.max(MaxCollisionRadius, radius);

                    if (i == 0)
                    {
                        // 第0粒子は Clamped Cantilever 固定端
                        InvMasses[nodeIdx] = 0.0f;
                        continue;
                    }

                    float nodeMass = 0.0f;
                    float prevSegWeight = profile.EvaluateLinearMassWeight((i - 0.5f) / SegmentsPerRod);
                    nodeMass += 0.5f * rodMass * (prevSegWeight * invWeightSum);

                    if (i < SegmentsPerRod)
                    {
                        float nextSegWeight = profile.EvaluateLinearMassWeight((i + 0.5f) / SegmentsPerRod);
                        nodeMass += 0.5f * rodMass * (nextSegWeight * invWeightSum);
                    }

                    InvMasses[nodeIdx] = 1.0f / math.max(1e-8f, nodeMass);
                }

                // セグメント配列（逆慣性・無応力曲率・Bend/Twist コンプライアンス）
                for (int j = 0; j < SegmentsPerRod; j++)
                {
                    int segIdx = GetSegmentIndex(r, j);
                    float uCenter = (j + 0.5f) / SegmentsPerRod;
                    float segMass = rodMass * profile.EvaluateLinearMassWeight(uCenter) * invWeightSum;
                    float segRadius = profile.EvaluateCollisionRadius(uCenter);

                    // 細円柱ロッド要素の慣性スケール I = (1/12) * m * (l^2 + 3 * r^2)
                    float inertia = (segMass / 12.0f) * (SegmentLength * SegmentLength + 3.0f * segRadius * segRadius);
                    InvInertias[segIdx] = 1.0f / math.max(MinInertia, inertia);
                    RestDarboux[segIdx] = profile.RestDarbouxCurvature;

                    // Bend-Twist 制約はセグメント j と j+1 の接合点（弧長比 u = (j+1)/N）に定義される
                    if (j < SegmentsPerRod - 1)
                    {
                        float uJoint = (float)(j + 1) / SegmentsPerRod;
                        float ei = profile.EvaluateBendingStiffness(uJoint);
                        float gj = ei * profile.TwistToBendRatio;

                        BendCompliances[segIdx] = ei > StiffnessZeroThreshold
                            ? SegmentLength / ei
                            : float.PositiveInfinity;

                        TwistCompliances[segIdx] = gj > StiffnessZeroThreshold
                            ? SegmentLength / gj
                            : float.PositiveInfinity;
                    }
                    else
                    {
                        BendCompliances[segIdx] = float.PositiveInfinity;
                        TwistCompliances[segIdx] = float.PositiveInfinity;
                    }
                }
            }
        }

        /// <summary>
        /// 指定した TieFrame から無応力直線形状（結び目法線 +Z 方向）へ全ロッドを初期配置する。
        /// </summary>
        public void ResetPose(in TieFrame tieFrame, NativeArray<float3> customRootOffsets = default)
        {
            EnsureCreated();

            quaternion rot = math.normalizesafe(tieFrame.Rotation, quaternion.identity);
            float3 dir = math.mul(rot, new float3(0.0f, 0.0f, 1.0f));
            bool useCustomOffsets = customRootOffsets.IsCreated;
            if (useCustomOffsets && customRootOffsets.Length < RodCount)
            {
                throw new ArgumentException(
                    $"customRootOffsets length ({customRootOffsets.Length}) must be at least RodCount ({RodCount}).",
                    nameof(customRootOffsets));
            }

            for (int r = 0; r < RodCount; r++)
            {
                float3 localOffset = useCustomOffsets ? customRootOffsets[r] : DefaultRodRootOffsets[r];
                float3 rootWorld = tieFrame.Position + math.mul(rot, localOffset);

                for (int i = 0; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    float3 pos = rootWorld + dir * (i * SegmentLength);
                    Positions[nodeIdx] = pos;
                    PrevPositions[nodeIdx] = pos;
                    Velocities[nodeIdx] = float3.zero;
                }

                for (int j = 0; j < SegmentsPerRod; j++)
                {
                    int segIdx = GetSegmentIndex(r, j);
                    Orientations[segIdx] = rot;
                    PrevOrientations[segIdx] = rot;
                    AngularVelocities[segIdx] = float3.zero;
                }
            }

            ClearLagrangeMultipliers();
            ClearGrabPinSlipFlags();
            LastFinalViolationsBuffer[0] = default;
            Step45DiagnosticsBuffer[0] = default;
            RepulsionDiagnosticsBuffer[0] = default;
            SubstepEvalCacheBuffer[0] = default;
            for (int r = 0; r < PerRodBodySdfResults.Length; r++)
            {
                PerRodBodySdfResults[r] = default;
            }
            float4 invalidSphere = new float4(0.0f, 0.0f, 0.0f, -1.0f);
            for (int i = 0; i < SdfSafeSphereNodes.Length; i++)
            {
                SdfSafeSphereNodes[i] = invalidSphere;
            }
            for (int j = 0; j < SdfSafeSphereMidpoints.Length; j++)
            {
                SdfSafeSphereMidpoints[j] = invalidSphere;
            }
        }

        /// <summary>
        /// 既定根元オフセットを用いた <see cref="PonytailStateBuffers"/> ビューを構築する（Zero-GC）。
        /// </summary>
        internal PonytailStateBuffers AsBuffers()
        {
            return AsBuffers(DefaultRodRootOffsets);
        }

        /// <summary>
        /// 指定した根元オフセットを用いた <see cref="PonytailStateBuffers"/> ビューを構築する（Zero-GC）。
        /// </summary>
        internal PonytailStateBuffers AsBuffers(NativeArray<float3> rodRootOffsets)
        {
            EnsureCreated();

            return new PonytailStateBuffers
            {
                RodCount = RodCount,
                SegmentsPerRod = SegmentsPerRod,
                NodesPerRod = NodesPerRod,
                TotalNodeCount = TotalNodeCount,
                TotalSegmentCount = TotalSegmentCount,
                SegmentLength = SegmentLength,
                MaxCollisionRadius = MaxCollisionRadius,

                Positions = Positions,
                PrevPositions = PrevPositions,
                Velocities = Velocities,
                InvMasses = InvMasses,
                CollisionRadii = CollisionRadii,
                Step45SplitImpulseBeforePositions = Step45SplitImpulseBeforePositions,
                StrictDistancePositionDeltas = StrictDistancePositionDeltas,
                LastFinalViolationsBuffer = LastFinalViolationsBuffer,

                Orientations = Orientations,
                PrevOrientations = PrevOrientations,
                AngularVelocities = AngularVelocities,
                RestDarboux = RestDarboux,
                InvInertias = InvInertias,
                BendCompliances = BendCompliances,
                TwistCompliances = TwistCompliances,

                LambdaStretchShear = LambdaStretchShear,
                LambdaBendTwist = LambdaBendTwist,
                LambdaRootOrientation = LambdaRootOrientation,
                LambdaGrabPin = LambdaGrabPin,
                BodyContactSlots = BodyContactSlots,
                BodyContactSlotCounts = BodyContactSlotCounts,
                GrabPinTensionsNewtons = GrabPinTensionsNewtons,
                GrabPinSlipped = GrabPinSlipped,

                SpatialHashHeads = SpatialHashHeads,
                SpatialHashNext = SpatialHashNext,
                SpatialHashCellCoords = SpatialHashCellCoords,
                SpatialHashContactCounts = SpatialHashContactCounts,

                RepulsionPairCache = RepulsionPairCache,
                RepulsionPass2RollbackPositions = RepulsionPass2RollbackPositions,
                RepulsionDiagnosticsBuffer = RepulsionDiagnosticsBuffer,
                RepulsionPass2Mode = RepulsionPass2Mode.NearPairCache,
                EnableRepulsionDiagnostics = 0,

                CohesionScratchWeights = CohesionScratchWeights,
                CohesionScratchDeltas = CohesionScratchDeltas,

                SdfSafeSphereNodes = SdfSafeSphereNodes,
                SdfSafeSphereMidpoints = SdfSafeSphereMidpoints,

                StretchScratchDirs = StretchScratchDirs,
                StretchScratchDiag = StretchScratchDiag,
                StretchScratchUpper = StretchScratchUpper,
                StretchScratchRhs = StretchScratchRhs,
                BendScratchLower = BendScratchLower,
                BendScratchDiag = BendScratchDiag,
                BendScratchUpper = BendScratchUpper,
                BendScratchRhs = BendScratchRhs,
                BendScratchRefRotations = BendScratchRefRotations,
                BendScratchDeltaThetas = BendScratchDeltaThetas,

                RodRootOffsets = rodRootOffsets.IsCreated ? rodRootOffsets : DefaultRodRootOffsets
            };
        }

        /// <summary>
        /// サブステップ開始時に全ラグランジュ乗数およびボディ接触累積履歴を Zero-GC でゼロクリアする。
        /// </summary>
        public void ClearLagrangeMultipliers()
        {
            PonytailStateBuffers buffers = AsBuffers();
            PonytailStateBuffers.ClearLagrangeMultipliers(ref buffers);
        }

        /// <summary>
        /// Stage 2 掴みピンのすり抜け状態および張力テレメトリをリセットする。
        /// </summary>
        public void ClearGrabPinSlipFlags()
        {
            EnsureCreated();

            for (int i = 0; i < Stage2Input.MaxGrabPins; i++)
            {
                GrabPinSlipped[i] = 0;
                GrabPinTensionsNewtons[i] = 0.0f;
            }
        }

        /// <summary>
        /// Step 4.5 診断カウンタ累積バッファをゼロクリアする。
        /// </summary>
        public void ResetStep45Diagnostics()
        {
            EnsureCreated();
            Step45DiagnosticsBuffer[0] = default;
        }

        /// <summary>
        /// ロッド間反発 Pass-2 診断カウンタ累積バッファをゼロクリアする。
        /// </summary>
        internal void ResetRepulsionDiagnostics()
        {
            EnsureCreated();
            RepulsionDiagnosticsBuffer[0] = default;
        }

        public void Dispose()
        {
            if (!IsCreated)
            {
                return;
            }

            DisposeInternal();
        }

        private void DisposeInternal()
        {
            if (Positions.IsCreated) Positions.Dispose();
            if (PrevPositions.IsCreated) PrevPositions.Dispose();
            if (Velocities.IsCreated) Velocities.Dispose();
            if (InvMasses.IsCreated) InvMasses.Dispose();
            if (CollisionRadii.IsCreated) CollisionRadii.Dispose();
            if (Step45SplitImpulseBeforePositions.IsCreated) Step45SplitImpulseBeforePositions.Dispose();
            if (StrictDistancePositionDeltas.IsCreated) StrictDistancePositionDeltas.Dispose();
            if (LastFinalViolationsBuffer.IsCreated) LastFinalViolationsBuffer.Dispose();
            if (Step45DiagnosticsBuffer.IsCreated) Step45DiagnosticsBuffer.Dispose();
            if (SubstepEvalCacheBuffer.IsCreated) SubstepEvalCacheBuffer.Dispose();
            if (PerRodBodySdfResults.IsCreated) PerRodBodySdfResults.Dispose();

            if (Orientations.IsCreated) Orientations.Dispose();
            if (PrevOrientations.IsCreated) PrevOrientations.Dispose();
            if (AngularVelocities.IsCreated) AngularVelocities.Dispose();
            if (RestDarboux.IsCreated) RestDarboux.Dispose();
            if (InvInertias.IsCreated) InvInertias.Dispose();
            if (BendCompliances.IsCreated) BendCompliances.Dispose();
            if (TwistCompliances.IsCreated) TwistCompliances.Dispose();

            if (LambdaStretchShear.IsCreated) LambdaStretchShear.Dispose();
            if (LambdaBendTwist.IsCreated) LambdaBendTwist.Dispose();
            if (LambdaRootOrientation.IsCreated) LambdaRootOrientation.Dispose();
            if (LambdaGrabPin.IsCreated) LambdaGrabPin.Dispose();

            if (BodyContactSlots.IsCreated) BodyContactSlots.Dispose();
            if (BodyContactSlotCounts.IsCreated) BodyContactSlotCounts.Dispose();

            if (GrabPinTensionsNewtons.IsCreated) GrabPinTensionsNewtons.Dispose();
            if (GrabPinSlipped.IsCreated) GrabPinSlipped.Dispose();

            if (SpatialHashHeads.IsCreated) SpatialHashHeads.Dispose();
            if (SpatialHashNext.IsCreated) SpatialHashNext.Dispose();
            if (SpatialHashCellCoords.IsCreated) SpatialHashCellCoords.Dispose();
            if (SpatialHashContactCounts.IsCreated) SpatialHashContactCounts.Dispose();

            if (RepulsionPairCache.IsCreated) RepulsionPairCache.Dispose();
            if (RepulsionPass2RollbackPositions.IsCreated) RepulsionPass2RollbackPositions.Dispose();
            if (RepulsionDiagnosticsBuffer.IsCreated) RepulsionDiagnosticsBuffer.Dispose();

            if (CohesionScratchWeights.IsCreated) CohesionScratchWeights.Dispose();
            if (CohesionScratchDeltas.IsCreated) CohesionScratchDeltas.Dispose();

            if (SdfSafeSphereNodes.IsCreated) SdfSafeSphereNodes.Dispose();
            if (SdfSafeSphereMidpoints.IsCreated) SdfSafeSphereMidpoints.Dispose();

            if (StretchScratchDirs.IsCreated) StretchScratchDirs.Dispose();
            if (StretchScratchDiag.IsCreated) StretchScratchDiag.Dispose();
            if (StretchScratchUpper.IsCreated) StretchScratchUpper.Dispose();
            if (StretchScratchRhs.IsCreated) StretchScratchRhs.Dispose();
            if (BendScratchLower.IsCreated) BendScratchLower.Dispose();
            if (BendScratchDiag.IsCreated) BendScratchDiag.Dispose();
            if (BendScratchUpper.IsCreated) BendScratchUpper.Dispose();
            if (BendScratchRhs.IsCreated) BendScratchRhs.Dispose();
            if (BendScratchRefRotations.IsCreated) BendScratchRefRotations.Dispose();
            if (BendScratchDeltaThetas.IsCreated) BendScratchDeltaThetas.Dispose();

            if (DefaultRodRootOffsets.IsCreated) DefaultRodRootOffsets.Dispose();
            if (WorkingRodRootOffsets.IsCreated) WorkingRodRootOffsets.Dispose();

            IsCreated = false;
        }

        private void EnsureCreated()
        {
            if (!IsCreated)
            {
                throw new ObjectDisposedException(nameof(PonytailState));
            }
        }
    }
}
