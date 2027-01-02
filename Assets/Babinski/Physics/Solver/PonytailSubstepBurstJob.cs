using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// PonytailSolver のサブステップ実行バックエンド種別。
    /// </summary>
    public enum SolverExecutionMode : byte
    {
        /// <summary>既存の純粋 C# マネージド実行経路（数値等価性リファレンス）。</summary>
        Managed = 0,

        /// <summary>Unity.Burst コンパイル済み単一 IJob によるネイティブ実行経路。</summary>
        BurstJob = 1,

        /// <summary>Unity.Burst コンパイル済み IJobParallelFor によるロッド単位並列実行経路（既定。RodCount &lt; 4 は単一 IJob へ自動フォールバックし、BurstJob と 0-ULP ビット完全一致）。</summary>
        BurstParallelFor = 2
    }

    /// <summary>
    /// XPBD + Cosserat Rod（O(N) 三重対角直接法＋3x3 ブロック対称 SPD Thomas 法）・
    /// 異方性空気抵抗・Smooth-Min ボディ SDF 衝突（接触面別累積クーロン摩擦スロット）・
    /// ロッド間ソフト体積保存（接触多重度ヤコビ正規化）・Stage 2 掴み＆動的球体制約・
    /// Step 4.5 厳格非伸縮共存保証ループ（即時 Split-Impulse）を 1 回のネイティブ実行で回す
    /// BurstCompile 対応 IJob シェル（Zero-GC / 例外・ボクシングゼロ / IEEE-754 Strict・High (1 ULP) モード）。
    /// サブステップ実行および Step 4.5 オーケストレーション本体は <see cref="PonytailStateBuffers"/> 経由で
    /// <see cref="PonytailSolver.ExecuteSingleSubstep"/> を共有する。
    /// </summary>
    /// <remarks>
    /// 防御的注記（倍精度中間演算）: <c>[BurstCompile(FloatPrecision.High, FloatMode.Strict)]</c> とホットパス内の
    /// 倍精度中間演算（<c>double</c> / <c>double3</c> / <c>double4</c> / <c>double3x3</c>）は、
    /// Mono JIT と Burst（LLVM/SVML）間の FMA・超越関数 1〜3.5 ULP 差や、四面体 SDF 勾配・三重対角直接法での桁落ちが
    /// 多段サブステップ・衝突分岐で増幅するのを抑止し、<c>BurstSolverEquivalenceTests</c> の Managed 数値等価性を維持するために採用している。
    /// 将来の性能最適化で精度変更を行う場合は、必ず Managed 側（<c>BodySdfEvaluator</c>・<c>AnisotropicDrag</c>・<c>TieFramePair</c>・
    /// <c>CosseratMath</c>・<c>CosseratRodConstraints</c> 等）と対称に変更すること。
    /// 特に四面体 SDF 勾配・<c>SlerpExact</c>・高質量比 Thomas 法／3x3 ブロック Thomas 法は <c>float32</c> 化による劣化リスクが高いため、
    /// プロファイル実測でボトルネックを特定した上で切り分けて検討し、<c>BurstSolverEquivalenceTests</c>・物理回帰 4 テスト・
    /// <c>PhysicsCoreStabilityTests</c>・<c>TridiagonalElasticSolverTests</c> 全件 PASS を必須とする。
    /// </remarks>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    public struct PonytailSubstepBurstJob : IJob
    {
        // トポロジ・ステップ設定
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float SegmentLength;
        public float MaxCollisionRadius;
        public int SubstepCount;
        public float Dt;

        // フレーム不変パラメータ（すべてアンマネージド値型）
        public HairProfile Profile;
        public SolverConfig Config;
        public float3 TiePrevPosition;
        public float3 TieCurrPosition;
        public quaternion TiePrevRotation;
        public quaternion TieCurrRotation;
        public BodySdfRigPair BodySdfRigPair;
        public WindField WindField;
        public Stage2Input Stage2Input;

        // 粒子 SoA バッファ
        public NativeArray<float3> Positions;
        public NativeArray<float3> PrevPositions;
        public NativeArray<float3> Velocities;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float> CollisionRadii;
        public NativeArray<float3> Step45SplitImpulseBeforePositions;
        public NativeArray<float3> StrictDistancePositionDeltas;
        [WriteOnly] public NativeArray<FinalConstraintViolationsNative> LastFinalViolationsBuffer;
        public byte EnableStep45Diagnostics;
        // 診断カウンタの累積シード。バッファ本体は書き込み専用とし、Job は読み戻さない。
        // 累積の継続は呼び出し側（PonytailSolver.CreateSubstepBurstJob）が現在の累積値を
        // この値型フィールドへ渡すことで担保する（PonytailState の「累積バッファ」契約と整合）。
        public Step45DiagnosticsNative Step45DiagnosticsSeed;
        [WriteOnly] public NativeArray<Step45DiagnosticsNative> Step45DiagnosticsBuffer;

        // セグメント SoA バッファ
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

        // ロッド間反発の空間ハッシュ用事前確保バッファ
        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;
        public NativeArray<int> SpatialHashContactCounts;

        // PR 93-C: ロッド間反発ペアキャッシュおよび Pass-2 診断バッファ
        internal RepulsionPass2Mode RepulsionPass2Mode;
        internal byte EnableRepulsionDiagnostics;
        internal NativeArray<int2> RepulsionPairCache;
        internal NativeArray<float3> RepulsionPass2RollbackPositions;
        internal NativeArray<RepulsionPass2StatsNative> RepulsionDiagnosticsBuffer;

        // Issue #113: 毛束凝集・粘性スクラッチバッファ（長さ: RodCount）
        public NativeArray<double> CohesionScratchWeights;
        public NativeArray<double3> CohesionScratchDeltas;

        // ボディ SDF サブステップ内セーフスフィア（xyz=評価点, w=安全半径; w<=0 は無効）
        public NativeArray<float4> SdfSafeSphereNodes;
        public NativeArray<float4> SdfSafeSphereMidpoints;

        // 1D 三重対角直接法（軸伸縮スカラー Thomas 法・曲げねじれ＆根元 3x3 ブロック Thomas 法）用スクラッチバッファ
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

        // 結び目ローカル根元オフセット（常に作成済み NativeArray を渡す）
        [ReadOnly] public NativeArray<float3> RodRootOffsets;

        /// <summary>
        /// この Job が参照する NativeArray 群とトポロジ値を <see cref="PonytailStateBuffers"/> ビューとして返す。
        /// </summary>
        internal readonly PonytailStateBuffers AsBuffers()
        {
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
                RepulsionPass2Mode = RepulsionPass2Mode,
                EnableRepulsionDiagnostics = EnableRepulsionDiagnostics,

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

                RodRootOffsets = RodRootOffsets
            };
        }

        /// <summary>
        /// 指定回数 <see cref="SubstepCount"/> だけ固定サブステップをネイティブ連続実行し、最終サブステップ終了時の残存違反量を
        /// <see cref="LastFinalViolationsBuffer"/> の要素 0 へ記録する。
        /// </summary>
        /// <remarks>
        /// 早期 return 時の振る舞い: <see cref="SubstepCount"/> &lt;= 0、<see cref="Dt"/> &lt;= 0.0f または非有限、
        /// <see cref="RodCount"/> &lt;= 0、<see cref="SegmentsPerRod"/> &lt;= 0 のいずれかで早期 return したとき、
        /// <see cref="LastFinalViolationsBuffer"/>[0] は書き換えられずゼロクリアもされない（直前実行結果または構築／<c>ResetPose</c> 時の <c>default</c> が保持される）。
        /// これは <see cref="PonytailSolver.StepSubsteps"/> の no-op 早期 return と整合する一方、
        /// <see cref="PonytailSolver.CreateSubstepBurstJob"/> から直接 <c>Run()</c> / <c>Schedule()</c> する呼び出し側は、
        /// no-op 入力で本メソッドを呼んだ後に <see cref="LastFinalViolationsBuffer"/>[0] が最新計測値やゼロへ更新されている前提を置かないこと。
        /// </remarks>
        public void Execute()
        {
            if (SubstepCount <= 0 || Dt <= 0.0f || !math.isfinite(Dt) || RodCount <= 0 || SegmentsPerRod <= 0)
            {
                // no-op 早期 return: LastFinalViolationsBuffer[0] は更新・ゼロクリアせず直前値（未実行なら default）を保持する
                return;
            }

            PonytailStateBuffers buffers = AsBuffers();
            TieFramePair tieFramePair = new TieFramePair
            {
                PrevPosition = TiePrevPosition,
                CurrPosition = TieCurrPosition,
                PrevRotation = TiePrevRotation,
                CurrRotation = TieCurrRotation
            };

            bool collectDiag = EnableStep45Diagnostics != 0 && Step45DiagnosticsBuffer.IsCreated && Step45DiagnosticsBuffer.Length > 0;
            Step45DiagnosticsNative step45Diag = Step45DiagnosticsSeed;

            for (int k = 1; k <= SubstepCount; k++)
            {
                float prevTau = (float)(k - 1) / SubstepCount;
                float currTau = (float)k / SubstepCount;
                float substepTimeOffset = (k - 1) * Dt;
                bool recordFinalViolations = k == SubstepCount;
                TieFrame prevTie = tieFramePair.Evaluate(prevTau);
                TieFrame currTie = tieFramePair.Evaluate(currTau);

                PonytailSolver.ExecuteSingleSubstep(
                    ref buffers,
                    in Profile,
                    in Config,
                    in prevTie,
                    in currTie,
                    in BodySdfRigPair,
                    in WindField,
                    in Stage2Input,
                    Dt,
                    prevTau,
                    currTau,
                    substepTimeOffset,
                    recordFinalViolations,
                    collectDiag,
                    ref step45Diag,
                    out FinalConstraintViolationsNative finalViolations);

                if (recordFinalViolations)
                {
                    LastFinalViolationsBuffer[0] = finalViolations;
                }
            }

            if (collectDiag)
            {
                Step45DiagnosticsBuffer[0] = step45Diag;
            }
        }
    }
}
