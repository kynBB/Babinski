using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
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

        /// <summary>Unity.Burst コンパイル済み IJob によるネイティブ高速実行経路（既定）。</summary>
        BurstJob = 1
    }

    /// <summary>
    /// XPBD + Cosserat Rod（O(N) 三重対角直接法＋3x3 ブロック対称 SPD Thomas 法）・
    /// 異方性空気抵抗・Smooth-Min ボディ SDF 衝突（接触面別累積クーロン摩擦スロット）・
    /// ロッド間ソフト体積保存（接触多重度ヤコビ正規化）・Stage 2 掴み＆動的球体制約・
    /// Step 4.5 厳格非伸縮共存保証ループ（即時 Split-Impulse）を 1 回のネイティブ実行で回す
    /// BurstCompile 対応 IJob（Zero-GC / 例外・ボクシングゼロ / IEEE-754 Strict・High (1 ULP) モード）。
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
        // PR #57 Step 4 弾性サブ反復回数
        private const int ElasticSubIterationsPerConstraintIteration = 6;

        // PR #51/#55 Step 4.5 共存保証・厳格距離射影定数
        private const float StrictPolishRodTriggerRelError = 0.0045f;
        private const float StrictPolishSegmentTriggerRelError = 0.050f;
        private const float FinalSdfViolationToleranceMeters = 5.0e-4f;
        private const float FinalMidpointSdfViolationToleranceMeters = 1.0e-3f;
        private const float FinalDynamicSphereViolationToleranceMeters = 5.0e-4f;
        private const float FinalRepulsionMaxOverlapRatio = 0.45f;
        private const int MaxFinalCoexistencePasses = 4;

        private const float StrictDistanceToleranceRatio = 1.0e-6f;
        private const float StrictFabrikConvergeRelTolerance = 2.0e-5f;
        private const float StrictFinalLengthVerifyRelTolerance = 1.0e-4f;
        private const float StrictFinalSdfVerifyToleranceMeters = 1.0e-4f;
        private const float ParallelNormalToleranceSq = 1.0e-8f;
        private const int MaxFixedSubchainFabrikIterations = 32;
        private const int MaxRigidLiftReconcilePasses = 4;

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

        public void Execute()
        {
            if (SubstepCount <= 0 || Dt <= 0.0f || !math.isfinite(Dt) || RodCount <= 0 || SegmentsPerRod <= 0)
            {
                // no-op 早期 return: LastFinalViolationsBuffer[0] は更新・ゼロクリアせず直前値（未実行なら default）を保持する
                return;
            }

            PonytailStateBuffers buffers = AsBuffers();
            for (int k = 1; k <= SubstepCount; k++)
            {
                float prevTau = (float)(k - 1) / SubstepCount;
                float currTau = (float)k / SubstepCount;
                float substepTimeOffset = (k - 1) * Dt;
                ExecuteSingleSubstep(ref buffers, prevTau, currTau, substepTimeOffset, recordFinalViolations: k == SubstepCount);
            }
        }

        private void ExecuteSingleSubstep(ref PonytailStateBuffers buffers, float prevTau, float currTau, float substepTimeOffset, bool recordFinalViolations)
        {
            // Step 0: サブステップ進行度 tau in (0, 1] で境界条件を補間
            TieFrame prevTie = EvaluateTieFrame(prevTau);
            TieFrame currTie = EvaluateTieFrame(currTau);

            // Step 1: 前状態退避・ラグランジュ乗数＆累積接触履歴ゼロクリア・非アクティブ掴みピンのリセット
            PonytailStateBuffers.ClearLagrangeMultipliers(ref buffers);
            Stage2Constraints.PrepareGrabPinsForSubstep(ref buffers, in Stage2Input);

            for (int i = 0; i < TotalNodeCount; i++)
            {
                PrevPositions[i] = Positions[i];
            }

            for (int j = 0; j < TotalSegmentCount; j++)
            {
                PrevOrientations[j] = Orientations[j];
            }

            // Step 2: 外力（重力＋異方性二次空気抵抗＋局所風速）と角速度による予測更新
            AnisotropicDrag.PredictParticlesAndOrientations(
                ref buffers,
                in Profile,
                in Config,
                in WindField,
                Dt,
                substepTimeOffset);

            // Step 3: 根元固定端（第0粒子を補間済み TieFrame 上へ完全固定）
            for (int r = 0; r < RodCount; r++)
            {
                int rootNodeIdx = GetNodeIndex(r, 0);
                Positions[rootNodeIdx] = currTie.TransformPoint(RodRootOffsets[r]);
            }

            // Step 4: XPBD 制約射影ループ（Managed 版と厳密同一順序）
            // 臨界減衰比 zeta ~ beta * sqrt(k) を硬さスライダー全域で一定に保つため 1 / sqrt(StiffnessScale) で正規化
            int iterations = Config.ConstraintIterations;
            float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;
            float effectiveDampingBeta = (float)((double)Config.ConstraintDampingBeta / math.sqrt(math.max((double)HairProfile.MinStiffnessScale, (double)Profile.StiffnessScale)));

            for (int iter = 0; iter < iterations; iter++)
            {
                Stage2Constraints.ProjectGrabPins(ref buffers, in Stage2Input, Dt, currTau);
                RodRepulsionConstraints.Project(ref buffers, in Profile, in Config, Dt, repulsionRelaxation);

                for (int elasticSub = 0; elasticSub < ElasticSubIterationsPerConstraintIteration; elasticSub++)
                {
                    for (int r = 0; r < RodCount; r++)
                    {
                        CosseratRodConstraints.ProjectStretchShearRootToTip(ref buffers, r);
                        CosseratRodConstraints.SolveAxialStretchTridiagonal(ref buffers, r);
                        CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                            ref buffers,
                            r,
                            currTie.Rotation,
                            prevTie.Rotation,
                            Config.RootOrientationCompliance,
                            effectiveDampingBeta,
                            Dt);
                    }
                }

                Stage2Constraints.ProjectDynamicSpheres(ref buffers, in Stage2Input, prevTau, currTau);
                BodySdfCollision.Project(ref buffers, in BodySdfRigPair, in Config, prevTau, currTau);
            }

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            // 途中判定は各制約カテゴリで最初の閾値超過を発見した時点で打ち切る early-out 経路（FinalConstraintViolationFlags）を使用し、
            // 最終サブステップ終了時の LastFinalViolationsBuffer[0] 記録時のみ全要素最大値を MeasureFinalViolations で厳密計測する。
            bool hasBodySdf = BodySdfRigPair.PrimitiveCount > 0;
            bool hasDynamicSpheres = Stage2Input.DynamicSphereCount > 0;
            bool hasRodRepulsion = RodCount >= 2 && MaxCollisionRadius > 0.0f;

            FinalConstraintViolationFlags violationFlags = CheckFinalViolationsEarlyOut(
                ref buffers,
                hasBodySdf,
                hasDynamicSpheres,
                hasRodRepulsion,
                currTau);

            bool stalledNoMovement = false;

            for (int pass = 0; pass < MaxFinalCoexistencePasses && !violationFlags.AllSatisfied; pass++)
            {
                bool anyMoved = false;

                if (violationFlags.HasLengthViolation)
                {
                    for (int r = 0; r < RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            ApplyStrictDistancePolishTracked(
                                r,
                                prevTau,
                                currTau,
                                out StrictDistanceProjectionResult rodResult);
                            anyMoved |= rodResult.AnyMoved;
                        }
                    }
                }

                if ((anyMoved || violationFlags.HasRepulsionViolation) && hasRodRepulsion)
                {
                    float repRelax = violationFlags.HasRepulsionViolation ? 0.25f : 0.10f;
                    anyMoved |= ApplyRodRepulsionSplitImpulse(ref buffers, repRelax);
                }

                if ((anyMoved || violationFlags.HasDynamicSphereViolation) && hasDynamicSpheres)
                {
                    Stage2Constraints.ProjectDynamicSpheres(ref buffers, in Stage2Input, prevTau, currTau);
                    anyMoved = true;
                }

                if ((anyMoved || violationFlags.HasBodySdfViolation) && hasBodySdf)
                {
                    BodySdfCollision.Project(ref buffers, in BodySdfRigPair, in Config, prevTau, currTau);
                    anyMoved = true;
                }

                violationFlags = CheckFinalViolationsEarlyOut(
                    ref buffers,
                    hasBodySdf,
                    hasDynamicSpheres,
                    hasRodRepulsion,
                    currTau);

                if (violationFlags.AllSatisfied)
                {
                    break;
                }

                if (!anyMoved)
                {
                    stalledNoMovement = true;
                    break;
                }
            }

            // ループ上限後の最終ガード: すべての判定を実測残存違反（early-out 経路）で行い、最後の射影後に再検証する
            const int maxFinalGuardPasses = 2;
            for (int guardPass = 0; guardPass < maxFinalGuardPasses && !violationFlags.AllSatisfied && !stalledNoMovement; guardPass++)
            {
                bool guardMoved = false;

                if (violationFlags.HasLengthViolation)
                {
                    for (int r = 0; r < RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            ApplyStrictDistancePolishTracked(
                                r,
                                prevTau,
                                currTau,
                                out StrictDistanceProjectionResult rodResult);
                            guardMoved |= rodResult.AnyMoved;
                        }
                    }

                    violationFlags = CheckFinalViolationsEarlyOut(
                        ref buffers,
                        hasBodySdf,
                        hasDynamicSpheres,
                        hasRodRepulsion,
                        currTau);

                    if (violationFlags.AllSatisfied)
                    {
                        break;
                    }
                }

                bool postMoved = false;
                if (violationFlags.HasRepulsionViolation && hasRodRepulsion)
                {
                    postMoved |= ApplyRodRepulsionSplitImpulse(ref buffers, 0.25f);
                }

                if (violationFlags.HasDynamicSphereViolation && hasDynamicSpheres)
                {
                    Stage2Constraints.ProjectDynamicSpheres(ref buffers, in Stage2Input, prevTau, currTau);
                    postMoved = true;
                }

                if (violationFlags.HasBodySdfViolation && hasBodySdf)
                {
                    BodySdfCollision.Project(ref buffers, in BodySdfRigPair, in Config, prevTau, currTau);
                    postMoved = true;
                }

                if (postMoved)
                {
                    guardMoved = true;
                    violationFlags = CheckFinalViolationsEarlyOut(
                        ref buffers,
                        hasBodySdf,
                        hasDynamicSpheres,
                        hasRodRepulsion,
                        currTau);

                    if (violationFlags.HasLengthViolation)
                    {
                        for (int r = 0; r < RodCount; r++)
                        {
                            if (ExceedsRodLengthTolerance(r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                            {
                                ApplyStrictDistancePolishTracked(
                                    r,
                                    prevTau,
                                    currTau,
                                    out _);
                            }
                        }

                        violationFlags = CheckFinalViolationsEarlyOut(
                            ref buffers,
                            hasBodySdf,
                            hasDynamicSpheres,
                            hasRodRepulsion,
                            currTau);
                    }
                }

                if (violationFlags.AllSatisfied || !guardMoved)
                {
                    break;
                }
            }

            if (recordFinalViolations)
            {
                LastFinalViolationsBuffer[0] = MeasureFinalViolations(
                    ref buffers,
                    hasBodySdf,
                    hasDynamicSpheres,
                    hasRodRepulsion,
                    currTau);
            }

            // Step 5: 並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）
            float invDt = 1.0f / Dt;
            double invDtD = 1.0 / (double)Dt;
            for (int i = 0; i < TotalNodeCount; i++)
            {
                float3 vel = (float3)(((double3)Positions[i] - (double3)PrevPositions[i]) * invDtD);
                Velocities[i] = CosseratMath.ClampMagnitude(vel, Config.MaxLinearSpeed);
            }

            for (int j = 0; j < TotalSegmentCount; j++)
            {
                quaternion prevQ = PrevOrientations[j];
                quaternion alignedQ = CosseratMath.AlignHemisphere(prevQ, Orientations[j]);
                Orientations[j] = alignedQ;

                float3 omega = CosseratMath.ExtractWorldAngularVelocity(prevQ, alignedQ, invDt);
                AngularVelocities[j] = CosseratMath.ClampMagnitude(omega, Config.MaxAngularSpeed);
            }
        }

        private int GetNodeIndex(int rodIndex, int localNodeIndex)
        {
            return rodIndex * NodesPerRod + localNodeIndex;
        }

        private int GetSegmentIndex(int rodIndex, int localSegmentIndex)
        {
            return rodIndex * SegmentsPerRod + localSegmentIndex;
        }

        private TieFrame EvaluateTieFrame(float tau)
        {
            return new TieFramePair
            {
                PrevPosition = TiePrevPosition,
                CurrPosition = TieCurrPosition,
                PrevRotation = TiePrevRotation,
                CurrRotation = TieCurrRotation
            }.Evaluate(tau);
        }

        private FinalConstraintViolationFlags CheckFinalViolationsEarlyOut(
            ref PonytailStateBuffers buffers,
            bool hasBodySdf,
            bool hasDynamicSpheres,
            bool hasRodRepulsion,
            float currTau)
        {
            return new FinalConstraintViolationFlags
            {
                HasLengthViolation = HasLengthViolationEarlyOut(),
                HasBodySdfViolation = hasBodySdf && HasBodySdfViolationEarlyOut(currTau),
                HasDynamicSphereViolation = hasDynamicSpheres && HasDynamicSphereViolationEarlyOut(currTau),
                HasRepulsionViolation = hasRodRepulsion && RodRepulsionConstraints.HasExcessiveOverlap(ref buffers, FinalRepulsionMaxOverlapRatio, 2)
            };
        }

        private bool HasLengthViolationEarlyOut()
        {
            if (SegmentLength > 0.0f && math.isfinite(SegmentLength))
            {
                double segLenD = SegmentLength;
                double expectedTotalD = segLenD * SegmentsPerRod;
                for (int r = 0; r < RodCount; r++)
                {
                    double totalLenD = 0.0;
                    for (int j = 0; j < SegmentsPerRod; j++)
                    {
                        int idxA = GetNodeIndex(r, j);
                        int idxB = idxA + 1;
                        double dist = math.length((double3)Positions[idxB] - (double3)Positions[idxA]);
                        if (!math.isfinite(dist))
                        {
                            return true;
                        }

                        float segRelErrF = (float)(math.abs(dist - segLenD) / segLenD);
                        if (!math.isfinite(segRelErrF) || segRelErrF > StrictPolishSegmentTriggerRelError)
                        {
                            return true;
                        }

                        totalLenD += dist;
                    }

                    float totalRelErrF = (float)(math.abs(totalLenD - expectedTotalD) / expectedTotalD);
                    if (!math.isfinite(totalRelErrF) || totalRelErrF > StrictPolishRodTriggerRelError)
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        private bool HasBodySdfViolationEarlyOut(float currTau)
        {
            double clearanceD = math.max(0.0, (double)Config.BodySurfaceClearanceMeters);
            bool checkMidpoints = Config.EnableSegmentMidpointSdfProjection;

            for (int r = 0; r < RodCount; r++)
            {
                for (int i = 1; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    if (InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float contactMargin = (float)((double)CollisionRadii[nodeIdx] + clearanceD);
                    float d = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, Positions[nodeIdx]);
                    if (!math.isfinite(d))
                    {
                        return true;
                    }

                    float pen = contactMargin - d;
                    if (!math.isfinite(pen) || pen > FinalSdfViolationToleranceMeters)
                    {
                        return true;
                    }
                }

                if (checkMidpoints)
                {
                    for (int i = 0; i < SegmentsPerRod; i++)
                    {
                        int idxA = GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        if ((double)InvMasses[idxA] + (double)InvMasses[idxB] <= 0.0)
                        {
                            continue;
                        }

                        float3 mid = (float3)(0.5 * ((double3)Positions[idxA] + (double3)Positions[idxB]));
                        float midMargin = (float)(0.5 * ((double)CollisionRadii[idxA] + (double)CollisionRadii[idxB]) + clearanceD);
                        float dMid = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, mid);
                        if (!math.isfinite(dMid))
                        {
                            return true;
                        }

                        float penMid = midMargin - dMid;
                        if (!math.isfinite(penMid) || penMid > FinalMidpointSdfViolationToleranceMeters)
                        {
                            return true;
                        }
                    }
                }
            }

            return false;
        }

        private bool HasDynamicSphereViolationEarlyOut(float currTau)
        {
            const double degenerateSegLenSqD = 1.0e-12;
            int count = math.clamp(Stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = Stage2Input.GetDynamicSphereOrDefault(s);
                if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                double3 centerD = (double3)sphere.EvaluateCenter(currTau);
                if (!math.all(math.isfinite(centerD)))
                {
                    continue;
                }

                double sphereRadiusD = sphere.Radius;
                for (int r = 0; r < RodCount; r++)
                {
                    for (int i = 1; i < NodesPerRod; i++)
                    {
                        int idx = GetNodeIndex(r, i);
                        if (InvMasses[idx] <= 0.0f)
                        {
                            continue;
                        }

                        double minDist = sphereRadiusD + (double)CollisionRadii[idx];
                        double dist = math.length((double3)Positions[idx] - centerD);
                        if (!math.isfinite(dist))
                        {
                            return true;
                        }

                        float pen = (float)(minDist - dist);
                        if (!math.isfinite(pen) || pen > FinalDynamicSphereViolationToleranceMeters)
                        {
                            return true;
                        }
                    }

                    for (int i = 0; i < SegmentsPerRod; i++)
                    {
                        int idxA = GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        double wA = InvMasses[idxA];
                        double wB = InvMasses[idxB];
                        if (wA + wB <= 0.0)
                        {
                            continue;
                        }

                        double3 xA = (double3)Positions[idxA];
                        double3 xB = (double3)Positions[idxB];
                        double3 seg = xB - xA;
                        double segLenSq = math.lengthsq(seg);
                        double t = segLenSq > degenerateSegLenSqD
                            ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                            : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                        double b0 = 1.0 - t;
                        double3 closest = b0 * xA + t * xB;
                        double segRadius = b0 * (double)CollisionRadii[idxA] + t * (double)CollisionRadii[idxB];
                        double minDist = sphereRadiusD + segRadius;
                        double dist = math.length(closest - centerD);
                        if (!math.isfinite(dist))
                        {
                            return true;
                        }

                        float pen = (float)(minDist - dist);
                        if (!math.isfinite(pen) || pen > FinalDynamicSphereViolationToleranceMeters)
                        {
                            return true;
                        }
                    }
                }
            }

            return false;
        }

        private FinalConstraintViolationsNative MeasureFinalViolations(
            ref PonytailStateBuffers buffers,
            bool hasBodySdf,
            bool hasDynamicSpheres,
            bool hasRodRepulsion,
            float currTau)
        {
            FinalConstraintViolationsNative v = default;

            // 1. 長さ違反量（全ロッド・全セグメントを無条件実測）
            if (SegmentLength > 0.0f && math.isfinite(SegmentLength))
            {
                double segLenD = SegmentLength;
                double expectedTotalD = segLenD * SegmentsPerRod;
                double maxSegRelErrD = 0.0;
                double maxTotalRelErrD = 0.0;
                for (int r = 0; r < RodCount; r++)
                {
                    double totalLenD = 0.0;
                    bool rodFinite = true;
                    for (int j = 0; j < SegmentsPerRod; j++)
                    {
                        int idxA = GetNodeIndex(r, j);
                        int idxB = idxA + 1;
                        double dist = math.length((double3)Positions[idxB] - (double3)Positions[idxA]);
                        if (!math.isfinite(dist))
                        {
                            maxSegRelErrD = double.PositiveInfinity;
                            maxTotalRelErrD = double.PositiveInfinity;
                            rodFinite = false;
                            break;
                        }

                        double segRelErr = math.abs(dist - segLenD) / segLenD;
                        maxSegRelErrD = math.max(maxSegRelErrD, segRelErr);
                        totalLenD += dist;
                    }

                    if (rodFinite)
                    {
                        double totalRelErr = math.abs(totalLenD - expectedTotalD) / expectedTotalD;
                        maxTotalRelErrD = math.max(maxTotalRelErrD, totalRelErr);
                    }
                }

                v.MaxSegmentLengthRelError = (float)maxSegRelErrD;
                v.MaxRodTotalLengthRelError = (float)maxTotalRelErrD;
                bool hasLengthViolation =
                    !math.isfinite(v.MaxRodTotalLengthRelError) ||
                    !math.isfinite(v.MaxSegmentLengthRelError) ||
                    v.MaxRodTotalLengthRelError > StrictPolishRodTriggerRelError ||
                    v.MaxSegmentLengthRelError > StrictPolishSegmentTriggerRelError;
                v.HasLengthViolation = hasLengthViolation ? (byte)1 : (byte)0;
            }

            // 2. ボディ SDF 貫通量（節点は midpoint 設定や pass 番号に依存せず無条件実測）
            if (hasBodySdf)
            {
                double clearanceD = math.max(0.0, (double)Config.BodySurfaceClearanceMeters);
                bool checkMidpoints = Config.EnableSegmentMidpointSdfProjection;

                for (int r = 0; r < RodCount; r++)
                {
                    for (int i = 1; i < NodesPerRod; i++)
                    {
                        int nodeIdx = GetNodeIndex(r, i);
                        if (InvMasses[nodeIdx] <= 0.0f)
                        {
                            continue;
                        }

                        float contactMargin = (float)((double)CollisionRadii[nodeIdx] + clearanceD);
                        float d = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, Positions[nodeIdx]);
                        if (!math.isfinite(d))
                        {
                            v.MaxBodySdfNodePenetration = float.PositiveInfinity;
                            continue;
                        }

                        v.MaxBodySdfNodePenetration = math.max(v.MaxBodySdfNodePenetration, contactMargin - d);
                    }

                    if (checkMidpoints)
                    {
                        for (int i = 0; i < SegmentsPerRod; i++)
                        {
                            int idxA = GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            if ((double)InvMasses[idxA] + (double)InvMasses[idxB] <= 0.0)
                            {
                                continue;
                            }

                            float3 mid = (float3)(0.5 * ((double3)Positions[idxA] + (double3)Positions[idxB]));
                            float midMargin = (float)(0.5 * ((double)CollisionRadii[idxA] + (double)CollisionRadii[idxB]) + clearanceD);
                            float dMid = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, mid);
                            if (!math.isfinite(dMid))
                            {
                                v.MaxBodySdfMidpointPenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxBodySdfMidpointPenetration = math.max(v.MaxBodySdfMidpointPenetration, midMargin - dMid);
                        }
                    }
                }

                bool hasBodySdfViolation =
                    !math.isfinite(v.MaxBodySdfNodePenetration) ||
                    v.MaxBodySdfNodePenetration > FinalSdfViolationToleranceMeters ||
                    (checkMidpoints && (
                        !math.isfinite(v.MaxBodySdfMidpointPenetration) ||
                        v.MaxBodySdfMidpointPenetration > FinalMidpointSdfViolationToleranceMeters));
                v.HasBodySdfViolation = hasBodySdfViolation ? (byte)1 : (byte)0;
            }

            // 3. 動的インタラクション球貫通量（自由節点＋可動線分最近点）
            if (hasDynamicSpheres)
            {
                const double degenerateSegLenSqD = 1.0e-12;
                int count = math.clamp(Stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
                for (int s = 0; s < count; s++)
                {
                    DynamicSphereInput sphere = Stage2Input.GetDynamicSphereOrDefault(s);
                    if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                    {
                        continue;
                    }

                    double3 centerD = (double3)sphere.EvaluateCenter(currTau);
                    if (!math.all(math.isfinite(centerD)))
                    {
                        continue;
                    }

                    double sphereRadiusD = sphere.Radius;
                    for (int r = 0; r < RodCount; r++)
                    {
                        for (int i = 1; i < NodesPerRod; i++)
                        {
                            int idx = GetNodeIndex(r, i);
                            if (InvMasses[idx] <= 0.0f)
                            {
                                continue;
                            }

                            double minDist = sphereRadiusD + (double)CollisionRadii[idx];
                            double dist = math.length((double3)Positions[idx] - centerD);
                            if (!math.isfinite(dist))
                            {
                                v.MaxDynamicSpherePenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxDynamicSpherePenetration = math.max(v.MaxDynamicSpherePenetration, (float)(minDist - dist));
                        }

                        for (int i = 0; i < SegmentsPerRod; i++)
                        {
                            int idxA = GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            double wA = InvMasses[idxA];
                            double wB = InvMasses[idxB];
                            if (wA + wB <= 0.0)
                            {
                                continue;
                            }

                            double3 xA = (double3)Positions[idxA];
                            double3 xB = (double3)Positions[idxB];
                            double3 seg = xB - xA;
                            double segLenSq = math.lengthsq(seg);
                            double t = segLenSq > degenerateSegLenSqD
                                ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                                : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                            double b0 = 1.0 - t;
                            double3 closest = b0 * xA + t * xB;
                            double segRadius = b0 * (double)CollisionRadii[idxA] + t * (double)CollisionRadii[idxB];
                            double minDist = sphereRadiusD + segRadius;
                            double dist = math.length(closest - centerD);
                            if (!math.isfinite(dist))
                            {
                                v.MaxDynamicSpherePenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxDynamicSpherePenetration = math.max(v.MaxDynamicSpherePenetration, (float)(minDist - dist));
                        }
                    }
                }

                bool hasDynamicSphereViolation =
                    !math.isfinite(v.MaxDynamicSpherePenetration) ||
                    v.MaxDynamicSpherePenetration > FinalDynamicSphereViolationToleranceMeters;
                v.HasDynamicSphereViolation = hasDynamicSphereViolation ? (byte)1 : (byte)0;
            }

            // 4. ロッド間反発重なり率（body/dynamic の有無や pass 番号に依存せず無条件実測）
            if (hasRodRepulsion)
            {
                v.MaxRepulsionOverlapRatio = RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(ref buffers, 2);
                bool hasRepulsionViolation =
                    !math.isfinite(v.MaxRepulsionOverlapRatio) ||
                    v.MaxRepulsionOverlapRatio > FinalRepulsionMaxOverlapRatio;
                v.HasRepulsionViolation = hasRepulsionViolation ? (byte)1 : (byte)0;
            }

            return v;
        }

        private bool ApplyStrictDistancePolishTracked(
            int rodIndex,
            float prevTau,
            float currTau,
            out StrictDistanceProjectionResult rodResult)
        {
            int baseNode = GetNodeIndex(rodIndex, 0);
            for (int local = 0; local < NodesPerRod; local++)
            {
                int idx = baseNode + local;
                Step45SplitImpulseBeforePositions[idx] = Positions[idx];
            }

            bool moved = ProjectDistanceStrictRootToTip(rodIndex, prevTau, currTau, out rodResult);

            if (moved)
            {
                for (int local = 0; local < NodesPerRod; local++)
                {
                    int idx = baseNode + local;
                    if (InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = Positions[idx] - Step45SplitImpulseBeforePositions[idx];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        PrevPositions[idx] += delta;
                        StrictDistancePositionDeltas[idx] += delta;
                    }
                }
            }

            return moved;
        }

        private bool ApplyRodRepulsionSplitImpulse(ref PonytailStateBuffers buffers, float relaxation)
        {
            for (int i = 0; i < TotalNodeCount; i++)
            {
                Step45SplitImpulseBeforePositions[i] = Positions[i];
            }

            bool moved = RodRepulsionConstraints.Project(ref buffers, in Profile, in Config, Dt, relaxation);
            if (moved)
            {
                for (int i = 0; i < TotalNodeCount; i++)
                {
                    if (InvMasses[i] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = Positions[i] - Step45SplitImpulseBeforePositions[i];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        PrevPositions[i] += delta;
                    }
                }
            }

            return moved;
        }

        private bool ExceedsRodLengthTolerance(int rodIndex, float maxTotalRelError, float maxSegmentRelError)
        {
            if (SegmentLength <= 0.0f || !math.isfinite(SegmentLength))
            {
                return false;
            }

            double segLenD = SegmentLength;
            double segTol = segLenD * (double)maxSegmentRelError;
            double totalLen = 0.0;
            for (int j = 0; j < SegmentsPerRod; j++)
            {
                int idxA = GetNodeIndex(rodIndex, j);
                int idxB = idxA + 1;
                double dist = math.length((double3)Positions[idxB] - (double3)Positions[idxA]);
                if (!math.isfinite(dist) || math.abs(dist - segLenD) > segTol)
                {
                    return true;
                }

                totalLen += dist;
            }

            double expectedTotal = segLenD * SegmentsPerRod;
            return math.abs(totalLen - expectedTotal) > expectedTotal * (double)maxTotalRelError;
        }

        private bool ProjectDistanceStrictRootToTip(
            int rodIndex,
            float prevTau,
            float currTau,
            out StrictDistanceProjectionResult result)
        {
            result = default;
            if (SegmentLength <= 0.0f || !math.isfinite(SegmentLength))
            {
                result.LengthSatisfied = true;
                result.SdfSatisfied = true;
                return false;
            }

            bool hasSdf = BodySdfRigPair.PrimitiveCount > 0;
            float clearance = math.max(0.0f, Config.BodySurfaceClearanceMeters);
            float tol = StrictDistanceToleranceRatio * SegmentLength;
            bool anyMoved = false;

            int firstFixed = FindNextFixedNode(rodIndex, 0);

            if (firstFixed < 0)
            {
                bool anyAnchorShifted = false;
                for (int j = 0; j < SegmentsPerRod; j++)
                {
                    int nodeA = GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(Orientations[segIdx]);
                    float contactMargin = CollisionRadii[nodeB] + clearance;

                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeA],
                            Positions[nodeB],
                            fallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out float3 rigidLift))
                    {
                        if (math.lengthsq(rigidLift) > 0.0f)
                        {
                            Positions[nodeA] = Positions[nodeA] + rigidLift;
                            Positions[nodeB] = xBNew + rigidLift;
                            anyAnchorShifted = true;
                        }
                        else
                        {
                            Positions[nodeB] = xBNew;
                        }

                        anyMoved = true;
                    }
                }

                if (anyAnchorShifted)
                {
                    ReconcileFreeSubchainAfterRigidLift(
                        rodIndex,
                        0,
                        SegmentsPerRod,
                        false,
                        tol,
                        hasSdf,
                        prevTau,
                        currTau,
                        clearance,
                        ref anyMoved);
                }
            }
            else
            {
                if (firstFixed > 0)
                {
                    bool headAnchorShifted = false;
                    for (int j = firstFixed - 1; j >= 0; j--)
                    {
                        int nodeA = GetNodeIndex(rodIndex, j);
                        int nodeB = nodeA + 1;
                        int segIdx = GetSegmentIndex(rodIndex, j);
                        float3 fallbackDir = -CosseratMath.Director3(Orientations[segIdx]);
                        float contactMargin = CollisionRadii[nodeA] + clearance;
                        bool canShiftB = j < firstFixed - 1;

                        if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                                Positions[nodeB],
                                Positions[nodeA],
                                fallbackDir,
                                SegmentLength,
                                tol,
                                hasSdf,
                                BodySdfRigPair,
                                prevTau,
                                currTau,
                                contactMargin,
                                out float3 xANew,
                                out float3 rigidLift))
                        {
                            if (canShiftB && math.lengthsq(rigidLift) > 0.0f)
                            {
                                Positions[nodeB] = Positions[nodeB] + rigidLift;
                                Positions[nodeA] = xANew + rigidLift;
                                headAnchorShifted = true;
                            }
                            else
                            {
                                Positions[nodeA] = xANew;
                            }

                            anyMoved = true;
                        }
                    }

                    if (headAnchorShifted)
                    {
                        for (int j = firstFixed - 1; j >= 0; j--)
                        {
                            int nodeA = GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            int segIdx = GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = -CosseratMath.Director3(Orientations[segIdx]);
                            float contactMargin = CollisionRadii[nodeA] + clearance;

                            if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                                    Positions[nodeB],
                                    Positions[nodeA],
                                    fallbackDir,
                                    SegmentLength,
                                    tol,
                                    hasSdf,
                                    BodySdfRigPair,
                                    prevTau,
                                    currTau,
                                    contactMargin,
                                    out float3 xANew,
                                    out _))
                            {
                                Positions[nodeA] = xANew;
                                anyMoved = true;
                            }
                        }
                    }
                }

                int segStart = firstFixed;
                while (segStart < SegmentsPerRod)
                {
                    int nextFixed = FindNextFixedNode(rodIndex, segStart + 1);
                    if (nextFixed < 0)
                    {
                        bool tailAnchorShifted = false;
                        for (int j = segStart; j < SegmentsPerRod; j++)
                        {
                            int nodeA = GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            float wA = InvMasses[nodeA];
                            int segIdx = GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = CosseratMath.Director3(Orientations[segIdx]);
                            float contactMargin = CollisionRadii[nodeB] + clearance;

                            if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                                    Positions[nodeA],
                                    Positions[nodeB],
                                    fallbackDir,
                                    SegmentLength,
                                    tol,
                                    hasSdf,
                                    BodySdfRigPair,
                                    prevTau,
                                    currTau,
                                    contactMargin,
                                    out float3 xBNew,
                                    out float3 rigidLift))
                            {
                                if (wA > 0.0f && math.lengthsq(rigidLift) > 0.0f)
                                {
                                    Positions[nodeA] = Positions[nodeA] + rigidLift;
                                    Positions[nodeB] = xBNew + rigidLift;
                                    tailAnchorShifted = true;
                                }
                                else
                                {
                                    Positions[nodeB] = xBNew;
                                }

                                anyMoved = true;
                            }
                        }

                        if (tailAnchorShifted)
                        {
                            ReconcileFreeSubchainAfterRigidLift(
                                rodIndex,
                                segStart,
                                SegmentsPerRod,
                                true,
                                tol,
                                hasSdf,
                                prevTau,
                                currTau,
                                clearance,
                                ref anyMoved);
                        }

                        break;
                    }

                    int span = nextFixed - segStart;
                    if (span >= 2)
                    {
                        SolveTwoEndFixedSubchain(
                            rodIndex,
                            segStart,
                            nextFixed,
                            tol,
                            hasSdf,
                            prevTau,
                            currTau,
                            clearance,
                            ref anyMoved);
                    }

                    segStart = nextFixed;
                }
            }

            double maxSegRelErrD = 0.0;
            double totalLenD = 0.0;
            double segLenD = SegmentLength;
            bool finiteLen = true;
            for (int j = 0; j < SegmentsPerRod; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double dist = math.length((double3)Positions[nodeB] - (double3)Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    finiteLen = false;
                    maxSegRelErrD = double.PositiveInfinity;
                    break;
                }

                double segRelErr = math.abs(dist - segLenD) / segLenD;
                maxSegRelErrD = math.max(maxSegRelErrD, segRelErr);
                totalLenD += dist;
            }

            double expectedTotalD = segLenD * SegmentsPerRod;
            double totalRelErrD = finiteLen && expectedTotalD > 0.0
                ? math.abs(totalLenD - expectedTotalD) / expectedTotalD
                : double.PositiveInfinity;
            float maxSegRelErr = (float)maxSegRelErrD;
            float totalRelErr = (float)totalRelErrD;

            float maxSdfPen = 0.0f;
            if (hasSdf)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(rodIndex, i);
                    if (InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float contactMargin = CollisionRadii[nodeIdx] + clearance;
                    float d = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, Positions[nodeIdx]);
                    if (!math.isfinite(d))
                    {
                        maxSdfPen = float.PositiveInfinity;
                        break;
                    }

                    float pen = contactMargin - d;
                    if (pen > maxSdfPen)
                    {
                        maxSdfPen = pen;
                    }
                }
            }

            result = new StrictDistanceProjectionResult
            {
                AnyMoved = anyMoved,
                MaxSegmentRelError = maxSegRelErr,
                TotalLengthRelError = totalRelErr,
                MaxResidualSdfPenetration = maxSdfPen,
                LengthSatisfied = math.isfinite(maxSegRelErr) &&
                    math.isfinite(totalRelErr) &&
                    maxSegRelErr <= StrictFinalLengthVerifyRelTolerance &&
                    totalRelErr <= StrictFinalLengthVerifyRelTolerance,
                SdfSatisfied = !hasSdf ||
                    (math.isfinite(maxSdfPen) && maxSdfPen <= StrictFinalSdfVerifyToleranceMeters)
            };

            return anyMoved;
        }

        private int FindNextFixedNode(int rodIndex, int startLocalNode)
        {
            for (int i = startLocalNode; i < NodesPerRod; i++)
            {
                if (InvMasses[GetNodeIndex(rodIndex, i)] <= 0.0f)
                {
                    return i;
                }
            }

            return -1;
        }

        private void ReconcileFreeSubchainAfterRigidLift(
            int rodIndex,
            int startLocalNode,
            int endLocalNode,
            bool anchorAtStartFixed,
            float tol,
            bool hasSdf,
            float prevTau,
            float currTau,
            float clearance,
            ref bool anyMoved)
        {
            int tipToRootStop = anchorAtStartFixed ? (startLocalNode + 1) : startLocalNode;
            int firstMovableNode = anchorAtStartFixed ? (startLocalNode + 1) : startLocalNode;
            float convergeSegTol = StrictFabrikConvergeRelTolerance * SegmentLength;

            for (int pass = 0; pass < MaxRigidLiftReconcilePasses; pass++)
            {
                for (int j = endLocalNode - 1; j >= tipToRootStop; j--)
                {
                    int nodeA = GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(Orientations[segIdx]);
                    float contactMargin = CollisionRadii[nodeA] + clearance;

                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeB],
                            Positions[nodeA],
                            fallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        Positions[nodeA] = xANew;
                        anyMoved = true;
                    }
                }

                for (int j = startLocalNode; j < endLocalNode; j++)
                {
                    int nodeA = GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(Orientations[segIdx]);
                    float contactMargin = CollisionRadii[nodeB] + clearance;

                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeA],
                            Positions[nodeB],
                            fallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        Positions[nodeB] = xBNew;
                        anyMoved = true;
                    }
                }

                float maxSegErr = MeasureSubchainMaxSegmentError(rodIndex, startLocalNode, endLocalNode);
                float maxSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(rodIndex, firstMovableNode, endLocalNode, currTau, clearance)
                    : 0.0f;

                if (maxSegErr <= convergeSegTol && (!hasSdf || maxSdfPen <= StrictFinalSdfVerifyToleranceMeters))
                {
                    break;
                }
            }
        }

        private void SolveTwoEndFixedSubchain(
            int rodIndex,
            int startLocal,
            int endLocal,
            float tol,
            bool hasSdf,
            float prevTau,
            float currTau,
            float clearance,
            ref bool anyMoved)
        {
            int span = endLocal - startLocal;
            float convergeSegTol = StrictFabrikConvergeRelTolerance * SegmentLength;

            if (span == 2)
            {
                int nodeA = GetNodeIndex(rodIndex, startLocal);
                int nodeM = nodeA + 1;
                int nodeB = nodeM + 1;
                int segIdx = GetSegmentIndex(rodIndex, startLocal);
                float3 fallbackDir = CosseratMath.Director3(Orientations[segIdx]);
                float contactMargin = CollisionRadii[nodeM] + clearance;

                if (CosseratRodConstraints.ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                        Positions[nodeA],
                        Positions[nodeB],
                        Positions[nodeM],
                        fallbackDir,
                        SegmentLength,
                        tol,
                        hasSdf,
                        BodySdfRigPair,
                        prevTau,
                        currTau,
                        contactMargin,
                        out float3 midNew))
                {
                    Positions[nodeM] = midNew;
                    anyMoved = true;
                }

                return;
            }

            int startNodeIdx = GetNodeIndex(rodIndex, startLocal);
            int endNodeIdx = GetNodeIndex(rodIndex, endLocal);

            for (int fabrikIter = 0; fabrikIter < MaxFixedSubchainFabrikIterations; fabrikIter++)
            {
                bool iterMoved = false;

                if (fabrikIter > 0)
                {
                    double3 startPos = (double3)Positions[startNodeIdx];
                    double3 endPos = (double3)Positions[endNodeIdx];
                    double3 ab = endPos - startPos;
                    double distAB = math.length(ab);
                    if (distAB < (double)span * (double)SegmentLength - (double)tol)
                    {
                        double3 axis = distAB > 1.0e-6 ? ab / distAB : new double3(0.0, 0.0, 1.0);
                        double maxPerp = 0.0;
                        for (int i = startLocal + 1; i < endLocal; i++)
                        {
                            double3 rel = (double3)Positions[GetNodeIndex(rodIndex, i)] - startPos;
                            double3 perp = rel - math.dot(rel, axis) * axis;
                            maxPerp = math.max(maxPerp, math.length(perp));
                        }

                        if (maxPerp < 1.0e-4 * (double)SegmentLength)
                        {
                            int midLocal = startLocal + (span / 2);
                            int midIdx = GetNodeIndex(rodIndex, midLocal);
                            double3 nudgeRef = new double3(0.0, 1.0, 0.0);
                            if (hasSdf)
                            {
                                SdfSample sample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, Positions[midIdx]);
                                double3 sn = (double3)sample.Normal;
                                if (math.all(math.isfinite(sn)) && math.lengthsq(sn) > 0.25)
                                {
                                    nudgeRef = sn;
                                }
                            }

                            double3 nudgeDir = nudgeRef - math.dot(nudgeRef, axis) * axis;
                            if (math.lengthsq(nudgeDir) <= (double)ParallelNormalToleranceSq)
                            {
                                double3 altRef = math.abs(axis.y) < 0.9
                                    ? new double3(0.0, 1.0, 0.0)
                                    : new double3(1.0, 0.0, 0.0);
                                nudgeDir = math.cross(axis, altRef);
                            }

                            nudgeDir = CosseratMath.NormalizeVec3D(nudgeDir, new double3(0.0, 1.0, 0.0));
                            Positions[midIdx] = (float3)((double3)Positions[midIdx] + nudgeDir * (0.05 * (double)SegmentLength));
                            iterMoved = true;
                            anyMoved = true;
                        }
                    }
                }

                for (int j = endLocal - 1; j >= startLocal + 1; j--)
                {
                    int nodeA = GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(Orientations[segIdx]);
                    float contactMargin = CollisionRadii[nodeA] + clearance;

                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeB],
                            Positions[nodeA],
                            fallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        Positions[nodeA] = xANew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                for (int j = startLocal; j <= endLocal - 3; j++)
                {
                    int nodeA = GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(Orientations[segIdx]);
                    float contactMargin = CollisionRadii[nodeB] + clearance;

                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeA],
                            Positions[nodeB],
                            fallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        Positions[nodeB] = xBNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                int nodeC = GetNodeIndex(rodIndex, endLocal - 2);
                int nodeM = nodeC + 1;
                int nodeBEnd = nodeM + 1;
                int segCloseIdx = GetSegmentIndex(rodIndex, endLocal - 2);
                float3 closeFallbackDir = CosseratMath.Director3(Orientations[segCloseIdx]);
                float contactMarginM = CollisionRadii[nodeM] + clearance;
                double dCB = math.length((double3)Positions[nodeBEnd] - (double3)Positions[nodeC]);

                if (dCB <= 2.0 * (double)SegmentLength + (double)tol)
                {
                    if (CosseratRodConstraints.ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                            Positions[nodeC],
                            Positions[nodeBEnd],
                            Positions[nodeM],
                            closeFallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMarginM,
                            out float3 mNew))
                    {
                        Positions[nodeM] = mNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }
                else
                {
                    if (CosseratRodConstraints.ProjectEndpointOntoSphereWithSdfGuard(
                            Positions[nodeC],
                            Positions[nodeM],
                            closeFallbackDir,
                            SegmentLength,
                            tol,
                            hasSdf,
                            BodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMarginM,
                            out float3 xMNew,
                            out _))
                    {
                        Positions[nodeM] = xMNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                float maxSubSegErr = MeasureSubchainMaxSegmentError(rodIndex, startLocal, endLocal);
                float maxSubSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(rodIndex, startLocal + 1, endLocal - 1, currTau, clearance)
                    : 0.0f;

                if (maxSubSegErr <= convergeSegTol && (!hasSdf || maxSubSdfPen <= StrictFinalSdfVerifyToleranceMeters))
                {
                    break;
                }

                if (!iterMoved)
                {
                    break;
                }
            }
        }

        private float MeasureSubchainMaxSegmentError(int rodIndex, int startLocalNode, int endLocalNode)
        {
            double maxErr = 0.0;
            double segLenD = SegmentLength;
            for (int j = startLocalNode; j < endLocalNode; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double dist = math.length((double3)Positions[nodeB] - (double3)Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    return float.PositiveInfinity;
                }

                maxErr = math.max(maxErr, math.abs(dist - segLenD));
            }

            return (float)maxErr;
        }

        private float MeasureSubchainMaxMovableSdfPenetration(
            int rodIndex,
            int firstLocalNode,
            int lastLocalNode,
            float currTau,
            float clearance)
        {
            float maxPen = 0.0f;
            for (int i = firstLocalNode; i <= lastLocalNode; i++)
            {
                int nodeIdx = GetNodeIndex(rodIndex, i);
                if (InvMasses[nodeIdx] <= 0.0f)
                {
                    continue;
                }

                float contactMargin = CollisionRadii[nodeIdx] + clearance;
                float d = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, Positions[nodeIdx]);
                if (!math.isfinite(d))
                {
                    return float.PositiveInfinity;
                }

                maxPen = math.max(maxPen, contactMargin - d);
            }

            return maxPen;
        }
    }
}
