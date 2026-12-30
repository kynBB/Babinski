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
        // 基本数値定数
        private const float DenomEpsilon = 1.0e-20f;
        private const float MinCellSize = 0.01f;
        private const float DistanceEpsilon = 1.0e-7f;
        private const float TangentialEpsilon = 1.0e-9f;
        private const float DegenerateSegLenSq = 1.0e-12f;
        private const float MaxSinglePinnedLeverRatio = 4.0f;
        private const int HashMask = PonytailState.SpatialHashBucketCount - 1;

        // PR #57 Step 4 弾性サブ反復・三重対角直接法定数
        private const int ElasticSubIterationsPerConstraintIteration = 6;
        private const double DoublePivotAbsFloor = 1.0e-24;
        private const double DoublePivotRelFloor = 1.0e-12;
        private const double MinSafeDt = 1.0e-6;
        private const float DistanceDegenerateSq = 1.0e-12f;

        // PR #51 Body SDF 接触面別摩擦スロット定数
        private const float SurfaceStickyToleranceMeters = 2.0e-4f;
        private const float SameContactPlaneCosThreshold = 0.95f;
        private const float ReleaseEpsilonSq = 1.0e-18f;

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
            PrepareGrabPinsForSubstep();

            for (int i = 0; i < TotalNodeCount; i++)
            {
                PrevPositions[i] = Positions[i];
            }

            for (int j = 0; j < TotalSegmentCount; j++)
            {
                PrevOrientations[j] = Orientations[j];
            }

            // Step 2: 外力（重力＋異方性二次空気抵抗＋局所風速）と角速度による予測更新
            PredictParticlesAndOrientations(substepTimeOffset);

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
                ProjectGrabPins(currTau);
                ProjectRodRepulsion(repulsionRelaxation);

                for (int elasticSub = 0; elasticSub < ElasticSubIterationsPerConstraintIteration; elasticSub++)
                {
                    for (int r = 0; r < RodCount; r++)
                    {
                        ProjectStretchShearRootToTip(r);
                        SolveAxialStretchTridiagonal(r);
                        SolveBendTwistAndRootTridiagonal(
                            r,
                            currTie.Rotation,
                            prevTie.Rotation,
                            Config.RootOrientationCompliance,
                            effectiveDampingBeta);
                    }
                }

                ProjectDynamicSpheres(prevTau, currTau);
                ProjectBodySdf(prevTau, currTau);
            }

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            // 途中判定は各制約カテゴリで最初の閾値超過を発見した時点で打ち切る early-out 経路（FinalConstraintViolationFlags）を使用し、
            // 最終サブステップ終了時の LastFinalViolationsBuffer[0] 記録時のみ全要素最大値を MeasureFinalViolations で厳密計測する。
            bool hasBodySdf = BodySdfRigPair.PrimitiveCount > 0;
            bool hasDynamicSpheres = Stage2Input.DynamicSphereCount > 0;
            bool hasRodRepulsion = RodCount >= 2 && MaxCollisionRadius > 0.0f;

            FinalConstraintViolationFlags violationFlags = CheckFinalViolationsEarlyOut(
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
                    anyMoved |= ApplyRodRepulsionSplitImpulse(repRelax);
                }

                if ((anyMoved || violationFlags.HasDynamicSphereViolation) && hasDynamicSpheres)
                {
                    ProjectDynamicSpheres(prevTau, currTau);
                    anyMoved = true;
                }

                if ((anyMoved || violationFlags.HasBodySdfViolation) && hasBodySdf)
                {
                    ProjectBodySdf(prevTau, currTau);
                    anyMoved = true;
                }

                violationFlags = CheckFinalViolationsEarlyOut(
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
                    postMoved |= ApplyRodRepulsionSplitImpulse(0.25f);
                }

                if (violationFlags.HasDynamicSphereViolation && hasDynamicSpheres)
                {
                    ProjectDynamicSpheres(prevTau, currTau);
                    postMoved = true;
                }

                if (violationFlags.HasBodySdfViolation && hasBodySdf)
                {
                    ProjectBodySdf(prevTau, currTau);
                    postMoved = true;
                }

                if (postMoved)
                {
                    guardMoved = true;
                    violationFlags = CheckFinalViolationsEarlyOut(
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

        private void PrepareGrabPinsForSubstep()
        {
            int count = math.clamp(Stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);

            for (int p = 0; p < Stage2Input.MaxGrabPins; p++)
            {
                LambdaGrabPin[p] = 0.0f;

                bool active = p < count && Stage2Input.GetGrabPinOrDefault(p).Active;
                if (!active)
                {
                    GrabPinSlipped[p] = 0;
                    GrabPinTensionsNewtons[p] = 0.0f;
                }
                else if (GrabPinSlipped[p] == 0)
                {
                    GrabPinTensionsNewtons[p] = 0.0f;
                }
            }
        }

        private double3 ComputePrevNodeTangentDouble(int rodIndex, int localNodeIndex)
        {
            int nodeIdx = GetNodeIndex(rodIndex, localNodeIndex);

            double3 rawTangent;
            if (localNodeIndex <= 0)
            {
                rawTangent = (double3)PrevPositions[nodeIdx + 1] - (double3)PrevPositions[nodeIdx];
            }
            else if (localNodeIndex >= SegmentsPerRod)
            {
                rawTangent = (double3)PrevPositions[nodeIdx] - (double3)PrevPositions[nodeIdx - 1];
            }
            else
            {
                rawTangent = (double3)PrevPositions[nodeIdx + 1] - (double3)PrevPositions[nodeIdx - 1];
            }

            int fallbackSeg = math.clamp(localNodeIndex - 1, 0, SegmentsPerRod - 1);
            double3 fallbackDir = CosseratMath.Director3Double(PrevOrientations[GetSegmentIndex(rodIndex, fallbackSeg)]);
            double lenSq = math.dot(rawTangent, rawTangent);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return fallbackDir;
            }

            return rawTangent / math.sqrt(lenSq);
        }

        private void PredictParticlesAndOrientations(float substepTimeOffset)
        {
            double dragScale = math.max(0.0, (double)Profile.EffectiveDragScale);
            double c1Normal = (double)Config.DragLinearNormal * dragScale;
            double c1Tangent = (double)Config.DragLinearTangent * dragScale;
            double c2Normal = (double)Config.DragQuadNormal * dragScale;
            double c2Tangent = (double)Config.DragQuadTangent * dragScale;
            bool hasDrag = (c1Normal + c1Tangent + c2Normal + c2Tangent) > 0.0;

            double dtD = Dt;
            double3 gravityStep = (double3)Config.Gravity * dtD;

            for (int r = 0; r < RodCount; r++)
            {
                for (int i = 1; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    if (InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 pos = Positions[nodeIdx];
                    double3 velD = (double3)Velocities[nodeIdx] + gravityStep;

                    if (hasDrag)
                    {
                        float3 windVelF = WindField.SampleVelocity(pos, substepTimeOffset);
                        if (!math.all(math.isfinite(windVelF)))
                        {
                            windVelF = float3.zero;
                        }

                        double3 windVel = (double3)windVelF;
                        double3 relVel = velD - windVel;
                        double3 tangentD = ComputePrevNodeTangentDouble(r, i);

                        double vTangScalar = math.dot(relVel, tangentD);
                        double3 vTang = tangentD * vTangScalar;
                        double3 vNorm = relVel - vTang;

                        double tangSpeed = math.abs(vTangScalar);
                        double normSpeed = math.length(vNorm);

                        double dampTang = 1.0 / (1.0 + dtD * (c1Tangent + c2Tangent * tangSpeed));
                        double dampNorm = 1.0 / (1.0 + dtD * (c1Normal + c2Normal * normSpeed));

                        velD = windVel + vTang * dampTang + vNorm * dampNorm;
                    }

                    float3 velF = CosseratMath.ClampMagnitude((float3)velD, Config.MaxLinearSpeed);
                    Velocities[nodeIdx] = velF;
                    Positions[nodeIdx] = (float3)((double3)pos + (double3)velF * dtD);
                }

                for (int j = 0; j < SegmentsPerRod; j++)
                {
                    int segIdx = GetSegmentIndex(r, j);
                    float3 omega = CosseratMath.ClampMagnitude(AngularVelocities[segIdx], Config.MaxAngularSpeed);
                    AngularVelocities[segIdx] = omega;
                    Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(Orientations[segIdx], omega * Dt);
                }
            }
        }

        private void ProjectGrabPins(float currTau)
        {
            int count = math.clamp(Stage2Input.GrabPinCount, 0, Stage2Input.MaxGrabPins);
            if (count <= 0)
            {
                return;
            }

            double dtSq = (double)Dt * (double)Dt;
            double invDtSq = 1.0 / dtSq;

            for (int p = 0; p < count; p++)
            {
                GrabPinInput pin = Stage2Input.GetGrabPinOrDefault(p);
                if (!pin.Active)
                {
                    LambdaGrabPin[p] = 0.0f;
                    GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (GrabPinSlipped[p] != 0)
                {
                    continue;
                }

                if (pin.RodIndex < 0 || pin.RodIndex >= RodCount ||
                    pin.NodeIndex <= 0 || pin.NodeIndex >= NodesPerRod)
                {
                    LambdaGrabPin[p] = 0.0f;
                    GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                int nodeIdx = GetNodeIndex(pin.RodIndex, pin.NodeIndex);
                double w = InvMasses[nodeIdx];
                if (w <= 0.0)
                {
                    LambdaGrabPin[p] = 0.0f;
                    GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                float3 targetPos = pin.EvaluateTarget(currTau);
                if (!math.all(math.isfinite(targetPos)))
                {
                    continue;
                }

                double3 x = (double3)Positions[nodeIdx];
                double3 diff = x - (double3)targetPos;
                double dist = math.length(diff);
                if (!math.isfinite(dist))
                {
                    GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (dist <= DistanceEpsilon)
                {
                    GrabPinTensionsNewtons[p] = (float)(math.abs((double)LambdaGrabPin[p]) * invDtSq);
                    continue;
                }

                double3 dir = diff / dist;
                double alphaTilde = math.max(0.0, (double)pin.Compliance) * invDtSq;
                double denom = w + alphaTilde;
                if (denom <= DenomEpsilon)
                {
                    GrabPinTensionsNewtons[p] = (float)(math.abs((double)LambdaGrabPin[p]) * invDtSq);
                    continue;
                }

                double lambda = LambdaGrabPin[p];
                double dLambda = -(dist + alphaTilde * lambda) / denom;
                double nextLambda = lambda + dLambda;
                double tensionNewtons = math.abs(nextLambda) * invDtSq;

                double maxTension = pin.MaxTensionNewtons;
                if (maxTension > 0.0 && tensionNewtons > maxTension)
                {
                    GrabPinSlipped[p] = 1;

                    double maxLambda = maxTension * dtSq;
                    double clampedNextLambda = math.clamp(nextLambda, -maxLambda, maxLambda);
                    double clampedDeltaLambda = clampedNextLambda - lambda;
                    LambdaGrabPin[p] = (float)clampedNextLambda;
                    GrabPinTensionsNewtons[p] = (float)(math.abs(clampedNextLambda) * invDtSq);
                    Positions[nodeIdx] = (float3)(x + (w * clampedDeltaLambda) * dir);
                    continue;
                }

                LambdaGrabPin[p] = (float)nextLambda;
                GrabPinTensionsNewtons[p] = (float)tensionNewtons;
                Positions[nodeIdx] = (float3)(x + (w * dLambda) * dir);
            }
        }

        private void PopulateSpatialHash()
        {
            double cellSize = math.max((double)MinCellSize, 2.0 * (double)MaxCollisionRadius);
            double invCellSize = 1.0 / cellSize;

            for (int b = 0; b < PonytailState.SpatialHashBucketCount; b++)
            {
                SpatialHashHeads[b] = -1;
            }

            for (int r = 0; r < RodCount; r++)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    int3 cell = (int3)math.floor((double3)Positions[nodeIdx] * invCellSize);
                    SpatialHashCellCoords[nodeIdx] = cell;
                    int bucket = HashCell(cell);
                    SpatialHashNext[nodeIdx] = SpatialHashHeads[bucket];
                    SpatialHashHeads[bucket] = nodeIdx;
                }
            }
        }

        private bool ProjectRodRepulsion(float relaxation)
        {
            if (RodCount < 2 || MaxCollisionRadius <= 0.0f)
            {
                return false;
            }

            PopulateSpatialHash();
            for (int i = 0; i < TotalNodeCount; i++)
            {
                SpatialHashContactCounts[i] = 0;
            }

            bool anyOverlap = false;

            // Pass 1: 各粒子の同時オーバーラップ多重度をカウント
            for (int rodA = 0; rodA < RodCount - 1; rodA++)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int idxA = GetNodeIndex(rodA, i);
                    float wA = InvMasses[idxA];
                    float rA = CollisionRadii[idxA];
                    float3 xA = Positions[idxA];
                    int3 baseCell = SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = SpatialHashNext[idxB];
                                    int rodB = idxB / NodesPerRod;

                                    if (rodB > rodA && math.all(SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)InvMasses[idxB];
                                        double minDist = (double)rA + (double)CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                SpatialHashContactCounts[idxA]++;
                                                SpatialHashContactCounts[idxB]++;
                                                anyOverlap = true;
                                            }
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            if (!anyOverlap)
            {
                return false;
            }

            float alphaTilde = (float)(math.max(0.0, (double)Config.RodRepulsionCompliance) / ((double)Dt * (double)Dt));
            float muHair = (float)(math.max(0.0, (double)Config.HairFriction) * (double)Profile.EffectiveHairCohesionScale);
            float baseRelax = math.clamp(relaxation, 0.05f, 1.0f);
            bool anyMoved = false;

            // Pass 2: 接触多重度で正規化したソフト反発と運動量保存クーロン摩擦を射影
            for (int rodA = 0; rodA < RodCount - 1; rodA++)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int idxA = GetNodeIndex(rodA, i);
                    float wA = InvMasses[idxA];
                    int countA = SpatialHashContactCounts[idxA];
                    if (countA <= 0)
                    {
                        continue;
                    }

                    int3 baseCell = SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = SpatialHashNext[idxB];
                                    int rodB = idxB / NodesPerRod;

                                    if (rodB > rodA && math.all(SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        int contactMult = math.max(1, math.max(countA, SpatialHashContactCounts[idxB]));
                                        float effectiveRelax = baseRelax / contactMult;
                                        if (ResolveRepulsionNodePair(idxA, idxB, rodA, rodB, wA, alphaTilde, muHair, effectiveRelax))
                                        {
                                            anyMoved = true;
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            return anyMoved;
        }

        private bool HasExcessiveOverlap(float maxAllowedOverlapRatio, int minLocalNodeIndex)
        {
            if (RodCount < 2 || MaxCollisionRadius <= 0.0f)
            {
                return false;
            }

            PopulateSpatialHash();
            int startNode = math.clamp(minLocalNodeIndex, 1, NodesPerRod);

            for (int rodA = 0; rodA < RodCount - 1; rodA++)
            {
                for (int i = startNode; i < NodesPerRod; i++)
                {
                    int idxA = GetNodeIndex(rodA, i);
                    float wA = InvMasses[idxA];
                    float rA = CollisionRadii[idxA];
                    float3 xA = Positions[idxA];
                    int3 baseCell = SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = SpatialHashNext[idxB];
                                    int rodB = idxB / NodesPerRod;
                                    int localB = idxB - rodB * NodesPerRod;

                                    if (rodB > rodA &&
                                        localB >= startNode &&
                                        math.all(SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)InvMasses[idxB];
                                        double minDist = (double)rA + (double)CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                float ratio = (float)((minDist - math.sqrt(distSq)) / minDist);
                                                if (!math.isfinite(ratio) || ratio > maxAllowedOverlapRatio)
                                                {
                                                    return true;
                                                }
                                            }
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            return false;
        }

        private float ComputeMaxPairwiseOverlapRatio(int minLocalNodeIndex)
        {
            if (RodCount < 2 || MaxCollisionRadius <= 0.0f)
            {
                return 0.0f;
            }

            PopulateSpatialHash();
            int startNode = math.clamp(minLocalNodeIndex, 1, NodesPerRod);
            float maxRatio = 0.0f;

            for (int rodA = 0; rodA < RodCount - 1; rodA++)
            {
                for (int i = startNode; i < NodesPerRod; i++)
                {
                    int idxA = GetNodeIndex(rodA, i);
                    float wA = InvMasses[idxA];
                    float rA = CollisionRadii[idxA];
                    float3 xA = Positions[idxA];
                    int3 baseCell = SpatialHashCellCoords[idxA];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int3 neighborCell = baseCell + new int3(dx, dy, dz);
                                int bucket = HashCell(neighborCell);
                                int idxB = SpatialHashHeads[bucket];

                                while (idxB >= 0)
                                {
                                    int nextB = SpatialHashNext[idxB];
                                    int rodB = idxB / NodesPerRod;
                                    int localB = idxB - rodB * NodesPerRod;

                                    if (rodB > rodA &&
                                        localB >= startNode &&
                                        math.all(SpatialHashCellCoords[idxB] == neighborCell))
                                    {
                                        double wSum = (double)wA + (double)InvMasses[idxB];
                                        double minDist = (double)rA + (double)CollisionRadii[idxB];
                                        if (wSum > 0.0 && minDist > 0.0)
                                        {
                                            double distSq = math.lengthsq((double3)Positions[idxB] - (double3)xA);
                                            if (distSq < minDist * minDist)
                                            {
                                                float ratio = (float)((minDist - math.sqrt(distSq)) / minDist);
                                                maxRatio = math.max(maxRatio, ratio);
                                            }
                                        }
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }

            return maxRatio;
        }

        private bool ResolveRepulsionNodePair(
            int idxA,
            int idxB,
            int rodA,
            int rodB,
            float wA,
            float alphaTilde,
            float muHair,
            float relaxation)
        {
            double wAD = wA;
            double wB = InvMasses[idxB];
            double wSum = wAD + wB;
            if (wSum <= 0.0)
            {
                return false;
            }

            double minDist = (double)CollisionRadii[idxA] + (double)CollisionRadii[idxB];
            if (minDist <= 0.0)
            {
                return false;
            }

            double3 xA = (double3)Positions[idxA];
            double3 xB = (double3)Positions[idxB];
            double3 delta = xB - xA;
            double distSq = math.lengthsq(delta);

            if (distSq >= minDist * minDist)
            {
                return false;
            }

            double dist;
            double3 normal;
            if (distSq > (double)DistanceEpsilon * (double)DistanceEpsilon)
            {
                dist = math.sqrt(distSq);
                normal = delta / dist;
            }
            else
            {
                dist = 0.0;
                double angle = rodA * 1.6180339 + rodB * 2.3999632;
                double3 rawN = new double3(math.cos(angle), 0.1, math.sin(angle));
                normal = rawN / math.length(rawN);
            }

            double penetration = minDist - dist;
            double denom = wSum + (double)alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return false;
            }

            double dLambda = (penetration / denom) * (double)relaxation;
            double3 pushA = -wAD * dLambda * normal;
            double3 pushB = wB * dLambda * normal;

            xA += pushA;
            xB += pushB;

            double muHairD = muHair;
            if (muHairD > 0.0)
            {
                double deltaD = wSum * dLambda;
                double3 dxA = xA - (double3)PrevPositions[idxA];
                double3 dxB = xB - (double3)PrevPositions[idxB];
                double3 dxRel = dxB - dxA;
                double3 dxTang = dxRel - math.dot(dxRel, normal) * normal;
                double dTang = math.length(dxTang);

                if (dTang > TangentialEpsilon && deltaD > 0.0)
                {
                    double scale = math.min(1.0, (muHairD * deltaD) / dTang);
                    double3 corrTang = dxTang * scale;
                    double invWSum = 1.0 / wSum;

                    xA += (wAD * invWSum) * corrTang;
                    xB -= (wB * invWSum) * corrTang;
                }
            }

            if (wAD > 0.0)
            {
                Positions[idxA] = (float3)xA;
            }

            if (wB > 0.0)
            {
                Positions[idxB] = (float3)xB;
            }

            return true;
        }

        private void ProjectStretchShearRootToTip(int rodIndex)
        {
            double segLenD = SegmentLength;
            double lSq = segLenD * segLenD;

            for (int j = 0; j < SegmentsPerRod; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                int segIdx = GetSegmentIndex(rodIndex, j);

                double wA = InvMasses[nodeA];
                double wB = InvMasses[nodeB];
                double wQ = InvInertias[segIdx];

                double wPosSum = wA + wB;
                double wShearSum = wPosSum + wQ * lSq;
                if (wShearSum <= DenomEpsilon)
                {
                    continue;
                }

                double3 xA = (double3)Positions[nodeA];
                double3 xB = (double3)Positions[nodeB];
                quaternion q = Orientations[segIdx];
                double3 d3 = CosseratMath.Director3Double(q);

                double3 c = (xB - xA) - segLenD * d3;
                double cParallelScalar = math.dot(c, d3);
                double3 cParallel = d3 * cParallelScalar;
                double3 cPerp = c - cParallel;

                double3 dLambdaParallel = wPosSum > DenomEpsilon ? -cParallel / wPosSum : double3.zero;
                double3 dLambdaPerp = -cPerp / wShearSum;
                double3 dLambda = dLambdaParallel + dLambdaPerp;

                LambdaStretchShear[segIdx] += (float3)dLambda;

                if (wA > 0.0)
                {
                    Positions[nodeA] = (float3)(xA - wA * dLambda);
                }

                if (wB > 0.0)
                {
                    Positions[nodeB] = (float3)(xB + wB * dLambda);
                }

                if (wQ > 0.0)
                {
                    double3 dTheta = (wQ * segLenD) * math.cross(dLambda, d3);
                    Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(q, (float3)dTheta);
                }
            }
        }

        private void SolveAxialStretchTridiagonal(int rodIndex)
        {
            int segCount = SegmentsPerRod;
            if (segCount <= 0 || SegmentLength <= 0.0f || !math.isfinite(SegmentLength))
            {
                return;
            }

            bool hasValidStretchScratch =
                StretchScratchDirs.IsCreated && StretchScratchDirs.Length >= segCount &&
                StretchScratchDiag.IsCreated && StretchScratchDiag.Length >= segCount &&
                StretchScratchUpper.IsCreated && StretchScratchUpper.Length >= segCount &&
                StretchScratchRhs.IsCreated && StretchScratchRhs.Length >= segCount;

            if (!hasValidStretchScratch)
            {
                ProjectAxialStretchGaussSeidelFallback(rodIndex);
                return;
            }

            double maxActiveDiag = 0.0;
            for (int j = 0; j < segCount; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = InvMasses[nodeA];
                double wB = InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum))
                {
                    ProjectAxialStretchGaussSeidelFallback(rodIndex);
                    return;
                }

                double3 deltaD = (double3)Positions[nodeB] - (double3)Positions[nodeA];
                if (!math.all(math.isfinite(deltaD)))
                {
                    ProjectAxialStretchGaussSeidelFallback(rodIndex);
                    return;
                }

                double distSq = math.lengthsq(deltaD);
                double dist;
                float3 dir;
                if (distSq > DistanceDegenerateSq && math.isfinite(distSq))
                {
                    dist = math.sqrt(distSq);
                    dir = (float3)(deltaD / dist);
                }
                else if (!math.isfinite(distSq))
                {
                    double maxComp = math.max(math.abs(deltaD.x), math.max(math.abs(deltaD.y), math.abs(deltaD.z)));
                    double3 scaled = deltaD / maxComp;
                    double scaledLen = math.length(scaled);
                    dist = maxComp * scaledLen;
                    dir = (float3)(scaled / scaledLen);
                }
                else
                {
                    dist = 0.0;
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    dir = CosseratMath.NormalizeVec3DoubleToFloat(CosseratMath.Director3(Orientations[segIdx]), new float3(0.0f, 0.0f, 1.0f));
                }

                if (!math.isfinite(dist) || !math.all(math.isfinite(dir)))
                {
                    ProjectAxialStretchGaussSeidelFallback(rodIndex);
                    return;
                }

                StretchScratchDirs[j] = dir;
                if (wSum <= DenomEpsilon)
                {
                    StretchScratchDiag[j] = 1.0;
                    StretchScratchRhs[j] = 0.0;
                }
                else
                {
                    StretchScratchDiag[j] = wSum;
                    StretchScratchRhs[j] = -(dist - SegmentLength);
                    if (wSum > maxActiveDiag)
                    {
                        maxActiveDiag = wSum;
                    }
                }
            }

            if (maxActiveDiag <= DenomEpsilon)
            {
                return;
            }

            for (int j = 0; j < segCount - 1; j++)
            {
                int sharedNode = GetNodeIndex(rodIndex, j + 1);
                double wShared = InvMasses[sharedNode];
                StretchScratchUpper[j] = wShared > DenomEpsilon
                    ? -wShared * math.dot((double3)StretchScratchDirs[j], (double3)StretchScratchDirs[j + 1])
                    : 0.0;
            }

            StretchScratchUpper[segCount - 1] = 0.0;

            double pivotFloor = math.max(DoublePivotAbsFloor, maxActiveDiag * DoublePivotRelFloor);
            double prevRawUpper = 0.0;
            bool solverValid = true;

            for (int j = 0; j < segCount; j++)
            {
                double rawDiag = StretchScratchDiag[j];
                double rawUpper = StretchScratchUpper[j];
                double rhs = StretchScratchRhs[j];

                double denom = rawDiag;
                if (j > 0)
                {
                    denom -= prevRawUpper * StretchScratchUpper[j - 1];
                    rhs -= prevRawUpper * StretchScratchRhs[j - 1];
                }

                if (!math.isfinite(denom) || denom <= pivotFloor)
                {
                    solverValid = false;
                    break;
                }

                double invDenom = 1.0 / denom;
                StretchScratchUpper[j] = rawUpper * invDenom;
                StretchScratchRhs[j] = rhs * invDenom;
                prevRawUpper = rawUpper;
            }

            if (solverValid)
            {
                for (int j = segCount - 2; j >= 0; j--)
                {
                    double val = StretchScratchRhs[j] - StretchScratchUpper[j] * StretchScratchRhs[j + 1];
                    if (!math.isfinite(val))
                    {
                        solverValid = false;
                        break;
                    }

                    StretchScratchRhs[j] = val;
                }

                if (solverValid && !math.isfinite(StretchScratchRhs[segCount - 1]))
                {
                    solverValid = false;
                }
            }

            if (solverValid)
            {
                for (int j = 0; j < segCount; j++)
                {
                    float dLambdaCheck = (float)StretchScratchRhs[j];
                    if (!math.isfinite(dLambdaCheck))
                    {
                        solverValid = false;
                        break;
                    }

                    if (dLambdaCheck != 0.0f)
                    {
                        int segIdx = GetSegmentIndex(rodIndex, j);
                        float3 deltaLambdaVec = (float3)((double3)StretchScratchDirs[j] * (double)dLambdaCheck);
                        float3 nextLambda = LambdaStretchShear[segIdx] + deltaLambdaVec;
                        if (!math.all(math.isfinite(deltaLambdaVec)) || !math.all(math.isfinite(nextLambda)))
                        {
                            solverValid = false;
                            break;
                        }
                    }
                }
            }

            if (solverValid)
            {
                for (int i = 0; i <= segCount; i++)
                {
                    int nodeIdx = GetNodeIndex(rodIndex, i);
                    double w = InvMasses[nodeIdx];
                    if (w <= 0.0)
                    {
                        continue;
                    }

                    double3 netImpulse = double3.zero;
                    if (i > 0)
                    {
                        netImpulse += (double3)StretchScratchDirs[i - 1] * StretchScratchRhs[i - 1];
                    }

                    if (i < segCount)
                    {
                        netImpulse -= (double3)StretchScratchDirs[i] * StretchScratchRhs[i];
                    }

                    double3 deltaPos = w * netImpulse;
                    float3 deltaPosF = (float3)deltaPos;
                    float3 nextPos = Positions[nodeIdx] + deltaPosF;
                    if (!math.all(math.isfinite(deltaPos)) ||
                        !math.all(math.isfinite(deltaPosF)) ||
                        !math.all(math.isfinite(nextPos)))
                    {
                        solverValid = false;
                        break;
                    }
                }
            }

            if (!solverValid)
            {
                ProjectAxialStretchGaussSeidelFallback(rodIndex);
                return;
            }

            for (int j = 0; j < segCount; j++)
            {
                float dLambda = (float)StretchScratchRhs[j];
                if (dLambda != 0.0f)
                {
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 deltaLambdaVec = (float3)((double3)StretchScratchDirs[j] * (double)dLambda);
                    LambdaStretchShear[segIdx] = LambdaStretchShear[segIdx] + deltaLambdaVec;
                }
            }

            for (int i = 0; i <= segCount; i++)
            {
                int nodeIdx = GetNodeIndex(rodIndex, i);
                double w = InvMasses[nodeIdx];
                if (w <= 0.0)
                {
                    continue;
                }

                double3 netImpulse = double3.zero;
                if (i > 0)
                {
                    netImpulse += (double3)StretchScratchDirs[i - 1] * StretchScratchRhs[i - 1];
                }

                if (i < segCount)
                {
                    netImpulse -= (double3)StretchScratchDirs[i] * StretchScratchRhs[i];
                }

                float3 deltaPosF = (float3)(w * netImpulse);
                if (deltaPosF.x != 0.0f || deltaPosF.y != 0.0f || deltaPosF.z != 0.0f)
                {
                    Positions[nodeIdx] += deltaPosF;
                }
            }
        }

        private void ProjectAxialStretchGaussSeidelFallback(int rodIndex)
        {
            if (SegmentsPerRod <= 0 || SegmentLength <= 0.0f || !math.isfinite(SegmentLength))
            {
                return;
            }

            for (int j = 0; j < SegmentsPerRod; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = InvMasses[nodeA];
                double wB = InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum) || wSum <= DenomEpsilon)
                {
                    continue;
                }

                double3 deltaD = (double3)Positions[nodeB] - (double3)Positions[nodeA];
                if (!math.all(math.isfinite(deltaD)))
                {
                    continue;
                }

                double distSq = math.lengthsq(deltaD);
                double dist;
                double3 dirD;
                if (distSq > DistanceDegenerateSq && math.isfinite(distSq))
                {
                    dist = math.sqrt(distSq);
                    dirD = deltaD / dist;
                }
                else if (!math.isfinite(distSq))
                {
                    double maxComp = math.max(math.abs(deltaD.x), math.max(math.abs(deltaD.y), math.abs(deltaD.z)));
                    double3 scaled = deltaD / maxComp;
                    double scaledLen = math.length(scaled);
                    dist = maxComp * scaledLen;
                    dirD = scaled / scaledLen;
                }
                else
                {
                    dist = 0.0;
                    int segIdxFallback = GetSegmentIndex(rodIndex, j);
                    dirD = (double3)math.normalizesafe(CosseratMath.Director3(Orientations[segIdxFallback]), new float3(0.0f, 0.0f, 1.0f));
                }

                if (!math.isfinite(dist) || !math.all(math.isfinite(dirD)))
                {
                    continue;
                }

                double err = dist - SegmentLength;
                if (err == 0.0)
                {
                    continue;
                }

                double shareA = wA / wSum;
                double shareB = wB / wSum;
                float3 corrA = wA > 0.0 ? (float3)((err * shareA) * dirD) : float3.zero;
                float3 corrB = wB > 0.0 ? (float3)(-(err * shareB) * dirD) : float3.zero;
                float3 nextA = Positions[nodeA] + corrA;
                float3 nextB = Positions[nodeB] + corrB;

                if (!math.all(math.isfinite(corrA)) ||
                    !math.all(math.isfinite(corrB)) ||
                    !math.all(math.isfinite(nextA)) ||
                    !math.all(math.isfinite(nextB)))
                {
                    continue;
                }

                float3 dLambdaVecF = (float3)((-err / wSum) * dirD);
                if (math.all(math.isfinite(dLambdaVecF)))
                {
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    float3 nextLambda = LambdaStretchShear[segIdx] + dLambdaVecF;
                    if (math.all(math.isfinite(nextLambda)))
                    {
                        LambdaStretchShear[segIdx] = nextLambda;
                    }
                }

                if (wA > 0.0)
                {
                    Positions[nodeA] = nextA;
                }

                if (wB > 0.0)
                {
                    Positions[nodeB] = nextB;
                }
            }
        }

        private void SolveBendTwistAndRootTridiagonal(
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float rootCompliance,
            float dampingBeta)
        {
            // NaN / -Infinity コンプライアンスは Burst 起動前に PonytailSolver.ValidateCompliancesForBurstJob で検証済み。
            // Job 内部では一切 throw せず非有限値を安全に非アクティブ扱いとする。
            int segCount = SegmentsPerRod;
            int jointCount = segCount - 1;
            if (segCount <= 0 || Dt <= 0.0f || !math.isfinite(Dt))
            {
                return;
            }

            double safeDt = math.max((double)Dt, MinSafeDt);
            double invDt = 1.0 / safeDt;
            double invDtSq = invDt * invDt;
            double safeBeta = math.isfinite(dampingBeta) ? math.max(0.0, (double)dampingBeta) : 0.0;
            double gamma = safeBeta * invDt;
            double onePlusGamma = 1.0 + gamma;

            quaternion qTie = CosseratMath.NormalizeQuaternionDoubleToFloat(targetRotation);
            quaternion qPrevTie = CosseratMath.NormalizeQuaternionDoubleToFloat(prevTargetRotation);

            bool hasValidBendScratch =
                BendScratchLower.IsCreated && BendScratchLower.Length >= segCount &&
                BendScratchDiag.IsCreated && BendScratchDiag.Length >= segCount &&
                BendScratchUpper.IsCreated && BendScratchUpper.Length >= segCount &&
                BendScratchRhs.IsCreated && BendScratchRhs.Length >= segCount &&
                BendScratchRefRotations.IsCreated && BendScratchRefRotations.Length >= segCount &&
                BendScratchDeltaThetas.IsCreated && BendScratchDeltaThetas.Length >= segCount;

            if (!hasValidBendScratch)
            {
                // 冒頭（および Execute()）の Dt <= 0 / 非有限ガードにより Dt > 0 && math.isfinite(Dt)（Dt != 0）が不変条件のため GS 側の 1.0 / (double)Dt はゼロ除算にならない
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat);
                ProjectBendTwistRootToTip(rodIndex, safeBetaFloat);
                return;
            }

            int seg0 = GetSegmentIndex(rodIndex, 0);
            double wQ0 = InvInertias[seg0];
            bool rootActive = math.isfinite(rootCompliance) && wQ0 > DenomEpsilon;

            BendScratchRefRotations[0] = qTie;
            BendScratchLower[0] = double3x3.zero;
            BendScratchUpper[0] = double3x3.zero;

            if (rootActive)
            {
                double safeRootComp = math.max(0.0, (double)rootCompliance);
                double alphaTildeRoot = safeRootComp * invDtSq;
                double denomRoot = onePlusGamma * wQ0 + alphaTildeRoot;
                if (math.isfinite(denomRoot) && denomRoot > DenomEpsilon)
                {
                    quaternion q0 = CosseratMath.NormalizeQuaternionDoubleToFloat(Orientations[seg0]);
                    quaternion prevQ0 = CosseratMath.NormalizeQuaternionDoubleToFloat(PrevOrientations[seg0]);
                    float3 c0 = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
                    float3 c0Prev = gamma > 0.0
                        ? CosseratMath.ComputeDarbouxError(qPrevTie, prevQ0, 0.0f, float3.zero)
                        : c0;
                    float3 lambda0 = LambdaRootOrientation[rodIndex];

                    double3 c0D = (double3)c0;
                    double3 c0PrevD = (double3)c0Prev;
                    double3 lambda0D = (double3)lambda0;

                    BendScratchDiag[0] = CosseratRodConstraints.MakeDiagDouble3x3(denomRoot, denomRoot, denomRoot);
                    BendScratchRhs[0] = -(c0D + alphaTildeRoot * lambda0D + gamma * (c0D - c0PrevD));
                }
                else
                {
                    rootActive = false;
                    BendScratchDiag[0] = double3x3.identity;
                    BendScratchRhs[0] = double3.zero;
                }
            }
            else
            {
                BendScratchDiag[0] = double3x3.identity;
                BendScratchRhs[0] = double3.zero;
            }

            for (int j = 0; j < jointCount; j++)
            {
                int slot = j + 1;
                int segA = GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                quaternion qA = CosseratMath.NormalizeQuaternionDoubleToFloat(Orientations[segA]);
                quaternion qB = CosseratMath.NormalizeQuaternionDoubleToFloat(Orientations[segB]);
                BendScratchRefRotations[slot] = qA;
                BendScratchLower[slot] = double3x3.zero;
                BendScratchUpper[slot] = double3x3.zero;

                float alphaBend = BendCompliances[segA];
                float alphaTwist = TwistCompliances[segA];
                bool hasBend = math.isfinite(alphaBend);
                bool hasTwist = math.isfinite(alphaTwist);
                double wA = InvInertias[segA];
                double wB = InvInertias[segB];
                double wSum = wA + wB;

                if ((!hasBend && !hasTwist) || wSum <= DenomEpsilon)
                {
                    BendScratchDiag[slot] = double3x3.identity;
                    BendScratchRhs[slot] = double3.zero;
                    continue;
                }

                float3 restDarboux = RestDarboux[segA];
                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, SegmentLength, restDarboux);
                float3 cPrev;
                if (gamma > 0.0)
                {
                    quaternion prevA = CosseratMath.NormalizeQuaternionDoubleToFloat(PrevOrientations[segA]);
                    quaternion prevB = CosseratMath.NormalizeQuaternionDoubleToFloat(PrevOrientations[segB]);
                    cPrev = CosseratMath.ComputeDarbouxError(prevA, prevB, SegmentLength, restDarboux);
                }
                else
                {
                    cPrev = c;
                }

                double3 cD = (double3)c;
                double3 cPrevD = (double3)cPrev;
                double3 lambdaD = (double3)LambdaBendTwist[segA];
                double effectiveW = onePlusGamma * wSum;

                double dX = 1.0;
                double dY = 1.0;
                double dZ = 1.0;
                double rX = 0.0;
                double rY = 0.0;
                double rZ = 0.0;

                if (hasBend)
                {
                    double alphaTildeBend = math.max(0.0, (double)alphaBend) * invDtSq;
                    double denomBend = effectiveW + alphaTildeBend;
                    if (math.isfinite(denomBend) && denomBend > DenomEpsilon)
                    {
                        dX = denomBend;
                        dY = denomBend;
                        rX = -(cD.x + alphaTildeBend * lambdaD.x + gamma * (cD.x - cPrevD.x));
                        rY = -(cD.y + alphaTildeBend * lambdaD.y + gamma * (cD.y - cPrevD.y));
                    }
                }

                if (hasTwist)
                {
                    double alphaTildeTwist = math.max(0.0, (double)alphaTwist) * invDtSq;
                    double denomTwist = effectiveW + alphaTildeTwist;
                    if (math.isfinite(denomTwist) && denomTwist > DenomEpsilon)
                    {
                        dZ = denomTwist;
                        rZ = -(cD.z + alphaTildeTwist * lambdaD.z + gamma * (cD.z - cPrevD.z));
                    }
                }

                BendScratchDiag[slot] = CosseratRodConstraints.MakeDiagDouble3x3(dX, dY, dZ);
                BendScratchRhs[slot] = new double3(rX, rY, rZ);
            }

            for (int k = 1; k < segCount; k++)
            {
                int sharedSegIdx = GetSegmentIndex(rodIndex, k - 1);
                double wShared = InvInertias[sharedSegIdx];
                if (wShared <= DenomEpsilon)
                {
                    continue;
                }

                bool prevBendActive;
                bool prevTwistActive;
                if (k == 1)
                {
                    prevBendActive = rootActive;
                    prevTwistActive = rootActive;
                }
                else
                {
                    int prevSegA = GetSegmentIndex(rodIndex, k - 2);
                    bool prevWSumOk = (InvInertias[prevSegA] + wShared) > DenomEpsilon;
                    prevBendActive = prevWSumOk && math.isfinite(BendCompliances[prevSegA]);
                    prevTwistActive = prevWSumOk && math.isfinite(TwistCompliances[prevSegA]);
                }

                bool currWSumOk = (wShared + InvInertias[sharedSegIdx + 1]) > DenomEpsilon;
                bool currBendActive = currWSumOk && math.isfinite(BendCompliances[sharedSegIdx]);
                bool currTwistActive = currWSumOk && math.isfinite(TwistCompliances[sharedSegIdx]);

                if ((!prevBendActive && !prevTwistActive) || (!currBendActive && !currTwistActive))
                {
                    continue;
                }

                double3x3 rRel = CosseratRodConstraints.ComputeRelativeRotationDouble3x3(
                    BendScratchRefRotations[k - 1],
                    BendScratchRefRotations[k]);
                double scale = -onePlusGamma * wShared;

                double3 prevMask = new double3(prevBendActive ? 1.0 : 0.0, prevBendActive ? 1.0 : 0.0, prevTwistActive ? 1.0 : 0.0);
                double3 currMask = new double3(currBendActive ? 1.0 : 0.0, currBendActive ? 1.0 : 0.0, currTwistActive ? 1.0 : 0.0);

                double3 col0 = (rRel.c0 * prevMask) * (scale * currMask.x);
                double3 col1 = (rRel.c1 * prevMask) * (scale * currMask.y);
                double3 col2 = (rRel.c2 * prevMask) * (scale * currMask.z);
                double3x3 uBlock = new double3x3(col0, col1, col2);

                BendScratchUpper[k - 1] = uBlock;
                BendScratchLower[k] = math.transpose(uBlock);
            }

            bool solverValid = true;
            for (int k = 0; k < segCount; k++)
            {
                double3x3 schur = (k == 0)
                    ? BendScratchDiag[0]
                    : BendScratchDiag[k] - math.mul(BendScratchLower[k], BendScratchUpper[k - 1]);
                double3 rhs = (k == 0)
                    ? BendScratchRhs[0]
                    : BendScratchRhs[k] - math.mul(BendScratchLower[k], BendScratchRhs[k - 1]);

                if (!CosseratRodConstraints.TryInvertDouble3x3(schur, out double3x3 schurInv))
                {
                    solverValid = false;
                    break;
                }

                double3 rPrime = math.mul(schurInv, rhs);
                if (!math.all(math.isfinite(rPrime)))
                {
                    solverValid = false;
                    break;
                }

                BendScratchRhs[k] = rPrime;
                if (k < segCount - 1)
                {
                    double3x3 uPrime = math.mul(schurInv, BendScratchUpper[k]);
                    if (!CosseratRodConstraints.IsFiniteDouble3x3(uPrime))
                    {
                        solverValid = false;
                        break;
                    }

                    BendScratchUpper[k] = uPrime;
                }
                else
                {
                    BendScratchUpper[k] = double3x3.zero;
                }
            }

            if (solverValid)
            {
                for (int k = segCount - 2; k >= 0; k--)
                {
                    double3 sol = BendScratchRhs[k] - math.mul(BendScratchUpper[k], BendScratchRhs[k + 1]);
                    if (!math.all(math.isfinite(sol)))
                    {
                        solverValid = false;
                        break;
                    }

                    BendScratchRhs[k] = sol;
                }
            }

            if (solverValid)
            {
                double3 dLambdaWorldPrev = double3.zero;
                if (rootActive)
                {
                    float3 dLambda0 = (float3)BendScratchRhs[0];
                    if (!math.all(math.isfinite(dLambda0)))
                    {
                        solverValid = false;
                    }
                    else
                    {
                        dLambdaWorldPrev = CosseratMath.RotateVectorDouble(BendScratchRefRotations[0], BendScratchRhs[0]);
                    }
                }

                for (int j = 0; j < segCount && solverValid; j++)
                {
                    int segIdx = GetSegmentIndex(rodIndex, j);
                    double3 dLambdaWorldNext = double3.zero;

                    if (j < jointCount)
                    {
                        float3 dLambdaJoint = (float3)BendScratchRhs[j + 1];
                        if (!math.all(math.isfinite(dLambdaJoint)))
                        {
                            solverValid = false;
                            break;
                        }

                        dLambdaWorldNext = CosseratMath.RotateVectorDouble(BendScratchRefRotations[j + 1], BendScratchRhs[j + 1]);
                    }

                    double wQ = InvInertias[segIdx];
                    float3 dThetaWorld = wQ > 0.0 ? (float3)(wQ * (dLambdaWorldPrev - dLambdaWorldNext)) : float3.zero;
                    if (!math.all(math.isfinite(dThetaWorld)))
                    {
                        solverValid = false;
                        break;
                    }

                    BendScratchDeltaThetas[j] = dThetaWorld;
                    dLambdaWorldPrev = dLambdaWorldNext;
                }
            }

            if (!solverValid)
            {
                // 冒頭（および Execute()）の Dt <= 0 / 非有限ガードにより Dt > 0 && math.isfinite(Dt)（Dt != 0）が不変条件のため GS 側の 1.0 / (double)Dt はゼロ除算にならない
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat);
                ProjectBendTwistRootToTip(rodIndex, safeBetaFloat);
                return;
            }

            if (rootActive)
            {
                float3 dLambda0 = (float3)BendScratchRhs[0];
                if (math.lengthsq(dLambda0) > 0.0f)
                {
                    LambdaRootOrientation[rodIndex] += dLambda0;
                }
            }

            for (int j = 0; j < segCount; j++)
            {
                int segIdx = GetSegmentIndex(rodIndex, j);
                if (j < jointCount)
                {
                    float3 dLambdaJoint = (float3)BendScratchRhs[j + 1];
                    if (math.lengthsq(dLambdaJoint) > 0.0f)
                    {
                        LambdaBendTwist[segIdx] += dLambdaJoint;
                    }
                }

                float3 dThetaWorld = BendScratchDeltaThetas[j];
                if (math.lengthsq(dThetaWorld) > 0.0f)
                {
                    quaternion qCurr = CosseratMath.NormalizeQuaternionDoubleToFloat(Orientations[segIdx]);
                    Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(qCurr, dThetaWorld);
                }
            }
        }

        private void ProjectBendTwistRootToTip(int rodIndex, float dampingBeta)
        {
            double invDt = 1.0 / (double)Dt;
            double invDtSq = invDt * invDt;
            double gamma = math.max(0.0, (double)dampingBeta) * invDt;

            int jointCount = SegmentsPerRod - 1;
            for (int j = 0; j < jointCount; j++)
            {
                int segA = GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                float alphaBend = BendCompliances[segA];
                float alphaTwist = TwistCompliances[segA];
                bool hasBend = math.isfinite(alphaBend);
                bool hasTwist = math.isfinite(alphaTwist);

                if (!hasBend && !hasTwist)
                {
                    continue;
                }

                double wA = InvInertias[segA];
                double wB = InvInertias[segB];
                double wSum = wA + wB;
                if (wSum <= DenomEpsilon)
                {
                    continue;
                }

                quaternion qA = Orientations[segA];
                quaternion qB = Orientations[segB];
                float3 restDarboux = RestDarboux[segA];

                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, SegmentLength, restDarboux);
                float3 cPrev = gamma > 0.0
                    ? CosseratMath.ComputeDarbouxError(PrevOrientations[segA], PrevOrientations[segB], SegmentLength, restDarboux)
                    : c;

                double3 cD = (double3)c;
                double3 cPrevD = (double3)cPrev;
                double3 lambdaD = (double3)LambdaBendTwist[segA];
                double3 dLambdaLocD = double3.zero;
                double effectiveW = (1.0 + gamma) * wSum;

                if (hasBend)
                {
                    double safeAlphaBend = math.max(0.0, (double)alphaBend);
                    double alphaTildeBend = safeAlphaBend * invDtSq;
                    double denomBend = effectiveW + alphaTildeBend;
                    if (denomBend > DenomEpsilon)
                    {
                        dLambdaLocD.x = -(cD.x + alphaTildeBend * lambdaD.x + gamma * (cD.x - cPrevD.x)) / denomBend;
                        dLambdaLocD.y = -(cD.y + alphaTildeBend * lambdaD.y + gamma * (cD.y - cPrevD.y)) / denomBend;
                    }
                }

                if (hasTwist)
                {
                    double safeAlphaTwist = math.max(0.0, (double)alphaTwist);
                    double alphaTildeTwist = safeAlphaTwist * invDtSq;
                    double denomTwist = effectiveW + alphaTildeTwist;
                    if (denomTwist > DenomEpsilon)
                    {
                        dLambdaLocD.z = -(cD.z + alphaTildeTwist * lambdaD.z + gamma * (cD.z - cPrevD.z)) / denomTwist;
                    }
                }

                if (math.lengthsq(dLambdaLocD) <= 0.0)
                {
                    continue;
                }

                LambdaBendTwist[segA] = (float3)(lambdaD + dLambdaLocD);

                double3 dLambdaWorldD = CosseratMath.RotateVectorDouble(qA, dLambdaLocD);
                if (wA > 0.0)
                {
                    Orientations[segA] = CosseratMath.IntegrateWorldRotation(qA, (float3)(-wA * dLambdaWorldD));
                }

                if (wB > 0.0)
                {
                    Orientations[segB] = CosseratMath.IntegrateWorldRotation(qB, (float3)(wB * dLambdaWorldD));
                }
            }
        }

        private void ProjectRootOrientation(int rodIndex, quaternion targetRotation, quaternion prevTargetRotation, float compliance, float dampingBeta)
        {
            if (!math.isfinite(compliance))
            {
                return;
            }

            int seg0 = GetSegmentIndex(rodIndex, 0);
            double wQ = InvInertias[seg0];
            if (wQ <= DenomEpsilon)
            {
                return;
            }

            double safeCompliance = math.max(0.0, (double)compliance);
            double invDt = 1.0 / (double)Dt;
            double alphaTilde = safeCompliance * invDt * invDt;
            double gamma = math.max(0.0, (double)dampingBeta) * invDt;
            double denom = (1.0 + gamma) * wQ + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            quaternion qTie = CosseratMath.NormalizeQuaternionDoubleToFloat(targetRotation);
            quaternion q0 = Orientations[seg0];
            float3 c = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
            float3 cPrev = gamma > 0.0
                ? CosseratMath.ComputeDarbouxError(prevTargetRotation, PrevOrientations[seg0], 0.0f, float3.zero)
                : c;

            double3 cD = (double3)c;
            double3 cPrevD = (double3)cPrev;
            double3 lambdaD = (double3)LambdaRootOrientation[rodIndex];
            double3 dLambdaLocD = -(cD + alphaTilde * lambdaD + gamma * (cD - cPrevD)) / denom;
            LambdaRootOrientation[rodIndex] = (float3)(lambdaD + dLambdaLocD);

            double3 dThetaWorldD = wQ * CosseratMath.RotateVectorDouble(qTie, dLambdaLocD);
            Orientations[seg0] = CosseratMath.IntegrateWorldRotation(q0, (float3)dThetaWorldD);
        }

        private void ProjectDynamicSpheres(float prevTau, float currTau)
        {
            int count = math.clamp(Stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            if (count <= 0)
            {
                return;
            }

            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = Stage2Input.GetDynamicSphereOrDefault(s);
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

                double3 prevCenterD = (double3)prevCenter;
                double3 currCenterD = (double3)currCenter;
                double3 deltaSphereD = currCenterD - prevCenterD;
                float3 deltaSphere = (float3)deltaSphereD;

                double muStaticD = math.max(0.0, (double)sphere.Friction);
                double muDynamicD = muStaticD * (2.0 / 3.0);
                float muStatic = (float)muStaticD;
                float muDynamic = (float)muDynamicD;
                double sphereRadiusD = sphere.Radius;

                for (int r = 0; r < RodCount; r++)
                {
                    // 1. 線分最近点を用いた capsule-segment 射影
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

                        double t;
                        if (segLenSq <= DegenerateSegLenSq)
                        {
                            t = wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5);
                        }
                        else
                        {
                            t = math.saturate(math.dot(currCenterD - xA, seg) / segLenSq);
                        }

                        double b0 = 1.0 - t;
                        double b1 = t;
                        double3 closest = b0 * xA + b1 * xB;
                        double segRadius = b0 * (double)CollisionRadii[idxA] + b1 * (double)CollisionRadii[idxB];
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
                                pushA = math.min(pushA, pen * MaxSinglePinnedLeverRatio);
                            }

                            Positions[idxA] = BodySdfCollision.ApplyCoulombFriction(
                                (float3)(xA + normalD * pushA),
                                PrevPositions[idxA],
                                deltaSphere,
                                normal,
                                (float)pushA,
                                muStatic,
                                muDynamic);
                        }

                        if (wB > 0.0 && b1 > 0.0)
                        {
                            double pushB = pen * (wB * b1 * invWEff);
                            if (wA <= 0.0)
                            {
                                pushB = math.min(pushB, pen * MaxSinglePinnedLeverRatio);
                            }

                            Positions[idxB] = BodySdfCollision.ApplyCoulombFriction(
                                (float3)(xB + normalD * pushB),
                                PrevPositions[idxB],
                                deltaSphere,
                                normal,
                                (float)pushB,
                                muStatic,
                                muDynamic);
                        }
                    }

                    // 2. 自由粒子の厳格押し出し＋相対クーロン摩擦
                    for (int i = 1; i < NodesPerRod; i++)
                    {
                        int nodeIdx = GetNodeIndex(r, i);
                        if (InvMasses[nodeIdx] <= 0.0f)
                        {
                            continue;
                        }

                        double3 x = (double3)Positions[nodeIdx];
                        double minDist = sphereRadiusD + (double)CollisionRadii[nodeIdx];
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
                        float3 xPushed = (float3)(x + normalD * penetration);
                        Positions[nodeIdx] = BodySdfCollision.ApplyCoulombFriction(
                            xPushed,
                            PrevPositions[nodeIdx],
                            deltaSphere,
                            (float3)normalD,
                            (float)penetration,
                            muStatic,
                            muDynamic);
                    }
                }
            }
        }

        private void ProjectBodySdf(float prevTau, float currTau)
        {
            if (BodySdfRigPair.PrimitiveCount <= 0)
            {
                ReleaseAllBodyContacts();
                return;
            }

            float muStatic = Config.BodyStaticFriction;
            float muDynamic = Config.BodyDynamicFriction;
            float clearance = math.max(0.0f, Config.BodySurfaceClearanceMeters);
            bool projectMidpoints = Config.EnableSegmentMidpointSdfProjection;
            float smoothMinK = math.max(0.0f, BodySdfRigPair.SmoothMinK);

            for (int nodeIdx = 0; nodeIdx < TotalNodeCount; nodeIdx++)
            {
                int slotCount = BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < slotCount; s++)
                {
                    BodyContactFrictionSlot slot = BodyContactSlots[baseIdx + s];
                    slot.ActiveInCurrentPass = 0;
                    BodyContactSlots[baseIdx + s] = slot;
                }
            }

            for (int r = 0; r < RodCount; r++)
            {
                if (projectMidpoints)
                {
                    for (int i = 0; i < SegmentsPerRod; i++)
                    {
                        int idxA = GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        float wA = InvMasses[idxA];
                        float wB = InvMasses[idxB];
                        float wSum = wA + wB;
                        if (wSum <= 0.0f)
                        {
                            continue;
                        }

                        float3 xA = Positions[idxA];
                        float3 xB = Positions[idxB];
                        float3 mid = (float3)(0.5 * ((double3)xA + (double3)xB));
                        float midMargin = (float)(0.5 * ((double)CollisionRadii[idxA] + (double)CollisionRadii[idxB]) + (double)clearance);

                        float dMid = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, mid);
                        if (!math.isfinite(dMid))
                        {
                            continue;
                        }

                        float midPenEst = midMargin - dMid;
                        if (midPenEst > 0.0f)
                        {
                            SdfSample midSample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, mid);
                            float midPen = midMargin - midSample.Distance;
                            if (midPen <= 0.0f || !math.isfinite(midPen))
                            {
                                continue;
                            }

                            double shareA = (double)wA / (double)wSum;
                            double shareB = (double)wB / (double)wSum;

                            if (wA > 0.0f)
                            {
                                float pushA = (float)(2.0 * (double)midPen * shareA);
                                float3 pushedA = (float3)((double3)xA + (double3)midSample.Normal * (double)pushA);
                                ResolveBodyContact(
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
                                float pushB = (float)(2.0 * (double)midPen * shareB);
                                float3 pushedB = (float3)((double3)xB + (double3)midSample.Normal * (double)pushB);
                                ResolveBodyContact(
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
                        else if (((double)dMid - (double)midMargin) <= (double)SurfaceStickyToleranceMeters)
                        {
                            if (wA > 0.0f && BodyContactSlotCounts[idxA] > 0)
                            {
                                ReapplyStickyContactsForQuery(
                                    idxA,
                                    BodyContactKind.Midpoint,
                                    i,
                                    prevTau,
                                    currTau,
                                    mid,
                                    midMargin,
                                    smoothMinK,
                                    muStatic,
                                    muDynamic);
                            }

                            if (wB > 0.0f && BodyContactSlotCounts[idxB] > 0)
                            {
                                ReapplyStickyContactsForQuery(
                                    idxB,
                                    BodyContactKind.Midpoint,
                                    i,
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

                for (int i = 1; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    if (InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 x = Positions[nodeIdx];
                    float contactMargin = CollisionRadii[nodeIdx] + clearance;

                    float d = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, x);
                    if (math.isfinite(d))
                    {
                        float penetration = contactMargin - d;
                        if (penetration > 0.0f)
                        {
                            SdfSample sample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, x);
                            float exactPenetration = contactMargin - sample.Distance;
                            if (exactPenetration > 0.0f && math.isfinite(exactPenetration))
                            {
                                float3 xPushed = (float3)((double3)x + (double3)sample.Normal * (double)exactPenetration);
                                ResolveBodyContact(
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

                                if (BodyContactSlotCounts[nodeIdx] > 1)
                                {
                                    ReapplyStickyContactsForQuery(
                                        nodeIdx,
                                        BodyContactKind.Node,
                                        -1,
                                        prevTau,
                                        currTau,
                                        Positions[nodeIdx],
                                        contactMargin,
                                        smoothMinK,
                                        muStatic,
                                        muDynamic);
                                }
                            }
                        }
                        else if (BodyContactSlotCounts[nodeIdx] > 0 &&
                                 ((double)d - (double)contactMargin) <= (double)SurfaceStickyToleranceMeters)
                        {
                            ReapplyStickyContactsForQuery(
                                nodeIdx,
                                BodyContactKind.Node,
                                -1,
                                prevTau,
                                currTau,
                                x,
                                contactMargin,
                                smoothMinK,
                                muStatic,
                                muDynamic);
                        }
                    }

                    if (BodyContactSlotCounts[nodeIdx] > 0)
                    {
                        ReleaseInactiveContactsForNode(nodeIdx, prevTau, currTau, contactMargin, muStatic, muDynamic);
                    }
                }
            }
        }

        private void ResolveBodyContact(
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
                Positions[nodeIdx] = xPushed;
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            int slotCount = BodyContactSlotCounts[nodeIdx];

            int sameKeyDifferentNormalSlot = -1;
            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot existing = BodyContactSlots[baseIdx + s];
                if (existing.PrimitiveIndex == primitiveIndex &&
                    existing.ContactKind == contactKind &&
                    existing.SubKey == subKey)
                {
                    float normalAlign = (float)math.dot((double3)existing.Normal, (double3)n);
                    if (normalAlign >= SameContactPlaneCosThreshold)
                    {
                        float totalPush = (float)((double)existing.AccumulatedPushout * (double)normalAlign + (double)pushout);
                        float3 frictionVec = existing.AccumulatedFrictionApplied;
                        float3 xFinal = BodySdfCollision.ApplyCoulombFrictionIncremental(
                            xPushed,
                            PrevPositions[nodeIdx],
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
                        BodyContactSlots[baseIdx + s] = existing;
                        Positions[nodeIdx] = xFinal;
                        return;
                    }

                    sameKeyDifferentNormalSlot = s;
                    break;
                }
            }

            if (sameKeyDifferentNormalSlot >= 0)
            {
                BodyContactFrictionSlot oldSlot = BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot];
                float3 xReleased = BodySdfCollision.ReleaseFrictionNonPenetrating(xPushed, oldSlot.AccumulatedFrictionApplied, n);

                float3 freshFriction = float3.zero;
                float3 xFinal = BodySdfCollision.ApplyCoulombFrictionIncremental(
                    xReleased,
                    PrevPositions[nodeIdx],
                    bodyDisplacement,
                    n,
                    pushout,
                    ref freshFriction,
                    muStatic,
                    muDynamic);

                BodyContactSlots[baseIdx + sameKeyDifferentNormalSlot] = new BodyContactFrictionSlot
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
                Positions[nodeIdx] = xFinal;
                return;
            }

            int targetSlot;
            float3 xStart = xPushed;
            if (slotCount < PonytailState.MaxBodyContactSlotsPerNode)
            {
                targetSlot = slotCount;
                BodyContactSlotCounts[nodeIdx] = slotCount + 1;
            }
            else
            {
                targetSlot = FindEvictionSlot(baseIdx, slotCount);
                BodyContactFrictionSlot evicted = BodyContactSlots[baseIdx + targetSlot];
                xStart = BodySdfCollision.ReleaseFrictionNonPenetrating(xStart, evicted.AccumulatedFrictionApplied, n);
            }

            float3 newFriction = float3.zero;
            float3 xResolved = BodySdfCollision.ApplyCoulombFrictionIncremental(
                xStart,
                PrevPositions[nodeIdx],
                bodyDisplacement,
                n,
                pushout,
                ref newFriction,
                muStatic,
                muDynamic);

            BodyContactSlots[baseIdx + targetSlot] = new BodyContactFrictionSlot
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
            Positions[nodeIdx] = xResolved;
        }

        private void ReapplyStickyContactsForQuery(
            int nodeIdx,
            BodyContactKind contactKind,
            int subKey,
            float prevTau,
            float currTau,
            float3 queryPos,
            float contactMargin,
            float smoothMinK,
            float muStatic,
            float muDynamic)
        {
            int slotCount = BodyContactSlotCounts[nodeIdx];
            if (slotCount <= 0)
            {
                return;
            }

            int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
            int activePrimCount = math.clamp(BodySdfRigPair.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            float primStickyLimit = contactMargin + SurfaceStickyToleranceMeters + smoothMinK;
            bool evaluatedSample = false;
            SdfSample currentSample = default;
            float3 currentSampleNormal = float3.zero;

            for (int s = 0; s < slotCount; s++)
            {
                BodyContactFrictionSlot slot = BodyContactSlots[baseIdx + s];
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

                if (!BodySdfCollision.TryGetNearPrimitivePose(
                        BodySdfRigPair,
                        activePrimCount,
                        slot.PrimitiveIndex,
                        currTau,
                        queryPos,
                        primStickyLimit,
                        out SdfPrimitiveType primType,
                        out SdfPrimitivePose primPose))
                {
                    continue;
                }

                float3 primNormal = BodySdfEvaluator.EvaluatePrimitiveNormal(primType, primPose, queryPos);
                float primAlign = math.lengthsq(primNormal) > 0.5f ? (float)math.dot((double3)n, (double3)primNormal) : -1.0f;

                float effectiveAlign = primAlign;
                float3 updatedNormal = primAlign >= SameContactPlaneCosThreshold ? primNormal : n;

                if (effectiveAlign < SameContactPlaneCosThreshold && smoothMinK > 1.0e-6f)
                {
                    if (!evaluatedSample)
                    {
                        currentSample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, queryPos);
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
                float3 dispQueryPos = contactKind == BodyContactKind.Node ? Positions[nodeIdx] : queryPos;
                float3 bodyDisp = BodySdfCollision.EvaluateStickyBodyDisplacement(
                    BodySdfRigPair,
                    slot.PrimitiveIndex,
                    primPose,
                    prevTau,
                    dispQueryPos,
                    slot.BodyDisplacement);

                float3 frictionApplied = slot.AccumulatedFrictionApplied;
                float3 xFinal = BodySdfCollision.ApplyCoulombFrictionIncremental(
                    Positions[nodeIdx],
                    PrevPositions[nodeIdx],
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
                BodyContactSlots[baseIdx + s] = slot;
                Positions[nodeIdx] = xFinal;
            }
        }

        private void ReleaseInactiveContactsForNode(
            int nodeIdx,
            float prevTau,
            float currTau,
            float contactMargin,
            float muStatic,
            float muDynamic)
        {
            int slotCount = BodyContactSlotCounts[nodeIdx];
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
                BodyContactFrictionSlot slot = BodyContactSlots[baseIdx + readIdx];
                if (slot.ActiveInCurrentPass != 0)
                {
                    if (writeIdx != readIdx)
                    {
                        BodyContactSlots[baseIdx + writeIdx] = slot;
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
                BodyContactSlots[baseIdx + clearIdx] = BodyContactFrictionSlot.Empty;
            }

            BodyContactSlotCounts[nodeIdx] = writeIdx;

            if (math.lengthsq(totalRelease) <= ReleaseEpsilonSq)
            {
                return;
            }

            int clampIters = writeIdx > 1 ? 4 : 1;
            for (int iter = 0; iter < clampIters; iter++)
            {
                bool clamped = false;
                for (int a = 0; a < writeIdx; a++)
                {
                    double3 activeN = CosseratMath.NormalizeVec3D((double3)BodyContactSlots[baseIdx + a].Normal, double3.zero);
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

            float3 xCandidate = (float3)((double3)Positions[nodeIdx] + totalRelease);

            float dCand = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, xCandidate);
            if (math.isfinite(dCand) && dCand < contactMargin)
            {
                SdfSample candSample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, xCandidate);
                double candPen = (double)contactMargin - (double)candSample.Distance;
                if (candPen > 0.0 && math.isfinite(candPen))
                {
                    double3 safeN = CosseratMath.NormalizeVec3D((double3)candSample.Normal, double3.zero);
                    xCandidate = (float3)((double3)xCandidate + safeN * candPen);
                }
            }

            // 残存アクティブ接触の摩擦コーンを同パス内で即時再検証し、Managed 版と完全同期させる
            if (writeIdx > 0)
            {
                bool anyActiveReapplied = false;
                int coneIters = writeIdx > 1 ? 4 : 1;
                for (int iter = 0; iter < coneIters; iter++)
                {
                    double3 iterStart = (double3)xCandidate;
                    for (int a = 0; a < writeIdx; a++)
                    {
                        BodyContactFrictionSlot activeSlot = BodyContactSlots[baseIdx + a];
                        float3 activeN = CosseratMath.NormalizeVec3DoubleToFloat(activeSlot.Normal, float3.zero);
                        bool validNormal = math.all(math.isfinite(activeN)) && math.lengthsq(activeN) > 0.5f;

                        float3 activeFriction = activeSlot.AccumulatedFrictionApplied;
                        xCandidate = BodySdfCollision.ApplyCoulombFrictionIncremental(
                            xCandidate,
                            PrevPositions[nodeIdx],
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
                        BodyContactSlots[baseIdx + a] = activeSlot;
                        anyActiveReapplied = true;
                    }

                    if (math.lengthsq((double3)xCandidate - iterStart) <= ReleaseEpsilonSq)
                    {
                        break;
                    }
                }

                if (anyActiveReapplied)
                {
                    float dAfterReapply = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, xCandidate);
                    if (math.isfinite(dAfterReapply) && dAfterReapply < contactMargin)
                    {
                        SdfSample afterSample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, xCandidate);
                        double afterPen = (double)contactMargin - (double)afterSample.Distance;
                        if (afterPen > 0.0 && math.isfinite(afterPen))
                        {
                            double3 safeAfterN = CosseratMath.NormalizeVec3D((double3)afterSample.Normal, double3.zero);
                            xCandidate = (float3)((double3)xCandidate + safeAfterN * afterPen);
                        }
                    }
                }
            }

            Positions[nodeIdx] = xCandidate;
        }

        private void ReleaseAllBodyContacts()
        {
            for (int nodeIdx = 0; nodeIdx < TotalNodeCount; nodeIdx++)
            {
                int slotCount = BodyContactSlotCounts[nodeIdx];
                if (slotCount <= 0)
                {
                    continue;
                }

                int baseIdx = nodeIdx * PonytailState.MaxBodyContactSlotsPerNode;
                float3 totalRelease = float3.zero;
                for (int s = 0; s < slotCount; s++)
                {
                    float3 f = BodyContactSlots[baseIdx + s].AccumulatedFrictionApplied;
                    if (math.all(math.isfinite(f)))
                    {
                        totalRelease += f;
                    }

                    BodyContactSlots[baseIdx + s] = BodyContactFrictionSlot.Empty;
                }

                BodyContactSlotCounts[nodeIdx] = 0;
                if (InvMasses[nodeIdx] > 0.0f && math.lengthsq(totalRelease) > ReleaseEpsilonSq)
                {
                    Positions[nodeIdx] += totalRelease;
                }
            }
        }

        private int FindEvictionSlot(int baseIdx, int slotCount)
        {
            int bestSlot = 0;
            bool bestWasInactive = BodyContactSlots[baseIdx].ActiveInCurrentPass == 0;
            float bestPush = BodyContactSlots[baseIdx].AccumulatedPushout;

            for (int s = 1; s < slotCount; s++)
            {
                BodyContactFrictionSlot candidate = BodyContactSlots[baseIdx + s];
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

        private FinalConstraintViolationFlags CheckFinalViolationsEarlyOut(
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
                HasRepulsionViolation = hasRodRepulsion && HasExcessiveOverlap(FinalRepulsionMaxOverlapRatio, 2)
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
                v.MaxRepulsionOverlapRatio = ComputeMaxPairwiseOverlapRatio(2);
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

        private bool ApplyRodRepulsionSplitImpulse(float relaxation)
        {
            for (int i = 0; i < TotalNodeCount; i++)
            {
                Step45SplitImpulseBeforePositions[i] = Positions[i];
            }

            bool moved = ProjectRodRepulsion(relaxation);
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

        private static int HashCell(int3 cell)
        {
            unchecked
            {
                int h = (cell.x * 73856093) ^ (cell.y * 19349663) ^ (cell.z * 83492791);
                return h & HashMask;
            }
        }
    }
}
