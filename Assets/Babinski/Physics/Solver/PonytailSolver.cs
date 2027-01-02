using System;
using System.Runtime.CompilerServices;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

[assembly: InternalsVisibleTo("Babinski.Physics.Tests")]

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// Step 4.5 共存ループ途中の early-out 判定専用フラグ構造体（最大値フィールドを持たないため LastFinalViolations へ代入不可）。
    /// </summary>
    internal struct FinalConstraintViolationFlags
    {
        public bool HasLengthViolation;
        public bool HasBodySdfViolation;
        public bool HasDynamicSphereViolation;
        public bool HasRepulsionViolation;

        public bool AllSatisfied =>
            !HasLengthViolation &&
            !HasBodySdfViolation &&
            !HasDynamicSphereViolation &&
            !HasRepulsionViolation;
    }

    /// <summary>
    /// サブステップ終了時に実測した4制約（長さ・ボディ SDF・動的球・ロッド間反発）の残存違反量（Zero-GC）。
    /// </summary>
    public struct FinalConstraintViolations
    {
        public float MaxRodTotalLengthRelError;
        public float MaxSegmentLengthRelError;
        public float MaxBodySdfNodePenetration;
        public float MaxBodySdfMidpointPenetration;
        public float MaxDynamicSpherePenetration;
        public float MaxRepulsionOverlapRatio;
        public bool HasLengthViolation;
        public bool HasBodySdfViolation;
        public bool HasDynamicSphereViolation;
        public bool HasRepulsionViolation;

        public bool AllSatisfied =>
            !HasLengthViolation &&
            !HasBodySdfViolation &&
            !HasDynamicSphereViolation &&
            !HasRepulsionViolation;
    }

    /// <summary>
    /// <see cref="SolverExecutionMode.BurstParallelFor"/> 実行時に選択されたディスパッチ経路（境界・フォールバック検証用）。
    /// </summary>
    internal enum BurstParallelDispatchPath : byte
    {
        None = 0,
        SingleJobFallback = 1,
        ParallelFor = 2
    }

    /// <summary>
    /// Babinski 物理コアの XPBD + Cosserat Rod 固定サブステップソルバ（UnityEngine 非依存）。
    /// 弾性制約・異方性空気抵抗・Smooth-Min ボディ SDF 衝突・クーロン摩擦・ロッド間体積保存・Stage 2 フックを統合実行する。
    /// 既定で <see cref="SolverExecutionMode.BurstParallelFor"/>（<c>IJobParallelFor</c> ロッド並列、<c>RodCount &lt; 4</c> は単一 <see cref="PonytailSubstepBurstJob"/> へ自動フォールバック）を使用し、
    /// <see cref="SolverExecutionMode.BurstJob"/> および数値等価性監査向けの <see cref="SolverExecutionMode.Managed"/> 経路も切替可能に保持する。
    /// </summary>
    public sealed class PonytailSolver : IDisposable
    {
        private const float StepCountEpsilon = 1.0e-5f;
        private const int ElasticSubIterationsPerConstraintIteration = 6;
        private const float StrictPolishRodTriggerRelError = 0.0045f;
        private const float StrictPolishSegmentTriggerRelError = 0.050f;
        private const float FinalSdfViolationToleranceMeters = 5.0e-4f;
        private const float FinalMidpointSdfViolationToleranceMeters = 1.0e-3f;
        private const float FinalDynamicSphereViolationToleranceMeters = 5.0e-4f;
        private const float FinalRepulsionMaxOverlapRatio = 0.45f;
        private const int MaxFinalCoexistencePasses = 4;
        internal const int MinParallelForRodCount = 4;
        private const int MaxQueuedSubstepsPerFlush = 16;

        private readonly Allocator _allocator;

        public PonytailState State { get; private set; }
        public HairProfile Profile { get; private set; }
        public SolverConfig Config { get; private set; }

        /// <summary>サブステップの実行バックエンド（既定: BurstCompile 対応 IJobParallelFor ロッド並列、RodCount &lt; 4 は単一 IJob へ自動フォールバック）。</summary>
        public SolverExecutionMode ExecutionMode { get; set; }

        /// <summary><see cref="SolverExecutionMode.BurstParallelFor"/> 実行時の innerloopBatchCount（既定: 1）。</summary>
        public int ParallelForBatchCount { get; set; } = 1;

        /// <summary>直近の <see cref="StepSubsteps"/> で選択された BurstParallelFor ディスパッチ経路（テスト監査用）。</summary>
        internal BurstParallelDispatchPath LastBurstParallelDispatchPath { get; private set; }

        /// <summary>固定サブステップ用の時間アキュムレータ [s]。</summary>
        public float TimeAccumulator { get; private set; }

        /// <summary>累積シミュレーション時間 [s]。</summary>
        public double TotalSimulatedTime { get; private set; }

        /// <summary>直近の StepFrame / StepSubsteps で実行したサブステップ回数。</summary>
        public int LastSubstepCount { get; private set; }

        /// <summary>直近のサブステップで補間評価された TieFrame。</summary>
        public TieFrame LastEvaluatedTieFrame { get; private set; }

        /// <summary>直近のサブステップ終了時に実測された4制約の残存違反状態。</summary>
        public FinalConstraintViolations LastFinalViolations { get; private set; }

        /// <summary>Step 4.5 共存保証ループ診断カウンタの有効化フラグ（既定 false、挙動変更ゼロ）。</summary>
        public bool EnableStep45Diagnostics { get; set; }

        /// <summary>累積された Step 4.5 診断カウンタ。</summary>
        public Step45DiagnosticsNative Step45Diagnostics
        {
            get
            {
                EnsureNotDisposed();
                return State.Step45DiagnosticsBuffer[0];
            }
        }

        /// <summary>Step 4.5 診断カウンタをゼロクリアする。</summary>
        public void ResetStep45Diagnostics()
        {
            EnsureNotDisposed();
            State.ResetStep45Diagnostics();
        }

        /// <summary>PR 93-C: ロッド間反発 Pass 2 実行方式（既定: NearPairCache / 0-ULP 保証）。</summary>
        internal RepulsionPass2Mode RepulsionPass2Mode { get; set; } = RepulsionPass2Mode.NearPairCache;

        /// <summary>PR 93-C: ロッド間反発 Pass-2 統計カウンタの有効化フラグ（既定 false、挙動変更ゼロ）。</summary>
        internal bool EnableRepulsionDiagnostics { get; set; }

        /// <summary>累積されたロッド間反発 Pass-2 統計カウンタ。</summary>
        internal RepulsionPass2StatsNative RepulsionDiagnostics
        {
            get
            {
                EnsureNotDisposed();
                return State.RepulsionDiagnosticsBuffer[0];
            }
        }

        /// <summary>ロッド間反発 Pass-2 診断カウンタをゼロクリアする。</summary>
        internal void ResetRepulsionDiagnostics()
        {
            EnsureNotDisposed();
            State.ResetRepulsionDiagnostics();
        }

        public bool IsDisposed { get; private set; }

        /// <summary>
        /// ソルバを初期化する。
        /// Burst Job は <see cref="Allocator.Temp"/> を受け付けず、<see cref="Allocator.TempJob"/> は 4 フレーム寿命上限のため
        /// 複数フレーム生存するソルバ状態に適さないことから、いずれも Job 安全な
        /// <see cref="Allocator.Persistent"/> で確保する（<see cref="Dispose"/> で確実に解放される）。
        /// </summary>
        public PonytailSolver(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame initialTieFrame,
            Allocator allocator = Allocator.Persistent,
            SolverExecutionMode executionMode = SolverExecutionMode.BurstParallelFor)
        {
            _allocator = (allocator == Allocator.Temp || allocator == Allocator.TempJob)
                ? Allocator.Persistent
                : allocator;
            ExecutionMode = executionMode;
            Profile = profile.Sanitized();
            Config = config.Sanitized();
            State = new PonytailState(Profile, _allocator);
            State.ResetPose(initialTieFrame);
            LastEvaluatedTieFrame = initialTieFrame;
        }

        /// <summary>
        /// HairProfile を更新する。本数・節数が同一なら Zero-GC で物理パラメータのみ再計算する。
        /// </summary>
        public void UpdateProfile(in HairProfile rawProfile, in TieFrame fallbackResetFrame = default)
        {
            EnsureNotDisposed();
            HairProfile next = rawProfile.Sanitized();

            bool topologyChanged = next.RodCount != Profile.RodCount || next.SegmentsPerRod != Profile.SegmentsPerRod;

            if (topologyChanged)
            {
                PonytailState nextState = new PonytailState(next, _allocator);
                State.Dispose();
                State = nextState;
                Profile = next;
                TieFrame frame = math.lengthsq(fallbackResetFrame.Rotation.value) > 0.0f
                    ? fallbackResetFrame
                    : LastEvaluatedTieFrame;
                TimeAccumulator = 0.0f;
                TotalSimulatedTime = 0.0;
                LastSubstepCount = 0;
                LastEvaluatedTieFrame = frame;
                LastFinalViolations = default;
                LastBurstParallelDispatchPath = BurstParallelDispatchPath.None;
                State.ResetPose(frame);
            }
            else
            {
                Profile = next;
                State.ApplyProfileParameters(Profile);
            }
        }

        public void UpdateConfig(in SolverConfig rawConfig)
        {
            EnsureNotDisposed();
            Config = rawConfig.Sanitized();
        }

        public void Reset(in TieFrame tieFrame, NativeArray<float3> customRootOffsets = default)
        {
            EnsureNotDisposed();
            TimeAccumulator = 0.0f;
            TotalSimulatedTime = 0.0;
            LastSubstepCount = 0;
            LastEvaluatedTieFrame = tieFrame;
            LastFinalViolations = default;
            LastBurstParallelDispatchPath = BurstParallelDispatchPath.None;
            State.ResetPose(tieFrame, customRootOffsets);
        }

        /// <summary>
        /// LateUpdate 等から呼ばれるフレーム同期エントリ。
        /// 固定サブステップ刻み（既定 1/960 s）でアキュムレータを消化し、各ステップで境界条件を補間する。
        /// </summary>
        public int StepFrame(
            float frameDeltaTime,
            in TieFramePair tieFramePair,
            in BodySdfRigPair bodySdfRigPair,
            in WindField windField,
            in Stage2Input stage2Input)
        {
            EnsureNotDisposed();
            ValidateTieFramePair(tieFramePair);

            if (frameDeltaTime <= 0.0f || !math.isfinite(frameDeltaTime))
            {
                LastSubstepCount = 0;
                return 0;
            }

            double dt = Config.FixedSubstepDt;
            double accumulated = (double)TimeAccumulator + frameDeltaTime;

            // クランプ前に double で比較し、極大な frameDeltaTime による int オーバーフローを防止する
            double rawStepsDouble = math.floor((accumulated + dt * StepCountEpsilon) / dt);
            if (rawStepsDouble < 1.0)
            {
                TimeAccumulator = (float)accumulated;
                LastSubstepCount = 0;
                return 0;
            }

            int maxSteps = Config.MaxSubstepsPerFrame;
            int clampedSteps;
            if (rawStepsDouble > maxSteps)
            {
                clampedSteps = maxSteps;
                // スパイク後の遅延蓄積（spiral of death）を防ぐため残余を1サブステップ未満へ切り捨てる
                double remainder = accumulated - clampedSteps * dt;
                TimeAccumulator = (float)math.clamp(remainder, 0.0, dt * 0.999);
            }
            else
            {
                clampedSteps = (int)rawStepsDouble;
                TimeAccumulator = (float)math.max(0.0, accumulated - clampedSteps * dt);
            }

            StepSubsteps(clampedSteps, Config.FixedSubstepDt, tieFramePair, bodySdfRigPair, windField, stage2Input);
            return clampedSteps;
        }

        /// <summary>
        /// 指定回数だけ固定サブステップを直接実行する（NUnit ベンチマーク・決定論テスト用）。
        /// </summary>
        public void StepSubsteps(
            int substepCount,
            float dt,
            in TieFramePair tieFramePair,
            in BodySdfRigPair bodySdfRigPair,
            in WindField windField,
            in Stage2Input stage2Input)
        {
            EnsureNotDisposed();
            ValidateTieFramePair(tieFramePair);

            if (substepCount <= 0 || dt <= 0.0f || !math.isfinite(dt))
            {
                LastSubstepCount = 0;
                LastBurstParallelDispatchPath = BurstParallelDispatchPath.None;
                return;
            }

            LastSubstepCount = substepCount;

            if (ExecutionMode == SolverExecutionMode.BurstJob)
            {
                LastBurstParallelDispatchPath = BurstParallelDispatchPath.None;
                PonytailSubstepBurstJob job = CreateSubstepBurstJob(
                    substepCount,
                    dt,
                    tieFramePair,
                    bodySdfRigPair,
                    windField,
                    stage2Input);

                job.Run();

                LastFinalViolations = ConvertFromNative(State.LastFinalViolationsBuffer[0]);
                LastEvaluatedTieFrame = tieFramePair.Evaluate(1.0f);
                for (int k = 0; k < substepCount; k++)
                {
                    TotalSimulatedTime += dt;
                }

                return;
            }

            if (ExecutionMode == SolverExecutionMode.BurstParallelFor)
            {
                if (State.RodCount < MinParallelForRodCount)
                {
                    PonytailSubstepBurstJob fallbackJob = CreateSubstepBurstJob(
                        substepCount,
                        dt,
                        tieFramePair,
                        bodySdfRigPair,
                        windField,
                        stage2Input);

                    LastBurstParallelDispatchPath = BurstParallelDispatchPath.SingleJobFallback;
                    fallbackJob.Run();
                }
                else
                {
                    ValidateCompliancesForBurstJob(State, Config.RootOrientationCompliance);
                    LastBurstParallelDispatchPath = BurstParallelDispatchPath.ParallelFor;
                    NativeArray<float3> rootOffsets = ResolveJobSafeRootOffsets(tieFramePair.RodRootOffsets);
                    int batchCount = math.clamp(ParallelForBatchCount, 1, State.RodCount);
                    int iterations = Config.ConstraintIterations;
                    float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;
                    byte collectDiagByte = EnableStep45Diagnostics ? (byte)1 : (byte)0;
                    HairProfile pfProfile = Profile;
                    SolverConfig pfConfig = Config;
                    JobHandle handle = default;

                    for (int k = 1; k <= substepCount; k++)
                    {
                        float prevTau = (float)(k - 1) / substepCount;
                        float currTau = (float)k / substepCount;
                        float substepTimeOffset = (k - 1) * dt;
                        byte recordFinalByte = (k == substepCount) ? (byte)1 : (byte)0;

                        handle = new PonytailSubstepPrepJob
                        {
                            RodCount = State.RodCount,
                            PrevTau = prevTau,
                            CurrTau = currTau,
                            Profile = pfProfile,
                            Config = pfConfig,
                            TiePrevPosition = tieFramePair.PrevPosition,
                            TieCurrPosition = tieFramePair.CurrPosition,
                            TiePrevRotation = tieFramePair.PrevRotation,
                            TieCurrRotation = tieFramePair.CurrRotation,
                            BodySdfRigPair = bodySdfRigPair,
                            Stage2Input = stage2Input,
                            EvalCache = State.SubstepEvalCacheBuffer,
                            LambdaRootOrientation = State.LambdaRootOrientation,
                            LambdaGrabPin = State.LambdaGrabPin,
                            GrabPinTensionsNewtons = State.GrabPinTensionsNewtons,
                            GrabPinSlipped = State.GrabPinSlipped
                        }.Schedule(handle);

                        handle = new PonytailSubstepClearAndPredictParallelJob
                        {
                            RodCount = State.RodCount,
                            SegmentsPerRod = State.SegmentsPerRod,
                            NodesPerRod = State.NodesPerRod,
                            TotalNodeCount = State.TotalNodeCount,
                            TotalSegmentCount = State.TotalSegmentCount,
                            Dt = dt,
                            SubstepTimeOffset = substepTimeOffset,
                            Profile = pfProfile,
                            Config = pfConfig,
                            WindField = windField,
                            EvalCache = State.SubstepEvalCacheBuffer,
                            InvMasses = State.InvMasses,
                            RodRootOffsets = rootOffsets,
                            Positions = State.Positions,
                            PrevPositions = State.PrevPositions,
                            Velocities = State.Velocities,
                            StrictDistancePositionDeltas = State.StrictDistancePositionDeltas,
                            Orientations = State.Orientations,
                            PrevOrientations = State.PrevOrientations,
                            AngularVelocities = State.AngularVelocities,
                            LambdaStretchShear = State.LambdaStretchShear,
                            LambdaBendTwist = State.LambdaBendTwist,
                            LambdaRootOrientation = State.LambdaRootOrientation,
                            BodyContactSlots = State.BodyContactSlots,
                            BodyContactSlotCounts = State.BodyContactSlotCounts,
                            SpatialHashContactCounts = State.SpatialHashContactCounts,
                            SdfSafeSphereNodes = State.SdfSafeSphereNodes,
                            SdfSafeSphereMidpoints = State.SdfSafeSphereMidpoints
                        }.Schedule(State.RodCount, batchCount, handle);

                        for (int iter = 0; iter < iterations; iter++)
                        {
                            handle = new PonytailSubstepCrossRodConstraintsJob
                            {
                                RodCount = State.RodCount,
                                SegmentsPerRod = State.SegmentsPerRod,
                                NodesPerRod = State.NodesPerRod,
                                TotalNodeCount = State.TotalNodeCount,
                                TotalSegmentCount = State.TotalSegmentCount,
                                MaxCollisionRadius = State.MaxCollisionRadius,
                                Dt = dt,
                                CurrTau = currTau,
                                RepulsionRelaxation = repulsionRelaxation,
                                ApplyCohesionViscosity = iter == 0 ? (byte)1 : (byte)0,
                                Profile = pfProfile,
                                Config = pfConfig,
                                Stage2Input = stage2Input,
                                Positions = State.Positions,
                                PrevPositions = State.PrevPositions,
                                InvMasses = State.InvMasses,
                                CollisionRadii = State.CollisionRadii,
                                LambdaGrabPin = State.LambdaGrabPin,
                                GrabPinTensionsNewtons = State.GrabPinTensionsNewtons,
                                GrabPinSlipped = State.GrabPinSlipped,
                                SpatialHashHeads = State.SpatialHashHeads,
                                SpatialHashNext = State.SpatialHashNext,
                                SpatialHashCellCoords = State.SpatialHashCellCoords,
                                SpatialHashContactCounts = State.SpatialHashContactCounts,
                                RepulsionPass2Mode = RepulsionPass2Mode,
                                EnableRepulsionDiagnostics = EnableRepulsionDiagnostics ? (byte)1 : (byte)0,
                                RepulsionPairCache = State.RepulsionPairCache,
                                RepulsionPass2RollbackPositions = State.RepulsionPass2RollbackPositions,
                                RepulsionDiagnosticsBuffer = State.RepulsionDiagnosticsBuffer,
                                CohesionScratchWeights = State.CohesionScratchWeights,
                                CohesionScratchDeltas = State.CohesionScratchDeltas
                            }.Schedule(handle);

                            handle = new PonytailSubstepRodConstraintsParallelJob
                            {
                                RodCount = State.RodCount,
                                SegmentsPerRod = State.SegmentsPerRod,
                                NodesPerRod = State.NodesPerRod,
                                TotalNodeCount = State.TotalNodeCount,
                                TotalSegmentCount = State.TotalSegmentCount,
                                SegmentLength = State.SegmentLength,
                                Dt = dt,
                                PrevTau = prevTau,
                                CurrTau = currTau,
                                ElasticSubIterations = ElasticSubIterationsPerConstraintIteration,
                                Config = pfConfig,
                                Stage2Input = stage2Input,
                                EvalCache = State.SubstepEvalCacheBuffer,
                                PrevPositions = State.PrevPositions,
                                InvMasses = State.InvMasses,
                                CollisionRadii = State.CollisionRadii,
                                PrevOrientations = State.PrevOrientations,
                                RestDarboux = State.RestDarboux,
                                InvInertias = State.InvInertias,
                                BendCompliances = State.BendCompliances,
                                TwistCompliances = State.TwistCompliances,
                                Positions = State.Positions,
                                Orientations = State.Orientations,
                                LambdaStretchShear = State.LambdaStretchShear,
                                LambdaBendTwist = State.LambdaBendTwist,
                                LambdaRootOrientation = State.LambdaRootOrientation,
                                BodyContactSlots = State.BodyContactSlots,
                                BodyContactSlotCounts = State.BodyContactSlotCounts,
                                SdfSafeSphereNodes = State.SdfSafeSphereNodes,
                                SdfSafeSphereMidpoints = State.SdfSafeSphereMidpoints,
                                StretchScratchDirs = State.StretchScratchDirs,
                                StretchScratchDiag = State.StretchScratchDiag,
                                StretchScratchUpper = State.StretchScratchUpper,
                                StretchScratchRhs = State.StretchScratchRhs,
                                BendScratchLower = State.BendScratchLower,
                                BendScratchDiag = State.BendScratchDiag,
                                BendScratchUpper = State.BendScratchUpper,
                                BendScratchRhs = State.BendScratchRhs,
                                BendScratchRefRotations = State.BendScratchRefRotations,
                                BendScratchDeltaThetas = State.BendScratchDeltaThetas,
                                PerRodBodySdfResults = State.PerRodBodySdfResults
                            }.Schedule(State.RodCount, batchCount, handle);
                        }

                        handle = new PonytailSubstepStep45CoexistenceJob
                        {
                            RodCount = State.RodCount,
                            SegmentsPerRod = State.SegmentsPerRod,
                            NodesPerRod = State.NodesPerRod,
                            TotalNodeCount = State.TotalNodeCount,
                            TotalSegmentCount = State.TotalSegmentCount,
                            SegmentLength = State.SegmentLength,
                            MaxCollisionRadius = State.MaxCollisionRadius,
                            Dt = dt,
                            PrevTau = prevTau,
                            CurrTau = currTau,
                            RecordFinalViolations = recordFinalByte,
                            EnableStep45Diagnostics = collectDiagByte,
                            Profile = pfProfile,
                            Config = pfConfig,
                            Stage2Input = stage2Input,
                            EvalCache = State.SubstepEvalCacheBuffer,
                            PerRodBodySdfResults = State.PerRodBodySdfResults,
                            InvMasses = State.InvMasses,
                            CollisionRadii = State.CollisionRadii,
                            Orientations = State.Orientations,
                            Positions = State.Positions,
                            PrevPositions = State.PrevPositions,
                            Step45SplitImpulseBeforePositions = State.Step45SplitImpulseBeforePositions,
                            StrictDistancePositionDeltas = State.StrictDistancePositionDeltas,
                            BodyContactSlots = State.BodyContactSlots,
                            BodyContactSlotCounts = State.BodyContactSlotCounts,
                            SpatialHashHeads = State.SpatialHashHeads,
                            SpatialHashNext = State.SpatialHashNext,
                            SpatialHashCellCoords = State.SpatialHashCellCoords,
                            SpatialHashContactCounts = State.SpatialHashContactCounts,
                            RepulsionPass2Mode = RepulsionPass2Mode,
                            EnableRepulsionDiagnostics = EnableRepulsionDiagnostics ? (byte)1 : (byte)0,
                            RepulsionPairCache = State.RepulsionPairCache,
                            RepulsionPass2RollbackPositions = State.RepulsionPass2RollbackPositions,
                            RepulsionDiagnosticsBuffer = State.RepulsionDiagnosticsBuffer,
                            SdfSafeSphereNodes = State.SdfSafeSphereNodes,
                            SdfSafeSphereMidpoints = State.SdfSafeSphereMidpoints,
                            LastFinalViolationsBuffer = State.LastFinalViolationsBuffer,
                            Step45DiagnosticsBuffer = State.Step45DiagnosticsBuffer
                        }.Schedule(handle);

                        handle = new PonytailSubstepVelocityUpdateParallelJob
                        {
                            SegmentsPerRod = State.SegmentsPerRod,
                            NodesPerRod = State.NodesPerRod,
                            Dt = dt,
                            Config = pfConfig,
                            Positions = State.Positions,
                            PrevPositions = State.PrevPositions,
                            PrevOrientations = State.PrevOrientations,
                            Velocities = State.Velocities,
                            Orientations = State.Orientations,
                            AngularVelocities = State.AngularVelocities
                        }.Schedule(State.RodCount, batchCount, handle);

                        if ((k % MaxQueuedSubstepsPerFlush) == 0 || k == substepCount)
                        {
                            handle.Complete();
                            handle = default;
                        }
                    }
                }

                // Step 4.5 最終共存保証ループはサブステップループ内の PonytailSubstepStep45CoexistenceJob が
                // ExecuteStep45Coexistence をそのまま呼ぶため、ループ外の追加ポストパスは存在しない。
                // また TotalSimulatedTime は Managed / BurstJob と同じ丸め順序（毎サブステップ += dt）で加算し 0-ULP 一致を維持する。
                LastFinalViolations = ConvertFromNative(State.LastFinalViolationsBuffer[0]);
                LastEvaluatedTieFrame = tieFramePair.Evaluate(1.0f);
                for (int k = 0; k < substepCount; k++)
                {
                    TotalSimulatedTime += dt;
                }

                return;
            }

            LastBurstParallelDispatchPath = BurstParallelDispatchPath.None;
            // Managed / BurstJob ともに同一の非例外共通カーネル ExecuteSingleSubstep を呼ぶため、
            // 事前検証で NaN / -Infinity コンプライアンスに対する ArgumentException 契約を維持する。
            ValidateCompliancesForBurstJob(State, Config.RootOrientationCompliance);

            PonytailStateBuffers buffers = State.AsBuffers(tieFramePair.RodRootOffsets);
            buffers.RepulsionPass2Mode = RepulsionPass2Mode;
            buffers.EnableRepulsionDiagnostics = EnableRepulsionDiagnostics ? (byte)1 : (byte)0;
            HairProfile profile = Profile;
            SolverConfig config = Config;
            bool collectDiag = EnableStep45Diagnostics;
            Step45DiagnosticsNative step45Diag = collectDiag ? State.Step45DiagnosticsBuffer[0] : default;

            for (int k = 1; k <= substepCount; k++)
            {
                float prevTau = (float)(k - 1) / substepCount;
                float currTau = (float)k / substepCount;
                float substepTimeOffset = (k - 1) * dt;
                bool recordFinalViolations = k == substepCount;
                TieFrame prevTie = tieFramePair.Evaluate(prevTau);
                TieFrame currTie = tieFramePair.Evaluate(currTau);
                LastEvaluatedTieFrame = currTie;
                TotalSimulatedTime += dt;

                ExecuteSingleSubstep(
                    ref buffers,
                    in profile,
                    in config,
                    in prevTie,
                    in currTie,
                    in bodySdfRigPair,
                    in windField,
                    in stage2Input,
                    dt,
                    prevTau,
                    currTau,
                    substepTimeOffset,
                    recordFinalViolations,
                    collectDiag,
                    ref step45Diag,
                    out FinalConstraintViolationsNative finalViolations);

                if (recordFinalViolations)
                {
                    LastFinalViolations = ConvertFromNative(finalViolations);
                }
            }

            if (collectDiag)
            {
                State.Step45DiagnosticsBuffer[0] = step45Diag;
            }
        }

        /// <summary>
        /// 現在の State・Profile・Config とフレーム入力から、Run() / Schedule() 双方で実行可能な
        /// BurstCompile 対応 <see cref="PonytailSubstepBurstJob"/> を構築する（Zero-GC）。
        /// </summary>
        /// <remarks>
        /// <para>
        /// (a) コンプライアンス事前検証のスキップ意図:
        /// <paramref name="substepCount"/> &lt;= 0、または <paramref name="dt"/> &lt;= 0.0f / 非有限のとき、
        /// <see cref="PonytailSubstepBurstJob.Execute"/> はサブステップを実行せず早期 return する no-op となる。
        /// <see cref="SolverExecutionMode.Managed"/> 側の <see cref="StepSubsteps"/> も同一条件で早期 return するため、
        /// Managed / Burst 間で例外契約を整合させる目的で、実サブステップを実行する条件
        /// （<c>substepCount &gt; 0 &amp;&amp; dt &gt; 0.0f &amp;&amp; math.isfinite(dt)</c>）を満たす場合のみ
        /// <see cref="ValidateCompliancesForBurstJob"/> を実行する。
        /// （<c>EnsureNotDisposed()</c> および <c>ValidateTieFramePair(tieFramePair)</c> は no-op 条件でも常に先行検証される。）
        /// </para>
        /// <para>
        /// (b) 非同期 <c>job.Schedule()</c> 利用時の寿命契約:
        /// 返却される Job は <see cref="State"/> 所有の <c>NativeArray</c> 群（粒子・姿勢・ラグランジュ乗数・空間ハッシュ・
        /// スクラッチ・<c>WorkingRodRootOffsets</c>・<c>LastFinalViolationsBuffer</c> 等）を直接参照する。
        /// <c>job.Schedule()</c> で非同期実行する場合、返された <see cref="JobHandle"/> に対して <c>handle.Complete()</c> が完了するまで、
        /// 同一 <see cref="PonytailSolver"/> インスタンスへの以下すべての操作を禁止する:
        /// 本メソッドの再呼び出し、<see cref="StepFrame"/> / <see cref="StepSubsteps"/>、<see cref="Reset"/>、
        /// <see cref="UpdateProfile"/>（および <see cref="UpdateConfig"/>・<see cref="State"/> バッファへの直接読み書き）、<see cref="Dispose"/>。
        /// なお直接 <c>Schedule()</c> → <c>Complete()</c> 経路では <see cref="LastSubstepCount"/>・<see cref="LastEvaluatedTieFrame"/>・
        /// <see cref="TotalSimulatedTime"/>・<see cref="LastFinalViolations"/> は自動更新されないため、完了後の違反量は
        /// <c>State.LastFinalViolationsBuffer[0]</c> から参照すること。
        /// </para>
        /// </remarks>
        public PonytailSubstepBurstJob CreateSubstepBurstJob(
            int substepCount,
            float dt,
            in TieFramePair tieFramePair,
            in BodySdfRigPair bodySdfRigPair,
            in WindField windField,
            in Stage2Input stage2Input)
        {
            EnsureNotDisposed();
            ValidateTieFramePair(tieFramePair);
            if (substepCount > 0 && dt > 0.0f && math.isfinite(dt))
            {
                ValidateCompliancesForBurstJob(State, Config.RootOrientationCompliance);
            }

            NativeArray<float3> rootOffsets = ResolveJobSafeRootOffsets(tieFramePair.RodRootOffsets);

            return new PonytailSubstepBurstJob
            {
                RodCount = State.RodCount,
                SegmentsPerRod = State.SegmentsPerRod,
                NodesPerRod = State.NodesPerRod,
                TotalNodeCount = State.TotalNodeCount,
                TotalSegmentCount = State.TotalSegmentCount,
                SegmentLength = State.SegmentLength,
                MaxCollisionRadius = State.MaxCollisionRadius,
                SubstepCount = substepCount,
                Dt = dt,

                Profile = Profile,
                Config = Config,
                TiePrevPosition = tieFramePair.PrevPosition,
                TieCurrPosition = tieFramePair.CurrPosition,
                TiePrevRotation = tieFramePair.PrevRotation,
                TieCurrRotation = tieFramePair.CurrRotation,
                BodySdfRigPair = bodySdfRigPair,
                WindField = windField,
                Stage2Input = stage2Input,

                Positions = State.Positions,
                PrevPositions = State.PrevPositions,
                Velocities = State.Velocities,
                InvMasses = State.InvMasses,
                CollisionRadii = State.CollisionRadii,
                Step45SplitImpulseBeforePositions = State.Step45SplitImpulseBeforePositions,
                StrictDistancePositionDeltas = State.StrictDistancePositionDeltas,
                LastFinalViolationsBuffer = State.LastFinalViolationsBuffer,
                EnableStep45Diagnostics = EnableStep45Diagnostics ? (byte)1 : (byte)0,
                Step45DiagnosticsSeed = State.Step45DiagnosticsBuffer.IsCreated && State.Step45DiagnosticsBuffer.Length > 0
                    ? State.Step45DiagnosticsBuffer[0]
                    : default,
                Step45DiagnosticsBuffer = State.Step45DiagnosticsBuffer,

                Orientations = State.Orientations,
                PrevOrientations = State.PrevOrientations,
                AngularVelocities = State.AngularVelocities,
                RestDarboux = State.RestDarboux,
                InvInertias = State.InvInertias,
                BendCompliances = State.BendCompliances,
                TwistCompliances = State.TwistCompliances,

                LambdaStretchShear = State.LambdaStretchShear,
                LambdaBendTwist = State.LambdaBendTwist,
                LambdaRootOrientation = State.LambdaRootOrientation,
                LambdaGrabPin = State.LambdaGrabPin,
                BodyContactSlots = State.BodyContactSlots,
                BodyContactSlotCounts = State.BodyContactSlotCounts,
                GrabPinTensionsNewtons = State.GrabPinTensionsNewtons,
                GrabPinSlipped = State.GrabPinSlipped,

                SpatialHashHeads = State.SpatialHashHeads,
                SpatialHashNext = State.SpatialHashNext,
                SpatialHashCellCoords = State.SpatialHashCellCoords,
                SpatialHashContactCounts = State.SpatialHashContactCounts,

                RepulsionPass2Mode = RepulsionPass2Mode,
                EnableRepulsionDiagnostics = EnableRepulsionDiagnostics ? (byte)1 : (byte)0,
                RepulsionPairCache = State.RepulsionPairCache,
                RepulsionPass2RollbackPositions = State.RepulsionPass2RollbackPositions,
                RepulsionDiagnosticsBuffer = State.RepulsionDiagnosticsBuffer,

                CohesionScratchWeights = State.CohesionScratchWeights,
                CohesionScratchDeltas = State.CohesionScratchDeltas,

                SdfSafeSphereNodes = State.SdfSafeSphereNodes,
                SdfSafeSphereMidpoints = State.SdfSafeSphereMidpoints,

                StretchScratchDirs = State.StretchScratchDirs,
                StretchScratchDiag = State.StretchScratchDiag,
                StretchScratchUpper = State.StretchScratchUpper,
                StretchScratchRhs = State.StretchScratchRhs,
                BendScratchLower = State.BendScratchLower,
                BendScratchDiag = State.BendScratchDiag,
                BendScratchUpper = State.BendScratchUpper,
                BendScratchRhs = State.BendScratchRhs,
                BendScratchRefRotations = State.BendScratchRefRotations,
                BendScratchDeltaThetas = State.BendScratchDeltaThetas,

                RodRootOffsets = rootOffsets
            };
        }

        /// <summary>
        /// 1 サブステップ分の物理更新・Step 4.5 共存保証ループ・最終違反計測を実行する共通カーネル（Burst 互換 / 非例外 / Zero-GC）。
        /// Managed（<see cref="StepSubsteps"/>）および <see cref="PonytailSubstepBurstJob"/> の双方から呼び出される。
        /// </summary>
        internal static void ExecuteSingleSubstep(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame prevTie,
            in TieFrame currTie,
            in BodySdfRigPair bodySdfRigPair,
            in WindField windField,
            in Stage2Input stage2Input,
            float dt,
            float prevTau,
            float currTau,
            float substepTimeOffset,
            bool recordFinalViolations,
            bool collectStep45Diagnostics,
            ref Step45DiagnosticsNative step45Diag,
            out FinalConstraintViolationsNative finalViolations)
        {
            finalViolations = default;

            // Step 1: 前状態退避・ラグランジュ乗数＆累積接触履歴ゼロクリア・非アクティブ掴みピンのリセット
            PonytailStateBuffers.ClearLagrangeMultipliers(ref buffers);
            Stage2Constraints.PrepareGrabPinsForSubstep(ref buffers, in stage2Input);

            int nodeCount = buffers.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                buffers.PrevPositions[i] = buffers.Positions[i];
            }

            int segCount = buffers.TotalSegmentCount;
            for (int j = 0; j < segCount; j++)
            {
                buffers.PrevOrientations[j] = buffers.Orientations[j];
            }

            // Step 2: 外力（重力＋異方性二次空気抵抗＋局所風速）と角速度による予測更新
            AnisotropicDrag.PredictParticlesAndOrientations(
                ref buffers,
                in profile,
                in config,
                in windField,
                dt,
                substepTimeOffset);

            // Step 3: 根元固定端（第0粒子を補間済み TieFrame 上へ完全固定）
            for (int r = 0; r < buffers.RodCount; r++)
            {
                int rootNodeIdx = buffers.GetNodeIndex(r, 0);
                buffers.Positions[rootNodeIdx] = currTie.TransformPoint(buffers.RodRootOffsets[r]);
            }

            // Step 4: XPBD 制約射影ループ
            // 同一サブステップ内で不変なボディ SDF プリミティブ姿勢を先頭で 1 回だけ事前補間する（毎点 SlerpExact 再計算の撤廃）
            bool hasBodySdf = bodySdfRigPair.PrimitiveCount > 0;
            EvaluatedBodySdfRig evaluatedBodySdf = hasBodySdf
                ? BodySdfEvaluator.Precompute(in bodySdfRigPair, prevTau, currTau)
                : default;
            if (hasBodySdf)
            {
                PonytailStateBuffers.InvalidateSdfSafeSpheres(ref buffers);
            }

            // 掴みピン・ロッド間反発（接触多重度ヤコビ正規化）→ 弾性制約（Root-to-Tip Stretch-Shear →
            // O(N) 三重対角 Axial Stretch → 完全 3x3 ブロック対称 SPD Bend-Twist/Root）→ 動的インタラクション球 → ボディ SDF 衝突。
            // 臨界減衰比 zeta ~ beta * sqrt(k) を硬さスライダー全域で一定に保つため、実効減衰比を 1 / sqrt(StiffnessScale) で正規化する
            // （標準 StiffnessScale = 1.0 では完全不変）。
            int iterations = config.ConstraintIterations;
            float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;
            float effectiveDampingBeta = (float)((double)config.ConstraintDampingBeta / math.sqrt(math.max((double)HairProfile.MinStiffnessScale, (double)profile.StiffnessScale)));
            BodySdfProjectionResult lastStep4Sdf = default;

            for (int iter = 0; iter < iterations; iter++)
            {
                Stage2Constraints.ProjectGrabPins(ref buffers, in stage2Input, dt, currTau);
                RodRepulsionConstraints.Project(ref buffers, in profile, in config, dt, repulsionRelaxation);
                if (iter == 0)
                {
                    HairCohesionViscosity.Apply(ref buffers, in profile, in config, dt);
                }

                for (int elasticSub = 0; elasticSub < ElasticSubIterationsPerConstraintIteration; elasticSub++)
                {
                    for (int r = 0; r < buffers.RodCount; r++)
                    {
                        CosseratRodConstraints.ProjectStretchShearRootToTip(ref buffers, r);
                        CosseratRodConstraints.SolveAxialStretchTridiagonal(ref buffers, r);
                        CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                            ref buffers,
                            r,
                            currTie.Rotation,
                            prevTie.Rotation,
                            config.RootOrientationCompliance,
                            effectiveDampingBeta,
                            dt);
                    }
                }

                // 動的インタラクション球で毛束を押した直後にボディ SDF を最終確定させることで、
                // 肩・鎖骨越しに毛束を運ぶ操作でも素体への食い込みを構造的にゼロに保つ。
                Stage2Constraints.ProjectDynamicSpheres(ref buffers, in stage2Input, prevTau, currTau);
                lastStep4Sdf = BodySdfCollision.Project(ref buffers, in evaluatedBodySdf, in config, useSafeSpheres: true);
            }

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            ExecuteStep45Coexistence(
                ref buffers,
                in profile,
                in config,
                in evaluatedBodySdf,
                hasBodySdf,
                in stage2Input,
                dt,
                prevTau,
                currTau,
                in lastStep4Sdf,
                recordFinalViolations,
                collectStep45Diagnostics,
                ref step45Diag,
                out finalViolations);

            // Step 5: 並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）
            for (int r = 0; r < buffers.RodCount; r++)
            {
                UpdateRodVelocities(ref buffers, r, in config, dt);
            }
        }

        /// <summary>
        /// Step 4.5 最終状態共存保証ループおよび最終制約違反計測を実行する共通カーネル（Burst 互換 / 単一ソース）。
        /// </summary>
        internal static void ExecuteStep45Coexistence(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            in EvaluatedBodySdfRig evaluatedBodySdf,
            bool hasBodySdf,
            in Stage2Input stage2Input,
            float dt,
            float prevTau,
            float currTau,
            in BodySdfProjectionResult lastStep4Sdf,
            bool recordFinalViolations,
            bool collectStep45Diagnostics,
            ref Step45DiagnosticsNative step45Diag,
            out FinalConstraintViolationsNative finalViolations)
        {
            finalViolations = default;
            int iterations = config.ConstraintIterations;

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            // 途中判定は各制約カテゴリで最初の閾値超過を発見した時点で打ち切る early-out 経路（FinalConstraintViolationFlags）を使用し、
            // 最終サブステップ終了時の LastFinalViolations 記録時のみ全要素最大値を MeasureFinalViolations で厳密計測する。
            bool hasDynamicSpheres = stage2Input.DynamicSphereCount > 0;
            bool hasRodRepulsion = buffers.RodCount >= 2 && buffers.MaxCollisionRadius > 0.0f;
            bool bodySdfKnownNoViolation = hasBodySdf && iterations > 0 && !lastStep4Sdf.AnyMoved && !lastStep4Sdf.AnyPenetrationOrNonFinite;
            bool spatialHashValid = false;
            int repulsionHintA = -1;
            int repulsionHintB = -1;

            FinalConstraintViolationFlags violationFlags = CheckFinalViolationsEarlyOut(
                ref buffers,
                in config,
                in evaluatedBodySdf,
                in stage2Input,
                hasBodySdf,
                hasDynamicSpheres,
                hasRodRepulsion,
                currTau,
                ref bodySdfKnownNoViolation,
                ref repulsionHintA,
                ref repulsionHintB,
                out bool repPopulatedHash,
                collectStep45Diagnostics,
                ref step45Diag);
            if (repPopulatedHash)
            {
                spatialHashValid = true;
            }

            bool initialClean = violationFlags.AllSatisfied;
            if (collectStep45Diagnostics)
            {
                step45Diag.TotalSubsteps++;
                step45Diag.CheckEarlyOutCalls++;
                if (hasRodRepulsion)
                {
                    step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                }

                if (initialClean)
                {
                    step45Diag.InitialCleanSubsteps++;
                }
                else
                {
                    int violationCount = 0;
                    if (violationFlags.HasLengthViolation)
                    {
                        step45Diag.InitialLengthViolations++;
                        violationCount++;
                    }

                    if (violationFlags.HasBodySdfViolation)
                    {
                        step45Diag.InitialBodySdfViolations++;
                        violationCount++;
                    }

                    if (violationFlags.HasDynamicSphereViolation)
                    {
                        step45Diag.InitialDynamicSphereViolations++;
                        violationCount++;
                    }

                    if (violationFlags.HasRepulsionViolation)
                    {
                        step45Diag.InitialRepulsionViolations++;
                        violationCount++;
                    }

                    if (violationCount == 1)
                    {
                        if (violationFlags.HasLengthViolation)
                        {
                            step45Diag.InitialLengthOnlySubsteps++;
                        }
                        else if (violationFlags.HasRepulsionViolation)
                        {
                            step45Diag.InitialRepulsionOnlySubsteps++;
                        }
                        else if (violationFlags.HasBodySdfViolation)
                        {
                            step45Diag.InitialBodySdfOnlySubsteps++;
                        }
                    }
                    else if (violationCount >= 2)
                    {
                        step45Diag.InitialMultiViolationSubsteps++;
                    }
                }
            }

            bool stalledNoMovement = false;
            int mainPassesExecuted = 0;
            bool convergedInMain = false;

            for (int pass = 0; pass < MaxFinalCoexistencePasses && !violationFlags.AllSatisfied; pass++)
            {
                mainPassesExecuted++;
                bool anyMoved = false;

                if (violationFlags.HasLengthViolation)
                {
                    for (int r = 0; r < buffers.RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(ref buffers, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            bool rodMoved = ApplyStrictDistancePolishTracked(
                                ref buffers,
                                r,
                                in evaluatedBodySdf,
                                in config,
                                out StrictDistanceProjectionResult rodResult);
                            anyMoved |= rodResult.AnyMoved;
                            if (rodMoved || rodResult.AnyMoved)
                            {
                                spatialHashValid = false;
                                bodySdfKnownNoViolation = false;
                            }

                            if (collectStep45Diagnostics)
                            {
                                step45Diag.StrictPolishRodCalls++;
                                if (rodResult.AnyMoved)
                                {
                                    step45Diag.StrictPolishMovedCalls++;
                                }
                            }
                        }
                    }
                }

                if ((anyMoved || violationFlags.HasRepulsionViolation) && hasRodRepulsion)
                {
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.RepulsionProjectCalls++;
                        if (!violationFlags.HasRepulsionViolation && anyMoved)
                        {
                            step45Diag.RepulsionTriggeredByAnyMovedOnlyCalls++;
                        }
                    }

                    float repRelax = violationFlags.HasRepulsionViolation ? 0.25f : 0.10f;
                    bool repMoved = ApplyRodRepulsionSplitImpulse(
                        ref buffers,
                        in profile,
                        in config,
                        dt,
                        repRelax,
                        reuseSpatialHash: spatialHashValid,
                        collectStep45Diagnostics,
                        ref step45Diag);
                    anyMoved |= repMoved;
                    if (repMoved)
                    {
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                    else
                    {
                        spatialHashValid = true;
                    }
                }

                if ((anyMoved || violationFlags.HasDynamicSphereViolation) && hasDynamicSpheres)
                {
                    bool anyMovedBefore = anyMoved;
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.DynamicSphereProjectCalls++;
                        if (!violationFlags.HasDynamicSphereViolation && anyMoved)
                        {
                            step45Diag.DynamicSphereTriggeredByAnyMovedOnlyCalls++;
                        }
                    }

                    bool dynMoved = Stage2Constraints.ProjectDynamicSpheres(ref buffers, in stage2Input, prevTau, currTau);

                    if (collectStep45Diagnostics)
                    {
                        if (dynMoved)
                        {
                            step45Diag.DynamicSphereActuallyMovedCalls++;
                        }
                        else if (!anyMovedBefore)
                        {
                            step45Diag.DynamicSphereZeroMoveForcedAnyMovedCalls++;
                        }
                    }

                    if (dynMoved)
                    {
                        anyMoved = true;
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                }

                if ((anyMoved || violationFlags.HasBodySdfViolation) && hasBodySdf)
                {
                    bool anyMovedBefore = anyMoved;
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.BodySdfProjectCalls++;
                        if (!violationFlags.HasBodySdfViolation && anyMoved)
                        {
                            step45Diag.BodySdfTriggeredByAnyMovedOnlyCalls++;
                        }
                    }

                    BodySdfProjectionResult sdfRes = BodySdfCollision.Project(ref buffers, in evaluatedBodySdf, in config, useSafeSpheres: true);

                    if (collectStep45Diagnostics)
                    {
                        step45Diag.BodySdfSafeSphereSkippedNodes += sdfRes.SafeSphereSkippedNodes;
                        step45Diag.BodySdfSafeSphereSkippedMidpoints += sdfRes.SafeSphereSkippedMidpoints;
                        if (sdfRes.AnyMoved)
                        {
                            step45Diag.BodySdfActuallyMovedCalls++;
                        }
                        else if (!anyMovedBefore)
                        {
                            step45Diag.BodySdfZeroMoveForcedAnyMovedCalls++;
                        }
                    }

                    if (sdfRes.AnyMoved)
                    {
                        anyMoved = true;
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                    else if (!sdfRes.AnyPenetrationOrNonFinite)
                    {
                        bodySdfKnownNoViolation = true;
                    }
                }

                if (!anyMoved)
                {
                    stalledNoMovement = true;
                    break;
                }

                violationFlags = CheckFinalViolationsEarlyOut(
                    ref buffers,
                    in config,
                    in evaluatedBodySdf,
                    in stage2Input,
                    hasBodySdf,
                    hasDynamicSpheres,
                    hasRodRepulsion,
                    currTau,
                    ref bodySdfKnownNoViolation,
                    ref repulsionHintA,
                    ref repulsionHintB,
                    out repPopulatedHash,
                    collectStep45Diagnostics,
                    ref step45Diag);
                if (repPopulatedHash)
                {
                    spatialHashValid = true;
                }

                if (collectStep45Diagnostics)
                {
                    step45Diag.CheckEarlyOutCalls++;
                    if (hasRodRepulsion)
                    {
                        step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                    }
                }

                if (violationFlags.AllSatisfied)
                {
                    convergedInMain = true;
                    break;
                }
            }

            // ループ上限後の最終ガード: すべての判定を実測残存違反（early-out 経路）で行い、最後の射影後に再検証する
            const int maxFinalGuardPasses = 2;
            int guardPassesExecuted = 0;
            bool guardStoppedNoMovement = false;
            for (int guardPass = 0; guardPass < maxFinalGuardPasses && !violationFlags.AllSatisfied && !stalledNoMovement; guardPass++)
            {
                guardPassesExecuted++;
                bool guardMoved = false;

                if (violationFlags.HasLengthViolation)
                {
                    for (int r = 0; r < buffers.RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(ref buffers, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            bool rodMoved = ApplyStrictDistancePolishTracked(
                                ref buffers,
                                r,
                                in evaluatedBodySdf,
                                in config,
                                out StrictDistanceProjectionResult rodResult);
                            guardMoved |= rodResult.AnyMoved;
                            if (rodMoved || rodResult.AnyMoved)
                            {
                                spatialHashValid = false;
                                bodySdfKnownNoViolation = false;
                            }

                            if (collectStep45Diagnostics)
                            {
                                step45Diag.StrictPolishRodCalls++;
                                if (rodResult.AnyMoved)
                                {
                                    step45Diag.StrictPolishMovedCalls++;
                                }
                            }
                        }
                    }

                    violationFlags = CheckFinalViolationsEarlyOut(
                        ref buffers,
                        in config,
                        in evaluatedBodySdf,
                        in stage2Input,
                        hasBodySdf,
                        hasDynamicSpheres,
                        hasRodRepulsion,
                        currTau,
                        ref bodySdfKnownNoViolation,
                        ref repulsionHintA,
                        ref repulsionHintB,
                        out repPopulatedHash,
                        collectStep45Diagnostics,
                        ref step45Diag);
                    if (repPopulatedHash)
                    {
                        spatialHashValid = true;
                    }

                    if (collectStep45Diagnostics)
                    {
                        step45Diag.CheckEarlyOutCalls++;
                        if (hasRodRepulsion)
                        {
                            step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                        }
                    }

                    if (violationFlags.AllSatisfied)
                    {
                        break;
                    }
                }

                bool postMoved = false;
                if (violationFlags.HasRepulsionViolation && hasRodRepulsion)
                {
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.RepulsionProjectCalls++;
                    }

                    bool repMoved = ApplyRodRepulsionSplitImpulse(
                        ref buffers,
                        in profile,
                        in config,
                        dt,
                        0.25f,
                        reuseSpatialHash: spatialHashValid,
                        collectStep45Diagnostics,
                        ref step45Diag);
                    postMoved |= repMoved;
                    if (repMoved)
                    {
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                    else
                    {
                        spatialHashValid = true;
                    }
                }

                if (violationFlags.HasDynamicSphereViolation && hasDynamicSpheres)
                {
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.DynamicSphereProjectCalls++;
                    }

                    bool dynMoved = Stage2Constraints.ProjectDynamicSpheres(ref buffers, in stage2Input, prevTau, currTau);
                    if (dynMoved)
                    {
                        if (collectStep45Diagnostics)
                        {
                            step45Diag.DynamicSphereActuallyMovedCalls++;
                        }

                        postMoved = true;
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                }

                if (violationFlags.HasBodySdfViolation && hasBodySdf)
                {
                    bool postMovedBefore = postMoved;
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.BodySdfProjectCalls++;
                    }

                    BodySdfProjectionResult sdfRes = BodySdfCollision.Project(ref buffers, in evaluatedBodySdf, in config, useSafeSpheres: true);

                    if (collectStep45Diagnostics)
                    {
                        step45Diag.BodySdfSafeSphereSkippedNodes += sdfRes.SafeSphereSkippedNodes;
                        step45Diag.BodySdfSafeSphereSkippedMidpoints += sdfRes.SafeSphereSkippedMidpoints;
                        if (sdfRes.AnyMoved)
                        {
                            step45Diag.BodySdfActuallyMovedCalls++;
                        }
                        else if (!postMovedBefore)
                        {
                            step45Diag.BodySdfGuardZeroMoveForcedPostMovedCalls++;
                        }
                    }

                    if (sdfRes.AnyMoved)
                    {
                        postMoved = true;
                        spatialHashValid = false;
                        bodySdfKnownNoViolation = false;
                    }
                    else if (!sdfRes.AnyPenetrationOrNonFinite)
                    {
                        bodySdfKnownNoViolation = true;
                    }
                }

                if (postMoved)
                {
                    guardMoved = true;
                    bool isLastGuardPass = guardPass == maxFinalGuardPasses - 1;
                    bool checkLengthNow;

                    if (isLastGuardPass && !collectStep45Diagnostics)
                    {
                        checkLengthNow = HasLengthViolationEarlyOut(ref buffers);
                    }
                    else
                    {
                        if (isLastGuardPass && collectStep45Diagnostics)
                        {
                            step45Diag.DeadGuardCheckSkipped++;
                        }

                        violationFlags = CheckFinalViolationsEarlyOut(
                            ref buffers,
                            in config,
                            in evaluatedBodySdf,
                            in stage2Input,
                            hasBodySdf,
                            hasDynamicSpheres,
                            hasRodRepulsion,
                            currTau,
                            ref bodySdfKnownNoViolation,
                            ref repulsionHintA,
                            ref repulsionHintB,
                            out repPopulatedHash,
                            collectStep45Diagnostics,
                            ref step45Diag);
                        if (repPopulatedHash)
                        {
                            spatialHashValid = true;
                        }

                        if (collectStep45Diagnostics)
                        {
                            step45Diag.CheckEarlyOutCalls++;
                            if (hasRodRepulsion)
                            {
                                step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                            }
                        }

                        checkLengthNow = violationFlags.HasLengthViolation;
                    }

                    if (checkLengthNow)
                    {
                        for (int r = 0; r < buffers.RodCount; r++)
                        {
                            if (ExceedsRodLengthTolerance(ref buffers, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                            {
                                bool postRodMoved = ApplyStrictDistancePolishTracked(
                                    ref buffers,
                                    r,
                                    in evaluatedBodySdf,
                                    in config,
                                    out StrictDistanceProjectionResult postRodResult);
                                if (postRodMoved || postRodResult.AnyMoved)
                                {
                                    spatialHashValid = false;
                                    bodySdfKnownNoViolation = false;
                                }

                                if (collectStep45Diagnostics)
                                {
                                    step45Diag.StrictPolishRodCalls++;
                                    if (postRodResult.AnyMoved)
                                    {
                                        step45Diag.StrictPolishMovedCalls++;
                                    }
                                }
                            }
                        }

                        if (isLastGuardPass)
                        {
                            if (collectStep45Diagnostics)
                            {
                                step45Diag.DeadGuardCheckSkipped++;
                                violationFlags = CheckFinalViolationsEarlyOut(
                                    ref buffers,
                                    in config,
                                    in evaluatedBodySdf,
                                    in stage2Input,
                                    hasBodySdf,
                                    hasDynamicSpheres,
                                    hasRodRepulsion,
                                    currTau,
                                    ref bodySdfKnownNoViolation,
                                    ref repulsionHintA,
                                    ref repulsionHintB,
                                    out repPopulatedHash,
                                    collectStep45Diagnostics,
                                    ref step45Diag);
                                if (repPopulatedHash)
                                {
                                    spatialHashValid = true;
                                }

                                step45Diag.CheckEarlyOutCalls++;
                                if (hasRodRepulsion)
                                {
                                    step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                                }
                            }
                        }
                        else
                        {
                            violationFlags = CheckFinalViolationsEarlyOut(
                                ref buffers,
                                in config,
                                in evaluatedBodySdf,
                                in stage2Input,
                                hasBodySdf,
                                hasDynamicSpheres,
                                hasRodRepulsion,
                                currTau,
                                ref bodySdfKnownNoViolation,
                                ref repulsionHintA,
                                ref repulsionHintB,
                                out repPopulatedHash,
                                collectStep45Diagnostics,
                                ref step45Diag);
                            if (repPopulatedHash)
                            {
                                spatialHashValid = true;
                            }

                            if (collectStep45Diagnostics)
                            {
                                step45Diag.CheckEarlyOutCalls++;
                                if (hasRodRepulsion)
                                {
                                    step45Diag.CheckEarlyOutHasExcessiveOverlapCalls++;
                                }
                            }
                        }
                    }
                }

                if (violationFlags.AllSatisfied)
                {
                    break;
                }

                if (!guardMoved)
                {
                    guardStoppedNoMovement = true;
                    break;
                }
            }

            if (collectStep45Diagnostics)
            {
                step45Diag.MainLoopPassesTotal += mainPassesExecuted;
                step45Diag.RecordMainLoopPassCount(mainPassesExecuted);
                step45Diag.GuardLoopPassesTotal += guardPassesExecuted;
                if (guardPassesExecuted > 0)
                {
                    step45Diag.GuardLoopSubstepsEntered++;
                }

                if (initialClean)
                {
                    step45Diag.ExitInitialClean++;
                }
                else if (convergedInMain)
                {
                    step45Diag.ExitConvergedMain++;
                }
                else if (stalledNoMovement)
                {
                    step45Diag.ExitStalledNoMovement++;
                }
                else if (violationFlags.AllSatisfied)
                {
                    step45Diag.ExitConvergedGuard++;
                }
                else if (guardStoppedNoMovement)
                {
                    step45Diag.ExitGuardNoMovement++;
                }
                else
                {
                    step45Diag.ExitExhaustedUnresolved++;
                }
            }

            if (recordFinalViolations)
            {
                if (collectStep45Diagnostics)
                {
                    step45Diag.MeasureFullCalls++;
                }

                finalViolations = MeasureFinalViolations(
                    ref buffers,
                    in config,
                    in evaluatedBodySdf,
                    in stage2Input,
                    hasBodySdf,
                    hasDynamicSpheres,
                    hasRodRepulsion,
                    currTau);
            }
        }

        /// <summary>
        /// Step 5: 指定ロッドの並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）。
        /// Step 4.5 の厳格非伸縮ポリッシュおよび幾何共存用ロッド間反発による位置補正は
        /// 呼び出しごとに PrevPositions へ即時 Split-Impulse 分離済みのため、
        /// Positions - PrevPositions は Split-Impulse 分のみを厳密除外した純物理変位となる。
        /// </summary>
        internal static void UpdateRodVelocities(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            in SolverConfig config,
            float dt)
        {
            float invDt = 1.0f / dt;
            double invDtD = 1.0 / (double)dt;
            int nodeStart = rodIndex * buffers.NodesPerRod;
            int nodeEnd = nodeStart + buffers.NodesPerRod;
            for (int i = nodeStart; i < nodeEnd; i++)
            {
                float3 vel = (float3)(((double3)buffers.Positions[i] - (double3)buffers.PrevPositions[i]) * invDtD);
                buffers.Velocities[i] = CosseratMath.ClampMagnitude(vel, config.MaxLinearSpeed);
            }

            int segStart = rodIndex * buffers.SegmentsPerRod;
            int segEnd = segStart + buffers.SegmentsPerRod;
            for (int j = segStart; j < segEnd; j++)
            {
                quaternion prevQ = buffers.PrevOrientations[j];
                quaternion alignedQ = CosseratMath.AlignHemisphere(prevQ, buffers.Orientations[j]);
                buffers.Orientations[j] = alignedQ;

                float3 omega = CosseratMath.ExtractWorldAngularVelocity(prevQ, alignedQ, invDt);
                buffers.AngularVelocities[j] = CosseratMath.ClampMagnitude(omega, config.MaxAngularSpeed);
            }
        }

        private NativeArray<float3> ResolveJobSafeRootOffsets(NativeArray<float3> customRootOffsets)
        {
            // 呼び出し側が Allocator.Temp のカスタムオフセットを渡した場合でも Job 安全に実行できるよう、
            // State 所有の Job 安全な WorkingRodRootOffsets へ Zero-GC コピーする。
            if (customRootOffsets.IsCreated)
            {
                int copyCount = math.min(State.RodCount, customRootOffsets.Length);
                for (int r = 0; r < copyCount; r++)
                {
                    State.WorkingRodRootOffsets[r] = customRootOffsets[r];
                }

                for (int r = copyCount; r < State.RodCount; r++)
                {
                    State.WorkingRodRootOffsets[r] = State.DefaultRodRootOffsets[r];
                }

                return State.WorkingRodRootOffsets;
            }

            return State.DefaultRodRootOffsets;
        }

        public void Dispose()
        {
            if (IsDisposed)
            {
                return;
            }

            State?.Dispose();
            State = null;
            IsDisposed = true;
        }

        private void ValidateTieFramePair(in TieFramePair tieFramePair)
        {
            if (tieFramePair.RodRootOffsets.IsCreated && tieFramePair.RodRootOffsets.Length < State.RodCount)
            {
                throw new ArgumentException(
                    $"TieFramePair.RodRootOffsets length ({tieFramePair.RodRootOffsets.Length}) must be at least RodCount ({State.RodCount}).",
                    nameof(tieFramePair));
            }
        }

        /// <summary>
        /// 非例外共通カーネル（<see cref="ExecuteSingleSubstep"/>）呼び出し前に、
        /// CosseratRodConstraints（PR #35）と同一の NaN / NegativeInfinity コンプライアンス契約を事前検証する（Zero-GC）。
        /// BurstJob 事前検証（<see cref="CreateSubstepBurstJob"/>）および Managed 経路（<see cref="StepSubsteps"/>）の双方で使用する。
        /// </summary>
        internal static void ValidateCompliancesForBurstJob(PonytailState state, float rootCompliance)
        {
            if (math.isnan(rootCompliance) || float.IsNegativeInfinity(rootCompliance))
            {
                throw new ArgumentException("Root orientation compliance must not be NaN or NegativeInfinity.", nameof(rootCompliance));
            }

            int jointCount = state.SegmentsPerRod - 1;
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int j = 0; j < jointCount; j++)
                {
                    int segA = state.GetSegmentIndex(r, j);
                    float alphaBend = state.BendCompliances[segA];
                    float alphaTwist = state.TwistCompliances[segA];

                    if (math.isnan(alphaBend) || float.IsNegativeInfinity(alphaBend))
                    {
                        throw new ArgumentException("Bend compliance must not be NaN or NegativeInfinity.", nameof(state));
                    }

                    if (math.isnan(alphaTwist) || float.IsNegativeInfinity(alphaTwist))
                    {
                        throw new ArgumentException("Twist compliance must not be NaN or NegativeInfinity.", nameof(state));
                    }
                }
            }
        }

        private static FinalConstraintViolations ConvertFromNative(in FinalConstraintViolationsNative n)
        {
            return new FinalConstraintViolations
            {
                MaxRodTotalLengthRelError = n.MaxRodTotalLengthRelError,
                MaxSegmentLengthRelError = n.MaxSegmentLengthRelError,
                MaxBodySdfNodePenetration = n.MaxBodySdfNodePenetration,
                MaxBodySdfMidpointPenetration = n.MaxBodySdfMidpointPenetration,
                MaxDynamicSpherePenetration = n.MaxDynamicSpherePenetration,
                MaxRepulsionOverlapRatio = n.MaxRepulsionOverlapRatio,
                HasLengthViolation = n.HasLengthViolation != 0,
                HasBodySdfViolation = n.HasBodySdfViolation != 0,
                HasDynamicSphereViolation = n.HasDynamicSphereViolation != 0,
                HasRepulsionViolation = n.HasRepulsionViolation != 0
            };
        }

        private static FinalConstraintViolationFlags CheckFinalViolationsEarlyOut(
            ref PonytailStateBuffers buffers,
            in SolverConfig config,
            in EvaluatedBodySdfRig evaluatedBodySdf,
            in Stage2Input stage2Input,
            bool hasBodySdf,
            bool hasDynamicSpheres,
            bool hasRodRepulsion,
            float currTau,
            ref bool bodySdfKnownNoViolation,
            ref int repulsionHintA,
            ref int repulsionHintB,
            out bool repPopulatedHash,
            bool collectStep45Diagnostics,
            ref Step45DiagnosticsNative step45Diag)
        {
            bool hasLength = HasLengthViolationEarlyOut(ref buffers);

            bool hasSdf = false;
            if (hasBodySdf)
            {
                if (bodySdfKnownNoViolation)
                {
                    if (collectStep45Diagnostics)
                    {
                        step45Diag.BodySdfEarlyOutSkippedByClean++;
                    }
                }
                else
                {
                    hasSdf = HasBodySdfViolationEarlyOut(
                        ref buffers,
                        in config,
                        in evaluatedBodySdf,
                        collectStep45Diagnostics,
                        ref step45Diag);
                    if (!hasSdf)
                    {
                        bodySdfKnownNoViolation = true;
                    }
                }
            }

            bool hasDyn = hasDynamicSpheres && HasDynamicSphereViolationEarlyOut(ref buffers, in stage2Input, currTau);

            bool hasRep = false;
            repPopulatedHash = false;
            if (hasRodRepulsion)
            {
                hasRep = RodRepulsionConstraints.HasExcessiveOverlap(
                    ref buffers,
                    FinalRepulsionMaxOverlapRatio,
                    2,
                    ref repulsionHintA,
                    ref repulsionHintB,
                    out bool usedHint,
                    out repPopulatedHash);
                if (usedHint && collectStep45Diagnostics)
                {
                    step45Diag.HasExcessiveOverlapHintHits++;
                }
            }

            return new FinalConstraintViolationFlags
            {
                HasLengthViolation = hasLength,
                HasBodySdfViolation = hasSdf,
                HasDynamicSphereViolation = hasDyn,
                HasRepulsionViolation = hasRep
            };
        }

        private static bool HasLengthViolationEarlyOut(ref PonytailStateBuffers buffers)
        {
            float segLen = buffers.SegmentLength;
            if (segLen <= 0.0f || !math.isfinite(segLen))
            {
                return false;
            }

            double segLenD = segLen;
            double expectedTotalD = segLenD * buffers.SegmentsPerRod;
            for (int r = 0; r < buffers.RodCount; r++)
            {
                double totalLenD = 0.0;
                for (int j = 0; j < buffers.SegmentsPerRod; j++)
                {
                    int idxA = buffers.GetNodeIndex(r, j);
                    int idxB = idxA + 1;
                    double dist = math.length((double3)buffers.Positions[idxB] - (double3)buffers.Positions[idxA]);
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

            return false;
        }

        private static bool HasBodySdfViolationEarlyOut(
            ref PonytailStateBuffers buffers,
            in SolverConfig config,
            in EvaluatedBodySdfRig evaluatedBodySdf,
            bool collectStep45Diagnostics,
            ref Step45DiagnosticsNative step45Diag)
        {
            double clearanceD = math.max(0.0, (double)config.BodySurfaceClearanceMeters);
            bool checkMidpoints = config.EnableSegmentMidpointSdfProjection;
            bool hasSafeNodes = buffers.SdfSafeSphereNodes.IsCreated && buffers.SdfSafeSphereNodes.Length >= buffers.TotalNodeCount;
            bool hasSafeMids = checkMidpoints && buffers.SdfSafeSphereMidpoints.IsCreated && buffers.SdfSafeSphereMidpoints.Length >= buffers.TotalSegmentCount;

            for (int r = 0; r < buffers.RodCount; r++)
            {
                for (int i = 1; i < buffers.NodesPerRod; i++)
                {
                    int nodeIdx = buffers.GetNodeIndex(r, i);
                    if (buffers.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 x = buffers.Positions[nodeIdx];
                    if (hasSafeNodes)
                    {
                        float4 sphere = buffers.SdfSafeSphereNodes[nodeIdx];
                        if (sphere.w > 0.0f)
                        {
                            double distSq = math.lengthsq((double3)x - (double3)sphere.xyz);
                            double rSafe = sphere.w;
                            if (distSq < rSafe * rSafe)
                            {
                                if (collectStep45Diagnostics)
                                {
                                    step45Diag.EarlyOutSafeSphereSkippedNodes++;
                                }

                                continue;
                            }
                        }
                    }

                    float contactMargin = (float)((double)buffers.CollisionRadii[nodeIdx] + clearanceD);
                    float d = BodySdfEvaluator.EvaluateDistance(in evaluatedBodySdf, x);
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
                    for (int i = 0; i < buffers.SegmentsPerRod; i++)
                    {
                        int idxA = buffers.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        if ((double)buffers.InvMasses[idxA] + (double)buffers.InvMasses[idxB] <= 0.0)
                        {
                            continue;
                        }

                        float3 mid = (float3)(0.5 * ((double3)buffers.Positions[idxA] + (double3)buffers.Positions[idxB]));
                        if (hasSafeMids)
                        {
                            int segIdx = buffers.GetSegmentIndex(r, i);
                            float4 sphere = buffers.SdfSafeSphereMidpoints[segIdx];
                            if (sphere.w > 0.0f)
                            {
                                double distSq = math.lengthsq((double3)mid - (double3)sphere.xyz);
                                double rSafe = sphere.w;
                                if (distSq < rSafe * rSafe)
                                {
                                    if (collectStep45Diagnostics)
                                    {
                                        step45Diag.EarlyOutSafeSphereSkippedMidpoints++;
                                    }

                                    continue;
                                }
                            }
                        }

                        float midMargin = (float)(0.5 * ((double)buffers.CollisionRadii[idxA] + (double)buffers.CollisionRadii[idxB]) + clearanceD);
                        float dMid = BodySdfEvaluator.EvaluateDistance(in evaluatedBodySdf, mid);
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

        private static bool HasDynamicSphereViolationEarlyOut(
            ref PonytailStateBuffers buffers,
            in Stage2Input stage2Input,
            float currTau)
        {
            const double degenerateSegLenSqD = 1.0e-12;
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphereOrDefault(s);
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
                for (int r = 0; r < buffers.RodCount; r++)
                {
                    for (int i = 1; i < buffers.NodesPerRod; i++)
                    {
                        int idx = buffers.GetNodeIndex(r, i);
                        if (buffers.InvMasses[idx] <= 0.0f)
                        {
                            continue;
                        }

                        double minDist = sphereRadiusD + (double)buffers.CollisionRadii[idx];
                        double dist = math.length((double3)buffers.Positions[idx] - centerD);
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

                    for (int i = 0; i < buffers.SegmentsPerRod; i++)
                    {
                        int idxA = buffers.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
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
                        double t = segLenSq > degenerateSegLenSqD
                            ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                            : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                        double b0 = 1.0 - t;
                        double3 closest = b0 * xA + t * xB;
                        double segRadius = b0 * (double)buffers.CollisionRadii[idxA] + t * (double)buffers.CollisionRadii[idxB];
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

        private static FinalConstraintViolationsNative MeasureFinalViolations(
            ref PonytailStateBuffers buffers,
            in SolverConfig config,
            in EvaluatedBodySdfRig evaluatedBodySdf,
            in Stage2Input stage2Input,
            bool hasBodySdf,
            bool hasDynamicSpheres,
            bool hasRodRepulsion,
            float currTau)
        {
            FinalConstraintViolationsNative v = default;

            // 1. 長さ違反量（全ロッド・全セグメントを無条件実測）
            float segLen = buffers.SegmentLength;
            if (segLen > 0.0f && math.isfinite(segLen))
            {
                double segLenD = segLen;
                double expectedTotalD = segLenD * buffers.SegmentsPerRod;
                double maxSegRelErrD = 0.0;
                double maxTotalRelErrD = 0.0;
                for (int r = 0; r < buffers.RodCount; r++)
                {
                    double totalLenD = 0.0;
                    bool rodFinite = true;
                    for (int j = 0; j < buffers.SegmentsPerRod; j++)
                    {
                        int idxA = buffers.GetNodeIndex(r, j);
                        int idxB = idxA + 1;
                        double dist = math.length((double3)buffers.Positions[idxB] - (double3)buffers.Positions[idxA]);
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
                double clearanceD = math.max(0.0, (double)config.BodySurfaceClearanceMeters);
                bool checkMidpoints = config.EnableSegmentMidpointSdfProjection;

                for (int r = 0; r < buffers.RodCount; r++)
                {
                    for (int i = 1; i < buffers.NodesPerRod; i++)
                    {
                        int nodeIdx = buffers.GetNodeIndex(r, i);
                        if (buffers.InvMasses[nodeIdx] <= 0.0f)
                        {
                            continue;
                        }

                        float contactMargin = (float)((double)buffers.CollisionRadii[nodeIdx] + clearanceD);
                        float d = BodySdfEvaluator.EvaluateDistance(in evaluatedBodySdf, buffers.Positions[nodeIdx]);
                        if (!math.isfinite(d))
                        {
                            v.MaxBodySdfNodePenetration = float.PositiveInfinity;
                            continue;
                        }

                        v.MaxBodySdfNodePenetration = math.max(v.MaxBodySdfNodePenetration, contactMargin - d);
                    }

                    if (checkMidpoints)
                    {
                        for (int i = 0; i < buffers.SegmentsPerRod; i++)
                        {
                            int idxA = buffers.GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            if ((double)buffers.InvMasses[idxA] + (double)buffers.InvMasses[idxB] <= 0.0)
                            {
                                continue;
                            }

                            float3 mid = (float3)(0.5 * ((double3)buffers.Positions[idxA] + (double3)buffers.Positions[idxB]));
                            float midMargin = (float)(0.5 * ((double)buffers.CollisionRadii[idxA] + (double)buffers.CollisionRadii[idxB]) + clearanceD);
                            float dMid = BodySdfEvaluator.EvaluateDistance(in evaluatedBodySdf, mid);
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
                int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
                for (int s = 0; s < count; s++)
                {
                    DynamicSphereInput sphere = stage2Input.GetDynamicSphereOrDefault(s);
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
                    for (int r = 0; r < buffers.RodCount; r++)
                    {
                        for (int i = 1; i < buffers.NodesPerRod; i++)
                        {
                            int idx = buffers.GetNodeIndex(r, i);
                            if (buffers.InvMasses[idx] <= 0.0f)
                            {
                                continue;
                            }

                            double minDist = sphereRadiusD + (double)buffers.CollisionRadii[idx];
                            double dist = math.length((double3)buffers.Positions[idx] - centerD);
                            if (!math.isfinite(dist))
                            {
                                v.MaxDynamicSpherePenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxDynamicSpherePenetration = math.max(v.MaxDynamicSpherePenetration, (float)(minDist - dist));
                        }

                        for (int i = 0; i < buffers.SegmentsPerRod; i++)
                        {
                            int idxA = buffers.GetNodeIndex(r, i);
                            int idxB = idxA + 1;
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
                            double t = segLenSq > degenerateSegLenSqD
                                ? math.saturate(math.dot(centerD - xA, seg) / segLenSq)
                                : (wA <= 0.0 ? 1.0 : (wB <= 0.0 ? 0.0 : 0.5));
                            double b0 = 1.0 - t;
                            double3 closest = b0 * xA + t * xB;
                            double segRadius = b0 * (double)buffers.CollisionRadii[idxA] + t * (double)buffers.CollisionRadii[idxB];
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

        private static bool ApplyStrictDistancePolishTracked(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            in EvaluatedBodySdfRig evaluatedBodySdf,
            in SolverConfig config,
            out StrictDistanceProjectionResult rodResult)
        {
            int baseNode = buffers.GetNodeIndex(rodIndex, 0);
            int nodesPerRod = buffers.NodesPerRod;
            for (int local = 0; local < nodesPerRod; local++)
            {
                int idx = baseNode + local;
                buffers.Step45SplitImpulseBeforePositions[idx] = buffers.Positions[idx];
            }

            bool moved = CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                ref buffers,
                rodIndex,
                in evaluatedBodySdf,
                in config,
                out rodResult);

            if (moved)
            {
                for (int local = 0; local < nodesPerRod; local++)
                {
                    int idx = baseNode + local;
                    if (buffers.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = buffers.Positions[idx] - buffers.Step45SplitImpulseBeforePositions[idx];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        buffers.PrevPositions[idx] += delta;
                        buffers.StrictDistancePositionDeltas[idx] += delta;
                    }
                }
            }

            return moved;
        }

        private static void SnapshotPositionsToScratch(ref PonytailStateBuffers buffers)
        {
            int nodeCount = buffers.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                buffers.Step45SplitImpulseBeforePositions[i] = buffers.Positions[i];
            }
        }

        private static bool HasAnyPositionChangedFromScratch(ref PonytailStateBuffers buffers)
        {
            int nodeCount = buffers.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                if (math.any(math.asuint(buffers.Positions[i]) != math.asuint(buffers.Step45SplitImpulseBeforePositions[i])))
                {
                    return true;
                }
            }

            return false;
        }

        private static bool ApplyRodRepulsionSplitImpulse(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            float dt,
            float relaxation,
            bool reuseSpatialHash,
            bool collectStep45Diagnostics,
            ref Step45DiagnosticsNative step45Diag)
        {
            if (collectStep45Diagnostics && reuseSpatialHash)
            {
                step45Diag.RepulsionSpatialHashReused++;
            }

            int nodeCount = buffers.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                buffers.Step45SplitImpulseBeforePositions[i] = buffers.Positions[i];
            }

            bool moved = RodRepulsionConstraints.Project(ref buffers, in profile, in config, dt, relaxation, reuseSpatialHash);
            if (moved)
            {
                bool movedLt2 = false;
                bool movedGe2 = false;
                int nodesPerRod = buffers.NodesPerRod;

                for (int i = 0; i < nodeCount; i++)
                {
                    if (buffers.InvMasses[i] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = buffers.Positions[i] - buffers.Step45SplitImpulseBeforePositions[i];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        buffers.PrevPositions[i] += delta;
                        if (collectStep45Diagnostics)
                        {
                            int localNode = i - (i / nodesPerRod) * nodesPerRod;
                            if (localNode < 2)
                            {
                                movedLt2 = true;
                            }
                            else
                            {
                                movedGe2 = true;
                            }
                        }
                    }
                }

                if (collectStep45Diagnostics)
                {
                    step45Diag.RepulsionMovedCalls++;
                    if (movedLt2 && !movedGe2)
                    {
                        step45Diag.RepulsionMovedOnlyRootAdjacentCalls++;
                    }
                    else if (!movedLt2 && !movedGe2)
                    {
                        step45Diag.RepulsionMovedZeroDeltaCalls++;
                    }
                }
            }

            return moved;
        }

        private static bool ExceedsRodLengthTolerance(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            float maxTotalRelError,
            float maxSegmentRelError)
        {
            float segLen = buffers.SegmentLength;
            if (segLen <= 0.0f || !math.isfinite(segLen))
            {
                return false;
            }

            double segLenD = segLen;
            double segTol = segLenD * (double)maxSegmentRelError;
            double totalLen = 0.0;
            for (int j = 0; j < buffers.SegmentsPerRod; j++)
            {
                int idxA = buffers.GetNodeIndex(rodIndex, j);
                int idxB = idxA + 1;
                double dist = math.length((double3)buffers.Positions[idxB] - (double3)buffers.Positions[idxA]);
                if (!math.isfinite(dist) || math.abs(dist - segLenD) > segTol)
                {
                    return true;
                }

                totalLen += dist;
            }

            double expectedTotal = segLenD * buffers.SegmentsPerRod;
            return math.abs(totalLen - expectedTotal) > expectedTotal * (double)maxTotalRelError;
        }

        private void EnsureNotDisposed()
        {
            if (IsDisposed)
            {
                throw new ObjectDisposedException(nameof(PonytailSolver));
            }
        }
    }
}
