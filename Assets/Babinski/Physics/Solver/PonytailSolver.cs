using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// Babinski 物理コアの XPBD + Cosserat Rod 固定サブステップソルバ（UnityEngine 非依存）。
    /// 弾性制約・異方性空気抵抗・Smooth-Min ボディ SDF 衝突・クーロン摩擦・ロッド間体積保存・Stage 2 フックを統合実行する。
    /// 既定で <see cref="SolverExecutionMode.BurstJob"/>（<see cref="PonytailSubstepBurstJob"/>）を使用し、
    /// 数値等価性監査向けに既存の <see cref="SolverExecutionMode.Managed"/> 経路も切替可能に保持する。
    /// </summary>
    public sealed class PonytailSolver : IDisposable
    {
        private const float StepCountEpsilon = 1.0e-5f;

        private readonly Allocator _allocator;

        public PonytailState State { get; private set; }
        public HairProfile Profile { get; private set; }
        public SolverConfig Config { get; private set; }

        /// <summary>サブステップの実行バックエンド（既定: BurstCompile 対応 IJob）。</summary>
        public SolverExecutionMode ExecutionMode { get; set; }

        /// <summary>固定サブステップ用の時間アキュムレータ [s]。</summary>
        public float TimeAccumulator { get; private set; }

        /// <summary>累積シミュレーション時間 [s]。</summary>
        public double TotalSimulatedTime { get; private set; }

        /// <summary>直近の StepFrame / StepSubsteps で実行したサブステップ回数。</summary>
        public int LastSubstepCount { get; private set; }

        /// <summary>直近のサブステップで補間評価された TieFrame。</summary>
        public TieFrame LastEvaluatedTieFrame { get; private set; }

        public bool IsDisposed { get; private set; }

        /// <summary>
        /// ソルバを初期化する。
        /// Burst Job は <see cref="Allocator.Temp"/> の NativeArray を受け付けないため、
        /// <paramref name="allocator"/> に <see cref="Allocator.Temp"/> が指定された場合は Job 安全な
        /// <see cref="Allocator.Persistent"/> で確保する（<see cref="Dispose"/> で確実に解放される）。
        /// </summary>
        public PonytailSolver(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame initialTieFrame,
            Allocator allocator = Allocator.Persistent,
            SolverExecutionMode executionMode = SolverExecutionMode.BurstJob)
        {
            _allocator = allocator == Allocator.Temp ? Allocator.Persistent : allocator;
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
            Profile = next;

            if (topologyChanged)
            {
                State.Dispose();
                State = new PonytailState(Profile, _allocator);
                TieFrame frame = math.lengthsq(fallbackResetFrame.Rotation.value) > 0.0f
                    ? fallbackResetFrame
                    : LastEvaluatedTieFrame;
                TimeAccumulator = 0.0f;
                TotalSimulatedTime = 0.0;
                LastSubstepCount = 0;
                LastEvaluatedTieFrame = frame;
                State.ResetPose(frame);
            }
            else
            {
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
                return;
            }

            LastSubstepCount = substepCount;

            if (ExecutionMode == SolverExecutionMode.BurstJob)
            {
                PonytailSubstepBurstJob job = CreateSubstepBurstJob(
                    substepCount,
                    dt,
                    tieFramePair,
                    bodySdfRigPair,
                    windField,
                    stage2Input);

                job.Run();

                LastEvaluatedTieFrame = tieFramePair.Evaluate(1.0f);
                for (int k = 0; k < substepCount; k++)
                {
                    TotalSimulatedTime += dt;
                }

                return;
            }

            for (int k = 1; k <= substepCount; k++)
            {
                float prevTau = (float)(k - 1) / substepCount;
                float currTau = (float)k / substepCount;
                float substepTimeOffset = (k - 1) * dt;
                StepSingleSubstep(dt, prevTau, currTau, substepTimeOffset, tieFramePair, bodySdfRigPair, windField, stage2Input);
            }
        }

        /// <summary>
        /// 現在の State・Profile・Config とフレーム入力から、Run() / Schedule() 双方で実行可能な
        /// BurstCompile 対応 <see cref="PonytailSubstepBurstJob"/> を構築する（Zero-GC）。
        /// </summary>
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
                ValidateCompliancesForBurstJob();
            }

            // 呼び出し側が Allocator.Temp のカスタムオフセットを渡した場合でも Job 安全に実行できるよう、
            // State 所有の Job 安全な WorkingRodRootOffsets へ Zero-GC コピーする。
            NativeArray<float3> rootOffsets;
            if (tieFramePair.RodRootOffsets.IsCreated)
            {
                int copyCount = math.min(State.RodCount, tieFramePair.RodRootOffsets.Length);
                for (int r = 0; r < copyCount; r++)
                {
                    State.WorkingRodRootOffsets[r] = tieFramePair.RodRootOffsets[r];
                }

                for (int r = copyCount; r < State.RodCount; r++)
                {
                    State.WorkingRodRootOffsets[r] = State.DefaultRodRootOffsets[r];
                }

                rootOffsets = State.WorkingRodRootOffsets;
            }
            else
            {
                rootOffsets = State.DefaultRodRootOffsets;
            }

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
                GrabPinTensionsNewtons = State.GrabPinTensionsNewtons,
                GrabPinSlipped = State.GrabPinSlipped,

                SpatialHashHeads = State.SpatialHashHeads,
                SpatialHashNext = State.SpatialHashNext,
                SpatialHashCellCoords = State.SpatialHashCellCoords,

                RodRootOffsets = rootOffsets
            };
        }

        private void StepSingleSubstep(
            float dt,
            float prevTau,
            float currTau,
            float substepTimeOffset,
            in TieFramePair tieFramePair,
            in BodySdfRigPair bodySdfRigPair,
            in WindField windField,
            in Stage2Input stage2Input)
        {
            // Step 0: サブステップ進行度 tau in (0, 1] で境界条件を補間
            TieFrame prevTie = tieFramePair.Evaluate(prevTau);
            TieFrame currTie = tieFramePair.Evaluate(currTau);
            LastEvaluatedTieFrame = currTie;
            TotalSimulatedTime += dt;

            // Step 1: 前状態退避・ラグランジュ乗数ゼロクリア・非アクティブ掴みピンのリセット
            State.ClearLagrangeMultipliers();
            Stage2Constraints.PrepareGrabPinsForSubstep(State, stage2Input);

            int nodeCount = State.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                State.PrevPositions[i] = State.Positions[i];
            }

            int segCount = State.TotalSegmentCount;
            for (int j = 0; j < segCount; j++)
            {
                State.PrevOrientations[j] = State.Orientations[j];
            }

            // Step 2: 外力（重力＋異方性二次空気抵抗＋局所風速）と角速度による予測更新
            AnisotropicDrag.PredictParticlesAndOrientations(
                State,
                Profile,
                Config,
                windField,
                dt,
                substepTimeOffset);

            // Step 3: 根元固定端（第0粒子を補間済み TieFrame 上へ完全固定）
            bool useCustomOffsets = tieFramePair.RodRootOffsets.IsCreated;

            for (int r = 0; r < State.RodCount; r++)
            {
                float3 localOffset = useCustomOffsets
                    ? tieFramePair.RodRootOffsets[r]
                    : State.DefaultRodRootOffsets[r];

                int rootNodeIdx = State.GetNodeIndex(r, 0);
                State.Positions[rootNodeIdx] = currTie.TransformPoint(localOffset);
            }

            // Step 4: XPBD 制約射影ループ
            // 掴みピン・ロッド間反発を先に解決し、Stretch-Shear (Root-to-Tip) で厳格非伸縮性を保った上で
            // 最終段の動的インタラクション球・ボディ SDF 衝突で貫通ゼロとクーロン摩擦を確定させる。
            int iterations = Config.ConstraintIterations;
            float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;

            for (int iter = 0; iter < iterations; iter++)
            {
                Stage2Constraints.ProjectGrabPins(State, stage2Input, dt, currTau);
                RodRepulsionConstraints.Project(State, Profile, Config, dt, repulsionRelaxation);

                for (int r = 0; r < State.RodCount; r++)
                {
                    CosseratRodConstraints.ProjectStretchShearRootToTip(State, r);
                    CosseratRodConstraints.ProjectBendTwistRootToTip(State, r, dt, Config.ConstraintDampingBeta);
                    CosseratRodConstraints.ProjectRootOrientation(
                        State,
                        r,
                        currTie.Rotation,
                        prevTie.Rotation,
                        Config.RootOrientationCompliance,
                        Config.ConstraintDampingBeta,
                        dt);
                }

                // 動的インタラクション球で毛束を押した直後にボディ SDF を最終確定させることで、
                // 肩・鎖骨越しに毛束を運ぶ操作でも素体への食い込みを構造的にゼロに保つ。
                Stage2Constraints.ProjectDynamicSpheres(State, stage2Input, prevTau, currTau);
                BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
            }

            // Step 5: 並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）
            float invDt = 1.0f / dt;
            for (int i = 0; i < nodeCount; i++)
            {
                float3 vel = (State.Positions[i] - State.PrevPositions[i]) * invDt;
                State.Velocities[i] = CosseratMath.ClampMagnitude(vel, Config.MaxLinearSpeed);
            }

            for (int j = 0; j < segCount; j++)
            {
                quaternion prevQ = State.PrevOrientations[j];
                quaternion alignedQ = CosseratMath.AlignHemisphere(prevQ, State.Orientations[j]);
                State.Orientations[j] = alignedQ;

                float3 omega = CosseratMath.ExtractWorldAngularVelocity(prevQ, alignedQ, invDt);
                State.AngularVelocities[j] = CosseratMath.ClampMagnitude(omega, Config.MaxAngularSpeed);
            }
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
        /// Burst IJob 内部に例外送出を持ち込まずに、CosseratRodConstraints（PR #35）と同一の
        /// NaN / NegativeInfinity コンプライアンス契約を事前検証する（Zero-GC）。
        /// </summary>
        private void ValidateCompliancesForBurstJob()
        {
            if (math.isnan(Config.RootOrientationCompliance) || float.IsNegativeInfinity(Config.RootOrientationCompliance))
            {
                throw new ArgumentException("Root orientation compliance must not be NaN or NegativeInfinity.");
            }

            int jointCount = State.SegmentsPerRod - 1;
            for (int r = 0; r < State.RodCount; r++)
            {
                for (int j = 0; j < jointCount; j++)
                {
                    int segA = State.GetSegmentIndex(r, j);
                    float alphaBend = State.BendCompliances[segA];
                    float alphaTwist = State.TwistCompliances[segA];

                    if (math.isnan(alphaBend) || float.IsNegativeInfinity(alphaBend))
                    {
                        throw new ArgumentException("Bend compliance must not be NaN or NegativeInfinity.");
                    }

                    if (math.isnan(alphaTwist) || float.IsNegativeInfinity(alphaTwist))
                    {
                        throw new ArgumentException("Twist compliance must not be NaN or NegativeInfinity.");
                    }
                }
            }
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
