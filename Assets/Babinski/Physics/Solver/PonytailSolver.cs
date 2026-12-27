using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// Babinski 物理コアの XPBD + Cosserat Rod 固定サブステップソルバ（UnityEngine 非依存）。
    /// 弾性制約・異方性空気抵抗・Smooth-Min ボディ SDF 衝突・クーロン摩擦・ロッド間体積保存・Stage 2 フックを統合実行する。
    /// </summary>
    public sealed class PonytailSolver : IDisposable
    {
        private const float StepCountEpsilon = 1.0e-5f;
        private const float StrictPolishRodTriggerRelError = 0.0045f;
        private const float StrictPolishSegmentTriggerRelError = 0.050f;
        private const float FinalSdfViolationToleranceMeters = 5.0e-4f;
        private const float FinalMidpointSdfViolationToleranceMeters = 1.0e-3f;
        private const float FinalDynamicSphereViolationToleranceMeters = 5.0e-4f;
        private const float FinalRepulsionMaxOverlapRatio = 0.45f;
        private const int MaxFinalCoexistencePasses = 4;

        private readonly Allocator _allocator;

        public PonytailState State { get; private set; }
        public HairProfile Profile { get; private set; }
        public SolverConfig Config { get; private set; }

        /// <summary>固定サブステップ用の時間アキュムレータ [s]。</summary>
        public float TimeAccumulator { get; private set; }

        /// <summary>累積シミュレーション時間 [s]。</summary>
        public double TotalSimulatedTime { get; private set; }

        /// <summary>直近の StepFrame / StepSubsteps で実行したサブステップ回数。</summary>
        public int LastSubstepCount { get; private set; }

        /// <summary>直近のサブステップで補間評価された TieFrame。</summary>
        public TieFrame LastEvaluatedTieFrame { get; private set; }

        public bool IsDisposed { get; private set; }

        public PonytailSolver(
            in HairProfile profile,
            in SolverConfig config,
            in TieFrame initialTieFrame,
            Allocator allocator = Allocator.Persistent)
        {
            _allocator = allocator;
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

            for (int k = 1; k <= substepCount; k++)
            {
                float prevTau = (float)(k - 1) / substepCount;
                float currTau = (float)k / substepCount;
                float substepTimeOffset = (k - 1) * dt;
                StepSingleSubstep(dt, prevTau, currTau, substepTimeOffset, tieFramePair, bodySdfRigPair, windField, stage2Input);
            }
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

            // Step 1: 前状態退避・ラグランジュ乗数＆累積接触履歴ゼロクリア・非アクティブ掴みピンのリセット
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
            // 掴みピン・ロッド間反発（接触多重度ヤコビ正規化）→ 弾性制約（Stretch-Shear / Bend-Twist / RootOrientation）→
            // 動的インタラクション球 → ボディ SDF 衝突（累積垂直抗力クーロン摩擦）の順で射影する。
            // 通常の微小伸縮は質量重み付き Stretch-Shear に委ねて運動量保存・固有周期・収束性を厳密維持し、
            // 大せん断・急旋回・衝突押し出しで許容伸縮誤差を超えたロッドのみ厳格非伸縮ポリッシュを適用する。
            // 最終反復で厳格ポリッシュが位置を更新した場合は、衝突・反発制約を後続で再検証して最終状態の整合を保証する。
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

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            // 各パスの先頭で全制約の違反量を検証し、全制約が満たされたことを確認した上で初めて抜ける。
            // 最後の BodySdfCollision.Project 後にも必ず次パスまたはループ後検証で長さ・反発・SDF を再検証し、
            // 実際に位置更新が生じた場合のみ後段制約を再射影する（通常収束時はガード条件で 0 パス即終了）。
            bool hasBodySdf = bodySdfRigPair.PrimitiveCount > 0;
            bool hasDynamicSpheres = stage2Input.DynamicSphereCount > 0;
            bool hasRodRepulsion = State.RodCount >= 2 && State.MaxCollisionRadius > 0.0f;
            bool convergedClean = false;

            for (int pass = 0; pass < MaxFinalCoexistencePasses; pass++)
            {
                bool needLength = AnyRodExceedsLengthTolerance(
                    State,
                    StrictPolishRodTriggerRelError,
                    StrictPolishSegmentTriggerRelError);

                bool needSdf = hasBodySdf &&
                    (pass > 0 || Config.EnableSegmentMidpointSdfProjection) &&
                    HasBodySdfViolation(State, bodySdfRigPair, Config, currTau);

                bool needSphere = hasDynamicSpheres &&
                    HasDynamicSphereViolation(State, stage2Input, currTau);

                bool needRepulsion = hasRodRepulsion &&
                    (pass > 0 || hasBodySdf || hasDynamicSpheres) &&
                    RodRepulsionConstraints.HasExcessiveOverlap(State, FinalRepulsionMaxOverlapRatio, minLocalNodeIndex: 2);

                if (!needLength && !needSdf && !needSphere && !needRepulsion)
                {
                    convergedClean = true;
                    break;
                }

                bool anyMoved = false;

                if (needLength)
                {
                    for (int r = 0; r < State.RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(State, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            anyMoved |= CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                                State,
                                r,
                                bodySdfRigPair,
                                Config,
                                prevTau,
                                currTau);
                        }
                    }
                }

                if ((anyMoved || needRepulsion) && hasRodRepulsion)
                {
                    float repRelax = needRepulsion ? 0.25f : 0.10f;
                    anyMoved |= RodRepulsionConstraints.Project(State, Profile, Config, dt, repRelax);
                }

                if ((anyMoved || needSphere) && hasDynamicSpheres)
                {
                    Stage2Constraints.ProjectDynamicSpheres(State, stage2Input, prevTau, currTau);
                    anyMoved = true;
                }

                if ((anyMoved || needSdf) && hasBodySdf)
                {
                    BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
                    anyMoved = true;
                }

                if (!anyMoved)
                {
                    convergedClean = true;
                    break;
                }
            }

            // ループ上限に達した場合の最終検証・収束ガード:
            // 直前の BodySdfCollision.Project がセグメント長を再び崩していれば、SDF 非貫通ガード付きの
            // 球面厳格距離射影で両制約（非伸縮＋非貫通）を最終状態として確実に両立させる。
            if (!convergedClean)
            {
                bool lengthStillViolated = false;
                for (int r = 0; r < State.RodCount; r++)
                {
                    if (ExceedsRodLengthTolerance(State, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                    {
                        lengthStillViolated |= CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                            State,
                            r,
                            bodySdfRigPair,
                            Config,
                            prevTau,
                            currTau);
                    }
                }

                if (lengthStillViolated && hasBodySdf && HasBodySdfViolation(State, bodySdfRigPair, Config, currTau))
                {
                    BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
                }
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

        private static bool AnyRodExceedsLengthTolerance(
            PonytailState state,
            float maxTotalRelError,
            float maxSegmentRelError)
        {
            for (int r = 0; r < state.RodCount; r++)
            {
                if (ExceedsRodLengthTolerance(state, r, maxTotalRelError, maxSegmentRelError))
                {
                    return true;
                }
            }

            return false;
        }

        private static bool HasBodySdfViolation(
            PonytailState state,
            in BodySdfRigPair rigPair,
            in SolverConfig config,
            float currTau)
        {
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            bool checkMidpoints = config.EnableSegmentMidpointSdfProjection;

            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float contactMargin = state.CollisionRadii[nodeIdx] + clearance;
                    float d = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, state.Positions[nodeIdx]);
                    if (math.isfinite(d) && (contactMargin - d) > FinalSdfViolationToleranceMeters)
                    {
                        return true;
                    }
                }

                if (checkMidpoints)
                {
                    for (int i = 0; i < state.SegmentsPerRod; i++)
                    {
                        int idxA = state.GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        if (state.InvMasses[idxA] + state.InvMasses[idxB] <= 0.0f)
                        {
                            continue;
                        }

                        float3 mid = 0.5f * (state.Positions[idxA] + state.Positions[idxB]);
                        float midMargin = 0.5f * (state.CollisionRadii[idxA] + state.CollisionRadii[idxB]) + clearance;
                        float dMid = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, mid);
                        if (math.isfinite(dMid) && (midMargin - dMid) > FinalMidpointSdfViolationToleranceMeters)
                        {
                            return true;
                        }
                    }
                }
            }

            return false;
        }

        private static bool HasDynamicSphereViolation(
            PonytailState state,
            in Stage2Input stage2Input,
            float currTau)
        {
            int count = math.clamp(stage2Input.DynamicSphereCount, 0, Stage2Input.MaxDynamicSpheres);
            for (int s = 0; s < count; s++)
            {
                DynamicSphereInput sphere = stage2Input.GetDynamicSphere(s);
                if (!sphere.Active || !math.isfinite(sphere.Radius) || sphere.Radius <= 0.0f)
                {
                    continue;
                }

                float3 center = sphere.EvaluateCenter(currTau);
                if (!math.all(math.isfinite(center)))
                {
                    continue;
                }

                for (int r = 0; r < state.RodCount; r++)
                {
                    for (int i = 1; i < state.NodesPerRod; i++)
                    {
                        int idx = state.GetNodeIndex(r, i);
                        if (state.InvMasses[idx] <= 0.0f)
                        {
                            continue;
                        }

                        float allowedMinDist = math.max(0.0f, sphere.Radius + state.CollisionRadii[idx] - FinalDynamicSphereViolationToleranceMeters);
                        float distSq = math.lengthsq(state.Positions[idx] - center);
                        if (distSq < allowedMinDist * allowedMinDist)
                        {
                            return true;
                        }
                    }
                }
            }

            return false;
        }

        private static bool ExceedsRodLengthTolerance(
            PonytailState state,
            int rodIndex,
            float maxTotalRelError,
            float maxSegmentRelError)
        {
            float segLen = state.SegmentLength;
            if (segLen <= 0.0f || !math.isfinite(segLen))
            {
                return false;
            }

            float segTol = segLen * maxSegmentRelError;
            float totalLen = 0.0f;
            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int idxA = state.GetNodeIndex(rodIndex, j);
                int idxB = idxA + 1;
                float dist = math.length(state.Positions[idxB] - state.Positions[idxA]);
                if (!math.isfinite(dist) || math.abs(dist - segLen) > segTol)
                {
                    return true;
                }

                totalLen += dist;
            }

            float expectedTotal = segLen * state.SegmentsPerRod;
            return math.abs(totalLen - expectedTotal) > expectedTotal * maxTotalRelError;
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
