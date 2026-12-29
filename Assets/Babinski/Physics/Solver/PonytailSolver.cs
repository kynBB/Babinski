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
    /// Babinski 物理コアの XPBD + Cosserat Rod 固定サブステップソルバ（UnityEngine 非依存）。
    /// 弾性制約・異方性空気抵抗・Smooth-Min ボディ SDF 衝突・クーロン摩擦・ロッド間体積保存・Stage 2 フックを統合実行する。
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

        /// <summary>直近のサブステップ終了時に実測された4制約の残存違反状態。</summary>
        public FinalConstraintViolations LastFinalViolations { get; private set; }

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
                LastFinalViolations = default;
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
            LastFinalViolations = default;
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
            // 掴みピン・ロッド間反発（接触多重度ヤコビ正規化）→ 弾性制約（Root-to-Tip Stretch-Shear →
            // O(N) 三重対角 Axial Stretch → 完全 3x3 ブロック対称 SPD Bend-Twist/Root）→ 動的インタラクション球 → ボディ SDF 衝突。
            // 臨界減衰比 zeta ~ beta * sqrt(k) を硬さスライダー全域で一定に保つため、実効減衰比を 1 / sqrt(StiffnessScale) で正規化する
            // （標準 StiffnessScale = 1.0 では完全不変）。
            int iterations = Config.ConstraintIterations;
            float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;
            float effectiveDampingBeta = Config.ConstraintDampingBeta / math.sqrt(math.max(HairProfile.MinStiffnessScale, Profile.StiffnessScale));

            for (int iter = 0; iter < iterations; iter++)
            {
                Stage2Constraints.ProjectGrabPins(State, stage2Input, dt, currTau);
                RodRepulsionConstraints.Project(State, Profile, Config, dt, repulsionRelaxation);

                for (int elasticSub = 0; elasticSub < ElasticSubIterationsPerConstraintIteration; elasticSub++)
                {
                    for (int r = 0; r < State.RodCount; r++)
                    {
                        CosseratRodConstraints.ProjectStretchShearRootToTip(State, r);
                        CosseratRodConstraints.SolveAxialStretchTridiagonal(State, r);
                        CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                            State,
                            r,
                            currTie.Rotation,
                            prevTie.Rotation,
                            Config.RootOrientationCompliance,
                            effectiveDampingBeta,
                            dt);
                    }
                }

                // 動的インタラクション球で毛束を押した直後にボディ SDF を最終確定させることで、
                // 肩・鎖骨越しに毛束を運ぶ操作でも素体への食い込みを構造的にゼロに保つ。
                Stage2Constraints.ProjectDynamicSpheres(State, stage2Input, prevTau, currTau);
                BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
            }

            // Step 4.5: 最終状態共存保証ループ（非伸縮・ボディ SDF 非貫通・動的球非貫通・ロッド間反発）
            // pass 0 から全4制約の残存違反量を無条件に実測し、clean 終了は実測結果 AllSatisfied のみで判定する。
            // 位置更新の有無だけで収束扱いせず、動けずに違反が残る場合は明示的に LastFinalViolations へ記録する。
            bool hasBodySdf = bodySdfRigPair.PrimitiveCount > 0;
            bool hasDynamicSpheres = stage2Input.DynamicSphereCount > 0;
            bool hasRodRepulsion = State.RodCount >= 2 && State.MaxCollisionRadius > 0.0f;

            FinalConstraintViolations violations = MeasureFinalViolations(
                bodySdfRigPair,
                stage2Input,
                hasBodySdf,
                hasDynamicSpheres,
                hasRodRepulsion,
                currTau);

            bool stalledNoMovement = false;

            for (int pass = 0; pass < MaxFinalCoexistencePasses && !violations.AllSatisfied; pass++)
            {
                bool anyMoved = false;

                if (violations.HasLengthViolation)
                {
                    for (int r = 0; r < State.RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(State, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            ApplyStrictDistancePolishTracked(
                                r,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                out StrictDistanceProjectionResult rodResult);
                            anyMoved |= rodResult.AnyMoved;
                        }
                    }
                }

                if ((anyMoved || violations.HasRepulsionViolation) && hasRodRepulsion)
                {
                    float repRelax = violations.HasRepulsionViolation ? 0.25f : 0.10f;
                    anyMoved |= ApplyRodRepulsionSplitImpulse(dt, repRelax);
                }

                if ((anyMoved || violations.HasDynamicSphereViolation) && hasDynamicSpheres)
                {
                    Stage2Constraints.ProjectDynamicSpheres(State, stage2Input, prevTau, currTau);
                    anyMoved = true;
                }

                if ((anyMoved || violations.HasBodySdfViolation) && hasBodySdf)
                {
                    BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
                    anyMoved = true;
                }

                violations = MeasureFinalViolations(
                    bodySdfRigPair,
                    stage2Input,
                    hasBodySdf,
                    hasDynamicSpheres,
                    hasRodRepulsion,
                    currTau);

                if (violations.AllSatisfied)
                {
                    break;
                }

                if (!anyMoved)
                {
                    stalledNoMovement = true;
                    break;
                }
            }

            // ループ上限後の最終ガード: すべての判定を実測残存違反量で行い、最後の射影後に必ず4違反量を再検証する
            const int maxFinalGuardPasses = 2;
            for (int guardPass = 0; guardPass < maxFinalGuardPasses && !violations.AllSatisfied && !stalledNoMovement; guardPass++)
            {
                bool guardMoved = false;

                if (violations.HasLengthViolation)
                {
                    for (int r = 0; r < State.RodCount; r++)
                    {
                        if (ExceedsRodLengthTolerance(State, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                        {
                            ApplyStrictDistancePolishTracked(
                                r,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                out StrictDistanceProjectionResult rodResult);
                            guardMoved |= rodResult.AnyMoved;
                        }
                    }

                    violations = MeasureFinalViolations(
                        bodySdfRigPair,
                        stage2Input,
                        hasBodySdf,
                        hasDynamicSpheres,
                        hasRodRepulsion,
                        currTau);

                    if (violations.AllSatisfied)
                    {
                        break;
                    }
                }

                bool postMoved = false;
                if (violations.HasRepulsionViolation && hasRodRepulsion)
                {
                    postMoved |= ApplyRodRepulsionSplitImpulse(dt, 0.25f);
                }

                if (violations.HasDynamicSphereViolation && hasDynamicSpheres)
                {
                    Stage2Constraints.ProjectDynamicSpheres(State, stage2Input, prevTau, currTau);
                    postMoved = true;
                }

                if (violations.HasBodySdfViolation && hasBodySdf)
                {
                    BodySdfCollision.Project(State, bodySdfRigPair, Config, prevTau, currTau);
                    postMoved = true;
                }

                if (postMoved)
                {
                    guardMoved = true;
                    violations = MeasureFinalViolations(
                        bodySdfRigPair,
                        stage2Input,
                        hasBodySdf,
                        hasDynamicSpheres,
                        hasRodRepulsion,
                        currTau);

                    if (violations.HasLengthViolation)
                    {
                        for (int r = 0; r < State.RodCount; r++)
                        {
                            if (ExceedsRodLengthTolerance(State, r, StrictPolishRodTriggerRelError, StrictPolishSegmentTriggerRelError))
                            {
                                ApplyStrictDistancePolishTracked(
                                    r,
                                    bodySdfRigPair,
                                    prevTau,
                                    currTau,
                                    out _);
                            }
                        }

                        violations = MeasureFinalViolations(
                            bodySdfRigPair,
                            stage2Input,
                            hasBodySdf,
                            hasDynamicSpheres,
                            hasRodRepulsion,
                            currTau);
                    }
                }

                if (violations.AllSatisfied || !guardMoved)
                {
                    break;
                }
            }

            LastFinalViolations = violations;

            // Step 5: 並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）
            // Step 4.5 の厳格非伸縮ポリッシュおよび幾何共存用ロッド間反発による位置補正は
            // 呼び出しごとに PrevPositions へ即時 Split-Impulse 分離済みのため、
            // Positions - PrevPositions は後段の非厳格補正の有無・向き・大きさによらず
            // Split-Impulse 分のみを厳密除外した純物理変位となる。
            float invDt = 1.0f / dt;
            for (int i = 0; i < nodeCount; i++)
            {
                float3 disp = State.Positions[i] - State.PrevPositions[i];
                float3 vel = disp * invDt;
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

        private FinalConstraintViolations MeasureFinalViolations(
            in BodySdfRigPair rigPair,
            in Stage2Input stage2Input,
            bool hasBodySdf,
            bool hasDynamicSpheres,
            bool hasRodRepulsion,
            float currTau)
        {
            FinalConstraintViolations v = default;

            // 1. 長さ違反量（全ロッド・全セグメントを無条件実測）
            float segLen = State.SegmentLength;
            if (segLen > 0.0f && math.isfinite(segLen))
            {
                float expectedTotal = segLen * State.SegmentsPerRod;
                for (int r = 0; r < State.RodCount; r++)
                {
                    float totalLen = 0.0f;
                    bool rodFinite = true;
                    for (int j = 0; j < State.SegmentsPerRod; j++)
                    {
                        int idxA = State.GetNodeIndex(r, j);
                        int idxB = idxA + 1;
                        float dist = math.length(State.Positions[idxB] - State.Positions[idxA]);
                        if (!math.isfinite(dist))
                        {
                            v.MaxSegmentLengthRelError = float.PositiveInfinity;
                            v.MaxRodTotalLengthRelError = float.PositiveInfinity;
                            rodFinite = false;
                            break;
                        }

                        float segRelErr = math.abs(dist - segLen) / segLen;
                        v.MaxSegmentLengthRelError = math.max(v.MaxSegmentLengthRelError, segRelErr);
                        totalLen += dist;
                    }

                    if (rodFinite)
                    {
                        float totalRelErr = math.abs(totalLen - expectedTotal) / expectedTotal;
                        v.MaxRodTotalLengthRelError = math.max(v.MaxRodTotalLengthRelError, totalRelErr);
                    }
                }

                v.HasLengthViolation =
                    !math.isfinite(v.MaxRodTotalLengthRelError) ||
                    !math.isfinite(v.MaxSegmentLengthRelError) ||
                    v.MaxRodTotalLengthRelError > StrictPolishRodTriggerRelError ||
                    v.MaxSegmentLengthRelError > StrictPolishSegmentTriggerRelError;
            }

            // 2. ボディ SDF 貫通量（節点は midpoint 設定や pass 番号に依存せず無条件実測）
            if (hasBodySdf)
            {
                float clearance = math.max(0.0f, Config.BodySurfaceClearanceMeters);
                bool checkMidpoints = Config.EnableSegmentMidpointSdfProjection;

                for (int r = 0; r < State.RodCount; r++)
                {
                    for (int i = 1; i < State.NodesPerRod; i++)
                    {
                        int nodeIdx = State.GetNodeIndex(r, i);
                        if (State.InvMasses[nodeIdx] <= 0.0f)
                        {
                            continue;
                        }

                        float contactMargin = State.CollisionRadii[nodeIdx] + clearance;
                        float d = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, State.Positions[nodeIdx]);
                        if (!math.isfinite(d))
                        {
                            v.MaxBodySdfNodePenetration = float.PositiveInfinity;
                            continue;
                        }

                        v.MaxBodySdfNodePenetration = math.max(v.MaxBodySdfNodePenetration, contactMargin - d);
                    }

                    if (checkMidpoints)
                    {
                        for (int i = 0; i < State.SegmentsPerRod; i++)
                        {
                            int idxA = State.GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            if (State.InvMasses[idxA] + State.InvMasses[idxB] <= 0.0f)
                            {
                                continue;
                            }

                            float3 mid = 0.5f * (State.Positions[idxA] + State.Positions[idxB]);
                            float midMargin = 0.5f * (State.CollisionRadii[idxA] + State.CollisionRadii[idxB]) + clearance;
                            float dMid = BodySdfEvaluator.EvaluateDistance(rigPair, currTau, mid);
                            if (!math.isfinite(dMid))
                            {
                                v.MaxBodySdfMidpointPenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxBodySdfMidpointPenetration = math.max(v.MaxBodySdfMidpointPenetration, midMargin - dMid);
                        }
                    }
                }

                v.HasBodySdfViolation =
                    !math.isfinite(v.MaxBodySdfNodePenetration) ||
                    v.MaxBodySdfNodePenetration > FinalSdfViolationToleranceMeters ||
                    (checkMidpoints && (
                        !math.isfinite(v.MaxBodySdfMidpointPenetration) ||
                        v.MaxBodySdfMidpointPenetration > FinalMidpointSdfViolationToleranceMeters));
            }

            // 3. 動的インタラクション球貫通量（自由節点＋可動線分最近点）
            if (hasDynamicSpheres)
            {
                const float degenerateSegLenSq = 1.0e-12f;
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

                    for (int r = 0; r < State.RodCount; r++)
                    {
                        for (int i = 1; i < State.NodesPerRod; i++)
                        {
                            int idx = State.GetNodeIndex(r, i);
                            if (State.InvMasses[idx] <= 0.0f)
                            {
                                continue;
                            }

                            float minDist = sphere.Radius + State.CollisionRadii[idx];
                            float dist = math.distance(State.Positions[idx], center);
                            if (!math.isfinite(dist))
                            {
                                v.MaxDynamicSpherePenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxDynamicSpherePenetration = math.max(v.MaxDynamicSpherePenetration, minDist - dist);
                        }

                        for (int i = 0; i < State.SegmentsPerRod; i++)
                        {
                            int idxA = State.GetNodeIndex(r, i);
                            int idxB = idxA + 1;
                            if (State.InvMasses[idxA] <= 0.0f || State.InvMasses[idxB] <= 0.0f)
                            {
                                continue;
                            }

                            float3 xA = State.Positions[idxA];
                            float3 xB = State.Positions[idxB];
                            float3 seg = xB - xA;
                            float segLenSq = math.lengthsq(seg);
                            float t = segLenSq > degenerateSegLenSq
                                ? math.saturate(math.dot(center - xA, seg) / segLenSq)
                                : 0.5f;
                            float b0 = 1.0f - t;
                            float3 closest = b0 * xA + t * xB;
                            float segRadius = b0 * State.CollisionRadii[idxA] + t * State.CollisionRadii[idxB];
                            float minDist = sphere.Radius + segRadius;
                            float dist = math.distance(closest, center);
                            if (!math.isfinite(dist))
                            {
                                v.MaxDynamicSpherePenetration = float.PositiveInfinity;
                                continue;
                            }

                            v.MaxDynamicSpherePenetration = math.max(v.MaxDynamicSpherePenetration, minDist - dist);
                        }
                    }
                }

                v.HasDynamicSphereViolation =
                    !math.isfinite(v.MaxDynamicSpherePenetration) ||
                    v.MaxDynamicSpherePenetration > FinalDynamicSphereViolationToleranceMeters;
            }

            // 4. ロッド間反発重なり率（body/dynamic の有無や pass 番号に依存せず無条件実測）
            if (hasRodRepulsion)
            {
                v.MaxRepulsionOverlapRatio = RodRepulsionConstraints.ComputeMaxPairwiseOverlapRatio(State, minLocalNodeIndex: 2);
                v.HasRepulsionViolation =
                    !math.isfinite(v.MaxRepulsionOverlapRatio) ||
                    v.MaxRepulsionOverlapRatio > FinalRepulsionMaxOverlapRatio;
            }

            return v;
        }

        private bool ApplyStrictDistancePolishTracked(
            int rodIndex,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            out StrictDistanceProjectionResult rodResult)
        {
            int baseNode = State.GetNodeIndex(rodIndex, 0);
            int nodesPerRod = State.NodesPerRod;
            for (int local = 0; local < nodesPerRod; local++)
            {
                int idx = baseNode + local;
                State.Step45SplitImpulseBeforePositions[idx] = State.Positions[idx];
            }

            bool moved = CosseratRodConstraints.ProjectDistanceStrictRootToTip(
                State,
                rodIndex,
                bodySdfRigPair,
                Config,
                prevTau,
                currTau,
                out rodResult);

            if (moved)
            {
                for (int local = 0; local < nodesPerRod; local++)
                {
                    int idx = baseNode + local;
                    if (State.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = State.Positions[idx] - State.Step45SplitImpulseBeforePositions[idx];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        State.PrevPositions[idx] += delta;
                        State.StrictDistancePositionDeltas[idx] += delta;
                    }
                }
            }

            return moved;
        }

        private bool ApplyRodRepulsionSplitImpulse(float dt, float relaxation)
        {
            int nodeCount = State.TotalNodeCount;
            for (int i = 0; i < nodeCount; i++)
            {
                State.Step45SplitImpulseBeforePositions[i] = State.Positions[i];
            }

            bool moved = RodRepulsionConstraints.Project(State, Profile, Config, dt, relaxation);
            if (moved)
            {
                for (int i = 0; i < nodeCount; i++)
                {
                    if (State.InvMasses[i] <= 0.0f)
                    {
                        continue;
                    }

                    float3 delta = State.Positions[i] - State.Step45SplitImpulseBeforePositions[i];
                    if (math.all(math.isfinite(delta)) && math.lengthsq(delta) > 0.0f)
                    {
                        State.PrevPositions[i] += delta;
                    }
                }
            }

            return moved;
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
