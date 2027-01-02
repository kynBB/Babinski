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
    /// サブステップ準備 Job: 補間 TieFrame・BodySDF 事前補間・実効減衰係数を
    /// <see cref="EvalCache"/> に記録し、グローバル乗数（<c>LambdaGrabPin</c> および <c>LambdaRootOrientation</c> 末尾領域）の
    /// ゼロクリアと掴みピンのサブステップ初期化を行う（Zero-GC / Burst Strict / allowUnsafeCode=false）。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepPrepJob : IJob
    {
        public int RodCount;
        public float PrevTau;
        public float CurrTau;
        public HairProfile Profile;
        public SolverConfig Config;
        public float3 TiePrevPosition;
        public float3 TieCurrPosition;
        public quaternion TiePrevRotation;
        public quaternion TieCurrRotation;
        public BodySdfRigPair BodySdfRigPair;
        public Stage2Input Stage2Input;

        [WriteOnly] public NativeArray<SubstepEvalCacheNative> EvalCache;
        public NativeArray<float3> LambdaRootOrientation;
        public NativeArray<float> LambdaGrabPin;
        public NativeArray<float> GrabPinTensionsNewtons;
        public NativeArray<byte> GrabPinSlipped;

        public void Execute()
        {
            TieFramePair tieFramePair = new TieFramePair
            {
                PrevPosition = TiePrevPosition,
                CurrPosition = TieCurrPosition,
                PrevRotation = TiePrevRotation,
                CurrRotation = TieCurrRotation
            };

            TieFrame prevTie = tieFramePair.Evaluate(PrevTau);
            TieFrame currTie = tieFramePair.Evaluate(CurrTau);
            bool hasBodySdf = BodySdfRigPair.PrimitiveCount > 0;
            EvaluatedBodySdfRig evaluatedBodySdf = hasBodySdf
                ? BodySdfEvaluator.Precompute(in BodySdfRigPair, PrevTau, CurrTau)
                : default;
            float effectiveDampingBeta = (float)((double)Config.ConstraintDampingBeta /
                                                 math.sqrt(math.max((double)HairProfile.MinStiffnessScale, (double)Profile.StiffnessScale)));

            EvalCache[0] = new SubstepEvalCacheNative
            {
                PrevTie = prevTie,
                CurrTie = currTie,
                EvaluatedBodySdf = evaluatedBodySdf,
                EffectiveDampingBeta = effectiveDampingBeta,
                HasBodySdf = hasBodySdf ? (byte)1 : (byte)0
            };

            PonytailStateBuffers buffers = new PonytailStateBuffers
            {
                RodCount = RodCount,
                LambdaRootOrientation = LambdaRootOrientation,
                LambdaGrabPin = LambdaGrabPin,
                GrabPinTensionsNewtons = GrabPinTensionsNewtons,
                GrabPinSlipped = GrabPinSlipped
            };
            PonytailStateBuffers.ClearGlobalLagrangeMultipliers(ref buffers);
            Stage2Constraints.PrepareGrabPinsForSubstep(ref buffers, in Stage2Input);
        }
    }

    /// <summary>
    /// Step 1〜3 ロッド並列 Job: ロッド単位の乗数・接触クリア、セーフスフィア無効化、
    /// PrevPositions/PrevOrientations 退避、外力＆異方性空気抵抗の予測更新、根元固定を実行する。
    /// 全書き込みは [rodIndex] の排他的スライスに閉じている。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepClearAndPredictParallelJob : IJobParallelFor
    {
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float Dt;
        public float SubstepTimeOffset;

        public HairProfile Profile;
        public SolverConfig Config;
        public WindField WindField;

        [ReadOnly] public NativeArray<SubstepEvalCacheNative> EvalCache;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float3> RodRootOffsets;

        [NativeDisableParallelForRestriction] public NativeArray<float3> Positions;
        [NativeDisableParallelForRestriction] public NativeArray<float3> PrevPositions;
        [NativeDisableParallelForRestriction] public NativeArray<float3> Velocities;
        [NativeDisableParallelForRestriction] public NativeArray<float3> StrictDistancePositionDeltas;

        [NativeDisableParallelForRestriction] public NativeArray<quaternion> Orientations;
        [NativeDisableParallelForRestriction] public NativeArray<quaternion> PrevOrientations;
        [NativeDisableParallelForRestriction] public NativeArray<float3> AngularVelocities;

        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaStretchShear;
        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaBendTwist;
        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaRootOrientation;
        [NativeDisableParallelForRestriction] public NativeArray<BodyContactFrictionSlot> BodyContactSlots;
        [NativeDisableParallelForRestriction] public NativeArray<int> BodyContactSlotCounts;
        [NativeDisableParallelForRestriction] public NativeArray<int> SpatialHashContactCounts;

        [NativeDisableParallelForRestriction] public NativeArray<float4> SdfSafeSphereNodes;
        [NativeDisableParallelForRestriction] public NativeArray<float4> SdfSafeSphereMidpoints;

        public void Execute(int rodIndex)
        {
            PonytailStateBuffers buffers = new PonytailStateBuffers
            {
                RodCount = RodCount,
                SegmentsPerRod = SegmentsPerRod,
                NodesPerRod = NodesPerRod,
                TotalNodeCount = TotalNodeCount,
                TotalSegmentCount = TotalSegmentCount,

                Positions = Positions,
                PrevPositions = PrevPositions,
                Velocities = Velocities,
                InvMasses = InvMasses,
                StrictDistancePositionDeltas = StrictDistancePositionDeltas,

                Orientations = Orientations,
                PrevOrientations = PrevOrientations,
                AngularVelocities = AngularVelocities,

                LambdaStretchShear = LambdaStretchShear,
                LambdaBendTwist = LambdaBendTwist,
                LambdaRootOrientation = LambdaRootOrientation,
                BodyContactSlots = BodyContactSlots,
                BodyContactSlotCounts = BodyContactSlotCounts,
                SpatialHashContactCounts = SpatialHashContactCounts,

                SdfSafeSphereNodes = SdfSafeSphereNodes,
                SdfSafeSphereMidpoints = SdfSafeSphereMidpoints,
                RodRootOffsets = RodRootOffsets
            };

            PonytailStateBuffers.ClearRodLagrangeMultipliers(ref buffers, rodIndex);

            SubstepEvalCacheNative eval = EvalCache[0];
            if (eval.HasBodySdf != 0)
            {
                PonytailStateBuffers.InvalidateRodSdfSafeSpheres(ref buffers, rodIndex);
            }

            int nodeStart = rodIndex * NodesPerRod;
            int nodeEnd = nodeStart + NodesPerRod;
            for (int i = nodeStart; i < nodeEnd; i++)
            {
                PrevPositions[i] = Positions[i];
            }

            int segStart = rodIndex * SegmentsPerRod;
            int segEnd = segStart + SegmentsPerRod;
            for (int j = segStart; j < segEnd; j++)
            {
                PrevOrientations[j] = Orientations[j];
            }

            AnisotropicDrag.PredictRod(ref buffers, rodIndex, in Profile, in Config, in WindField, Dt, SubstepTimeOffset);

            Positions[nodeStart] = eval.CurrTie.TransformPoint(RodRootOffsets[rodIndex]);
        }
    }

    /// <summary>
    /// Step 4 クロスロッド制約 Job: 掴みピン制約およびロッド間反発（空間ハッシュ＋接触多重度正規化）を直列実行する。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepCrossRodConstraintsJob : IJob
    {
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float MaxCollisionRadius;
        public float Dt;
        public float CurrTau;
        public float RepulsionRelaxation;
        public byte ApplyCohesionViscosity;

        public HairProfile Profile;
        public SolverConfig Config;
        public Stage2Input Stage2Input;

        public NativeArray<float3> Positions;
        [ReadOnly] public NativeArray<float3> PrevPositions;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float> CollisionRadii;

        public NativeArray<float> LambdaGrabPin;
        public NativeArray<float> GrabPinTensionsNewtons;
        public NativeArray<byte> GrabPinSlipped;

        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;
        public NativeArray<int> SpatialHashContactCounts;

        internal RepulsionPass2Mode RepulsionPass2Mode;
        internal byte EnableRepulsionDiagnostics;
        internal NativeArray<int2> RepulsionPairCache;
        internal NativeArray<float3> RepulsionPass2RollbackPositions;
        internal NativeArray<RepulsionPass2StatsNative> RepulsionDiagnosticsBuffer;

        public NativeArray<double> CohesionScratchWeights;
        public NativeArray<double3> CohesionScratchDeltas;

        public void Execute()
        {
            PonytailStateBuffers buffers = new PonytailStateBuffers
            {
                RodCount = RodCount,
                SegmentsPerRod = SegmentsPerRod,
                NodesPerRod = NodesPerRod,
                TotalNodeCount = TotalNodeCount,
                TotalSegmentCount = TotalSegmentCount,
                MaxCollisionRadius = MaxCollisionRadius,

                Positions = Positions,
                PrevPositions = PrevPositions,
                InvMasses = InvMasses,
                CollisionRadii = CollisionRadii,

                LambdaGrabPin = LambdaGrabPin,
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
                CohesionScratchDeltas = CohesionScratchDeltas
            };

            Stage2Constraints.ProjectGrabPins(ref buffers, in Stage2Input, Dt, CurrTau);
            RodRepulsionConstraints.Project(ref buffers, in Profile, in Config, Dt, RepulsionRelaxation);
            if (ApplyCohesionViscosity != 0)
            {
                HairCohesionViscosity.Apply(ref buffers, in Profile, in Config, Dt);
            }
        }
    }

    /// <summary>
    /// Step 4 ロッド並列制約 Job: 弾性制約（6 回: Stretch-Shear → 三重対角 Axial Stretch →
    /// 3x3 ブロック Bend-Twist/Root）、動的インタラクション球、ボディ SDF 衝突をロッド単位で並列実行する。
    /// スクラッチ配列を含め全書き込みが [rodIndex] の排他的スライスに閉じている。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepRodConstraintsParallelJob : IJobParallelFor
    {
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float SegmentLength;
        public float Dt;
        public float PrevTau;
        public float CurrTau;
        public int ElasticSubIterations;

        public SolverConfig Config;
        public Stage2Input Stage2Input;

        [ReadOnly] public NativeArray<SubstepEvalCacheNative> EvalCache;
        [ReadOnly] public NativeArray<float3> PrevPositions;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float> CollisionRadii;
        [ReadOnly] public NativeArray<quaternion> PrevOrientations;
        [ReadOnly] public NativeArray<float3> RestDarboux;
        [ReadOnly] public NativeArray<float> InvInertias;
        [ReadOnly] public NativeArray<float> BendCompliances;
        [ReadOnly] public NativeArray<float> TwistCompliances;

        [NativeDisableParallelForRestriction] public NativeArray<float3> Positions;
        [NativeDisableParallelForRestriction] public NativeArray<quaternion> Orientations;
        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaStretchShear;
        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaBendTwist;
        [NativeDisableParallelForRestriction] public NativeArray<float3> LambdaRootOrientation;
        [NativeDisableParallelForRestriction] public NativeArray<BodyContactFrictionSlot> BodyContactSlots;
        [NativeDisableParallelForRestriction] public NativeArray<int> BodyContactSlotCounts;
        [NativeDisableParallelForRestriction] public NativeArray<float4> SdfSafeSphereNodes;
        [NativeDisableParallelForRestriction] public NativeArray<float4> SdfSafeSphereMidpoints;

        [NativeDisableParallelForRestriction] public NativeArray<float3> StretchScratchDirs;
        [NativeDisableParallelForRestriction] public NativeArray<double> StretchScratchDiag;
        [NativeDisableParallelForRestriction] public NativeArray<double> StretchScratchUpper;
        [NativeDisableParallelForRestriction] public NativeArray<double> StretchScratchRhs;
        [NativeDisableParallelForRestriction] public NativeArray<double3x3> BendScratchLower;
        [NativeDisableParallelForRestriction] public NativeArray<double3x3> BendScratchDiag;
        [NativeDisableParallelForRestriction] public NativeArray<double3x3> BendScratchUpper;
        [NativeDisableParallelForRestriction] public NativeArray<double3> BendScratchRhs;
        [NativeDisableParallelForRestriction] public NativeArray<quaternion> BendScratchRefRotations;
        [NativeDisableParallelForRestriction] public NativeArray<float3> BendScratchDeltaThetas;

        [WriteOnly] public NativeArray<BodySdfRodResultNative> PerRodBodySdfResults;

        public void Execute(int rodIndex)
        {
            PonytailStateBuffers buffers = new PonytailStateBuffers
            {
                RodCount = RodCount,
                SegmentsPerRod = SegmentsPerRod,
                NodesPerRod = NodesPerRod,
                TotalNodeCount = TotalNodeCount,
                TotalSegmentCount = TotalSegmentCount,
                SegmentLength = SegmentLength,

                Positions = Positions,
                PrevPositions = PrevPositions,
                InvMasses = InvMasses,
                CollisionRadii = CollisionRadii,

                Orientations = Orientations,
                PrevOrientations = PrevOrientations,
                RestDarboux = RestDarboux,
                InvInertias = InvInertias,
                BendCompliances = BendCompliances,
                TwistCompliances = TwistCompliances,

                LambdaStretchShear = LambdaStretchShear,
                LambdaBendTwist = LambdaBendTwist,
                LambdaRootOrientation = LambdaRootOrientation,
                BodyContactSlots = BodyContactSlots,
                BodyContactSlotCounts = BodyContactSlotCounts,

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
                BendScratchDeltaThetas = BendScratchDeltaThetas
            };

            SubstepEvalCacheNative eval = EvalCache[0];
            for (int elasticSub = 0; elasticSub < ElasticSubIterations; elasticSub++)
            {
                CosseratRodConstraints.ProjectStretchShearRootToTip(ref buffers, rodIndex);
                CosseratRodConstraints.SolveAxialStretchTridiagonal(ref buffers, rodIndex);
                CosseratRodConstraints.SolveBendTwistAndRootTridiagonal(
                    ref buffers,
                    rodIndex,
                    eval.CurrTie.Rotation,
                    eval.PrevTie.Rotation,
                    Config.RootOrientationCompliance,
                    eval.EffectiveDampingBeta,
                    Dt);
            }

            // 動的インタラクション球で毛束を押した直後にボディ SDF を最終確定させることで、
            // 肩・鎖骨越しに毛束を運ぶ操作でも素体への食い込みを構造的にゼロに保つ。
            Stage2Constraints.ProjectDynamicSpheresForRod(ref buffers, rodIndex, in Stage2Input, PrevTau, CurrTau);
            BodySdfProjectionResult sdfRes = BodySdfCollision.ProjectRod(
                ref buffers,
                rodIndex,
                in eval.EvaluatedBodySdf,
                in Config,
                useSafeSpheres: true);

            PerRodBodySdfResults[rodIndex] = new BodySdfRodResultNative
            {
                AnyMoved = sdfRes.AnyMoved ? (byte)1 : (byte)0,
                AnyPenetrationOrNonFinite = sdfRes.AnyPenetrationOrNonFinite ? (byte)1 : (byte)0,
                SafeSphereSkippedNodes = sdfRes.SafeSphereSkippedNodes,
                SafeSphereSkippedMidpoints = sdfRes.SafeSphereSkippedMidpoints
            };
        }
    }

    /// <summary>
    /// Step 4.5 共存保証ループ・最終違反計測 Job（単一ソース <see cref="PonytailSolver.ExecuteStep45Coexistence"/> を共有）。
    /// 毎サブステップ末尾で実行され、逐次 <see cref="PonytailSolver.ExecuteSingleSubstep"/> と同一の
    /// 最終共存パス定数（<c>MaxFinalCoexistencePasses</c> / <c>FinalRepulsionMaxOverlapRatio</c> /
    /// <c>FinalDynamicSphereViolationToleranceMeters</c> / <c>FinalSdfViolationToleranceMeters</c>）と反復数をそのまま適用する
    /// （サブステップループ外での追加ポストパスは存在しない）。
    /// 診断カウンタバッファはサブステップ連鎖で累積するため読み書き保持する。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepStep45CoexistenceJob : IJob
    {
        public int RodCount;
        public int SegmentsPerRod;
        public int NodesPerRod;
        public int TotalNodeCount;
        public int TotalSegmentCount;
        public float SegmentLength;
        public float MaxCollisionRadius;
        public float Dt;
        public float PrevTau;
        public float CurrTau;
        public byte RecordFinalViolations;
        public byte EnableStep45Diagnostics;

        public HairProfile Profile;
        public SolverConfig Config;
        public Stage2Input Stage2Input;

        [ReadOnly] public NativeArray<SubstepEvalCacheNative> EvalCache;
        [ReadOnly] public NativeArray<BodySdfRodResultNative> PerRodBodySdfResults;
        [ReadOnly] public NativeArray<float> InvMasses;
        [ReadOnly] public NativeArray<float> CollisionRadii;
        [ReadOnly] public NativeArray<quaternion> Orientations;

        public NativeArray<float3> Positions;
        public NativeArray<float3> PrevPositions;
        public NativeArray<float3> Step45SplitImpulseBeforePositions;
        public NativeArray<float3> StrictDistancePositionDeltas;
        public NativeArray<BodyContactFrictionSlot> BodyContactSlots;
        public NativeArray<int> BodyContactSlotCounts;
        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;
        public NativeArray<int> SpatialHashContactCounts;
        internal RepulsionPass2Mode RepulsionPass2Mode;
        internal byte EnableRepulsionDiagnostics;
        internal NativeArray<int2> RepulsionPairCache;
        internal NativeArray<float3> RepulsionPass2RollbackPositions;
        internal NativeArray<RepulsionPass2StatsNative> RepulsionDiagnosticsBuffer;
        public NativeArray<float4> SdfSafeSphereNodes;
        public NativeArray<float4> SdfSafeSphereMidpoints;

        [WriteOnly] public NativeArray<FinalConstraintViolationsNative> LastFinalViolationsBuffer;
        public NativeArray<Step45DiagnosticsNative> Step45DiagnosticsBuffer;

        public void Execute()
        {
            PonytailStateBuffers buffers = new PonytailStateBuffers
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
                InvMasses = InvMasses,
                CollisionRadii = CollisionRadii,
                Step45SplitImpulseBeforePositions = Step45SplitImpulseBeforePositions,
                StrictDistancePositionDeltas = StrictDistancePositionDeltas,
                LastFinalViolationsBuffer = LastFinalViolationsBuffer,

                Orientations = Orientations,
                BodyContactSlots = BodyContactSlots,
                BodyContactSlotCounts = BodyContactSlotCounts,

                SpatialHashHeads = SpatialHashHeads,
                SpatialHashNext = SpatialHashNext,
                SpatialHashCellCoords = SpatialHashCellCoords,
                SpatialHashContactCounts = SpatialHashContactCounts,

                RepulsionPairCache = RepulsionPairCache,
                RepulsionPass2RollbackPositions = RepulsionPass2RollbackPositions,
                RepulsionDiagnosticsBuffer = RepulsionDiagnosticsBuffer,
                RepulsionPass2Mode = RepulsionPass2Mode,
                EnableRepulsionDiagnostics = EnableRepulsionDiagnostics,

                SdfSafeSphereNodes = SdfSafeSphereNodes,
                SdfSafeSphereMidpoints = SdfSafeSphereMidpoints
            };

            SubstepEvalCacheNative eval = EvalCache[0];
            BodySdfProjectionResult lastStep4Sdf = default;
            if (Config.ConstraintIterations > 0)
            {
                for (int r = 0; r < RodCount; r++)
                {
                    BodySdfRodResultNative rodRes = PerRodBodySdfResults[r];
                    lastStep4Sdf.AnyMoved |= rodRes.AnyMoved != 0;
                    lastStep4Sdf.AnyPenetrationOrNonFinite |= rodRes.AnyPenetrationOrNonFinite != 0;
                    lastStep4Sdf.SafeSphereSkippedNodes += rodRes.SafeSphereSkippedNodes;
                    lastStep4Sdf.SafeSphereSkippedMidpoints += rodRes.SafeSphereSkippedMidpoints;
                }
            }

            bool collectDiag = EnableStep45Diagnostics != 0 && Step45DiagnosticsBuffer.IsCreated && Step45DiagnosticsBuffer.Length > 0;
            Step45DiagnosticsNative step45Diag = collectDiag ? Step45DiagnosticsBuffer[0] : default;

            PonytailSolver.ExecuteStep45Coexistence(
                ref buffers,
                in Profile,
                in Config,
                in eval.EvaluatedBodySdf,
                eval.HasBodySdf != 0,
                in Stage2Input,
                Dt,
                PrevTau,
                CurrTau,
                in lastStep4Sdf,
                RecordFinalViolations != 0,
                collectDiag,
                ref step45Diag,
                out FinalConstraintViolationsNative finalViolations);

            if (RecordFinalViolations != 0)
            {
                LastFinalViolationsBuffer[0] = finalViolations;
            }

            if (collectDiag)
            {
                Step45DiagnosticsBuffer[0] = step45Diag;
            }
        }
    }

    /// <summary>
    /// Step 5 ロッド並列速度更新 Job: 並進速度・角速度確定およびクォータニオン符号整合を行う。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct PonytailSubstepVelocityUpdateParallelJob : IJobParallelFor
    {
        public int SegmentsPerRod;
        public int NodesPerRod;
        public float Dt;
        public SolverConfig Config;

        [ReadOnly] public NativeArray<float3> Positions;
        [ReadOnly] public NativeArray<float3> PrevPositions;
        [ReadOnly] public NativeArray<quaternion> PrevOrientations;

        [NativeDisableParallelForRestriction] public NativeArray<float3> Velocities;
        [NativeDisableParallelForRestriction] public NativeArray<quaternion> Orientations;
        [NativeDisableParallelForRestriction] public NativeArray<float3> AngularVelocities;

        public void Execute(int rodIndex)
        {
            PonytailStateBuffers buffers = new PonytailStateBuffers
            {
                SegmentsPerRod = SegmentsPerRod,
                NodesPerRod = NodesPerRod,
                Positions = Positions,
                PrevPositions = PrevPositions,
                Velocities = Velocities,
                Orientations = Orientations,
                PrevOrientations = PrevOrientations,
                AngularVelocities = AngularVelocities
            };

            PonytailSolver.UpdateRodVelocities(ref buffers, rodIndex, in Config, Dt);
        }
    }
}
