using Babinski.Physics.Collision;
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

        /// <summary>Unity.Burst コンパイル済み IJob によるネイティブ高速実行経路（既定）。</summary>
        BurstJob = 1
    }

    /// <summary>
    /// XPBD + Cosserat Rod・異方性空気抵抗・Smooth-Min ボディ SDF 衝突＆クーロン摩擦・
    /// ロッド間ソフト体積保存・Stage 2 掴み＆動的球体制約を 1 回のネイティブ実行で回す
    /// BurstCompile 対応 IJob（Zero-GC / 例外・ボクシングゼロ / IEEE-754 Strict モード）。
    /// </summary>
    [BurstCompile(FloatPrecision.Standard, FloatMode.Strict, CompileSynchronously = true)]
    public struct PonytailSubstepBurstJob : IJob
    {
        private const float DenomEpsilon = 1.0e-20f;
        private const float MinCellSize = 0.01f;
        private const float DistanceEpsilon = 1.0e-7f;
        private const float TangentialEpsilon = 1.0e-9f;
        private const float DegenerateSegLenSq = 1.0e-12f;
        private const float MaxSinglePinnedLeverRatio = 4.0f;
        private const int HashMask = PonytailState.SpatialHashBucketCount - 1;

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

        // セグメント SoA バッファ
        public NativeArray<quaternion> Orientations;
        public NativeArray<quaternion> PrevOrientations;
        public NativeArray<float3> AngularVelocities;
        [ReadOnly] public NativeArray<float3> RestDarboux;
        [ReadOnly] public NativeArray<float> InvInertias;
        [ReadOnly] public NativeArray<float> BendCompliances;
        [ReadOnly] public NativeArray<float> TwistCompliances;

        // 制約ラグランジュ乗数および Stage 2 テレメトリ
        public NativeArray<float3> LambdaStretchShear;
        public NativeArray<float3> LambdaBendTwist;
        public NativeArray<float3> LambdaRootOrientation;
        public NativeArray<float> LambdaGrabPin;
        public NativeArray<float> GrabPinTensionsNewtons;
        public NativeArray<byte> GrabPinSlipped;

        // ロッド間反発の空間ハッシュ用事前確保バッファ
        public NativeArray<int> SpatialHashHeads;
        public NativeArray<int> SpatialHashNext;
        public NativeArray<int3> SpatialHashCellCoords;

        // 結び目ローカル根元オフセット（常に作成済み NativeArray を渡す）
        [ReadOnly] public NativeArray<float3> RodRootOffsets;

        public void Execute()
        {
            if (SubstepCount <= 0 || Dt <= 0.0f || !math.isfinite(Dt) || RodCount <= 0 || SegmentsPerRod <= 0)
            {
                return;
            }

            for (int k = 1; k <= SubstepCount; k++)
            {
                float prevTau = (float)(k - 1) / SubstepCount;
                float currTau = (float)k / SubstepCount;
                float substepTimeOffset = (k - 1) * Dt;
                ExecuteSingleSubstep(prevTau, currTau, substepTimeOffset);
            }
        }

        private void ExecuteSingleSubstep(float prevTau, float currTau, float substepTimeOffset)
        {
            // Step 0: サブステップ進行度で TieFrame を補間
            TieFrame prevTie = EvaluateTieFrame(prevTau);
            TieFrame currTie = EvaluateTieFrame(currTau);

            // Step 1: ラグランジュ乗数ゼロクリア・非アクティブ掴みピン初期化・前状態退避
            ClearLagrangeMultipliers();
            PrepareGrabPinsForSubstep();

            for (int i = 0; i < TotalNodeCount; i++)
            {
                PrevPositions[i] = Positions[i];
            }

            for (int j = 0; j < TotalSegmentCount; j++)
            {
                PrevOrientations[j] = Orientations[j];
            }

            // Step 2: 重力＋異方性二次空気抵抗＋局所風速による予測更新
            PredictParticlesAndOrientations(substepTimeOffset);

            // Step 3: 各ロッドの第0粒子を補間済み TieFrame へ固定端拘束
            for (int r = 0; r < RodCount; r++)
            {
                int rootNodeIdx = GetNodeIndex(r, 0);
                Positions[rootNodeIdx] = currTie.TransformPoint(RodRootOffsets[r]);
            }

            // Step 4: XPBD 制約射影ループ（既存マネージド版と厳密同一順序）
            int iterations = Config.ConstraintIterations;
            float repulsionRelaxation = iterations > 1 ? 0.5f : 1.0f;

            for (int iter = 0; iter < iterations; iter++)
            {
                ProjectGrabPins(currTau);
                ProjectRodRepulsion(repulsionRelaxation);

                for (int r = 0; r < RodCount; r++)
                {
                    ProjectStretchShearRootToTip(r);
                    ProjectBendTwistRootToTip(r);
                    ProjectRootOrientation(r, currTie.Rotation, prevTie.Rotation);
                }

                ProjectDynamicSpheres(prevTau, currTau);
                ProjectBodySdf(prevTau, currTau);
            }

            // Step 5: 並進速度・角速度確定（クォータニオン最短経路符号整合＋上限クランプ）
            float invDt = 1.0f / Dt;
            for (int i = 0; i < TotalNodeCount; i++)
            {
                float3 vel = (Positions[i] - PrevPositions[i]) * invDt;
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
            float t = math.clamp(tau, 0.0f, 1.0f);
            quaternion q0 = math.normalizesafe(TiePrevRotation, quaternion.identity);
            quaternion q1 = math.normalizesafe(TieCurrRotation, quaternion.identity);

            if (t <= 0.0f)
            {
                return new TieFrame(TiePrevPosition, q0);
            }

            if (t >= 1.0f)
            {
                return new TieFrame(TieCurrPosition, q1);
            }

            if (math.dot(q0.value, q1.value) < 0.0f)
            {
                q1 = new quaternion(-q1.value);
            }

            float3 pos = math.lerp(TiePrevPosition, TieCurrPosition, t);
            quaternion rot = math.normalizesafe(math.slerp(q0, q1, t), quaternion.identity);
            return new TieFrame(pos, rot);
        }

        private void ClearLagrangeMultipliers()
        {
            for (int i = 0; i < TotalSegmentCount; i++)
            {
                LambdaStretchShear[i] = float3.zero;
                LambdaBendTwist[i] = float3.zero;
            }

            for (int i = 0; i < RodCount; i++)
            {
                LambdaRootOrientation[i] = float3.zero;
            }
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

        private float3 ComputePrevNodeTangent(int rodIndex, int localNodeIndex)
        {
            int nodeIdx = GetNodeIndex(rodIndex, localNodeIndex);

            float3 rawTangent;
            if (localNodeIndex <= 0)
            {
                rawTangent = PrevPositions[nodeIdx + 1] - PrevPositions[nodeIdx];
            }
            else if (localNodeIndex >= SegmentsPerRod)
            {
                rawTangent = PrevPositions[nodeIdx] - PrevPositions[nodeIdx - 1];
            }
            else
            {
                rawTangent = PrevPositions[nodeIdx + 1] - PrevPositions[nodeIdx - 1];
            }

            int fallbackSeg = math.clamp(localNodeIndex - 1, 0, SegmentsPerRod - 1);
            float3 fallbackDir = CosseratMath.Director3(PrevOrientations[GetSegmentIndex(rodIndex, fallbackSeg)]);
            return math.normalizesafe(rawTangent, fallbackDir);
        }

        private void PredictParticlesAndOrientations(float substepTimeOffset)
        {
            float dragScale = math.max(0.0f, Profile.EffectiveDragScale);
            float c1Normal = Config.DragLinearNormal * dragScale;
            float c1Tangent = Config.DragLinearTangent * dragScale;
            float c2Normal = Config.DragQuadNormal * dragScale;
            float c2Tangent = Config.DragQuadTangent * dragScale;
            bool hasDrag = (c1Normal + c1Tangent + c2Normal + c2Tangent) > 0.0f;

            float3 gravityStep = Config.Gravity * Dt;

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
                    float3 vel = Velocities[nodeIdx] + gravityStep;

                    if (hasDrag)
                    {
                        float3 windVel = WindField.SampleVelocity(pos, substepTimeOffset);
                        if (!math.all(math.isfinite(windVel)))
                        {
                            windVel = float3.zero;
                        }

                        float3 relVel = vel - windVel;
                        float3 tangent = ComputePrevNodeTangent(r, i);

                        float vTangScalar = math.dot(relVel, tangent);
                        float3 vTang = tangent * vTangScalar;
                        float3 vNorm = relVel - vTang;

                        float tangSpeed = math.abs(vTangScalar);
                        float normSpeed = math.length(vNorm);

                        float dampTang = 1.0f / (1.0f + Dt * (c1Tangent + c2Tangent * tangSpeed));
                        float dampNorm = 1.0f / (1.0f + Dt * (c1Normal + c2Normal * normSpeed));

                        vel = windVel + vTang * dampTang + vNorm * dampNorm;
                    }

                    vel = CosseratMath.ClampMagnitude(vel, Config.MaxLinearSpeed);
                    Velocities[nodeIdx] = vel;
                    Positions[nodeIdx] = pos + vel * Dt;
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

            float dtSq = Dt * Dt;
            float invDtSq = 1.0f / dtSq;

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
                float w = InvMasses[nodeIdx];
                if (w <= 0.0f)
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

                float3 x = Positions[nodeIdx];
                float3 diff = x - targetPos;
                float dist = math.length(diff);
                if (!math.isfinite(dist))
                {
                    GrabPinTensionsNewtons[p] = 0.0f;
                    continue;
                }

                if (dist <= DistanceEpsilon)
                {
                    GrabPinTensionsNewtons[p] = math.abs(LambdaGrabPin[p]) * invDtSq;
                    continue;
                }

                float3 dir = diff / dist;
                float alphaTilde = math.max(0.0f, pin.Compliance) * invDtSq;
                float denom = w + alphaTilde;
                if (denom <= DenomEpsilon)
                {
                    GrabPinTensionsNewtons[p] = math.abs(LambdaGrabPin[p]) * invDtSq;
                    continue;
                }

                float lambda = LambdaGrabPin[p];
                float dLambda = -(dist + alphaTilde * lambda) / denom;
                float nextLambda = lambda + dLambda;
                float tensionNewtons = math.abs(nextLambda) * invDtSq;

                if (pin.MaxTensionNewtons > 0.0f && tensionNewtons > pin.MaxTensionNewtons)
                {
                    GrabPinSlipped[p] = 1;

                    float maxLambda = pin.MaxTensionNewtons * dtSq;
                    float clampedNextLambda = math.clamp(nextLambda, -maxLambda, maxLambda);
                    float clampedDeltaLambda = clampedNextLambda - lambda;
                    LambdaGrabPin[p] = clampedNextLambda;
                    GrabPinTensionsNewtons[p] = math.abs(clampedNextLambda) * invDtSq;
                    Positions[nodeIdx] = x + (w * clampedDeltaLambda) * dir;
                    continue;
                }

                LambdaGrabPin[p] = nextLambda;
                GrabPinTensionsNewtons[p] = tensionNewtons;
                Positions[nodeIdx] = x + (w * dLambda) * dir;
            }
        }

        private void ProjectRodRepulsion(float relaxation)
        {
            if (RodCount < 2 || MaxCollisionRadius <= 0.0f)
            {
                return;
            }

            float cellSize = math.max(MinCellSize, 2.0f * MaxCollisionRadius);
            float invCellSize = 1.0f / cellSize;

            for (int b = 0; b < PonytailState.SpatialHashBucketCount; b++)
            {
                SpatialHashHeads[b] = -1;
            }

            for (int r = 0; r < RodCount; r++)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int nodeIdx = GetNodeIndex(r, i);
                    int3 cell = (int3)math.floor(Positions[nodeIdx] * invCellSize);
                    SpatialHashCellCoords[nodeIdx] = cell;
                    int bucket = HashCell(cell);
                    SpatialHashNext[nodeIdx] = SpatialHashHeads[bucket];
                    SpatialHashHeads[bucket] = nodeIdx;
                }
            }

            float alphaTilde = math.max(0.0f, Config.RodRepulsionCompliance) / (Dt * Dt);
            float muHair = math.max(0.0f, Config.HairFriction) * Profile.EffectiveHairCohesionScale;
            float relax = math.clamp(relaxation, 0.05f, 1.0f);

            for (int rodA = 0; rodA < RodCount - 1; rodA++)
            {
                for (int i = 0; i < NodesPerRod; i++)
                {
                    int idxA = GetNodeIndex(rodA, i);
                    float wA = InvMasses[idxA];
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
                                        ResolveRepulsionNodePair(idxA, idxB, rodA, rodB, wA, alphaTilde, muHair, relax);
                                    }

                                    idxB = nextB;
                                }
                            }
                        }
                    }
                }
            }
        }

        private void ResolveRepulsionNodePair(
            int idxA,
            int idxB,
            int rodA,
            int rodB,
            float wA,
            float alphaTilde,
            float muHair,
            float relaxation)
        {
            float wB = InvMasses[idxB];
            float wSum = wA + wB;
            if (wSum <= 0.0f)
            {
                return;
            }

            float minDist = CollisionRadii[idxA] + CollisionRadii[idxB];
            if (minDist <= 0.0f)
            {
                return;
            }

            float3 xA = Positions[idxA];
            float3 xB = Positions[idxB];
            float3 delta = xB - xA;
            float distSq = math.lengthsq(delta);

            if (distSq >= minDist * minDist)
            {
                return;
            }

            float dist;
            float3 normal;
            if (distSq > DistanceEpsilon * DistanceEpsilon)
            {
                dist = math.sqrt(distSq);
                normal = delta / dist;
            }
            else
            {
                dist = 0.0f;
                float angle = rodA * 1.6180339f + rodB * 2.3999632f;
                normal = math.normalize(new float3(math.cos(angle), 0.1f, math.sin(angle)));
            }

            float penetration = minDist - dist;
            float denom = wSum + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            float dLambda = (penetration / denom) * relaxation;
            float3 pushA = -wA * dLambda * normal;
            float3 pushB = wB * dLambda * normal;

            xA += pushA;
            xB += pushB;

            if (muHair > 0.0f)
            {
                float deltaD = wSum * dLambda;
                float3 dxA = xA - PrevPositions[idxA];
                float3 dxB = xB - PrevPositions[idxB];
                float3 dxRel = dxB - dxA;
                float3 dxTang = dxRel - math.dot(dxRel, normal) * normal;
                float dTang = math.length(dxTang);

                if (dTang > TangentialEpsilon && deltaD > 0.0f)
                {
                    float scale = math.min(1.0f, (muHair * deltaD) / dTang);
                    float3 corrTang = dxTang * scale;
                    float invWSum = 1.0f / wSum;

                    xA += (wA * invWSum) * corrTang;
                    xB -= (wB * invWSum) * corrTang;
                }
            }

            if (wA > 0.0f)
            {
                Positions[idxA] = xA;
            }

            if (wB > 0.0f)
            {
                Positions[idxB] = xB;
            }
        }

        private void ProjectStretchShearRootToTip(int rodIndex)
        {
            float lSq = SegmentLength * SegmentLength;

            for (int j = 0; j < SegmentsPerRod; j++)
            {
                int nodeA = GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                int segIdx = GetSegmentIndex(rodIndex, j);

                float wA = InvMasses[nodeA];
                float wB = InvMasses[nodeB];
                float wQ = InvInertias[segIdx];

                float wPosSum = wA + wB;
                float wShearSum = wPosSum + wQ * lSq;
                if (wShearSum <= DenomEpsilon)
                {
                    continue;
                }

                float3 xA = Positions[nodeA];
                float3 xB = Positions[nodeB];
                quaternion q = Orientations[segIdx];
                float3 d3 = CosseratMath.Director3(q);

                float3 c = (xB - xA) - SegmentLength * d3;
                float cParallelScalar = math.dot(c, d3);
                float3 cParallel = d3 * cParallelScalar;
                float3 cPerp = c - cParallel;

                float3 dLambdaParallel = wPosSum > DenomEpsilon ? -cParallel / wPosSum : float3.zero;
                float3 dLambdaPerp = -cPerp / wShearSum;
                float3 dLambda = dLambdaParallel + dLambdaPerp;

                LambdaStretchShear[segIdx] += dLambda;

                if (wA > 0.0f)
                {
                    Positions[nodeA] = xA - wA * dLambda;
                }

                if (wB > 0.0f)
                {
                    Positions[nodeB] = xB + wB * dLambda;
                }

                if (wQ > 0.0f)
                {
                    float3 dTheta = (wQ * SegmentLength) * math.cross(dLambda, d3);
                    Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(q, dTheta);
                }
            }
        }

        private void ProjectBendTwistRootToTip(int rodIndex)
        {
            float invDt = 1.0f / Dt;
            float invDtSq = invDt * invDt;
            float gamma = math.max(0.0f, Config.ConstraintDampingBeta) * invDt;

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

                float wA = InvInertias[segA];
                float wB = InvInertias[segB];
                float wSum = wA + wB;
                if (wSum <= DenomEpsilon)
                {
                    continue;
                }

                quaternion qA = Orientations[segA];
                quaternion qB = Orientations[segB];
                float3 restDarboux = RestDarboux[segA];

                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, SegmentLength, restDarboux);
                float3 cPrev = gamma > 0.0f
                    ? CosseratMath.ComputeDarbouxError(PrevOrientations[segA], PrevOrientations[segB], SegmentLength, restDarboux)
                    : c;

                float3 lambda = LambdaBendTwist[segA];
                float3 dLambdaLoc = float3.zero;
                float effectiveW = (1.0f + gamma) * wSum;

                if (hasBend)
                {
                    float safeAlphaBend = math.max(0.0f, alphaBend);
                    float alphaTildeBend = safeAlphaBend * invDtSq;
                    float denomBend = effectiveW + alphaTildeBend;
                    if (denomBend > DenomEpsilon)
                    {
                        dLambdaLoc.x = -(c.x + alphaTildeBend * lambda.x + gamma * (c.x - cPrev.x)) / denomBend;
                        dLambdaLoc.y = -(c.y + alphaTildeBend * lambda.y + gamma * (c.y - cPrev.y)) / denomBend;
                    }
                }

                if (hasTwist)
                {
                    float safeAlphaTwist = math.max(0.0f, alphaTwist);
                    float alphaTildeTwist = safeAlphaTwist * invDtSq;
                    float denomTwist = effectiveW + alphaTildeTwist;
                    if (denomTwist > DenomEpsilon)
                    {
                        dLambdaLoc.z = -(c.z + alphaTildeTwist * lambda.z + gamma * (c.z - cPrev.z)) / denomTwist;
                    }
                }

                if (math.lengthsq(dLambdaLoc) <= 0.0f)
                {
                    continue;
                }

                LambdaBendTwist[segA] = lambda + dLambdaLoc;

                float3 dLambdaWorld = math.mul(qA, dLambdaLoc);
                if (wA > 0.0f)
                {
                    Orientations[segA] = CosseratMath.IntegrateWorldRotation(qA, -wA * dLambdaWorld);
                }

                if (wB > 0.0f)
                {
                    Orientations[segB] = CosseratMath.IntegrateWorldRotation(qB, wB * dLambdaWorld);
                }
            }
        }

        private void ProjectRootOrientation(int rodIndex, quaternion targetRotation, quaternion prevTargetRotation)
        {
            float compliance = Config.RootOrientationCompliance;
            if (!math.isfinite(compliance))
            {
                return;
            }

            int seg0 = GetSegmentIndex(rodIndex, 0);
            float wQ = InvInertias[seg0];
            if (wQ <= DenomEpsilon)
            {
                return;
            }

            float safeCompliance = math.max(0.0f, compliance);
            float invDt = 1.0f / Dt;
            float alphaTilde = safeCompliance * invDt * invDt;
            float gamma = math.max(0.0f, Config.ConstraintDampingBeta) * invDt;
            float denom = (1.0f + gamma) * wQ + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            quaternion qTie = math.normalizesafe(targetRotation);
            quaternion q0 = Orientations[seg0];
            float3 c = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
            float3 cPrev = gamma > 0.0f
                ? CosseratMath.ComputeDarbouxError(prevTargetRotation, PrevOrientations[seg0], 0.0f, float3.zero)
                : c;

            float3 lambda = LambdaRootOrientation[rodIndex];
            float3 dLambdaLoc = -(c + alphaTilde * lambda + gamma * (c - cPrev)) / denom;
            LambdaRootOrientation[rodIndex] = lambda + dLambdaLoc;

            float3 dThetaWorld = wQ * math.mul(qTie, dLambdaLoc);
            Orientations[seg0] = CosseratMath.IntegrateWorldRotation(q0, dThetaWorld);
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

                float3 deltaSphere = currCenter - prevCenter;
                float muStatic = math.max(0.0f, sphere.Friction);
                float muDynamic = muStatic * (2.0f / 3.0f);

                for (int r = 0; r < RodCount; r++)
                {
                    // 1. 線分最近点を用いた capsule-segment 射影
                    for (int i = 0; i < SegmentsPerRod; i++)
                    {
                        int idxA = GetNodeIndex(r, i);
                        int idxB = idxA + 1;
                        float wA = InvMasses[idxA];
                        float wB = InvMasses[idxB];
                        if (wA + wB <= 0.0f)
                        {
                            continue;
                        }

                        float3 xA = Positions[idxA];
                        float3 xB = Positions[idxB];
                        float3 seg = xB - xA;
                        float segLenSq = math.lengthsq(seg);

                        float t;
                        if (segLenSq <= DegenerateSegLenSq)
                        {
                            t = wA <= 0.0f ? 1.0f : (wB <= 0.0f ? 0.0f : 0.5f);
                        }
                        else
                        {
                            t = math.saturate(math.dot(currCenter - xA, seg) / segLenSq);
                        }

                        float b0 = 1.0f - t;
                        float b1 = t;
                        float3 closest = b0 * xA + b1 * xB;
                        float segRadius = b0 * CollisionRadii[idxA] + b1 * CollisionRadii[idxB];
                        float minDist = sphere.Radius + segRadius;

                        float3 diff = closest - currCenter;
                        float distSq = math.lengthsq(diff);
                        if (distSq >= minDist * minDist)
                        {
                            continue;
                        }

                        float wEff = wA * (b0 * b0) + wB * (b1 * b1);
                        if (wEff <= 1.0e-12f)
                        {
                            continue;
                        }

                        float dist = math.sqrt(distSq);
                        float3 normal = dist > DistanceEpsilon
                            ? diff / dist
                            : math.normalizesafe(deltaSphere, new float3(0.0f, 1.0f, 0.0f));
                        float pen = minDist - dist;
                        float invWEff = 1.0f / wEff;

                        if (wA > 0.0f && b0 > 0.0f)
                        {
                            float pushA = pen * (wA * b0 * invWEff);
                            if (wB <= 0.0f)
                            {
                                pushA = math.min(pushA, pen * MaxSinglePinnedLeverRatio);
                            }

                            Positions[idxA] = BodySdfCollision.ApplyCoulombFriction(
                                xA + normal * pushA,
                                PrevPositions[idxA],
                                deltaSphere,
                                normal,
                                pushA,
                                muStatic,
                                muDynamic);
                        }

                        if (wB > 0.0f && b1 > 0.0f)
                        {
                            float pushB = pen * (wB * b1 * invWEff);
                            if (wA <= 0.0f)
                            {
                                pushB = math.min(pushB, pen * MaxSinglePinnedLeverRatio);
                            }

                            Positions[idxB] = BodySdfCollision.ApplyCoulombFriction(
                                xB + normal * pushB,
                                PrevPositions[idxB],
                                deltaSphere,
                                normal,
                                pushB,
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

                        float3 x = Positions[nodeIdx];
                        float minDist = sphere.Radius + CollisionRadii[nodeIdx];
                        float3 diff = x - currCenter;
                        float distSq = math.lengthsq(diff);

                        if (distSq >= minDist * minDist)
                        {
                            continue;
                        }

                        float dist = math.sqrt(distSq);
                        float3 normal = dist > DistanceEpsilon
                            ? diff / dist
                            : math.normalizesafe(deltaSphere, new float3(0.0f, 1.0f, 0.0f));

                        float penetration = minDist - dist;
                        float3 xPushed = x + normal * penetration;
                        Positions[nodeIdx] = BodySdfCollision.ApplyCoulombFriction(
                            xPushed,
                            PrevPositions[nodeIdx],
                            deltaSphere,
                            normal,
                            penetration,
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
                return;
            }

            float muStatic = Config.BodyStaticFriction;
            float muDynamic = Config.BodyDynamicFriction;
            float clearance = math.max(0.0f, Config.BodySurfaceClearanceMeters);
            bool projectMidpoints = Config.EnableSegmentMidpointSdfProjection;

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
                        float3 mid = 0.5f * (xA + xB);
                        float midMargin = 0.5f * (CollisionRadii[idxA] + CollisionRadii[idxB]) + clearance;

                        float dMid = BodySdfEvaluator.EvaluateDistance(BodySdfRigPair, currTau, mid);
                        if (midMargin - dMid <= 0.0f || !math.isfinite(dMid))
                        {
                            continue;
                        }

                        SdfSample midSample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, mid);
                        float midPen = midMargin - midSample.Distance;
                        if (midPen <= 0.0f || !math.isfinite(midPen))
                        {
                            continue;
                        }

                        float shareA = wA / wSum;
                        float shareB = wB / wSum;

                        if (wA > 0.0f)
                        {
                            float pushA = 2.0f * midPen * shareA;
                            float3 pushedA = xA + midSample.Normal * pushA;
                            Positions[idxA] = BodySdfCollision.ApplyCoulombFriction(
                                pushedA,
                                PrevPositions[idxA],
                                midSample.BodyDisplacement,
                                midSample.Normal,
                                pushA,
                                muStatic,
                                muDynamic);
                        }

                        if (wB > 0.0f)
                        {
                            float pushB = 2.0f * midPen * shareB;
                            float3 pushedB = xB + midSample.Normal * pushB;
                            Positions[idxB] = BodySdfCollision.ApplyCoulombFriction(
                                pushedB,
                                PrevPositions[idxB],
                                midSample.BodyDisplacement,
                                midSample.Normal,
                                pushB,
                                muStatic,
                                muDynamic);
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
                    float penetration = contactMargin - d;
                    if (penetration <= 0.0f || !math.isfinite(penetration))
                    {
                        continue;
                    }

                    SdfSample sample = BodySdfEvaluator.Evaluate(BodySdfRigPair, prevTau, currTau, x);
                    float exactPenetration = contactMargin - sample.Distance;
                    if (exactPenetration <= 0.0f || !math.isfinite(exactPenetration))
                    {
                        continue;
                    }

                    float3 xPushed = x + sample.Normal * exactPenetration;
                    Positions[nodeIdx] = BodySdfCollision.ApplyCoulombFriction(
                        xPushed,
                        PrevPositions[nodeIdx],
                        sample.BodyDisplacement,
                        sample.Normal,
                        exactPenetration,
                        muStatic,
                        muDynamic);
                }
            }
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
