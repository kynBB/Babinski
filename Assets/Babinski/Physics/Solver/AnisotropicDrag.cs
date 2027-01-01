using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// 異方性二次空気抵抗（接線／法線分解・低速線形＋高速二次項）と重力・風場の予測更新。
    /// 湿り気スライダー連動の EffectiveDragScale を反映する。
    /// </summary>
    /// <remarks>
    /// 防御的注記（倍精度中間演算）: <c>ComputePrevNodeTangentDouble</c> および
    /// <c>PredictParticlesAndOrientations</c> 内の重力・半陰的空気抵抗更新で <c>double</c> / <c>double3</c> 中間演算を
    /// 用いるのは、Mono / Burst（<c>FloatMode.Strict</c>）間の接線ベクトル・減衰係数の丸め差を抑止するためである。
    /// Managed / BurstJob は <c>PonytailStateBuffers</c> 経由で同一の <c>internal static</c> カーネルを共有する。
    /// 将来の性能最適化で精度変更を行う場合は、
    /// <c>BurstSolverEquivalenceTests</c> および物理回帰 4 テストを再検証すること。
    /// </remarks>
    public static class AnisotropicDrag
    {
        /// <summary>
        /// 指定ロッドの粒子位置から局所接線単位ベクトルを算出する。
        /// </summary>
        public static float3 ComputeNodeTangent(PonytailState state, int rodIndex, int localNodeIndex)
        {
            return ComputeNodeTangentFromArrays(state.Positions, state.Orientations, state, rodIndex, localNodeIndex);
        }

        /// <summary>
        /// 指定ロッドの予測前退避位置（PrevPositions / PrevOrientations）から局所接線単位ベクトルを算出する。
        /// 予測ループ内で先行更新された隣接粒子位置と未更新位置が混在するのを防ぐ。
        /// </summary>
        public static float3 ComputePrevNodeTangent(PonytailState state, int rodIndex, int localNodeIndex)
        {
            return ComputeNodeTangentFromArrays(state.PrevPositions, state.PrevOrientations, state, rodIndex, localNodeIndex);
        }

        private static float3 ComputeNodeTangentFromArrays(
            NativeArray<float3> positions,
            NativeArray<quaternion> orientations,
            PonytailState state,
            int rodIndex,
            int localNodeIndex)
        {
            int segmentsPerRod = state.SegmentsPerRod;
            int nodeIdx = state.GetNodeIndex(rodIndex, localNodeIndex);

            float3 rawTangent;
            if (localNodeIndex <= 0)
            {
                rawTangent = positions[nodeIdx + 1] - positions[nodeIdx];
            }
            else if (localNodeIndex >= segmentsPerRod)
            {
                rawTangent = positions[nodeIdx] - positions[nodeIdx - 1];
            }
            else
            {
                rawTangent = positions[nodeIdx + 1] - positions[nodeIdx - 1];
            }

            int fallbackSeg = math.clamp(localNodeIndex - 1, 0, segmentsPerRod - 1);
            float3 fallbackDir = CosseratMath.Director3(orientations[state.GetSegmentIndex(rodIndex, fallbackSeg)]);
            return math.normalizesafe(rawTangent, fallbackDir);
        }

        internal static double3 ComputePrevNodeTangentDouble(ref PonytailStateBuffers buffers, int rodIndex, int localNodeIndex)
        {
            int segmentsPerRod = buffers.SegmentsPerRod;
            int nodeIdx = buffers.GetNodeIndex(rodIndex, localNodeIndex);

            double3 rawTangent;
            if (localNodeIndex <= 0)
            {
                rawTangent = (double3)buffers.PrevPositions[nodeIdx + 1] - (double3)buffers.PrevPositions[nodeIdx];
            }
            else if (localNodeIndex >= segmentsPerRod)
            {
                rawTangent = (double3)buffers.PrevPositions[nodeIdx] - (double3)buffers.PrevPositions[nodeIdx - 1];
            }
            else
            {
                rawTangent = (double3)buffers.PrevPositions[nodeIdx + 1] - (double3)buffers.PrevPositions[nodeIdx - 1];
            }

            int fallbackSeg = math.clamp(localNodeIndex - 1, 0, segmentsPerRod - 1);
            double3 fallbackDir = CosseratMath.Director3Double(buffers.PrevOrientations[buffers.GetSegmentIndex(rodIndex, fallbackSeg)]);
            double lenSq = math.dot(rawTangent, rawTangent);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return fallbackDir;
            }

            return rawTangent / math.sqrt(lenSq);
        }

        /// <summary>
        /// 自由粒子の重力＋半陰的異方性空気抵抗（局所風速反映）を速度へ適用し、位置と姿勢を予測更新する。
        /// </summary>
        public static void PredictParticlesAndOrientations(
            PonytailState state,
            in HairProfile profile,
            in SolverConfig config,
            in WindField windField,
            float dt,
            float substepTimeOffset)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            PredictParticlesAndOrientations(ref buffers, in profile, in config, in windField, dt, substepTimeOffset);
        }

        internal static void PredictParticlesAndOrientations(
            ref PonytailStateBuffers buffers,
            in HairProfile profile,
            in SolverConfig config,
            in WindField windField,
            float dt,
            float substepTimeOffset)
        {
            double dragScale = math.max(0.0, (double)profile.EffectiveDragScale);
            double c1Normal = (double)config.DragLinearNormal * dragScale;
            double c1Tangent = (double)config.DragLinearTangent * dragScale;
            double c2Normal = (double)config.DragQuadNormal * dragScale;
            double c2Tangent = (double)config.DragQuadTangent * dragScale;
            bool hasDrag = (c1Normal + c1Tangent + c2Normal + c2Tangent) > 0.0;

            double dtD = dt;
            double3 gravityStep = (double3)config.Gravity * dtD;

            for (int r = 0; r < buffers.RodCount; r++)
            {
                PredictRodCore(
                    ref buffers,
                    r,
                    in config,
                    in windField,
                    dt,
                    dtD,
                    substepTimeOffset,
                    c1Normal,
                    c1Tangent,
                    c2Normal,
                    c2Tangent,
                    hasDrag,
                    gravityStep);
            }
        }

        internal static void PredictRod(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            in HairProfile profile,
            in SolverConfig config,
            in WindField windField,
            float dt,
            float substepTimeOffset)
        {
            double dragScale = math.max(0.0, (double)profile.EffectiveDragScale);
            double c1Normal = (double)config.DragLinearNormal * dragScale;
            double c1Tangent = (double)config.DragLinearTangent * dragScale;
            double c2Normal = (double)config.DragQuadNormal * dragScale;
            double c2Tangent = (double)config.DragQuadTangent * dragScale;
            bool hasDrag = (c1Normal + c1Tangent + c2Normal + c2Tangent) > 0.0;

            double dtD = dt;
            double3 gravityStep = (double3)config.Gravity * dtD;

            PredictRodCore(
                ref buffers,
                rodIndex,
                in config,
                in windField,
                dt,
                dtD,
                substepTimeOffset,
                c1Normal,
                c1Tangent,
                c2Normal,
                c2Tangent,
                hasDrag,
                gravityStep);
        }

        private static void PredictRodCore(
            ref PonytailStateBuffers buffers,
            int r,
            in SolverConfig config,
            in WindField windField,
            float dt,
            double dtD,
            float substepTimeOffset,
            double c1Normal,
            double c1Tangent,
            double c2Normal,
            double c2Tangent,
            bool hasDrag,
            double3 gravityStep)
        {
            // 第0粒子は固定端（InvMass == 0）なので、自由粒子 1..NodesPerRod-1 を予測する
            for (int i = 1; i < buffers.NodesPerRod; i++)
            {
                int nodeIdx = buffers.GetNodeIndex(r, i);
                if (buffers.InvMasses[nodeIdx] <= 0.0f)
                {
                    continue;
                }

                float3 pos = buffers.Positions[nodeIdx];
                double3 velD = (double3)buffers.Velocities[nodeIdx] + gravityStep;

                if (hasDrag)
                {
                    float3 windVelF = windField.SampleVelocity(pos, substepTimeOffset);
                    if (!math.all(math.isfinite(windVelF)))
                    {
                        windVelF = float3.zero;
                    }

                    double3 windVel = (double3)windVelF;
                    double3 relVel = velD - windVel;
                    double3 tangentD = ComputePrevNodeTangentDouble(ref buffers, r, i);

                    double vTangScalar = math.dot(relVel, tangentD);
                    double3 vTang = tangentD * vTangScalar;
                    double3 vNorm = relVel - vTang;

                    double tangSpeed = math.abs(vTangScalar);
                    double normSpeed = math.length(vNorm);

                    // 半陰的減衰: v_new = v / (1 + dt * (c1 + c2 * |v|))
                    double dampTang = 1.0 / (1.0 + dtD * (c1Tangent + c2Tangent * tangSpeed));
                    double dampNorm = 1.0 / (1.0 + dtD * (c1Normal + c2Normal * normSpeed));

                    velD = windVel + vTang * dampTang + vNorm * dampNorm;
                }

                float3 velF = CosseratMath.ClampMagnitude((float3)velD, config.MaxLinearSpeed);
                buffers.Velocities[nodeIdx] = velF;
                buffers.Positions[nodeIdx] = (float3)((double3)pos + (double3)velF * dtD);
            }

            // セグメント姿勢の角速度予測更新（人工的な全体角減衰は入れず物理純粋性を維持）
            for (int j = 0; j < buffers.SegmentsPerRod; j++)
            {
                int segIdx = buffers.GetSegmentIndex(r, j);
                float3 omega = CosseratMath.ClampMagnitude(buffers.AngularVelocities[segIdx], config.MaxAngularSpeed);
                buffers.AngularVelocities[segIdx] = omega;
                buffers.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(buffers.Orientations[segIdx], omega * dt);
            }
        }
    }
}
