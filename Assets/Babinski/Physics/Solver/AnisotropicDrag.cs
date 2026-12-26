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
            float dragScale = math.max(0.0f, profile.EffectiveDragScale);
            float c1Normal = config.DragLinearNormal * dragScale;
            float c1Tangent = config.DragLinearTangent * dragScale;
            float c2Normal = config.DragQuadNormal * dragScale;
            float c2Tangent = config.DragQuadTangent * dragScale;
            bool hasDrag = (c1Normal + c1Tangent + c2Normal + c2Tangent) > 0.0f;

            float3 gravityStep = config.Gravity * dt;

            for (int r = 0; r < state.RodCount; r++)
            {
                // 第0粒子は固定端（InvMass == 0）なので、自由粒子 1..NodesPerRod-1 を予測する
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 pos = state.Positions[nodeIdx];
                    float3 vel = state.Velocities[nodeIdx] + gravityStep;

                    if (hasDrag)
                    {
                        float3 windVel = windField.SampleVelocity(pos, substepTimeOffset);
                        float3 relVel = vel - windVel;
                        float3 tangent = ComputePrevNodeTangent(state, r, i);

                        float vTangScalar = math.dot(relVel, tangent);
                        float3 vTang = tangent * vTangScalar;
                        float3 vNorm = relVel - vTang;

                        float tangSpeed = math.abs(vTangScalar);
                        float normSpeed = math.length(vNorm);

                        // 半陰的減衰: v_new = v / (1 + dt * (c1 + c2 * |v|))
                        // 小刻みで陽的二次抗力と O(dt^2) 一致し、高速時も符号反転・発散しない
                        float dampTang = 1.0f / (1.0f + dt * (c1Tangent + c2Tangent * tangSpeed));
                        float dampNorm = 1.0f / (1.0f + dt * (c1Normal + c2Normal * normSpeed));

                        vel = windVel + vTang * dampTang + vNorm * dampNorm;
                    }

                    vel = CosseratMath.ClampMagnitude(vel, config.MaxLinearSpeed);
                    state.Velocities[nodeIdx] = vel;
                    state.Positions[nodeIdx] = pos + vel * dt;
                }

                // セグメント姿勢の角速度予測更新（人工的な全体角減衰は入れず物理純粋性を維持）
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int segIdx = state.GetSegmentIndex(r, j);
                    float3 omega = CosseratMath.ClampMagnitude(state.AngularVelocities[segIdx], config.MaxAngularSpeed);
                    state.AngularVelocities[segIdx] = omega;
                    state.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(state.Orientations[segIdx], omega * dt);
                }
            }
        }
    }
}
