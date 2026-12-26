using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// Cosserat Rod 力学向けの純粋数値ユーティリティ（UnityEngine 非依存・Burst 互換・Zero-GC）。
    /// クォータニオンは Unity.Mathematics 規約 (x, y, z, w) を使用する。
    /// </summary>
    public static class CosseratMath
    {
        private const float SmallAngleThreshold = 1.0e-6f;

        /// <summary>
        /// セグメント姿勢クォータニオン q の第3ディレクタ軸 d3 = q * e3（ローカル +Z 軸のワールド方向）を返す。
        /// </summary>
        public static float3 Director3(quaternion q)
        {
            return math.mul(q, new float3(0.0f, 0.0f, 1.0f));
        }

        /// <summary>
        /// ワールド空間の回転ベクトル rotVec [rad] から単位クォータニオン exp(0.5 * rotVec) を生成する。
        /// 微小角ではテイラー近似へフォールバックし 0/0 による NaN を防ぐ。
        /// </summary>
        public static quaternion FromRotationVector(float3 rotVec)
        {
            float angleSq = math.lengthsq(rotVec);
            if (!math.isfinite(angleSq) || angleSq <= 0.0f)
            {
                return quaternion.identity;
            }

            if (angleSq < SmallAngleThreshold * SmallAngleThreshold)
            {
                float3 halfVec = 0.5f * rotVec;
                return math.normalizesafe(new quaternion(halfVec.x, halfVec.y, halfVec.z, 1.0f));
            }

            float angle = math.sqrt(angleSq);
            float halfAngle = 0.5f * angle;
            float sinHalfOverAngle = math.sin(halfAngle) / angle;
            float3 imag = rotVec * sinHalfOverAngle;
            return math.normalizesafe(new quaternion(imag.x, imag.y, imag.z, math.cos(halfAngle)));
        }

        /// <summary>
        /// ワールド空間の微小／有限回転ベクトル worldDeltaTheta [rad] を姿勢 q へ左乗算で適用する。
        /// </summary>
        public static quaternion IntegrateWorldRotation(quaternion q, float3 worldDeltaTheta)
        {
            if (math.lengthsq(worldDeltaTheta) <= 0.0f)
            {
                return math.normalizesafe(q);
            }

            quaternion dq = FromRotationVector(worldDeltaTheta);
            return math.normalizesafe(math.mul(dq, q));
        }

        /// <summary>
        /// 対象クォータニオン targetQ の符号を referenceQ と同一半球（dot >= 0）へ揃える。
        /// </summary>
        public static quaternion AlignHemisphere(quaternion referenceQ, quaternion targetQ)
        {
            quaternion normalized = math.normalizesafe(targetQ);
            if (math.dot(referenceQ.value, normalized.value) < 0.0f)
            {
                normalized = new quaternion(-normalized.value);
            }

            return normalized;
        }

        /// <summary>
        /// 前サブステップ姿勢 prevQ から現姿勢 currQ への最短経路回転に基づき、
        /// ワールド空間角速度 omega [rad/s] を抽出する。
        /// </summary>
        public static float3 ExtractWorldAngularVelocity(quaternion prevQ, quaternion currQ, float invDt)
        {
            quaternion dq = math.mul(math.normalizesafe(currQ), math.conjugate(math.normalizesafe(prevQ)));
            if (dq.value.w < 0.0f)
            {
                dq = new quaternion(-dq.value);
            }

            float3 imag = dq.value.xyz;
            float sinHalf = math.length(imag);
            if (sinHalf < SmallAngleThreshold)
            {
                return (2.0f * invDt) * imag;
            }

            float halfAngle = math.atan2(sinHalf, math.clamp(dq.value.w, 0.0f, 1.0f));
            float scale = (2.0f * halfAngle * invDt) / sinHalf;
            return imag * scale;
        }

        /// <summary>
        /// 隣接セグメント姿勢 (qA, qB) の離散ダルブー誤差 C_bt = 2 * Im(conj(qA) * qB) - l * Omega^0 [rad] を
        /// セグメント A のローカル座標系で評価する（最短経路符号整合付き）。
        /// </summary>
        public static float3 ComputeDarbouxError(quaternion qA, quaternion qB, float segmentLength, float3 restDarboux)
        {
            quaternion qRel = math.mul(math.conjugate(math.normalizesafe(qA)), math.normalizesafe(qB));
            if (qRel.value.w < 0.0f)
            {
                qRel = new quaternion(-qRel.value);
            }

            return 2.0f * qRel.value.xyz - segmentLength * restDarboux;
        }

        /// <summary>
        /// 発散ガード用のベクトル大きさクランプ（非有限値はゼロへフォールバック）。
        /// </summary>
        public static float3 ClampMagnitude(float3 v, float maxMagnitude)
        {
            if (!math.all(math.isfinite(v)))
            {
                return float3.zero;
            }

            float lenSq = math.lengthsq(v);
            float maxSq = maxMagnitude * maxMagnitude;
            if (lenSq > maxSq && lenSq > 0.0f)
            {
                return v * (maxMagnitude * math.rsqrt(lenSq));
            }

            return v;
        }
    }
}
