using Unity.Mathematics;

namespace Babinski.Physics.Solver
{
    /// <summary>
    /// Cosserat Rod 力学向けの純粋数値ユーティリティ（UnityEngine 非依存・Burst 互換・Zero-GC）。
    /// クォータニオンは Unity.Mathematics 規約 (x, y, z, w) を使用する。
    /// </summary>
    /// <remarks>
    /// 防御的注記（倍精度中間演算）: クォータニオン正規化・回転適用・離散ダルブー誤差・角速度抽出等で
    /// 倍精度（<c>double</c> / <c>double3</c> / <c>double4</c>）中間演算を用いるのは、
    /// Mono / Burst（<c>FloatMode.Strict</c>）間の 1-ULP 乖離および微小角・長列積分でのドリフトを抑止するためである。
    /// 本クラスは Managed / Burst 共通ユーティリティのため、将来の性能最適化で変更する場合は両経路へ同時反映される点に留意し、
    /// <c>BurstSolverEquivalenceTests</c>・物理回帰 4 テスト・<c>CosseratRodTests</c> で等価性と精度を再検証すること。
    /// </remarks>
    public static class CosseratMath
    {
        private const float SmallAngleThreshold = 1.0e-6f;

        /// <summary>
        /// セグメント姿勢クォータニオン q の第3ディレクタ軸 d3 = q * e3（ローカル +Z 軸のワールド方向）を返す。
        /// </summary>
        public static float3 Director3(quaternion q)
        {
            return (float3)Director3Double(q);
        }

        /// <summary>
        /// セグメント姿勢クォータニオン q の第3ディレクタ軸 d3 を倍精度で算出する（Burst/Mono 1-ULP 乖離抑止）。
        /// </summary>
        internal static double3 Director3Double(quaternion q)
        {
            double4 v = (double4)q.value;
            return new double3(
                2.0 * (v.x * v.z + v.w * v.y),
                2.0 * (v.y * v.z - v.w * v.x),
                1.0 - 2.0 * (v.x * v.x + v.y * v.y));
        }

        internal static double3 RotateVectorDouble(quaternion q, double3 v)
        {
            double4 qn = NormalizeQuatD((double4)q.value);
            double3 t = 2.0 * math.cross(qn.xyz, v);
            return v + qn.w * t + math.cross(qn.xyz, t);
        }

        internal static quaternion NormalizeQuaternionDoubleToFloat(quaternion q)
        {
            return new quaternion((float4)NormalizeQuatD((double4)q.value));
        }

        internal static double3 NormalizeVec3D(double3 v, double3 fallback)
        {
            double lenSq = math.dot(v, v);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return fallback;
            }

            return v / math.sqrt(lenSq);
        }

        internal static float3 NormalizeVec3DoubleToFloat(float3 v, float3 fallback)
        {
            return (float3)NormalizeVec3D((double3)v, (double3)fallback);
        }

        internal static double4 NormalizeQuatD(double4 q)
        {
            double lenSq = math.dot(q, q);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return new double4(0.0, 0.0, 0.0, 1.0);
            }

            return q / math.sqrt(lenSq);
        }

        internal static double4 ConjQuatD(double4 q)
        {
            return new double4(-q.x, -q.y, -q.z, q.w);
        }

        internal static double4 MulQuatD(double4 a, double4 b)
        {
            return new double4(
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
        }

        private static double4 FromRotationVectorD(double3 rotVec)
        {
            double angleSq = math.lengthsq(rotVec);
            if (!math.isfinite(angleSq) || angleSq <= 0.0)
            {
                return new double4(0.0, 0.0, 0.0, 1.0);
            }

            const double smallAngle = SmallAngleThreshold;
            if (angleSq < smallAngle * smallAngle)
            {
                double3 halfVec = 0.5 * rotVec;
                return NormalizeQuatD(new double4(halfVec.x, halfVec.y, halfVec.z, 1.0));
            }

            double angle = math.sqrt(angleSq);
            double halfAngle = 0.5 * angle;
            double sinHalfOverAngle = math.sin(halfAngle) / angle;
            double3 imag = rotVec * sinHalfOverAngle;
            return NormalizeQuatD(new double4(imag.x, imag.y, imag.z, math.cos(halfAngle)));
        }

        /// <summary>
        /// ワールド空間の回転ベクトル rotVec [rad] から単位クォータニオン exp(0.5 * rotVec) を生成する。
        /// 微小角ではテイラー近似へフォールバックし 0/0 による NaN を防ぐ。
        /// </summary>
        public static quaternion FromRotationVector(float3 rotVec)
        {
            return new quaternion((float4)FromRotationVectorD((double3)rotVec));
        }

        /// <summary>
        /// ワールド空間の微小／有限回転ベクトル worldDeltaTheta [rad] を姿勢 q へ左乗算で適用する。
        /// </summary>
        public static quaternion IntegrateWorldRotation(quaternion q, float3 worldDeltaTheta)
        {
            if (math.lengthsq(worldDeltaTheta) <= 0.0f)
            {
                return new quaternion((float4)NormalizeQuatD((double4)q.value));
            }

            double4 dq = FromRotationVectorD((double3)worldDeltaTheta);
            return new quaternion((float4)NormalizeQuatD(MulQuatD(dq, NormalizeQuatD((double4)q.value))));
        }

        /// <summary>
        /// 対象クォータニオン targetQ の符号を referenceQ と同一半球（dot >= 0）へ揃える。
        /// </summary>
        public static quaternion AlignHemisphere(quaternion referenceQ, quaternion targetQ)
        {
            double4 normalized = NormalizeQuatD((double4)targetQ.value);
            if (math.dot((double4)referenceQ.value, normalized) < 0.0)
            {
                normalized = -normalized;
            }

            return new quaternion((float4)normalized);
        }

        /// <summary>
        /// 前サブステップ姿勢 prevQ から現姿勢 currQ への最短経路回転に基づき、
        /// ワールド空間角速度 omega [rad/s] を抽出する（倍精度中間評価で Burst/Mono 1-ULP 乖離を抑止）。
        /// </summary>
        public static float3 ExtractWorldAngularVelocity(quaternion prevQ, quaternion currQ, float invDt)
        {
            double4 dq = MulQuatD(NormalizeQuatD((double4)currQ.value), ConjQuatD(NormalizeQuatD((double4)prevQ.value)));
            if (dq.w < 0.0)
            {
                dq = -dq;
            }

            double3 imag = dq.xyz;
            double sinHalf = math.length(imag);
            double invDtD = invDt;
            if (sinHalf < SmallAngleThreshold)
            {
                return (float3)((2.0 * invDtD) * imag);
            }

            double halfAngle = math.atan2(sinHalf, math.clamp(dq.w, 0.0, 1.0));
            double scale = (2.0 * halfAngle * invDtD) / sinHalf;
            return (float3)(imag * scale);
        }

        /// <summary>
        /// 隣接セグメント姿勢 (qA, qB) の離散ダルブー誤差 C_bt = 2 * Im(conj(qA) * qB) - l * Omega^0 [rad] を
        /// セグメント A のローカル座標系で評価する（最短経路符号整合付き・倍精度中間評価）。
        /// </summary>
        public static float3 ComputeDarbouxError(quaternion qA, quaternion qB, float segmentLength, float3 restDarboux)
        {
            double4 qRel = MulQuatD(ConjQuatD(NormalizeQuatD((double4)qA.value)), NormalizeQuatD((double4)qB.value));
            if (qRel.w < 0.0)
            {
                qRel = -qRel;
            }

            return (float3)(2.0 * qRel.xyz - (double)segmentLength * (double3)restDarboux);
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

            double3 vd = (double3)v;
            double lenSq = math.lengthsq(vd);
            double maxD = maxMagnitude;
            if (lenSq > maxD * maxD && lenSq > 0.0)
            {
                return (float3)(vd * (maxD / math.sqrt(lenSq)));
            }

            return v;
        }
    }
}
