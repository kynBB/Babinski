using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Collision
{
    /// <summary>
    /// 解析ボディ SDF の評価結果（符号付き距離・滑らかな外向き単位法線・ボディ表面のサブステップ変位・支配的プリミティブ ID）。
    /// </summary>
    public struct SdfSample
    {
        public float Distance;
        public float3 Normal;
        public float3 BodyDisplacement;
        public int DominantPrimitiveIndex;
    }

    /// <summary>
    /// サブステップ進行度 <c>[prevTau, currTau]</c> に対して事前補間・逆回転展開済みの単一 SDF プリミティブ。
    /// 距離評価のホットパスで参照するフィールドを先頭に配置し、回転変位情報は貫通・sticky 時のみ参照する。
    /// UnityEngine 非依存・Zero-GC・Burst 互換。
    /// </summary>
    public struct EvaluatedSdfPrimitive
    {
        internal const byte TaperedModeNormal = 0;
        internal const byte TaperedModeDegenerateH = 1;
        internal const byte TaperedModeDegenerateSlope = 2;

        // Hot distance fields
        public SdfPrimitiveType Type;
        internal byte TaperedMode;
        public double3 CurrPosition;
        public double4 CurrInvRotation;
        public double3 CurrDims;
        internal double TaperedRadiusA;
        internal double TaperedRadiusB;
        internal double TaperedH;
        internal double TaperedB;
        internal double TaperedA;
        internal double TaperedAH;

        // Motion / displacement fields (penetrating or sticky points only)
        public byte HasRotationDelta;
        public double3 PositionDelta;
        public double4 DeltaRot;
    }

    /// <summary>
    /// 同一サブステップ内で定数となる最大 12 プリミティブ分の事前補間済み SDF リグ（Zero-GC / Burst 互換固定スロット）。
    /// </summary>
    public struct EvaluatedBodySdfRig
    {
        public int PrimitiveCount;
        public float SmoothMinK;
        internal double SmoothMinKD;
        internal double InvSafeLipschitz;

        internal EvaluatedSdfPrimitive _p0;
        internal EvaluatedSdfPrimitive _p1;
        internal EvaluatedSdfPrimitive _p2;
        internal EvaluatedSdfPrimitive _p3;
        internal EvaluatedSdfPrimitive _p4;
        internal EvaluatedSdfPrimitive _p5;
        internal EvaluatedSdfPrimitive _p6;
        internal EvaluatedSdfPrimitive _p7;
        internal EvaluatedSdfPrimitive _p8;
        internal EvaluatedSdfPrimitive _p9;
        internal EvaluatedSdfPrimitive _p10;
        internal EvaluatedSdfPrimitive _p11;

        public static EvaluatedBodySdfRig Empty => new EvaluatedBodySdfRig
        {
            PrimitiveCount = 0,
            SmoothMinK = 0.03f,
            SmoothMinKD = 0.03,
            InvSafeLipschitz = 0.0
        };

        internal readonly EvaluatedSdfPrimitive GetPrimitiveOrDefault(int index)
        {
            switch (index)
            {
                case 0: return _p0;
                case 1: return _p1;
                case 2: return _p2;
                case 3: return _p3;
                case 4: return _p4;
                case 5: return _p5;
                case 6: return _p6;
                case 7: return _p7;
                case 8: return _p8;
                case 9: return _p9;
                case 10: return _p10;
                case 11: return _p11;
                default: return default;
            }
        }
    }

    /// <summary>
    /// 楕円球・カプセル・テーパーカプセルを Polynomial Smooth-Min で合成する解析ボディ SDF 評価器。
    /// UnityEngine 非依存・Zero-GC・Burst 互換。
    /// </summary>
    /// <remarks>
    /// 防御的注記（倍精度中間演算）: プリミティブ距離・Polynomial Smooth-Min・四面体中心差分法線およびクォータニオン変換に
    /// 倍精度（<c>double</c> / <c>double3</c> / <c>double4</c>）中間演算を用いるのは、float32 の差分桁落ちと
    /// Mono JIT / Burst（<c>FloatMode.Strict</c>）間の法線・距離 1-ULP 乖離を抑止するためである。
    /// 将来の性能最適化で <c>float32</c> 化を検討する場合は、四面体勾配の桁落ちや衝突判定分岐の乖離リスクを踏まえ、
    /// <c>PonytailSubstepBurstJob</c> 側と対称にプロファイル実測を行い、<c>BurstSolverEquivalenceTests</c>・
    /// <c>CollisionAndFrictionTests</c>・<c>PhysicsCoreStabilityTests</c> で等価性・非貫通・法線連続性を再確認すること。
    /// </remarks>
    public static class BodySdfEvaluator
    {
        private const float MinDimension = 1.0e-4f;
        private const float GradientEpsilon = 1.0e-4f;
        private const float SmoothMinEpsilon = 1.0e-6f;

        /// <summary>
        /// サブステップ進行度 <c>[prevTau, currTau]</c> に対してリグ内の全アクティブプリミティブの姿勢・逆回転・
        /// テーパー定数・サブステップ変位を 1 回だけ事前補間する（倍精度維持・Zero-GC・Burst 互換）。
        /// </summary>
        public static EvaluatedBodySdfRig Precompute(in BodySdfRigPair rig, float prevTau, float currTau)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            float kF = math.max(0.0f, rig.SmoothMinK);
            EvaluatedBodySdfRig result = new EvaluatedBodySdfRig
            {
                PrimitiveCount = count,
                SmoothMinK = kF,
                SmoothMinKD = math.max(0.0, (double)rig.SmoothMinK)
            };

            if (count <= 0)
            {
                return result;
            }

            double maxLip = 1.0;
            if (count > 0) { result._p0 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(0), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p0)); }
            if (count > 1) { result._p1 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(1), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p1)); }
            if (count > 2) { result._p2 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(2), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p2)); }
            if (count > 3) { result._p3 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(3), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p3)); }
            if (count > 4) { result._p4 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(4), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p4)); }
            if (count > 5) { result._p5 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(5), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p5)); }
            if (count > 6) { result._p6 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(6), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p6)); }
            if (count > 7) { result._p7 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(7), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p7)); }
            if (count > 8) { result._p8 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(8), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p8)); }
            if (count > 9) { result._p9 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(9), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p9)); }
            if (count > 10) { result._p10 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(10), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p10)); }
            if (count > 11) { result._p11 = PrecomputePrimitive(rig.GetPrimitiveOrDefault(11), prevTau, currTau); maxLip = math.max(maxLip, ComputePrimitiveLipschitzUpperBound(in result._p11)); }
            // 浮動小数点丸めに対する 2% の保守的安全マージン
            result.InvSafeLipschitz = (math.isfinite(maxLip) && maxLip > 0.0) ? (1.0 / (maxLip * 1.02)) : 0.0;
            return result;
        }

        private static double ComputePrimitiveLipschitzUpperBound(in EvaluatedSdfPrimitive prim)
        {
            if (prim.Type != SdfPrimitiveType.Ellipsoid)
            {
                return 1.0;
            }

            // Quilez 楕円体 SDF d = k0*(k0-1)/k1 は外部 (k0 > 1) で |∇d| <= max(2, (rMax/rMin)^2) を満たす。
            // PolynomialSmoothMin は非負重み凸結合を含むため max_i Lip(d_i) が合成 SDF の保守的 Lipschitz 上界になる。
            double3 r = math.max(prim.CurrDims, new double3(MinDimension));
            double rMin = math.cmin(r);
            double rMax = math.cmax(r);
            double rho = rMax / rMin;
            return math.max(2.0, rho * rho);
        }

        private static EvaluatedSdfPrimitive PrecomputePrimitive(in BodySdfPrimitivePair prim, float prevTau, float currTau)
        {
            if (prim.Type == SdfPrimitiveType.None)
            {
                return default;
            }

            SdfPrimitivePose currPose = prim.Evaluate(currTau);
            SdfPrimitivePose prevPose = prevTau == currTau ? currPose : prim.Evaluate(prevTau);
            double4 qCurrN = NormalizeQuaternionDouble(currPose.Rotation);
            double4 currInvQ = new double4(-qCurrN.xyz, qCurrN.w);
            double3 currPos = (double3)currPose.Position;
            double3 currDims = (double3)currPose.RadiiOrDims;
            bool hasRotDelta = !math.all(prevPose.Rotation.value == currPose.Rotation.value);
            double4 deltaRot = hasRotDelta
                ? MulQuatDouble(NormalizeQuaternionDouble(prevPose.Rotation), currInvQ)
                : new double4(0.0, 0.0, 0.0, 1.0);

            byte taperedMode = EvaluatedSdfPrimitive.TaperedModeNormal;
            double tRa = 0.0;
            double tRb = 0.0;
            double tH = 0.0;
            double tB = 0.0;
            double tA = 0.0;
            double tAh = 0.0;

            if (prim.Type == SdfPrimitiveType.TaperedCapsule)
            {
                tRa = math.max(currDims.x, (double)MinDimension);
                tRb = math.max(currDims.y, (double)MinDimension);
                tH = 2.0 * math.max(currDims.z, 0.0);
                if (tH <= 1.0e-6)
                {
                    taperedMode = EvaluatedSdfPrimitive.TaperedModeDegenerateH;
                }
                else
                {
                    tB = (tRa - tRb) / tH;
                    if (math.abs(tB) >= 0.9999)
                    {
                        taperedMode = EvaluatedSdfPrimitive.TaperedModeDegenerateSlope;
                    }
                    else
                    {
                        taperedMode = EvaluatedSdfPrimitive.TaperedModeNormal;
                        tA = math.sqrt(math.max(1.0e-8, 1.0 - tB * tB));
                        tAh = tA * tH;
                    }
                }
            }

            return new EvaluatedSdfPrimitive
            {
                Type = prim.Type,
                TaperedMode = taperedMode,
                CurrPosition = currPos,
                CurrInvRotation = currInvQ,
                CurrDims = currDims,
                TaperedRadiusA = tRa,
                TaperedRadiusB = tRb,
                TaperedH = tH,
                TaperedB = tB,
                TaperedA = tA,
                TaperedAH = tAh,
                HasRotationDelta = hasRotDelta ? (byte)1 : (byte)0,
                PositionDelta = currPos - (double3)prevPose.Position,
                DeltaRot = deltaRot
            };
        }

        /// <summary>
        /// 事前補間済み単一プリミティブの符号付き距離 [m] を評価する（ローカル Y 軸をカプセル中心軸とする・Burst 互換）。
        /// </summary>
        public static float EvaluatePrimitiveDistance(in EvaluatedSdfPrimitive prim, float3 worldPos)
        {
            return (float)EvaluatePrecomputedPrimitiveDistanceDouble(in prim, (double3)worldPos);
        }

        private static double EvaluatePrecomputedPrimitiveDistanceDouble(in EvaluatedSdfPrimitive prim, double3 worldPos)
        {
            if (prim.Type == SdfPrimitiveType.None)
            {
                return double.PositiveInfinity;
            }

            double3 pLocal = RotateByQuaternionDouble(prim.CurrInvRotation, worldPos - prim.CurrPosition);

            switch (prim.Type)
            {
                case SdfPrimitiveType.Ellipsoid:
                    return EvaluateEllipsoidLocalDouble(pLocal, prim.CurrDims);

                case SdfPrimitiveType.Capsule:
                    return EvaluateCapsuleLocalDouble(pLocal, prim.CurrDims.x, prim.CurrDims.y);

                case SdfPrimitiveType.TaperedCapsule:
                    return EvaluatePrecomputedTaperedCapsuleLocalDouble(pLocal, in prim);

                default:
                    return double.PositiveInfinity;
            }
        }

        private static double EvaluatePrecomputedTaperedCapsuleLocalDouble(double3 pLocal, in EvaluatedSdfPrimitive prim)
        {
            if (prim.TaperedMode == EvaluatedSdfPrimitive.TaperedModeDegenerateH)
            {
                return math.length(pLocal) - math.max(prim.TaperedRadiusA, prim.TaperedRadiusB);
            }

            double3 p = new double3(pLocal.x, pLocal.y + prim.CurrDims.z, pLocal.z);
            if (prim.TaperedMode == EvaluatedSdfPrimitive.TaperedModeDegenerateSlope)
            {
                double dA = math.length(p) - prim.TaperedRadiusA;
                double dB = math.length(p - new double3(0.0, prim.TaperedH, 0.0)) - prim.TaperedRadiusB;
                return math.min(dA, dB);
            }

            double2 q = new double2(math.length(p.xz), p.y);
            double k = math.dot(q, new double2(-prim.TaperedB, prim.TaperedA));

            if (k < 0.0)
            {
                return math.length(q) - prim.TaperedRadiusA;
            }

            if (k > prim.TaperedAH)
            {
                return math.length(q - new double2(0.0, prim.TaperedH)) - prim.TaperedRadiusB;
            }

            return math.dot(q, new double2(prim.TaperedA, prim.TaperedB)) - prim.TaperedRadiusA;
        }

        /// <summary>
        /// 事前補間済み単一プリミティブの滑らかな外向き単位法線を四面体中心差分で評価する（Burst 互換）。
        /// </summary>
        public static float3 EvaluatePrimitiveNormal(in EvaluatedSdfPrimitive prim, float3 worldPos)
        {
            if (prim.Type == SdfPrimitiveType.None)
            {
                return float3.zero;
            }

            const double e = GradientEpsilon;
            double3 wp = (double3)worldPos;
            double3 k1 = new double3(1.0, -1.0, -1.0);
            double3 k2 = new double3(-1.0, -1.0, 1.0);
            double3 k3 = new double3(-1.0, 1.0, -1.0);
            double3 k4 = new double3(1.0, 1.0, 1.0);

            double3 grad =
                k1 * EvaluatePrecomputedPrimitiveDistanceDouble(in prim, wp + k1 * e) +
                k2 * EvaluatePrecomputedPrimitiveDistanceDouble(in prim, wp + k2 * e) +
                k3 * EvaluatePrecomputedPrimitiveDistanceDouble(in prim, wp + k3 * e) +
                k4 * EvaluatePrecomputedPrimitiveDistanceDouble(in prim, wp + k4 * e);

            double3 fallback = NormalizeVec3Double(wp - prim.CurrPosition, new double3(0.0, 1.0, 0.0));
            return (float3)NormalizeVec3Double(grad, fallback);
        }

        /// <summary>
        /// 単一プリミティブの符号付き距離 [m] を評価する（ローカル Y 軸をカプセル中心軸とする）。
        /// </summary>
        public static float EvaluatePrimitiveDistance(
            SdfPrimitiveType type,
            in SdfPrimitivePose pose,
            float3 worldPos)
        {
            return (float)EvaluatePrimitiveDistanceDouble(type, pose, (double3)worldPos);
        }

        private static double EvaluatePrimitiveDistanceDouble(
            SdfPrimitiveType type,
            in SdfPrimitivePose pose,
            double3 worldPos)
        {
            if (type == SdfPrimitiveType.None)
            {
                return double.PositiveInfinity;
            }

            double4 qNorm = NormalizeQuaternionDouble(pose.Rotation);
            double3 pLocal = RotateByInverseQuaternionDouble(qNorm, worldPos - (double3)pose.Position);
            double3 dims = (double3)pose.RadiiOrDims;

            switch (type)
            {
                case SdfPrimitiveType.Ellipsoid:
                    return EvaluateEllipsoidLocalDouble(pLocal, dims);

                case SdfPrimitiveType.Capsule:
                    return EvaluateCapsuleLocalDouble(pLocal, dims.x, dims.y);

                case SdfPrimitiveType.TaperedCapsule:
                    return EvaluateTaperedCapsuleLocalDouble(pLocal, dims.x, dims.y, dims.z);

                default:
                    return double.PositiveInfinity;
            }
        }

        /// <summary>
        /// 単一プリミティブの滑らかな外向き単位法線を四面体中心差分で評価する。
        /// 複数プリミティブ継ぎ目・コーナーでの接触面別 sticky 再適用時の法線整合検証に使用する。
        /// </summary>
        public static float3 EvaluatePrimitiveNormal(
            SdfPrimitiveType type,
            in SdfPrimitivePose pose,
            float3 worldPos)
        {
            if (type == SdfPrimitiveType.None)
            {
                return float3.zero;
            }

            const double e = GradientEpsilon;
            double3 wp = (double3)worldPos;
            double3 k1 = new double3(1.0, -1.0, -1.0);
            double3 k2 = new double3(-1.0, -1.0, 1.0);
            double3 k3 = new double3(-1.0, 1.0, -1.0);
            double3 k4 = new double3(1.0, 1.0, 1.0);

            double3 grad =
                k1 * EvaluatePrimitiveDistanceDouble(type, pose, wp + k1 * e) +
                k2 * EvaluatePrimitiveDistanceDouble(type, pose, wp + k2 * e) +
                k3 * EvaluatePrimitiveDistanceDouble(type, pose, wp + k3 * e) +
                k4 * EvaluatePrimitiveDistanceDouble(type, pose, wp + k4 * e);

            double3 fallback = NormalizeVec3Double(wp - (double3)pose.Position, new double3(0.0, 1.0, 0.0));
            return (float3)NormalizeVec3Double(grad, fallback);
        }

        /// <summary>
        /// 二次 Polynomial Smooth-Min を計算し、第2引数側の C1 勾配重み weightSecond in [0, 1] を返す。
        /// </summary>
        public static float PolynomialSmoothMin(float d1, float d2, float k, out float weightSecond)
        {
            if (!math.isfinite(d1))
            {
                weightSecond = 1.0f;
                return d2;
            }

            if (!math.isfinite(d2))
            {
                weightSecond = 0.0f;
                return d1;
            }

            if (k <= SmoothMinEpsilon)
            {
                if (d2 < d1)
                {
                    weightSecond = 1.0f;
                    return d2;
                }

                weightSecond = 0.0f;
                return d1;
            }

            float h = math.max(k - math.abs(d1 - d2), 0.0f) / k;
            float halfH = 0.5f * h;
            if (d2 < d1)
            {
                weightSecond = 1.0f - halfH;
                return d2 - 0.25f * k * h * h;
            }

            weightSecond = halfH;
            return d1 - 0.25f * k * h * h;
        }

        private static double PolynomialSmoothMinDouble(double d1, double d2, double k, out double weightSecond)
        {
            if (!math.isfinite(d1))
            {
                weightSecond = 1.0;
                return d2;
            }

            if (!math.isfinite(d2))
            {
                weightSecond = 0.0;
                return d1;
            }

            if (k <= SmoothMinEpsilon)
            {
                if (d2 < d1)
                {
                    weightSecond = 1.0;
                    return d2;
                }

                weightSecond = 0.0;
                return d1;
            }

            double h = math.max(k - math.abs(d1 - d2), 0.0) / k;
            double halfH = 0.5 * h;
            if (d2 < d1)
            {
                weightSecond = 1.0 - halfH;
                return d2 - 0.25 * k * h * h;
            }

            weightSecond = halfH;
            return d1 - 0.25 * k * h * h;
        }

        /// <summary>
        /// 時刻進行度 tau における合成 SDF の符号付き距離のみを高速評価する（非貫通点の早期棄却用・Burst 互換）。
        /// </summary>
        public static float EvaluateDistance(in BodySdfRigPair rig, float tau, float3 worldPos)
        {
            return (float)EvaluateDistanceDouble(rig, tau, (double3)worldPos);
        }

        private static double EvaluateDistanceDouble(in BodySdfRigPair rig, float tau, double3 worldPos)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            if (count <= 0)
            {
                return double.PositiveInfinity;
            }

            double k = math.max(0.0, (double)rig.SmoothMinK);
            double dAcc = double.PositiveInfinity;

            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitiveOrDefault(i);
                if (prim.Type == SdfPrimitiveType.None)
                {
                    continue;
                }

                SdfPrimitivePose pose = prim.Evaluate(tau);
                double d = EvaluatePrimitiveDistanceDouble(prim.Type, pose, worldPos);
                dAcc = PolynomialSmoothMinDouble(dAcc, d, k, out _);
            }

            return dAcc;
        }

        /// <summary>
        /// 事前補間済みリグを用いて合成 SDF の符号付き距離のみを高速評価する（非貫通点の早期棄却用・Burst 互換）。
        /// </summary>
        public static float EvaluateDistance(in EvaluatedBodySdfRig rig, float3 worldPos)
        {
            return (float)EvaluateDistanceDouble(in rig, (double3)worldPos);
        }

        private static double EvaluateDistanceDouble(in EvaluatedBodySdfRig rig, double3 worldPos)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            if (count <= 0)
            {
                return double.PositiveInfinity;
            }

            double k = rig.SmoothMinKD;
            double dAcc = double.PositiveInfinity;

            if (count > 0 && rig._p0.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p0, worldPos), k, out _);
            if (count > 1 && rig._p1.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p1, worldPos), k, out _);
            if (count > 2 && rig._p2.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p2, worldPos), k, out _);
            if (count > 3 && rig._p3.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p3, worldPos), k, out _);
            if (count > 4 && rig._p4.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p4, worldPos), k, out _);
            if (count > 5 && rig._p5.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p5, worldPos), k, out _);
            if (count > 6 && rig._p6.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p6, worldPos), k, out _);
            if (count > 7 && rig._p7.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p7, worldPos), k, out _);
            if (count > 8 && rig._p8.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p8, worldPos), k, out _);
            if (count > 9 && rig._p9.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p9, worldPos), k, out _);
            if (count > 10 && rig._p10.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p10, worldPos), k, out _);
            if (count > 11 && rig._p11.Type != SdfPrimitiveType.None) dAcc = PolynomialSmoothMinDouble(dAcc, EvaluatePrecomputedPrimitiveDistanceDouble(in rig._p11, worldPos), k, out _);

            return dAcc;
        }

        /// <summary>
        /// 事前補間済みリグを用いて合成 SDF の距離・滑らかな外向き単位法線（四面体中心差分・倍精度評価）・
        /// Smooth-Min 勾配重み付きボディ表面変位を評価する（Burst 互換）。
        /// </summary>
        public static SdfSample Evaluate(in EvaluatedBodySdfRig rig, float3 worldPos)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            if (count <= 0)
            {
                return new SdfSample
                {
                    Distance = float.PositiveInfinity,
                    Normal = new float3(0.0f, 1.0f, 0.0f),
                    BodyDisplacement = float3.zero,
                    DominantPrimitiveIndex = -1
                };
            }

            double k = rig.SmoothMinKD;
            double dAcc = double.PositiveInfinity;
            double3 bodyDispAcc = double3.zero;
            double3 wp = (double3)worldPos;
            double3 dominantCenter = wp;
            double bestRawDist = double.PositiveInfinity;
            int dominantPrimitiveIndex = -1;

            if (count > 0 && rig._p0.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p0, 0, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 1 && rig._p1.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p1, 1, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 2 && rig._p2.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p2, 2, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 3 && rig._p3.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p3, 3, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 4 && rig._p4.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p4, 4, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 5 && rig._p5.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p5, 5, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 6 && rig._p6.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p6, 6, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 7 && rig._p7.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p7, 7, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 8 && rig._p8.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p8, 8, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 9 && rig._p9.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p9, 9, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 10 && rig._p10.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p10, 10, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);
            if (count > 11 && rig._p11.Type != SdfPrimitiveType.None) AccumulatePrecomputedPrimitiveEvaluate(in rig._p11, 11, wp, k, ref dAcc, ref bodyDispAcc, ref bestRawDist, ref dominantCenter, ref dominantPrimitiveIndex);

            if (!math.isfinite(dAcc))
            {
                return new SdfSample
                {
                    Distance = float.PositiveInfinity,
                    Normal = new float3(0.0f, 1.0f, 0.0f),
                    BodyDisplacement = float3.zero,
                    DominantPrimitiveIndex = -1
                };
            }

            // 四面体 4 点ステンシルを倍精度で評価し、float32 差分桁落ちおよび Burst/Mono 間の法線乖離を解消
            const double e = GradientEpsilon;
            double3 k1 = new double3(1.0, -1.0, -1.0);
            double3 k2 = new double3(-1.0, -1.0, 1.0);
            double3 k3 = new double3(-1.0, 1.0, -1.0);
            double3 k4 = new double3(1.0, 1.0, 1.0);

            double3 grad =
                k1 * EvaluateDistanceDouble(in rig, wp + k1 * e) +
                k2 * EvaluateDistanceDouble(in rig, wp + k2 * e) +
                k3 * EvaluateDistanceDouble(in rig, wp + k3 * e) +
                k4 * EvaluateDistanceDouble(in rig, wp + k4 * e);

            double3 fallbackNormal = NormalizeVec3Double(wp - dominantCenter, new double3(0.0, 1.0, 0.0));
            double3 normal = NormalizeVec3Double(grad, fallbackNormal);

            return new SdfSample
            {
                Distance = (float)dAcc,
                Normal = (float3)normal,
                BodyDisplacement = (float3)bodyDispAcc,
                DominantPrimitiveIndex = dominantPrimitiveIndex
            };
        }

        private static void AccumulatePrecomputedPrimitiveEvaluate(
            in EvaluatedSdfPrimitive prim,
            int index,
            double3 wp,
            double k,
            ref double dAcc,
            ref double3 bodyDispAcc,
            ref double bestRawDist,
            ref double3 dominantCenter,
            ref int dominantPrimitiveIndex)
        {
            double d = EvaluatePrecomputedPrimitiveDistanceDouble(in prim, wp);
            if (d < bestRawDist)
            {
                bestRawDist = d;
                dominantCenter = prim.CurrPosition;
                dominantPrimitiveIndex = index;
            }

            double3 primDisp;
            if (prim.HasRotationDelta == 0)
            {
                primDisp = prim.PositionDelta;
            }
            else
            {
                double3 relCurr = wp - prim.CurrPosition;
                double3 rotatedRel = RotateByQuaternionDouble(prim.DeltaRot, relCurr);
                primDisp = prim.PositionDelta + (relCurr - rotatedRel);
            }

            dAcc = PolynomialSmoothMinDouble(dAcc, d, k, out double weightSecond);
            bodyDispAcc = math.lerp(bodyDispAcc, primDisp, weightSecond);
        }

        /// <summary>
        /// 合成 SDF の距離・滑らかな外向き単位法線（四面体中心差分・倍精度評価）・
        /// Smooth-Min 勾配重み付きボディ表面変位（prevTau -> currTau）を評価する（Burst 互換）。
        /// </summary>
        public static SdfSample Evaluate(in BodySdfRigPair rig, float prevTau, float currTau, float3 worldPos)
        {
            EvaluatedBodySdfRig evaluated = Precompute(in rig, prevTau, currTau);
            return Evaluate(in evaluated, worldPos);
        }

        /// <summary>
        /// 頭・首・左右鎖骨肩・上胴・下胴・左右上腕の 8 プリミティブからなる SI 単位系ダミー上半身 SDF リグペアを生成する。
        /// テストおよび Phase 1 Unity デバッグハーネス（#6）の共通フィクスチャとして使用可能。
        /// </summary>
        public static BodySdfRigPair CreateDummyUpperBodyRigPair(
            float3 prevRootPos,
            quaternion prevRootRot,
            float3 currRootPos,
            quaternion currRootRot,
            float smoothMinK = 0.03f)
        {
            quaternion qPrev = math.normalizesafe(prevRootRot);
            quaternion qCurr = math.normalizesafe(currRootRot);

            BodySdfRigPair rig = new BodySdfRigPair
            {
                PrimitiveCount = 0,
                SmoothMinK = math.max(0.0f, smoothMinK)
            };

            // ローカル基準: 胸骨中央付近を (0, 0, 0)、+Y 上、+Z 前方とする（SI 単位系 [m]）
            // 0: 頭部（楕円球）
            AddBodyPrimitive(ref rig, 0, SdfPrimitiveType.Ellipsoid,
                new float3(0.0f, 0.25f, 0.01f), quaternion.identity, new float3(0.085f, 0.105f, 0.095f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 1: 首（カプセル）
            AddBodyPrimitive(ref rig, 1, SdfPrimitiveType.Capsule,
                new float3(0.0f, 0.13f, 0.0f), quaternion.identity, new float3(0.048f, 0.045f, 0.0f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 2: 左鎖骨〜左肩（テーパーカプセル: 首付け根側太め → 肩先端側細め、わずかに下傾き）
            AddBodyPrimitive(ref rig, 2, SdfPrimitiveType.TaperedCapsule,
                new float3(-0.095f, 0.065f, 0.0f), quaternion.RotateZ(math.radians(80.0f)), new float3(0.056f, 0.048f, 0.065f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 3: 右鎖骨〜右肩（テーパーカプセル）
            AddBodyPrimitive(ref rig, 3, SdfPrimitiveType.TaperedCapsule,
                new float3(0.095f, 0.065f, 0.0f), quaternion.RotateZ(math.radians(-80.0f)), new float3(0.056f, 0.048f, 0.065f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 4: 上胴・胸郭（楕円球）
            AddBodyPrimitive(ref rig, 4, SdfPrimitiveType.Ellipsoid,
                new float3(0.0f, -0.02f, 0.0f), quaternion.identity, new float3(0.135f, 0.125f, 0.095f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 5: 下胴・腰部（カプセル）
            AddBodyPrimitive(ref rig, 5, SdfPrimitiveType.Capsule,
                new float3(0.0f, -0.22f, 0.0f), quaternion.identity, new float3(0.115f, 0.11f, 0.0f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 6: 左上腕（カプセル）
            AddBodyPrimitive(ref rig, 6, SdfPrimitiveType.Capsule,
                new float3(-0.185f, -0.06f, 0.0f), quaternion.RotateZ(math.radians(-6.0f)), new float3(0.044f, 0.115f, 0.0f),
                prevRootPos, qPrev, currRootPos, qCurr);

            // 7: 右上腕（カプセル）
            AddBodyPrimitive(ref rig, 7, SdfPrimitiveType.Capsule,
                new float3(0.185f, -0.06f, 0.0f), quaternion.RotateZ(math.radians(6.0f)), new float3(0.044f, 0.115f, 0.0f),
                prevRootPos, qPrev, currRootPos, qCurr);

            return rig;
        }

        private static void AddBodyPrimitive(
            ref BodySdfRigPair rig,
            int index,
            SdfPrimitiveType type,
            float3 localPos,
            quaternion localRot,
            float3 dims,
            float3 prevRootPos,
            quaternion prevRootRot,
            float3 currRootPos,
            quaternion currRootRot)
        {
            SdfPrimitivePose prevPose = new SdfPrimitivePose(
                prevRootPos + math.mul(prevRootRot, localPos),
                math.mul(prevRootRot, localRot),
                dims);

            SdfPrimitivePose currPose = new SdfPrimitivePose(
                currRootPos + math.mul(currRootRot, localPos),
                math.mul(currRootRot, localRot),
                dims);

            rig.SetPrimitive(index, new BodySdfPrimitivePair
            {
                Type = type,
                Prev = prevPose,
                Curr = currPose
            });
        }

        private static double4 NormalizeQuaternionDouble(quaternion q)
        {
            double4 x = (double4)q.value;
            double lenSq = math.dot(x, x);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return new double4(0.0, 0.0, 0.0, 1.0);
            }

            return x / math.sqrt(lenSq);
        }

        private static double4 MulQuatDouble(double4 a, double4 b)
        {
            return new double4(
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
        }

        private static double3 RotateByQuaternionDouble(double4 qNorm, double3 v)
        {
            double3 qXyz = qNorm.xyz;
            double qW = qNorm.w;
            double3 t = 2.0 * math.cross(qXyz, v);
            return v + qW * t + math.cross(qXyz, t);
        }

        private static double3 RotateByInverseQuaternionDouble(double4 qNorm, double3 v)
        {
            double3 qInvXyz = -qNorm.xyz;
            double qInvW = qNorm.w;
            double3 t = 2.0 * math.cross(qInvXyz, v);
            return v + qInvW * t + math.cross(qInvXyz, t);
        }

        private static double3 NormalizeVec3Double(double3 v, double3 fallback)
        {
            double lenSq = math.dot(v, v);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return fallback;
            }

            return v / math.sqrt(lenSq);
        }

        private static double EvaluateEllipsoidLocalDouble(double3 p, double3 radii)
        {
            double3 r = math.max(radii, new double3(MinDimension));
            double k0 = math.length(p / r);
            if (k0 < 1.0e-6)
            {
                return -math.cmin(r);
            }

            double k1 = math.length(p / (r * r));
            if (k1 <= 1.0e-12)
            {
                return -math.cmin(r);
            }

            return k0 * (k0 - 1.0) / k1;
        }

        private static double EvaluateCapsuleLocalDouble(double3 p, double radius, double halfLength)
        {
            double r = math.max(radius, (double)MinDimension);
            double h = math.max(halfLength, 0.0);
            double3 q = p;
            q.y -= math.clamp(q.y, -h, h);
            return math.length(q) - r;
        }

        private static double EvaluateTaperedCapsuleLocalDouble(double3 pLocal, double radiusA, double radiusB, double halfLength)
        {
            double rA = math.max(radiusA, (double)MinDimension);
            double rB = math.max(radiusB, (double)MinDimension);
            double h = 2.0 * math.max(halfLength, 0.0);

            if (h <= 1.0e-6)
            {
                return math.length(pLocal) - math.max(rA, rB);
            }

            double3 p = new double3(pLocal.x, pLocal.y + halfLength, pLocal.z);
            double b = (rA - rB) / h;

            if (math.abs(b) >= 0.9999)
            {
                double dA = math.length(p) - rA;
                double dB = math.length(p - new double3(0.0, h, 0.0)) - rB;
                return math.min(dA, dB);
            }

            double a = math.sqrt(math.max(1.0e-8, 1.0 - b * b));
            double2 q = new double2(math.length(p.xz), p.y);
            double k = math.dot(q, new double2(-b, a));

            if (k < 0.0)
            {
                return math.length(q) - rA;
            }

            if (k > a * h)
            {
                return math.length(q - new double2(0.0, h)) - rB;
            }

            return math.dot(q, new double2(a, b)) - rA;
        }
    }
}
