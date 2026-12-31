using System;
using System.Diagnostics;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// 事前補間比較ベンチマークの数値検証・DCE 抑止用チェックサム（Burst 互換）。
    /// </summary>
    public struct BodySdfBenchChecksum
    {
        public double DistanceSum;
        public double NormalSum;
        public double DisplacementSum;
        public long DominantIndexSum;
        public int PenetrationCount;
    }

    /// <summary>
    /// 固定貫通率ベンチマークの 1 条件分の計測結果（ms/frame 中央値）。
    /// </summary>
    public struct BodySdfBenchResult
    {
        public float TargetPenetrationRate;
        public int PointCount;
        public int Substeps;
        public int PassesPerSubstep;
        public int ActualPenetrationCountPerPass;
        public double DirectMedianMs;
        public double PrecomputedMedianMs;
        public double SpeedupRatio;
        public BodySdfBenchChecksum DirectChecksum;
        public BodySdfBenchChecksum PrecomputedChecksum;
    }

    /// <summary>
    /// PR #91 以前の挙動（毎点・毎プリミティブで <c>SlerpExact</c> を再計算）を再現する
    /// 比較用レガシー参照評価器（テスト／ベンチ専用・Burst 互換・Zero-GC）。
    /// </summary>
    internal static class BodySdfLegacyReferenceEvaluator
    {
        private const float MinDimension = 1.0e-4f;
        private const float GradientEpsilon = 1.0e-4f;
        private const float SmoothMinEpsilon = 1.0e-6f;

        internal static float EvaluateDistance(in BodySdfRigPair rig, float tau, float3 worldPos)
        {
            return (float)EvaluateDistanceDouble(in rig, tau, (double3)worldPos);
        }

        internal static SdfSample Evaluate(in BodySdfRigPair rig, float prevTau, float currTau, float3 worldPos)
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

            double k = math.max(0.0, (double)rig.SmoothMinK);
            double dAcc = double.PositiveInfinity;
            double3 bodyDispAcc = double3.zero;
            double3 wp = (double3)worldPos;
            double3 dominantCenter = wp;
            double bestRawDist = double.PositiveInfinity;
            int dominantPrimitiveIndex = -1;

            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitiveOrDefault(i);
                if (prim.Type == SdfPrimitiveType.None)
                {
                    continue;
                }

                SdfPrimitivePose currPose = prim.Evaluate(currTau);
                double d = EvaluatePrimitiveDistanceDouble(prim.Type, in currPose, wp);

                if (d < bestRawDist)
                {
                    bestRawDist = d;
                    dominantCenter = (double3)currPose.Position;
                    dominantPrimitiveIndex = i;
                }

                SdfPrimitivePose prevPose = prim.Evaluate(prevTau);
                double3 primDisp;
                if (math.all(prevPose.Rotation.value == currPose.Rotation.value))
                {
                    primDisp = (double3)currPose.Position - (double3)prevPose.Position;
                }
                else
                {
                    double3 relCurr = wp - (double3)currPose.Position;
                    double4 qPrevN = NormalizeQuaternionDouble(prevPose.Rotation);
                    double4 qCurrN = NormalizeQuaternionDouble(currPose.Rotation);
                    double4 deltaRot = MulQuatDouble(qPrevN, new double4(-qCurrN.xyz, qCurrN.w));
                    double3 rotatedRel = RotateByQuaternionDouble(deltaRot, relCurr);
                    primDisp = ((double3)currPose.Position - (double3)prevPose.Position) + (relCurr - rotatedRel);
                }

                dAcc = PolynomialSmoothMinDouble(dAcc, d, k, out double weightSecond);
                bodyDispAcc = math.lerp(bodyDispAcc, primDisp, weightSecond);
            }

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

            const double e = GradientEpsilon;
            double3 k1 = new double3(1.0, -1.0, -1.0);
            double3 k2 = new double3(-1.0, -1.0, 1.0);
            double3 k3 = new double3(-1.0, 1.0, -1.0);
            double3 k4 = new double3(1.0, 1.0, 1.0);

            double3 grad =
                k1 * EvaluateDistanceDouble(in rig, currTau, wp + k1 * e) +
                k2 * EvaluateDistanceDouble(in rig, currTau, wp + k2 * e) +
                k3 * EvaluateDistanceDouble(in rig, currTau, wp + k3 * e) +
                k4 * EvaluateDistanceDouble(in rig, currTau, wp + k4 * e);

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
                double d = EvaluatePrimitiveDistanceDouble(prim.Type, in pose, worldPos);
                dAcc = PolynomialSmoothMinDouble(dAcc, d, k, out _);
            }

            return dAcc;
        }

        private static double EvaluatePrimitiveDistanceDouble(SdfPrimitiveType type, in SdfPrimitivePose pose, double3 worldPos)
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

    /// <summary>
    /// 毎点・毎プリミティブで <c>SlerpExact</c> を再評価する Burst 比較ベンチ Job（PR #91 以前）。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct BodySdfDirectBenchJob : IJob
    {
        public BodySdfRigPair Rig;
        public float PrevTau;
        public float CurrTau;
        public float ContactMargin;
        public int Substeps;
        public int PassesPerSubstep;
        [ReadOnly] public NativeArray<float3> QueryPoints;
        [WriteOnly] public NativeArray<BodySdfBenchChecksum> Output;

        public void Execute()
        {
            BodySdfBenchChecksum sum = default;
            int pointCount = QueryPoints.Length;

            for (int s = 0; s < Substeps; s++)
            {
                for (int pass = 0; pass < PassesPerSubstep; pass++)
                {
                    for (int i = 0; i < pointCount; i++)
                    {
                        float3 p = QueryPoints[i];
                        float d = BodySdfLegacyReferenceEvaluator.EvaluateDistance(in Rig, CurrTau, p);
                        sum.DistanceSum += d;

                        if (ContactMargin - d > 0.0f)
                        {
                            SdfSample sample = BodySdfLegacyReferenceEvaluator.Evaluate(in Rig, PrevTau, CurrTau, p);
                            sum.DistanceSum += sample.Distance;
                            sum.NormalSum += (double)sample.Normal.x + (double)sample.Normal.y + (double)sample.Normal.z;
                            sum.DisplacementSum += (double)sample.BodyDisplacement.x + (double)sample.BodyDisplacement.y + (double)sample.BodyDisplacement.z;
                            sum.DominantIndexSum += sample.DominantPrimitiveIndex;
                            sum.PenetrationCount++;
                        }
                    }
                }
            }

            Output[0] = sum;
        }
    }

    /// <summary>
    /// サブステップ先頭で 1 回だけ <c>BodySdfEvaluator.Precompute</c> を呼ぶ Burst 比較ベンチ Job（PR #91 以降）。
    /// </summary>
    [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
    internal struct BodySdfPrecomputedBenchJob : IJob
    {
        public BodySdfRigPair Rig;
        public float PrevTau;
        public float CurrTau;
        public float ContactMargin;
        public int Substeps;
        public int PassesPerSubstep;
        [ReadOnly] public NativeArray<float3> QueryPoints;
        [WriteOnly] public NativeArray<BodySdfBenchChecksum> Output;

        public void Execute()
        {
            BodySdfBenchChecksum sum = default;
            int pointCount = QueryPoints.Length;

            for (int s = 0; s < Substeps; s++)
            {
                EvaluatedBodySdfRig evaluated = BodySdfEvaluator.Precompute(in Rig, PrevTau, CurrTau);

                for (int pass = 0; pass < PassesPerSubstep; pass++)
                {
                    for (int i = 0; i < pointCount; i++)
                    {
                        float3 p = QueryPoints[i];
                        float d = BodySdfEvaluator.EvaluateDistance(in evaluated, p);
                        sum.DistanceSum += d;

                        if (ContactMargin - d > 0.0f)
                        {
                            SdfSample sample = BodySdfEvaluator.Evaluate(in evaluated, p);
                            sum.DistanceSum += sample.Distance;
                            sum.NormalSum += (double)sample.Normal.x + (double)sample.Normal.y + (double)sample.Normal.z;
                            sum.DisplacementSum += (double)sample.BodyDisplacement.x + (double)sample.BodyDisplacement.y + (double)sample.BodyDisplacement.z;
                            sum.DominantIndexSum += sample.DominantPrimitiveIndex;
                            sum.PenetrationCount++;
                        }
                    }
                }
            }

            Output[0] = sum;
        }
    }

    /// <summary>
    /// 貫通率固定で BodySDF の非貫通／貫通（四面体勾配）パスを分離計測できる合成フィクスチャ。
    /// Issue #91 および将来の konopc ベンチランナーからそのまま呼び出し可能。
    /// </summary>
    public static class BodySdfPenetrationBenchmarkFixture
    {
        public const int DefaultPointCount = 640;
        public const int DefaultSubsteps = 16;
        public const int DefaultPassesPerSubstep = 2;
        public const float DefaultContactMarginMeters = 0.010f;
        public const float DefaultPrevTau = 7.0f / 16.0f;
        public const float DefaultCurrTau = 8.0f / 16.0f;

        public static BodySdfRigPair BuildMovingHs2TenPrimitiveRig()
        {
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, BodyCollisionTuningProfile.Hs2ShoulderTuned.SmoothMinK);

            const float frameDt = 1.0f / 60.0f;
            HumanoidMotionPoseDelta delta14 = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, 14.0f * frameDt);
            HumanoidMotionPoseDelta delta15 = StandardMotionKinematics.EvaluateHumanoidDelta(StandardMotionPresetId.SuddenTurn90, 15.0f * frameDt);
            HumanoidBonePoseSnapshot pose14 = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta14);
            HumanoidBonePoseSnapshot pose15 = StandardMotionKinematics.ApplyDeltaToPose(restPose, delta15);

            return BodySdfBoneRigBuilder.BuildRigPair(pose14, pose15, fit);
        }

        public static NativeArray<float3> GenerateFixedPenetrationPoints(
            in BodySdfRigPair rig,
            float currTau,
            float contactMargin,
            float targetPenetrationRate,
            int pointCount,
            Allocator allocator)
        {
            EvaluatedBodySdfRig evaluated = BodySdfEvaluator.Precompute(in rig, currTau, currTau);
            int expectedPenCount = (int)math.round(math.clamp(targetPenetrationRate, 0.0f, 1.0f) * pointCount);
            var points = new NativeArray<float3>(pointCount, allocator);

            int activeCount = evaluated.PrimitiveCount;
            int[] activeIndices = new int[BodySdfRigPair.MaxPrimitives];
            int validPrimCount = 0;
            for (int i = 0; i < activeCount; i++)
            {
                if (evaluated.GetPrimitiveOrDefault(i).Type != SdfPrimitiveType.None)
                {
                    activeIndices[validPrimCount++] = i;
                }
            }

            if (validPrimCount == 0)
            {
                throw new InvalidOperationException("Rig must contain at least one active SDF primitive.");
            }

            // 1. 貫通点（contactMargin - d > 0.001 m）: Ellipsoid / Capsule / TaperedCapsule 全種を網羅するようラウンドロビン配置
            for (int i = 0; i < expectedPenCount; i++)
            {
                int primIndex = activeIndices[i % validPrimCount];
                EvaluatedSdfPrimitive prim = evaluated.GetPrimitiveOrDefault(primIndex);
                float3 center = (float3)prim.CurrPosition;
                float u = (float)(i + 1) / (expectedPenCount + 1);
                float angle = i * 2.39996323f; // golden angle
                float rScale = 0.25f * (0.2f + 0.6f * math.frac(u * 7.13f));
                float3 localOffset;

                if (prim.Type == SdfPrimitiveType.Ellipsoid)
                {
                    float3 radii = (float3)prim.CurrDims;
                    localOffset = new float3(math.cos(angle) * radii.x * rScale, math.sin(angle * 0.7f) * radii.y * rScale, math.sin(angle) * radii.z * rScale);
                }
                else
                {
                    float rad = (float)math.min(prim.CurrDims.x, prim.Type == SdfPrimitiveType.TaperedCapsule ? prim.CurrDims.y : prim.CurrDims.x);
                    float halfLen = (float)(prim.Type == SdfPrimitiveType.TaperedCapsule ? prim.CurrDims.z : prim.CurrDims.y);
                    localOffset = new float3(math.cos(angle) * rad * rScale, (math.frac(u * 13.37f) - 0.5f) * halfLen * 0.8f, math.sin(angle) * rad * rScale);
                }

                // 逆回転の共役（順回転）でローカルオフセットをワールドへ戻す
                double4 qCurr = new double4(-prim.CurrInvRotation.xyz, prim.CurrInvRotation.w);
                double3 v = (double3)localOffset;
                double3 t = 2.0 * math.cross(qCurr.xyz, v);
                float3 candidate = center + (float3)(v + qCurr.w * t + math.cross(qCurr.xyz, t));

                float d = BodySdfEvaluator.EvaluateDistance(in evaluated, candidate);
                if (!math.isfinite(d) || contactMargin - d <= 0.001f)
                {
                    candidate = center;
                    d = BodySdfEvaluator.EvaluateDistance(in evaluated, candidate);
                }

                if (!math.isfinite(d) || contactMargin - d <= 0.001f)
                {
                    throw new InvalidOperationException($"Failed to place penetrating point {i} inside primitive {primIndex} (d={d}).");
                }

                points[i] = candidate;
            }

            // 2. 非貫通点（d > contactMargin + 0.02 m）: プリミティブ群の外殻へ決定論的配置
            float3 rigCenter = float3.zero;
            for (int i = 0; i < validPrimCount; i++)
            {
                rigCenter += (float3)evaluated.GetPrimitiveOrDefault(activeIndices[i]).CurrPosition;
            }

            rigCenter /= validPrimCount;

            for (int i = expectedPenCount; i < pointCount; i++)
            {
                int idx = i - expectedPenCount;
                float phi = idx * 2.39996323f;
                float z = 1.0f - 2.0f * ((idx + 0.5f) / math.max(1, pointCount - expectedPenCount));
                float rxy = math.sqrt(math.max(0.0f, 1.0f - z * z));
                float3 dir = new float3(rxy * math.cos(phi), z, rxy * math.sin(phi));

                float radius = 0.55f + 0.15f * math.frac((idx + 1) * 0.61803399f);
                float3 candidate = rigCenter + dir * radius;
                float d = BodySdfEvaluator.EvaluateDistance(in evaluated, candidate);
                int guard = 0;
                while ((!math.isfinite(d) || d <= contactMargin + 0.02f) && guard < 16)
                {
                    radius += 0.10f;
                    candidate = rigCenter + dir * radius;
                    d = BodySdfEvaluator.EvaluateDistance(in evaluated, candidate);
                    guard++;
                }

                if (!math.isfinite(d) || d <= contactMargin + 0.02f)
                {
                    throw new InvalidOperationException($"Failed to place outside point {i} (d={d}).");
                }

                points[i] = candidate;
            }

            return points;
        }

        public static BodySdfBenchResult RunFixedPenetrationBenchmark(
            in BodySdfRigPair rig,
            float prevTau,
            float currTau,
            float contactMargin,
            float targetPenetrationRate,
            int pointCount = DefaultPointCount,
            int substeps = DefaultSubsteps,
            int passesPerSubstep = DefaultPassesPerSubstep,
            int warmupFrames = 2,
            int measureFrames = 5)
        {
            NativeArray<float3> queryPoints = GenerateFixedPenetrationPoints(
                in rig,
                currTau,
                contactMargin,
                targetPenetrationRate,
                pointCount,
                Allocator.TempJob);
            NativeArray<BodySdfBenchChecksum> directOut = new NativeArray<BodySdfBenchChecksum>(1, Allocator.TempJob);
            NativeArray<BodySdfBenchChecksum> precompOut = new NativeArray<BodySdfBenchChecksum>(1, Allocator.TempJob);

            try
            {
                BodySdfDirectBenchJob directJob = new BodySdfDirectBenchJob
                {
                    Rig = rig,
                    PrevTau = prevTau,
                    CurrTau = currTau,
                    ContactMargin = contactMargin,
                    Substeps = substeps,
                    PassesPerSubstep = passesPerSubstep,
                    QueryPoints = queryPoints,
                    Output = directOut
                };

                BodySdfPrecomputedBenchJob precompJob = new BodySdfPrecomputedBenchJob
                {
                    Rig = rig,
                    PrevTau = prevTau,
                    CurrTau = currTau,
                    ContactMargin = contactMargin,
                    Substeps = substeps,
                    PassesPerSubstep = passesPerSubstep,
                    QueryPoints = queryPoints,
                    Output = precompOut
                };

                for (int w = 0; w < warmupFrames; w++)
                {
                    directJob.Schedule().Complete();
                    precompJob.Schedule().Complete();
                }

                double[] directMs = new double[measureFrames];
                double[] precompMs = new double[measureFrames];
                Stopwatch sw = new Stopwatch();

                for (int m = 0; m < measureFrames; m++)
                {
                    sw.Restart();
                    directJob.Schedule().Complete();
                    sw.Stop();
                    directMs[m] = sw.Elapsed.TotalMilliseconds;

                    sw.Restart();
                    precompJob.Schedule().Complete();
                    sw.Stop();
                    precompMs[m] = sw.Elapsed.TotalMilliseconds;
                }

                double directMedian = ComputeMedian(directMs);
                double precompMedian = ComputeMedian(precompMs);
                int totalPasses = substeps * passesPerSubstep;

                return new BodySdfBenchResult
                {
                    TargetPenetrationRate = targetPenetrationRate,
                    PointCount = pointCount,
                    Substeps = substeps,
                    PassesPerSubstep = passesPerSubstep,
                    ActualPenetrationCountPerPass = totalPasses > 0 ? precompOut[0].PenetrationCount / totalPasses : 0,
                    DirectMedianMs = directMedian,
                    PrecomputedMedianMs = precompMedian,
                    SpeedupRatio = precompMedian > 0.0 ? directMedian / precompMedian : 0.0,
                    DirectChecksum = directOut[0],
                    PrecomputedChecksum = precompOut[0]
                };
            }
            finally
            {
                if (queryPoints.IsCreated) queryPoints.Dispose();
                if (directOut.IsCreated) directOut.Dispose();
                if (precompOut.IsCreated) precompOut.Dispose();
            }
        }

        private static double ComputeMedian(double[] values)
        {
            double[] copy = (double[])values.Clone();
            Array.Sort(copy);
            int mid = copy.Length / 2;
            return (copy.Length & 1) == 1 ? copy[mid] : 0.5 * (copy[mid - 1] + copy[mid]);
        }
    }

    public sealed class BodySdfPrecomputeBenchmarkTests
    {
        [Test]
        public void BodySdfEvaluator_Precompute_MatchesLegacyDirectEvaluationBitForBitAcrossMovingPrimitivesAndSmoothMin()
        {
            // 1. 移動・回転 10 プリミティブ HS2 リグ（tau = 0.0 / 0.375 / 1.0）
            BodySdfRigPair movingRig = BodySdfPenetrationBenchmarkFixture.BuildMovingHs2TenPrimitiveRig();
            float[] taus = { 0.0f, 0.375f, 1.0f };
            float3[] probePoints = BuildProbePoints(in movingRig);

            foreach (float currTau in taus)
            {
                float prevTau = math.max(0.0f, currTau - 0.125f);
                EvaluatedBodySdfRig precomputed = BodySdfEvaluator.Precompute(in movingRig, prevTau, currTau);

                Assert.AreEqual(movingRig.PrimitiveCount, precomputed.PrimitiveCount);
                Assert.AreEqual(math.max(0.0f, movingRig.SmoothMinK), precomputed.SmoothMinK);

                foreach (float3 p in probePoints)
                {
                    float directDist = BodySdfEvaluator.EvaluateDistance(in movingRig, currTau, p);
                    float precompDist = BodySdfEvaluator.EvaluateDistance(in precomputed, p);
                    Assert.AreEqual(directDist, precompDist, $"EvaluateDistance mismatch at tau={currTau}, p={p}");

                    SdfSample legacySample = BodySdfLegacyReferenceEvaluator.Evaluate(in movingRig, prevTau, currTau, p);
                    SdfSample precompSample = BodySdfEvaluator.Evaluate(in precomputed, p);
                    SdfSample wrapperSample = BodySdfEvaluator.Evaluate(in movingRig, prevTau, currTau, p);

                    AssertSamplesBitEqual(in legacySample, in precompSample, $"movingRig tau={currTau} p={p}");
                    AssertSamplesBitEqual(in legacySample, in wrapperSample, $"wrapper tau={currTau} p={p}");
                }

                // 単一プリミティブ距離・法線オーバーロードのビット完全一致確認
                for (int i = 0; i < movingRig.PrimitiveCount; i++)
                {
                    BodySdfPrimitivePair rawPrim = movingRig.GetPrimitive(i);
                    SdfPrimitivePose pose = rawPrim.Evaluate(currTau);
                    EvaluatedSdfPrimitive evalPrim = precomputed.GetPrimitiveOrDefault(i);

                    foreach (float3 p in probePoints)
                    {
                        float oldDist = BodySdfEvaluator.EvaluatePrimitiveDistance(rawPrim.Type, in pose, p);
                        float newDist = BodySdfEvaluator.EvaluatePrimitiveDistance(in evalPrim, p);
                        Assert.AreEqual(oldDist, newDist, $"EvaluatePrimitiveDistance mismatch prim={i} tau={currTau} p={p}");

                        float3 oldNormal = BodySdfEvaluator.EvaluatePrimitiveNormal(rawPrim.Type, in pose, p);
                        float3 newNormal = BodySdfEvaluator.EvaluatePrimitiveNormal(in evalPrim, p);
                        Assert.AreEqual(oldNormal, newNormal, $"EvaluatePrimitiveNormal mismatch prim={i} tau={currTau} p={p}");
                    }
                }
            }

            // 2. 中間に None スロットを含むリグ
            BodySdfRigPair gappedRig = BodySdfRigPair.Empty;
            gappedRig.SmoothMinK = 0.025f;
            gappedRig.SetPrimitive(0, movingRig.GetPrimitive(0));
            gappedRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.None });
            gappedRig.SetPrimitive(2, movingRig.GetPrimitive(2));
            EvaluatedBodySdfRig evalGapped = BodySdfEvaluator.Precompute(in gappedRig, 0.25f, 0.5f);
            foreach (float3 p in probePoints)
            {
                Assert.AreEqual(
                    BodySdfEvaluator.EvaluateDistance(in gappedRig, 0.5f, p),
                    BodySdfEvaluator.EvaluateDistance(in evalGapped, p));
                AssertSamplesBitEqual(
                    BodySdfLegacyReferenceEvaluator.Evaluate(in gappedRig, 0.25f, 0.5f, p),
                    BodySdfEvaluator.Evaluate(in evalGapped, p),
                    $"gappedRig p={p}");
            }

            // 3. 静止リグ（prev == curr）
            HumanoidBonePoseSnapshot restPose = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            BodySdfFitProfile fit = BodySdfBoneRigBuilder.AutoFitProfileFromPose(restPose, 0.03f);
            BodySdfRigPair stationaryRig = BodySdfBoneRigBuilder.BuildRigPair(restPose, restPose, fit);
            EvaluatedBodySdfRig evalStationary = BodySdfEvaluator.Precompute(in stationaryRig, 0.5f, 0.5f);
            for (int i = 0; i < evalStationary.PrimitiveCount; i++)
            {
                Assert.AreEqual(0, evalStationary.GetPrimitiveOrDefault(i).HasRotationDelta);
            }

            foreach (float3 p in probePoints)
            {
                Assert.AreEqual(
                    BodySdfEvaluator.EvaluateDistance(in stationaryRig, 0.5f, p),
                    BodySdfEvaluator.EvaluateDistance(in evalStationary, p));
                AssertSamplesBitEqual(
                    BodySdfLegacyReferenceEvaluator.Evaluate(in stationaryRig, 0.5f, 0.5f, p),
                    BodySdfEvaluator.Evaluate(in evalStationary, p),
                    $"stationaryRig p={p}");
            }

            // 4. 退化 TaperedCapsule（h <= 1e-6 および |b| >= 0.9999）
            BodySdfRigPair degenerateRig = BodySdfRigPair.Empty;
            degenerateRig.SmoothMinK = 0.02f;
            SdfPrimitivePose degHPose = new SdfPrimitivePose(new float3(0.0f, 1.0f, 0.0f), quaternion.RotateZ(math.radians(23.0f)), new float3(0.08f, 0.04f, 0.0f));
            SdfPrimitivePose degSlopePose = new SdfPrimitivePose(new float3(0.25f, 1.0f, 0.0f), quaternion.RotateX(math.radians(-17.0f)), new float3(0.15f, 0.01f, 0.05f));
            degenerateRig.SetPrimitive(0, new BodySdfPrimitivePair { Type = SdfPrimitiveType.TaperedCapsule, Prev = degHPose, Curr = degHPose });
            degenerateRig.SetPrimitive(1, new BodySdfPrimitivePair { Type = SdfPrimitiveType.TaperedCapsule, Prev = degSlopePose, Curr = degSlopePose });

            EvaluatedBodySdfRig evalDeg = BodySdfEvaluator.Precompute(in degenerateRig, 0.1f, 0.6f);
            Assert.AreEqual(EvaluatedSdfPrimitive.TaperedModeDegenerateH, evalDeg.GetPrimitiveOrDefault(0).TaperedMode);
            Assert.AreEqual(EvaluatedSdfPrimitive.TaperedModeDegenerateSlope, evalDeg.GetPrimitiveOrDefault(1).TaperedMode);

            float3[] degProbes =
            {
                new float3(0.0f, 1.0f, 0.0f),
                new float3(0.06f, 1.03f, -0.02f),
                new float3(0.25f, 1.0f, 0.0f),
                new float3(0.32f, 1.08f, 0.04f),
                new float3(0.12f, 0.95f, 0.01f)
            };

            foreach (float3 p in degProbes)
            {
                Assert.AreEqual(
                    BodySdfEvaluator.EvaluateDistance(in degenerateRig, 0.6f, p),
                    BodySdfEvaluator.EvaluateDistance(in evalDeg, p));
                AssertSamplesBitEqual(
                    BodySdfLegacyReferenceEvaluator.Evaluate(in degenerateRig, 0.1f, 0.6f, p),
                    BodySdfEvaluator.Evaluate(in evalDeg, p),
                    $"degenerateRig p={p}");
            }
        }

        [Test]
        public void BodySdfCollision_PrecomputedProject_MatchesPublicRigPairProjectIncludingStickyAndMidpointContacts()
        {
            BodySdfRigPair rig = BodySdfPenetrationBenchmarkFixture.BuildMovingHs2TenPrimitiveRig();
            BodySdfRigPair rigEmpty = BodySdfRigPair.Empty;
            const float prevTau = 7.0f / 16.0f;
            const float currTau = 8.0f / 16.0f;

            HairProfile profile = HairProfile.Default;
            profile.RodCount = 4;
            profile.SegmentsPerRod = 10;
            SolverConfig config = SolverConfig.Default;
            BodyCollisionTuningProfile.Hs2ShoulderTuned.ApplyTo(ref config); // Midpoint SDF + friction enabled

            using PonytailState statePublic = new PonytailState(profile, Allocator.Temp);
            using PonytailState statePrecomp = new PonytailState(profile, Allocator.Temp);

            EvaluatedBodySdfRig evaluated = BodySdfEvaluator.Precompute(in rig, prevTau, currTau);
            EvaluatedBodySdfRig evalEmpty = BodySdfEvaluator.Precompute(in rigEmpty, prevTau, currTau);

            // 複数のアクティブプリミティブ表面・内部にまたがるよう合成配置（Node 貫通・Midpoint 貫通・Sticky・解放をすべて踏ませる）
            int activeCount = evaluated.PrimitiveCount;
            for (int r = 0; r < statePublic.RodCount; r++)
            {
                int primIdx = (r * 2) % activeCount;
                float3 center = (float3)evaluated.GetPrimitiveOrDefault(primIdx).CurrPosition;
                for (int i = 0; i < statePublic.NodesPerRod; i++)
                {
                    int idx = statePublic.GetNodeIndex(r, i);
                    float3 pos = center + new float3((i - 4) * 0.018f, -i * 0.012f, (r - 1.5f) * 0.025f);
                    statePublic.Positions[idx] = pos;
                    statePublic.PrevPositions[idx] = pos + new float3(0.002f, -0.001f, 0.001f);
                    statePrecomp.Positions[idx] = statePublic.Positions[idx];
                    statePrecomp.PrevPositions[idx] = statePublic.PrevPositions[idx];
                }
            }

            // Pass 1: 初回接触＋中点押し出し＋摩擦スロット確保
            BodySdfCollision.Project(statePublic, in rig, in config, prevTau, currTau);
            PonytailStateBuffers precompBufs = statePrecomp.AsBuffers();
            BodySdfCollision.Project(ref precompBufs, in evaluated, in config);
            AssertCollisionStatesBitEqual(statePublic, statePrecomp, "Pass1_InitialContactAndMidpoint");

            // Pass 2: 同一サブステップ再反復（sticky 再適用＋回転プリミティブ追従変位）
            BodySdfCollision.Project(statePublic, in rig, in config, prevTau, currTau);
            BodySdfCollision.Project(ref precompBufs, in evaluated, in config);
            AssertCollisionStatesBitEqual(statePublic, statePrecomp, "Pass2_StickyReapply");

            // Pass 3: 一部ノードを表面から離し接触解放パス（ReleaseInactiveContactsForNode）を発火
            for (int r = 0; r < statePublic.RodCount; r++)
            {
                for (int i = 1; i < statePublic.NodesPerRod; i += 2)
                {
                    int idx = statePublic.GetNodeIndex(r, i);
                    float3 moved = statePublic.Positions[idx] + new float3(0.0f, 0.0f, -0.08f);
                    statePublic.Positions[idx] = moved;
                    statePrecomp.Positions[idx] = moved;
                }
            }

            BodySdfCollision.Project(statePublic, in rig, in config, prevTau, currTau);
            BodySdfCollision.Project(ref precompBufs, in evaluated, in config);
            AssertCollisionStatesBitEqual(statePublic, statePrecomp, "Pass3_ContactRelease");

            // Pass 4: 空リグでの全解放（ReleaseAllBodyContacts）
            BodySdfCollision.Project(statePublic, in rigEmpty, in config, prevTau, currTau);
            BodySdfCollision.Project(ref precompBufs, in evalEmpty, in config);
            AssertCollisionStatesBitEqual(statePublic, statePrecomp, "Pass4_EmptyRigReleaseAll");
        }

        [Test]
        public void BodySdfPenetrationFixture_FixedPenetrationRates_MatchExactRatioAndBitExactBurstOutputs()
        {
            BodySdfRigPair rig = BodySdfPenetrationBenchmarkFixture.BuildMovingHs2TenPrimitiveRig();
            float[] rates = { 0.0f, 0.25f, 0.50f, 1.0f };
            int totalPasses = BodySdfPenetrationBenchmarkFixture.DefaultSubsteps * BodySdfPenetrationBenchmarkFixture.DefaultPassesPerSubstep;

            TestContext.Out.WriteLine("BodySDF fixed-penetration Burst benchmark (laptop reference only; konopc is authoritative):");
            foreach (float rate in rates)
            {
                BodySdfBenchResult result = BodySdfPenetrationBenchmarkFixture.RunFixedPenetrationBenchmark(
                    in rig,
                    BodySdfPenetrationBenchmarkFixture.DefaultPrevTau,
                    BodySdfPenetrationBenchmarkFixture.DefaultCurrTau,
                    BodySdfPenetrationBenchmarkFixture.DefaultContactMarginMeters,
                    rate,
                    BodySdfPenetrationBenchmarkFixture.DefaultPointCount,
                    BodySdfPenetrationBenchmarkFixture.DefaultSubsteps,
                    BodySdfPenetrationBenchmarkFixture.DefaultPassesPerSubstep,
                    warmupFrames: 2,
                    measureFrames: 5);

                int expectedPerPass = (int)math.round(BodySdfPenetrationBenchmarkFixture.DefaultPointCount * rate);
                int expectedTotal = expectedPerPass * totalPasses;

                Assert.AreEqual(expectedPerPass, result.ActualPenetrationCountPerPass, $"Penetration count/pass mismatch at rate={rate:P0}");
                Assert.AreEqual(expectedTotal, result.DirectChecksum.PenetrationCount, $"Direct penetration count mismatch at rate={rate:P0}");
                Assert.AreEqual(expectedTotal, result.PrecomputedChecksum.PenetrationCount, $"Precomputed penetration count mismatch at rate={rate:P0}");

                Assert.IsTrue(math.isfinite(result.PrecomputedChecksum.DistanceSum), $"Non-finite DistanceSum at rate={rate:P0}");
                Assert.IsTrue(math.isfinite(result.PrecomputedChecksum.NormalSum), $"Non-finite NormalSum at rate={rate:P0}");
                Assert.IsTrue(math.isfinite(result.PrecomputedChecksum.DisplacementSum), $"Non-finite DisplacementSum at rate={rate:P0}");

                Assert.AreEqual(result.DirectChecksum.DistanceSum, result.PrecomputedChecksum.DistanceSum, $"DistanceSum mismatch at rate={rate:P0}");
                Assert.AreEqual(result.DirectChecksum.NormalSum, result.PrecomputedChecksum.NormalSum, $"NormalSum mismatch at rate={rate:P0}");
                Assert.AreEqual(result.DirectChecksum.DisplacementSum, result.PrecomputedChecksum.DisplacementSum, $"DisplacementSum mismatch at rate={rate:P0}");
                Assert.AreEqual(result.DirectChecksum.DominantIndexSum, result.PrecomputedChecksum.DominantIndexSum, $"DominantIndexSum mismatch at rate={rate:P0}");

                TestContext.Out.WriteLine(
                    $"  rate={rate:P0} (pen={result.ActualPenetrationCountPerPass}/{result.PointCount}): " +
                    $"Direct={result.DirectMedianMs:F3} ms/f, Precomputed={result.PrecomputedMedianMs:F3} ms/f, Speedup={result.SpeedupRatio:F2}x");
            }
        }

        private static float3[] BuildProbePoints(in BodySdfRigPair rig)
        {
            EvaluatedBodySdfRig eval = BodySdfEvaluator.Precompute(in rig, 0.5f, 0.5f);
            float3[] probes = new float3[eval.PrimitiveCount * 2 + 4];
            int idx = 0;
            for (int i = 0; i < eval.PrimitiveCount; i++)
            {
                float3 c = (float3)eval.GetPrimitiveOrDefault(i).CurrPosition;
                probes[idx++] = c + new float3(0.01f, -0.005f, 0.008f);
                probes[idx++] = c + new float3(0.09f, 0.04f, -0.07f);
            }

            // 首〜肩継ぎ目（Smooth-Min 合成ゾーン）と遠方点
            probes[idx++] = new float3(0.055f, 1.415f, 0.0f);
            probes[idx++] = new float3(-0.06f, 1.38f, -0.04f);
            probes[idx++] = new float3(0.0f, 1.25f, -0.15f);
            probes[idx++] = new float3(0.85f, 1.85f, 0.65f);
            return probes;
        }

        private static void AssertSamplesBitEqual(in SdfSample expected, in SdfSample actual, string context)
        {
            Assert.AreEqual(expected.Distance, actual.Distance, $"Distance mismatch ({context})");
            Assert.AreEqual(expected.Normal, actual.Normal, $"Normal mismatch ({context})");
            Assert.AreEqual(expected.BodyDisplacement, actual.BodyDisplacement, $"BodyDisplacement mismatch ({context})");
            Assert.AreEqual(expected.DominantPrimitiveIndex, actual.DominantPrimitiveIndex, $"DominantPrimitiveIndex mismatch ({context})");
        }

        private static void AssertCollisionStatesBitEqual(PonytailState expected, PonytailState actual, string context)
        {
            Assert.AreEqual(expected.TotalNodeCount, actual.TotalNodeCount, context);
            for (int i = 0; i < expected.TotalNodeCount; i++)
            {
                Assert.AreEqual(expected.Positions[i], actual.Positions[i], $"{context}: Positions[{i}] mismatch");
                Assert.AreEqual(expected.BodyContactSlotCounts[i], actual.BodyContactSlotCounts[i], $"{context}: BodyContactSlotCounts[{i}] mismatch");

                int baseIdx = i * PonytailState.MaxBodyContactSlotsPerNode;
                for (int s = 0; s < PonytailState.MaxBodyContactSlotsPerNode; s++)
                {
                    BodyContactFrictionSlot e = expected.BodyContactSlots[baseIdx + s];
                    BodyContactFrictionSlot a = actual.BodyContactSlots[baseIdx + s];
                    Assert.AreEqual(e.PrimitiveIndex, a.PrimitiveIndex, $"{context}: Slot[{i},{s}].PrimitiveIndex");
                    Assert.AreEqual(e.SubKey, a.SubKey, $"{context}: Slot[{i},{s}].SubKey");
                    Assert.AreEqual(e.ContactKind, a.ContactKind, $"{context}: Slot[{i},{s}].ContactKind");
                    Assert.AreEqual(e.ActiveInCurrentPass, a.ActiveInCurrentPass, $"{context}: Slot[{i},{s}].ActiveInCurrentPass");
                    Assert.AreEqual(e.AccumulatedPushout, a.AccumulatedPushout, $"{context}: Slot[{i},{s}].AccumulatedPushout");
                    Assert.AreEqual(e.AccumulatedFrictionApplied, a.AccumulatedFrictionApplied, $"{context}: Slot[{i},{s}].AccumulatedFrictionApplied");
                    Assert.AreEqual(e.Normal, a.Normal, $"{context}: Slot[{i},{s}].Normal");
                    Assert.AreEqual(e.BodyDisplacement, a.BodyDisplacement, $"{context}: Slot[{i},{s}].BodyDisplacement");
                }
            }
        }
    }
}
