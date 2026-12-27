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
    /// 楕円球・カプセル・テーパーカプセルを Polynomial Smooth-Min で合成する解析ボディ SDF 評価器。
    /// UnityEngine 非依存・Zero-GC・Burst 互換。
    /// </summary>
    public static class BodySdfEvaluator
    {
        private const float MinDimension = 1.0e-4f;
        private const float GradientEpsilon = 1.0e-4f;
        private const float SmoothMinEpsilon = 1.0e-6f;

        /// <summary>
        /// 単一プリミティブの符号付き距離 [m] を評価する（ローカル Y 軸をカプセル中心軸とする）。
        /// </summary>
        public static float EvaluatePrimitiveDistance(
            SdfPrimitiveType type,
            in SdfPrimitivePose pose,
            float3 worldPos)
        {
            if (type == SdfPrimitiveType.None)
            {
                return float.PositiveInfinity;
            }

            quaternion invRot = math.conjugate(math.normalizesafe(pose.Rotation));
            float3 pLocal = math.mul(invRot, worldPos - pose.Position);

            switch (type)
            {
                case SdfPrimitiveType.Ellipsoid:
                    return EvaluateEllipsoidLocal(pLocal, pose.RadiiOrDims);

                case SdfPrimitiveType.Capsule:
                    return EvaluateCapsuleLocal(pLocal, pose.RadiiOrDims.x, pose.RadiiOrDims.y);

                case SdfPrimitiveType.TaperedCapsule:
                    return EvaluateTaperedCapsuleLocal(pLocal, pose.RadiiOrDims.x, pose.RadiiOrDims.y, pose.RadiiOrDims.z);

                default:
                    return float.PositiveInfinity;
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

            const float e = GradientEpsilon;
            float3 k1 = new float3(1.0f, -1.0f, -1.0f);
            float3 k2 = new float3(-1.0f, -1.0f, 1.0f);
            float3 k3 = new float3(-1.0f, 1.0f, -1.0f);
            float3 k4 = new float3(1.0f, 1.0f, 1.0f);

            float3 grad =
                k1 * EvaluatePrimitiveDistance(type, pose, worldPos + k1 * e) +
                k2 * EvaluatePrimitiveDistance(type, pose, worldPos + k2 * e) +
                k3 * EvaluatePrimitiveDistance(type, pose, worldPos + k3 * e) +
                k4 * EvaluatePrimitiveDistance(type, pose, worldPos + k4 * e);

            float3 fallback = math.normalizesafe(worldPos - pose.Position, new float3(0.0f, 1.0f, 0.0f));
            return math.normalizesafe(grad, fallback);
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

        /// <summary>
        /// 時刻進行度 tau における合成 SDF の符号付き距離のみを高速評価する（非貫通点の早期棄却用）。
        /// </summary>
        public static float EvaluateDistance(in BodySdfRigPair rig, float tau, float3 worldPos)
        {
            int count = math.clamp(rig.PrimitiveCount, 0, BodySdfRigPair.MaxPrimitives);
            if (count <= 0)
            {
                return float.PositiveInfinity;
            }

            float k = math.max(0.0f, rig.SmoothMinK);
            float dAcc = float.PositiveInfinity;

            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitive(i);
                if (prim.Type == SdfPrimitiveType.None)
                {
                    continue;
                }

                SdfPrimitivePose pose = prim.Evaluate(tau);
                float d = EvaluatePrimitiveDistance(prim.Type, pose, worldPos);
                dAcc = PolynomialSmoothMin(dAcc, d, k, out _);
            }

            return dAcc;
        }

        /// <summary>
        /// 合成 SDF の距離・滑らかな外向き単位法線（四面体中心差分）・
        /// Smooth-Min 勾配重み付きボディ表面変位（prevTau -> currTau）を評価する。
        /// </summary>
        public static SdfSample Evaluate(in BodySdfRigPair rig, float prevTau, float currTau, float3 worldPos)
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

            float k = math.max(0.0f, rig.SmoothMinK);
            float dAcc = float.PositiveInfinity;
            float3 bodyDispAcc = float3.zero;
            float3 dominantCenter = worldPos;
            float bestRawDist = float.PositiveInfinity;
            int dominantPrimitiveIndex = -1;

            for (int i = 0; i < count; i++)
            {
                BodySdfPrimitivePair prim = rig.GetPrimitive(i);
                if (prim.Type == SdfPrimitiveType.None)
                {
                    continue;
                }

                SdfPrimitivePose currPose = prim.Evaluate(currTau);
                float d = EvaluatePrimitiveDistance(prim.Type, currPose, worldPos);

                if (d < bestRawDist)
                {
                    bestRawDist = d;
                    dominantCenter = currPose.Position;
                    dominantPrimitiveIndex = i;
                }

                // 該当プリミティブに剛体追従した点が prevTau -> currTau 間で動いた変位を算出。
                // 静止または純粋並進プリミティブではクォータニオン往復の float32 丸め誤差（大半径曲面での微小偽ドリフト）を避け厳密変位を返す。
                SdfPrimitivePose prevPose = prim.Evaluate(prevTau);
                float3 primDisp;
                if (math.all(prevPose.Rotation.value == currPose.Rotation.value))
                {
                    primDisp = currPose.Position - prevPose.Position;
                }
                else
                {
                    float3 relCurr = worldPos - currPose.Position;
                    quaternion deltaRot = math.mul(prevPose.Rotation, math.conjugate(currPose.Rotation));
                    primDisp = (currPose.Position - prevPose.Position) + (relCurr - math.mul(deltaRot, relCurr));
                }

                dAcc = PolynomialSmoothMin(dAcc, d, k, out float weightSecond);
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

            // 四面体 4 点ステンシルによる滑らかな解析的勾配（Ellipsoid / TaperedCapsule / Smooth-Min すべてに対応）
            const float e = GradientEpsilon;
            float3 k1 = new float3(1.0f, -1.0f, -1.0f);
            float3 k2 = new float3(-1.0f, -1.0f, 1.0f);
            float3 k3 = new float3(-1.0f, 1.0f, -1.0f);
            float3 k4 = new float3(1.0f, 1.0f, 1.0f);

            float3 grad =
                k1 * EvaluateDistance(rig, currTau, worldPos + k1 * e) +
                k2 * EvaluateDistance(rig, currTau, worldPos + k2 * e) +
                k3 * EvaluateDistance(rig, currTau, worldPos + k3 * e) +
                k4 * EvaluateDistance(rig, currTau, worldPos + k4 * e);

            float3 fallbackNormal = math.normalizesafe(worldPos - dominantCenter, new float3(0.0f, 1.0f, 0.0f));
            float3 normal = math.normalizesafe(grad, fallbackNormal);

            return new SdfSample
            {
                Distance = dAcc,
                Normal = normal,
                BodyDisplacement = bodyDispAcc,
                DominantPrimitiveIndex = dominantPrimitiveIndex
            };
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

        private static float EvaluateEllipsoidLocal(float3 p, float3 radii)
        {
            float3 r = math.max(radii, new float3(MinDimension));
            float k0 = math.length(p / r);
            if (k0 < 1.0e-6f)
            {
                return -math.cmin(r);
            }

            float k1 = math.length(p / (r * r));
            if (k1 <= 1.0e-12f)
            {
                return -math.cmin(r);
            }

            return k0 * (k0 - 1.0f) / k1;
        }

        private static float EvaluateCapsuleLocal(float3 p, float radius, float halfLength)
        {
            float r = math.max(radius, MinDimension);
            float h = math.max(halfLength, 0.0f);
            float3 q = p;
            q.y -= math.clamp(q.y, -h, h);
            return math.length(q) - r;
        }

        private static float EvaluateTaperedCapsuleLocal(float3 pLocal, float radiusA, float radiusB, float halfLength)
        {
            float rA = math.max(radiusA, MinDimension);
            float rB = math.max(radiusB, MinDimension);
            float h = 2.0f * math.max(halfLength, 0.0f);

            if (h <= 1.0e-6f)
            {
                return math.length(pLocal) - math.max(rA, rB);
            }

            // 端点 A を (0, 0, 0)、端点 B を (0, h, 0) へ平行移動
            float3 p = new float3(pLocal.x, pLocal.y + halfLength, pLocal.z);
            float b = (rA - rB) / h;

            // 一方の球が他方を完全に内包する退化ケースを安全処理
            if (math.abs(b) >= 0.9999f)
            {
                float dA = math.length(p) - rA;
                float dB = math.length(p - new float3(0.0f, h, 0.0f)) - rB;
                return math.min(dA, dB);
            }

            float a = math.sqrt(math.max(1.0e-8f, 1.0f - b * b));
            float2 q = new float2(math.length(p.xz), p.y);
            float k = math.dot(q, new float2(-b, a));

            if (k < 0.0f)
            {
                return math.length(q) - rA;
            }

            if (k > a * h)
            {
                return math.length(q - new float2(0.0f, h)) - rB;
            }

            return math.dot(q, new float2(a, b)) - rA;
        }
    }
}
