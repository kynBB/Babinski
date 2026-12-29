using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Data
{
    /// <summary>
    /// ある時刻におけるポニーテール結び目（TieFrame）のワールド位置と姿勢。
    /// ローカル +Z 軸（e3）を結び目法線（毛束の立ち上がり方向）とする。
    /// </summary>
    public struct TieFrame
    {
        public float3 Position;
        public quaternion Rotation;

        public TieFrame(float3 position, quaternion rotation)
        {
            Position = position;
            Rotation = TieFramePair.NormalizeQuatDoubleToFloat(rotation);
        }

        public static TieFrame Identity => new TieFrame(float3.zero, quaternion.identity);

        /// <summary>結び目法線方向（ローカル +Z 軸 e3）。</summary>
        public float3 ForwardAxis
        {
            get
            {
                double4 qn = TieFramePair.NormalizeQuatD(Rotation);
                return new float3(
                    (float)(2.0 * (qn.x * qn.z + qn.w * qn.y)),
                    (float)(2.0 * (qn.y * qn.z - qn.w * qn.x)),
                    (float)(1.0 - 2.0 * (qn.x * qn.x + qn.y * qn.y)));
            }
        }

        /// <summary>結び目ローカル座標オフセットをワールド位置へ変換する。</summary>
        public float3 TransformPoint(float3 localOffset)
        {
            double4 qn = TieFramePair.NormalizeQuatD(Rotation);
            double3 v = (double3)localOffset;
            double3 t = 2.0 * math.cross(qn.xyz, v);
            return (float3)((double3)Position + (v + qn.w * t + math.cross(qn.xyz, t)));
        }
    }

    /// <summary>
    /// 前フレームから現フレームへの結び目姿勢ペアと、各ガイドロッドのローカル根元オフセット参照。
    /// サブステップ進行度 tau in [0, 1] で線形補間＋最短経路 SLERP を評価する。
    /// </summary>
    public struct TieFramePair
    {
        public float3 PrevPosition;
        public float3 CurrPosition;
        public quaternion PrevRotation;
        public quaternion CurrRotation;

        /// <summary>
        /// 任意指定の結び目ローカル根元オフセット配列（未確保時は PonytailState 側の既定円盤配置を使用）。
        /// </summary>
        public NativeArray<float3> RodRootOffsets;

        public TieFramePair(in TieFrame prev, in TieFrame curr, NativeArray<float3> rodRootOffsets = default)
        {
            PrevPosition = prev.Position;
            CurrPosition = curr.Position;
            PrevRotation = prev.Rotation;
            CurrRotation = curr.Rotation;
            RodRootOffsets = rodRootOffsets;
        }

        public static TieFramePair Stationary(in TieFrame frame, NativeArray<float3> rodRootOffsets = default)
        {
            return new TieFramePair(frame, frame, rodRootOffsets);
        }

        /// <summary>
        /// 進行度 tau in [0, 1] で TieFrame を補間する（位置: Lerp、回転: 最短経路 SLERP）。
        /// ゼロクォータニオンや非有限回転が渡された場合は quaternion.identity へフォールバックする。
        /// </summary>
        public TieFrame Evaluate(float tau)
        {
            double t = math.clamp((double)tau, 0.0, 1.0);
            double4 q0D = NormalizeQuatD(PrevRotation);
            double4 q1D = NormalizeQuatD(CurrRotation);
            quaternion q0 = new quaternion((float4)q0D);
            quaternion q1 = new quaternion((float4)q1D);

            if (t <= 0.0)
            {
                return new TieFrame(PrevPosition, q0);
            }

            if (t >= 1.0)
            {
                return new TieFrame(CurrPosition, q1);
            }

            // 対蹠クォータニオン（q と -q）間の長回り回転を防ぐため符号を揃える
            if (math.dot(q0D, q1D) < 0.0)
            {
                q1D = -q1D;
                q1 = new quaternion((float4)q1D);
            }

            float3 pos = (float3)((double3)PrevPosition + ((double3)CurrPosition - (double3)PrevPosition) * t);
            quaternion rot = SlerpExact(q0, q1, (float)t);
            return new TieFrame(pos, rot);
        }

        internal static double4 NormalizeQuatD(quaternion q)
        {
            double4 x = (double4)q.value;
            double lenSq = math.dot(x, x);
            if (!math.isfinite(lenSq) || lenSq <= 1.0e-30)
            {
                return new double4(0.0, 0.0, 0.0, 1.0);
            }

            return x / math.sqrt(lenSq);
        }

        internal static quaternion NormalizeQuatDoubleToFloat(quaternion q)
        {
            return new quaternion((float4)NormalizeQuatD(q));
        }

        /// <summary>
        /// Burst / Mono 間で超越関数の丸め差（1〜3.5 ULP）を生まない倍精度経由 SLERP。
        /// </summary>
        internal static quaternion SlerpExact(quaternion q1, quaternion q2, float t)
        {
            double tD = math.clamp((double)t, 0.0, 1.0);
            double4 q1D = NormalizeQuatD(q1);
            double4 q2D = NormalizeQuatD(q2);
            double dt = math.dot(q1D, q2D);
            if (dt < 0.0)
            {
                dt = -dt;
                q2D = -q2D;
            }

            if (dt > 1.0)
            {
                dt = 1.0;
            }

            double4 res;
            if (dt < 0.9995)
            {
                double angle = math.acos(dt);
                double s = 1.0 / math.sqrt(1.0 - dt * dt);
                double w1 = math.sin(angle * (1.0 - tD)) * s;
                double w2 = math.sin(angle * tD) * s;
                res = q1D * w1 + q2D * w2;
            }
            else
            {
                res = q1D + (q2D - q1D) * tD;
            }

            double resLenSq = math.dot(res, res);
            if (!math.isfinite(resLenSq) || resLenSq <= 1.0e-30)
            {
                return quaternion.identity;
            }

            return new quaternion((float4)(res / math.sqrt(resLenSq)));
        }
    }
}
