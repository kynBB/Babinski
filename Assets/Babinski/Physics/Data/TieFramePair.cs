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
            Rotation = math.normalizesafe(rotation, quaternion.identity);
        }

        public static TieFrame Identity => new TieFrame(float3.zero, quaternion.identity);

        /// <summary>結び目法線方向（ローカル +Z 軸 e3）。</summary>
        public float3 ForwardAxis => math.mul(Rotation, new float3(0.0f, 0.0f, 1.0f));

        /// <summary>結び目ローカル座標オフセットをワールド位置へ変換する。</summary>
        public float3 TransformPoint(float3 localOffset)
        {
            return Position + math.mul(Rotation, localOffset);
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
            float t = math.clamp(tau, 0.0f, 1.0f);
            quaternion q0 = math.normalizesafe(PrevRotation, quaternion.identity);
            quaternion q1 = math.normalizesafe(CurrRotation, quaternion.identity);

            if (t <= 0.0f)
            {
                return new TieFrame(PrevPosition, q0);
            }

            if (t >= 1.0f)
            {
                return new TieFrame(CurrPosition, q1);
            }

            // 対蹠クォータニオン（q と -q）間の長回り回転を防ぐため符号を揃える
            if (math.dot(q0.value, q1.value) < 0.0f)
            {
                q1 = new quaternion(-q1.value);
            }

            float3 pos = math.lerp(PrevPosition, CurrPosition, t);
            quaternion rot = math.normalizesafe(math.slerp(q0, q1, t), quaternion.identity);
            return new TieFrame(pos, rot);
        }
    }
}
