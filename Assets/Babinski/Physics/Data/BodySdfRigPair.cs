using System;
using Unity.Mathematics;

namespace Babinski.Physics.Data
{
    /// <summary>
    /// 解析ボディ SDF を構成するプリミティブ種別。
    /// </summary>
    public enum SdfPrimitiveType : byte
    {
        None = 0,
        Ellipsoid = 1,
        Capsule = 2,
        TaperedCapsule = 3
    }

    /// <summary>
    /// ある時刻における単一 SDF プリミティブの姿勢と寸法 [m]。
    /// Ellipsoid: RadiiOrDims = (rx, ry, rz)
    /// Capsule: RadiiOrDims = (radius, halfLength, 0)
    /// TaperedCapsule: RadiiOrDims = (radiusA, radiusB, halfLength)
    /// </summary>
    public struct SdfPrimitivePose
    {
        public float3 Position;
        public quaternion Rotation;
        public float3 RadiiOrDims;

        public SdfPrimitivePose(float3 position, quaternion rotation, float3 radiiOrDims)
        {
            Position = position;
            Rotation = TieFramePair.NormalizeQuatDoubleToFloat(rotation);
            RadiiOrDims = radiiOrDims;
        }
    }

    /// <summary>
    /// 前フレーム・現フレーム間の単一 SDF プリミティブ補間ペア。
    /// </summary>
    public struct BodySdfPrimitivePair
    {
        public SdfPrimitiveType Type;
        public SdfPrimitivePose Prev;
        public SdfPrimitivePose Curr;

        public SdfPrimitivePose Evaluate(float tau)
        {
            double t = math.clamp((double)tau, 0.0, 1.0);
            double4 q0D = TieFramePair.NormalizeQuatD(Prev.Rotation);
            double4 q1D = TieFramePair.NormalizeQuatD(Curr.Rotation);
            quaternion q0 = new quaternion((float4)q0D);
            quaternion q1 = new quaternion((float4)q1D);

            if (t <= 0.0)
            {
                return new SdfPrimitivePose(Prev.Position, q0, Prev.RadiiOrDims);
            }

            if (t >= 1.0)
            {
                return new SdfPrimitivePose(Curr.Position, q1, Curr.RadiiOrDims);
            }

            if (math.dot(q0D, q1D) < 0.0)
            {
                q1D = -q1D;
                q1 = new quaternion((float4)q1D);
            }

            double3 pos = (double3)Prev.Position + ((double3)Curr.Position - (double3)Prev.Position) * t;
            double3 dims = (double3)Prev.RadiiOrDims + ((double3)Curr.RadiiOrDims - (double3)Prev.RadiiOrDims) * t;
            return new SdfPrimitivePose(
                (float3)pos,
                TieFramePair.SlerpExact(q0, q1, (float)t),
                (float3)dims);
        }
    }

    /// <summary>
    /// 頭・首・鎖骨肩・胴体・上腕の解析 SDF プリミティブ群（最大12個、Zero-GC / Burst 互換固定スロット）。
    /// </summary>
    public struct BodySdfRigPair
    {
        public const int MaxPrimitives = 12;

        public int PrimitiveCount;
        public float SmoothMinK;

        private BodySdfPrimitivePair _p0;
        private BodySdfPrimitivePair _p1;
        private BodySdfPrimitivePair _p2;
        private BodySdfPrimitivePair _p3;
        private BodySdfPrimitivePair _p4;
        private BodySdfPrimitivePair _p5;
        private BodySdfPrimitivePair _p6;
        private BodySdfPrimitivePair _p7;
        private BodySdfPrimitivePair _p8;
        private BodySdfPrimitivePair _p9;
        private BodySdfPrimitivePair _p10;
        private BodySdfPrimitivePair _p11;

        public static BodySdfRigPair Empty => new BodySdfRigPair
        {
            PrimitiveCount = 0,
            SmoothMinK = 0.03f
        };

        public BodySdfPrimitivePair GetPrimitive(int index)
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
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "Index must be in [0, 11].");
            }
        }

        /// <summary>
        /// BurstCompile 互換の非例外・非ボクシング取得ヘルパー（範囲外時は Type == None の default を返す）。
        /// </summary>
        internal BodySdfPrimitivePair GetPrimitiveOrDefault(int index)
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

        public void SetPrimitive(int index, in BodySdfPrimitivePair value)
        {
            switch (index)
            {
                case 0: _p0 = value; break;
                case 1: _p1 = value; break;
                case 2: _p2 = value; break;
                case 3: _p3 = value; break;
                case 4: _p4 = value; break;
                case 5: _p5 = value; break;
                case 6: _p6 = value; break;
                case 7: _p7 = value; break;
                case 8: _p8 = value; break;
                case 9: _p9 = value; break;
                case 10: _p10 = value; break;
                case 11: _p11 = value; break;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "Index must be in [0, 11].");
            }

            if (index >= PrimitiveCount)
            {
                PrimitiveCount = index + 1;
            }
        }

        public SdfPrimitivePose EvaluatePrimitive(int index, float tau)
        {
            int activeCount = math.clamp(PrimitiveCount, 0, MaxPrimitives);
            if (index < 0 || index >= activeCount)
            {
                throw new ArgumentOutOfRangeException(
                    nameof(index),
                    index,
                    $"Primitive index must be in active range [0, {activeCount - 1}] (PrimitiveCount={PrimitiveCount}).");
            }

            return GetPrimitive(index).Evaluate(tau);
        }
    }
}
