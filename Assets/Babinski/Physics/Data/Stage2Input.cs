using System;
using Unity.Mathematics;

namespace Babinski.Physics.Data
{
    /// <summary>
    /// Stage 2 事前フック：毛束を摘まんで引っ張る掴みピン制約の入力スロット。
    /// </summary>
    public struct GrabPinInput
    {
        public int RodIndex;
        public int NodeIndex;
        public float3 PrevTargetWorldPos;
        public float3 TargetWorldPos;
        public bool InterpolateTarget;
        public float Compliance;
        public float MaxTensionNewtons;
        public bool Active;

        public float3 EvaluateTarget(float tau)
        {
            if (!InterpolateTarget)
            {
                return TargetWorldPos;
            }

            double t = math.clamp((double)tau, 0.0, 1.0);
            return (float3)((double3)PrevTargetWorldPos + ((double3)TargetWorldPos - (double3)PrevTargetWorldPos) * t);
        }
    }

    /// <summary>
    /// Stage 2 事前フック：撫でる・かき分けるための見えない動的球体コリジョン入力スロット。
    /// </summary>
    public struct DynamicSphereInput
    {
        public float3 PrevCenter;
        public float3 CurrCenter;
        public float Radius;
        public float Friction;
        public bool Active;

        public float3 EvaluateCenter(float tau)
        {
            double t = math.clamp((double)tau, 0.0, 1.0);
            return (float3)((double3)PrevCenter + ((double3)CurrCenter - (double3)PrevCenter) * t);
        }
    }

    /// <summary>
    /// Stage 2 直接インタラクション用の固定スロット入力コンテナ（Zero-GC / Burst 互換）。
    /// </summary>
    public struct Stage2Input
    {
        public const int MaxGrabPins = 4;
        public const int MaxDynamicSpheres = 4;

        public int GrabPinCount;
        public int DynamicSphereCount;

        private GrabPinInput _pin0;
        private GrabPinInput _pin1;
        private GrabPinInput _pin2;
        private GrabPinInput _pin3;

        private DynamicSphereInput _sphere0;
        private DynamicSphereInput _sphere1;
        private DynamicSphereInput _sphere2;
        private DynamicSphereInput _sphere3;

        public static Stage2Input Empty => default;

        public GrabPinInput GetGrabPin(int index)
        {
            switch (index)
            {
                case 0: return _pin0;
                case 1: return _pin1;
                case 2: return _pin2;
                case 3: return _pin3;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "GrabPin index must be in [0, 3].");
            }
        }

        /// <summary>
        /// BurstCompile 互換の非例外・非ボクシング取得ヘルパー（範囲外時は Active == false の default を返す）。
        /// </summary>
        internal GrabPinInput GetGrabPinOrDefault(int index)
        {
            switch (index)
            {
                case 0: return _pin0;
                case 1: return _pin1;
                case 2: return _pin2;
                case 3: return _pin3;
                default: return default;
            }
        }

        public void SetGrabPin(int index, in GrabPinInput value)
        {
            switch (index)
            {
                case 0: _pin0 = value; break;
                case 1: _pin1 = value; break;
                case 2: _pin2 = value; break;
                case 3: _pin3 = value; break;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "GrabPin index must be in [0, 3].");
            }

            if (index >= GrabPinCount)
            {
                GrabPinCount = index + 1;
            }
        }

        public DynamicSphereInput GetDynamicSphere(int index)
        {
            switch (index)
            {
                case 0: return _sphere0;
                case 1: return _sphere1;
                case 2: return _sphere2;
                case 3: return _sphere3;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "DynamicSphere index must be in [0, 3].");
            }
        }

        /// <summary>
        /// BurstCompile 互換の非例外・非ボクシング取得ヘルパー（範囲外時は Active == false の default を返す）。
        /// </summary>
        internal DynamicSphereInput GetDynamicSphereOrDefault(int index)
        {
            switch (index)
            {
                case 0: return _sphere0;
                case 1: return _sphere1;
                case 2: return _sphere2;
                case 3: return _sphere3;
                default: return default;
            }
        }

        public void SetDynamicSphere(int index, in DynamicSphereInput value)
        {
            switch (index)
            {
                case 0: _sphere0 = value; break;
                case 1: _sphere1 = value; break;
                case 2: _sphere2 = value; break;
                case 3: _sphere3 = value; break;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "DynamicSphere index must be in [0, 3].");
            }

            if (index >= DynamicSphereCount)
            {
                DynamicSphereCount = index + 1;
            }
        }
    }
}
