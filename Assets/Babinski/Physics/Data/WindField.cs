using Unity.Mathematics;

namespace Babinski.Physics.Data
{
    /// <summary>
    /// 風場パラメータと決定論的局所風速サンプラ（SI 単位系: m/s, Hz, s）。
    /// </summary>
    public struct WindField
    {
        public float3 BaseVelocity;
        public float TurbulenceAmplitude;
        public float TurbulenceFrequency;
        public float Time;

        public static WindField Calm => new WindField
        {
            BaseVelocity = float3.zero,
            TurbulenceAmplitude = 0.0f,
            TurbulenceFrequency = 1.0f,
            Time = 0.0f
        };

        /// <summary>
        /// 指定ワールド座標・時刻における局所風速ベクトル [m/s] を返す（Zero-GC）。
        /// </summary>
        public float3 SampleVelocity(float3 worldPosition, float timeOffset = 0.0f)
        {
            if (TurbulenceAmplitude <= 0.0f)
            {
                return BaseVelocity;
            }

            double t = ((double)Time + (double)timeOffset) * math.max(0.0, (double)TurbulenceFrequency) * (2.0 * (double)math.PI);
            double3 spatial = (double3)worldPosition * 3.1;

            double3 gust = new double3(
                math.sin(t + spatial.y + spatial.z * 0.7),
                math.sin(t * 0.73 + spatial.x * 1.1 + 1.3) * 0.45,
                math.cos(t * 0.89 + spatial.x * 0.8 - spatial.y * 0.6));

            return (float3)((double3)BaseVelocity + gust * (double)TurbulenceAmplitude);
        }
    }
}
