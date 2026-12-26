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

            float t = (Time + timeOffset) * math.max(0.0f, TurbulenceFrequency) * (2.0f * math.PI);
            float3 spatial = worldPosition * 3.1f;

            float3 gust = new float3(
                math.sin(t + spatial.y + spatial.z * 0.7f),
                math.sin(t * 0.73f + spatial.x * 1.1f + 1.3f) * 0.45f,
                math.cos(t * 0.89f + spatial.x * 0.8f - spatial.y * 0.6f));

            return BaseVelocity + gust * TurbulenceAmplitude;
        }
    }
}
