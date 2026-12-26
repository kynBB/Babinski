using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// HS2 素体の肩・鎖骨・首・背中における「肩乗っかり＆傾き滑り落ち」および
    /// 急振り返り時の貫通ゼロを両立させる衝突・クーロン摩擦チューニングプロファイル（SI 単位系）。
    /// </summary>
    public struct BodyCollisionTuningProfile
    {
        /// <summary>静止クーロン摩擦係数 mu_s（0.48 -> 摩擦角 ~25.6°: 緩傾斜の肩で留まり、急傾きで滑り出す）。</summary>
        public float BodyStaticFriction;

        /// <summary>動クーロン摩擦係数 mu_d（0.28: 滑り出し後にサラッと自然に滑り落ちる）。</summary>
        public float BodyDynamicFriction;

        /// <summary>首〜鎖骨〜肩〜背中の Smooth-Min 合成半径 k [m]。</summary>
        public float SmoothMinK;

        /// <summary>肌・シンプル衣装表面に対する微小クリアランス [m]（視覚的かすり貫通を防止）。</summary>
        public float BodySurfaceClearanceMeters;

        /// <summary>セグメント中点の SDF 押し出しを有効化し、鎖骨・肩の稜線への弦食い込みを防ぐ。</summary>
        public bool EnableSegmentMidpointSdfProjection;

        /// <summary>
        /// HS2 素体向け推奨チューニング値（肩乗っかり保持と傾き滑り落ちのバランス基準）。
        /// </summary>
        public static BodyCollisionTuningProfile Hs2ShoulderTuned => new BodyCollisionTuningProfile
        {
            BodyStaticFriction = 0.48f,
            BodyDynamicFriction = 0.28f,
            SmoothMinK = 0.032f,
            BodySurfaceClearanceMeters = 0.002f,
            EnableSegmentMidpointSdfProjection = true
        };

        /// <summary>
        /// SolverConfig へ衝突・摩擦チューニング値を安全に反映する。
        /// </summary>
        public void ApplyTo(ref SolverConfig config)
        {
            config.BodyStaticFriction = math.clamp(BodyStaticFriction, 0.0f, 1.5f);
            config.BodyDynamicFriction = math.clamp(BodyDynamicFriction, 0.0f, config.BodyStaticFriction);
            config.BodySurfaceClearanceMeters = math.clamp(BodySurfaceClearanceMeters, 0.0f, 0.015f);
            config.EnableSegmentMidpointSdfProjection = EnableSegmentMidpointSdfProjection;
        }
    }
}
