using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// ボディ SDF 衝突・クーロン摩擦チューニングプロファイル（SI 単位系）。
    ///
    /// - 既定プロファイル（<see cref="Default"/>）は design_spec_v2.md §3.3 の仕様既定値
    ///   （mu_s = 0.45, mu_d = 0.30, SmoothMinK = 0.030 m, クリアランス 0.0 m, 中点射影 OFF）を維持する。
    /// - <see cref="Hs2ShoulderTuned"/> は HS2 素体の「肩乗っかり保持（摩擦角 ~25.6°）と急傾斜時の滑り落ち」および
    ///   急振り返り時の貫通ゼロを両立させるための**肩乗っかり用明示プリセット**であり、既定値の無言上書きではなく
    ///   HS2 リグ接続時のオプトイン条件等で明示的に適用する。
    /// </summary>
    public struct BodyCollisionTuningProfile
    {
        /// <summary>静止クーロン摩擦係数 mu_s（仕様既定: 0.45、HS2 肩乗っかり用プリセット: 0.48 -> 摩擦角 ~25.6°）。</summary>
        public float BodyStaticFriction;

        /// <summary>動クーロン摩擦係数 mu_d（仕様既定: 0.30、HS2 肩乗っかり用プリセット: 0.28 -> 滑り出し後に滑らかに滑落）。</summary>
        public float BodyDynamicFriction;

        /// <summary>首〜鎖骨〜肩〜背中の Smooth-Min 合成半径 k [m]（仕様既定: 0.030 m、HS2 プリセット: 0.032 m）。</summary>
        public float SmoothMinK;

        /// <summary>肌・シンプル衣装表面に対する微小クリアランス [m]（視覚的かすり貫通を防止）。</summary>
        public float BodySurfaceClearanceMeters;

        /// <summary>セグメント中点の SDF 押し出しを有効化し、鎖骨・肩の稜線への弦食い込みを防ぐ。</summary>
        public bool EnableSegmentMidpointSdfProjection;

        /// <summary>
        /// design_spec_v2.md §3.3 に準拠した仕様既定プロファイル（mu_s = 0.45 / mu_d = 0.30 / k = 0.030 m）。
        /// </summary>
        public static BodyCollisionTuningProfile Default => new BodyCollisionTuningProfile
        {
            BodyStaticFriction = SolverConfig.Default.BodyStaticFriction,
            BodyDynamicFriction = SolverConfig.Default.BodyDynamicFriction,
            SmoothMinK = SolverConfig.Default.SmoothMinK,
            BodySurfaceClearanceMeters = SolverConfig.Default.BodySurfaceClearanceMeters,
            EnableSegmentMidpointSdfProjection = SolverConfig.Default.EnableSegmentMidpointSdfProjection
        };

        /// <summary>
        /// HS2 素体向けの肩乗っかり用プリセット（mu_s = 0.48 / mu_d = 0.28 / k = 0.032 m）。
        /// 仕様既定値（0.45 / 0.30）に対し、緩傾斜の肩での保持力をやや高めつつ滑り出し後の抵抗をわずかに下げた明示チューニング値。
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
        /// SolverConfig へ衝突・摩擦・SmoothMinK チューニング値を安全に反映する。
        /// </summary>
        public void ApplyTo(ref SolverConfig config)
        {
            config.BodyStaticFriction = math.clamp(BodyStaticFriction, 0.0f, 1.5f);
            config.BodyDynamicFriction = math.clamp(BodyDynamicFriction, 0.0f, config.BodyStaticFriction);
            config.SmoothMinK = math.clamp(SmoothMinK, 0.0f, 0.08f);
            config.BodySurfaceClearanceMeters = math.clamp(BodySurfaceClearanceMeters, 0.0f, 0.015f);
            config.EnableSegmentMidpointSdfProjection = EnableSegmentMidpointSdfProjection;
        }
    }
}
