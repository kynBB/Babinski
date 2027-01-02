using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// ガイドロッド本数に依存しない、ポニーテール毛束全体の正本物理パラメータ（SI 単位系: m / kg / s）。
    ///
    /// 1 ロッドあたりの物理量（<see cref="HairProfile"/> / <see cref="SolverConfig"/>）は
    /// 常にこの束全体スペックと目標 <c>rodCount</c> から決定論的に導出される:
    /// - 曲げ剛性: <c>EI_rod = EI_total / R</c>（並列 R 本で束全体の曲げ剛性 EI_total を保存）
    /// - 衝突半径: <c>r_rod(u) = R_bundle(u) / sqrt(R)</c>（総断面積 <c>R * pi * r^2 = pi * R_bundle^2</c> を保存）
    /// - 根元姿勢／反発コンプライアンス: <c>alpha_rod = alpha_bundle * R</c>
    ///   （並列ばねの合成剛性 <c>K_total = R / alpha_rod = 1 / alpha_bundle</c> を保存）
    /// - 総質量: <c>TotalMassKg</c> はそのまま束全体質量として <c>PonytailState</c> が <c>1 / R</c> 配分
    ///
    /// 基準本数 <see cref="ReferenceRodCount"/> = 16（2^4）での乗除はすべて 2 の冪となるため、
    /// 既定値のまま 16 本へ導出した結果は旧固定 16 本定数と IEEE-754 ビット完全一致（0-ULP）する。
    /// </summary>
    public struct HairBundlePhysicsSpec
    {
        /// <summary>既定互換の基準ガイドロッド本数（2^4 = 16）。</summary>
        public const int ReferenceRodCount = 16;

        /// <summary>ポニーテール全体の乾燥時総質量 [kg]（既定: 0.090 kg）。</summary>
        public float TotalMassKg;

        /// <summary>毛先端での線密度比（根元 1.0 に対する比、既定: 0.25）。</summary>
        public float MassTipRatio;

        /// <summary>
        /// 毛束全体の根元曲げ剛性 EI_total,root [N*m^2]。
        /// Issue #114 校正: 旧 1.92e-2 の 1/4（16 本時 3.0e-4 N*m^2/rod、合計 4.8e-3 N*m^2）。
        /// 人毛単繊維（E ≈ 3.5 GPa, d ≈ 75 µm, N ≈ 80k）の実効束剛性および動的 whip 顔貫通抑止・Test4 共振のパレート最適値。
        /// </summary>
        public float TotalBendingStiffnessRoot;

        /// <summary>
        /// 毛束全体の毛先曲げ剛性 EI_total,tip [N*m^2]。
        /// Issue #114 校正: 旧 4.8e-4 の 2/3（16 本時 2.0e-5 N*m^2/rod、合計 3.2e-4 N*m^2）。
        /// </summary>
        public float TotalBendingStiffnessTip;

        /// <summary>硬さスライダー倍率（0.2x - 3.0x、既定: 1.0）。</summary>
        public float StiffnessScale;

        /// <summary>剛性勾配の指数減衰長（無次元弧長比、既定: 0.22）。</summary>
        public float StiffnessDecayLength;

        /// <summary>ねじれ剛性 GJ と曲げ剛性 EI の比（既定: 0.60）。</summary>
        public float TwistToBendRatio;

        /// <summary>
        /// 総断面積等価の束有効半径 R_bundle(u) = sqrt(R) * r_rod(u) [m]（根元 / 中腹 / 毛先）。
        /// Issue #113 実スケール校正: 16 本（sqrt(16) = 4）で 0.0028 / 0.0048 / 0.0032 m
        /// （根元断面積 3.94 cm² ≈ 0.87 × A_tie、中腹パック半径約 2.17 cm）。
        /// </summary>
        public float EffectiveBundleRadiusRootMeters;
        public float EffectiveBundleRadiusMidMeters;
        public float EffectiveBundleRadiusTipMeters;

        /// <summary>結び目円盤上のガイドロッド根元配置半径 [m]。</summary>
        public float TieDiskRadiusMeters;

        /// <summary>無応力ダルブー曲率 Omega^0 [rad/m]（物理純粋派の基準はゼロ直線）。</summary>
        public float3 RestDarbouxCurvature;

        /// <summary>
        /// 束全体の等価根元姿勢コンプライアンス [1 / (N*m)]。
        /// Issue #114 校正: 旧剛結合 6.25e-7 から弾性ヘアゴム相当 6.0 (N*m)^-1 へ緩和（+22° 結び目の噴水状アーチを解消）。
        /// 1 ロッドあたり値 = BundleRootOrientationCompliance * R（+Infinity 自由ヒンジは保持）。
        /// </summary>
        public float BundleRootOrientationCompliance;

        /// <summary>
        /// 束全体の等価ロッド間反発コンプライアンス。
        /// 1 ロッドペアあたり値 = BundleRodRepulsionCompliance * R。
        /// </summary>
        public float BundleRodRepulsionCompliance;

        public static HairBundlePhysicsSpec Default => new HairBundlePhysicsSpec
        {
            TotalMassKg = 0.090f,
            MassTipRatio = 0.25f,
            TotalBendingStiffnessRoot = 3.0e-4f * ReferenceRodCount,
            TotalBendingStiffnessTip = 2.0e-5f * ReferenceRodCount,
            StiffnessScale = 1.0f,
            StiffnessDecayLength = 0.22f,
            TwistToBendRatio = 0.60f,
            EffectiveBundleRadiusRootMeters = 0.0028f * 4.0f,
            EffectiveBundleRadiusMidMeters = 0.0048f * 4.0f,
            EffectiveBundleRadiusTipMeters = 0.0032f * 4.0f,
            TieDiskRadiusMeters = 0.012f,
            RestDarbouxCurvature = float3.zero,
            BundleRootOrientationCompliance = 6.0f,
            BundleRodRepulsionCompliance = 5.0e-4f / ReferenceRodCount
        };

        /// <summary>
        /// 安全な物理範囲へサニタイズしたコピーを返す。
        /// BundleRootOrientationCompliance の float.PositiveInfinity（自由ヒンジ）はそのまま保持する。
        /// </summary>
        public HairBundlePhysicsSpec Sanitized()
        {
            HairBundlePhysicsSpec d = Default;
            HairBundlePhysicsSpec s = this;
            s.TotalMassKg = math.isfinite(s.TotalMassKg) ? math.max(1e-5f, s.TotalMassKg) : d.TotalMassKg;
            s.MassTipRatio = math.isfinite(s.MassTipRatio) ? math.clamp(s.MassTipRatio, 0.01f, 1.0f) : d.MassTipRatio;
            s.TotalBendingStiffnessRoot = math.isfinite(s.TotalBendingStiffnessRoot) ? math.max(0.0f, s.TotalBendingStiffnessRoot) : d.TotalBendingStiffnessRoot;
            s.TotalBendingStiffnessTip = math.isfinite(s.TotalBendingStiffnessTip) ? math.max(0.0f, s.TotalBendingStiffnessTip) : d.TotalBendingStiffnessTip;
            s.StiffnessScale = math.isfinite(s.StiffnessScale)
                ? math.clamp(s.StiffnessScale, HairProfile.MinStiffnessScale, HairProfile.MaxStiffnessScale)
                : 1.0f;
            s.StiffnessDecayLength = math.isfinite(s.StiffnessDecayLength) ? math.max(1e-4f, s.StiffnessDecayLength) : d.StiffnessDecayLength;
            s.TwistToBendRatio = math.isfinite(s.TwistToBendRatio) ? math.max(0.0f, s.TwistToBendRatio) : d.TwistToBendRatio;
            s.EffectiveBundleRadiusRootMeters = math.isfinite(s.EffectiveBundleRadiusRootMeters) ? math.max(0.0f, s.EffectiveBundleRadiusRootMeters) : d.EffectiveBundleRadiusRootMeters;
            s.EffectiveBundleRadiusMidMeters = math.isfinite(s.EffectiveBundleRadiusMidMeters) ? math.max(0.0f, s.EffectiveBundleRadiusMidMeters) : d.EffectiveBundleRadiusMidMeters;
            s.EffectiveBundleRadiusTipMeters = math.isfinite(s.EffectiveBundleRadiusTipMeters) ? math.max(0.0f, s.EffectiveBundleRadiusTipMeters) : d.EffectiveBundleRadiusTipMeters;
            s.TieDiskRadiusMeters = math.isfinite(s.TieDiskRadiusMeters) ? math.max(0.0f, s.TieDiskRadiusMeters) : d.TieDiskRadiusMeters;
            if (!math.all(math.isfinite(s.RestDarbouxCurvature)))
            {
                s.RestDarbouxCurvature = float3.zero;
            }

            if (float.IsPositiveInfinity(s.BundleRootOrientationCompliance))
            {
                s.BundleRootOrientationCompliance = float.PositiveInfinity;
            }
            else if (math.isfinite(s.BundleRootOrientationCompliance))
            {
                s.BundleRootOrientationCompliance = math.max(SolverConfig.MinRootOrientationCompliance / 1024.0f, s.BundleRootOrientationCompliance);
            }
            else
            {
                s.BundleRootOrientationCompliance = d.BundleRootOrientationCompliance;
            }

            s.BundleRodRepulsionCompliance = math.isfinite(s.BundleRodRepulsionCompliance)
                ? math.max(0.0f, s.BundleRodRepulsionCompliance)
                : d.BundleRodRepulsionCompliance;

            return s;
        }

        /// <summary>
        /// 指定した <paramref name="rodCount"/> 用の per-rod <see cref="HairProfile"/> を導出する。
        /// </summary>
        public HairProfile ToHairProfile(
            int rodCount,
            int segmentsPerRod = 20,
            float lengthMeters = 0.40f,
            float wetness = 0.0f)
        {
            HairBundlePhysicsSpec s = Sanitized();
            int r = math.max(1, rodCount);
            float invR = (float)r;
            float sqrtR = math.sqrt(invR);

            HairProfile profile = new HairProfile
            {
                RodCount = r,
                SegmentsPerRod = math.max(1, segmentsPerRod),
                LengthMeters = math.isfinite(lengthMeters) ? math.max(0.01f, lengthMeters) : 0.40f,
                TotalMassKg = s.TotalMassKg,
                MassTipRatio = s.MassTipRatio,
                BendingStiffnessRoot = s.TotalBendingStiffnessRoot / invR,
                BendingStiffnessTip = s.TotalBendingStiffnessTip / invR,
                StiffnessScale = s.StiffnessScale,
                StiffnessDecayLength = s.StiffnessDecayLength,
                TwistToBendRatio = s.TwistToBendRatio,
                Wetness = math.isfinite(wetness) ? math.clamp(wetness, 0.0f, 1.0f) : 0.0f,
                RootRadiusMeters = s.EffectiveBundleRadiusRootMeters / sqrtR,
                MidRadiusMeters = s.EffectiveBundleRadiusMidMeters / sqrtR,
                TipRadiusMeters = s.EffectiveBundleRadiusTipMeters / sqrtR,
                TieDiskRadiusMeters = s.TieDiskRadiusMeters,
                RestDarbouxCurvature = s.RestDarbouxCurvature
            };

            return profile.Sanitized();
        }

        /// <summary>
        /// 指定した <paramref name="rodCount"/> 用の per-rod コンプライアンスを <paramref name="config"/> へ反映する。
        /// </summary>
        public void ApplyToSolverConfig(ref SolverConfig config, int rodCount)
        {
            HairBundlePhysicsSpec s = Sanitized();
            int r = math.max(1, rodCount);
            float rFloat = r;

            config.RootOrientationCompliance = float.IsPositiveInfinity(s.BundleRootOrientationCompliance)
                ? float.PositiveInfinity
                : s.BundleRootOrientationCompliance * rFloat;
            config.RodRepulsionCompliance = s.BundleRodRepulsionCompliance * rFloat;
            config = config.Sanitized();
        }

        /// <summary>
        /// 既存の per-rod <see cref="HairProfile"/> / <see cref="SolverConfig"/> から束全体正本スペックを逆算する。
        /// </summary>
        public static HairBundlePhysicsSpec FromPerRodProfiles(in HairProfile rawProfile, in SolverConfig rawConfig)
        {
            HairProfile p = rawProfile.Sanitized();
            SolverConfig c = rawConfig.Sanitized();
            float r = math.max(1, p.RodCount);
            float sqrtR = math.sqrt(r);

            return new HairBundlePhysicsSpec
            {
                TotalMassKg = p.TotalMassKg,
                MassTipRatio = p.MassTipRatio,
                TotalBendingStiffnessRoot = p.BendingStiffnessRoot * r,
                TotalBendingStiffnessTip = p.BendingStiffnessTip * r,
                StiffnessScale = p.StiffnessScale,
                StiffnessDecayLength = p.StiffnessDecayLength,
                TwistToBendRatio = p.TwistToBendRatio,
                EffectiveBundleRadiusRootMeters = p.RootRadiusMeters * sqrtR,
                EffectiveBundleRadiusMidMeters = p.MidRadiusMeters * sqrtR,
                EffectiveBundleRadiusTipMeters = p.TipRadiusMeters * sqrtR,
                TieDiskRadiusMeters = p.TieDiskRadiusMeters,
                RestDarbouxCurvature = p.RestDarbouxCurvature,
                BundleRootOrientationCompliance = float.IsPositiveInfinity(c.RootOrientationCompliance)
                    ? float.PositiveInfinity
                    : c.RootOrientationCompliance / r,
                BundleRodRepulsionCompliance = c.RodRepulsionCompliance / r
            }.Sanitized();
        }
    }
}
