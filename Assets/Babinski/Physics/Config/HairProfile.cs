using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// ポニーテールの物理形状・質量・剛性勾配・湿り気パラメータ（すべて SI 単位系: m / kg / s）。
    /// </summary>
    public struct HairProfile
    {
        public int RodCount;
        public int SegmentsPerRod;

        /// <summary>毛束の基準長 [m]（スライダー想定: 0.20 - 0.65 m）。</summary>
        public float LengthMeters;

        /// <summary>ポニーテール全体の乾燥時総質量 [kg]（既定: 0.090 kg）。</summary>
        public float TotalMassKg;

        /// <summary>毛先端での線密度比（根元 1.0 に対する比、既定: 0.25）。</summary>
        public float MassTipRatio;

        /// <summary>1ロッドあたりの根元曲げ剛性 EI_root [N*m^2]。</summary>
        public float BendingStiffnessRoot;

        /// <summary>1ロッドあたりの毛先曲げ剛性 EI_tip [N*m^2]。</summary>
        public float BendingStiffnessTip;

        /// <summary>硬さスライダー倍率（0.2x - 3.0x、既定: 1.0）。</summary>
        public float StiffnessScale;

        /// <summary>剛性勾配の指数減衰長（無次元弧長比、既定: 0.22）。</summary>
        public float StiffnessDecayLength;

        /// <summary>ねじれ剛性 GJ と曲げ剛性 EI の比（既定: 0.60）。</summary>
        public float TwistToBendRatio;

        /// <summary>湿り気パラメータ w in [0, 1]（質量・空気抵抗・毛束間摩擦に連動）。</summary>
        public float Wetness;

        /// <summary>ロッド間ソフト衝突半径（根元 / 中腹 / 毛先）[m]。</summary>
        public float RootRadiusMeters;
        public float MidRadiusMeters;
        public float TipRadiusMeters;

        /// <summary>結び目円盤上のガイドロッド根元配置半径 [m]。</summary>
        public float TieDiskRadiusMeters;

        /// <summary>無応力ダルブー曲率 Omega^0 [rad/m]（物理純粋派の基準はゼロ直線）。</summary>
        public float3 RestDarbouxCurvature;

        public static HairProfile Default =>
            HairBundlePhysicsSpec.Default.ToHairProfile(
                HairBundlePhysicsSpec.ReferenceRodCount,
                segmentsPerRod: 20,
                lengthMeters: 0.40f,
                wetness: 0.0f);

        /// <summary>
        /// 束全体の剛性・断面積を保存したまま目標ガイドロッド本数へスケーリングしたコピーを返す。
        /// 同一本数の場合は一切の丸めを変えずにそのまま返す（0-ULP）。
        /// </summary>
        public HairProfile WithScaledRodCount(int targetRodCount)
        {
            int oldR = math.max(1, RodCount);
            int newR = math.max(1, targetRodCount);
            if (oldR == newR)
            {
                return this;
            }

            double ratio = (double)oldR / (double)newR;
            double sqrtRatio = math.sqrt(ratio);
            HairProfile result = this;
            result.RodCount = newR;
            result.BendingStiffnessRoot = (float)((double)result.BendingStiffnessRoot * ratio);
            result.BendingStiffnessTip = (float)((double)result.BendingStiffnessTip * ratio);
            result.RootRadiusMeters = (float)((double)result.RootRadiusMeters * sqrtRatio);
            result.MidRadiusMeters = (float)((double)result.MidRadiusMeters * sqrtRatio);
            result.TipRadiusMeters = (float)((double)result.TipRadiusMeters * sqrtRatio);
            return result.Sanitized();
        }

        /// <summary>1セグメントの自然長 l [m]。</summary>
        public float SegmentLength => LengthMeters / math.max(1, SegmentsPerRod);

        /// <summary>湿り気連動後の総質量 M_eff = M_total * (1 + 0.6 * w) [kg]。</summary>
        public float EffectiveTotalMassKg => TotalMassKg * (1.0f + 0.6f * math.clamp(Wetness, 0.0f, 1.0f));

        /// <summary>湿り気連動後の空気抵抗倍率 (1 - 0.35 * w)。</summary>
        public float EffectiveDragScale => 1.0f - 0.35f * math.clamp(Wetness, 0.0f, 1.0f);

        /// <summary>湿り気連動後の毛束間摩擦・クランピング倍率 (1 + 2.5 * w)。</summary>
        public float EffectiveHairCohesionScale => 1.0f + 2.5f * math.clamp(Wetness, 0.0f, 1.0f);

        /// <summary>
        /// 正規化弧長 u in [0, 1] における1ロッドあたりの曲げ剛性 EI(u) [N*m^2] を評価する。
        /// </summary>
        public float EvaluateBendingStiffness(float normalizedArcLength)
        {
            float u = math.clamp(normalizedArcLength, 0.0f, 1.0f);
            float scale = math.max(0.0f, StiffnessScale);
            float root = math.max(0.0f, BendingStiffnessRoot) * scale;
            float tip = math.max(0.0f, BendingStiffnessTip) * scale;
            float decay = math.max(1e-4f, StiffnessDecayLength);
            return tip + (root - tip) * math.exp(-u / decay);
        }

        /// <summary>
        /// 正規化弧長 u in [0, 1] における線密度重み w(u) = 1 - (1 - MassTipRatio) * u を評価する。
        /// </summary>
        public float EvaluateLinearMassWeight(float normalizedArcLength)
        {
            float u = math.clamp(normalizedArcLength, 0.0f, 1.0f);
            float tipRatio = math.clamp(MassTipRatio, 0.01f, 1.0f);
            return math.max(1e-4f, 1.0f - (1.0f - tipRatio) * u);
        }

        /// <summary>
        /// 正規化弧長 u in [0, 1] におけるソフト反発半径 r(u) [m] を評価する。
        /// </summary>
        public float EvaluateCollisionRadius(float normalizedArcLength)
        {
            float u = math.clamp(normalizedArcLength, 0.0f, 1.0f);
            float rRoot = math.max(0.0f, RootRadiusMeters);
            float rMid = math.max(0.0f, MidRadiusMeters);
            float rTip = math.max(0.0f, TipRadiusMeters);

            if (u <= 0.5f)
            {
                return math.lerp(rRoot, rMid, u * 2.0f);
            }

            return math.lerp(rMid, rTip, (u - 0.5f) * 2.0f);
        }

        public const float MinStiffnessScale = 0.2f;
        public const float MaxStiffnessScale = 3.0f;

        /// <summary>
        /// 安全な物理範囲へサニタイズしたコピーを返す。
        /// </summary>
        public HairProfile Sanitized()
        {
            HairProfile result = this;
            result.RodCount = math.max(1, result.RodCount);
            result.SegmentsPerRod = math.max(1, result.SegmentsPerRod);
            result.LengthMeters = math.max(0.01f, result.LengthMeters);
            result.TotalMassKg = math.max(1e-5f, result.TotalMassKg);
            result.MassTipRatio = math.clamp(result.MassTipRatio, 0.01f, 1.0f);
            result.BendingStiffnessRoot = math.max(0.0f, result.BendingStiffnessRoot);
            result.BendingStiffnessTip = math.max(0.0f, result.BendingStiffnessTip);
            result.StiffnessScale = math.isfinite(result.StiffnessScale)
                ? math.clamp(result.StiffnessScale, MinStiffnessScale, MaxStiffnessScale)
                : 1.0f;
            result.StiffnessDecayLength = math.max(1e-4f, result.StiffnessDecayLength);
            result.TwistToBendRatio = math.max(0.0f, result.TwistToBendRatio);
            result.Wetness = math.clamp(result.Wetness, 0.0f, 1.0f);
            result.RootRadiusMeters = math.max(0.0f, result.RootRadiusMeters);
            result.MidRadiusMeters = math.max(0.0f, result.MidRadiusMeters);
            result.TipRadiusMeters = math.max(0.0f, result.TipRadiusMeters);
            result.TieDiskRadiusMeters = math.max(0.0f, result.TieDiskRadiusMeters);
            if (!math.all(math.isfinite(result.RestDarbouxCurvature)))
            {
                result.RestDarbouxCurvature = float3.zero;
            }

            return result;
        }
    }
}
