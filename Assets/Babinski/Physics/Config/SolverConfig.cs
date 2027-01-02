using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// XPBD + Cosserat Rod ソルバの数値・減衰・空気抵抗・摩擦パラメータ（SI 単位系）。
    /// </summary>
    public struct SolverConfig
    {
        /// <summary>固定サブステップ刻み幅 dt [s]（既定: 1/960 s）。</summary>
        public float FixedSubstepDt;

        /// <summary>1フレームあたりの最大サブステップ数（スパイク時の発散防止）。</summary>
        public int MaxSubstepsPerFrame;

        /// <summary>1サブステップ内の制約射影反復回数（既定: 2）。</summary>
        public int ConstraintIterations;

        /// <summary>重力加速度 [m/s^2]（既定: (0, -9.81, 0)）。</summary>
        public float3 Gravity;

        /// <summary>根元固定端クォータニオン拘束の極小コンプライアンス。</summary>
        public float RootOrientationCompliance;

        /// <summary>
        /// Bend-Twist 制約内粘性減衰比 beta_bt [s]（既定: 0.024 s）。
        /// O(N) 三重対角直接法導入に伴い、固定空気抵抗 4 係数を変更せず §4.2 KPI（30°解放 10% 減衰 [2.0, 3.5] s・
        /// 伝播遅延 [40, 100] ms）と Test4 パラメトリック共振（>= 8 cm）を両立する校正値として旧既定 0.004 s から更新
        /// （TridiagonalElasticSolverTests で既定値・KPI レンジ・旧値比短縮を固定検証）。
        /// </summary>
        public float ConstraintDampingBeta;

        /// <summary>異方性空気抵抗（単位質量あたり：低速線形 [1/s]・高速二次 [1/m]）。</summary>
        public float DragLinearNormal;
        public float DragLinearTangent;
        public float DragQuadNormal;
        public float DragQuadTangent;

        /// <summary>ボディ SDF に対する静止／動クーロン摩擦係数。</summary>
        public float BodyStaticFriction;
        public float BodyDynamicFriction;

        /// <summary>ボディ SDF の Smooth-Min 合成半径 k [m]（既定: 0.030 m）。</summary>
        public float SmoothMinK;

        /// <summary>ボディ SDF 表面に対する微小クリアランス [m]（既定 0.0、HS2 素体接続時は 0.002 m 推奨）。</summary>
        public float BodySurfaceClearanceMeters;

        /// <summary>セグメント中点のボディ SDF 押し出し（鎖骨・肩の弦食い込み防止、既定 false）。</summary>
        public bool EnableSegmentMidpointSdfProjection;

        /// <summary>ガイドロッド間の毛束摩擦係数。</summary>
        public float HairFriction;

        /// <summary>ガイドロッド間ソフト体積保存反発のコンプライアンス。</summary>
        public float RodRepulsionCompliance;

        /// <summary>毛束断面内の横方向凝集強度 k_c [1/s^2]（既定: 140.0）。</summary>
        public float HairCohesionStrength;

        /// <summary>凝集デッドゾーン半径 R_rest(u) のパック半径倍率（既定: 1.0）。</summary>
        public float HairCohesionRestRadiusScale;

        /// <summary>毛束スライス重心からの凝集・粘性スムース切断距離 R_cut [m]（既定: 0.10 m、肩割り2束で相互引き込みゼロ）。</summary>
        public float HairCohesionCutoffMeters;

        /// <summary>毛束断面内（半径方向）の相対速度粘性減衰率 gamma_perp [1/s]（既定: 12.0）。</summary>
        public float HairViscosityRadial;

        /// <summary>毛束接線（せん断）方向の相対速度粘性減衰率 gamma_para [1/s]（既定: 4.0）。</summary>
        public float HairViscosityShear;

        /// <summary>異常発散防止用の速度・角速度上限クランプ [m/s], [rad/s]。</summary>
        public float MaxLinearSpeed;
        public float MaxAngularSpeed;

        public static SolverConfig Default => new SolverConfig
        {
            FixedSubstepDt = 1.0f / 960.0f,
            MaxSubstepsPerFrame = 32,
            ConstraintIterations = 2,
            Gravity = new float3(0.0f, -9.81f, 0.0f),
            RootOrientationCompliance = HairBundlePhysicsSpec.Default.BundleRootOrientationCompliance * HairBundlePhysicsSpec.ReferenceRodCount,
            ConstraintDampingBeta = 0.024f,
            DragLinearNormal = 0.45f,
            DragLinearTangent = 0.06f,
            DragQuadNormal = 0.80f,
            DragQuadTangent = 0.10f,
            BodyStaticFriction = 0.45f,
            BodyDynamicFriction = 0.30f,
            SmoothMinK = 0.030f,
            BodySurfaceClearanceMeters = 0.0f,
            EnableSegmentMidpointSdfProjection = false,
            HairFriction = 0.15f,
            RodRepulsionCompliance = HairBundlePhysicsSpec.Default.BundleRodRepulsionCompliance * HairBundlePhysicsSpec.ReferenceRodCount,
            HairCohesionStrength = 140.0f,
            HairCohesionRestRadiusScale = 1.0f,
            HairCohesionCutoffMeters = 0.10f,
            HairViscosityRadial = 12.0f,
            HairViscosityShear = 4.0f,
            MaxLinearSpeed = 40.0f,
            MaxAngularSpeed = 250.0f
        };

        /// <summary>
        /// 束全体の等価コンプライアンスを保存したまま目標ガイドロッド本数へスケーリングしたコピーを返す。
        /// 同一本数の場合は一切の丸めを変えずにそのまま返す（0-ULP）。
        /// </summary>
        public SolverConfig WithScaledRodCount(int targetRodCount, int referenceRodCount = HairBundlePhysicsSpec.ReferenceRodCount)
        {
            int refR = math.max(1, referenceRodCount);
            int targetR = math.max(1, targetRodCount);
            if (refR == targetR)
            {
                return this;
            }

            double scale = (double)targetR / (double)refR;
            SolverConfig result = this;
            if (!float.IsPositiveInfinity(result.RootOrientationCompliance) && math.isfinite(result.RootOrientationCompliance))
            {
                result.RootOrientationCompliance = (float)((double)result.RootOrientationCompliance * scale);
            }

            if (math.isfinite(result.RodRepulsionCompliance))
            {
                result.RodRepulsionCompliance = (float)((double)result.RodRepulsionCompliance * scale);
            }

            return result.Sanitized();
        }

        /// <summary>根元姿勢拘束コンプライアンスの正の下限（極小値）。</summary>
        public const float MinRootOrientationCompliance = 1.0e-7f;

        /// <summary>
        /// 安全な数値範囲へサニタイズしたコピーを返す。
        /// RootOrientationCompliance の float.PositiveInfinity（自由ヒンジ明示指定）はそのまま保持する。
        /// </summary>
        public SolverConfig Sanitized()
        {
            SolverConfig result = this;
            result.FixedSubstepDt = math.clamp(result.FixedSubstepDt, 1.0f / 4800.0f, 1.0f / 60.0f);
            result.MaxSubstepsPerFrame = math.max(1, result.MaxSubstepsPerFrame);
            result.ConstraintIterations = math.max(1, result.ConstraintIterations);
            if (!math.all(math.isfinite(result.Gravity)))
            {
                result.Gravity = Default.Gravity;
            }

            if (float.IsPositiveInfinity(result.RootOrientationCompliance))
            {
                result.RootOrientationCompliance = float.PositiveInfinity;
            }
            else if (math.isfinite(result.RootOrientationCompliance))
            {
                result.RootOrientationCompliance = math.max(MinRootOrientationCompliance, result.RootOrientationCompliance);
            }
            else
            {
                result.RootOrientationCompliance = Default.RootOrientationCompliance;
            }

            result.ConstraintDampingBeta = math.isfinite(result.ConstraintDampingBeta)
                ? math.max(0.0f, result.ConstraintDampingBeta)
                : Default.ConstraintDampingBeta;
            result.DragLinearNormal = math.max(0.0f, result.DragLinearNormal);
            result.DragLinearTangent = math.max(0.0f, result.DragLinearTangent);
            result.DragQuadNormal = math.max(0.0f, result.DragQuadNormal);
            result.DragQuadTangent = math.max(0.0f, result.DragQuadTangent);
            result.BodyStaticFriction = math.max(0.0f, result.BodyStaticFriction);
            result.BodyDynamicFriction = math.clamp(result.BodyDynamicFriction, 0.0f, result.BodyStaticFriction);
            result.SmoothMinK = math.clamp(result.SmoothMinK, 0.0f, 0.08f);
            result.BodySurfaceClearanceMeters = math.clamp(result.BodySurfaceClearanceMeters, 0.0f, 0.015f);
            result.HairFriction = math.max(0.0f, result.HairFriction);
            result.RodRepulsionCompliance = math.max(0.0f, result.RodRepulsionCompliance);
            result.HairCohesionStrength = math.isfinite(result.HairCohesionStrength)
                ? math.clamp(result.HairCohesionStrength, 0.0f, 5000.0f)
                : Default.HairCohesionStrength;
            result.HairCohesionRestRadiusScale = math.isfinite(result.HairCohesionRestRadiusScale)
                ? math.clamp(result.HairCohesionRestRadiusScale, 0.5f, 3.0f)
                : Default.HairCohesionRestRadiusScale;
            result.HairCohesionCutoffMeters = math.isfinite(result.HairCohesionCutoffMeters)
                ? math.clamp(result.HairCohesionCutoffMeters, 0.01f, 0.50f)
                : Default.HairCohesionCutoffMeters;
            result.HairViscosityRadial = math.isfinite(result.HairViscosityRadial)
                ? math.clamp(result.HairViscosityRadial, 0.0f, 500.0f)
                : Default.HairViscosityRadial;
            result.HairViscosityShear = math.isfinite(result.HairViscosityShear)
                ? math.clamp(result.HairViscosityShear, 0.0f, 500.0f)
                : Default.HairViscosityShear;
            result.MaxLinearSpeed = math.max(1.0f, result.MaxLinearSpeed);
            result.MaxAngularSpeed = math.max(1.0f, result.MaxAngularSpeed);
            return result;
        }
    }
}
