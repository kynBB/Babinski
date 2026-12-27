using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// XPBD + Cosserat Rod ソルバの数値設定および外力係数（SI 単位系）。
    /// </summary>
    public struct SolverConfig
    {
        /// <summary>固定サブステップ刻み幅 dt [s]（既定: 1/960 s）。</summary>
        public float FixedSubstepDt;

        /// <summary>1フレームあたりの最大サブステップ回数（spiral of death 防止）。</summary>
        public int MaxSubstepsPerFrame;

        /// <summary>1サブステップあたりの XPBD 制約射影反復回数（既定: 2）。</summary>
        public int ConstraintIterations;

        /// <summary>重力加速度ベクトル [m/s^2]（既定: (0, -9.81, 0)）。</summary>
        public float3 Gravity;

        /// <summary>根元固定端（Clamped Cantilever）姿勢拘束のコンプライアンス。</summary>
        public float RootOrientationCompliance;

        /// <summary>Bend-Twist / Root Orientation 制約内粘性減衰（Kelvin-Voigt）係数 beta_bt [s]。</summary>
        public float ConstraintDampingBeta;

        // 異方性二次空気抵抗係数（法線方向は接線方向の約 8 倍）
        public float DragLinearNormal;
        public float DragLinearTangent;
        public float DragQuadNormal;
        public float DragQuadTangent;

        // 衝突・クーロン摩擦・ロッド間体積保存パラメータ（Issue #5 で使用）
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

        // 数値発散ガード（安全上限クランプ）
        public float MaxLinearSpeed;
        public float MaxAngularSpeed;

        public static SolverConfig Default => new SolverConfig
        {
            FixedSubstepDt = 1.0f / 960.0f,
            MaxSubstepsPerFrame = 32,
            ConstraintIterations = 2,
            Gravity = new float3(0.0f, -9.81f, 0.0f),
            RootOrientationCompliance = 1.0e-5f,
            ConstraintDampingBeta = 1.5e-4f,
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
            RodRepulsionCompliance = 5.0e-4f,
            MaxLinearSpeed = 40.0f,
            MaxAngularSpeed = 250.0f
        };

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

            result.ConstraintDampingBeta = math.max(0.0f, result.ConstraintDampingBeta);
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
            result.MaxLinearSpeed = math.max(1.0f, result.MaxLinearSpeed);
            result.MaxAngularSpeed = math.max(1.0f, result.MaxAngularSpeed);
            return result;
        }
    }
}
