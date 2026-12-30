using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// Stage 2「頭を直接ドラッグして振る」ドライバの可動域・応答性・数値発散防止クランプ設定（純粋 C# / SI 単位系）。
    /// </summary>
    public struct HeadDragConfig
    {
        // 解剖学的な安全可動域 [deg]（Chest + Neck + Head 合算）
        public float MaxYawDegrees;
        public float MaxPitchUpDegrees;
        public float MaxPitchDownDegrees;
        public float MaxRollDegrees;

        /// <summary>頭部並進スウェイ（上下・左右の振り運動）の最大変位 [m]。</summary>
        public float MaxLinearOffsetMeters;

        /// <summary>ドラッグ追従バネ剛性 [1/s^2] と減衰比（1.0 = 臨界減衰）。</summary>
        public float AngularStiffness;
        public float AngularDampingRatio;
        public float ReleaseReturnStiffness;

        public float LinearStiffness;
        public float LinearDampingRatio;
        public float ReleaseLinearReturnStiffness;

        /// <summary>
        /// 急ドラッグ時の数値発散を防ぐ角速度・駆動角加速度ハードクランプ [deg/s], [deg/s^2]。
        /// MaxAngularAccelDegPerSecSq はバネ・ダンパ駆動角加速度へ適用され、非境界停止ステップ
        /// （<see cref="HeadDragOutput.WasAngularBoundVelocityZeroed"/> == false）の実効角加速度を厳密に上界づける。
        /// 解剖学的可動域境界での外向き角速度ゼロ化（非弾性停止）は駆動加速度クランプ対象外とする。
        /// </summary>
        public float MaxAngularSpeedDegPerSec;
        public float MaxAngularAccelDegPerSecSq;

        /// <summary>並進スウェイの速度・加速度ハードクランプ [m/s], [m/s^2]。</summary>
        public float MaxLinearSpeedMetersPerSec;
        public float MaxLinearAccelMetersPerSecSq;

        /// <summary>Humanoid 階層への回転配分（胸・首・頭）。</summary>
        public float ChestShare;
        public float NeckShare;
        public float HeadShare;

        /// <summary>Yaw 回転へ自然連動させる微小ロール比。</summary>
        public float YawToRollCoupleRatio;

        public static HeadDragConfig Default => new HeadDragConfig
        {
            MaxYawDegrees = 75.0f,
            MaxPitchUpDegrees = 40.0f,
            MaxPitchDownDegrees = 45.0f,
            MaxRollDegrees = 35.0f,
            MaxLinearOffsetMeters = 0.08f,

            AngularStiffness = 220.0f,
            AngularDampingRatio = 1.0f,
            ReleaseReturnStiffness = 55.0f,

            LinearStiffness = 180.0f,
            LinearDampingRatio = 1.0f,
            ReleaseLinearReturnStiffness = 50.0f,

            MaxAngularSpeedDegPerSec = 540.0f,
            MaxAngularAccelDegPerSecSq = 4500.0f,

            MaxLinearSpeedMetersPerSec = 1.8f,
            MaxLinearAccelMetersPerSecSq = 24.0f,

            ChestShare = 0.20f,
            NeckShare = 0.30f,
            HeadShare = 0.50f,
            YawToRollCoupleRatio = 0.08f
        };

        public HeadDragConfig Sanitized()
        {
            HeadDragConfig c = this;
            c.MaxYawDegrees = math.clamp(c.MaxYawDegrees, 5.0f, 110.0f);
            c.MaxPitchUpDegrees = math.clamp(c.MaxPitchUpDegrees, 5.0f, 70.0f);
            c.MaxPitchDownDegrees = math.clamp(c.MaxPitchDownDegrees, 5.0f, 70.0f);
            c.MaxRollDegrees = math.clamp(c.MaxRollDegrees, 5.0f, 60.0f);
            c.MaxLinearOffsetMeters = math.clamp(c.MaxLinearOffsetMeters, 0.0f, 0.16f);

            c.AngularStiffness = math.clamp(c.AngularStiffness, 10.0f, 800.0f);
            c.AngularDampingRatio = math.clamp(c.AngularDampingRatio, 0.5f, 2.5f);
            c.ReleaseReturnStiffness = math.clamp(c.ReleaseReturnStiffness, 5.0f, 400.0f);

            c.LinearStiffness = math.clamp(c.LinearStiffness, 10.0f, 600.0f);
            c.LinearDampingRatio = math.clamp(c.LinearDampingRatio, 0.5f, 2.5f);
            c.ReleaseLinearReturnStiffness = math.clamp(c.ReleaseLinearReturnStiffness, 5.0f, 300.0f);

            c.MaxAngularSpeedDegPerSec = math.clamp(c.MaxAngularSpeedDegPerSec, 60.0f, 900.0f);
            c.MaxAngularAccelDegPerSecSq = math.clamp(c.MaxAngularAccelDegPerSecSq, 300.0f, 9000.0f);

            c.MaxLinearSpeedMetersPerSec = math.clamp(c.MaxLinearSpeedMetersPerSec, 0.2f, 4.0f);
            c.MaxLinearAccelMetersPerSecSq = math.clamp(c.MaxLinearAccelMetersPerSecSq, 2.0f, 60.0f);

            c.ChestShare = math.max(0.0f, c.ChestShare);
            c.NeckShare = math.max(0.0f, c.NeckShare);
            c.HeadShare = math.max(0.0f, c.HeadShare);
            if (c.ChestShare + c.NeckShare + c.HeadShare < 1e-4f)
            {
                c.ChestShare = 0.20f;
                c.NeckShare = 0.30f;
                c.HeadShare = 0.50f;
            }

            c.YawToRollCoupleRatio = math.clamp(c.YawToRollCoupleRatio, -0.25f, 0.25f);
            return c;
        }
    }

    /// <summary>
    /// 頭ドラッグドライバの 2 次系連続状態（Zero-GC 値型）。
    /// AnglesDeg: x = Pitch (+下向き), y = Yaw (+右向き), z = Roll (+左傾き)
    /// </summary>
    public struct HeadDragState
    {
        public float3 AnglesDeg;
        public float3 AngularVelocityDegPerSec;
        public float3 LastAngularAccelDegPerSecSq;

        public float3 LinearOffsetMeters;
        public float3 LinearVelocityMetersPerSec;
        public float3 LastLinearAccelMetersPerSecSq;

        public static HeadDragState Zero => default;
    }

    /// <summary>
    /// 1 フレーム分の頭ドラッグ入力目標。
    /// </summary>
    public struct HeadDragInput
    {
        public float3 TargetAnglesDeg;
        public float3 TargetLinearOffsetMeters;
        public bool IsDragging;
        public bool AutoReturnOnRelease;
    }

    /// <summary>
    /// 頭ドラッグドライバの 1 フレーム確定出力（Humanoid リグ・ダミー上半身双方で利用可能）。
    /// クランプ順序: (1) 駆動角加速度を MaxAngularAccelDegPerSecSq でクランプ →
    /// (2) 角速度を MaxAngularSpeedDegPerSec でクランプ →
    /// (3) 角度積分 → (4) 可動域境界で外向き速度をゼロ化 →
    /// (5) 境界クランプ後の実速度変化から AngularAccelDegPerSecSq を算出（並進側と対称）。
    /// そのため <see cref="WasAngularBoundVelocityZeroed"/> が true のフレームでは、
    /// 非弾性停止の減速度により AngularAccelDegPerSecSq が MaxAngularAccelDegPerSecSq を超え得る。
    /// </summary>
    public struct HeadDragOutput
    {
        public HumanoidMotionPoseDelta HumanoidDelta;
        public quaternion TotalHeadRotationDelta;
        public float3 RootPositionOffset;

        public float3 AnglesDeg;
        public float AngularSpeedDegPerSec;
        public float AngularAccelDegPerSecSq;
        public float LinearSpeedMetersPerSec;
        public bool WasAngularSpeedClamped;
        public bool WasAngularAccelClamped;
        /// <summary>可動域境界で外向き角速度を 0 へ非弾性停止させたサブステップが存在したか。</summary>
        public bool WasAngularBoundVelocityZeroed;
    }

    /// <summary>
    /// 急ドラッグでも数値発散しない角速度・角加速度クランプ付き 2 次臨界減衰頭ドラッグソルバ（純粋 C# / Zero-GC）。
    /// </summary>
    public static class HeadDragSolver
    {
        private const float MaxInternalStepSeconds = 1.0f / 240.0f;

        /// <summary>
        /// 目標角度・並進オフセットへ向かって 2 次系を時間積分し、角速度・駆動角加速度・可動域を厳格クランプした出力を返す。
        /// 境界での外向き角速度ゼロ化は駆動角加速度クランプ対象外とし、
        /// テレメトリは並進側と対称に境界クランプ後の実速度変化から算出する（<see cref="HeadDragOutput.WasAngularBoundVelocityZeroed"/> で識別可能）。
        /// </summary>
        public static HeadDragOutput Step(
            ref HeadDragState state,
            in HeadDragInput input,
            float deltaTime,
            in HeadDragConfig rawConfig)
        {
            HeadDragConfig cfg = rawConfig.Sanitized();

            // 状態に万一非有限値があれば安全にゼロ復帰
            if (!math.all(math.isfinite(state.AnglesDeg))) state.AnglesDeg = float3.zero;
            if (!math.all(math.isfinite(state.AngularVelocityDegPerSec))) state.AngularVelocityDegPerSec = float3.zero;
            if (!math.all(math.isfinite(state.LinearOffsetMeters))) state.LinearOffsetMeters = float3.zero;
            if (!math.all(math.isfinite(state.LinearVelocityMetersPerSec))) state.LinearVelocityMetersPerSec = float3.zero;

            float3 targetAngles = math.all(math.isfinite(input.TargetAnglesDeg))
                ? input.TargetAnglesDeg
                : state.AnglesDeg;
            float3 targetLinear = math.all(math.isfinite(input.TargetLinearOffsetMeters))
                ? input.TargetLinearOffsetMeters
                : state.LinearOffsetMeters;

            if (!input.IsDragging && input.AutoReturnOnRelease)
            {
                targetAngles = float3.zero;
                targetLinear = float3.zero;
            }

            targetAngles = ClampAngles(targetAngles, cfg);
            targetLinear = CosseratMath.ClampMagnitude(targetLinear, cfg.MaxLinearOffsetMeters);

            float totalDt = math.isfinite(deltaTime) ? math.clamp(deltaTime, 0.0f, 0.05f) : 0.0f;
            bool speedClamped = false;
            bool accelClamped = false;
            bool boundVelocityZeroed = false;

            if (totalDt > 1e-6f)
            {
                int subSteps = math.max(1, (int)math.ceil(totalDt / MaxInternalStepSeconds));
                float subDt = totalDt / subSteps;

                float kAng = input.IsDragging ? cfg.AngularStiffness : cfg.ReleaseReturnStiffness;
                float cAng = 2.0f * cfg.AngularDampingRatio * math.sqrt(kAng);

                float kLin = input.IsDragging ? cfg.LinearStiffness : cfg.ReleaseLinearReturnStiffness;
                float cLin = 2.0f * cfg.LinearDampingRatio * math.sqrt(kLin);

                for (int s = 0; s < subSteps; s++)
                {
                    // 1. 角加速度計算 -> 角加速度ハードクランプ -> 角速度ハードクランプ -> 角度更新
                    float3 rawAngAccel = kAng * (targetAngles - state.AnglesDeg) - cAng * state.AngularVelocityDegPerSec;
                    float rawAngAccelMag = math.length(rawAngAccel);
                    if (rawAngAccelMag > cfg.MaxAngularAccelDegPerSecSq)
                    {
                        accelClamped = true;
                    }

                    float3 clampedAngAccel = CosseratMath.ClampMagnitude(rawAngAccel, cfg.MaxAngularAccelDegPerSecSq);
                    float3 nextAngVelRaw = state.AngularVelocityDegPerSec + clampedAngAccel * subDt;
                    float nextAngVelMag = math.length(nextAngVelRaw);
                    if (nextAngVelMag > cfg.MaxAngularSpeedDegPerSec)
                    {
                        speedClamped = true;
                    }

                    float3 nextAngVel = CosseratMath.ClampMagnitude(nextAngVelRaw, cfg.MaxAngularSpeedDegPerSec);
                    float3 nextAngles = state.AnglesDeg + nextAngVel * subDt;

                    // 可動域境界で外向き速度をゼロ化して張り付き・振動を防止し、
                    // 並進側と対称に境界クランプ後の実速度変化から実効角加速度を確定する
                    boundVelocityZeroed |= ClampAnglesAndVelocityAtBounds(ref nextAngles, ref nextAngVel, cfg);

                    state.LastAngularAccelDegPerSecSq = (nextAngVel - state.AngularVelocityDegPerSec) / subDt;
                    state.AnglesDeg = nextAngles;
                    state.AngularVelocityDegPerSec = nextAngVel;

                    // 2. 並進スウェイ（加速度・速度・最大変位クランプ）
                    float3 rawLinAccel = kLin * (targetLinear - state.LinearOffsetMeters) - cLin * state.LinearVelocityMetersPerSec;
                    float3 clampedLinAccel = CosseratMath.ClampMagnitude(rawLinAccel, cfg.MaxLinearAccelMetersPerSecSq);
                    float3 nextLinVel = CosseratMath.ClampMagnitude(
                        state.LinearVelocityMetersPerSec + clampedLinAccel * subDt,
                        cfg.MaxLinearSpeedMetersPerSec);
                    float3 nextLinOffset = state.LinearOffsetMeters + nextLinVel * subDt;

                    float linMagSq = math.lengthsq(nextLinOffset);
                    float maxLinSq = cfg.MaxLinearOffsetMeters * cfg.MaxLinearOffsetMeters;
                    if (cfg.MaxLinearOffsetMeters <= 1e-6f)
                    {
                        nextLinOffset = float3.zero;
                        nextLinVel = float3.zero;
                    }
                    else if (linMagSq > maxLinSq)
                    {
                        float3 dir = nextLinOffset * math.rsqrt(linMagSq);
                        nextLinOffset = dir * cfg.MaxLinearOffsetMeters;
                        float outward = math.dot(nextLinVel, dir);
                        if (outward > 0.0f)
                        {
                            nextLinVel -= dir * outward;
                        }
                    }

                    state.LastLinearAccelMetersPerSecSq = (nextLinVel - state.LinearVelocityMetersPerSec) / subDt;
                    state.LinearOffsetMeters = nextLinOffset;
                    state.LinearVelocityMetersPerSec = nextLinVel;
                }
            }
            else
            {
                state.LastAngularAccelDegPerSecSq = float3.zero;
                state.LastLinearAccelMetersPerSecSq = float3.zero;
            }

            return BuildOutputSanitized(state, cfg, speedClamped, accelClamped, boundVelocityZeroed);
        }

        public static HeadDragOutput BuildOutput(
            in HeadDragState state,
            in HeadDragConfig rawConfig,
            bool speedClamped = false,
            bool accelClamped = false,
            bool boundVelocityZeroed = false)
        {
            HeadDragConfig cfg = rawConfig.Sanitized();
            return BuildOutputSanitized(state, cfg, speedClamped, accelClamped, boundVelocityZeroed);
        }

        private static HeadDragOutput BuildOutputSanitized(
            in HeadDragState state,
            in HeadDragConfig cfg,
            bool speedClamped,
            bool accelClamped,
            bool boundVelocityZeroed)
        {
            float pitchDeg = state.AnglesDeg.x;
            float yawDeg = state.AnglesDeg.y;
            float rollDeg = math.clamp(
                state.AnglesDeg.z - yawDeg * cfg.YawToRollCoupleRatio,
                -cfg.MaxRollDegrees,
                cfg.MaxRollDegrees);

            float shareSum = cfg.ChestShare + cfg.NeckShare + cfg.HeadShare;
            float chestRatio = cfg.ChestShare / shareSum;
            float neckRatio = cfg.NeckShare / shareSum;
            float headRatio = cfg.HeadShare / shareSum;

            HumanoidMotionPoseDelta delta = HumanoidMotionPoseDelta.Identity;
            delta.RootPositionOffset = state.LinearOffsetMeters;
            delta.ChestRotationDelta = ComposeYawPitchRoll(yawDeg * chestRatio, pitchDeg * chestRatio, rollDeg * chestRatio);
            delta.NeckRotationDelta = ComposeYawPitchRoll(yawDeg * neckRatio, pitchDeg * neckRatio, rollDeg * neckRatio);
            delta.HeadRotationDelta = ComposeYawPitchRoll(yawDeg * headRatio, pitchDeg * headRatio, rollDeg * headRatio);

            quaternion totalRot = ComposeYawPitchRoll(yawDeg, pitchDeg, rollDeg);

            return new HeadDragOutput
            {
                HumanoidDelta = delta,
                TotalHeadRotationDelta = totalRot,
                RootPositionOffset = state.LinearOffsetMeters,
                AnglesDeg = new float3(pitchDeg, yawDeg, rollDeg),
                AngularSpeedDegPerSec = math.length(state.AngularVelocityDegPerSec),
                AngularAccelDegPerSecSq = math.length(state.LastAngularAccelDegPerSecSq),
                LinearSpeedMetersPerSec = math.length(state.LinearVelocityMetersPerSec),
                WasAngularSpeedClamped = speedClamped,
                WasAngularAccelClamped = accelClamped,
                WasAngularBoundVelocityZeroed = boundVelocityZeroed
            };
        }

        private static float3 ClampAngles(float3 anglesDeg, in HeadDragConfig cfg)
        {
            return new float3(
                math.clamp(anglesDeg.x, -cfg.MaxPitchUpDegrees, cfg.MaxPitchDownDegrees),
                math.clamp(anglesDeg.y, -cfg.MaxYawDegrees, cfg.MaxYawDegrees),
                math.clamp(anglesDeg.z, -cfg.MaxRollDegrees, cfg.MaxRollDegrees));
        }

        private static bool ClampAnglesAndVelocityAtBounds(
            ref float3 anglesDeg,
            ref float3 velDegPerSec,
            in HeadDragConfig cfg)
        {
            bool velocityZeroed = false;

            if (anglesDeg.x < -cfg.MaxPitchUpDegrees)
            {
                anglesDeg.x = -cfg.MaxPitchUpDegrees;
                if (velDegPerSec.x < 0.0f)
                {
                    velDegPerSec.x = 0.0f;
                    velocityZeroed = true;
                }
            }
            else if (anglesDeg.x > cfg.MaxPitchDownDegrees)
            {
                anglesDeg.x = cfg.MaxPitchDownDegrees;
                if (velDegPerSec.x > 0.0f)
                {
                    velDegPerSec.x = 0.0f;
                    velocityZeroed = true;
                }
            }

            if (anglesDeg.y < -cfg.MaxYawDegrees)
            {
                anglesDeg.y = -cfg.MaxYawDegrees;
                if (velDegPerSec.y < 0.0f)
                {
                    velDegPerSec.y = 0.0f;
                    velocityZeroed = true;
                }
            }
            else if (anglesDeg.y > cfg.MaxYawDegrees)
            {
                anglesDeg.y = cfg.MaxYawDegrees;
                if (velDegPerSec.y > 0.0f)
                {
                    velDegPerSec.y = 0.0f;
                    velocityZeroed = true;
                }
            }

            if (anglesDeg.z < -cfg.MaxRollDegrees)
            {
                anglesDeg.z = -cfg.MaxRollDegrees;
                if (velDegPerSec.z < 0.0f)
                {
                    velDegPerSec.z = 0.0f;
                    velocityZeroed = true;
                }
            }
            else if (anglesDeg.z > cfg.MaxRollDegrees)
            {
                anglesDeg.z = cfg.MaxRollDegrees;
                if (velDegPerSec.z > 0.0f)
                {
                    velDegPerSec.z = 0.0f;
                    velocityZeroed = true;
                }
            }

            return velocityZeroed;
        }

        private static quaternion ComposeYawPitchRoll(float yawDeg, float pitchDeg, float rollDeg)
        {
            quaternion qYaw = quaternion.RotateY(math.radians(yawDeg));
            quaternion qPitch = quaternion.RotateX(math.radians(pitchDeg));
            quaternion qRoll = quaternion.RotateZ(math.radians(rollDeg));
            return math.normalizesafe(math.mul(qYaw, math.mul(qPitch, qRoll)));
        }
    }
}
