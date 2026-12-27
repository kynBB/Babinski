using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// マウス追従 LookAt IK（目線 -> 頭 -> 首の自然な連動）の解剖学的可動域・応答速度設定（純粋 C#）。
    /// </summary>
    public struct LookAtIkConfig
    {
        // 解剖学的角度リミット [deg]
        public float MaxNeckYawDegrees;
        public float MaxNeckPitchUpDegrees;
        public float MaxNeckPitchDownDegrees;

        public float MaxHeadYawDegrees;
        public float MaxHeadPitchUpDegrees;
        public float MaxHeadPitchDownDegrees;

        public float MaxEyeYawDegrees;
        public float MaxEyePitchUpDegrees;
        public float MaxEyePitchDownDegrees;

        /// <summary>横を向いた際に頭へわずかに加える自然なロール連動係数。</summary>
        public float HeadRollCoupleRatio;

        /// <summary>頭＋首の合算回転に対する首・頭の配分比（首:約 35%、頭:約 65%）。</summary>
        public float NeckShareOfGaze;
        public float HeadShareOfGaze;

        /// <summary>頭＋首の残差を眼球が先行追従する割合 [0, 1]。</summary>
        public float EyeLeadWeight;

        /// <summary>指数応答速度 [1/s]（目線 > 頭 > 首 の順で自然に連動）。</summary>
        public float EyeResponsiveness;
        public float HeadResponsiveness;
        public float NeckResponsiveness;

        /// <summary>物理ソルバ保護用の最大角速度クランプ [deg/s]。</summary>
        public float MaxEyeAngularSpeedDegPerSec;
        public float MaxHeadAngularSpeedDegPerSec;
        public float MaxNeckAngularSpeedDegPerSec;

        public static LookAtIkConfig Default => new LookAtIkConfig
        {
            MaxNeckYawDegrees = 28.0f,
            MaxNeckPitchUpDegrees = 18.0f,
            MaxNeckPitchDownDegrees = 20.0f,

            MaxHeadYawDegrees = 46.0f,
            MaxHeadPitchUpDegrees = 28.0f,
            MaxHeadPitchDownDegrees = 32.0f,

            MaxEyeYawDegrees = 26.0f,
            MaxEyePitchUpDegrees = 16.0f,
            MaxEyePitchDownDegrees = 18.0f,

            HeadRollCoupleRatio = 0.08f,
            NeckShareOfGaze = 0.35f,
            HeadShareOfGaze = 0.65f,
            EyeLeadWeight = 0.95f,

            EyeResponsiveness = 26.0f,
            HeadResponsiveness = 11.0f,
            NeckResponsiveness = 7.5f,

            MaxEyeAngularSpeedDegPerSec = 900.0f,
            MaxHeadAngularSpeedDegPerSec = 420.0f,
            MaxNeckAngularSpeedDegPerSec = 260.0f
        };

        public LookAtIkConfig Sanitized()
        {
            LookAtIkConfig c = this;
            c.MaxNeckYawDegrees = math.clamp(c.MaxNeckYawDegrees, 0.0f, 60.0f);
            c.MaxNeckPitchUpDegrees = math.clamp(c.MaxNeckPitchUpDegrees, 0.0f, 45.0f);
            c.MaxNeckPitchDownDegrees = math.clamp(c.MaxNeckPitchDownDegrees, 0.0f, 45.0f);

            c.MaxHeadYawDegrees = math.clamp(c.MaxHeadYawDegrees, 0.0f, 75.0f);
            c.MaxHeadPitchUpDegrees = math.clamp(c.MaxHeadPitchUpDegrees, 0.0f, 55.0f);
            c.MaxHeadPitchDownDegrees = math.clamp(c.MaxHeadPitchDownDegrees, 0.0f, 55.0f);

            c.MaxEyeYawDegrees = math.clamp(c.MaxEyeYawDegrees, 0.0f, 40.0f);
            c.MaxEyePitchUpDegrees = math.clamp(c.MaxEyePitchUpDegrees, 0.0f, 30.0f);
            c.MaxEyePitchDownDegrees = math.clamp(c.MaxEyePitchDownDegrees, 0.0f, 30.0f);

            c.HeadRollCoupleRatio = math.clamp(c.HeadRollCoupleRatio, -0.25f, 0.25f);
            c.NeckShareOfGaze = math.clamp(c.NeckShareOfGaze, 0.0f, 1.0f);
            c.HeadShareOfGaze = math.clamp(c.HeadShareOfGaze, 0.0f, 1.0f);
            if (c.NeckShareOfGaze + c.HeadShareOfGaze <= 1e-4f)
            {
                c.NeckShareOfGaze = Default.NeckShareOfGaze;
                c.HeadShareOfGaze = Default.HeadShareOfGaze;
            }

            c.EyeLeadWeight = math.clamp(c.EyeLeadWeight, 0.0f, 1.0f);

            c.EyeResponsiveness = math.clamp(c.EyeResponsiveness, 1.0f, 80.0f);
            c.HeadResponsiveness = math.clamp(c.HeadResponsiveness, 1.0f, 50.0f);
            c.NeckResponsiveness = math.clamp(c.NeckResponsiveness, 1.0f, 40.0f);

            c.MaxEyeAngularSpeedDegPerSec = math.clamp(c.MaxEyeAngularSpeedDegPerSec, 30.0f, 2400.0f);
            c.MaxHeadAngularSpeedDegPerSec = math.clamp(c.MaxHeadAngularSpeedDegPerSec, 30.0f, 1200.0f);
            c.MaxNeckAngularSpeedDegPerSec = math.clamp(c.MaxNeckAngularSpeedDegPerSec, 20.0f, 800.0f);
            return c;
        }
    }

    /// <summary>
    /// LookAt IK の連続角度状態（Zero-GC 値型）。
    /// </summary>
    public struct LookAtIkState
    {
        public float NeckYawDeg;
        public float NeckPitchDeg;
        public float HeadYawDeg;
        public float HeadPitchDeg;
        public float EyeYawDeg;
        public float EyePitchDeg;

        /// <summary>背後死角（|rawYaw| > maxCombinedYaw）での保持側符号（-1 / 0 / +1）。</summary>
        public float LastRearHoldSign;

        public static LookAtIkState Zero => default;
    }

    /// <summary>
    /// 1 フレーム分の LookAt IK 出力（首・頭・左右眼球への加算ローカル回転クォータニオン）。
    /// </summary>
    public struct LookAtIkOutput
    {
        public quaternion NeckLocalDelta;
        public quaternion HeadLocalDelta;
        public quaternion LeftEyeLocalDelta;
        public quaternion RightEyeLocalDelta;

        public float NeckYawDeg;
        public float NeckPitchDeg;
        public float HeadYawDeg;
        public float HeadPitchDeg;
        public float EyeYawDeg;
        public float EyePitchDeg;
    }

    /// <summary>
    /// 目線 -> 頭 -> 首 の階層的な自然連動を計算する純粋 C# LookAt IK ソルバ（UnityEngine 非依存 / Zero-GC）。
    /// 座標規約: 上半身ローカル空間で +Z 前方、+Y 上方、+X 右方。
    /// Yaw: +が右向き（+Y軸回り）、Pitch: +が下向き（+X軸回り、Unity 左手系規約）。
    /// </summary>
    public static class LookAtIkSolver
    {
        /// <summary>
        /// 上半身ローカル空間の視線目標方向 targetDirBodyLocal に向かって、
        /// 眼球（高速先行）-> 頭（中速追従）-> 首（低速追従）を更新する。
        /// </summary>
        public static LookAtIkOutput Step(
            ref LookAtIkState state,
            float3 targetDirBodyLocal,
            float deltaTime,
            in LookAtIkConfig rawConfig,
            float activeWeight = 1.0f)
        {
            LookAtIkConfig cfg = rawConfig.Sanitized();
            float dt = math.clamp(deltaTime, 0.0f, 0.1f);
            float w = math.saturate(activeWeight);

            float desiredTotalYawDeg = 0.0f;
            float desiredTotalPitchDeg = 0.0f;

            if (w > 1e-4f && math.all(math.isfinite(targetDirBodyLocal)) && math.lengthsq(targetDirBodyLocal) > 1e-8f)
            {
                float3 dir = math.normalize(targetDirBodyLocal);
                float horizLen = math.max(1e-5f, math.sqrt(dir.x * dir.x + dir.z * dir.z));

                float rawYawDeg = math.degrees(math.atan2(dir.x, dir.z));
                float rawPitchDeg = math.degrees(math.atan2(-dir.y, horizLen));

                float maxCombinedYaw = cfg.MaxNeckYawDegrees + cfg.MaxHeadYawDegrees + cfg.MaxEyeYawDegrees;
                float maxCombinedPitchUp = cfg.MaxNeckPitchUpDegrees + cfg.MaxHeadPitchUpDegrees + cfg.MaxEyePitchUpDegrees;
                float maxCombinedPitchDown = cfg.MaxNeckPitchDownDegrees + cfg.MaxHeadPitchDownDegrees + cfg.MaxEyePitchDownDegrees;

                // 有効視界内（|rawYaw| <= maxCombinedYaw）は反対側の有効角へ必ず到達できるよう直接採用する。
                // 背後死角（|rawYaw| > maxCombinedYaw）のみ直前の保持側符号（LastRearHoldSign）で片側リミットに連続保持し、
                // 真後ろ ±180° 境界をまたいでもフリップしないようにする。
                float targetYawDeg;
                if (math.abs(rawYawDeg) <= maxCombinedYaw)
                {
                    targetYawDeg = rawYawDeg;
                    if (math.abs(rawYawDeg) > 1.0f)
                    {
                        state.LastRearHoldSign = math.sign(rawYawDeg);
                    }
                }
                else
                {
                    float currentTotalYawDeg = state.NeckYawDeg + state.HeadYawDeg + state.EyeYawDeg;
                    float holdSign;
                    if (math.abs(state.LastRearHoldSign) > 0.5f)
                    {
                        holdSign = state.LastRearHoldSign;
                    }
                    else if (math.abs(currentTotalYawDeg) > 1.0f)
                    {
                        holdSign = math.sign(currentTotalYawDeg);
                    }
                    else
                    {
                        holdSign = rawYawDeg >= 0.0f ? 1.0f : -1.0f;
                    }

                    state.LastRearHoldSign = holdSign;
                    targetYawDeg = holdSign * maxCombinedYaw;
                }

                desiredTotalYawDeg = targetYawDeg * w;
                desiredTotalPitchDeg = math.clamp(rawPitchDeg, -maxCombinedPitchUp, maxCombinedPitchDown) * w;
            }
            else if (math.abs(state.NeckYawDeg + state.HeadYawDeg + state.EyeYawDeg) < 1.0f)
            {
                state.LastRearHoldSign = 0.0f;
            }

            // 1. 首と頭の目標配分（解剖学的上限でクランプ）
            float shareSum = math.max(1e-4f, cfg.NeckShareOfGaze + cfg.HeadShareOfGaze);
            float neckRatio = cfg.NeckShareOfGaze / shareSum;

            float maxHeadNeckYaw = cfg.MaxNeckYawDegrees + cfg.MaxHeadYawDegrees;
            float maxHeadNeckPitchUp = cfg.MaxNeckPitchUpDegrees + cfg.MaxHeadPitchUpDegrees;
            float maxHeadNeckPitchDown = cfg.MaxNeckPitchDownDegrees + cfg.MaxHeadPitchDownDegrees;

            float clampedHeadNeckYaw = math.clamp(desiredTotalYawDeg, -maxHeadNeckYaw, maxHeadNeckYaw);
            float clampedHeadNeckPitch = math.clamp(desiredTotalPitchDeg, -maxHeadNeckPitchUp, maxHeadNeckPitchDown);

            float targetNeckYaw = math.clamp(clampedHeadNeckYaw * neckRatio, -cfg.MaxNeckYawDegrees, cfg.MaxNeckYawDegrees);
            float targetNeckPitch = math.clamp(clampedHeadNeckPitch * neckRatio, -cfg.MaxNeckPitchUpDegrees, cfg.MaxNeckPitchDownDegrees);

            // 首がリミットに達した残余角は頭が引き受ける
            float targetHeadYaw = math.clamp(clampedHeadNeckYaw - targetNeckYaw, -cfg.MaxHeadYawDegrees, cfg.MaxHeadYawDegrees);
            float targetHeadPitch = math.clamp(clampedHeadNeckPitch - targetNeckPitch, -cfg.MaxHeadPitchUpDegrees, cfg.MaxHeadPitchDownDegrees);

            // 頭がリミットに達した残余角は首へ再配分し、合計可動域（MaxNeck + MaxHead）へ確実に到達させる
            targetNeckYaw = math.clamp(clampedHeadNeckYaw - targetHeadYaw, -cfg.MaxNeckYawDegrees, cfg.MaxNeckYawDegrees);
            targetNeckPitch = math.clamp(clampedHeadNeckPitch - targetHeadPitch, -cfg.MaxNeckPitchUpDegrees, cfg.MaxNeckPitchDownDegrees);

            // 首 -> 頭 をそれぞれの時定数＋角速度上限で更新
            state.NeckYawDeg = StepAngle(state.NeckYawDeg, targetNeckYaw, cfg.NeckResponsiveness, cfg.MaxNeckAngularSpeedDegPerSec, dt);
            state.NeckPitchDeg = StepAngle(state.NeckPitchDeg, targetNeckPitch, cfg.NeckResponsiveness, cfg.MaxNeckAngularSpeedDegPerSec, dt);

            state.HeadYawDeg = StepAngle(state.HeadYawDeg, targetHeadYaw, cfg.HeadResponsiveness, cfg.MaxHeadAngularSpeedDegPerSec, dt);
            state.HeadPitchDeg = StepAngle(state.HeadPitchDeg, targetHeadPitch, cfg.HeadResponsiveness, cfg.MaxHeadAngularSpeedDegPerSec, dt);

            // 2. 眼球は「現在の頭＋首の向き」から目標方向までの残差を高速に先行追従する（目線 -> 頭 -> 首 の自然な時間差）
            float residualYaw = (desiredTotalYawDeg - (state.NeckYawDeg + state.HeadYawDeg)) * cfg.EyeLeadWeight;
            float residualPitch = (desiredTotalPitchDeg - (state.NeckPitchDeg + state.HeadPitchDeg)) * cfg.EyeLeadWeight;

            float targetEyeYaw = math.clamp(residualYaw, -cfg.MaxEyeYawDegrees, cfg.MaxEyeYawDegrees);
            float targetEyePitch = math.clamp(residualPitch, -cfg.MaxEyePitchUpDegrees, cfg.MaxEyePitchDownDegrees);

            state.EyeYawDeg = StepAngle(state.EyeYawDeg, targetEyeYaw, cfg.EyeResponsiveness, cfg.MaxEyeAngularSpeedDegPerSec, dt);
            state.EyePitchDeg = StepAngle(state.EyePitchDeg, targetEyePitch, cfg.EyeResponsiveness, cfg.MaxEyeAngularSpeedDegPerSec, dt);

            // 3. クォータニオン構築（Unity 左手系: Y=Yaw, X=Pitch, Z=Roll）
            quaternion neckDelta = ComposeYawPitchRoll(state.NeckYawDeg, state.NeckPitchDeg, 0.0f);
            float headRollDeg = -state.HeadYawDeg * cfg.HeadRollCoupleRatio;
            quaternion headDelta = ComposeYawPitchRoll(state.HeadYawDeg, state.HeadPitchDeg, headRollDeg);
            quaternion eyeDelta = ComposeYawPitchRoll(state.EyeYawDeg, state.EyePitchDeg, 0.0f);

            return new LookAtIkOutput
            {
                NeckLocalDelta = neckDelta,
                HeadLocalDelta = headDelta,
                LeftEyeLocalDelta = eyeDelta,
                RightEyeLocalDelta = eyeDelta,
                NeckYawDeg = state.NeckYawDeg,
                NeckPitchDeg = state.NeckPitchDeg,
                HeadYawDeg = state.HeadYawDeg,
                HeadPitchDeg = state.HeadPitchDeg,
                EyeYawDeg = state.EyeYawDeg,
                EyePitchDeg = state.EyePitchDeg
            };
        }

        private static float StepAngle(float currentDeg, float targetDeg, float responsiveness, float maxDegPerSec, float dt)
        {
            if (dt <= 1e-6f)
            {
                return currentDeg;
            }

            float alpha = 1.0f - math.exp(-responsiveness * dt);
            float step = (targetDeg - currentDeg) * alpha;
            float maxStep = maxDegPerSec * dt;
            return currentDeg + math.clamp(step, -maxStep, maxStep);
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
