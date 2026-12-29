using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// 物理コアと Unity 素体リグで共有する標準テスト動作プリセット識別子。
    /// </summary>
    public enum StandardMotionPresetId : byte
    {
        Idle = 0,
        SuddenTurn90 = 1,
        Nodding = 2,
        FigureEightJogging = 3,
        JumpLanding = 4,
        ShoulderTiltTest = 5
    }

    /// <summary>
    /// Humanoid 素体の静止基準姿勢に対する1フレーム分の階層デルタ（SI 単位系）。
    /// </summary>
    public struct HumanoidMotionPoseDelta
    {
        public float3 RootPositionOffset;
        public quaternion RootRotationDelta;
        public quaternion SpineRotationDelta;
        public quaternion ChestRotationDelta;
        public quaternion NeckRotationDelta;
        public quaternion HeadRotationDelta;

        public static HumanoidMotionPoseDelta Identity => new HumanoidMotionPoseDelta
        {
            RootPositionOffset = float3.zero,
            RootRotationDelta = quaternion.identity,
            SpineRotationDelta = quaternion.identity,
            ChestRotationDelta = quaternion.identity,
            NeckRotationDelta = quaternion.identity,
            HeadRotationDelta = quaternion.identity
        };
    }

    /// <summary>
    /// 標準テスト動作（90°急振り返り・うなずき・8の字共振ジョギング・ジャンプ着地・肩乗っかり＆滑り落ち）の
    /// Humanoid リグ向け階層キネマティクス評価器（純粋 C# / SI 単位系 / Zero-GC）。
    /// </summary>
    public static class StandardMotionKinematics
    {
        /// <summary>
        /// 指定プリセット・時刻 simTime [s] における Humanoid 上半身・ルートの運動デルタを決定論的に算出する。
        /// </summary>
        public static HumanoidMotionPoseDelta EvaluateHumanoidDelta(
            StandardMotionPresetId preset,
            float simTime,
            float jogFrequencyHz = 2.6f,
            float jogHalfAmplitudeMeters = 0.04f)
        {
            float t = math.max(0.0f, simTime);
            HumanoidMotionPoseDelta delta = HumanoidMotionPoseDelta.Identity;

            switch (preset)
            {
                case StandardMotionPresetId.Idle:
                    break;

                case StandardMotionPresetId.SuddenTurn90:
                {
                    // サイクル 2.6 s: 0.3s 静止 -> 0.2s で 90° 急振り返り -> 1.1s 急停止ホールド -> 0.6s 復帰 -> 0.4s 静止
                    // 胸(25°) + 首(25°) + 頭(40°) = 頭部合計 90° の自然な人体回旋
                    float cycle = t % 2.6f;
                    float totalYawDeg;
                    if (cycle < 0.3f)
                    {
                        totalYawDeg = 0.0f;
                    }
                    else if (cycle < 0.5f)
                    {
                        float u = (cycle - 0.3f) / 0.2f;
                        totalYawDeg = 90.0f * u;
                    }
                    else if (cycle < 1.6f)
                    {
                        totalYawDeg = 90.0f;
                    }
                    else if (cycle < 2.2f)
                    {
                        float u = (cycle - 1.6f) / 0.6f;
                        float smooth = u * u * (3.0f - 2.0f * u);
                        totalYawDeg = 90.0f * (1.0f - smooth);
                    }
                    else
                    {
                        totalYawDeg = 0.0f;
                    }

                    delta.ChestRotationDelta = quaternion.RotateY(math.radians(totalYawDeg * (25.0f / 90.0f)));
                    delta.NeckRotationDelta = quaternion.RotateY(math.radians(totalYawDeg * (25.0f / 90.0f)));
                    delta.HeadRotationDelta = quaternion.RotateY(math.radians(totalYawDeg * (40.0f / 90.0f)));
                    break;
                }

                case StandardMotionPresetId.Nodding:
                {
                    // 1.35 Hz, 合計 ±22° のうなずき（首 35% + 頭 65%）
                    float totalPitchDeg = 22.0f * math.sin(2.0f * math.PI * 1.35f * t);
                    delta.NeckRotationDelta = quaternion.RotateX(math.radians(totalPitchDeg * 0.35f));
                    delta.HeadRotationDelta = quaternion.RotateX(math.radians(totalPitchDeg * 0.65f));
                    break;
                }

                case StandardMotionPresetId.FigureEightJogging:
                {
                    // 上下ステップ（周波数 f、既定 2.6 Hz・片振幅 0.04 m）と左右体重移動（周波数 f/2、1:2 リサージュ比）を
                    // 組み合わせた8の字ジョギング軌道（NUnit Test 4 の純粋上下加振フィクスチャとは別に素体標準動作として構成）
                    float dy = jogHalfAmplitudeMeters * math.sin(2.0f * math.PI * jogFrequencyHz * t);
                    float dx = (jogHalfAmplitudeMeters * 0.35f) * math.sin(math.PI * jogFrequencyHz * t);
                    delta.RootPositionOffset = new float3(dx, dy, 0.0f);
                    break;
                }

                case StandardMotionPresetId.JumpLanding:
                {
                    // サイクル 1.8 s: 0.2s 沈み込み -> 0.52s 放物線滞空(+0.32m) -> 0.16s 着地衝撃(-0.06m) -> 回復
                    float cycle = t % 1.8f;
                    float dy = 0.0f;
                    float spinePitchDeg = 0.0f;

                    if (cycle < 0.20f)
                    {
                        float u = cycle / 0.20f;
                        float s = math.sin(math.PI * u);
                        dy = -0.05f * s;
                        spinePitchDeg = 6.0f * s;
                    }
                    else if (cycle < 0.72f)
                    {
                        float u = (cycle - 0.20f) / 0.52f;
                        dy = 0.32f * 4.0f * u * (1.0f - u);
                        spinePitchDeg = -3.0f * math.sin(math.PI * u);
                    }
                    else if (cycle < 0.88f)
                    {
                        float u = (cycle - 0.72f) / 0.16f;
                        float s = math.sin(math.PI * u);
                        dy = -0.06f * s;
                        spinePitchDeg = 9.0f * s;
                    }
                    else if (cycle < 1.15f)
                    {
                        float u = (cycle - 0.88f) / 0.27f;
                        float s = math.sin(math.PI * u) * (1.0f - u);
                        dy = 0.015f * s;
                        spinePitchDeg = 2.0f * s;
                    }

                    delta.RootPositionOffset = new float3(0.0f, dy, 0.0f);
                    delta.SpineRotationDelta = quaternion.RotateX(math.radians(spinePitchDeg));
                    break;
                }

                case StandardMotionPresetId.ShoulderTiltTest:
                {
                    // 首＋頭を右へ 55° 向けつつ体幹を 25° 軽く前傾させてポニーテールを肩・上背部 Smooth-Min SDF 上へ自然に乗せ、
                    // 体幹ロールを 8°（肩乗っかり静止）<-> 42°（滑り落ち）で往復する
                    const float forwardLeanDeg = 25.0f;
                    float cycle = t % 5.0f;
                    float rollDeg;
                    if (cycle < 1.8f)
                    {
                        rollDeg = 8.0f;
                    }
                    else if (cycle < 2.6f)
                    {
                        float u = (cycle - 1.8f) / 0.8f;
                        float smooth = u * u * (3.0f - 2.0f * u);
                        rollDeg = math.lerp(8.0f, 42.0f, smooth);
                    }
                    else if (cycle < 4.2f)
                    {
                        rollDeg = 42.0f;
                    }
                    else
                    {
                        float u = (cycle - 4.2f) / 0.8f;
                        float smooth = u * u * (3.0f - 2.0f * u);
                        rollDeg = math.lerp(42.0f, 8.0f, smooth);
                    }

                    delta.SpineRotationDelta = math.normalizesafe(math.mul(
                        quaternion.RotateZ(math.radians(-rollDeg * 0.45f)),
                        quaternion.RotateX(math.radians(forwardLeanDeg * 0.45f))));
                    delta.ChestRotationDelta = math.normalizesafe(math.mul(
                        quaternion.RotateZ(math.radians(-rollDeg * 0.55f)),
                        quaternion.RotateX(math.radians(forwardLeanDeg * 0.55f))));
                    delta.NeckRotationDelta = quaternion.RotateY(math.radians(22.0f));
                    delta.HeadRotationDelta = quaternion.RotateY(math.radians(33.0f));
                    break;
                }
            }

            return delta;
        }

        /// <summary>
        /// NUnit 検証用: 静止基準 HumanoidBonePoseSnapshot へ階層回転・並進デルタを順運動学適用する。
        /// </summary>
        public static HumanoidBonePoseSnapshot ApplyDeltaToPose(
            in HumanoidBonePoseSnapshot rest,
            in HumanoidMotionPoseDelta delta)
        {
            quaternion rootRot = math.normalizesafe(math.mul(rest.RootRotation, delta.RootRotationDelta));
            float3 rootPos = rest.RootPosition + delta.RootPositionOffset;

            float3 hipsOffset = math.mul(math.conjugate(rest.RootRotation), rest.HipsPosition - rest.RootPosition);
            float3 hipsPos = rootPos + math.mul(rootRot, hipsOffset);
            quaternion hipsRot = math.normalizesafe(math.mul(rootRot, math.mul(math.conjugate(rest.RootRotation), rest.HipsRotation)));

            float3 spineOffset = math.mul(math.conjugate(rest.HipsRotation), rest.SpinePosition - rest.HipsPosition);
            float3 spinePos = hipsPos + math.mul(hipsRot, spineOffset);
            quaternion spineBaseRot = math.normalizesafe(math.mul(hipsRot, math.mul(math.conjugate(rest.HipsRotation), rest.SpineRotation)));
            quaternion spineRot = math.normalizesafe(math.mul(spineBaseRot, delta.SpineRotationDelta));

            float3 chestOffset = math.mul(math.conjugate(rest.SpineRotation), rest.ChestPosition - rest.SpinePosition);
            float3 chestPos = spinePos + math.mul(spineRot, chestOffset);
            quaternion chestBaseRot = math.normalizesafe(math.mul(spineRot, math.mul(math.conjugate(rest.SpineRotation), rest.ChestRotation)));
            quaternion chestRot = math.normalizesafe(math.mul(chestBaseRot, delta.ChestRotationDelta));

            float3 upperChestPos = chestPos;
            quaternion upperChestRot = chestRot;
            if (rest.HasUpperChest)
            {
                float3 ucOffset = math.mul(math.conjugate(rest.ChestRotation), rest.UpperChestPosition - rest.ChestPosition);
                upperChestPos = chestPos + math.mul(chestRot, ucOffset);
                upperChestRot = math.normalizesafe(math.mul(chestRot, math.mul(math.conjugate(rest.ChestRotation), rest.UpperChestRotation)));
            }

            quaternion torsoRefRestRot = rest.HasUpperChest ? rest.UpperChestRotation : rest.ChestRotation;
            float3 torsoRefRestPos = rest.HasUpperChest ? rest.UpperChestPosition : rest.ChestPosition;
            quaternion torsoRefRot = rest.HasUpperChest ? upperChestRot : chestRot;
            float3 torsoRefPos = rest.HasUpperChest ? upperChestPos : chestPos;

            float3 neckOffset = math.mul(math.conjugate(torsoRefRestRot), rest.NeckPosition - torsoRefRestPos);
            float3 neckPos = torsoRefPos + math.mul(torsoRefRot, neckOffset);
            quaternion neckBaseRot = math.normalizesafe(math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.NeckRotation)));
            quaternion neckRot = math.normalizesafe(math.mul(neckBaseRot, delta.NeckRotationDelta));

            float3 headOffset = math.mul(math.conjugate(rest.NeckRotation), rest.HeadPosition - rest.NeckPosition);
            float3 headPos = neckPos + math.mul(neckRot, headOffset);
            quaternion headBaseRot = math.normalizesafe(math.mul(neckRot, math.mul(math.conjugate(rest.NeckRotation), rest.HeadRotation)));
            quaternion headRot = math.normalizesafe(math.mul(headBaseRot, delta.HeadRotationDelta));

            float3 lShoulderPos = rest.HasShoulders
                ? torsoRefPos + math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.LeftShoulderPosition - torsoRefRestPos))
                : float3.zero;
            float3 rShoulderPos = rest.HasShoulders
                ? torsoRefPos + math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.RightShoulderPosition - torsoRefRestPos))
                : float3.zero;
            quaternion lShoulderRot = rest.HasShoulders
                ? math.normalizesafe(math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.LeftShoulderRotation)))
                : torsoRefRot;
            quaternion rShoulderRot = rest.HasShoulders
                ? math.normalizesafe(math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.RightShoulderRotation)))
                : torsoRefRot;

            float3 lArmPos = torsoRefPos + math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.LeftUpperArmPosition - torsoRefRestPos));
            float3 rArmPos = torsoRefPos + math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.RightUpperArmPosition - torsoRefRestPos));

            quaternion lArmRot = math.normalizesafe(math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.LeftUpperArmRotation)));
            quaternion rArmRot = math.normalizesafe(math.mul(torsoRefRot, math.mul(math.conjugate(torsoRefRestRot), rest.RightUpperArmRotation)));

            float3 lLowerArmPos = rest.HasLowerArms
                ? lArmPos + math.mul(lArmRot, math.mul(math.conjugate(rest.LeftUpperArmRotation), rest.LeftLowerArmPosition - rest.LeftUpperArmPosition))
                : float3.zero;
            float3 rLowerArmPos = rest.HasLowerArms
                ? rArmPos + math.mul(rArmRot, math.mul(math.conjugate(rest.RightUpperArmRotation), rest.RightLowerArmPosition - rest.RightUpperArmPosition))
                : float3.zero;

            return new HumanoidBonePoseSnapshot
            {
                RootPosition = rootPos,
                RootRotation = rootRot,
                HipsPosition = hipsPos,
                HipsRotation = hipsRot,
                SpinePosition = spinePos,
                SpineRotation = spineRot,
                ChestPosition = chestPos,
                ChestRotation = chestRot,
                HasUpperChest = rest.HasUpperChest,
                UpperChestPosition = upperChestPos,
                UpperChestRotation = upperChestRot,
                NeckPosition = neckPos,
                NeckRotation = neckRot,
                HeadPosition = headPos,
                HeadRotation = headRot,
                HasShoulders = rest.HasShoulders,
                LeftShoulderPosition = lShoulderPos,
                LeftShoulderRotation = lShoulderRot,
                RightShoulderPosition = rShoulderPos,
                RightShoulderRotation = rShoulderRot,
                LeftUpperArmPosition = lArmPos,
                LeftUpperArmRotation = lArmRot,
                RightUpperArmPosition = rArmPos,
                RightUpperArmRotation = rArmRot,
                HasLowerArms = rest.HasLowerArms,
                LeftLowerArmPosition = lLowerArmPos,
                RightLowerArmPosition = rLowerArmPos
            };
        }
    }
}
