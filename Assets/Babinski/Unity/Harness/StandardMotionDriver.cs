using Babinski.Physics.Character;
using Babinski.Physics.Collision;
using Babinski.Physics.Data;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Harness
{
    /// <summary>
    /// モデル無しダミー頭＋ダミー上半身 SDF 上で実行する標準テスト動作プリセット。
    /// </summary>
    public enum MotionPreset
    {
        Idle = 0,
        SuddenTurn90 = 1,
        Nodding = 2,
        FigureEightJogging = 3,
        JumpLanding = 4,
        ShoulderTiltTest = 5
    }

    /// <summary>
    /// あるシミュレーション時刻におけるダミー上半身ルート・頭部ローカル回転・結び目（TieFrame）の姿勢スナップショット。
    /// </summary>
    public struct MotionFrameSample
    {
        public float3 BodyRootPosition;
        public quaternion BodyRootRotation;
        public quaternion HeadLocalRotation;
        public TieFrame TieFrame;
    }

    /// <summary>
    /// モデル無しダミー頭＋ダミー上半身 SDF 用の決定論的標準テスト動作ドライバ。
    /// PonytailSimulationRunner の LateUpdate から同期評価されることで 1 フレーム遅延ゼロを保証する。
    /// </summary>
    public sealed class StandardMotionDriver : MonoBehaviour
    {
        // BodySdfEvaluator.CreateDummyUpperBodyRigPair の頭部定義と厳密一致させる（SI 単位系 [m]）
        private static readonly float3 BaseChestPosition = new float3(0.0f, 1.30f, 0.0f);
        private static readonly float3 LocalHeadCenter = new float3(0.0f, 0.25f, 0.01f);
        private static readonly float3 LocalHeadRadii = new float3(0.085f, 0.105f, 0.095f);
        private const float TieSurfaceMarginMeters = 0.008f;

        public const float MaxSmoothMinK = 0.06f;
        public const float DefaultJogFrequencyHz = 2.6f;
        public const float MinJogFrequencyHz = 0.5f;
        public const float MaxJogFrequencyHz = 4.0f;
        public const float DefaultJogHalfAmplitudeMeters = 0.04f;
        public const float MinJogHalfAmplitudeMeters = 0.0f;
        public const float MaxJogHalfAmplitudeMeters = 0.08f;

        [Header("Motion Preset")]
        [SerializeField] private MotionPreset _preset = MotionPreset.Idle;

        [Header("Tie Placement (High / Low Ponytail)")]
        [Range(-25.0f, 50.0f)]
        [SerializeField] private float _tieElevationDegrees = 22.0f;

        [Header("Smooth-Min SDF")]
        [Range(0.0f, MaxSmoothMinK)]
        [SerializeField] private float _smoothMinK = 0.03f;

        [Header("Figure-Eight Jogging Parameters")]
        [Range(MinJogFrequencyHz, MaxJogFrequencyHz)]
        [SerializeField] private float _jogFrequencyHz = DefaultJogFrequencyHz;
        [Range(MinJogHalfAmplitudeMeters, MaxJogHalfAmplitudeMeters)]
        [SerializeField] private float _jogHalfAmplitudeMeters = DefaultJogHalfAmplitudeMeters;

        public MotionPreset Preset
        {
            get => _preset;
            set => _preset = value;
        }

        public float TieElevationDegrees
        {
            get => _tieElevationDegrees;
            set => _tieElevationDegrees = math.clamp(value, -25.0f, 50.0f);
        }

        public float SmoothMinK
        {
            get => _smoothMinK;
            set => _smoothMinK = math.clamp(value, 0.0f, MaxSmoothMinK);
        }

        public float JogFrequencyHz
        {
            get => _jogFrequencyHz;
            set => _jogFrequencyHz = SanitizeJogFrequency(value);
        }

        public float JogHalfAmplitudeMeters
        {
            get => _jogHalfAmplitudeMeters;
            set => _jogHalfAmplitudeMeters = SanitizeJogHalfAmplitude(value);
        }

        private void OnValidate()
        {
            _tieElevationDegrees = math.clamp(_tieElevationDegrees, -25.0f, 50.0f);
            _smoothMinK = math.clamp(_smoothMinK, 0.0f, MaxSmoothMinK);
            _jogFrequencyHz = SanitizeJogFrequency(_jogFrequencyHz);
            _jogHalfAmplitudeMeters = SanitizeJogHalfAmplitude(_jogHalfAmplitudeMeters);
        }

        /// <summary>
        /// 指定したシミュレーション時刻 simTime [s] におけるダミー上半身と TieFrame 姿勢を決定論的に評価する。
        /// </summary>
        public MotionFrameSample EvaluatePose(float simTime)
        {
            return EvaluatePose(_preset, simTime, _tieElevationDegrees, _jogFrequencyHz, _jogHalfAmplitudeMeters);
        }

        /// <summary>
        /// Stage 2「頭を直接ドラッグして振る」モード用のダミー上半身＋TieFrame 姿勢を評価する。
        /// </summary>
        public MotionFrameSample EvaluatePoseWithHeadDrag(in HeadDragOutput headDrag)
        {
            float3 bodyPos = BaseChestPosition + headDrag.RootPositionOffset;
            quaternion bodyRot = math.normalizesafe(headDrag.HumanoidDelta.ChestRotationDelta);
            quaternion headLocalRot = math.normalizesafe(
                math.mul(headDrag.HumanoidDelta.NeckRotationDelta, headDrag.HumanoidDelta.HeadRotationDelta));

            float elevRad = math.radians(math.clamp(_tieElevationDegrees, -25.0f, 50.0f));
            float3 localTieDir = math.normalize(new float3(0.0f, math.sin(elevRad), -math.cos(elevRad)));
            float surfaceDist = 1.0f / math.length(localTieDir / LocalHeadRadii);
            float3 offsetFromHeadCenter = localTieDir * (surfaceDist + TieSurfaceMarginMeters);

            float3 localTiePos = LocalHeadCenter + math.mul(headLocalRot, offsetFromHeadCenter);
            quaternion localTieRot = math.mul(
                headLocalRot,
                quaternion.LookRotationSafe(localTieDir, new float3(0.0f, 1.0f, 0.0f)));

            float3 worldTiePos = bodyPos + math.mul(bodyRot, localTiePos);
            quaternion worldTieRot = math.normalizesafe(math.mul(bodyRot, localTieRot));

            return new MotionFrameSample
            {
                BodyRootPosition = bodyPos,
                BodyRootRotation = bodyRot,
                HeadLocalRotation = headLocalRot,
                TieFrame = new TieFrame(worldTiePos, worldTieRot)
            };
        }

        /// <summary>
        /// 前フレームと現フレームの姿勢スナップショットから Smooth-Min ダミー上半身 SDF ペアを構築する。
        /// 頭部プリミティブ（index 0）へ HeadLocalRotation を反映し、うなずき等で TieFrame と頭部 SDF が乖離しないようにする。
        /// </summary>
        public BodySdfRigPair BuildBodySdfRigPair(in MotionFrameSample prev, in MotionFrameSample curr)
        {
            return BuildUpperBodySdfRigPair(prev, curr, math.clamp(_smoothMinK, 0.0f, MaxSmoothMinK));
        }

        /// <summary>
        /// 上半身 SDF リグペアを生成し、頭部プリミティブ（index 0）の姿勢へ頭部ローカル回転を一致させる。
        /// </summary>
        public static BodySdfRigPair BuildUpperBodySdfRigPair(
            in MotionFrameSample prev,
            in MotionFrameSample curr,
            float smoothMinK = 0.03f)
        {
            BodySdfRigPair rig = BodySdfEvaluator.CreateDummyUpperBodyRigPair(
                prev.BodyRootPosition,
                prev.BodyRootRotation,
                curr.BodyRootPosition,
                curr.BodyRootRotation,
                math.clamp(smoothMinK, 0.0f, MaxSmoothMinK));

            if (rig.PrimitiveCount > 0)
            {
                BodySdfPrimitivePair headPrim = rig.GetPrimitive(0);
                quaternion prevBodyRot = NormalizeOrIdentity(prev.BodyRootRotation);
                quaternion currBodyRot = NormalizeOrIdentity(curr.BodyRootRotation);
                quaternion prevHeadLocal = NormalizeOrIdentity(prev.HeadLocalRotation);
                quaternion currHeadLocal = NormalizeOrIdentity(curr.HeadLocalRotation);

                headPrim.Prev.Rotation = math.normalizesafe(math.mul(prevBodyRot, prevHeadLocal));
                headPrim.Curr.Rotation = math.normalizesafe(math.mul(currBodyRot, currHeadLocal));
                rig.SetPrimitive(0, headPrim);
            }

            return rig;
        }

        /// <summary>
        /// テストや外部ハーネスからも直接呼べる純粋評価関数（SI 単位系）。
        /// </summary>
        public static MotionFrameSample EvaluatePose(
            MotionPreset preset,
            float simTime,
            float tieElevationDegrees = 22.0f,
            float jogFrequencyHz = DefaultJogFrequencyHz,
            float jogHalfAmplitudeMeters = DefaultJogHalfAmplitudeMeters)
        {
            float t = math.max(0.0f, simTime);
            float safeJogFreq = SanitizeJogFrequency(jogFrequencyHz);
            float safeJogAmp = SanitizeJogHalfAmplitude(jogHalfAmplitudeMeters);
            float3 bodyPos = BaseChestPosition;
            quaternion bodyRot = quaternion.identity;
            quaternion headLocalRot = quaternion.identity;

            switch (preset)
            {
                case MotionPreset.Idle:
                    break;

                case MotionPreset.SuddenTurn90:
                {
                    // サイクル 2.6s: 0.3s 静止 -> 0.2s で 90° 急振り返り -> 1.1s 急停止ホールド -> 0.6s 復帰 -> 0.4s 静止
                    float cycle = t % 2.6f;
                    float yawDeg;
                    if (cycle < 0.3f)
                    {
                        yawDeg = 0.0f;
                    }
                    else if (cycle < 0.5f)
                    {
                        float u = (cycle - 0.3f) / 0.2f;
                        yawDeg = 90.0f * u;
                    }
                    else if (cycle < 1.6f)
                    {
                        yawDeg = 90.0f;
                    }
                    else if (cycle < 2.2f)
                    {
                        float u = (cycle - 1.6f) / 0.6f;
                        float smooth = u * u * (3.0f - 2.0f * u);
                        yawDeg = 90.0f * (1.0f - smooth);
                    }
                    else
                    {
                        yawDeg = 0.0f;
                    }

                    bodyRot = quaternion.RotateY(math.radians(yawDeg));
                    break;
                }

                case MotionPreset.Nodding:
                {
                    // 首ピッチのうなずき（1.35 Hz, ±22°）
                    float pitchDeg = 22.0f * math.sin(2.0f * math.PI * 1.35f * t);
                    headLocalRot = quaternion.RotateX(math.radians(pitchDeg));
                    break;
                }

                case MotionPreset.FigureEightJogging:
                {
                    // 純粋な上下正弦振動のみ（横強制入力ゼロ、既定 2.6 Hz・片振幅 4 cm）
                    float dy = safeJogAmp * math.sin(2.0f * math.PI * safeJogFreq * t);
                    bodyPos = BaseChestPosition + new float3(0.0f, dy, 0.0f);
                    break;
                }

                case MotionPreset.JumpLanding:
                {
                    // サイクル 1.8s: 0.2s 沈み込み -> 0.52s 放物線滞空(+0.32m) -> 0.16s 着地衝撃(-0.06m) -> 回復
                    float cycle = t % 1.8f;
                    float dy = 0.0f;
                    if (cycle < 0.20f)
                    {
                        float u = cycle / 0.20f;
                        dy = -0.05f * math.sin(math.PI * u);
                    }
                    else if (cycle < 0.72f)
                    {
                        float u = (cycle - 0.20f) / 0.52f;
                        dy = 0.32f * 4.0f * u * (1.0f - u);
                    }
                    else if (cycle < 0.88f)
                    {
                        float u = (cycle - 0.72f) / 0.16f;
                        dy = -0.06f * math.sin(math.PI * u);
                    }
                    else if (cycle < 1.15f)
                    {
                        float u = (cycle - 0.88f) / 0.27f;
                        dy = 0.015f * math.sin(math.PI * u) * (1.0f - u);
                    }

                    bodyPos = BaseChestPosition + new float3(0.0f, dy, 0.0f);
                    break;
                }

                case MotionPreset.ShoulderTiltTest:
                {
                    // 首を右へ 55° 向けたまま、上半身ロールを 8°（肩乗っかり静止）<-> 42°（滑り落ち）で往復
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

                    bodyRot = quaternion.RotateZ(math.radians(-rollDeg));
                    headLocalRot = quaternion.RotateY(math.radians(55.0f));
                    break;
                }
            }

            // 後頭部（-Z 側）表面上の結び目位置と法線姿勢を算出
            float elevRad = math.radians(math.clamp(tieElevationDegrees, -25.0f, 50.0f));
            float3 localTieDir = math.normalize(new float3(0.0f, math.sin(elevRad), -math.cos(elevRad)));
            float surfaceDist = 1.0f / math.length(localTieDir / LocalHeadRadii);
            float3 offsetFromHeadCenter = localTieDir * (surfaceDist + TieSurfaceMarginMeters);

            // 頭部ローカル回転は頭部中心まわりで適用
            float3 localTiePos = LocalHeadCenter + math.mul(headLocalRot, offsetFromHeadCenter);
            quaternion localTieRot = math.mul(
                headLocalRot,
                quaternion.LookRotationSafe(localTieDir, new float3(0.0f, 1.0f, 0.0f)));

            float3 worldTiePos = bodyPos + math.mul(bodyRot, localTiePos);
            quaternion worldTieRot = math.normalizesafe(math.mul(bodyRot, localTieRot));

            return new MotionFrameSample
            {
                BodyRootPosition = bodyPos,
                BodyRootRotation = bodyRot,
                HeadLocalRotation = headLocalRot,
                TieFrame = new TieFrame(worldTiePos, worldTieRot)
            };
        }

        private static float SanitizeJogFrequency(float value)
        {
            return math.isfinite(value)
                ? math.clamp(value, MinJogFrequencyHz, MaxJogFrequencyHz)
                : DefaultJogFrequencyHz;
        }

        private static float SanitizeJogHalfAmplitude(float value)
        {
            return math.isfinite(value)
                ? math.clamp(value, MinJogHalfAmplitudeMeters, MaxJogHalfAmplitudeMeters)
                : DefaultJogHalfAmplitudeMeters;
        }

        private static quaternion NormalizeOrIdentity(quaternion q)
        {
            return math.lengthsq(q.value) > 1.0e-12f ? math.normalizesafe(q) : quaternion.identity;
        }

        public static string GetPresetDisplayName(MotionPreset preset)
        {
            switch (preset)
            {
                case MotionPreset.Idle: return "Idle (静止静定)";
                case MotionPreset.SuddenTurn90: return "90° 急振り返り";
                case MotionPreset.Nodding: return "うなずき";
                case MotionPreset.FigureEightJogging: return "8の字共振ジョギング";
                case MotionPreset.JumpLanding: return "ジャンプ着地";
                case MotionPreset.ShoulderTiltTest: return "肩乗っかり＆滑り落ち";
                default: return preset.ToString();
            }
        }
    }
}
