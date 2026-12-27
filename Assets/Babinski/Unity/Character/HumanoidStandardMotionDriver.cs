using Babinski.Physics.Character;
using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// 標準テスト動作（90°急振り返り・うなずき・8の字共振ジョギング・ジャンプ着地・肩乗っかり＆滑り落ち）を
    /// HS2 Humanoid 素体リグへ適用するドライバ。
    ///
    /// [DefaultExecutionOrder(160)] は Awake/Start で Hs2CharacterRigBinding(150) 完了後・Animator 評価前に
    /// 静止基準姿勢を確定するための順序指定であり、フレーム内の EvaluateAndApplyBeforePhysics() 呼び出し順序は
    /// PonytailSimulationRunner.LateUpdate 側で明示的に制御する（1 フレーム遅延ゼロ保証）。
    /// </summary>
    [DefaultExecutionOrder(160)]
    public sealed class HumanoidStandardMotionDriver : MonoBehaviour
    {
        private const float AdditiveReuseAngleToleranceDeg = 1.0e-3f;

        [Header("References")]
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;
        [Tooltip("任意: ルート並進・回転オフセット専用 Transform。未指定時は記録済み基準ルート姿勢へ直接加算再計算する（毎フレーム累積なし）。")]
        [SerializeField] private Transform _rootOffsetTransform;

        [Header("Motion Preset")]
        [SerializeField] private MotionPreset _preset = MotionPreset.Idle;

        [Header("Figure-Eight Jogging Parameters")]
        [SerializeField] private float _jogFrequencyHz = 2.6f;
        [SerializeField] private float _jogHalfAmplitudeMeters = 0.04f;

        [Header("Pose Application Mode")]
        [Tooltip("ON: Animator 出力姿勢へ毎フレーム加算適用する（Animator 非稼働時は自動で絶対適用へフォールバック）。OFF: 起動時に記録した静止基準姿勢から絶対適用する。")]
        [SerializeField] private bool _additiveOverAnimator = false;

        private bool _hasCapturedRestPose;
        private Transform _rootTransform;
        private Vector3 _restRootLocalPos;
        private Quaternion _restRootLocalRot = Quaternion.identity;
        private Quaternion _restSpineLocalRot = Quaternion.identity;
        private Quaternion _restChestLocalRot = Quaternion.identity;
        private Quaternion _restNeckLocalRot = Quaternion.identity;
        private Quaternion _restHeadLocalRot = Quaternion.identity;

        // M6: additive モードでの同フレーム多重適用・カリング・未駆動ボーンによる回転累積を防止する Zero-GC キャッシュ
        private int _frameBaseCapturedFrame = -1;
        private bool _hasAppliedAdditiveDelta;
        private Quaternion _frameBaseSpineLocalRot = Quaternion.identity;
        private Quaternion _frameBaseChestLocalRot = Quaternion.identity;
        private Quaternion _frameBaseNeckLocalRot = Quaternion.identity;
        private Quaternion _frameBaseHeadLocalRot = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenSpine = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenChest = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenNeck = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenHead = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaSpine = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaChest = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaNeck = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaHead = Quaternion.identity;

        private int _lastAppliedFrame = -1;
        private HumanoidMotionPoseDelta _lastDelta = HumanoidMotionPoseDelta.Identity;

        public Hs2CharacterRigBinding RigBinding => _rigBinding;
        public bool HasBoundRig => _rigBinding != null && _rigBinding.IsBound;

        /// <summary>
        /// 現在の標準テスト動作プリセット。変更時は直前プリセットの残留姿勢を防ぐため自動で ResetToRestPose() を実行する。
        /// </summary>
        public MotionPreset Preset
        {
            get => _preset;
            set
            {
                if (_preset != value)
                {
                    _preset = value;
                    ResetToRestPose();
                }
            }
        }

        public bool IsActiveNonIdlePreset => _preset != MotionPreset.Idle;
        public HumanoidMotionPoseDelta LastDelta => _lastDelta;

        public void Configure(Hs2CharacterRigBinding rigBinding)
        {
            _rigBinding = rigBinding;
            _hasCapturedRestPose = false;
            ClearAdditiveTracking();
            CaptureRestPose();
        }

        /// <summary>
        /// 現在の Humanoid ボーンローカル姿勢を静止基準姿勢として記録する。
        /// </summary>
        public void CaptureRestPose()
        {
            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }

            if (_rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            _rootTransform = _rigBinding.TargetAnimator != null
                ? _rigBinding.TargetAnimator.transform
                : _rigBinding.transform;

            _restRootLocalPos = _rootTransform.localPosition;
            _restRootLocalRot = _rootTransform.localRotation;

            if (_rigBinding.SpineBone != null) _restSpineLocalRot = _rigBinding.SpineBone.localRotation;
            if (_rigBinding.ChestBone != null) _restChestLocalRot = _rigBinding.ChestBone.localRotation;
            if (_rigBinding.NeckBone != null) _restNeckLocalRot = _rigBinding.NeckBone.localRotation;
            if (_rigBinding.HeadBone != null) _restHeadLocalRot = _rigBinding.HeadBone.localRotation;

            ClearAdditiveTracking();
            _hasCapturedRestPose = true;
        }

        /// <summary>
        /// 素体姿勢をリセットする（プリセット切替・リセット時）。
        /// - ルート（または _rootOffsetTransform）は additive の有無にかかわらず常に基準位置・基準回転へ戻す。
        /// - 上半身ボーン（Spine/Chest/Neck/Head）は非 additive 時または Animator 非稼働時は基準姿勢へ戻し、
        ///   additive かつ Animator 稼働時も直前適用のデルタを除去して残留姿勢を防ぐ。
        /// </summary>
        public void ResetToRestPose()
        {
            if (!_hasCapturedRestPose || _rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            if (_rootOffsetTransform != null)
            {
                _rootOffsetTransform.localPosition = Vector3.zero;
                _rootOffsetTransform.localRotation = Quaternion.identity;
            }
            else if (_rootTransform != null)
            {
                _rootTransform.localPosition = _restRootLocalPos;
                _rootTransform.localRotation = _restRootLocalRot;
            }

            if (!_additiveOverAnimator || !HasActiveAnimatorController())
            {
                if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot;
                if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot;
                if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot;
                if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot;
            }
            else if (_hasAppliedAdditiveDelta)
            {
                StripAppliedAdditiveDelta(_rigBinding.SpineBone, _lastAdditiveWrittenSpine, _lastAdditiveDeltaSpine);
                StripAppliedAdditiveDelta(_rigBinding.ChestBone, _lastAdditiveWrittenChest, _lastAdditiveDeltaChest);
                StripAppliedAdditiveDelta(_rigBinding.NeckBone, _lastAdditiveWrittenNeck, _lastAdditiveDeltaNeck);
                StripAppliedAdditiveDelta(_rigBinding.HeadBone, _lastAdditiveWrittenHead, _lastAdditiveDeltaHead);
            }

            ClearAdditiveTracking();
            _lastDelta = HumanoidMotionPoseDelta.Identity;
            _lastAppliedFrame = -1;
        }

        /// <summary>
        /// 物理サブステップ直前（LateUpdate）に呼び出し、指定時刻 simTime [s] の標準テスト動作を素体へ適用する。
        /// 同一フレーム内の二重適用はフレームガードで自動抑止し、forceApply=true 時も回転累積を起こさない。
        /// </summary>
        public void EvaluateAndApplyBeforePhysics(float simTime, bool forceApply = false)
        {
            if (_rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            int frame = Time.frameCount;
            if (!forceApply && _lastAppliedFrame == frame)
            {
                return;
            }

            CaptureRestPoseIfNeeded();

            StandardMotionPresetId presetId = ToPresetId(_preset);
            HumanoidMotionPoseDelta delta = StandardMotionKinematics.EvaluateHumanoidDelta(
                presetId,
                simTime,
                _jogFrequencyHz,
                _jogHalfAmplitudeMeters);

            ApplyDeltaToBones(delta, frame);
            _lastDelta = delta;
            _lastAppliedFrame = frame;
        }

        private void Awake()
        {
            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }

            // Animator / LookAt IK の初回評価前に静止基準姿勢を明示取得する
            CaptureRestPoseIfNeeded();
        }

        private void Start()
        {
            CaptureRestPoseIfNeeded();
        }

        private bool HasActiveAnimatorController()
        {
            return _rigBinding != null &&
                   _rigBinding.TargetAnimator != null &&
                   _rigBinding.TargetAnimator.isActiveAndEnabled &&
                   _rigBinding.TargetAnimator.runtimeAnimatorController != null;
        }

        private void CaptureRestPoseIfNeeded()
        {
            if (!_hasCapturedRestPose)
            {
                CaptureRestPose();
            }
        }

        private void ClearAdditiveTracking()
        {
            _frameBaseCapturedFrame = -1;
            _hasAppliedAdditiveDelta = false;
            _lastAdditiveDeltaSpine = Quaternion.identity;
            _lastAdditiveDeltaChest = Quaternion.identity;
            _lastAdditiveDeltaNeck = Quaternion.identity;
            _lastAdditiveDeltaHead = Quaternion.identity;
        }

        private void ApplyDeltaToBones(in HumanoidMotionPoseDelta delta, int currentFrame)
        {
            Vector3 rootOffset = new Vector3(delta.RootPositionOffset.x, delta.RootPositionOffset.y, delta.RootPositionOffset.z);
            Quaternion rootDelta = ToUnityQuat(delta.RootRotationDelta);
            Quaternion spineDelta = ToUnityQuat(delta.SpineRotationDelta);
            Quaternion chestDelta = ToUnityQuat(delta.ChestRotationDelta);
            Quaternion neckDelta = ToUnityQuat(delta.NeckRotationDelta);
            Quaternion headDelta = ToUnityQuat(delta.HeadRotationDelta);

            // ルートは毎フレーム「基準姿勢 + offset」（または専用 _rootOffsetTransform）で再計算し、
            // additive モードでもフレーム間ドリフト・回転累積を起こさない。
            if (_rootOffsetTransform != null)
            {
                _rootOffsetTransform.localPosition = rootOffset;
                _rootOffsetTransform.localRotation = rootDelta;
            }
            else if (_rootTransform != null)
            {
                _rootTransform.localPosition = _restRootLocalPos + rootOffset;
                _rootTransform.localRotation = _restRootLocalRot * rootDelta;
            }

            // M6: Animator が実際に稼働していない構成では additive でも静止基準の絶対適用へフォールバックし、
            // 稼働中も同フレーム基準保持＋カリング／未駆動ボーンの逆デルタ除去で回転ドリフトを完全防止する。
            bool useAdditive = _additiveOverAnimator && HasActiveAnimatorController();
            if (useAdditive)
            {
                bool sameFrame = _frameBaseCapturedFrame == currentFrame;
                ApplyAdditiveBone(
                    _rigBinding.SpineBone,
                    spineDelta,
                    sameFrame,
                    _hasAppliedAdditiveDelta,
                    ref _frameBaseSpineLocalRot,
                    ref _lastAdditiveWrittenSpine,
                    ref _lastAdditiveDeltaSpine);
                ApplyAdditiveBone(
                    _rigBinding.ChestBone,
                    chestDelta,
                    sameFrame,
                    _hasAppliedAdditiveDelta,
                    ref _frameBaseChestLocalRot,
                    ref _lastAdditiveWrittenChest,
                    ref _lastAdditiveDeltaChest);
                ApplyAdditiveBone(
                    _rigBinding.NeckBone,
                    neckDelta,
                    sameFrame,
                    _hasAppliedAdditiveDelta,
                    ref _frameBaseNeckLocalRot,
                    ref _lastAdditiveWrittenNeck,
                    ref _lastAdditiveDeltaNeck);
                ApplyAdditiveBone(
                    _rigBinding.HeadBone,
                    headDelta,
                    sameFrame,
                    _hasAppliedAdditiveDelta,
                    ref _frameBaseHeadLocalRot,
                    ref _lastAdditiveWrittenHead,
                    ref _lastAdditiveDeltaHead);

                _frameBaseCapturedFrame = currentFrame;
                _hasAppliedAdditiveDelta = true;
            }
            else
            {
                ClearAdditiveTracking();
                if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot * spineDelta;
                if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot * chestDelta;
                if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot * neckDelta;
                if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot * headDelta;
            }
        }

        private static void ApplyAdditiveBone(
            Transform bone,
            Quaternion newDelta,
            bool sameFrame,
            bool hadPreviousAdditive,
            ref Quaternion frameBaseRot,
            ref Quaternion lastWrittenRot,
            ref Quaternion lastAppliedDelta)
        {
            if (bone == null)
            {
                return;
            }

            if (!sameFrame)
            {
                Quaternion current = bone.localRotation;
                // 前フレームに自分が書き込んだ姿勢のまま Animator が上書きしなかった場合（カリング／未駆動ボーン）は
                // 前フレーム分のデルタを逆乗算で除去してから基準姿勢として扱う。
                if (hadPreviousAdditive && Quaternion.Angle(current, lastWrittenRot) < AdditiveReuseAngleToleranceDeg)
                {
                    frameBaseRot = current * Quaternion.Inverse(lastAppliedDelta);
                }
                else
                {
                    frameBaseRot = current;
                }
            }

            Quaternion written = frameBaseRot * newDelta;
            bone.localRotation = written;
            lastWrittenRot = written;
            lastAppliedDelta = newDelta;
        }

        private static void StripAppliedAdditiveDelta(Transform bone, Quaternion lastWrittenRot, Quaternion lastAppliedDelta)
        {
            if (bone == null)
            {
                return;
            }

            Quaternion current = bone.localRotation;
            if (Quaternion.Angle(current, lastWrittenRot) < AdditiveReuseAngleToleranceDeg)
            {
                bone.localRotation = current * Quaternion.Inverse(lastAppliedDelta);
            }
        }

        private static StandardMotionPresetId ToPresetId(MotionPreset preset)
        {
            switch (preset)
            {
                case MotionPreset.Idle: return StandardMotionPresetId.Idle;
                case MotionPreset.SuddenTurn90: return StandardMotionPresetId.SuddenTurn90;
                case MotionPreset.Nodding: return StandardMotionPresetId.Nodding;
                case MotionPreset.FigureEightJogging: return StandardMotionPresetId.FigureEightJogging;
                case MotionPreset.JumpLanding: return StandardMotionPresetId.JumpLanding;
                case MotionPreset.ShoulderTiltTest: return StandardMotionPresetId.ShoulderTiltTest;
                default: return StandardMotionPresetId.Idle;
            }
        }

        private static Quaternion ToUnityQuat(quaternion q)
        {
            quaternion n = math.normalizesafe(q);
            return new Quaternion(n.value.x, n.value.y, n.value.z, n.value.w);
        }
    }
}
