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
        [Tooltip("ON: 有効な Animator 出力姿勢へ非累積で加算適用する（Animator 非稼働・カリング時は自動保護）。OFF: 起動時に記録した静止基準姿勢から絶対適用する。")]
        [SerializeField] private bool _additiveOverAnimator = false;

        private bool _hasCapturedRestPose;
        private Transform _rootTransform;
        private Vector3 _restRootLocalPos;
        private Quaternion _restRootLocalRot = Quaternion.identity;
        private Quaternion _restSpineLocalRot = Quaternion.identity;
        private Quaternion _restChestLocalRot = Quaternion.identity;
        private Quaternion _restNeckLocalRot = Quaternion.identity;
        private Quaternion _restHeadLocalRot = Quaternion.identity;

        // additive モード時の同フレーム多重適用・Animator カリング／未駆動ボーンでの回転累積防止キャッシュ（Zero-GC 値型）
        private int _frameBaseCapturedFrame = -1;
        private Quaternion _frameBaseSpineLocalRot = Quaternion.identity;
        private Quaternion _frameBaseChestLocalRot = Quaternion.identity;
        private Quaternion _frameBaseNeckLocalRot = Quaternion.identity;
        private Quaternion _frameBaseHeadLocalRot = Quaternion.identity;

        private bool _hasAppliedAdditiveDelta;
        private Quaternion _lastAdditiveWrittenSpine = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenChest = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenNeck = Quaternion.identity;
        private Quaternion _lastAdditiveWrittenHead = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaSpine = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaChest = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaNeck = Quaternion.identity;
        private Quaternion _lastAdditiveDeltaHead = Quaternion.identity;

        // 絶対適用フォールバック -> additive 切替直後に Animator 未評価だった場合、
        // 直前の絶対適用姿勢を frameBase として単発取り込みしないための追跡キャッシュ（Zero-GC 値型）
        private bool _hasAppliedAbsoluteFallback;
        private Quaternion _lastAbsoluteWrittenSpine = Quaternion.identity;
        private Quaternion _lastAbsoluteWrittenChest = Quaternion.identity;
        private Quaternion _lastAbsoluteWrittenNeck = Quaternion.identity;
        private Quaternion _lastAbsoluteWrittenHead = Quaternion.identity;

        private int _lastAppliedFrame = -1;
        private HumanoidMotionPoseDelta _lastDelta = HumanoidMotionPoseDelta.Identity;
        private bool _externalSuppression;

        public Hs2CharacterRigBinding RigBinding => _rigBinding;
        public bool HasBoundRig => _rigBinding != null && _rigBinding.IsBound;

        public bool AdditiveOverAnimator
        {
            get => _additiveOverAnimator;
            set => _additiveOverAnimator = value;
        }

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

        /// <summary>
        /// 外部モード（Phase 4 の頭ドラッグ等）から標準プリセット動作を排他抑止するためのフック。
        /// </summary>
        public bool ExternalSuppression
        {
            get => _externalSuppression;
            set => _externalSuppression = value;
        }

        public bool IsActiveNonIdlePreset => !_externalSuppression && _preset != MotionPreset.Idle;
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

            _hasCapturedRestPose = true;
            ClearAdditiveTracking();
        }

        /// <summary>
        /// 素体姿勢をリセットする（プリセット切替・リセット時）。
        /// - ルート（または _rootOffsetTransform）は additive の有無にかかわらず常に基準位置・基準回転へ戻す。
        /// - 上半身ボーン（Spine/Chest/Neck/Head）は非 additive または Animator 非稼働時は静止基準姿勢へ戻し、
        ///   additive 稼働中は直前適用デルタの逆回転（または絶対適用フォールバック直後なら未上書きボーンの静止姿勢復元）で戻す。
        /// </summary>
        public void ResetToRestPose()
        {
            if (!_hasCapturedRestPose || _rigBinding == null || !_rigBinding.IsBound)
            {
                ClearAdditiveTracking();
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
                RestoreAdditiveBoneIfUnchanged(_rigBinding.SpineBone, _lastAdditiveWrittenSpine, _lastAdditiveDeltaSpine);
                RestoreAdditiveBoneIfUnchanged(_rigBinding.ChestBone, _lastAdditiveWrittenChest, _lastAdditiveDeltaChest);
                RestoreAdditiveBoneIfUnchanged(_rigBinding.NeckBone, _lastAdditiveWrittenNeck, _lastAdditiveDeltaNeck);
                RestoreAdditiveBoneIfUnchanged(_rigBinding.HeadBone, _lastAdditiveWrittenHead, _lastAdditiveDeltaHead);
            }
            else if (_hasAppliedAbsoluteFallback)
            {
                RestoreAbsoluteBoneIfUnchanged(_rigBinding.SpineBone, _lastAbsoluteWrittenSpine, _restSpineLocalRot);
                RestoreAbsoluteBoneIfUnchanged(_rigBinding.ChestBone, _lastAbsoluteWrittenChest, _restChestLocalRot);
                RestoreAbsoluteBoneIfUnchanged(_rigBinding.NeckBone, _lastAbsoluteWrittenNeck, _restNeckLocalRot);
                RestoreAbsoluteBoneIfUnchanged(_rigBinding.HeadBone, _lastAbsoluteWrittenHead, _restHeadLocalRot);
            }

            ClearAdditiveTracking();
            _lastDelta = HumanoidMotionPoseDelta.Identity;
            _lastAppliedFrame = -1;
        }

        /// <summary>
        /// 物理サブステップ直前（LateUpdate）に呼び出し、指定時刻 simTime [s] の標準テスト動作を素体へ適用する。
        /// 同一フレーム内の二重適用はフレームガードおよびフレーム基準キャッシュにより非累積を保証する。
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

            HumanoidMotionPoseDelta delta = _externalSuppression
                ? HumanoidMotionPoseDelta.Identity
                : StandardMotionKinematics.EvaluateHumanoidDelta(
                    ToPresetId(_preset),
                    simTime,
                    _jogFrequencyHz,
                    _jogHalfAmplitudeMeters);

            ApplyDeltaToBones(delta, frame);
            _lastDelta = delta;
            _lastAppliedFrame = frame;
        }

        /// <summary>
        /// additive モード時のフレーム基準姿勢を算出する純粋ヘルパ（Zero-GC）。
        /// 1. 前フレームに additive 適用した姿勢が Animator に上書きされず残っている場合は直前デルタの逆回転で元基準を復元する。
        /// 2. 絶対適用フォールバックから additive へ切り替わった直後に Animator 未評価のまま絶対適用姿勢が残っている場合は、
        ///    直前の絶対適用姿勢を frameBase として取り込まず静止基準姿勢 <paramref name="restLocalRot"/> を採用する。
        /// 3. それ以外（Animator が当フレームの新規姿勢を出力済み）は <paramref name="current"/> をそのまま採用する。
        /// </summary>
        public static Quaternion ResolveAdditiveFrameBase(
            Quaternion current,
            Quaternion restLocalRot,
            bool hasPrevAdditive,
            Quaternion lastAdditiveWritten,
            Quaternion lastAdditiveDelta,
            bool hasPrevAbsoluteFallback,
            Quaternion lastAbsoluteWritten)
        {
            if (hasPrevAdditive && Quaternion.Angle(current, lastAdditiveWritten) < 1e-3f)
            {
                return NormalizeUnityQuat(current * Quaternion.Inverse(lastAdditiveDelta));
            }

            if (hasPrevAbsoluteFallback && Quaternion.Angle(current, lastAbsoluteWritten) < 1e-3f)
            {
                return NormalizeUnityQuat(restLocalRot);
            }

            return NormalizeUnityQuat(current);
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

            _hasAppliedAbsoluteFallback = false;
            _lastAbsoluteWrittenSpine = Quaternion.identity;
            _lastAbsoluteWrittenChest = Quaternion.identity;
            _lastAbsoluteWrittenNeck = Quaternion.identity;
            _lastAbsoluteWrittenHead = Quaternion.identity;
        }

        private void ApplyDeltaToBones(in HumanoidMotionPoseDelta delta, int frame)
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

            bool useAdditive = _additiveOverAnimator && HasActiveAnimatorController();
            if (useAdditive)
            {
                bool sameFrame = _frameBaseCapturedFrame == frame;
                bool hasPrevAdditive = _hasAppliedAdditiveDelta;
                bool hasPrevAbsolute = _hasAppliedAbsoluteFallback;

                ApplyAdditiveToBone(
                    _rigBinding.SpineBone,
                    spineDelta,
                    _restSpineLocalRot,
                    sameFrame,
                    hasPrevAdditive,
                    hasPrevAbsolute,
                    _lastAbsoluteWrittenSpine,
                    ref _frameBaseSpineLocalRot,
                    ref _lastAdditiveWrittenSpine,
                    ref _lastAdditiveDeltaSpine);

                ApplyAdditiveToBone(
                    _rigBinding.ChestBone,
                    chestDelta,
                    _restChestLocalRot,
                    sameFrame,
                    hasPrevAdditive,
                    hasPrevAbsolute,
                    _lastAbsoluteWrittenChest,
                    ref _frameBaseChestLocalRot,
                    ref _lastAdditiveWrittenChest,
                    ref _lastAdditiveDeltaChest);

                ApplyAdditiveToBone(
                    _rigBinding.NeckBone,
                    neckDelta,
                    _restNeckLocalRot,
                    sameFrame,
                    hasPrevAdditive,
                    hasPrevAbsolute,
                    _lastAbsoluteWrittenNeck,
                    ref _frameBaseNeckLocalRot,
                    ref _lastAdditiveWrittenNeck,
                    ref _lastAdditiveDeltaNeck);

                ApplyAdditiveToBone(
                    _rigBinding.HeadBone,
                    headDelta,
                    _restHeadLocalRot,
                    sameFrame,
                    hasPrevAdditive,
                    hasPrevAbsolute,
                    _lastAbsoluteWrittenHead,
                    ref _frameBaseHeadLocalRot,
                    ref _lastAdditiveWrittenHead,
                    ref _lastAdditiveDeltaHead);

                _frameBaseCapturedFrame = frame;
                _hasAppliedAdditiveDelta = true;
                _hasAppliedAbsoluteFallback = false;
            }
            else
            {
                ClearAdditiveTracking();
                ApplyAbsoluteToBone(_rigBinding.SpineBone, _restSpineLocalRot, spineDelta, out _lastAbsoluteWrittenSpine);
                ApplyAbsoluteToBone(_rigBinding.ChestBone, _restChestLocalRot, chestDelta, out _lastAbsoluteWrittenChest);
                ApplyAbsoluteToBone(_rigBinding.NeckBone, _restNeckLocalRot, neckDelta, out _lastAbsoluteWrittenNeck);
                ApplyAbsoluteToBone(_rigBinding.HeadBone, _restHeadLocalRot, headDelta, out _lastAbsoluteWrittenHead);
                _hasAppliedAbsoluteFallback = true;
            }
        }

        private static void ApplyAbsoluteToBone(
            Transform bone,
            Quaternion restLocalRot,
            Quaternion delta,
            out Quaternion writtenRotation)
        {
            if (bone == null)
            {
                writtenRotation = Quaternion.identity;
                return;
            }

            writtenRotation = NormalizeUnityQuat(restLocalRot * delta);
            bone.localRotation = writtenRotation;
        }

        private static void ApplyAdditiveToBone(
            Transform bone,
            Quaternion newDelta,
            Quaternion restLocalRot,
            bool sameFrame,
            bool hasPrevAdditive,
            bool hasPrevAbsoluteFallback,
            Quaternion lastAbsoluteWritten,
            ref Quaternion frameBase,
            ref Quaternion lastWritten,
            ref Quaternion lastAppliedDelta)
        {
            if (bone == null)
            {
                return;
            }

            if (!sameFrame)
            {
                frameBase = ResolveAdditiveFrameBase(
                    bone.localRotation,
                    restLocalRot,
                    hasPrevAdditive,
                    lastWritten,
                    lastAppliedDelta,
                    hasPrevAbsoluteFallback,
                    lastAbsoluteWritten);
            }

            Quaternion written = NormalizeUnityQuat(frameBase * newDelta);
            bone.localRotation = written;
            lastWritten = written;
            lastAppliedDelta = newDelta;
        }

        private static void RestoreAdditiveBoneIfUnchanged(
            Transform bone,
            Quaternion lastWritten,
            Quaternion lastAppliedDelta)
        {
            if (bone == null)
            {
                return;
            }

            Quaternion current = bone.localRotation;
            if (Quaternion.Angle(current, lastWritten) < 1e-3f)
            {
                bone.localRotation = NormalizeUnityQuat(current * Quaternion.Inverse(lastAppliedDelta));
            }
        }

        private static void RestoreAbsoluteBoneIfUnchanged(
            Transform bone,
            Quaternion lastWritten,
            Quaternion restLocalRot)
        {
            if (bone == null)
            {
                return;
            }

            if (Quaternion.Angle(bone.localRotation, lastWritten) < 1e-3f)
            {
                bone.localRotation = NormalizeUnityQuat(restLocalRot);
            }
        }

        private static Quaternion NormalizeUnityQuat(Quaternion q)
        {
            float magSq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (magSq <= 1e-12f)
            {
                return Quaternion.identity;
            }

            float invMag = math.rsqrt(magSq);
            return new Quaternion(q.x * invMag, q.y * invMag, q.z * invMag, q.w * invMag);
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
