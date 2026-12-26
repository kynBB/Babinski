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
    /// PonytailSimulationRunner の LateUpdate 物理サブステップ直前に同期評価されることで、
    /// LookAt IK・TieFrame・BodySDF との 1 フレーム遅延ゼロを保証する。
    /// </summary>
    [DefaultExecutionOrder(160)]
    public sealed class HumanoidStandardMotionDriver : MonoBehaviour
    {
        [Header("References")]
        [SerializeField] private Hs2CharacterRigBinding _rigBinding;

        [Header("Motion Preset")]
        [SerializeField] private MotionPreset _preset = MotionPreset.Idle;

        [Header("Figure-Eight Jogging Parameters")]
        [SerializeField] private float _jogFrequencyHz = 2.6f;
        [SerializeField] private float _jogHalfAmplitudeMeters = 0.04f;

        [Header("Pose Application Mode")]
        [Tooltip("ON: Animator 出力姿勢へ毎フレーム加算適用する。OFF: 起動時に記録した静止基準姿勢から絶対適用する。")]
        [SerializeField] private bool _additiveOverAnimator = false;

        private bool _hasCapturedRestPose;
        private Transform _rootTransform;
        private Vector3 _restRootLocalPos;
        private Quaternion _restRootLocalRot = Quaternion.identity;
        private Quaternion _restSpineLocalRot = Quaternion.identity;
        private Quaternion _restChestLocalRot = Quaternion.identity;
        private Quaternion _restNeckLocalRot = Quaternion.identity;
        private Quaternion _restHeadLocalRot = Quaternion.identity;

        private int _lastAppliedFrame = -1;
        private HumanoidMotionPoseDelta _lastDelta = HumanoidMotionPoseDelta.Identity;
        private bool _externalSuppression;

        public Hs2CharacterRigBinding RigBinding => _rigBinding;

        public MotionPreset Preset
        {
            get => _preset;
            set => _preset = value;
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
            CaptureRestPoseIfNeeded();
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
        }

        /// <summary>
        /// 素体ボーンを静止基準姿勢へ戻す（プリセット切替・リセット時）。
        /// </summary>
        public void ResetToRestPose()
        {
            if (!_hasCapturedRestPose || _rigBinding == null || !_rigBinding.IsBound)
            {
                return;
            }

            if (!_additiveOverAnimator && _rootTransform != null)
            {
                _rootTransform.localPosition = _restRootLocalPos;
                _rootTransform.localRotation = _restRootLocalRot;
            }

            if (!_additiveOverAnimator)
            {
                if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot;
                if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot;
                if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot;
                if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot;
            }

            _lastDelta = HumanoidMotionPoseDelta.Identity;
            _lastAppliedFrame = -1;
        }

        /// <summary>
        /// 物理サブステップ直前（LateUpdate）に呼び出し、指定時刻 simTime [s] の標準テスト動作を素体へ適用する。
        /// 同一フレーム内の二重適用はフレームガードで自動抑止する。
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

            ApplyDeltaToBones(delta);
            _lastDelta = delta;
            _lastAppliedFrame = frame;
        }

        private void Awake()
        {
            if (_rigBinding == null)
            {
                _rigBinding = GetComponent<Hs2CharacterRigBinding>();
            }
        }

        private void CaptureRestPoseIfNeeded()
        {
            if (!_hasCapturedRestPose)
            {
                CaptureRestPose();
            }
        }

        private void ApplyDeltaToBones(in HumanoidMotionPoseDelta delta)
        {
            Vector3 rootOffset = new Vector3(delta.RootPositionOffset.x, delta.RootPositionOffset.y, delta.RootPositionOffset.z);
            Quaternion rootDelta = ToUnityQuat(delta.RootRotationDelta);
            Quaternion spineDelta = ToUnityQuat(delta.SpineRotationDelta);
            Quaternion chestDelta = ToUnityQuat(delta.ChestRotationDelta);
            Quaternion neckDelta = ToUnityQuat(delta.NeckRotationDelta);
            Quaternion headDelta = ToUnityQuat(delta.HeadRotationDelta);

            if (_additiveOverAnimator)
            {
                if (_rootTransform != null)
                {
                    _rootTransform.localPosition += rootOffset;
                    _rootTransform.localRotation = _rootTransform.localRotation * rootDelta;
                }

                if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _rigBinding.SpineBone.localRotation * spineDelta;
                if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _rigBinding.ChestBone.localRotation * chestDelta;
                if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _rigBinding.NeckBone.localRotation * neckDelta;
                if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _rigBinding.HeadBone.localRotation * headDelta;
            }
            else
            {
                if (_rootTransform != null)
                {
                    _rootTransform.localPosition = _restRootLocalPos + rootOffset;
                    _rootTransform.localRotation = _restRootLocalRot * rootDelta;
                }

                if (_rigBinding.SpineBone != null) _rigBinding.SpineBone.localRotation = _restSpineLocalRot * spineDelta;
                if (_rigBinding.ChestBone != null) _rigBinding.ChestBone.localRotation = _restChestLocalRot * chestDelta;
                if (_rigBinding.NeckBone != null) _rigBinding.NeckBone.localRotation = _restNeckLocalRot * neckDelta;
                if (_rigBinding.HeadBone != null) _rigBinding.HeadBone.localRotation = _restHeadLocalRot * headDelta;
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
