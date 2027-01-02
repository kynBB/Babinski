using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.UI
{
    /// <summary>
    /// Stage 1 スタジオ用の標準カメラ視点プリセット。
    /// </summary>
    public enum CameraViewPreset
    {
        Back = 0,
        Side = 1,
        ThreeQuarter = 2,
        Front = 3,
        Top = 4
    }

    /// <summary>
    /// IMGUI Event ベースの自由オービットカメラ（New Input System のみ環境でも例外ゼロで動作）。
    /// 左／右ドラッグ：オービット回転（HUD 上は除外）、中ドラッグ：パン、マウスホイール：ズーム。
    /// Stage 2 インタラクション抑止（<see cref="ExternalSuppressLeftDragOrbit"/> == true）時は、
    /// 左ドラッグオービットと Shift + マウスホイールズームを外部操作へ譲歩し、右ドラッグ・中ドラッグ・通常ホイールズームは維持する。
    /// スローモーション（0.25x / 0.1x）や一時停止中でも Time.unscaledDeltaTime で滑らかに追従する。
    /// </summary>
    public sealed class DebugOrbitCamera : MonoBehaviour
    {
        private static readonly Vector3 DefaultTargetPosition = new Vector3(0.0f, 1.38f, -0.08f);
        private const float DefaultYawDegrees = 138.0f;
        private const float DefaultPitchDegrees = 12.0f;
        private const float DefaultDistanceMeters = 1.15f;

        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private KpiHudOverlay _hudOverlay;
        [SerializeField] private Vector3 _targetPosition = new Vector3(0.0f, 1.38f, -0.08f);
        [SerializeField] private float _yawDegrees = DefaultYawDegrees;
        [SerializeField] private float _pitchDegrees = DefaultPitchDegrees;
        [SerializeField] private float _distanceMeters = DefaultDistanceMeters;
        [SerializeField] private bool _followTiePosition = false;
        [SerializeField] private bool _allowLeftDragOrbit = true;
        [SerializeField] private bool _smoothDamping = true;
        [Range(4.0f, 30.0f)]
        [SerializeField] private float _dampingSpeed = 16.0f;

        private Vector3 _defaultTargetPosition = DefaultTargetPosition;
        private float _defaultYawDegrees = DefaultYawDegrees;
        private float _defaultPitchDegrees = DefaultPitchDegrees;
        private float _defaultDistanceMeters = DefaultDistanceMeters;
        private bool _hasCapturedDefaults;

        private Vector3 _smoothedTarget;
        private float _smoothedYaw;
        private float _smoothedPitch;
        private float _smoothedDistance;
        private bool _smoothingInitialized;
        private bool _externalSuppressLeftDragOrbit;

        public bool FollowTiePosition
        {
            get => _followTiePosition;
            set => _followTiePosition = value;
        }

        public bool AllowLeftDragOrbit
        {
            get => _allowLeftDragOrbit;
            set => _allowLeftDragOrbit = value;
        }

        /// <summary>
        /// Stage 2 インタラクション（掴む・撫でる・頭ドラッグ）使用中に、
        /// 左ドラッグによるオービット回転および Shift + マウスホイールによるズーム消費（Stroke モードのドラッグ面奥行き調整用）を
        /// 外部操作へ譲歩（排他抑止）する。
        /// 右ドラッグオービット・中ドラッグパン・Shift なしの通常マウスホイールズームは抑止中も有効に維持される。
        /// </summary>
        public bool ExternalSuppressLeftDragOrbit
        {
            get => _externalSuppressLeftDragOrbit;
            set => _externalSuppressLeftDragOrbit = value;
        }

        /// <summary>
        /// 指定マウスボタンのドラッグをオービット回転として消費すべきか判定する（Zero-GC）。
        /// </summary>
        public bool ShouldConsumeOrbitDrag(int mouseButton)
        {
            if (mouseButton == 1)
            {
                return true;
            }

            return mouseButton == 0 && _allowLeftDragOrbit && !_externalSuppressLeftDragOrbit;
        }

        /// <summary>
        /// マウスホイール入力をカメラズームとして消費すべきか判定する（Zero-GC）。
        /// <see cref="ExternalSuppressLeftDragOrbit"/> が true かつ Shift 押下中は Stage 2 操作へ譲歩する。
        /// </summary>
        public bool ShouldConsumeScrollWheel(bool shiftHeld)
        {
            return !(shiftHeld && _externalSuppressLeftDragOrbit);
        }

        public void Configure(PonytailSimulationRunner runner, KpiHudOverlay hudOverlay)
        {
            _runner = runner;
            _hudOverlay = hudOverlay;
        }

        public void SetViewAngles(float yawDegrees, float pitchDegrees, float distanceMeters)
        {
            _yawDegrees = yawDegrees;
            _pitchDegrees = math.clamp(pitchDegrees, -75.0f, 80.0f);
            _distanceMeters = math.clamp(distanceMeters, 0.30f, 3.5f);
            if (!_smoothDamping || !_smoothingInitialized)
            {
                SnapSmoothingToTarget();
                ApplyTransform();
            }
        }

        public void SetPresetView(CameraViewPreset preset)
        {
            switch (preset)
            {
                case CameraViewPreset.Back:
                    SetViewAngles(180.0f, 10.0f, 1.05f);
                    break;
                case CameraViewPreset.Side:
                    SetViewAngles(90.0f, 8.0f, 1.10f);
                    break;
                case CameraViewPreset.ThreeQuarter:
                    SetViewAngles(140.0f, 14.0f, 1.15f);
                    break;
                case CameraViewPreset.Front:
                    SetViewAngles(0.0f, 10.0f, 1.15f);
                    break;
                case CameraViewPreset.Top:
                    SetViewAngles(180.0f, 68.0f, 1.15f);
                    break;
            }
        }

        public void ConfigureInitialView(Vector3 targetPosition, float yawDegrees, float pitchDegrees, float distanceMeters)
        {
            _targetPosition = targetPosition;
            _yawDegrees = yawDegrees;
            _pitchDegrees = math.clamp(pitchDegrees, -75.0f, 80.0f);
            _distanceMeters = math.clamp(distanceMeters, 0.30f, 3.5f);

            _defaultTargetPosition = _targetPosition;
            _defaultYawDegrees = _yawDegrees;
            _defaultPitchDegrees = _pitchDegrees;
            _defaultDistanceMeters = _distanceMeters;
            _hasCapturedDefaults = true;

            SnapSmoothingToTarget();
            ApplyTransform();
        }

        public void ResetCamera()
        {
            CaptureDefaultsIfNeeded();
            _targetPosition = _defaultTargetPosition;
            _yawDegrees = _defaultYawDegrees;
            _pitchDegrees = _defaultPitchDegrees;
            _distanceMeters = _defaultDistanceMeters;
            SnapSmoothingToTarget();
            ApplyTransform();
        }

        private void Awake()
        {
            CaptureDefaultsIfNeeded();
        }

        private void Start()
        {
            CaptureDefaultsIfNeeded();
            SnapSmoothingToTarget();
            ApplyTransform();
        }

        private void CaptureDefaultsIfNeeded()
        {
            if (_hasCapturedDefaults)
            {
                return;
            }

            _defaultTargetPosition = _targetPosition;
            _defaultYawDegrees = _yawDegrees;
            _defaultPitchDegrees = _pitchDegrees;
            _defaultDistanceMeters = _distanceMeters;
            _hasCapturedDefaults = true;
        }

        private void LateUpdate()
        {
            if (_followTiePosition && _runner != null)
            {
                float3 tiePos = _runner.CurrentMotionSample.TieFrame.Position;
                _targetPosition = new Vector3(tiePos.x, tiePos.y - 0.14f, tiePos.z);
            }

            if (!_smoothingInitialized)
            {
                SnapSmoothingToTarget();
            }
            else if (_smoothDamping)
            {
                float dt = math.clamp(Time.unscaledDeltaTime, 0.0f, 0.1f);
                float alpha = 1.0f - math.exp(-_dampingSpeed * dt);
                _smoothedTarget = Vector3.Lerp(_smoothedTarget, _targetPosition, alpha);
                _smoothedYaw += Mathf.DeltaAngle(_smoothedYaw, _yawDegrees) * alpha;
                _smoothedPitch = math.lerp(_smoothedPitch, _pitchDegrees, alpha);
                _smoothedDistance = math.lerp(_smoothedDistance, _distanceMeters, alpha);
            }
            else
            {
                SnapSmoothingToTarget();
            }

            ApplyTransform();
        }

        private void OnGUI()
        {
            Event e = Event.current;
            if (e == null)
            {
                return;
            }

            if (_hudOverlay != null && _hudOverlay.IsPointerOverHud(e.mousePosition))
            {
                return;
            }

            bool isOrbitDrag = e.type == EventType.MouseDrag && ShouldConsumeOrbitDrag(e.button);
            if (isOrbitDrag)
            {
                _yawDegrees += e.delta.x * 0.35f;
                _pitchDegrees = math.clamp(_pitchDegrees + e.delta.y * 0.30f, -75.0f, 80.0f);
                e.Use();
            }
            else if (e.type == EventType.MouseDrag && e.button == 2)
            {
                float panScale = _distanceMeters * 0.0018f;
                _targetPosition -= transform.right * (e.delta.x * panScale);
                _targetPosition += transform.up * (e.delta.y * panScale);
                e.Use();
            }
            // ExternalSuppressLeftDragOrbit 有効時は Shift + ホイールを Stage 2 側の奥行き調整へ譲歩する
            else if (e.type == EventType.ScrollWheel && ShouldConsumeScrollWheel(e.shift))
            {
                _distanceMeters = math.clamp(_distanceMeters + e.delta.y * 0.06f, 0.30f, 3.5f);
                e.Use();
            }
        }

        private void SnapSmoothingToTarget()
        {
            _smoothedTarget = _targetPosition;
            _smoothedYaw = _yawDegrees;
            _smoothedPitch = _pitchDegrees;
            _smoothedDistance = _distanceMeters;
            _smoothingInitialized = true;
        }

        private void ApplyTransform()
        {
            Quaternion rot = Quaternion.Euler(_smoothedPitch, _smoothedYaw, 0.0f);
            Vector3 offset = rot * new Vector3(0.0f, 0.0f, -_smoothedDistance);
            transform.position = _smoothedTarget + offset;
            transform.LookAt(_smoothedTarget, Vector3.up);
        }
    }
}
