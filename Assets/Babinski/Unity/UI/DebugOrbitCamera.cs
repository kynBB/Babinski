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
        /// Stage 2 インタラクション（掴む・撫でる・頭ドラッグ）使用中に左ドラッグオービットのみ排他抑止する。
        /// </summary>
        public bool ExternalSuppressLeftDragOrbit
        {
            get => _externalSuppressLeftDragOrbit;
            set => _externalSuppressLeftDragOrbit = value;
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

        public void ResetCamera()
        {
            _targetPosition = DefaultTargetPosition;
            _yawDegrees = DefaultYawDegrees;
            _pitchDegrees = DefaultPitchDegrees;
            _distanceMeters = DefaultDistanceMeters;
            SnapSmoothingToTarget();
            ApplyTransform();
        }

        private void Start()
        {
            SnapSmoothingToTarget();
            ApplyTransform();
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

            bool allowLeft = _allowLeftDragOrbit && !_externalSuppressLeftDragOrbit;
            bool isOrbitDrag = e.type == EventType.MouseDrag &&
                               (e.button == 1 || (allowLeft && e.button == 0));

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
            else if (e.type == EventType.ScrollWheel && !(e.shift && _externalSuppressLeftDragOrbit))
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
