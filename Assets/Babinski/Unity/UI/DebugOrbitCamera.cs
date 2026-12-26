using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.UI
{
    /// <summary>
    /// IMGUI Event ベースの簡易オービットカメラ（New Input System のみ環境でも例外ゼロで動作）。
    /// 右ドラッグ：オービット回転、中ドラッグ：パン、マウスホイール：ズーム。
    /// </summary>
    public sealed class DebugOrbitCamera : MonoBehaviour
    {
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private KpiHudOverlay _hudOverlay;
        [SerializeField] private Vector3 _targetPosition = new Vector3(0.0f, 1.38f, -0.08f);
        [SerializeField] private float _yawDegrees = 138.0f;
        [SerializeField] private float _pitchDegrees = 12.0f;
        [SerializeField] private float _distanceMeters = 1.15f;
        [SerializeField] private bool _followTiePosition = false;

        public void Configure(PonytailSimulationRunner runner, KpiHudOverlay hudOverlay)
        {
            _runner = runner;
            _hudOverlay = hudOverlay;
        }

        public void SetViewAngles(float yawDegrees, float pitchDegrees, float distanceMeters)
        {
            _yawDegrees = yawDegrees;
            _pitchDegrees = math.clamp(pitchDegrees, -75.0f, 80.0f);
            _distanceMeters = math.clamp(distanceMeters, 0.35f, 3.5f);
            ApplyTransform();
        }

        private void Start()
        {
            ApplyTransform();
        }

        private void LateUpdate()
        {
            if (_followTiePosition && _runner != null)
            {
                float3 tiePos = _runner.CurrentMotionSample.TieFrame.Position;
                _targetPosition = new Vector3(tiePos.x, tiePos.y - 0.14f, tiePos.z);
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

            if (e.type == EventType.MouseDrag && e.button == 1)
            {
                _yawDegrees += e.delta.x * 0.35f;
                _pitchDegrees = math.clamp(_pitchDegrees + e.delta.y * 0.30f, -75.0f, 80.0f);
                ApplyTransform();
                e.Use();
            }
            else if (e.type == EventType.MouseDrag && e.button == 2)
            {
                float panScale = _distanceMeters * 0.0018f;
                _targetPosition -= transform.right * (e.delta.x * panScale);
                _targetPosition += transform.up * (e.delta.y * panScale);
                ApplyTransform();
                e.Use();
            }
            else if (e.type == EventType.ScrollWheel)
            {
                _distanceMeters = math.clamp(_distanceMeters + e.delta.y * 0.06f, 0.35f, 3.5f);
                ApplyTransform();
                e.Use();
            }
        }

        private void ApplyTransform()
        {
            Quaternion rot = Quaternion.Euler(_pitchDegrees, _yawDegrees, 0.0f);
            Vector3 offset = rot * new Vector3(0.0f, 0.0f, -_distanceMeters);
            transform.position = _targetPosition + offset;
            transform.LookAt(_targetPosition, Vector3.up);
        }
    }
}
