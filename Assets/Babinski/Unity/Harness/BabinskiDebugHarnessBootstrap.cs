using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using UnityEngine;

namespace Babinski.Unity.Harness
{
    /// <summary>
    /// 空シーンの GameObject に 1 つアタッチするだけで Phase 1 デバッグハーネス一式
    /// （StandardMotionDriver / PonytailSimulationRunner / RodDebugVisualizer / KpiHudOverlay / DebugOrbitCamera）
    /// を自動構成して即座に実行可能にするブートストラップコンポーネント。
    /// </summary>
    [DefaultExecutionOrder(100)]
    public sealed class BabinskiDebugHarnessBootstrap : MonoBehaviour
    {
        [SerializeField] private Camera _targetCamera;
        [SerializeField] private bool _attachOrbitCameraToMainCamera = true;
        [SerializeField] private bool _createFallbackCameraIfMissing = true;

        private void Awake()
        {
            StandardMotionDriver motionDriver = GetOrAddComponent<StandardMotionDriver>(gameObject);
            PonytailSimulationRunner runner = GetOrAddComponent<PonytailSimulationRunner>(gameObject);
            RodDebugVisualizer visualizer = GetOrAddComponent<RodDebugVisualizer>(gameObject);
            KpiHudOverlay hud = GetOrAddComponent<KpiHudOverlay>(gameObject);

            runner.SetMotionDriver(motionDriver);
            visualizer.SetRunner(runner);

            DebugOrbitCamera orbitCamera = null;
            Camera targetCam = ResolveOrCreateCamera();
            if (targetCam != null)
            {
                visualizer.SetTargetCamera(targetCam);
                if (_attachOrbitCameraToMainCamera)
                {
                    orbitCamera = GetOrAddComponent<DebugOrbitCamera>(targetCam.gameObject);
                    orbitCamera.Configure(runner, hud);
                }
            }

            hud.Configure(runner, visualizer, orbitCamera);
        }

        private Camera ResolveOrCreateCamera()
        {
            if (_targetCamera != null)
            {
                return _targetCamera;
            }

            Camera mainCam = Camera.main;
            if (mainCam != null)
            {
                return mainCam;
            }

            if (Camera.allCamerasCount > 0)
            {
                Camera[] allCams = Camera.allCameras;
                for (int i = 0; i < allCams.Length; i++)
                {
                    if (allCams[i] != null)
                    {
                        return allCams[i];
                    }
                }
            }

            if (!_createFallbackCameraIfMissing)
            {
                return null;
            }

            GameObject camObj = new GameObject("BabinskiDebugCamera");
            camObj.tag = "MainCamera";
            Camera created = camObj.AddComponent<Camera>();
            created.nearClipPlane = 0.05f;
            created.farClipPlane = 50.0f;
            return created;
        }

        private static T GetOrAddComponent<T>(GameObject target) where T : Component
        {
            T existing = target.GetComponent<T>();
            return existing != null ? existing : target.AddComponent<T>();
        }
    }
}
