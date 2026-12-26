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
        [SerializeField] private bool _attachOrbitCameraToMainCamera = true;

        private void Awake()
        {
            StandardMotionDriver motionDriver = GetOrAddComponent<StandardMotionDriver>(gameObject);
            PonytailSimulationRunner runner = GetOrAddComponent<PonytailSimulationRunner>(gameObject);
            RodDebugVisualizer visualizer = GetOrAddComponent<RodDebugVisualizer>(gameObject);
            KpiHudOverlay hud = GetOrAddComponent<KpiHudOverlay>(gameObject);

            runner.SetMotionDriver(motionDriver);
            visualizer.SetRunner(runner);

            DebugOrbitCamera orbitCamera = null;
            Camera mainCam = Camera.main;
            if (mainCam != null)
            {
                visualizer.SetTargetCamera(mainCam);
                if (_attachOrbitCameraToMainCamera)
                {
                    orbitCamera = GetOrAddComponent<DebugOrbitCamera>(mainCam.gameObject);
                    orbitCamera.Configure(runner, hud);
                }
            }

            hud.Configure(runner, visualizer, orbitCamera);
        }

        private static T GetOrAddComponent<T>(GameObject target) where T : Component
        {
            T existing = target.GetComponent<T>();
            return existing != null ? existing : target.AddComponent<T>();
        }
    }
}
