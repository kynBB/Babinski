using Babinski.Unity.Rendering;
using Babinski.Unity.UI;
using Babinski.Unity.Visualization;
using UnityEngine;

namespace Babinski.Unity.Harness
{
    /// <summary>
    /// 空シーンの GameObject に 1 つアタッチするだけで Stage 1 検証スタジオ一式
    /// （StandardMotionDriver / PonytailSimulationRunner / StrandExpandController /
    /// BabinskiHairRenderer / RodDebugVisualizer / KpiHudOverlay / DebugOrbitCamera）
    /// を自動構成して即座に実行可能にするブートストラップコンポーネント。
    /// </summary>
    [DefaultExecutionOrder(100)]
    public sealed class BabinskiDebugHarnessBootstrap : MonoBehaviour
    {
        [SerializeField] private bool _attachOrbitCameraToMainCamera = true;
        [SerializeField] private bool _enableGpuStrandPipeline = true;
        [SerializeField] private ComputeShader _strandExpandCompute;
        [SerializeField] private Shader _hairRibbonShader;

        private void Awake()
        {
            StandardMotionDriver motionDriver = GetOrAddComponent<StandardMotionDriver>(gameObject);
            PonytailSimulationRunner runner = GetOrAddComponent<PonytailSimulationRunner>(gameObject);
            RodDebugVisualizer visualizer = GetOrAddComponent<RodDebugVisualizer>(gameObject);
            KpiHudOverlay hud = GetOrAddComponent<KpiHudOverlay>(gameObject);

            runner.SetMotionDriver(motionDriver);
            visualizer.SetRunner(runner);

            StrandExpandController strandExpand = null;
            BabinskiHairRenderer hairRenderer = null;

            Camera mainCam = Camera.main;

            bool canEnableGpuPipeline = _enableGpuStrandPipeline
                                        && _strandExpandCompute != null
                                        && _hairRibbonShader != null;

            if (canEnableGpuPipeline)
            {
                strandExpand = GetOrAddComponent<StrandExpandController>(gameObject);
                strandExpand.Configure(runner, _strandExpandCompute);

                hairRenderer = GetOrAddComponent<BabinskiHairRenderer>(gameObject);
                hairRenderer.Configure(strandExpand, _hairRibbonShader, mainCam);

                // GPU ヘア描画が有効な構成では背景色管理を BabinskiHairRenderer 側へ一本化し、ガイドロッドを非表示にする
                visualizer.ManageCameraBackground = false;
                visualizer.ShowGuideRods = false;
            }

            DebugOrbitCamera orbitCamera = null;
            if (mainCam != null)
            {
                visualizer.SetTargetCamera(mainCam);
                if (_attachOrbitCameraToMainCamera)
                {
                    orbitCamera = GetOrAddComponent<DebugOrbitCamera>(mainCam.gameObject);
                    orbitCamera.Configure(runner, hud);
                }
            }

            hud.Configure(runner, visualizer, orbitCamera, strandExpand, hairRenderer);
        }

        private static T GetOrAddComponent<T>(GameObject target) where T : Component
        {
            T existing = target.GetComponent<T>();
            return existing != null ? existing : target.AddComponent<T>();
        }
    }
}
