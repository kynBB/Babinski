using Babinski.Unity.Character;
using Babinski.Unity.Interaction;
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
        [SerializeField] private Animator _hs2CharacterAnimator;

        private void Awake()
        {
            StandardMotionDriver motionDriver = GetOrAddComponent<StandardMotionDriver>(gameObject);
            PonytailSimulationRunner runner = GetOrAddComponent<PonytailSimulationRunner>(gameObject);
            RodDebugVisualizer visualizer = GetOrAddComponent<RodDebugVisualizer>(gameObject);
            KpiHudOverlay hud = GetOrAddComponent<KpiHudOverlay>(gameObject);
            Stage2InteractionController stage2 = GetOrAddComponent<Stage2InteractionController>(gameObject);

            runner.SetMotionDriver(motionDriver);
            runner.SetStage2Controller(stage2);
            visualizer.SetRunner(runner);

            // HS2 Humanoid 素体が指定・または子階層に存在する場合は Phase 3 素体パイプラインを自動接続
            Hs2CharacterRigBinding rigBinding = GetComponent<Hs2CharacterRigBinding>();
            HumanoidStandardMotionDriver humanoidMotion = GetComponent<HumanoidStandardMotionDriver>();
            HumanoidLookAtIkController lookAtIk = GetComponent<HumanoidLookAtIkController>();

            Animator targetAnimator = _hs2CharacterAnimator != null
                ? _hs2CharacterAnimator
                : (rigBinding != null ? rigBinding.TargetAnimator : GetComponentInChildren<Animator>());

            if (targetAnimator != null && targetAnimator.isHuman)
            {
                if (rigBinding == null) rigBinding = GetOrAddComponent<Hs2CharacterRigBinding>(gameObject);
                rigBinding.Configure(targetAnimator);

                if (humanoidMotion == null) humanoidMotion = GetOrAddComponent<HumanoidStandardMotionDriver>(gameObject);
                humanoidMotion.Configure(rigBinding);

                if (lookAtIk == null) lookAtIk = GetOrAddComponent<HumanoidLookAtIkController>(gameObject);

                runner.SetCharacterRigBinding(rigBinding);
                runner.SetHumanoidControllers(humanoidMotion, lookAtIk);
            }

            StrandExpandController strandExpand = null;
            BabinskiHairRenderer hairRenderer = null;
            ScalpBaseHairController baseHairController = null;
            ProceduralHairTieRenderer hairTieRenderer = null;

            Camera mainCam = Camera.main;

            if (_enableGpuStrandPipeline)
            {
                ScalpMeshExtractor scalpExtractor = GetComponent<ScalpMeshExtractor>();
                baseHairController = GetOrAddComponent<ScalpBaseHairController>(gameObject);
                baseHairController.Configure(runner, rigBinding, scalpExtractor);

                strandExpand = GetOrAddComponent<StrandExpandController>(gameObject);
                strandExpand.Configure(runner, _strandExpandCompute, baseHairController);

                hairRenderer = GetOrAddComponent<BabinskiHairRenderer>(gameObject);
                hairRenderer.Configure(strandExpand, _hairRibbonShader, mainCam);
                if (rigBinding != null && rigBinding.IsBound)
                {
                    hairRenderer.SetCharacterRenderersForSilhouette(rigBinding.BodyRenderers);
                }

                hairTieRenderer = GetOrAddComponent<ProceduralHairTieRenderer>(gameObject);
                hairTieRenderer.Configure(runner, strandExpand, hairRenderer);

                // GPU ヘア描画が有効な構成では背景色管理を BabinskiHairRenderer 側へ一本化する
                visualizer.ManageCameraBackground = false;
                if (_strandExpandCompute != null)
                {
                    visualizer.ShowGuideRods = false;
                }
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

            if (lookAtIk != null && rigBinding != null && rigBinding.IsBound)
            {
                lookAtIk.Configure(rigBinding, humanoidMotion, mainCam, hud);
            }

            stage2.Configure(runner, rigBinding, humanoidMotion, lookAtIk, orbitCamera, mainCam, hud);
            hud.Configure(runner, visualizer, orbitCamera, strandExpand, hairRenderer, baseHairController, hairTieRenderer, stage2);
        }

        private static T GetOrAddComponent<T>(GameObject target) where T : Component
        {
            T existing = target.GetComponent<T>();
            return existing != null ? existing : target.AddComponent<T>();
        }
    }
}
