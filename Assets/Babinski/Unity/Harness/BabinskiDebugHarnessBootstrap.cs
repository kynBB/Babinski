using Babinski.Physics.Config;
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
        [SerializeField] private Camera _targetCamera;
        [SerializeField] private bool _attachOrbitCameraToMainCamera = true;
        [SerializeField] private bool _createFallbackCameraIfMissing = true;
        [SerializeField] private bool _enableGpuStrandPipeline = true;
        [SerializeField] private ComputeShader _strandExpandCompute;
        [SerializeField] private Shader _hairRibbonShader;
        [SerializeField] private Shader _silhouetteBlackShader;
        [SerializeField] private Shader _mannequinLitShader;
        [SerializeField] private Shader _debugLineShader;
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
            if (_debugLineShader != null)
            {
                visualizer.SetLineShader(_debugLineShader);
            }

            // HS2 Humanoid 素体が指定・または子階層に存在する場合は Phase 3 素体パイプラインを自動接続
            Hs2CharacterRigBinding rigBinding = GetComponent<Hs2CharacterRigBinding>();
            HumanoidStandardMotionDriver humanoidMotion = GetComponent<HumanoidStandardMotionDriver>();
            HumanoidLookAtIkController lookAtIk = GetComponent<HumanoidLookAtIkController>();

            Animator targetAnimator = _hs2CharacterAnimator != null
                ? _hs2CharacterAnimator
                : (rigBinding != null ? rigBinding.TargetAnimator : GetComponentInChildren<Animator>());

            if (targetAnimator != null && targetAnimator.isHuman)
            {
                CharacterRestPoseUtility.DisableConflictingThirdPartyLookAt(targetAnimator.gameObject);
                CharacterRestPoseUtility.ApplyRelaxedStandingArmPose(targetAnimator);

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
            DummyBodyMeshRenderer dummyBodyRenderer = null;

            Camera targetCam = ResolveOrCreateCamera();

            bool canEnableGpuPipeline = _enableGpuStrandPipeline
                                        && _strandExpandCompute != null
                                        && _hairRibbonShader != null;

            if (canEnableGpuPipeline)
            {
                ScalpMeshExtractor scalpExtractor = GetComponent<ScalpMeshExtractor>();
                baseHairController = GetOrAddComponent<ScalpBaseHairController>(gameObject);
                baseHairController.Configure(runner, rigBinding, scalpExtractor);

                strandExpand = GetOrAddComponent<StrandExpandController>(gameObject);
                strandExpand.Configure(runner, _strandExpandCompute, baseHairController);

                hairRenderer = GetOrAddComponent<BabinskiHairRenderer>(gameObject);
                hairRenderer.Configure(strandExpand, _hairRibbonShader, targetCam);
                if (_silhouetteBlackShader != null)
                {
                    hairRenderer.SetSilhouetteBlackShader(_silhouetteBlackShader);
                }
                if (rigBinding != null && rigBinding.HasResolvedBones)
                {
                    hairRenderer.SetCharacterRenderersForSilhouette(rigBinding.BodyRenderers);
                }

                hairTieRenderer = GetOrAddComponent<ProceduralHairTieRenderer>(gameObject);
                hairTieRenderer.Configure(runner, strandExpand, hairRenderer);
                hairTieRenderer.SetShaders(_mannequinLitShader, _silhouetteBlackShader);

                dummyBodyRenderer = GetOrAddComponent<DummyBodyMeshRenderer>(gameObject);
                dummyBodyRenderer.Configure(runner, hairRenderer, _mannequinLitShader, _silhouetteBlackShader);

                if (rigBinding != null && rigBinding.HasResolvedBones &&
                    rigBinding.TryRefreshMatchedCharacterHairAppearance(
                        out StudioHairAppearancePreset matchedHair,
                        out string matchedHairSource))
                {
                    StudioPresetBridge.ApplyHairAppearance(matchedHair, hairRenderer, hairTieRenderer);
                    Debug.Log(
                        $"[Babinski Bootstrap] Auto-matched hair color from '{matchedHairSource}': " +
                        $"Base=({matchedHair.BaseColor.R:F3}, {matchedHair.BaseColor.G:F3}, {matchedHair.BaseColor.B:F3}), " +
                        $"Tip=({matchedHair.TipColor.R:F3}, {matchedHair.TipColor.G:F3}, {matchedHair.TipColor.B:F3}), " +
                        $"Spec1=({matchedHair.PrimarySpecColor.R:F3}, {matchedHair.PrimarySpecColor.G:F3}, {matchedHair.PrimarySpecColor.B:F3}).",
                        this);
                }

                // GPU ヘア描画が有効な構成では背景色管理を BabinskiHairRenderer 側へ一本化し、ガイドロッドを非表示にする
                visualizer.ManageCameraBackground = false;
                visualizer.ShowGuideRods = false;
            }

            DebugOrbitCamera orbitCamera = null;
            if (targetCam != null)
            {
                visualizer.SetTargetCamera(targetCam);
                if (_attachOrbitCameraToMainCamera)
                {
                    orbitCamera = GetOrAddComponent<DebugOrbitCamera>(targetCam.gameObject);
                    orbitCamera.Configure(runner, hud);
                }
            }

            if (lookAtIk != null && rigBinding != null && rigBinding.HasResolvedBones)
            {
                lookAtIk.Configure(rigBinding, humanoidMotion, targetCam, hud, orbitCamera, runner);
            }

            stage2.Configure(runner, rigBinding, humanoidMotion, lookAtIk, orbitCamera, targetCam, hud);
            hud.Configure(runner, visualizer, orbitCamera, strandExpand, hairRenderer, baseHairController, hairTieRenderer, stage2, dummyBodyRenderer);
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
