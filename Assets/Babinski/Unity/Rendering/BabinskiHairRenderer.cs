using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// StrandExpandController が生成した RibbonPointGpu バッファを受け取り、
    /// URP 異方性ヘアシェーダ（BabinskiHair.shader）を用いて
    /// Graphics.RenderPrimitives / RenderPrimitivesIndirect でカメラ向きリボンを描画するレンダラ。
    ///
    /// グローバルフラグ _BabinskiSilhouetteMode とカメラ背景色（白）を連動させた
    /// 検証用・白黒シルエットモード切替も統括する（毎フレーム Zero-GC）。
    /// </summary>
    [DefaultExecutionOrder(230)]
    public sealed class BabinskiHairRenderer : MonoBehaviour
    {
        public const string DefaultShaderName = "Babinski/URP/HairRibbon";
        public const string SilhouetteBlackShaderName = "Babinski/URP/SilhouetteBlack";
        public const string GlobalSilhouettePropertyName = "_BabinskiSilhouetteMode";

        private static readonly int SilhouetteModeGlobalId = Shader.PropertyToID(GlobalSilhouettePropertyName);
        private static readonly int RibbonPointsId = Shader.PropertyToID("_BabinskiRibbonPoints");
        private static readonly int StrandSeedsId = Shader.PropertyToID("_BabinskiStrandSeeds");
        private static readonly int GuideNodesId = Shader.PropertyToID("_BabinskiGuideNodes");
        private static readonly int BundleSpineId = Shader.PropertyToID("_BabinskiBundleSpine");
        private static readonly int HasBundleSpineId = Shader.PropertyToID("_BabinskiHasBundleSpine");
        private static readonly int BundleSpineCountId = Shader.PropertyToID("_BabinskiBundleSpineCount");
        private static readonly int GuideRodCountId = Shader.PropertyToID("_BabinskiGuideRodCount");
        private static readonly int GuideNodesPerRodId = Shader.PropertyToID("_BabinskiGuideNodesPerRod");
        private static readonly int HasStrandMetaId = Shader.PropertyToID("_BabinskiHasStrandMeta");
        private static readonly int HeadCenterWsId = Shader.PropertyToID("_BabinskiHeadCenterWS");
        private static readonly int PointsPerStrandId = Shader.PropertyToID("_BabinskiPointsPerStrand");
        private static readonly int SegmentsPerStrandId = Shader.PropertyToID("_BabinskiSegmentsPerStrand");
        private static readonly int StrandStartOffsetId = Shader.PropertyToID("_BabinskiStrandStartOffset");
        private static readonly int ActiveStrandCountId = Shader.PropertyToID("_BabinskiActiveStrandCount");

        private static readonly int BaseColorId = Shader.PropertyToID("_BaseColor");
        private static readonly int TipColorId = Shader.PropertyToID("_TipColor");
        private static readonly int PrimarySpecColorId = Shader.PropertyToID("_PrimarySpecColor");
        private static readonly int SecondarySpecColorId = Shader.PropertyToID("_SecondarySpecColor");
        private static readonly int TransmissionColorId = Shader.PropertyToID("_TransmissionColor");
        private static readonly int MinPixelWidthId = Shader.PropertyToID("_MinPixelWidth");
        private static readonly int OpacityId = Shader.PropertyToID("_Opacity");
        private static readonly int WetnessId = Shader.PropertyToID("_Wetness");
        private static readonly int BundleNormalCohesionId = Shader.PropertyToID("_BundleNormalCohesion");
        private static readonly int CardSurfaceAlignId = Shader.PropertyToID("_CardSurfaceAlign");

        [Header("References")]
        [SerializeField] private StrandExpandController _expandController;
        [SerializeField] private Shader _hairShader;
        [SerializeField] private Material _hairMaterialOverride;
        [SerializeField] private Camera _targetCamera;

        [Header("Rendering Mode")]
        [SerializeField] private bool _renderEnabled = true;
        [SerializeField] private bool _useIndirectDraw = false;
        [SerializeField] private bool _castShadows = true;
        [SerializeField] private bool _receiveShadows = true;

        [Header("Hair Appearance")]
        [SerializeField] private Color _baseColor = new Color(0.09f, 0.065f, 0.055f, 1.0f);
        [SerializeField] private Color _tipColor = new Color(0.14f, 0.095f, 0.075f, 1.0f);
        [SerializeField] private Color _primarySpecColor = new Color(0.95f, 0.96f, 1.0f, 1.0f);
        [SerializeField] private Color _secondarySpecColor = new Color(0.85f, 0.62f, 0.48f, 1.0f);
        [SerializeField] private Color _transmissionColor = new Color(0.95f, 0.58f, 0.36f, 1.0f);
        [Range(0.25f, 3.0f)]
        [SerializeField] private float _minPixelWidth = 1.25f;
        [Range(0.1f, 1.0f)]
        [SerializeField] private float _opacity = 1.0f;

        [Header("Unified Bundle Card Shaping (#111)")]
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _bundleNormalCohesion = 0.78f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _cardSurfaceAlign = 0.72f;

        [Header("Wetness & Verification Mode")]
        [SerializeField] private bool _syncWetnessFromExpandController = true;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _wetnessOverride = 0.0f;
        [SerializeField] private bool _silhouetteMode = false;
        [SerializeField] private bool _syncCameraBackgroundOnSilhouette = true;
        [SerializeField] private Shader _silhouetteBlackShader;
        [SerializeField] private Renderer[] _characterRenderersForSilhouette;

        private Material _runtimeMaterial;
        private Material _silhouetteBlackMaterial;
        private Material[][] _savedCharacterMaterials;
        private bool _characterMaterialsOverridden;
        private MaterialPropertyBlock _propertyBlock;
        private GraphicsBuffer _indirectArgsBuffer;
        private NativeArray<GraphicsBuffer.IndirectDrawArgs> _indirectArgsStaging;
        private bool _silhouetteApplied;
        private bool _hasSavedCameraState;
        private Camera _overriddenCamera;
        private CameraClearFlags _savedClearFlags;
        private Color _savedBackgroundColor;

        public StrandExpandController ExpandController => _expandController;

        public bool RenderEnabled
        {
            get => _renderEnabled;
            set => _renderEnabled = value;
        }

        public bool UseIndirectDraw
        {
            get => _useIndirectDraw;
            set => _useIndirectDraw = value;
        }

        public bool CastShadows
        {
            get => _castShadows;
            set => _castShadows = value;
        }

        public bool ReceiveShadows
        {
            get => _receiveShadows;
            set => _receiveShadows = value;
        }

        /// <summary>
        /// 検証用・白黒シルエットモード（グローバルフラグ _BabinskiSilhouetteMode = 1.0 ＋白背景）。
        /// </summary>
        public bool SilhouetteMode
        {
            get => _silhouetteMode;
            set
            {
                if (_silhouetteMode != value)
                {
                    _silhouetteMode = value;
                    if (isActiveAndEnabled)
                    {
                        ApplySilhouetteModeGlobal();
                    }
                    else if (!_silhouetteMode)
                    {
                        RestoreAllSilhouetteOverrides();
                    }
                }
            }
        }

        public float Wetness
        {
            get => _syncWetnessFromExpandController && _expandController != null
                ? _expandController.Wetness
                : _wetnessOverride;
            set => _wetnessOverride = math.clamp(value, 0.0f, 1.0f);
        }

        public float MinPixelWidth
        {
            get => _minPixelWidth;
            set => _minPixelWidth = math.clamp(value, 0.25f, 3.0f);
        }

        public float Opacity
        {
            get => _opacity;
            set => _opacity = math.clamp(value, 0.1f, 1.0f);
        }

        public float BundleNormalCohesion
        {
            get => _bundleNormalCohesion;
            set => _bundleNormalCohesion = math.clamp(value, 0.0f, 1.0f);
        }

        public float CardSurfaceAlign
        {
            get => _cardSurfaceAlign;
            set => _cardSurfaceAlign = math.clamp(value, 0.0f, 1.0f);
        }

        public Color BaseColor
        {
            get => _baseColor;
            set => _baseColor = value;
        }

        public Color TipColor
        {
            get => _tipColor;
            set => _tipColor = value;
        }

        public Color PrimarySpecColor
        {
            get => _primarySpecColor;
            set => _primarySpecColor = value;
        }

        public Color SecondarySpecColor
        {
            get => _secondarySpecColor;
            set => _secondarySpecColor = value;
        }

        public Color TransmissionColor
        {
            get => _transmissionColor;
            set => _transmissionColor = value;
        }

        internal static Color ToShaderColor(Color srgbColor, ColorSpace activeColorSpace)
        {
            return activeColorSpace == ColorSpace.Linear ? srgbColor.linear : srgbColor;
        }

        internal static void ApplyColorsToPropertyBlock(
            MaterialPropertyBlock propertyBlock,
            Color baseColor,
            Color tipColor,
            Color primarySpecColor,
            Color secondarySpecColor,
            Color transmissionColor,
            ColorSpace activeColorSpace)
        {
            if (propertyBlock == null)
            {
                return;
            }

            // MaterialPropertyBlock.SetColor は Linear 環境で暗黙に sRGB->Linear 変換するため、
            // ToShaderColor で1回だけ変換した値を SetVector で直接アップロードして二重 Linear 化を防ぐ。
            propertyBlock.SetVector(BaseColorId, (Vector4)ToShaderColor(baseColor, activeColorSpace));
            propertyBlock.SetVector(TipColorId, (Vector4)ToShaderColor(tipColor, activeColorSpace));
            propertyBlock.SetVector(PrimarySpecColorId, (Vector4)ToShaderColor(primarySpecColor, activeColorSpace));
            propertyBlock.SetVector(SecondarySpecColorId, (Vector4)ToShaderColor(secondarySpecColor, activeColorSpace));
            propertyBlock.SetVector(TransmissionColorId, (Vector4)ToShaderColor(transmissionColor, activeColorSpace));
        }

        public void SetSilhouetteBlackShader(Shader shader)
        {
            if (_silhouetteBlackShader == shader)
            {
                return;
            }

            bool wasOverridden = _characterMaterialsOverridden;
            if (wasOverridden)
            {
                RestoreCharacterSilhouetteMaterials();
            }

            _silhouetteBlackShader = shader;
            if (_silhouetteBlackMaterial != null)
            {
                if (Application.isPlaying)
                {
                    Destroy(_silhouetteBlackMaterial);
                }
                else
                {
                    DestroyImmediate(_silhouetteBlackMaterial);
                }

                _silhouetteBlackMaterial = null;
            }

            if (wasOverridden && _silhouetteMode)
            {
                ApplyCharacterSilhouetteMaterials(true);
            }
        }

        public void Configure(
            StrandExpandController expandController,
            Shader hairShader = null,
            Camera targetCamera = null)
        {
            _expandController = expandController;
            if (hairShader != null)
            {
                _hairShader = hairShader;
                RebuildRuntimeMaterialIfNeeded(forceRecreate: true);
            }

            if (targetCamera != null)
            {
                SetTargetCamera(targetCamera);
            }
        }

        public void SetTargetCamera(Camera targetCamera)
        {
            if (_targetCamera == targetCamera && (!_silhouetteMode || _overriddenCamera == targetCamera))
            {
                return;
            }

            // シルエット ON 中に別カメラへ切り替える場合は、旧カメラを先に復元し、
            // 新カメラの現在状態をベースラインとして保存したうえで適用する（白背景の誤保存を防止）。
            if (_hasSavedCameraState && _overriddenCamera != targetCamera)
            {
                RestoreCameraBackground();
            }

            _targetCamera = targetCamera;

            if (isActiveAndEnabled && _silhouetteMode)
            {
                ApplySilhouetteModeGlobal();
            }
        }

        /// <summary>
        /// 白黒シルエットモード時に黒一色へ切り替える素体レンダラ配列を登録する（HS2 素体接続用）。
        /// </summary>
        public void SetCharacterRenderersForSilhouette(Renderer[] renderers)
        {
            RestoreCharacterSilhouetteMaterials();
            _characterRenderersForSilhouette = renderers;
            if (_silhouetteMode)
            {
                ApplyCharacterSilhouetteMaterials(true);
            }
        }

        /// <summary>
        /// 外部コンポーネントやテストからも白黒シルエットのグローバルフラグを直接制御できるユーティリティ。
        /// </summary>
        public static void SetGlobalSilhouetteFlag(bool enabled)
        {
            Shader.SetGlobalFloat(SilhouetteModeGlobalId, enabled ? 1.0f : 0.0f);
        }

        private void Awake()
        {
            if (_expandController == null)
            {
                _expandController = GetComponent<StrandExpandController>();
            }

            if (_targetCamera == null)
            {
                _targetCamera = Camera.main;
            }

            _propertyBlock = new MaterialPropertyBlock();
            EnsureIndirectBufferAllocated();
            RebuildRuntimeMaterialIfNeeded(forceRecreate: false);
        }

        private void OnEnable()
        {
            if (_silhouetteMode)
            {
                ApplySilhouetteModeGlobal();
            }
        }

        private void OnDisable()
        {
            RestoreAllSilhouetteOverrides();
        }

        private void OnValidate()
        {
            _minPixelWidth = math.clamp(_minPixelWidth, 0.25f, 3.0f);
            _opacity = math.clamp(_opacity, 0.1f, 1.0f);
            _bundleNormalCohesion = math.clamp(_bundleNormalCohesion, 0.0f, 1.0f);
            _cardSurfaceAlign = math.clamp(_cardSurfaceAlign, 0.0f, 1.0f);
            _wetnessOverride = math.clamp(_wetnessOverride, 0.0f, 1.0f);

            if (Application.isPlaying)
            {
                if (isActiveAndEnabled)
                {
                    ApplySilhouetteModeGlobal();
                }
                else
                {
                    RestoreAllSilhouetteOverrides();
                }
            }
        }

        private void LateUpdate()
        {
            if (!_renderEnabled || _expandController == null || !_expandController.HasValidOutput)
            {
                return;
            }

            Material activeMat = ResolveActiveMaterial();
            if (activeMat == null)
            {
                return;
            }

            int strandStartOffset = _expandController.RenderStrandStartOffset;
            int activeStrands = _expandController.TotalRenderedStrandCount;
            int segs = _expandController.SegmentsPerStrand;
            int ptsPerStrand = _expandController.PointsPerStrand;
            if (activeStrands <= 0 || segs <= 0)
            {
                return;
            }

            GraphicsBuffer ribbonBuffer = _expandController.RibbonPointBuffer;
            if (ribbonBuffer == null || !ribbonBuffer.IsValid())
            {
                return;
            }

            if (_propertyBlock == null)
            {
                _propertyBlock = new MaterialPropertyBlock();
            }

            _propertyBlock.SetBuffer(RibbonPointsId, ribbonBuffer);
            _propertyBlock.SetInt(PointsPerStrandId, ptsPerStrand);
            _propertyBlock.SetInt(SegmentsPerStrandId, segs);
            _propertyBlock.SetInt(StrandStartOffsetId, strandStartOffset);
            _propertyBlock.SetInt(ActiveStrandCountId, activeStrands);
            _propertyBlock.SetFloat(WetnessId, Wetness);

            GraphicsBuffer seedBuffer = _expandController.StrandSeedBuffer;
            GraphicsBuffer guideBuffer = _expandController.GuideNodeBuffer;
            int guideRodCount = _expandController.GuideRodCount;
            int guideNodesPerRod = _expandController.GuideNodesPerRod;
            bool hasMeta = seedBuffer != null && seedBuffer.IsValid() &&
                           guideBuffer != null && guideBuffer.IsValid() &&
                           guideRodCount > 0 && guideNodesPerRod >= 2;

            _propertyBlock.SetInt(HasStrandMetaId, hasMeta ? 1 : 0);
            if (hasMeta)
            {
                _propertyBlock.SetBuffer(StrandSeedsId, seedBuffer);
                _propertyBlock.SetBuffer(GuideNodesId, guideBuffer);
                _propertyBlock.SetInt(GuideRodCountId, guideRodCount);
                _propertyBlock.SetInt(GuideNodesPerRodId, guideNodesPerRod);
            }

            GraphicsBuffer spineBuffer = _expandController.BundleSpineBuffer;
            int spineCount = _expandController.BundleSpineNodeCount;
            bool hasSpine = spineBuffer != null && spineBuffer.IsValid() && spineCount >= 2;
            _propertyBlock.SetInt(HasBundleSpineId, hasSpine ? 1 : 0);
            if (hasSpine)
            {
                _propertyBlock.SetBuffer(BundleSpineId, spineBuffer);
                _propertyBlock.SetInt(BundleSpineCountId, spineCount);
            }

            float3 headCenterWs = float3.zero;
            if (_expandController.BaseHairController != null &&
                _expandController.BaseHairController.TryGetHeadCenterWorld(out float3 resolvedHeadCenter))
            {
                headCenterWs = resolvedHeadCenter;
            }
            else
            {
                Vector3 boundsCenter = _expandController.WorldBounds.center;
                headCenterWs = new float3(boundsCenter.x, boundsCenter.y, boundsCenter.z);
            }

            _propertyBlock.SetVector(HeadCenterWsId, new Vector4(headCenterWs.x, headCenterWs.y, headCenterWs.z, 1.0f));

            if (_hairMaterialOverride == null)
            {
                ApplyColorsToPropertyBlock(
                    _propertyBlock,
                    _baseColor,
                    _tipColor,
                    _primarySpecColor,
                    _secondarySpecColor,
                    _transmissionColor,
                    QualitySettings.activeColorSpace);
                _propertyBlock.SetFloat(MinPixelWidthId, _minPixelWidth);
                _propertyBlock.SetFloat(OpacityId, _opacity);
                _propertyBlock.SetFloat(BundleNormalCohesionId, _bundleNormalCohesion);
                _propertyBlock.SetFloat(CardSurfaceAlignId, _cardSurfaceAlign);
            }

            RenderParams renderParams = new RenderParams(activeMat)
            {
                worldBounds = _expandController.WorldBounds,
                matProps = _propertyBlock,
                shadowCastingMode = _castShadows ? ShadowCastingMode.On : ShadowCastingMode.Off,
                receiveShadows = _receiveShadows,
                layer = gameObject.layer
            };

            uint vertsPerStrand = (uint)(segs * 6);

            if (_useIndirectDraw)
            {
                EnsureIndirectBufferAllocated();
                _indirectArgsStaging[0] = new GraphicsBuffer.IndirectDrawArgs
                {
                    vertexCountPerInstance = vertsPerStrand,
                    instanceCount = (uint)activeStrands,
                    startVertex = 0u,
                    startInstance = 0u
                };
                _indirectArgsBuffer.SetData(_indirectArgsStaging);
                Graphics.RenderPrimitivesIndirect(renderParams, MeshTopology.Triangles, _indirectArgsBuffer);
            }
            else
            {
                Graphics.RenderPrimitives(renderParams, MeshTopology.Triangles, (int)vertsPerStrand, activeStrands);
            }
        }

        private void OnDestroy()
        {
            RestoreAllSilhouetteOverrides();

            if (_runtimeMaterial != null)
            {
                Destroy(_runtimeMaterial);
                _runtimeMaterial = null;
            }

            if (_silhouetteBlackMaterial != null)
            {
                Destroy(_silhouetteBlackMaterial);
                _silhouetteBlackMaterial = null;
            }

            if (_indirectArgsBuffer != null)
            {
                _indirectArgsBuffer.Release();
                _indirectArgsBuffer = null;
            }

            if (_indirectArgsStaging.IsCreated)
            {
                _indirectArgsStaging.Dispose();
            }
        }

        private Material ResolveActiveMaterial()
        {
            if (_hairMaterialOverride != null)
            {
                return _hairMaterialOverride;
            }

            if (_runtimeMaterial == null)
            {
                RebuildRuntimeMaterialIfNeeded(forceRecreate: false);
            }

            return _runtimeMaterial;
        }

        private void RebuildRuntimeMaterialIfNeeded(bool forceRecreate)
        {
            if (_hairMaterialOverride != null)
            {
                return;
            }

            if (!forceRecreate && _runtimeMaterial != null)
            {
                return;
            }

            if (_runtimeMaterial != null)
            {
                Destroy(_runtimeMaterial);
                _runtimeMaterial = null;
            }

            Shader shader = _hairShader != null ? _hairShader : Shader.Find(DefaultShaderName);
            if (shader != null)
            {
                _runtimeMaterial = new Material(shader)
                {
                    name = "BabinskiHairRuntimeMaterial",
                    hideFlags = HideFlags.HideAndDontSave
                };
            }
        }

        private void EnsureIndirectBufferAllocated()
        {
            if (_indirectArgsBuffer == null || !_indirectArgsBuffer.IsValid())
            {
                _indirectArgsBuffer = new GraphicsBuffer(
                    GraphicsBuffer.Target.IndirectArguments,
                    1,
                    GraphicsBuffer.IndirectDrawArgs.size);
            }

            if (!_indirectArgsStaging.IsCreated)
            {
                _indirectArgsStaging = new NativeArray<GraphicsBuffer.IndirectDrawArgs>(
                    1,
                    Allocator.Persistent,
                    NativeArrayOptions.ClearMemory);
            }
        }

        private void ApplySilhouetteModeGlobal()
        {
            if (!_silhouetteMode)
            {
                RestoreAllSilhouetteOverrides();
                return;
            }

            SetGlobalSilhouetteFlag(true);
            _silhouetteApplied = true;
            ApplyCharacterSilhouetteMaterials(true);

            if (!_syncCameraBackgroundOnSilhouette)
            {
                RestoreCameraBackground();
                return;
            }

            Camera cam = _targetCamera != null ? _targetCamera : Camera.main;
            if (cam == null)
            {
                return;
            }

            // 既に別カメラへオーバーライド済みなら旧カメラを復元してから新カメラへ切り替える
            if (_hasSavedCameraState && _overriddenCamera != cam)
            {
                RestoreCameraBackground();
            }

            // シルエット ON へ切り替える直前に現在のカメラ状態を保存（重複保存による白背景の上書きを防止）
            if (!_hasSavedCameraState)
            {
                _overriddenCamera = cam;
                _savedClearFlags = cam.clearFlags;
                _savedBackgroundColor = cam.backgroundColor;
                _hasSavedCameraState = true;
            }

            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = Color.white;
        }

        private void RestoreAllSilhouetteOverrides()
        {
            if (_silhouetteApplied)
            {
                SetGlobalSilhouetteFlag(false);
                _silhouetteApplied = false;
            }

            RestoreCharacterSilhouetteMaterials();
            RestoreCameraBackground();
        }

        private void RestoreCameraBackground()
        {
            // 未保存状態（OFF かつベースライン未保存）ではカメラ背景を変更しない no-op とする
            if (!_hasSavedCameraState)
            {
                return;
            }

            if (_overriddenCamera != null)
            {
                _overriddenCamera.clearFlags = _savedClearFlags;
                _overriddenCamera.backgroundColor = _savedBackgroundColor;
            }

            _overriddenCamera = null;
            _hasSavedCameraState = false;
        }

        private void ApplyCharacterSilhouetteMaterials(bool enableSilhouette)
        {
            if (_characterRenderersForSilhouette == null || _characterRenderersForSilhouette.Length == 0)
            {
                return;
            }

            if (enableSilhouette)
            {
                EnsureSilhouetteBlackMaterial();
                if (_silhouetteBlackMaterial == null)
                {
                    return;
                }

                if (!_characterMaterialsOverridden)
                {
                    _savedCharacterMaterials = new Material[_characterRenderersForSilhouette.Length][];
                    for (int i = 0; i < _characterRenderersForSilhouette.Length; i++)
                    {
                        Renderer rend = _characterRenderersForSilhouette[i];
                        if (rend == null)
                        {
                            continue;
                        }

                        Material[] original = rend.sharedMaterials;
                        _savedCharacterMaterials[i] = original;
                        Material[] blackMats = new Material[original.Length];
                        for (int m = 0; m < blackMats.Length; m++)
                        {
                            blackMats[m] = _silhouetteBlackMaterial;
                        }

                        rend.sharedMaterials = blackMats;
                    }

                    _characterMaterialsOverridden = true;
                }
            }
            else
            {
                RestoreCharacterSilhouetteMaterials();
            }
        }

        private void RestoreCharacterSilhouetteMaterials()
        {
            if (!_characterMaterialsOverridden || _characterRenderersForSilhouette == null || _savedCharacterMaterials == null)
            {
                return;
            }

            int count = math.min(_characterRenderersForSilhouette.Length, _savedCharacterMaterials.Length);
            for (int i = 0; i < count; i++)
            {
                Renderer rend = _characterRenderersForSilhouette[i];
                if (rend != null && _savedCharacterMaterials[i] != null)
                {
                    rend.sharedMaterials = _savedCharacterMaterials[i];
                }
            }

            _characterMaterialsOverridden = false;
        }

        private void EnsureSilhouetteBlackMaterial()
        {
            if (_silhouetteBlackMaterial != null)
            {
                return;
            }

            Shader shader = _silhouetteBlackShader != null
                ? _silhouetteBlackShader
                : Shader.Find(SilhouetteBlackShaderName);
            if (shader != null)
            {
                _silhouetteBlackMaterial = new Material(shader)
                {
                    name = "BabinskiSilhouetteBlackMaterial",
                    hideFlags = HideFlags.HideAndDontSave
                };
            }
        }
    }
}
