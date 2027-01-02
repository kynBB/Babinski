using System.Runtime.InteropServices;
using Babinski.Physics.Character;
using Babinski.Physics.Data;
using Babinski.Unity.Harness;
using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// 共通シード／リボンバッファにおけるベース髪・ポニーテール本体のディスパッチ範囲および単一描画範囲。
    /// シードおよびリボンバッファの配置は [0, allocatedBase) がベース髪、[allocatedBase, allocatedBase + maxStrands) が
    /// ポニーテール本体で固定される。
    /// </summary>
    public readonly struct StrandDispatchLayout
    {
        public readonly int BaseHairDispatchOffset;
        public readonly int BaseHairDispatchCount;
        public readonly int PonytailDispatchOffset;
        public readonly int PonytailDispatchCount;
        public readonly int RenderStartOffset;
        public readonly int RenderStrandCount;

        public StrandDispatchLayout(
            int baseHairDispatchOffset,
            int baseHairDispatchCount,
            int ponytailDispatchOffset,
            int ponytailDispatchCount,
            int renderStartOffset,
            int renderStrandCount)
        {
            BaseHairDispatchOffset = baseHairDispatchOffset;
            BaseHairDispatchCount = baseHairDispatchCount;
            PonytailDispatchOffset = ponytailDispatchOffset;
            PonytailDispatchCount = ponytailDispatchCount;
            RenderStartOffset = renderStartOffset;
            RenderStrandCount = renderStrandCount;
        }
    }

    /// <summary>
    /// CPU 物理層（PonytailSimulationRunner / PonytailState）から GPU へガイドロッドを転送し、
    /// StrandExpand.compute をディスパッチして高密度リボン頂点バッファ（RibbonPointGpu）を生成するコントローラ。
    ///
    /// 毛量スライダー（2,000〜12,000本）および湿り気スライダー変更時は
    /// 最大確保済みバッファの activeStrandCount / Uniform を更新するだけで
    /// GPU バッファ再確保ゼロ・毎フレーム GC Alloc ゼロを維持する。
    /// </summary>
    [DefaultExecutionOrder(220)]
    public sealed class StrandExpandController : MonoBehaviour
    {
        public const int MinActiveStrands = 2000;
        public const int MaxSupportedStrands = 12000;
        public const int MinSegmentsPerStrand = 32;
        public const int MaxSegmentsPerStrand = 40;

        private const int ThreadGroupSizeX = 64;
        private const string ExpandKernelName = "ExpandStrands";

        // キャッシュ済み Shader Property ID（毎フレームの文字列ハッシュ・GC を回避）
        private static readonly int GuideNodesId = Shader.PropertyToID("_GuideNodes");
        private static readonly int StrandSeedsId = Shader.PropertyToID("_StrandSeeds");
        private static readonly int RibbonPointsId = Shader.PropertyToID("_RibbonPoints");
        private static readonly int BundleSpineId = Shader.PropertyToID("_BundleSpine");

        private static readonly int StrandStartOffsetId = Shader.PropertyToID("_StrandStartOffset");
        private static readonly int ActiveStrandCountId = Shader.PropertyToID("_ActiveStrandCount");
        private static readonly int GuideRodCountId = Shader.PropertyToID("_GuideRodCount");
        private static readonly int GuideNodesPerRodId = Shader.PropertyToID("_GuideNodesPerRod");
        private static readonly int BundleSpineNodeCountId = Shader.PropertyToID("_BundleSpineNodeCount");
        private static readonly int SegmentsPerStrandId = Shader.PropertyToID("_SegmentsPerStrand");
        private static readonly int PointsPerStrandId = Shader.PropertyToID("_PointsPerStrand");

        private static readonly int WetnessId = Shader.PropertyToID("_Wetness");
        private static readonly int BundleRadiusScaleId = Shader.PropertyToID("_BundleRadiusScale");
        private static readonly int ClumpStrengthId = Shader.PropertyToID("_ClumpStrength");
        private static readonly int WaveAmplitudeId = Shader.PropertyToID("_WaveAmplitude");
        private static readonly int WaveFrequencyId = Shader.PropertyToID("_WaveFrequency");
        private static readonly int FlyawayOffsetScaleId = Shader.PropertyToID("_FlyawayOffsetScale");
        private static readonly int FlyawayWaveMultiplierId = Shader.PropertyToID("_FlyawayWaveMultiplier");
        private static readonly int BaseRibbonWidthId = Shader.PropertyToID("_BaseRibbonWidth");
        private static readonly int TipWidthRatioId = Shader.PropertyToID("_TipWidthRatio");
        private static readonly int WidthDensityScaleId = Shader.PropertyToID("_WidthDensityScale");
        private static readonly int BundleCohesionStrengthId = Shader.PropertyToID("_BundleCohesionStrength");
        private static readonly int CardShellWidthScaleId = Shader.PropertyToID("_CardShellWidthScale");
        private static readonly int TipConvergenceId = Shader.PropertyToID("_TipConvergence");

        [Header("References")]
        [SerializeField] private PonytailSimulationRunner _runner;
        [SerializeField] private ComputeShader _expandComputeShader;
        [SerializeField] private ScalpBaseHairController _baseHairController;

        [Header("Strand Capacity & Resolution (Allocated Once)")]
        [Range(MinActiveStrands, MaxSupportedStrands)]
        [SerializeField] private int _maxStrandCount = MaxSupportedStrands;
        [Range(MinActiveStrands, MaxSupportedStrands)]
        [SerializeField] private int _activeStrandCount = 8000;
        [Range(MinSegmentsPerStrand, MaxSegmentsPerStrand)]
        [SerializeField] private int _segmentsPerStrand = 32;

        [Header("Procedural Hair Texture (SI Units)")]
        [Range(0.5f, 2.5f)]
        [SerializeField] private float _bundleRadiusScale = 1.10f;
        [Range(0.0f, 3.0f)]
        [SerializeField] private float _clumpStrength = 1.18f;
        [Range(0.0f, 0.015f)]
        [SerializeField] private float _waveAmplitudeMeters = 0.0020f;
        [Range(0.5f, 6.0f)]
        [SerializeField] private float _waveFrequencyCycles = 2.4f;
        [Range(0.03f, 0.06f)]
        [SerializeField] private float _flyawayRatio = 0.045f;
        [Range(0.0f, 1.5f)]
        [SerializeField] private float _flyawayOffsetScale = 0.18f;
        [Range(1.0f, 3.0f)]
        [SerializeField] private float _flyawayWaveMultiplier = 1.45f;

        [Header("Ribbon Width (SI Units)")]
        [Range(0.0004f, 0.0040f)]
        [SerializeField] private float _baseRibbonWidthMeters = 0.0026f;
        [Range(0.05f, 0.80f)]
        [SerializeField] private float _tipWidthRatio = 0.16f;

        [Header("Unified Bundle Card Shaping (#111)")]
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _bundleCohesionStrength = 0.66f;
        [Range(0.5f, 3.0f)]
        [SerializeField] private float _cardShellWidthScale = 1.48f;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _tipConvergence = 0.56f;

        [Header("Wetness Sync")]
        [SerializeField] private bool _syncWetnessFromRunner = true;
        [Range(0.0f, 1.0f)]
        [SerializeField] private float _wetnessOverride = 0.0f;

        private GraphicsBuffer _guideNodeBuffer;
        private GraphicsBuffer _strandSeedBuffer;
        private GraphicsBuffer _ribbonPointBuffer;
        private GraphicsBuffer _bundleSpineBuffer;
        private NativeArray<GuideNodeGpu> _guideNodeStaging;
        private NativeArray<BundleSpineNodeGpu> _bundleSpineStaging;

        private int _expandKernel = -1;
        private int _allocatedGuideNodeCount;
        private int _allocatedRodCount;
        private int _allocatedBaseGuideCount;
        private int _allocatedScalpGuideCount;
        private int _allocatedBangsGuideCount;
        private int _allocatedNodesPerRod;
        private int _allocatedBaseStrandCount;
        private int _allocatedScalpStrandCount;
        private int _allocatedBangsStrandCount;
        private int _allocatedMaxStrands;
        private int _allocatedPointsPerStrand;
        private float _allocatedFlyawayRatio;
        private int _bufferReallocationCount;
        private Bounds _worldBounds = new Bounds(new Vector3(0.0f, 1.25f, 0.0f), new Vector3(2.0f, 2.0f, 2.0f));
        private bool _hasValidOutput;
        private bool _hasValidBundleSpine;

        public PonytailSimulationRunner Runner => _runner;
        public ComputeShader ExpandComputeShader => _expandComputeShader;
        public ScalpBaseHairController BaseHairController => _baseHairController;
        public GraphicsBuffer GuideNodeBuffer => _guideNodeBuffer;
        public GraphicsBuffer StrandSeedBuffer => _strandSeedBuffer;
        public GraphicsBuffer RibbonPointBuffer => _ribbonPointBuffer;
        public GraphicsBuffer BundleSpineBuffer => _bundleSpineBuffer;
        public int BundleSpineNodeCount => _allocatedNodesPerRod;

        public int MaxStrandCount => _allocatedMaxStrands > 0 ? _allocatedMaxStrands : math.clamp(_maxStrandCount, MinActiveStrands, MaxSupportedStrands);

        /// <summary>現在有効な頭頂部ベース髪ストランド本数（バッファ先頭 [0, BaseHairStrandCount) を占有）。</summary>
        public int BaseHairStrandCount => (_baseHairController != null && _baseHairController.EnableBaseHair && _allocatedBaseGuideCount > 0) ? _allocatedBaseStrandCount : 0;

        /// <summary>
        /// 共通シード／リボンバッファにおけるポニーテール本体の固定開始オフセット。
        /// シード配置は [0, _allocatedBaseStrandCount) がベース髪、[_allocatedBaseStrandCount, +MaxStrandCount) がポニーテールで固定のため、
        /// ベース髪の有効・無効によらず常に _allocatedBaseStrandCount を返す。
        /// </summary>
        public int StrandStartOffset => _allocatedBaseStrandCount;

        /// <summary>
        /// BabinskiHairRenderer が単一ドローコールで連続描画するストランド領域の開始オフセット。
        /// ベース髪有効時は [0, BaseHairStrandCount + ActiveStrandCount) を一括描画するため 0、
        /// 無効時はポニーテール領域 [StrandStartOffset, StrandStartOffset + ActiveStrandCount) のみ描画するため StrandStartOffset を返す。
        /// </summary>
        public int RenderStrandStartOffset => BaseHairStrandCount > 0 ? 0 : _allocatedBaseStrandCount;

        public int TotalRenderedStrandCount => BaseHairStrandCount + ActiveStrandCount;

        /// <summary>
        /// 確保済みベース髪本数・ガイド数・有効状態・毛量から、ベース髪／ポニーテールの各ディスパッチ範囲と
        /// 単一ドローコール描画範囲を決定論的に算出する（純粋関数・Zero-GC）。
        /// </summary>
        public static StrandDispatchLayout ComputeDispatchLayout(
            int allocatedBaseStrandCount,
            int allocatedBaseGuideCount,
            bool baseHairEnabled,
            int activePonytailStrands,
            int maxPonytailStrands)
        {
            int safeAllocatedBase = math.max(0, allocatedBaseStrandCount);
            int safeMaxPonytail = math.max(0, maxPonytailStrands);
            int safeActivePonytail = math.clamp(activePonytailStrands, 0, safeMaxPonytail);
            int activeBase = (baseHairEnabled && allocatedBaseGuideCount > 0) ? safeAllocatedBase : 0;

            int ponytailStartOffset = safeAllocatedBase;
            int renderStartOffset = activeBase > 0 ? 0 : ponytailStartOffset;
            int renderStrandCount = activeBase + safeActivePonytail;

            return new StrandDispatchLayout(
                baseHairDispatchOffset: 0,
                baseHairDispatchCount: activeBase,
                ponytailDispatchOffset: ponytailStartOffset,
                ponytailDispatchCount: safeActivePonytail,
                renderStartOffset: renderStartOffset,
                renderStrandCount: renderStrandCount);
        }

        public StrandDispatchLayout GetCurrentDispatchLayout()
        {
            return ComputeDispatchLayout(
                _allocatedBaseStrandCount,
                _allocatedBaseGuideCount,
                _baseHairController != null && _baseHairController.EnableBaseHair,
                ActiveStrandCount,
                MaxStrandCount);
        }

        public int GuideRodCount => _allocatedRodCount + _allocatedBaseGuideCount;
        public int GuideNodesPerRod => _allocatedNodesPerRod;
        public int SegmentsPerStrand => math.clamp(_segmentsPerStrand, MinSegmentsPerStrand, MaxSegmentsPerStrand);
        public int PointsPerStrand => SegmentsPerStrand + 1;
        public Bounds WorldBounds => _worldBounds;
        public bool HasValidOutput => _hasValidOutput && _ribbonPointBuffer != null && _ribbonPointBuffer.IsValid();

        /// <summary>バッファ再確保回数（毛量・湿り気変更時に増えないことの監査用）。</summary>
        public int BufferReallocationCount => _bufferReallocationCount;

        /// <summary>
        /// 実行中の描画ストランド本数（2,000〜12,000）。
        /// 変更しても GPU バッファの再確保および GC Alloc を一切発生させない。
        /// </summary>
        public int ActiveStrandCount
        {
            get => math.clamp(_activeStrandCount, MinActiveStrands, MaxStrandCount);
            set
            {
                int clamped = math.clamp(value, MinActiveStrands, MaxStrandCount);
                _activeStrandCount = clamped;
                if (_runner != null)
                {
                    _runner.TieDiskRadiusMeters = HairTieGeometry.ComputeBundleDiskRadiusMeters(clamped);
                }
            }
        }

        /// <summary>
        /// 現在の湿り気値 w in [0, 1]。Runner 同期有効時は Runner.Wetness を参照する。
        /// </summary>
        public float Wetness
        {
            get => _syncWetnessFromRunner && _runner != null ? _runner.Wetness : _wetnessOverride;
            set
            {
                float clamped = math.clamp(value, 0.0f, 1.0f);
                _wetnessOverride = clamped;
                if (_syncWetnessFromRunner && _runner != null)
                {
                    _runner.Wetness = clamped;
                }
            }
        }

        public float ClumpStrength
        {
            get => _clumpStrength;
            set => _clumpStrength = math.clamp(value, 0.0f, 3.0f);
        }

        public float WaveAmplitudeMeters
        {
            get => _waveAmplitudeMeters;
            set => _waveAmplitudeMeters = math.clamp(value, 0.0f, 0.015f);
        }

        public float BaseRibbonWidthMeters
        {
            get => _baseRibbonWidthMeters;
            set => _baseRibbonWidthMeters = math.clamp(value, 0.0004f, 0.0040f);
        }

        public float BundleCohesionStrength
        {
            get => _bundleCohesionStrength;
            set => _bundleCohesionStrength = math.clamp(value, 0.0f, 1.0f);
        }

        public float CardShellWidthScale
        {
            get => _cardShellWidthScale;
            set => _cardShellWidthScale = math.clamp(value, 0.5f, 3.0f);
        }

        public float TipConvergence
        {
            get => _tipConvergence;
            set => _tipConvergence = math.clamp(value, 0.0f, 1.0f);
        }

        public void Configure(
            PonytailSimulationRunner runner,
            ComputeShader expandComputeShader = null,
            ScalpBaseHairController baseHairController = null)
        {
            _runner = runner;
            if (expandComputeShader != null)
            {
                _expandComputeShader = expandComputeShader;
                _expandKernel = -1;
            }

            if (baseHairController != null)
            {
                _baseHairController = baseHairController;
            }
        }

        private void Awake()
        {
            if (_runner == null)
            {
                _runner = GetComponent<PonytailSimulationRunner>();
            }

            if (_baseHairController == null)
            {
                _baseHairController = GetComponent<ScalpBaseHairController>();
            }

            SanitizeSerializedParameters();
            VerifyStructStrides();
        }

        private void OnValidate()
        {
            SanitizeSerializedParameters();
        }

        private void LateUpdate()
        {
            ExecuteExpand();
        }

        private void OnDestroy()
        {
            ReleaseBuffers();
        }

        /// <summary>
        /// 現在の PonytailState を GPU へ転送し、Compute Shader でリボン頂点群を展開する（Zero-GC）。
        /// </summary>
        public bool ExecuteExpand()
        {
            if (_runner == null || _runner.State == null || !_runner.State.IsCreated || _expandComputeShader == null)
            {
                _hasValidOutput = false;
                return false;
            }

            PonytailState state = _runner.State;
            int baseGuideCount = 0;
            if (_baseHairController != null)
            {
                baseGuideCount = _baseHairController.EnsureGuideCurvesUpToDate(state.NodesPerRod);
            }

            if (!EnsureBuffersAllocated(state, baseGuideCount))
            {
                _hasValidOutput = false;
                return false;
            }

            if (_expandKernel < 0)
            {
                _expandKernel = _expandComputeShader.FindKernel(ExpandKernelName);
            }

            UploadGuideNodesAndUpdateBoundsZeroGc(state, baseGuideCount);
            DispatchCompute(state, baseGuideCount);

            _hasValidOutput = true;
            return true;
        }

        private bool EnsureBuffersAllocated(PonytailState state, int baseGuideCount)
        {
            int targetRodCount = state.RodCount;
            int targetBaseGuideCount = math.max(0, baseGuideCount);
            int targetScalpGuideCount = (_baseHairController != null && targetBaseGuideCount > 0)
                ? math.clamp(_baseHairController.ScalpCapCurveCount, 0, targetBaseGuideCount)
                : 0;
            int targetBangsGuideCount = math.max(0, targetBaseGuideCount - targetScalpGuideCount);
            int targetNodesPerRod = state.NodesPerRod;
            int targetGuideNodes = (targetRodCount + targetBaseGuideCount) * targetNodesPerRod;
            int targetScalpStrands = (_baseHairController != null && targetScalpGuideCount > 0)
                ? _baseHairController.ConfiguredScalpCapStrandCount
                : 0;
            int targetBangsStrands = (_baseHairController != null && targetBangsGuideCount > 0)
                ? _baseHairController.ConfiguredFrontBangsStrandCount
                : 0;
            int targetBaseStrands = targetScalpStrands + targetBangsStrands;
            int targetMaxStrands = math.clamp(_maxStrandCount, MinActiveStrands, MaxSupportedStrands);
            int targetTotalStrandCapacity = targetBaseStrands + targetMaxStrands;
            int targetPointsPerStrand = PointsPerStrand;
            float targetFlyaway = math.clamp(_flyawayRatio, 0.03f, 0.06f);

            bool guideLayoutChanged = _guideNodeBuffer == null || !_guideNodeBuffer.IsValid() ||
                                      _allocatedGuideNodeCount != targetGuideNodes ||
                                      _allocatedRodCount != targetRodCount ||
                                      _allocatedBaseGuideCount != targetBaseGuideCount ||
                                      _allocatedScalpGuideCount != targetScalpGuideCount ||
                                      _allocatedBangsGuideCount != targetBangsGuideCount ||
                                      _allocatedNodesPerRod != targetNodesPerRod;

            bool strandCapacityChanged = _strandSeedBuffer == null || !_strandSeedBuffer.IsValid() ||
                                         _ribbonPointBuffer == null || !_ribbonPointBuffer.IsValid() ||
                                         _allocatedBaseStrandCount != targetBaseStrands ||
                                         _allocatedScalpStrandCount != targetScalpStrands ||
                                         _allocatedBangsStrandCount != targetBangsStrands ||
                                         _allocatedMaxStrands != targetMaxStrands ||
                                         _allocatedPointsPerStrand != targetPointsPerStrand;

            bool seedContentChanged = guideLayoutChanged || strandCapacityChanged ||
                                      math.abs(_allocatedFlyawayRatio - targetFlyaway) > 1e-4f;

            if (!seedContentChanged)
            {
                return true;
            }

            if (guideLayoutChanged)
            {
                if (_guideNodeBuffer != null)
                {
                    _guideNodeBuffer.Release();
                    _guideNodeBuffer = null;
                }

                if (_bundleSpineBuffer != null)
                {
                    _bundleSpineBuffer.Release();
                    _bundleSpineBuffer = null;
                }

                if (_guideNodeStaging.IsCreated)
                {
                    _guideNodeStaging.Dispose();
                }

                if (_bundleSpineStaging.IsCreated)
                {
                    _bundleSpineStaging.Dispose();
                }

                _guideNodeBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, targetGuideNodes, GuideNodeGpu.StrideBytes);
                _bundleSpineBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, math.max(1, targetNodesPerRod), BundleSpineNodeGpu.StrideBytes);
                _guideNodeStaging = new NativeArray<GuideNodeGpu>(targetGuideNodes, Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
                _bundleSpineStaging = new NativeArray<BundleSpineNodeGpu>(math.max(1, targetNodesPerRod), Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
                _allocatedGuideNodeCount = targetGuideNodes;
                _allocatedRodCount = targetRodCount;
                _allocatedBaseGuideCount = targetBaseGuideCount;
                _allocatedScalpGuideCount = targetScalpGuideCount;
                _allocatedBangsGuideCount = targetBangsGuideCount;
                _allocatedNodesPerRod = targetNodesPerRod;
                _bufferReallocationCount++;
            }

            if (strandCapacityChanged)
            {
                if (_strandSeedBuffer != null)
                {
                    _strandSeedBuffer.Release();
                    _strandSeedBuffer = null;
                }

                if (_ribbonPointBuffer != null)
                {
                    _ribbonPointBuffer.Release();
                    _ribbonPointBuffer = null;
                }

                _strandSeedBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, targetTotalStrandCapacity, StrandSeedGpu.StrideBytes);
                _ribbonPointBuffer = new GraphicsBuffer(
                    GraphicsBuffer.Target.Structured,
                    targetTotalStrandCapacity * targetPointsPerStrand,
                    RibbonPointGpu.StrideBytes);

                _allocatedBaseStrandCount = targetBaseStrands;
                _allocatedScalpStrandCount = targetScalpStrands;
                _allocatedBangsStrandCount = targetBangsStrands;
                _allocatedMaxStrands = targetMaxStrands;
                _allocatedPointsPerStrand = targetPointsPerStrand;
                _activeStrandCount = math.clamp(_activeStrandCount, MinActiveStrands, _allocatedMaxStrands);
                _bufferReallocationCount++;
            }

            if (seedContentChanged)
            {
                NativeArray<StrandSeedGpu> tempSeeds = new NativeArray<StrandSeedGpu>(
                    _allocatedBaseStrandCount + _allocatedMaxStrands,
                    Allocator.Temp,
                    NativeArrayOptions.UninitializedMemory);
                try
                {
                    if (_allocatedScalpStrandCount > 0 && _baseHairController != null)
                    {
                        StrandSeedGenerator.GenerateScalpBaseSeeds(
                            tempSeeds,
                            0,
                            _allocatedScalpStrandCount,
                            state.RodCount,
                            _baseHairController.GetActiveScalpSamples());
                    }

                    if (_allocatedBangsStrandCount > 0 && _allocatedBangsGuideCount > 0)
                    {
                        StrandSeedGenerator.GenerateFrontBangsSeedsSlice(
                            tempSeeds,
                            _allocatedScalpStrandCount,
                            _allocatedBangsStrandCount,
                            state.RodCount + _allocatedScalpGuideCount,
                            _allocatedBangsGuideCount);
                    }

                    StrandSeedGenerator.GeneratePonytailSeedsSlice(
                        tempSeeds,
                        _allocatedBaseStrandCount,
                        _allocatedMaxStrands,
                        state.RodCount,
                        state.DefaultRodRootOffsets,
                        targetFlyaway);

                    _strandSeedBuffer.SetData(tempSeeds);
                    _allocatedFlyawayRatio = targetFlyaway;
                }
                finally
                {
                    tempSeeds.Dispose();
                }
            }

            return true;
        }

        /// <summary>
        /// ガイドロッド群から Cauchy 型減衰重み 1/(1+d/0.08) による外れ値耐性のある毛束中心線（Bundle Spine）を Zero-GC で算出する。
        /// 肩で分かれた単独ロッドに引きずられず、主流の毛束軸・RMS 半径・拡散度を返す。
        /// 入力無効または出力長不足の場合は false を返す。
        /// </summary>
        public static bool ComputeBundleSpineZeroGc(PonytailState state, NativeArray<BundleSpineNodeGpu> outputSpine)
        {
            if (state == null || !state.IsCreated || !outputSpine.IsCreated)
            {
                return false;
            }

            int rodCount = state.RodCount;
            int nodesPerRod = state.NodesPerRod;
            if (rodCount <= 0 || nodesPerRod <= 0 || outputSpine.Length < nodesPerRod)
            {
                return false;
            }

            float restRadius = math.max(0.018f, state.MaxCollisionRadius * 2.2f);
            float invRodCount = 1.0f / rodCount;

            for (int i = 0; i < nodesPerRod; i++)
            {
                float3 rawMean = float3.zero;
                for (int r = 0; r < rodCount; r++)
                {
                    rawMean += state.Positions[state.GetNodeIndex(r, i)];
                }

                rawMean *= invRodCount;

                float3 weightedSum = float3.zero;
                float weightTotal = 0.0f;
                for (int r = 0; r < rodCount; r++)
                {
                    float3 p = state.Positions[state.GetNodeIndex(r, i)];
                    float dist = math.length(p - rawMean);
                    float w = 1.0f / (1.0f + dist / 0.08f);
                    weightedSum += p * w;
                    weightTotal += w;
                }

                float3 center = weightTotal > 1e-6f ? (weightedSum / weightTotal) : rawMean;

                float weightedDistSq = 0.0f;
                float weightTotalDist = 0.0f;
                for (int r = 0; r < rodCount; r++)
                {
                    float3 p = state.Positions[state.GetNodeIndex(r, i)];
                    float3 d = p - center;
                    float dist = math.length(d);
                    float w = 1.0f / (1.0f + dist / 0.08f);
                    weightedDistSq += w * math.dot(d, d);
                    weightTotalDist += w;
                }

                float rmsRadius = math.max(0.008f, weightTotalDist > 1e-6f ? math.sqrt(weightedDistSq / weightTotalDist) : 0.008f);
                float spread = math.clamp((rmsRadius - restRadius) / 0.06f, 0.0f, 1.5f);

                outputSpine[i] = new BundleSpineNodeGpu
                {
                    Center = center,
                    Radius = rmsRadius,
                    Tangent = new float3(0.0f, -1.0f, 0.0f),
                    Spread = spread
                };
            }

            float3 fallbackTangent = new float3(0.0f, -1.0f, 0.0f);
            for (int i = 0; i < nodesPerRod; i++)
            {
                float3 diff;
                if (nodesPerRod < 2)
                {
                    diff = fallbackTangent;
                }
                else if (i == 0)
                {
                    diff = outputSpine[1].Center - outputSpine[0].Center;
                }
                else if (i == nodesPerRod - 1)
                {
                    diff = outputSpine[nodesPerRod - 1].Center - outputSpine[nodesPerRod - 2].Center;
                }
                else
                {
                    diff = outputSpine[i + 1].Center - outputSpine[i - 1].Center;
                }

                float3 tangent = math.normalizesafe(diff, fallbackTangent);
                fallbackTangent = tangent;

                BundleSpineNodeGpu node = outputSpine[i];
                node.Tangent = tangent;
                outputSpine[i] = node;
            }

            return true;
        }

        private void UploadGuideNodesAndUpdateBoundsZeroGc(PonytailState state, int baseGuideCount)
        {
            int rodCount = state.RodCount;
            int nodesPerRod = state.NodesPerRod;
            int segsPerRod = state.SegmentsPerRod;

            float3 minPos = new float3(float.PositiveInfinity);
            float3 maxPos = new float3(float.NegativeInfinity);

            for (int r = 0; r < rodCount; r++)
            {
                for (int i = 0; i < nodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(r, i);
                    quaternion nodeRot;

                    if (i == 0)
                    {
                        nodeRot = state.Orientations[state.GetSegmentIndex(r, 0)];
                    }
                    else if (i >= segsPerRod)
                    {
                        nodeRot = state.Orientations[state.GetSegmentIndex(r, segsPerRod - 1)];
                    }
                    else
                    {
                        quaternion qPrev = state.Orientations[state.GetSegmentIndex(r, i - 1)];
                        quaternion qNext = state.Orientations[state.GetSegmentIndex(r, i)];
                        float4 qNextVal = math.dot(qPrev.value, qNext.value) < 0.0f ? -qNext.value : qNext.value;
                        nodeRot = math.normalizesafe(new quaternion(qPrev.value + qNextVal));
                    }

                    float3 p = state.Positions[nodeIdx];
                    _guideNodeStaging[nodeIdx] = new GuideNodeGpu
                    {
                        Position = p,
                        Radius = state.CollisionRadii[nodeIdx],
                        Rotation = nodeRot.value
                    };

                    minPos = math.min(minPos, p);
                    maxPos = math.max(maxPos, p);
                }
            }

            _hasValidBundleSpine = false;
            if (_bundleSpineBuffer != null && _bundleSpineBuffer.IsValid() && _bundleSpineStaging.IsCreated)
            {
                if (ComputeBundleSpineZeroGc(state, _bundleSpineStaging))
                {
                    _bundleSpineBuffer.SetData(_bundleSpineStaging, 0, 0, nodesPerRod);
                    _hasValidBundleSpine = true;
                }
            }

            int totalGuideNodes = state.TotalNodeCount;
            if (baseGuideCount > 0 && _baseHairController != null && _baseHairController.HasValidCurves)
            {
                _baseHairController.WriteWorldGuideNodesZeroGc(
                    _guideNodeStaging,
                    state.TotalNodeCount,
                    ref minPos,
                    ref maxPos);
                totalGuideNodes += baseGuideCount * nodesPerRod;
            }

            _guideNodeBuffer.SetData(_guideNodeStaging, 0, 0, totalGuideNodes);

            float margin = math.max(0.08f, state.MaxCollisionRadius * _bundleRadiusScale * 2.5f + _waveAmplitudeMeters * 4.0f);
            float3 center = 0.5f * (minPos + maxPos);
            float3 size = (maxPos - minPos) + new float3(margin * 2.0f);
            _worldBounds = new Bounds(
                new Vector3(center.x, center.y, center.z),
                new Vector3(size.x, size.y, size.z));
        }

        private void DispatchCompute(PonytailState state, int baseGuideCount)
        {
            StrandDispatchLayout layout = GetCurrentDispatchLayout();
            int activePonytailStrands = layout.PonytailDispatchCount;
            int segs = SegmentsPerStrand;
            int pts = PointsPerStrand;
            float wetness = Wetness;

            // 毛量スライダーに応じてリボン幅を緩やかに補正し、2,000〜12,000 本の視認性を両立
            float widthDensityScale = math.clamp(math.sqrt(8000.0f / math.max(1, activePonytailStrands)), 0.84f, 1.45f);

            _expandComputeShader.SetBuffer(_expandKernel, GuideNodesId, _guideNodeBuffer);
            _expandComputeShader.SetBuffer(_expandKernel, StrandSeedsId, _strandSeedBuffer);
            _expandComputeShader.SetBuffer(_expandKernel, RibbonPointsId, _ribbonPointBuffer);
            if (_hasValidBundleSpine && _bundleSpineBuffer != null && _bundleSpineBuffer.IsValid())
            {
                _expandComputeShader.SetBuffer(_expandKernel, BundleSpineId, _bundleSpineBuffer);
                _expandComputeShader.SetInt(BundleSpineNodeCountId, state.NodesPerRod);
            }
            else
            {
                _expandComputeShader.SetInt(BundleSpineNodeCountId, 0);
            }

            _expandComputeShader.SetInt(GuideRodCountId, state.RodCount + baseGuideCount);
            _expandComputeShader.SetInt(GuideNodesPerRodId, state.NodesPerRod);
            _expandComputeShader.SetInt(SegmentsPerStrandId, segs);
            _expandComputeShader.SetInt(PointsPerStrandId, pts);

            _expandComputeShader.SetFloat(WetnessId, wetness);
            _expandComputeShader.SetFloat(BundleRadiusScaleId, _bundleRadiusScale);
            _expandComputeShader.SetFloat(ClumpStrengthId, _clumpStrength);
            _expandComputeShader.SetFloat(WaveAmplitudeId, _waveAmplitudeMeters);
            _expandComputeShader.SetFloat(WaveFrequencyId, _waveFrequencyCycles);
            _expandComputeShader.SetFloat(FlyawayOffsetScaleId, _flyawayOffsetScale);
            _expandComputeShader.SetFloat(FlyawayWaveMultiplierId, _flyawayWaveMultiplier);
            _expandComputeShader.SetFloat(BaseRibbonWidthId, _baseRibbonWidthMeters);
            _expandComputeShader.SetFloat(TipWidthRatioId, _tipWidthRatio);
            _expandComputeShader.SetFloat(WidthDensityScaleId, widthDensityScale);
            _expandComputeShader.SetFloat(BundleCohesionStrengthId, _bundleCohesionStrength);
            _expandComputeShader.SetFloat(CardShellWidthScaleId, _cardShellWidthScale);
            _expandComputeShader.SetFloat(TipConvergenceId, _tipConvergence);

            // 1. 頭頂部ベース髪領域 [0, BaseHairDispatchCount) をオフセット 0 で展開（有効時のみ）
            if (layout.BaseHairDispatchCount > 0)
            {
                _expandComputeShader.SetInt(StrandStartOffsetId, layout.BaseHairDispatchOffset);
                _expandComputeShader.SetInt(ActiveStrandCountId, layout.BaseHairDispatchCount);
                int baseGroupsX = (layout.BaseHairDispatchCount + ThreadGroupSizeX - 1) / ThreadGroupSizeX;
                _expandComputeShader.Dispatch(_expandKernel, baseGroupsX, 1, 1);
            }

            // 2. ポニーテール本体領域 [StrandStartOffset, StrandStartOffset + ActiveStrandCount) を固定オフセットで展開
            if (layout.PonytailDispatchCount > 0)
            {
                _expandComputeShader.SetInt(StrandStartOffsetId, layout.PonytailDispatchOffset);
                _expandComputeShader.SetInt(ActiveStrandCountId, layout.PonytailDispatchCount);
                int ponytailGroupsX = (layout.PonytailDispatchCount + ThreadGroupSizeX - 1) / ThreadGroupSizeX;
                _expandComputeShader.Dispatch(_expandKernel, ponytailGroupsX, 1, 1);
            }
        }

        private void SanitizeSerializedParameters()
        {
            _maxStrandCount = math.clamp(_maxStrandCount, MinActiveStrands, MaxSupportedStrands);
            _activeStrandCount = math.clamp(_activeStrandCount, MinActiveStrands, _maxStrandCount);
            _segmentsPerStrand = math.clamp(_segmentsPerStrand, MinSegmentsPerStrand, MaxSegmentsPerStrand);
            _bundleRadiusScale = math.clamp(_bundleRadiusScale, 0.5f, 2.5f);
            _clumpStrength = math.clamp(_clumpStrength, 0.0f, 3.0f);
            _waveAmplitudeMeters = math.clamp(_waveAmplitudeMeters, 0.0f, 0.015f);
            _waveFrequencyCycles = math.clamp(_waveFrequencyCycles, 0.5f, 6.0f);
            _flyawayRatio = math.clamp(_flyawayRatio, 0.03f, 0.06f);
            _flyawayOffsetScale = math.clamp(_flyawayOffsetScale, 0.0f, 1.5f);
            _flyawayWaveMultiplier = math.clamp(_flyawayWaveMultiplier, 1.0f, 3.0f);
            _baseRibbonWidthMeters = math.clamp(_baseRibbonWidthMeters, 0.0004f, 0.0040f);
            _tipWidthRatio = math.clamp(_tipWidthRatio, 0.05f, 0.80f);
            _bundleCohesionStrength = math.clamp(_bundleCohesionStrength, 0.0f, 1.0f);
            _cardShellWidthScale = math.clamp(_cardShellWidthScale, 0.5f, 3.0f);
            _tipConvergence = math.clamp(_tipConvergence, 0.0f, 1.0f);
            _wetnessOverride = math.clamp(_wetnessOverride, 0.0f, 1.0f);
        }

        public void ReleaseBuffers()
        {
            if (_guideNodeBuffer != null)
            {
                _guideNodeBuffer.Release();
                _guideNodeBuffer = null;
            }

            if (_strandSeedBuffer != null)
            {
                _strandSeedBuffer.Release();
                _strandSeedBuffer = null;
            }

            if (_ribbonPointBuffer != null)
            {
                _ribbonPointBuffer.Release();
                _ribbonPointBuffer = null;
            }

            if (_bundleSpineBuffer != null)
            {
                _bundleSpineBuffer.Release();
                _bundleSpineBuffer = null;
            }

            if (_guideNodeStaging.IsCreated)
            {
                _guideNodeStaging.Dispose();
            }

            if (_bundleSpineStaging.IsCreated)
            {
                _bundleSpineStaging.Dispose();
            }

            _allocatedGuideNodeCount = 0;
            _allocatedRodCount = 0;
            _allocatedBaseGuideCount = 0;
            _allocatedScalpGuideCount = 0;
            _allocatedBangsGuideCount = 0;
            _allocatedNodesPerRod = 0;
            _allocatedBaseStrandCount = 0;
            _allocatedScalpStrandCount = 0;
            _allocatedBangsStrandCount = 0;
            _allocatedMaxStrands = 0;
            _allocatedPointsPerStrand = 0;
            _hasValidOutput = false;
            _hasValidBundleSpine = false;
        }

        private static void VerifyStructStrides()
        {
            Debug.Assert(Marshal.SizeOf<GuideNodeGpu>() == GuideNodeGpu.StrideBytes, "GuideNodeGpu stride mismatch.");
            Debug.Assert(Marshal.SizeOf<StrandSeedGpu>() == StrandSeedGpu.StrideBytes, "StrandSeedGpu stride mismatch.");
            Debug.Assert(Marshal.SizeOf<RibbonPointGpu>() == RibbonPointGpu.StrideBytes, "RibbonPointGpu stride mismatch.");
            Debug.Assert(Marshal.SizeOf<BundleSpineNodeGpu>() == BundleSpineNodeGpu.StrideBytes, "BundleSpineNodeGpu stride mismatch.");
        }
    }
}
