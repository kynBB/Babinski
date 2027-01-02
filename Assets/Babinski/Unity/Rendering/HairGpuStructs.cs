using System.Runtime.InteropServices;
using Unity.Mathematics;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// 毎フレーム CPU 物理層（PonytailState）から GPU へ転送するガイドロッド節点データ。
    /// HLSL の GuideNodeGpu と厳密一致する 32-byte 整列レイアウト。
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct GuideNodeGpu
    {
        public const int StrideBytes = 32;

        /// <summary>ワールド空間位置 [m]。</summary>
        public float3 Position;

        /// <summary>局所毛束半径 r(u) [m]。</summary>
        public float Radius;

        /// <summary>マテリアルフレーム・クォータニオン (x, y, z, w)。</summary>
        public float4 Rotation;
    }

    /// <summary>
    /// ストランド展開用の不変シード属性（トポロジ変更時のみ再生成、毛量スライダー変更時は再確保ゼロ）。
    /// HLSL の StrandSeedGpu と厳密一致する 48-byte 整列レイアウト。
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct StrandSeedGpu
    {
        public const int StrideBytes = 48;
        public const uint RegionPonytail = 0u;
        public const uint RegionScalpBase = 1u;
        public const uint FlagFlyaway = 1u << 0;
        public const uint FlagBangs = 1u << 1;
        public const uint FlagShellCard = 1u << 2;
        public const uint FlagCoreBridge = 1u << 3;

        /// <summary>主ガイドロッド ID。</summary>
        public uint PrimaryGuideId;

        /// <summary>補間用隣接ガイドロッド ID。</summary>
        public uint SecondaryGuideId;

        /// <summary>隣接ガイドとのブレンド重み [0, 1]。</summary>
        public float GuideBlend;

        /// <summary>毛先の自然な不揃い用長さ倍率 [0.88, 1.04]。</summary>
        public float LengthScale;

        /// <summary>ガイド断面（単位円盤）内の基準ローカルオフセット (d1, d2)。</summary>
        public float2 RootLocalOffset;

        /// <summary>主束への引き寄せ強度（湿り気スライダーと連動）。</summary>
        public float ClumpWeight;

        /// <summary>微うねり（Wave / Curl）の位相シード [rad]。</summary>
        public float FrizzPhase;

        /// <summary>微うねり・ほつれ毛の振幅倍率。</summary>
        public float FrizzAmp;

        /// <summary>領域フラグ（0: ポニーテール本体、1: 頭頂部ベース髪）。</summary>
        public uint RegionFlag;

        /// <summary>ストランド特性ビットフラグ（bit 0: ほつれ毛 / Flyaway）。</summary>
        public uint StrandFlags;

        /// <summary>ストランド個別のリボン幅ばらつき倍率。</summary>
        public float WidthScale;
    }

    /// <summary>
    /// Compute Shader（StrandExpand.compute）が出力し、URP ヘアシェーダ（BabinskiHair.shader）が参照するリボン頂点データ。
    /// HLSL の RibbonPointGpu と厳密一致する 32-byte 整列レイアウト。
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct RibbonPointGpu
    {
        public const int StrideBytes = 32;

        /// <summary>ワールド空間リボン中心位置 [m]。</summary>
        public float3 Position;

        /// <summary>根元→毛先テーパ済みリボン幅 [m]（毛量スライダー連動）。</summary>
        public float Width;

        /// <summary>単位接線ベクトル（異方性ハイライト・カメラ向きリボン展開用）。</summary>
        public float3 Tangent;

        /// <summary>根元 0.0 → 毛先 1.0 の正規化弧長パラメータ。</summary>
        public float VCoord;
    }

    /// <summary>
    /// ガイドロッド群から毎フレーム算出する統合毛束スパイン（Bundle Spine）節点データ。
    /// 外殻カードの統合配置・毛先収束・マクロ法線共有に使用する。
    /// HLSL の BundleSpineNodeGpu と厳密一致する 32-byte 整列レイアウト。
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct BundleSpineNodeGpu
    {
        public const int StrideBytes = 32;

        /// <summary>ワールド空間における毛束中心線位置 [m]。</summary>
        public float3 Center;

        /// <summary>有効な毛束断面の RMS 半径 [m]（最小 0.008 m）。</summary>
        public float Radius;

        /// <summary>中心線の単位接線ベクトル。</summary>
        public float3 Tangent;

        /// <summary>静止時に対する動作中の広がり度（0.0 = 整定、> 0.0 = 拡散中）。</summary>
        public float Spread;
    }
}
