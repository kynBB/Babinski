# Babinski Phase 2 描画・ストランド展開 詳細設計書

本書は、路線X（ガイドロッド駆動プロシージャル・ストランド）および方針1（頭頂部動的集束ベース髪）を Unity URP + Compute Shader で実装するための詳細設計を定義する。

---

## 1. 全体データフロー（CPU 物理コア → GPU ストランド描画）

1. **CPU 物理層（`Babinski.Physics`）**:
   - `LateUpdate` で 16〜24 本のガイドロッド（各 20〜24 節）のワールド位置 $\mathbf{p}_{r,k}$ とマテリアルフレーム（クォータニオン $q_{r,k}$）を確定する。
2. **GPU 転送（`Babinski.Unity`）**:
   - 毎フレーム、ガイドロッドのノード配列を `GraphicsBuffer` / `ComputeBuffer`（`GuideNodeGpu`、32バイト整列）へ一括転送する。
3. **Compute Shader 展開（`StrandExpand.compute`）**:
   - 1スレッド＝1ストランド（または 1ストランド・セグメント）で並列実行し、4,000〜12,000 本の描画ストランド中心点・接線・太さ・クランプ重みを生成する。
   - 同時に、頭頂部ベース髪用の静的／半動的ガイド（頭皮→`TieFrame` 集束カーブ）も同じフォーマットのストランドバッファへ展開する。
4. **URP インスタンシング／プロシージャル描画（`BabinskiHair.shader`）**:
   - `Graphics.RenderPrimitives`（または `DrawProceduralIndirect`）でカメラ向きリボン（Triangle Strip 相当）を頂点シェーダ内で展開し、Kajiya-Kay / Marschner 系異方性ハイライト＋簡易セルフシャドウを描画する。

---

## 2. GPU バッファ契約

### 2.1 `GuideNodeGpu`（毎フレーム更新）
- `float3 position`（ワールド位置）
- `float radius`（局所毛束半径）
- `float4 rotation`（マテリアルフレーム・クォータニオン）
- 計 32 bytes / node。24本 × 25ノード ＝ 600ノード（約 19 KB / frame と極小）。

### 2.2 `StrandSeedGpu`（毛量・結び目変更時のみ再生成、48 bytes 整列）
各描画ストランド $s \in [0, S_{\max})$ が持つ不変属性（C# `HairGpuStructs.StrandSeedGpu` / HLSL `StrandExpand.compute` 厳密一致レイアウト）：
- `uint primaryGuideId`（主ガイドロッド ID、offset 0..3）
- `uint secondaryGuideId`（補間用隣接ガイド ID、offset 4..7）
- `float guideBlend`（隣接ガイドとのブレンド重み $[0, 1]$、offset 8..11）
- `float lengthScale`（毛先の自然な不揃い用長さ倍率 $0.88\text{–}1.04$、offset 12..15）
- `float2 rootLocalOffset`（ガイド断面内の基準ローカルオフセット $(d_1, d_2)$、offset 16..23）
- `float clumpWeight`（主束への引き寄せ強度、湿り気スライダーと乗算、offset 24..27）
- `float frizzPhase`（微うねり位相シード $[\mathrm{rad}]$、offset 28..31）
- `float frizzAmp`（微うねり・ほつれ毛振幅倍率、offset 32..35）
- `uint regionFlag`（`0`: ポニーテール本体、`1`: 頭頂部ベース髪、offset 36..39）
- `uint strandFlags`（ストランド特性ビットフラグ：`bit 0` = ほつれ毛 / Flyaway、offset 40..43）
- `float widthScale`（ストランド個別のリボン幅ばらつき倍率、offset 44..47）

### 2.3 `RibbonPointGpu`（Compute 出力 → Vertex Shader 入力）
- `float3 position`
- `float width`（根元→毛先テーパ済みリボン幅、毛量スライダーと連動）
- `float3 tangent`（異方性ハイライト計算用）
- `float vCoord`（根元 $0.0$ → 毛先 $1.0$ の正規化弧長）

---

## 3. プロシージャル質感生成（Compute Shader）

### 3.1 スプライン補間とねじれ追従
- ガイドロッドの離散ノード間を Catmull-Rom または三次 Hermite スプラインで滑らかに補間し、描画セグメント数（例：32〜40分割）へアップサンプリングする。
- オフセットベクトルは補間したマテリアルフレーム $q(u)$ で回転させることで、頭を振ったときの毛束の「ねじれ」をストランド群へ忠実に伝える。

### 3.2 主束クランピング・うねり・ほつれ毛
- **クランピング（束感）**: 乾燥時は適度にふんわり広がり、湿り気スライダー $w \in [0, 1]$ が上がると主ガイド中心へ指数的に引き寄せて「濡れ髪の束感」を作る。
- **うねり（Wave / Curl）**: 弧長 $u$ と `frizzPhase` に基づく低周波サイン波をガイドのローカル法線・従法線へ加算する（根元付近は 0 へフェード）。
- **ほつれ毛（Flyaway / アホ毛）**: 全ストランドの 3〜6% をフライアウェイ枠とし、クランピングを弱めて半径外周へわずかに浮かせることで CG っぽさを消す。

---

## 4. 頭頂部ベース髪（方針1：動的集束）との共通化

Phase 3 で HS2 素体と統合する際、頭頂部ベース髪も **全く同じ `RibbonPointGpu` と `BabinskiHair.shader`** で描画する。

- **入力**: 頭皮メッシュ上のサンプリング点（生え際・側頭部・後頭部）と、現在の `TieFrame` 位置・向き、頭部楕円球 SDF。
- **集束カーブ生成**:
  - 各頭皮点から `TieFrame` までの最短経路を頭部 SDF 表面上へ射影して張り付かせ、結び目直前で `TieFrame` の接線方向へ滑らかに立ち上げる（結び目位置スライダーをハイ〜ローへ動かした瞬間だけ再計算、通常フレームは頭ボーン変換のみ）。
- **ヘアゴム**:
  - `TieFrame` 原点に追従するプロシージャルなトーラス（または細分チューブ）を配置し、毛量スライダーに応じて内径を微調整する。

---

## 5. URP シェーディング設計（`BabinskiHair.shader`）

- **カメラ向きリボン展開**: 頂点シェーダで `cross(tangent, viewDir)` 方向に $\pm \mathrm{width}/2$ 押し出し、極細ストランドのエイリアシングを抑制する最小ピクセル幅クランプ（Screen-space minimum width）＋アルファフェードを入れる。
- **異方性スペキュラ（天使の輪）**: Kajiya-Kay（Dual Specular：プライマリ白色ハイライト＋セカンダリ毛髪色シフト）をベースに、Marschner 近似の透過（TT）バックライト項を加えて逆光時の透け感を出す。
- **セルフシャドウ＆アンビエントオクルージョン**: 根元・内側ストランドほど暗くする解析的深度バイアス＋URP シャドウマップ受信（MSAA + Alpha-to-Coverage を基本とし、半透明ソート破綻を回避）。
- **検証モード対応**: シェーダグローバルフラグ1本で、ライティング・テクスチャを全無効化した **白黒シルエットモード**（背景白・キャラ＆髪完全黒）へ即座に切り替えられるようにする。

---

## 6. 性能目標（Stage 1 基準）

- 8,000 ストランド × 32 セグメント構成で、Compute 展開 + URP 描画を含め **60fps 以上（理想 120fps）** を維持。
- 毛量スライダーで 2,000〜12,000 本をリアルタイムに増減しても、最大確保済みバッファの描画カウント（`activeStrandCount`）を変えるだけで GC・バッファ再確保ゼロとする。
