# Phase 3: HS2 素体ローカル取込・SI 単位系検証・Smooth-Min SDF フィッティング手順

本書は、Babinski へ HS2（Honey Select 2）素体（1体固定・シンプル衣装・元髪抜き）を安全にローカル取込し、SI 単位系ガードと 8〜10 プリミティブ Smooth-Min ボディ SDF をフィットさせるための手順書である。

> **重要（アセット保護ルール）**:
> HS2 素体・テクスチャ・マテリアル等の非公開／ローカルバイナリアセットは **必ず `Assets/LocalAssets/` 配下へ配置** し、**絶対に Git へコミット・push しないこと**（`.gitignore` で `Assets/LocalAssets/` および `Assets/LocalAssets.meta` を除外済み）。

---

## 1. HS2 素体の前提条件（`docs/design_spec_v2.md` 第2章）

- **1体固定**: 複数素体差し替え互換層は作らない。
- **シンプル衣装**: キャミソール・タイトウェアなど、襟・フード・肩装飾の突起が少ない衣装を選ぶ（肩乗っかり＆滑り落ち検証の阻害を防ぐため）。
- **元髪メッシュ抜き**: 既存髪カードメッシュは再利用しない。エクスポート時点で前髪・後ろ髪・横髪・アホ毛を外すか、インポート後に `Hs2CharacterRigBinding` の元髪検出で無効化する。
- **頭部・頭皮メッシュ**: 生え際〜後頭部の頭皮領域が分かる UV 展開または頂点カラーマスクがあると `ScalpMeshExtractor` で高精度に抽出可能（未マスク時は幾何キャップ抽出へ自動フォールバック）。

---

## 2. ローカル取込手順（`Assets/LocalAssets/`）

1. ローカル作業環境に `Assets/LocalAssets/HS2Body/` フォルダを作成する（Git 未追跡）。
2. FBX / VRM / GLB 等で書き出した HS2 素体（テクスチャ含む）を `Assets/LocalAssets/HS2Body/` へ配置する。
3. Unity Editor の Model Importer で以下を設定する:
   - **Model タブ**:
     - `Scale Factor`: 身長が **1.35〜1.95 m**（基準 ~1.62 m）になるよう設定する。cm 出力の FBX で身長 162 m になった場合は `0.01` へ修正する。
     - `Read/Write`: 頭皮メッシュ抽出（`ScalpMeshExtractor`）を行う頭部メッシュでは ON を推奨。
   - **Rig タブ**:
     - `Animation Type`: **Humanoid**
     - `Avatar Definition`: Create From This Model
     - Configure 画面で `Hips / Spine / Chest / (UpperChest) / Neck / Head / LeftShoulder / RightShoulder / LeftUpperArm / RightUpperArm` が正しく割り当たっていることを確認。
   - **Materials タブ**:
     - URP（Universal Render Pipeline/Lit または Simple Lit）へ変換し、肌・衣装テクスチャを割り当てる。

---

## 3. 自動 SI 単位系ガード（`Hs2AssetImportValidator` / `SiUnitScaleGuard`）

`Assets/LocalAssets/` 配下へモデルをインポートすると、`Hs2AssetImportValidator`（`AssetPostprocessor`）が自動実行される。メニュー `Babinski/Phase 3/Validate Selected HS2 Asset (SI Guard)` からも随時再検証できる。

検証項目（すべて SI 単位系 `[m]`）:
- **身長**: `1.35 – 1.95 m`（`135–195 m` なら cm 事故を即検知し `Scale Factor = 0.01` を提示）
- **頭〜肩の垂直スケール**: `0.14 – 0.34 m`
- **肩幅（左右上腕付け根距離）**: `0.24 – 0.52 m`
- **頭部高さ**: `0.16 – 0.28 m`
- **ポニーテール結び目〜毛先長（実測検証レンジ）**: `0.25 – 0.55 m`
  - **検証範囲の区別**: 髪抜き素体 FBX のインポート直後など、実測対象（毛先参照 Transform または稼働中 `PonytailSimulationRunner` のロッド状態）が存在しない構成では、素体寸法のみを検証し、毛先長は **未実測（`PonytailLengthUnmeasured` / 警告）** として扱う（固定期待値 `0.40 m` 等で「検証済み」とみなさない）。
  - ランタイムで `PonytailSimulationRunner`（または毛先参照 Transform）が接続されると、実測された結び目〜毛先長に対して SI 検証が完了する。
- **元髪メッシュ残存チェック**: HS2 固有の命名（`o_hair` / `ct_hair` / `p_cf_hair` / `cf_o_hair` / `hair_f` / `hair_b` 等）が残っている場合に警告・無効化する（Babinski 自身のコンポーネントを持つオブジェクトは除外）。

ランタイムでも `Hs2CharacterRigBinding` と `PonytailSimulationRunner` が初期化・リセット・`LateUpdate` の共通経路で `SiUnitScaleGuard` を評価し、スケール未検証または不正時は `RejectSimulationOnScaleError = true` によりシミュレーションの初期化・実行を遮断しエラーログを出力する。

---

## 4. Smooth-Min SDF ボディフィッティング（8〜10 プリミティブ）

シーン上の HS2 素体（または専用ブリッジオブジェクト）へ以下をアタッチ・接続する:

1. **`Hs2CharacterRigBinding`**:
   - `_animator` に HS2 素体の Humanoid `Animator` を指定。
   - `_autoFitSdfOnBind = true` でボーン間隔から 8〜10 プリミティブ（頭・首・左右鎖骨肩テーパーカプセル・上胴・下胴・左右上腕＋任意の上背部肩甲骨・骨盤）を初期フィット。
2. **`PonytailSimulationRunner`**:
   - `_characterRigBinding` に上記 `Hs2CharacterRigBinding` を接続。
3. **`RodDebugVisualizer`（SDF オーバーレイ確認）**:
   - Stage 1 HUD の `SDF Body Wireframe` トグルを ON にし、頭〜首〜鎖骨〜肩〜背中〜上腕の継ぎ目が素体輪郭へ滑らかに一致するよう `Hs2CharacterRigBinding` の半径・オフセット・`SmoothMinK`（既定 `0.030 m`）を微調整する。
4. **`ScalpMeshExtractor`（頭皮抽出インターフェース）**:
   - 頭部 `SkinnedMeshRenderer`（または `MeshFilter`）を割り当て、`VertexColorChannel` / `UvRect` / `GeometricHeadCap` のいずれかで頭皮サンプル点を抽出できることを確認する（`_drawScalpGizmos = true` で Scene ビュー可視化可能）。
