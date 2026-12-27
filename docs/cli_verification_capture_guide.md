# Unity CLI 検証シーン自動生成・スクリーンショット自動撮影ガイド

外出中のリモート実機検証（muse 等の自動化エージェント）およびローカル Unity Editor から、Babinski の検証シーン作成・Play モード起動・各表示モードのスクリーンショット撮影までを一括実行する手順書です。

---

## 1. 提供機能（`Babinski.Unity.Editor`）

- **`BabinskiStudioSceneSetup`**
  - メニュー: `Babinski/Studio/Setup Verification Scene`
  - 空シーンへ `Main Camera`（3/4 背面スタジオ画角・MSAA 有効）、`Key Directional Light`（天使の輪用）、`Rim Directional Light`（逆光透過用）、`BabinskiStudio`（`BabinskiDebugHarnessBootstrap` へ `StrandExpand.compute` と `BabinskiHair.shader` を自動配線）を構成します。
  - 既定保存先は `.gitignore` 除外配下の `Assets/LocalAssets/BabinskiVerificationStudio.unity` のため、自動実行で Git 追跡ファイルを汚しません。
- **`BabinskiStudioCli`**
  - メニュー: `Babinski/Studio/Capture Verification Screenshots (Play Mode)`
  - CLI `-executeMethod` から検証シーン生成 → Play 起動 → 物理静定 → 撮影 → `capture_report.json` 出力 → Play 終了（ネイティブメモリ解放）→ プロセス自動終了までを一括完走します。

---

## 2. Unity CLI 実行コマンド（Windows / GPU 有効）

> **重要**: スクリーンショット撮影および ComputeShader 展開には GPU コンテキストが必要です。**`-nographics` は付けず、Play Mode 完了を待つため `-quit` も付けずに起動してください**（完了時またはエラー／タイムアウト時に `BabinskiStudioCli` が自動で `EditorApplication.Exit` を呼びます）。

### A. ワンショット一括撮影（推奨）

```powershell
& "<Unity.exe のパス>" `
  -batchmode `
  -projectPath "<Babinski リポジトリパス>" `
  -executeMethod Babinski.Unity.Editor.BabinskiStudioCli.CaptureVerificationScreenshots `
  -babinskiOutDir="Logs/BabinskiVerification" `
  -babinskiWidth=1280 `
  -babinskiHeight=720 `
  -babinskiSettleSeconds=1.2 `
  -babinskiMotionPreset=SuddenTurn90 `
  -babinskiMotionSampleSeconds=0.52 `
  -logFile "Logs/BabinskiVerification/unity_capture.log"
```

### B. シーン自動生成のみ（`-quit` 併用可）

```powershell
& "<Unity.exe のパス>" `
  -batchmode -quit `
  -projectPath "<Babinski リポジトリパス>" `
  -executeMethod Babinski.Unity.Editor.BabinskiStudioCli.SetupVerificationScene `
  -babinskiScenePath="Assets/LocalAssets/BabinskiVerificationStudio.unity" `
  -logFile "Logs/BabinskiVerification/unity_setup.log"
```

---

## 3. CLI オプション一覧

| 引数 | 既定値 | 説明 |
|---|---|---|
| `-babinskiOutDir` | `Logs/BabinskiVerification` | PNG と `capture_report.json` の出力先（`.gitignore` 除外推奨） |
| `-babinskiScenePath` | `Assets/LocalAssets/BabinskiVerificationStudio.unity` | 自動生成／開くシーンの `Assets/.../*.unity` パス |
| `-babinskiWidth` / `-babinskiHeight` | `1280` / `720` | 撮影解像度（幅 `320–3840`、高さ `240–2160`） |
| `-babinskiSettleSeconds` | `1.2` | 静止ショット前の重力静定シミュレーション時間 `[s]` |
| `-babinskiMotionPreset` | `SuddenTurn90` | 動作中ショット用プリセット（`Idle` / `SuddenTurn90` / `Nodding` / `FigureEightJogging` / `JumpLanding` / `ShoulderTiltTest`） |
| `-babinskiMotionSampleSeconds` | `0.52` | 動作中ショットを撮影するシミュレーション時刻 `[s]` |
| `-babinskiTimeoutSeconds` | `180` | ハング防止の最大タイムアウト `[s]` |
| `-babinskiUseExistingScene` | `false` | 既存シーンを開いて撮影する場合に指定 |
| `-babinskiAllowCpuFallback` | `false` | ComputeShader 非対応環境で白い線のみ撮影し GPU ショットを skip する場合に指定 |
| `-babinskiShowHud` | `false` | HUD オーバーレイを表示したままにする場合に指定 |

---

## 4. 出力成果物と終了コード

出力ディレクトリ（既定 `Logs/BabinskiVerification/`）へ以下が生成されます：

1. `01_white_lines.png` — 静止静定後の **白い線モード**（Phase 1：ガイドロッド＋SDF ワイヤ＋トレイル）
2. `02_gpu_strands.png` — 同一静止姿勢での **GPU ストランド描画**（Phase 2–3：URP リボン＋ベース髪＋ヘアゴム）
3. `03_bw_silhouette.png` — 同一静止姿勢での **白黒シルエットモード**（白背景＋黒シルエット）
4. `04_gpu_strands_motion.png` — 動作中（既定 `SuddenTurn90` 0.52s ピーク付近）の **GPU ストランド描画**
5. `05_bw_silhouette_motion.png` — 同一動作フレームでの **白黒シルエットモード**
6. `capture_report.json` — Unity 環境・GPU 情報・物理 KPI（`MaxLengthErrorRatio` / `IsAllFinite`）・GPU ストランド統計・各画像の輝度レンジ／単色ブランク自動検査結果

**終了コード**：
- `0`: 全ショット撮影成功・単色ブランク異常なし・物理状態すべて有限
- `1`: シーン構成エラー、タイムアウト、GPU 出力無効、単色ブランク／シルエットコントラスト異常、または非有限状態検出
- `2`: `-nographics`（Null グラフィックスデバイス）が検出されたため撮影中断
