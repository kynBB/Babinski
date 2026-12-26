# AGENTS.md — Babinski 開発・運用規約

本リポジトリ（`kynBB/Babinski`）で作業するすべての開発者・AIエージェントは以下の設計原則と運用ルールに従うこと。

---

## 1. 絶対的な技術制約（仕様の軸）

詳細な仕様は `docs/design_spec_v2.md`、`docs/phase0_1_architecture.md`、`docs/phase2_rendering_spec.md` を正本とする。

1. **物理純粋派の貫徹**
   - 逆静力学（Inverse Statics）で元モデルの静止シルエットへ合わせる妥協設計は採用しない。
   - 無応力形状は結び目法線方向への直線（＋設定に応じた微カール）とし、重力 $9.81\,\mathrm{m/s^2}$ と根元剛性勾配・質量テーパリングの釣り合いでポニーテール曲線そのものを生成する。
2. **プロシージャル高密度ストランド統一（路線X + 方針1）**
   - 既存モデルの髪カードメッシュ再利用・ボーンリターゲットは行わない。
   - ポニーテール本体も頭頂部ベース髪も共通の GPU ストランドバッファ（`RibbonPointGpu`）と `BabinskiHair.shader` で描画する。
3. **レイヤー分離と Zero-GC**
   - `Babinski.Physics` は純粋 C# / Burst 対応（`Unity.Mathematics`, `Unity.Collections`, `Unity.Burst` のみ）とし、`UnityEngine.MonoBehaviour` / `Transform` / `GameObject` へ一切依存しない。
   - 毎フレームのサブステップ実行中にマネージドヒープ確保（GC Alloc）を発生させない。
4. **`LateUpdate` 遅延ゼロ同期**
   - 物理ステップを `FixedUpdate` に置かない。Animator および LookAt IK / 頭ドラッグ姿勢の確定直後の `LateUpdate` で、前フレーム→現フレームの `TieFrame`・`BodySdfRig` をサブステップ進行度 $\tau \in (0, 1]$ で補間しながら実行する。
5. **SI 単位系（m / kg / s）の厳守**
   - すべての物理パラメータ・検証テスト・外部アセット接続は SI 単位系で統一する。インポート時は実長レンジチェックで cm/m スケール事故を必ず検知する。
6. **スコープ外事項の持ち込み禁止**
   - デスクトップ常駐（透過ウィンドウ）、KKS/HS2 複数素体差し替え互換層はスコープ外とする。

---

## 2. 物理検証の合格基準（回帰ガード）

`Babinski.Physics` への変更は、以下の NUnit 自動テスト 4本（完全合成フィクスチャ）をすべて維持・PASS させること。

- **Test 1（垂下鎖の固有周期）**: $R=1, L=0.40\,\mathrm{m}$、一様密度・曲げ剛性ゼロ・空気抵抗ゼロ・初期角 5° 解放で、1次固有周期が解析解 $5.225\sqrt{L/g}$ の $\pm 3\%$ 以内。
- **Test 2（非伸縮性）**: 0.2秒で 90° 急旋回・急停止させた全サブステップで全長誤差 $< 0.5\%$。
- **Test 3（タイムステップ収束性）**: $\Delta t = 1/480, 1/960, 1/1920\,\mathrm{s}$ で毛先軌跡 L2 誤差が単調減少し、$1/960$ と $1/1920$ の差が $\le 3\,\mathrm{mm}$。
- **Test 4（8の字パラメトリック共振）**: 純粋な上下正弦振動（$2.6\,\mathrm{Hz}$・片振幅 $0.04\,\mathrm{m}$）＋開始時のみ横 $1\,\mathrm{mm}$ 摂動で、左右への定常片振幅 $\ge 0.08\,\mathrm{m}$ の8の字スイングへ自然遷移すること。

---

## 3. 安全・アセット・秘密情報の禁止事項

- **HS2 素体などのローカル／サードパーティ非公開アセット**は必ず `Assets/LocalAssets/`（`.gitignore` 除外済み）に配置し、**絶対に Git へコミット・push しない**。
- トークン、パスワード、API キー、個人環境パス等の機密情報をコード・ドキュメント・PR本文に含めない。
- テストやベンチマークはすべて完全合成データのみで実行する。

---

## 4. GitHub 運用・PR / レビュー規約

- **小分け Issue ＋ Draft PR 運用**: 作業は原則として小分けの Issue を立て、対応するブランチから Draft PR で提出する（auto-merge は使用しない）。
- **2層構造の投稿**:
  - 上層（人間向け）：自然な口調で「何をしたか・何が残っているか・何に触らなかったか・次に何が起きるか」を明快に書く（オーナー呼称は「お嬢様」）。
  - 下層（Audit）：`<details><summary>Technical / Audit Details</summary>` 内に、投稿アカウント・文責モデル名・Head SHA・ブランチ・テスト結果（コマンド・pass/fail/skip・未カバー範囲）・Merge Gate 状態を厳密に記録する。
- **close キーワードの罠に注意**: 閉じる意図がない Issue に対して `Closes #N` / `Fixes #N` / `Resolves #N` を否定文脈でも書かない（「`#N` に関連」と書く）。
- **Merge Gate**:
  1. exact head に対する別 family の明示的 PASS（自己レビュー禁止）
  2. 必要なテスト / CI PASS
  3. HOLD / blocker / 未解決の実質指摘なし
  4. Human-only gate（VISUAL 受入・マージ判断・公開判断等）のお嬢様承認
- 同じ根本原因で HOLD が 2回続いた場合は押し切らず停止して報告する。
