# Babinski Phase 0〜1 リポジトリ構成・物理コア詳細設計書

本書は、Phase 0〜1 で最初に構築するリポジトリのディレクトリ構成、Assembly Definition 分離境界、および `Babinski.Physics` / `Babinski.Physics.Tests` / `Babinski.Unity` のクラス・構造体設計を定義する。

---

## 1. ディレクトリ構成と Assembly 分離

```text
Babinski/
├── README.md
├── .gitignore
├── docs/
│   ├── design_spec_v2.md
│   ├── phase0_1_architecture.md
│   └── phase2_rendering_spec.md
└── Assets/
    └── Babinski/
        ├── Physics/
        │   ├── Babinski.Physics.asmdef      # 純粋C# / Burst対応（MonoBehaviour依存禁止）
        │   ├── Config/
        │   │   ├── HairProfile.cs
        │   │   └── SolverConfig.cs
        │   ├── Data/
        │   │   ├── TieFramePair.cs
        │   │   ├── BodySdfRigPair.cs
        │   │   ├── WindField.cs
        │   │   ├── Stage2Input.cs
        │   │   └── PonytailState.cs         # SoA 連続配列
        │   ├── Solver/
        │   │   ├── PonytailSolver.cs        # 固定サブステップ＆全体進行
        │   │   ├── CosseratConstraints.cs   # Stretch-Shear / Bend-Twist + 制約減衰
        │   │   ├── AerodynamicDrag.cs       # 異方性二次空気抵抗
        │   │   ├── BodySdfEvaluator.cs      # Smooth-Min 解析SDF + クーロン摩擦
        │   │   └── RodVolumeSolver.cs       # ロッド間ソフト体積保存 + 毛束間摩擦
        │   └── Tests/
        │       ├── Babinski.Physics.Tests.asmdef
        │       ├── BenchmarkTests.cs        # NUnit 4大ベンチマーク
        │       ├── SdfFrictionTests.cs      # SDF・摩擦・Stage2フック単体テスト
        │       └── KpiMetrics.cs            # 周期・伸び率・伝播遅延計測ヘルパー
        └── Unity/
            ├── Babinski.Unity.asmdef        # Unityブリッジ・IK・デバッグ・描画
            ├── Runtime/
            │   ├── PonytailSimulationRunner.cs  # LateUpdate 遅延ゼロ同期
            │   ├── StandardMotionDriver.cs      # 急振り返り・うなずき・8の字ジョギング・ジャンプ
            │   └── KpiHudOverlay.cs
            └── Debug/
                └── RodDebugVisualizer.cs        # ロッド・フレーム・SDF・トレイル可視化
```

### 依存ルール
- `Babinski.Physics` → `Unity.Mathematics`, `Unity.Collections`, `Unity.Burst` のみ参照可（`UnityEngine.MonoBehaviour` / `Transform` / `GameObject` への依存を禁止）。
- `Babinski.Physics.Tests` → `Babinski.Physics` + NUnit（EditMode で Unity シーン無しに高速実行）。
- `Babinski.Unity` → `Babinski.Physics` + UnityEngine / URP。

---

## 2. `Babinski.Physics` 主要型設計

### 2.1 設定構造体（`Config/`）
- **`HairProfile`**（blittable struct）:
  - `int RodCount`（既定 16、単体テスト時 1）
  - `int SegmentsPerRod`（既定 20）
  - `float LengthMeters`（既定 0.40）
  - `float TotalMassKg`（既定 0.090）
  - `float MassTipRatio`（既定 0.25）
  - `float BendingStiffnessRoot`（既定 $1.2 \times 10^{-3}$）
  - `float BendingStiffnessTip`（既定 $3.0 \times 10^{-5}$）
  - `float StiffnessDecayLength`（既定 0.22）
  - `float TwistToBendRatio`（既定 0.60）
  - `float Wetness`（$0.0\text{–}1.0$）
  - `float3 RestDarbouxCurvature`（無応力直線は `float3.zero`、微カール時のみ非ゼロ）
- **`SolverConfig`**（blittable struct）:
  - `float FixedSubstepDt`（既定 $1.0\mathrm{f} / 960.0\mathrm{f}$）
  - `int MaxSubstepsPerFrame`（既定 32）
  - `int ConstraintIterations`（既定 2）
  - `float3 Gravity`（既定 `(0, -9.81f, 0)`）
  - `float RootOrientationCompliance`（極小値、例 $10^{-5}$）
  - `float ConstraintDampingBeta`（既定 $0.004\,\mathrm{s}$）
  - `float DragLinearNormal / Tangent`（0.45 / 0.06）
  - `float DragQuadNormal / Tangent`（0.80 / 0.10）
  - `float BodyStaticFriction / DynamicFriction`（0.45 / 0.30）
  - `float HairFriction`（0.15）
  - `float RodRepulsionCompliance`

### 2.2 毎フレーム補間入力（`Data/`）
- **`TieFramePair`**:
  - `float3 PrevPosition`, `float3 CurrPosition`
  - `quaternion PrevRotation`, `quaternion CurrRotation`
  - 結び目ローカルの根元配置オフセット配列（`NativeArray<float3> RodRootOffsets`、円盤状サンプリング）
- **`BodySdfRigPair`**:
  - 固定長（最大 12）の解析プリミティブ配列（種別：Ellipsoid / Capsule / TaperedCapsule、前フレーム＆現フレームの位置・回転・半径・長さ）
  - `float SmoothMinK`
- **`WindField`**:
  - `float3 BaseVelocity`, `float TurbulenceAmplitude`, `float TurbulenceFrequency`, `float Time`
- **`Stage2Input`（事前フック）**:
  - 掴みピン配列（`int RodIndex`, `int NodeIndex`, `float3 TargetWorldPos`, `float Compliance`, `float MaxTensionNewtons`, `bool Active`）
  - 動的インタラクション球配列（`float3 PrevCenter`, `float3 CurrCenter`, `float Radius`, `float Friction`, `bool Active`）

### 2.3 シミュレーション状態（`PonytailState`：SoA 連続メモリ）
`IDisposable` を実装し、`Allocator.Persistent` で一度だけ確保して Zero-GC で再利用する。
- 粒子配列（長さ `RodCount * (SegmentsPerRod + 1)`）:
  - `NativeArray<float3> Positions`, `PrevPositions`, `Velocities`
  - `NativeArray<float> InvMasses`, `CollisionRadii`
- セグメント配列（長さ `RodCount * SegmentsPerRod`）:
  - `NativeArray<quaternion> Orientations`, `PrevOrientations`
  - `NativeArray<float3> AngularVelocities`, `RestDarboux`
  - `NativeArray<float> InvInertias`, `BendCompliances`, `TwistCompliances`
- 制約ラグランジュ乗数配列（サブステップごとにゼロクリア）:
  - `NativeArray<float3> LambdaStretchShear`, `LambdaBendTwist`
  - `NativeArray<float> LambdaGrabPin`

---

## 3. `Babinski.Unity` 実行フロー（Phase 0〜1 ハーネス）

- **`PonytailSimulationRunner`**（`MonoBehaviour`）:
  - `LateUpdate()` で `StandardMotionDriver` から現フレームの `TieFrame` / `BodySdfRig` を取得。
  - `accumulator += Time.deltaTime * timeScale` を `FixedSubstepDt` で割り、算出されたサブステップ数 $K$（上限クランプあり）だけ `PonytailSolver.StepSubsteps(...)` を実行。
  - 各サブステップ $k \in \{1..K\}$ の進行度 $\tau = k / K$ で入力姿勢を補間し、1フレーム遅延ゼロで結果を出力する。
- **`RodDebugVisualizer`**:
  - ガイドロッド中心線、マテリアルフレーム（RGB 軸）、Smooth-Min SDF ワイヤフレーム、毛先トレイルを描画トグル可能にする。

---

## 4. Phase 0〜1 完了チェックリスト

- [ ] `Babinski.Physics` が UnityEngine 依存ゼロでビルド通過
- [ ] `BenchmarkTests` 4本（Test 1 固有周期 $\pm 3\%$、Test 2 非伸縮性 $< 0.5\%$、Test 3 刻み収束 $\le 3\,\mathrm{mm}$、Test 4 8の字パラメトリック共振）がすべて PASS
- [ ] `SdfFrictionTests`（肩 SDF 乗っかり→傾き滑り落ち、Stage 2 掴み張力すり抜け解除）が PASS
- [ ] Unity ハーネス上で 60/120fps 安定動作し、線画のみでポニーテールに見えることを目視確認
