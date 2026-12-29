using System;
using System.Text;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// 設計仕様書 v2 §4.2「キモグラフ（時間×弧長×横変位）による波の伝播速度・減衰照合」の
    /// 計測・解析・比較・ヒートマップ画像生成コアを検証する NUnit テストスイート（完全合成フィクスチャのみ）。
    /// </summary>
    public sealed class KymographTests
    {
        [Test]
        public void KymographRecorder_RingBufferWrapAndFixedMode_PreserveOrderAndRejectInvalidInputs()
        {
            // 1. リングバッファモード: 容量 8 に対して 12 フレーム投入 -> 最新 8 フレーム（t = 4..11）が時系列順に保持されること
            KymographConfig ringCfg = KymographConfig.Default;
            ringCfg.MaxTimeSamples = 8;
            ringCfg.ArcLengthSamples = 5;
            ringCfg.UseRingBuffer = true;

            KymographRecorder ringRecorder = new KymographRecorder(ringCfg);
            float[] row = new float[5];
            for (int step = 0; step < 12; step++)
            {
                for (int a = 0; a < 5; a++)
                {
                    row[a] = step * 0.01f + a * 0.001f;
                }

                Assert.IsTrue(ringRecorder.RecordRawProfile(row, 0.40f, step * 0.01f));
            }

            Assert.AreEqual(8, ringRecorder.SampleCount);
            Assert.IsTrue(ringRecorder.IsFull);

            KymographSnapshot ringSnap = ringRecorder.BuildSnapshot();
            Assert.IsTrue(ringSnap.IsValid);
            Assert.AreEqual(8, ringSnap.TimeCount);
            Assert.AreEqual(5, ringSnap.ArcSampleCount);
            Assert.AreEqual(0.01f, ringSnap.SampleDtSeconds, 1e-5f);
            Assert.AreEqual(0.04f, ringSnap.Timestamps[0], 1e-6f);
            Assert.AreEqual(0.11f, ringSnap.Timestamps[7], 1e-6f);
            Assert.AreEqual(0.04f + 0.004f, ringSnap.GetDisplacement(0, 4), 1e-6f);
            Assert.AreEqual(0.11f + 0.002f, ringSnap.GetDisplacement(7, 2), 1e-6f);

            // 2. 固定長モード（UseRingBuffer = false）: 満杯以降は上書きせず false を返すこと
            KymographConfig fixedCfg = ringCfg;
            fixedCfg.UseRingBuffer = false;
            KymographRecorder fixedRecorder = new KymographRecorder(fixedCfg);

            for (int step = 0; step < 8; step++)
            {
                row[0] = step * 0.01f;
                Assert.IsTrue(fixedRecorder.RecordRawProfile(row, 0.40f, step * 0.01f));
            }

            Assert.IsFalse(fixedRecorder.RecordRawProfile(row, 0.40f, 0.08f));
            KymographSnapshot fixedSnap = fixedRecorder.BuildSnapshot();
            Assert.AreEqual(0.00f, fixedSnap.Timestamps[0], 1e-6f);
            Assert.AreEqual(0.07f, fixedSnap.Timestamps[7], 1e-6f);

            // 3. NaN・重複時刻・時間逆行・非正長・範囲外ロッド指定を拒否し、記録済みデータを汚染しないこと
            float[] nanRow = { 0.0f, float.NaN, 0.0f, 0.0f, 0.0f };
            Assert.IsFalse(ringRecorder.RecordRawProfile(nanRow, 0.40f, 0.12f));
            Assert.IsFalse(ringRecorder.RecordRawProfile(row, 0.40f, 0.11f)); // 同一時刻
            Assert.IsFalse(ringRecorder.RecordRawProfile(row, 0.40f, 0.05f)); // 時間逆行
            Assert.IsFalse(ringRecorder.RecordRawProfile(row, 0.0f, 0.12f));  // 非正長
            Assert.IsFalse(ringRecorder.RecordRawProfile(row, 0.40f, float.NaN));

            // 不正入力後もリングバッファ内の Timestamps / Displacements / FrameTotalLengths が完全に不変であること
            KymographSnapshot afterInvalidSnap = ringRecorder.BuildSnapshot();
            Assert.AreEqual(ringSnap.TimeCount, afterInvalidSnap.TimeCount);
            Assert.AreEqual(ringSnap.ArcSampleCount, afterInvalidSnap.ArcSampleCount);
            for (int t = 0; t < ringSnap.TimeCount; t++)
            {
                Assert.AreEqual(ringSnap.Timestamps[t], afterInvalidSnap.Timestamps[t], 1e-7f);
                Assert.AreEqual(ringSnap.GetFrameTotalLengthMeters(t), afterInvalidSnap.GetFrameTotalLengthMeters(t), 1e-7f);
                for (int a = 0; a < ringSnap.ArcSampleCount; a++)
                {
                    Assert.AreEqual(ringSnap.GetDisplacement(t, a), afterInvalidSnap.GetDisplacement(t, a), 1e-7f);
                }
            }

            KymographConfig badRodCfg = ringCfg;
            badRodCfg.RodIndex = 5; // RodCount = 1 に対して範囲外
            KymographRecorder badRodRecorder = new KymographRecorder(badRodCfg);
            HairProfile singleRod = HairProfile.Default;
            singleRod.RodCount = 1;
            singleRod.SegmentsPerRod = 8;
            using var state = new PonytailState(singleRod, Allocator.Temp);
            Assert.IsFalse(badRodRecorder.RecordSample(state, TieFrame.Identity, 0.0f));
            Assert.AreEqual(0, badRodRecorder.SampleCount);
        }

        [Test]
        public void KymographRecorder_RecordSample_ResamplesArcLengthAccuratelyAndIsZeroGc()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 10;
            profile.LengthMeters = 0.40f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            // 全ロッドを線形傾き x(u) = 0.08 * u の横変位姿勢へ設定
            for (int r = 0; r < state.RodCount; r++)
            {
                for (int i = 0; i < state.NodesPerRod; i++)
                {
                    float u = (float)i / state.SegmentsPerRod;
                    int idx = state.GetNodeIndex(r, i);
                    state.Positions[idx] = tie.Position + new float3(0.08f * u, 0.0f, profile.LengthMeters * u);
                }
            }

            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = 32;
            cfg.ArcLengthSamples = 17; // NodesPerRod(11) と異なる分割数でリサンプリング精度を検証
            cfg.SampleIntervalSeconds = 1.0f / 60.0f;
            cfg.AxisMode = KymographAxisMode.TieLocalX;

            KymographRecorder recorder = new KymographRecorder(cfg);

            // ウォームアップ 1 回後に連続記録の GC Alloc を計測
            Assert.IsTrue(recorder.RecordSample(state, tie, 0.0f));

            long allocBefore = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 1; k <= 20; k++)
            {
                recorder.RecordSample(state, tie, k * (1.0f / 60.0f));
            }

            long allocAfter = GC.GetAllocatedBytesForCurrentThread();
            Assert.AreEqual(0L, allocAfter - allocBefore, "RecordSample hot path must allocate 0 managed bytes.");

            // TryRecordSampleAtInterval の間引き制御確認
            Assert.IsFalse(recorder.TryRecordSampleAtInterval(state, tie, 20.2f * (1.0f / 60.0f)));
            Assert.IsTrue(recorder.TryRecordSampleAtInterval(state, tie, 21.0f * (1.0f / 60.0f)));

            KymographSnapshot snap = recorder.BuildSnapshot();
            Assert.IsTrue(snap.IsValid);
            Assert.AreEqual(22, snap.TimeCount);

            for (int a = 0; a < snap.ArcSampleCount; a++)
            {
                float u = snap.NormalizedArcCoords[a];
                Assert.AreEqual(0.08f * u, snap.GetDisplacement(0, a), 1e-4f, $"Arc resample mismatch at u={u:F3}.");
            }
        }

        [Test]
        public void KymographRecorder_LargeRodOver64Nodes_PreallocatedScratchAndRawProfileAreZeroGc()
        {
            // M-1: NodesPerRod > 64 (81 節点) でも事前確保すれば初回 RecordSample から 0 B GC Alloc であること
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 80; // NodesPerRod = 81 > 64
            profile.LengthMeters = 0.40f;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.50f, 0.0f), quaternion.identity);
            using var state = new PonytailState(profile, Allocator.Temp);
            state.ResetPose(tie);

            for (int i = 0; i < state.NodesPerRod; i++)
            {
                float u = (float)i / state.SegmentsPerRod;
                int idx = state.GetNodeIndex(0, i);
                state.Positions[idx] = tie.Position + new float3(0.05f * u, 0.0f, profile.LengthMeters * u);
            }

            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = 32;
            cfg.ArcLengthSamples = 21;
            cfg.AxisMode = KymographAxisMode.TieLocalX;

            // コンストラクタ初期容量指定経路
            KymographRecorder ctorPreallocRecorder = new KymographRecorder(cfg, initialNodeCapacity: state.NodesPerRod);
            Assert.GreaterOrEqual(ctorPreallocRecorder.NodeScratchCapacity, state.NodesPerRod);

            // JIT ウォームアップは別レコーダで済ませ、対象レコーダの初回記録から Zero-GC を検証
            KymographRecorder warmupRecorder = new KymographRecorder(cfg, initialNodeCapacity: state.NodesPerRod);
            Assert.IsTrue(warmupRecorder.RecordSample(state, tie, 0.0f));

            long allocBeforeCtor = GC.GetAllocatedBytesForCurrentThread();
            bool okFirst = ctorPreallocRecorder.RecordSample(state, tie, 0.0f);
            for (int k = 1; k <= 10; k++)
            {
                ctorPreallocRecorder.RecordSample(state, tie, k * 0.01f);
            }
            long allocAfterCtor = GC.GetAllocatedBytesForCurrentThread();
            Assert.IsTrue(okFirst);
            Assert.AreEqual(0L, allocAfterCtor - allocBeforeCtor, "Pre-allocated KymographRecorder must allocate 0 bytes from the very first RecordSample when NodesPerRod > 64.");

            // EnsureNodeScratchCapacity API 経路
            KymographRecorder apiPreallocRecorder = new KymographRecorder(cfg);
            apiPreallocRecorder.EnsureNodeScratchCapacity(state.NodesPerRod);
            Assert.GreaterOrEqual(apiPreallocRecorder.NodeScratchCapacity, state.NodesPerRod);

            long allocBeforeApi = GC.GetAllocatedBytesForCurrentThread();
            bool okApi = apiPreallocRecorder.RecordSample(state, tie, 0.0f);
            long allocAfterApi = GC.GetAllocatedBytesForCurrentThread();
            Assert.IsTrue(okApi);
            Assert.AreEqual(0L, allocAfterApi - allocBeforeApi, "EnsureNodeScratchCapacity must prevent allocation on first RecordSample when NodesPerRod > 64.");

            // Minor 10: RecordRawProfile ホットパスの Zero-GC 検証（入力分割数 != 出力分割数のリサンプリング含む）
            KymographRecorder rawRecorder = new KymographRecorder(cfg);
            float[] rawProfile = new float[13];
            for (int i = 0; i < rawProfile.Length; i++)
            {
                rawProfile[i] = 0.02f * i / (rawProfile.Length - 1);
            }

            Assert.IsTrue(rawRecorder.RecordRawProfile(rawProfile, 0.40f, 0.0f));
            long allocBeforeRaw = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 1; k <= 20; k++)
            {
                rawRecorder.RecordRawProfile(rawProfile, 0.40f, k * 0.01f);
            }
            long allocAfterRaw = GC.GetAllocatedBytesForCurrentThread();
            Assert.AreEqual(0L, allocAfterRaw - allocBeforeRaw, "RecordRawProfile hot path must allocate 0 managed bytes.");
        }

        [Test]
        public void KymographRecorder_PerFrameLengthsImmutabilityShortArraysAndAxisSanitize_MatchContracts()
        {
            // M-2: フレームごとに全長が変化しても各フレームの物理弧長が保持されること
            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = 16;
            cfg.ArcLengthSamples = 5;
            cfg.UseRingBuffer = false;

            KymographRecorder recorder = new KymographRecorder(cfg);
            float[] row = { 0.0f, 0.01f, 0.02f, 0.03f, 0.04f };
            float[] expectedLengths = { 0.30f, 0.40f, 0.50f };

            for (int t = 0; t < expectedLengths.Length; t++)
            {
                Assert.IsTrue(recorder.RecordRawProfile(row, expectedLengths[t], t * 0.02f));
            }

            KymographSnapshot snap = recorder.BuildSnapshot();
            Assert.IsTrue(snap.IsValid);
            Assert.AreEqual(0.50f, snap.TotalLengthMeters, 1e-6f);
            Assert.AreEqual(0.40f, snap.MeanTotalLengthMeters, 1e-6f);
            Assert.AreEqual(expectedLengths.Length, snap.FrameTotalLengths.Length);
            for (int t = 0; t < expectedLengths.Length; t++)
            {
                Assert.AreEqual(expectedLengths[t], snap.GetFrameTotalLengthMeters(t), 1e-6f);
                Assert.AreEqual(expectedLengths[t], snap.FrameTotalLengths[t], 1e-6f);
                Assert.AreEqual(expectedLengths[t] * 0.5f, snap.GetPhysicalArcMeters(t, 2), 1e-6f);
                Assert.AreEqual(expectedLengths[t], snap.GetPhysicalArcMeters(t, 4), 1e-6f);
            }

            // KymographAnalyzer.Analyze の EffectiveSpanMeters が最終フレーム長ではなくフレーム別全長平均（0.40 m）を使うこと
            KymographWaveAnalysis analysis = KymographAnalyzer.Analyze(snap, rootArcIndex: 0);
            Assert.IsTrue(analysis.IsValid);
            Assert.AreEqual(0.40f, analysis.EffectiveSpanMeters, 1e-5f);

            // Minor 2: public コンストラクタは入力配列を防御コピーし、外部書き換えに影響されない不変スナップショットであること
            float[] srcTimes = { 0.0f, 0.1f };
            float[] srcArcs = { 0.0f, 1.0f };
            float[] srcDisp = { 0.01f, 0.02f, 0.03f, 0.04f };
            float[] srcLens = { 0.35f, 0.45f };
            KymographSnapshot immutableSnap = new KymographSnapshot(2, 2, 0.45f, 0.1f, KymographAxisMode.TieLocalX, srcTimes, srcArcs, srcDisp, srcLens);
            srcTimes[0] = 999.0f;
            srcArcs[1] = 999.0f;
            srcDisp[3] = 999.0f;
            srcLens[0] = 999.0f;
            Assert.AreEqual(0.0f, immutableSnap.Timestamps[0], 1e-6f);
            Assert.AreEqual(1.0f, immutableSnap.NormalizedArcCoords[1], 1e-6f);
            Assert.AreEqual(0.04f, immutableSnap.GetDisplacement(1, 1), 1e-6f);
            Assert.AreEqual(0.35f, immutableSnap.GetFrameTotalLengthMeters(0), 1e-6f);

            // Minor 1: 配列長不足の不正スナップショットでも公開メソッドが例外落ちせず安全に返ること
            KymographSnapshot shortSnap = new KymographSnapshot(
                timeCount: 4,
                arcSampleCount: 4,
                totalLengthMeters: 0.40f,
                sampleDtSeconds: 0.01f,
                axisMode: KymographAxisMode.TieLocalX,
                timestamps: new[] { 0.0f, 0.01f },
                normalizedArcCoords: new[] { 0.0f, 0.5f },
                displacements: new[] { 0.01f, 0.02f },
                frameTotalLengths: new[] { 0.40f });
            Assert.IsFalse(shortSnap.IsValid);
            Assert.IsFalse(shortSnap.AreAllValuesFinite());
            Assert.AreEqual(0.0f, shortSnap.SampleBilinear(0.5f, 0.5f), 1e-6f);
            Assert.AreEqual(0.0f, shortSnap.SampleAtTimeAndArc(0.005f, 0.5f), 1e-6f);
            Assert.AreEqual(0.0f, shortSnap.GetDisplacement(3, 3), 1e-6f);
            Assert.AreEqual(4, shortSnap.ExtractArcTimeSeries(2).Length);

            // Minor 3: 未定義の AxisMode enum 値は Sanitized() で既定値 TieLocalX へサニタイズされること
            KymographConfig badAxisCfg = KymographConfig.Default;
            badAxisCfg.AxisMode = (KymographAxisMode)99;
            KymographConfig sanitized = badAxisCfg.Sanitized();
            Assert.AreEqual(KymographAxisMode.TieLocalX, sanitized.AxisMode);
        }

        [Test]
        public void KymographSnapshot_BilinearAndPhysicalTimeSampling_MatchAnalyticInterpolation()
        {
            // Minor 11: 双線形補間と物理時刻二分探索サンプリング（非等間隔時刻・境界クランプ含む）の直接検証
            // 関数 f(t, u) = 2 * t + 10 * u（線形関数なので双線形補間が厳密一致する）
            float[] times = { 0.10f, 0.30f, 0.90f }; // 非等間隔
            float[] arcs = { 0.0f, 0.5f, 1.0f };
            float[] disp = new float[times.Length * arcs.Length];
            for (int ti = 0; ti < times.Length; ti++)
            {
                for (int ai = 0; ai < arcs.Length; ai++)
                {
                    disp[ti * arcs.Length + ai] = 2.0f * times[ti] + 10.0f * arcs[ai];
                }
            }

            KymographSnapshot snap = new KymographSnapshot(3, 3, 0.40f, 0.40f, KymographAxisMode.TieLocalX, times, arcs, disp);
            Assert.IsTrue(snap.IsValid);

            // SampleBilinear(uTime = 0.25 -> t index 0.5 -> average of row0(t=0.1) and row1(t=0.3), uArc = 0.75)
            float expectedBilinear = 0.5f * (2.0f * 0.10f + 2.0f * 0.30f) + 10.0f * 0.75f;
            Assert.AreEqual(expectedBilinear, snap.SampleBilinear(0.25f, 0.75f), 1e-5f);

            // SampleAtTimeAndArc: 非等間隔区間 [0.30, 0.90] の中間時刻 t = 0.45 s（wt = 0.25）
            Assert.AreEqual(2.0f * 0.45f + 10.0f * 0.35f, snap.SampleAtTimeAndArc(0.45f, 0.35f), 1e-5f);
            // 境界外時刻クランプ（下限 t=0.10 / 上限 t=0.90）
            Assert.AreEqual(2.0f * 0.10f + 10.0f * 0.50f, snap.SampleAtTimeAndArc(-1.0f, 0.50f), 1e-5f);
            Assert.AreEqual(2.0f * 0.90f + 10.0f * 0.50f, snap.SampleAtTimeAndArc(5.0f, 0.50f), 1e-5f);
            // 非有限時刻は 0 を安全返却
            Assert.AreEqual(0.0f, snap.SampleAtTimeAndArc(float.NaN, 0.50f), 1e-6f);
        }

        [Test]
        public void KymographAnalyzer_TravelingGaussianWave_RecoversExactDelayAndWaveSpeed()
        {
            const float lengthMeters = 0.40f;
            const float trueWaveSpeed = 5.0f; // m/s -> root-to-tip delay = 0.40 / 5.0 = 0.080 s
            const float expectedDelay = lengthMeters / trueWaveSpeed;
            const float dt = 1.0f / 240.0f;
            const int timeSteps = 180; // 0.75 s
            const int arcSamples = 21;

            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = timeSteps;
            cfg.ArcLengthSamples = arcSamples;
            cfg.AxisMode = KymographAxisMode.WorldAxisRelativeToOrigin;
            cfg.UseRingBuffer = false;

            KymographRecorder recorder = new KymographRecorder(cfg);
            float[] row = new float[arcSamples];

            for (int ti = 0; ti < timeSteps; ti++)
            {
                float t = ti * dt;
                for (int a = 0; a < arcSamples; a++)
                {
                    float s = ((float)a / (arcSamples - 1)) * lengthMeters;
                    float arg = (t - 0.12f - s / trueWaveSpeed) / 0.025f;
                    // わずかな空間減衰（毛先側 0.75 倍）を含めても速度・遅延が正確に取れること
                    float amp = math.lerp(0.03f, 0.0225f, (float)a / (arcSamples - 1));
                    row[a] = amp * math.exp(-0.5f * arg * arg);
                }

                Assert.IsTrue(recorder.RecordRawProfile(row, lengthMeters, t));
            }

            KymographSnapshot snap = recorder.BuildSnapshot();
            KymographWaveAnalysis analysis = KymographAnalyzer.Analyze(snap, rootArcIndex: -1, onsetThresholdFraction: 0.15f);

            Assert.IsTrue(analysis.IsValid);
            Assert.IsTrue(analysis.AllFinite);
            Assert.AreEqual(0, analysis.RootArcIndex);
            Assert.AreEqual(arcSamples - 1, analysis.TipArcIndex);
            Assert.AreEqual(lengthMeters, analysis.EffectiveSpanMeters, 1e-5f);

            Assert.IsTrue(math.isfinite(analysis.OnsetDelaySeconds));
            Assert.IsTrue(math.isfinite(analysis.CrossCorrelationDelaySeconds));
            Assert.IsTrue(math.isfinite(analysis.MeanWaveSpeedMetersPerSec));
            Assert.IsTrue(math.isfinite(analysis.WaveSpeedRSquared));

            Assert.AreEqual(expectedDelay, analysis.OnsetDelaySeconds, 0.003f, $"Onset delay mismatch: {analysis.OnsetDelaySeconds:F4}s vs {expectedDelay:F4}s.");
            Assert.AreEqual(expectedDelay, analysis.CrossCorrelationDelaySeconds, 0.002f, $"XCorr delay mismatch: {analysis.CrossCorrelationDelaySeconds:F4}s vs {expectedDelay:F4}s.");
            Assert.AreEqual(trueWaveSpeed, analysis.MeanWaveSpeedMetersPerSec, trueWaveSpeed * 0.03f, $"Wave speed mismatch: {analysis.MeanWaveSpeedMetersPerSec:F3} m/s vs {trueWaveSpeed:F3} m/s.");
            Assert.Greater(analysis.WaveSpeedRSquared, 0.99f, $"Expected linear ridge R^2 > 0.99, got {analysis.WaveSpeedRSquared:F4}.");

            // 固定端 u=0 が常に振幅 0（TieLocalX 相当）のキモグラフでも、自動で最初の可動スライスから速度を正確に復元できること
            KymographRecorder clampedRootRecorder = new KymographRecorder(cfg);
            for (int ti = 0; ti < timeSteps; ti++)
            {
                float t = ti * dt;
                row[0] = 0.0f;
                for (int a = 1; a < arcSamples; a++)
                {
                    float s = ((float)a / (arcSamples - 1)) * lengthMeters;
                    float arg = (t - 0.12f - s / trueWaveSpeed) / 0.025f;
                    row[a] = 0.03f * math.exp(-0.5f * arg * arg);
                }

                Assert.IsTrue(clampedRootRecorder.RecordRawProfile(row, lengthMeters, t));
            }

            KymographWaveAnalysis clampedAnalysis = KymographAnalyzer.Analyze(clampedRootRecorder.BuildSnapshot());
            Assert.IsTrue(clampedAnalysis.IsValid);
            Assert.AreEqual(1, clampedAnalysis.RootArcIndex, "Auto root detection must skip zero-amplitude pinned root u=0.");
            Assert.IsTrue(math.isfinite(clampedAnalysis.MeanWaveSpeedMetersPerSec));
            Assert.AreEqual(trueWaveSpeed, clampedAnalysis.MeanWaveSpeedMetersPerSec, trueWaveSpeed * 0.03f);
            Assert.Greater(clampedAnalysis.WaveSpeedRSquared, 0.99f);
        }

        [Test]
        public void KymographAnalyzer_DampedOscillationAndInvalidSnapshot_MatchAnalyticContracts()
        {
            const float lengthMeters = 0.40f;
            const float truePeriod = 0.90f;
            const float trueTau = 1.0f; // 10% decay time = ln(10) * 1.0 ≈ 2.3026 s
            const float dt = 1.0f / 120.0f;
            const int timeSteps = 480; // 4.0 s
            const int arcSamples = 11;

            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = timeSteps;
            cfg.ArcLengthSamples = arcSamples;
            cfg.UseRingBuffer = false;

            KymographRecorder recorder = new KymographRecorder(cfg);
            float[] row = new float[arcSamples];

            for (int ti = 0; ti < timeSteps; ti++)
            {
                float t = ti * dt;
                float env = math.exp(-t / trueTau);
                float osc = math.cos(2.0f * math.PI * t / truePeriod);
                for (int a = 0; a < arcSamples; a++)
                {
                    float u = (float)a / (arcSamples - 1);
                    row[a] = 0.10f * u * env * osc;
                }

                Assert.IsTrue(recorder.RecordRawProfile(row, lengthMeters, t));
            }

            KymographWaveAnalysis analysis = KymographAnalyzer.Analyze(recorder.BuildSnapshot());
            Assert.IsTrue(analysis.IsValid);
            Assert.IsTrue(math.isfinite(analysis.TipFundamentalPeriodSeconds));
            Assert.IsTrue(math.isfinite(analysis.TipDecayTimeTo10PercentSeconds));
            Assert.AreEqual(truePeriod, analysis.TipFundamentalPeriodSeconds, 0.01f);
            Assert.AreEqual(2.3026f, analysis.TipDecayTimeTo10PercentSeconds, 0.05f);
            Assert.AreEqual(0.10f, analysis.MaxAbsDisplacementMeters, 1e-4f);

            // 空スナップショットでは例外落ちせず IsValid=false かつ全計測値が NaN であること
            KymographRecorder emptyRecorder = new KymographRecorder(cfg);
            KymographWaveAnalysis emptyAnalysis = KymographAnalyzer.Analyze(emptyRecorder.BuildSnapshot());
            Assert.IsFalse(emptyAnalysis.IsValid);
            Assert.IsTrue(math.isnan(emptyAnalysis.OnsetDelaySeconds));
            Assert.IsTrue(math.isnan(emptyAnalysis.MeanWaveSpeedMetersPerSec));
            Assert.IsTrue(math.isnan(emptyAnalysis.TipFundamentalPeriodSeconds));
            Assert.IsTrue(math.isnan(emptyAnalysis.TipDecayTimeTo10PercentSeconds));
        }

        [Test]
        public void KymographAnalyzer_CompareKymographs_MatchesAcrossDifferentRatesAndDetectsShiftFlipAndNoOverlap()
        {
            KymographSnapshot ref240 = BuildTravelingWaveSnapshot(sampleRateHz: 240, arcSamples: 25, waveSpeed: 4.5f, sign: 1.0f, timeShift: 0.0f, startTime: 0.0f);
            KymographSnapshot sim120Same = BuildTravelingWaveSnapshot(sampleRateHz: 120, arcSamples: 17, waveSpeed: 4.5f, sign: 1.0f, timeShift: 0.0f, startTime: 0.0f);
            KymographSnapshot sim120Flipped = BuildTravelingWaveSnapshot(sampleRateHz: 120, arcSamples: 17, waveSpeed: 4.5f, sign: -1.0f, timeShift: 0.0f, startTime: 0.0f);
            KymographSnapshot sim120Delayed = BuildTravelingWaveSnapshot(sampleRateHz: 120, arcSamples: 17, waveSpeed: 3.0f, sign: 1.0f, timeShift: 0.04f, startTime: 0.0f);
            KymographSnapshot disjointWindow = BuildTravelingWaveSnapshot(sampleRateHz: 120, arcSamples: 17, waveSpeed: 4.5f, sign: 1.0f, timeShift: 0.0f, startTime: 2.0f);

            // 1. 異なるフレームレート（240Hz vs 120Hz）・異なる弧長分割（25 vs 17）の同一波動は高精度一致
            KymographComparisonResult sameRes = KymographAnalyzer.Compare(sim120Same, ref240);
            Assert.IsTrue(sameRes.IsValid);
            Assert.Less(sameRes.RmsDisplacementErrorMeters, 1.0e-3f);
            Assert.Greater(sameRes.NormalizedCorrelation, 0.998f);
            Assert.IsTrue(math.isfinite(sameRes.WaveSpeedDiffMetersPerSec));
            Assert.Less(math.abs(sameRes.WaveSpeedDiffMetersPerSec), 0.25f);

            // 2. 符号反転波形は相関 ≈ -1.0、RMS 誤差が明確に増大
            KymographComparisonResult flipRes = KymographAnalyzer.Compare(sim120Flipped, ref240);
            Assert.IsTrue(flipRes.IsValid);
            Assert.Less(flipRes.NormalizedCorrelation, -0.99f);
            Assert.Greater(flipRes.RmsDisplacementErrorMeters, 0.005f);

            // 3. 速度低下＋時間シフト波形は誤差増大・相関低下・WaveSpeedDiff < 0
            KymographComparisonResult delayedRes = KymographAnalyzer.Compare(sim120Delayed, ref240);
            Assert.IsTrue(delayedRes.IsValid);
            Assert.Greater(delayedRes.RmsDisplacementErrorMeters, sameRes.RmsDisplacementErrorMeters * 5.0f);
            Assert.Less(delayedRes.NormalizedCorrelation, 0.85f);
            Assert.Less(delayedRes.WaveSpeedDiffMetersPerSec, -1.0f);

            // 4. 時間重複がない 2 スナップショットの比較は IsValid=false かつ全指標フィールドが NaN を返すこと（Minor 13）
            KymographComparisonResult disjointRes = KymographAnalyzer.Compare(disjointWindow, ref240);
            Assert.IsFalse(disjointRes.IsValid);
            Assert.IsTrue(math.isnan(disjointRes.RmsDisplacementErrorMeters));
            Assert.IsTrue(math.isnan(disjointRes.MaxAbsDisplacementErrorMeters));
            Assert.IsTrue(math.isnan(disjointRes.NormalizedCorrelation));
            Assert.IsTrue(math.isnan(disjointRes.OnsetDelayDiffSeconds));
            Assert.IsTrue(math.isnan(disjointRes.WaveSpeedDiffMetersPerSec));
            Assert.IsTrue(math.isnan(disjointRes.DecayTimeDiffSeconds));
        }

        [Test]
        public void KymographHeatmapGenerator_ColormapsVerticalFlipInPlaceAndPpmP6AreExact()
        {
            // 1. 3 種の発散カラーマップ極性検証（-1 / 0 / +1）
            KymographHeatmapGenerator.MapSignedValueToRgba32(-1.0f, KymographColormap.BlueWhiteRed, out byte bwrNegR, out byte _, out byte bwrNegB, out byte bwrNegA);
            KymographHeatmapGenerator.MapSignedValueToRgba32(0.0f, KymographColormap.BlueWhiteRed, out byte bwrZeroR, out byte bwrZeroG, out byte bwrZeroB, out byte bwrZeroA);
            KymographHeatmapGenerator.MapSignedValueToRgba32(1.0f, KymographColormap.BlueWhiteRed, out byte bwrPosR, out byte _, out byte bwrPosB, out byte bwrPosA);

            Assert.Greater(bwrNegB, bwrNegR + 100, "BlueWhiteRed(-1) must be strongly blue.");
            Assert.AreEqual(255, bwrZeroR);
            Assert.AreEqual(255, bwrZeroG);
            Assert.AreEqual(255, bwrZeroB);
            Assert.Greater(bwrPosR, bwrPosB + 100, "BlueWhiteRed(+1) must be strongly red.");
            Assert.AreEqual(255, bwrNegA);
            Assert.AreEqual(255, bwrZeroA);
            Assert.AreEqual(255, bwrPosA);

            KymographHeatmapGenerator.MapSignedValueToRgba32(-1.0f, KymographColormap.CyanBlackOrange, out byte cboNegR, out byte _, out byte cboNegB, out _);
            KymographHeatmapGenerator.MapSignedValueToRgba32(0.0f, KymographColormap.CyanBlackOrange, out byte cboZeroR, out byte cboZeroG, out byte cboZeroB, out _);
            KymographHeatmapGenerator.MapSignedValueToRgba32(1.0f, KymographColormap.CyanBlackOrange, out byte cboPosR, out byte _, out byte cboPosB, out _);
            Assert.Greater(cboNegB, cboNegR + 150);
            Assert.Less(cboZeroR + cboZeroG + cboZeroB, 80);
            Assert.Greater(cboPosR, cboPosB + 150);

            KymographHeatmapGenerator.MapSignedValueToRgba32(-1.0f, KymographColormap.GrayscaleSigned, out byte gNeg, out _, out _, out _);
            KymographHeatmapGenerator.MapSignedValueToRgba32(0.0f, KymographColormap.GrayscaleSigned, out byte gZero, out _, out _, out _);
            KymographHeatmapGenerator.MapSignedValueToRgba32(1.0f, KymographColormap.GrayscaleSigned, out byte gPos, out _, out _, out _);
            Assert.AreEqual(0, gNeg);
            Assert.That(gZero, Is.InRange(127, 128));
            Assert.AreEqual(255, gPos);

            // 2. スナップショットから RGBA32 生成・上下反転・インプレース描画・PPM P6 エンコード検証
            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = 8;
            cfg.ArcLengthSamples = 4;
            cfg.UseRingBuffer = false;
            KymographRecorder rec = new KymographRecorder(cfg);

            // 根元 (arc=0) は -0.10 m、毛先 (arc=3) は +0.10 m となる非対称パターン
            float[] gradRow = { -0.10f, -0.03f, 0.03f, 0.10f };
            for (int t = 0; t < 8; t++)
            {
                Assert.IsTrue(rec.RecordRawProfile(gradRow, 0.40f, t * 0.01f));
            }

            KymographSnapshot snap = rec.BuildSnapshot();
            KymographHeatmapOptions topDownOpts = KymographHeatmapOptions.Default;
            topDownOpts.OutputWidth = 16;
            topDownOpts.OutputHeight = 8;
            topDownOpts.Colormap = KymographColormap.BlueWhiteRed;
            topDownOpts.FlipVerticalForUnityTexture = false;

            KymographHeatmapImage topDownImg = KymographHeatmapGenerator.GenerateRgba32(snap, topDownOpts);
            Assert.IsTrue(topDownImg.IsValid);
            Assert.AreEqual(16, topDownImg.Width);
            Assert.AreEqual(8, topDownImg.Height);
            Assert.AreEqual(0.10f, topDownImg.EffectiveScaleMeters, 1e-5f);

            // トップダウン: 上端 y=0（根元 -0.10）は青、下端 y=7（毛先 +0.10）は赤
            int topIdx = 0;
            int bottomIdx = (topDownImg.Height - 1) * topDownImg.Width * 4;
            Assert.Greater(topDownImg.Rgba32Pixels[topIdx + 2], topDownImg.Rgba32Pixels[topIdx] + 100);
            Assert.Greater(topDownImg.Rgba32Pixels[bottomIdx], topDownImg.Rgba32Pixels[bottomIdx + 2] + 100);

            // Unity Texture2D 向け上下反転（FlipVerticalForUnityTexture = true）は行順が厳密に逆転すること
            KymographHeatmapOptions flippedOpts = topDownOpts;
            flippedOpts.FlipVerticalForUnityTexture = true;
            KymographHeatmapImage flippedImg = KymographHeatmapGenerator.GenerateRgba32(snap, flippedOpts);
            Assert.IsTrue(flippedImg.IsValid);
            int rowBytes = topDownImg.Width * 4;
            for (int y = 0; y < topDownImg.Height; y++)
            {
                int mirroredY = topDownImg.Height - 1 - y;
                for (int b = 0; b < rowBytes; b++)
                {
                    Assert.AreEqual(
                        topDownImg.Rgba32Pixels[y * rowBytes + b],
                        flippedImg.Rgba32Pixels[mirroredY * rowBytes + b],
                        $"Vertical flip mismatch at row {y}, byte {b}.");
                }
            }

            // インプレース描画（RenderRgba32Into）が GenerateRgba32 と完全一致し、配列長不足時は ArgumentException
            byte[] reuseBuf = new byte[topDownImg.Width * topDownImg.Height * 4];
            KymographHeatmapGenerator.RenderRgba32Into(snap, topDownOpts, reuseBuf, out int rw, out int rh, out float rScale);
            Assert.AreEqual(topDownImg.Width, rw);
            Assert.AreEqual(topDownImg.Height, rh);
            Assert.AreEqual(topDownImg.EffectiveScaleMeters, rScale, 1e-6f);
            Assert.AreEqual(topDownImg.Rgba32Pixels, reuseBuf);

            Assert.Throws<ArgumentException>(() =>
                KymographHeatmapGenerator.RenderRgba32Into(snap, topDownOpts, new byte[reuseBuf.Length - 1], out _, out _, out _));

            // PPM (P6) エンコードのヘッダと全 RGB バイト完全一致、および不正サイズ拒否
            byte[] ppm = KymographHeatmapGenerator.EncodePpmP6(topDownImg.Rgba32Pixels, topDownImg.Width, topDownImg.Height);
            byte[] expectedHeader = Encoding.ASCII.GetBytes("P6\n16 8\n255\n");
            Assert.AreEqual(expectedHeader.Length + 16 * 8 * 3, ppm.Length);
            for (int i = 0; i < expectedHeader.Length; i++)
            {
                Assert.AreEqual(expectedHeader[i], ppm[i]);
            }

            for (int p = 0; p < 16 * 8; p++)
            {
                int rgbaBase = p * 4;
                int ppmBase = expectedHeader.Length + p * 3;
                Assert.AreEqual(topDownImg.Rgba32Pixels[rgbaBase], ppm[ppmBase]);
                Assert.AreEqual(topDownImg.Rgba32Pixels[rgbaBase + 1], ppm[ppmBase + 1]);
                Assert.AreEqual(topDownImg.Rgba32Pixels[rgbaBase + 2], ppm[ppmBase + 2]);
            }

            Assert.Throws<ArgumentOutOfRangeException>(() => KymographHeatmapGenerator.EncodePpmP6(topDownImg.Rgba32Pixels, 0, 8));
            Assert.Throws<ArgumentException>(() => KymographHeatmapGenerator.EncodePpmP6(new byte[10], 16, 8));
        }

        [Test]
        public void KymographHeatmapGenerator_FixedScaleGammaNonFiniteAndInPlaceZeroGc_MatchContracts()
        {
            // Minor 12: 固定対称スケーリング・ガンマ変換・非有限値入力の安全フォールバック
            float[] times = { 0.0f, 0.01f };
            float[] arcs = { 0.0f, 1.0f };
            float[] disp = { 0.025f, 0.025f, 0.025f, 0.025f };
            KymographSnapshot snap = new KymographSnapshot(2, 2, 0.40f, 0.01f, KymographAxisMode.TieLocalX, times, arcs, disp);

            // 固定スケール 0.10 m -> normalized = +0.25
            KymographHeatmapOptions linearOpts = KymographHeatmapOptions.Default;
            linearOpts.OutputWidth = 4;
            linearOpts.OutputHeight = 4;
            linearOpts.Colormap = KymographColormap.GrayscaleSigned;
            linearOpts.MaxAbsDisplacementMeters = 0.10f;
            linearOpts.Gamma = 1.0f;

            KymographHeatmapOptions brightGammaOpts = linearOpts;
            brightGammaOpts.Gamma = 0.5f; // 0.25^0.5 = 0.50 -> より強く表示

            KymographHeatmapOptions darkGammaOpts = linearOpts;
            darkGammaOpts.Gamma = 2.0f; // 0.25^2.0 = 0.0625 -> 弱く表示

            KymographHeatmapImage linearImg = KymographHeatmapGenerator.GenerateRgba32(snap, linearOpts);
            KymographHeatmapImage brightImg = KymographHeatmapGenerator.GenerateRgba32(snap, brightGammaOpts);
            KymographHeatmapImage darkImg = KymographHeatmapGenerator.GenerateRgba32(snap, darkGammaOpts);

            Assert.AreEqual(0.10f, linearImg.EffectiveScaleMeters, 1e-6f);
            Assert.Greater(brightImg.Rgba32Pixels[0], linearImg.Rgba32Pixels[0], "Gamma < 1 must boost mid-amplitude contrast.");
            Assert.Less(darkImg.Rgba32Pixels[0], linearImg.Rgba32Pixels[0], "Gamma > 1 must compress mid-amplitude contrast.");

            // 非有限値（NaN / Inf）を含むスナップショットでも破綻せず、非有限画素はゼロ色（白）へフォールバックすること
            float[] nonFiniteDisp = { float.NaN, 0.05f, float.PositiveInfinity, -0.05f };
            KymographSnapshot nonFiniteSnap = new KymographSnapshot(2, 2, 0.40f, 0.01f, KymographAxisMode.TieLocalX, times, arcs, nonFiniteDisp);
            KymographHeatmapOptions bwrOpts = KymographHeatmapOptions.Default;
            bwrOpts.OutputWidth = 2;
            bwrOpts.OutputHeight = 2;
            bwrOpts.Colormap = KymographColormap.BlueWhiteRed;

            KymographHeatmapImage nfImg = KymographHeatmapGenerator.GenerateRgba32(nonFiniteSnap, bwrOpts);
            Assert.IsTrue(nfImg.IsValid);
            Assert.AreEqual(0.05f, nfImg.EffectiveScaleMeters, 1e-5f);
            // (x=0, y=0) は NaN -> 白 (255, 255, 255)
            Assert.AreEqual(255, nfImg.Rgba32Pixels[0]);
            Assert.AreEqual(255, nfImg.Rgba32Pixels[1]);
            Assert.AreEqual(255, nfImg.Rgba32Pixels[2]);
            // (x=0, y=1) は +0.05 -> 赤
            int posIdx = 2 * 4;
            Assert.Greater(nfImg.Rgba32Pixels[posIdx], nfImg.Rgba32Pixels[posIdx + 2] + 100);

            // Minor 10: RenderRgba32Into のインプレース描画が Zero-GC であること
            byte[] reuseBuf = new byte[linearImg.Width * linearImg.Height * 4];
            KymographHeatmapGenerator.RenderRgba32Into(snap, linearOpts, reuseBuf, out _, out _, out _);
            long allocBefore = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 0; k < 20; k++)
            {
                KymographHeatmapGenerator.RenderRgba32Into(snap, linearOpts, reuseBuf, out _, out _, out _);
            }
            long allocAfter = GC.GetAllocatedBytesForCurrentThread();
            Assert.AreEqual(0L, allocAfter - allocBefore, "RenderRgba32Into hot path must allocate 0 managed bytes.");
        }

        [Test]
        public void KymographEndToEnd_PonytailSolverPulseExcitation_MatchesSpecPropagationAndProducesNonFlatHeatmap()
        {
            HairProfile profile = PhysicsKpiMeasurer.CreateSingleRepresentativeRodProfile(HairProfile.Default);
            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            TieFrame baseTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(baseTie);

            using var solver = new PonytailSolver(profile, config, baseTie, Allocator.Temp);

            // 1.5 秒重力静定
            int settleSteps = (int)math.round(1.5f / dt);
            solver.StepSubsteps(settleSteps, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            // 根元横パルス励起（80 ms, +3 cm）を 240 Hz 相当でキモグラフ記録（ワールド +X 軸変位）
            KymographConfig kymoCfg = KymographConfig.Default;
            kymoCfg.MaxTimeSamples = 256;
            kymoCfg.ArcLengthSamples = 21;
            kymoCfg.SampleIntervalSeconds = 1.0f / 240.0f;
            kymoCfg.RodIndex = 0;
            kymoCfg.AxisMode = KymographAxisMode.WorldAxisRelativeToOrigin;
            kymoCfg.ReferenceOrigin = baseTie.Position;
            kymoCfg.WorldAxis = new float3(1.0f, 0.0f, 0.0f);
            kymoCfg.UseRingBuffer = false;

            KymographRecorder recorder = new KymographRecorder(kymoCfg);

            const float pulseDuration = 0.08f;
            const float pulseAmplitude = 0.03f;
            int measureSteps = (int)math.round(0.60f / dt); // 576 substeps

            TieFrame prevTie = baseTie;
            recorder.RecordSample(solver.State, baseTie, 0.0f);

            for (int k = 1; k <= measureSteps; k++)
            {
                float t = k * dt;
                float dx = t <= pulseDuration
                    ? pulseAmplitude * math.sin(math.PI * (t / pulseDuration))
                    : 0.0f;

                TieFrame currTie = new TieFrame(baseTie.Position + new float3(dx, 0.0f, 0.0f), baseTie.Rotation);
                solver.StepSubsteps(1, dt, new TieFramePair(prevTie, currTie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                recorder.TryRecordSampleAtInterval(solver.State, currTie, t);
                prevTie = currTie;
            }

            KymographSnapshot snap = recorder.BuildSnapshot();
            Assert.IsTrue(snap.IsValid);
            Assert.IsTrue(snap.AreAllValuesFinite());
            Assert.GreaterOrEqual(snap.TimeCount, 120);

            KymographWaveAnalysis analysis = KymographAnalyzer.Analyze(snap, rootArcIndex: 0, onsetThresholdFraction: 0.15f);
            Assert.IsTrue(analysis.IsValid);
            Assert.IsTrue(math.isfinite(analysis.OnsetDelaySeconds));
            Assert.IsTrue(math.isfinite(analysis.MeanWaveSpeedMetersPerSec));
            Assert.That(
                analysis.OnsetDelaySeconds,
                Is.InRange(0.040f, 0.100f),
                $"End-to-end kymograph propagation delay must sit in spec §4.2 [40, 100] ms, got {analysis.OnsetDelaySeconds * 1000f:F2} ms.");
            Assert.Greater(analysis.MeanWaveSpeedMetersPerSec, 1.0f);
            Assert.Less(analysis.MeanWaveSpeedMetersPerSec, 20.0f);

            // ヒートマップ画像データ生成と非平坦・正変位カラー出現確認
            KymographHeatmapOptions hmOpts = KymographHeatmapOptions.Default;
            hmOpts.OutputWidth = 128;
            hmOpts.OutputHeight = 64;
            hmOpts.Colormap = KymographColormap.BlueWhiteRed;

            KymographHeatmapImage image = KymographHeatmapGenerator.GenerateRgba32(snap, hmOpts);
            Assert.IsTrue(image.IsValid);
            Assert.Greater(image.EffectiveScaleMeters, 0.01f);

            bool sawReddish = false;
            bool sawNearWhite = false;
            for (int p = 0; p < image.Width * image.Height; p++)
            {
                byte r = image.Rgba32Pixels[p * 4];
                byte g = image.Rgba32Pixels[p * 4 + 1];
                byte b = image.Rgba32Pixels[p * 4 + 2];
                if (r > b + 40) sawReddish = true;
                if (r > 240 && g > 240 && b > 240) sawNearWhite = true;
            }

            Assert.IsTrue(sawReddish, "Positive lateral wave pulse must render red-tinted ridge on BlueWhiteRed kymograph.");
            Assert.IsTrue(sawNearWhite, "Zero-displacement background must render near-white on BlueWhiteRed kymograph.");
        }

        private static KymographSnapshot BuildTravelingWaveSnapshot(
            int sampleRateHz,
            int arcSamples,
            float waveSpeed,
            float sign,
            float timeShift,
            float startTime)
        {
            const float lengthMeters = 0.40f;
            const float durationSeconds = 0.60f;
            int timeSteps = (int)math.round(durationSeconds * sampleRateHz) + 1;
            float dt = 1.0f / sampleRateHz;

            KymographConfig cfg = KymographConfig.Default;
            cfg.MaxTimeSamples = timeSteps;
            cfg.ArcLengthSamples = arcSamples;
            cfg.UseRingBuffer = false;

            KymographRecorder rec = new KymographRecorder(cfg);
            float[] row = new float[arcSamples];

            for (int ti = 0; ti < timeSteps; ti++)
            {
                float t = startTime + ti * dt;
                float localT = ti * dt;
                for (int a = 0; a < arcSamples; a++)
                {
                    float s = ((float)a / (arcSamples - 1)) * lengthMeters;
                    float arg = (localT - 0.12f - timeShift - s / waveSpeed) / 0.028f;
                    row[a] = sign * 0.04f * math.exp(-0.5f * arg * arg);
                }

                rec.RecordRawProfile(row, lengthMeters, t);
            }

            return rec.BuildSnapshot();
        }
    }
}
