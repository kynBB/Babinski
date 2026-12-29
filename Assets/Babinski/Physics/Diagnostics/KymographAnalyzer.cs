using System;
using Unity.Mathematics;

namespace Babinski.Physics.Diagnostics
{
    /// <summary>
    /// キモグラフ（時間×弧長×横変位）から抽出した波動伝播速度・伝播遅延・減衰・周期の定量解析結果。
    ///
    /// <para><b>非有限値（NaN / PositiveInfinity）返却契約:</b>
    /// 測定不能な指標は <see cref="float.NaN"/>、期間内に減衰しきらない減衰時間は <see cref="float.PositiveInfinity"/> を返す。
    /// NUnit の範囲アサート（<c>Assert.LessOrEqual</c> 等）を行う前に必ず <c>math.isfinite</c> を検証すること。</para>
    /// </summary>
    public struct KymographWaveAnalysis
    {
        public bool IsValid;

        /// <summary>入力スナップショットの全サンプル値が有限（NaN / Inf なし）であったか（出力各指標の有限性は個別に math.isfinite で確認すること）。</summary>
        public bool AllFinite;

        /// <summary>伝播追跡の開始弧長インデックス（根元または最初の有意振幅スライス）。</summary>
        public int RootArcIndex;

        /// <summary>伝播追跡の終端弧長インデックス（毛先）。</summary>
        public int TipArcIndex;

        /// <summary>追跡開始スライスから毛先までの弧長スパン [m]（フレーム別全長の時間平均に基づく）。</summary>
        public float EffectiveSpanMeters;

        /// <summary>開始スライス→毛先の立ち上がり伝播遅延 [s]（測定不能時は NaN）。</summary>
        public float OnsetDelaySeconds;

        /// <summary>開始スライス→毛先の正規化相互相関（サブサンプル補間付き）伝播遅延 [s]（測定不能時は NaN）。</summary>
        public float CrossCorrelationDelaySeconds;

        /// <summary>各弧長スライスの相互相関到達時刻に対する最小二乗直線フィットから求めた波動伝播速度 [m/s]（測定不能時は NaN）。</summary>
        public float MeanWaveSpeedMetersPerSec;

        /// <summary>波動伝播速度フィットの決定係数 R^2 in [0, 1]（測定不能時は NaN）。</summary>
        public float WaveSpeedRSquared;

        /// <summary>毛先スライスの1次基本周期 T1 [s]（測定不能時は NaN）。</summary>
        public float TipFundamentalPeriodSeconds;

        /// <summary>毛先スライスの10%ピーク包絡線減衰時間 [s]（未減衰時は PositiveInfinity、測定不能時は NaN）。</summary>
        public float TipDecayTimeTo10PercentSeconds;

        /// <summary>キモグラフ全体の最大絶対横変位 [m]。</summary>
        public float MaxAbsDisplacementMeters;

        /// <summary>弧長ごとの最大絶対振幅 [m]（長さ: ArcSampleCount）。</summary>
        public float[] SpatialPeakAmplitudes;
    }

    /// <summary>
    /// 2 つのキモグラフ（例: シミュレーション結果 vs 実写スロー動画抽出参照）の定量照合結果。
    /// </summary>
    public struct KymographComparisonResult
    {
        public bool IsValid;
        public int SampledTimeCount;
        public int SampledArcCount;
        public float OverlapDurationSeconds;

        /// <summary>共通時間・弧長グリッド上の横変位 RMS 誤差 [m]。</summary>
        public float RmsDisplacementErrorMeters;

        /// <summary>共通時間・弧長グリッド上の横変位最大絶対誤差 [m]。</summary>
        public float MaxAbsDisplacementErrorMeters;

        /// <summary>2 次元時空グリッド全体のピアソン正規化相関係数 [-1, 1]（分散ゼロ時は NaN）。</summary>
        public float NormalizedCorrelation;

        /// <summary>立ち上がり伝播遅延の差 (simulated - reference) [s]（どちらかが NaN なら NaN）。</summary>
        public float OnsetDelayDiffSeconds;

        /// <summary>波動伝播速度の差 (simulated - reference) [m/s]（どちらかが NaN なら NaN）。</summary>
        public float WaveSpeedDiffMetersPerSec;

        /// <summary>毛先 10% 減衰時間の差 (simulated - reference) [s]（どちらかが非有限なら NaN）。</summary>
        public float DecayTimeDiffSeconds;
    }

    /// <summary>
    /// キモグラフ（時間×弧長×横変位）から波動伝播速度・伝播遅延・減衰時間・基本周期を抽出し、
    /// 参照キモグラフ（実写動画または別パラメータ結果）との定量照合を行うオフライン解析器（Pure C# / UnityEngine 非依存）。
    /// </summary>
    public static class KymographAnalyzer
    {
        private const float MinCorrelationForFit = 0.40f;
        private const float MinAmplitudeFloorMeters = 1.0e-6f;
        private const float DefaultMaxLagSeconds = 0.40f;
        private const int MinCorrelationOverlapSamples = 8;

        /// <summary>
        /// キモグラフ・スナップショットから波動伝播速度・伝播遅延・毛先減衰時間・基本周期を解析する。
        /// </summary>
        /// <param name="snapshot">解析対象のキモグラフ・スナップショット。</param>
        /// <param name="rootArcIndex">伝播追跡の開始弧長インデックス。負値指定時は有意振幅を持つ最根元スライスを自動選択する。</param>
        /// <param name="onsetThresholdFraction">立ち上がり遅延検出のピーク比閾値（既定 0.15）。</param>
        /// <param name="maxLagSeconds">相互相関探索の最大ラグ [s]（既定 0.40 s）。</param>
        public static KymographWaveAnalysis Analyze(
            KymographSnapshot snapshot,
            int rootArcIndex = -1,
            float onsetThresholdFraction = 0.15f,
            float maxLagSeconds = DefaultMaxLagSeconds)
        {
            KymographWaveAnalysis result = new KymographWaveAnalysis
            {
                IsValid = false,
                AllFinite = false,
                RootArcIndex = -1,
                TipArcIndex = -1,
                EffectiveSpanMeters = float.NaN,
                OnsetDelaySeconds = float.NaN,
                CrossCorrelationDelaySeconds = float.NaN,
                MeanWaveSpeedMetersPerSec = float.NaN,
                WaveSpeedRSquared = float.NaN,
                TipFundamentalPeriodSeconds = float.NaN,
                TipDecayTimeTo10PercentSeconds = float.NaN,
                MaxAbsDisplacementMeters = float.NaN,
                SpatialPeakAmplitudes = Array.Empty<float>()
            };

            if (snapshot == null || !snapshot.IsValid || !snapshot.AreAllValuesFinite())
            {
                return result;
            }

            float effectiveTotalLengthMeters = snapshot.MeanTotalLengthMeters;
            if (!math.isfinite(effectiveTotalLengthMeters) || effectiveTotalLengthMeters <= 0.0f)
            {
                return result;
            }

            float safeMaxLag = (math.isfinite(maxLagSeconds) && maxLagSeconds >= 0.0f)
                ? maxLagSeconds
                : DefaultMaxLagSeconds;

            int timeCount = snapshot.TimeCount;
            int arcCount = snapshot.ArcSampleCount;
            float dt = snapshot.SampleDtSeconds;

            ReadOnlySpan<float> displacements = snapshot.Displacements;
            ReadOnlySpan<float> normalizedArcCoords = snapshot.NormalizedArcCoords;

            float[] spatialPeaks = new float[arcCount];
            float globalMaxAbs = 0.0f;
            for (int a = 0; a < arcCount; a++)
            {
                float peak = 0.0f;
                for (int t = 0; t < timeCount; t++)
                {
                    peak = math.max(peak, math.abs(displacements[t * arcCount + a]));
                }

                spatialPeaks[a] = peak;
                globalMaxAbs = math.max(globalMaxAbs, peak);
            }

            result.AllFinite = true;
            result.MaxAbsDisplacementMeters = globalMaxAbs;
            result.SpatialPeakAmplitudes = spatialPeaks;

            int tipIndex = arcCount - 1;
            float[] tipSeries = snapshot.ExtractArcTimeSeries(tipIndex);
            result.TipArcIndex = tipIndex;
            result.TipFundamentalPeriodSeconds = PhysicsKpiMetrics.EstimateFundamentalPeriodSeconds(tipSeries, dt, 0.0f, 0.15f);
            result.TipDecayTimeTo10PercentSeconds = PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(tipSeries, dt, 0.10f, 0.0f);

            int resolvedRootIndex = ResolveRootArcIndex(spatialPeaks, globalMaxAbs, rootArcIndex);
            result.RootArcIndex = resolvedRootIndex;

            if (resolvedRootIndex < 0 || resolvedRootIndex >= tipIndex)
            {
                result.IsValid = rootArcIndex < 0;
                return result;
            }

            float rootArcMeters = normalizedArcCoords[resolvedRootIndex] * effectiveTotalLengthMeters;
            float tipArcMeters = normalizedArcCoords[tipIndex] * effectiveTotalLengthMeters;
            float spanMeters = tipArcMeters - rootArcMeters;
            result.EffectiveSpanMeters = spanMeters;

            float[] rootSeries = snapshot.ExtractArcTimeSeries(resolvedRootIndex);
            result.OnsetDelaySeconds = PhysicsKpiMetrics.EstimateOnsetPropagationDelaySeconds(
                rootSeries,
                tipSeries,
                dt,
                onsetThresholdFraction);

            float tipLag = EstimateSubsampleCrossCorrelationLagSeconds(rootSeries, tipSeries, dt, safeMaxLag, out float tipCorr);
            result.CrossCorrelationDelaySeconds = tipCorr >= MinCorrelationForFit ? tipLag : float.NaN;

            // 全弧長スライス（resolvedRootIndex..tipIndex）で相互相関到達時刻を計測し、
            // 直線回帰 t(s) = a + b * s からキモグラフの波動伝播速度 v = 1 / b と R^2 を算出する。
            int sliceCount = tipIndex - resolvedRootIndex + 1;
            double[] fitS = new double[sliceCount];
            double[] fitT = new double[sliceCount];
            int fitCount = 0;

            float ampFloor = math.max(MinAmplitudeFloorMeters, globalMaxAbs * 0.02f);
            for (int a = resolvedRootIndex; a <= tipIndex; a++)
            {
                if (spatialPeaks[a] < ampFloor)
                {
                    continue;
                }

                float sRel = (normalizedArcCoords[a] - normalizedArcCoords[resolvedRootIndex]) * effectiveTotalLengthMeters;
                float lagSec;
                float corr;

                if (a == resolvedRootIndex)
                {
                    lagSec = 0.0f;
                    corr = 1.0f;
                }
                else
                {
                    float[] slice = snapshot.ExtractArcTimeSeries(a);
                    lagSec = EstimateSubsampleCrossCorrelationLagSeconds(rootSeries, slice, dt, safeMaxLag, out corr);
                }

                if (math.isfinite(lagSec) && corr >= MinCorrelationForFit)
                {
                    fitS[fitCount] = sRel;
                    fitT[fitCount] = lagSec;
                    fitCount++;
                }
            }

            if (fitCount >= 2)
            {
                FitWaveSpeedLinearRegression(fitS, fitT, fitCount, out float waveSpeed, out float rSquared);
                result.MeanWaveSpeedMetersPerSec = waveSpeed;
                result.WaveSpeedRSquared = rSquared;
            }

            result.IsValid = true;
            return result;
        }

        /// <summary>
        /// 2 つのキモグラフを共通時間区間・共通弧長グリッド上で双線形比較し、RMS 誤差・相関係数・物理指標差を算出する。
        /// サンプリングレート（例: 240fps 実写 vs 120fps シミュレーション）が異なっても直接比較可能。
        /// </summary>
        public static KymographComparisonResult Compare(
            KymographSnapshot simulated,
            KymographSnapshot reference,
            int evalTimeSamples = 0,
            int evalArcSamples = 0)
        {
            KymographComparisonResult result = new KymographComparisonResult
            {
                IsValid = false,
                RmsDisplacementErrorMeters = float.NaN,
                MaxAbsDisplacementErrorMeters = float.NaN,
                NormalizedCorrelation = float.NaN,
                OnsetDelayDiffSeconds = float.NaN,
                WaveSpeedDiffMetersPerSec = float.NaN,
                DecayTimeDiffSeconds = float.NaN
            };

            if (simulated == null || reference == null ||
                !simulated.IsValid || !reference.IsValid ||
                !simulated.AreAllValuesFinite() || !reference.AreAllValuesFinite())
            {
                return result;
            }

            float tStart = math.max(simulated.Timestamps[0], reference.Timestamps[0]);
            float tEnd = math.min(simulated.Timestamps[simulated.TimeCount - 1], reference.Timestamps[reference.TimeCount - 1]);
            float overlap = tEnd - tStart;
            if (!math.isfinite(overlap) || overlap <= 1.0e-6f)
            {
                return result;
            }

            int timeGrid = evalTimeSamples > 0
                ? math.clamp(evalTimeSamples, 2, 2048)
                : math.clamp(math.max(simulated.TimeCount, reference.TimeCount), 2, 1024);
            int arcGrid = evalArcSamples > 0
                ? math.clamp(evalArcSamples, 2, 256)
                : math.clamp(math.max(simulated.ArcSampleCount, reference.ArcSampleCount), 2, 128);

            int totalPoints = timeGrid * arcGrid;
            double sumSim = 0.0;
            double sumRef = 0.0;
            double sumSqDiff = 0.0;
            float maxAbsDiff = 0.0f;

            // 1 パス目: RMS 誤差・最大誤差・平均
            for (int ti = 0; ti < timeGrid; ti++)
            {
                float t = tStart + overlap * ((float)ti / (timeGrid - 1));
                for (int ai = 0; ai < arcGrid; ai++)
                {
                    float uArc = (float)ai / (arcGrid - 1);
                    float sVal = simulated.SampleAtTimeAndArc(t, uArc);
                    float rVal = reference.SampleAtTimeAndArc(t, uArc);

                    double diff = (double)sVal - rVal;
                    sumSqDiff += diff * diff;
                    maxAbsDiff = math.max(maxAbsDiff, math.abs(sVal - rVal));
                    sumSim += sVal;
                    sumRef += rVal;
                }
            }

            double meanSim = sumSim / totalPoints;
            double meanRef = sumRef / totalPoints;

            // 2 パス目: 平均除去・ピアソン正規化相関係数
            double dot = 0.0;
            double varSim = 0.0;
            double varRef = 0.0;
            for (int ti = 0; ti < timeGrid; ti++)
            {
                float t = tStart + overlap * ((float)ti / (timeGrid - 1));
                for (int ai = 0; ai < arcGrid; ai++)
                {
                    float uArc = (float)ai / (arcGrid - 1);
                    double ds = simulated.SampleAtTimeAndArc(t, uArc) - meanSim;
                    double dr = reference.SampleAtTimeAndArc(t, uArc) - meanRef;
                    dot += ds * dr;
                    varSim += ds * ds;
                    varRef += dr * dr;
                }
            }

            double denom = Math.Sqrt(varSim * varRef);
            float correlation = denom > 1.0e-12
                ? (float)math.clamp(dot / denom, -1.0, 1.0)
                : float.NaN;

            KymographWaveAnalysis simAnalysis = Analyze(simulated);
            KymographWaveAnalysis refAnalysis = Analyze(reference);

            result.IsValid = true;
            result.SampledTimeCount = timeGrid;
            result.SampledArcCount = arcGrid;
            result.OverlapDurationSeconds = overlap;
            result.RmsDisplacementErrorMeters = (float)Math.Sqrt(sumSqDiff / totalPoints);
            result.MaxAbsDisplacementErrorMeters = maxAbsDiff;
            result.NormalizedCorrelation = correlation;
            result.OnsetDelayDiffSeconds = (math.isfinite(simAnalysis.OnsetDelaySeconds) && math.isfinite(refAnalysis.OnsetDelaySeconds))
                ? (simAnalysis.OnsetDelaySeconds - refAnalysis.OnsetDelaySeconds)
                : float.NaN;
            result.WaveSpeedDiffMetersPerSec = (math.isfinite(simAnalysis.MeanWaveSpeedMetersPerSec) && math.isfinite(refAnalysis.MeanWaveSpeedMetersPerSec))
                ? (simAnalysis.MeanWaveSpeedMetersPerSec - refAnalysis.MeanWaveSpeedMetersPerSec)
                : float.NaN;
            result.DecayTimeDiffSeconds = (math.isfinite(simAnalysis.TipDecayTimeTo10PercentSeconds) && math.isfinite(refAnalysis.TipDecayTimeTo10PercentSeconds))
                ? (simAnalysis.TipDecayTimeTo10PercentSeconds - refAnalysis.TipDecayTimeTo10PercentSeconds)
                : float.NaN;

            return result;
        }

        private static int ResolveRootArcIndex(float[] spatialPeaks, float globalMaxAbs, int requestedRootIndex)
        {
            int arcCount = spatialPeaks.Length;
            if (requestedRootIndex >= 0)
            {
                return requestedRootIndex < arcCount ? requestedRootIndex : -1;
            }

            if (globalMaxAbs <= MinAmplitudeFloorMeters)
            {
                return -1;
            }

            float threshold = math.max(MinAmplitudeFloorMeters, globalMaxAbs * 0.05f);
            for (int a = 0; a < arcCount - 1; a++)
            {
                if (spatialPeaks[a] >= threshold)
                {
                    return a;
                }
            }

            return -1;
        }

        /// <summary>
        /// 平均除去・正規化相互相関の最大ピークへ放物線 3 点サブサンプル補間を適用して伝播ラグ [s] を求める。
        /// 短い時系列で 2 点オーバーラップによる ±1 偽陽性相関を防ぐため、最低オーバーラップ点数を強制する。
        /// </summary>
        private static float EstimateSubsampleCrossCorrelationLagSeconds(
            float[] rootSignal,
            float[] targetSignal,
            float sampleDt,
            float maxLagSeconds,
            out float peakCorrelation)
        {
            peakCorrelation = float.NaN;
            if (rootSignal == null || targetSignal == null || rootSignal.Length != targetSignal.Length ||
                rootSignal.Length < MinCorrelationOverlapSamples || sampleDt <= 0.0f || !math.isfinite(sampleDt))
            {
                return float.NaN;
            }

            int n = rootSignal.Length;
            int hardMaxLag = n - MinCorrelationOverlapSamples;
            double maxLagRaw = math.isfinite(maxLagSeconds) ? math.max(0.0, (double)maxLagSeconds) / sampleDt : 0.0;
            int maxLagSamples = maxLagRaw >= hardMaxLag ? hardMaxLag : math.clamp((int)math.round(maxLagRaw), 0, hardMaxLag);
            double[] corrs = new double[maxLagSamples + 1];

            double bestCorr = double.NegativeInfinity;
            int bestLag = -1;

            for (int lag = 0; lag <= maxLagSamples; lag++)
            {
                double c = ComputeNormalizedCorrelationAtLag(rootSignal, targetSignal, lag);
                corrs[lag] = c;
                if (!double.IsNaN(c) && c > bestCorr)
                {
                    bestCorr = c;
                    bestLag = lag;
                }
            }

            if (bestLag < 0 || double.IsNegativeInfinity(bestCorr))
            {
                return float.NaN;
            }

            double refinedLag = bestLag;
            if (bestLag > 0 && bestLag < maxLagSamples)
            {
                double cPrev = corrs[bestLag - 1];
                double cCurr = corrs[bestLag];
                double cNext = corrs[bestLag + 1];
                if (!double.IsNaN(cPrev) && !double.IsNaN(cNext))
                {
                    double denom = cPrev - 2.0 * cCurr + cNext;
                    if (denom < -1.0e-12)
                    {
                        double delta = 0.5 * (cPrev - cNext) / denom;
                        refinedLag = bestLag + math.clamp(delta, -0.5, 0.5);
                    }
                }
            }

            peakCorrelation = (float)bestCorr;
            return (float)(refinedLag * sampleDt);
        }

        private static double ComputeNormalizedCorrelationAtLag(float[] rootSignal, float[] targetSignal, int lag)
        {
            int count = rootSignal.Length - lag;
            if (count < MinCorrelationOverlapSamples)
            {
                return double.NaN;
            }

            double meanRoot = 0.0;
            double meanTarget = 0.0;
            for (int i = 0; i < count; i++)
            {
                meanRoot += rootSignal[i];
                meanTarget += targetSignal[i + lag];
            }

            meanRoot /= count;
            meanTarget /= count;

            double dot = 0.0;
            double normRootSq = 0.0;
            double normTargetSq = 0.0;
            for (int i = 0; i < count; i++)
            {
                double dr = rootSignal[i] - meanRoot;
                double dt = targetSignal[i + lag] - meanTarget;
                dot += dr * dt;
                normRootSq += dr * dr;
                normTargetSq += dt * dt;
            }

            double denom = Math.Sqrt(normRootSq * normTargetSq);
            if (denom <= 1.0e-12)
            {
                return double.NaN;
            }

            return dot / denom;
        }

        private static void FitWaveSpeedLinearRegression(
            double[] sValues,
            double[] tValues,
            int count,
            out float waveSpeedMetersPerSec,
            out float rSquared)
        {
            waveSpeedMetersPerSec = float.NaN;
            rSquared = float.NaN;

            if (count < 2)
            {
                return;
            }

            double meanS = 0.0;
            double meanT = 0.0;
            for (int i = 0; i < count; i++)
            {
                meanS += sValues[i];
                meanT += tValues[i];
            }

            meanS /= count;
            meanT /= count;

            double sumSS = 0.0;
            double sumST = 0.0;
            double sumTT = 0.0;
            for (int i = 0; i < count; i++)
            {
                double ds = sValues[i] - meanS;
                double dt = tValues[i] - meanT;
                sumSS += ds * ds;
                sumST += ds * dt;
                sumTT += dt * dt;
            }

            if (sumSS <= 1.0e-12)
            {
                return;
            }

            double slope = sumST / sumSS; // b = dt / ds = 1 / v_wave
            double intercept = meanT - slope * meanS;
            if (slope <= 1.0e-6 || double.IsNaN(slope) || double.IsInfinity(slope))
            {
                return;
            }

            waveSpeedMetersPerSec = (float)(1.0 / slope);

            if (sumTT <= 1.0e-12)
            {
                rSquared = 1.0f;
                return;
            }

            double ssRes = 0.0;
            for (int i = 0; i < count; i++)
            {
                double pred = intercept + slope * sValues[i];
                double err = tValues[i] - pred;
                ssRes += err * err;
            }

            rSquared = (float)math.clamp(1.0 - (ssRes / sumTT), 0.0, 1.0);
        }
    }
}
