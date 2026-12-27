using System;
using System.Collections.Generic;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Diagnostics
{
    /// <summary>
    /// 定常状態の左右スイング（8の字パラメトリック共振等）の集計結果。
    /// </summary>
    public struct LateralSwingStats
    {
        public float Min;
        public float Max;
        public float HalfAmplitude;
        public float PositiveHalfAmplitude;
        public float NegativeHalfAmplitude;
        public float PeakAbs;
        public float EstimatedPeriodSeconds;
        public int RisingCrossingCount;
    }

    /// <summary>
    /// Babinski 物理コアの即時状態監査・ベンチマーク検証・実物レンジ KPI 計測ユーティリティ（UnityEngine 非依存）。
    ///
    /// <para><b>Zero-GC 適用範囲:</b>
    /// 即時状態計測メソッド（<see cref="ComputeRodLength"/>, <see cref="ComputeRelativeLengthError"/>,
    /// <see cref="ComputeMaxRelativeLengthError"/>, <see cref="AreAllValuesFinite"/>, <see cref="ComputeRodCenterOfMass"/>）は
    /// Zero-GC であり、毎フレームのリアルタイム HUD からも安全に再利用できる。
    /// 一方、時系列配列を受け取る解析メソッド（<see cref="EstimateDecayTimeToRatioSeconds"/> 等の <c>Estimate*</c> / <c>Measure*</c> 系）は
    /// オフライン検証・NUnit ベンチマーク専用であり、内部で一時 <see cref="List{T}"/> を確保し得るため毎フレーム経路からは呼び出さないこと。</para>
    ///
    /// <para><b>非有限値（NaN / PositiveInfinity）返却契約:</b>
    /// <c>Estimate*</c> 系は測定不能時に <see cref="float.NaN"/>、期間内未減衰時に <see cref="float.PositiveInfinity"/> を返す。
    /// NUnit の範囲比較（<c>Assert.LessOrEqual</c> 等）では NaN が偽陽性になり得るため、
    /// 呼び出し側はレンジ検証の前に必ず <c>math.isfinite(value)</c> を検証すること。</para>
    /// </summary>
    public static class PhysicsKpiMetrics
    {
        /// <summary>
        /// 指定ロッドの現在の総折れ線長 [m] を計算する（Zero-GC）。
        /// </summary>
        public static float ComputeRodLength(PonytailState state, int rodIndex)
        {
            float length = 0.0f;
            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int a = state.GetNodeIndex(rodIndex, j);
                int b = a + 1;
                length += math.length(state.Positions[b] - state.Positions[a]);
            }

            return length;
        }

        /// <summary>
        /// 指定ロッドの全長相対誤差 |sum(l_i) - L| / L を計算する（Zero-GC）。
        /// expectedLength が非正または非有限の場合は <see cref="float.NaN"/> を返す。
        /// </summary>
        public static float ComputeRelativeLengthError(PonytailState state, int rodIndex, float expectedLength)
        {
            if (expectedLength <= 0.0f || !math.isfinite(expectedLength))
            {
                return float.NaN;
            }

            float actualLength = ComputeRodLength(state, rodIndex);
            return math.abs(actualLength - expectedLength) / expectedLength;
        }

        /// <summary>
        /// 全ロッド中で最大の全長相対誤差を返す（Zero-GC）。
        /// </summary>
        public static float ComputeMaxRelativeLengthError(PonytailState state, float expectedLength)
        {
            float maxError = 0.0f;
            for (int r = 0; r < state.RodCount; r++)
            {
                float err = ComputeRelativeLengthError(state, r, expectedLength);
                if (!math.isfinite(err))
                {
                    return err;
                }

                maxError = math.max(maxError, err);
            }

            return maxError;
        }

        /// <summary>
        /// 全粒子位置・速度・姿勢・角速度が有限値（NaN / Inf なし）であることを検査する（Zero-GC）。
        /// </summary>
        public static bool AreAllValuesFinite(PonytailState state)
        {
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                if (!math.all(math.isfinite(state.Positions[i])) ||
                    !math.all(math.isfinite(state.Velocities[i])))
                {
                    return false;
                }
            }

            for (int j = 0; j < state.TotalSegmentCount; j++)
            {
                if (!math.all(math.isfinite(state.Orientations[j].value)) ||
                    !math.all(math.isfinite(state.AngularVelocities[j])))
                {
                    return false;
                }
            }

            return true;
        }

        /// <summary>
        /// 指定ロッドの自由粒子の質量重み付き重心位置 [m] を計算する（Zero-GC）。
        /// </summary>
        public static float3 ComputeRodCenterOfMass(PonytailState state, int rodIndex)
        {
            float3 weightedSum = float3.zero;
            float massSum = 0.0f;

            for (int i = 1; i < state.NodesPerRod; i++)
            {
                int nodeIdx = state.GetNodeIndex(rodIndex, i);
                float invMass = state.InvMasses[nodeIdx];
                if (invMass <= 0.0f)
                {
                    continue;
                }

                float mass = 1.0f / invMass;
                weightedSum += state.Positions[nodeIdx] * mass;
                massSum += mass;
            }

            return massSum > 0.0f ? weightedSum / massSum : state.Positions[state.GetNodeIndex(rodIndex, 0)];
        }

        /// <summary>
        /// 2本の毛先軌跡間の時間平均 L2（RMS）誤差 [m] を計算する（オフライン検証用）。
        /// </summary>
        public static float ComputeTrajectoryL2Error(float3[] trajectoryA, float3[] trajectoryB)
        {
            if (trajectoryA == null || trajectoryB == null)
            {
                throw new ArgumentNullException(trajectoryA == null ? nameof(trajectoryA) : nameof(trajectoryB));
            }

            if (trajectoryA.Length != trajectoryB.Length || trajectoryA.Length == 0)
            {
                throw new ArgumentException("Trajectories must have the same non-zero length.");
            }

            double sumSq = 0.0;
            for (int i = 0; i < trajectoryA.Length; i++)
            {
                float3 diff = trajectoryA[i] - trajectoryB[i];
                sumSq += (double)diff.x * diff.x + (double)diff.y * diff.y + (double)diff.z * diff.z;
            }

            return (float)Math.Sqrt(sumSq / trajectoryA.Length);
        }

        /// <summary>
        /// 線形補間付きの立ち上がりゼロ交差から基本周期 T1 [s] を推定する（オフライン検証用）。
        /// ゼロ交差が2回未満または入力不正の場合は <see cref="float.NaN"/> を返すため、
        /// レンジ assert の前に必ず <c>math.isfinite</c> を確認すること。
        /// </summary>
        public static float EstimateFundamentalPeriodSeconds(
            float[] signal,
            float sampleDt,
            float equilibriumValue = 0.0f,
            float minPeriodSeconds = 0.15f,
            int startIndex = 0)
        {
            if (signal == null || signal.Length < 3 || sampleDt <= 0.0f)
            {
                return float.NaN;
            }

            int start = math.clamp(startIndex, 0, signal.Length - 2);
            double firstCrossingTime = -1.0;
            double lastCrossingTime = -1.0;
            int crossingCount = 0;

            for (int i = start; i < signal.Length - 1; i++)
            {
                float y0 = signal[i] - equilibriumValue;
                float y1 = signal[i + 1] - equilibriumValue;

                if (y0 <= 0.0f && y1 > 0.0f)
                {
                    float denom = y1 - y0;
                    double frac = denom > 1.0e-12f ? (double)(-y0) / denom : 0.0;
                    double tCross = (i + frac) * sampleDt;

                    if (crossingCount == 0 || (tCross - lastCrossingTime) >= minPeriodSeconds)
                    {
                        if (crossingCount == 0)
                        {
                            firstCrossingTime = tCross;
                        }

                        lastCrossingTime = tCross;
                        crossingCount++;
                    }
                }
            }

            if (crossingCount < 2)
            {
                return float.NaN;
            }

            return (float)((lastCrossingTime - firstCrossingTime) / (crossingCount - 1));
        }

        /// <summary>
        /// 初期ピーク振幅からピーク包絡線が targetRatio（既定 10%）以下へ交差するまでの減衰時間 [s] を
        /// 半周期ごとのピーク包絡線抽出＋線形補間で算出する（オフライン検証用・内部で List 確保あり）。
        /// 入力不正時は <see cref="float.NaN"/>、期間内に減衰しきらない場合は <see cref="float.PositiveInfinity"/> を返すため、
        /// レンジ assert の前に必ず <c>math.isfinite</c> を確認すること。
        /// </summary>
        public static float EstimateDecayTimeToRatioSeconds(
            float[] signal,
            float sampleDt,
            float targetRatio = 0.10f,
            float equilibriumValue = 0.0f)
        {
            if (signal == null || signal.Length < 2 || sampleDt <= 0.0f || !math.isfinite(sampleDt))
            {
                return float.NaN;
            }

            float initialPeak = 0.0f;
            int initialPeakIndex = 0;
            int initialWindow = math.min(signal.Length, math.max(1, (int)math.ceil(0.25f / sampleDt)));
            for (int i = 0; i < initialWindow; i++)
            {
                float a = math.abs(signal[i] - equilibriumValue);
                if (a > initialPeak)
                {
                    initialPeak = a;
                    initialPeakIndex = i;
                }
            }

            if (initialPeak <= 1.0e-7f)
            {
                return 0.0f;
            }

            float threshold = initialPeak * math.clamp(targetRatio, 1.0e-4f, 0.99f);

            // 同符号の半周期（ローブ）ごとに最大絶対振幅のピーク (t, peakAmp) を抽出し、ピーク包絡線を構築する
            var peakTimes = new List<double>();
            var peakAmps = new List<float>();

            int currentSign = 0;
            float lobeBestAmp = -1.0f;
            int lobeBestIdx = initialPeakIndex;

            for (int i = initialPeakIndex; i < signal.Length; i++)
            {
                float y = signal[i] - equilibriumValue;
                float a = math.abs(y);
                int sign = y > 0.0f ? 1 : (y < 0.0f ? -1 : 0);
                if (sign == 0)
                {
                    continue;
                }

                if (currentSign == 0)
                {
                    currentSign = sign;
                    lobeBestAmp = a;
                    lobeBestIdx = i;
                }
                else if (sign == currentSign)
                {
                    if (a > lobeBestAmp)
                    {
                        lobeBestAmp = a;
                        lobeBestIdx = i;
                    }
                }
                else
                {
                    peakTimes.Add(lobeBestIdx * (double)sampleDt);
                    peakAmps.Add(lobeBestAmp);
                    currentSign = sign;
                    lobeBestAmp = a;
                    lobeBestIdx = i;
                }
            }

            if (currentSign != 0)
            {
                peakTimes.Add(lobeBestIdx * (double)sampleDt);
                peakAmps.Add(lobeBestAmp);
            }

            // ゼロ交差を持たない単調減衰波形（ローブ数 < 2）はサンプル間の線形補間へフォールバックする
            if (peakAmps.Count < 2)
            {
                int lastAboveIndex = -1;
                for (int i = signal.Length - 1; i >= 0; i--)
                {
                    if (math.abs(signal[i] - equilibriumValue) > threshold)
                    {
                        lastAboveIndex = i;
                        break;
                    }
                }

                if (lastAboveIndex < 0)
                {
                    return 0.0f;
                }

                if (lastAboveIndex >= signal.Length - 1)
                {
                    return float.PositiveInfinity;
                }

                float a0 = math.abs(signal[lastAboveIndex] - equilibriumValue);
                float a1 = math.abs(signal[lastAboveIndex + 1] - equilibriumValue);
                float denom = a0 - a1;
                double frac = denom > 1.0e-12f ? (double)(a0 - threshold) / denom : 0.0;
                return (float)((lastAboveIndex + frac) * sampleDt);
            }

            // 末尾から逆走査して「最後に閾値を超えたピーク」と「次の閾値以下ピーク」の間で線形補間する
            int lastAbovePeak = -1;
            for (int k = peakAmps.Count - 1; k >= 0; k--)
            {
                if (peakAmps[k] > threshold)
                {
                    lastAbovePeak = k;
                    break;
                }
            }

            if (lastAbovePeak < 0)
            {
                return 0.0f;
            }

            if (lastAbovePeak >= peakAmps.Count - 1)
            {
                return float.PositiveInfinity;
            }

            double t0 = peakTimes[lastAbovePeak];
            double t1 = peakTimes[lastAbovePeak + 1];
            float p0 = peakAmps[lastAbovePeak];
            float p1 = peakAmps[lastAbovePeak + 1];
            float peakDenom = p0 - p1;
            double peakFrac = peakDenom > 1.0e-12f ? (double)(p0 - threshold) / peakDenom : 0.0;
            return (float)(t0 + peakFrac * (t1 - t0));
        }

        /// <summary>
        /// 根元入力波形から毛先応答波形への立ち上がり伝播遅延 [s] を算出する（オフライン検証用）。
        /// 各波形の平衡値（未指定時は初期サンプル値）を差し引いたうえで、ピーク振幅の
        /// thresholdFraction（既定 15%）を初めて超えた時刻の差（線形補間付き）を返す。
        /// 測定不能時・入力不正時は <see cref="float.NaN"/> を返すため、レンジ assert の前に必ず <c>math.isfinite</c> を確認すること。
        /// </summary>
        public static float EstimateOnsetPropagationDelaySeconds(
            float[] rootSignal,
            float[] tipSignal,
            float sampleDt,
            float thresholdFraction = 0.15f,
            float rootEquilibrium = float.NaN,
            float tipEquilibrium = float.NaN)
        {
            if (rootSignal == null || tipSignal == null || rootSignal.Length != tipSignal.Length || rootSignal.Length < 2 || sampleDt <= 0.0f)
            {
                return float.NaN;
            }

            float rootBaseline = math.isfinite(rootEquilibrium) ? rootEquilibrium : rootSignal[0];
            float tipBaseline = math.isfinite(tipEquilibrium) ? tipEquilibrium : tipSignal[0];

            float rootPeak = 0.0f;
            float tipPeak = 0.0f;
            for (int i = 0; i < rootSignal.Length; i++)
            {
                rootPeak = math.max(rootPeak, math.abs(rootSignal[i] - rootBaseline));
                tipPeak = math.max(tipPeak, math.abs(tipSignal[i] - tipBaseline));
            }

            if (rootPeak <= 1.0e-7f || tipPeak <= 1.0e-7f)
            {
                return float.NaN;
            }

            float rootThreshold = rootPeak * math.clamp(thresholdFraction, 0.01f, 0.95f);
            float tipThreshold = tipPeak * math.clamp(thresholdFraction, 0.01f, 0.95f);

            double tRoot = FindFirstMagnitudeCrossingTime(rootSignal, rootBaseline, sampleDt, rootThreshold);
            double tTip = FindFirstMagnitudeCrossingTime(tipSignal, tipBaseline, sampleDt, tipThreshold);

            if (double.IsNaN(tRoot) || double.IsNaN(tTip))
            {
                return float.NaN;
            }

            return (float)(tTip - tRoot);
        }

        /// <summary>
        /// 根元波形と毛先波形の平均除去・正規化相互相関の最大ピークから正方向伝播遅延 [s] を推定する（オフライン検証用）。
        /// 相関不能時・入力不正時は <see cref="float.NaN"/> を返すため、レンジ assert の前に必ず <c>math.isfinite</c> を確認すること。
        /// </summary>
        public static float EstimateCrossCorrelationLagSeconds(
            float[] rootSignal,
            float[] tipSignal,
            float sampleDt,
            float maxLagSeconds = 0.40f)
        {
            if (rootSignal == null || tipSignal == null || rootSignal.Length != tipSignal.Length || rootSignal.Length < 4 || sampleDt <= 0.0f)
            {
                return float.NaN;
            }

            int n = rootSignal.Length;
            int maxLagSamples = math.clamp((int)math.round(maxLagSeconds / sampleDt), 0, n - 2);

            double bestCorr = double.NegativeInfinity;
            int bestLag = 0;

            for (int lag = 0; lag <= maxLagSamples; lag++)
            {
                int count = n - lag;
                if (count < 2)
                {
                    break;
                }

                double meanRoot = 0.0;
                double meanTip = 0.0;
                for (int i = 0; i < count; i++)
                {
                    meanRoot += rootSignal[i];
                    meanTip += tipSignal[i + lag];
                }

                meanRoot /= count;
                meanTip /= count;

                double dot = 0.0;
                double normRootSq = 0.0;
                double normTipSq = 0.0;
                for (int i = 0; i < count; i++)
                {
                    double dr = rootSignal[i] - meanRoot;
                    double dtVal = tipSignal[i + lag] - meanTip;
                    dot += dr * dtVal;
                    normRootSq += dr * dr;
                    normTipSq += dtVal * dtVal;
                }

                double denom = Math.Sqrt(normRootSq * normTipSq);
                if (denom <= 1.0e-12)
                {
                    continue;
                }

                double corr = dot / denom;
                if (corr > bestCorr)
                {
                    bestCorr = corr;
                    bestLag = lag;
                }
            }

            return double.IsNegativeInfinity(bestCorr) ? float.NaN : bestLag * sampleDt;
        }

        /// <summary>
        /// 定常区間（steadyStartIndex 以降）の左右スイング統計量（左右別の片振幅を含む）と推定周期を集計する（オフライン検証用）。
        /// 周期検出不能時は <see cref="LateralSwingStats.EstimatedPeriodSeconds"/> に <see cref="float.NaN"/> を返すため、
        /// レンジ assert の前に必ず <c>math.isfinite</c> を確認すること。
        /// </summary>
        public static LateralSwingStats MeasureSteadyStateLateralSwing(
            float[] lateralSignal,
            float sampleDt,
            int steadyStartIndex,
            float minPeriodSeconds = 0.25f,
            float equilibriumValue = 0.0f)
        {
            if (lateralSignal == null || lateralSignal.Length < 3 || sampleDt <= 0.0f)
            {
                return new LateralSwingStats { EstimatedPeriodSeconds = float.NaN };
            }

            int start = math.clamp(steadyStartIndex, 0, lateralSignal.Length - 2);
            float minVal = float.PositiveInfinity;
            float maxVal = float.NegativeInfinity;
            float peakAbs = 0.0f;

            for (int i = start; i < lateralSignal.Length; i++)
            {
                float v = lateralSignal[i];
                minVal = math.min(minVal, v);
                maxVal = math.max(maxVal, v);
                peakAbs = math.max(peakAbs, math.abs(v - equilibriumValue));
            }

            float positiveHalfAmp = math.max(0.0f, maxVal - equilibriumValue);
            float negativeHalfAmp = math.max(0.0f, equilibriumValue - minVal);

            float center = 0.5f * (minVal + maxVal);
            double firstCrossing = -1.0;
            double lastCrossing = -1.0;
            int risingCount = 0;

            for (int i = start; i < lateralSignal.Length - 1; i++)
            {
                float y0 = lateralSignal[i] - center;
                float y1 = lateralSignal[i + 1] - center;
                if (y0 <= 0.0f && y1 > 0.0f)
                {
                    float denom = y1 - y0;
                    double frac = denom > 1.0e-12f ? (double)(-y0) / denom : 0.0;
                    double tCross = (i + frac) * sampleDt;

                    if (risingCount == 0 || (tCross - lastCrossing) >= minPeriodSeconds)
                    {
                        if (risingCount == 0)
                        {
                            firstCrossing = tCross;
                        }

                        lastCrossing = tCross;
                        risingCount++;
                    }
                }
            }

            float period = risingCount >= 2
                ? (float)((lastCrossing - firstCrossing) / (risingCount - 1))
                : float.NaN;

            return new LateralSwingStats
            {
                Min = minVal,
                Max = maxVal,
                HalfAmplitude = 0.5f * (maxVal - minVal),
                PositiveHalfAmplitude = positiveHalfAmp,
                NegativeHalfAmplitude = negativeHalfAmp,
                PeakAbs = peakAbs,
                EstimatedPeriodSeconds = period,
                RisingCrossingCount = risingCount
            };
        }

        private static double FindFirstMagnitudeCrossingTime(float[] signal, float baseline, float sampleDt, float threshold)
        {
            if (math.abs(signal[0] - baseline) >= threshold)
            {
                return 0.0;
            }

            for (int i = 0; i < signal.Length - 1; i++)
            {
                float a0 = math.abs(signal[i] - baseline);
                float a1 = math.abs(signal[i + 1] - baseline);
                if (a0 < threshold && a1 >= threshold)
                {
                    float denom = a1 - a0;
                    double frac = denom > 1.0e-12f ? (double)(threshold - a0) / denom : 0.0;
                    return (i + frac) * sampleDt;
                }
            }

            return double.NaN;
        }
    }
}
