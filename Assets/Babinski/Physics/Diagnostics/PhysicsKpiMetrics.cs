using System;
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
        public float PeakAbs;
        public float EstimatedPeriodSeconds;
        public int RisingCrossingCount;
    }

    /// <summary>
    /// Babinski 物理コアの即時状態監査・ベンチマーク検証・実物レンジ KPI 計測ユーティリティ。
    /// UnityEngine 非依存・即時状態計測メソッドは Zero-GC でリアルタイム HUD からも再利用可能。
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
        /// 2本の毛先軌跡間の時間平均 L2（RMS）誤差 [m] を計算する。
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
        /// 線形補間付きの立ち上がりゼロ交差から基本周期 T1 [s] を推定する。
        /// ゼロ交差が2回未満の場合は NaN を返す。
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
        /// 初期ピーク振幅から包絡線（以降の最大絶対振幅）が targetRatio（既定 10%）以下に
        /// 収束するまでの減衰時間 [s] を算出する。期間内に減衰しきらない場合は PositiveInfinity を返す。
        /// </summary>
        public static float EstimateDecayTimeToRatioSeconds(
            float[] signal,
            float sampleDt,
            float targetRatio = 0.10f,
            float equilibriumValue = 0.0f)
        {
            if (signal == null || signal.Length < 2 || sampleDt <= 0.0f)
            {
                return float.NaN;
            }

            float initialPeak = 0.0f;
            int initialWindow = math.min(signal.Length, math.max(1, (int)math.ceil(0.25f / sampleDt)));
            for (int i = 0; i < initialWindow; i++)
            {
                initialPeak = math.max(initialPeak, math.abs(signal[i] - equilibriumValue));
            }

            if (initialPeak <= 1.0e-7f)
            {
                return 0.0f;
            }

            float threshold = initialPeak * math.clamp(targetRatio, 1.0e-4f, 0.99f);

            // 末尾から逆走査して「最後にくしきい値を超えた時刻」を厳密に特定する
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

            return (lastAboveIndex + 1) * sampleDt;
        }

        /// <summary>
        /// 根元入力波形から毛先応答波形への立ち上がり伝播遅延 [s] を算出する。
        /// それぞれのピーク振幅の thresholdFraction（既定 15%）を初めて超えた時刻の差（線形補間付き）を返す。
        /// </summary>
        public static float EstimateOnsetPropagationDelaySeconds(
            float[] rootSignal,
            float[] tipSignal,
            float sampleDt,
            float thresholdFraction = 0.15f)
        {
            if (rootSignal == null || tipSignal == null || rootSignal.Length != tipSignal.Length || rootSignal.Length < 2 || sampleDt <= 0.0f)
            {
                return float.NaN;
            }

            float rootPeak = 0.0f;
            float tipPeak = 0.0f;
            for (int i = 0; i < rootSignal.Length; i++)
            {
                rootPeak = math.max(rootPeak, math.abs(rootSignal[i]));
                tipPeak = math.max(tipPeak, math.abs(tipSignal[i]));
            }

            if (rootPeak <= 1.0e-7f || tipPeak <= 1.0e-7f)
            {
                return float.NaN;
            }

            float rootThreshold = rootPeak * math.clamp(thresholdFraction, 0.01f, 0.95f);
            float tipThreshold = tipPeak * math.clamp(thresholdFraction, 0.01f, 0.95f);

            double tRoot = FindFirstMagnitudeCrossingTime(rootSignal, sampleDt, rootThreshold);
            double tTip = FindFirstMagnitudeCrossingTime(tipSignal, sampleDt, tipThreshold);

            if (double.IsNaN(tRoot) || double.IsNaN(tTip))
            {
                return float.NaN;
            }

            return (float)(tTip - tRoot);
        }

        /// <summary>
        /// 根元波形と毛先波形の相互相関最大ピークから伝播遅延 [s] を推定する。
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
                double dot = 0.0;
                int count = n - lag;
                for (int i = 0; i < count; i++)
                {
                    dot += (double)rootSignal[i] * tipSignal[i + lag];
                }

                if (dot > bestCorr)
                {
                    bestCorr = dot;
                    bestLag = lag;
                }
            }

            return bestLag * sampleDt;
        }

        /// <summary>
        /// 定常区間（steadyStartIndex 以降）の左右スイング統計量と推定周期を集計する。
        /// </summary>
        public static LateralSwingStats MeasureSteadyStateLateralSwing(
            float[] lateralSignal,
            float sampleDt,
            int steadyStartIndex,
            float minPeriodSeconds = 0.25f)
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
                peakAbs = math.max(peakAbs, math.abs(v));
            }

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
                PeakAbs = peakAbs,
                EstimatedPeriodSeconds = period,
                RisingCrossingCount = risingCount
            };
        }

        private static double FindFirstMagnitudeCrossingTime(float[] signal, float sampleDt, float threshold)
        {
            if (math.abs(signal[0]) >= threshold)
            {
                return 0.0;
            }

            for (int i = 0; i < signal.Length - 1; i++)
            {
                float a0 = math.abs(signal[i]);
                float a1 = math.abs(signal[i + 1]);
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
