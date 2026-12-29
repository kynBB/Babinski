using System;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Diagnostics
{
    /// <summary>
    /// キモグラフ（時間×弧長×横変位）の変位抽出軸モード。
    /// </summary>
    public enum KymographAxisMode : byte
    {
        /// <summary>現フレームの TieFrame ローカル +X 軸変位（静止頭での 8 の字共振・解放減衰向け）。</summary>
        TieLocalX = 0,

        /// <summary>現フレームの TieFrame ローカル +Y 軸変位（上下バウンス解析向け）。</summary>
        TieLocalY = 1,

        /// <summary>固定ワールド基準点 ReferenceOrigin からの指定ワールド単位軸投影変位（根元横パルス励起・波動伝播解析向け）。</summary>
        WorldAxisRelativeToOrigin = 2
    }

    /// <summary>
    /// キモグラフ記録器（<see cref="KymographRecorder"/>）の容量・解像度・軸設定（SI 単位系）。
    /// </summary>
    public struct KymographConfig
    {
        public const int MinTimeSamples = 8;
        public const int MaxTimeSamplesLimit = 4096;
        public const int MinArcLengthSamples = 4;
        public const int MaxArcLengthSamples = 128;

        /// <summary>保持する最大時間フレーム数。</summary>
        public int MaxTimeSamples;

        /// <summary>弧長方向（根元 u=0 〜 毛先 u=1）のサンプリング分割数。</summary>
        public int ArcLengthSamples;

        /// <summary>間引き記録（TryRecordSampleAtInterval）時の目標サンプリング間隔 [s]（既定: 1/120 s）。</summary>
        public float SampleIntervalSeconds;

        /// <summary>計測対象ロッド番号（-1: 全ロッド平均中心線、0..RodCount-1: 指定単一ロッド）。</summary>
        public int RodIndex;

        /// <summary>横変位の投影軸モード。</summary>
        public KymographAxisMode AxisMode;

        /// <summary><see cref="KymographAxisMode.WorldAxisRelativeToOrigin"/> 使用時の固定ワールド基準点 [m]。</summary>
        public float3 ReferenceOrigin;

        /// <summary><see cref="KymographAxisMode.WorldAxisRelativeToOrigin"/> 使用時の投影軸（自動正規化）。</summary>
        public float3 WorldAxis;

        /// <summary>true: 満杯時は最古フレームを上書きするリングバッファ運用。false: 満杯後は記録停止。</summary>
        public bool UseRingBuffer;

        public static KymographConfig Default => new KymographConfig
        {
            MaxTimeSamples = 360,
            ArcLengthSamples = 21,
            SampleIntervalSeconds = 1.0f / 120.0f,
            RodIndex = -1,
            AxisMode = KymographAxisMode.TieLocalX,
            ReferenceOrigin = float3.zero,
            WorldAxis = new float3(1.0f, 0.0f, 0.0f),
            UseRingBuffer = true
        };

        public KymographConfig Sanitized()
        {
            KymographConfig c = this;
            c.MaxTimeSamples = math.clamp(c.MaxTimeSamples, MinTimeSamples, MaxTimeSamplesLimit);
            c.ArcLengthSamples = math.clamp(c.ArcLengthSamples, MinArcLengthSamples, MaxArcLengthSamples);
            c.SampleIntervalSeconds = math.isfinite(c.SampleIntervalSeconds)
                ? math.clamp(c.SampleIntervalSeconds, 1.0f / 1920.0f, 0.1f)
                : (1.0f / 120.0f);

            if (c.RodIndex < -1)
            {
                c.RodIndex = -1;
            }

            if (c.AxisMode != KymographAxisMode.TieLocalX &&
                c.AxisMode != KymographAxisMode.TieLocalY &&
                c.AxisMode != KymographAxisMode.WorldAxisRelativeToOrigin)
            {
                c.AxisMode = KymographAxisMode.TieLocalX;
            }

            if (!math.all(math.isfinite(c.ReferenceOrigin)))
            {
                c.ReferenceOrigin = float3.zero;
            }

            if (!math.all(math.isfinite(c.WorldAxis)) || math.lengthsq(c.WorldAxis) <= 1.0e-12f)
            {
                c.WorldAxis = new float3(1.0f, 0.0f, 0.0f);
            }
            else
            {
                c.WorldAxis = math.normalize(c.WorldAxis);
            }

            return c;
        }
    }

    /// <summary>
    /// 時系列順に整列された不変キモグラフ・スナップショット（時間 × 弧長 × 横変位 [m]）。
    /// 配列レイアウトは row-major: <c>Displacements[timeIndex * ArcSampleCount + arcIndex]</c>。
    /// 内部配列はコンストラクタで防御コピーされ、公開プロパティは読み取り専用ビュー（<see cref="ReadOnlySpan{T}"/>）のみを返す。
    /// </summary>
    public sealed class KymographSnapshot
    {
        private readonly float[] _timestamps;
        private readonly float[] _normalizedArcCoords;
        private readonly float[] _displacements;
        private readonly float[] _frameTotalLengths;

        public int TimeCount { get; }
        public int ArcSampleCount { get; }
        public float TotalLengthMeters { get; }
        public float MeanTotalLengthMeters { get; }
        public float SampleDtSeconds { get; }
        public KymographAxisMode AxisMode { get; }

        public ReadOnlySpan<float> Timestamps => _timestamps;
        public ReadOnlySpan<float> NormalizedArcCoords => _normalizedArcCoords;
        public ReadOnlySpan<float> Displacements => _displacements;
        public ReadOnlySpan<float> FrameTotalLengths => _frameTotalLengths;

        public bool IsValid =>
            TimeCount >= 2 &&
            ArcSampleCount >= 2 &&
            math.isfinite(TotalLengthMeters) && TotalLengthMeters > 0.0f &&
            math.isfinite(SampleDtSeconds) && SampleDtSeconds > 0.0f &&
            _timestamps.Length == TimeCount &&
            _normalizedArcCoords.Length == ArcSampleCount &&
            _frameTotalLengths.Length == TimeCount &&
            (long)TimeCount * ArcSampleCount == _displacements.Length;

        public KymographSnapshot(
            int timeCount,
            int arcSampleCount,
            float totalLengthMeters,
            float sampleDtSeconds,
            KymographAxisMode axisMode,
            float[] timestamps,
            float[] normalizedArcCoords,
            float[] displacements)
            : this(
                timeCount,
                arcSampleCount,
                totalLengthMeters,
                sampleDtSeconds,
                axisMode,
                timestamps,
                normalizedArcCoords,
                displacements,
                null,
                takeOwnership: false)
        {
        }

        public KymographSnapshot(
            int timeCount,
            int arcSampleCount,
            float totalLengthMeters,
            float sampleDtSeconds,
            KymographAxisMode axisMode,
            float[] timestamps,
            float[] normalizedArcCoords,
            float[] displacements,
            float[] frameTotalLengths)
            : this(
                timeCount,
                arcSampleCount,
                totalLengthMeters,
                sampleDtSeconds,
                axisMode,
                timestamps,
                normalizedArcCoords,
                displacements,
                frameTotalLengths,
                takeOwnership: false)
        {
        }

        internal KymographSnapshot(
            int timeCount,
            int arcSampleCount,
            float totalLengthMeters,
            float sampleDtSeconds,
            KymographAxisMode axisMode,
            float[] timestamps,
            float[] normalizedArcCoords,
            float[] displacements,
            float[] frameTotalLengths,
            bool takeOwnership)
        {
            TimeCount = math.max(0, timeCount);
            ArcSampleCount = math.max(0, arcSampleCount);
            TotalLengthMeters = totalLengthMeters;
            SampleDtSeconds = sampleDtSeconds;
            AxisMode = axisMode;

            if (takeOwnership)
            {
                _timestamps = timestamps ?? Array.Empty<float>();
                _normalizedArcCoords = normalizedArcCoords ?? Array.Empty<float>();
                _displacements = displacements ?? Array.Empty<float>();
                _frameTotalLengths = frameTotalLengths ?? CreateConstantFrameLengths(TimeCount, totalLengthMeters);
            }
            else
            {
                _timestamps = CloneOrEmpty(timestamps);
                _normalizedArcCoords = CloneOrEmpty(normalizedArcCoords);
                _displacements = CloneOrEmpty(displacements);
                _frameTotalLengths = frameTotalLengths != null
                    ? CloneOrEmpty(frameTotalLengths)
                    : CreateConstantFrameLengths(TimeCount, totalLengthMeters);
            }

            MeanTotalLengthMeters = ComputeMeanLength(_frameTotalLengths, TimeCount, totalLengthMeters);
        }

        public float GetDisplacement(int timeIndex, int arcIndex)
        {
            if (timeIndex < 0 || timeIndex >= TimeCount)
            {
                throw new ArgumentOutOfRangeException(nameof(timeIndex));
            }

            if (arcIndex < 0 || arcIndex >= ArcSampleCount)
            {
                throw new ArgumentOutOfRangeException(nameof(arcIndex));
            }

            long idx = (long)timeIndex * ArcSampleCount + arcIndex;
            if (idx < 0 || idx >= _displacements.Length)
            {
                return 0.0f;
            }

            return _displacements[idx];
        }

        /// <summary>指定時間フレームの全長 [m] を返す（Zero-GC）。</summary>
        public float GetFrameTotalLengthMeters(int timeIndex)
        {
            if (timeIndex < 0 || timeIndex >= TimeCount)
            {
                throw new ArgumentOutOfRangeException(nameof(timeIndex));
            }

            return timeIndex < _frameTotalLengths.Length
                ? _frameTotalLengths[timeIndex]
                : TotalLengthMeters;
        }

        /// <summary>指定時間フレーム・弧長インデックスにおける物理弧長座標 [m] を返す（Zero-GC）。</summary>
        public float GetPhysicalArcMeters(int timeIndex, int arcIndex)
        {
            if (timeIndex < 0 || timeIndex >= TimeCount)
            {
                throw new ArgumentOutOfRangeException(nameof(timeIndex));
            }

            if (arcIndex < 0 || arcIndex >= ArcSampleCount)
            {
                throw new ArgumentOutOfRangeException(nameof(arcIndex));
            }

            if (arcIndex >= _normalizedArcCoords.Length)
            {
                return 0.0f;
            }

            float frameLength = timeIndex < _frameTotalLengths.Length
                ? _frameTotalLengths[timeIndex]
                : TotalLengthMeters;
            return _normalizedArcCoords[arcIndex] * frameLength;
        }

        /// <summary>
        /// 正規化時間 <paramref name="uTime"/> in [0, 1] と正規化弧長 <paramref name="uArc"/> in [0, 1] で
        /// 横変位 [m] を双線形補間サンプリングする（Zero-GC）。
        /// </summary>
        public float SampleBilinear(float uTime, float uArc)
        {
            if (TimeCount <= 0 || ArcSampleCount <= 0 || (long)TimeCount * ArcSampleCount > _displacements.Length)
            {
                return 0.0f;
            }

            float ft = math.saturate(uTime) * (TimeCount - 1);
            float fa = math.saturate(uArc) * (ArcSampleCount - 1);

            int t0 = math.clamp((int)math.floor(ft), 0, TimeCount - 1);
            int t1 = math.min(t0 + 1, TimeCount - 1);
            float wt = ft - t0;

            int a0 = math.clamp((int)math.floor(fa), 0, ArcSampleCount - 1);
            int a1 = math.min(a0 + 1, ArcSampleCount - 1);
            float wa = fa - a0;

            int row0 = t0 * ArcSampleCount;
            int row1 = t1 * ArcSampleCount;

            float v00 = _displacements[row0 + a0];
            float v01 = _displacements[row0 + a1];
            float v10 = _displacements[row1 + a0];
            float v11 = _displacements[row1 + a1];

            float v0 = math.lerp(v00, v01, wa);
            float v1 = math.lerp(v10, v11, wa);
            return math.lerp(v0, v1, wt);
        }

        /// <summary>
        /// 指定物理時刻 [s] と正規化弧長 <paramref name="uArc"/> in [0, 1] で双線形補間サンプリングする（Zero-GC）。
        /// </summary>
        public float SampleAtTimeAndArc(float timeSeconds, float uArc)
        {
            if (TimeCount <= 0 ||
                ArcSampleCount <= 0 ||
                !math.isfinite(timeSeconds) ||
                _timestamps.Length < TimeCount ||
                (long)TimeCount * ArcSampleCount > _displacements.Length)
            {
                return 0.0f;
            }

            if (TimeCount == 1 || timeSeconds <= _timestamps[0])
            {
                return SampleBilinear(0.0f, uArc);
            }

            if (timeSeconds >= _timestamps[TimeCount - 1])
            {
                return SampleBilinear(1.0f, uArc);
            }

            // 二分探索で timeSeconds を挟む隣接フレームを O(log T) で特定
            int lo = 0;
            int hi = TimeCount - 1;
            while (hi - lo > 1)
            {
                int mid = (lo + hi) >> 1;
                if (_timestamps[mid] <= timeSeconds)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }

            float dt = _timestamps[hi] - _timestamps[lo];
            float wt = dt > 1.0e-9f ? math.saturate((timeSeconds - _timestamps[lo]) / dt) : 0.0f;

            float fa = math.saturate(uArc) * (ArcSampleCount - 1);
            int a0 = math.clamp((int)math.floor(fa), 0, ArcSampleCount - 1);
            int a1 = math.min(a0 + 1, ArcSampleCount - 1);
            float wa = fa - a0;

            int row0 = lo * ArcSampleCount;
            int row1 = hi * ArcSampleCount;

            float v0 = math.lerp(_displacements[row0 + a0], _displacements[row0 + a1], wa);
            float v1 = math.lerp(_displacements[row1 + a0], _displacements[row1 + a1], wa);
            return math.lerp(v0, v1, wt);
        }

        /// <summary>スナップショット全体の最大絶対横変位 [m] を返す（Zero-GC）。</summary>
        public float ComputeMaxAbsDisplacement()
        {
            float maxAbs = 0.0f;
            long expected = (long)TimeCount * ArcSampleCount;
            int len = expected < _displacements.Length ? (int)expected : _displacements.Length;
            for (int i = 0; i < len; i++)
            {
                float v = _displacements[i];
                if (math.isfinite(v))
                {
                    maxAbs = math.max(maxAbs, math.abs(v));
                }
            }

            return maxAbs;
        }

        /// <summary>全値が有限（NaN / Inf なし）かを検査する（Zero-GC）。配列長不足時は例外を投げず false を返す。</summary>
        public bool AreAllValuesFinite()
        {
            long expectedDisp = (long)TimeCount * ArcSampleCount;
            if (_timestamps.Length < TimeCount ||
                _normalizedArcCoords.Length < ArcSampleCount ||
                _frameTotalLengths.Length < TimeCount ||
                expectedDisp > _displacements.Length)
            {
                return false;
            }

            for (int t = 0; t < TimeCount; t++)
            {
                if (!math.isfinite(_timestamps[t]) || !math.isfinite(_frameTotalLengths[t]))
                {
                    return false;
                }
            }

            for (int a = 0; a < ArcSampleCount; a++)
            {
                if (!math.isfinite(_normalizedArcCoords[a]))
                {
                    return false;
                }
            }

            int total = (int)expectedDisp;
            for (int i = 0; i < total; i++)
            {
                if (!math.isfinite(_displacements[i]))
                {
                    return false;
                }
            }

            return true;
        }

        /// <summary>指定弧長インデックスの時系列波形を新規配列へ抽出する（オフライン解析用）。</summary>
        public float[] ExtractArcTimeSeries(int arcIndex)
        {
            if (arcIndex < 0 || arcIndex >= ArcSampleCount)
            {
                throw new ArgumentOutOfRangeException(nameof(arcIndex));
            }

            float[] series = new float[TimeCount];
            for (int t = 0; t < TimeCount; t++)
            {
                long idx = (long)t * ArcSampleCount + arcIndex;
                series[t] = (idx >= 0 && idx < _displacements.Length) ? _displacements[idx] : 0.0f;
            }

            return series;
        }

        private static float[] CloneOrEmpty(float[] source)
        {
            if (source == null || source.Length == 0)
            {
                return Array.Empty<float>();
            }

            float[] copy = new float[source.Length];
            Array.Copy(source, copy, source.Length);
            return copy;
        }

        private static float[] CreateConstantFrameLengths(int timeCount, float totalLengthMeters)
        {
            if (timeCount <= 0)
            {
                return Array.Empty<float>();
            }

            float[] lengths = new float[timeCount];
            for (int t = 0; t < timeCount; t++)
            {
                lengths[t] = totalLengthMeters;
            }

            return lengths;
        }

        private static float ComputeMeanLength(float[] frameTotalLengths, int timeCount, float fallbackTotalLength)
        {
            if (timeCount <= 0 || frameTotalLengths.Length < timeCount)
            {
                return fallbackTotalLength;
            }

            double sum = 0.0;
            for (int t = 0; t < timeCount; t++)
            {
                float len = frameTotalLengths[t];
                if (!math.isfinite(len) || len <= 0.0f)
                {
                    return fallbackTotalLength;
                }

                sum += len;
            }

            return (float)(sum / timeCount);
        }
    }

    /// <summary>
    /// 設計書 §4.2「キモグラフ（時間×弧長×横変位）」を Zero-GC で記録するリングバッファ／固定長レコーダ。
    /// Pure C#（UnityEngine 非依存）。
    /// - 毎フレームの <see cref="RecordSample"/> / <see cref="TryRecordSampleAtInterval"/> は事前確保バッファのみを使用し GC Alloc ゼロ。
    ///   <c>NodesPerRod &gt; 64</c> のロッドを Zero-GC で記録する場合は、コンストラクタの <c>initialNodeCapacity</c> または
    ///   <see cref="EnsureNodeScratchCapacity"/> で事前に容量を確保すること。
    /// - 実写スロー動画抽出波形や合成波を直接投入する <see cref="RecordRawProfile"/> も提供する。
    /// </summary>
    public sealed class KymographRecorder
    {
        private const int InitialNodeScratchCapacity = 64;

        private readonly KymographConfig _config;
        private readonly float[] _displacements;
        private readonly float[] _timestamps;
        private readonly float[] _frameTotalLengths;
        private readonly float[] _normalizedArcCoords;

        // 毎フレームの弧長リサンプリング用スクラッチ（事前確保済みなら Zero-GC）
        private float[] _scratchArcLengths;
        private float[] _scratchLateralValues;

        private int _writeHead;
        private int _count;
        private float _lastTimestamp;
        private float _lastTotalLengthMeters;

        public KymographConfig Config => _config;
        public int SampleCount => _count;
        public int Capacity => _config.MaxTimeSamples;
        public int ArcSampleCount => _config.ArcLengthSamples;
        public int NodeScratchCapacity => _scratchArcLengths.Length;
        public float LastTotalLengthMeters => _lastTotalLengthMeters;
        public bool IsFull => _count >= _config.MaxTimeSamples;

        public KymographRecorder(in KymographConfig rawConfig)
            : this(rawConfig, InitialNodeScratchCapacity)
        {
        }

        public KymographRecorder(in KymographConfig rawConfig, int initialNodeCapacity)
        {
            _config = rawConfig.Sanitized();

            _displacements = new float[_config.MaxTimeSamples * _config.ArcLengthSamples];
            _timestamps = new float[_config.MaxTimeSamples];
            _frameTotalLengths = new float[_config.MaxTimeSamples];
            _normalizedArcCoords = new float[_config.ArcLengthSamples];

            float invDenom = 1.0f / (_config.ArcLengthSamples - 1);
            for (int a = 0; a < _config.ArcLengthSamples; a++)
            {
                _normalizedArcCoords[a] = a * invDenom;
            }

            int safeNodeCap = initialNodeCapacity > 0 ? initialNodeCapacity : InitialNodeScratchCapacity;
            int scratchCap = math.max(math.max(InitialNodeScratchCapacity, safeNodeCap), _config.ArcLengthSamples);
            _scratchArcLengths = new float[scratchCap];
            _scratchLateralValues = new float[scratchCap];
            Reset();
        }

        /// <summary>
        /// <c>NodesPerRod &gt; 64</c> のロッドを <see cref="RecordSample"/> のホットパスで Zero-GC 記録できるよう、
        /// 内部スクラッチバッファを事前確保する。既に十分な容量がある場合は無確保で返る。
        /// </summary>
        public void EnsureNodeScratchCapacity(int minNodeCapacity)
        {
            if (minNodeCapacity <= _scratchArcLengths.Length)
            {
                return;
            }

            _scratchArcLengths = new float[minNodeCapacity];
            _scratchLateralValues = new float[minNodeCapacity];
        }

        public void Reset()
        {
            _writeHead = 0;
            _count = 0;
            _lastTimestamp = float.NegativeInfinity;
            _lastTotalLengthMeters = 0.0f;
        }

        /// <summary>
        /// 指定したサンプリング間隔（<see cref="KymographConfig.SampleIntervalSeconds"/>）以上経過している場合のみ
        /// 1 サンプルを Zero-GC で記録する。
        /// </summary>
        public bool TryRecordSampleAtInterval(PonytailState state, in TieFrame tieFrame, float simTimeSeconds)
        {
            if (!math.isfinite(simTimeSeconds))
            {
                return false;
            }

            if (_count > 0 && (simTimeSeconds - _lastTimestamp) < (_config.SampleIntervalSeconds - 1.0e-6f))
            {
                return false;
            }

            return RecordSample(state, tieFrame, simTimeSeconds);
        }

        /// <summary>
        /// 現在の <see cref="PonytailState"/> から弧長に沿った横変位プロファイルを抽出し、Zero-GC で 1 フレーム記録する。
        /// 非有限値・時刻の非単調（同一または逆行）・範囲外ロッド指定・非リング満杯時はバッファを汚染せず false を返す。
        /// </summary>
        public bool RecordSample(PonytailState state, in TieFrame tieFrame, float simTimeSeconds)
        {
            if (state == null || !state.IsCreated || state.RodCount <= 0 || state.NodesPerRod < 2)
            {
                return false;
            }

            if (!math.isfinite(simTimeSeconds) || (_count > 0 && simTimeSeconds <= _lastTimestamp))
            {
                return false;
            }

            if (!_config.UseRingBuffer && _count >= _config.MaxTimeSamples)
            {
                return false;
            }

            if (_config.RodIndex >= state.RodCount)
            {
                return false;
            }

            if (!math.all(math.isfinite(tieFrame.Position)) || !math.all(math.isfinite(tieFrame.Rotation.value)))
            {
                return false;
            }

            int nodesPerRod = state.NodesPerRod;
            EnsureNodeScratchCapacity(nodesPerRod);

            bool singleRod = _config.RodIndex >= 0;
            int startRod = singleRod ? _config.RodIndex : 0;
            int endRod = singleRod ? (_config.RodIndex + 1) : state.RodCount;
            float invRodCount = singleRod ? 1.0f : (1.0f / state.RodCount);

            quaternion invTieRot = math.conjugate(math.normalizesafe(tieFrame.Rotation, quaternion.identity));
            float3 prevCenterPos = float3.zero;
            float cumulativeArc = 0.0f;

            for (int i = 0; i < nodesPerRod; i++)
            {
                float3 posSum = float3.zero;
                for (int r = startRod; r < endRod; r++)
                {
                    float3 p = state.Positions[state.GetNodeIndex(r, i)];
                    if (!math.all(math.isfinite(p)))
                    {
                        return false;
                    }

                    posSum += p;
                }

                float3 centerPos = posSum * invRodCount;
                if (i > 0)
                {
                    cumulativeArc += math.distance(centerPos, prevCenterPos);
                }

                prevCenterPos = centerPos;
                _scratchArcLengths[i] = cumulativeArc;
                _scratchLateralValues[i] = ProjectLateralDisplacement(centerPos, tieFrame.Position, invTieRot);
            }

            float nominalLength = state.SegmentLength * state.SegmentsPerRod;
            float effectiveTotalLength = cumulativeArc > 1.0e-5f ? cumulativeArc : nominalLength;
            if (!math.isfinite(effectiveTotalLength) || effectiveTotalLength <= 0.0f)
            {
                return false;
            }

            if (cumulativeArc <= 1.0e-5f)
            {
                // 退化ゼロ長時は均等ノード間隔へフォールバック
                float step = effectiveTotalLength / (nodesPerRod - 1);
                for (int i = 0; i < nodesPerRod; i++)
                {
                    _scratchArcLengths[i] = i * step;
                }
            }

            int rowOffset = _writeHead * _config.ArcLengthSamples;
            ResampleProfileToRow(
                _scratchArcLengths,
                _scratchLateralValues,
                nodesPerRod,
                _scratchArcLengths[nodesPerRod - 1],
                _displacements,
                rowOffset,
                _config.ArcLengthSamples);

            CommitWrittenRow(simTimeSeconds, effectiveTotalLength);
            return true;
        }

        /// <summary>
        /// 任意の等間隔弧長プロファイル（実写動画抽出波形・合成解析波など）を Zero-GC で 1 フレーム記録する。
        /// </summary>
        public bool RecordRawProfile(float[] lateralDisplacements, float totalLengthMeters, float simTimeSeconds)
        {
            if (lateralDisplacements == null || lateralDisplacements.Length < 2)
            {
                return false;
            }

            if (!math.isfinite(totalLengthMeters) || totalLengthMeters <= 0.0f)
            {
                return false;
            }

            if (!math.isfinite(simTimeSeconds) || (_count > 0 && simTimeSeconds <= _lastTimestamp))
            {
                return false;
            }

            if (!_config.UseRingBuffer && _count >= _config.MaxTimeSamples)
            {
                return false;
            }

            int srcLen = lateralDisplacements.Length;
            for (int i = 0; i < srcLen; i++)
            {
                if (!math.isfinite(lateralDisplacements[i]))
                {
                    return false;
                }
            }

            int rowOffset = _writeHead * _config.ArcLengthSamples;
            int dstCount = _config.ArcLengthSamples;
            if (srcLen == dstCount)
            {
                for (int a = 0; a < dstCount; a++)
                {
                    _displacements[rowOffset + a] = lateralDisplacements[a];
                }
            }
            else
            {
                float srcMax = srcLen - 1;
                for (int a = 0; a < dstCount; a++)
                {
                    float f = _normalizedArcCoords[a] * srcMax;
                    int i0 = math.clamp((int)math.floor(f), 0, srcLen - 1);
                    int i1 = math.min(i0 + 1, srcLen - 1);
                    float w = f - i0;
                    _displacements[rowOffset + a] = math.lerp(lateralDisplacements[i0], lateralDisplacements[i1], w);
                }
            }

            CommitWrittenRow(simTimeSeconds, totalLengthMeters);
            return true;
        }

        /// <summary>
        /// 現在記録されている全フレームを最古→最新の時系列順へ整列した不変 <see cref="KymographSnapshot"/> を構築する（オフライン解析・画像生成用）。
        /// </summary>
        public KymographSnapshot BuildSnapshot()
        {
            int count = _count;
            int arcCount = _config.ArcLengthSamples;
            if (count <= 0)
            {
                return new KymographSnapshot(
                    0,
                    arcCount,
                    _lastTotalLengthMeters,
                    float.NaN,
                    _config.AxisMode,
                    Array.Empty<float>(),
                    (float[])_normalizedArcCoords.Clone(),
                    Array.Empty<float>(),
                    Array.Empty<float>(),
                    takeOwnership: true);
            }

            float[] orderedTimestamps = new float[count];
            float[] orderedFrameLengths = new float[count];
            float[] orderedDisplacements = new float[count * arcCount];
            float[] arcCoordsCopy = new float[arcCount];
            Array.Copy(_normalizedArcCoords, arcCoordsCopy, arcCount);

            int oldest = (_writeHead - count + _config.MaxTimeSamples) % _config.MaxTimeSamples;
            for (int k = 0; k < count; k++)
            {
                int srcSlot = (oldest + k) % _config.MaxTimeSamples;
                orderedTimestamps[k] = _timestamps[srcSlot];
                orderedFrameLengths[k] = _frameTotalLengths[srcSlot];
                Array.Copy(
                    _displacements,
                    srcSlot * arcCount,
                    orderedDisplacements,
                    k * arcCount,
                    arcCount);
            }

            float sampleDt = float.NaN;
            if (count >= 2)
            {
                float totalSpan = orderedTimestamps[count - 1] - orderedTimestamps[0];
                if (math.isfinite(totalSpan) && totalSpan > 0.0f)
                {
                    sampleDt = totalSpan / (count - 1);
                }
            }

            return new KymographSnapshot(
                count,
                arcCount,
                _lastTotalLengthMeters,
                sampleDt,
                _config.AxisMode,
                orderedTimestamps,
                arcCoordsCopy,
                orderedDisplacements,
                orderedFrameLengths,
                takeOwnership: true);
        }

        private float ProjectLateralDisplacement(float3 worldPos, float3 tiePos, quaternion invTieRot)
        {
            switch (_config.AxisMode)
            {
                case KymographAxisMode.TieLocalX:
                {
                    float3 relLocal = math.mul(invTieRot, worldPos - tiePos);
                    return relLocal.x;
                }

                case KymographAxisMode.TieLocalY:
                {
                    float3 relLocal = math.mul(invTieRot, worldPos - tiePos);
                    return relLocal.y;
                }

                case KymographAxisMode.WorldAxisRelativeToOrigin:
                {
                    return math.dot(worldPos - _config.ReferenceOrigin, _config.WorldAxis);
                }

                default:
                    return 0.0f;
            }
        }

        private void CommitWrittenRow(float simTimeSeconds, float totalLengthMeters)
        {
            _timestamps[_writeHead] = simTimeSeconds;
            _frameTotalLengths[_writeHead] = totalLengthMeters;
            _lastTimestamp = simTimeSeconds;
            _lastTotalLengthMeters = totalLengthMeters;

            _writeHead = (_writeHead + 1) % _config.MaxTimeSamples;
            if (_count < _config.MaxTimeSamples)
            {
                _count++;
            }
        }

        private static void ResampleProfileToRow(
            float[] srcArcs,
            float[] srcValues,
            int srcCount,
            float totalArc,
            float[] dstMatrix,
            int dstRowOffset,
            int dstCount)
        {
            int srcCursor = 0;
            float invDstSegments = 1.0f / (dstCount - 1);

            for (int a = 0; a < dstCount; a++)
            {
                float targetArc = (a * invDstSegments) * totalArc;
                while (srcCursor + 1 < srcCount - 1 && srcArcs[srcCursor + 1] < targetArc)
                {
                    srcCursor++;
                }

                int next = math.min(srcCursor + 1, srcCount - 1);
                float arcA = srcArcs[srcCursor];
                float arcB = srcArcs[next];
                float segSpan = arcB - arcA;
                float t = segSpan > 1.0e-9f ? math.saturate((targetArc - arcA) / segSpan) : 0.0f;

                dstMatrix[dstRowOffset + a] = math.lerp(srcValues[srcCursor], srcValues[next], t);
            }
        }
    }
}
