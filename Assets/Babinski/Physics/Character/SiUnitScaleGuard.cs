using System;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// HS2 素体インポートおよびランタイム接続時の SI 単位系スケール検証エラー種別。
    /// </summary>
    public enum SiScaleErrorKind : byte
    {
        None = 0,
        NonFinite = 1,
        CentimeterScaleDetected = 2,
        MillimeterScaleDetected = 3,
        TooSmall = 4,
        TooLarge = 5,
        InvalidPonytailLength = 6,
        InvalidAnatomyRatio = 7,
        PonytailLengthUnmeasured = 8
    }

    /// <summary>
    /// 素体およびポニーテールから計測した SI 単位系（メートル）寸法メトリクス。
    /// </summary>
    public struct CharacterScaleMetrics
    {
        /// <summary>素体全高 [m]（想定: 1.35 - 1.95 m）。</summary>
        public float HeightMeters;

        /// <summary>頭ボーン中心〜肩ラインの垂直距離 [m]（想定: 0.14 - 0.34 m）。</summary>
        public float HeadToShoulderMeters;

        /// <summary>左右上腕付け根（肩関節）間の距離 [m]（想定: 0.24 - 0.52 m）。</summary>
        public float ShoulderWidthMeters;

        /// <summary>頭部高さ [m]（想定: 0.16 - 0.28 m）。</summary>
        public float HeadHeightMeters;

        /// <summary>結び目〜毛先長 [m]（インポート時基準レンジ: 0.25 - 0.55 m）。未実測時は NaN。</summary>
        public float PonytailLengthMeters;

        /// <summary>結び目〜毛先長が実測済みか（既定 false。未実測のまま単一引数 Validate を通過させない）。</summary>
        public bool HasMeasuredPonytailLength;

        /// <summary>
        /// 身長 ~1.62 m クラスの標準 HS2 素体参照メトリクス（素体寸法のみ。毛先長は未実測）。
        /// 実測毛先長を含める場合は <see cref="WithMeasuredPonytailLength"/> を明示呼び出しする。
        /// </summary>
        public static CharacterScaleMetrics DefaultHs2Reference => new CharacterScaleMetrics
        {
            HeightMeters = 1.62f,
            HeadToShoulderMeters = 0.21f,
            ShoulderWidthMeters = 0.34f,
            HeadHeightMeters = 0.21f,
            PonytailLengthMeters = float.NaN,
            HasMeasuredPonytailLength = false
        };

        /// <summary>
        /// 実測された結び目〜毛先長 [m] を明示的に付与したコピーを返す。
        /// </summary>
        public CharacterScaleMetrics WithMeasuredPonytailLength(float measuredLengthMeters)
        {
            CharacterScaleMetrics copy = this;
            copy.PonytailLengthMeters = measuredLengthMeters;
            copy.HasMeasuredPonytailLength = true;
            return copy;
        }
    }

    /// <summary>
    /// SI 単位系ガードの検証結果レポート。
    /// </summary>
    public struct SiUnitValidationReport
    {
        /// <summary>素体 SI 検証と実測毛先長検証の両方が合格した場合のみ true。</summary>
        public bool IsValid;
        /// <summary>素体寸法（身長・頭〜肩・肩幅・頭部高さ）の SI 検証が合格したか。</summary>
        public bool IsBodyScaleValid;
        /// <summary>結び目〜毛先長が実測値で検証されたか（未実測の場合は false）。</summary>
        public bool PonytailLengthMeasured;
        public SiScaleErrorKind ErrorKind;

        /// <summary>
        /// cm/mm スケール事故を検出した場合の推奨補正係数（例: cm 誤認時は 0.01f）。正常時は 1.0f。
        /// </summary>
        public float SuggestedScaleFactor;

        public bool HeightOk;
        public bool HeadToShoulderOk;
        public bool ShoulderWidthOk;
        public bool HeadHeightOk;
        public bool PonytailLengthOk;

        public CharacterScaleMetrics Measured;
        public string SummaryMessage;
    }

    /// <summary>
    /// HS2 素体インポート直後およびランタイム接続時に SI 単位系（m / kg / s）を自動検証し、
    /// cm/m スケール事故を即座にエラー検知する純粋 C# ガード（UnityEngine 非依存）。
    /// </summary>
    public static class SiUnitScaleGuard
    {
        // SI 単位系での人間素体・ポニーテール許容レンジ [m]
        public const float MinHeightMeters = 1.35f;
        public const float MaxHeightMeters = 1.95f;

        public const float MinHeadToShoulderMeters = 0.14f;
        public const float MaxHeadToShoulderMeters = 0.34f;

        public const float MinShoulderWidthMeters = 0.24f;
        public const float MaxShoulderWidthMeters = 0.52f;

        public const float MinHeadHeightMeters = 0.16f;
        public const float MaxHeadHeightMeters = 0.28f;

        // Issue #12 インポート時 SI 検証の必須レンジ: 結び目〜毛先長 0.25 - 0.55 m
        public const float MinImportPonytailLengthMeters = 0.25f;
        public const float MaxImportPonytailLengthMeters = 0.55f;

        /// <summary>
        /// 計測メトリクスが SI 単位系レンジを満たすかを検証する。
        /// <see cref="CharacterScaleMetrics.HasMeasuredPonytailLength"/> が false の場合は未実測として扱い、
        /// 毛先長未検証のまま IsValid=true にならない契約を強制する。
        /// </summary>
        public static SiUnitValidationReport Validate(in CharacterScaleMetrics metrics)
        {
            return Validate(metrics, metrics.HasMeasuredPonytailLength);
        }

        /// <summary>
        /// 髪抜き素体など実測毛先長がまだ取得できない構成向けの素体単独 SI 検証。
        /// 素体寸法のみ検証し、毛先長は未実測（IsValid=false, ErrorKind=PonytailLengthUnmeasured）として明示する。
        /// </summary>
        public static SiUnitValidationReport ValidateBodyOnly(in CharacterScaleMetrics metrics)
        {
            return Validate(metrics, hasMeasuredPonytailLength: false);
        }

        /// <summary>
        /// 計測メトリクスが SI 単位系レンジを満たすかを検証する。
        /// hasMeasuredPonytailLength が false の場合、毛先長未実測を「検証済み（IsValid=true）」とは扱わない。
        /// </summary>
        public static SiUnitValidationReport Validate(in CharacterScaleMetrics metrics, bool hasMeasuredPonytailLength)
        {
            CharacterScaleMetrics normalizedMetrics = metrics;
            normalizedMetrics.HasMeasuredPonytailLength = hasMeasuredPonytailLength;
            if (!hasMeasuredPonytailLength)
            {
                normalizedMetrics.PonytailLengthMeters = float.NaN;
            }

            SiUnitValidationReport report = new SiUnitValidationReport
            {
                IsValid = false,
                IsBodyScaleValid = false,
                PonytailLengthMeasured = hasMeasuredPonytailLength,
                ErrorKind = SiScaleErrorKind.None,
                SuggestedScaleFactor = 1.0f,
                Measured = normalizedMetrics,
                SummaryMessage = string.Empty
            };

            if (!IsFinitePositive(metrics.HeightMeters) ||
                !IsFinitePositive(metrics.HeadToShoulderMeters) ||
                !IsFinitePositive(metrics.ShoulderWidthMeters) ||
                !IsFinitePositive(metrics.HeadHeightMeters) ||
                (hasMeasuredPonytailLength && !IsFinitePositive(metrics.PonytailLengthMeters)))
            {
                report.ErrorKind = SiScaleErrorKind.NonFinite;
                report.SummaryMessage =
                    "[Babinski SI Guard] Non-finite or non-positive scale metric detected. Check model import scale and Humanoid bone transforms.";
                return report;
            }

            // 1. cm / mm スケール事故の即時判定（例: 身長 162 m = cm 単位、身長 1620 m = mm 単位）
            if (metrics.HeightMeters >= MinHeightMeters * 500.0f && metrics.HeightMeters <= MaxHeightMeters * 2000.0f)
            {
                report.ErrorKind = SiScaleErrorKind.MillimeterScaleDetected;
                report.SuggestedScaleFactor = 0.001f;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Millimeter-scale import detected (height={metrics.HeightMeters:F2} m). Set Model Importer Scale Factor to 0.001 (expected 1.35-1.95 m).";
                return report;
            }

            if (metrics.HeightMeters >= MinHeightMeters * 40.0f && metrics.HeightMeters <= MaxHeightMeters * 200.0f)
            {
                report.ErrorKind = SiScaleErrorKind.CentimeterScaleDetected;
                report.SuggestedScaleFactor = 0.01f;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Centimeter-scale import detected (height={metrics.HeightMeters:F2} m, head-to-shoulder={metrics.HeadToShoulderMeters:F2} m). Set Model Importer Scale Factor to 0.01 (expected 1.35-1.95 m).";
                return report;
            }

            // 逆に 0.01 倍縮小されたケース（cm->m 二重変換: 100 倍補正で確実に [MinHeightMeters, MaxHeightMeters] へ収まる厳密レンジ）
            if (metrics.HeightMeters >= MinHeightMeters * 0.01f && metrics.HeightMeters <= MaxHeightMeters * 0.01f)
            {
                report.ErrorKind = SiScaleErrorKind.TooSmall;
                report.SuggestedScaleFactor = 100.0f;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Double cm-to-m downscale detected (height={metrics.HeightMeters:F4} m). Set Scale Factor x100 (expected 1.35-1.95 m).";
                return report;
            }

            report.HeightOk = InRange(metrics.HeightMeters, MinHeightMeters, MaxHeightMeters);
            report.HeadToShoulderOk = InRange(metrics.HeadToShoulderMeters, MinHeadToShoulderMeters, MaxHeadToShoulderMeters);
            report.ShoulderWidthOk = InRange(metrics.ShoulderWidthMeters, MinShoulderWidthMeters, MaxShoulderWidthMeters);
            report.HeadHeightOk = InRange(metrics.HeadHeightMeters, MinHeadHeightMeters, MaxHeadHeightMeters);
            report.PonytailLengthOk = hasMeasuredPonytailLength &&
                                      InRange(metrics.PonytailLengthMeters, MinImportPonytailLengthMeters, MaxImportPonytailLengthMeters);

            if (!report.HeightOk)
            {
                report.ErrorKind = metrics.HeightMeters < MinHeightMeters
                    ? SiScaleErrorKind.TooSmall
                    : SiScaleErrorKind.TooLarge;
                report.SuggestedScaleFactor = 1.62f / metrics.HeightMeters;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Character height {metrics.HeightMeters:F3} m is outside SI range [{MinHeightMeters:F2}, {MaxHeightMeters:F2}] m.";
                return report;
            }

            if (!report.HeadToShoulderOk || !report.ShoulderWidthOk || !report.HeadHeightOk)
            {
                report.ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Head/shoulder SI anatomy check failed: head-to-shoulder={metrics.HeadToShoulderMeters:F3} m [{MinHeadToShoulderMeters:F2}-{MaxHeadToShoulderMeters:F2}], shoulderWidth={metrics.ShoulderWidthMeters:F3} m [{MinShoulderWidthMeters:F2}-{MaxShoulderWidthMeters:F2}], headHeight={metrics.HeadHeightMeters:F3} m [{MinHeadHeightMeters:F2}-{MaxHeadHeightMeters:F2}].";
                return report;
            }

            report.IsBodyScaleValid = true;

            if (!hasMeasuredPonytailLength)
            {
                report.IsValid = false;
                report.ErrorKind = SiScaleErrorKind.PonytailLengthUnmeasured;
                report.SuggestedScaleFactor = 1.0f;
                report.SummaryMessage =
                    $"[Babinski SI Guard] BODY PASS / PONYTAIL UNMEASURED (height={metrics.HeightMeters:F3} m, head-to-shoulder={metrics.HeadToShoulderMeters:F3} m, shoulderWidth={metrics.ShoulderWidthMeters:F3} m, headHeight={metrics.HeadHeightMeters:F3} m; tie-to-tip ponytail length [{MinImportPonytailLengthMeters:F2}-{MaxImportPonytailLengthMeters:F2} m] not measured yet).";
                return report;
            }

            if (!report.PonytailLengthOk)
            {
                report.ErrorKind = SiScaleErrorKind.InvalidPonytailLength;
                report.SummaryMessage =
                    $"[Babinski SI Guard] Ponytail tie-to-tip length {metrics.PonytailLengthMeters:F3} m is outside SI import range [{MinImportPonytailLengthMeters:F2}, {MaxImportPonytailLengthMeters:F2}] m.";
                return report;
            }

            report.IsValid = true;
            report.ErrorKind = SiScaleErrorKind.None;
            report.SuggestedScaleFactor = 1.0f;
            report.SummaryMessage =
                $"[Babinski SI Guard] PASS (height={metrics.HeightMeters:F3} m, head-to-shoulder={metrics.HeadToShoulderMeters:F3} m, shoulderWidth={metrics.ShoulderWidthMeters:F3} m, headHeight={metrics.HeadHeightMeters:F3} m, ponytail={metrics.PonytailLengthMeters:F3} m).";
            return report;
        }

        /// <summary>
        /// SI 単位系検証に失敗した場合に InvalidOperationException を送出する厳格ガード。
        /// </summary>
        public static SiUnitValidationReport ValidateOrThrow(in CharacterScaleMetrics metrics)
        {
            SiUnitValidationReport report = Validate(metrics);
            if (!report.IsValid)
            {
                throw new InvalidOperationException(report.SummaryMessage);
            }

            return report;
        }

        private static bool IsFinitePositive(float value)
        {
            return math.isfinite(value) && value > 0.0f;
        }

        private static bool InRange(float value, float min, float max)
        {
            return value >= min && value <= max;
        }
    }
}
