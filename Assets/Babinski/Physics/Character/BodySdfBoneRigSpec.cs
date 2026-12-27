using System;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// 1 フレーム分の Humanoid 上半身ボーン姿勢スナップショット（純粋 C# / SI 単位系）。
    /// Unity の Animator.GetBoneTransform 結果をそのまま転写して Smooth-Min SDF を生成するために用いる。
    /// </summary>
    public struct HumanoidBonePoseSnapshot
    {
        public float3 RootPosition;
        public quaternion RootRotation;

        public float3 HipsPosition;
        public quaternion HipsRotation;

        public float3 SpinePosition;
        public quaternion SpineRotation;

        public float3 ChestPosition;
        public quaternion ChestRotation;

        public bool HasUpperChest;
        public float3 UpperChestPosition;
        public quaternion UpperChestRotation;

        public float3 NeckPosition;
        public quaternion NeckRotation;

        public float3 HeadPosition;
        public quaternion HeadRotation;

        public bool HasShoulders;
        public float3 LeftShoulderPosition;
        public quaternion LeftShoulderRotation;
        public float3 RightShoulderPosition;
        public quaternion RightShoulderRotation;

        public float3 LeftUpperArmPosition;
        public quaternion LeftUpperArmRotation;
        public float3 RightUpperArmPosition;
        public quaternion RightUpperArmRotation;

        public bool HasLowerArms;
        public float3 LeftLowerArmPosition;
        public float3 RightLowerArmPosition;
    }

    /// <summary>
    /// HS2 素体の上半身ボーンへバインドする 8〜10 プリミティブ Smooth-Min SDF のフィッティング寸法（SI 単位系 [m]）。
    /// </summary>
    public struct BodySdfFitProfile
    {
        public const float MinDefaultUpperArmLengthMeters = 0.15f;
        public const float MaxDefaultUpperArmLengthMeters = 0.40f;

        /// <summary>Polynomial Smooth-Min の滑らか合成半径 k [m]（首〜鎖骨〜肩〜背中の継ぎ目用）。</summary>
        public float SmoothMinK;

        /// <summary>頭部ボーン原点から頭楕円球中心までのローカルオフセット [m]。</summary>
        public float3 HeadLocalCenter;
        /// <summary>頭部楕円球の半径 (rx, ry, rz) [m]。</summary>
        public float3 HeadRadii;
        /// <summary>頭皮表面から結び目中心までのクリアランス [m]。</summary>
        public float TieSurfaceMarginMeters;

        /// <summary>首カプセルの半径 [m]。</summary>
        public float NeckRadius;
        /// <summary>首カプセルの半長下限 [m]（ボーン間距離から算出）。</summary>
        public float NeckMinHalfLength;

        /// <summary>左右鎖骨〜肩テーパーカプセルの内側半径（首側）/ 外側半径（肩峰側）[m]。</summary>
        public float ClavicleInnerRadius;
        public float ClavicleOuterRadius;
        /// <summary>鎖骨カプセルの肩関節からの上方向・後方オフセット（胸ボーンローカル）[m]。</summary>
        public float ClavicleVerticalOffset;
        public float ClavicleBackOffset;

        /// <summary>上胴（胸郭）楕円球のローカルオフセットと半径 [m]。</summary>
        public float3 UpperTorsoLocalOffset;
        public float3 UpperTorsoRadii;

        /// <summary>下胴（腰部）カプセルの半径と半長 [m]。</summary>
        public float LowerTorsoRadius;
        public float LowerTorsoHalfLength;

        /// <summary>左右上腕カプセルの半径と既定長（LowerArm 未取得時フォールバック）[m]。</summary>
        public float UpperArmRadius;
        public float DefaultUpperArmLength;

        /// <summary>9個目: 上背部・肩甲骨帯の補助楕円球を有効にするか（背中貫通防止）。</summary>
        public bool IncludeUpperBackScapula;
        public float3 UpperBackLocalOffset;
        public float3 UpperBackRadii;

        /// <summary>10個目: 骨盤・ヒップ帯の補助楕円球を有効にするか（長尺ポニーテール向け）。</summary>
        public bool IncludePelvisHip;
        public float3 PelvisLocalOffset;
        public float3 PelvisRadii;

        /// <summary>
        /// 身長 ~1.62 m クラスの標準 HS2 素体向け基準フィッティングプロファイル（10 プリミティブ）。
        /// </summary>
        public static BodySdfFitProfile DefaultHs2 => new BodySdfFitProfile
        {
            SmoothMinK = 0.030f,
            HeadLocalCenter = new float3(0.0f, 0.095f, 0.012f),
            HeadRadii = new float3(0.082f, 0.102f, 0.094f),
            TieSurfaceMarginMeters = 0.008f,

            NeckRadius = 0.046f,
            NeckMinHalfLength = 0.036f,

            ClavicleInnerRadius = 0.052f,
            ClavicleOuterRadius = 0.045f,
            ClavicleVerticalOffset = 0.012f,
            ClavicleBackOffset = -0.008f,

            UpperTorsoLocalOffset = new float3(0.0f, 0.035f, 0.005f),
            UpperTorsoRadii = new float3(0.128f, 0.125f, 0.095f),

            LowerTorsoRadius = 0.105f,
            LowerTorsoHalfLength = 0.095f,

            UpperArmRadius = 0.041f,
            DefaultUpperArmLength = 0.25f,

            IncludeUpperBackScapula = true,
            UpperBackLocalOffset = new float3(0.0f, 0.080f, -0.042f),
            UpperBackRadii = new float3(0.132f, 0.088f, 0.068f),

            IncludePelvisHip = true,
            PelvisLocalOffset = new float3(0.0f, -0.025f, -0.008f),
            PelvisRadii = new float3(0.145f, 0.095f, 0.112f)
        };

        /// <summary>有効なプリミティブ数（8〜10）。</summary>
        public int ExpectedPrimitiveCount => 8 + (IncludeUpperBackScapula ? 1 : 0) + (IncludePelvisHip ? 1 : 0);

        public BodySdfFitProfile Sanitized()
        {
            BodySdfFitProfile defaults = DefaultHs2;
            BodySdfFitProfile p = this;
            p.SmoothMinK = SanitizeFloat(p.SmoothMinK, 0.0f, 0.08f, defaults.SmoothMinK);
            p.HeadLocalCenter = SanitizeFloat3(
                p.HeadLocalCenter,
                new float3(-0.15f, -0.05f, -0.15f),
                new float3(0.15f, 0.25f, 0.15f),
                defaults.HeadLocalCenter);
            p.HeadRadii = SanitizeFloat3(p.HeadRadii, new float3(0.05f), new float3(0.16f), defaults.HeadRadii);
            p.TieSurfaceMarginMeters = SanitizeFloat(p.TieSurfaceMarginMeters, 0.0f, 0.03f, defaults.TieSurfaceMarginMeters);
            p.NeckRadius = SanitizeFloat(p.NeckRadius, 0.025f, 0.08f, defaults.NeckRadius);
            p.NeckMinHalfLength = SanitizeFloat(p.NeckMinHalfLength, 0.015f, 0.10f, defaults.NeckMinHalfLength);
            p.ClavicleInnerRadius = SanitizeFloat(p.ClavicleInnerRadius, 0.025f, 0.09f, defaults.ClavicleInnerRadius);
            p.ClavicleOuterRadius = SanitizeFloat(p.ClavicleOuterRadius, 0.022f, 0.08f, defaults.ClavicleOuterRadius);
            p.ClavicleVerticalOffset = SanitizeFloat(p.ClavicleVerticalOffset, -0.10f, 0.12f, defaults.ClavicleVerticalOffset);
            p.ClavicleBackOffset = SanitizeFloat(p.ClavicleBackOffset, -0.12f, 0.10f, defaults.ClavicleBackOffset);
            p.UpperTorsoLocalOffset = SanitizeFloat3(
                p.UpperTorsoLocalOffset,
                new float3(-0.20f, -0.20f, -0.20f),
                new float3(0.20f, 0.25f, 0.20f),
                defaults.UpperTorsoLocalOffset);
            p.UpperTorsoRadii = SanitizeFloat3(p.UpperTorsoRadii, new float3(0.06f), new float3(0.25f), defaults.UpperTorsoRadii);
            p.LowerTorsoRadius = SanitizeFloat(p.LowerTorsoRadius, 0.06f, 0.22f, defaults.LowerTorsoRadius);
            p.LowerTorsoHalfLength = SanitizeFloat(p.LowerTorsoHalfLength, 0.04f, 0.22f, defaults.LowerTorsoHalfLength);
            p.UpperArmRadius = SanitizeFloat(p.UpperArmRadius, 0.02f, 0.08f, defaults.UpperArmRadius);
            p.DefaultUpperArmLength = SanitizeFloat(
                p.DefaultUpperArmLength,
                MinDefaultUpperArmLengthMeters,
                MaxDefaultUpperArmLengthMeters,
                defaults.DefaultUpperArmLength);
            p.UpperBackLocalOffset = SanitizeFloat3(
                p.UpperBackLocalOffset,
                new float3(-0.20f, -0.20f, -0.25f),
                new float3(0.20f, 0.25f, 0.15f),
                defaults.UpperBackLocalOffset);
            p.UpperBackRadii = SanitizeFloat3(p.UpperBackRadii, new float3(0.05f), new float3(0.22f), defaults.UpperBackRadii);
            p.PelvisLocalOffset = SanitizeFloat3(
                p.PelvisLocalOffset,
                new float3(-0.20f, -0.25f, -0.20f),
                new float3(0.20f, 0.20f, 0.20f),
                defaults.PelvisLocalOffset);
            p.PelvisRadii = SanitizeFloat3(p.PelvisRadii, new float3(0.07f), new float3(0.26f), defaults.PelvisRadii);
            return p;
        }

        private static float SanitizeFloat(float value, float min, float max, float fallback)
        {
            if (!math.isfinite(value))
            {
                return math.clamp(fallback, min, max);
            }

            return math.clamp(value, min, max);
        }

        private static float3 SanitizeFloat3(float3 value, float3 min, float3 max, float3 fallback)
        {
            return new float3(
                SanitizeFloat(value.x, min.x, max.x, fallback.x),
                SanitizeFloat(value.y, min.y, max.y, fallback.y),
                SanitizeFloat(value.z, min.z, max.z, fallback.z));
        }
    }

    /// <summary>
    /// AutoFitProfileFromPose の生計測値・SI 妥当性判定結果。
    /// クランプで cm/m スケール事故を隠蔽せず、範囲外をエラーとして報告する。
    /// </summary>
    public struct BodySdfAutoFitResult
    {
        public bool IsValid;
        public SiScaleErrorKind ErrorKind;
        public float RawShoulderSpanMeters;
        public float RawNeckToHeadMeters;
        public float RawHipsToChestMeters;
        public float RawBodyScale;
        public BodySdfFitProfile Profile;
        public string SummaryMessage;
    }

    /// <summary>
    /// Humanoid 素体のボーン姿勢から 8〜10 プリミティブの Smooth-Min ボディ SDF ペアおよび
    /// 頭部表面追従 TieFrame を生成する純粋 C# ビルダー（Zero-GC / UnityEngine 非依存）。
    ///
    /// スロット構成:
    ///   0: 頭部（Ellipsoid, Head ボーン追従）
    ///   1: 首（Capsule, Neck -> Head 軸追従）
    ///   2: 左鎖骨〜左肩（TaperedCapsule, Neck/UpperChest -> LeftUpperArm 軸追従）
    ///   3: 右鎖骨〜右肩（TaperedCapsule, Neck/UpperChest -> RightUpperArm 軸追従）
    ///   4: 上胴・胸郭（Ellipsoid, Chest/UpperChest 追従）
    ///   5: 下胴・腰部（Capsule, Hips -> Spine/Chest 軸追従）
    ///   6: 左上腕（Capsule, LeftUpperArm -> LeftLowerArm 軸追従）
    ///   7: 右上腕（Capsule, RightUpperArm -> RightLowerArm 軸追従）
    ///   8: [任意] 上背部・肩甲骨帯（Ellipsoid, Chest/UpperChest 追従）
    ///   9: [任意] 骨盤・ヒップ帯（Ellipsoid, Hips 追従）
    /// </summary>
    public static class BodySdfBoneRigBuilder
    {
        public const int HeadSlotIndex = 0;
        public const int NeckSlotIndex = 1;
        public const int LeftClavicleSlotIndex = 2;
        public const int RightClavicleSlotIndex = 3;
        public const int UpperTorsoSlotIndex = 4;
        public const int LowerTorsoSlotIndex = 5;
        public const int LeftUpperArmSlotIndex = 6;
        public const int RightUpperArmSlotIndex = 7;
        public const int UpperBackSlotIndex = 8;
        public const int PelvisSlotIndex = 9;

        private const float ReferenceShoulderSpanMeters = 0.34f;
        private const float MinNeckToHeadMeters = 0.04f;
        private const float MaxNeckToHeadMeters = 0.22f;
        private const float MinHipsToChestMeters = 0.16f;
        private const float MaxHipsToChestMeters = 0.52f;
        private const float MinUpperArmLengthMeters = BodySdfFitProfile.MinDefaultUpperArmLengthMeters;
        private const float MaxUpperArmLengthMeters = BodySdfFitProfile.MaxDefaultUpperArmLengthMeters;
        private const float MinAutoFitBodyScale = 0.70f;
        private const float MaxAutoFitBodyScale = 1.55f;

        /// <summary>
        /// T-Pose / 静止姿勢の Humanoid ボーン間隔から SI 単位系の初期 BodySdfFitProfile を自動推定する。
        /// 生の距離・スケールが SI 妥当域を外れた場合はクランプで隠蔽せず、IsValid=false の結果を返す。
        /// </summary>
        public static BodySdfAutoFitResult TryAutoFitProfileFromPose(
            in HumanoidBonePoseSnapshot pose,
            float smoothMinK = 0.030f,
            bool includeUpperBack = true,
            bool includePelvis = true)
        {
            BodySdfFitProfile fallback = BodySdfFitProfile.DefaultHs2;
            fallback.SmoothMinK = smoothMinK;
            fallback.IncludeUpperBackScapula = includeUpperBack;
            fallback.IncludePelvisHip = includePelvis;
            fallback = fallback.Sanitized();

            BodySdfAutoFitResult result = new BodySdfAutoFitResult
            {
                IsValid = false,
                ErrorKind = SiScaleErrorKind.None,
                Profile = fallback,
                SummaryMessage = string.Empty
            };

            if (!math.all(math.isfinite(pose.HipsPosition)) ||
                !math.all(math.isfinite(pose.HipsRotation.value)) ||
                !math.all(math.isfinite(pose.SpinePosition)) ||
                !math.all(math.isfinite(pose.SpineRotation.value)) ||
                !math.all(math.isfinite(pose.ChestPosition)) ||
                !math.all(math.isfinite(pose.ChestRotation.value)) ||
                (pose.HasUpperChest && (!math.all(math.isfinite(pose.UpperChestPosition)) ||
                                        !math.all(math.isfinite(pose.UpperChestRotation.value)))) ||
                !math.all(math.isfinite(pose.NeckPosition)) ||
                !math.all(math.isfinite(pose.NeckRotation.value)) ||
                !math.all(math.isfinite(pose.HeadPosition)) ||
                !math.all(math.isfinite(pose.HeadRotation.value)) ||
                (pose.HasShoulders && (!math.all(math.isfinite(pose.LeftShoulderPosition)) ||
                                       !math.all(math.isfinite(pose.RightShoulderPosition)))) ||
                !math.all(math.isfinite(pose.LeftUpperArmPosition)) ||
                !math.all(math.isfinite(pose.LeftUpperArmRotation.value)) ||
                !math.all(math.isfinite(pose.RightUpperArmPosition)) ||
                !math.all(math.isfinite(pose.RightUpperArmRotation.value)) ||
                (pose.HasLowerArms && (!math.all(math.isfinite(pose.LeftLowerArmPosition)) ||
                                       !math.all(math.isfinite(pose.RightLowerArmPosition)))) ||
                !math.isfinite(smoothMinK))
            {
                result.ErrorKind = SiScaleErrorKind.NonFinite;
                result.SummaryMessage = "[Babinski AutoFit] Non-finite bone position, rotation, or smoothMinK detected.";
                return result;
            }

            float shoulderSpan = math.distance(pose.LeftUpperArmPosition, pose.RightUpperArmPosition);
            float neckToHead = math.distance(pose.NeckPosition, pose.HeadPosition);
            float hipsToChest = math.distance(pose.HipsPosition, pose.ChestPosition);
            float rawBodyScale = shoulderSpan / ReferenceShoulderSpanMeters;

            result.RawShoulderSpanMeters = shoulderSpan;
            result.RawNeckToHeadMeters = neckToHead;
            result.RawHipsToChestMeters = hipsToChest;
            result.RawBodyScale = rawBodyScale;

            if (!math.isfinite(shoulderSpan) || !math.isfinite(neckToHead) || !math.isfinite(hipsToChest) ||
                shoulderSpan <= 0.0f || neckToHead <= 0.0f || hipsToChest <= 0.0f)
            {
                result.ErrorKind = SiScaleErrorKind.NonFinite;
                result.SummaryMessage = "[Babinski AutoFit] Non-positive or non-finite bone span detected.";
                return result;
            }

            // 生の肩幅で cm / mm スケール事故をクランプ前に即検知する
            if (shoulderSpan >= SiUnitScaleGuard.MinShoulderWidthMeters * 500.0f &&
                shoulderSpan <= SiUnitScaleGuard.MaxShoulderWidthMeters * 2000.0f)
            {
                result.ErrorKind = SiScaleErrorKind.MillimeterScaleDetected;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Millimeter-scale bone pose detected (raw shoulderSpan={shoulderSpan:F3} m, expected {SiUnitScaleGuard.MinShoulderWidthMeters:F2}-{SiUnitScaleGuard.MaxShoulderWidthMeters:F2} m).";
                return result;
            }

            if (shoulderSpan >= SiUnitScaleGuard.MinShoulderWidthMeters * 40.0f &&
                shoulderSpan <= SiUnitScaleGuard.MaxShoulderWidthMeters * 200.0f)
            {
                result.ErrorKind = SiScaleErrorKind.CentimeterScaleDetected;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Centimeter-scale bone pose detected (raw shoulderSpan={shoulderSpan:F3} m, expected {SiUnitScaleGuard.MinShoulderWidthMeters:F2}-{SiUnitScaleGuard.MaxShoulderWidthMeters:F2} m).";
                return result;
            }

            if (shoulderSpan < SiUnitScaleGuard.MinShoulderWidthMeters || rawBodyScale < MinAutoFitBodyScale)
            {
                result.ErrorKind = SiScaleErrorKind.TooSmall;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Raw shoulderSpan={shoulderSpan:F4} m (rawBodyScale={rawBodyScale:F3}) is below SI valid range [{SiUnitScaleGuard.MinShoulderWidthMeters:F2}, {SiUnitScaleGuard.MaxShoulderWidthMeters:F2}] m.";
                return result;
            }

            if (shoulderSpan > SiUnitScaleGuard.MaxShoulderWidthMeters || rawBodyScale > MaxAutoFitBodyScale)
            {
                result.ErrorKind = SiScaleErrorKind.TooLarge;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Raw shoulderSpan={shoulderSpan:F4} m (rawBodyScale={rawBodyScale:F3}) exceeds SI valid range [{SiUnitScaleGuard.MinShoulderWidthMeters:F2}, {SiUnitScaleGuard.MaxShoulderWidthMeters:F2}] m.";
                return result;
            }

            if (neckToHead < MinNeckToHeadMeters || neckToHead > MaxNeckToHeadMeters ||
                hipsToChest < MinHipsToChestMeters || hipsToChest > MaxHipsToChestMeters)
            {
                result.ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Raw bone spans outside SI anatomy range: neckToHead={neckToHead:F3} m [{MinNeckToHeadMeters:F2}-{MaxNeckToHeadMeters:F2}], hipsToChest={hipsToChest:F3} m [{MinHipsToChestMeters:F2}-{MaxHipsToChestMeters:F2}].";
                return result;
            }

            float avgArmLen = fallback.DefaultUpperArmLength;
            if (pose.HasLowerArms)
            {
                float leftArmLen = math.distance(pose.LeftUpperArmPosition, pose.LeftLowerArmPosition);
                float rightArmLen = math.distance(pose.RightUpperArmPosition, pose.RightLowerArmPosition);
                bool leftValid = math.isfinite(leftArmLen) &&
                                 leftArmLen >= MinUpperArmLengthMeters &&
                                 leftArmLen <= MaxUpperArmLengthMeters;
                bool rightValid = math.isfinite(rightArmLen) &&
                                  rightArmLen >= MinUpperArmLengthMeters &&
                                  rightArmLen <= MaxUpperArmLengthMeters;

                if (!leftValid || !rightValid)
                {
                    result.ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio;
                    result.SummaryMessage =
                        $"[Babinski AutoFit] Raw upper-arm lengths outside SI range [{MinUpperArmLengthMeters:F2}, {MaxUpperArmLengthMeters:F2}] m (left={leftArmLen:F3} m, right={rightArmLen:F3} m).";
                    return result;
                }

                avgArmLen = 0.5f * (leftArmLen + rightArmLen);
            }

            float bodyScale = rawBodyScale;
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            fit.SmoothMinK = smoothMinK;
            fit.IncludeUpperBackScapula = includeUpperBack;
            fit.IncludePelvisHip = includePelvis;

            fit.HeadLocalCenter = new float3(0.0f, 0.095f * bodyScale, 0.012f * bodyScale);
            fit.HeadRadii = new float3(0.082f, 0.102f, 0.094f) * bodyScale;

            fit.NeckRadius = 0.046f * bodyScale;
            fit.NeckMinHalfLength = neckToHead * 0.45f;

            fit.ClavicleInnerRadius = 0.052f * bodyScale;
            fit.ClavicleOuterRadius = 0.045f * bodyScale;
            fit.ClavicleVerticalOffset = 0.012f * bodyScale;
            fit.ClavicleBackOffset = -0.008f * bodyScale;

            fit.UpperTorsoLocalOffset = new float3(0.0f, 0.035f * bodyScale, 0.005f * bodyScale);
            fit.UpperTorsoRadii = new float3(
                shoulderSpan * 0.375f,
                0.125f * bodyScale,
                0.095f * bodyScale);

            fit.LowerTorsoRadius = shoulderSpan * 0.305f;
            fit.LowerTorsoHalfLength = hipsToChest * 0.42f;

            fit.UpperArmRadius = 0.041f * bodyScale;
            fit.DefaultUpperArmLength = avgArmLen;

            fit.UpperBackLocalOffset = new float3(0.0f, 0.080f * bodyScale, -0.042f * bodyScale);
            fit.UpperBackRadii = new float3(
                shoulderSpan * 0.39f,
                0.088f * bodyScale,
                0.068f * bodyScale);

            fit.PelvisLocalOffset = new float3(0.0f, -0.025f * bodyScale, -0.008f * bodyScale);
            fit.PelvisRadii = new float3(
                shoulderSpan * 0.42f,
                0.095f * bodyScale,
                0.112f * bodyScale);

            // 生の算出半径・寸法が Sanitized 許容域を外れていないか検査し、異常な丸め込みを防止する
            if (fit.HeadRadii.x < 0.05f || fit.HeadRadii.y > 0.16f ||
                fit.NeckRadius < 0.025f || fit.NeckRadius > 0.08f ||
                fit.NeckMinHalfLength < 0.015f || fit.NeckMinHalfLength > 0.10f ||
                fit.UpperTorsoRadii.x < 0.06f || fit.UpperTorsoRadii.x > 0.25f ||
                fit.LowerTorsoRadius < 0.06f || fit.LowerTorsoRadius > 0.22f ||
                fit.LowerTorsoHalfLength < 0.04f || fit.LowerTorsoHalfLength > 0.22f ||
                fit.UpperArmRadius < 0.02f || fit.UpperArmRadius > 0.08f ||
                fit.DefaultUpperArmLength < BodySdfFitProfile.MinDefaultUpperArmLengthMeters ||
                fit.DefaultUpperArmLength > BodySdfFitProfile.MaxDefaultUpperArmLengthMeters ||
                fit.UpperBackRadii.x < 0.05f || fit.UpperBackRadii.x > 0.22f ||
                fit.PelvisRadii.x < 0.07f || fit.PelvisRadii.x > 0.26f)
            {
                result.ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio;
                result.SummaryMessage =
                    $"[Babinski AutoFit] Derived raw SDF radii or dimensions fell outside valid SI bounds (rawBodyScale={rawBodyScale:F3}, shoulderSpan={shoulderSpan:F3} m, defaultUpperArmLength={fit.DefaultUpperArmLength:F3} m).";
                return result;
            }

            result.IsValid = true;
            result.ErrorKind = SiScaleErrorKind.None;
            result.Profile = fit.Sanitized();
            result.SummaryMessage =
                $"[Babinski AutoFit] OK (shoulderSpan={shoulderSpan:F3} m, neckToHead={neckToHead:F3} m, hipsToChest={hipsToChest:F3} m, bodyScale={bodyScale:F3}).";
            return result;
        }

        /// <summary>
        /// T-Pose / 静止姿勢の Humanoid ボーン間隔から SI 単位系の初期 BodySdfFitProfile を自動推定する。
        /// 生の距離・半径が SI 妥当域を外れた場合は InvalidOperationException を送出する（クランプ隠蔽を行わない）。
        /// </summary>
        public static BodySdfFitProfile AutoFitProfileFromPose(
            in HumanoidBonePoseSnapshot pose,
            float smoothMinK = 0.030f,
            bool includeUpperBack = true,
            bool includePelvis = true)
        {
            BodySdfAutoFitResult result = TryAutoFitProfileFromPose(pose, smoothMinK, includeUpperBack, includePelvis);
            if (!result.IsValid)
            {
                throw new InvalidOperationException(result.SummaryMessage);
            }

            return result.Profile;
        }

        /// <summary>
        /// 前フレーム・現フレームの Humanoid ボーン姿勢から 8〜10 プリミティブの Smooth-Min SDF ペアを構築する。
        /// </summary>
        public static BodySdfRigPair BuildRigPair(
            in HumanoidBonePoseSnapshot prevPose,
            in HumanoidBonePoseSnapshot currPose,
            in BodySdfFitProfile rawFit)
        {
            BodySdfFitProfile fit = rawFit.Sanitized();
            BodySdfRigPair rig = new BodySdfRigPair
            {
                PrimitiveCount = 0,
                SmoothMinK = fit.SmoothMinK
            };

            // 0: 頭部（Ellipsoid）
            rig.SetPrimitive(0, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = BuildHeadPose(prevPose, fit),
                Curr = BuildHeadPose(currPose, fit)
            });

            // 1: 首（Capsule）
            rig.SetPrimitive(1, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = BuildNeckPose(prevPose, fit),
                Curr = BuildNeckPose(currPose, fit)
            });

            // 2: 左鎖骨〜左肩（TaperedCapsule: 首側太め -> 肩峰側細め）
            rig.SetPrimitive(2, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.TaperedCapsule,
                Prev = BuildClavicleShoulderPose(prevPose, fit, isLeft: true),
                Curr = BuildClavicleShoulderPose(currPose, fit, isLeft: true)
            });

            // 3: 右鎖骨〜右肩（TaperedCapsule）
            rig.SetPrimitive(3, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.TaperedCapsule,
                Prev = BuildClavicleShoulderPose(prevPose, fit, isLeft: false),
                Curr = BuildClavicleShoulderPose(currPose, fit, isLeft: false)
            });

            // 4: 上胴・胸郭（Ellipsoid）
            rig.SetPrimitive(4, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Ellipsoid,
                Prev = BuildUpperTorsoPose(prevPose, fit),
                Curr = BuildUpperTorsoPose(currPose, fit)
            });

            // 5: 下胴・腰部（Capsule）
            rig.SetPrimitive(5, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = BuildLowerTorsoPose(prevPose, fit),
                Curr = BuildLowerTorsoPose(currPose, fit)
            });

            // 6: 左上腕（Capsule）
            rig.SetPrimitive(6, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = BuildUpperArmPose(prevPose, fit, isLeft: true),
                Curr = BuildUpperArmPose(currPose, fit, isLeft: true)
            });

            // 7: 右上腕（Capsule）
            rig.SetPrimitive(7, new BodySdfPrimitivePair
            {
                Type = SdfPrimitiveType.Capsule,
                Prev = BuildUpperArmPose(prevPose, fit, isLeft: false),
                Curr = BuildUpperArmPose(currPose, fit, isLeft: false)
            });

            // 8 (任意): 上背部・肩甲骨帯（Ellipsoid）を常に固定スロット 8 へ配置（無効時も詰めない）
            if (fit.IncludeUpperBackScapula)
            {
                rig.SetPrimitive(UpperBackSlotIndex, new BodySdfPrimitivePair
                {
                    Type = SdfPrimitiveType.Ellipsoid,
                    Prev = BuildUpperBackPose(prevPose, fit),
                    Curr = BuildUpperBackPose(currPose, fit)
                });
            }
            else if (fit.IncludePelvisHip)
            {
                // スロット 9 を有効にする際、スロット 8 を明示的に None で予約して番号ズレを防ぐ
                rig.SetPrimitive(UpperBackSlotIndex, new BodySdfPrimitivePair
                {
                    Type = SdfPrimitiveType.None
                });
            }

            // 9 (任意): 骨盤・ヒップ帯（Ellipsoid）を常に固定スロット 9 へ配置
            if (fit.IncludePelvisHip)
            {
                rig.SetPrimitive(PelvisSlotIndex, new BodySdfPrimitivePair
                {
                    Type = SdfPrimitiveType.Ellipsoid,
                    Prev = BuildPelvisPose(prevPose, fit),
                    Curr = BuildPelvisPose(currPose, fit)
                });
            }

            return rig;
        }

        /// <summary>
        /// 頭部ボーンローカル空間における結び目姿勢（TieFrame）を算出する。
        /// tieElevationDegrees in [-25, 50]（ローポニー〜ハイポニー）。
        /// </summary>
        public static TieFrame ComputeHeadLocalTieFrame(in BodySdfFitProfile rawFit, float tieElevationDegrees)
        {
            BodySdfFitProfile fit = rawFit.Sanitized();
            float elevRad = math.radians(math.clamp(tieElevationDegrees, -25.0f, 50.0f));
            float3 localDir = math.normalize(new float3(0.0f, math.sin(elevRad), -math.cos(elevRad)));

            // 楕円球表面までのレイ距離: |dir / r|^-1
            float surfaceDist = 1.0f / math.length(localDir / fit.HeadRadii);
            float3 localPos = fit.HeadLocalCenter + localDir * (surfaceDist + fit.TieSurfaceMarginMeters);

            // 楕円球外向き法線（結び目 +Z 立ち上がり軸）
            float3 surfacePointLocal = localDir * surfaceDist;
            float3 outwardNormal = math.normalizesafe(
                surfacePointLocal / (fit.HeadRadii * fit.HeadRadii),
                localDir);

            quaternion localRot = quaternion.LookRotationSafe(outwardNormal, new float3(0.0f, 1.0f, 0.0f));
            return new TieFrame(localPos, localRot);
        }

        /// <summary>
        /// 現在の Head ボーン姿勢と結び目高さ角度からワールド空間の TieFrame を算出する。
        /// </summary>
        public static TieFrame ComputeHeadTieFrame(
            in HumanoidBonePoseSnapshot pose,
            in BodySdfFitProfile rawFit,
            float tieElevationDegrees)
        {
            TieFrame localTie = ComputeHeadLocalTieFrame(rawFit, tieElevationDegrees);
            quaternion headRot = math.normalizesafe(pose.HeadRotation);
            float3 worldPos = pose.HeadPosition + math.mul(headRot, localTie.Position);
            quaternion worldRot = math.normalizesafe(math.mul(headRot, localTie.Rotation));
            return new TieFrame(worldPos, worldRot);
        }

        /// <summary>
        /// ボーン姿勢とバウンディング高さから SiUnitScaleGuard 向けの計測メトリクスを算出する。
        /// measuredPonytailLengthMeters が null の場合は毛先長未実測（HasMeasuredPonytailLength = false）として返す。
        /// </summary>
        public static CharacterScaleMetrics MeasureCharacterScaleMetrics(
            in HumanoidBonePoseSnapshot pose,
            float measuredBoundsHeightMeters,
            float measuredHeadHeightMeters,
            float? measuredPonytailLengthMeters = null)
        {
            float shoulderMidY = 0.5f * (pose.LeftUpperArmPosition.y + pose.RightUpperArmPosition.y);
            float scaleHint = measuredBoundsHeightMeters > 0.0f
                ? measuredBoundsHeightMeters / 1.62f
                : (measuredHeadHeightMeters > 0.0f ? measuredHeadHeightMeters / 0.21f : 1.0f);
            float headCenterY = pose.HeadPosition.y + 0.095f * math.clamp(scaleHint, 0.001f, 2000.0f);
            float headToShoulder = math.abs(headCenterY - shoulderMidY);
            float shoulderWidth = math.distance(pose.LeftUpperArmPosition, pose.RightUpperArmPosition);

            float fallbackHeight = math.max(0.0f, (pose.HeadPosition.y - pose.RootPosition.y) + measuredHeadHeightMeters);
            float height = measuredBoundsHeightMeters > 0.0f ? measuredBoundsHeightMeters : fallbackHeight;

            return new CharacterScaleMetrics
            {
                HeightMeters = height,
                HeadToShoulderMeters = headToShoulder,
                ShoulderWidthMeters = shoulderWidth,
                HeadHeightMeters = measuredHeadHeightMeters,
                PonytailLengthMeters = measuredPonytailLengthMeters ?? float.NaN,
                HasMeasuredPonytailLength = measuredPonytailLengthMeters.HasValue
            };
        }

        /// <summary>
        /// NUnit 自動テストおよび素体未配置時の検証用: 身長 ~1.62 m の完全合成 HS2 比率 Humanoid ボーン姿勢を生成する。
        /// </summary>
        public static HumanoidBonePoseSnapshot CreateSyntheticHumanoidPose(
            float3 rootPos,
            quaternion rootRot,
            float uniformScale = 1.0f,
            quaternion spineDelta = default,
            quaternion neckDelta = default,
            quaternion headDelta = default)
        {
            quaternion qRoot = math.normalizesafe(rootRot);
            quaternion qSpineDelta = math.lengthsq(spineDelta.value) > 1e-6f ? math.normalizesafe(spineDelta) : quaternion.identity;
            quaternion qNeckDelta = math.lengthsq(neckDelta.value) > 1e-6f ? math.normalizesafe(neckDelta) : quaternion.identity;
            quaternion qHeadDelta = math.lengthsq(headDelta.value) > 1e-6f ? math.normalizesafe(headDelta) : quaternion.identity;
            float s = math.max(1e-4f, uniformScale);

            float3 hipsLocal = new float3(0.0f, 0.90f, 0.0f) * s;
            float3 hipsPos = rootPos + math.mul(qRoot, hipsLocal);
            quaternion hipsRot = qRoot;

            quaternion spineRot = math.normalizesafe(math.mul(hipsRot, qSpineDelta));
            float3 spinePos = hipsPos + math.mul(hipsRot, new float3(0.0f, 0.12f, 0.0f) * s);

            float3 chestPos = spinePos + math.mul(spineRot, new float3(0.0f, 0.17f, 0.0f) * s);
            quaternion chestRot = spineRot;

            float3 upperChestPos = chestPos + math.mul(chestRot, new float3(0.0f, 0.11f, 0.0f) * s);
            quaternion upperChestRot = chestRot;

            float3 neckPos = upperChestPos + math.mul(upperChestRot, new float3(0.0f, 0.06f, 0.0f) * s);
            quaternion neckRot = math.normalizesafe(math.mul(upperChestRot, qNeckDelta));

            float3 headPos = neckPos + math.mul(neckRot, new float3(0.0f, 0.085f, 0.0f) * s);
            quaternion headRot = math.normalizesafe(math.mul(neckRot, qHeadDelta));

            float3 lShoulderPos = upperChestPos + math.mul(upperChestRot, new float3(-0.055f, 0.03f, 0.0f) * s);
            float3 rShoulderPos = upperChestPos + math.mul(upperChestRot, new float3(0.055f, 0.03f, 0.0f) * s);

            float3 lUpperArmPos = upperChestPos + math.mul(upperChestRot, new float3(-0.17f, 0.015f, -0.005f) * s);
            float3 rUpperArmPos = upperChestPos + math.mul(upperChestRot, new float3(0.17f, 0.015f, -0.005f) * s);

            float3 lLowerArmPos = lUpperArmPos + math.mul(upperChestRot, new float3(-0.025f, -0.25f, 0.0f) * s);
            float3 rLowerArmPos = rUpperArmPos + math.mul(upperChestRot, new float3(0.025f, -0.25f, 0.0f) * s);

            return new HumanoidBonePoseSnapshot
            {
                RootPosition = rootPos,
                RootRotation = qRoot,
                HipsPosition = hipsPos,
                HipsRotation = hipsRot,
                SpinePosition = spinePos,
                SpineRotation = spineRot,
                ChestPosition = chestPos,
                ChestRotation = chestRot,
                HasUpperChest = true,
                UpperChestPosition = upperChestPos,
                UpperChestRotation = upperChestRot,
                NeckPosition = neckPos,
                NeckRotation = neckRot,
                HeadPosition = headPos,
                HeadRotation = headRot,
                HasShoulders = true,
                LeftShoulderPosition = lShoulderPos,
                LeftShoulderRotation = upperChestRot,
                RightShoulderPosition = rShoulderPos,
                RightShoulderRotation = upperChestRot,
                LeftUpperArmPosition = lUpperArmPos,
                LeftUpperArmRotation = upperChestRot,
                RightUpperArmPosition = rUpperArmPos,
                RightUpperArmRotation = upperChestRot,
                HasLowerArms = true,
                LeftLowerArmPosition = lLowerArmPos,
                RightLowerArmPosition = rLowerArmPos
            };
        }

        private static SdfPrimitivePose BuildHeadPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            quaternion rot = math.normalizesafe(pose.HeadRotation);
            float3 center = pose.HeadPosition + math.mul(rot, fit.HeadLocalCenter);
            return new SdfPrimitivePose(center, rot, fit.HeadRadii);
        }

        private static SdfPrimitivePose BuildNeckPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            float3 a = pose.NeckPosition;
            float3 b = pose.HeadPosition + math.mul(math.normalizesafe(pose.HeadRotation), new float3(0.0f, 0.02f, 0.0f));
            return CreateCapsuleBetween(a, b, fit.NeckRadius, fit.NeckMinHalfLength, pose.NeckRotation);
        }

        private static SdfPrimitivePose BuildClavicleShoulderPose(
            in HumanoidBonePoseSnapshot pose,
            in BodySdfFitProfile fit,
            bool isLeft)
        {
            quaternion torsoRot = pose.HasUpperChest
                ? math.normalizesafe(pose.UpperChestRotation)
                : math.normalizesafe(pose.ChestRotation);

            float3 offsetWorld = math.mul(torsoRot, new float3(0.0f, fit.ClavicleVerticalOffset, fit.ClavicleBackOffset));

            // 内側端点 A: 首付け根〜鎖骨内側（少し外側寄り）
            float3 shoulderAnchor = pose.HasShoulders
                ? (isLeft ? pose.LeftShoulderPosition : pose.RightShoulderPosition)
                : math.lerp(pose.NeckPosition, isLeft ? pose.LeftUpperArmPosition : pose.RightUpperArmPosition, 0.25f);

            float3 innerPoint = math.lerp(pose.NeckPosition, shoulderAnchor, 0.55f) + offsetWorld;
            float3 outerPoint = (isLeft ? pose.LeftUpperArmPosition : pose.RightUpperArmPosition) + offsetWorld * 0.5f;

            float3 axis = outerPoint - innerPoint;
            float len = math.length(axis);
            float3 center = 0.5f * (innerPoint + outerPoint);
            float halfLength = math.max(0.015f, 0.5f * len);

            quaternion rot = ComputeYAlignedRotation(axis, torsoRot);
            return new SdfPrimitivePose(
                center,
                rot,
                new float3(fit.ClavicleInnerRadius, fit.ClavicleOuterRadius, halfLength));
        }

        private static SdfPrimitivePose BuildUpperTorsoPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            float3 anchorPos = pose.HasUpperChest
                ? math.lerp(pose.ChestPosition, pose.UpperChestPosition, 0.45f)
                : pose.ChestPosition;
            quaternion anchorRot = pose.HasUpperChest
                ? math.normalizesafe(pose.UpperChestRotation)
                : math.normalizesafe(pose.ChestRotation);

            float3 center = anchorPos + math.mul(anchorRot, fit.UpperTorsoLocalOffset);
            return new SdfPrimitivePose(center, anchorRot, fit.UpperTorsoRadii);
        }

        private static SdfPrimitivePose BuildLowerTorsoPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            float3 a = pose.HipsPosition;
            float3 b = pose.ChestPosition;
            return CreateCapsuleBetween(a, b, fit.LowerTorsoRadius, fit.LowerTorsoHalfLength, pose.SpineRotation);
        }

        private static SdfPrimitivePose BuildUpperArmPose(
            in HumanoidBonePoseSnapshot pose,
            in BodySdfFitProfile fit,
            bool isLeft)
        {
            float3 start = isLeft ? pose.LeftUpperArmPosition : pose.RightUpperArmPosition;
            quaternion armRot = math.normalizesafe(isLeft ? pose.LeftUpperArmRotation : pose.RightUpperArmRotation);

            float3 end;
            if (pose.HasLowerArms)
            {
                end = isLeft ? pose.LeftLowerArmPosition : pose.RightLowerArmPosition;
            }
            else
            {
                float signX = isLeft ? -1.0f : 1.0f;
                end = start + math.mul(armRot, new float3(signX * 0.03f, -fit.DefaultUpperArmLength, 0.0f));
            }

            // 肩関節内部から肘手前までをカバー（肩峰カプセルと滑らかに結合）
            float3 a = math.lerp(start, end, 0.08f);
            float3 b = math.lerp(start, end, 0.92f);
            return CreateCapsuleBetween(a, b, fit.UpperArmRadius, 0.06f, armRot);
        }

        private static SdfPrimitivePose BuildUpperBackPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            float3 anchorPos = pose.HasUpperChest ? pose.UpperChestPosition : pose.ChestPosition;
            quaternion anchorRot = pose.HasUpperChest
                ? math.normalizesafe(pose.UpperChestRotation)
                : math.normalizesafe(pose.ChestRotation);

            float3 center = anchorPos + math.mul(anchorRot, fit.UpperBackLocalOffset);
            return new SdfPrimitivePose(center, anchorRot, fit.UpperBackRadii);
        }

        private static SdfPrimitivePose BuildPelvisPose(in HumanoidBonePoseSnapshot pose, in BodySdfFitProfile fit)
        {
            quaternion hipsRot = math.normalizesafe(pose.HipsRotation);
            float3 center = pose.HipsPosition + math.mul(hipsRot, fit.PelvisLocalOffset);
            return new SdfPrimitivePose(center, hipsRot, fit.PelvisRadii);
        }

        private static SdfPrimitivePose CreateCapsuleBetween(
            float3 pointA,
            float3 pointB,
            float radius,
            float minHalfLength,
            quaternion fallbackRot)
        {
            float3 axis = pointB - pointA;
            float len = math.length(axis);
            float3 center = 0.5f * (pointA + pointB);
            float halfLength = math.max(minHalfLength, 0.5f * len);
            quaternion rot = ComputeYAlignedRotation(axis, fallbackRot);
            return new SdfPrimitivePose(center, rot, new float3(radius, halfLength, 0.0f));
        }

        /// <summary>
        /// ローカル +Y 軸を指定ベクトル axis へ一致させる回転クォータニオンを求める。
        /// </summary>
        private static quaternion ComputeYAlignedRotation(float3 axis, quaternion fallbackRot)
        {
            float lenSq = math.lengthsq(axis);
            if (lenSq < 1e-8f)
            {
                return math.normalizesafe(fallbackRot);
            }

            float3 yAxis = axis * math.rsqrt(lenSq);
            float3 refForward = math.mul(math.normalizesafe(fallbackRot), new float3(0.0f, 0.0f, 1.0f));
            float3 xAxis = math.cross(yAxis, refForward);
            if (math.lengthsq(xAxis) < 1e-6f)
            {
                float3 alt = math.abs(yAxis.z) < 0.9f ? new float3(0.0f, 0.0f, 1.0f) : new float3(1.0f, 0.0f, 0.0f);
                xAxis = math.cross(yAxis, alt);
            }

            xAxis = math.normalize(xAxis);
            float3 zAxis = math.normalize(math.cross(xAxis, yAxis));
            float3x3 basis = new float3x3(xAxis, yAxis, zAxis);
            return math.normalizesafe(new quaternion(basis));
        }
    }
}
