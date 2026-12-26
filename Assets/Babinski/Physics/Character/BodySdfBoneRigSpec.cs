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
            BodySdfFitProfile p = this;
            p.SmoothMinK = math.clamp(p.SmoothMinK, 0.0f, 0.08f);
            p.HeadRadii = math.clamp(p.HeadRadii, new float3(0.05f), new float3(0.16f));
            p.TieSurfaceMarginMeters = math.clamp(p.TieSurfaceMarginMeters, 0.0f, 0.03f);
            p.NeckRadius = math.clamp(p.NeckRadius, 0.025f, 0.08f);
            p.NeckMinHalfLength = math.clamp(p.NeckMinHalfLength, 0.015f, 0.10f);
            p.ClavicleInnerRadius = math.clamp(p.ClavicleInnerRadius, 0.025f, 0.09f);
            p.ClavicleOuterRadius = math.clamp(p.ClavicleOuterRadius, 0.022f, 0.08f);
            p.UpperTorsoRadii = math.clamp(p.UpperTorsoRadii, new float3(0.06f), new float3(0.25f));
            p.LowerTorsoRadius = math.clamp(p.LowerTorsoRadius, 0.06f, 0.22f);
            p.LowerTorsoHalfLength = math.clamp(p.LowerTorsoHalfLength, 0.04f, 0.22f);
            p.UpperArmRadius = math.clamp(p.UpperArmRadius, 0.02f, 0.08f);
            p.DefaultUpperArmLength = math.clamp(p.DefaultUpperArmLength, 0.15f, 0.40f);
            p.UpperBackRadii = math.clamp(p.UpperBackRadii, new float3(0.05f), new float3(0.22f));
            p.PelvisRadii = math.clamp(p.PelvisRadii, new float3(0.07f), new float3(0.26f));
            return p;
        }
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
        /// <summary>
        /// T-Pose / 静止姿勢の Humanoid ボーン間隔から SI 単位系の初期 BodySdfFitProfile を自動推定する。
        /// </summary>
        public static BodySdfFitProfile AutoFitProfileFromPose(
            in HumanoidBonePoseSnapshot pose,
            float smoothMinK = 0.030f,
            bool includeUpperBack = true,
            bool includePelvis = true)
        {
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            fit.SmoothMinK = smoothMinK;
            fit.IncludeUpperBackScapula = includeUpperBack;
            fit.IncludePelvisHip = includePelvis;

            float shoulderSpan = math.distance(pose.LeftUpperArmPosition, pose.RightUpperArmPosition);
            float neckToHead = math.distance(pose.NeckPosition, pose.HeadPosition);
            float hipsToChest = math.distance(pose.HipsPosition, pose.ChestPosition);

            // 基準肩幅 0.34 m に対するスケール比で各プリミティブ半径を安全に按分
            float bodyScale = shoulderSpan > 0.12f ? math.clamp(shoulderSpan / 0.34f, 0.78f, 1.28f) : 1.0f;

            fit.HeadLocalCenter = new float3(0.0f, 0.095f * bodyScale, 0.012f * bodyScale);
            fit.HeadRadii = new float3(0.082f, 0.102f, 0.094f) * bodyScale;

            fit.NeckRadius = 0.046f * bodyScale;
            fit.NeckMinHalfLength = math.clamp(neckToHead * 0.45f, 0.025f, 0.065f);

            fit.ClavicleInnerRadius = 0.052f * bodyScale;
            fit.ClavicleOuterRadius = 0.045f * bodyScale;
            fit.ClavicleVerticalOffset = 0.012f * bodyScale;
            fit.ClavicleBackOffset = -0.008f * bodyScale;

            fit.UpperTorsoLocalOffset = new float3(0.0f, 0.035f * bodyScale, 0.005f * bodyScale);
            fit.UpperTorsoRadii = new float3(
                math.max(0.095f, shoulderSpan * 0.375f),
                0.125f * bodyScale,
                0.095f * bodyScale);

            fit.LowerTorsoRadius = math.max(0.085f, shoulderSpan * 0.305f);
            fit.LowerTorsoHalfLength = math.clamp(hipsToChest * 0.42f, 0.065f, 0.15f);

            fit.UpperArmRadius = 0.041f * bodyScale;
            if (pose.HasLowerArms)
            {
                float avgArmLen = 0.5f * (
                    math.distance(pose.LeftUpperArmPosition, pose.LeftLowerArmPosition) +
                    math.distance(pose.RightUpperArmPosition, pose.RightLowerArmPosition));
                if (avgArmLen > 0.12f)
                {
                    fit.DefaultUpperArmLength = avgArmLen;
                }
            }

            fit.UpperBackLocalOffset = new float3(0.0f, 0.080f * bodyScale, -0.042f * bodyScale);
            fit.UpperBackRadii = new float3(
                math.max(0.10f, shoulderSpan * 0.39f),
                0.088f * bodyScale,
                0.068f * bodyScale);

            fit.PelvisLocalOffset = new float3(0.0f, -0.025f * bodyScale, -0.008f * bodyScale);
            fit.PelvisRadii = new float3(
                math.max(0.11f, shoulderSpan * 0.42f),
                0.095f * bodyScale,
                0.112f * bodyScale);

            return fit.Sanitized();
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

            int nextSlot = 8;

            // 8 (任意): 上背部・肩甲骨帯（Ellipsoid）
            if (fit.IncludeUpperBackScapula)
            {
                rig.SetPrimitive(nextSlot++, new BodySdfPrimitivePair
                {
                    Type = SdfPrimitiveType.Ellipsoid,
                    Prev = BuildUpperBackPose(prevPose, fit),
                    Curr = BuildUpperBackPose(currPose, fit)
                });
            }

            // 9 (任意): 骨盤・ヒップ帯（Ellipsoid）
            if (fit.IncludePelvisHip)
            {
                rig.SetPrimitive(nextSlot++, new BodySdfPrimitivePair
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
        /// </summary>
        public static CharacterScaleMetrics MeasureCharacterScaleMetrics(
            in HumanoidBonePoseSnapshot pose,
            float measuredBoundsHeightMeters,
            float measuredHeadHeightMeters,
            float ponytailLengthMeters)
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
                PonytailLengthMeters = ponytailLengthMeters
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
