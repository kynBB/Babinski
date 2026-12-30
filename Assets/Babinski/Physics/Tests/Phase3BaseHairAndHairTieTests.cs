using System;
using Babinski.Physics.Character;
using Babinski.Physics.Data;
using NUnit.Framework;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// Issue #14（頭頂部ベース髪の動的集束ストランド＆ヘアゴム統合・結び目位置連動）の自動検証スイート。
    /// - 生え際・側頭部・頭頂・後頭部からの SDF 沿い集束カーブ生成（ハイポニー +50° 〜 ローポニー -25° 全域）
    /// - 頭部楕円球 SDF 非貫通・結び目開口内への破綻なき収束・結び目法線方向への滑らかな立ち上がり
    /// - 毛量スライダー連動の可変トーラスヘアゴム（単調増大内径・非退化メッシュ・単位法線・リップル位相非エイリアシング・Zero-GC）
    /// </summary>
    public sealed class Phase3BaseHairAndHairTieTests
    {
        // 以下はいずれも design_spec_v2.md / BaseHairGenerationConfig 由来ではなく、テスト専用の回帰ガード定数。
        // 内部節点の縮退（零長セグメント）を黙殺せずに検出する下限長 1 µm [m]。
        private const float MinNonDegenerateSegmentLengthMeters = 1.0e-6f;

        // 頭皮 SLERP 測地線区間（u <= TieEntryBlendStart）の隣接折れ角上限 [deg]（仕様外の回帰ガード値）。
        // NodesPerCurve=21 での滑らかな離散曲率（約 9〜12 deg/step）に領域別中間点曲率・生え際スナップ遷移の
        // マージンを加味し、正常な曲線を通しつつ急峻なキンクや中間点反転を検知できる 35 deg を採用している。
        private const float MaxAllowedScalpSectionBendDeg = 35.0f;

        // 結び目進入ベジェ区間（u > TieEntryBlendStart）の隣接折れ角上限 [deg]（仕様外の回帰ガード値）。
        // 残り約 24% の区間長で頭皮接線方向から TieFrame.ForwardAxis へほぼ直角に立ち上げる構造のため、
        // 急カーブ立ち上がりを許容しつつ 90 deg 以上のヘアピン折り返しを弾く 80 deg を採用している。
        private const float MaxAllowedTieEntryBendDeg = 80.0f;

        // 終端クリアランス零時の 3 次ベジェ終端接線速度 |B'(1)| 下限 [m]（仕様外の回帰ガード値）。
        // ComputeTieEntryBezierControlPoint の最小ハンドル下限 h1Floor = 0.004 m における |B'(1)| = 3*|b3-b2| >= 0.012 m を
        // 基準に、有限差分近似（ds）および楕円球外側射影による目減りを吸収する約 2/3 マージンとして 0.008 m を採用
        // （b2 == b3 へ潰れた零化ケースは確実に不合格となる）。
        private const float MinNonCollapsedBezierEndTangentSpeedMeters = 0.008f;

        // 退化フォールバック検証の最小リング半径 [m]（仕様外の非崩壊ガード値）。
        // TieBundleDiskRadiusMeters（既定 10.5 mm、最小クランプ 3 mm）に対し、内部リング比率へ依存させずに
        // 零ベクトル崩壊（~0 mm）と正規化単位方向フォールバックを分離する 1 mm 下限。
        private const float MinDegenerateFallbackRingRadiusMeters = 1.0e-3f;

        // 退化／非退化フォールバック間のリング半径一致許容誤差 [m]（仕様外の比較マージン）。
        // float32 丸めおよび曲率のある楕円球外側射影の微差を吸収しつつ、非単位スケーリング回帰を検知する 0.5 mm。
        private const float DegenerateFallbackRingRadiusToleranceMeters = 5.0e-4f;

        [Test]
        public void ScalpBaseHairGenerator_ConvergesSmoothlyOutsideSkullAcrossHighMidLowTieElevations()
        {
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            ScalpSamplePoint[] scalpSamples = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                targetSampleCount: 48);

            Assert.AreEqual(48, scalpSamples.Length);

            float[] elevations = { -25.0f, 0.0f, 22.0f, 50.0f };
            const int nodesPerCurve = 21;
            BaseHairGuideNode[] outputNodes = new BaseHairGuideNode[scalpSamples.Length * nodesPerCurve];

            for (int e = 0; e < elevations.Length; e++)
            {
                float elevDeg = elevations[e];
                TieFrame headLocalTie = BodySdfBoneRigBuilder.ComputeHeadLocalTieFrame(fit, elevDeg);

                BaseHairGenerationConfig cfg = BaseHairGenerationConfig.Default;
                cfg.HeadCenterLocal = fit.HeadLocalCenter;
                cfg.HeadRadiiLocal = fit.HeadRadii;
                cfg.NodesPerCurve = nodesPerCurve;

                int generatedCurves = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(
                    scalpSamples,
                    headLocalTie,
                    cfg,
                    outputNodes);

                Assert.AreEqual(scalpSamples.Length, generatedCurves, $"Curve count mismatch at elevation {elevDeg} deg.");

                for (int c = 0; c < generatedCurves; c++)
                {
                    int baseIdx = c * nodesPerCurve;

                    // 0. 始点節点が対応する入力頭皮サンプル点へ近接していること（入力無視の回帰防止）
                    float startDist = math.distance(outputNodes[baseIdx].LocalPosition, scalpSamples[c].LocalPosition);
                    Assert.LessOrEqual(
                        startDist,
                        cfg.SurfaceLoftMeters + 0.002f,
                        $"Base hair curve start diverged from input scalp sample at elev={elevDeg}, curve={c}: dist={startDist:F5} m");

                    // 1. 全節点が有限値・単位クォータニオン・頭部楕円球 SDF 非貫通であること
                    for (int k = 0; k < nodesPerCurve; k++)
                    {
                        BaseHairGuideNode node = outputNodes[baseIdx + k];
                        Assert.IsTrue(math.all(math.isfinite(node.LocalPosition)), $"Non-finite position at elev={elevDeg}, curve={c}, node={k}");
                        Assert.IsTrue(math.all(math.isfinite(node.LocalRotation.value)), $"Non-finite rotation at elev={elevDeg}, curve={c}, node={k}");
                        Assert.AreEqual(1.0f, math.length(node.LocalRotation.value), 1e-4f);
                        Assert.IsTrue(math.isfinite(node.Radius));
                        Assert.Greater(node.Radius, 0.0f);

                        float sdfDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                            node.LocalPosition,
                            fit.HeadLocalCenter,
                            fit.HeadRadii);
                        Assert.GreaterOrEqual(
                            sdfDist,
                            -5.0e-4f,
                            $"Base hair penetrated skull SDF at elev={elevDeg}, curve={c}, node={k}: d={sdfDist:F5} m");
                    }

                    // 2. 隣接セグメント間の角度変化に急激な折れ（キンク）がないこと
                    for (int k = 1; k < nodesPerCurve - 1; k++)
                    {
                        float3 prevSeg = outputNodes[baseIdx + k].LocalPosition - outputNodes[baseIdx + k - 1].LocalPosition;
                        float3 currSeg = outputNodes[baseIdx + k + 1].LocalPosition - outputNodes[baseIdx + k].LocalPosition;
                        float prevLen = math.length(prevSeg);
                        float currLen = math.length(currSeg);
                        Assert.Greater(
                            prevLen,
                            MinNonDegenerateSegmentLengthMeters,
                            $"Degenerate (near-zero) previous segment at elev={elevDeg}, curve={c}, node={k}: prevLen={prevLen:E3} m");
                        Assert.Greater(
                            currLen,
                            MinNonDegenerateSegmentLengthMeters,
                            $"Degenerate (near-zero) next segment at elev={elevDeg}, curve={c}, node={k}: currLen={currLen:E3} m");

                        float cosAngle = math.clamp(math.dot(prevSeg / prevLen, currSeg / currLen), -1.0f, 1.0f);
                        float bendAngleDeg = math.degrees(math.acos(cosAngle));
                        float uNode = (float)k / (nodesPerCurve - 1);
                        float maxAllowedBendDeg = uNode <= cfg.TieEntryBlendStart
                            ? MaxAllowedScalpSectionBendDeg
                            : MaxAllowedTieEntryBendDeg;
                        Assert.Less(
                            bendAngleDeg,
                            maxAllowedBendDeg,
                            $"Excessive kink between adjacent segments at elev={elevDeg}, curve={c}, node={k}: angle={bendAngleDeg:F2} deg (limit={maxAllowedBendDeg:F1} deg)");
                    }

                    // 3. 終端節点が TieFrame の結び目開口（TieBundleDiskRadiusMeters + 許容 2mm）内へ収束していること
                    float3 endPos = outputNodes[baseIdx + nodesPerCurve - 1].LocalPosition;
                    float distToTie = math.distance(endPos, headLocalTie.Position);
                    Assert.LessOrEqual(
                        distToTie,
                        cfg.TieBundleDiskRadiusMeters + 0.002f,
                        $"Base hair end missed tie opening at elev={elevDeg}, curve={c}: dist={distToTie:F4} m");

                    // 4. 終端接線フレーム +Z 軸が TieFrame.ForwardAxis と正方向へ滑らかに整列していること
                    float3 endForward = math.mul(outputNodes[baseIdx + nodesPerCurve - 1].LocalRotation, new float3(0.0f, 0.0f, 1.0f));
                    Assert.Greater(
                        math.dot(endForward, headLocalTie.ForwardAxis),
                        0.95f,
                        $"End frame tangent should align with TieFrame normal at elev={elevDeg}, curve={c}.");
                }
            }
        }

        [Test]
        public void ScalpBaseHairGenerator_DegenerateTiePlaneProjectionAndSmallHeadRadii_ProduceDeterministicUnitDirections()
        {
            // Issue #41 回帰:
            // 1. startPos == tiePos かつ startDirEllipsoid.xy == (0, 0) の完全退化入力でも、
            //    tiePlaneDir が零ベクトルへ潰れず決定的な単位方向へフォールバックしてリング上へ収束すること
            // 2. headRadii < 0.03f の極小半径入力でも距離評価と外側射影が共通クランプ（0.03f）で整合すること
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            float3 tiePos = fit.HeadLocalCenter + new float3(0.0f, 0.0f, -fit.HeadRadii.z);
            TieFrame headLocalTie = new TieFrame(
                tiePos,
                quaternion.LookRotationSafe(new float3(0.0f, 0.0f, -1.0f), new float3(0.0f, 1.0f, 0.0f)));

            ScalpSamplePoint[] degenerateSamples =
            {
                new ScalpSamplePoint
                {
                    LocalPosition = tiePos,
                    LocalNormal = new float3(0.0f, 0.0f, -1.0f),
                    Region = ScalpRegion.Occiput
                }
            };

            BaseHairGenerationConfig cfg = BaseHairGenerationConfig.Default;
            cfg.HeadCenterLocal = fit.HeadLocalCenter;
            cfg.HeadRadiiLocal = fit.HeadRadii;
            cfg.NodesPerCurve = 21;

            BaseHairGuideNode[] outputNodes = new BaseHairGuideNode[cfg.NodesPerCurve];
            int count = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(degenerateSamples, headLocalTie, cfg, outputNodes);
            Assert.AreEqual(1, count);

            // (a) 同一入力で複数回生成した結果が完全一致すること（決定性）＋全節点の有限性・単位クォータニオン
            BaseHairGuideNode[] repeatNodes = new BaseHairGuideNode[cfg.NodesPerCurve];
            int repeatCount = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(degenerateSamples, headLocalTie, cfg, repeatNodes);
            Assert.AreEqual(1, repeatCount);
            for (int k = 0; k < cfg.NodesPerCurve; k++)
            {
                Assert.IsTrue(math.all(math.isfinite(outputNodes[k].LocalPosition)), $"Non-finite position at node {k}.");
                Assert.IsTrue(math.all(math.isfinite(outputNodes[k].LocalRotation.value)), $"Non-finite rotation at node {k}.");
                Assert.AreEqual(1.0f, math.length(outputNodes[k].LocalRotation.value), 1e-4f);
                Assert.AreEqual(outputNodes[k].LocalPosition, repeatNodes[k].LocalPosition, $"Degenerate fallback position must be deterministic at node {k}.");
                Assert.AreEqual(outputNodes[k].LocalRotation.value, repeatNodes[k].LocalRotation.value, $"Degenerate fallback rotation must be deterministic at node {k}.");
                Assert.AreEqual(outputNodes[k].Radius, repeatNodes[k].Radius, $"Degenerate fallback radius must be deterministic at node {k}.");
            }

            // (b)(c) フォールバック方向が零ベクトルでなく単位長であり、結び目リングが中心に潰れず開口内に収束すること
            float3 endPos = outputNodes[cfg.NodesPerCurve - 1].LocalPosition;
            float3 tieRight = math.mul(math.normalizesafe(headLocalTie.Rotation), new float3(1.0f, 0.0f, 0.0f));
            float3 tieUp = math.mul(math.normalizesafe(headLocalTie.Rotation), new float3(0.0f, 1.0f, 0.0f));
            float2 endPlaneOffset = new float2(
                math.dot(endPos - tiePos, tieRight),
                math.dot(endPos - tiePos, tieUp));
            Assert.IsTrue(math.all(math.isfinite(endPlaneOffset)), "Degenerate tie plane offset must be finite.");
            float endPlaneRadius = math.length(endPlaneOffset);
            Assert.Greater(
                endPlaneRadius,
                MinDegenerateFallbackRingRadiusMeters,
                "Degenerate tiePlaneDir fallback must not collapse to the tiePos center.");
            Assert.LessOrEqual(
                endPlaneRadius,
                cfg.TieBundleDiskRadiusMeters,
                "Degenerate tiePlaneDir fallback must stay within the tie opening radius.");
            Assert.LessOrEqual(
                math.distance(endPos, tiePos),
                cfg.TieBundleDiskRadiusMeters + 0.002f,
                "Degenerate tiePlaneDir fallback end position must converge inside the tie opening.");

            float2 resolvedFallbackDir = endPlaneOffset / endPlaneRadius;
            Assert.AreEqual(
                1.0f,
                math.length(resolvedFallbackDir),
                1e-5f,
                "Resolved degenerate fallback direction must be unit length.");

            // 同一領域・同一方向の非退化入力と比較し、内部係数（0.72 等）や軸選択を固定せずにフォールバック方向の単位長性を検証
            float3 resolvedWorldDir = tieRight * resolvedFallbackDir.x + tieUp * resolvedFallbackDir.y;
            ScalpSamplePoint[] referenceSamples =
            {
                new ScalpSamplePoint
                {
                    LocalPosition = tiePos + resolvedWorldDir * 0.01f,
                    LocalNormal = degenerateSamples[0].LocalNormal,
                    Region = degenerateSamples[0].Region
                }
            };
            BaseHairGuideNode[] referenceNodes = new BaseHairGuideNode[cfg.NodesPerCurve];
            int refCount = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(referenceSamples, headLocalTie, cfg, referenceNodes);
            Assert.AreEqual(1, refCount);
            float3 refEndPos = referenceNodes[cfg.NodesPerCurve - 1].LocalPosition;
            float2 refPlaneOffset = new float2(
                math.dot(refEndPos - tiePos, tieRight),
                math.dot(refEndPos - tiePos, tieUp));
            float refPlaneRadius = math.length(refPlaneOffset);
            Assert.AreEqual(
                refPlaneRadius,
                endPlaneRadius,
                DegenerateFallbackRingRadiusToleranceMeters,
                "Degenerate fallback ring radius must match the unit-normalized non-degenerate branch for the same direction and region.");

            // 極小頭半径（0.005 m < 0.03 m）でも距離評価・外側射影が 0.03 m 基準で整合して有限・非貫通であること
            BaseHairGenerationConfig tinyHeadCfg = cfg;
            tinyHeadCfg.HeadCenterLocal = float3.zero;
            tinyHeadCfg.HeadRadiiLocal = new float3(0.005f, 0.005f, 0.005f);
            TieFrame tinyTie = new TieFrame(
                new float3(0.0f, 0.0f, -0.035f),
                quaternion.LookRotationSafe(new float3(0.0f, 0.0f, -1.0f), new float3(0.0f, 1.0f, 0.0f)));
            ScalpSamplePoint[] tinySamples =
            {
                new ScalpSamplePoint
                {
                    LocalPosition = new float3(0.0f, 0.03f, 0.0f),
                    LocalNormal = new float3(0.0f, 1.0f, 0.0f),
                    Region = ScalpRegion.Crown
                }
            };

            const float expectedMinHeadRadiusMeters = 0.03f;
            float3 expectedClampedRadii = new float3(expectedMinHeadRadiusMeters);
            BaseHairGuideNode[] tinyOutput = new BaseHairGuideNode[tinyHeadCfg.NodesPerCurve];
            int tinyCount = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(tinySamples, tinyTie, tinyHeadCfg, tinyOutput);
            Assert.AreEqual(1, tinyCount);
            for (int k = 0; k < tinyHeadCfg.NodesPerCurve; k++)
            {
                Assert.IsTrue(math.all(math.isfinite(tinyOutput[k].LocalPosition)));
                Assert.IsTrue(math.all(math.isfinite(tinyOutput[k].LocalRotation.value)));
                float d = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                    tinyOutput[k].LocalPosition,
                    tinyHeadCfg.HeadCenterLocal,
                    tinyHeadCfg.HeadRadiiLocal);
                Assert.IsTrue(math.isfinite(d), $"Tiny-head clamped SDF distance must be finite at node {k}: d={d}");
                float expectedClampedDist = math.length(tinyOutput[k].LocalPosition - tinyHeadCfg.HeadCenterLocal) - expectedMinHeadRadiusMeters;
                float refClampedDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                    tinyOutput[k].LocalPosition,
                    tinyHeadCfg.HeadCenterLocal,
                    expectedClampedRadii);
                Assert.AreEqual(
                    expectedClampedDist,
                    d,
                    1.0e-5f,
                    $"Tiny-head SDF distance must match 0.03 m clamped sphere distance at node {k}.");
                Assert.AreEqual(
                    refClampedDist,
                    d,
                    1.0e-6f,
                    $"Tiny-head SDF distance must match explicit 0.03 m clamped radii evaluation at node {k}.");
                Assert.GreaterOrEqual(d, -5.0e-4f, $"Tiny-head clamped SDF distance must stay non-penetrating at node {k}: d={d:F5} m");
            }
        }

        [Test]
        public void ScalpBaseHairGenerator_ZeroEndClearanceTieEntry_PreservesNonZeroBezierEndTangentAndSmoothness()
        {
            // Issue #41 回帰:
            // tiePos が頭楕円球表面直上（endClearance == 0）に配置された場合でも、
            // 3 次ベジェ終端制御点 b2 が b3 へ潰れて終端接線が零化せず、滑らか・非貫通で収束すること。
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            fit.TieSurfaceMarginMeters = 0.0f;
            TieFrame headLocalTie = BodySdfBoneRigBuilder.ComputeHeadLocalTieFrame(fit, 0.0f);

            ScalpSamplePoint[] samples =
            {
                new ScalpSamplePoint
                {
                    LocalPosition = fit.HeadLocalCenter + new float3(0.0f, fit.HeadRadii.y, 0.0f),
                    LocalNormal = new float3(0.0f, 1.0f, 0.0f),
                    Region = ScalpRegion.Crown
                }
            };

            BaseHairGenerationConfig cfg = BaseHairGenerationConfig.Default;
            cfg.HeadCenterLocal = fit.HeadLocalCenter;
            cfg.HeadRadiiLocal = fit.HeadRadii;
            cfg.TieEntryBlendStart = 0.50f;
            cfg.NodesPerCurve = 64;

            BaseHairGuideNode[] outputNodes = new BaseHairGuideNode[cfg.NodesPerCurve];
            int count = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(samples, headLocalTie, cfg, outputNodes);
            Assert.AreEqual(1, count);

            for (int k = 0; k < cfg.NodesPerCurve; k++)
            {
                BaseHairGuideNode node = outputNodes[k];
                Assert.IsTrue(math.all(math.isfinite(node.LocalPosition)), $"Non-finite position at node {k}.");
                Assert.IsTrue(math.all(math.isfinite(node.LocalRotation.value)), $"Non-finite rotation at node {k}.");
                Assert.AreEqual(1.0f, math.length(node.LocalRotation.value), 1e-4f);

                float sdfDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                    node.LocalPosition,
                    fit.HeadLocalCenter,
                    fit.HeadRadii);
                Assert.GreaterOrEqual(sdfDist, -5.0e-4f, $"Skull penetration at node {k}: d={sdfDist:F5} m");
            }

            for (int k = 1; k < cfg.NodesPerCurve - 1; k++)
            {
                float3 prevSeg = outputNodes[k].LocalPosition - outputNodes[k - 1].LocalPosition;
                float3 currSeg = outputNodes[k + 1].LocalPosition - outputNodes[k].LocalPosition;
                float prevLen = math.length(prevSeg);
                float currLen = math.length(currSeg);
                Assert.Greater(
                    prevLen,
                    MinNonDegenerateSegmentLengthMeters,
                    $"Degenerate (near-zero) previous segment on zero-clearance tie entry at node {k}: prevLen={prevLen:E3} m");
                Assert.Greater(
                    currLen,
                    MinNonDegenerateSegmentLengthMeters,
                    $"Degenerate (near-zero) next segment on zero-clearance tie entry at node {k}: currLen={currLen:E3} m");

                float cosAngle = math.clamp(math.dot(prevSeg / prevLen, currSeg / currLen), -1.0f, 1.0f);
                float bendAngleDeg = math.degrees(math.acos(cosAngle));
                float uNode = (float)k / (cfg.NodesPerCurve - 1);
                float maxAllowedBendDeg = uNode <= cfg.TieEntryBlendStart
                    ? MaxAllowedScalpSectionBendDeg
                    : MaxAllowedTieEntryBendDeg;
                Assert.Less(
                    bendAngleDeg,
                    maxAllowedBendDeg,
                    $"Excessive kink on zero-clearance tie entry at node {k}: angle={bendAngleDeg:F2} deg (limit={maxAllowedBendDeg:F1} deg)");
            }

            // B'(1) = 3 * (b3 - b2) の有限差分近似が零化していないことを検証
            float ds = (1.0f / (cfg.NodesPerCurve - 1)) / (1.0f - cfg.TieEntryBlendStart);
            float endTangentSpeed = math.distance(
                outputNodes[cfg.NodesPerCurve - 1].LocalPosition,
                outputNodes[cfg.NodesPerCurve - 2].LocalPosition) / ds;
            Assert.GreaterOrEqual(
                endTangentSpeed,
                MinNonCollapsedBezierEndTangentSpeedMeters,
                $"Zero-clearance cubic Bezier terminal tangent collapsed (estimated |B'(1)|={endTangentSpeed:F5} m).");

            float3 endForward = math.mul(outputNodes[cfg.NodesPerCurve - 1].LocalRotation, new float3(0.0f, 0.0f, 1.0f));
            Assert.Greater(
                math.dot(endForward, headLocalTie.ForwardAxis),
                0.95f,
                "End frame tangent should remain aligned with TieFrame.ForwardAxis.");

            // HeadRadiiLocal == 0 でも統一最小半径クランプにより有限・非貫通で生成されること
            BaseHairGenerationConfig zeroRadiiCfg = cfg;
            zeroRadiiCfg.HeadCenterLocal = float3.zero;
            zeroRadiiCfg.HeadRadiiLocal = float3.zero;
            TieFrame zeroRadiiTie = new TieFrame(
                new float3(0.0f, 0.0f, -0.03f),
                quaternion.LookRotationSafe(new float3(0.0f, 0.0f, -1.0f), new float3(0.0f, 1.0f, 0.0f)));
            ScalpSamplePoint[] zeroRadiiSamples =
            {
                new ScalpSamplePoint
                {
                    LocalPosition = new float3(0.0f, 0.03f, 0.0f),
                    LocalNormal = new float3(0.0f, 1.0f, 0.0f),
                    Region = ScalpRegion.Crown
                }
            };
            const float expectedMinHeadRadiusMeters = 0.03f;
            float3 expectedClampedRadii = new float3(expectedMinHeadRadiusMeters);
            BaseHairGuideNode[] zeroRadiiOutput = new BaseHairGuideNode[zeroRadiiCfg.NodesPerCurve];
            int zeroCount = ScalpBaseHairGenerator.GenerateHeadLocalGuideCurves(zeroRadiiSamples, zeroRadiiTie, zeroRadiiCfg, zeroRadiiOutput);
            Assert.AreEqual(1, zeroCount);
            for (int k = 0; k < zeroRadiiCfg.NodesPerCurve; k++)
            {
                Assert.IsTrue(math.all(math.isfinite(zeroRadiiOutput[k].LocalPosition)));
                Assert.IsTrue(math.all(math.isfinite(zeroRadiiOutput[k].LocalRotation.value)));
                float d = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                    zeroRadiiOutput[k].LocalPosition,
                    zeroRadiiCfg.HeadCenterLocal,
                    zeroRadiiCfg.HeadRadiiLocal);
                Assert.IsTrue(math.isfinite(d), $"Zero-radii clamped SDF distance must be finite at node {k}: d={d}");
                float expectedClampedDist = math.length(zeroRadiiOutput[k].LocalPosition - zeroRadiiCfg.HeadCenterLocal) - expectedMinHeadRadiusMeters;
                float refClampedDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(
                    zeroRadiiOutput[k].LocalPosition,
                    zeroRadiiCfg.HeadCenterLocal,
                    expectedClampedRadii);
                Assert.AreEqual(
                    expectedClampedDist,
                    d,
                    1.0e-5f,
                    $"Zero-radii SDF distance must match 0.03 m clamped sphere distance at node {k}.");
                Assert.AreEqual(
                    refClampedDist,
                    d,
                    1.0e-6f,
                    $"Zero-radii SDF distance must match explicit 0.03 m clamped radii evaluation at node {k}.");
                Assert.GreaterOrEqual(d, -5.0e-4f, $"Zero-radii clamped SDF distance penetrated at node {k}: d={d:F5} m");
            }

            // EvaluateHeadEllipsoidDistance 自体のゼロ半径入力に対する未クランプ（+Infinity / NaN）回帰を直接検知
            float centerZeroRadiiDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(float3.zero, float3.zero, float3.zero);
            Assert.IsTrue(math.isfinite(centerZeroRadiiDist), $"Zero-radii center SDF distance must be finite: d={centerZeroRadiiDist}");
            Assert.AreEqual(-expectedMinHeadRadiusMeters, centerZeroRadiiDist, 1.0e-5f, "Zero-radii center SDF distance must equal -0.03 m.");

            float3 exteriorProbe = new float3(0.05f, 0.0f, 0.0f);
            float exteriorZeroRadiiDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(exteriorProbe, float3.zero, float3.zero);
            float exteriorClampedRefDist = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(exteriorProbe, float3.zero, expectedClampedRadii);
            Assert.IsTrue(math.isfinite(exteriorZeroRadiiDist), $"Zero-radii exterior SDF distance must be finite: d={exteriorZeroRadiiDist}");
            Assert.AreEqual(0.05f - expectedMinHeadRadiusMeters, exteriorZeroRadiiDist, 1.0e-5f, "Zero-radii exterior SDF distance must match 0.03 m clamped sphere distance.");
            Assert.AreEqual(exteriorClampedRefDist, exteriorZeroRadiiDist, 1.0e-6f, "Zero-radii exterior SDF distance must match explicit 0.03 m clamped radii evaluation.");
        }

        [Test]
        public void HairTieGeometry_ScalesMonotonicallyWithVolumeAndGeneratesValidTorusMesh()
        {
            float rLow = HairTieGeometry.ComputeInnerRadiusMeters(2000);
            float rMid = HairTieGeometry.ComputeInnerRadiusMeters(8000);
            float rHigh = HairTieGeometry.ComputeInnerRadiusMeters(12000);

            Assert.Less(rLow, rMid, "Hair tie inner radius must expand from 2,000 to 8,000 strands.");
            Assert.Less(rMid, rHigh, "Hair tie inner radius must expand from 8,000 to 12,000 strands.");

            // 収束束半径が常にヘアゴム内径より小さく、毛束がゴムからはみ出さないこと
            Assert.Less(HairTieGeometry.ComputeBundleDiskRadiusMeters(2000), rLow);
            Assert.Less(HairTieGeometry.ComputeBundleDiskRadiusMeters(8000), rMid);
            Assert.Less(HairTieGeometry.ComputeBundleDiskRadiusMeters(12000), rHigh);

            HairTieParams p = HairTieParams.Default;
            p.ActiveStrandCount = 10000;

            HairTieGeometry.GenerateTorusMeshData(
                p,
                out float3[] verts,
                out float3[] normals,
                out float2[] uvs,
                out int[] tris);

            int expectedVerts = (p.RadialSegments + 1) * (p.TubeSegments + 1);
            int expectedTris = p.RadialSegments * p.TubeSegments * 6;
            Assert.AreEqual(expectedVerts, verts.Length);
            Assert.AreEqual(expectedVerts, normals.Length);
            Assert.AreEqual(expectedVerts, uvs.Length);
            Assert.AreEqual(expectedTris, tris.Length);

            for (int i = 0; i < verts.Length; i++)
            {
                Assert.IsTrue(math.all(math.isfinite(verts[i])));
                Assert.AreEqual(1.0f, math.length(normals[i]), 1e-4f);
            }

            // 全三角形が有効インデックス範囲かつ非退化面積であること
            for (int t = 0; t < tris.Length; t += 3)
            {
                int i0 = tris[t];
                int i1 = tris[t + 1];
                int i2 = tris[t + 2];
                Assert.GreaterOrEqual(i0, 0);
                Assert.GreaterOrEqual(i1, 0);
                Assert.GreaterOrEqual(i2, 0);
                Assert.Less(i0, verts.Length);
                Assert.Less(i1, verts.Length);
                Assert.Less(i2, verts.Length);

                float area = 0.5f * math.length(math.cross(verts[i1] - verts[i0], verts[i2] - verts[i0]));
                Assert.Greater(area, 1e-10f, "Hair tie torus must not contain degenerate triangles.");
            }
        }

        [Test]
        public void HairTieGeometry_RippledTorusNormalsMatchDisplacedSurfaceTangents()
        {
            // M1: HairTieParams.Default 自体が位相エイリアシングを起こさず、頂点位置と解析法線が一致すること
            HairTieParams p = HairTieParams.Default;
            HairTieParams sanitized = p.Sanitized();
            Assert.GreaterOrEqual(sanitized.RadialSegments, sanitized.ScrunchieRippleCount * 3, "Default RadialSegments must sample ripples above Nyquist (>= 3 verts/wave).");

            HairTieGeometry.GenerateTorusMeshData(
                sanitized,
                out float3[] verts,
                out float3[] normals,
                out float2[] _,
                out int[] tris);

            double innerRadius = HairTieGeometry.ComputeInnerRadiusMeters(
                sanitized.ActiveStrandCount,
                sanitized.BaseInnerRadiusMeters,
                sanitized.ReferenceStrandCount);
            double tubeRadius = sanitized.TubeMinorRadiusMeters;
            double majorRadius = innerRadius + tubeRadius;
            double rippleAmp = sanitized.ScrunchieRippleAmplitudeMeters;
            int rippleCount = sanitized.ScrunchieRippleCount;
            double axialOffset = sanitized.AxialOffsetMeters;

            const double eps = 1.0e-6;
            const double twoPi = 2.0 * Math.PI;
            float maxTiltFromUnrippledDeg = 0.0f;
            float minMeasuredTubeR = float.PositiveInfinity;
            float maxMeasuredTubeR = float.NegativeInfinity;
            int vIdx = 0;

            for (int i = 0; i <= sanitized.RadialSegments; i++)
            {
                double phi = ((double)i / sanitized.RadialSegments) * twoPi;
                double cosPhi = math.cos(phi);
                double sinPhi = math.sin(phi);
                float3 ringCenter = new float3((float)(cosPhi * majorRadius), (float)(sinPhi * majorRadius), (float)axialOffset);

                for (int j = 0; j <= sanitized.TubeSegments; j++)
                {
                    double theta = ((double)j / sanitized.TubeSegments) * twoPi;
                    double3 pPhiPlus = EvaluateDisplacedTorusPoint(phi + eps, theta, majorRadius, tubeRadius, rippleAmp, rippleCount, axialOffset);
                    double3 pPhiMinus = EvaluateDisplacedTorusPoint(phi - eps, theta, majorRadius, tubeRadius, rippleAmp, rippleCount, axialOffset);
                    double3 pThetaPlus = EvaluateDisplacedTorusPoint(phi, theta + eps, majorRadius, tubeRadius, rippleAmp, rippleCount, axialOffset);
                    double3 pThetaMinus = EvaluateDisplacedTorusPoint(phi, theta - eps, majorRadius, tubeRadius, rippleAmp, rippleCount, axialOffset);

                    double3 tPhi = math.normalize(pPhiPlus - pPhiMinus);
                    double3 tTheta = math.normalize(pThetaPlus - pThetaMinus);
                    double3 refNormalD = math.normalize(math.cross(tPhi, tTheta));
                    float3 refNormal = new float3((float)refNormalD.x, (float)refNormalD.y, (float)refNormalD.z);

                    float measuredTubeR = math.distance(verts[vIdx], ringCenter);
                    minMeasuredTubeR = math.min(minMeasuredTubeR, measuredTubeR);
                    maxMeasuredTubeR = math.max(maxMeasuredTubeR, measuredTubeR);

                    float3 actualNormal = normals[vIdx];
                    Assert.IsTrue(math.all(math.isfinite(actualNormal)));
                    Assert.AreEqual(1.0f, math.length(actualNormal), 1e-4f);
                    Assert.Greater(
                        math.dot(actualNormal, refNormal),
                        0.9999f,
                        $"Rippled torus normal diverged from displaced surface normal at (i={i}, j={j}).");

                    double3 actualNormalD = new double3(actualNormal.x, actualNormal.y, actualNormal.z);
                    Assert.Less(math.abs(math.dot(actualNormalD, tPhi)), 1e-3, $"Normal not orthogonal to P_phi at (i={i}, j={j}).");
                    Assert.Less(math.abs(math.dot(actualNormalD, tTheta)), 1e-3, $"Normal not orthogonal to P_theta at (i={i}, j={j}).");

                    float3 unrippledNormal = math.normalize(new float3(
                        (float)(cosPhi * math.cos(theta)),
                        (float)(sinPhi * math.cos(theta)),
                        (float)math.sin(theta)));
                    float tiltDeg = math.degrees(math.acos(math.clamp(math.dot(actualNormal, unrippledNormal), -1.0f, 1.0f)));
                    maxTiltFromUnrippledDeg = math.max(maxTiltFromUnrippledDeg, tiltDeg);

                    vIdx++;
                }
            }

            // M1 回帰: デフォルト設定で頂点位置自体にリップル変位が現れていること（位相エイリアシングで 0 にならない）
            float peakToPeakTubeR = maxMeasuredTubeR - minMeasuredTubeR;
            Assert.Greater(
                peakToPeakTubeR,
                (float)(rippleAmp * 1.5),
                $"Default HairTieParams vertex positions must exhibit visible ripple displacement (peak-to-peak={peakToPeakTubeR:F6} m, amp={rippleAmp:F6} m).");

            // M1 回帰: Sanitized() が低分割＋高波数のエイリアシング入力を RadialSegments / 3 以下へ制約すること
            HairTieParams aliasedInput = HairTieParams.Default;
            aliasedInput.RadialSegments = 12;
            aliasedInput.ScrunchieRippleCount = 12;
            HairTieParams sanitizedAliased = aliasedInput.Sanitized();
            Assert.LessOrEqual(sanitizedAliased.ScrunchieRippleCount, sanitizedAliased.RadialSegments / 3);

            // デフォルト振幅でもリップル斜面で法線が明確に傾いていることを確認（未変位法線のままの回帰を防止）
            Assert.Greater(maxTiltFromUnrippledDeg, 15.0f, "Rippled torus normals must reflect ripple slope rather than unrippled torus normals.");

            // 全三角形の幾何法線と頂点法線が同一の外向き符号であること
            for (int t = 0; t < tris.Length; t += 3)
            {
                int i0 = tris[t];
                int i1 = tris[t + 1];
                int i2 = tris[t + 2];
                float3 faceNormal = math.normalize(math.cross(verts[i1] - verts[i0], verts[i2] - verts[i0]));
                float3 avgVertexNormal = math.normalize(normals[i0] + normals[i1] + normals[i2]);
                Assert.Greater(math.dot(faceNormal, avgVertexNormal), 0.5f, "Torus triangle winding must agree with outward vertex normals.");
            }

            // リップル振幅ゼロ時は未変位トーラス法線と一致すること
            HairTieParams flatParams = sanitized;
            flatParams.ScrunchieRippleAmplitudeMeters = 0.0f;
            HairTieGeometry.GenerateTorusMeshData(
                flatParams,
                out float3[] _,
                out float3[] flatNormals,
                out float2[] _,
                out int[] _);

            int flatIdx = 0;
            for (int i = 0; i <= flatParams.RadialSegments; i++)
            {
                float phi = ((float)i / flatParams.RadialSegments) * (2.0f * math.PI);
                float3 radialDir = new float3(math.cos(phi), math.sin(phi), 0.0f);
                for (int j = 0; j <= flatParams.TubeSegments; j++)
                {
                    float theta = ((float)j / flatParams.TubeSegments) * (2.0f * math.PI);
                    float3 expected = math.normalize(radialDir * math.cos(theta) + new float3(0.0f, 0.0f, math.sin(theta)));
                    Assert.Greater(math.dot(flatNormals[flatIdx], expected), 0.99999f);
                    flatIdx++;
                }
            }
        }

        [Test]
        public void HairTieGeometry_EffectiveInnerRadiusExceedsBundleDiskRadiusEvenAtMaxRipple()
        {
            int[] strandCounts = { 500, 2000, 8000, 12000, 24000 };
            (float baseInner, float tubeMinor, float requestedAmp)[] cases =
            {
                (0.0135f, 0.0055f, 0.002475f), // 従来 0.45 * tubeMinor で実効内径がバンドル半径を下回っていた境界ケース
                (0.0060f, 0.0180f, 0.010000f), // 最小内径＋最大チューブ半径の極端なケース
                (0.0400f, 0.0015f, 0.005000f), // 最大内径＋最小チューブ半径ケース
            };

            for (int c = 0; c < cases.Length; c++)
            {
                for (int s = 0; s < strandCounts.Length; s++)
                {
                    HairTieParams p = HairTieParams.Default;
                    p.ActiveStrandCount = strandCounts[s];
                    p.BaseInnerRadiusMeters = cases[c].baseInner;
                    p.TubeMinorRadiusMeters = cases[c].tubeMinor;
                    p.ScrunchieRippleAmplitudeMeters = cases[c].requestedAmp;
                    p.ScrunchieRippleCount = 12;
                    p.RadialSegments = 48;
                    p.TubeSegments = 16;

                    HairTieParams sanitized = p.Sanitized();
                    HairTieGeometry.GenerateTorusMeshData(
                        sanitized,
                        out float3[] verts,
                        out float3[] normals,
                        out float2[] _,
                        out int[] _);

                    float bundleDiskRadius = HairTieGeometry.ComputeBundleDiskRadiusMeters(
                        sanitized.ActiveStrandCount,
                        sanitized.BaseInnerRadiusMeters,
                        sanitized.ReferenceStrandCount);

                    float minVertexRadialDist = float.PositiveInfinity;
                    for (int i = 0; i < verts.Length; i++)
                    {
                        float rXY = math.length(verts[i].xy);
                        minVertexRadialDist = math.min(minVertexRadialDist, rXY);
                        Assert.IsTrue(math.all(math.isfinite(normals[i])));
                        Assert.AreEqual(1.0f, math.length(normals[i]), 1e-4f);
                    }

                    Assert.Greater(
                        minVertexRadialDist,
                        bundleDiskRadius,
                        $"Effective inner radius ({minVertexRadialDist:F5} m) must strictly exceed bundle disk radius ({bundleDiskRadius:F5} m) for case={c}, strands={strandCounts[s]}.");
                }
            }
        }

        [Test]
        public void HairTieGeometry_FillTorusMeshData_MatchesGenerateAndSupportsInPlaceVolumeUpdates()
        {
            HairTieParams p = HairTieParams.Default;
            p.ActiveStrandCount = 8000;

            HairTieGeometry.GenerateTorusMeshData(
                p,
                out float3[] genVerts,
                out float3[] genNormals,
                out float2[] genUvs,
                out int[] genTris);

            HairTieGeometry.GetTorusMeshCounts(p, out int vertCount, out int triIndexCount);
            Assert.AreEqual(genVerts.Length, vertCount);
            Assert.AreEqual(genTris.Length, triIndexCount);

            float3[] reuseVerts = new float3[vertCount];
            float3[] reuseNormals = new float3[vertCount];
            float2[] reuseUvs = new float2[vertCount];
            int[] reuseTris = new int[triIndexCount];

            HairTieGeometry.FillTorusMeshData(p, reuseVerts, reuseNormals, reuseUvs, reuseTris);

            for (int i = 0; i < vertCount; i++)
            {
                Assert.AreEqual(genVerts[i], reuseVerts[i]);
                Assert.AreEqual(genNormals[i], reuseNormals[i]);
                Assert.AreEqual(genUvs[i], reuseUvs[i]);
            }

            for (int t = 0; t < triIndexCount; t++)
            {
                Assert.AreEqual(genTris[t], reuseTris[t]);
            }

            // 同一配列を使い回して毛量変更（uvs/triangles 省略）を実行しても内径が単調増加すること
            int[] volumeSweep = { 2000, 6000, 8000, 12000 };
            float prevMinRadius = 0.0f;
            for (int k = 0; k < volumeSweep.Length; k++)
            {
                p.ActiveStrandCount = volumeSweep[k];
                HairTieGeometry.FillTorusMeshData(p, reuseVerts, reuseNormals);

                float minRadius = float.PositiveInfinity;
                for (int i = 0; i < vertCount; i++)
                {
                    Assert.IsTrue(math.all(math.isfinite(reuseVerts[i])));
                    Assert.AreEqual(1.0f, math.length(reuseNormals[i]), 1e-4f);
                    minRadius = math.min(minRadius, math.length(reuseVerts[i].xy));
                }

                Assert.Greater(minRadius, prevMinRadius, $"In-place torus min inner radius should increase at strands={volumeSweep[k]}.");
                prevMinRadius = minRadius;
            }

            // Issue #41 回帰: ウォームアップ済み配列への毛量スイープ更新が完全 Zero-GC であることを実測検証
            // （計測区間内には Assert・文字列補間を一切置かない）
            // 注意: GC.GetAllocatedBytesForCurrentThread() が未対応または常に 0 を返すプラットフォーム／ランタイムでは、
            // 本アサートはマネージド割当を検知できず空振り（常時 PASS）となり得る。
            // Unity Editor / 対応 .NET 環境での回帰ガードとして扱い、0 を返す環境では Unity Profiler（GC.Alloc）で補完検証すること。
            long allocBefore = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 0; k < volumeSweep.Length; k++)
            {
                p.ActiveStrandCount = volumeSweep[k];
                HairTieGeometry.FillTorusMeshData(p, reuseVerts, reuseNormals);
            }

            long allocAfter = GC.GetAllocatedBytesForCurrentThread();
            Assert.AreEqual(
                0L,
                allocAfter - allocBefore,
                "FillTorusMeshData in-place volume updates must allocate 0 managed bytes.");

            // 配列長不足時は ArgumentException で契約違反を検知すること
            Assert.Throws<ArgumentException>(() =>
                HairTieGeometry.FillTorusMeshData(p, new float3[vertCount - 1], reuseNormals));
            Assert.Throws<ArgumentException>(() =>
                HairTieGeometry.FillTorusMeshData(p, reuseVerts, new float3[vertCount - 1]));
            Assert.Throws<ArgumentException>(() =>
                HairTieGeometry.FillTorusMeshData(p, reuseVerts, reuseNormals, new float2[vertCount - 1]));
            Assert.Throws<ArgumentException>(() =>
                HairTieGeometry.FillTorusMeshData(p, reuseVerts, reuseNormals, reuseUvs, new int[triIndexCount - 1]));
        }

        private static double3 EvaluateDisplacedTorusPoint(
            double phi,
            double theta,
            double majorRadius,
            double tubeRadius,
            double rippleAmp,
            int rippleCount,
            double axialOffset)
        {
            double cosPhi = math.cos(phi);
            double sinPhi = math.sin(phi);
            double cosTheta = math.cos(theta);
            double sinTheta = math.sin(theta);

            double ripple = rippleCount > 0 ? rippleAmp * math.sin(phi * rippleCount) : 0.0;
            double localTubeR = tubeRadius + ripple;
            double ringR = majorRadius + localTubeR * cosTheta;

            return new double3(
                ringR * cosPhi,
                ringR * sinPhi,
                axialOffset + localTubeR * sinTheta);
        }
    }
}
