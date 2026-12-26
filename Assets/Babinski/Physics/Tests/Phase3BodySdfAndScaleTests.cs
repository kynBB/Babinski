using System;
using Babinski.Physics.Character;
using Babinski.Physics.Collision;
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
    /// Issue #12（HS2 素体接続・SI 単位系ガード・Smooth-Min SDF ボディフィッティング・頭皮抽出）の自動検証スイート。
    /// すべてのテストは完全合成フィクスチャのみを使用し、HS2 実アセットへ一切依存しない。
    /// </summary>
    public sealed class Phase3BodySdfAndScaleTests
    {
        [Test]
        public void SiUnitScaleGuard_AcceptsValidSiHumanAndRejectsCmMmAndBadPonytailLengths()
        {
            // 1. 正常な SI 素体（身長 1.62 m、頭〜肩 0.21 m、肩幅 0.34 m、毛長 0.40 m）
            CharacterScaleMetrics valid = CharacterScaleMetrics.DefaultHs2Reference;
            SiUnitValidationReport validReport = SiUnitScaleGuard.Validate(valid);
            Assert.IsTrue(validReport.IsValid, validReport.SummaryMessage);
            Assert.AreEqual(SiScaleErrorKind.None, validReport.ErrorKind);
            Assert.AreEqual(1.0f, validReport.SuggestedScaleFactor, 1e-5f);

            // 2. cm スケール事故（身長 162 m = 100 倍）を即エラー検知し補正係数 0.01 を提示
            CharacterScaleMetrics cmMistake = new CharacterScaleMetrics
            {
                HeightMeters = 162.0f,
                HeadToShoulderMeters = 21.0f,
                ShoulderWidthMeters = 34.0f,
                HeadHeightMeters = 21.0f,
                PonytailLengthMeters = 0.40f
            };
            SiUnitValidationReport cmReport = SiUnitScaleGuard.Validate(cmMistake);
            Assert.IsFalse(cmReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.CentimeterScaleDetected, cmReport.ErrorKind);
            Assert.AreEqual(0.01f, cmReport.SuggestedScaleFactor, 1e-5f);
            Assert.Throws<InvalidOperationException>(() => SiUnitScaleGuard.ValidateOrThrow(cmMistake));

            // 3. mm スケール事故（身長 1620 m = 1000 倍）を即エラー検知し補正係数 0.001 を提示
            CharacterScaleMetrics mmMistake = new CharacterScaleMetrics
            {
                HeightMeters = 1620.0f,
                HeadToShoulderMeters = 210.0f,
                ShoulderWidthMeters = 340.0f,
                HeadHeightMeters = 210.0f,
                PonytailLengthMeters = 0.40f
            };
            SiUnitValidationReport mmReport = SiUnitScaleGuard.Validate(mmMistake);
            Assert.IsFalse(mmReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.MillimeterScaleDetected, mmReport.ErrorKind);
            Assert.AreEqual(0.001f, mmReport.SuggestedScaleFactor, 1e-6f);

            // 4. 二重縮小事故（身長 0.0162 m = 0.01 倍）
            CharacterScaleMetrics tinyMistake = new CharacterScaleMetrics
            {
                HeightMeters = 0.0162f,
                HeadToShoulderMeters = 0.0021f,
                ShoulderWidthMeters = 0.0034f,
                HeadHeightMeters = 0.0021f,
                PonytailLengthMeters = 0.40f
            };
            SiUnitValidationReport tinyReport = SiUnitScaleGuard.Validate(tinyMistake);
            Assert.IsFalse(tinyReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.TooSmall, tinyReport.ErrorKind);
            Assert.AreEqual(100.0f, tinyReport.SuggestedScaleFactor, 1e-3f);

            // 5. 結び目〜毛先長レンジ外（インポート基準 0.25 - 0.55 m 外）を検知
            CharacterScaleMetrics shortTail = valid;
            shortTail.PonytailLengthMeters = 0.18f;
            SiUnitValidationReport shortReport = SiUnitScaleGuard.Validate(shortTail);
            Assert.IsFalse(shortReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidPonytailLength, shortReport.ErrorKind);

            CharacterScaleMetrics longTail = valid;
            longTail.PonytailLengthMeters = 0.70f;
            SiUnitValidationReport longReport = SiUnitScaleGuard.Validate(longTail);
            Assert.IsFalse(longReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.InvalidPonytailLength, longReport.ErrorKind);

            // 6. NaN / Infinity の即時拒否
            CharacterScaleMetrics nanMetrics = valid;
            nanMetrics.HeightMeters = float.NaN;
            SiUnitValidationReport nanReport = SiUnitScaleGuard.Validate(nanMetrics);
            Assert.IsFalse(nanReport.IsValid);
            Assert.AreEqual(SiScaleErrorKind.NonFinite, nanReport.ErrorKind);
        }

        [Test]
        public void BodySdfBoneRigBuilder_Builds8To10PrimitivesWithSmoothSeamsAndBoneMotionTracking()
        {
            HumanoidBonePoseSnapshot pose0 = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                float3.zero,
                quaternion.identity,
                uniformScale: 1.0f);

            // SI 計測メトリクスも合成 Humanoid 素体で PASS することを確認
            CharacterScaleMetrics measured = BodySdfBoneRigBuilder.MeasureCharacterScaleMetrics(
                pose0,
                measuredBoundsHeightMeters: 1.62f,
                measuredHeadHeightMeters: 0.21f,
                ponytailLengthMeters: 0.40f);
            SiUnitValidationReport scaleReport = SiUnitScaleGuard.Validate(measured);
            Assert.IsTrue(scaleReport.IsValid, scaleReport.SummaryMessage);

            // 8 プリミティブ構成（上背部・骨盤なし）
            BodySdfFitProfile fit8 = BodySdfBoneRigBuilder.AutoFitProfileFromPose(pose0, 0.030f, includeUpperBack: false, includePelvis: false);
            BodySdfRigPair rig8 = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose0, fit8);
            Assert.AreEqual(8, rig8.PrimitiveCount);

            // 10 プリミティブ構成（上背部肩甲骨＋骨盤あり）
            BodySdfFitProfile fit10 = BodySdfBoneRigBuilder.AutoFitProfileFromPose(pose0, 0.030f, includeUpperBack: true, includePelvis: true);
            BodySdfRigPair rig10 = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose0, fit10);
            Assert.AreEqual(10, rig10.PrimitiveCount);

            // 首〜右鎖骨肩の継ぎ目で Polynomial Smooth-Min が sharp min より滑らかに橋渡しすることを確認
            float3 neckShoulderCrease = math.lerp(pose0.NeckPosition, pose0.RightUpperArmPosition, 0.45f) + new float3(0.0f, 0.04f, -0.02f);
            SdfSample smoothSample = BodySdfEvaluator.Evaluate(rig10, 0.0f, 1.0f, neckShoulderCrease);

            float sharpMin = float.PositiveInfinity;
            for (int i = 0; i < rig10.PrimitiveCount; i++)
            {
                BodySdfPrimitivePair prim = rig10.GetPrimitive(i);
                sharpMin = math.min(sharpMin, BodySdfEvaluator.EvaluatePrimitiveDistance(prim.Type, prim.Curr, neckShoulderCrease));
            }

            Assert.Less(smoothSample.Distance, sharpMin, "Smooth-Min must bridge the bone-bound neck/clavicle seam.");
            Assert.AreEqual(1.0f, math.length(smoothSample.Normal), 1e-4f);
            Assert.IsTrue(math.all(math.isfinite(smoothSample.Normal)));

            // 素体が +X 方向へ 0.04 m 並進＋頭が 20° 回転したとき、BodyDisplacement が正しく追従することを確認
            HumanoidBonePoseSnapshot pose1 = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(
                new float3(0.04f, 0.0f, 0.0f),
                quaternion.identity,
                uniformScale: 1.0f,
                headDelta: quaternion.RotateY(math.radians(20.0f)));

            BodySdfRigPair movingRig = BodySdfBoneRigBuilder.BuildRigPair(pose0, pose1, fit10);
            float3 shoulderSurfaceSample = pose1.RightUpperArmPosition + new float3(0.0f, 0.06f, 0.0f);
            SdfSample movingSample = BodySdfEvaluator.Evaluate(movingRig, 0.0f, 1.0f, shoulderSurfaceSample);
            Assert.Greater(movingSample.BodyDisplacement.x, 0.025f, "Bone-bound SDF must report body surface displacement for relative Coulomb friction.");

            // TieFrame がハイポニー(+50°)とローポニー(-25°)で頭部楕円球表面 + マージンへ一致することを確認
            TieFrame highTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, 50.0f);
            TieFrame lowTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, -25.0f);
            Assert.Greater(highTie.Position.y, lowTie.Position.y + 0.08f);
            Assert.AreEqual(1.0f, math.length(highTie.ForwardAxis), 1e-4f);
            Assert.Less(highTie.ForwardAxis.z, -0.3f, "Tie normal should point posteriorly (-Z).");

            // 10 プリミティブ SDF 上で 16 本ガイドロッドが安定・貫通ゼロで静定することを確認
            HairProfile hairProfile = HairProfile.Default;
            SolverConfig solverConfig = SolverConfig.Default;
            TieFrame midTie = BodySdfBoneRigBuilder.ComputeHeadTieFrame(pose0, fit10, 22.0f);
            using var solver = new PonytailSolver(hairProfile, solverConfig, midTie, Allocator.Temp);
            TieFramePair stationaryTie = TieFramePair.Stationary(midTie);

            for (int f = 0; f < 25; f++)
            {
                solver.StepFrame(1.0f / 60.0f, stationaryTie, rig10, WindField.Calm, Stage2Input.Empty);
            }

            Assert.IsTrue(PhysicsKpiMetrics.AreAllValuesFinite(solver.State));
            Assert.Less(PhysicsKpiMetrics.ComputeMaxRelativeLengthError(solver.State, hairProfile.LengthMeters), 0.005f);

            float worstPen = 0.0f;
            for (int r = 0; r < solver.State.RodCount; r++)
            {
                for (int i = 1; i < solver.State.NodesPerRod; i++)
                {
                    int idx = solver.State.GetNodeIndex(r, i);
                    float d = BodySdfEvaluator.EvaluateDistance(rig10, 1.0f, solver.State.Positions[idx]);
                    worstPen = math.max(worstPen, solver.State.CollisionRadii[idx] - d);
                }
            }

            Assert.LessOrEqual(worstPen, 1.5e-3f, $"Bone-bound 10-primitive SDF penetration was {worstPen:F5} m.");
        }

        [Test]
        public void ScalpMeshSampler_ExtractsDeterministicSamplesForVertexMaskUvAndGeometricCap()
        {
            BodySdfFitProfile fit = BodySdfFitProfile.DefaultHs2;
            CreateSyntheticUvSphereMesh(
                fit.HeadLocalCenter,
                fit.HeadRadii,
                latSegments: 14,
                lonSegments: 20,
                out float3[] verts,
                out float3[] normals,
                out float2[] uvs,
                out float4[] colors,
                out int[] tris);

            // 1. 頂点カラーマスク抽出（上半分 R=1.0、下半分 R=0.0）
            ScalpExtractionConfig colorCfg = ScalpExtractionConfig.Default;
            colorCfg.MaskMode = ScalpMaskMode.VertexColorChannel;
            colorCfg.VertexColorChannel = 0;
            colorCfg.MaskThreshold = 0.5f;
            colorCfg.TargetSampleCount = 48;

            ScalpSamplePoint[] colorSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, colorCfg);
            Assert.AreEqual(48, colorSamples.Length);
            for (int i = 0; i < colorSamples.Length; i++)
            {
                Assert.IsTrue(math.all(math.isfinite(colorSamples[i].LocalPosition)));
                Assert.AreEqual(1.0f, math.length(colorSamples[i].LocalNormal), 1e-4f);
                Assert.GreaterOrEqual(colorSamples[i].LocalPosition.y, fit.HeadLocalCenter.y - 0.02f);
            }

            // 2. UV 矩形マスク抽出（v in [0.55, 1.0]）
            ScalpExtractionConfig uvCfg = ScalpExtractionConfig.Default;
            uvCfg.MaskMode = ScalpMaskMode.UvRect;
            uvCfg.UvMin = new float2(0.0f, 0.55f);
            uvCfg.UvMax = new float2(1.0f, 1.0f);
            uvCfg.TargetSampleCount = 40;

            ScalpSamplePoint[] uvSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, uvCfg);
            Assert.AreEqual(40, uvSamples.Length);

            // 3. 幾何ヘッドキャップ抽出（未マスク頭部メッシュのフォールバック）
            ScalpExtractionConfig capCfg = ScalpExtractionConfig.Default;
            capCfg.MaskMode = ScalpMaskMode.GeometricHeadCap;
            capCfg.TargetSampleCount = 64;

            ScalpSamplePoint[] capSamples = ScalpMeshSampler.ExtractSamples(verts, normals, uvs, colors, tris, capCfg);
            Assert.AreEqual(64, capSamples.Length);

            // 4. 解析フォールバックサンプラが全領域（生え際・頭頂・側頭・後頭）をカバーすることを確認
            ScalpSamplePoint[] synthetic = ScalpMeshSampler.GenerateSyntheticHeadCapSamples(fit.HeadLocalCenter, fit.HeadRadii, 64);
            Assert.AreEqual(64, synthetic.Length);

            bool hasHairline = false;
            bool hasCrown = false;
            bool hasLeft = false;
            bool hasRight = false;
            bool hasOcciput = false;

            for (int i = 0; i < synthetic.Length; i++)
            {
                switch (synthetic[i].Region)
                {
                    case ScalpRegion.Hairline: hasHairline = true; break;
                    case ScalpRegion.Crown: hasCrown = true; break;
                    case ScalpRegion.SideLeft: hasLeft = true; break;
                    case ScalpRegion.SideRight: hasRight = true; break;
                    case ScalpRegion.Occiput: hasOcciput = true; break;
                }
            }

            Assert.IsTrue(hasHairline, "Synthetic scalp samples should cover hairline.");
            Assert.IsTrue(hasCrown, "Synthetic scalp samples should cover crown.");
            Assert.IsTrue(hasLeft && hasRight, "Synthetic scalp samples should cover both left and right sides.");
            Assert.IsTrue(hasOcciput, "Synthetic scalp samples should cover occiput.");
        }

        private static void CreateSyntheticUvSphereMesh(
            float3 center,
            float3 radii,
            int latSegments,
            int lonSegments,
            out float3[] vertices,
            out float3[] normals,
            out float2[] uvs,
            out float4[] colors,
            out int[] triangles)
        {
            int vertCount = (latSegments + 1) * (lonSegments + 1);
            vertices = new float3[vertCount];
            normals = new float3[vertCount];
            uvs = new float2[vertCount];
            colors = new float4[vertCount];

            int idx = 0;
            for (int lat = 0; lat <= latSegments; lat++)
            {
                float v = (float)lat / latSegments; // 0 = south pole, 1 = north pole
                float phi = (v - 0.5f) * math.PI;
                float cosPhi = math.cos(phi);
                float sinPhi = math.sin(phi);

                for (int lon = 0; lon <= lonSegments; lon++)
                {
                    float u = (float)lon / lonSegments;
                    float theta = u * 2.0f * math.PI;
                    float3 dir = new float3(math.sin(theta) * cosPhi, sinPhi, math.cos(theta) * cosPhi);

                    vertices[idx] = center + dir * radii;
                    normals[idx] = math.normalizesafe(dir / radii, dir);
                    uvs[idx] = new float2(u, v);
                    colors[idx] = new float4(sinPhi >= 0.0f ? 1.0f : 0.0f, 0.0f, 0.0f, 1.0f);
                    idx++;
                }
            }

            triangles = new int[latSegments * lonSegments * 6];
            int t = 0;
            int stride = lonSegments + 1;
            for (int lat = 0; lat < latSegments; lat++)
            {
                for (int lon = 0; lon < lonSegments; lon++)
                {
                    int i0 = lat * stride + lon;
                    int i1 = i0 + 1;
                    int i2 = i0 + stride;
                    int i3 = i2 + 1;

                    triangles[t++] = i0;
                    triangles[t++] = i2;
                    triangles[t++] = i1;

                    triangles[t++] = i1;
                    triangles[t++] = i2;
                    triangles[t++] = i3;
                }
            }
        }
    }
}
