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
    /// - 毛量スライダー連動の可変トーラスヘアゴム（単調増大内径・非退化メッシュ・単位法線）
    /// </summary>
    public sealed class Phase3BaseHairAndHairTieTests
    {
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

                    // 1. 全節点が有限値・単位クォータニオン・頭部楕円球 SDF 非貫通であること
                    for (int k = 0; k < nodesPerCurve; k++)
                    {
                        BaseHairGuideNode node = outputNodes[baseIdx + k];
                        Assert.IsTrue(math.all(math.isfinite(node.LocalPosition)), $"Non-finite position at elev={elevDeg}, curve={c}, node={k}");
                        Assert.IsTrue(math.all(math.isfinite(node.LocalRotation.value)), $"Non-finite rotation at elev={elevDeg}, curve={c}, node={k}");
                        Assert.AreEqual(1.0f, math.length(node.LocalRotation.value), 1e-4f);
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

                    // 2. 終端節点が TieFrame の結び目開口（TieBundleDiskRadiusMeters + 許容 2mm）内へ収束していること
                    float3 endPos = outputNodes[baseIdx + nodesPerCurve - 1].LocalPosition;
                    float distToTie = math.distance(endPos, headLocalTie.Position);
                    Assert.LessOrEqual(
                        distToTie,
                        cfg.TieBundleDiskRadiusMeters + 0.002f,
                        $"Base hair end missed tie opening at elev={elevDeg}, curve={c}: dist={distToTie:F4} m");

                    // 3. 終端接線フレーム +Z 軸が TieFrame.ForwardAxis と正方向へ滑らかに整列していること
                    float3 endForward = math.mul(outputNodes[baseIdx + nodesPerCurve - 1].LocalRotation, new float3(0.0f, 0.0f, 1.0f));
                    Assert.Greater(
                        math.dot(endForward, headLocalTie.ForwardAxis),
                        0.95f,
                        $"End frame tangent should align with TieFrame normal at elev={elevDeg}, curve={c}.");
                }
            }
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
                Assert.Less(i0, verts.Length);
                Assert.Less(i1, verts.Length);
                Assert.Less(i2, verts.Length);

                float area = 0.5f * math.length(math.cross(verts[i1] - verts[i0], verts[i2] - verts[i0]));
                Assert.Greater(area, 1e-10f, "Hair tie torus must not contain degenerate triangles.");
            }
        }
    }
}
