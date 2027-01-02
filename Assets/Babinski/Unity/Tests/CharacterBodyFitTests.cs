using System;
using System.Collections.Generic;
using System.Reflection;
using Babinski.Physics.Character;
using Babinski.Unity.Character;
using Babinski.Unity.Editor;
using NUnit.Framework;
using Unity.Mathematics;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// 汎用メッシュ準拠 Body SDF フィッティング・頭皮実メッシュ抽出（均一スケール非依存）・
    /// 素体フィット検証ドライバ引数パースの EditMode 単体テストスイート。
    /// </summary>
    public sealed class CharacterBodyFitTests
    {
        [Test]
        public void Hs2CharacterRigBinding_TryAutoFitUpperBodySdfFromBodyMeshes_AdaptsToScaledMeshAndReducesProtrusion()
        {
            const float uniformScale = 1.154f;
            GameObject root = new GameObject("ScaledFitRigRoot");
            List<UnityEngine.Object> createdAssets = new List<UnityEngine.Object>();
            try
            {
                root.transform.localScale = Vector3.one * uniformScale;

                Dictionary<string, Transform> bones = CreateSyntheticBoneHierarchy(root.transform, uniformScale);
                Hs2CharacterRigBinding rig = root.AddComponent<Hs2CharacterRigBinding>();
                InjectResolvedBones(rig, bones);

                // スケール済みワールド空間で、ボーン推定よりやや広い胴体・背中・肩・首・腕・骨盤メッシュを生成
                Mesh bodyMesh = BuildWideUpperBodyMeshInRootLocal();
                createdAssets.Add(bodyMesh);
                GameObject meshGo = new GameObject("Body");
                meshGo.transform.SetParent(root.transform, false);
                MeshFilter mf = meshGo.AddComponent<MeshFilter>();
                mf.sharedMesh = bodyMesh;
                MeshRenderer mr = meshGo.AddComponent<MeshRenderer>();
                SetPrivateField(rig, "_bodyRenderers", new Renderer[] { mr });

                Vector3 sentinelHeadCenter = new Vector3(0.0f, 0.132f, -0.004f);
                Vector3 sentinelHeadRadii = new Vector3(0.114f, 0.113f, 0.126f);
                rig.OverrideHeadEllipsoid(sentinelHeadCenter, sentinelHeadRadii);

                // 1. Before: 骨ベースのみ（AutoFitUpperBodyFromMesh = false）
                rig.AutoFitUpperBodyFromMesh = false;
                Assert.IsTrue(rig.AutoFitSdfFromCurrentPose());
                rig.OverrideHeadEllipsoid(sentinelHeadCenter, sentinelHeadRadii);
                BodySdfFitProfile boneProfile = rig.FitProfile;
                BodySdfMeshFitReport before = rig.MeasureBodySdfMeshFit();
                Assert.Greater(before.TotalUpperBodyVertices, 100);
                Assert.Greater(before.P95ProtrusionMeters, 0.015f, "Bone-only SDF should leave significant protrusion on the wider synthetic body.");
                Assert.GreaterOrEqual(before.Zones.Length, 5);

                // 2. After: メッシュ準拠（AutoFitUpperBodyFromMesh = true）
                rig.AutoFitUpperBodyFromMesh = true;
                Assert.IsTrue(rig.TryAutoFitUpperBodySdfFromBodyMeshes());
                BodySdfMeshFitReport after = rig.MeasureBodySdfMeshFit();

                Assert.Less(
                    after.P95ProtrusionMeters,
                    before.P95ProtrusionMeters,
                    $"Mesh-guided fit must reduce unconditional p95 protrusion (before={before.P95ProtrusionMeters:F4}, after={after.P95ProtrusionMeters:F4}).");
                Assert.Less(
                    after.ProtrudingRatio,
                    before.ProtrudingRatio,
                    $"Mesh-guided fit must lower protruding vertex ratio (before={before.ProtrudingRatio:P1}, after={after.ProtrudingRatio:P1}).");
                Assert.Greater(
                    rig.FitProfile.UpperTorsoRadii.x,
                    boneProfile.UpperTorsoRadii.x + 0.015f,
                    "Mesh-guided fit must widen UpperTorso X radius to follow the wider mesh.");
                Assert.Greater(
                    rig.FitProfile.PelvisRadii.x,
                    boneProfile.PelvisRadii.x + 0.005f,
                    "Mesh-guided fit must widen Pelvis X radius to follow the wider mesh.");
                Assert.Greater(
                    rig.FitProfile.UpperArmRadius,
                    boneProfile.UpperArmRadius + 0.005f,
                    "Mesh-guided fit must expand UpperArm radius to follow the wider mesh.");

                // 頭部楕円球パラメータは上書きされずに維持されること
                Assert.AreEqual(sentinelHeadCenter.y, rig.FitProfile.HeadLocalCenter.y, 1e-4f);
                Assert.AreEqual(sentinelHeadRadii.x, rig.FitProfile.HeadRadii.x, 1e-4f);

                // 全フィッティング対象パラメータが Sanitized() 範囲内かつ有限であること
                BodySdfFitProfile sanitized = rig.FitProfile.Sanitized();
                Assert.AreEqual(sanitized.NeckRadius, rig.FitProfile.NeckRadius, 1e-5f);
                Assert.AreEqual(sanitized.ClavicleInnerRadius, rig.FitProfile.ClavicleInnerRadius, 1e-5f);
                Assert.AreEqual(sanitized.ClavicleOuterRadius, rig.FitProfile.ClavicleOuterRadius, 1e-5f);
                Assert.AreEqual(sanitized.ClavicleVerticalOffset, rig.FitProfile.ClavicleVerticalOffset, 1e-5f);
                Assert.AreEqual(sanitized.ClavicleBackOffset, rig.FitProfile.ClavicleBackOffset, 1e-5f);
                Assert.AreEqual(sanitized.UpperTorsoLocalOffset, rig.FitProfile.UpperTorsoLocalOffset);
                Assert.AreEqual(sanitized.UpperTorsoRadii, rig.FitProfile.UpperTorsoRadii);
                Assert.AreEqual(sanitized.UpperBackLocalOffset, rig.FitProfile.UpperBackLocalOffset);
                Assert.AreEqual(sanitized.UpperBackRadii, rig.FitProfile.UpperBackRadii);
                Assert.AreEqual(sanitized.LowerTorsoRadius, rig.FitProfile.LowerTorsoRadius, 1e-5f);
                Assert.AreEqual(sanitized.UpperArmRadius, rig.FitProfile.UpperArmRadius, 1e-5f);
                Assert.AreEqual(sanitized.PelvisLocalOffset, rig.FitProfile.PelvisLocalOffset);
                Assert.AreEqual(sanitized.PelvisRadii, rig.FitProfile.PelvisRadii);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
                for (int i = 0; i < createdAssets.Count; i++) UnityEngine.Object.DestroyImmediate(createdAssets[i]);
            }
        }

        [Test]
        public void Hs2CharacterRigBinding_TryAutoFitUpperBodySdfFromBodyMeshes_GracefullyHandlesSparseOrEmptyMeshes()
        {
            GameObject root = new GameObject("SparseFitRigRoot");
            try
            {
                Dictionary<string, Transform> bones = CreateSyntheticBoneHierarchy(root.transform, 1.0f);
                Hs2CharacterRigBinding rig = root.AddComponent<Hs2CharacterRigBinding>();
                InjectResolvedBones(rig, bones);

                // 空レンダラ配列でも false を返し NaN/Inf を作らないこと
                rig.AutoFitUpperBodyFromMesh = true;
                SetPrivateField(rig, "_bodyRenderers", Array.Empty<Renderer>());
                Assert.IsFalse(rig.TryAutoFitUpperBodySdfFromBodyMeshes());
                BodySdfMeshFitReport emptyReport = rig.MeasureBodySdfMeshFit();
                Assert.AreEqual(0, emptyReport.TotalUpperBodyVertices);
                Assert.IsTrue(float.IsFinite(rig.FitProfile.NeckRadius));
                Assert.IsTrue(math.all(math.isfinite(rig.FitProfile.UpperTorsoRadii)));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void ScalpMeshExtractor_OnUniformlyScaledCharacter_ExtractsScaleFreeWorldMeterScalpSamples()
        {
            const float uniformScale = 1.154f;
            const float localRadius = 0.10f;
            const float expectedWorldRadius = localRadius * uniformScale;

            GameObject root = new GameObject("ScaledScalpRoot");
            GameObject headGo = new GameObject("Head");
            Mesh sphereMesh = null;
            try
            {
                root.transform.localScale = Vector3.one * uniformScale;
                headGo.transform.SetParent(root.transform, false);
                headGo.transform.localPosition = new Vector3(0.0f, 1.40f, 0.0f);

                // 頭ローカル中心 (0, 0.10, 0)、半径 0.10 のメッシュ（ルート 1.154x で実ワールド半径 0.1154m）
                sphereMesh = CreateUvSphereMesh(new Vector3(0.0f, 0.10f, 0.0f), localRadius, rings: 12, sectors: 20);
                GameObject meshGo = new GameObject("HeadMesh");
                meshGo.transform.SetParent(headGo.transform, false);
                MeshFilter mf = meshGo.AddComponent<MeshFilter>();
                mf.sharedMesh = sphereMesh;

                Hs2CharacterRigBinding rig = root.AddComponent<Hs2CharacterRigBinding>();
                rig.OverrideHeadEllipsoid(
                    new Vector3(0.0f, 0.10f * uniformScale, 0.0f),
                    new Vector3(expectedWorldRadius, expectedWorldRadius, expectedWorldRadius));

                ScalpMeshExtractor extractor = root.AddComponent<ScalpMeshExtractor>();
                SetPrivateField(extractor, "_rigBinding", rig);
                SetPrivateField(extractor, "_staticHeadMeshFilter", mf);
                SetPrivateField(extractor, "_headBoneOverride", headGo.transform);
                SetPrivateField(extractor, "_maskMode", ScalpMaskMode.GeometricHeadCap);
                SetPrivateField(extractor, "_targetSampleCount", 64);
                SetPrivateField(extractor, "_fallbackToSyntheticEllipsoid", false);

                ScalpSamplePoint[] samples = extractor.ExtractNow();
                Assert.IsFalse(extractor.IsUsingSyntheticFallback, "Real readable head mesh must be extracted without synthetic fallback.");
                Assert.AreEqual(64, samples.Length);

                float3 expectedCenter = new float3(0.0f, 0.10f * uniformScale, 0.0f);
                for (int i = 0; i < samples.Length; i++)
                {
                    float distFromCenter = math.distance(samples[i].LocalPosition, expectedCenter);
                    Assert.AreEqual(
                        expectedWorldRadius,
                        distFromCenter,
                        0.008f,
                        $"Sample {i} radius must match true world-meter radius ({expectedWorldRadius:F4} m), not unscaled or double-scaled.");
                    Assert.AreEqual(1.0f, math.length(samples[i].LocalNormal), 1e-3f);
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
                if (sphereMesh != null) UnityEngine.Object.DestroyImmediate(sphereMesh);
            }
        }

        [Test]
        public void ScalpMeshExtractor_TryFindBestScalpMeshSource_PrefersScalpSubmeshAndSkipsLegacyHair()
        {
            GameObject root = new GameObject("ScalpSourceSelectionRoot");
            Mesh legacyMesh = null;
            Mesh bodyMesh = null;
            Material skinMat = null;
            Material hairBackMat = null;
            try
            {
                // 1. 元髪（Hair001）は必ずスキップされること
                legacyMesh = CreateSimpleMultiSubmesh(2);
                skinMat = new Material(Shader.Find("Sprites/Default")) { name = "F00_Body_SKIN" };
                hairBackMat = new Material(Shader.Find("Sprites/Default")) { name = "F00_000_HairBack_00_HAIR" };

                GameObject legacyGo = new GameObject("Hair001");
                legacyGo.transform.SetParent(root.transform, false);
                SkinnedMeshRenderer legacySmr = legacyGo.AddComponent<SkinnedMeshRenderer>();
                legacySmr.sharedMesh = legacyMesh;
                legacySmr.sharedMaterials = new[] { hairBackMat, hairBackMat };

                // 2. 非髪 Body メッシュの submesh 1 が HairBack マテリアル → 最優先で選ばれること
                bodyMesh = CreateSimpleMultiSubmesh(2);
                GameObject bodyGo = new GameObject("Body");
                bodyGo.transform.SetParent(root.transform, false);
                SkinnedMeshRenderer bodySmr = bodyGo.AddComponent<SkinnedMeshRenderer>();
                bodySmr.sharedMesh = bodyMesh;
                bodySmr.sharedMaterials = new[] { skinMat, hairBackMat };

                bool found = ScalpMeshExtractor.TryFindBestScalpMeshSource(root, out SkinnedMeshRenderer chosen, out int submeshIdx);
                Assert.IsTrue(found);
                Assert.AreSame(bodySmr, chosen, "Must skip legacy hair renderer 'Hair001' and pick 'Body'.");
                Assert.AreEqual(1, submeshIdx, "Must pick the HairBack submesh index.");

                // 3. 'Scalp' マテリアル名でもサブメッシュが優先選択されること
                Material scalpMat = new Material(Shader.Find("Sprites/Default")) { name = "Character_Scalp_Mat" };
                try
                {
                    bodySmr.sharedMaterials = new[] { skinMat, scalpMat };
                    Assert.IsTrue(ScalpMeshExtractor.TryFindBestScalpMeshSource(root, out SkinnedMeshRenderer scalpChosen, out int scalpSubmesh));
                    Assert.AreSame(bodySmr, scalpChosen);
                    Assert.AreEqual(1, scalpSubmesh, "Must pick the Scalp submesh index.");
                }
                finally
                {
                    UnityEngine.Object.DestroyImmediate(scalpMat);
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
                if (legacyMesh != null) UnityEngine.Object.DestroyImmediate(legacyMesh);
                if (bodyMesh != null) UnityEngine.Object.DestroyImmediate(bodyMesh);
                if (skinMat != null) UnityEngine.Object.DestroyImmediate(skinMat);
                if (hairBackMat != null) UnityEngine.Object.DestroyImmediate(hairBackMat);
            }
        }

        [Test]
        public void BabinskiBodyFitVerifier_ParseCommandLineArgs_ParsesOptionsAndClampsInvalidValues()
        {
            BodyFitVerifyOptions opts = BabinskiBodyFitVerifier.ParseCommandLineArgs(new[]
            {
                "-batchmode",
                "-babinskiFitOutDir=C:/tmp/fit_out",
                "-babinskiScenePath", "Assets/LocalAssets/Custom.unity",
                "-babinskiWidth=9999",
                "-babinskiHeight=100",
                "-babinskiTimeoutSeconds=5"
            });

            Assert.AreEqual("C:/tmp/fit_out", opts.OutputDirectory);
            Assert.AreEqual("Assets/LocalAssets/Custom.unity", opts.SceneAssetPath);
            Assert.AreEqual(3840, opts.Width);
            Assert.AreEqual(240, opts.Height);
            Assert.AreEqual(30.0, opts.TimeoutSeconds, 1e-6);

            BodyFitVerifyOptions defaults = BabinskiBodyFitVerifier.ParseCommandLineArgs(new[] { "-babinskiWidth=bad", "-babinskiTimeoutSeconds=NaN" });
            Assert.AreEqual(1280, defaults.Width);
            Assert.AreEqual(720, defaults.Height);
            Assert.AreEqual(240.0, defaults.TimeoutSeconds, 1e-6);
        }

        [Test]
        public void SkinnedMeshRenderer_BakeMeshUseScaleTrue_WithLocalToWorldMatrix_ProducesExactWorldMeters()
        {
            const float uniformScale = 2.0f;
            const float localRadius = 0.10f;
            GameObject root = new GameObject("BakeScaleTestRoot");
            GameObject bone = new GameObject("RootBone");
            GameObject smrGo = new GameObject("SkinnedObj");
            Mesh mesh = null;
            Mesh bakedTrue = null;
            try
            {
                root.transform.localScale = Vector3.one * uniformScale;
                bone.transform.SetParent(root.transform, false);
                smrGo.transform.SetParent(root.transform, false);

                mesh = CreateUvSphereMesh(Vector3.zero, localRadius, rings: 6, sectors: 8);
                BoneWeight[] weights = new BoneWeight[mesh.vertexCount];
                for (int i = 0; i < weights.Length; i++) weights[i] = new BoneWeight { boneIndex0 = 0, weight0 = 1.0f };
                mesh.boneWeights = weights;
                mesh.bindposes = new[] { bone.transform.worldToLocalMatrix * smrGo.transform.localToWorldMatrix };

                SkinnedMeshRenderer smr = smrGo.AddComponent<SkinnedMeshRenderer>();
                smr.sharedMesh = mesh;
                smr.bones = new[] { bone.transform };
                smr.rootBone = bone.transform;

                bakedTrue = new Mesh();
                smr.BakeMesh(bakedTrue, true);
                Vector3[] vTrue = bakedTrue.vertices;
                float maxDist = 0.0f;
                for (int i = 0; i < vTrue.Length; i++)
                {
                    float d = smrGo.transform.localToWorldMatrix.MultiplyPoint3x4(vTrue[i]).magnitude;
                    if (d > maxDist) maxDist = d;
                }

                // 実ワールド半径は localRadius * uniformScale = 0.20m（二重スケール 0.40m にも未スケール 0.10m にもならない）
                Assert.AreEqual(localRadius * uniformScale, maxDist, 1e-3f,
                    "BakeMesh(mesh, true) + localToWorldMatrix must yield exact world-meter radius without double scaling.");
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(root);
                if (bakedTrue != null) UnityEngine.Object.DestroyImmediate(bakedTrue);
                if (mesh != null) UnityEngine.Object.DestroyImmediate(mesh);
            }
        }

        private static Dictionary<string, Transform> CreateSyntheticBoneHierarchy(Transform root, float uniformScale)
        {
            HumanoidBonePoseSnapshot p = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity, uniformScale);
            Dictionary<string, Transform> map = new Dictionary<string, Transform>();

            Transform AddBone(string name, float3 pos, Transform parent)
            {
                GameObject go = new GameObject(name);
                go.transform.SetParent(parent, false);
                go.transform.position = new Vector3(pos.x, pos.y, pos.z);
                go.transform.rotation = Quaternion.identity;
                map[name] = go.transform;
                return go.transform;
            }

            Transform hips = AddBone("_hips", p.HipsPosition, root);
            Transform spine = AddBone("_spine", p.SpinePosition, hips);
            Transform chest = AddBone("_chest", p.ChestPosition, spine);
            Transform upperChest = AddBone("_upperChest", p.UpperChestPosition, chest);
            Transform neck = AddBone("_neck", p.NeckPosition, upperChest);
            AddBone("_head", p.HeadPosition, neck);
            AddBone("_leftShoulder", p.LeftShoulderPosition, upperChest);
            AddBone("_rightShoulder", p.RightShoulderPosition, upperChest);
            Transform lArm = AddBone("_leftUpperArm", p.LeftUpperArmPosition, upperChest);
            Transform rArm = AddBone("_rightUpperArm", p.RightUpperArmPosition, upperChest);
            AddBone("_leftLowerArm", p.LeftLowerArmPosition, lArm);
            AddBone("_rightLowerArm", p.RightLowerArmPosition, rArm);
            return map;
        }

        private static void InjectResolvedBones(Hs2CharacterRigBinding rig, Dictionary<string, Transform> bones)
        {
            foreach (KeyValuePair<string, Transform> kv in bones)
            {
                SetPrivateField(rig, kv.Key, kv.Value);
            }

            SetPrivateField(rig, "_hasResolvedBones", true);
            SetPrivateField(rig, "_isBound", true);
        }

        private static Mesh BuildWideUpperBodyMeshInRootLocal()
        {
            // ボーン基準はルートスケール 1.154x でワールド空間へ出るため、メッシュ頂点もルートローカル座標（非スケール単位）で構築
            HumanoidBonePoseSnapshot p = BodySdfBoneRigBuilder.CreateSyntheticHumanoidPose(float3.zero, quaternion.identity);
            List<Vector3> verts = new List<Vector3>();
            List<int> tris = new List<int>();

            void AddRingCloud(float3 center, float rx, float ry, float rz, int rings, int sectors)
            {
                int start = verts.Count;
                for (int r = 0; r <= rings; r++)
                {
                    float v = (float)r / rings;
                    float theta = v * Mathf.PI;
                    float st = Mathf.Sin(theta);
                    float ct = Mathf.Cos(theta);
                    for (int s = 0; s < sectors; s++)
                    {
                        float phi = ((float)s / sectors) * Mathf.PI * 2.0f;
                        Vector3 pt = new Vector3(
                            center.x + rx * st * Mathf.Cos(phi),
                            center.y + ry * ct,
                            center.z + rz * st * Mathf.Sin(phi));
                        verts.Add(pt);
                    }
                }

                for (int r = 0; r < rings; r++)
                {
                    for (int s = 0; s < sectors; s++)
                    {
                        int sNext = (s + 1) % sectors;
                        int a = start + r * sectors + s;
                        int b = start + r * sectors + sNext;
                        int c = start + (r + 1) * sectors + s;
                        int d = start + (r + 1) * sectors + sNext;
                        tris.Add(a); tris.Add(c); tris.Add(b);
                        tris.Add(b); tris.Add(c); tris.Add(d);
                    }
                }
            }

            // 首ボーンより下に収まりつつ、骨推定 DefaultHs2 より横幅・前後厚みが広い解剖学的上半身フィクスチャ
            AddRingCloud(math.lerp(p.ChestPosition, p.UpperChestPosition, 0.45f) + new float3(0f, -0.015f, 0.005f), 0.175f, 0.105f, 0.128f, 8, 16);
            AddRingCloud(p.UpperChestPosition + new float3(0f, -0.010f, -0.048f), 0.165f, 0.058f, 0.058f, 6, 14);
            AddRingCloud(math.lerp(p.HipsPosition, p.ChestPosition, 0.50f), 0.115f, 0.115f, 0.105f, 6, 14);
            AddRingCloud(math.lerp(p.NeckPosition, p.HeadPosition, 0.50f), 0.050f, 0.038f, 0.050f, 6, 12);
            AddRingCloud(math.lerp(p.LeftUpperArmPosition, p.LeftLowerArmPosition, 0.50f), 0.054f, 0.100f, 0.054f, 6, 12);
            AddRingCloud(math.lerp(p.RightUpperArmPosition, p.RightLowerArmPosition, 0.50f), 0.054f, 0.100f, 0.054f, 6, 12);
            AddRingCloud(p.HipsPosition + new float3(0f, -0.020f, -0.005f), 0.188f, 0.072f, 0.130f, 6, 14);

            Mesh m = new Mesh { name = "SyntheticWideUpperBody" };
            m.SetVertices(verts);
            m.SetTriangles(tris, 0);
            m.RecalculateNormals();
            return m;
        }

        private static Mesh CreateUvSphereMesh(Vector3 center, float radius, int rings, int sectors)
        {
            List<Vector3> verts = new List<Vector3>();
            List<int> tris = new List<int>();
            for (int r = 0; r <= rings; r++)
            {
                float theta = (float)r / rings * Mathf.PI;
                float st = Mathf.Sin(theta);
                float ct = Mathf.Cos(theta);
                for (int s = 0; s < sectors; s++)
                {
                    float phi = (float)s / sectors * Mathf.PI * 2.0f;
                    verts.Add(center + new Vector3(radius * st * Mathf.Cos(phi), radius * ct, radius * st * Mathf.Sin(phi)));
                }
            }

            for (int r = 0; r < rings; r++)
            {
                for (int s = 0; s < sectors; s++)
                {
                    int sn = (s + 1) % sectors;
                    int a = r * sectors + s;
                    int b = r * sectors + sn;
                    int c = (r + 1) * sectors + s;
                    int d = (r + 1) * sectors + sn;
                    tris.Add(a); tris.Add(c); tris.Add(b);
                    tris.Add(b); tris.Add(c); tris.Add(d);
                }
            }

            Mesh m = new Mesh { name = "TestHeadSphere" };
            m.SetVertices(verts);
            m.SetTriangles(tris, 0);
            m.RecalculateNormals();
            return m;
        }

        private static Mesh CreateSimpleMultiSubmesh(int submeshCount)
        {
            Mesh m = new Mesh { name = "TestMultiSubmesh", subMeshCount = submeshCount };
            m.vertices = new[]
            {
                new Vector3(0f, 0f, 0f),
                new Vector3(0.1f, 0f, 0f),
                new Vector3(0f, 0.1f, 0f)
            };
            for (int s = 0; s < submeshCount; s++)
            {
                m.SetTriangles(new[] { 0, 1, 2 }, s);
            }

            m.RecalculateNormals();
            return m;
        }

        private static void SetPrivateField(object target, string fieldName, object value)
        {
            FieldInfo fi = target.GetType().GetField(fieldName, BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.IsNotNull(fi, $"Field '{fieldName}' not found on {target.GetType().Name}.");
            fi.SetValue(target, value);
        }
    }
}
