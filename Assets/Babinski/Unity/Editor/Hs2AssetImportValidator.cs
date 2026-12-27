using Babinski.Physics.Character;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// Assets/LocalAssets/ へインポートされた HS2 素体モデルに対し、
    /// インポート直後に Humanoid 構成・元髪抜き状態・SI 単位系（身長・頭〜肩・肩幅・頭部高さ、および実測可能な場合は結び目〜毛先長 0.25-0.55m）を
    /// 自動検証する Editor AssetPostprocessor 兼手動メニューバリデータ。
    ///
    /// 髪抜き素体単体など毛先長を実測できない構成では固定期待値で「検証済み」とせず、
    /// 素体 SI 検証のみ実施・毛先長未実測として明示報告する。
    /// cm/m スケール事故を即座に Debug.LogError で検知し、修正すべき Scale Factor を提示する。
    /// </summary>
    public sealed class Hs2AssetImportValidator : AssetPostprocessor
    {
        public const string LocalAssetsRootPrefix = "Assets/LocalAssets/";

        private void OnPostprocessModel(GameObject root)
        {
            if (string.IsNullOrEmpty(assetPath) ||
                !assetPath.Replace('\\', '/').StartsWith(LocalAssetsRootPrefix, System.StringComparison.OrdinalIgnoreCase))
            {
                return;
            }

            ValidateImportedModel(root, assetPath);
        }

        [MenuItem("Babinski/Phase 3/Validate Selected HS2 Asset (SI Guard)")]
        public static void ValidateSelectedAssetMenu()
        {
            GameObject selected = Selection.activeGameObject;
            if (selected == null)
            {
                Debug.LogWarning("[Babinski SI Guard] Select an imported HS2 character Prefab/Model or scene GameObject first.");
                return;
            }

            string path = AssetDatabase.GetAssetPath(selected);
            if (string.IsNullOrEmpty(path))
            {
                path = $"Scene/{selected.name}";
            }

            ValidateImportedModel(selected, path);
        }

        /// <summary>
        /// インポート済み GameObject（またはシーン内 HS2 素体）に対して SI 単位系・Humanoid・髪抜き検証を行う。
        /// measuredPonytailLengthMeters が未指定かつ実測源も無い場合は、毛先長未実測（IsValid=false, PonytailLengthUnmeasured）として報告する。
        /// </summary>
        public static SiUnitValidationReport ValidateImportedModel(
            GameObject root,
            string assetLabel,
            float? measuredPonytailLengthMeters = null)
        {
            if (root == null)
            {
                return new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = false,
                    ErrorKind = SiScaleErrorKind.NonFinite,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = $"[Babinski SI Guard] Target root GameObject is null ({assetLabel})."
                };
            }

            bool hasMeasuredPonytail = TryResolveMeasuredPonytailLength(root, measuredPonytailLengthMeters, out float actualPonytailLength);

            // 1. 元髪メッシュ残存チェック（髪抜き素体ポリシーの確認）
            Renderer[] renderers = root.GetComponentsInChildren<Renderer>(includeInactive: true);
            int legacyHairCount = 0;
            bool hasBounds = false;
            Bounds combinedBounds = default;

            for (int i = 0; i < renderers.Length; i++)
            {
                Renderer r = renderers[i];
                if (r == null)
                {
                    continue;
                }

                if (Hs2CharacterRigBinding.IsLegacyHairRenderer(r))
                {
                    legacyHairCount++;
                    Debug.LogWarning(
                        $"[Babinski HS2 Validator] Legacy hair mesh '{r.name}' found in '{assetLabel}'. Export hair-stripped body or disable legacy hair cards.",
                        root);
                    continue;
                }

                Bounds b = ResolveRendererBounds(r);
                if (b.size.sqrMagnitude <= 1e-10f)
                {
                    continue;
                }

                if (!hasBounds)
                {
                    combinedBounds = b;
                    hasBounds = true;
                }
                else
                {
                    combinedBounds.Encapsulate(b);
                }
            }

            float measuredHeight = hasBounds ? combinedBounds.size.y : 0.0f;

            // 2. Humanoid Animator と主要上半身ボーンの確認
            Animator animator = root.GetComponentInChildren<Animator>();
            if (animator == null || !animator.isHuman)
            {
                // Humanoid 未設定でも全高から cm/m 事故だけは即時警告する。
                // ただし Humanoid 検証未完了のため返却レポートは必ず IsValid = false とする。
                CharacterScaleMetrics coarse = new CharacterScaleMetrics
                {
                    HeightMeters = measuredHeight,
                    HeadToShoulderMeters = measuredHeight * 0.13f,
                    ShoulderWidthMeters = measuredHeight * 0.21f,
                    HeadHeightMeters = measuredHeight * 0.13f,
                    PonytailLengthMeters = hasMeasuredPonytail ? actualPonytailLength : float.NaN,
                    HasMeasuredPonytailLength = hasMeasuredPonytail
                };
                SiUnitValidationReport coarseReport = SiUnitScaleGuard.Validate(coarse, hasMeasuredPonytail);
                if (!coarseReport.IsBodyScaleValid || (hasMeasuredPonytail && !coarseReport.IsValid))
                {
                    Debug.LogError($"[Babinski HS2 Validator] ({assetLabel}) {coarseReport.SummaryMessage}", root);
                }

                coarseReport.IsValid = false;
                if (coarseReport.ErrorKind == SiScaleErrorKind.None)
                {
                    coarseReport.ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio;
                }

                string nonHumanoidNote =
                    $"[Babinski HS2 Validator] '{assetLabel}' is not configured as a Humanoid Rig yet. Set Model Importer -> Rig -> Animation Type = Humanoid, then re-validate.";
                coarseReport.SummaryMessage = string.IsNullOrEmpty(coarseReport.SummaryMessage)
                    ? nonHumanoidNote
                    : $"{coarseReport.SummaryMessage} | {nonHumanoidNote}";

                Debug.LogWarning(nonHumanoidNote, root);
                return coarseReport;
            }

            Transform hips = animator.GetBoneTransform(HumanBodyBones.Hips);
            Transform spine = animator.GetBoneTransform(HumanBodyBones.Spine);
            Transform chest = animator.GetBoneTransform(HumanBodyBones.Chest);
            Transform upperChest = animator.GetBoneTransform(HumanBodyBones.UpperChest);
            Transform neck = animator.GetBoneTransform(HumanBodyBones.Neck);
            Transform head = animator.GetBoneTransform(HumanBodyBones.Head);
            Transform leftUpperArm = animator.GetBoneTransform(HumanBodyBones.LeftUpperArm);
            Transform rightUpperArm = animator.GetBoneTransform(HumanBodyBones.RightUpperArm);

            if (hips == null || spine == null || chest == null || neck == null || head == null ||
                leftUpperArm == null || rightUpperArm == null)
            {
                SiUnitValidationReport missingBoneReport = new SiUnitValidationReport
                {
                    IsValid = false,
                    IsBodyScaleValid = false,
                    PonytailLengthMeasured = hasMeasuredPonytail,
                    ErrorKind = SiScaleErrorKind.InvalidAnatomyRatio,
                    SuggestedScaleFactor = 1.0f,
                    SummaryMessage = $"[Babinski HS2 Validator] ({assetLabel}) Missing required Humanoid upper-body bones (Hips/Spine/Chest/Neck/Head/LeftUpperArm/RightUpperArm)."
                };
                Debug.LogError(missingBoneReport.SummaryMessage, root);
                return missingBoneReport;
            }

            HumanoidBonePoseSnapshot snapshot = new HumanoidBonePoseSnapshot
            {
                RootPosition = ToFloat3(animator.transform.position),
                RootRotation = ToQuat(animator.transform.rotation),
                HipsPosition = ToFloat3(hips.position),
                HipsRotation = ToQuat(hips.rotation),
                SpinePosition = ToFloat3(spine.position),
                SpineRotation = ToQuat(spine.rotation),
                ChestPosition = ToFloat3(chest.position),
                ChestRotation = ToQuat(chest.rotation),
                HasUpperChest = upperChest != null,
                UpperChestPosition = upperChest != null ? ToFloat3(upperChest.position) : ToFloat3(chest.position),
                UpperChestRotation = upperChest != null ? ToQuat(upperChest.rotation) : ToQuat(chest.rotation),
                NeckPosition = ToFloat3(neck.position),
                NeckRotation = ToQuat(neck.rotation),
                HeadPosition = ToFloat3(head.position),
                HeadRotation = ToQuat(head.rotation),
                LeftUpperArmPosition = ToFloat3(leftUpperArm.position),
                LeftUpperArmRotation = ToQuat(leftUpperArm.rotation),
                RightUpperArmPosition = ToFloat3(rightUpperArm.position),
                RightUpperArmRotation = ToQuat(rightUpperArm.rotation)
            };

            float estimatedHeadHeight = measuredHeight > 0.0f ? measuredHeight * 0.13f : 0.21f;
            CharacterScaleMetrics metrics = BodySdfBoneRigBuilder.MeasureCharacterScaleMetrics(
                snapshot,
                measuredHeight,
                estimatedHeadHeight,
                hasMeasuredPonytail ? (float?)actualPonytailLength : null);

            SiUnitValidationReport report = SiUnitScaleGuard.Validate(metrics, hasMeasuredPonytail);
            if (!report.IsBodyScaleValid || (hasMeasuredPonytail && !report.IsValid))
            {
                Debug.LogError($"[Babinski HS2 Validator] ({assetLabel}) {report.SummaryMessage}", root);
            }
            else if (!report.PonytailLengthMeasured)
            {
                Debug.LogWarning(
                    $"[Babinski HS2 Validator] ({assetLabel}) {report.SummaryMessage} (legacyHairRenderers={legacyHairCount}). Body-only SI check passed; ponytail tie-to-tip length remains UNVERIFIED until measured at runtime.",
                    root);
            }
            else
            {
                Debug.Log(
                    $"[Babinski HS2 Validator] ({assetLabel}) {report.SummaryMessage} (legacyHairRenderers={legacyHairCount})",
                    root);
            }

            return report;
        }

        private static bool TryResolveMeasuredPonytailLength(
            GameObject root,
            float? explicitMeasuredLength,
            out float measuredLengthMeters)
        {
            if (explicitMeasuredLength.HasValue)
            {
                measuredLengthMeters = explicitMeasuredLength.Value;
                return true;
            }

            PonytailSimulationRunner runner = root.GetComponentInChildren<PonytailSimulationRunner>();
            if (runner != null && runner.State != null && runner.State.IsCreated)
            {
                float simLength = PonytailSimulationRunner.MeasureActualPonytailLengthMeters(runner.State);
                if (math.isfinite(simLength) && simLength > 1e-4f)
                {
                    measuredLengthMeters = simLength;
                    return true;
                }
            }

            Hs2CharacterRigBinding binding = root.GetComponentInChildren<Hs2CharacterRigBinding>();
            if (binding != null && binding.TryMeasurePonytailLengthMeters(out float tipMeasured) &&
                math.isfinite(tipMeasured) && tipMeasured > 1e-4f)
            {
                measuredLengthMeters = tipMeasured;
                return true;
            }

            measuredLengthMeters = float.NaN;
            return false;
        }

        private static Bounds ResolveRendererBounds(Renderer renderer)
        {
            Bounds worldBounds = renderer.bounds;
            if (worldBounds.size.y > 1e-5f)
            {
                return worldBounds;
            }

            // OnPostprocessModel 直後は未インスタンス化で renderer.bounds がゼロの場合があるため sharedMesh.bounds から安全に補完する
            Mesh mesh = null;
            if (renderer is SkinnedMeshRenderer smr)
            {
                mesh = smr.sharedMesh;
            }
            else if (renderer.TryGetComponent<MeshFilter>(out MeshFilter mf))
            {
                mesh = mf.sharedMesh;
            }

            if (mesh == null)
            {
                return worldBounds;
            }

            Bounds localBounds = mesh.bounds;
            Vector3 scale = renderer.transform.lossyScale;
            Vector3 scaledSize = new Vector3(
                math.abs(localBounds.size.x * scale.x),
                math.abs(localBounds.size.y * scale.y),
                math.abs(localBounds.size.z * scale.z));
            Vector3 center = renderer.transform.TransformPoint(localBounds.center);
            return new Bounds(center, scaledSize);
        }

        private static float3 ToFloat3(Vector3 v) => new float3(v.x, v.y, v.z);
        private static quaternion ToQuat(Quaternion q) => math.normalizesafe(new quaternion(q.x, q.y, q.z, q.w));
    }
}
