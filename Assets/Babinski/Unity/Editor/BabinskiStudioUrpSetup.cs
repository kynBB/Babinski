using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// URP 17 パイプラインアセット（UniversalRenderPipelineAsset + UniversalRendererData）を自動生成・適用し、
    /// GraphicsSettings / QualitySettings / Linear カラースペースを確実に有効化するエディタユーティリティ。
    /// 既定の保存先は .gitignore 除外配下の Assets/LocalAssets/ とする。
    /// </summary>
    public static class BabinskiStudioUrpSetup
    {
        public const string DefaultUrpAssetPath = "Assets/LocalAssets/BabinskiUrpPipeline.asset";
        public const string DefaultUrpRendererAssetPath = "Assets/LocalAssets/BabinskiUrpPipeline_Renderer.asset";
        private const string DefaultPostProcessDataAssetPath =
            "Packages/com.unity.render-pipelines.universal/Runtime/Data/PostProcessData.asset";

        public struct UrpSetupResult
        {
            public bool Success;
            public bool CreatedAssets;
            public string AssetPath;
            public string SummaryMessage;
        }

        [MenuItem("Babinski/Studio/Configure URP Pipeline")]
        public static void ConfigureUrpPipelineMenu()
        {
            UrpSetupResult result = EnsureUrpPipelineConfigured();
            if (result.Success)
            {
                Debug.Log(result.SummaryMessage);
            }
            else
            {
                Debug.LogError(result.SummaryMessage);
            }
        }

        /// <summary>
        /// 有効な UniversalRenderPipelineAsset が設定済みなら再利用し、未設定（Built-in / null）なら
        /// 指定パスへ URP 17 アセットおよび RendererData を生成・保存して GraphicsSettings / QualitySettings へ適用する。
        /// </summary>
        public static UrpSetupResult EnsureUrpPipelineConfigured(
            string urpAssetPath = DefaultUrpAssetPath,
            bool ensureLinearColorSpace = true)
        {
            UrpSetupResult result = new UrpSetupResult
            {
                Success = false,
                CreatedAssets = false,
                AssetPath = string.Empty,
                SummaryMessage = string.Empty
            };

            if (string.IsNullOrWhiteSpace(urpAssetPath))
            {
                result.SummaryMessage = "[Babinski URP Setup] URP asset path is empty.";
                return result;
            }

            string normalizedAssetPath = urpAssetPath.Replace('\\', '/');
            if (!normalizedAssetPath.StartsWith("Assets/", System.StringComparison.Ordinal) ||
                !normalizedAssetPath.EndsWith(".asset", System.StringComparison.OrdinalIgnoreCase))
            {
                result.SummaryMessage =
                    $"[Babinski URP Setup] URP asset path must start with 'Assets/' and end with '.asset': '{urpAssetPath}'.";
                return result;
            }

            if (!EnsureAssetFolderExists(normalizedAssetPath, out string folderError))
            {
                result.SummaryMessage = $"[Babinski URP Setup] Failed to prepare asset folder: {folderError}";
                return result;
            }

            UniversalRenderPipelineAsset urpAsset = GraphicsSettings.defaultRenderPipeline as UniversalRenderPipelineAsset;
            if (urpAsset == null)
            {
                urpAsset = AssetDatabase.LoadAssetAtPath<UniversalRenderPipelineAsset>(normalizedAssetPath);
            }

            if (urpAsset == null)
            {
                string rendererAssetPath = DeriveRendererAssetPath(normalizedAssetPath);
                UniversalRendererData rendererData = AssetDatabase.LoadAssetAtPath<UniversalRendererData>(rendererAssetPath);
                if (rendererData == null)
                {
                    rendererData = ScriptableObject.CreateInstance<UniversalRendererData>();
                    rendererData.name = Path.GetFileNameWithoutExtension(rendererAssetPath);
                    PostProcessData postProcessData =
                        AssetDatabase.LoadAssetAtPath<PostProcessData>(DefaultPostProcessDataAssetPath);
                    if (postProcessData != null)
                    {
                        rendererData.postProcessData = postProcessData;
                    }

                    AssetDatabase.CreateAsset(rendererData, rendererAssetPath);
                    ResourceReloader.ReloadAllNullIn(rendererData, UniversalRenderPipelineAsset.packagePath);
                    EditorUtility.SetDirty(rendererData);
                }

                urpAsset = UniversalRenderPipelineAsset.Create(rendererData);
                urpAsset.name = Path.GetFileNameWithoutExtension(normalizedAssetPath);
                ConfigureUrpAssetProperties(urpAsset);
                AssetDatabase.CreateAsset(urpAsset, normalizedAssetPath);
                EditorUtility.SetDirty(urpAsset);
                result.CreatedAssets = true;
            }
            else
            {
                ConfigureUrpAssetProperties(urpAsset);
                EditorUtility.SetDirty(urpAsset);
            }

            GraphicsSettings.defaultRenderPipeline = urpAsset;
            QualitySettings.renderPipeline = urpAsset;

            if (ensureLinearColorSpace && PlayerSettings.colorSpace != ColorSpace.Linear)
            {
                PlayerSettings.colorSpace = ColorSpace.Linear;
            }

            AssetDatabase.SaveAssets();
            result.AssetPath = AssetDatabase.GetAssetPath(urpAsset);
            if (string.IsNullOrEmpty(result.AssetPath))
            {
                result.AssetPath = normalizedAssetPath;
            }

            bool isUrpActive = GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset;
            result.Success = isUrpActive;
            result.SummaryMessage = isUrpActive
                ? $"[Babinski URP Setup] OK (asset='{result.AssetPath}', created={result.CreatedAssets}, colorSpace={PlayerSettings.colorSpace})."
                : $"[Babinski URP Setup] FAILED: currentRenderPipeline is '{GraphicsSettings.currentRenderPipeline?.GetType().Name ?? "null"}'.";
            return result;
        }

        private static void ConfigureUrpAssetProperties(UniversalRenderPipelineAsset urpAsset)
        {
            if (urpAsset == null)
            {
                return;
            }

            urpAsset.msaaSampleCount = 4;
            urpAsset.shadowDistance = 15.0f;
            urpAsset.shadowCascadeCount = 2;
            urpAsset.mainLightShadowmapResolution = 2048;
            urpAsset.maxAdditionalLightsCount = 4;
            urpAsset.supportsCameraDepthTexture = true;
            urpAsset.supportsCameraOpaqueTexture = false;

            SerializedObject so = new SerializedObject(urpAsset);
            SetIntIfPresent(so, "m_MainLightRenderingMode", (int)LightRenderingMode.PerPixel);
            SetBoolIfPresent(so, "m_MainLightShadowsSupported", true);
            SetBoolIfPresent(so, "m_SoftShadowsSupported", true);
            SetIntIfPresent(so, "m_ShadowType", (int)UnityEngine.Rendering.Universal.ShadowQuality.SoftShadows);
            SetIntIfPresent(so, "m_AdditionalLightsRenderingMode", (int)LightRenderingMode.PerPixel);
            SetBoolIfPresent(so, "m_RequireDepthTexture", true);
            SetBoolIfPresent(so, "m_RequireOpaqueTexture", false);
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        private static void SetBoolIfPresent(SerializedObject so, string propName, bool value)
        {
            SerializedProperty prop = so.FindProperty(propName);
            if (prop != null && prop.propertyType == SerializedPropertyType.Boolean)
            {
                prop.boolValue = value;
            }
        }

        private static void SetIntIfPresent(SerializedObject so, string propName, int value)
        {
            SerializedProperty prop = so.FindProperty(propName);
            if (prop != null && (prop.propertyType == SerializedPropertyType.Integer || prop.propertyType == SerializedPropertyType.Enum))
            {
                prop.intValue = value;
            }
        }

        private static string DeriveRendererAssetPath(string normalizedAssetPath)
        {
            string dir = Path.GetDirectoryName(normalizedAssetPath)?.Replace('\\', '/');
            string stem = Path.GetFileNameWithoutExtension(normalizedAssetPath);
            string ext = Path.GetExtension(normalizedAssetPath);
            return string.IsNullOrEmpty(dir)
                ? $"{stem}_Renderer{ext}"
                : $"{dir}/{stem}_Renderer{ext}";
        }

        private static bool EnsureAssetFolderExists(string normalizedAssetPath, out string error)
        {
            error = string.Empty;
            string directory = Path.GetDirectoryName(normalizedAssetPath);
            if (string.IsNullOrEmpty(directory))
            {
                return true;
            }

            string normalizedDir = directory.Replace('\\', '/');
            if (AssetDatabase.IsValidFolder(normalizedDir))
            {
                return true;
            }

            string[] parts = normalizedDir.Split('/');
            if (parts.Length == 0 || !AssetDatabase.IsValidFolder(parts[0]))
            {
                error = $"Root asset folder '{(parts.Length > 0 ? parts[0] : string.Empty)}' is not valid.";
                return false;
            }

            string current = parts[0];
            for (int i = 1; i < parts.Length; i++)
            {
                string next = current + "/" + parts[i];
                if (!AssetDatabase.IsValidFolder(next))
                {
                    string guid = AssetDatabase.CreateFolder(current, parts[i]);
                    if (string.IsNullOrEmpty(guid) || !AssetDatabase.IsValidFolder(next))
                    {
                        error = $"AssetDatabase.CreateFolder failed for '{next}'.";
                        return false;
                    }
                }

                current = next;
            }

            return true;
        }
    }
}
