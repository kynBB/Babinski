using System;
using System.IO;
using Babinski.Unity.Harness;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// Babinski の検証スタジオシーン（MainCamera / Key・Rim ライト / BabinskiDebugHarnessBootstrap + GPU パイプライン自動配線）を
    /// ワンクリックまたは Unity CLI から自動生成する Editor ユーティリティ。
    /// 既定の保存先は .gitignore 除外配下の Assets/LocalAssets/BabinskiVerificationStudio.unity とし、
    /// リモート自動化実行で Git 追跡ファイルを汚さない。
    /// </summary>
    public static class BabinskiStudioSceneSetup
    {
        public const string StrandExpandComputeAssetPath = "Assets/Babinski/Unity/Shaders/StrandExpand.compute";
        public const string HairRibbonShaderAssetPath = "Assets/Babinski/Unity/Shaders/BabinskiHair.shader";
        public const string DefaultVerificationScenePath = "Assets/LocalAssets/BabinskiVerificationStudio.unity";

        private static readonly Color DefaultStudioBackgroundColor = new Color(0.08f, 0.09f, 0.12f, 1.0f);

        public struct SceneSetupResult
        {
            public bool Success;
            public Scene Scene;
            public Camera MainCamera;
            public BabinskiDebugHarnessBootstrap Bootstrap;
            public bool HasComputeShader;
            public bool HasHairShader;
            public string SavedScenePath;
            public string SummaryMessage;
        }

        [MenuItem("Babinski/Studio/Setup Verification Scene")]
        public static void SetupVerificationSceneMenu()
        {
            SceneSetupResult result = CreateAndWireVerificationScene(
                saveScenePath: DefaultVerificationScenePath,
                enableGpuPipeline: true);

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
        /// シーン保存先の Unity アセットパス（Assets/.../*.unity）を検証し、パストラバーサル等を拒否する。
        /// </summary>
        public static bool ValidateSceneAssetPath(string rawPath, out string normalizedPath, out string error)
        {
            normalizedPath = string.Empty;
            error = string.Empty;

            if (string.IsNullOrWhiteSpace(rawPath))
            {
                error = "Scene asset path is empty.";
                return false;
            }

            string normalized = rawPath.Trim().Replace('\\', '/');
            if (!normalized.StartsWith("Assets/", StringComparison.Ordinal))
            {
                error = $"Scene asset path must start with 'Assets/': '{rawPath}'.";
                return false;
            }

            if (!normalized.EndsWith(".unity", StringComparison.OrdinalIgnoreCase))
            {
                error = $"Scene asset path must end with '.unity': '{rawPath}'.";
                return false;
            }

            string[] segments = normalized.Split('/');
            if (segments.Length < 2)
            {
                error = $"Scene asset path must include a file name: '{rawPath}'.";
                return false;
            }

            for (int i = 0; i < segments.Length; i++)
            {
                string seg = segments[i];
                if (string.IsNullOrEmpty(seg) || seg == "." || seg == "..")
                {
                    error = $"Scene asset path contains invalid segment '{seg}': '{rawPath}'.";
                    return false;
                }
            }

            string fileName = segments[segments.Length - 1];
            if (fileName.Length <= ".unity".Length)
            {
                error = $"Scene asset path must have a non-empty file name before '.unity': '{rawPath}'.";
                return false;
            }

            normalizedPath = normalized;
            return true;
        }

        /// <summary>
        /// 空シーンを作成し、MainCamera・Key/Rim ライト・BabinskiDebugHarnessBootstrap（ComputeShader / HairShader 配線済み）を自動構成する。
        /// saveScenePath が指定された場合のみディスクへ保存する（null/空文字時はメモリ上シーンのまま返す）。
        /// </summary>
        public static SceneSetupResult CreateAndWireVerificationScene(
            string saveScenePath = null,
            bool enableGpuPipeline = true)
        {
            SceneSetupResult result = new SceneSetupResult
            {
                Success = false,
                SavedScenePath = string.Empty,
                SummaryMessage = string.Empty
            };

            string validatedSavePath = string.Empty;
            if (!string.IsNullOrWhiteSpace(saveScenePath))
            {
                if (!ValidateSceneAssetPath(saveScenePath, out validatedSavePath, out string pathError))
                {
                    result.SummaryMessage = $"[Babinski Studio Setup] Invalid scene path: {pathError}";
                    return result;
                }
            }

            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            result.Scene = scene;

            // 1. Main Camera（3/4 背面寄りの標準スタジオ画角、MSAA 有効）
            GameObject camGo = new GameObject("Main Camera");
            camGo.tag = "MainCamera";
            Camera cam = camGo.AddComponent<Camera>();
            cam.nearClipPlane = 0.05f;
            cam.farClipPlane = 50.0f;
            cam.fieldOfView = 38.0f;
            cam.allowMSAA = true;
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = DefaultStudioBackgroundColor;

            Vector3 targetPos = new Vector3(0.0f, 1.38f, -0.08f);
            Quaternion viewRot = Quaternion.Euler(12.0f, 138.0f, 0.0f);
            camGo.transform.position = targetPos + viewRot * new Vector3(0.0f, 0.0f, -1.15f);
            camGo.transform.LookAt(targetPos, Vector3.up);
            result.MainCamera = cam;

            // 2. Key Directional Light（天使の輪・異方性スペキュラ確認用）
            GameObject keyLightGo = new GameObject("Key Directional Light");
            Light keyLight = keyLightGo.AddComponent<Light>();
            keyLight.type = LightType.Directional;
            keyLight.intensity = 1.35f;
            keyLight.color = new Color(1.0f, 0.97f, 0.93f, 1.0f);
            keyLight.shadows = LightShadows.Soft;
            keyLightGo.transform.rotation = Quaternion.Euler(36.0f, -35.0f, 0.0f);

            // 3. Back / Rim Directional Light（Marschner TT 逆光透過確認用）
            GameObject rimLightGo = new GameObject("Rim Directional Light");
            Light rimLight = rimLightGo.AddComponent<Light>();
            rimLight.type = LightType.Directional;
            rimLight.intensity = 0.85f;
            rimLight.color = new Color(0.92f, 0.95f, 1.0f, 1.0f);
            rimLight.shadows = LightShadows.None;
            rimLightGo.transform.rotation = Quaternion.Euler(22.0f, 150.0f, 0.0f);

            // 4. BabinskiStudio ブートストラップと GPU パイプラインアセットの自動配線
            GameObject studioGo = new GameObject("BabinskiStudio");
            BabinskiDebugHarnessBootstrap bootstrap = studioGo.AddComponent<BabinskiDebugHarnessBootstrap>();
            result.Bootstrap = bootstrap;

            ComputeShader expandCompute = AssetDatabase.LoadAssetAtPath<ComputeShader>(StrandExpandComputeAssetPath);
            Shader hairShader = AssetDatabase.LoadAssetAtPath<Shader>(HairRibbonShaderAssetPath);
            result.HasComputeShader = expandCompute != null;
            result.HasHairShader = hairShader != null;

            SerializedObject serializedBootstrap = new SerializedObject(bootstrap);
            SetObjectReference(serializedBootstrap, "_targetCamera", cam);
            SetBoolValue(serializedBootstrap, "_attachOrbitCameraToMainCamera", true);
            SetBoolValue(serializedBootstrap, "_createFallbackCameraIfMissing", true);
            SetBoolValue(serializedBootstrap, "_enableGpuStrandPipeline", enableGpuPipeline);
            SetObjectReference(serializedBootstrap, "_strandExpandCompute", expandCompute);
            SetObjectReference(serializedBootstrap, "_hairRibbonShader", hairShader);
            serializedBootstrap.ApplyModifiedPropertiesWithoutUndo();

            if (enableGpuPipeline && (!result.HasComputeShader || !result.HasHairShader))
            {
                result.SummaryMessage =
                    $"[Babinski Studio Setup] Missing GPU pipeline assets (compute={result.HasComputeShader} '{StrandExpandComputeAssetPath}', shader={result.HasHairShader} '{HairRibbonShaderAssetPath}').";
                return result;
            }

            if (!string.IsNullOrEmpty(validatedSavePath))
            {
                EnsureAssetFolderExists(validatedSavePath);

                bool saved = EditorSceneManager.SaveScene(scene, validatedSavePath);
                if (!saved)
                {
                    result.SummaryMessage = $"[Babinski Studio Setup] Failed to save verification scene to '{validatedSavePath}'.";
                    return result;
                }

                result.SavedScenePath = validatedSavePath;
            }

            result.Success = true;
            string savedNote = string.IsNullOrEmpty(result.SavedScenePath)
                ? "in-memory only"
                : $"saved='{result.SavedScenePath}'";
            result.SummaryMessage =
                $"[Babinski Studio Setup] OK ({savedNote}, gpuPipeline={enableGpuPipeline}, compute={result.HasComputeShader}, shader={result.HasHairShader}).";
            return result;
        }

        private static void EnsureAssetFolderExists(string validatedAssetPath)
        {
            string directory = Path.GetDirectoryName(validatedAssetPath);
            if (string.IsNullOrEmpty(directory))
            {
                return;
            }

            string normalizedDir = directory.Replace('\\', '/');
            if (AssetDatabase.IsValidFolder(normalizedDir))
            {
                return;
            }

            string[] parts = normalizedDir.Split('/');
            string current = parts[0]; // "Assets"
            for (int i = 1; i < parts.Length; i++)
            {
                string next = current + "/" + parts[i];
                if (!AssetDatabase.IsValidFolder(next))
                {
                    AssetDatabase.CreateFolder(current, parts[i]);
                }

                current = next;
            }
        }

        private static void SetObjectReference(SerializedObject serialized, string propertyName, UnityEngine.Object value)
        {
            SerializedProperty prop = serialized.FindProperty(propertyName);
            if (prop != null)
            {
                prop.objectReferenceValue = value;
            }
            else
            {
                Debug.LogWarning($"[Babinski Studio Setup] Serialized property '{propertyName}' was not found on BabinskiDebugHarnessBootstrap.");
            }
        }

        private static void SetBoolValue(SerializedObject serialized, string propertyName, bool value)
        {
            SerializedProperty prop = serialized.FindProperty(propertyName);
            if (prop != null)
            {
                prop.boolValue = value;
            }
            else
            {
                Debug.LogWarning($"[Babinski Studio Setup] Serialized property '{propertyName}' was not found on BabinskiDebugHarnessBootstrap.");
            }
        }
    }
}
