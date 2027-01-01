using System;
using System.Collections.Generic;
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
        public const string SilhouetteBlackShaderAssetPath = "Assets/Babinski/Unity/Shaders/BabinskiSilhouetteBlack.shader";
        public const string DefaultVerificationScenePath = "Assets/LocalAssets/BabinskiVerificationStudio.unity";

        private static readonly Color DefaultStudioBackgroundColor = new Color(0.08f, 0.09f, 0.12f, 1.0f);

        private static readonly HashSet<string> WindowsReservedNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
        {
            "CON", "PRN", "AUX", "NUL",
            "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
            "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
        };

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
            BabinskiStudioUrpSetup.UrpSetupResult urpResult = BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured();
            if (!urpResult.Success)
            {
                Debug.LogError(urpResult.SummaryMessage);
                return;
            }

            Debug.Log(urpResult.SummaryMessage);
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
        /// シーン保存先の Unity アセットパス（Assets/.../*.unity）を検証し、
        /// パストラバーサル・Windows 末尾空白／ドット正規化・不正文字・OS 予約デバイス名を拒否する。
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

            if (rawPath.IndexOf('\0') >= 0)
            {
                error = "Scene asset path contains a null character.";
                return false;
            }

            if (!string.Equals(rawPath, rawPath.Trim(), StringComparison.Ordinal))
            {
                error = $"Scene asset path must not have leading or trailing whitespace: '{rawPath}'.";
                return false;
            }

            string normalized = rawPath.Replace('\\', '/');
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
                if (string.IsNullOrWhiteSpace(seg))
                {
                    error = $"Scene asset path contains an empty or whitespace-only segment: '{rawPath}'.";
                    return false;
                }

                string trimmedSeg = seg.Trim();
                if (!string.Equals(seg, trimmedSeg, StringComparison.Ordinal) ||
                    seg.EndsWith(".", StringComparison.Ordinal) ||
                    trimmedSeg == "." ||
                    trimmedSeg == "..")
                {
                    error = $"Scene asset path contains invalid segment '{seg}': '{rawPath}'.";
                    return false;
                }

                for (int c = 0; c < seg.Length; c++)
                {
                    char ch = seg[c];
                    if (ch < 0x20 || ch == '<' || ch == '>' || ch == ':' || ch == '"' || ch == '|' || ch == '?' || ch == '*')
                    {
                        error = $"Scene asset path contains invalid character at segment '{seg}': '{rawPath}'.";
                        return false;
                    }
                }

                if (i > 0 && i < segments.Length - 1 && IsWindowsReservedDeviceName(seg))
                {
                    error = $"Scene asset path contains reserved OS device folder name '{seg}': '{rawPath}'.";
                    return false;
                }
            }

            string fileName = segments[segments.Length - 1];
            if (fileName.Length <= ".unity".Length)
            {
                error = $"Scene asset path must have a non-empty file name before '.unity': '{rawPath}'.";
                return false;
            }

            string stem = fileName.Substring(0, fileName.Length - ".unity".Length);
            string trimmedStem = stem.Trim();
            if (string.IsNullOrWhiteSpace(stem) ||
                !string.Equals(stem, trimmedStem, StringComparison.Ordinal) ||
                stem.EndsWith(".", StringComparison.Ordinal) ||
                trimmedStem == "." ||
                trimmedStem == "..")
            {
                error = $"Scene asset file name stem '{stem}' is invalid or has trailing whitespace/dot: '{rawPath}'.";
                return false;
            }

            if (IsWindowsReservedDeviceName(stem))
            {
                error = $"Scene asset file name '{stem}' is a reserved OS device name: '{rawPath}'.";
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

            // 3.5 スタジオ環境光（暗髪とマット素体に立体的な陰影を作る Trilight 設定）
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.36f, 0.39f, 0.46f, 1.0f);
            RenderSettings.ambientEquatorColor = new Color(0.26f, 0.27f, 0.31f, 1.0f);
            RenderSettings.ambientGroundColor = new Color(0.14f, 0.14f, 0.16f, 1.0f);

            // 4. BabinskiStudio ブートストラップと GPU パイプラインアセットの自動配線
            GameObject studioGo = new GameObject("BabinskiStudio");
            BabinskiDebugHarnessBootstrap bootstrap = studioGo.AddComponent<BabinskiDebugHarnessBootstrap>();
            result.Bootstrap = bootstrap;

            ComputeShader expandCompute = AssetDatabase.LoadAssetAtPath<ComputeShader>(StrandExpandComputeAssetPath);
            Shader hairShader = AssetDatabase.LoadAssetAtPath<Shader>(HairRibbonShaderAssetPath);
            Shader silhouetteBlackShader = AssetDatabase.LoadAssetAtPath<Shader>(SilhouetteBlackShaderAssetPath);
            Shader mannequinLitShader = Shader.Find("Universal Render Pipeline/Lit");
            Shader debugLineShader = Shader.Find("Sprites/Default");
            result.HasComputeShader = expandCompute != null;
            result.HasHairShader = hairShader != null;

            SerializedObject serializedBootstrap = new SerializedObject(bootstrap);
            List<string> wiringErrors = new List<string>();
            if (!TrySetObjectReference(serializedBootstrap, "_targetCamera", cam, out string err)) wiringErrors.Add(err);
            if (!TrySetBoolValue(serializedBootstrap, "_attachOrbitCameraToMainCamera", true, out err)) wiringErrors.Add(err);
            if (!TrySetBoolValue(serializedBootstrap, "_createFallbackCameraIfMissing", true, out err)) wiringErrors.Add(err);
            if (!TrySetBoolValue(serializedBootstrap, "_enableGpuStrandPipeline", enableGpuPipeline, out err)) wiringErrors.Add(err);
            if (!TrySetObjectReference(serializedBootstrap, "_strandExpandCompute", expandCompute, out err)) wiringErrors.Add(err);
            if (!TrySetObjectReference(serializedBootstrap, "_hairRibbonShader", hairShader, out err)) wiringErrors.Add(err);
            if (silhouetteBlackShader != null && !TrySetObjectReference(serializedBootstrap, "_silhouetteBlackShader", silhouetteBlackShader, out err)) wiringErrors.Add(err);
            if (mannequinLitShader != null && !TrySetObjectReference(serializedBootstrap, "_mannequinLitShader", mannequinLitShader, out err)) wiringErrors.Add(err);
            if (debugLineShader != null && !TrySetObjectReference(serializedBootstrap, "_debugLineShader", debugLineShader, out err)) wiringErrors.Add(err);
            serializedBootstrap.ApplyModifiedPropertiesWithoutUndo();

            if (wiringErrors.Count > 0)
            {
                result.SummaryMessage =
                    $"[Babinski Studio Setup] Failed to wire BabinskiDebugHarnessBootstrap serialized properties: {string.Join(" | ", wiringErrors)}";
                return result;
            }

            if (enableGpuPipeline && (!result.HasComputeShader || !result.HasHairShader))
            {
                result.SummaryMessage =
                    $"[Babinski Studio Setup] Missing GPU pipeline assets (compute={result.HasComputeShader} '{StrandExpandComputeAssetPath}', shader={result.HasHairShader} '{HairRibbonShaderAssetPath}').";
                return result;
            }

            if (!string.IsNullOrEmpty(validatedSavePath))
            {
                if (!EnsureAssetFolderExists(validatedSavePath, out string folderError))
                {
                    result.SummaryMessage =
                        $"[Babinski Studio Setup] Failed to prepare folder for verification scene '{validatedSavePath}': {folderError}";
                    return result;
                }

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

        /// <summary>
        /// <see cref="SerializedObject"/> 上の ObjectReference プロパティへ安全に代入し、
        /// 未検出または型不一致時に false とエラー文を返す（フィールド改名時の偽陽性防止）。
        /// </summary>
        public static bool TrySetObjectReference(
            SerializedObject serialized,
            string propertyName,
            UnityEngine.Object value,
            out string error)
        {
            error = string.Empty;
            if (serialized == null || string.IsNullOrEmpty(propertyName))
            {
                error = "SerializedObject or property name is null/empty.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            SerializedProperty prop = serialized.FindProperty(propertyName);
            if (prop == null)
            {
                error = $"Serialized property '{propertyName}' was not found on {serialized.targetObject?.GetType().Name ?? "target"}.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            if (prop.propertyType != SerializedPropertyType.ObjectReference)
            {
                error = $"Serialized property '{propertyName}' has type {prop.propertyType}, expected ObjectReference.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            prop.objectReferenceValue = value;
            return true;
        }

        /// <summary>
        /// <see cref="SerializedObject"/> 上の Boolean プロパティへ安全に代入し、
        /// 未検出または型不一致時に false とエラー文を返す（フィールド改名時の偽陽性防止）。
        /// </summary>
        public static bool TrySetBoolValue(
            SerializedObject serialized,
            string propertyName,
            bool value,
            out string error)
        {
            error = string.Empty;
            if (serialized == null || string.IsNullOrEmpty(propertyName))
            {
                error = "SerializedObject or property name is null/empty.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            SerializedProperty prop = serialized.FindProperty(propertyName);
            if (prop == null)
            {
                error = $"Serialized property '{propertyName}' was not found on {serialized.targetObject?.GetType().Name ?? "target"}.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            if (prop.propertyType != SerializedPropertyType.Boolean)
            {
                error = $"Serialized property '{propertyName}' has type {prop.propertyType}, expected Boolean.";
                Debug.LogWarning($"[Babinski Studio Setup] {error}");
                return false;
            }

            prop.boolValue = value;
            return true;
        }

        private static bool EnsureAssetFolderExists(string validatedAssetPath, out string error)
        {
            error = string.Empty;
            string directory = Path.GetDirectoryName(validatedAssetPath);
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
                error = $"Root asset folder '{(parts.Length > 0 ? parts[0] : string.Empty)}' is not a valid AssetDatabase folder.";
                return false;
            }

            string current = parts[0]; // "Assets"
            for (int i = 1; i < parts.Length; i++)
            {
                string next = current + "/" + parts[i];
                if (!AssetDatabase.IsValidFolder(next))
                {
                    string guid = AssetDatabase.CreateFolder(current, parts[i]);
                    if (string.IsNullOrEmpty(guid) || !AssetDatabase.IsValidFolder(next))
                    {
                        error = $"AssetDatabase.CreateFolder failed for '{current}/{parts[i]}'.";
                        return false;
                    }
                }

                current = next;
            }

            return true;
        }

        private static bool IsWindowsReservedDeviceName(string segment)
        {
            if (string.IsNullOrWhiteSpace(segment))
            {
                return false;
            }

            int firstDot = segment.IndexOf('.');
            string leadingToken = (firstDot >= 0 ? segment.Substring(0, firstDot) : segment).TrimEnd();
            return WindowsReservedNames.Contains(segment) || WindowsReservedNames.Contains(leadingToken);
        }
    }
}
