using System;
using System.Collections.Generic;
using System.IO;
using Babinski.Unity.Character;
using Babinski.Unity.Harness;
using Babinski.Unity.UI;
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
        public const string PreferredHs2CharacterFolder = "Assets/LocalAssets/HS2Body";
        public const string DefaultLocalCharacterFolder = "Assets/LocalAssets/Character";

        private static readonly string[] SupportedCharacterExtensions = { ".prefab", ".fbx", ".vrm", ".glb" };
        public static readonly Color DefaultStudioBackgroundColor = new Color(0.21f, 0.23f, 0.28f, 1.0f);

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
            public bool HasLocalCharacter;
            public string LocalCharacterAssetPath;
            public string SavedScenePath;
            public string SummaryMessage;
        }

        /// <summary>
        /// Assets/LocalAssets/HS2Body を最優先、次に Assets/LocalAssets/Character から
        /// Humanoid 必須上半身ボーンを満たすローカルキャラアセット（.prefab / .fbx / .vrm / .glb）を探索する。
        /// </summary>
        public static string FindLocalHumanoidCharacterAssetPath()
        {
            string[] searchFolders = { PreferredHs2CharacterFolder, DefaultLocalCharacterFolder };
            for (int f = 0; f < searchFolders.Length; f++)
            {
                string folder = searchFolders[f];
                if (!AssetDatabase.IsValidFolder(folder))
                {
                    continue;
                }

                string[] guids = AssetDatabase.FindAssets("t:Object", new[] { folder });
                List<string> candidates = new List<string>(guids.Length);
                for (int i = 0; i < guids.Length; i++)
                {
                    string path = AssetDatabase.GUIDToAssetPath(guids[i]);
                    if (string.IsNullOrEmpty(path))
                    {
                        continue;
                    }

                    if (!HasSupportedCharacterExtension(path))
                    {
                        continue;
                    }

                    candidates.Add(path);
                }

                candidates.Sort(StringComparer.OrdinalIgnoreCase);
                for (int i = 0; i < candidates.Count; i++)
                {
                    GameObject asset = AssetDatabase.LoadAssetAtPath<GameObject>(candidates[i]);
                    if (HasRequiredHumanoidUpperBodyBones(asset, out _))
                    {
                        return candidates[i];
                    }
                }
            }

            return string.Empty;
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
            bool enableGpuPipeline = true,
            bool includeLocalCharacter = true,
            string characterAssetPathOverride = null)
        {
            SceneSetupResult result = new SceneSetupResult
            {
                Success = false,
                HasLocalCharacter = false,
                LocalCharacterAssetPath = string.Empty,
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

            // 2. Key Directional Light（天使の輪・異方性スペキュラ確認用。MToon10 の白飛びを抑えつつ intensity=1.35 契約を維持）
            GameObject keyLightGo = new GameObject("Key Directional Light");
            Light keyLight = keyLightGo.AddComponent<Light>();
            keyLight.type = LightType.Directional;
            keyLight.intensity = 1.35f;
            keyLight.color = new Color(0.84f, 0.81f, 0.79f, 1.0f);
            keyLight.shadows = LightShadows.Soft;
            keyLightGo.transform.rotation = Quaternion.Euler(42.0f, 148.0f, 0.0f);

            // 3. Back / Rim Directional Light（Marschner TT 逆光透過確認用。intensity=0.85 契約を維持）
            GameObject rimLightGo = new GameObject("Rim Directional Light");
            Light rimLight = rimLightGo.AddComponent<Light>();
            rimLight.type = LightType.Directional;
            rimLight.intensity = 0.85f;
            rimLight.color = new Color(0.68f, 0.74f, 0.88f, 1.0f);
            rimLight.shadows = LightShadows.None;
            rimLightGo.transform.rotation = Quaternion.Euler(20.0f, -35.0f, 0.0f);

            // 3.25 Fill Directional Light（暗部の立体感を保ちつつ髪の明暗コントラストを残す補助光）
            GameObject fillLightGo = new GameObject("Fill Directional Light");
            Light fillLight = fillLightGo.AddComponent<Light>();
            fillLight.type = LightType.Directional;
            fillLight.intensity = 0.18f;
            fillLight.color = new Color(0.76f, 0.80f, 0.88f, 1.0f);
            fillLight.shadows = LightShadows.None;
            fillLightGo.transform.rotation = Quaternion.Euler(18.0f, -145.0f, 0.0f);

            // 3.5 スタジオ環境光（MToon10 顔・白シャツの過露光を防ぎつつ暗髪の艶・陰影を引き締める Trilight 設定）
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.19f, 0.21f, 0.26f, 1.0f);
            RenderSettings.ambientEquatorColor = new Color(0.13f, 0.14f, 0.18f, 1.0f);
            RenderSettings.ambientGroundColor = new Color(0.09f, 0.10f, 0.13f, 1.0f);

            // 4. BabinskiStudio ブートストラップと GPU パイプラインアセットの自動配線
            GameObject studioGo = new GameObject("BabinskiStudio");
            BabinskiDebugHarnessBootstrap bootstrap = studioGo.AddComponent<BabinskiDebugHarnessBootstrap>();
            result.Bootstrap = bootstrap;

            Animator wiredCharacterAnimator = null;
            if (includeLocalCharacter)
            {
                string charAssetPath = string.IsNullOrWhiteSpace(characterAssetPathOverride)
                    ? FindLocalHumanoidCharacterAssetPath()
                    : characterAssetPathOverride.Trim();

                if (!string.IsNullOrEmpty(charAssetPath) &&
                    TryInstantiateAndPrepareCharacter(studioGo.transform, charAssetPath, out GameObject charGo, out Animator charAnim, out Vector3 headWorldPos))
                {
                    wiredCharacterAnimator = charAnim;
                    result.HasLocalCharacter = true;
                    result.LocalCharacterAssetPath = charAssetPath;

                    // キャラの頭部中心を基準に、顔の両目・前髪・ヘアゴム・ポニーテール全体（動作中の振り上げ含む）が収まる前斜め 3/4 ポートレート画角へ調整
                    Vector3 charTargetPos = headWorldPos + new Vector3(0.0f, 0.04f, -0.06f);
                    const float charYaw = 132.0f;
                    const float charPitch = 6.0f;
                    const float charDistance = 1.32f;
                    Quaternion charViewRot = Quaternion.Euler(charPitch, charYaw, 0.0f);
                    camGo.transform.position = charTargetPos + charViewRot * new Vector3(0.0f, 0.0f, -charDistance);
                    camGo.transform.LookAt(charTargetPos, Vector3.up);

                    Transform headBone = charAnim.GetBoneTransform(HumanBodyBones.Head);
                    Vector3 headFwd = headBone != null ? headBone.forward : charGo.transform.forward;
                    Vector3 toCam = (camGo.transform.position - charTargetPos).normalized;
                    Debug.Log($"[Babinski Studio Setup] Character portrait framing: headPos={headWorldPos}, headFwd={headFwd}, toCam={toCam}, angleDeg={Vector3.Angle(headFwd, toCam):F1}.");

                    DebugOrbitCamera orbitCam = camGo.AddComponent<DebugOrbitCamera>();
                    SerializedObject serializedOrbit = new SerializedObject(orbitCam);
                    SerializedProperty targetProp = serializedOrbit.FindProperty("_targetPosition");
                    SerializedProperty yawProp = serializedOrbit.FindProperty("_yawDegrees");
                    SerializedProperty pitchProp = serializedOrbit.FindProperty("_pitchDegrees");
                    SerializedProperty distProp = serializedOrbit.FindProperty("_distanceMeters");
                    if (targetProp != null) targetProp.vector3Value = charTargetPos;
                    if (yawProp != null) yawProp.floatValue = charYaw;
                    if (pitchProp != null) pitchProp.floatValue = charPitch;
                    if (distProp != null) distProp.floatValue = charDistance;
                    serializedOrbit.ApplyModifiedPropertiesWithoutUndo();

                    Hs2CharacterRigBinding rigBinding = studioGo.AddComponent<Hs2CharacterRigBinding>();
                    SerializedObject serializedRig = new SerializedObject(rigBinding);
                    TrySetObjectReference(serializedRig, "_animator", charAnim, out _);
                    TrySetBoolValue(serializedRig, "_autoFitSdfOnBind", true, out _);
                    TrySetBoolValue(serializedRig, "_autoFitHeadFromMesh", true, out _);
                    TrySetBoolValue(serializedRig, "_autoFitUpperBodyFromMesh", true, out _);
                    serializedRig.ApplyModifiedPropertiesWithoutUndo();

                    if (ScalpMeshExtractor.TryFindBestScalpMeshSource(charGo, out SkinnedMeshRenderer scalpSmr, out int scalpSubmesh))
                    {
                        ScalpMeshExtractor scalpExtractor = studioGo.GetComponent<ScalpMeshExtractor>();
                        if (scalpExtractor == null)
                        {
                            scalpExtractor = studioGo.AddComponent<ScalpMeshExtractor>();
                        }
                        SerializedObject serializedScalp = new SerializedObject(scalpExtractor);
                        TrySetObjectReference(serializedScalp, "_rigBinding", rigBinding, out _);
                        TrySetObjectReference(serializedScalp, "_skinnedHeadRenderer", scalpSmr, out _);
                        SerializedProperty submeshProp = serializedScalp.FindProperty("_submeshIndex");
                        if (submeshProp != null) submeshProp.intValue = scalpSubmesh;
                        SerializedProperty maskModeProp = serializedScalp.FindProperty("_maskMode");
                        if (maskModeProp != null) maskModeProp.enumValueIndex = (int)Babinski.Physics.Character.ScalpMaskMode.GeometricHeadCap;
                        SerializedProperty targetCountProp = serializedScalp.FindProperty("_targetSampleCount");
                        if (targetCountProp != null) targetCountProp.intValue = 96;
                        serializedScalp.ApplyModifiedPropertiesWithoutUndo();
                        Debug.Log($"[Babinski Studio Setup] Wired ScalpMeshExtractor: renderer='{scalpSmr.name}', submesh={scalpSubmesh}, mask=GeometricHeadCap.");
                    }

                    Debug.Log($"[Babinski Studio Setup] Loaded local Humanoid character '{charAssetPath}' ({charGo.name}).");
                }
            }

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
            if (wiredCharacterAnimator != null && !TrySetObjectReference(serializedBootstrap, "_hs2CharacterAnimator", wiredCharacterAnimator, out err)) wiringErrors.Add(err);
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

        private static bool HasSupportedCharacterExtension(string assetPath)
        {
            for (int i = 0; i < SupportedCharacterExtensions.Length; i++)
            {
                if (assetPath.EndsWith(SupportedCharacterExtensions[i], StringComparison.OrdinalIgnoreCase))
                {
                    return true;
                }
            }

            return false;
        }

        private static bool HasRequiredHumanoidUpperBodyBones(GameObject asset, out Animator animator)
        {
            animator = null;
            if (asset == null)
            {
                return false;
            }

            animator = asset.GetComponentInChildren<Animator>(includeInactive: true);
            if (animator == null || !animator.isHuman)
            {
                return false;
            }

            return animator.GetBoneTransform(HumanBodyBones.Hips) != null &&
                   animator.GetBoneTransform(HumanBodyBones.Spine) != null &&
                   animator.GetBoneTransform(HumanBodyBones.Chest) != null &&
                   animator.GetBoneTransform(HumanBodyBones.Neck) != null &&
                   animator.GetBoneTransform(HumanBodyBones.Head) != null &&
                   animator.GetBoneTransform(HumanBodyBones.LeftUpperArm) != null &&
                   animator.GetBoneTransform(HumanBodyBones.RightUpperArm) != null;
        }

        private static bool TryInstantiateAndPrepareCharacter(
            Transform parent,
            string assetPath,
            out GameObject instance,
            out Animator animator,
            out Vector3 headWorldPos)
        {
            instance = null;
            animator = null;
            headWorldPos = new Vector3(0.0f, 1.43f, 0.0f);

            GameObject asset = AssetDatabase.LoadAssetAtPath<GameObject>(assetPath);
            if (!HasRequiredHumanoidUpperBodyBones(asset, out _))
            {
                return false;
            }

            instance = PrefabUtility.InstantiatePrefab(asset, parent) as GameObject;
            if (instance == null)
            {
                instance = UnityEngine.Object.Instantiate(asset, parent);
            }

            if (instance == null)
            {
                return false;
            }

            instance.name = "BabinskiStudioCharacter";
            instance.transform.localPosition = Vector3.zero;
            instance.transform.localRotation = Quaternion.identity;
            instance.transform.localScale = Vector3.one;

            if (!HasRequiredHumanoidUpperBodyBones(instance, out animator))
            {
                UnityEngine.Object.DestroyImmediate(instance);
                instance = null;
                return false;
            }

            CharacterRestPoseUtility.DisableConflictingThirdPartyLookAt(instance);
            CharacterRestPoseUtility.ApplyRelaxedStandingArmPose(animator);

            Transform leftUpperArm = animator.GetBoneTransform(HumanBodyBones.LeftUpperArm);
            Transform rightUpperArm = animator.GetBoneTransform(HumanBodyBones.RightUpperArm);
            float shoulderSpan = Vector3.Distance(leftUpperArm.position, rightUpperArm.position);
            if (TryComputeNonHairBounds(instance, out Bounds bodyBounds))
            {
                // 細身アニメ素体（例: VRoid 初期肩幅 0.17〜0.244m）を cm/mm 事故と誤認しない範囲でのみ最小等方スケール補正
                if (shoulderSpan >= 0.17f && shoulderSpan < 0.245f && bodyBounds.size.y > 0.1f)
                {
                    float targetShoulderSpan = 0.248f;
                    float scaleFactor = Mathf.Min(targetShoulderSpan / shoulderSpan, 1.93f / bodyBounds.size.y);
                    float scaledHeight = bodyBounds.size.y * scaleFactor;
                    float scaledShoulder = shoulderSpan * scaleFactor;
                    if (scaledShoulder >= 0.241f && scaledHeight >= 1.40f && scaledHeight <= 1.94f)
                    {
                        instance.transform.localScale = Vector3.one * scaleFactor;
                        Debug.Log($"[Babinski Studio Setup] Applied petite anime uniform scale {scaleFactor:F3} (shoulderSpan {shoulderSpan:F3} -> {scaledShoulder:F3} m, height {bodyBounds.size.y:F3} -> {scaledHeight:F3} m).");
                        TryComputeNonHairBounds(instance, out bodyBounds);
                    }
                    else
                    {
                        Debug.LogWarning($"[Babinski Studio Setup] Skipped petite anime scale (shoulderSpan={shoulderSpan:F3} m, height={bodyBounds.size.y:F3} m, proposedScale={scaleFactor:F3}, scaledShoulder={scaledShoulder:F3} m, scaledHeight={scaledHeight:F3} m).");
                    }
                }

                if (Mathf.Abs(bodyBounds.min.y) > 0.002f && Mathf.Abs(bodyBounds.min.y) < 0.5f)
                {
                    instance.transform.position -= new Vector3(0.0f, bodyBounds.min.y, 0.0f);
                }
            }

            Transform headBone = animator.GetBoneTransform(HumanBodyBones.Head);
            if (headBone != null)
            {
                headWorldPos = headBone.position;
            }

            return true;
        }

        private static bool TryComputeNonHairBounds(GameObject root, out Bounds combinedBounds)
        {
            combinedBounds = default;
            bool hasBounds = false;
            Renderer[] renderers = root.GetComponentsInChildren<Renderer>(includeInactive: true);
            for (int i = 0; i < renderers.Length; i++)
            {
                Renderer r = renderers[i];
                if (r == null || !r.enabled || Hs2CharacterRigBinding.IsLegacyHairRenderer(r))
                {
                    continue;
                }

                Bounds b = r.bounds;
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

            return hasBounds;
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
