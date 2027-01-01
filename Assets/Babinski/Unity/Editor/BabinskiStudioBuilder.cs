using System;
using System.Globalization;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// Windows スタンドアロン（BabinskiStudio.exe）ビルド設定。
    /// </summary>
    public struct StandaloneBuildOptions
    {
        public string OutputDirectory;
        public string ExecutableName;
        public string SceneAssetPath;
        public int WindowWidth;
        public int WindowHeight;

        public static StandaloneBuildOptions Default => new StandaloneBuildOptions
        {
            OutputDirectory = "Builds/Windows",
            ExecutableName = "BabinskiStudio.exe",
            SceneAssetPath = BabinskiStudioSceneSetup.DefaultVerificationScenePath,
            WindowWidth = 1280,
            WindowHeight = 720
        };
    }

    /// <summary>
    /// URP 17 自動構成・検証シーン生成・Windows 64-bit スタンドアロン .exe ビルドをワンコマンドで実行するエディタユーティリティ。
    /// </summary>
    public static class BabinskiStudioBuilder
    {
        [MenuItem("Babinski/Studio/Build Windows Standalone (.exe)")]
        public static void BuildWindowsStandaloneMenu()
        {
            bool ok = BuildWindowsStandalone(StandaloneBuildOptions.Default);
            if (!ok)
            {
                Debug.LogError("[Babinski Build] Windows standalone build failed.");
            }
        }

        /// <summary>
        /// Unity CLI エントリポイント:
        /// Unity.exe -batchmode -projectPath . -executeMethod Babinski.Unity.Editor.BabinskiStudioBuilder.BuildWindowsStandalone
        /// </summary>
        public static void BuildWindowsStandalone()
        {
            StandaloneBuildOptions opts = ParseBuildArgs(Environment.GetCommandLineArgs());
            bool ok = BuildWindowsStandalone(opts);
            if (Application.isBatchMode)
            {
                EditorApplication.Exit(ok ? 0 : 1);
            }
        }

        public static StandaloneBuildOptions ParseBuildArgs(string[] args)
        {
            StandaloneBuildOptions opts = StandaloneBuildOptions.Default;
            if (args == null || args.Length == 0)
            {
                return opts;
            }

            for (int i = 0; i < args.Length; i++)
            {
                string raw = args[i];
                if (string.IsNullOrEmpty(raw) || raw[0] != '-')
                {
                    continue;
                }

                string key;
                string value = null;
                int eq = raw.IndexOf('=');
                if (eq > 0)
                {
                    key = raw.Substring(0, eq);
                    value = raw.Substring(eq + 1);
                }
                else
                {
                    key = raw;
                }

                bool isOutDir = key.Equals("-babinskiBuildOutDir", StringComparison.OrdinalIgnoreCase);
                bool isExeName = !isOutDir && key.Equals("-babinskiExeName", StringComparison.OrdinalIgnoreCase);
                bool isScenePath = !isOutDir && !isExeName && key.Equals("-babinskiScenePath", StringComparison.OrdinalIgnoreCase);
                bool isWidth = !isOutDir && !isExeName && !isScenePath && key.Equals("-babinskiWidth", StringComparison.OrdinalIgnoreCase);
                bool isHeight = !isOutDir && !isExeName && !isScenePath && !isWidth && key.Equals("-babinskiHeight", StringComparison.OrdinalIgnoreCase);

                if (!isOutDir && !isExeName && !isScenePath && !isWidth && !isHeight)
                {
                    continue;
                }

                if (value == null && i + 1 < args.Length && !string.IsNullOrEmpty(args[i + 1]) && args[i + 1][0] != '-')
                {
                    value = args[++i];
                }

                if (string.IsNullOrWhiteSpace(value))
                {
                    continue;
                }

                if (isOutDir)
                {
                    opts.OutputDirectory = value.Trim();
                }
                else if (isExeName)
                {
                    string trimmed = value.Trim();
                    opts.ExecutableName = trimmed.EndsWith(".exe", StringComparison.OrdinalIgnoreCase)
                        ? trimmed
                        : trimmed + ".exe";
                }
                else if (isScenePath)
                {
                    opts.SceneAssetPath = value.Trim();
                }
                else if (isWidth && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int w))
                {
                    opts.WindowWidth = Mathf.Clamp(w, 640, 3840);
                }
                else if (isHeight && int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int h))
                {
                    opts.WindowHeight = Mathf.Clamp(h, 480, 2160);
                }
            }

            return opts;
        }

        public static bool BuildWindowsStandalone(StandaloneBuildOptions options)
        {
            BabinskiStudioUrpSetup.UrpSetupResult urpResult =
                BabinskiStudioUrpSetup.EnsureUrpPipelineConfigured(ensureLinearColorSpace: true);
            if (!urpResult.Success)
            {
                Debug.LogError(urpResult.SummaryMessage);
                return false;
            }

            Debug.Log(urpResult.SummaryMessage);

            BabinskiStudioSceneSetup.SceneSetupResult sceneResult =
                BabinskiStudioSceneSetup.CreateAndWireVerificationScene(
                    saveScenePath: options.SceneAssetPath,
                    enableGpuPipeline: true);
            if (!sceneResult.Success)
            {
                Debug.LogError(sceneResult.SummaryMessage);
                return false;
            }

            Debug.Log(sceneResult.SummaryMessage);

            string outDir = string.IsNullOrWhiteSpace(options.OutputDirectory)
                ? StandaloneBuildOptions.Default.OutputDirectory
                : options.OutputDirectory;
            string exeName = string.IsNullOrWhiteSpace(options.ExecutableName)
                ? StandaloneBuildOptions.Default.ExecutableName
                : options.ExecutableName;
            if (!exeName.EndsWith(".exe", StringComparison.OrdinalIgnoreCase))
            {
                exeName += ".exe";
            }

            Directory.CreateDirectory(outDir);
            string fullExePath = Path.GetFullPath(Path.Combine(outDir, exeName));

            PlayerSettings.productName = "Babinski Studio";
            PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
            PlayerSettings.defaultIsNativeResolution = false;
            PlayerSettings.defaultScreenWidth = Mathf.Clamp(options.WindowWidth, 640, 3840);
            PlayerSettings.defaultScreenHeight = Mathf.Clamp(options.WindowHeight, 480, 2160);
            PlayerSettings.resizableWindow = true;
            PlayerSettings.runInBackground = true;

            BuildPlayerOptions buildPlayerOptions = new BuildPlayerOptions
            {
                scenes = new[] { options.SceneAssetPath },
                locationPathName = fullExePath,
                target = BuildTarget.StandaloneWindows64,
                options = BuildOptions.None
            };

            BuildReport report = BuildPipeline.BuildPlayer(buildPlayerOptions);
            BuildSummary summary = report.summary;
            bool ok = summary.result == BuildResult.Succeeded && File.Exists(fullExePath);

            Debug.Log(
                $"[Babinski Build] result={summary.result}, errors={summary.totalErrors}, warnings={summary.totalWarnings}, sizeBytes={summary.totalSize}, timeSec={summary.totalTime.TotalSeconds:F2}, exe='{fullExePath}'.");
            return ok;
        }
    }
}
