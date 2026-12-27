using System;
using System.Collections.Generic;
using System.IO;
using System.Text;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// <see cref="StudioPreset"/> JSON ファイルの安全な保存・読込・一覧取得ユーティリティ（Pure C# / UnityEngine 非依存）。
    /// - ディレクトリ閉じ込め（<see cref="ResolveSafePresetPath"/>）によるパストラバーサル・Windows 予約名・非 .json 拡張子拒否。
    /// - UTF-8 (BOM なし) 一時ファイル書込→原子的置換による途中破損防止。
    /// - 読込サイズ上限（1 MiB）チェック（ストリーム実読込で TOCTOU 対策）。
    /// </summary>
    public static class StudioPresetFileStore
    {
        public const string PresetExtension = ".json";
        public const long MaxPresetFileBytes = 1024L * 1024L;

        private static readonly UTF8Encoding Utf8NoBom = new UTF8Encoding(encoderShouldEmitUTF8Identifier: false, throwOnInvalidBytes: true);

        private static readonly HashSet<string> WindowsReservedNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
        {
            "CON", "PRN", "AUX", "NUL",
            "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
            "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
        };

        /// <summary>
        /// 指定ベースディレクトリ配下の安全なプリセット JSON パスを解決する。
        /// パストラバーサル（..）・絶対パス・サブディレクトリ区切り・予約デバイス名・非 .json 拡張子を拒否する。
        /// </summary>
        public static bool ResolveSafePresetPath(
            string baseDirectory,
            string presetNameOrFileName,
            out string resolvedFullPath,
            out string error)
        {
            resolvedFullPath = string.Empty;
            error = string.Empty;

            if (string.IsNullOrWhiteSpace(baseDirectory))
            {
                error = "Base directory path is empty.";
                return false;
            }

            if (string.IsNullOrWhiteSpace(presetNameOrFileName))
            {
                error = "Preset file name is empty.";
                return false;
            }

            if (presetNameOrFileName.EndsWith(" ", StringComparison.Ordinal) ||
                presetNameOrFileName.EndsWith(".", StringComparison.Ordinal))
            {
                error = "Preset file name must not end with trailing whitespace or dot.";
                return false;
            }

            string rawName = presetNameOrFileName.Trim();
            if (Path.IsPathRooted(rawName) ||
                rawName.IndexOf('/') >= 0 ||
                rawName.IndexOf('\\') >= 0 ||
                rawName.Contains(".."))
            {
                error = $"Preset file name must be a single file name without directory separators or traversal: '{presetNameOrFileName}'.";
                return false;
            }

            for (int i = 0; i < rawName.Length; i++)
            {
                char ch = rawName[i];
                if (ch < 0x20 || ch == '<' || ch == '>' || ch == ':' || ch == '"' || ch == '|' || ch == '?' || ch == '*')
                {
                    error = $"Preset file name contains invalid character at index {i}.";
                    return false;
                }
            }

            string ext = Path.GetExtension(rawName);
            string fileName;
            if (string.IsNullOrEmpty(ext))
            {
                fileName = rawName + PresetExtension;
            }
            else if (ext.Equals(PresetExtension, StringComparison.OrdinalIgnoreCase))
            {
                fileName = rawName;
            }
            else
            {
                error = $"Preset file extension must be '{PresetExtension}' (got '{ext}').";
                return false;
            }

            string stem = Path.GetFileNameWithoutExtension(fileName);
            if (string.IsNullOrWhiteSpace(stem) || stem == "." || stem == "..")
            {
                error = "Preset file name stem is empty or invalid.";
                return false;
            }

            // Windows は "CON.foo.json" のような先頭ドット前トークンもデバイス予約名として扱うため先頭セグメントを検査する
            int firstDot = stem.IndexOf('.');
            string leadingToken = (firstDot >= 0 ? stem.Substring(0, firstDot) : stem).TrimEnd();
            if (WindowsReservedNames.Contains(stem) || WindowsReservedNames.Contains(leadingToken))
            {
                error = $"Preset file name '{stem}' is a reserved OS device name.";
                return false;
            }

            string fullBase;
            string fullTarget;
            try
            {
                fullBase = Path.GetFullPath(baseDirectory.Trim());
                fullTarget = Path.GetFullPath(Path.Combine(fullBase, fileName));
            }
            catch (Exception ex)
            {
                error = $"Invalid preset path: {ex.Message}";
                return false;
            }

            string baseWithSep = fullBase.EndsWith(Path.DirectorySeparatorChar.ToString(), StringComparison.Ordinal) ||
                                 fullBase.EndsWith(Path.AltDirectorySeparatorChar.ToString(), StringComparison.Ordinal)
                ? fullBase
                : fullBase + Path.DirectorySeparatorChar;

            StringComparison pathComparison = Path.DirectorySeparatorChar == '\\'
                ? StringComparison.OrdinalIgnoreCase
                : StringComparison.Ordinal;

            if (!fullTarget.StartsWith(baseWithSep, pathComparison))
            {
                error = "Resolved preset path escaped the base directory.";
                return false;
            }

            resolvedFullPath = fullTarget;
            return true;
        }

        /// <summary>
        /// 指定ディレクトリ配下へ安全なファイル名解決つきでプリセットを原子的に保存する。
        /// </summary>
        public static bool SaveToDirectory(
            string baseDirectory,
            string presetNameOrFileName,
            in StudioPreset preset,
            out string savedFullPath,
            out StudioPresetValidationResult validation,
            bool validateBeforeSave = true,
            bool prettyPrint = true)
        {
            savedFullPath = string.Empty;
            if (!ResolveSafePresetPath(baseDirectory, presetNameOrFileName, out string targetPath, out string pathError))
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", pathError);
                return false;
            }

            if (!SaveToFile(targetPath, preset, out validation, validateBeforeSave, prettyPrint))
            {
                return false;
            }

            savedFullPath = targetPath;
            return true;
        }

        /// <summary>
        /// 指定 .json パスへプリセットを UTF-8 (BOM なし)・一時ファイル経由で原子的に保存する。
        /// </summary>
        public static bool SaveToFile(
            string filePath,
            in StudioPreset preset,
            out StudioPresetValidationResult validation,
            bool validateBeforeSave = true,
            bool prettyPrint = true)
        {
            if (string.IsNullOrWhiteSpace(filePath))
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", "Target preset file path is empty.");
                return false;
            }

            string fullPath;
            try
            {
                fullPath = Path.GetFullPath(filePath.Trim());
            }
            catch (Exception ex)
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", $"Invalid target file path: {ex.Message}");
                return false;
            }

            if (!fullPath.EndsWith(PresetExtension, StringComparison.OrdinalIgnoreCase))
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", $"Preset file path must end with '{PresetExtension}'.");
                return false;
            }

            if (Directory.Exists(fullPath))
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", $"Target path is a directory: '{fullPath}'.");
                return false;
            }

            if (!StudioPresetJsonSerializer.TrySerialize(preset, out string json, out validation, validateBeforeSave, prettyPrint))
            {
                return false;
            }

            string tempPath = string.Empty;
            try
            {
                string dir = Path.GetDirectoryName(fullPath);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }

                tempPath = fullPath + "." + Guid.NewGuid().ToString("N") + ".tmp";
                File.WriteAllText(tempPath, json, Utf8NoBom);

                if (File.Exists(fullPath))
                {
                    File.Replace(tempPath, fullPath, destinationBackupFileName: null);
                }
                else
                {
                    File.Move(tempPath, fullPath);
                }

                tempPath = string.Empty;
                return true;
            }
            catch (Exception ex)
            {
                validation.AddError("io", $"Failed to save preset file '{fullPath}': {ex.Message}");
                return false;
            }
            finally
            {
                if (!string.IsNullOrEmpty(tempPath) && File.Exists(tempPath))
                {
                    try
                    {
                        File.Delete(tempPath);
                    }
                    catch
                    {
                        // 一時ファイル削除失敗は元の結果を上書きしない
                    }
                }
            }
        }

        /// <summary>
        /// 指定ディレクトリ配下の安全なファイル名からプリセットを読み込み・検証・復元する。
        /// </summary>
        public static bool TryLoadFromDirectory(
            string baseDirectory,
            string presetNameOrFileName,
            out StudioPreset preset,
            out StudioPresetValidationResult validation,
            bool strictValidation = true)
        {
            preset = StudioPreset.Default;
            if (!ResolveSafePresetPath(baseDirectory, presetNameOrFileName, out string targetPath, out string pathError))
            {
                validation = new StudioPresetValidationResult();
                validation.AddError("path", pathError);
                return false;
            }

            return TryLoadFromFile(targetPath, out preset, out validation, strictValidation);
        }

        /// <summary>
        /// 指定 .json ファイルからプリセットを読み込み・検証・復元する（ストリーム実読込で上限バイト数を厳守）。
        /// </summary>
        public static bool TryLoadFromFile(
            string filePath,
            out StudioPreset preset,
            out StudioPresetValidationResult validation,
            bool strictValidation = true)
        {
            preset = StudioPreset.Default;
            validation = new StudioPresetValidationResult();

            if (string.IsNullOrWhiteSpace(filePath))
            {
                validation.AddError("path", "Preset file path is empty.");
                return false;
            }

            string fullPath;
            try
            {
                fullPath = Path.GetFullPath(filePath.Trim());
            }
            catch (Exception ex)
            {
                validation.AddError("path", $"Invalid preset file path: {ex.Message}");
                return false;
            }

            if (!fullPath.EndsWith(PresetExtension, StringComparison.OrdinalIgnoreCase))
            {
                validation.AddError("path", $"Preset file path must end with '{PresetExtension}'.");
                return false;
            }

            if (!File.Exists(fullPath))
            {
                validation.AddError("io", $"Preset file not found: '{fullPath}'.");
                return false;
            }

            string json;
            try
            {
                using FileStream stream = new FileStream(fullPath, FileMode.Open, FileAccess.Read, FileShare.Read);
                using MemoryStream buffer = new MemoryStream();
                byte[] chunk = new byte[8192];
                long totalRead = 0;
                int read;
                while ((read = stream.Read(chunk, 0, chunk.Length)) > 0)
                {
                    totalRead += read;
                    if (totalRead > MaxPresetFileBytes)
                    {
                        validation.AddError("io", $"Preset file size exceeds maximum allowed ({MaxPresetFileBytes} bytes).");
                        return false;
                    }

                    buffer.Write(chunk, 0, read);
                }

                byte[] bytes = buffer.ToArray();
                int offset = (bytes.Length >= 3 && bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF) ? 3 : 0;
                json = Utf8NoBom.GetString(bytes, offset, bytes.Length - offset);
            }
            catch (Exception ex)
            {
                validation.AddError("io", $"Failed to read preset file '{fullPath}': {ex.Message}");
                return false;
            }

            return StudioPresetJsonSerializer.TryDeserialize(json, out preset, out validation, strictValidation);
        }

        /// <summary>
        /// 指定ディレクトリ直下のプリセット .json ファイルパスを決定論的昇順（OrdinalIgnoreCase + Ordinal タイブレーク）で列挙する。
        /// </summary>
        public static string[] ListPresetFiles(string directory)
        {
            if (string.IsNullOrWhiteSpace(directory) || !Directory.Exists(directory))
            {
                return Array.Empty<string>();
            }

            string[] files = Directory.GetFiles(directory, "*" + PresetExtension, SearchOption.TopDirectoryOnly);
            Array.Sort(files, (a, b) =>
            {
                int ci = StringComparer.OrdinalIgnoreCase.Compare(a, b);
                return ci != 0 ? ci : StringComparer.Ordinal.Compare(a, b);
            });
            return files;
        }
    }
}
