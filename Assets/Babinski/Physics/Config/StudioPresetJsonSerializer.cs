using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Babinski.Physics.Character;
using Unity.Mathematics;

namespace Babinski.Physics.Config
{
    /// <summary>
    /// <see cref="StudioPreset"/> を RFC 8259 準拠 JSON へ決定論的にシリアライズ・厳格パース・検証・復元する
    /// 外部依存ゼロの Pure C# シリアライザ（UnityEngine / Newtonsoft / System.Text.Json 非依存）。
    ///
    /// - 浮動小数点は <c>CultureInfo.InvariantCulture</c> ＋ <c>"G9"</c>（IEEE-754 float 往復保証）で出力する。
    /// - NaN / Infinity や未対応スキーマバージョンを含むプリセットはシリアライズ時点で拒否する。
    /// - 構文エラー・重複キー・末尾トークン・ネスト深度超過・サイズ超過・型不一致・未知プロパティ（strict 時）・単独サロゲート・未来スキーマを厳密検知する。
    /// - RFC 8259 §8.1 に準拠し、文字列先頭の UTF-8 BOM (U+FEFF) を安全にスキップする。
    /// </summary>
    public static class StudioPresetJsonSerializer
    {
        public const int MaxJsonLengthChars = 1024 * 1024;
        public const int MaxNestingDepth = 32;

        private static readonly HashSet<string> KnownRootKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "schemaVersion",
            "presetName",
            "description",
            "createdUtcIso8601",
            "physics",
            "tiePlacement",
            "hairAppearance",
            "bodySdfFit"
        };

        private static readonly HashSet<string> KnownPhysicsKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "lengthMeters",
            "totalMassKg",
            "scaleMassWithLength",
            "stiffnessScale",
            "wetness",
            "activeStrandCount",
            "rodCount",
            "segmentsPerRod",
            "bodyStaticFriction",
            "bodyDynamicFriction",
            "bodySurfaceClearanceMeters",
            "enableSegmentMidpointSdfProjection",
            "hairFriction"
        };

        private static readonly HashSet<string> KnownTiePlacementKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "tieElevationDegrees",
            "tieDiskRadiusMeters",
            "enableBaseHair",
            "enableHairTie"
        };

        private static readonly HashSet<string> KnownHairAppearanceKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "baseColor",
            "tipColor",
            "primarySpecColor",
            "secondarySpecColor",
            "transmissionColor",
            "hairTieColor",
            "minPixelWidth",
            "opacity"
        };

        private static readonly HashSet<string> KnownBodySdfFitKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "smoothMinK",
            "headLocalCenter",
            "headRadii",
            "tieSurfaceMarginMeters",
            "neckRadius",
            "neckMinHalfLength",
            "clavicleInnerRadius",
            "clavicleOuterRadius",
            "clavicleVerticalOffset",
            "clavicleBackOffset",
            "upperTorsoLocalOffset",
            "upperTorsoRadii",
            "lowerTorsoRadius",
            "lowerTorsoHalfLength",
            "upperArmRadius",
            "defaultUpperArmLength",
            "includeUpperBackScapula",
            "upperBackLocalOffset",
            "upperBackRadii",
            "includePelvisHip",
            "pelvisLocalOffset",
            "pelvisRadii"
        };

        private static readonly HashSet<string> KnownFloat3Keys = new HashSet<string>(StringComparer.Ordinal)
        {
            "x",
            "y",
            "z"
        };

        private static readonly HashSet<string> KnownColorKeys = new HashSet<string>(StringComparer.Ordinal)
        {
            "r",
            "g",
            "b",
            "a"
        };

        /// <summary>
        /// プリセットを JSON 文字列へシリアライズする。失敗時は <see cref="InvalidOperationException"/> を送出する。
        /// </summary>
        public static string Serialize(
            in StudioPreset preset,
            bool validateBeforeSerialize = true,
            bool prettyPrint = true)
        {
            if (!TrySerialize(preset, out string json, out StudioPresetValidationResult validation, validateBeforeSerialize, prettyPrint))
            {
                throw new InvalidOperationException(validation.SummaryMessage);
            }

            return json;
        }

        /// <summary>
        /// プリセットを JSON 文字列へシリアライズする。
        /// validateBeforeSerialize=true（既定）時は全 SI レンジ検証を行い、
        /// false 時も <see cref="StudioPreset.SchemaVersion"/> の一致と非有限値（NaN/Inf）は必ず拒否する。
        /// </summary>
        public static bool TrySerialize(
            in StudioPreset preset,
            out string json,
            out StudioPresetValidationResult validation,
            bool validateBeforeSerialize = true,
            bool prettyPrint = true)
        {
            json = string.Empty;
            validation = validateBeforeSerialize
                ? StudioPresetValidator.Validate(preset)
                : ValidateSchemaAndFiniteOnly(preset);

            if (!validation.IsValid)
            {
                return false;
            }

            JsonWriter w = new JsonWriter(prettyPrint);
            w.BeginObject();

            w.WriteKey("schemaVersion");
            w.WriteInt(preset.SchemaVersion);

            w.WriteKey("presetName");
            w.WriteString(preset.PresetName ?? string.Empty);

            w.WriteKey("description");
            w.WriteString(preset.Description ?? string.Empty);

            w.WriteKey("createdUtcIso8601");
            w.WriteString(preset.CreatedUtcIso8601 ?? string.Empty);

            // physics
            w.WriteKey("physics");
            WritePhysics(w, preset.Physics);

            // tiePlacement
            w.WriteKey("tiePlacement");
            WriteTiePlacement(w, preset.TiePlacement);

            // hairAppearance
            w.WriteKey("hairAppearance");
            WriteHairAppearance(w, preset.HairAppearance);

            // bodySdfFit
            w.WriteKey("bodySdfFit");
            WriteBodySdfFit(w, preset.BodySdfFit);

            w.EndObject();
            json = w.ToString();
            return true;
        }

        /// <summary>
        /// JSON 文字列から <see cref="StudioPreset"/> をパース・検証・復元する。
        /// strictValidation=true（既定）: 欠落フィールド・未知プロパティ・SI レンジ外をエラーとして false を返す。
        /// strictValidation=false: 構文・スキーマバージョン・型が正しければ、未知プロパティを警告無視・欠落フィールドを既定値補完・
        /// 範囲外値を <see cref="StudioPreset.Sanitized"/> で救済しつつ警告を記録して true を返す。
        /// </summary>
        public static bool TryDeserialize(
            string json,
            out StudioPreset preset,
            out StudioPresetValidationResult validation,
            bool strictValidation = true)
        {
            preset = StudioPreset.Default;
            validation = new StudioPresetValidationResult();

            if (string.IsNullOrWhiteSpace(json))
            {
                validation.ParseFailed = true;
                validation.AddError("$", "JSON input is empty.");
                return false;
            }

            if (json.Length > MaxJsonLengthChars)
            {
                validation.ParseFailed = true;
                validation.AddError("$", $"JSON length ({json.Length}) exceeds maximum allowed ({MaxJsonLengthChars}).");
                return false;
            }

            StrictJsonParser parser = new StrictJsonParser(json);
            if (!parser.TryParseRoot(out JsonValue root, out string parseError))
            {
                validation.ParseFailed = true;
                validation.AddError("$", parseError);
                return false;
            }

            if (root.Kind != JsonValueKind.Object)
            {
                validation.ParseFailed = true;
                validation.AddError("$", "Root JSON value must be an object.");
                return false;
            }

            StudioPreset parsed = StudioPreset.Default;
            Dictionary<string, JsonValue> rootObj = root.ObjectValue;

            // schemaVersion は strict / lenient 問わず必須かつ一致を要求（未来スキーマの誤読込防止）
            if (!TryReadInt(rootObj, "schemaVersion", "schemaVersion", validation, required: true, out int schemaVersion))
            {
                return false;
            }

            parsed.SchemaVersion = schemaVersion;
            if (schemaVersion != StudioPreset.CurrentSchemaVersion)
            {
                validation.AddError(
                    "schemaVersion",
                    $"Unsupported schemaVersion {schemaVersion} (expected {StudioPreset.CurrentSchemaVersion}).");
                return false;
            }

            CheckUnknownProperties(rootObj, KnownRootKeys, string.Empty, validation, strictValidation);

            if (rootObj.TryGetValue("presetName", out JsonValue nameNode))
            {
                if (nameNode.Kind != JsonValueKind.String)
                {
                    validation.AddError("presetName", "Expected string value.");
                }
                else
                {
                    parsed.PresetName = nameNode.StringValue;
                }
            }

            if (rootObj.TryGetValue("description", out JsonValue descNode))
            {
                if (descNode.Kind != JsonValueKind.String)
                {
                    validation.AddError("description", "Expected string value.");
                }
                else
                {
                    parsed.Description = descNode.StringValue;
                }
            }

            if (rootObj.TryGetValue("createdUtcIso8601", out JsonValue createdNode))
            {
                if (createdNode.Kind != JsonValueKind.String)
                {
                    validation.AddError("createdUtcIso8601", "Expected string value.");
                }
                else
                {
                    parsed.CreatedUtcIso8601 = createdNode.StringValue;
                }
            }

            ReadPhysicsSection(rootObj, ref parsed.Physics, validation, strictValidation);
            ReadTiePlacementSection(rootObj, ref parsed.TiePlacement, validation, strictValidation);
            ReadHairAppearanceSection(rootObj, ref parsed.HairAppearance, validation, strictValidation);
            ReadBodySdfFitSection(rootObj, ref parsed.BodySdfFit, validation, strictValidation);

            // 型不一致・必須欠落・未知プロパティ（strict 時）があればここで終了
            if (!validation.IsValid)
            {
                return false;
            }

            if (strictValidation)
            {
                StudioPresetValidator.ValidateInto(parsed, validation);
                if (!validation.IsValid)
                {
                    return false;
                }

                preset = parsed;
                return true;
            }

            // lenient モード: 範囲外値は警告として記録しつつ Sanitized() で安全域へ復元する
            StudioPresetValidationResult rangeCheck = StudioPresetValidator.Validate(parsed);
            for (int i = 0; i < rangeCheck.Issues.Count; i++)
            {
                StudioPresetValidationIssue issue = rangeCheck.Issues[i];
                validation.AddWarning(issue.Path, issue.Message + " (sanitized to valid range)");
            }

            preset = parsed.Sanitized();
            return true;
        }

        private static StudioPresetValidationResult ValidateSchemaAndFiniteOnly(in StudioPreset preset)
        {
            StudioPresetValidationResult res = new StudioPresetValidationResult();
            if (preset.SchemaVersion != StudioPreset.CurrentSchemaVersion)
            {
                res.AddError(
                    "schemaVersion",
                    $"Unsupported schemaVersion {preset.SchemaVersion} (expected {StudioPreset.CurrentSchemaVersion}).");
            }

            CheckFinite(res, "physics.lengthMeters", preset.Physics.LengthMeters);
            CheckFinite(res, "physics.totalMassKg", preset.Physics.TotalMassKg);
            CheckFinite(res, "physics.stiffnessScale", preset.Physics.StiffnessScale);
            CheckFinite(res, "physics.wetness", preset.Physics.Wetness);
            CheckFinite(res, "physics.bodyStaticFriction", preset.Physics.BodyStaticFriction);
            CheckFinite(res, "physics.bodyDynamicFriction", preset.Physics.BodyDynamicFriction);
            CheckFinite(res, "physics.bodySurfaceClearanceMeters", preset.Physics.BodySurfaceClearanceMeters);
            CheckFinite(res, "physics.hairFriction", preset.Physics.HairFriction);

            CheckFinite(res, "tiePlacement.tieElevationDegrees", preset.TiePlacement.TieElevationDegrees);
            CheckFinite(res, "tiePlacement.tieDiskRadiusMeters", preset.TiePlacement.TieDiskRadiusMeters);

            CheckFiniteColor(res, "hairAppearance.baseColor", preset.HairAppearance.BaseColor);
            CheckFiniteColor(res, "hairAppearance.tipColor", preset.HairAppearance.TipColor);
            CheckFiniteColor(res, "hairAppearance.primarySpecColor", preset.HairAppearance.PrimarySpecColor);
            CheckFiniteColor(res, "hairAppearance.secondarySpecColor", preset.HairAppearance.SecondarySpecColor);
            CheckFiniteColor(res, "hairAppearance.transmissionColor", preset.HairAppearance.TransmissionColor);
            CheckFiniteColor(res, "hairAppearance.hairTieColor", preset.HairAppearance.HairTieColor);
            CheckFinite(res, "hairAppearance.minPixelWidth", preset.HairAppearance.MinPixelWidth);
            CheckFinite(res, "hairAppearance.opacity", preset.HairAppearance.Opacity);

            BodySdfFitProfile s = preset.BodySdfFit;
            CheckFinite(res, "bodySdfFit.smoothMinK", s.SmoothMinK);
            CheckFiniteFloat3(res, "bodySdfFit.headLocalCenter", s.HeadLocalCenter);
            CheckFiniteFloat3(res, "bodySdfFit.headRadii", s.HeadRadii);
            CheckFinite(res, "bodySdfFit.tieSurfaceMarginMeters", s.TieSurfaceMarginMeters);
            CheckFinite(res, "bodySdfFit.neckRadius", s.NeckRadius);
            CheckFinite(res, "bodySdfFit.neckMinHalfLength", s.NeckMinHalfLength);
            CheckFinite(res, "bodySdfFit.clavicleInnerRadius", s.ClavicleInnerRadius);
            CheckFinite(res, "bodySdfFit.clavicleOuterRadius", s.ClavicleOuterRadius);
            CheckFinite(res, "bodySdfFit.clavicleVerticalOffset", s.ClavicleVerticalOffset);
            CheckFinite(res, "bodySdfFit.clavicleBackOffset", s.ClavicleBackOffset);
            CheckFiniteFloat3(res, "bodySdfFit.upperTorsoLocalOffset", s.UpperTorsoLocalOffset);
            CheckFiniteFloat3(res, "bodySdfFit.upperTorsoRadii", s.UpperTorsoRadii);
            CheckFinite(res, "bodySdfFit.lowerTorsoRadius", s.LowerTorsoRadius);
            CheckFinite(res, "bodySdfFit.lowerTorsoHalfLength", s.LowerTorsoHalfLength);
            CheckFinite(res, "bodySdfFit.upperArmRadius", s.UpperArmRadius);
            CheckFinite(res, "bodySdfFit.defaultUpperArmLength", s.DefaultUpperArmLength);
            CheckFiniteFloat3(res, "bodySdfFit.upperBackLocalOffset", s.UpperBackLocalOffset);
            CheckFiniteFloat3(res, "bodySdfFit.upperBackRadii", s.UpperBackRadii);
            CheckFiniteFloat3(res, "bodySdfFit.pelvisLocalOffset", s.PelvisLocalOffset);
            CheckFiniteFloat3(res, "bodySdfFit.pelvisRadii", s.PelvisRadii);
            return res;
        }

        private static void CheckFinite(StudioPresetValidationResult res, string path, float v)
        {
            if (!math.isfinite(v))
            {
                res.AddError(path, $"Non-finite float value ({v}) cannot be serialized to RFC 8259 JSON.");
            }
        }

        private static void CheckFiniteFloat3(StudioPresetValidationResult res, string path, float3 v)
        {
            CheckFinite(res, path + ".x", v.x);
            CheckFinite(res, path + ".y", v.y);
            CheckFinite(res, path + ".z", v.z);
        }

        private static void CheckFiniteColor(StudioPresetValidationResult res, string path, in PresetColorRgba c)
        {
            CheckFinite(res, path + ".r", c.R);
            CheckFinite(res, path + ".g", c.G);
            CheckFinite(res, path + ".b", c.B);
            CheckFinite(res, path + ".a", c.A);
        }

        private static void CheckUnknownProperties(
            Dictionary<string, JsonValue> obj,
            HashSet<string> allowedKeys,
            string sectionPath,
            StudioPresetValidationResult validation,
            bool strict)
        {
            foreach (string key in obj.Keys)
            {
                if (!allowedKeys.Contains(key))
                {
                    string path = string.IsNullOrEmpty(sectionPath) ? key : (sectionPath + "." + key);
                    if (strict)
                    {
                        validation.AddError(path, $"Unknown property '{key}' is not allowed in strict mode.");
                    }
                    else
                    {
                        validation.AddWarning(path, $"Unknown property '{key}' ignored.");
                    }
                }
            }
        }

        private static void WritePhysics(JsonWriter w, in StudioPhysicsPreset p)
        {
            w.BeginObject();
            w.WriteKey("lengthMeters"); w.WriteFloat(p.LengthMeters);
            w.WriteKey("totalMassKg"); w.WriteFloat(p.TotalMassKg);
            w.WriteKey("scaleMassWithLength"); w.WriteBool(p.ScaleMassWithLength);
            w.WriteKey("stiffnessScale"); w.WriteFloat(p.StiffnessScale);
            w.WriteKey("wetness"); w.WriteFloat(p.Wetness);
            w.WriteKey("activeStrandCount"); w.WriteInt(p.ActiveStrandCount);
            w.WriteKey("rodCount"); w.WriteInt(p.RodCount);
            w.WriteKey("segmentsPerRod"); w.WriteInt(p.SegmentsPerRod);
            w.WriteKey("bodyStaticFriction"); w.WriteFloat(p.BodyStaticFriction);
            w.WriteKey("bodyDynamicFriction"); w.WriteFloat(p.BodyDynamicFriction);
            w.WriteKey("bodySurfaceClearanceMeters"); w.WriteFloat(p.BodySurfaceClearanceMeters);
            w.WriteKey("enableSegmentMidpointSdfProjection"); w.WriteBool(p.EnableSegmentMidpointSdfProjection);
            w.WriteKey("hairFriction"); w.WriteFloat(p.HairFriction);
            w.EndObject();
        }

        private static void WriteTiePlacement(JsonWriter w, in StudioTiePlacementPreset t)
        {
            w.BeginObject();
            w.WriteKey("tieElevationDegrees"); w.WriteFloat(t.TieElevationDegrees);
            w.WriteKey("tieDiskRadiusMeters"); w.WriteFloat(t.TieDiskRadiusMeters);
            w.WriteKey("enableBaseHair"); w.WriteBool(t.EnableBaseHair);
            w.WriteKey("enableHairTie"); w.WriteBool(t.EnableHairTie);
            w.EndObject();
        }

        private static void WriteHairAppearance(JsonWriter w, in StudioHairAppearancePreset a)
        {
            w.BeginObject();
            w.WriteKey("baseColor"); WriteColor(w, a.BaseColor);
            w.WriteKey("tipColor"); WriteColor(w, a.TipColor);
            w.WriteKey("primarySpecColor"); WriteColor(w, a.PrimarySpecColor);
            w.WriteKey("secondarySpecColor"); WriteColor(w, a.SecondarySpecColor);
            w.WriteKey("transmissionColor"); WriteColor(w, a.TransmissionColor);
            w.WriteKey("hairTieColor"); WriteColor(w, a.HairTieColor);
            w.WriteKey("minPixelWidth"); w.WriteFloat(a.MinPixelWidth);
            w.WriteKey("opacity"); w.WriteFloat(a.Opacity);
            w.EndObject();
        }

        private static void WriteBodySdfFit(JsonWriter w, in BodySdfFitProfile s)
        {
            w.BeginObject();
            w.WriteKey("smoothMinK"); w.WriteFloat(s.SmoothMinK);
            w.WriteKey("headLocalCenter"); WriteFloat3(w, s.HeadLocalCenter);
            w.WriteKey("headRadii"); WriteFloat3(w, s.HeadRadii);
            w.WriteKey("tieSurfaceMarginMeters"); w.WriteFloat(s.TieSurfaceMarginMeters);
            w.WriteKey("neckRadius"); w.WriteFloat(s.NeckRadius);
            w.WriteKey("neckMinHalfLength"); w.WriteFloat(s.NeckMinHalfLength);
            w.WriteKey("clavicleInnerRadius"); w.WriteFloat(s.ClavicleInnerRadius);
            w.WriteKey("clavicleOuterRadius"); w.WriteFloat(s.ClavicleOuterRadius);
            w.WriteKey("clavicleVerticalOffset"); w.WriteFloat(s.ClavicleVerticalOffset);
            w.WriteKey("clavicleBackOffset"); w.WriteFloat(s.ClavicleBackOffset);
            w.WriteKey("upperTorsoLocalOffset"); WriteFloat3(w, s.UpperTorsoLocalOffset);
            w.WriteKey("upperTorsoRadii"); WriteFloat3(w, s.UpperTorsoRadii);
            w.WriteKey("lowerTorsoRadius"); w.WriteFloat(s.LowerTorsoRadius);
            w.WriteKey("lowerTorsoHalfLength"); w.WriteFloat(s.LowerTorsoHalfLength);
            w.WriteKey("upperArmRadius"); w.WriteFloat(s.UpperArmRadius);
            w.WriteKey("defaultUpperArmLength"); w.WriteFloat(s.DefaultUpperArmLength);
            w.WriteKey("includeUpperBackScapula"); w.WriteBool(s.IncludeUpperBackScapula);
            w.WriteKey("upperBackLocalOffset"); WriteFloat3(w, s.UpperBackLocalOffset);
            w.WriteKey("upperBackRadii"); WriteFloat3(w, s.UpperBackRadii);
            w.WriteKey("includePelvisHip"); w.WriteBool(s.IncludePelvisHip);
            w.WriteKey("pelvisLocalOffset"); WriteFloat3(w, s.PelvisLocalOffset);
            w.WriteKey("pelvisRadii"); WriteFloat3(w, s.PelvisRadii);
            w.EndObject();
        }

        private static void WriteFloat3(JsonWriter w, float3 v)
        {
            w.BeginObject(inline: true);
            w.WriteKey("x"); w.WriteFloat(v.x);
            w.WriteKey("y"); w.WriteFloat(v.y);
            w.WriteKey("z"); w.WriteFloat(v.z);
            w.EndObject(inline: true);
        }

        private static void WriteColor(JsonWriter w, in PresetColorRgba c)
        {
            w.BeginObject(inline: true);
            w.WriteKey("r"); w.WriteFloat(c.R);
            w.WriteKey("g"); w.WriteFloat(c.G);
            w.WriteKey("b"); w.WriteFloat(c.B);
            w.WriteKey("a"); w.WriteFloat(c.A);
            w.EndObject(inline: true);
        }

        private static void ReadPhysicsSection(
            Dictionary<string, JsonValue> rootObj,
            ref StudioPhysicsPreset p,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!TryGetSectionObject(rootObj, "physics", validation, strict, out Dictionary<string, JsonValue> obj))
            {
                return;
            }

            CheckUnknownProperties(obj, KnownPhysicsKeys, "physics", validation, strict);

            ReadFloatField(obj, "lengthMeters", "physics.lengthMeters", ref p.LengthMeters, validation, strict);
            ReadFloatField(obj, "totalMassKg", "physics.totalMassKg", ref p.TotalMassKg, validation, strict);
            ReadBoolField(obj, "scaleMassWithLength", "physics.scaleMassWithLength", ref p.ScaleMassWithLength, validation, strict);
            ReadFloatField(obj, "stiffnessScale", "physics.stiffnessScale", ref p.StiffnessScale, validation, strict);
            ReadFloatField(obj, "wetness", "physics.wetness", ref p.Wetness, validation, strict);
            ReadIntField(obj, "activeStrandCount", "physics.activeStrandCount", ref p.ActiveStrandCount, validation, strict);
            ReadIntField(obj, "rodCount", "physics.rodCount", ref p.RodCount, validation, strict);
            ReadIntField(obj, "segmentsPerRod", "physics.segmentsPerRod", ref p.SegmentsPerRod, validation, strict);
            ReadFloatField(obj, "bodyStaticFriction", "physics.bodyStaticFriction", ref p.BodyStaticFriction, validation, strict);
            ReadFloatField(obj, "bodyDynamicFriction", "physics.bodyDynamicFriction", ref p.BodyDynamicFriction, validation, strict);
            ReadFloatField(obj, "bodySurfaceClearanceMeters", "physics.bodySurfaceClearanceMeters", ref p.BodySurfaceClearanceMeters, validation, strict);
            ReadBoolField(obj, "enableSegmentMidpointSdfProjection", "physics.enableSegmentMidpointSdfProjection", ref p.EnableSegmentMidpointSdfProjection, validation, strict);
            ReadFloatField(obj, "hairFriction", "physics.hairFriction", ref p.HairFriction, validation, strict);
        }

        private static void ReadTiePlacementSection(
            Dictionary<string, JsonValue> rootObj,
            ref StudioTiePlacementPreset t,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!TryGetSectionObject(rootObj, "tiePlacement", validation, strict, out Dictionary<string, JsonValue> obj))
            {
                return;
            }

            CheckUnknownProperties(obj, KnownTiePlacementKeys, "tiePlacement", validation, strict);

            ReadFloatField(obj, "tieElevationDegrees", "tiePlacement.tieElevationDegrees", ref t.TieElevationDegrees, validation, strict);
            ReadFloatField(obj, "tieDiskRadiusMeters", "tiePlacement.tieDiskRadiusMeters", ref t.TieDiskRadiusMeters, validation, strict);
            ReadBoolField(obj, "enableBaseHair", "tiePlacement.enableBaseHair", ref t.EnableBaseHair, validation, strict);
            ReadBoolField(obj, "enableHairTie", "tiePlacement.enableHairTie", ref t.EnableHairTie, validation, strict);
        }

        private static void ReadHairAppearanceSection(
            Dictionary<string, JsonValue> rootObj,
            ref StudioHairAppearancePreset a,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!TryGetSectionObject(rootObj, "hairAppearance", validation, strict, out Dictionary<string, JsonValue> obj))
            {
                return;
            }

            CheckUnknownProperties(obj, KnownHairAppearanceKeys, "hairAppearance", validation, strict);

            ReadColorField(obj, "baseColor", "hairAppearance.baseColor", ref a.BaseColor, validation, strict);
            ReadColorField(obj, "tipColor", "hairAppearance.tipColor", ref a.TipColor, validation, strict);
            ReadColorField(obj, "primarySpecColor", "hairAppearance.primarySpecColor", ref a.PrimarySpecColor, validation, strict);
            ReadColorField(obj, "secondarySpecColor", "hairAppearance.secondarySpecColor", ref a.SecondarySpecColor, validation, strict);
            ReadColorField(obj, "transmissionColor", "hairAppearance.transmissionColor", ref a.TransmissionColor, validation, strict);
            ReadColorField(obj, "hairTieColor", "hairAppearance.hairTieColor", ref a.HairTieColor, validation, strict);
            ReadFloatField(obj, "minPixelWidth", "hairAppearance.minPixelWidth", ref a.MinPixelWidth, validation, strict);
            ReadFloatField(obj, "opacity", "hairAppearance.opacity", ref a.Opacity, validation, strict);
        }

        private static void ReadBodySdfFitSection(
            Dictionary<string, JsonValue> rootObj,
            ref BodySdfFitProfile s,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!TryGetSectionObject(rootObj, "bodySdfFit", validation, strict, out Dictionary<string, JsonValue> obj))
            {
                return;
            }

            CheckUnknownProperties(obj, KnownBodySdfFitKeys, "bodySdfFit", validation, strict);

            ReadFloatField(obj, "smoothMinK", "bodySdfFit.smoothMinK", ref s.SmoothMinK, validation, strict);
            ReadFloat3Field(obj, "headLocalCenter", "bodySdfFit.headLocalCenter", ref s.HeadLocalCenter, validation, strict);
            ReadFloat3Field(obj, "headRadii", "bodySdfFit.headRadii", ref s.HeadRadii, validation, strict);
            ReadFloatField(obj, "tieSurfaceMarginMeters", "bodySdfFit.tieSurfaceMarginMeters", ref s.TieSurfaceMarginMeters, validation, strict);
            ReadFloatField(obj, "neckRadius", "bodySdfFit.neckRadius", ref s.NeckRadius, validation, strict);
            ReadFloatField(obj, "neckMinHalfLength", "bodySdfFit.neckMinHalfLength", ref s.NeckMinHalfLength, validation, strict);
            ReadFloatField(obj, "clavicleInnerRadius", "bodySdfFit.clavicleInnerRadius", ref s.ClavicleInnerRadius, validation, strict);
            ReadFloatField(obj, "clavicleOuterRadius", "bodySdfFit.clavicleOuterRadius", ref s.ClavicleOuterRadius, validation, strict);
            ReadFloatField(obj, "clavicleVerticalOffset", "bodySdfFit.clavicleVerticalOffset", ref s.ClavicleVerticalOffset, validation, strict);
            ReadFloatField(obj, "clavicleBackOffset", "bodySdfFit.clavicleBackOffset", ref s.ClavicleBackOffset, validation, strict);
            ReadFloat3Field(obj, "upperTorsoLocalOffset", "bodySdfFit.upperTorsoLocalOffset", ref s.UpperTorsoLocalOffset, validation, strict);
            ReadFloat3Field(obj, "upperTorsoRadii", "bodySdfFit.upperTorsoRadii", ref s.UpperTorsoRadii, validation, strict);
            ReadFloatField(obj, "lowerTorsoRadius", "bodySdfFit.lowerTorsoRadius", ref s.LowerTorsoRadius, validation, strict);
            ReadFloatField(obj, "lowerTorsoHalfLength", "bodySdfFit.lowerTorsoHalfLength", ref s.LowerTorsoHalfLength, validation, strict);
            ReadFloatField(obj, "upperArmRadius", "bodySdfFit.upperArmRadius", ref s.UpperArmRadius, validation, strict);
            ReadFloatField(obj, "defaultUpperArmLength", "bodySdfFit.defaultUpperArmLength", ref s.DefaultUpperArmLength, validation, strict);
            ReadBoolField(obj, "includeUpperBackScapula", "bodySdfFit.includeUpperBackScapula", ref s.IncludeUpperBackScapula, validation, strict);
            ReadFloat3Field(obj, "upperBackLocalOffset", "bodySdfFit.upperBackLocalOffset", ref s.UpperBackLocalOffset, validation, strict);
            ReadFloat3Field(obj, "upperBackRadii", "bodySdfFit.upperBackRadii", ref s.UpperBackRadii, validation, strict);
            ReadBoolField(obj, "includePelvisHip", "bodySdfFit.includePelvisHip", ref s.IncludePelvisHip, validation, strict);
            ReadFloat3Field(obj, "pelvisLocalOffset", "bodySdfFit.pelvisLocalOffset", ref s.PelvisLocalOffset, validation, strict);
            ReadFloat3Field(obj, "pelvisRadii", "bodySdfFit.pelvisRadii", ref s.PelvisRadii, validation, strict);
        }

        private static bool TryGetSectionObject(
            Dictionary<string, JsonValue> rootObj,
            string key,
            StudioPresetValidationResult validation,
            bool strict,
            out Dictionary<string, JsonValue> sectionObj)
        {
            sectionObj = null;
            if (!rootObj.TryGetValue(key, out JsonValue node))
            {
                if (strict)
                {
                    validation.AddError(key, "Required section is missing.");
                }
                else
                {
                    validation.AddWarning(key, "Section missing; filled with defaults.");
                }

                return false;
            }

            if (node.Kind != JsonValueKind.Object)
            {
                validation.AddError(key, "Expected JSON object.");
                return false;
            }

            sectionObj = node.ObjectValue;
            return true;
        }

        private static void ReadFloatField(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            ref float target,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!obj.TryGetValue(key, out JsonValue node))
            {
                RecordMissing(validation, path, strict);
                return;
            }

            if (node.Kind != JsonValueKind.Number)
            {
                validation.AddError(path, "Expected JSON number.");
                return;
            }

            float f = (float)node.NumberValue;
            if (!math.isfinite(f))
            {
                validation.AddError(path, "Number overflows 32-bit IEEE-754 float.");
                return;
            }

            target = f;
        }

        private static void ReadIntField(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            ref int target,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (TryReadInt(obj, key, path, validation, strict, out int parsed))
            {
                target = parsed;
            }
        }

        private static bool TryReadInt(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            StudioPresetValidationResult validation,
            bool required,
            out int value)
        {
            value = 0;
            if (!obj.TryGetValue(key, out JsonValue node))
            {
                RecordMissing(validation, path, required);
                return false;
            }

            if (node.Kind != JsonValueKind.Number)
            {
                validation.AddError(path, "Expected integer JSON number.");
                return false;
            }

            double d = node.NumberValue;
            if (double.IsNaN(d) || double.IsInfinity(d) || Math.Truncate(d) != d || d < int.MinValue || d > int.MaxValue)
            {
                validation.AddError(path, $"Expected 32-bit integer value, got {d.ToString("G17", CultureInfo.InvariantCulture)}.");
                return false;
            }

            value = (int)d;
            return true;
        }

        private static void ReadBoolField(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            ref bool target,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!obj.TryGetValue(key, out JsonValue node))
            {
                RecordMissing(validation, path, strict);
                return;
            }

            if (node.Kind != JsonValueKind.Bool)
            {
                validation.AddError(path, "Expected JSON boolean.");
                return;
            }

            target = node.BoolValue;
        }

        private static void ReadFloat3Field(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            ref float3 target,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!obj.TryGetValue(key, out JsonValue node))
            {
                RecordMissing(validation, path, strict);
                return;
            }

            if (node.Kind != JsonValueKind.Object)
            {
                validation.AddError(path, "Expected JSON object {x, y, z}.");
                return;
            }

            CheckUnknownProperties(node.ObjectValue, KnownFloat3Keys, path, validation, strict);

            float x = target.x;
            float y = target.y;
            float z = target.z;
            ReadFloatField(node.ObjectValue, "x", path + ".x", ref x, validation, strict);
            ReadFloatField(node.ObjectValue, "y", path + ".y", ref y, validation, strict);
            ReadFloatField(node.ObjectValue, "z", path + ".z", ref z, validation, strict);
            target = new float3(x, y, z);
        }

        private static void ReadColorField(
            Dictionary<string, JsonValue> obj,
            string key,
            string path,
            ref PresetColorRgba target,
            StudioPresetValidationResult validation,
            bool strict)
        {
            if (!obj.TryGetValue(key, out JsonValue node))
            {
                RecordMissing(validation, path, strict);
                return;
            }

            if (node.Kind == JsonValueKind.String)
            {
                if (!PresetColorRgba.TryParseHex(node.StringValue, out PresetColorRgba hexColor))
                {
                    validation.AddError(path, $"Invalid hex color string '{node.StringValue}'.");
                    return;
                }

                target = hexColor;
                return;
            }

            if (node.Kind != JsonValueKind.Object)
            {
                validation.AddError(path, "Expected JSON color object {r, g, b, a} or hex string.");
                return;
            }

            CheckUnknownProperties(node.ObjectValue, KnownColorKeys, path, validation, strict);

            float r = target.R;
            float g = target.G;
            float b = target.B;
            float a = target.A;
            ReadFloatField(node.ObjectValue, "r", path + ".r", ref r, validation, strict);
            ReadFloatField(node.ObjectValue, "g", path + ".g", ref g, validation, strict);
            ReadFloatField(node.ObjectValue, "b", path + ".b", ref b, validation, strict);
            ReadFloatField(node.ObjectValue, "a", path + ".a", ref a, validation, strict);
            target = new PresetColorRgba(r, g, b, a);
        }

        private static void RecordMissing(StudioPresetValidationResult validation, string path, bool strict)
        {
            if (strict)
            {
                validation.AddError(path, "Required field is missing.");
            }
            else
            {
                validation.AddWarning(path, "Field missing; filled with default value.");
            }
        }

        // =========================================================================
        // Internal RFC 8259 JSON Writer & Strict Parser (Zero external dependency)
        // =========================================================================

        private sealed class JsonWriter
        {
            private readonly StringBuilder _sb = new StringBuilder(2048);
            private readonly bool _pretty;
            private readonly Stack<bool> _needsComma = new Stack<bool>();
            private readonly Stack<bool> _inlineStack = new Stack<bool>();
            private int _indent;

            public JsonWriter(bool pretty)
            {
                _pretty = pretty;
            }

            public void BeginObject(bool inline = false)
            {
                _sb.Append('{');
                _needsComma.Push(false);
                _inlineStack.Push(inline);
                if (_pretty && !inline)
                {
                    _indent++;
                }
            }

            public void EndObject(bool inline = false)
            {
                bool hadEntries = _needsComma.Pop();
                bool isInline = _inlineStack.Pop();
                if (_pretty && !isInline)
                {
                    _indent--;
                    if (hadEntries)
                    {
                        _sb.Append('\n');
                        AppendIndent();
                    }
                }

                _sb.Append('}');
                _ = inline;
            }

            public void WriteKey(string key)
            {
                bool needsComma = _needsComma.Pop();
                bool isInline = _inlineStack.Peek();
                if (needsComma)
                {
                    _sb.Append(',');
                    if (_pretty && isInline)
                    {
                        _sb.Append(' ');
                    }
                }

                if (_pretty && !isInline)
                {
                    _sb.Append('\n');
                    AppendIndent();
                }

                WriteEscapedString(key);
                _sb.Append(_pretty ? ": " : ":");
                _needsComma.Push(true);
            }

            public void WriteString(string value)
            {
                WriteEscapedString(value ?? string.Empty);
            }

            public void WriteInt(int value)
            {
                _sb.Append(value.ToString(CultureInfo.InvariantCulture));
            }

            public void WriteFloat(float value)
            {
                if (!math.isfinite(value))
                {
                    throw new ArgumentException("Cannot write non-finite float to JSON.", nameof(value));
                }

                // -0.0f を 0 へ正規化しつつ IEEE-754 往復保証の G9 で出力
                float normalized = value == 0.0f ? 0.0f : value;
                _sb.Append(normalized.ToString("G9", CultureInfo.InvariantCulture));
            }

            public void WriteBool(bool value)
            {
                _sb.Append(value ? "true" : "false");
            }

            public override string ToString() => _sb.ToString();

            private void AppendIndent()
            {
                for (int i = 0; i < _indent; i++)
                {
                    _sb.Append("  ");
                }
            }

            private void WriteEscapedString(string s)
            {
                _sb.Append('"');
                for (int i = 0; i < s.Length; i++)
                {
                    char c = s[i];
                    switch (c)
                    {
                        case '"': _sb.Append("\\\""); break;
                        case '\\': _sb.Append("\\\\"); break;
                        case '\b': _sb.Append("\\b"); break;
                        case '\f': _sb.Append("\\f"); break;
                        case '\n': _sb.Append("\\n"); break;
                        case '\r': _sb.Append("\\r"); break;
                        case '\t': _sb.Append("\\t"); break;
                        case '\u2028': _sb.Append("\\u2028"); break;
                        case '\u2029': _sb.Append("\\u2029"); break;
                        default:
                            if (c < 0x20)
                            {
                                AppendUnicodeEscape(c);
                            }
                            else if (char.IsHighSurrogate(c))
                            {
                                if (i + 1 < s.Length && char.IsLowSurrogate(s[i + 1]))
                                {
                                    _sb.Append(c);
                                    _sb.Append(s[++i]);
                                }
                                else
                                {
                                    AppendUnicodeEscape(c);
                                }
                            }
                            else if (char.IsLowSurrogate(c))
                            {
                                AppendUnicodeEscape(c);
                            }
                            else
                            {
                                _sb.Append(c);
                            }

                            break;
                    }
                }

                _sb.Append('"');
            }

            private void AppendUnicodeEscape(char c)
            {
                _sb.Append("\\u");
                _sb.Append(((int)c).ToString("X4", CultureInfo.InvariantCulture));
            }
        }

        private enum JsonValueKind : byte
        {
            Null = 0,
            Bool = 1,
            Number = 2,
            String = 3,
            Array = 4,
            Object = 5
        }

        private struct JsonValue
        {
            public JsonValueKind Kind;
            public bool BoolValue;
            public double NumberValue;
            public string StringValue;
            public List<JsonValue> ArrayValue;
            public Dictionary<string, JsonValue> ObjectValue;
        }

        private sealed class StrictJsonParser
        {
            private readonly string _text;
            private int _pos;

            public StrictJsonParser(string text)
            {
                _text = text;
                _pos = 0;
            }

            public bool TryParseRoot(out JsonValue value, out string error)
            {
                value = default;
                error = string.Empty;

                // RFC 8259 §8.1: 入力先頭の UTF-8 BOM (U+FEFF) のみ安全にスキップする（文書途中の BOM は拒否）
                if (_pos == 0 && _text.Length > 0 && _text[0] == '\uFEFF')
                {
                    _pos = 1;
                }

                SkipWhitespace();
                if (!TryParseValue(0, out value, out error))
                {
                    return false;
                }

                SkipWhitespace();
                if (_pos != _text.Length)
                {
                    error = $"Unexpected trailing token at character offset {_pos}.";
                    return false;
                }

                return true;
            }

            private bool TryParseValue(int depth, out JsonValue value, out string error)
            {
                value = default;
                error = string.Empty;

                if (depth > MaxNestingDepth)
                {
                    error = $"JSON nesting depth exceeded maximum limit ({MaxNestingDepth}).";
                    return false;
                }

                SkipWhitespace();
                if (_pos >= _text.Length)
                {
                    error = "Unexpected end of JSON input.";
                    return false;
                }

                char c = _text[_pos];
                switch (c)
                {
                    case '{': return TryParseObject(depth + 1, out value, out error);
                    case '[': return TryParseArray(depth + 1, out value, out error);
                    case '"':
                        if (!TryParseString(out string str, out error))
                        {
                            return false;
                        }

                        value = new JsonValue { Kind = JsonValueKind.String, StringValue = str };
                        return true;
                    case 't':
                        if (MatchLiteral("true"))
                        {
                            value = new JsonValue { Kind = JsonValueKind.Bool, BoolValue = true };
                            return true;
                        }

                        error = $"Invalid literal at offset {_pos}.";
                        return false;
                    case 'f':
                        if (MatchLiteral("false"))
                        {
                            value = new JsonValue { Kind = JsonValueKind.Bool, BoolValue = false };
                            return true;
                        }

                        error = $"Invalid literal at offset {_pos}.";
                        return false;
                    case 'n':
                        if (MatchLiteral("null"))
                        {
                            value = new JsonValue { Kind = JsonValueKind.Null };
                            return true;
                        }

                        error = $"Invalid literal at offset {_pos}.";
                        return false;
                    default:
                        if (c == '-' || (c >= '0' && c <= '9'))
                        {
                            return TryParseNumber(out value, out error);
                        }

                        error = $"Unexpected character '{c}' at offset {_pos}.";
                        return false;
                }
            }

            private bool TryParseObject(int depth, out JsonValue value, out string error)
            {
                value = default;
                error = string.Empty;
                if (depth > MaxNestingDepth)
                {
                    error = $"JSON nesting depth exceeded maximum limit ({MaxNestingDepth}).";
                    return false;
                }

                _pos++; // '{'

                Dictionary<string, JsonValue> dict = new Dictionary<string, JsonValue>(StringComparer.Ordinal);
                SkipWhitespace();
                if (_pos < _text.Length && _text[_pos] == '}')
                {
                    _pos++;
                    value = new JsonValue { Kind = JsonValueKind.Object, ObjectValue = dict };
                    return true;
                }

                while (true)
                {
                    SkipWhitespace();
                    if (_pos >= _text.Length || _text[_pos] != '"')
                    {
                        error = $"Expected quoted property name at offset {_pos}.";
                        return false;
                    }

                    if (!TryParseString(out string key, out error))
                    {
                        return false;
                    }

                    if (dict.ContainsKey(key))
                    {
                        error = $"Duplicate JSON property '{key}' at offset {_pos}.";
                        return false;
                    }

                    SkipWhitespace();
                    if (_pos >= _text.Length || _text[_pos] != ':')
                    {
                        error = $"Expected ':' after property '{key}' at offset {_pos}.";
                        return false;
                    }

                    _pos++; // ':'
                    if (!TryParseValue(depth, out JsonValue memberVal, out error))
                    {
                        return false;
                    }

                    dict.Add(key, memberVal);

                    SkipWhitespace();
                    if (_pos >= _text.Length)
                    {
                        error = "Unterminated JSON object.";
                        return false;
                    }

                    char sep = _text[_pos];
                    if (sep == '}')
                    {
                        _pos++;
                        value = new JsonValue { Kind = JsonValueKind.Object, ObjectValue = dict };
                        return true;
                    }

                    if (sep != ',')
                    {
                        error = $"Expected ',' or '}}' in JSON object at offset {_pos}.";
                        return false;
                    }

                    _pos++; // ','
                }
            }

            private bool TryParseArray(int depth, out JsonValue value, out string error)
            {
                value = default;
                error = string.Empty;
                if (depth > MaxNestingDepth)
                {
                    error = $"JSON nesting depth exceeded maximum limit ({MaxNestingDepth}).";
                    return false;
                }

                _pos++; // '['

                List<JsonValue> list = new List<JsonValue>();
                SkipWhitespace();
                if (_pos < _text.Length && _text[_pos] == ']')
                {
                    _pos++;
                    value = new JsonValue { Kind = JsonValueKind.Array, ArrayValue = list };
                    return true;
                }

                while (true)
                {
                    if (!TryParseValue(depth, out JsonValue elem, out error))
                    {
                        return false;
                    }

                    list.Add(elem);

                    SkipWhitespace();
                    if (_pos >= _text.Length)
                    {
                        error = "Unterminated JSON array.";
                        return false;
                    }

                    char sep = _text[_pos];
                    if (sep == ']')
                    {
                        _pos++;
                        value = new JsonValue { Kind = JsonValueKind.Array, ArrayValue = list };
                        return true;
                    }

                    if (sep != ',')
                    {
                        error = $"Expected ',' or ']' in JSON array at offset {_pos}.";
                        return false;
                    }

                    _pos++; // ','
                }
            }

            private bool TryParseString(out string result, out string error)
            {
                result = string.Empty;
                error = string.Empty;
                _pos++; // '"'

                StringBuilder sb = new StringBuilder();
                while (_pos < _text.Length)
                {
                    char c = _text[_pos++];
                    if (c == '"')
                    {
                        result = sb.ToString();
                        return true;
                    }

                    if (c < 0x20)
                    {
                        error = $"Unescaped control character in JSON string at offset {_pos - 1}.";
                        return false;
                    }

                    if (c != '\\')
                    {
                        if (char.IsHighSurrogate(c))
                        {
                            if (_pos < _text.Length && char.IsLowSurrogate(_text[_pos]))
                            {
                                sb.Append(c);
                                sb.Append(_text[_pos++]);
                                continue;
                            }

                            error = $"Unpaired high surrogate U+{(int)c:X4} in JSON string at offset {_pos - 1}.";
                            return false;
                        }

                        if (char.IsLowSurrogate(c))
                        {
                            error = $"Unpaired low surrogate U+{(int)c:X4} in JSON string at offset {_pos - 1}.";
                            return false;
                        }

                        sb.Append(c);
                        continue;
                    }

                    if (_pos >= _text.Length)
                    {
                        error = "Unterminated escape sequence in JSON string.";
                        return false;
                    }

                    char esc = _text[_pos++];
                    switch (esc)
                    {
                        case '"': sb.Append('"'); break;
                        case '\\': sb.Append('\\'); break;
                        case '/': sb.Append('/'); break;
                        case 'b': sb.Append('\b'); break;
                        case 'f': sb.Append('\f'); break;
                        case 'n': sb.Append('\n'); break;
                        case 'r': sb.Append('\r'); break;
                        case 't': sb.Append('\t'); break;
                        case 'u':
                            if (_pos + 4 > _text.Length)
                            {
                                error = "Incomplete \\uXXXX unicode escape.";
                                return false;
                            }

                            int escapeStart = _pos - 2;
                            if (!TryParseHex4(_text, _pos, out ushort codeUnit))
                            {
                                string rawHex = _text.Substring(_pos, 4);
                                error = $"Invalid unicode escape '\\u{rawHex}' at offset {escapeStart}.";
                                return false;
                            }

                            _pos += 4;
                            char decoded = (char)codeUnit;
                            if (char.IsLowSurrogate(decoded))
                            {
                                error = $"Unpaired low surrogate escape '\\u{codeUnit:X4}' at offset {escapeStart}.";
                                return false;
                            }

                            if (char.IsHighSurrogate(decoded))
                            {
                                if (_pos + 6 <= _text.Length &&
                                    _text[_pos] == '\\' &&
                                    _text[_pos + 1] == 'u' &&
                                    TryParseHex4(_text, _pos + 2, out ushort lowUnit) &&
                                    char.IsLowSurrogate((char)lowUnit))
                                {
                                    _pos += 6;
                                    sb.Append(decoded);
                                    sb.Append((char)lowUnit);
                                }
                                else
                                {
                                    error = $"Unpaired high surrogate escape '\\u{codeUnit:X4}' at offset {escapeStart}.";
                                    return false;
                                }
                            }
                            else
                            {
                                sb.Append(decoded);
                            }

                            break;
                        default:
                            error = $"Invalid escape character '\\{esc}' at offset {_pos - 1}.";
                            return false;
                    }
                }

                error = "Unterminated JSON string.";
                return false;
            }

            private static bool TryParseHex4(string text, int startIndex, out ushort value)
            {
                value = 0;
                if (startIndex < 0 || startIndex + 4 > text.Length)
                {
                    return false;
                }

                int acc = 0;
                for (int i = 0; i < 4; i++)
                {
                    char ch = text[startIndex + i];
                    int digit;
                    if (ch >= '0' && ch <= '9')
                    {
                        digit = ch - '0';
                    }
                    else if (ch >= 'a' && ch <= 'f')
                    {
                        digit = ch - 'a' + 10;
                    }
                    else if (ch >= 'A' && ch <= 'F')
                    {
                        digit = ch - 'A' + 10;
                    }
                    else
                    {
                        return false;
                    }

                    acc = (acc << 4) | digit;
                }

                value = (ushort)acc;
                return true;
            }

            private bool TryParseNumber(out JsonValue value, out string error)
            {
                value = default;
                error = string.Empty;
                int start = _pos;

                if (_text[_pos] == '-')
                {
                    _pos++;
                    if (_pos >= _text.Length)
                    {
                        error = $"Incomplete negative number at offset {start}.";
                        return false;
                    }
                }

                if (_text[_pos] == '0')
                {
                    _pos++;
                    if (_pos < _text.Length && _text[_pos] >= '0' && _text[_pos] <= '9')
                    {
                        error = $"Leading zero is not allowed in RFC 8259 JSON number at offset {start}.";
                        return false;
                    }
                }
                else if (_text[_pos] >= '1' && _text[_pos] <= '9')
                {
                    while (_pos < _text.Length && _text[_pos] >= '0' && _text[_pos] <= '9')
                    {
                        _pos++;
                    }
                }
                else
                {
                    error = $"Invalid number syntax at offset {start}.";
                    return false;
                }

                if (_pos < _text.Length && _text[_pos] == '.')
                {
                    _pos++;
                    int fracStart = _pos;
                    while (_pos < _text.Length && _text[_pos] >= '0' && _text[_pos] <= '9')
                    {
                        _pos++;
                    }

                    if (_pos == fracStart)
                    {
                        error = $"Expected digit after decimal point at offset {start}.";
                        return false;
                    }
                }

                if (_pos < _text.Length && (_text[_pos] == 'e' || _text[_pos] == 'E'))
                {
                    _pos++;
                    if (_pos < _text.Length && (_text[_pos] == '+' || _text[_pos] == '-'))
                    {
                        _pos++;
                    }

                    int expStart = _pos;
                    while (_pos < _text.Length && _text[_pos] >= '0' && _text[_pos] <= '9')
                    {
                        _pos++;
                    }

                    if (_pos == expStart)
                    {
                        error = $"Expected exponent digits in number at offset {start}.";
                        return false;
                    }
                }

                string token = _text.Substring(start, _pos - start);
                if (!double.TryParse(token, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsed) ||
                    double.IsNaN(parsed) || double.IsInfinity(parsed))
                {
                    error = $"Numeric value '{token}' is invalid or out of IEEE-754 double range.";
                    return false;
                }

                value = new JsonValue { Kind = JsonValueKind.Number, NumberValue = parsed };
                return true;
            }

            private bool MatchLiteral(string literal)
            {
                if (_pos + literal.Length > _text.Length)
                {
                    return false;
                }

                for (int i = 0; i < literal.Length; i++)
                {
                    if (_text[_pos + i] != literal[i])
                    {
                        return false;
                    }
                }

                _pos += literal.Length;
                return true;
            }

            private void SkipWhitespace()
            {
                while (_pos < _text.Length)
                {
                    char c = _text[_pos];
                    if (c == ' ' || c == '\t' || c == '\r' || c == '\n')
                    {
                        _pos++;
                    }
                    else
                    {
                        break;
                    }
                }
            }
        }
    }
}
