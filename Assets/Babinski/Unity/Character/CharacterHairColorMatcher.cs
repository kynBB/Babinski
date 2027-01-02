using System;
using System.Collections.Generic;
using Babinski.Physics.Config;
using UnityEngine;
using UnityEngine.Rendering;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// ロード済みキャラクター（VRM / HS2 FBX 等の標準 Unity Material、UniVRM コンパイル依存ゼロ）から
    /// 頭皮・後頭部（HairBack）・元髪・眉マテリアルの髪色を自動抽出し、
    /// Babinski の Kajiya-Kay / Linear 描画（BabinskiHair.shader）およびパレット同期用の配色を生成するユーティリティ。
    /// </summary>
    public static class CharacterHairColorMatcher
    {
        /// <summary>
        /// 現行スタジオ照明（Key=1.35 / Rim=0.85 / 低 Trilight + _AmbientFill）における
        /// BabinskiHair.shader（Linear 空間）の実効反射率目安。
        /// </summary>
        public const float EffectiveReflectance = 0.62f;

        private const int TextureSampleGridSize = 16;

        private static readonly int ColorPropId = Shader.PropertyToID("_Color");
        private static readonly int BaseColorPropId = Shader.PropertyToID("_BaseColor");
        private static readonly int ShadeColorPropId = Shader.PropertyToID("_ShadeColor");
        private static readonly int MainTexPropId = Shader.PropertyToID("_MainTex");
        private static readonly int BaseMapPropId = Shader.PropertyToID("_BaseMap");
        private static readonly int ShadeTexPropId = Shader.PropertyToID("_ShadeTex");

        private static readonly string[] ExcludedHairMaterialTokens =
        {
            "eyelash",
            "eyebrow",
            "eyeline",
            "mayuge",
            "matsuge",
            "babinski",
            "hairband",
            "accessory",
            "ribbon",
            "tie",
            "pin"
        };

        /// <summary>
        /// 元の頭皮サブメッシュマテリアル情報を保持するためのキャッシュエントリ。
        /// </summary>
        public struct OriginalScalpMaterialState
        {
            public Material OriginalAssetMaterial;
            public Color OriginalLitColor;
            public bool HasLitColorProp;
            public int LitColorPropId;
            public Color OriginalShadeColor;
            public bool HasShadeColorProp;
            public Color MainTexAverageSrgb;
            public Color ShadeTexAverageSrgb;
        }

        /// <summary>
        /// マテリアル名が頭皮・後頭部・本体の髪マテリアルであるかを判定する（眉・まつ毛・リボン・アクセサリー・Babinski 製は除外）。
        /// </summary>
        public static bool IsScalpOrHairBackMaterialName(string materialName)
        {
            if (string.IsNullOrWhiteSpace(materialName))
            {
                return false;
            }

            string lower = materialName.ToLowerInvariant();
            for (int i = 0; i < ExcludedHairMaterialTokens.Length; i++)
            {
                if (lower.Contains(ExcludedHairMaterialTokens[i]))
                {
                    return false;
                }
            }

            return lower.Contains("hair") || lower.Contains("scalp");
        }

        /// <summary>
        /// マテリアル名が眉マテリアル（髪抜き HS2 FBX 素体向けフォールバック）であるかを判定する。
        /// </summary>
        public static bool IsEyebrowMaterialName(string materialName)
        {
            if (string.IsNullOrWhiteSpace(materialName))
            {
                return false;
            }

            string lower = materialName.ToLowerInvariant();
            return lower.Contains("brow") || lower.Contains("mayuge");
        }

        /// <summary>
        /// キャラクター階層から髪色を抽出する（優先順: 1. 非元髪ボディ上の HairBack/頭皮 → 2. 元髪の最多サブメッシュ → 3. 眉）。
        /// </summary>
        public static bool TryExtractCharacterHairColor(
            GameObject characterRoot,
            out Color srgbLitColor,
            out Color srgbShadeColor,
            out bool hasShadeColor,
            out string sourceMaterialName)
        {
            srgbLitColor = Color.white;
            srgbShadeColor = Color.white;
            hasShadeColor = false;
            sourceMaterialName = string.Empty;

            if (characterRoot == null)
            {
                return false;
            }

            Renderer[] renderers = characterRoot.GetComponentsInChildren<Renderer>(includeInactive: true);
            Material chosenMat = null;

            // Priority 1: 可視（非元髪）ボディレンダラ上の HairBack / 頭皮マテリアル
            for (int i = 0; i < renderers.Length; i++)
            {
                Renderer r = renderers[i];
                if (r == null || HasBabinskiManagedComponent(r.gameObject) || Hs2CharacterRigBinding.IsLegacyHairRenderer(r))
                {
                    continue;
                }

                Material[] mats = r.sharedMaterials;
                if (mats == null)
                {
                    continue;
                }

                for (int m = 0; m < mats.Length; m++)
                {
                    Material mat = mats[m];
                    if (mat != null && IsScalpOrHairBackMaterialName(mat.name))
                    {
                        chosenMat = mat;
                        break;
                    }
                }

                if (chosenMat != null)
                {
                    break;
                }
            }

            // Priority 2: 元髪レンダラ上で最も多くのサブメッシュに使われている主髪マテリアル
            if (chosenMat == null)
            {
                Dictionary<Material, int> counts = new Dictionary<Material, int>();
                int bestCount = 0;
                for (int i = 0; i < renderers.Length; i++)
                {
                    Renderer r = renderers[i];
                    if (r == null || HasBabinskiManagedComponent(r.gameObject) || !Hs2CharacterRigBinding.IsLegacyHairRenderer(r))
                    {
                        continue;
                    }

                    Material[] mats = r.sharedMaterials;
                    if (mats == null)
                    {
                        continue;
                    }

                    for (int m = 0; m < mats.Length; m++)
                    {
                        Material mat = mats[m];
                        if (mat == null || !IsScalpOrHairBackMaterialName(mat.name))
                        {
                            continue;
                        }

                        int nextCount = counts.TryGetValue(mat, out int existing) ? existing + 1 : 1;
                        counts[mat] = nextCount;
                        if (nextCount > bestCount)
                        {
                            bestCount = nextCount;
                            chosenMat = mat;
                        }
                    }
                }
            }

            // Priority 3: 髪抜き HS2 FBX 素体向けフォールバック（眉マテリアル）
            if (chosenMat == null)
            {
                for (int i = 0; i < renderers.Length; i++)
                {
                    Renderer r = renderers[i];
                    if (r == null || HasBabinskiManagedComponent(r.gameObject))
                    {
                        continue;
                    }

                    Material[] mats = r.sharedMaterials;
                    if (mats == null)
                    {
                        continue;
                    }

                    for (int m = 0; m < mats.Length; m++)
                    {
                        Material mat = mats[m];
                        if (mat != null && IsEyebrowMaterialName(mat.name))
                        {
                            chosenMat = mat;
                            break;
                        }
                    }

                    if (chosenMat != null)
                    {
                        break;
                    }
                }
            }

            if (chosenMat == null)
            {
                return false;
            }

            sourceMaterialName = chosenMat.name;
            ExtractEffectiveMaterialColors(
                chosenMat,
                out srgbLitColor,
                out srgbShadeColor,
                out hasShadeColor,
                out _,
                out _,
                out _,
                out _,
                out _);
            return true;
        }

        /// <summary>
        /// 抽出した sRGB 髪色から Linear 描画の反射率補正および色相維持ハイライト／透過色を備えた
        /// <see cref="StudioHairAppearancePreset"/> を構築する。
        /// </summary>
        public static StudioHairAppearancePreset BuildMatchedHairAppearance(
            Color srgbLitColor,
            Color srgbShadeColor,
            bool hasShadeColor)
        {
            Color targetSrgb = hasShadeColor
                ? Color.Lerp(SanitizeColor01(srgbLitColor), SanitizeColor01(srgbShadeColor), 0.68f)
                : SanitizeColor01(srgbLitColor);

            Color targetLinear = targetSrgb.linear;
            float maxTargetLin = Mathf.Max(targetLinear.r, Mathf.Max(targetLinear.g, targetLinear.b));

            float gain = 1.0f / EffectiveReflectance;
            if (maxTargetLin > 1e-4f && maxTargetLin * gain > 0.85f)
            {
                gain = 0.85f / maxTargetLin;
            }

            Color baseLinear = new Color(
                Mathf.Max(0.0f, targetLinear.r * gain),
                Mathf.Max(0.0f, targetLinear.g * gain),
                Mathf.Max(0.0f, targetLinear.b * gain),
                1.0f);

            Color rawBaseSrgb = baseLinear.gamma;
            float maxBaseRaw = Mathf.Max(rawBaseSrgb.r, Mathf.Max(rawBaseSrgb.g, rawBaseSrgb.b));
            float baseScale = maxBaseRaw > 0.94f ? (0.94f / maxBaseRaw) : 1.0f;
            Color baseSrgb = new Color(
                Mathf.Clamp(rawBaseSrgb.r * baseScale, 0.02f, 0.94f),
                Mathf.Clamp(rawBaseSrgb.g * baseScale, 0.02f, 0.94f),
                Mathf.Clamp(rawBaseSrgb.b * baseScale, 0.02f, 0.94f),
                1.0f);

            float maxBase = Mathf.Max(baseSrgb.r, Mathf.Max(baseSrgb.g, baseSrgb.b, 0.001f));
            float tipScale = Mathf.Min(1.18f, 0.96f / maxBase);
            Color tipSrgb = new Color(
                Mathf.Clamp01(baseSrgb.r * tipScale),
                Mathf.Clamp01(baseSrgb.g * tipScale),
                Mathf.Clamp01(baseSrgb.b * tipScale),
                1.0f);

            Color hueTint = new Color(baseSrgb.r / maxBase, baseSrgb.g / maxBase, baseSrgb.b / maxBase, 1.0f);
            float primarySpecScale = Mathf.Lerp(0.52f, 0.88f, Mathf.Clamp01(maxBase));
            float chromaSpecScale = Mathf.Lerp(0.55f, 0.92f, Mathf.Clamp01(maxBase));

            Color primarySpec = Color.Lerp(Color.white, hueTint, 0.52f) * primarySpecScale;
            primarySpec.a = 1.0f;
            Color secondarySpec = Color.Lerp(Color.white, hueTint, 0.88f) * chromaSpecScale;
            secondarySpec.a = 1.0f;
            Color transmission = Color.Lerp(Color.white, hueTint, 0.92f) * chromaSpecScale;
            transmission.a = 1.0f;

            // 髪色に埋没せず品よく映えるサテン調コントラストヘアゴム色
            Color hairTie;
            if (maxBase < 0.55f && baseSrgb.b >= baseSrgb.r * 1.15f)
            {
                hairTie = new Color(0.26f, 0.58f, 0.84f, 1.0f);
            }
            else if (maxBase < 0.55f)
            {
                hairTie = new Color(0.68f, 0.24f, 0.32f, 1.0f);
            }
            else
            {
                hairTie = new Color(0.18f, 0.22f, 0.36f, 1.0f);
            }

            return new StudioHairAppearancePreset
            {
                BaseColor = ToPresetColor(baseSrgb),
                TipColor = ToPresetColor(tipSrgb),
                PrimarySpecColor = ToPresetColor(primarySpec),
                SecondarySpecColor = ToPresetColor(secondarySpec),
                TransmissionColor = ToPresetColor(transmission),
                HairTieColor = ToPresetColor(hairTie),
                MinPixelWidth = 1.25f,
                Opacity = 1.0f
            }.Sanitized();
        }

        /// <summary>
        /// キャラクター階層からの色抽出と Babinski 配色構築を一括で行うコンビニエンス関数。
        /// </summary>
        public static bool TryBuildMatchedAppearance(
            GameObject characterRoot,
            out StudioHairAppearancePreset appearance,
            out string sourceMaterialName)
        {
            if (TryExtractCharacterHairColor(
                    characterRoot,
                    out Color litColor,
                    out Color shadeColor,
                    out bool hasShade,
                    out sourceMaterialName))
            {
                appearance = BuildMatchedHairAppearance(litColor, shadeColor, hasShade);
                return true;
            }

            appearance = default;
            return false;
        }

        /// <summary>
        /// 非元髪ボディ上の可視頭皮サブメッシュ（例: Sendagaya_Shino.vrm の F00_000_HairBack_00_HAIR）を
        /// 選択中の Babinski パレット色へ同期させる。元アセットを汚さないようランタイム複製マテリアルを生成し、
        /// 復元時は元のアセットマテリアルへ戻す。
        /// </summary>
        public static int ApplyHairColorToCharacterScalpSubmeshes(
            Renderer[] bodyRenderers,
            Color targetBabinskiBaseSrgb,
            bool restoreOriginal,
            Dictionary<Material, Material> runtimeClones,
            Dictionary<Material, OriginalScalpMaterialState> originalStates)
        {
            if (bodyRenderers == null || bodyRenderers.Length == 0 || runtimeClones == null || originalStates == null)
            {
                return 0;
            }

            int updatedCount = 0;
            Color targetRenderedSrgb = (SanitizeColor01(targetBabinskiBaseSrgb).linear * EffectiveReflectance).gamma;

            for (int i = 0; i < bodyRenderers.Length; i++)
            {
                Renderer r = bodyRenderers[i];
                if (r == null || HasBabinskiManagedComponent(r.gameObject) || Hs2CharacterRigBinding.IsLegacyHairRenderer(r))
                {
                    continue;
                }

                Material[] mats = r.sharedMaterials;
                if (mats == null || mats.Length == 0)
                {
                    continue;
                }

                bool rendererModified = false;
                for (int m = 0; m < mats.Length; m++)
                {
                    Material currentMat = mats[m];
                    if (currentMat == null)
                    {
                        continue;
                    }

                    if (restoreOriginal)
                    {
                        if (originalStates.TryGetValue(currentMat, out OriginalScalpMaterialState origState) &&
                            origState.OriginalAssetMaterial != null &&
                            origState.OriginalAssetMaterial != currentMat)
                        {
                            mats[m] = origState.OriginalAssetMaterial;
                            rendererModified = true;
                            updatedCount++;
                        }

                        continue;
                    }

                    if (!IsScalpOrHairBackMaterialName(currentMat.name))
                    {
                        continue;
                    }

                    Material cloneMat;
                    OriginalScalpMaterialState state;
                    if (originalStates.TryGetValue(currentMat, out state))
                    {
                        // 既にランタイム複製済み
                        cloneMat = currentMat;
                    }
                    else
                    {
                        Material originalAsset = currentMat;
                        if (!runtimeClones.TryGetValue(originalAsset, out cloneMat) || cloneMat == null)
                        {
                            ExtractEffectiveMaterialColors(
                                originalAsset,
                                out _,
                                out _,
                                out bool hasShade,
                                out Color origLit,
                                out Color origShade,
                                out int litPropId,
                                out Color mainTexAvg,
                                out Color shadeTexAvg);

                            cloneMat = new Material(originalAsset)
                            {
                                name = originalAsset.name + " (Babinski Runtime Tint)",
                                hideFlags = HideFlags.HideAndDontSave
                            };

                            state = new OriginalScalpMaterialState
                            {
                                OriginalAssetMaterial = originalAsset,
                                OriginalLitColor = origLit,
                                HasLitColorProp = litPropId != 0,
                                LitColorPropId = litPropId,
                                OriginalShadeColor = origShade,
                                HasShadeColorProp = hasShade,
                                MainTexAverageSrgb = mainTexAvg,
                                ShadeTexAverageSrgb = shadeTexAvg
                            };

                            runtimeClones[originalAsset] = cloneMat;
                            originalStates[cloneMat] = state;
                        }
                        else
                        {
                            state = originalStates[cloneMat];
                        }

                        mats[m] = cloneMat;
                        rendererModified = true;
                    }

                    if (state.HasLitColorProp)
                    {
                        Color litFactor = DivideColorClamped(targetRenderedSrgb, state.MainTexAverageSrgb);
                        litFactor.a = state.OriginalLitColor.a;
                        cloneMat.SetColor(state.LitColorPropId, litFactor);
                    }

                    if (state.HasShadeColorProp)
                    {
                        Color shadeTarget = new Color(
                            targetRenderedSrgb.r * 0.85f,
                            targetRenderedSrgb.g * 0.85f,
                            targetRenderedSrgb.b * 0.88f,
                            1.0f);
                        Color shadeFactor = DivideColorClamped(shadeTarget, state.ShadeTexAverageSrgb);
                        shadeFactor.a = state.OriginalShadeColor.a;
                        cloneMat.SetColor(ShadeColorPropId, shadeFactor);
                    }

                    updatedCount++;
                }

                if (rendererModified)
                {
                    r.sharedMaterials = mats;
                }
            }

            return updatedCount;
        }

        private static void ExtractEffectiveMaterialColors(
            Material mat,
            out Color effectiveLitSrgb,
            out Color effectiveShadeSrgb,
            out bool hasShadeColor,
            out Color rawLitColor,
            out Color rawShadeColor,
            out int litPropId,
            out Color mainTexAvgSrgb,
            out Color shadeTexAvgSrgb)
        {
            litPropId = 0;
            rawLitColor = Color.white;
            if (mat.HasProperty(ColorPropId))
            {
                litPropId = ColorPropId;
                rawLitColor = mat.GetColor(ColorPropId);
            }
            else if (mat.HasProperty(BaseColorPropId))
            {
                litPropId = BaseColorPropId;
                rawLitColor = mat.GetColor(BaseColorPropId);
            }

            hasShadeColor = mat.HasProperty(ShadeColorPropId);
            rawShadeColor = hasShadeColor ? mat.GetColor(ShadeColorPropId) : Color.white;

            Texture mainTex = null;
            if (mat.HasProperty(MainTexPropId))
            {
                mainTex = mat.GetTexture(MainTexPropId);
            }
            else if (mat.HasProperty(BaseMapPropId))
            {
                mainTex = mat.GetTexture(BaseMapPropId);
            }

            mainTexAvgSrgb = SampleTextureAverageSrgb(mainTex);

            shadeTexAvgSrgb = mainTexAvgSrgb;
            if (hasShadeColor && mat.HasProperty(ShadeTexPropId))
            {
                Texture shadeTex = mat.GetTexture(ShadeTexPropId);
                if (shadeTex != null && shadeTex != mainTex)
                {
                    shadeTexAvgSrgb = SampleTextureAverageSrgb(shadeTex);
                }
            }

            effectiveLitSrgb = MultiplyRgb(SanitizeColor01(rawLitColor), mainTexAvgSrgb);
            effectiveShadeSrgb = hasShadeColor
                ? MultiplyRgb(SanitizeColor01(rawShadeColor), shadeTexAvgSrgb)
                : effectiveLitSrgb;
        }

        private static Color SampleTextureAverageSrgb(Texture tex)
        {
            if (tex == null)
            {
                return Color.white;
            }

            if (tex is Texture2D tex2d && tex2d.isReadable)
            {
                return AverageOpaqueGrid(tex2d, useBilinear: true);
            }

            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                return Color.white;
            }

            RenderTexture tempRt = null;
            Texture2D readback = null;
            RenderTexture prevActive = RenderTexture.active;
            try
            {
                tempRt = RenderTexture.GetTemporary(
                    TextureSampleGridSize,
                    TextureSampleGridSize,
                    0,
                    RenderTextureFormat.ARGB32,
                    RenderTextureReadWrite.sRGB);
                Graphics.Blit(tex, tempRt);
                RenderTexture.active = tempRt;

                readback = new Texture2D(
                    TextureSampleGridSize,
                    TextureSampleGridSize,
                    TextureFormat.RGBA32,
                    mipChain: false,
                    linear: false);
                readback.ReadPixels(new Rect(0, 0, TextureSampleGridSize, TextureSampleGridSize), 0, 0, false);
                readback.Apply(false, false);

                return AverageOpaquePixels(readback.GetPixels32());
            }
            catch (Exception)
            {
                return Color.white;
            }
            finally
            {
                RenderTexture.active = prevActive;
                if (tempRt != null)
                {
                    RenderTexture.ReleaseTemporary(tempRt);
                }

                if (readback != null)
                {
                    if (Application.isPlaying)
                    {
                        UnityEngine.Object.Destroy(readback);
                    }
                    else
                    {
                        UnityEngine.Object.DestroyImmediate(readback);
                    }
                }
            }
        }

        private static Color AverageOpaqueGrid(Texture2D tex2d, bool useBilinear)
        {
            double rSum = 0.0;
            double gSum = 0.0;
            double bSum = 0.0;
            int count = 0;

            for (int y = 0; y < TextureSampleGridSize; y++)
            {
                float v = (y + 0.5f) / TextureSampleGridSize;
                for (int x = 0; x < TextureSampleGridSize; x++)
                {
                    float u = (x + 0.5f) / TextureSampleGridSize;
                    Color c = useBilinear
                        ? tex2d.GetPixelBilinear(u, v)
                        : tex2d.GetPixel(
                            Mathf.Clamp((int)(u * tex2d.width), 0, Mathf.Max(0, tex2d.width - 1)),
                            Mathf.Clamp((int)(v * tex2d.height), 0, Mathf.Max(0, tex2d.height - 1)));
                    if (c.a > 0.5f)
                    {
                        rSum += c.r;
                        gSum += c.g;
                        bSum += c.b;
                        count++;
                    }
                }
            }

            if (count <= 0)
            {
                return Color.white;
            }

            return new Color(
                Mathf.Clamp01((float)(rSum / count)),
                Mathf.Clamp01((float)(gSum / count)),
                Mathf.Clamp01((float)(bSum / count)),
                1.0f);
        }

        private static Color AverageOpaquePixels(Color32[] pixels)
        {
            if (pixels == null || pixels.Length == 0)
            {
                return Color.white;
            }

            double rSum = 0.0;
            double gSum = 0.0;
            double bSum = 0.0;
            int count = 0;
            const double inv255 = 1.0 / 255.0;

            for (int i = 0; i < pixels.Length; i++)
            {
                Color32 p = pixels[i];
                if (p.a > 127)
                {
                    rSum += p.r * inv255;
                    gSum += p.g * inv255;
                    bSum += p.b * inv255;
                    count++;
                }
            }

            if (count <= 0)
            {
                return Color.white;
            }

            return new Color(
                Mathf.Clamp01((float)(rSum / count)),
                Mathf.Clamp01((float)(gSum / count)),
                Mathf.Clamp01((float)(bSum / count)),
                1.0f);
        }

        private static bool HasBabinskiManagedComponent(GameObject target)
        {
            if (target == null)
            {
                return false;
            }

            MonoBehaviour[] behaviours = target.GetComponents<MonoBehaviour>();
            for (int i = 0; i < behaviours.Length; i++)
            {
                MonoBehaviour mb = behaviours[i];
                if (mb == null || mb is Hs2CharacterRigBinding)
                {
                    continue;
                }

                string ns = mb.GetType().Namespace;
                if (!string.IsNullOrEmpty(ns) && ns.StartsWith("Babinski.", StringComparison.Ordinal))
                {
                    return true;
                }
            }

            return false;
        }

        private static Color MultiplyRgb(Color a, Color b)
        {
            return new Color(
                Mathf.Clamp01(a.r * b.r),
                Mathf.Clamp01(a.g * b.g),
                Mathf.Clamp01(a.b * b.b),
                1.0f);
        }

        private static Color DivideColorClamped(Color target, Color divisor)
        {
            return new Color(
                Mathf.Clamp01(target.r / Mathf.Max(divisor.r, 0.05f)),
                Mathf.Clamp01(target.g / Mathf.Max(divisor.g, 0.05f)),
                Mathf.Clamp01(target.b / Mathf.Max(divisor.b, 0.05f)),
                1.0f);
        }

        private static Color SanitizeColor01(Color c)
        {
            return new Color(
                float.IsFinite(c.r) ? Mathf.Clamp01(c.r) : 0.0f,
                float.IsFinite(c.g) ? Mathf.Clamp01(c.g) : 0.0f,
                float.IsFinite(c.b) ? Mathf.Clamp01(c.b) : 0.0f,
                1.0f);
        }

        private static PresetColorRgba ToPresetColor(Color c)
        {
            return new PresetColorRgba(
                float.IsFinite(c.r) ? Mathf.Clamp01(c.r) : 0.0f,
                float.IsFinite(c.g) ? Mathf.Clamp01(c.g) : 0.0f,
                float.IsFinite(c.b) ? Mathf.Clamp01(c.b) : 0.0f,
                1.0f);
        }
    }
}
