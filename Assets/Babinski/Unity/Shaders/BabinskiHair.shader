Shader "Babinski/URP/HairRibbon"
{
    Properties
    {
        [Header(Base Albedo)]
        _BaseColor ("Root / Base Color", Color) = (0.09, 0.065, 0.055, 1.0)
        _TipColor ("Tip Color", Color) = (0.14, 0.095, 0.075, 1.0)
        _DiffuseWrap ("Diffuse Wrap", Range(0.0, 1.0)) = 0.35

        [Header(Kajiya Kay Dual Specular)]
        _PrimarySpecColor ("Primary Specular Color (White)", Color) = (0.95, 0.96, 1.0, 1.0)
        _PrimarySpecShift ("Primary Tangent Shift", Range(-0.5, 0.5)) = -0.06
        _PrimarySpecExponent ("Primary Specular Exponent", Range(8.0, 256.0)) = 144.0
        _PrimarySpecIntensity ("Primary Specular Intensity", Range(0.0, 2.0)) = 0.14

        _SecondarySpecColor ("Secondary Specular Tint", Color) = (0.85, 0.62, 0.48, 1.0)
        _SecondarySpecShift ("Secondary Tangent Shift", Range(-0.5, 0.5)) = 0.14
        _SecondarySpecExponent ("Secondary Specular Exponent", Range(4.0, 128.0)) = 28.0
        _SecondarySpecIntensity ("Secondary Specular Intensity", Range(0.0, 2.0)) = 0.18
        _SpecShiftJitter ("Per Strand Shift Jitter", Range(0.0, 0.25)) = 0.08

        [Header(Marschner TT Backlight Transmission)]
        _TransmissionColor ("Transmission Tint", Color) = (0.95, 0.58, 0.36, 1.0)
        _TransmissionPower ("Transmission Focus Power", Range(1.0, 16.0)) = 4.5
        _TransmissionIntensity ("Transmission Intensity", Range(0.0, 2.0)) = 0.22

        [Header(Self Occlusion and Wetness)]
        _RootOcclusion ("Root Occlusion", Range(0.0, 1.0)) = 0.42
        _RootOcclusionLength ("Root Occlusion Length (v)", Range(0.02, 0.6)) = 0.22
        _InnerOcclusion ("Inner Strand Occlusion", Range(0.2, 1.0)) = 0.62
        _AmbientFill ("Ambient Color Fill", Range(0.0, 0.5)) = 0.14
        _Wetness ("Wetness", Range(0.0, 1.0)) = 0.0

        [Header(Ribbon Anti Aliasing and Coverage)]
        _MinPixelWidth ("Screen Space Min Pixel Width", Range(0.25, 3.0)) = 1.25
        _AlphaFadePower ("Subpixel Alpha Fade Power", Range(0.5, 2.0)) = 0.65
        _Opacity ("Opacity", Range(0.1, 1.0)) = 1.0
        // ForwardLit は MSAA AlphaToMask On でサブピクセル減衰を活かすため低閾値（既定 0.02）を用い、
        // AlphaToMask 無効の DepthOnly / ShadowCaster / DepthNormals は硬い輪郭抜けを防ぐため _AlphaCutoff（既定 0.28）を用いる。
        _ForwardAlphaCutoff ("Forward Alpha-to-Coverage Cutoff", Range(0.0, 0.5)) = 0.02
        _AlphaCutoff ("Depth / Shadow Alpha Cutoff", Range(0.01, 0.9)) = 0.28
    }

    SubShader
    {
        Tags
        {
            "RenderPipeline" = "UniversalPipeline"
            "RenderType" = "Opaque"
            "Queue" = "AlphaTest"
            "IgnoreProjector" = "True"
        }

        HLSLINCLUDE
        #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

        struct RibbonPointGpu
        {
            float3 position;
            float width;
            float3 tangent;
            float vCoord;
        };

        // Compute Shader (StrandExpand.compute) 出力バッファと描画パラメータ（MaterialPropertyBlock バインド）
        StructuredBuffer<RibbonPointGpu> _BabinskiRibbonPoints;
        uint _BabinskiPointsPerStrand;
        uint _BabinskiSegmentsPerStrand;
        uint _BabinskiStrandStartOffset;
        uint _BabinskiActiveStrandCount;

        // グローバル検証フラグ（Shader.SetGlobalFloat("_BabinskiSilhouetteMode", 1.0) で即座に白黒シルエット化）
        float _BabinskiSilhouetteMode;

        CBUFFER_START(UnityPerMaterial)
            half4 _BaseColor;
            half4 _TipColor;
            half _DiffuseWrap;

            half4 _PrimarySpecColor;
            half _PrimarySpecShift;
            half _PrimarySpecExponent;
            half _PrimarySpecIntensity;

            half4 _SecondarySpecColor;
            half _SecondarySpecShift;
            half _SecondarySpecExponent;
            half _SecondarySpecIntensity;
            half _SpecShiftJitter;

            half4 _TransmissionColor;
            half _TransmissionPower;
            half _TransmissionIntensity;

            half _RootOcclusion;
            half _RootOcclusionLength;
            half _InnerOcclusion;
            half _AmbientFill;
            half _Wetness;

            float _MinPixelWidth;
            float _AlphaFadePower;
            half _Opacity;
            half _ForwardAlphaCutoff;
            half _AlphaCutoff;
        CBUFFER_END

        struct ExpandedRibbonVertex
        {
            float3 positionWS;
            float3 tangentWS;
            float3 sideWS;
            float3 faceNormalWS;
            float vCoord;
            float uAcross;
            float coverageFade;
            float strandHash;
            float strandRadialProxy;
        };

        float3 SafeNormalize3(float3 v, float3 fallback)
        {
            float lenSq = dot(v, v);
            if (lenSq < 1e-10)
            {
                return fallback;
            }

            return v * rsqrt(lenSq);
        }

        float HashUintToFloat(uint x)
        {
            x ^= x >> 16;
            x *= 0x7FEB352Du;
            x ^= x >> 15;
            x *= 0x846CA68Bu;
            x ^= x >> 16;
            return (float)(x & 0x00FFFFFFu) * (1.0 / 16777216.0);
        }

        // Graphics.RenderPrimitives / RenderPrimitivesIndirect の SV_VertexID + SV_InstanceID から
        // カメラ（またはシャドウライト）向きリボン頂点を展開し、最小ピクセル幅クランプ＋アルファフェードを算出する。
        ExpandedRibbonVertex ExpandRibbonVertex(uint vertexID, uint instanceID, float3 orientDirOverride, bool useOrientOverride)
        {
            uint segs = max(_BabinskiSegmentsPerStrand, 1u);
            uint ptsPerStrand = max(_BabinskiPointsPerStrand, segs + 1u);
            uint vertsPerStrand = segs * 6u;

            // インスタンス描画（1インスタンス=1ストランド）と単一プロシージャル描画の両方へ透過対応
            uint rawLocalIdx = instanceID + (vertexID / vertsPerStrand);
            if (_BabinskiActiveStrandCount == 0u || rawLocalIdx >= _BabinskiActiveStrandCount)
            {
                // 範囲外 strandIdx は最終ストランドへ丸めて重複描画せず、幅 0 の退化三角形＋カバレッジ 0 で破棄する
                ExpandedRibbonVertex degenerate = (ExpandedRibbonVertex)0;
                degenerate.positionWS = float3(0.0, 0.0, 0.0);
                degenerate.tangentWS = float3(0.0, -1.0, 0.0);
                degenerate.sideWS = float3(1.0, 0.0, 0.0);
                degenerate.faceNormalWS = float3(0.0, 0.0, 1.0);
                degenerate.vCoord = 0.0;
                degenerate.uAcross = 0.5;
                degenerate.coverageFade = 0.0;
                degenerate.strandHash = 0.0;
                degenerate.strandRadialProxy = 0.0;
                return degenerate;
            }

            uint strandIdx = _BabinskiStrandStartOffset + rawLocalIdx;

            uint localVert = vertexID % vertsPerStrand;
            uint segIdx = min(localVert / 6u, segs - 1u);
            uint cornerIdx = localVert % 6u;

            bool isEndPoint = (cornerIdx == 2u || cornerIdx == 4u || cornerIdx == 5u);
            float sideSign = (cornerIdx == 1u || cornerIdx == 2u || cornerIdx == 4u) ? 1.0 : -1.0;

            uint pointIdx = strandIdx * ptsPerStrand + segIdx + (isEndPoint ? 1u : 0u);
            RibbonPointGpu pt = _BabinskiRibbonPoints[pointIdx];

            float3 centerWS = pt.position;
            float3 tangentWS = SafeNormalize3(pt.tangent, float3(0.0, -1.0, 0.0));
            float3 viewDirWS = useOrientOverride
                ? SafeNormalize3(orientDirOverride, float3(0.0, 1.0, 0.0))
                : SafeNormalize3(GetWorldSpaceViewDir(centerWS), float3(0.0, 0.0, 1.0));

            float3 rawSide = cross(tangentWS, viewDirWS);
            if (dot(rawSide, rawSide) < 1e-8)
            {
                float3 altAxis = abs(tangentWS.y) < 0.9 ? float3(0.0, 1.0, 0.0) : float3(1.0, 0.0, 0.0);
                rawSide = cross(tangentWS, altAxis);
            }
            float3 sideWS = SafeNormalize3(rawSide, float3(1.0, 0.0, 0.0));

            float3 faceNormalWS = SafeNormalize3(cross(sideWS, tangentWS), viewDirWS);
            if (dot(faceNormalWS, viewDirWS) < 0.0)
            {
                faceNormalWS = -faceNormalWS;
            }

            // Screen-space minimum width クランプ＋サブピクセル・アルファフェード（極細ストランドのちらつき防止）
            float physicalWidth = max(pt.width, 1e-5);
            float clampedWidth = physicalWidth;
            float coverageFade = 1.0;

            if (!useOrientOverride)
            {
                float4 centerCS = TransformWorldToHClip(centerWS);
                float projScaleY = max(abs(UNITY_MATRIX_P[1][1]), 1e-4);
                float screenH = max(_ScreenParams.y, 1.0);
                float worldPerPixel = (unity_OrthoParams.w > 0.5)
                    ? (2.0 / (projScaleY * screenH))
                    : (2.0 * max(abs(centerCS.w), 1e-4) / (projScaleY * screenH));

                float minWorldWidth = max(_MinPixelWidth, 0.0) * worldPerPixel;
                clampedWidth = max(physicalWidth, minWorldWidth);
                coverageFade = pow(saturate(physicalWidth / max(clampedWidth, 1e-6)), max(_AlphaFadePower, 0.25));
            }
            else
            {
                // シャドウマップ側では微小幅の抜け落ちを抑える下限のみ適用
                clampedWidth = max(physicalWidth, 0.0010);
            }

            ExpandedRibbonVertex result = (ExpandedRibbonVertex)0;
            result.positionWS = centerWS + sideWS * (sideSign * clampedWidth * 0.5);
            result.tangentWS = tangentWS;
            result.sideWS = sideWS;
            result.faceNormalWS = faceNormalWS;
            result.vCoord = pt.vCoord;
            result.uAcross = sideSign * 0.5 + 0.5;
            result.coverageFade = coverageFade;
            result.strandHash = HashUintToFloat(strandIdx ^ 0xA341316Cu);
            result.strandRadialProxy = HashUintToFloat(strandIdx ^ 0xC8013EA4u);
            return result;
        }

        half ComputeStrandCoverageAlpha(float coverageFade, float uAcross, float vCoord)
        {
            float crossOffset = uAcross * 2.0 - 1.0;
            float edgeProfile = saturate(1.0 - crossOffset * crossOffset * 0.28);
            float tipFade = smoothstep(1.0, 0.94, vCoord);
            return saturate((half)(coverageFade * edgeProfile * tipFade) * _Opacity);
        }

        // リボン幅方向 uAcross in [0, 1] から疑似円柱法線を復元する（ForwardLit / DepthNormals 共通）
        float3 ComputeCylindricalNormalWS(float3 sideWS, float3 faceNormalWS, float uAcross)
        {
            float3 side = SafeNormalize3(sideWS, float3(1.0, 0.0, 0.0));
            float3 face = SafeNormalize3(faceNormalWS, float3(0.0, 0.0, 1.0));
            float crossOffset = clamp(uAcross * 2.0 - 1.0, -1.0, 1.0);
            float cylZ = sqrt(saturate(1.0 - crossOffset * crossOffset));
            return SafeNormalize3(side * crossOffset + face * cylZ, face);
        }
        ENDHLSL

        Pass
        {
            Name "ForwardLit"
            Tags { "LightMode" = "UniversalForward" }

            Cull Off
            ZWrite On
            ZTest LEqual
            AlphaToMask On

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex VertForward
            #pragma fragment FragForward

            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE _MAIN_LIGHT_SHADOWS_SCREEN
            #pragma multi_compile _ _ADDITIONAL_LIGHTS_VERTEX _ADDITIONAL_LIGHTS
            #pragma multi_compile_fragment _ _ADDITIONAL_LIGHT_SHADOWS
            #pragma multi_compile_fragment _ _SHADOWS_SOFT
            #pragma multi_compile_fog

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

            struct VaryingsForward
            {
                float4 positionCS : SV_POSITION;
                float3 positionWS : TEXCOORD0;
                float3 tangentWS : TEXCOORD1;
                float3 sideWS : TEXCOORD2;
                float3 faceNormalWS : TEXCOORD3;
                float4 uvFadeHash : TEXCOORD4; // x: uAcross, y: vCoord, z: coverageFade, w: strandHash
                float2 radialFog : TEXCOORD5;  // x: strandRadialProxy, y: fogFactor
            };

            VaryingsForward VertForward(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                ExpandedRibbonVertex v = ExpandRibbonVertex(vertexID, instanceID, float3(0.0, 0.0, 0.0), false);

                VaryingsForward o;
                o.positionWS = v.positionWS;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.tangentWS = v.tangentWS;
                o.sideWS = v.sideWS;
                o.faceNormalWS = v.faceNormalWS;
                o.uvFadeHash = float4(v.uAcross, v.vCoord, v.coverageFade, v.strandHash);
                o.radialFog = float2(v.strandRadialProxy, ComputeFogFactor(o.positionCS.z));
                return o;
            }

            float3 BabinskiShiftTangent(float3 tangentWS, float3 normalWS, float shift)
            {
                return SafeNormalize3(tangentWS + normalWS * shift, tangentWS);
            }

            float KajiyaKaySpecular(float3 shiftedTangent, float3 viewDir, float3 lightDir, float exponent)
            {
                float3 halfVec = SafeNormalize3(lightDir + viewDir, viewDir);
                float dotTH = dot(shiftedTangent, halfVec);
                float sinTH = sqrt(saturate(1.0 - dotTH * dotTH));
                float dirAtten = smoothstep(-1.0, 0.0, dotTH);
                return dirAtten * pow(max(sinTH, 1e-4), exponent);
            }

            half3 EvaluateHairLight(
                Light light,
                half3 baseAlbedo,
                float3 tangentWS,
                float3 cylNormalWS,
                float3 viewDirWS,
                float vCoord,
                float strandHash,
                half wetness,
                half occlusion)
            {
                float3 L = SafeNormalize3(light.direction, float3(0.0, 1.0, 0.0));
                half shadowAtten = light.distanceAttenuation * light.shadowAttenuation;
                half3 radiance = light.color * shadowAtten;

                // 1. Kajiya-Kay 拡散反射（sin(T, L) ＋ラップ拡散）
                float dotTL = dot(tangentWS, L);
                float sinTL = sqrt(saturate(1.0 - dotTL * dotTL));
                float wrapNdotL = saturate((dot(cylNormalWS, L) + _DiffuseWrap) / (1.0 + _DiffuseWrap));
                half diffuseTerm = (half)lerp(wrapNdotL, sinTL, 0.55);
                half3 diffuse = baseAlbedo * diffuseTerm * radiance * occlusion;

                // 2. Kajiya-Kay Dual Specular（プライマリ白色＋セカンダリ毛髪色シフト、湿り気で艶を強調）
                float jitter = (strandHash - 0.5) * _SpecShiftJitter;
                float3 tPrimary = BabinskiShiftTangent(tangentWS, cylNormalWS, _PrimarySpecShift + jitter);
                float3 tSecondary = BabinskiShiftTangent(tangentWS, cylNormalWS, _SecondarySpecShift + jitter * 1.25);

                float wetSpecBoost = lerp(1.0, 1.65, wetness);
                float wetExpBoost = lerp(1.0, 1.45, wetness);

                float specPrimary = KajiyaKaySpecular(tPrimary, viewDirWS, L, _PrimarySpecExponent * wetExpBoost);
                float specSecondary = KajiyaKaySpecular(tSecondary, viewDirWS, L, _SecondarySpecExponent);

                half3 scatterTint = lerp(baseAlbedo, sqrt(max(baseAlbedo, (half3)1e-4)), (half)0.45);
                half3 primaryColor = _PrimarySpecColor.rgb * (_PrimarySpecIntensity * wetSpecBoost);
                half3 secondaryColor = (_SecondarySpecColor.rgb * scatterTint) * (_SecondarySpecIntensity * lerp(1.0, 0.75, wetness));
                half specAtten = (half)(sinTL * saturate(dot(cylNormalWS, L) * 0.65 + 0.35));
                half3 specular = (primaryColor * (half)specPrimary + secondaryColor * (half)specSecondary) * radiance * lerp(occlusion, (half)1.0, (half)0.35) * specAtten;

                // 3. Marschner 近似 透過（TT）バックライト項（逆光時の透け感）
                float backAlign = saturate(dot(viewDirWS, -L));
                float ttLobe = pow(max(backAlign, 1e-4), _TransmissionPower) * lerp(0.35, 1.0, sinTL);
                float tipTransmission = lerp(0.55, 1.0, smoothstep(0.25, 0.95, vCoord));
                half3 transRadiance = light.color * light.distanceAttenuation * lerp((half)0.28, (half)1.0, light.shadowAttenuation);
                half3 transmission = (_TransmissionColor.rgb * scatterTint) * (_TransmissionIntensity * (half)(ttLobe * tipTransmission)) * transRadiance;

                return diffuse + specular + transmission;
            }

            half4 FragForward(VaryingsForward input) : SV_Target
            {
                float uAcross = input.uvFadeHash.x;
                float vCoord = input.uvFadeHash.y;
                float coverageFade = input.uvFadeHash.z;
                float strandHash = input.uvFadeHash.w;
                float strandRadial = input.radialFog.x;

                half alpha = ComputeStrandCoverageAlpha(coverageFade, uAcross, vCoord);
                // 検証用・白黒シルエットモード（AlphaToMask 4x MSAA でのグレー帯化を防ぐため、閾値クリップ後に alpha=1.0 の完全黒出力）
                if (_BabinskiSilhouetteMode > 0.5)
                {
                    clip(alpha - max(_ForwardAlphaCutoff, (half)0.16));
                    return half4(0.0, 0.0, 0.0, 1.0);
                }

                // AlphaToMask On 前提の低閾値（既定 0.02）。深度/影パス（AlphaToMask 無効）は _AlphaCutoff（既定 0.28）を使用。
                clip(alpha - _ForwardAlphaCutoff);

                float3 viewDirWS = SafeNormalize3(GetWorldSpaceViewDir(input.positionWS), float3(0.0, 0.0, 1.0));
                float3 tangentWS = SafeNormalize3(input.tangentWS, float3(0.0, -1.0, 0.0));
                float3 sideWS = SafeNormalize3(input.sideWS, float3(1.0, 0.0, 0.0));
                float3 faceNormalWS = SafeNormalize3(input.faceNormalWS, viewDirWS);

                // リボン幅方向へ疑似円柱法線を復元し、陰影の立体感と DepthNormals パスの法線を一致させる
                float3 cylNormalWS = ComputeCylindricalNormalWS(sideWS, faceNormalWS, uAcross);

                half wetness = saturate(_Wetness);

                // 根元→毛先グラデーション＋ストランド微個体差＋湿り気暗化
                half3 rawAlbedo = lerp(_BaseColor.rgb, _TipColor.rgb, (half)smoothstep(0.25, 1.0, vCoord));
                half strandTint = (half)lerp(0.88, 1.12, strandHash);
                half wetDarken = (half)lerp(1.0, 0.58, wetness);
                half3 baseAlbedo = rawAlbedo * strandTint * wetDarken;

                // 根元オクルージョン＋内側ストランド簡易セルフオクルージョン
                half rootAo = (half)lerp(_RootOcclusion, 1.0, smoothstep(0.0, max(_RootOcclusionLength, 0.01), vCoord));
                half innerAo = (half)lerp(_InnerOcclusion, 1.0, strandRadial);
                half occlusion = rootAo * innerAo;

                // URP メインライト＋シャドウマップ受信（Cascade / ScreenSpace 両対応）
                #if defined(_MAIN_LIGHT_SHADOWS_SCREEN)
                float4 shadowCoord = float4(GetNormalizedScreenSpaceUV(input.positionCS), 0.0, 1.0);
                #else
                float4 shadowCoord = TransformWorldToShadowCoord(input.positionWS);
                #endif
                Light mainLight = GetMainLight(shadowCoord);

                half3 color = EvaluateHairLight(
                    mainLight,
                    baseAlbedo,
                    tangentWS,
                    cylNormalWS,
                    viewDirWS,
                    vCoord,
                    strandHash,
                    wetness,
                    occlusion);

                // URP 追加ライト
                #ifdef _ADDITIONAL_LIGHTS
                uint additionalLightCount = GetAdditionalLightsCount();
                for (uint lightIdx = 0u; lightIdx < additionalLightCount; lightIdx++)
                {
                    Light addLight = GetAdditionalLight(lightIdx, input.positionWS);
                    color += EvaluateHairLight(
                        addLight,
                        baseAlbedo,
                        tangentWS,
                        cylNormalWS,
                        viewDirWS,
                        vCoord,
                        strandHash,
                        wetness,
                        occlusion);
                }
                #endif

                // 環境光（SH アンビエント＋色潰れ防止フィル × 根元＆内側 AO）
                half3 ambient = (SampleSH(cylNormalWS) + (half3)_AmbientFill) * baseAlbedo * lerp((half)0.62, (half)1.0, occlusion);
                color += ambient;

                color = MixFog(color, input.radialFog.y);
                float ign = frac(52.9829189 * frac(dot(input.positionCS.xy, float2(0.06711056, 0.00583715))));
                half dither = (half)((frac(ign + strandHash) - 0.5) * 0.12);
                half ditheredAlpha = saturate(alpha + dither);
                return half4(color, ditheredAlpha);
            }
            ENDHLSL
        }

        Pass
        {
            Name "ShadowCaster"
            Tags { "LightMode" = "ShadowCaster" }

            ZWrite On
            ZTest LEqual
            ColorMask 0
            Cull Off

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex VertShadow
            #pragma fragment FragShadow
            #pragma multi_compile_vertex _ _CASTING_PUNCTUAL_LIGHT_SHADOW

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Shadows.hlsl"

            float3 _LightDirection;
            float3 _LightPosition;

            struct VaryingsShadow
            {
                float4 positionCS : SV_POSITION;
                float3 uvFade : TEXCOORD0; // x: uAcross, y: vCoord, z: coverageFade
            };

            VaryingsShadow VertShadow(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                ExpandedRibbonVertex v = ExpandRibbonVertex(vertexID, instanceID, _LightDirection, true);
                #if _CASTING_PUNCTUAL_LIGHT_SHADOW
                float3 lightDirWS = SafeNormalize3(_LightPosition - v.positionWS, float3(0.0, 1.0, 0.0));
                #else
                float3 lightDirWS = _LightDirection;
                #endif
                float3 biasedPosWS = ApplyShadowBias(v.positionWS, v.faceNormalWS, lightDirWS);
                float4 posCS = TransformWorldToHClip(biasedPosWS);

                #if UNITY_REVERSED_Z
                posCS.z = min(posCS.z, posCS.w * UNITY_NEAR_CLIP_VALUE);
                #else
                posCS.z = max(posCS.z, posCS.w * UNITY_NEAR_CLIP_VALUE);
                #endif

                VaryingsShadow o;
                o.positionCS = posCS;
                o.uvFade = float3(v.uAcross, v.vCoord, v.coverageFade);
                return o;
            }

            half4 FragShadow(VaryingsShadow input) : SV_Target
            {
                half alpha = ComputeStrandCoverageAlpha(input.uvFade.z, input.uvFade.x, input.uvFade.y);
                clip(alpha - _AlphaCutoff);
                return 0;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthOnly"
            Tags { "LightMode" = "DepthOnly" }

            ZWrite On
            ColorMask R
            Cull Off

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex VertDepth
            #pragma fragment FragDepth

            struct VaryingsDepth
            {
                float4 positionCS : SV_POSITION;
                float3 uvFade : TEXCOORD0;
            };

            VaryingsDepth VertDepth(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                ExpandedRibbonVertex v = ExpandRibbonVertex(vertexID, instanceID, float3(0.0, 0.0, 0.0), false);
                VaryingsDepth o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.uvFade = float3(v.uAcross, v.vCoord, v.coverageFade);
                return o;
            }

            half FragDepth(VaryingsDepth input) : SV_Target
            {
                half alpha = ComputeStrandCoverageAlpha(input.uvFade.z, input.uvFade.x, input.uvFade.y);
                clip(alpha - _AlphaCutoff);
                return 0;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthNormals"
            Tags { "LightMode" = "DepthNormals" }

            ZWrite On
            Cull Off

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex VertDepthNormals
            #pragma fragment FragDepthNormals

            struct VaryingsDepthNormals
            {
                float4 positionCS : SV_POSITION;
                float3 sideWS : TEXCOORD0;
                float3 faceNormalWS : TEXCOORD1;
                float3 uvFade : TEXCOORD2;
            };

            VaryingsDepthNormals VertDepthNormals(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                ExpandedRibbonVertex v = ExpandRibbonVertex(vertexID, instanceID, float3(0.0, 0.0, 0.0), false);
                VaryingsDepthNormals o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.sideWS = v.sideWS;
                o.faceNormalWS = v.faceNormalWS;
                o.uvFade = float3(v.uAcross, v.vCoord, v.coverageFade);
                return o;
            }

            half4 FragDepthNormals(VaryingsDepthNormals input) : SV_Target
            {
                half alpha = ComputeStrandCoverageAlpha(input.uvFade.z, input.uvFade.x, input.uvFade.y);
                clip(alpha - _AlphaCutoff);
                // ForwardLit と共通の疑似円柱法線を出力し、SSAO 等の画面空間エフェクトとの法線整合性を保つ
                float3 cylNormalWS = ComputeCylindricalNormalWS(input.sideWS, input.faceNormalWS, input.uvFade.x);
                return half4(NormalizeNormalPerPixel(cylNormalWS), 0.0);
            }
            ENDHLSL
        }
    }
}
