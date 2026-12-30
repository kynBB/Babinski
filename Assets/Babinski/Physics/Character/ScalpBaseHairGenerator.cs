using System;
using Babinski.Physics.Data;
using Unity.Mathematics;

namespace Babinski.Physics.Character
{
    /// <summary>
    /// 頭部ボーンローカル空間で保持される頭頂部ベース髪ガイドカーブの単一節点（SI 単位系）。
    /// 通常フレームは頭ボーン変換のみでワールド空間の GuideNodeGpu へ転写できる（Zero-GC）。
    /// </summary>
    public struct BaseHairGuideNode
    {
        public float3 LocalPosition;
        public float Radius;
        public quaternion LocalRotation;
    }

    /// <summary>
    /// 頭頂部ベース髪（動的集束ストランド）ガイドカーブ生成パラメータ（SI 単位系 [m]）。
    /// </summary>
    public struct BaseHairGenerationConfig
    {
        /// <summary>頭部ボーンローカル空間の頭楕円球中心と半径 [m]。</summary>
        public float3 HeadCenterLocal;
        public float3 HeadRadiiLocal;

        /// <summary>頭皮表面からの基本オフセット（髪の厚み・浮き防止の最小クリアランス）[m]。</summary>
        public float SurfaceLoftMeters;

        /// <summary>頭頂〜中腹にかけての自然なふっくらボリューム加算量 [m]。</summary>
        public float CrownLoftBoostMeters;

        /// <summary>結び目（TieFrame）開口へ収束させる断面半径 [m]（ヘアゴム内径より小さく保つ）。</summary>
        public float TieBundleDiskRadiusMeters;

        /// <summary>結び目直前での接線立ち上がりブレンド開始パラメータ u in [0.5, 0.92]。</summary>
        public float TieEntryBlendStart;

        /// <summary>結び目進入時の滑らか立ち上がり接線長 [m]。</summary>
        public float TieEntryTangentScaleMeters;

        /// <summary>ガイド断面半径（頭皮側 / 結び目側）[m]。</summary>
        public float ScalpPatchRadiusMeters;
        public float TieEntryPatchRadiusMeters;

        /// <summary>1 ガイドカーブあたりの節点数（ポニーテール本体の NodesPerRod と一致させる）。</summary>
        public int NodesPerCurve;

        public static BaseHairGenerationConfig Default => new BaseHairGenerationConfig
        {
            HeadCenterLocal = BodySdfFitProfile.DefaultHs2.HeadLocalCenter,
            HeadRadiiLocal = BodySdfFitProfile.DefaultHs2.HeadRadii,
            SurfaceLoftMeters = 0.0040f,
            CrownLoftBoostMeters = 0.0035f,
            TieBundleDiskRadiusMeters = 0.0105f,
            TieEntryBlendStart = 0.76f,
            TieEntryTangentScaleMeters = 0.022f,
            ScalpPatchRadiusMeters = 0.0115f,
            TieEntryPatchRadiusMeters = 0.0042f,
            NodesPerCurve = 21
        };

        public BaseHairGenerationConfig Sanitized()
        {
            BaseHairGenerationConfig c = this;
            c.HeadRadiiLocal = math.max(c.HeadRadiiLocal, new float3(ScalpBaseHairGenerator.MinHeadEllipsoidRadiusMeters));
            c.SurfaceLoftMeters = math.clamp(c.SurfaceLoftMeters, 0.0005f, 0.025f);
            c.CrownLoftBoostMeters = math.clamp(c.CrownLoftBoostMeters, 0.0f, 0.020f);
            c.TieBundleDiskRadiusMeters = math.clamp(c.TieBundleDiskRadiusMeters, 0.003f, 0.035f);
            c.TieEntryBlendStart = math.clamp(c.TieEntryBlendStart, 0.50f, 0.92f);
            c.TieEntryTangentScaleMeters = math.clamp(c.TieEntryTangentScaleMeters, 0.005f, 0.06f);
            c.ScalpPatchRadiusMeters = math.clamp(c.ScalpPatchRadiusMeters, 0.002f, 0.03f);
            c.TieEntryPatchRadiusMeters = math.clamp(c.TieEntryPatchRadiusMeters, 0.001f, 0.02f);
            c.NodesPerCurve = math.clamp(c.NodesPerCurve, 4, 64);
            return c;
        }
    }

    /// <summary>
    /// 方針1（頭頂部動的集束ベース髪）の純粋 C# カーブ生成器（UnityEngine 非依存）。
    /// 生え際・頭頂・側頭部・後頭部の各頭皮サンプリング点から、頭部楕円球 SDF 表面上を沿う
    /// 領域別測地線経路で現在の TieFrame へ集束させ、結び目直前で TieFrame 法線方向へ滑らかに立ち上げる。
    /// </summary>
    public static class ScalpBaseHairGenerator
    {
        /// <summary>頭部楕円球 SDF 距離評価・外側射影で共通適用する最小半径下限 [m]。</summary>
        internal const float MinHeadEllipsoidRadiusMeters = 0.03f;

        /// <summary>
        /// 頭皮サンプル群から頭部ローカル空間の集束ガイドカーブ群を生成して outputNodes へ書き込む。
        /// 結び目位置スライダー（ハイポニー〜ローポニー）操作時のみ呼び出し、通常フレームは頭ボーン変換のみ行う。
        /// </summary>
        public static int GenerateHeadLocalGuideCurves(
            ScalpSamplePoint[] scalpSamples,
            in TieFrame headLocalTieFrame,
            in BaseHairGenerationConfig rawConfig,
            BaseHairGuideNode[] outputNodes)
        {
            if (scalpSamples == null || scalpSamples.Length == 0 || outputNodes == null)
            {
                return 0;
            }

            BaseHairGenerationConfig cfg = rawConfig.Sanitized();
            int nodesPerCurve = cfg.NodesPerCurve;
            int curveCount = math.min(scalpSamples.Length, outputNodes.Length / nodesPerCurve);
            if (curveCount <= 0)
            {
                return 0;
            }

            float3 headCenter = cfg.HeadCenterLocal;
            float3 headRadii = cfg.HeadRadiiLocal;
            float3 tiePos = headLocalTieFrame.Position;
            quaternion tieRot = math.normalizesafe(headLocalTieFrame.Rotation);
            float3 tieForward = headLocalTieFrame.ForwardAxis;
            float3 tieRight = math.mul(tieRot, new float3(1.0f, 0.0f, 0.0f));
            float3 tieUp = math.mul(tieRot, new float3(0.0f, 1.0f, 0.0f));

            float3 tieDirEllipsoid = math.normalizesafe((tiePos - headCenter) / headRadii, new float3(0.0f, 0.0f, -1.0f));
            float invSegs = 1.0f / (nodesPerCurve - 1);

            for (int c = 0; c < curveCount; c++)
            {
                ScalpSamplePoint sample = scalpSamples[c];
                int baseIdx = c * nodesPerCurve;

                float3 startPos = sample.LocalPosition;
                float3 startDirEllipsoid = math.normalizesafe((startPos - headCenter) / headRadii, new float3(0.0f, 1.0f, 0.0f));

                // 結び目開口内の進入オフセット（頭頂は上・左右側頭は左右・後頭下部は下へ自然整列させねじれ交差を防止）
                // 射影が退化した場合も零ベクトルへ潰さず math.normalizesafe による決定的な単位方向へフォールバックする
                float3 startFromTie = startPos - tiePos;
                float2 tiePlaneProj = new float2(
                    math.dot(startFromTie, tieRight),
                    math.dot(startFromTie, tieUp));
                float projLen = math.length(tiePlaneProj);
                float2 fallbackPlaneDir = math.normalizesafe(
                    new float2(startDirEllipsoid.x, startDirEllipsoid.y),
                    new float2(0.0f, 1.0f));
                float2 tiePlaneDir = projLen > 1e-5f
                    ? (tiePlaneProj / projLen)
                    : fallbackPlaneDir;

                // 結び目開口の内側 75% 以内に収束させ、ヘアゴムから毛束がはみ出さないようにする
                float minClearance = cfg.SurfaceLoftMeters * 0.25f;
                float ringFrac = sample.Region == ScalpRegion.Crown ? 0.55f : 0.72f;
                float3 tieEntryPos = ProjectOutsideHeadEllipsoid(
                    tiePos +
                    tieRight * (tiePlaneDir.x * cfg.TieBundleDiskRadiusMeters * ringFrac) +
                    tieUp * (tiePlaneDir.y * cfg.TieBundleDiskRadiusMeters * ringFrac),
                    headCenter,
                    headRadii,
                    minClearance);
                float3 tieEntryDirEllipsoid = math.normalizesafe((tieEntryPos - headCenter) / headRadii, tieDirEllipsoid);

                // 領域別の安全な中間ウェイポイント（前髪生え際→ローポニーでも顔面を突き抜けず頭頂経由で回す）
                float3 midDirEllipsoid = ComputeSafeMidpointDirection(startDirEllipsoid, tieEntryDirEllipsoid, sample.Region);

                float totalChord = math.distance(startPos, tieEntryPos);
                float loftScale = math.smoothstep(0.010f, 0.050f, totalChord);

                float u0 = cfg.TieEntryBlendStart;
                float3 b0 = EvaluateScalpPathPoint(
                    u0,
                    startPos,
                    startDirEllipsoid,
                    midDirEllipsoid,
                    tieEntryDirEllipsoid,
                    headCenter,
                    headRadii,
                    cfg,
                    loftScale,
                    minClearance);
                float du = math.min(0.02f, invSegs * 0.5f);
                float3 p0Prev = EvaluateScalpPathPoint(
                    math.max(0.0f, u0 - du),
                    startPos,
                    startDirEllipsoid,
                    midDirEllipsoid,
                    tieEntryDirEllipsoid,
                    headCenter,
                    headRadii,
                    cfg,
                    loftScale,
                    minClearance);
                float3 p0Next = EvaluateScalpPathPoint(
                    math.min(1.0f, u0 + du),
                    startPos,
                    startDirEllipsoid,
                    midDirEllipsoid,
                    tieEntryDirEllipsoid,
                    headCenter,
                    headRadii,
                    cfg,
                    loftScale,
                    minClearance);
                float3 chordVec = tieEntryPos - b0;
                float chordLen = math.length(chordVec);
                float3 entryTangentDir = math.normalizesafe(p0Next - p0Prev, math.normalizesafe(chordVec, tieForward));

                float endClearance = math.max(0.0f, EvaluateHeadEllipsoidDistance(tieEntryPos, headCenter, headRadii) - minClearance);
                float h0 = math.min(chordLen * 0.40f, cfg.TieEntryTangentScaleMeters);

                float3 b1 = ProjectOutsideHeadEllipsoid(b0 + entryTangentDir * h0, headCenter, headRadii, minClearance);
                float3 b2 = ComputeTieEntryBezierControlPoint(
                    b0,
                    tieEntryPos,
                    tieEntryDirEllipsoid,
                    entryTangentDir,
                    tieForward,
                    chordLen,
                    endClearance,
                    headCenter,
                    headRadii,
                    cfg.TieEntryTangentScaleMeters,
                    minClearance);
                float3 b3 = tieEntryPos;

                // 1. 頭部楕円球 SDF 表面沿いの測地線曲線＋結び目直前の3次ベジェ立ち上がり遷移
                for (int k = 0; k < nodesPerCurve; k++)
                {
                    float u = k * invSegs;
                    float3 pathPos;
                    if (u <= u0)
                    {
                        pathPos = EvaluateScalpPathPoint(
                            u,
                            startPos,
                            startDirEllipsoid,
                            midDirEllipsoid,
                            tieEntryDirEllipsoid,
                            headCenter,
                            headRadii,
                            cfg,
                            loftScale,
                            minClearance);
                    }
                    else
                    {
                        float s = math.saturate((u - u0) / math.max(1e-4f, 1.0f - u0));
                        float om = 1.0f - s;
                        float3 bezierPos =
                            (om * om * om) * b0 +
                            (3.0f * om * om * s) * b1 +
                            (3.0f * om * s * s) * b2 +
                            (s * s * s) * b3;
                        pathPos = k == nodesPerCurve - 1
                            ? b3
                            : ProjectOutsideHeadEllipsoid(bezierPos, headCenter, headRadii, minClearance);
                    }

                    float radius = math.lerp(
                        cfg.ScalpPatchRadiusMeters,
                        cfg.TieEntryPatchRadiusMeters,
                        math.smoothstep(0.20f, 1.0f, u));

                    outputNodes[baseIdx + k] = new BaseHairGuideNode
                    {
                        LocalPosition = pathPos,
                        Radius = radius,
                        LocalRotation = quaternion.identity
                    };
                }

                // 2. 各節点のマテリアルフレーム（+Z: 曲線接線、+Y: 頭部外向き法線沿い）を構築
                for (int k = 0; k < nodesPerCurve; k++)
                {
                    float3 pos = outputNodes[baseIdx + k].LocalPosition;
                    float3 tangent;
                    if (k == 0)
                    {
                        tangent = outputNodes[baseIdx + 1].LocalPosition - pos;
                    }
                    else if (k == nodesPerCurve - 1)
                    {
                        tangent = tieForward;
                    }
                    else
                    {
                        tangent = outputNodes[baseIdx + k + 1].LocalPosition - outputNodes[baseIdx + k - 1].LocalPosition;
                    }

                    float3 unitTangent = math.normalizesafe(tangent, tieForward);
                    float3 outwardHint = math.normalizesafe((pos - headCenter) / (headRadii * headRadii), new float3(0.0f, 1.0f, 0.0f));
                    quaternion frame = BuildCurveMaterialFrame(unitTangent, outwardHint);

                    BaseHairGuideNode node = outputNodes[baseIdx + k];
                    node.LocalRotation = frame;
                    outputNodes[baseIdx + k] = node;
                }
            }

            return curveCount;
        }

        /// <summary>
        /// 頭部楕円球 SDF の近似符号付き距離 [m]（正＝外側、負＝内側）。テストおよび射影ガード用。
        /// </summary>
        public static float EvaluateHeadEllipsoidDistance(float3 localPos, float3 headCenterLocal, float3 headRadiiLocal)
        {
            float3 r = math.max(headRadiiLocal, new float3(MinHeadEllipsoidRadiusMeters));
            float3 p = localPos - headCenterLocal;
            float k0 = math.length(p / r);
            if (k0 < 1e-6f)
            {
                return -math.cmin(r);
            }

            float k1 = math.length(p / (r * r));
            if (k1 <= 1e-12f)
            {
                return -math.cmin(r);
            }

            return k0 * (k0 - 1.0f) / k1;
        }

        private static float3 ComputeTieEntryBezierControlPoint(
            float3 b0,
            float3 tieEntryPos,
            float3 tieEntryDirEllipsoid,
            float3 entryTangentDir,
            float3 tieForward,
            float chordLen,
            float endClearance,
            float3 headCenter,
            float3 headRadii,
            float tieEntryTangentScaleMeters,
            float minClearance)
        {
            float3 clampedRadii = math.max(headRadii, new float3(MinHeadEllipsoidRadiusMeters));
            float h1Max = math.min(chordLen * 0.40f, tieEntryTangentScaleMeters * 0.5f);
            float h1Floor = math.min(h1Max, 0.004f);
            float h1Normal = math.min(h1Max, endClearance * 0.85f);

            // 零長契約: h1Floor <= 1e-5f（約 10 µm。Sanitized() により tieEntryTangentScaleMeters >= 0.005 m
            // が保証されるため、実際には chordLen <= 2.5e-5 m ≈ 25 µm で b0 と tieEntryPos がほぼ一致する
            // 極小スケール条件）では tieEntryPos をそのまま返して意図的に b2 = b3 とする。
            // この場合 3 次ベジェ終端接線 B'(1) = 3 * (b3 - b2) は零化し得るが、25 µm 未満での数値ノイズ・
            // オーバーシュートを避けることを優先する。なお終端節点（k == nodesPerCurve - 1）のマテリアルフレームは
            // 明示的に tangent = tieForward を使うため姿勢フレーム自体は退化しない。
            if (h1Floor <= 1e-5f)
            {
                return tieEntryPos;
            }

            if (h1Normal >= h1Floor)
            {
                float3 normalB2 = ProjectOutsideHeadEllipsoid(
                    tieEntryPos - tieForward * h1Normal,
                    headCenter,
                    clampedRadii,
                    minClearance);
                if (math.distance(normalB2, tieEntryPos) >= h1Floor * 0.5f)
                {
                    return normalB2;
                }
            }

            // 終端クリアランス不足または外側射影で b2 が b3 へ潰れる場合、
            // 楕円球接平面方向へ制御点を逃がして 3 次ベジェ終端接線の零化を防ぐ。
            float3 endOutwardNormal = math.normalizesafe(
                (tieEntryPos - headCenter) / (clampedRadii * clampedRadii),
                tieEntryDirEllipsoid);

            float3 backChord = b0 - tieEntryPos;
            float3 tangentFromChord = backChord - endOutwardNormal * math.dot(backChord, endOutwardNormal);
            float3 tangentFromEntry = -entryTangentDir - endOutwardNormal * math.dot(-entryTangentDir, endOutwardNormal);
            float3 fallbackAxis = math.abs(endOutwardNormal.y) < 0.9f
                ? new float3(0.0f, 1.0f, 0.0f)
                : new float3(1.0f, 0.0f, 0.0f);
            float3 fallbackTangent = math.normalizesafe(math.cross(endOutwardNormal, fallbackAxis), new float3(1.0f, 0.0f, 0.0f));
            float3 tangentBackDir = math.normalizesafe(
                tangentFromChord,
                math.normalizesafe(tangentFromEntry, fallbackTangent));

            float h1Tangent = math.sqrt(math.max(0.0f, h1Floor * h1Floor - h1Normal * h1Normal));
            float3 b2 = ProjectOutsideHeadEllipsoid(
                tieEntryPos - tieForward * h1Normal + tangentBackDir * h1Tangent,
                headCenter,
                clampedRadii,
                minClearance);

            if (math.distance(b2, tieEntryPos) < h1Floor * 0.5f)
            {
                b2 = ProjectOutsideHeadEllipsoid(
                    tieEntryPos + tangentBackDir * h1Floor,
                    headCenter,
                    clampedRadii,
                    minClearance);
            }

            return b2;
        }

        private static float3 EvaluateScalpPathPoint(
            float u,
            float3 startPos,
            float3 startDirEllipsoid,
            float3 midDirEllipsoid,
            float3 targetDirEllipsoid,
            float3 headCenter,
            float3 headRadii,
            in BaseHairGenerationConfig cfg,
            float loftScale,
            float minClearance)
        {
            float3 clampedRadii = math.max(headRadii, new float3(MinHeadEllipsoidRadiusMeters));

            // 2次球面ベジェ（SLERP ネスティング）で滑らかな頭表経路を生成
            float3 dirA = SlerpUnit(startDirEllipsoid, midDirEllipsoid, u);
            float3 dirB = SlerpUnit(midDirEllipsoid, targetDirEllipsoid, u);
            float3 dirOnSphere = SlerpUnit(dirA, dirB, u);

            float3 surfacePoint = headCenter + dirOnSphere * clampedRadii;
            float3 surfaceNormal = math.normalizesafe(dirOnSphere / clampedRadii, dirOnSphere);

            // 生え際起点は実メッシュ位置へ滑らかに接続し、短距離カーブでの急峻なロフト段差を抑える
            float rootSnap = 1.0f - math.smoothstep(0.0f, 0.14f, u);
            float baseLoft = cfg.SurfaceLoftMeters *
                             (0.35f + 0.65f * loftScale * math.smoothstep(0.0f, 0.35f, u) * (1.0f - 0.5f * math.smoothstep(0.80f, 1.0f, u)));
            float loft = baseLoft + (cfg.CrownLoftBoostMeters * loftScale) * math.sin(math.PI * u);

            float3 pathPos = math.lerp(
                surfacePoint + surfaceNormal * loft,
                startPos + surfaceNormal * (cfg.SurfaceLoftMeters * 0.35f),
                rootSnap);

            // 頭部楕円球 SDF の内側へ貫通しないことを厳格保証
            return ProjectOutsideHeadEllipsoid(pathPos, headCenter, clampedRadii, minClearance);
        }

        private static float3 ComputeSafeMidpointDirection(float3 startDir, float3 tieDir, ScalpRegion region)
        {
            float3 bias;
            switch (region)
            {
                case ScalpRegion.Hairline:
                    // 生え際中央は頭頂越え、左右こめかみ寄りは側頭〜頭頂斜め上を経由して顔面回避
                    bias = math.normalize(new float3(startDir.x * 0.45f, 1.0f, 0.05f));
                    break;

                case ScalpRegion.Crown:
                    bias = math.normalize(new float3(startDir.x * 0.25f, 1.0f, -0.18f));
                    break;

                case ScalpRegion.SideLeft:
                    bias = math.normalize(new float3(-1.0f, 0.32f, -0.22f));
                    break;

                case ScalpRegion.SideRight:
                    bias = math.normalize(new float3(1.0f, 0.32f, -0.22f));
                    break;

                case ScalpRegion.Occiput:
                    bias = math.normalizesafe(startDir + tieDir, new float3(0.0f, 0.15f, -1.0f));
                    break;

                default:
                    bias = new float3(0.0f, 1.0f, -0.10f);
                    break;
            }

            // 始点と終点が反対側に近いほど領域バイアスを強め、対蹠特異点や顔面通過を防ぐ
            float alignment = math.dot(startDir, tieDir);
            float arcFade = 1.0f - math.smoothstep(0.65f, 0.985f, alignment);
            float biasWeight = math.lerp(1.15f, 0.22f, math.saturate(alignment * 0.5f + 0.5f)) * arcFade;
            if (region == ScalpRegion.Occiput)
            {
                biasWeight *= 0.25f;
            }

            float3 mid = startDir + tieDir + bias * biasWeight;
            return math.normalizesafe(mid, bias);
        }

        private static float3 SlerpUnit(float3 a, float3 b, float t)
        {
            float3 na = math.normalizesafe(a, new float3(0.0f, 1.0f, 0.0f));
            float3 nb = math.normalizesafe(b, new float3(0.0f, 0.0f, -1.0f));
            float dot = math.clamp(math.dot(na, nb), -1.0f, 1.0f);

            if (dot > 0.9995f)
            {
                return math.normalizesafe(math.lerp(na, nb, t), na);
            }

            if (dot < -0.9995f)
            {
                float3 ortho = math.normalizesafe(math.cross(na, new float3(0.0f, 1.0f, 0.0f)), new float3(1.0f, 0.0f, 0.0f));
                float angle = math.PI * t;
                return math.normalizesafe(na * math.cos(angle) + ortho * math.sin(angle), na);
            }

            float theta = math.acos(dot);
            float invSin = 1.0f / math.max(math.sin(theta), 1e-6f);
            float w0 = math.sin((1.0f - t) * theta) * invSin;
            float w1 = math.sin(t * theta) * invSin;
            return math.normalizesafe(na * w0 + nb * w1, na);
        }

        private static float3 ProjectOutsideHeadEllipsoid(float3 localPos, float3 headCenter, float3 headRadii, float minClearance)
        {
            float3 clampedRadii = math.max(headRadii, new float3(MinHeadEllipsoidRadiusMeters));
            float d = EvaluateHeadEllipsoidDistance(localPos, headCenter, clampedRadii);
            if (d >= minClearance)
            {
                return localPos;
            }

            float3 rel = localPos - headCenter;
            float3 normal = math.normalizesafe(rel / (clampedRadii * clampedRadii), math.normalizesafe(rel, new float3(0.0f, 1.0f, 0.0f)));
            return localPos + normal * (minClearance - d);
        }

        private static quaternion BuildCurveMaterialFrame(float3 tangent, float3 outwardUpHint)
        {
            float3 zAxis = math.normalizesafe(tangent, new float3(0.0f, 0.0f, -1.0f));
            float3 xAxis = math.cross(outwardUpHint, zAxis);
            if (math.lengthsq(xAxis) < 1e-6f)
            {
                float3 alt = math.abs(zAxis.y) < 0.9f ? new float3(0.0f, 1.0f, 0.0f) : new float3(1.0f, 0.0f, 0.0f);
                xAxis = math.cross(alt, zAxis);
            }

            xAxis = math.normalize(xAxis);
            float3 yAxis = math.normalize(math.cross(zAxis, xAxis));
            return math.normalizesafe(new quaternion(new float3x3(xAxis, yAxis, zAxis)));
        }
    }
}
