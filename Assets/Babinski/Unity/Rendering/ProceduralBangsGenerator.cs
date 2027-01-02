using Babinski.Physics.Character;
using Unity.Mathematics;

namespace Babinski.Unity.Rendering
{
    /// <summary>
    /// 頭部ボーンローカル空間にプロシージャルな前髪（14束）および顔周りサイドバング（左右計8束）の
    /// ガイドカーブ群を生成する純粋計算ユーティリティ（Zero-GC / 任意素体の頭楕円球に自動スケール）。
    /// すべての節点は頭部楕円球 SDF の外側に最小クリアランスを確保して配置され、
    /// 目・眉を妨げずに額際の生え際と側頭エッジを滑らかに覆う。
    /// </summary>
    public static class ProceduralBangsGenerator
    {
        public const int FrontBangsCurveCount = 14;
        public const int SideLockCurveCount = 8;
        public const int DefaultBangsCurveCount = FrontBangsCurveCount + SideLockCurveCount;

        private const float MinHeadRadiusMeters = 0.03f;
        private const float FrontMinClearanceMeters = 0.0025f;
        private const float SideMinClearanceMeters = 0.0060f;
        private const float PartCenterNormX = 0.16f;

        /// <summary>
        /// 指定した頭楕円球パラメータに適合する前髪・サイドバングガイドカーブ群を outputNodes へ書き込む。
        /// 返り値は実際に書き込んだカーブ本数（通常 22 本）。
        /// </summary>
        public static int GenerateHeadLocalBangsCurves(
            float3 headCenterLocal,
            float3 headRadiiLocal,
            int nodesPerCurve,
            BaseHairGuideNode[] outputNodes,
            int outputNodeOffset = 0)
        {
            if (outputNodes == null || outputNodeOffset < 0)
            {
                return 0;
            }

            int safeNodes = math.clamp(nodesPerCurve, 4, 64);
            int remainingCurves = (outputNodes.Length - outputNodeOffset) / safeNodes;
            int curveCount = math.min(DefaultBangsCurveCount, remainingCurves);
            if (curveCount <= 0)
            {
                return 0;
            }

            float3 radii = math.max(headRadiiLocal, new float3(MinHeadRadiusMeters));
            float invSegs = 1.0f / (safeNodes - 1);

            int written = 0;

            // 1. Front Bangs（14束: 額を横切り自然なオフセンター分け目を形成、眉ライン上でふんわり先細りにして両目・眉を確保）
            int frontCount = math.min(FrontBangsCurveCount, curveCount);
            for (int i = 0; i < frontCount; i++)
            {
                float t = frontCount > 1 ? (i / (float)(frontCount - 1)) : 0.5f;
                float xNorm = math.lerp(-0.68f, 0.68f, t);

                // 分け目からの距離・方向で自然なサイドスイープと柔らかい不揃い長さを形成（鋸歯状を解消）
                float dxPart = xNorm - PartCenterNormX;
                float partDist = math.abs(dxPart);
                float sweepSign = dxPart >= 0.0f ? 1.0f : -1.0f;
                float edgeFrac = math.abs(xNorm) / 0.68f;

                // 開始点: 頭頂寄り生え際（y_norm 0.76..0.93）から頭皮ベース髪と面一に接続
                float startY = math.lerp(0.92f, 0.77f, edgeFrac * edgeFrac);
                startY = math.clamp(startY, 0.75f, 0.94f);
                float startZ = math.clamp(math.sqrt(math.max(0.06f, 1.0f - xNorm * xNorm * 0.70f - startY * startY * 0.56f)) * 0.72f, 0.30f, 0.62f);

                // 終端: 中央は軽く眉上、外側へ向かうほど滑らかに長くなってこめかみ隙間を完全に閉じる
                float waveLen = math.sin(i * 1.73f) * 0.016f;
                float endX = math.clamp(xNorm + sweepSign * math.lerp(0.045f, 0.095f, math.smoothstep(0.0f, 0.55f, partDist)), -0.76f, 0.76f);
                float endY = math.lerp(0.15f, -0.02f, edgeFrac * edgeFrac) + waveLen;
                endY = math.clamp(endY, -0.04f, 0.19f);
                float endZ = math.clamp(math.sqrt(math.max(0.10f, 1.0f - endX * endX * 0.65f - endY * endY * 0.55f)) * 0.92f, 0.50f, 0.92f);

                // 根元は頭皮と面一に抑えて段差を消し、中腹〜毛先でふんわり額から浮かせる
                float startLoft = 0.0022f;
                float midLoft = math.lerp(0.0085f, 0.0135f, 1.0f - 0.50f * math.abs(xNorm));
                float endLoft = 0.0105f + 0.0028f * (1.0f - edgeFrac);

                float3 startDir = math.normalize(new float3(xNorm * 0.92f, startY, startZ));
                float3 endDir = math.normalize(new float3(endX, endY, endZ));
                float3 midDir = math.normalize(math.lerp(startDir, endDir, 0.48f) + new float3(sweepSign * 0.040f, 0.07f, 0.12f));

                float rootRadius = math.lerp(0.0220f, 0.0195f, edgeFrac) * (1.0f + 0.08f * math.cos(i * 2.11f));
                float tipRadius = 0.0085f;

                WriteSingleBangsCurve(
                    outputNodes,
                    outputNodeOffset + written * safeNodes,
                    safeNodes,
                    invSegs,
                    headCenterLocal,
                    radii,
                    startDir,
                    midDir,
                    endDir,
                    startLoft,
                    midLoft,
                    endLoft,
                    FrontMinClearanceMeters,
                    rootRadius,
                    tipRadius);

                written++;
            }

            // 2. Side-Framing / Temple Locks（左右各4束 = 計8束: 塗り側頭エッジを覆い耳前から頬・顎へ流れる）
            int sideCount = math.min(SideLockCurveCount, curveCount - written);
            for (int i = 0; i < sideCount; i++)
            {
                bool isRight = (i % 2) == 1;
                int pairIdx = i / 2; // 0..3（0=前寄り短め, 3=耳前長め）
                float sideSign = isRight ? 1.0f : -1.0f;
                float pairT = pairIdx / 3.0f;

                float absStartX = math.lerp(0.66f, 0.92f, pairT);
                float startY = math.lerp(0.64f, 0.46f, pairT);
                float startZ = math.lerp(0.58f, 0.36f, pairT);

                float absEndX = math.lerp(0.70f, 0.88f, pairT);
                float endY = math.lerp(-0.46f, -0.86f, pairT);
                float endZ = math.lerp(0.54f, 0.35f, pairT);

                // 中腹で頬の外側へ柔らかく膨らませ、毛先は顎ライン方向へわずかに内側カーブ
                float midX = sideSign * math.lerp(0.84f, 1.02f, pairT);
                float midY = math.lerp(0.08f, -0.14f, pairT);
                float midZ = math.lerp(0.56f, 0.38f, pairT);

                float3 startPos = headCenterLocal + math.normalize(new float3(sideSign * absStartX, startY, startZ)) * radii;
                float3 midPos = headCenterLocal + math.normalize(new float3(midX, midY, midZ)) * radii;
                float3 endPos = headCenterLocal + math.normalize(new float3(sideSign * absEndX, endY, endZ)) * radii;

                float3 startOut = math.normalizesafe((startPos - headCenterLocal) / (radii * radii), new float3(sideSign, 0.5f, 0.5f));
                float3 midOut = math.normalizesafe((midPos - headCenterLocal) / (radii * radii), new float3(sideSign, 0.0f, 0.4f));
                float3 endOut = math.normalizesafe((endPos - headCenterLocal) / (radii * radii), new float3(sideSign, -0.2f, 0.4f));

                float3 p0 = startPos + startOut * 0.0025f;
                float3 p1 = midPos + midOut * math.lerp(0.0145f, 0.0210f, pairT);
                // 毛先を顎方向へ軽く寄せつつ頭楕円球・頬メッシュから十分外側を保つ
                float3 inwardCurl = new float3(-sideSign * 0.0055f, 0.0f, 0.0080f);
                float3 p2 = endPos + endOut * math.lerp(0.0165f, 0.0220f, pairT) + inwardCurl;

                float rootRadius = math.lerp(0.0175f, 0.0195f, pairT);
                float tipRadius = 0.0055f;

                WriteSingleWorldControlCurve(
                    outputNodes,
                    outputNodeOffset + written * safeNodes,
                    safeNodes,
                    invSegs,
                    headCenterLocal,
                    radii,
                    p0,
                    p1,
                    p2,
                    SideMinClearanceMeters,
                    rootRadius,
                    tipRadius);

                written++;
            }

            return written;
        }

        private static void WriteSingleBangsCurve(
            BaseHairGuideNode[] outputNodes,
            int baseIdx,
            int nodesPerCurve,
            float invSegs,
            float3 headCenter,
            float3 headRadii,
            float3 startDir,
            float3 midDir,
            float3 endDir,
            float startLoft,
            float midLoft,
            float endLoft,
            float minClearance,
            float rootRadius,
            float tipRadius)
        {
            for (int k = 0; k < nodesPerCurve; k++)
            {
                float u = k * invSegs;
                float3 dirA = SlerpUnit(startDir, midDir, u);
                float3 dirB = SlerpUnit(midDir, endDir, u);
                float3 unitDir = SlerpUnit(dirA, dirB, u);

                float3 surfacePoint = headCenter + unitDir * headRadii;
                float3 surfaceNormal = math.normalizesafe(unitDir / headRadii, unitDir);

                float om = 1.0f - u;
                float loft = om * om * startLoft + 2.0f * om * u * midLoft + u * u * endLoft;
                float3 pos = ProjectOutsideEllipsoid(surfacePoint + surfaceNormal * loft, headCenter, headRadii, minClearance);

                // 根元→中腹はしっかりした帯幅を保ち、先端へ向けて繊細に先細りさせる
                float radius = math.lerp(rootRadius, tipRadius, math.smoothstep(0.55f, 1.0f, u));
                outputNodes[baseIdx + k] = new BaseHairGuideNode
                {
                    LocalPosition = pos,
                    Radius = radius,
                    LocalRotation = quaternion.identity
                };
            }

            AssignCurveFrames(outputNodes, baseIdx, nodesPerCurve, headCenter, headRadii);
        }

        private static void WriteSingleWorldControlCurve(
            BaseHairGuideNode[] outputNodes,
            int baseIdx,
            int nodesPerCurve,
            float invSegs,
            float3 headCenter,
            float3 headRadii,
            float3 p0,
            float3 p1,
            float3 p2,
            float minClearance,
            float rootRadius,
            float tipRadius)
        {
            for (int k = 0; k < nodesPerCurve; k++)
            {
                float u = k * invSegs;
                float om = 1.0f - u;
                float3 pos = om * om * p0 + 2.0f * om * u * p1 + u * u * p2;
                pos = ProjectOutsideEllipsoid(pos, headCenter, headRadii, minClearance);

                float radius = math.lerp(rootRadius, tipRadius, math.smoothstep(0.50f, 1.0f, u));
                outputNodes[baseIdx + k] = new BaseHairGuideNode
                {
                    LocalPosition = pos,
                    Radius = radius,
                    LocalRotation = quaternion.identity
                };
            }

            AssignCurveFrames(outputNodes, baseIdx, nodesPerCurve, headCenter, headRadii);
        }

        private static void AssignCurveFrames(
            BaseHairGuideNode[] outputNodes,
            int baseIdx,
            int nodesPerCurve,
            float3 headCenter,
            float3 headRadii)
        {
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
                    tangent = pos - outputNodes[baseIdx + k - 1].LocalPosition;
                }
                else
                {
                    tangent = outputNodes[baseIdx + k + 1].LocalPosition - outputNodes[baseIdx + k - 1].LocalPosition;
                }

                float3 zAxis = math.normalizesafe(tangent, new float3(0.0f, -1.0f, 0.0f));
                float3 outwardHint = math.normalizesafe((pos - headCenter) / (headRadii * headRadii), new float3(0.0f, 0.0f, 1.0f));
                float3 xAxis = math.cross(outwardHint, zAxis);
                if (math.lengthsq(xAxis) < 1e-6f)
                {
                    float3 alt = math.abs(zAxis.y) < 0.9f ? new float3(0.0f, 1.0f, 0.0f) : new float3(1.0f, 0.0f, 0.0f);
                    xAxis = math.cross(alt, zAxis);
                }

                xAxis = math.normalize(xAxis);
                float3 yAxis = math.normalize(math.cross(zAxis, xAxis));

                BaseHairGuideNode node = outputNodes[baseIdx + k];
                node.LocalRotation = math.normalizesafe(new quaternion(new float3x3(xAxis, yAxis, zAxis)));
                outputNodes[baseIdx + k] = node;
            }
        }

        private static float3 ProjectOutsideEllipsoid(float3 localPos, float3 headCenter, float3 headRadii, float minClearance)
        {
            float d = ScalpBaseHairGenerator.EvaluateHeadEllipsoidDistance(localPos, headCenter, headRadii);
            if (d >= minClearance)
            {
                return localPos;
            }

            float3 rel = localPos - headCenter;
            float3 normal = math.normalizesafe(rel / (headRadii * headRadii), math.normalizesafe(rel, new float3(0.0f, 1.0f, 1.0f)));
            return localPos + normal * (minClearance - d);
        }

        private static float3 SlerpUnit(float3 a, float3 b, float t)
        {
            float3 na = math.normalizesafe(a, new float3(0.0f, 1.0f, 0.0f));
            float3 nb = math.normalizesafe(b, new float3(0.0f, 0.0f, 1.0f));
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
    }
}
