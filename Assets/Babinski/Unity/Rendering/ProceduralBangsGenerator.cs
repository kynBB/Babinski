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
        private const float SideMinClearanceMeters = 0.0075f;
        // 前髪 xNorm in [-0.70, +0.70]（幅 1.40）上で左 0.84 / 右 0.56 の厳密な 6:4 分け目位置
        private const float PartCenterNormX = 0.14f;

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

            // 1. Front Bangs（14束: 6:4 非対称の流しシースルー／カーテンバング、眉〜上まつ毛ラインで繊細に先細り）
            int frontCount = math.min(FrontBangsCurveCount, curveCount);
            for (int i = 0; i < frontCount; i++)
            {
                float t = frontCount > 1 ? (i / (float)(frontCount - 1)) : 0.5f;
                float xNorm = math.lerp(-0.70f, 0.70f, t);

                // 分け目からの距離・方向で滑らかな 6:4 サイドスイープと自然な不揃い長さを形成
                float dxPart = xNorm - PartCenterNormX;
                float partDist = math.abs(dxPart);
                float sweepSign = dxPart >= 0.0f ? 1.0f : -1.0f;
                float edgeFrac = math.abs(xNorm) / 0.70f;
                float partOpen = 1.0f - math.smoothstep(0.0f, 0.18f, partDist);

                // 開始点: 頭頂寄り生え際から頭皮ベース髪の内側へ滑らかに潜り込ませて段差を完全解消
                float startY = math.lerp(0.95f, 0.80f, edgeFrac * edgeFrac);
                startY = math.clamp(startY, 0.78f, 0.96f);
                float startZ = math.clamp(math.sqrt(math.max(0.06f, 1.0f - xNorm * xNorm * 0.68f - startY * startY * 0.54f)) * 0.70f, 0.28f, 0.60f);

                // 終端: 柔らかな 6:4 非対称の流し前髪（眉上〜眉ラインへ優雅に下ろし、外側はサイドロックへ滑らかに繋ぐ）
                float waveLen = math.sin(i * 1.37f) * 0.008f;
                float sweepAmount = math.lerp(0.075f, 0.160f, math.smoothstep(0.0f, 0.58f, partDist));
                float endX = math.clamp(xNorm + sweepSign * sweepAmount, -0.78f, 0.78f);
                float drapeY = math.lerp(-0.275f, -0.430f, edgeFrac * edgeFrac);
                float endY = math.lerp(drapeY, -0.175f, partOpen * 0.58f) + waveLen;
                // 外眉〜こめかみ端（edgeFrac > 0.64）を滑らかに下ろしてサイドロックへの段差を解消
                endY -= math.smoothstep(0.64f, 1.0f, edgeFrac) * 0.055f;
                endY = math.clamp(endY, -0.485f, -0.14f);
                float endZ = math.clamp(math.sqrt(math.max(0.12f, 1.0f - endX * endX * 0.62f - endY * endY * 0.48f)) * 0.96f, 0.56f, 0.96f);

                // 根元は頭皮内側へ滑らかに収めて段差を消し、中腹〜毛先でふんわり眉前から浮かせて両目・眉への干渉を防ぐ
                float startLoft = 0.0006f;
                float midLoft = math.lerp(0.0110f, 0.0155f, 1.0f - 0.40f * math.abs(xNorm));
                float endLoft = math.lerp(0.0135f, 0.0170f, 1.0f - edgeFrac * 0.55f);

                float3 startDir = math.normalize(new float3(xNorm * 0.90f, startY, startZ));
                float3 endDir = math.normalize(new float3(endX, endY, endZ));
                float3 midDir = math.normalize(math.lerp(startDir, endDir, 0.48f) + new float3(sweepSign * 0.055f, 0.06f, 0.14f));

                float rootRadius = math.lerp(0.0245f, 0.0210f, edgeFrac) * (1.0f + 0.04f * math.cos(i * 1.91f));
                float tipRadius = 0.0056f;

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

            // 2. Side-Framing Locks / 触角（左右各4束 = 計8束: 単位球正規化による耳位置切断を廃止し、頬〜顎ラインへ流麗にフレーム）
            int sideCount = math.min(SideLockCurveCount, curveCount - written);
            for (int i = 0; i < sideCount; i++)
            {
                bool isRight = (i % 2) == 1;
                int pairIdx = i / 2; // 0:こめかみ〜頬ブリッジ, 1:頬ライン, 2:顎ライン触角, 3:耳前生え際カバー
                float sideSign = isRight ? 1.0f : -1.0f;

                float startXAbs;
                float startYRel;
                float startZRel;
                float midXAbs;
                float midYRel;
                float midZRel;
                float endXAbs;
                float endYRel;
                float endZRel;
                float midLoft;
                float endLoft;
                float inwardCurlX;
                float forwardCurlZ;

                switch (pairIdx)
                {
                    case 0:
                        startXAbs = 0.66f; startYRel = 0.66f; startZRel = 0.56f;
                        midXAbs = 0.80f;   midYRel = 0.06f;   midZRel = 0.58f;
                        endXAbs = 0.78f;   endYRel = -0.52f;  endZRel = 0.56f;
                        midLoft = 0.0185f; endLoft = 0.0170f;
                        inwardCurlX = -0.0040f; forwardCurlZ = 0.0065f;
                        break;
                    case 1:
                        startXAbs = 0.76f; startYRel = 0.59f; startZRel = 0.48f;
                        midXAbs = 0.90f;   midYRel = -0.06f;  midZRel = 0.52f;
                        endXAbs = 0.84f;   endYRel = -0.82f;  endZRel = 0.46f;
                        midLoft = 0.0205f; endLoft = 0.0185f;
                        inwardCurlX = -0.0055f; forwardCurlZ = 0.0080f;
                        break;
                    case 2:
                        // 顎ラインまで滑らかに届く主役サイド触角（頬から離して内側・前方へ軽くカール）
                        startXAbs = 0.84f; startYRel = 0.52f; startZRel = 0.41f;
                        midXAbs = 0.94f;   midYRel = -0.22f;  midZRel = 0.46f;
                        endXAbs = 0.76f;   endYRel = -1.08f;  endZRel = 0.44f;
                        midLoft = 0.0235f; endLoft = 0.0220f;
                        inwardCurlX = -0.0090f; forwardCurlZ = 0.0110f;
                        break;
                    default:
                        // 耳前・側頭部カバー（頭皮の塗りエッジを隙間なく覆う）
                        startXAbs = 0.92f; startYRel = 0.46f; startZRel = 0.30f;
                        midXAbs = 1.01f;   midYRel = -0.10f;  midZRel = 0.30f;
                        endXAbs = 0.94f;   endYRel = -0.72f;  endZRel = 0.25f;
                        midLoft = 0.0190f; endLoft = 0.0175f;
                        inwardCurlX = -0.0035f; forwardCurlZ = 0.0050f;
                        break;
                }

                float pairT = pairIdx / 3.0f;

                // 根元のみ頭楕円球表面へ吸着させ、中腹・終端は頭ボーンローカル比の座標として直接配置（顎下まで伸ばせる）
                float3 startPos = headCenterLocal + math.normalize(new float3(sideSign * startXAbs, startYRel, startZRel)) * radii;
                float3 midSurface = headCenterLocal + new float3(sideSign * midXAbs, midYRel, midZRel) * radii;
                float3 endSurface = headCenterLocal + new float3(sideSign * endXAbs, endYRel, endZRel) * radii;

                float3 startOut = math.normalizesafe((startPos - headCenterLocal) / (radii * radii), new float3(sideSign, 0.5f, 0.5f));
                float3 midOut = math.normalizesafe(new float3(sideSign * midXAbs, 0.05f, midZRel * 0.75f), new float3(sideSign, 0.0f, 0.4f));
                float3 endOut = math.normalizesafe(new float3(sideSign * endXAbs, -0.05f, endZRel * 0.65f), new float3(sideSign, 0.0f, 0.4f));

                float3 p0 = startPos + startOut * 0.0022f;
                float3 p1 = midSurface + midOut * midLoft;
                float3 p2 = endSurface + endOut * endLoft + new float3(sideSign * inwardCurlX, 0.0f, forwardCurlZ);

                float rootRadius = math.lerp(0.0165f, 0.0185f, pairT);
                float tipRadius = 0.0024f;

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

                // 根元〜中腹〜眉付近まで豊かな帯幅を保ち、先端のみ優しく先細りさせる
                float radius = math.lerp(rootRadius, tipRadius, math.smoothstep(0.62f, 1.0f, u));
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

                float radius = math.lerp(rootRadius, tipRadius, math.smoothstep(0.35f, 1.0f, u));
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
