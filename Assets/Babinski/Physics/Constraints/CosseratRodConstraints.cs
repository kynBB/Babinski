using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// 厳格距離射影（<see cref="CosseratRodConstraints.ProjectDistanceStrictRootToTip"/>）の実測最終結果（Zero-GC / Burst 互換）。
    /// </summary>
    public struct StrictDistanceProjectionResult
    {
        public bool AnyMoved;
        public float MaxSegmentRelError;
        public float TotalLengthRelError;
        public float MaxResidualSdfPenetration;
        public bool LengthSatisfied;
        public bool SdfSatisfied;

        public bool IsFullySatisfied => LengthSatisfied && SdfSatisfied;
    }

    /// <summary>
    /// XPBD + Cosserat Rod の基本弾性制約群（UnityEngine 非依存・Zero-GC・Burst 互換）。
    /// - Stretch-Shear: 必ず Root-to-Tip 一方向 Gauss-Seidel、コンプライアンス 0
    /// - Axial Stretch Tridiagonal: 1D 鎖の軸方向距離制約を倍精度 O(N) Thomas 直接法（スクラッチ不足・特異・オーバーフロー時 GS フォールバック付き）で一括収束
    /// - Bend-Twist / Root Orientation (GS): 離散ダルブーベクトル＋指数剛性勾配＋XPBD 制約内粘性減衰（Kelvin-Voigt）。
    ///   <see cref="ProjectBendTwistRootToTip"/> および Clamped Cantilever 固定端姿勢拘束 <see cref="ProjectRootOrientation"/> を個別に射影（ブロック直接法フォールバック兼用）
    /// - Bend-Twist + Root Orientation (3x3 Block Thomas): <see cref="SolveBendTwistAndRootTridiagonal"/> により
    ///   根元固定端姿勢拘束（スロット 0、+Infinity 時は単位行へ分離）と全 Bend-Twist 関節（スロット 1..N-1）を完全 3x3 ブロック対称 SPD 三重対角直接法で一括結合収束
    /// - Strict Distance Polish: 大せん断・急旋回・衝突押し出し後に全セグメント長を厳密に自然長 l へ収束（SDF 非貫通ガード付き）
    /// </summary>
    public static class CosseratRodConstraints
    {
        private const float DenomEpsilon = 1.0e-20f;
        private const double DoublePivotAbsFloor = 1.0e-24;
        private const double DoublePivotRelFloor = 1.0e-12;
        private const double BlockDetAbsFloor = 1.0e-36;
        private const double BlockDetRelFloor = 1.0e-18;
        private const double MinSafeDt = 1.0e-6;
        private const float DistanceDegenerateSq = 1.0e-12f;
        private const float StrictDistanceToleranceRatio = 1.0e-6f;
        private const float StrictFabrikConvergeRelTolerance = 2.0e-5f;
        private const float StrictFinalLengthVerifyRelTolerance = 1.0e-4f;
        private const float StrictFinalSdfVerifyToleranceMeters = 1.0e-4f;
        private const float ParallelNormalToleranceSq = 1.0e-8f;
        private const int MaxSdfGuardIterations = 4;
        private const int MaxFallbackLiftIterations = 4;
        private const int MaxFixedSubchainFabrikIterations = 32;
        private const int MaxRigidLiftReconcilePasses = 4;

        /// <summary>
        /// Stretch-Shear 制約を Root-to-Tip 一方向 Gauss-Seidel（コンプライアンス 0）で射影する。
        /// 軸方向（伸縮）と横断方向（せん断）を厳密分離し、伸縮方向の人工的緩和を防ぐ。
        /// </summary>
        public static void ProjectStretchShearRootToTip(PonytailState state, int rodIndex)
        {
            float segmentLength = state.SegmentLength;
            float lSq = segmentLength * segmentLength;

            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                int segIdx = state.GetSegmentIndex(rodIndex, j);

                float wA = state.InvMasses[nodeA];
                float wB = state.InvMasses[nodeB];
                float wQ = state.InvInertias[segIdx];

                float wPosSum = wA + wB;
                float wShearSum = wPosSum + wQ * lSq;
                if (wShearSum <= DenomEpsilon)
                {
                    continue;
                }

                float3 xA = state.Positions[nodeA];
                float3 xB = state.Positions[nodeB];
                quaternion q = state.Orientations[segIdx];
                float3 d3 = CosseratMath.Director3(q);

                // C = (xB - xA) - l * d3  [m]
                float3 c = (xB - xA) - segmentLength * d3;
                float cParallelScalar = math.dot(c, d3);
                float3 cParallel = d3 * cParallelScalar;
                float3 cPerp = c - cParallel;

                // 軸方向は並進のみ（K_parallel = wA + wB）、横断方向は並進＋回転（K_perp = wA + wB + wQ * l^2）
                float3 dLambdaParallel = wPosSum > DenomEpsilon ? -cParallel / wPosSum : float3.zero;
                float3 dLambdaPerp = -cPerp / wShearSum;
                float3 dLambda = dLambdaParallel + dLambdaPerp;

                state.LambdaStretchShear[segIdx] += dLambda;

                if (wA > 0.0f)
                {
                    state.Positions[nodeA] = xA - wA * dLambda;
                }

                if (wB > 0.0f)
                {
                    state.Positions[nodeB] = xB + wB * dLambda;
                }

                if (wQ > 0.0f)
                {
                    // dTheta = wQ * l * (dLambda x d3)  （軸方向成分は外積で厳密にゼロ）
                    float3 dTheta = (wQ * segmentLength) * math.cross(dLambda, d3);
                    state.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(q, dTheta);
                }
            }
        }

        /// <summary>
        /// 1D ロッド全セグメントの軸方向距離制約 C_j = |x_{j+1} - x_j| - l = 0 を
        /// 倍精度対称三重対角直接法（O(N) Thomas 法、Zero-GC）で一括収束させ、運動量保存で位置を更新する。
        /// 質量比の大きい有効系（例: w0=0, w1=1e8, w2=1）を誤って特異棄却・桁落ちさせないよう、
        /// 倍精度＋行列スケール床およびノード単位の double3 ネット力積合算を使用し、
        /// スクラッチ未確保／長不足・特異ピボット・float3 キャストオーバーフロー時は状態を一切部分更新せず
        /// Root-to-Tip 倍精度 Gauss-Seidel 軸距離射影へフォールバックする。
        /// </summary>
        public static void SolveAxialStretchTridiagonal(PonytailState state, int rodIndex)
        {
            int segCount = state.SegmentsPerRod;
            float segmentLength = state.SegmentLength;
            if (segCount <= 0 || segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                return;
            }

            bool hasValidStretchScratch =
                state.StretchScratchDirs.IsCreated && state.StretchScratchDirs.Length >= segCount &&
                state.StretchScratchDiag.IsCreated && state.StretchScratchDiag.Length >= segCount &&
                state.StretchScratchUpper.IsCreated && state.StretchScratchUpper.Length >= segCount &&
                state.StretchScratchRhs.IsCreated && state.StretchScratchRhs.Length >= segCount;

            if (!hasValidStretchScratch)
            {
                ProjectAxialStretchGaussSeidelFallback(state, rodIndex);
                return;
            }

            // Pass 1: 対称三重対角系 (-w_j (u_{j-1}·u_j)) dλ_{j-1} + (w_j + w_{j+1}) dλ_j - w_{j+1} (u_j·u_{j+1}) dλ_{j+1} = -(L_j - l) を構築
            double maxActiveDiag = 0.0;
            for (int j = 0; j < segCount; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = state.InvMasses[nodeA];
                double wB = state.InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum))
                {
                    ProjectAxialStretchGaussSeidelFallback(state, rodIndex);
                    return;
                }

                double3 deltaD = (double3)state.Positions[nodeB] - (double3)state.Positions[nodeA];
                if (!math.all(math.isfinite(deltaD)))
                {
                    ProjectAxialStretchGaussSeidelFallback(state, rodIndex);
                    return;
                }

                double distSq = math.lengthsq(deltaD);
                double dist;
                float3 dir;
                if (distSq > DistanceDegenerateSq && math.isfinite(distSq))
                {
                    dist = math.sqrt(distSq);
                    dir = (float3)(deltaD / dist);
                }
                else if (!math.isfinite(distSq))
                {
                    // 極大距離による lengthsq オーバーフロー時は退化扱いせず最大成分スケーリングで実方向を保持する
                    double maxComp = math.max(math.abs(deltaD.x), math.max(math.abs(deltaD.y), math.abs(deltaD.z)));
                    double3 scaled = deltaD / maxComp;
                    double scaledLen = math.length(scaled);
                    dist = maxComp * scaledLen;
                    dir = (float3)(scaled / scaledLen);
                }
                else
                {
                    dist = 0.0;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    dir = math.normalizesafe(CosseratMath.Director3(state.Orientations[segIdx]), new float3(0.0f, 0.0f, 1.0f));
                }

                if (!math.isfinite(dist) || !math.all(math.isfinite(dir)))
                {
                    ProjectAxialStretchGaussSeidelFallback(state, rodIndex);
                    return;
                }

                state.StretchScratchDirs[j] = dir;
                if (wSum <= DenomEpsilon)
                {
                    // 両端固定セグメント（wA == 0 && wB == 0）は独立単位行として分離
                    state.StretchScratchDiag[j] = 1.0;
                    state.StretchScratchRhs[j] = 0.0;
                }
                else
                {
                    state.StretchScratchDiag[j] = wSum;
                    state.StretchScratchRhs[j] = -(dist - segmentLength);
                    if (wSum > maxActiveDiag)
                    {
                        maxActiveDiag = wSum;
                    }
                }
            }

            if (maxActiveDiag <= DenomEpsilon)
            {
                return;
            }

            for (int j = 0; j < segCount - 1; j++)
            {
                int sharedNode = state.GetNodeIndex(rodIndex, j + 1);
                double wShared = state.InvMasses[sharedNode];
                state.StretchScratchUpper[j] = wShared > DenomEpsilon
                    ? -wShared * (double)math.dot(state.StretchScratchDirs[j], state.StretchScratchDirs[j + 1])
                    : 0.0;
            }

            state.StretchScratchUpper[segCount - 1] = 0.0;

            // Pass 2: 倍精度 Thomas 前進消去（行列全体スケール基準のピボット床を使用し、高質量比の有効ピボットを保持）
            double pivotFloor = math.max(DoublePivotAbsFloor, maxActiveDiag * DoublePivotRelFloor);
            double prevRawUpper = 0.0;
            bool solverValid = true;

            for (int j = 0; j < segCount; j++)
            {
                double rawDiag = state.StretchScratchDiag[j];
                double rawUpper = state.StretchScratchUpper[j];
                double rhs = state.StretchScratchRhs[j];

                double denom = rawDiag;
                if (j > 0)
                {
                    denom -= prevRawUpper * state.StretchScratchUpper[j - 1];
                    rhs -= prevRawUpper * state.StretchScratchRhs[j - 1];
                }

                if (!math.isfinite(denom) || denom <= pivotFloor)
                {
                    solverValid = false;
                    break;
                }

                double invDenom = 1.0 / denom;
                state.StretchScratchUpper[j] = rawUpper * invDenom;
                state.StretchScratchRhs[j] = rhs * invDenom;
                prevRawUpper = rawUpper;
            }

            // Pass 3: 後退代入＋全解有限検証
            if (solverValid)
            {
                for (int j = segCount - 2; j >= 0; j--)
                {
                    double val = state.StretchScratchRhs[j] - state.StretchScratchUpper[j] * state.StretchScratchRhs[j + 1];
                    if (!math.isfinite(val))
                    {
                        solverValid = false;
                        break;
                    }

                    state.StretchScratchRhs[j] = val;
                }

                if (solverValid && !math.isfinite(state.StretchScratchRhs[segCount - 1]))
                {
                    solverValid = false;
                }
            }

            // Pass 4a: 状態コミット前に全 dLambda(float)・累積後 LambdaStretchShear(float3)・全ノード変位(float3)・更新後座標(float3)の有限性を一括検証
            // 高質量比（例: w1=1e8, w2=1）で隣接セグメントの力積がほぼ相殺する際の float32 桁落ち（catastrophic cancellation）を防ぐため、
            // 必ず double3 で (u_{i-1}*dλ_{i-1} - u_i*dλ_i) を合算してから w_i を乗じ、float3 キャスト後まで有限性を検査する。
            if (solverValid)
            {
                for (int j = 0; j < segCount; j++)
                {
                    float dLambdaCheck = (float)state.StretchScratchRhs[j];
                    if (!math.isfinite(dLambdaCheck))
                    {
                        solverValid = false;
                        break;
                    }

                    if (dLambdaCheck != 0.0f)
                    {
                        int segIdx = state.GetSegmentIndex(rodIndex, j);
                        float3 deltaLambdaVec = state.StretchScratchDirs[j] * dLambdaCheck;
                        float3 nextLambda = state.LambdaStretchShear[segIdx] + deltaLambdaVec;
                        if (!math.all(math.isfinite(deltaLambdaVec)) || !math.all(math.isfinite(nextLambda)))
                        {
                            solverValid = false;
                            break;
                        }
                    }
                }
            }

            if (solverValid)
            {
                for (int i = 0; i <= segCount; i++)
                {
                    int nodeIdx = state.GetNodeIndex(rodIndex, i);
                    double w = state.InvMasses[nodeIdx];
                    if (w <= 0.0)
                    {
                        continue;
                    }

                    double3 netImpulse = double3.zero;
                    if (i > 0)
                    {
                        netImpulse += (double3)state.StretchScratchDirs[i - 1] * state.StretchScratchRhs[i - 1];
                    }

                    if (i < segCount)
                    {
                        netImpulse -= (double3)state.StretchScratchDirs[i] * state.StretchScratchRhs[i];
                    }

                    double3 deltaPos = w * netImpulse;
                    float3 deltaPosF = (float3)deltaPos;
                    float3 nextPos = state.Positions[nodeIdx] + deltaPosF;
                    if (!math.all(math.isfinite(deltaPos)) ||
                        !math.all(math.isfinite(deltaPosF)) ||
                        !math.all(math.isfinite(nextPos)))
                    {
                        solverValid = false;
                        break;
                    }
                }
            }

            if (!solverValid)
            {
                ProjectAxialStretchGaussSeidelFallback(state, rodIndex);
                return;
            }

            // Pass 4b: 全検証通過後にのみ LambdaStretchShear とノード位置を原子的にコミット
            for (int j = 0; j < segCount; j++)
            {
                float dLambda = (float)state.StretchScratchRhs[j];
                if (dLambda != 0.0f)
                {
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 deltaLambdaVec = state.StretchScratchDirs[j] * dLambda;
                    state.LambdaStretchShear[segIdx] = state.LambdaStretchShear[segIdx] + deltaLambdaVec;
                }
            }

            for (int i = 0; i <= segCount; i++)
            {
                int nodeIdx = state.GetNodeIndex(rodIndex, i);
                double w = state.InvMasses[nodeIdx];
                if (w <= 0.0)
                {
                    continue;
                }

                double3 netImpulse = double3.zero;
                if (i > 0)
                {
                    netImpulse += (double3)state.StretchScratchDirs[i - 1] * state.StretchScratchRhs[i - 1];
                }

                if (i < segCount)
                {
                    netImpulse -= (double3)state.StretchScratchDirs[i] * state.StretchScratchRhs[i];
                }

                float3 deltaPosF = (float3)(w * netImpulse);
                if (deltaPosF.x != 0.0f || deltaPosF.y != 0.0f || deltaPosF.z != 0.0f)
                {
                    state.Positions[nodeIdx] += deltaPosF;
                }
            }
        }

        private static void ProjectAxialStretchGaussSeidelFallback(PonytailState state, int rodIndex)
        {
            float segmentLength = state.SegmentLength;
            if (state.SegmentsPerRod <= 0 || segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                return;
            }

            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = state.InvMasses[nodeA];
                double wB = state.InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum) || wSum <= DenomEpsilon)
                {
                    continue;
                }

                double3 deltaD = (double3)state.Positions[nodeB] - (double3)state.Positions[nodeA];
                if (!math.all(math.isfinite(deltaD)))
                {
                    continue;
                }

                double distSq = math.lengthsq(deltaD);
                double dist;
                double3 dirD;
                if (distSq > DistanceDegenerateSq && math.isfinite(distSq))
                {
                    dist = math.sqrt(distSq);
                    dirD = deltaD / dist;
                }
                else if (!math.isfinite(distSq))
                {
                    double maxComp = math.max(math.abs(deltaD.x), math.max(math.abs(deltaD.y), math.abs(deltaD.z)));
                    double3 scaled = deltaD / maxComp;
                    double scaledLen = math.length(scaled);
                    dist = maxComp * scaledLen;
                    dirD = scaled / scaledLen;
                }
                else
                {
                    dist = 0.0;
                    int segIdxFallback = state.GetSegmentIndex(rodIndex, j);
                    dirD = (double3)math.normalizesafe(CosseratMath.Director3(state.Orientations[segIdxFallback]), new float3(0.0f, 0.0f, 1.0f));
                }

                if (!math.isfinite(dist) || !math.all(math.isfinite(dirD)))
                {
                    continue;
                }

                double err = dist - segmentLength;
                if (err == 0.0)
                {
                    continue;
                }

                // 倍精度の質量配分比 (wA/wSum, wB/wSum) を用いて大きな逆質量での float オーバーフローを防止する
                double shareA = wA / wSum;
                double shareB = wB / wSum;
                float3 corrA = wA > 0.0 ? (float3)((err * shareA) * dirD) : float3.zero;
                float3 corrB = wB > 0.0 ? (float3)(-(err * shareB) * dirD) : float3.zero;
                float3 nextA = state.Positions[nodeA] + corrA;
                float3 nextB = state.Positions[nodeB] + corrB;

                if (!math.all(math.isfinite(corrA)) ||
                    !math.all(math.isfinite(corrB)) ||
                    !math.all(math.isfinite(nextA)) ||
                    !math.all(math.isfinite(nextB)))
                {
                    continue;
                }

                float3 dLambdaVecF = (float3)((-err / wSum) * dirD);
                if (math.all(math.isfinite(dLambdaVecF)))
                {
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 nextLambda = state.LambdaStretchShear[segIdx] + dLambdaVecF;
                    if (math.all(math.isfinite(nextLambda)))
                    {
                        state.LambdaStretchShear[segIdx] = nextLambda;
                    }
                }

                if (wA > 0.0)
                {
                    state.Positions[nodeA] = nextA;
                }

                if (wB > 0.0)
                {
                    state.Positions[nodeB] = nextB;
                }
            }
        }

        /// <summary>
        /// 根元固定端（スロット 0）および全 Bend-Twist 関節（スロット 1..N-1）を
        /// 倍精度・完全 3x3 ブロック対称 SPD 三重対角直接法（O(N) Block Thomas 法、Zero-GC）で一括収束させる。
        /// - スロット 0 契約: <paramref name="rootCompliance"/> が有限（<c>rootActive == true</c>）なら、スロット 0 は
        ///   根元姿勢制約として共有セグメント seg0 を介しスロット 1 と対称結合（<c>L[1] = transpose(U[0])</c>）される。
        ///   <see cref="float.PositiveInfinity"/>（自由ヒンジ）ならスロット 0 は単位行列へ分離され結合項はゼロとなる。
        /// - 完全 3x3 結合: 隣接参照フレーム間の全 3x3 回転行列 <c>R_rel = R_{k-1}^T R_k</c> を用い、曲げ軸間・曲げ-ねじれ結合を正確に保持する。
        /// - 対称性・原子性: 同一の減衰比 <c>gamma</c> を用いて対称 SPD ブロック系を構成し、スクラッチ未確保・不足や
        ///   ブロック反転・回転更新量に非有限／特異が生じた場合はラグランジュ乗数・姿勢を一切部分更新せず既存の GS 制約射影へ安全フォールバックする。
        /// - NaN / -Infinity コンプライアンスの検証は <paramref name="dt"/> やスクラッチ検査より前に必ず実行する。
        /// </summary>
        public static void SolveBendTwistAndRootTridiagonal(
            PonytailState state,
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float rootCompliance,
            float dampingBeta,
            float dt)
        {
            // 1. コンプライアンス契約検証を最優先で実行（dt <= 0 やスクラッチ未確保でも NaN / -Infinity を無言スキップしない）
            if (math.isnan(rootCompliance) || float.IsNegativeInfinity(rootCompliance))
            {
                throw new ArgumentException("Root orientation compliance must not be NaN or NegativeInfinity.", nameof(rootCompliance));
            }

            int segCount = state.SegmentsPerRod;
            int jointCount = segCount - 1;
            for (int j = 0; j < jointCount; j++)
            {
                int segA = state.GetSegmentIndex(rodIndex, j);
                float alphaBend = state.BendCompliances[segA];
                float alphaTwist = state.TwistCompliances[segA];
                if (math.isnan(alphaBend) || float.IsNegativeInfinity(alphaBend))
                {
                    throw new ArgumentException("Bend compliance must not be NaN or NegativeInfinity.", nameof(state));
                }

                if (math.isnan(alphaTwist) || float.IsNegativeInfinity(alphaTwist))
                {
                    throw new ArgumentException("Twist compliance must not be NaN or NegativeInfinity.", nameof(state));
                }
            }

            if (segCount <= 0 || dt <= 0.0f || !math.isfinite(dt))
            {
                return;
            }

            // 2. dt・dampingBeta の有限安全クランプ（極小 dt での invDtSq = Inf や NaN dampingBeta による Inf*0=NaN を防止）
            double safeDt = math.max((double)dt, MinSafeDt);
            double invDt = 1.0 / safeDt;
            double invDtSq = invDt * invDt;
            double safeBeta = math.isfinite(dampingBeta) ? math.max(0.0, (double)dampingBeta) : 0.0;
            double gamma = safeBeta * invDt;
            double onePlusGamma = 1.0 + gamma;

            quaternion qTie = math.normalizesafe(targetRotation, quaternion.identity);
            quaternion qPrevTie = math.normalizesafe(prevTargetRotation, quaternion.identity);

            bool hasValidBendScratch =
                state.BendScratchLower.IsCreated && state.BendScratchLower.Length >= segCount &&
                state.BendScratchDiag.IsCreated && state.BendScratchDiag.Length >= segCount &&
                state.BendScratchUpper.IsCreated && state.BendScratchUpper.Length >= segCount &&
                state.BendScratchRhs.IsCreated && state.BendScratchRhs.Length >= segCount &&
                state.BendScratchRefRotations.IsCreated && state.BendScratchRefRotations.Length >= segCount &&
                state.BendScratchDeltaThetas.IsCreated && state.BendScratchDeltaThetas.Length >= segCount;

            if (!hasValidBendScratch)
            {
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(state, rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat, dt);
                ProjectBendTwistRootToTip(state, rodIndex, dt, safeBetaFloat);
                return;
            }

            // Pass 1: 全スロット（0: RootOrientation, 1..N-1: Bend-Twist）の対角 3x3 ブロック・RHS・参照回転を構築
            int seg0 = state.GetSegmentIndex(rodIndex, 0);
            double wQ0 = state.InvInertias[seg0];
            bool rootActive = !float.IsPositiveInfinity(rootCompliance) && wQ0 > DenomEpsilon;

            state.BendScratchRefRotations[0] = qTie;
            state.BendScratchLower[0] = double3x3.zero;
            state.BendScratchUpper[0] = double3x3.zero;

            if (rootActive)
            {
                double safeRootComp = math.max(0.0, (double)rootCompliance);
                double alphaTildeRoot = safeRootComp * invDtSq;
                double denomRoot = onePlusGamma * wQ0 + alphaTildeRoot;
                if (math.isfinite(denomRoot) && denomRoot > DenomEpsilon)
                {
                    quaternion q0 = math.normalizesafe(state.Orientations[seg0], quaternion.identity);
                    quaternion prevQ0 = math.normalizesafe(state.PrevOrientations[seg0], quaternion.identity);
                    float3 c0 = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
                    float3 c0Prev = gamma > 0.0
                        ? CosseratMath.ComputeDarbouxError(qPrevTie, prevQ0, 0.0f, float3.zero)
                        : c0;
                    float3 lambda0 = state.LambdaRootOrientation[rodIndex];

                    state.BendScratchDiag[0] = MakeDiagDouble3x3(denomRoot, denomRoot, denomRoot);
                    state.BendScratchRhs[0] = new double3(
                        -(c0.x + alphaTildeRoot * lambda0.x + gamma * (c0.x - c0Prev.x)),
                        -(c0.y + alphaTildeRoot * lambda0.y + gamma * (c0.y - c0Prev.y)),
                        -(c0.z + alphaTildeRoot * lambda0.z + gamma * (c0.z - c0Prev.z)));
                }
                else
                {
                    rootActive = false;
                    state.BendScratchDiag[0] = double3x3.identity;
                    state.BendScratchRhs[0] = double3.zero;
                }
            }
            else
            {
                state.BendScratchDiag[0] = double3x3.identity;
                state.BendScratchRhs[0] = double3.zero;
            }

            float segmentLength = state.SegmentLength;
            for (int j = 0; j < jointCount; j++)
            {
                int slot = j + 1;
                int segA = state.GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                quaternion qA = math.normalizesafe(state.Orientations[segA], quaternion.identity);
                quaternion qB = math.normalizesafe(state.Orientations[segB], quaternion.identity);
                state.BendScratchRefRotations[slot] = qA;
                state.BendScratchLower[slot] = double3x3.zero;
                state.BendScratchUpper[slot] = double3x3.zero;

                float alphaBend = state.BendCompliances[segA];
                float alphaTwist = state.TwistCompliances[segA];
                bool hasBend = !float.IsPositiveInfinity(alphaBend);
                bool hasTwist = !float.IsPositiveInfinity(alphaTwist);
                double wA = state.InvInertias[segA];
                double wB = state.InvInertias[segB];
                double wSum = wA + wB;

                if ((!hasBend && !hasTwist) || wSum <= DenomEpsilon)
                {
                    state.BendScratchDiag[slot] = double3x3.identity;
                    state.BendScratchRhs[slot] = double3.zero;
                    continue;
                }

                float3 restDarboux = state.RestDarboux[segA];
                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, segmentLength, restDarboux);
                float3 cPrev;
                if (gamma > 0.0)
                {
                    quaternion prevA = math.normalizesafe(state.PrevOrientations[segA], quaternion.identity);
                    quaternion prevB = math.normalizesafe(state.PrevOrientations[segB], quaternion.identity);
                    cPrev = CosseratMath.ComputeDarbouxError(prevA, prevB, segmentLength, restDarboux);
                }
                else
                {
                    cPrev = c;
                }

                float3 lambda = state.LambdaBendTwist[segA];
                double effectiveW = onePlusGamma * wSum;

                double dX = 1.0;
                double dY = 1.0;
                double dZ = 1.0;
                double rX = 0.0;
                double rY = 0.0;
                double rZ = 0.0;

                if (hasBend)
                {
                    double alphaTildeBend = math.max(0.0, (double)alphaBend) * invDtSq;
                    double denomBend = effectiveW + alphaTildeBend;
                    if (math.isfinite(denomBend) && denomBend > DenomEpsilon)
                    {
                        dX = denomBend;
                        dY = denomBend;
                        rX = -(c.x + alphaTildeBend * lambda.x + gamma * (c.x - cPrev.x));
                        rY = -(c.y + alphaTildeBend * lambda.y + gamma * (c.y - cPrev.y));
                    }
                }

                if (hasTwist)
                {
                    double alphaTildeTwist = math.max(0.0, (double)alphaTwist) * invDtSq;
                    double denomTwist = effectiveW + alphaTildeTwist;
                    if (math.isfinite(denomTwist) && denomTwist > DenomEpsilon)
                    {
                        dZ = denomTwist;
                        rZ = -(c.z + alphaTildeTwist * lambda.z + gamma * (c.z - cPrev.z));
                    }
                }

                state.BendScratchDiag[slot] = MakeDiagDouble3x3(dX, dY, dZ);
                state.BendScratchRhs[slot] = new double3(rX, rY, rZ);
            }

            // Pass 2: 隣接スロット間の共有セグメント（slot k-1 と slot k は segment k-1 を共有）に対する完全 3x3 対称結合を構築
            for (int k = 1; k < segCount; k++)
            {
                int sharedSegIdx = state.GetSegmentIndex(rodIndex, k - 1);
                double wShared = state.InvInertias[sharedSegIdx];
                if (wShared <= DenomEpsilon)
                {
                    continue;
                }

                bool prevBendActive;
                bool prevTwistActive;
                if (k == 1)
                {
                    prevBendActive = rootActive;
                    prevTwistActive = rootActive;
                }
                else
                {
                    int prevSegA = state.GetSegmentIndex(rodIndex, k - 2);
                    bool prevWSumOk = (state.InvInertias[prevSegA] + wShared) > DenomEpsilon;
                    prevBendActive = prevWSumOk && !float.IsPositiveInfinity(state.BendCompliances[prevSegA]);
                    prevTwistActive = prevWSumOk && !float.IsPositiveInfinity(state.TwistCompliances[prevSegA]);
                }

                bool currWSumOk = (wShared + state.InvInertias[sharedSegIdx + 1]) > DenomEpsilon;
                bool currBendActive = currWSumOk && !float.IsPositiveInfinity(state.BendCompliances[sharedSegIdx]);
                bool currTwistActive = currWSumOk && !float.IsPositiveInfinity(state.TwistCompliances[sharedSegIdx]);

                if ((!prevBendActive && !prevTwistActive) || (!currBendActive && !currTwistActive))
                {
                    continue;
                }

                // R_rel = R_{k-1}^T * R_k（完全 3x3 回転行列）に対し、無効軸の行・列をマスクして対称性 L[k] = transpose(U[k-1]) を厳密維持
                quaternion qRel = math.mul(
                    math.conjugate(state.BendScratchRefRotations[k - 1]),
                    state.BendScratchRefRotations[k]);
                double3x3 rRel = QuaternionToDouble3x3(qRel);
                double scale = -onePlusGamma * wShared;

                double3 prevMask = new double3(prevBendActive ? 1.0 : 0.0, prevBendActive ? 1.0 : 0.0, prevTwistActive ? 1.0 : 0.0);
                double3 currMask = new double3(currBendActive ? 1.0 : 0.0, currBendActive ? 1.0 : 0.0, currTwistActive ? 1.0 : 0.0);

                // U[k-1]_{ij} = scale * prevMask[i] * R_rel_{ij} * currMask[j]
                double3 col0 = (rRel.c0 * prevMask) * (scale * currMask.x);
                double3 col1 = (rRel.c1 * prevMask) * (scale * currMask.y);
                double3 col2 = (rRel.c2 * prevMask) * (scale * currMask.z);
                double3x3 uBlock = new double3x3(col0, col1, col2);

                state.BendScratchUpper[k - 1] = uBlock;
                state.BendScratchLower[k] = math.transpose(uBlock);
            }

            // Pass 3: 倍精度 3x3 ブロック Thomas 前進消去（Schur 補行列の反転失敗時は部分コミットせず GS フォールバック）
            bool solverValid = true;
            for (int k = 0; k < segCount; k++)
            {
                double3x3 schur = (k == 0)
                    ? state.BendScratchDiag[0]
                    : state.BendScratchDiag[k] - math.mul(state.BendScratchLower[k], state.BendScratchUpper[k - 1]);
                double3 rhs = (k == 0)
                    ? state.BendScratchRhs[0]
                    : state.BendScratchRhs[k] - math.mul(state.BendScratchLower[k], state.BendScratchRhs[k - 1]);

                if (!TryInvertDouble3x3(schur, out double3x3 schurInv))
                {
                    solverValid = false;
                    break;
                }

                double3 rPrime = math.mul(schurInv, rhs);
                if (!math.all(math.isfinite(rPrime)))
                {
                    solverValid = false;
                    break;
                }

                state.BendScratchRhs[k] = rPrime;
                if (k < segCount - 1)
                {
                    double3x3 uPrime = math.mul(schurInv, state.BendScratchUpper[k]);
                    if (!IsFiniteDouble3x3(uPrime))
                    {
                        solverValid = false;
                        break;
                    }

                    state.BendScratchUpper[k] = uPrime;
                }
                else
                {
                    state.BendScratchUpper[k] = double3x3.zero;
                }
            }

            // Pass 4: ブロック後退代入
            if (solverValid)
            {
                for (int k = segCount - 2; k >= 0; k--)
                {
                    double3 sol = state.BendScratchRhs[k] - math.mul(state.BendScratchUpper[k], state.BendScratchRhs[k + 1]);
                    if (!math.all(math.isfinite(sol)))
                    {
                        solverValid = false;
                        break;
                    }

                    state.BendScratchRhs[k] = sol;
                }
            }

            // Pass 5a: 全セグメントの合成回転増分 dThetaWorld を事前計算し、状態コミット前に全要素の有限性を検証する
            if (solverValid)
            {
                float3 dLambdaWorldPrev = float3.zero;
                if (rootActive)
                {
                    float3 dLambda0 = (float3)state.BendScratchRhs[0];
                    if (!math.all(math.isfinite(dLambda0)))
                    {
                        solverValid = false;
                    }
                    else
                    {
                        dLambdaWorldPrev = math.mul(state.BendScratchRefRotations[0], dLambda0);
                    }
                }

                for (int j = 0; j < segCount && solverValid; j++)
                {
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 dLambdaWorldNext = float3.zero;

                    if (j < jointCount)
                    {
                        float3 dLambdaJoint = (float3)state.BendScratchRhs[j + 1];
                        if (!math.all(math.isfinite(dLambdaJoint)))
                        {
                            solverValid = false;
                            break;
                        }

                        dLambdaWorldNext = math.mul(state.BendScratchRefRotations[j + 1], dLambdaJoint);
                    }

                    float wQ = state.InvInertias[segIdx];
                    float3 dThetaWorld = wQ > 0.0f ? wQ * (dLambdaWorldPrev - dLambdaWorldNext) : float3.zero;
                    if (!math.all(math.isfinite(dThetaWorld)))
                    {
                        solverValid = false;
                        break;
                    }

                    state.BendScratchDeltaThetas[j] = dThetaWorld;
                    dLambdaWorldPrev = dLambdaWorldNext;
                }
            }

            if (!solverValid)
            {
                // 特異・非有限発生時はラグランジュ乗数・姿勢を一切汚染せず、既存 GS 射影へ安全フォールバック
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(state, rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat, dt);
                ProjectBendTwistRootToTip(state, rodIndex, dt, safeBetaFloat);
                return;
            }

            // Pass 5b: 全検証通過後にのみラグランジュ乗数と各セグメント姿勢を原子的にコミット
            if (rootActive)
            {
                float3 dLambda0 = (float3)state.BendScratchRhs[0];
                if (math.lengthsq(dLambda0) > 0.0f)
                {
                    state.LambdaRootOrientation[rodIndex] += dLambda0;
                }
            }

            for (int j = 0; j < segCount; j++)
            {
                int segIdx = state.GetSegmentIndex(rodIndex, j);
                if (j < jointCount)
                {
                    float3 dLambdaJoint = (float3)state.BendScratchRhs[j + 1];
                    if (math.lengthsq(dLambdaJoint) > 0.0f)
                    {
                        state.LambdaBendTwist[segIdx] += dLambdaJoint;
                    }
                }

                float3 dThetaWorld = state.BendScratchDeltaThetas[j];
                if (math.lengthsq(dThetaWorld) > 0.0f)
                {
                    quaternion qCurr = math.normalizesafe(state.Orientations[segIdx], quaternion.identity);
                    state.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(qCurr, dThetaWorld);
                }
            }
        }

        private static double3x3 MakeDiagDouble3x3(double d0, double d1, double d2)
        {
            return new double3x3(
                new double3(d0, 0.0, 0.0),
                new double3(0.0, d1, 0.0),
                new double3(0.0, 0.0, d2));
        }

        private static double3x3 QuaternionToDouble3x3(quaternion qRaw)
        {
            quaternion q = math.normalizesafe(qRaw, quaternion.identity);
            double x = q.value.x;
            double y = q.value.y;
            double z = q.value.z;
            double w = q.value.w;

            double xx = x * x;
            double yy = y * y;
            double zz = z * z;
            double xy = x * y;
            double xz = x * z;
            double yz = y * z;
            double xw = x * w;
            double yw = y * w;
            double zw = z * w;

            // 列優先（double3x3(c0, c1, c2)）
            return new double3x3(
                new double3(1.0 - 2.0 * (yy + zz), 2.0 * (xy + zw), 2.0 * (xz - yw)),
                new double3(2.0 * (xy - zw), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + xw)),
                new double3(2.0 * (xz + yw), 2.0 * (yz - xw), 1.0 - 2.0 * (xx + yy)));
        }

        private static bool IsFiniteDouble3x3(in double3x3 m)
        {
            return math.all(math.isfinite(m.c0)) &&
                   math.all(math.isfinite(m.c1)) &&
                   math.all(math.isfinite(m.c2));
        }

        private static bool TryInvertDouble3x3(in double3x3 m, out double3x3 inv)
        {
            inv = double3x3.zero;
            if (!IsFiniteDouble3x3(m))
            {
                return false;
            }

            double a00 = m.c0.x, a01 = m.c1.x, a02 = m.c2.x;
            double a10 = m.c0.y, a11 = m.c1.y, a12 = m.c2.y;
            double a20 = m.c0.z, a21 = m.c1.z, a22 = m.c2.z;

            double c00 = a11 * a22 - a12 * a21;
            double c01 = a12 * a20 - a10 * a22;
            double c02 = a10 * a21 - a11 * a20;

            double det = a00 * c00 + a01 * c01 + a02 * c02;
            double diagScale = math.max(math.abs(a00), math.max(math.abs(a11), math.abs(a22)));
            double detFloor = math.max(BlockDetAbsFloor, diagScale * diagScale * diagScale * BlockDetRelFloor);

            if (!math.isfinite(det) || math.abs(det) <= detFloor)
            {
                return false;
            }

            double invDet = 1.0 / det;
            double c10 = a02 * a21 - a01 * a22;
            double c11 = a00 * a22 - a02 * a20;
            double c12 = a01 * a20 - a00 * a21;
            double c20 = a01 * a12 - a02 * a11;
            double c21 = a02 * a10 - a00 * a12;
            double c22 = a00 * a11 - a01 * a10;

            inv = new double3x3(
                new double3(c00 * invDet, c01 * invDet, c02 * invDet),
                new double3(c10 * invDet, c11 * invDet, c12 * invDet),
                new double3(c20 * invDet, c21 * invDet, c22 * invDet));
            return IsFiniteDouble3x3(inv);
        }

        /// <summary>
        /// Bend-Twist 制約を Root-to-Tip 順で射影する。
        /// 指数剛性勾配コンプライアンスと XPBD 制約内粘性減衰（gamma = beta_bt / dt）を適用する。
        /// 制約無効化は <see cref="float.PositiveInfinity"/> のみとし、NaN / -Infinity は無言スキップせず例外で顕在化させる。
        /// 有限の負コンプライアンスは符号反転発散を防ぐため 0 へ安全クランプする。
        /// </summary>
        public static void ProjectBendTwistRootToTip(
            PonytailState state,
            int rodIndex,
            float dt,
            float dampingBeta)
        {
            float segmentLength = state.SegmentLength;
            float invDt = 1.0f / dt;
            float invDtSq = invDt * invDt;
            float gamma = math.max(0.0f, dampingBeta) * invDt;

            int jointCount = state.SegmentsPerRod - 1;
            for (int j = 0; j < jointCount; j++)
            {
                int segA = state.GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                float alphaBend = state.BendCompliances[segA];
                float alphaTwist = state.TwistCompliances[segA];

                if (math.isnan(alphaBend) || float.IsNegativeInfinity(alphaBend))
                {
                    throw new ArgumentException("Bend compliance must not be NaN or NegativeInfinity.", nameof(state));
                }

                if (math.isnan(alphaTwist) || float.IsNegativeInfinity(alphaTwist))
                {
                    throw new ArgumentException("Twist compliance must not be NaN or NegativeInfinity.", nameof(state));
                }

                bool hasBend = !float.IsPositiveInfinity(alphaBend);
                bool hasTwist = !float.IsPositiveInfinity(alphaTwist);

                if (!hasBend && !hasTwist)
                {
                    continue;
                }

                float wA = state.InvInertias[segA];
                float wB = state.InvInertias[segB];
                float wSum = wA + wB;
                if (wSum <= DenomEpsilon)
                {
                    continue;
                }

                quaternion qA = state.Orientations[segA];
                quaternion qB = state.Orientations[segB];
                float3 restDarboux = state.RestDarboux[segA];

                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, segmentLength, restDarboux);
                float3 cPrev = gamma > 0.0f
                    ? CosseratMath.ComputeDarbouxError(state.PrevOrientations[segA], state.PrevOrientations[segB], segmentLength, restDarboux)
                    : c;

                float3 lambda = state.LambdaBendTwist[segA];
                float3 dLambdaLoc = float3.zero;
                float effectiveW = (1.0f + gamma) * wSum;

                if (hasBend)
                {
                    float safeAlphaBend = math.max(0.0f, alphaBend);
                    float alphaTildeBend = safeAlphaBend * invDtSq;
                    float denomBend = effectiveW + alphaTildeBend;
                    if (denomBend > DenomEpsilon)
                    {
                        dLambdaLoc.x = -(c.x + alphaTildeBend * lambda.x + gamma * (c.x - cPrev.x)) / denomBend;
                        dLambdaLoc.y = -(c.y + alphaTildeBend * lambda.y + gamma * (c.y - cPrev.y)) / denomBend;
                    }
                }

                if (hasTwist)
                {
                    float safeAlphaTwist = math.max(0.0f, alphaTwist);
                    float alphaTildeTwist = safeAlphaTwist * invDtSq;
                    float denomTwist = effectiveW + alphaTildeTwist;
                    if (denomTwist > DenomEpsilon)
                    {
                        dLambdaLoc.z = -(c.z + alphaTildeTwist * lambda.z + gamma * (c.z - cPrev.z)) / denomTwist;
                    }
                }

                if (math.lengthsq(dLambdaLoc) <= 0.0f)
                {
                    continue;
                }

                state.LambdaBendTwist[segA] = lambda + dLambdaLoc;

                float3 dLambdaWorld = math.mul(qA, dLambdaLoc);
                if (wA > 0.0f)
                {
                    state.Orientations[segA] = CosseratMath.IntegrateWorldRotation(qA, -wA * dLambdaWorld);
                }

                if (wB > 0.0f)
                {
                    state.Orientations[segB] = CosseratMath.IntegrateWorldRotation(qB, wB * dLambdaWorld);
                }
            }
        }

        /// <summary>
        /// 根元固定端（Clamped Cantilever）：曲げ剛性と独立に、第0セグメント姿勢を極小コンプライアンスで TieFrame へ拘束する。
        /// 拘束無効化は <see cref="float.PositiveInfinity"/> が明示指定された場合のみとし、
        /// NaN / -Infinity は例外を送出、有限の負値は符号反転発散を防ぐため 0 へ安全クランプする。
        /// </summary>
        public static void ProjectRootOrientation(
            PonytailState state,
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float compliance,
            float dampingBeta,
            float dt)
        {
            if (math.isnan(compliance) || float.IsNegativeInfinity(compliance))
            {
                throw new ArgumentException("Root orientation compliance must not be NaN or NegativeInfinity.", nameof(compliance));
            }

            if (float.IsPositiveInfinity(compliance))
            {
                return;
            }

            int seg0 = state.GetSegmentIndex(rodIndex, 0);
            float wQ = state.InvInertias[seg0];
            if (wQ <= DenomEpsilon)
            {
                return;
            }

            float safeCompliance = math.max(0.0f, compliance);
            float invDt = 1.0f / dt;
            float alphaTilde = safeCompliance * invDt * invDt;
            float gamma = math.max(0.0f, dampingBeta) * invDt;
            float denom = (1.0f + gamma) * wQ + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            quaternion qTie = math.normalizesafe(targetRotation);
            quaternion q0 = state.Orientations[seg0];
            float3 c = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
            float3 cPrev = gamma > 0.0f
                ? CosseratMath.ComputeDarbouxError(prevTargetRotation, state.PrevOrientations[seg0], 0.0f, float3.zero)
                : c;

            float3 lambda = state.LambdaRootOrientation[rodIndex];
            float3 dLambdaLoc = -(c + alphaTilde * lambda + gamma * (c - cPrev)) / denom;
            state.LambdaRootOrientation[rodIndex] = lambda + dLambdaLoc;

            float3 dThetaWorld = wQ * math.mul(qTie, dLambdaLoc);
            state.Orientations[seg0] = CosseratMath.IntegrateWorldRotation(q0, dThetaWorld);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（純粋幾何版）: Root-to-Tip 順で全セグメント長を自然長 l へ一致させる。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        public static bool ProjectDistanceStrictRootToTip(PonytailState state, int rodIndex)
        {
            return ProjectDistanceStrictRootToTip(
                state,
                rodIndex,
                BodySdfRigPair.Empty,
                SolverConfig.Default,
                0.0f,
                1.0f);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（ボディ SDF 非貫通ガード＋固定 nodeB サブチェーン分解対応付き）:
        /// 大せん断・急旋回・衝突押し出し後に残る |xB - xA| != l の伸びを Root-to-Tip 順で厳密に除去する。
        /// 固定粒子（InvMass <= 0）でロッドをサブチェーン分解し、
        /// - 自由先頭/自由末尾サブチェーン: rigidLift で可動アンカーも持ち上げた場合に前区間を再整合する。
        /// - 両端固定サブチェーン: 終端2区間を2球交線円（SDF ガード付き）で同時確定し、固定 nodeB 区間長を壊さない。
        /// 関数末尾で全セグメント長および可動節点 SDF 貫通を実測検証し、<paramref name="result"/> に残存違反を返す。
        /// 姿勢クォータニオン q は更新しないため、固定端（ProjectRootOrientation）やねじれ解を乱さない。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        public static bool ProjectDistanceStrictRootToTip(
            PonytailState state,
            int rodIndex,
            in BodySdfRigPair bodySdfRigPair,
            in SolverConfig config,
            float prevTau,
            float currTau)
        {
            return ProjectDistanceStrictRootToTip(
                state,
                rodIndex,
                bodySdfRigPair,
                config,
                prevTau,
                currTau,
                out _);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（実測検証結果返却オーバーロード）。
        /// </summary>
        public static bool ProjectDistanceStrictRootToTip(
            PonytailState state,
            int rodIndex,
            in BodySdfRigPair bodySdfRigPair,
            in SolverConfig config,
            float prevTau,
            float currTau,
            out StrictDistanceProjectionResult result)
        {
            result = default;
            float segmentLength = state.SegmentLength;
            if (segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                result.LengthSatisfied = true;
                result.SdfSatisfied = true;
                return false;
            }

            bool hasSdf = bodySdfRigPair.PrimitiveCount > 0;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float tol = StrictDistanceToleranceRatio * segmentLength;
            bool anyMoved = false;

            int firstFixed = FindNextFixedNode(state, rodIndex, 0);

            if (firstFixed < 0)
            {
                // Case A: 固定節点なし（全区間可動）
                bool anyAnchorShifted = false;
                for (int j = 0; j < state.SegmentsPerRod; j++)
                {
                    int nodeA = state.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeA],
                            state.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out float3 rigidLift))
                    {
                        if (math.lengthsq(rigidLift) > 0.0f)
                        {
                            state.Positions[nodeA] = state.Positions[nodeA] + rigidLift;
                            state.Positions[nodeB] = xBNew + rigidLift;
                            anyAnchorShifted = true;
                        }
                        else
                        {
                            state.Positions[nodeB] = xBNew;
                        }

                        anyMoved = true;
                    }
                }

                if (anyAnchorShifted)
                {
                    ReconcileFreeSubchainAfterRigidLift(
                        state,
                        rodIndex,
                        startLocalNode: 0,
                        endLocalNode: state.SegmentsPerRod,
                        anchorAtStartFixed: false,
                        segmentLength,
                        tol,
                        hasSdf,
                        bodySdfRigPair,
                        prevTau,
                        currTau,
                        clearance,
                        ref anyMoved);
                }
            }
            else
            {
                // Case B: 固定節点あり
                // 自由先頭サブチェーン [0 .. firstFixed]
                if (firstFixed > 0)
                {
                    bool headAnchorShifted = false;
                    for (int j = firstFixed - 1; j >= 0; j--)
                    {
                        int nodeA = state.GetNodeIndex(rodIndex, j);
                        int nodeB = nodeA + 1;
                        int segIdx = state.GetSegmentIndex(rodIndex, j);
                        float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                        float contactMargin = state.CollisionRadii[nodeA] + clearance;
                        bool canShiftB = j < firstFixed - 1;

                        if (ProjectEndpointOntoSphereWithSdfGuard(
                                state.Positions[nodeB],
                                state.Positions[nodeA],
                                fallbackDir,
                                segmentLength,
                                tol,
                                hasSdf,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                contactMargin,
                                out float3 xANew,
                                out float3 rigidLift))
                        {
                            if (canShiftB && math.lengthsq(rigidLift) > 0.0f)
                            {
                                state.Positions[nodeB] = state.Positions[nodeB] + rigidLift;
                                state.Positions[nodeA] = xANew + rigidLift;
                                headAnchorShifted = true;
                            }
                            else
                            {
                                state.Positions[nodeA] = xANew;
                            }

                            anyMoved = true;
                        }
                    }

                    if (headAnchorShifted)
                    {
                        for (int j = firstFixed - 1; j >= 0; j--)
                        {
                            int nodeA = state.GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            int segIdx = state.GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                            float contactMargin = state.CollisionRadii[nodeA] + clearance;

                            if (ProjectEndpointOntoSphereWithSdfGuard(
                                    state.Positions[nodeB],
                                    state.Positions[nodeA],
                                    fallbackDir,
                                    segmentLength,
                                    tol,
                                    hasSdf,
                                    bodySdfRigPair,
                                    prevTau,
                                    currTau,
                                    contactMargin,
                                    out float3 xANew,
                                    out _))
                            {
                                state.Positions[nodeA] = xANew;
                                anyMoved = true;
                            }
                        }
                    }
                }

                // 固定節点以降のサブチェーンを順次解決
                int segStart = firstFixed;
                while (segStart < state.SegmentsPerRod)
                {
                    int nextFixed = FindNextFixedNode(state, rodIndex, segStart + 1);
                    if (nextFixed < 0)
                    {
                        // 自由末尾サブチェーン [segStart .. SegmentsPerRod]
                        bool tailAnchorShifted = false;
                        for (int j = segStart; j < state.SegmentsPerRod; j++)
                        {
                            int nodeA = state.GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            float wA = state.InvMasses[nodeA];
                            int segIdx = state.GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                            float contactMargin = state.CollisionRadii[nodeB] + clearance;

                            if (ProjectEndpointOntoSphereWithSdfGuard(
                                    state.Positions[nodeA],
                                    state.Positions[nodeB],
                                    fallbackDir,
                                    segmentLength,
                                    tol,
                                    hasSdf,
                                    bodySdfRigPair,
                                    prevTau,
                                    currTau,
                                    contactMargin,
                                    out float3 xBNew,
                                    out float3 rigidLift))
                            {
                                if (wA > 0.0f && math.lengthsq(rigidLift) > 0.0f)
                                {
                                    state.Positions[nodeA] = state.Positions[nodeA] + rigidLift;
                                    state.Positions[nodeB] = xBNew + rigidLift;
                                    tailAnchorShifted = true;
                                }
                                else
                                {
                                    state.Positions[nodeB] = xBNew;
                                }

                                anyMoved = true;
                            }
                        }

                        if (tailAnchorShifted)
                        {
                            ReconcileFreeSubchainAfterRigidLift(
                                state,
                                rodIndex,
                                startLocalNode: segStart,
                                endLocalNode: state.SegmentsPerRod,
                                anchorAtStartFixed: true,
                                segmentLength,
                                tol,
                                hasSdf,
                                bodySdfRigPair,
                                prevTau,
                                currTau,
                                clearance,
                                ref anyMoved);
                        }

                        break;
                    }

                    int span = nextFixed - segStart;
                    if (span >= 2)
                    {
                        SolveTwoEndFixedSubchain(
                            state,
                            rodIndex,
                            segStart,
                            nextFixed,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            clearance,
                            ref anyMoved);
                    }

                    segStart = nextFixed;
                }
            }

            // 関数末尾の実測最終検証（全セグメント長＋可動節点 SDF 貫通）
            float maxSegRelErr = 0.0f;
            float totalLen = 0.0f;
            bool finiteLen = true;
            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                float dist = math.length(state.Positions[nodeB] - state.Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    finiteLen = false;
                    maxSegRelErr = float.PositiveInfinity;
                    break;
                }

                float segRelErr = math.abs(dist - segmentLength) / segmentLength;
                maxSegRelErr = math.max(maxSegRelErr, segRelErr);
                totalLen += dist;
            }

            float expectedTotal = segmentLength * state.SegmentsPerRod;
            float totalRelErr = finiteLen && expectedTotal > 0.0f
                ? math.abs(totalLen - expectedTotal) / expectedTotal
                : float.PositiveInfinity;

            float maxSdfPen = 0.0f;
            if (hasSdf)
            {
                for (int i = 0; i < state.NodesPerRod; i++)
                {
                    int nodeIdx = state.GetNodeIndex(rodIndex, i);
                    if (state.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float contactMargin = state.CollisionRadii[nodeIdx] + clearance;
                    float d = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, state.Positions[nodeIdx]);
                    if (!math.isfinite(d))
                    {
                        maxSdfPen = float.PositiveInfinity;
                        break;
                    }

                    float pen = contactMargin - d;
                    if (pen > maxSdfPen)
                    {
                        maxSdfPen = pen;
                    }
                }
            }

            result = new StrictDistanceProjectionResult
            {
                AnyMoved = anyMoved,
                MaxSegmentRelError = maxSegRelErr,
                TotalLengthRelError = totalRelErr,
                MaxResidualSdfPenetration = maxSdfPen,
                LengthSatisfied = math.isfinite(maxSegRelErr) &&
                    math.isfinite(totalRelErr) &&
                    maxSegRelErr <= StrictFinalLengthVerifyRelTolerance &&
                    totalRelErr <= StrictFinalLengthVerifyRelTolerance,
                SdfSatisfied = !hasSdf ||
                    (math.isfinite(maxSdfPen) && maxSdfPen <= StrictFinalSdfVerifyToleranceMeters)
            };

            return anyMoved;
        }

        private static int FindNextFixedNode(PonytailState state, int rodIndex, int startLocalNode)
        {
            for (int i = startLocalNode; i < state.NodesPerRod; i++)
            {
                if (state.InvMasses[state.GetNodeIndex(rodIndex, i)] <= 0.0f)
                {
                    return i;
                }
            }

            return -1;
        }

        private static void ReconcileFreeSubchainAfterRigidLift(
            PonytailState state,
            int rodIndex,
            int startLocalNode,
            int endLocalNode,
            bool anchorAtStartFixed,
            float segmentLength,
            float tol,
            bool hasSdf,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            float clearance,
            ref bool anyMoved)
        {
            int tipToRootStop = anchorAtStartFixed ? (startLocalNode + 1) : startLocalNode;
            int firstMovableNode = anchorAtStartFixed ? (startLocalNode + 1) : startLocalNode;
            float convergeSegTol = StrictFabrikConvergeRelTolerance * segmentLength;

            for (int pass = 0; pass < MaxRigidLiftReconcilePasses; pass++)
            {
                // Tip-to-Root（剛体リフトなし）
                for (int j = endLocalNode - 1; j >= tipToRootStop; j--)
                {
                    int nodeA = state.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeA] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeB],
                            state.Positions[nodeA],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        state.Positions[nodeA] = xANew;
                        anyMoved = true;
                    }
                }

                // Root-to-Tip（剛体リフトなし: 固定アンカー startLocalNode を壊さず全区間長を確定）
                for (int j = startLocalNode; j < endLocalNode; j++)
                {
                    int nodeA = state.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeA],
                            state.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        state.Positions[nodeB] = xBNew;
                        anyMoved = true;
                    }
                }

                float maxSegErr = MeasureSubchainMaxSegmentError(state, rodIndex, startLocalNode, endLocalNode, segmentLength);
                float maxSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(state, rodIndex, firstMovableNode, endLocalNode, bodySdfRigPair, currTau, clearance)
                    : 0.0f;

                if (maxSegErr <= convergeSegTol && (!hasSdf || maxSdfPen <= StrictFinalSdfVerifyToleranceMeters))
                {
                    break;
                }
            }
        }

        private static void SolveTwoEndFixedSubchain(
            PonytailState state,
            int rodIndex,
            int startLocal,
            int endLocal,
            float segmentLength,
            float tol,
            bool hasSdf,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            float clearance,
            ref bool anyMoved)
        {
            int span = endLocal - startLocal;
            float convergeSegTol = StrictFabrikConvergeRelTolerance * segmentLength;

            if (span == 2)
            {
                int nodeA = state.GetNodeIndex(rodIndex, startLocal);
                int nodeM = nodeA + 1;
                int nodeB = nodeM + 1;
                int segIdx = state.GetSegmentIndex(rodIndex, startLocal);
                float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                float contactMargin = state.CollisionRadii[nodeM] + clearance;

                if (ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                        state.Positions[nodeA],
                        state.Positions[nodeB],
                        state.Positions[nodeM],
                        fallbackDir,
                        segmentLength,
                        tol,
                        hasSdf,
                        bodySdfRigPair,
                        prevTau,
                        currTau,
                        contactMargin,
                        out float3 midNew))
                {
                    state.Positions[nodeM] = midNew;
                    anyMoved = true;
                }

                return;
            }

            int startNodeIdx = state.GetNodeIndex(rodIndex, startLocal);
            int endNodeIdx = state.GetNodeIndex(rodIndex, endLocal);

            for (int fabrikIter = 0; fabrikIter < MaxFixedSubchainFabrikIterations; fabrikIter++)
            {
                bool iterMoved = false;

                // 共線停滞脱出（到達可能かつ内部節点が端点直線上に潰れている場合のみ微小摂動）
                if (fabrikIter > 0)
                {
                    float3 startPos = state.Positions[startNodeIdx];
                    float3 endPos = state.Positions[endNodeIdx];
                    float3 ab = endPos - startPos;
                    float distAB = math.length(ab);
                    if (distAB < span * segmentLength - tol)
                    {
                        float3 axis = distAB > 1.0e-6f ? ab / distAB : new float3(0.0f, 0.0f, 1.0f);
                        float maxPerp = 0.0f;
                        for (int i = startLocal + 1; i < endLocal; i++)
                        {
                            float3 rel = state.Positions[state.GetNodeIndex(rodIndex, i)] - startPos;
                            float3 perp = rel - math.dot(rel, axis) * axis;
                            maxPerp = math.max(maxPerp, math.length(perp));
                        }

                        if (maxPerp < 1.0e-4f * segmentLength)
                        {
                            int midLocal = startLocal + (span / 2);
                            int midIdx = state.GetNodeIndex(rodIndex, midLocal);
                            float3 nudgeRef = new float3(0.0f, 1.0f, 0.0f);
                            if (hasSdf)
                            {
                                SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, state.Positions[midIdx]);
                                if (math.all(math.isfinite(sample.Normal)) && math.lengthsq(sample.Normal) > 0.25f)
                                {
                                    nudgeRef = sample.Normal;
                                }
                            }

                            float3 nudgeDir = nudgeRef - math.dot(nudgeRef, axis) * axis;
                            if (math.lengthsq(nudgeDir) <= ParallelNormalToleranceSq)
                            {
                                float3 altRef = math.abs(axis.y) < 0.9f
                                    ? new float3(0.0f, 1.0f, 0.0f)
                                    : new float3(1.0f, 0.0f, 0.0f);
                                nudgeDir = math.cross(axis, altRef);
                            }

                            nudgeDir = math.normalizesafe(nudgeDir, new float3(0.0f, 1.0f, 0.0f));
                            state.Positions[midIdx] = state.Positions[midIdx] + nudgeDir * (0.05f * segmentLength);
                            iterMoved = true;
                            anyMoved = true;
                        }
                    }
                }

                // Step 1: Tip-to-Root（固定終端 endLocal をアンカーに可動 nodeA を球面射影）
                for (int j = endLocal - 1; j >= startLocal + 1; j--)
                {
                    int nodeA = state.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeA] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeB],
                            state.Positions[nodeA],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        state.Positions[nodeA] = xANew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 2: Root-to-Tip（終端2区間を除く全区間）
                for (int j = startLocal; j <= endLocal - 3; j++)
                {
                    int nodeA = state.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = state.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(state.Orientations[segIdx]);
                    float contactMargin = state.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeA],
                            state.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        state.Positions[nodeB] = xBNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 3: 終端2区間 (endLocal-2, endLocal-1, endLocal) を同時整合（固定 nodeB 区間長を壊さない）
                int nodeC = state.GetNodeIndex(rodIndex, endLocal - 2);
                int nodeM = nodeC + 1;
                int nodeBEnd = nodeM + 1;
                int segCloseIdx = state.GetSegmentIndex(rodIndex, endLocal - 2);
                float3 closeFallbackDir = CosseratMath.Director3(state.Orientations[segCloseIdx]);
                float contactMarginM = state.CollisionRadii[nodeM] + clearance;
                float dCB = math.distance(state.Positions[nodeC], state.Positions[nodeBEnd]);

                if (dCB <= 2.0f * segmentLength + tol)
                {
                    if (ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                            state.Positions[nodeC],
                            state.Positions[nodeBEnd],
                            state.Positions[nodeM],
                            closeFallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMarginM,
                            out float3 mNew))
                    {
                        state.Positions[nodeM] = mNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }
                else
                {
                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            state.Positions[nodeC],
                            state.Positions[nodeM],
                            closeFallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            bodySdfRigPair,
                            prevTau,
                            currTau,
                            contactMarginM,
                            out float3 xMNew,
                            out _))
                    {
                        state.Positions[nodeM] = xMNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 4: サブチェーン全区間（固定終端区間を含む）の実測残存誤差・SDF 貫通を確認
                float maxSubSegErr = MeasureSubchainMaxSegmentError(state, rodIndex, startLocal, endLocal, segmentLength);
                float maxSubSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(state, rodIndex, startLocal + 1, endLocal - 1, bodySdfRigPair, currTau, clearance)
                    : 0.0f;

                if (maxSubSegErr <= convergeSegTol && (!hasSdf || maxSubSdfPen <= StrictFinalSdfVerifyToleranceMeters))
                {
                    break;
                }

                if (!iterMoved)
                {
                    break;
                }
            }
        }

        private static float MeasureSubchainMaxSegmentError(
            PonytailState state,
            int rodIndex,
            int startLocalNode,
            int endLocalNode,
            float segmentLength)
        {
            float maxErr = 0.0f;
            for (int j = startLocalNode; j < endLocalNode; j++)
            {
                int nodeA = state.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                float dist = math.length(state.Positions[nodeB] - state.Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    return float.PositiveInfinity;
                }

                maxErr = math.max(maxErr, math.abs(dist - segmentLength));
            }

            return maxErr;
        }

        private static float MeasureSubchainMaxMovableSdfPenetration(
            PonytailState state,
            int rodIndex,
            int firstLocalNode,
            int lastLocalNode,
            in BodySdfRigPair bodySdfRigPair,
            float currTau,
            float clearance)
        {
            float maxPen = 0.0f;
            for (int i = firstLocalNode; i <= lastLocalNode; i++)
            {
                int nodeIdx = state.GetNodeIndex(rodIndex, i);
                if (state.InvMasses[nodeIdx] <= 0.0f)
                {
                    continue;
                }

                float contactMargin = state.CollisionRadii[nodeIdx] + clearance;
                float d = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, state.Positions[nodeIdx]);
                if (!math.isfinite(d))
                {
                    return float.PositiveInfinity;
                }

                maxPen = math.max(maxPen, contactMargin - d);
            }

            return maxPen;
        }

        private static bool ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
            float3 posA,
            float3 posB,
            float3 currentMid,
            float3 fallbackDir,
            float segmentLength,
            float tol,
            bool hasSdf,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            float contactMargin,
            out float3 newMid)
        {
            float3 ab = posB - posA;
            float dAB = math.length(ab);

            if (dAB <= 1.0e-6f)
            {
                return ProjectEndpointOntoSphereWithSdfGuard(
                    posA,
                    currentMid,
                    fallbackDir,
                    segmentLength,
                    tol,
                    hasSdf,
                    bodySdfRigPair,
                    prevTau,
                    currTau,
                    contactMargin,
                    out newMid,
                    out _);
            }

            float3 mid = 0.5f * (posA + posB);
            if (dAB >= 2.0f * segmentLength - 1.0e-7f)
            {
                newMid = mid;
                return math.lengthsq(newMid - currentMid) > 1.0e-14f;
            }

            float dCurrA = math.distance(currentMid, posA);
            float dCurrB = math.distance(currentMid, posB);
            bool lengthsOk = math.abs(dCurrA - segmentLength) <= tol && math.abs(dCurrB - segmentLength) <= tol;
            if (lengthsOk)
            {
                if (!hasSdf)
                {
                    newMid = currentMid;
                    return false;
                }

                float dCurrSdf = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, currentMid);
                if (!math.isfinite(dCurrSdf) || dCurrSdf >= contactMargin)
                {
                    newMid = currentMid;
                    return false;
                }
            }

            float3 axis = ab / dAB;
            float circleRadius = math.sqrt(math.max(0.0f, segmentLength * segmentLength - 0.25f * dAB * dAB));

            float3 rel = currentMid - mid;
            float3 perp = rel - math.dot(rel, axis) * axis;
            float3 u;
            if (math.lengthsq(perp) > ParallelNormalToleranceSq)
            {
                u = math.normalize(perp);
            }
            else
            {
                float3 refVec = fallbackDir;
                if (hasSdf)
                {
                    SdfSample midSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, mid);
                    float3 nMidPerp = midSample.Normal - math.dot(midSample.Normal, axis) * axis;
                    if (math.all(math.isfinite(nMidPerp)) && math.lengthsq(nMidPerp) > ParallelNormalToleranceSq)
                    {
                        refVec = nMidPerp;
                    }
                }

                float3 refPerp = refVec - math.dot(refVec, axis) * axis;
                if (math.lengthsq(refPerp) > ParallelNormalToleranceSq)
                {
                    u = math.normalize(refPerp);
                }
                else
                {
                    float3 alt = math.abs(axis.y) < 0.9f
                        ? new float3(0.0f, 1.0f, 0.0f)
                        : new float3(1.0f, 0.0f, 0.0f);
                    u = math.normalize(math.cross(axis, alt));
                }
            }

            newMid = mid + u * circleRadius;

            if (hasSdf)
            {
                float dCheck = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newMid);
                if (math.isfinite(dCheck) && dCheck < contactMargin)
                {
                    for (int guardIter = 0; guardIter < MaxSdfGuardIterations; guardIter++)
                    {
                        SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newMid);
                        float pen = contactMargin - sample.Distance;
                        if (pen <= 0.0f || !math.isfinite(pen))
                        {
                            break;
                        }

                        float3 n = math.normalizesafe(sample.Normal, new float3(0.0f, 1.0f, 0.0f));
                        float3 nPerp = n - math.dot(n, axis) * axis;
                        float nPerpLen = math.length(nPerp);
                        if (circleRadius <= 1.0e-6f || nPerpLen <= 1.0e-5f)
                        {
                            break;
                        }

                        float3 nUnit = nPerp / nPerpLen;
                        float3 curU = math.normalizesafe(newMid - mid, u);
                        float c = math.dot(curU, nUnit);
                        float cTarget = c + pen / (circleRadius * nPerpLen);

                        if (cTarget >= 1.0f)
                        {
                            newMid = mid + nUnit * circleRadius;
                        }
                        else
                        {
                            float3 t = curU - c * nUnit;
                            if (math.lengthsq(t) <= ParallelNormalToleranceSq)
                            {
                                t = math.cross(axis, nUnit);
                            }

                            t = math.normalizesafe(t, new float3(1.0f, 0.0f, 0.0f));
                            float sinTerm = math.sqrt(math.max(0.0f, 1.0f - cTarget * cTarget));
                            float3 dirNew = math.normalize(cTarget * nUnit + sinTerm * t);
                            newMid = mid + dirNew * circleRadius;
                        }

                        dCheck = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newMid);
                        if (!math.isfinite(dCheck) || dCheck >= contactMargin)
                        {
                            break;
                        }
                    }

                    // 円周上の mid 法線極点候補とも比較して SDF 距離が最大の点を採用
                    if (math.isfinite(dCheck) && dCheck < contactMargin)
                    {
                        SdfSample midSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, mid);
                        float3 nMid = math.normalizesafe(midSample.Normal, float3.zero);
                        float3 nMidPerp = nMid - math.dot(nMid, axis) * axis;
                        if (math.lengthsq(nMidPerp) > ParallelNormalToleranceSq)
                        {
                            float3 poleMid = mid + math.normalize(nMidPerp) * circleRadius;
                            float dPoleMid = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, poleMid);
                            if (math.isfinite(dPoleMid) && dPoleMid > dCheck)
                            {
                                newMid = poleMid;
                            }
                        }
                    }
                }
            }

            return !lengthsOk || math.lengthsq(newMid - currentMid) > 1.0e-14f;
        }

        private static bool ProjectEndpointOntoSphereWithSdfGuard(
            float3 anchorPos,
            float3 currentPos,
            float3 fallbackDir,
            float segmentLength,
            float tol,
            bool hasSdf,
            in BodySdfRigPair bodySdfRigPair,
            float prevTau,
            float currTau,
            float contactMargin,
            out float3 newPos,
            out float3 rigidLift)
        {
            rigidLift = float3.zero;
            float3 delta = currentPos - anchorPos;
            float distSq = math.lengthsq(delta);

            bool modified = false;
            if (distSq > DistanceDegenerateSq)
            {
                float dist = math.sqrt(distSq);
                if (math.abs(dist - segmentLength) <= tol)
                {
                    newPos = currentPos;
                }
                else
                {
                    newPos = anchorPos + delta * (segmentLength / dist);
                    modified = true;
                }
            }
            else
            {
                float3 safeDir = math.normalizesafe(fallbackDir, new float3(0.0f, 0.0f, 1.0f));
                newPos = anchorPos + safeDir * segmentLength;
                modified = true;
            }

            if (!hasSdf)
            {
                return modified;
            }

            float d = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            if (!math.isfinite(d) || d >= contactMargin)
            {
                return modified;
            }

            modified = true;

            // Phase 1: 球面 |x - anchorPos| = segmentLength 上で SDF 外向き法線成分を pen だけ厳密に増やす閉形式射影
            for (int guardIter = 0; guardIter < MaxSdfGuardIterations; guardIter++)
            {
                SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float pen = contactMargin - sample.Distance;
                if (pen <= 0.0f || !math.isfinite(pen))
                {
                    break;
                }

                float3 n = math.normalizesafe(sample.Normal, new float3(0.0f, 1.0f, 0.0f));
                float3 curDelta = newPos - anchorPos;
                float curDistSq = math.lengthsq(curDelta);
                float3 u = curDistSq > DistanceDegenerateSq
                    ? curDelta / math.sqrt(curDistSq)
                    : n;

                float c = math.dot(u, n);
                float cTarget = c + pen / segmentLength;

                if (cTarget >= 1.0f)
                {
                    newPos = anchorPos + n * segmentLength;
                }
                else
                {
                    float3 tAxis = SelectSphereTangentAxis(u, delta, fallbackDir, n, c);
                    float sinTerm = math.sqrt(math.max(0.0f, 1.0f - cTarget * cTarget));
                    float3 dirNew = math.normalize(cTarget * n + sinTerm * tAxis);
                    newPos = anchorPos + dirNew * segmentLength;
                }

                float dCheck = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
                if (!math.isfinite(dCheck) || dCheck >= contactMargin)
                {
                    return true;
                }
            }

            // Phase 2: 球面拘束を維持するフォールバック（法線リフト後に必ず半径 l 球面へ再射影して反復＋EvaluateDistance 検証）
            float dFallback = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            for (int liftIter = 0; liftIter < MaxFallbackLiftIterations && math.isfinite(dFallback) && dFallback < contactMargin; liftIter++)
            {
                SdfSample liftSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float liftPen = contactMargin - liftSample.Distance;
                if (liftPen <= 0.0f || !math.isfinite(liftPen))
                {
                    break;
                }

                float3 n = math.normalizesafe(liftSample.Normal, new float3(0.0f, 1.0f, 0.0f));
                float3 lifted = newPos + n * liftPen;
                float3 liftDelta = lifted - anchorPos;
                float liftDistSq = math.lengthsq(liftDelta);
                float3 liftDir = liftDistSq > DistanceDegenerateSq
                    ? liftDelta / math.sqrt(liftDistSq)
                    : n;

                float3 candidate = anchorPos + liftDir * segmentLength;
                float dCand = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, candidate);

                // 極点（anchor + n * l）と比較して SDF 距離が大きい球面上の点を採用
                float3 pole = anchorPos + n * segmentLength;
                float dPole = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, pole);

                if (math.isfinite(dPole) && (!math.isfinite(dCand) || dPole > dCand))
                {
                    newPos = pole;
                    dFallback = dPole;
                }
                else
                {
                    newPos = candidate;
                    dFallback = dCand;
                }

                if (!math.isfinite(dFallback) || dFallback >= contactMargin)
                {
                    return true;
                }
            }

            // 最終 EvaluateDistance 検証: 球面上の全点が SDF 内部にある極端配置（anchor 自体が SDF 深くに埋没）では、
            // 複数の極点候補（現在点法線極・anchor 法線極）から最大距離点を選び、残存貫通があれば
            // セグメント長 |xNew - anchorPos| == l を破らない剛体並進リフト量を呼び出し元へ返す
            float dFinal = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, newPos);
            if (math.isfinite(dFinal) && dFinal < contactMargin)
            {
                SdfSample finalSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, newPos);
                float3 nBest = math.normalizesafe(finalSample.Normal, new float3(0.0f, 1.0f, 0.0f));
                float3 poleFinal = anchorPos + nBest * segmentLength;
                float dPoleFinal = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, poleFinal);
                if (math.isfinite(dPoleFinal) && dPoleFinal > dFinal)
                {
                    newPos = poleFinal;
                    dFinal = dPoleFinal;
                }

                SdfSample anchorSample = BodySdfEvaluator.Evaluate(bodySdfRigPair, prevTau, currTau, anchorPos);
                float3 nAnchor = math.normalizesafe(anchorSample.Normal, float3.zero);
                if (math.lengthsq(nAnchor) > 0.5f)
                {
                    float3 anchorPole = anchorPos + nAnchor * segmentLength;
                    float dAnchorPole = BodySdfEvaluator.EvaluateDistance(bodySdfRigPair, currTau, anchorPole);
                    if (math.isfinite(dAnchorPole) && dAnchorPole > dFinal)
                    {
                        newPos = anchorPole;
                        dFinal = dAnchorPole;
                        nBest = nAnchor;
                    }
                }

                if (dFinal < contactMargin)
                {
                    float residualPen = contactMargin - dFinal;
                    if (residualPen > 0.0f && math.isfinite(residualPen))
                    {
                        rigidLift = nBest * residualPen;
                    }
                }
            }

            return true;
        }

        private static float3 SelectSphereTangentAxis(float3 u, float3 origDelta, float3 fallbackDir, float3 n, float c)
        {
            float3 perp = u - c * n;
            float perpSq = math.lengthsq(perp);
            if (perpSq > ParallelNormalToleranceSq)
            {
                return perp / math.sqrt(perpSq);
            }

            float3 origPerp = origDelta - math.dot(origDelta, n) * n;
            float origPerpSq = math.lengthsq(origPerp);
            if (origPerpSq > ParallelNormalToleranceSq)
            {
                return origPerp / math.sqrt(origPerpSq);
            }

            float3 d3Perp = fallbackDir - math.dot(fallbackDir, n) * n;
            float d3PerpSq = math.lengthsq(d3Perp);
            if (d3PerpSq > ParallelNormalToleranceSq)
            {
                return d3Perp / math.sqrt(d3PerpSq);
            }

            float3 refAxis = math.abs(n.y) < 0.9f
                ? new float3(0.0f, 1.0f, 0.0f)
                : new float3(1.0f, 0.0f, 0.0f);
            return math.normalize(math.cross(n, refAxis));
        }
    }
}
