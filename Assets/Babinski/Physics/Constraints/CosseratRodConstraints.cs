using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Constraints
{
    /// <summary>
    /// 厳格距離射影（<see cref="CosseratRodConstraints.ProjectDistanceStrictRootToTip(PonytailState, int, in BodySdfRigPair, in SolverConfig, float, float, out StrictDistanceProjectionResult)"/>）の
    /// 実測最終結果（Zero-GC / Burst 互換）。
    /// </summary>
    /// <remarks>
    /// SDF 付きで厳格距離射影を呼ぶ場合は、<c>bool</c> のみ返すオーバーロードではなく必ず
    /// <c>out StrictDistanceProjectionResult</c> 版を使用して <see cref="LengthSatisfied"/> / <see cref="SdfSatisfied"/> を確認すること。
    /// なお <see cref="SdfSatisfied"/> / <see cref="MaxResidualSdfPenetration"/> は本関数単体で扱う可動節点のみを対象とし、
    /// セグメント中点 SDF・動的球・ロッド間反発を含む最終 4 制約共存の判定は上位の
    /// <see cref="PonytailSolver"/>（および <see cref="PonytailSubstepBurstJob"/>）の <c>MeasureFinalViolations</c> 側で補完する前提。
    /// </remarks>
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
    /// <remarks>
    /// 弾性制約部（Stretch-Shear・Axial Stretch Thomas 法・3x3 ブロック Thomas 法および GS フォールバック 3 本）および
    /// 厳格距離射影部（<see cref="ProjectDistanceStrictRootToTip(PonytailState, int, in BodySdfRigPair, in SolverConfig, float, float, out StrictDistanceProjectionResult)"/> およびサブチェーン 5 ヘルパー）は
    /// Managed / BurstJob 間で <c>PonytailStateBuffers</c> 経由の同一 <c>internal static</c> カーネルを共有する
    /// （例外契約検証は Managed 公開ラッパーおよび <c>PonytailSolver.ValidateCompliancesForBurstJob</c> 側で実施）。
    /// 防御的注記（倍精度中間演算）: Stretch-Shear・Axial Stretch Thomas 法・3x3 ブロック Thomas 法および GS フォールバックで
    /// 倍精度（<c>double</c> / <c>double3</c> / <c>double3x3</c>）中間演算を用いるのは、高質量比における隣接力積相殺の桁落ちや
    /// ピボット誤棄却を防ぎ、Mono / Burst（<c>FloatMode.Strict</c>）間の数値等価性を維持するためである。
    /// 将来の性能最適化では <c>PonytailSubstepBurstJob</c> 側と対称に検討し、特に Thomas 法ピボットおよび高質量比ネット力積合算は
    /// <c>float32</c> 化しないこと。変更時は <c>TridiagonalElasticSolverTests</c>・<c>CosseratRodTests</c>・
    /// <c>BurstSolverEquivalenceTests</c> および物理回帰 4 テストでの回帰確認を必須とする。
    /// </remarks>
    public static class CosseratRodConstraints
    {
        private const float DenomEpsilon = 1.0e-20f;
        private const double DoublePivotAbsFloor = 1.0e-24;
        private const double DoublePivotRelFloor = 1.0e-12;
        private const double BlockDetAbsFloor = 1.0e-36;
        private const double BlockDetRelFloor = 1.0e-18;
        private const double MinSafeDt = 1.0e-6;
        private const float DistanceDegenerateSq = 1.0e-12f;

        // 厳格距離射影の 3 段階相対許容誤差（階層関係: 1e-6 < 2e-5 < 1e-4 << PonytailSolver Step 4.5 トリガー 4.5e-3 / 5.0e-2）:
        // 1. StrictDistanceToleranceRatio (1e-6): 単一セグメント球面射影をスキップする数値丸め境界（不要な微小書き換え防止）。
        // 2. StrictFabrikConvergeRelTolerance (2e-5): 両端固定サブチェーン FABRIK／rigidLift 再整合ループの早期収束終了基準。
        // 3. StrictFinalLengthVerifyRelTolerance (1e-4): 関数末尾の LengthSatisfied 合格基準（float32 座標丸めや SDF ガード往復で
        //    FABRIK 早期終了閾値 2e-5 をわずかに上回っても 0.01% 以内なら単体パス合格とし、最終状態 4 制約共存の最終判定は
        //    上位 PonytailSolver.MeasureFinalViolations 側のゲートに委ねる責務境界）。
        // 4. StrictFinalSdfVerifyToleranceMeters (1e-4 m): 関数末尾の可動節点 SDF 残存貫通許容値（中点 SDF・動的球は上位側で補完）。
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
            PonytailStateBuffers buffers = state.AsBuffers();
            ProjectStretchShearRootToTip(ref buffers, rodIndex);
        }

        internal static void ProjectStretchShearRootToTip(ref PonytailStateBuffers buffers, int rodIndex)
        {
            double segLenD = buffers.SegmentLength;
            double lSq = segLenD * segLenD;

            for (int j = 0; j < buffers.SegmentsPerRod; j++)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                int segIdx = buffers.GetSegmentIndex(rodIndex, j);

                double wA = buffers.InvMasses[nodeA];
                double wB = buffers.InvMasses[nodeB];
                double wQ = buffers.InvInertias[segIdx];

                double wPosSum = wA + wB;
                double wShearSum = wPosSum + wQ * lSq;
                if (wShearSum <= DenomEpsilon)
                {
                    continue;
                }

                double3 xA = (double3)buffers.Positions[nodeA];
                double3 xB = (double3)buffers.Positions[nodeB];
                quaternion q = buffers.Orientations[segIdx];
                double3 d3 = CosseratMath.Director3Double(q);

                // C = (xB - xA) - l * d3  [m]
                double3 c = (xB - xA) - segLenD * d3;
                double cParallelScalar = math.dot(c, d3);
                double3 cParallel = d3 * cParallelScalar;
                double3 cPerp = c - cParallel;

                // 軸方向は並進のみ（K_parallel = wA + wB）、横断方向は並進＋回転（K_perp = wA + wB + wQ * l^2）
                double3 dLambdaParallel = wPosSum > DenomEpsilon ? -cParallel / wPosSum : double3.zero;
                double3 dLambdaPerp = -cPerp / wShearSum;
                double3 dLambda = dLambdaParallel + dLambdaPerp;

                buffers.LambdaStretchShear[segIdx] += (float3)dLambda;

                if (wA > 0.0)
                {
                    buffers.Positions[nodeA] = (float3)(xA - wA * dLambda);
                }

                if (wB > 0.0)
                {
                    buffers.Positions[nodeB] = (float3)(xB + wB * dLambda);
                }

                if (wQ > 0.0)
                {
                    // dTheta = wQ * l * (dLambda x d3)  （軸方向成分は外積で厳密にゼロ）
                    double3 dTheta = (wQ * segLenD) * math.cross(dLambda, d3);
                    buffers.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(q, (float3)dTheta);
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
            PonytailStateBuffers buffers = state.AsBuffers();
            SolveAxialStretchTridiagonal(ref buffers, rodIndex);
        }

        internal static void SolveAxialStretchTridiagonal(ref PonytailStateBuffers buffers, int rodIndex)
        {
            int segCount = buffers.SegmentsPerRod;
            float segmentLength = buffers.SegmentLength;
            if (segCount <= 0 || rodIndex < 0 || rodIndex >= buffers.RodCount || segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                return;
            }

            int scratchBase = rodIndex * segCount;
            int requiredScratchLen = math.max(buffers.TotalSegmentCount, scratchBase + segCount);
            bool hasValidStretchScratch =
                buffers.StretchScratchDirs.IsCreated && buffers.StretchScratchDirs.Length >= requiredScratchLen &&
                buffers.StretchScratchDiag.IsCreated && buffers.StretchScratchDiag.Length >= requiredScratchLen &&
                buffers.StretchScratchUpper.IsCreated && buffers.StretchScratchUpper.Length >= requiredScratchLen &&
                buffers.StretchScratchRhs.IsCreated && buffers.StretchScratchRhs.Length >= requiredScratchLen;

            if (!hasValidStretchScratch)
            {
                ProjectAxialStretchGaussSeidelFallback(ref buffers, rodIndex);
                return;
            }

            // Pass 1: 対称三重対角系 (-w_j (u_{j-1}·u_j)) dλ_{j-1} + (w_j + w_{j+1}) dλ_j - w_{j+1} (u_j·u_{j+1}) dλ_{j+1} = -(L_j - l) を構築
            double maxActiveDiag = 0.0;
            for (int j = 0; j < segCount; j++)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = buffers.InvMasses[nodeA];
                double wB = buffers.InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum))
                {
                    ProjectAxialStretchGaussSeidelFallback(ref buffers, rodIndex);
                    return;
                }

                double3 deltaD = (double3)buffers.Positions[nodeB] - (double3)buffers.Positions[nodeA];
                if (!math.all(math.isfinite(deltaD)))
                {
                    ProjectAxialStretchGaussSeidelFallback(ref buffers, rodIndex);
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
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    dir = CosseratMath.NormalizeVec3DoubleToFloat(CosseratMath.Director3(buffers.Orientations[segIdx]), new float3(0.0f, 0.0f, 1.0f));
                }

                if (!math.isfinite(dist) || !math.all(math.isfinite(dir)))
                {
                    ProjectAxialStretchGaussSeidelFallback(ref buffers, rodIndex);
                    return;
                }

                buffers.StretchScratchDirs[scratchBase + j] = dir;
                if (wSum <= DenomEpsilon)
                {
                    // 両端固定セグメント（wA == 0 && wB == 0）は独立単位行として分離
                    buffers.StretchScratchDiag[scratchBase + j] = 1.0;
                    buffers.StretchScratchRhs[scratchBase + j] = 0.0;
                }
                else
                {
                    buffers.StretchScratchDiag[scratchBase + j] = wSum;
                    buffers.StretchScratchRhs[scratchBase + j] = -(dist - segmentLength);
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
                int sharedNode = buffers.GetNodeIndex(rodIndex, j + 1);
                double wShared = buffers.InvMasses[sharedNode];
                buffers.StretchScratchUpper[scratchBase + j] = wShared > DenomEpsilon
                    ? -wShared * math.dot((double3)buffers.StretchScratchDirs[scratchBase + j], (double3)buffers.StretchScratchDirs[scratchBase + j + 1])
                    : 0.0;
            }

            buffers.StretchScratchUpper[scratchBase + segCount - 1] = 0.0;

            // Pass 2: 倍精度 Thomas 前進消去（行列全体スケール基準のピボット床を使用し、高質量比の有効ピボットを保持）
            double pivotFloor = math.max(DoublePivotAbsFloor, maxActiveDiag * DoublePivotRelFloor);
            double prevRawUpper = 0.0;
            bool solverValid = true;

            for (int j = 0; j < segCount; j++)
            {
                double rawDiag = buffers.StretchScratchDiag[scratchBase + j];
                double rawUpper = buffers.StretchScratchUpper[scratchBase + j];
                double rhs = buffers.StretchScratchRhs[scratchBase + j];

                double denom = rawDiag;
                if (j > 0)
                {
                    denom -= prevRawUpper * buffers.StretchScratchUpper[scratchBase + j - 1];
                    rhs -= prevRawUpper * buffers.StretchScratchRhs[scratchBase + j - 1];
                }

                if (!math.isfinite(denom) || denom <= pivotFloor)
                {
                    solverValid = false;
                    break;
                }

                double invDenom = 1.0 / denom;
                buffers.StretchScratchUpper[scratchBase + j] = rawUpper * invDenom;
                buffers.StretchScratchRhs[scratchBase + j] = rhs * invDenom;
                prevRawUpper = rawUpper;
            }

            // Pass 3: 後退代入＋全解有限検証
            if (solverValid)
            {
                for (int j = segCount - 2; j >= 0; j--)
                {
                    double val = buffers.StretchScratchRhs[scratchBase + j] - buffers.StretchScratchUpper[scratchBase + j] * buffers.StretchScratchRhs[scratchBase + j + 1];
                    if (!math.isfinite(val))
                    {
                        solverValid = false;
                        break;
                    }

                    buffers.StretchScratchRhs[scratchBase + j] = val;
                }

                if (solverValid && !math.isfinite(buffers.StretchScratchRhs[scratchBase + segCount - 1]))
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
                    float dLambdaCheck = (float)buffers.StretchScratchRhs[scratchBase + j];
                    if (!math.isfinite(dLambdaCheck))
                    {
                        solverValid = false;
                        break;
                    }

                    if (dLambdaCheck != 0.0f)
                    {
                        int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                        float3 deltaLambdaVec = (float3)((double3)buffers.StretchScratchDirs[scratchBase + j] * (double)dLambdaCheck);
                        float3 nextLambda = buffers.LambdaStretchShear[segIdx] + deltaLambdaVec;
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
                    int nodeIdx = buffers.GetNodeIndex(rodIndex, i);
                    double w = buffers.InvMasses[nodeIdx];
                    if (w <= 0.0)
                    {
                        continue;
                    }

                    double3 netImpulse = double3.zero;
                    if (i > 0)
                    {
                        netImpulse += (double3)buffers.StretchScratchDirs[scratchBase + i - 1] * buffers.StretchScratchRhs[scratchBase + i - 1];
                    }

                    if (i < segCount)
                    {
                        netImpulse -= (double3)buffers.StretchScratchDirs[scratchBase + i] * buffers.StretchScratchRhs[scratchBase + i];
                    }

                    double3 deltaPos = w * netImpulse;
                    float3 deltaPosF = (float3)deltaPos;
                    float3 nextPos = buffers.Positions[nodeIdx] + deltaPosF;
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
                ProjectAxialStretchGaussSeidelFallback(ref buffers, rodIndex);
                return;
            }

            // Pass 4b: 全検証通過後にのみ LambdaStretchShear とノード位置を原子的にコミット
            for (int j = 0; j < segCount; j++)
            {
                float dLambda = (float)buffers.StretchScratchRhs[scratchBase + j];
                if (dLambda != 0.0f)
                {
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 deltaLambdaVec = (float3)((double3)buffers.StretchScratchDirs[scratchBase + j] * (double)dLambda);
                    buffers.LambdaStretchShear[segIdx] = buffers.LambdaStretchShear[segIdx] + deltaLambdaVec;
                }
            }

            for (int i = 0; i <= segCount; i++)
            {
                int nodeIdx = buffers.GetNodeIndex(rodIndex, i);
                double w = buffers.InvMasses[nodeIdx];
                if (w <= 0.0)
                {
                    continue;
                }

                double3 netImpulse = double3.zero;
                if (i > 0)
                {
                    netImpulse += (double3)buffers.StretchScratchDirs[scratchBase + i - 1] * buffers.StretchScratchRhs[scratchBase + i - 1];
                }

                if (i < segCount)
                {
                    netImpulse -= (double3)buffers.StretchScratchDirs[scratchBase + i] * buffers.StretchScratchRhs[scratchBase + i];
                }

                float3 deltaPosF = (float3)(w * netImpulse);
                if (deltaPosF.x != 0.0f || deltaPosF.y != 0.0f || deltaPosF.z != 0.0f)
                {
                    buffers.Positions[nodeIdx] += deltaPosF;
                }
            }
        }

        private static void ProjectAxialStretchGaussSeidelFallback(ref PonytailStateBuffers buffers, int rodIndex)
        {
            float segmentLength = buffers.SegmentLength;
            if (buffers.SegmentsPerRod <= 0 || segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                return;
            }

            for (int j = 0; j < buffers.SegmentsPerRod; j++)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double wA = buffers.InvMasses[nodeA];
                double wB = buffers.InvMasses[nodeB];
                double wSum = wA + wB;
                if (!math.isfinite(wA) || !math.isfinite(wB) || wA < 0.0 || wB < 0.0 || !math.isfinite(wSum) || wSum <= DenomEpsilon)
                {
                    continue;
                }

                double3 deltaD = (double3)buffers.Positions[nodeB] - (double3)buffers.Positions[nodeA];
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
                    int segIdxFallback = buffers.GetSegmentIndex(rodIndex, j);
                    dirD = (double3)math.normalizesafe(CosseratMath.Director3(buffers.Orientations[segIdxFallback]), new float3(0.0f, 0.0f, 1.0f));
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
                float3 nextA = buffers.Positions[nodeA] + corrA;
                float3 nextB = buffers.Positions[nodeB] + corrB;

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
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 nextLambda = buffers.LambdaStretchShear[segIdx] + dLambdaVecF;
                    if (math.all(math.isfinite(nextLambda)))
                    {
                        buffers.LambdaStretchShear[segIdx] = nextLambda;
                    }
                }

                if (wA > 0.0)
                {
                    buffers.Positions[nodeA] = nextA;
                }

                if (wB > 0.0)
                {
                    buffers.Positions[nodeB] = nextB;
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
        /// <remarks>
        /// GS フォールバック不変条件: 冒頭ガード <c>if (segCount &lt;= 0 || dt &lt;= 0.0f || !math.isfinite(dt)) return;</c> により、
        /// 本関数内の 2 つの GS フォールバック箇所（<c>!hasValidBendScratch</c> および <c>!solverValid</c>）へ到達する時点では
        /// 常に <c>dt &gt; 0.0f &amp;&amp; math.isfinite(dt)</c>（したがって <c>dt != 0.0f</c>）が成立する。
        /// なおブロック Thomas 本線は <c>safeDt = math.max((double)dt, MinSafeDt)</c> を使用する一方、
        /// GS フォールバックは元の正・有限 <paramref name="dt"/> をそのまま <see cref="ProjectRootOrientation"/> /
        /// <see cref="ProjectBendTwistRootToTip"/> へ渡す。
        /// </remarks>
        private static void ValidateRodBendTwistCompliances(PonytailState state, int rodIndex)
        {
            int jointCount = state.SegmentsPerRod - 1;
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
        }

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

            ValidateRodBendTwistCompliances(state, rodIndex);

            PonytailStateBuffers buffers = state.AsBuffers();
            SolveBendTwistAndRootTridiagonal(
                ref buffers,
                rodIndex,
                targetRotation,
                prevTargetRotation,
                rootCompliance,
                dampingBeta,
                dt);
        }

        internal static void SolveBendTwistAndRootTridiagonal(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float rootCompliance,
            float dampingBeta,
            float dt)
        {
            // NaN / -Infinity コンプライアンスは Managed 公開ラッパーまたは PonytailSolver.ValidateCompliancesForBurstJob で検証済み。
            // 共通カーネル内部では一切 throw せず非有限値を安全に非アクティブ扱いとする。
            int segCount = buffers.SegmentsPerRod;
            int jointCount = segCount - 1;
            if (segCount <= 0 || rodIndex < 0 || rodIndex >= buffers.RodCount || dt <= 0.0f || !math.isfinite(dt))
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

            quaternion qTie = CosseratMath.NormalizeQuaternionDoubleToFloat(targetRotation);
            quaternion qPrevTie = CosseratMath.NormalizeQuaternionDoubleToFloat(prevTargetRotation);

            int scratchBase = rodIndex * segCount;
            int requiredScratchLen = math.max(buffers.TotalSegmentCount, scratchBase + segCount);
            bool hasValidBendScratch =
                buffers.BendScratchLower.IsCreated && buffers.BendScratchLower.Length >= requiredScratchLen &&
                buffers.BendScratchDiag.IsCreated && buffers.BendScratchDiag.Length >= requiredScratchLen &&
                buffers.BendScratchUpper.IsCreated && buffers.BendScratchUpper.Length >= requiredScratchLen &&
                buffers.BendScratchRhs.IsCreated && buffers.BendScratchRhs.Length >= requiredScratchLen &&
                buffers.BendScratchRefRotations.IsCreated && buffers.BendScratchRefRotations.Length >= requiredScratchLen &&
                buffers.BendScratchDeltaThetas.IsCreated && buffers.BendScratchDeltaThetas.Length >= requiredScratchLen;

            if (!hasValidBendScratch)
            {
                // 冒頭ガードにより dt > 0 && math.isfinite(dt)（dt != 0）が不変条件のため、GS 側の 1.0 / (double)dt はゼロ除算にならない
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(ref buffers, rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat, dt);
                ProjectBendTwistRootToTip(ref buffers, rodIndex, dt, safeBetaFloat);
                return;
            }

            // Pass 1: 全スロット（0: RootOrientation, 1..N-1: Bend-Twist）の対角 3x3 ブロック・RHS・参照回転を構築
            int seg0 = buffers.GetSegmentIndex(rodIndex, 0);
            double wQ0 = buffers.InvInertias[seg0];
            bool rootActive = math.isfinite(rootCompliance) && wQ0 > DenomEpsilon;

            buffers.BendScratchRefRotations[scratchBase] = qTie;
            buffers.BendScratchLower[scratchBase] = double3x3.zero;
            buffers.BendScratchUpper[scratchBase] = double3x3.zero;

            if (rootActive)
            {
                double safeRootComp = math.max(0.0, (double)rootCompliance);
                double alphaTildeRoot = safeRootComp * invDtSq;
                double denomRoot = onePlusGamma * wQ0 + alphaTildeRoot;
                if (math.isfinite(denomRoot) && denomRoot > DenomEpsilon)
                {
                    quaternion q0 = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.Orientations[seg0]);
                    quaternion prevQ0 = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.PrevOrientations[seg0]);
                    float3 c0 = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
                    float3 c0Prev = gamma > 0.0
                        ? CosseratMath.ComputeDarbouxError(qPrevTie, prevQ0, 0.0f, float3.zero)
                        : c0;
                    float3 lambda0 = buffers.LambdaRootOrientation[rodIndex];

                    double3 c0D = (double3)c0;
                    double3 c0PrevD = (double3)c0Prev;
                    double3 lambda0D = (double3)lambda0;

                    buffers.BendScratchDiag[scratchBase] = MakeDiagDouble3x3(denomRoot, denomRoot, denomRoot);
                    buffers.BendScratchRhs[scratchBase] = -(c0D + alphaTildeRoot * lambda0D + gamma * (c0D - c0PrevD));
                }
                else
                {
                    rootActive = false;
                    buffers.BendScratchDiag[scratchBase] = double3x3.identity;
                    buffers.BendScratchRhs[scratchBase] = double3.zero;
                }
            }
            else
            {
                buffers.BendScratchDiag[scratchBase] = double3x3.identity;
                buffers.BendScratchRhs[scratchBase] = double3.zero;
            }

            float segmentLength = buffers.SegmentLength;
            for (int j = 0; j < jointCount; j++)
            {
                int slot = j + 1;
                int segA = buffers.GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                quaternion qA = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.Orientations[segA]);
                quaternion qB = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.Orientations[segB]);
                buffers.BendScratchRefRotations[scratchBase + slot] = qA;
                buffers.BendScratchLower[scratchBase + slot] = double3x3.zero;
                buffers.BendScratchUpper[scratchBase + slot] = double3x3.zero;

                float alphaBend = buffers.BendCompliances[segA];
                float alphaTwist = buffers.TwistCompliances[segA];
                bool hasBend = math.isfinite(alphaBend);
                bool hasTwist = math.isfinite(alphaTwist);
                double wA = buffers.InvInertias[segA];
                double wB = buffers.InvInertias[segB];
                double wSum = wA + wB;

                if ((!hasBend && !hasTwist) || wSum <= DenomEpsilon)
                {
                    buffers.BendScratchDiag[scratchBase + slot] = double3x3.identity;
                    buffers.BendScratchRhs[scratchBase + slot] = double3.zero;
                    continue;
                }

                float3 restDarboux = buffers.RestDarboux[segA];
                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, segmentLength, restDarboux);
                float3 cPrev;
                if (gamma > 0.0)
                {
                    quaternion prevA = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.PrevOrientations[segA]);
                    quaternion prevB = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.PrevOrientations[segB]);
                    cPrev = CosseratMath.ComputeDarbouxError(prevA, prevB, segmentLength, restDarboux);
                }
                else
                {
                    cPrev = c;
                }

                double3 cD = (double3)c;
                double3 cPrevD = (double3)cPrev;
                double3 lambdaD = (double3)buffers.LambdaBendTwist[segA];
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
                        rX = -(cD.x + alphaTildeBend * lambdaD.x + gamma * (cD.x - cPrevD.x));
                        rY = -(cD.y + alphaTildeBend * lambdaD.y + gamma * (cD.y - cPrevD.y));
                    }
                }

                if (hasTwist)
                {
                    double alphaTildeTwist = math.max(0.0, (double)alphaTwist) * invDtSq;
                    double denomTwist = effectiveW + alphaTildeTwist;
                    if (math.isfinite(denomTwist) && denomTwist > DenomEpsilon)
                    {
                        dZ = denomTwist;
                        rZ = -(cD.z + alphaTildeTwist * lambdaD.z + gamma * (cD.z - cPrevD.z));
                    }
                }

                buffers.BendScratchDiag[scratchBase + slot] = MakeDiagDouble3x3(dX, dY, dZ);
                buffers.BendScratchRhs[scratchBase + slot] = new double3(rX, rY, rZ);
            }

            // Pass 2: 隣接スロット間の共有セグメント（slot k-1 と slot k は segment k-1 を共有）に対する完全 3x3 対称結合を構築
            for (int k = 1; k < segCount; k++)
            {
                int sharedSegIdx = buffers.GetSegmentIndex(rodIndex, k - 1);
                double wShared = buffers.InvInertias[sharedSegIdx];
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
                    int prevSegA = buffers.GetSegmentIndex(rodIndex, k - 2);
                    bool prevWSumOk = (buffers.InvInertias[prevSegA] + wShared) > DenomEpsilon;
                    prevBendActive = prevWSumOk && math.isfinite(buffers.BendCompliances[prevSegA]);
                    prevTwistActive = prevWSumOk && math.isfinite(buffers.TwistCompliances[prevSegA]);
                }

                bool currWSumOk = (wShared + buffers.InvInertias[sharedSegIdx + 1]) > DenomEpsilon;
                bool currBendActive = currWSumOk && math.isfinite(buffers.BendCompliances[sharedSegIdx]);
                bool currTwistActive = currWSumOk && math.isfinite(buffers.TwistCompliances[sharedSegIdx]);

                if ((!prevBendActive && !prevTwistActive) || (!currBendActive && !currTwistActive))
                {
                    continue;
                }

                // R_rel = R_{k-1}^T * R_k（完全 3x3 回転行列・倍精度クォータニオン乗算経由）
                double3x3 rRel = ComputeRelativeRotationDouble3x3(
                    buffers.BendScratchRefRotations[scratchBase + k - 1],
                    buffers.BendScratchRefRotations[scratchBase + k]);
                double scale = -onePlusGamma * wShared;

                double3 prevMask = new double3(prevBendActive ? 1.0 : 0.0, prevBendActive ? 1.0 : 0.0, prevTwistActive ? 1.0 : 0.0);
                double3 currMask = new double3(currBendActive ? 1.0 : 0.0, currBendActive ? 1.0 : 0.0, currTwistActive ? 1.0 : 0.0);

                // U[k-1]_{ij} = scale * prevMask[i] * R_rel_{ij} * currMask[j]
                double3 col0 = (rRel.c0 * prevMask) * (scale * currMask.x);
                double3 col1 = (rRel.c1 * prevMask) * (scale * currMask.y);
                double3 col2 = (rRel.c2 * prevMask) * (scale * currMask.z);
                double3x3 uBlock = new double3x3(col0, col1, col2);

                buffers.BendScratchUpper[scratchBase + k - 1] = uBlock;
                buffers.BendScratchLower[scratchBase + k] = math.transpose(uBlock);
            }

            // Pass 3: 倍精度 3x3 ブロック Thomas 前進消去（Schur 補行列の反転失敗時は部分コミットせず GS フォールバック）
            bool solverValid = true;
            for (int k = 0; k < segCount; k++)
            {
                double3x3 schur = (k == 0)
                    ? buffers.BendScratchDiag[scratchBase]
                    : buffers.BendScratchDiag[scratchBase + k] - math.mul(buffers.BendScratchLower[scratchBase + k], buffers.BendScratchUpper[scratchBase + k - 1]);
                double3 rhs = (k == 0)
                    ? buffers.BendScratchRhs[scratchBase]
                    : buffers.BendScratchRhs[scratchBase + k] - math.mul(buffers.BendScratchLower[scratchBase + k], buffers.BendScratchRhs[scratchBase + k - 1]);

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

                buffers.BendScratchRhs[scratchBase + k] = rPrime;
                if (k < segCount - 1)
                {
                    double3x3 uPrime = math.mul(schurInv, buffers.BendScratchUpper[scratchBase + k]);
                    if (!IsFiniteDouble3x3(uPrime))
                    {
                        solverValid = false;
                        break;
                    }

                    buffers.BendScratchUpper[scratchBase + k] = uPrime;
                }
                else
                {
                    buffers.BendScratchUpper[scratchBase + k] = double3x3.zero;
                }
            }

            // Pass 4: ブロック後退代入
            if (solverValid)
            {
                for (int k = segCount - 2; k >= 0; k--)
                {
                    double3 sol = buffers.BendScratchRhs[scratchBase + k] - math.mul(buffers.BendScratchUpper[scratchBase + k], buffers.BendScratchRhs[scratchBase + k + 1]);
                    if (!math.all(math.isfinite(sol)))
                    {
                        solverValid = false;
                        break;
                    }

                    buffers.BendScratchRhs[scratchBase + k] = sol;
                }
            }

            // Pass 5a: 全セグメントの合成回転増分 dThetaWorld を事前計算し、状態コミット前に全要素の有限性を検証する
            if (solverValid)
            {
                double3 dLambdaWorldPrev = double3.zero;
                if (rootActive)
                {
                    float3 dLambda0 = (float3)buffers.BendScratchRhs[scratchBase];
                    if (!math.all(math.isfinite(dLambda0)))
                    {
                        solverValid = false;
                    }
                    else
                    {
                        dLambdaWorldPrev = CosseratMath.RotateVectorDouble(buffers.BendScratchRefRotations[scratchBase], buffers.BendScratchRhs[scratchBase]);
                    }
                }

                for (int j = 0; j < segCount && solverValid; j++)
                {
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    double3 dLambdaWorldNext = double3.zero;

                    if (j < jointCount)
                    {
                        float3 dLambdaJoint = (float3)buffers.BendScratchRhs[scratchBase + j + 1];
                        if (!math.all(math.isfinite(dLambdaJoint)))
                        {
                            solverValid = false;
                            break;
                        }

                        dLambdaWorldNext = CosseratMath.RotateVectorDouble(buffers.BendScratchRefRotations[scratchBase + j + 1], buffers.BendScratchRhs[scratchBase + j + 1]);
                    }

                    double wQ = buffers.InvInertias[segIdx];
                    float3 dThetaWorld = wQ > 0.0 ? (float3)(wQ * (dLambdaWorldPrev - dLambdaWorldNext)) : float3.zero;
                    if (!math.all(math.isfinite(dThetaWorld)))
                    {
                        solverValid = false;
                        break;
                    }

                    buffers.BendScratchDeltaThetas[scratchBase + j] = dThetaWorld;
                    dLambdaWorldPrev = dLambdaWorldNext;
                }
            }

            if (!solverValid)
            {
                // 特異・非有限発生時はラグランジュ乗数・姿勢を一切汚染せず、既存 GS 射影へ安全フォールバック
                // （冒頭ガードにより dt > 0 && math.isfinite(dt)（dt != 0）が不変条件のため GS 側の 1.0 / (double)dt はゼロ除算にならない）
                float safeBetaFloat = (float)safeBeta;
                ProjectRootOrientation(ref buffers, rodIndex, qTie, qPrevTie, rootCompliance, safeBetaFloat, dt);
                ProjectBendTwistRootToTip(ref buffers, rodIndex, dt, safeBetaFloat);
                return;
            }

            // Pass 5b: 全検証通過後にのみラグランジュ乗数と各セグメント姿勢を原子的にコミット
            if (rootActive)
            {
                float3 dLambda0 = (float3)buffers.BendScratchRhs[scratchBase];
                if (math.lengthsq(dLambda0) > 0.0f)
                {
                    buffers.LambdaRootOrientation[rodIndex] += dLambda0;
                }
            }

            for (int j = 0; j < segCount; j++)
            {
                int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                if (j < jointCount)
                {
                    float3 dLambdaJoint = (float3)buffers.BendScratchRhs[scratchBase + j + 1];
                    if (math.lengthsq(dLambdaJoint) > 0.0f)
                    {
                        buffers.LambdaBendTwist[segIdx] += dLambdaJoint;
                    }
                }

                float3 dThetaWorld = buffers.BendScratchDeltaThetas[scratchBase + j];
                if (math.lengthsq(dThetaWorld) > 0.0f)
                {
                    quaternion qCurr = CosseratMath.NormalizeQuaternionDoubleToFloat(buffers.Orientations[segIdx]);
                    buffers.Orientations[segIdx] = CosseratMath.IntegrateWorldRotation(qCurr, dThetaWorld);
                }
            }
        }

        internal static double3x3 MakeDiagDouble3x3(double d0, double d1, double d2)
        {
            return new double3x3(
                new double3(d0, 0.0, 0.0),
                new double3(0.0, d1, 0.0),
                new double3(0.0, 0.0, d2));
        }

        internal static double3x3 ComputeRelativeRotationDouble3x3(quaternion qPrevRaw, quaternion qCurrRaw)
        {
            double4 qPrev = CosseratMath.NormalizeQuatD((double4)qPrevRaw.value);
            double4 qCurr = CosseratMath.NormalizeQuatD((double4)qCurrRaw.value);
            double4 qRel = CosseratMath.NormalizeQuatD(CosseratMath.MulQuatD(CosseratMath.ConjQuatD(qPrev), qCurr));
            return QuaternionDoubleToDouble3x3(qRel);
        }

        internal static double3x3 QuaternionToDouble3x3(quaternion qRaw)
        {
            double4 q = CosseratMath.NormalizeQuatD((double4)qRaw.value);
            return QuaternionDoubleToDouble3x3(q);
        }

        private static double3x3 QuaternionDoubleToDouble3x3(double4 q)
        {
            double x = q.x;
            double y = q.y;
            double z = q.z;
            double w = q.w;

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

        internal static bool IsFiniteDouble3x3(in double3x3 m)
        {
            return math.all(math.isfinite(m.c0)) &&
                   math.all(math.isfinite(m.c1)) &&
                   math.all(math.isfinite(m.c2));
        }

        internal static bool TryInvertDouble3x3(in double3x3 m, out double3x3 inv)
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
        /// <remarks>
        /// 事前条件: 本メソッド内部には <c>dt &lt;= 0</c> ガードがなく <c>1.0 / (double)dt</c> を直接評価するため、
        /// 呼び出し側が <c>dt &gt; 0.0f &amp;&amp; math.isfinite(dt)</c>（<c>dt != 0.0f</c>）を満たすこと。
        /// <see cref="SolveBendTwistAndRootTridiagonal"/> からの GS フォールバック経路では冒頭ガードによりこの不変条件が保証される。
        /// </remarks>
        public static void ProjectBendTwistRootToTip(
            PonytailState state,
            int rodIndex,
            float dt,
            float dampingBeta)
        {
            ValidateRodBendTwistCompliances(state, rodIndex);
            PonytailStateBuffers buffers = state.AsBuffers();
            ProjectBendTwistRootToTip(ref buffers, rodIndex, dt, dampingBeta);
        }

        internal static void ProjectBendTwistRootToTip(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            float dt,
            float dampingBeta)
        {
            float segmentLength = buffers.SegmentLength;
            double invDt = 1.0 / (double)dt;
            double invDtSq = invDt * invDt;
            double gamma = math.max(0.0, (double)dampingBeta) * invDt;

            int jointCount = buffers.SegmentsPerRod - 1;
            for (int j = 0; j < jointCount; j++)
            {
                int segA = buffers.GetSegmentIndex(rodIndex, j);
                int segB = segA + 1;

                float alphaBend = buffers.BendCompliances[segA];
                float alphaTwist = buffers.TwistCompliances[segA];
                bool hasBend = math.isfinite(alphaBend);
                bool hasTwist = math.isfinite(alphaTwist);

                if (!hasBend && !hasTwist)
                {
                    continue;
                }

                double wA = buffers.InvInertias[segA];
                double wB = buffers.InvInertias[segB];
                double wSum = wA + wB;
                if (wSum <= DenomEpsilon)
                {
                    continue;
                }

                quaternion qA = buffers.Orientations[segA];
                quaternion qB = buffers.Orientations[segB];
                float3 restDarboux = buffers.RestDarboux[segA];

                float3 c = CosseratMath.ComputeDarbouxError(qA, qB, segmentLength, restDarboux);
                float3 cPrev = gamma > 0.0
                    ? CosseratMath.ComputeDarbouxError(buffers.PrevOrientations[segA], buffers.PrevOrientations[segB], segmentLength, restDarboux)
                    : c;

                double3 cD = (double3)c;
                double3 cPrevD = (double3)cPrev;
                double3 lambdaD = (double3)buffers.LambdaBendTwist[segA];
                double3 dLambdaLocD = double3.zero;
                double effectiveW = (1.0 + gamma) * wSum;

                if (hasBend)
                {
                    double safeAlphaBend = math.max(0.0, (double)alphaBend);
                    double alphaTildeBend = safeAlphaBend * invDtSq;
                    double denomBend = effectiveW + alphaTildeBend;
                    if (denomBend > DenomEpsilon)
                    {
                        dLambdaLocD.x = -(cD.x + alphaTildeBend * lambdaD.x + gamma * (cD.x - cPrevD.x)) / denomBend;
                        dLambdaLocD.y = -(cD.y + alphaTildeBend * lambdaD.y + gamma * (cD.y - cPrevD.y)) / denomBend;
                    }
                }

                if (hasTwist)
                {
                    double safeAlphaTwist = math.max(0.0, (double)alphaTwist);
                    double alphaTildeTwist = safeAlphaTwist * invDtSq;
                    double denomTwist = effectiveW + alphaTildeTwist;
                    if (denomTwist > DenomEpsilon)
                    {
                        dLambdaLocD.z = -(cD.z + alphaTildeTwist * lambdaD.z + gamma * (cD.z - cPrevD.z)) / denomTwist;
                    }
                }

                if (math.lengthsq(dLambdaLocD) <= 0.0)
                {
                    continue;
                }

                buffers.LambdaBendTwist[segA] = (float3)(lambdaD + dLambdaLocD);

                double3 dLambdaWorldD = CosseratMath.RotateVectorDouble(qA, dLambdaLocD);
                if (wA > 0.0)
                {
                    buffers.Orientations[segA] = CosseratMath.IntegrateWorldRotation(qA, (float3)(-wA * dLambdaWorldD));
                }

                if (wB > 0.0)
                {
                    buffers.Orientations[segB] = CosseratMath.IntegrateWorldRotation(qB, (float3)(wB * dLambdaWorldD));
                }
            }
        }

        /// <summary>
        /// 根元固定端（Clamped Cantilever）：曲げ剛性と独立に、第0セグメント姿勢を極小コンプライアンスで TieFrame へ拘束する。
        /// 拘束無効化は <see cref="float.PositiveInfinity"/> が明示指定された場合のみとし、
        /// NaN / -Infinity は例外を送出、有限の負値は符号反転発散を防ぐため 0 へ安全クランプする。
        /// </summary>
        /// <remarks>
        /// 事前条件: 本メソッド内部には <c>dt &lt;= 0</c> ガードがなく <c>1.0 / (double)dt</c> を直接評価するため、
        /// 呼び出し側が <c>dt &gt; 0.0f &amp;&amp; math.isfinite(dt)</c>（<c>dt != 0.0f</c>）を満たすこと。
        /// <see cref="SolveBendTwistAndRootTridiagonal"/> からの GS フォールバック経路では冒頭ガードによりこの不変条件が保証される。
        /// </remarks>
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

            PonytailStateBuffers buffers = state.AsBuffers();
            ProjectRootOrientation(ref buffers, rodIndex, targetRotation, prevTargetRotation, compliance, dampingBeta, dt);
        }

        internal static void ProjectRootOrientation(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            quaternion targetRotation,
            quaternion prevTargetRotation,
            float compliance,
            float dampingBeta,
            float dt)
        {
            if (!math.isfinite(compliance))
            {
                return;
            }

            int seg0 = buffers.GetSegmentIndex(rodIndex, 0);
            double wQ = buffers.InvInertias[seg0];
            if (wQ <= DenomEpsilon)
            {
                return;
            }

            double safeCompliance = math.max(0.0, (double)compliance);
            double invDt = 1.0 / (double)dt;
            double alphaTilde = safeCompliance * invDt * invDt;
            double gamma = math.max(0.0, (double)dampingBeta) * invDt;
            double denom = (1.0 + gamma) * wQ + alphaTilde;
            if (denom <= DenomEpsilon)
            {
                return;
            }

            quaternion qTie = CosseratMath.NormalizeQuaternionDoubleToFloat(targetRotation);
            quaternion q0 = buffers.Orientations[seg0];
            float3 c = CosseratMath.ComputeDarbouxError(qTie, q0, 0.0f, float3.zero);
            float3 cPrev = gamma > 0.0
                ? CosseratMath.ComputeDarbouxError(prevTargetRotation, buffers.PrevOrientations[seg0], 0.0f, float3.zero)
                : c;

            double3 cD = (double3)c;
            double3 cPrevD = (double3)cPrev;
            double3 lambdaD = (double3)buffers.LambdaRootOrientation[rodIndex];
            double3 dLambdaLocD = -(cD + alphaTilde * lambdaD + gamma * (cD - cPrevD)) / denom;
            buffers.LambdaRootOrientation[rodIndex] = (float3)(lambdaD + dLambdaLocD);

            double3 dThetaWorldD = wQ * CosseratMath.RotateVectorDouble(qTie, dLambdaLocD);
            buffers.Orientations[seg0] = CosseratMath.IntegrateWorldRotation(q0, (float3)dThetaWorldD);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（純粋幾何・簡易版）: Root-to-Tip 順で全セグメント長を自然長 l へ一致させる。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        /// <remarks>
        /// 警告: 本オーバーロードは <see cref="StrictDistanceProjectionResult"/> を返さないため、
        /// 到達不能な固定 <c>nodeB</c> 区間を含む場合の残存長さ違反（<see cref="StrictDistanceProjectionResult.LengthSatisfied"/> == false）を検知できない。
        /// 固定節点を含む経路や残存誤差の検証が必要な呼び出し側では、
        /// <see cref="ProjectDistanceStrictRootToTip(PonytailState, int, in BodySdfRigPair, in SolverConfig, float, float, out StrictDistanceProjectionResult)"/> を使用すること。
        /// </remarks>
        public static bool ProjectDistanceStrictRootToTip(PonytailState state, int rodIndex)
        {
            return ProjectDistanceStrictRootToTip(
                state,
                rodIndex,
                BodySdfRigPair.Empty,
                SolverConfig.Default,
                0.0f,
                1.0f,
                out _);
        }

        /// <summary>
        /// 厳格非伸縮性ポリッシュ（互換用・結果破棄オーバーロード）。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        /// <remarks>
        /// 警告（API フットガン防止）: 本オーバーロードは内部で <c>out _</c> により <see cref="StrictDistanceProjectionResult"/> を破棄するため、
        /// 固定アンカー埋没による残存 SDF 貫通（<see cref="StrictDistanceProjectionResult.SdfSatisfied"/> == false）や
        /// 到達不能固定区間による残存長さ違反（<see cref="StrictDistanceProjectionResult.LengthSatisfied"/> == false）を握り潰す恐れがある。
        /// 新規コード・ソルバー本体・SDF ガード検証では、必ず
        /// <see cref="ProjectDistanceStrictRootToTip(PonytailState, int, in BodySdfRigPair, in SolverConfig, float, float, out StrictDistanceProjectionResult)"/>
        /// を呼び出し、<c>result</c> を明示確認すること。
        /// </remarks>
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
        /// 厳格非伸縮性ポリッシュ（推奨・実測検証結果返却オーバーロード）:
        /// 大せん断・急旋回・衝突押し出し後に残る |xB - xA| != l の伸びを Root-to-Tip 順で厳密に除去する。
        /// 固定粒子（InvMass <= 0）でロッドをサブチェーン分解し、
        /// - 自由先頭/自由末尾サブチェーン: rigidLift で可動アンカーも持ち上げた場合に前区間を再整合する。
        /// - 両端固定サブチェーン: 終端2区間を2球交線円（SDF ガード付き）で同時確定し、固定 nodeB 区間長を壊さない。
        /// 関数末尾で全セグメント長および可動節点 SDF 貫通を実測検証し、<paramref name="result"/> に残存違反を返す。
        /// 姿勢クォータニオン q は更新しないため、固定端（ProjectRootOrientation）やねじれ解を乱さない。
        /// 少なくとも1粒子が実際に位置更新された場合のみ true を返す。
        /// </summary>
        /// <remarks>
        /// 本関数末尾の <paramref name="result"/> 検証スコープは「全セグメント長（許容 <c>StrictFinalLengthVerifyRelTolerance = 1e-4</c>）」と
        /// 「可動節点の Body SDF 貫通（許容 <c>StrictFinalSdfVerifyToleranceMeters = 1e-4 m</c>）」に限定される。
        /// セグメント中点 SDF・Stage 2 動的球・ロッド間反発を含む最終状態 4 制約共存の検証は、
        /// 上位 <see cref="PonytailSolver"/> / <see cref="PonytailSubstepBurstJob"/> の <c>MeasureFinalViolations</c> 側で補完される前提。
        /// </remarks>
        public static bool ProjectDistanceStrictRootToTip(
            PonytailState state,
            int rodIndex,
            in BodySdfRigPair bodySdfRigPair,
            in SolverConfig config,
            float prevTau,
            float currTau,
            out StrictDistanceProjectionResult result)
        {
            PonytailStateBuffers buffers = state.AsBuffers();
            EvaluatedBodySdfRig evaluatedRig = BodySdfEvaluator.Precompute(in bodySdfRigPair, prevTau, currTau);
            return ProjectDistanceStrictRootToTip(
                ref buffers,
                rodIndex,
                in evaluatedRig,
                in config,
                out result);
        }

        internal static bool ProjectDistanceStrictRootToTip(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            in EvaluatedBodySdfRig evaluatedSdfRig,
            in SolverConfig config,
            out StrictDistanceProjectionResult result)
        {
            result = default;
            float segmentLength = buffers.SegmentLength;
            if (segmentLength <= 0.0f || !math.isfinite(segmentLength))
            {
                result.LengthSatisfied = true;
                result.SdfSatisfied = true;
                return false;
            }

            bool hasSdf = evaluatedSdfRig.PrimitiveCount > 0;
            float clearance = math.max(0.0f, config.BodySurfaceClearanceMeters);
            float tol = StrictDistanceToleranceRatio * segmentLength;
            bool anyMoved = false;

            int firstFixed = FindNextFixedNode(ref buffers, rodIndex, 0);

            if (firstFixed < 0)
            {
                // Case A: 固定節点なし（全区間可動）
                bool anyAnchorShifted = false;
                for (int j = 0; j < buffers.SegmentsPerRod; j++)
                {
                    int nodeA = buffers.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(buffers.Orientations[segIdx]);
                    float contactMargin = buffers.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeA],
                            buffers.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMargin,
                            out float3 xBNew,
                            out float3 rigidLift))
                    {
                        if (math.lengthsq(rigidLift) > 0.0f)
                        {
                            buffers.Positions[nodeA] = buffers.Positions[nodeA] + rigidLift;
                            buffers.Positions[nodeB] = xBNew + rigidLift;
                            anyAnchorShifted = true;
                        }
                        else
                        {
                            buffers.Positions[nodeB] = xBNew;
                        }

                        anyMoved = true;
                    }
                }

                if (anyAnchorShifted)
                {
                    ReconcileFreeSubchainAfterRigidLift(
                        ref buffers,
                        rodIndex,
                        startLocalNode: 0,
                        endLocalNode: buffers.SegmentsPerRod,
                        anchorAtStartFixed: false,
                        segmentLength,
                        tol,
                        hasSdf,
                        in evaluatedSdfRig,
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
                        int nodeA = buffers.GetNodeIndex(rodIndex, j);
                        int nodeB = nodeA + 1;
                        int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                        float3 fallbackDir = -CosseratMath.Director3(buffers.Orientations[segIdx]);
                        float contactMargin = buffers.CollisionRadii[nodeA] + clearance;
                        bool canShiftB = j < firstFixed - 1;

                        if (ProjectEndpointOntoSphereWithSdfGuard(
                                buffers.Positions[nodeB],
                                buffers.Positions[nodeA],
                                fallbackDir,
                                segmentLength,
                                tol,
                                hasSdf,
                                in evaluatedSdfRig,
                                contactMargin,
                                out float3 xANew,
                                out float3 rigidLift))
                        {
                            if (canShiftB && math.lengthsq(rigidLift) > 0.0f)
                            {
                                buffers.Positions[nodeB] = buffers.Positions[nodeB] + rigidLift;
                                buffers.Positions[nodeA] = xANew + rigidLift;
                                headAnchorShifted = true;
                            }
                            else
                            {
                                buffers.Positions[nodeA] = xANew;
                            }

                            anyMoved = true;
                        }
                    }

                    if (headAnchorShifted)
                    {
                        for (int j = firstFixed - 1; j >= 0; j--)
                        {
                            int nodeA = buffers.GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = -CosseratMath.Director3(buffers.Orientations[segIdx]);
                            float contactMargin = buffers.CollisionRadii[nodeA] + clearance;

                            if (ProjectEndpointOntoSphereWithSdfGuard(
                                    buffers.Positions[nodeB],
                                    buffers.Positions[nodeA],
                                    fallbackDir,
                                    segmentLength,
                                    tol,
                                    hasSdf,
                                    in evaluatedSdfRig,
                                    contactMargin,
                                    out float3 xANew,
                                    out _))
                            {
                                buffers.Positions[nodeA] = xANew;
                                anyMoved = true;
                            }
                        }
                    }
                }

                // 固定節点以降のサブチェーンを順次解決
                int segStart = firstFixed;
                while (segStart < buffers.SegmentsPerRod)
                {
                    int nextFixed = FindNextFixedNode(ref buffers, rodIndex, segStart + 1);
                    if (nextFixed < 0)
                    {
                        // 自由末尾サブチェーン [segStart .. SegmentsPerRod]
                        bool tailAnchorShifted = false;
                        for (int j = segStart; j < buffers.SegmentsPerRod; j++)
                        {
                            int nodeA = buffers.GetNodeIndex(rodIndex, j);
                            int nodeB = nodeA + 1;
                            float wA = buffers.InvMasses[nodeA];
                            int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                            float3 fallbackDir = CosseratMath.Director3(buffers.Orientations[segIdx]);
                            float contactMargin = buffers.CollisionRadii[nodeB] + clearance;

                            if (ProjectEndpointOntoSphereWithSdfGuard(
                                    buffers.Positions[nodeA],
                                    buffers.Positions[nodeB],
                                    fallbackDir,
                                    segmentLength,
                                    tol,
                                    hasSdf,
                                    in evaluatedSdfRig,
                                    contactMargin,
                                    out float3 xBNew,
                                    out float3 rigidLift))
                            {
                                if (wA > 0.0f && math.lengthsq(rigidLift) > 0.0f)
                                {
                                    buffers.Positions[nodeA] = buffers.Positions[nodeA] + rigidLift;
                                    buffers.Positions[nodeB] = xBNew + rigidLift;
                                    tailAnchorShifted = true;
                                }
                                else
                                {
                                    buffers.Positions[nodeB] = xBNew;
                                }

                                anyMoved = true;
                            }
                        }

                        if (tailAnchorShifted)
                        {
                            ReconcileFreeSubchainAfterRigidLift(
                                ref buffers,
                                rodIndex,
                                startLocalNode: segStart,
                                endLocalNode: buffers.SegmentsPerRod,
                                anchorAtStartFixed: true,
                                segmentLength,
                                tol,
                                hasSdf,
                                in evaluatedSdfRig,
                                clearance,
                                ref anyMoved);
                        }

                        break;
                    }

                    int span = nextFixed - segStart;
                    if (span >= 2)
                    {
                        SolveTwoEndFixedSubchain(
                            ref buffers,
                            rodIndex,
                            segStart,
                            nextFixed,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            clearance,
                            ref anyMoved);
                    }

                    segStart = nextFixed;
                }
            }

            // 関数末尾の実測最終検証（全セグメント長＋可動節点 SDF 貫通。中点 SDF・動的球は上位 MeasureFinalViolations 側で補完）
            double maxSegRelErrD = 0.0;
            double totalLenD = 0.0;
            double segLenD = segmentLength;
            bool finiteLen = true;
            for (int j = 0; j < buffers.SegmentsPerRod; j++)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double dist = math.length((double3)buffers.Positions[nodeB] - (double3)buffers.Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    finiteLen = false;
                    maxSegRelErrD = double.PositiveInfinity;
                    break;
                }

                double segRelErr = math.abs(dist - segLenD) / segLenD;
                maxSegRelErrD = math.max(maxSegRelErrD, segRelErr);
                totalLenD += dist;
            }

            double expectedTotalD = segLenD * buffers.SegmentsPerRod;
            double totalRelErrD = finiteLen && expectedTotalD > 0.0
                ? math.abs(totalLenD - expectedTotalD) / expectedTotalD
                : double.PositiveInfinity;
            float maxSegRelErr = (float)maxSegRelErrD;
            float totalRelErr = (float)totalRelErrD;

            float maxSdfPen = 0.0f;
            if (hasSdf)
            {
                for (int i = 0; i < buffers.NodesPerRod; i++)
                {
                    int nodeIdx = buffers.GetNodeIndex(rodIndex, i);
                    if (buffers.InvMasses[nodeIdx] <= 0.0f)
                    {
                        continue;
                    }

                    float contactMargin = buffers.CollisionRadii[nodeIdx] + clearance;
                    float d = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, buffers.Positions[nodeIdx]);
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

        private static int FindNextFixedNode(ref PonytailStateBuffers buffers, int rodIndex, int startLocalNode)
        {
            for (int i = startLocalNode; i < buffers.NodesPerRod; i++)
            {
                if (buffers.InvMasses[buffers.GetNodeIndex(rodIndex, i)] <= 0.0f)
                {
                    return i;
                }
            }

            return -1;
        }

        private static void ReconcileFreeSubchainAfterRigidLift(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            int startLocalNode,
            int endLocalNode,
            bool anchorAtStartFixed,
            float segmentLength,
            float tol,
            bool hasSdf,
            in EvaluatedBodySdfRig evaluatedSdfRig,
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
                    int nodeA = buffers.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(buffers.Orientations[segIdx]);
                    float contactMargin = buffers.CollisionRadii[nodeA] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeB],
                            buffers.Positions[nodeA],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        buffers.Positions[nodeA] = xANew;
                        anyMoved = true;
                    }
                }

                // Root-to-Tip（剛体リフトなし: 固定アンカー startLocalNode を壊さず全区間長を確定）
                for (int j = startLocalNode; j < endLocalNode; j++)
                {
                    int nodeA = buffers.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(buffers.Orientations[segIdx]);
                    float contactMargin = buffers.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeA],
                            buffers.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        buffers.Positions[nodeB] = xBNew;
                        anyMoved = true;
                    }
                }

                float maxSegErr = MeasureSubchainMaxSegmentError(ref buffers, rodIndex, startLocalNode, endLocalNode, segmentLength);
                float maxSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(ref buffers, rodIndex, firstMovableNode, endLocalNode, in evaluatedSdfRig, clearance)
                    : 0.0f;

                if (maxSegErr <= convergeSegTol && (!hasSdf || maxSdfPen <= StrictFinalSdfVerifyToleranceMeters))
                {
                    break;
                }
            }
        }

        private static void SolveTwoEndFixedSubchain(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            int startLocal,
            int endLocal,
            float segmentLength,
            float tol,
            bool hasSdf,
            in EvaluatedBodySdfRig evaluatedSdfRig,
            float clearance,
            ref bool anyMoved)
        {
            int span = endLocal - startLocal;
            float convergeSegTol = StrictFabrikConvergeRelTolerance * segmentLength;

            if (span == 2)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, startLocal);
                int nodeM = nodeA + 1;
                int nodeB = nodeM + 1;
                int segIdx = buffers.GetSegmentIndex(rodIndex, startLocal);
                float3 fallbackDir = CosseratMath.Director3(buffers.Orientations[segIdx]);
                float contactMargin = buffers.CollisionRadii[nodeM] + clearance;

                if (ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                        buffers.Positions[nodeA],
                        buffers.Positions[nodeB],
                        buffers.Positions[nodeM],
                        fallbackDir,
                        segmentLength,
                        tol,
                        hasSdf,
                        in evaluatedSdfRig,
                        contactMargin,
                        out float3 midNew))
                {
                    buffers.Positions[nodeM] = midNew;
                    anyMoved = true;
                }

                return;
            }

            int startNodeIdx = buffers.GetNodeIndex(rodIndex, startLocal);
            int endNodeIdx = buffers.GetNodeIndex(rodIndex, endLocal);

            for (int fabrikIter = 0; fabrikIter < MaxFixedSubchainFabrikIterations; fabrikIter++)
            {
                bool iterMoved = false;

                // 共線停滞脱出（到達可能かつ内部節点が端点直線上に潰れている場合のみ微小摂動）
                if (fabrikIter > 0)
                {
                    double3 startPos = (double3)buffers.Positions[startNodeIdx];
                    double3 endPos = (double3)buffers.Positions[endNodeIdx];
                    double3 ab = endPos - startPos;
                    double distAB = math.length(ab);
                    if (distAB < (double)span * (double)segmentLength - (double)tol)
                    {
                        double3 axis = distAB > 1.0e-6 ? ab / distAB : new double3(0.0, 0.0, 1.0);
                        double maxPerp = 0.0;
                        for (int i = startLocal + 1; i < endLocal; i++)
                        {
                            double3 rel = (double3)buffers.Positions[buffers.GetNodeIndex(rodIndex, i)] - startPos;
                            double3 perp = rel - math.dot(rel, axis) * axis;
                            maxPerp = math.max(maxPerp, math.length(perp));
                        }

                        if (maxPerp < 1.0e-4 * (double)segmentLength)
                        {
                            int midLocal = startLocal + (span / 2);
                            int midIdx = buffers.GetNodeIndex(rodIndex, midLocal);
                            double3 nudgeRef = new double3(0.0, 1.0, 0.0);
                            if (hasSdf)
                            {
                                SdfSample sample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, buffers.Positions[midIdx]);
                                double3 sn = (double3)sample.Normal;
                                if (math.all(math.isfinite(sn)) && math.lengthsq(sn) > 0.25)
                                {
                                    nudgeRef = sn;
                                }
                            }

                            double3 nudgeDir = nudgeRef - math.dot(nudgeRef, axis) * axis;
                            if (math.lengthsq(nudgeDir) <= (double)ParallelNormalToleranceSq)
                            {
                                double3 altRef = math.abs(axis.y) < 0.9
                                    ? new double3(0.0, 1.0, 0.0)
                                    : new double3(1.0, 0.0, 0.0);
                                nudgeDir = math.cross(axis, altRef);
                            }

                            nudgeDir = CosseratMath.NormalizeVec3D(nudgeDir, new double3(0.0, 1.0, 0.0));
                            buffers.Positions[midIdx] = (float3)((double3)buffers.Positions[midIdx] + nudgeDir * (0.05 * (double)segmentLength));
                            iterMoved = true;
                            anyMoved = true;
                        }
                    }
                }

                // Step 1: Tip-to-Root（固定終端 endLocal をアンカーに可動 nodeA を球面射影）
                for (int j = endLocal - 1; j >= startLocal + 1; j--)
                {
                    int nodeA = buffers.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = -CosseratMath.Director3(buffers.Orientations[segIdx]);
                    float contactMargin = buffers.CollisionRadii[nodeA] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeB],
                            buffers.Positions[nodeA],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMargin,
                            out float3 xANew,
                            out _))
                    {
                        buffers.Positions[nodeA] = xANew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 2: Root-to-Tip（終端2区間を除く全区間）
                for (int j = startLocal; j <= endLocal - 3; j++)
                {
                    int nodeA = buffers.GetNodeIndex(rodIndex, j);
                    int nodeB = nodeA + 1;
                    int segIdx = buffers.GetSegmentIndex(rodIndex, j);
                    float3 fallbackDir = CosseratMath.Director3(buffers.Orientations[segIdx]);
                    float contactMargin = buffers.CollisionRadii[nodeB] + clearance;

                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeA],
                            buffers.Positions[nodeB],
                            fallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMargin,
                            out float3 xBNew,
                            out _))
                    {
                        buffers.Positions[nodeB] = xBNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 3: 終端2区間 (endLocal-2, endLocal-1, endLocal) を同時整合（固定 nodeB 区間長を壊さない）
                int nodeC = buffers.GetNodeIndex(rodIndex, endLocal - 2);
                int nodeM = nodeC + 1;
                int nodeBEnd = nodeM + 1;
                int segCloseIdx = buffers.GetSegmentIndex(rodIndex, endLocal - 2);
                float3 closeFallbackDir = CosseratMath.Director3(buffers.Orientations[segCloseIdx]);
                float contactMarginM = buffers.CollisionRadii[nodeM] + clearance;
                double dCB = math.length((double3)buffers.Positions[nodeBEnd] - (double3)buffers.Positions[nodeC]);

                if (dCB <= 2.0 * (double)segmentLength + (double)tol)
                {
                    if (ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
                            buffers.Positions[nodeC],
                            buffers.Positions[nodeBEnd],
                            buffers.Positions[nodeM],
                            closeFallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMarginM,
                            out float3 mNew))
                    {
                        buffers.Positions[nodeM] = mNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }
                else
                {
                    if (ProjectEndpointOntoSphereWithSdfGuard(
                            buffers.Positions[nodeC],
                            buffers.Positions[nodeM],
                            closeFallbackDir,
                            segmentLength,
                            tol,
                            hasSdf,
                            in evaluatedSdfRig,
                            contactMarginM,
                            out float3 xMNew,
                            out _))
                    {
                        buffers.Positions[nodeM] = xMNew;
                        iterMoved = true;
                        anyMoved = true;
                    }
                }

                // Step 4: サブチェーン全区間（固定終端区間を含む）の実測残存誤差・SDF 貫通を確認
                float maxSubSegErr = MeasureSubchainMaxSegmentError(ref buffers, rodIndex, startLocal, endLocal, segmentLength);
                float maxSubSdfPen = hasSdf
                    ? MeasureSubchainMaxMovableSdfPenetration(ref buffers, rodIndex, startLocal + 1, endLocal - 1, in evaluatedSdfRig, clearance)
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
            ref PonytailStateBuffers buffers,
            int rodIndex,
            int startLocalNode,
            int endLocalNode,
            float segmentLength)
        {
            double maxErr = 0.0;
            double segLenD = segmentLength;
            for (int j = startLocalNode; j < endLocalNode; j++)
            {
                int nodeA = buffers.GetNodeIndex(rodIndex, j);
                int nodeB = nodeA + 1;
                double dist = math.length((double3)buffers.Positions[nodeB] - (double3)buffers.Positions[nodeA]);
                if (!math.isfinite(dist))
                {
                    return float.PositiveInfinity;
                }

                maxErr = math.max(maxErr, math.abs(dist - segLenD));
            }

            return (float)maxErr;
        }

        private static float MeasureSubchainMaxMovableSdfPenetration(
            ref PonytailStateBuffers buffers,
            int rodIndex,
            int firstLocalNode,
            int lastLocalNode,
            in EvaluatedBodySdfRig evaluatedSdfRig,
            float clearance)
        {
            float maxPen = 0.0f;
            for (int i = firstLocalNode; i <= lastLocalNode; i++)
            {
                int nodeIdx = buffers.GetNodeIndex(rodIndex, i);
                if (buffers.InvMasses[nodeIdx] <= 0.0f)
                {
                    continue;
                }

                float contactMargin = buffers.CollisionRadii[nodeIdx] + clearance;
                float d = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, buffers.Positions[nodeIdx]);
                if (!math.isfinite(d))
                {
                    return float.PositiveInfinity;
                }

                maxPen = math.max(maxPen, contactMargin - d);
            }

            return maxPen;
        }

        internal static bool ProjectMiddleNodeOntoTwoSphereCircleWithSdfGuard(
            float3 posA,
            float3 posB,
            float3 currentMid,
            float3 fallbackDir,
            float segmentLength,
            float tol,
            bool hasSdf,
            in EvaluatedBodySdfRig evaluatedSdfRig,
            float contactMargin,
            out float3 newMid)
        {
            double3 posAD = (double3)posA;
            double3 posBD = (double3)posB;
            double3 currentMidD = (double3)currentMid;
            double3 fallbackDirD = (double3)fallbackDir;
            double segLenD = segmentLength;
            double tolD = tol;
            double contactMarginD = contactMargin;

            double3 ab = posBD - posAD;
            double dAB = math.length(ab);

            if (dAB <= 1.0e-6)
            {
                return ProjectEndpointOntoSphereWithSdfGuard(
                    posA,
                    currentMid,
                    fallbackDir,
                    segmentLength,
                    tol,
                    hasSdf,
                    in evaluatedSdfRig,
                    contactMargin,
                    out newMid,
                    out _);
            }

            double3 mid = 0.5 * (posAD + posBD);
            if (dAB >= 2.0 * segLenD - 1.0e-7)
            {
                newMid = (float3)mid;
                return math.lengthsq(mid - currentMidD) > 1.0e-14;
            }

            double dCurrA = math.length(currentMidD - posAD);
            double dCurrB = math.length(currentMidD - posBD);
            bool lengthsOk = math.abs(dCurrA - segLenD) <= tolD && math.abs(dCurrB - segLenD) <= tolD;
            if (lengthsOk)
            {
                if (!hasSdf)
                {
                    newMid = currentMid;
                    return false;
                }

                double dCurrSdf = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, currentMid);
                if (!math.isfinite(dCurrSdf) || dCurrSdf >= contactMarginD)
                {
                    newMid = currentMid;
                    return false;
                }
            }

            double3 axis = ab / dAB;
            double circleRadius = math.sqrt(math.max(0.0, segLenD * segLenD - 0.25 * dAB * dAB));

            double3 rel = currentMidD - mid;
            double3 perp = rel - math.dot(rel, axis) * axis;
            double3 u;
            if (math.lengthsq(perp) > (double)ParallelNormalToleranceSq)
            {
                u = perp / math.length(perp);
            }
            else
            {
                double3 refVec = fallbackDirD;
                if (hasSdf)
                {
                    SdfSample midSample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)mid);
                    double3 midN = (double3)midSample.Normal;
                    double3 nMidPerp = midN - math.dot(midN, axis) * axis;
                    if (math.all(math.isfinite(nMidPerp)) && math.lengthsq(nMidPerp) > (double)ParallelNormalToleranceSq)
                    {
                        refVec = nMidPerp;
                    }
                }

                double3 refPerp = refVec - math.dot(refVec, axis) * axis;
                if (math.lengthsq(refPerp) > (double)ParallelNormalToleranceSq)
                {
                    u = refPerp / math.length(refPerp);
                }
                else
                {
                    double3 alt = math.abs(axis.y) < 0.9
                        ? new double3(0.0, 1.0, 0.0)
                        : new double3(1.0, 0.0, 0.0);
                    double3 cAlt = math.cross(axis, alt);
                    u = cAlt / math.length(cAlt);
                }
            }

            double3 newMidD = mid + u * circleRadius;

            if (hasSdf)
            {
                double dCheck = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newMidD);
                if (math.isfinite(dCheck) && dCheck < contactMarginD)
                {
                    for (int guardIter = 0; guardIter < MaxSdfGuardIterations; guardIter++)
                    {
                        SdfSample sample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)newMidD);
                        double pen = contactMarginD - (double)sample.Distance;
                        if (pen <= 0.0 || !math.isfinite(pen))
                        {
                            break;
                        }

                        double3 n = CosseratMath.NormalizeVec3D((double3)sample.Normal, new double3(0.0, 1.0, 0.0));
                        double3 nPerp = n - math.dot(n, axis) * axis;
                        double nPerpLen = math.length(nPerp);
                        if (circleRadius <= 1.0e-6 || nPerpLen <= 1.0e-5)
                        {
                            break;
                        }

                        double3 nUnit = nPerp / nPerpLen;
                        double3 curU = CosseratMath.NormalizeVec3D(newMidD - mid, u);
                        double c = math.dot(curU, nUnit);
                        double cTarget = c + pen / (circleRadius * nPerpLen);

                        if (cTarget >= 1.0)
                        {
                            newMidD = mid + nUnit * circleRadius;
                        }
                        else
                        {
                            double3 t = curU - c * nUnit;
                            if (math.lengthsq(t) <= (double)ParallelNormalToleranceSq)
                            {
                                t = math.cross(axis, nUnit);
                            }

                            t = CosseratMath.NormalizeVec3D(t, new double3(1.0, 0.0, 0.0));
                            double sinTerm = math.sqrt(math.max(0.0, 1.0 - cTarget * cTarget));
                            double3 dirRaw = cTarget * nUnit + sinTerm * t;
                            double3 dirNew = dirRaw / math.length(dirRaw);
                            newMidD = mid + dirNew * circleRadius;
                        }

                        dCheck = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newMidD);
                        if (!math.isfinite(dCheck) || dCheck >= contactMarginD)
                        {
                            break;
                        }
                    }

                    // 円周上の mid 法線極点候補とも比較して SDF 距離が最大の点を採用
                    if (math.isfinite(dCheck) && dCheck < contactMarginD)
                    {
                        SdfSample midSample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)mid);
                        double3 nMid = CosseratMath.NormalizeVec3D((double3)midSample.Normal, double3.zero);
                        double3 nMidPerp = nMid - math.dot(nMid, axis) * axis;
                        if (math.lengthsq(nMidPerp) > (double)ParallelNormalToleranceSq)
                        {
                            double3 poleMid = mid + (nMidPerp / math.length(nMidPerp)) * circleRadius;
                            double dPoleMid = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)poleMid);
                            if (math.isfinite(dPoleMid) && dPoleMid > dCheck)
                            {
                                newMidD = poleMid;
                            }
                        }
                    }
                }
            }

            newMid = (float3)newMidD;
            return !lengthsOk || math.lengthsq(newMidD - currentMidD) > 1.0e-14;
        }

        internal static bool ProjectEndpointOntoSphereWithSdfGuard(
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
            EvaluatedBodySdfRig evaluatedRig = hasSdf
                ? BodySdfEvaluator.Precompute(in bodySdfRigPair, prevTau, currTau)
                : default;
            return ProjectEndpointOntoSphereWithSdfGuard(
                anchorPos,
                currentPos,
                fallbackDir,
                segmentLength,
                tol,
                hasSdf,
                in evaluatedRig,
                contactMargin,
                out newPos,
                out rigidLift);
        }

        internal static bool ProjectEndpointOntoSphereWithSdfGuard(
            float3 anchorPos,
            float3 currentPos,
            float3 fallbackDir,
            float segmentLength,
            float tol,
            bool hasSdf,
            in EvaluatedBodySdfRig evaluatedSdfRig,
            float contactMargin,
            out float3 newPos,
            out float3 rigidLift)
        {
            double3 anchorPosD = (double3)anchorPos;
            double3 currentPosD = (double3)currentPos;
            double3 fallbackDirD = (double3)fallbackDir;
            double segLenD = segmentLength;
            double tolD = tol;
            double contactMarginD = contactMargin;

            rigidLift = float3.zero;
            double3 delta = currentPosD - anchorPosD;
            double distSq = math.lengthsq(delta);

            bool modified = false;
            double3 newPosD;
            if (distSq > (double)DistanceDegenerateSq)
            {
                double dist = math.sqrt(distSq);
                if (math.abs(dist - segLenD) <= tolD)
                {
                    newPosD = currentPosD;
                }
                else
                {
                    newPosD = anchorPosD + delta * (segLenD / dist);
                    modified = true;
                }
            }
            else
            {
                double3 safeDir = CosseratMath.NormalizeVec3D(fallbackDirD, new double3(0.0, 0.0, 1.0));
                newPosD = anchorPosD + safeDir * segLenD;
                modified = true;
            }

            if (!hasSdf)
            {
                newPos = (float3)newPosD;
                return modified;
            }

            double d = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newPosD);
            if (!math.isfinite(d) || d >= contactMarginD)
            {
                newPos = (float3)newPosD;
                return modified;
            }

            // SurfaceClearEpsilon (1 um) の意図的な非対称設計（Managed / Burst とも本 internal static 関数を直接共有）:
            // - Phase 1/2 の終了判定および最終検証ブロック突入判定では contactMarginD - SurfaceClearEpsilon を用いる。
            //   float32 座標丸めによるサブマイクロメートル級の残留誤差で不要な極点ジャンプや rigidLift 連鎖が起きるのを防ぐため。
            // - 一方、極端な幾何配置で Phase 1/2 を抜けても 1 um 以上めり込み最終検証ブロックへ突入した場合は、
            //   下部の rigidLift 算出で減算無しの厳密な contactMarginD を使用し、1 um の残留貫通を残さず完全に押し戻す。
            const double SurfaceClearEpsilon = 1.0e-6;

            // Phase 1: 球面 |x - anchorPos| = segmentLength 上で SDF 外向き法線成分を pen だけ厳密に増やす閉形式射影
            for (int guardIter = 0; guardIter < MaxSdfGuardIterations; guardIter++)
            {
                SdfSample sample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)newPosD);
                double pen = contactMarginD - (double)sample.Distance;
                if (pen <= 0.0 || !math.isfinite(pen))
                {
                    break;
                }

                double3 n = CosseratMath.NormalizeVec3D((double3)sample.Normal, new double3(0.0, 1.0, 0.0));
                double3 curDelta = newPosD - anchorPosD;
                double curDistSq = math.lengthsq(curDelta);
                double3 u = curDistSq > (double)DistanceDegenerateSq
                    ? curDelta / math.sqrt(curDistSq)
                    : n;

                double c = math.dot(u, n);
                double cTarget = c + pen / segLenD;

                if (cTarget >= 1.0)
                {
                    newPosD = anchorPosD + n * segLenD;
                }
                else
                {
                    double3 tAxis = SelectSphereTangentAxisDouble(u, delta, fallbackDirD, n, c);
                    double sinTerm = math.sqrt(math.max(0.0, 1.0 - cTarget * cTarget));
                    double3 dirRaw = cTarget * n + sinTerm * tAxis;
                    double3 dirNew = dirRaw / math.length(dirRaw);
                    newPosD = anchorPosD + dirNew * segLenD;
                }

                double dCheck = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newPosD);
                if (!math.isfinite(dCheck) || dCheck >= contactMarginD - SurfaceClearEpsilon)
                {
                    newPos = (float3)newPosD;
                    return true;
                }
            }

            // Phase 2: 球面拘束を維持するフォールバック（法線リフト後に必ず半径 l 球面へ再射影して反復＋EvaluateDistance 検証）
            double dFallback = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newPosD);
            for (int liftIter = 0; liftIter < MaxFallbackLiftIterations && math.isfinite(dFallback) && dFallback < contactMarginD - SurfaceClearEpsilon; liftIter++)
            {
                SdfSample liftSample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)newPosD);
                double liftPen = contactMarginD - (double)liftSample.Distance;
                if (liftPen <= 0.0 || !math.isfinite(liftPen))
                {
                    break;
                }

                double3 n = CosseratMath.NormalizeVec3D((double3)liftSample.Normal, new double3(0.0, 1.0, 0.0));
                double3 lifted = newPosD + n * liftPen;
                double3 liftDelta = lifted - anchorPosD;
                double liftDistSq = math.lengthsq(liftDelta);
                double3 liftDir = liftDistSq > (double)DistanceDegenerateSq
                    ? liftDelta / math.sqrt(liftDistSq)
                    : n;

                double3 candidate = anchorPosD + liftDir * segLenD;
                double dCand = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)candidate);

                if (math.isfinite(dCand) && dCand >= contactMarginD - SurfaceClearEpsilon)
                {
                    newPos = (float3)candidate;
                    return true;
                }

                double3 pole = anchorPosD + n * segLenD;
                double dPole = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)pole);

                if (math.isfinite(dPole) && (!math.isfinite(dCand) || dPole > dCand))
                {
                    newPosD = pole;
                    dFallback = dPole;
                }
                else
                {
                    newPosD = candidate;
                    dFallback = dCand;
                }

                if (!math.isfinite(dFallback) || dFallback >= contactMarginD - SurfaceClearEpsilon)
                {
                    newPos = (float3)newPosD;
                    return true;
                }
            }

            // 最終 EvaluateDistance 検証
            double dFinal = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)newPosD);
            if (math.isfinite(dFinal) && dFinal < contactMarginD - SurfaceClearEpsilon)
            {
                SdfSample finalSample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, (float3)newPosD);
                double3 nBest = CosseratMath.NormalizeVec3D((double3)finalSample.Normal, new double3(0.0, 1.0, 0.0));
                double3 poleFinal = anchorPosD + nBest * segLenD;
                double dPoleFinal = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)poleFinal);
                if (math.isfinite(dPoleFinal) && dPoleFinal > dFinal)
                {
                    newPosD = poleFinal;
                    dFinal = dPoleFinal;
                }

                SdfSample anchorSample = BodySdfEvaluator.Evaluate(in evaluatedSdfRig, anchorPos);
                double3 nAnchor = CosseratMath.NormalizeVec3D((double3)anchorSample.Normal, double3.zero);
                if (math.lengthsq(nAnchor) > 0.5)
                {
                    double3 anchorPole = anchorPosD + nAnchor * segLenD;
                    double dAnchorPole = BodySdfEvaluator.EvaluateDistance(in evaluatedSdfRig, (float3)anchorPole);
                    if (math.isfinite(dAnchorPole) && dAnchorPole > dFinal)
                    {
                        newPosD = anchorPole;
                        dFinal = dAnchorPole;
                        nBest = nAnchor;
                    }
                }

                // 最終救済ブロックに突入した極端配置では SurfaceClearEpsilon を差し引かず、
                // 厳密な contactMarginD まで rigidLift で押し戻して 1 um 残留も残さない（非対称意図）。
                if (dFinal < contactMarginD)
                {
                    double residualPen = contactMarginD - dFinal;
                    if (residualPen > 0.0 && math.isfinite(residualPen))
                    {
                        rigidLift = (float3)(nBest * residualPen);
                    }
                }
            }

            newPos = (float3)newPosD;
            return true;
        }

        private static double3 SelectSphereTangentAxisDouble(double3 u, double3 origDelta, double3 fallbackDir, double3 n, double c)
        {
            double3 perp = u - c * n;
            double perpSq = math.lengthsq(perp);
            if (perpSq > (double)ParallelNormalToleranceSq)
            {
                return perp / math.sqrt(perpSq);
            }

            double3 origPerp = origDelta - math.dot(origDelta, n) * n;
            double origPerpSq = math.lengthsq(origPerp);
            if (origPerpSq > (double)ParallelNormalToleranceSq)
            {
                return origPerp / math.sqrt(origPerpSq);
            }

            double3 d3Perp = fallbackDir - math.dot(fallbackDir, n) * n;
            double d3PerpSq = math.lengthsq(d3Perp);
            if (d3PerpSq > (double)ParallelNormalToleranceSq)
            {
                return d3Perp / math.sqrt(d3PerpSq);
            }

            double3 refAxis = math.abs(n.y) < 0.9
                ? new double3(0.0, 1.0, 0.0)
                : new double3(1.0, 0.0, 0.0);
            double3 cr = math.cross(n, refAxis);
            return cr / math.length(cr);
        }
    }
}
