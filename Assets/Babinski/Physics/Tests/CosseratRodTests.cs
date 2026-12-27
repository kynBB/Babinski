using System;
using Babinski.Physics.Config;
using Babinski.Physics.Constraints;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    public sealed class CosseratRodTests
    {
        [Test]
        public void CosseratMath_RotationVectorAndAngularVelocityRoundTripWithAntipodalSign()
        {
            quaternion prevQ = math.normalizesafe(quaternion.EulerXYZ(0.2f, -0.4f, 0.3f));
            float3 omega = new float3(3.5f, -7.2f, 4.1f);
            float dt = 1.0f / 960.0f;

            quaternion currQ = CosseratMath.IntegrateWorldRotation(prevQ, omega * dt);
            // 対蹠クォータニオン（符号反転）でも同じ最短角速度が抽出されること
            quaternion currAntipodal = new quaternion(-currQ.value);

            float3 extracted = CosseratMath.ExtractWorldAngularVelocity(prevQ, currAntipodal, 1.0f / dt);
            AssertFloat3Close(omega, extracted, 1e-3f);

            // ゼロ回転・極微小回転で NaN を発生させないこと
            quaternion zeroQ = CosseratMath.FromRotationVector(float3.zero);
            Assert.IsTrue(math.all(math.isfinite(zeroQ.value)));
            Assert.AreEqual(1.0f, math.length(zeroQ.value), 1e-6f);

            quaternion tinyQ = CosseratMath.FromRotationVector(new float3(1e-9f, -1e-9f, 0.0f));
            Assert.IsTrue(math.all(math.isfinite(tinyQ.value)));
            Assert.AreEqual(1.0f, math.length(tinyQ.value), 1e-6f);
        }

        [Test]
        public void AnisotropicDrag_NormalDragIsStrongerThanTangentDragAndRespectsWindAndWetness()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            profile.Wetness = 0.0f;

            SolverConfig config = SolverConfig.Default;
            config.Gravity = float3.zero;
            float dt = config.FixedSubstepDt;

            // 仕様係数そのものの数値検証（c1_perp=0.45, c1_par=0.06, c2_perp=0.80, c2_par=0.10, 法線/接線比 約8倍）
            Assert.AreEqual(0.45f, config.DragLinearNormal, 1e-6f);
            Assert.AreEqual(0.06f, config.DragLinearTangent, 1e-6f);
            Assert.AreEqual(0.80f, config.DragQuadNormal, 1e-6f);
            Assert.AreEqual(0.10f, config.DragQuadTangent, 1e-6f);
            Assert.AreEqual(7.5f, config.DragLinearNormal / config.DragLinearTangent, 1e-5f);
            Assert.AreEqual(8.0f, config.DragQuadNormal / config.DragQuadTangent, 1e-5f);

            // ロッドは +Z 方向に直立。接線速度(+Z)と法線速度(+X)を同値で与えて半陰的減衰量を数値検証
            using var dryState = new PonytailState(profile, Allocator.Temp);
            int midIdx = dryState.GetNodeIndex(0, 2);
            const float initialSpeed = 5.0f;
            dryState.Velocities[midIdx] = new float3(initialSpeed, 0.0f, initialSpeed);

            AnisotropicDrag.PredictParticlesAndOrientations(dryState, profile, config, WindField.Calm, dt, 0.0f);

            float vxAfterDry = dryState.Velocities[midIdx].x; // 法線方向
            float vzAfterDry = dryState.Velocities[midIdx].z; // 接線方向
            float expectedVxDry = initialSpeed / (1.0f + dt * (0.45f + 0.80f * initialSpeed));
            float expectedVzDry = initialSpeed / (1.0f + dt * (0.06f + 0.10f * initialSpeed));
            Assert.AreEqual(expectedVxDry, vxAfterDry, 1e-6f);
            Assert.AreEqual(expectedVzDry, vzAfterDry, 1e-6f);
            Assert.Less(vxAfterDry, vzAfterDry, "Normal air drag must decelerate faster than tangent air drag.");
            Assert.Greater(vxAfterDry, 0.0f, "Semi-implicit drag must not reverse velocity sign.");

            // 法線／接線減速比が約 8 倍（7.5〜8.2 倍）であること
            float decelRatioMid = (initialSpeed - vxAfterDry) / (initialSpeed - vzAfterDry);
            Assert.That(decelRatioMid, Is.InRange(7.5f, 8.2f));

            // 低速域（線形項支配: c1_perp/c1_par = 7.5）と高速域（二次項支配: c2_perp/c2_par = 8.0）の分離検証
            using var lowSpeedState = new PonytailState(profile, Allocator.Temp);
            const float lowSpeed = 0.01f;
            lowSpeedState.Velocities[midIdx] = new float3(lowSpeed, 0.0f, lowSpeed);
            AnisotropicDrag.PredictParticlesAndOrientations(lowSpeedState, profile, config, WindField.Calm, dt, 0.0f);
            float expectedLowX = lowSpeed / (1.0f + dt * (0.45f + 0.80f * lowSpeed));
            float expectedLowZ = lowSpeed / (1.0f + dt * (0.06f + 0.10f * lowSpeed));
            Assert.AreEqual(expectedLowX, lowSpeedState.Velocities[midIdx].x, 1e-7f);
            Assert.AreEqual(expectedLowZ, lowSpeedState.Velocities[midIdx].z, 1e-7f);
            float lowDecelRatio = (lowSpeed - lowSpeedState.Velocities[midIdx].x) / (lowSpeed - lowSpeedState.Velocities[midIdx].z);
            Assert.That(lowDecelRatio, Is.InRange(7.3f, 7.7f));

            using var highSpeedState = new PonytailState(profile, Allocator.Temp);
            const float highSpeed = 20.0f;
            highSpeedState.Velocities[midIdx] = new float3(highSpeed, 0.0f, highSpeed);
            AnisotropicDrag.PredictParticlesAndOrientations(highSpeedState, profile, config, WindField.Calm, dt, 0.0f);
            float expectedHighX = highSpeed / (1.0f + dt * (0.45f + 0.80f * highSpeed));
            float expectedHighZ = highSpeed / (1.0f + dt * (0.06f + 0.10f * highSpeed));
            Assert.AreEqual(expectedHighX, highSpeedState.Velocities[midIdx].x, 1e-5f);
            Assert.AreEqual(expectedHighZ, highSpeedState.Velocities[midIdx].z, 1e-5f);

            // 湿り気 w = 1.0 では空気抵抗が弱まる（EffectiveDragScale = 0.65）ため減速が緩やかになる
            HairProfile wetProfile = profile;
            wetProfile.Wetness = 1.0f;
            using var wetState = new PonytailState(wetProfile, Allocator.Temp);
            wetState.Velocities[midIdx] = new float3(initialSpeed, 0.0f, initialSpeed);

            AnisotropicDrag.PredictParticlesAndOrientations(wetState, wetProfile, config, WindField.Calm, dt, 0.0f);
            float expectedVxWet = initialSpeed / (1.0f + dt * 0.65f * (0.45f + 0.80f * initialSpeed));
            float expectedVzWet = initialSpeed / (1.0f + dt * 0.65f * (0.06f + 0.10f * initialSpeed));
            Assert.AreEqual(expectedVxWet, wetState.Velocities[midIdx].x, 1e-6f);
            Assert.AreEqual(expectedVzWet, wetState.Velocities[midIdx].z, 1e-6f);
            Assert.Greater(wetState.Velocities[midIdx].x, vxAfterDry);

            // 静止状態から +X 方向の定常風を受けると +X 方向へ仕様式どおり加速されること
            using var windState = new PonytailState(profile, Allocator.Temp);
            const float windSpeed = 6.0f;
            WindField crossWind = new WindField
            {
                BaseVelocity = new float3(windSpeed, 0.0f, 0.0f),
                TurbulenceAmplitude = 0.0f,
                TurbulenceFrequency = 1.0f,
                Time = 0.0f
            };

            AnisotropicDrag.PredictParticlesAndOrientations(windState, profile, config, crossWind, dt, 0.0f);
            float expectedWindVx = windSpeed - windSpeed / (1.0f + dt * (0.45f + 0.80f * windSpeed));
            Assert.AreEqual(expectedWindVx, windState.Velocities[midIdx].x, 1e-6f);
            Assert.Greater(windState.Velocities[midIdx].x, 0.0f);
        }

        [Test]
        public void PonytailSolver_StraightRestPoseSettlesIntoSmoothArchUnderGravityWithoutNaN()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 20;
            profile.LengthMeters = 0.40f;

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationaryPair = TieFramePair.Stationary(tie);

            using var solver = new PonytailSolver(profile, config, tie, Allocator.Temp);

            // 2.0 秒分（1920 サブステップ）重力下で静定させる
            int totalSubsteps = 1920;
            solver.StepSubsteps(totalSubsteps, config.FixedSubstepDt, stationaryPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            AssertAllFinite(solver.State);

            // 根元セグメントは Clamped Cantilever により概ね結び目法線（+Z）方向を向いたまま
            float3 d3Root = CosseratMath.Director3(solver.State.Orientations[solver.State.GetSegmentIndex(0, 0)]);
            Assert.Greater(d3Root.z, 0.90f, "Root segment should stay clamped near TieFrame +Z axis.");

            // 毛先は重力で自然に垂下しつつも、根元剛性により結び目より前方（+Z）へアーチを描く
            float3 rootPos = solver.State.Positions[solver.State.GetNodeIndex(0, 0)];
            float3 tipPos = solver.State.Positions[solver.State.GetNodeIndex(0, profile.SegmentsPerRod)];
            Assert.Less(tipPos.y, rootPos.y - 0.15f, "Tip should droop significantly under gravity.");
            Assert.Greater(tipPos.z, rootPos.z + 0.02f, "Cantilever root stiffness should arch ponytail forward (+Z).");

            // 全長誤差が厳格に 0.5% 未満であること
            float lengthErrorRatio = ComputeRelativeLengthError(solver.State, 0, profile.LengthMeters);
            Assert.Less(lengthErrorRatio, 0.005f, $"Total rod length error ratio was {lengthErrorRatio:P3}.");
        }

        [Test]
        public void PonytailSolver_Sudden90DegreeTurnRemainsStableAndBounded()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 2;
            profile.SegmentsPerRod = 20;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;
            float headRadius = 0.10f;

            TieFrame initialTie = MakeHeadOrbitalTie(0.0f, headRadius);
            using var solver = new PonytailSolver(profile, config, initialTie, Allocator.Temp);

            // 0.2秒で90度急旋回 → 0.2秒急停止を 60fps 相当フレームで回す
            int turnFrames = 12; // 12 / 60 = 0.20 s
            int holdFrames = 12;
            float frameDt = 1.0f / 60.0f;
            float maxLengthError = 0.0f;

            TieFrame prevTie = initialTie;
            for (int f = 1; f <= turnFrames + holdFrames; f++)
            {
                float progress = math.clamp((float)f / turnFrames, 0.0f, 1.0f);
                float yawRad = progress * (0.5f * math.PI);
                TieFrame currTie = MakeHeadOrbitalTie(yawRad, headRadius);
                TieFramePair pair = new TieFramePair(prevTie, currTie);

                solver.StepFrame(frameDt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                AssertAllFinite(solver.State);
                AssertSpeedsWithinClampLimits(solver.State, config);

                for (int r = 0; r < profile.RodCount; r++)
                {
                    float err = ComputeRelativeLengthError(solver.State, r, profile.LengthMeters);
                    maxLengthError = math.max(maxLengthError, err);
                }

                prevTie = currTie;
            }

            Assert.Less(maxLengthError, 0.005f, $"Max length error during sudden 90 deg turn was {maxLengthError:P3}.");

            // 厳しい上限値を設定した場合も速度・角速度がクランプ上限以下に抑えられることを検証
            SolverConfig tightClampConfig = config;
            tightClampConfig.MaxLinearSpeed = 3.0f;
            tightClampConfig.MaxAngularSpeed = 20.0f;
            using var clampedSolver = new PonytailSolver(profile, tightClampConfig, initialTie, Allocator.Temp);
            TieFrame prevClampedTie = initialTie;
            for (int f = 1; f <= turnFrames; f++)
            {
                float progress = (float)f / turnFrames;
                TieFrame currTie = MakeHeadOrbitalTie(progress * (0.5f * math.PI), headRadius);
                clampedSolver.StepFrame(frameDt, new TieFramePair(prevClampedTie, currTie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                AssertAllFinite(clampedSolver.State);
                AssertSpeedsWithinClampLimits(clampedSolver.State, tightClampConfig);
                prevClampedTie = currTie;
            }
        }

        [Test]
        public void PonytailSolver_ZeroStiffnessKeepsRootClampedWhileChainDropsWithoutNaN()
        {
            HairProfile chainProfile = HairProfile.Default;
            chainProfile.RodCount = 1;
            chainProfile.SegmentsPerRod = 20;
            chainProfile.MassTipRatio = 1.0f;
            chainProfile.BendingStiffnessRoot = 0.0f;
            chainProfile.BendingStiffnessTip = 0.0f;

            // 既定の RootOrientationCompliance（極小値）を維持したまま曲げ剛性のみゼロにする
            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(chainProfile, config, tie, Allocator.Temp);

            solver.StepSubsteps(1440, config.FixedSubstepDt, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            AssertAllFinite(solver.State);

            // 第0粒子は TieFrame 根元へ完全固定され続ける
            float3 rootPos = solver.State.Positions[solver.State.GetNodeIndex(0, 0)];
            AssertFloat3Close(tie.Position, rootPos, 1e-6f);

            // 根元姿勢拘束は曲げ剛性と独立のため、曲げ剛性ゼロでも第0セグメント姿勢は TieFrame（+Z）に拘束され続ける
            float3 d3Root = CosseratMath.Director3(solver.State.Orientations[solver.State.GetSegmentIndex(0, 0)]);
            Assert.Greater(d3Root.z, 0.95f, "Root orientation constraint must keep segment 0 clamped to TieFrame +Z even when bending stiffness is zero.");

            // 第1セグメント以降の鎖は曲げ剛性ゼロのため重力で下方向へ垂れ下がる
            float3 d3Next = CosseratMath.Director3(solver.State.Orientations[solver.State.GetSegmentIndex(0, 1)]);
            Assert.Less(d3Next.y, -0.50f, "Segments beyond the clamped root should drop downward under gravity when bending stiffness is zero.");

            float3 tipPos = solver.State.Positions[solver.State.GetNodeIndex(0, chainProfile.SegmentsPerRod)];
            Assert.Less(tipPos.y, rootPos.y - 0.25f, "Zero-stiffness chain tip should droop significantly below the root.");
        }

        [Test]
        public void PonytailSolver_InfiniteRootOrientationComplianceExplicitlyAllowsFreePivotWithoutNaN()
        {
            HairProfile chainProfile = HairProfile.Default;
            chainProfile.RodCount = 1;
            chainProfile.SegmentsPerRod = 20;
            chainProfile.MassTipRatio = 1.0f;
            chainProfile.BendingStiffnessRoot = 0.0f;
            chainProfile.BendingStiffnessTip = 0.0f;

            // 根元姿勢拘束のコンプライアンスを明示的に PositiveInfinity とした場合のみ自由ヒンジ化する
            SolverConfig config = SolverConfig.Default;
            config.RootOrientationCompliance = float.PositiveInfinity;

            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(chainProfile, config, tie, Allocator.Temp);

            solver.StepSubsteps(1440, config.FixedSubstepDt, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            AssertAllFinite(solver.State);

            float3 rootPos = solver.State.Positions[solver.State.GetNodeIndex(0, 0)];
            AssertFloat3Close(tie.Position, rootPos, 1e-6f);

            float3 d3Root = CosseratMath.Director3(solver.State.Orientations[solver.State.GetSegmentIndex(0, 0)]);
            Assert.Less(d3Root.y, -0.50f, "Explicitly disabling root orientation compliance with +Infinity must allow segment 0 to pivot freely downward.");
        }

        [Test]
        public void PonytailSolver_StiffnessScaleSliderChangesEquilibriumHeight()
        {
            HairProfile softProfile = HairProfile.Default;
            softProfile.RodCount = 1;
            softProfile.SegmentsPerRod = 20;
            softProfile.StiffnessScale = 0.3f;

            HairProfile stiffProfile = softProfile;
            stiffProfile.StiffnessScale = 2.5f;

            SolverConfig config = SolverConfig.Default;
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            using var softSolver = new PonytailSolver(softProfile, config, tie, Allocator.Temp);
            using var stiffSolver = new PonytailSolver(stiffProfile, config, tie, Allocator.Temp);

            softSolver.StepSubsteps(1440, config.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            stiffSolver.StepSubsteps(1440, config.FixedSubstepDt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

            float softTipY = softSolver.State.Positions[softSolver.State.GetNodeIndex(0, softProfile.SegmentsPerRod)].y;
            float stiffTipY = stiffSolver.State.Positions[stiffSolver.State.GetNodeIndex(0, stiffProfile.SegmentsPerRod)].y;

            Assert.Greater(stiffTipY, softTipY + 0.02f, "Higher StiffnessScale should produce a higher ponytail arch.");
        }

        [Test]
        public void PonytailSolver_RootNodeRemainsPinnedToTieFrameEverySubstep()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 3;
            profile.SegmentsPerRod = 12;

            SolverConfig config = SolverConfig.Default;
            float dt = config.FixedSubstepDt;

            TieFrame startTie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            TieFrame endTie = new TieFrame(new float3(0.25f, 1.65f, -0.15f), quaternion.EulerXYZ(0.3f, 1.1f, -0.25f));
            TieFramePair fullPair = new TieFramePair(startTie, endTie);

            using var solver = new PonytailSolver(profile, config, startTie, Allocator.Temp);

            const int substepCount = 32;
            TieFrame prevSubTie = startTie;
            for (int k = 1; k <= substepCount; k++)
            {
                float tau = (float)k / substepCount;
                TieFrame currSubTie = fullPair.Evaluate(tau);
                TieFramePair subPair = new TieFramePair(prevSubTie, currSubTie);

                solver.StepSubsteps(1, dt, subPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                for (int r = 0; r < profile.RodCount; r++)
                {
                    int rootIdx = solver.State.GetNodeIndex(r, 0);
                    float3 expectedRoot = currSubTie.TransformPoint(solver.State.DefaultRodRootOffsets[r]);
                    AssertFloat3Close(expectedRoot, solver.State.Positions[rootIdx], 1e-6f);
                    Assert.AreEqual(0.0f, solver.State.InvMasses[rootIdx], 1e-7f);
                }

                prevSubTie = currSubTie;
            }

            // カスタム根元オフセット指定時でも各ロッド第0粒子が厳密に一致すること
            var customOffsets = new NativeArray<float3>(profile.RodCount, Allocator.Temp);
            try
            {
                customOffsets[0] = new float3(0.01f, 0.005f, 0.0f);
                customOffsets[1] = new float3(-0.008f, 0.012f, 0.002f);
                customOffsets[2] = new float3(0.003f, -0.011f, -0.001f);

                TieFrame nextTie = new TieFrame(new float3(0.30f, 1.55f, -0.10f), quaternion.RotateY(1.4f));
                TieFramePair customPair = new TieFramePair(endTie, nextTie, customOffsets);
                solver.StepSubsteps(8, dt, customPair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                for (int r = 0; r < profile.RodCount; r++)
                {
                    int rootIdx = solver.State.GetNodeIndex(r, 0);
                    float3 expectedRoot = nextTie.TransformPoint(customOffsets[r]);
                    AssertFloat3Close(expectedRoot, solver.State.Positions[rootIdx], 1e-6f);
                }
            }
            finally
            {
                customOffsets.Dispose();
            }
        }

        [Test]
        public void AnisotropicDrag_ComputesTangentFromPrePredictionPositionsWithoutMixingUpdatedNeighbors()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            profile.LengthMeters = 0.08f; // l = 0.02 m
            profile.Wetness = 0.0f;

            SolverConfig config = SolverConfig.Default;
            config.Gravity = float3.zero;
            float dt = config.FixedSubstepDt;

            // ロッドは +Z 方向に直立（Positions == PrevPositions）。
            // 粒子1に強い +X 速度を与えて予測中に大きく移動させても、粒子2の接線は予測前の +Z のまま算出されること。
            using var state = new PonytailState(profile, Allocator.Temp);
            int idx1 = state.GetNodeIndex(0, 1);
            int idx2 = state.GetNodeIndex(0, 2);
            state.Velocities[idx1] = new float3(30.0f, 0.0f, 0.0f);
            state.Velocities[idx2] = new float3(0.0f, 0.0f, 5.0f);

            AnisotropicDrag.PredictParticlesAndOrientations(state, profile, config, WindField.Calm, dt, 0.0f);

            // もし更新済みの Positions[1] を使って接線を計算していたら、粒子2に法線抗力が混入し X 成分が非ゼロになる
            float expectedVz = 5.0f / (1.0f + dt * (config.DragLinearTangent + config.DragQuadTangent * 5.0f));
            Assert.AreEqual(0.0f, state.Velocities[idx2].x, 1e-6f);
            Assert.AreEqual(0.0f, state.Velocities[idx2].y, 1e-6f);
            Assert.AreEqual(expectedVz, state.Velocities[idx2].z, 1e-6f);
        }

        [Test]
        public void CosseratRodConstraints_NaNOrNegativeInfinityComplianceThrowsInsteadOfSilentDisable()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            float dt = SolverConfig.Default.FixedSubstepDt;

            using var state = new PonytailState(profile, Allocator.Temp);
            int seg0 = state.GetSegmentIndex(0, 0);

            // BendCompliances の NaN / -Infinity は無言スキップせず例外送出
            state.BendCompliances[seg0] = float.NaN;
            Assert.Throws<ArgumentException>(() => CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, 0.0f));

            state.BendCompliances[seg0] = float.NegativeInfinity;
            Assert.Throws<ArgumentException>(() => CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, 0.0f));

            // TwistCompliances の NaN / -Infinity も同様に例外送出
            state.ApplyProfileParameters(profile);
            state.TwistCompliances[seg0] = float.NaN;
            Assert.Throws<ArgumentException>(() => CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, 0.0f));

            state.TwistCompliances[seg0] = float.NegativeInfinity;
            Assert.Throws<ArgumentException>(() => CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, 0.0f));

            // PositiveInfinity のみ例外なしで制約無効化
            state.BendCompliances[seg0] = float.PositiveInfinity;
            state.TwistCompliances[seg0] = float.PositiveInfinity;
            Assert.DoesNotThrow(() => CosseratRodConstraints.ProjectBendTwistRootToTip(state, 0, dt, 0.0f));

            // ProjectRootOrientation でも NaN / -Infinity は例外送出、+Infinity のみ無効化
            Assert.Throws<ArgumentException>(() =>
                CosseratRodConstraints.ProjectRootOrientation(state, 0, quaternion.identity, quaternion.identity, float.NaN, 0.0f, dt));
            Assert.Throws<ArgumentException>(() =>
                CosseratRodConstraints.ProjectRootOrientation(state, 0, quaternion.identity, quaternion.identity, float.NegativeInfinity, 0.0f, dt));
            Assert.DoesNotThrow(() =>
                CosseratRodConstraints.ProjectRootOrientation(state, 0, quaternion.identity, quaternion.identity, float.PositiveInfinity, 0.0f, dt));
        }

        [Test]
        public void CosseratRodConstraints_NegativeFiniteComplianceClampsSafelyWithoutSignFlipOrDivergence()
        {
            HairProfile profile = HairProfile.Default;
            profile.RodCount = 1;
            profile.SegmentsPerRod = 4;
            float dt = SolverConfig.Default.FixedSubstepDt;

            // 1. ProjectBendTwistRootToTip に有限の負コンプライアンスが混入しても符号反転・発散せず目標姿勢側へ収束すること
            using (var bendState = new PonytailState(profile, Allocator.Temp))
            {
                int seg0 = bendState.GetSegmentIndex(0, 0);
                int seg1 = bendState.GetSegmentIndex(0, 1);
                bendState.Orientations[seg0] = quaternion.identity;
                bendState.PrevOrientations[seg0] = quaternion.identity;
                bendState.Orientations[seg1] = quaternion.RotateX(math.radians(30.0f));
                bendState.PrevOrientations[seg1] = bendState.Orientations[seg1];
                bendState.BendCompliances[seg0] = -1.0e-2f;
                bendState.TwistCompliances[seg0] = -1.0e-2f;

                float initialErr = math.length(CosseratMath.ComputeDarbouxError(
                    bendState.Orientations[seg0], bendState.Orientations[seg1], bendState.SegmentLength, float3.zero));

                CosseratRodConstraints.ProjectBendTwistRootToTip(bendState, 0, dt, 0.0f);
                AssertAllFinite(bendState);

                float afterErr = math.length(CosseratMath.ComputeDarbouxError(
                    bendState.Orientations[seg0], bendState.Orientations[seg1], bendState.SegmentLength, float3.zero));
                Assert.Less(afterErr, initialErr, "Negative finite bend/twist compliance must clamp to 0 and reduce error instead of flipping sign.");
            }

            // 2. ProjectRootOrientation に有限の負コンプライアンスが渡されても 0 へ安全クランプされ TieFrame 側へ収束すること
            using (var rootState = new PonytailState(profile, Allocator.Temp))
            {
                int seg0 = rootState.GetSegmentIndex(0, 0);
                quaternion tilted = quaternion.RotateX(math.radians(25.0f));
                rootState.Orientations[seg0] = tilted;
                rootState.PrevOrientations[seg0] = tilted;

                float initialDot = math.abs(math.dot(rootState.Orientations[seg0].value, quaternion.identity.value));
                CosseratRodConstraints.ProjectRootOrientation(
                    rootState,
                    0,
                    quaternion.identity,
                    quaternion.identity,
                    compliance: -1.0e-2f,
                    dampingBeta: 0.0f,
                    dt: dt);
                AssertAllFinite(rootState);

                float afterDot = math.abs(math.dot(rootState.Orientations[seg0].value, quaternion.identity.value));
                Assert.Greater(afterDot, initialDot, "Negative finite root compliance must clamp to 0 and pull segment 0 toward TieFrame without sign flip.");
            }
        }

        [Test]
        public void PhysicsKpiMeasurer_RejectsMultiRodProfileWithoutSingleRodConversion()
        {
            HairProfile bundle = HairProfile.Default; // RodCount = 16
            Assert.Throws<ArgumentException>(() =>
                PhysicsKpiMeasurer.MeasureStandardPonytailKpis(bundle, SolverConfig.Default));
        }

        private static TieFrame MakeHeadOrbitalTie(float yawRadians, float headRadius)
        {
            quaternion rot = quaternion.RotateY(yawRadians);
            float3 pos = new float3(0.0f, 1.5f, 0.0f) + math.mul(rot, new float3(0.0f, 0.0f, headRadius));
            return new TieFrame(pos, rot);
        }

        private static float ComputeRelativeLengthError(PonytailState state, int rodIndex, float expectedLength)
        {
            float actualLength = 0.0f;
            for (int j = 0; j < state.SegmentsPerRod; j++)
            {
                int a = state.GetNodeIndex(rodIndex, j);
                int b = a + 1;
                actualLength += math.length(state.Positions[b] - state.Positions[a]);
            }

            return math.abs(actualLength - expectedLength) / expectedLength;
        }

        private static void AssertSpeedsWithinClampLimits(PonytailState state, in SolverConfig config)
        {
            const float linearEps = 1e-4f;
            const float angularEps = 1e-3f;

            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                float speed = math.length(state.Velocities[i]);
                Assert.LessOrEqual(speed, config.MaxLinearSpeed + linearEps, $"Node {i} speed {speed} exceeded MaxLinearSpeed {config.MaxLinearSpeed}");
            }

            for (int j = 0; j < state.TotalSegmentCount; j++)
            {
                float angularSpeed = math.length(state.AngularVelocities[j]);
                Assert.LessOrEqual(angularSpeed, config.MaxAngularSpeed + angularEps, $"Segment {j} angular speed {angularSpeed} exceeded MaxAngularSpeed {config.MaxAngularSpeed}");
            }
        }

        private static void AssertAllFinite(PonytailState state)
        {
            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                Assert.IsTrue(math.all(math.isfinite(state.Positions[i])), $"Non-finite Position at {i}");
                Assert.IsTrue(math.all(math.isfinite(state.Velocities[i])), $"Non-finite Velocity at {i}");
            }

            for (int j = 0; j < state.TotalSegmentCount; j++)
            {
                Assert.IsTrue(math.all(math.isfinite(state.Orientations[j].value)), $"Non-finite Orientation at {j}");
                Assert.IsTrue(math.all(math.isfinite(state.AngularVelocities[j])), $"Non-finite AngularVelocity at {j}");
            }
        }

        private static void AssertFloat3Close(float3 expected, float3 actual, float tolerance)
        {
            Assert.AreEqual(expected.x, actual.x, tolerance, $"X mismatch: expected {expected}, actual {actual}");
            Assert.AreEqual(expected.y, actual.y, tolerance, $"Y mismatch: expected {expected}, actual {actual}");
            Assert.AreEqual(expected.z, actual.z, tolerance, $"Z mismatch: expected {expected}, actual {actual}");
        }
    }
}
