using Babinski.Physics.Config;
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

            // ロッドは +Z 方向に直立。接線速度(+Z)と法線速度(+X)を同値で与えて減衰量を比較
            using var dryState = new PonytailState(profile, Allocator.Temp);
            int midIdx = dryState.GetNodeIndex(0, 2);
            dryState.Velocities[midIdx] = new float3(5.0f, 0.0f, 5.0f);

            AnisotropicDrag.PredictParticlesAndOrientations(dryState, profile, config, WindField.Calm, dt, 0.0f);

            float vxAfterDry = dryState.Velocities[midIdx].x; // 法線方向
            float vzAfterDry = dryState.Velocities[midIdx].z; // 接線方向
            Assert.Less(vxAfterDry, vzAfterDry, "Normal air drag must decelerate faster than tangent air drag.");
            Assert.Greater(vxAfterDry, 0.0f, "Semi-implicit drag must not reverse velocity sign.");

            // 湿り気 w = 1.0 では空気抵抗が弱まる（EffectiveDragScale = 0.65）ため減速が緩やかになる
            HairProfile wetProfile = profile;
            wetProfile.Wetness = 1.0f;
            using var wetState = new PonytailState(wetProfile, Allocator.Temp);
            wetState.Velocities[midIdx] = new float3(5.0f, 0.0f, 5.0f);

            AnisotropicDrag.PredictParticlesAndOrientations(wetState, wetProfile, config, WindField.Calm, dt, 0.0f);
            Assert.Greater(wetState.Velocities[midIdx].x, vxAfterDry);

            // 静止状態から +X 方向の定常風を受けると +X 方向へ加速されること
            using var windState = new PonytailState(profile, Allocator.Temp);
            WindField crossWind = new WindField
            {
                BaseVelocity = new float3(6.0f, 0.0f, 0.0f),
                TurbulenceAmplitude = 0.0f,
                TurbulenceFrequency = 1.0f,
                Time = 0.0f
            };

            AnisotropicDrag.PredictParticlesAndOrientations(windState, profile, config, crossWind, dt, 0.0f);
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

                for (int r = 0; r < profile.RodCount; r++)
                {
                    float err = ComputeRelativeLengthError(solver.State, r, profile.LengthMeters);
                    maxLengthError = math.max(maxLengthError, err);
                }

                prevTie = currTie;
            }

            Assert.Less(maxLengthError, 0.005f, $"Max length error during sudden 90 deg turn was {maxLengthError:P3}.");
        }

        [Test]
        public void PonytailSolver_ZeroStiffnessRootAllowsFreePivotWithoutNaN()
        {
            HairProfile chainProfile = HairProfile.Default;
            chainProfile.RodCount = 1;
            chainProfile.SegmentsPerRod = 20;
            chainProfile.MassTipRatio = 1.0f;
            chainProfile.BendingStiffnessRoot = 0.0f;
            chainProfile.BendingStiffnessTip = 0.0f;

            SolverConfig config = SolverConfig.Default;
            config.DragLinearNormal = 0.0f;
            config.DragLinearTangent = 0.0f;
            config.DragQuadNormal = 0.0f;
            config.DragQuadTangent = 0.0f;

            // TieFrame は水平 (+Z) のままでも、剛性ゼロなら第0セグメントは固定されず真下へ振り落ちる
            TieFrame tie = new TieFrame(new float3(0.0f, 1.5f, 0.0f), quaternion.identity);
            using var solver = new PonytailSolver(chainProfile, config, tie, Allocator.Temp);

            solver.StepSubsteps(480, config.FixedSubstepDt, TieFramePair.Stationary(tie), BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
            AssertAllFinite(solver.State);

            float3 d3Root = CosseratMath.Director3(solver.State.Orientations[solver.State.GetSegmentIndex(0, 0)]);
            Assert.Less(d3Root.y, -0.25f, "Zero-stiffness chain must pivot freely downward at root rather than clamping to +Z.");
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
