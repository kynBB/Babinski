using System;
using Babinski.Physics.Config;
using Babinski.Physics.Data;
using Babinski.Physics.Diagnostics;
using Babinski.Physics.Solver;
using Unity.Collections;
using Unity.Mathematics;

namespace Babinski.Physics.Tests
{
    /// <summary>
    /// 実物レンジ KPI（1次固有周期・30°解放10%減衰時間・根元→毛先伝播遅延）の計測結果レポート。
    /// </summary>
    public struct PonytailKpiReport
    {
        public float NaturalPeriodSeconds;
        public float DecayTimeTo10PercentSeconds;
        public float OnsetPropagationDelaySeconds;
        public float CrossCorrelationDelaySeconds;
        public float MaxLengthErrorRatio;
        public bool IsAllFinite;
    }

    /// <summary>
    /// 完全合成入力のみでポニーテールの実物レンジ KPI 3指標を計測する NUnit テスト専用検証ヘルパー。
    /// 計測対象は代表 1 ガイドロッド（<c>RodCount == 1</c>）とする。
    /// </summary>
    public static class PhysicsKpiMeasurer
    {
        private static readonly float3 DefaultTiePos = new float3(0.0f, 1.5f, 0.0f);

        /// <summary>
        /// 既定 16 本バンドルにおける代表的な 1 ガイドロッド相当の HairProfile を返す。
        /// BendingStiffnessRoot/Tip が 1 ロッドあたり値であるため、1 本換算時は TotalMassKg も 1/RodCount に合わせる。
        /// </summary>
        public static HairProfile CreateSingleRepresentativeRodProfile(in HairProfile bundleProfile)
        {
            HairProfile single = bundleProfile.Sanitized();
            int originalRods = math.max(1, single.RodCount);
            single.RodCount = 1;
            single.TotalMassKg = single.TotalMassKg / originalRods;
            return single.Sanitized();
        }

        /// <summary>
        /// 指定ロッドの静止姿勢を TieFrame 原点まわりの Z 軸回転で剛体傾斜させ、伸縮ショックゼロで初期角を与える。
        /// </summary>
        public static void ApplyRigidLateralTiltAroundTie(PonytailState state, float3 tiePosition, float tiltAngleRadians)
        {
            quaternion tilt = quaternion.RotateZ(tiltAngleRadians);

            for (int i = 0; i < state.TotalNodeCount; i++)
            {
                float3 offset = state.Positions[i] - tiePosition;
                float3 rotated = tiePosition + math.mul(tilt, offset);
                state.Positions[i] = rotated;
                state.PrevPositions[i] = rotated;
                state.Velocities[i] = float3.zero;
            }

            for (int j = 0; j < state.TotalSegmentCount; j++)
            {
                quaternion rotatedQ = math.normalizesafe(math.mul(tilt, state.Orientations[j]));
                state.Orientations[j] = rotatedQ;
                state.PrevOrientations[j] = rotatedQ;
                state.AngularVelocities[j] = float3.zero;
            }

            state.ClearLagrangeMultipliers();
        }

        /// <summary>
        /// 代表 1 ガイドロッド（<c>RodCount == 1</c>）に対して、
        /// 1次固有周期・30°解放10%減衰時間・根元→毛先伝播遅延の3大実物レンジ KPI を計測する。
        /// 複数ロッドのバンドル設定を計測する場合は事前に <see cref="CreateSingleRepresentativeRodProfile"/> で 1 本換算すること。
        /// </summary>
        /// <exception cref="ArgumentException"><paramref name="rawProfile"/> のサニタイズ後 <c>RodCount</c> が 1 でない場合。</exception>
        public static PonytailKpiReport MeasureStandardPonytailKpis(in HairProfile rawProfile, in SolverConfig rawConfig)
        {
            HairProfile profile = rawProfile.Sanitized();
            if (profile.RodCount != 1)
            {
                throw new ArgumentException(
                    $"MeasureStandardPonytailKpis requires a single representative rod profile (RodCount == 1), but got RodCount={profile.RodCount}. Call CreateSingleRepresentativeRodProfile first.",
                    nameof(rawProfile));
            }

            SolverConfig config = rawConfig.Sanitized();
            float dt = config.FixedSubstepDt;
            TieFrame tie = new TieFrame(DefaultTiePos, quaternion.identity);
            TieFramePair stationary = TieFramePair.Stationary(tie);

            bool allFinite = true;
            float maxLengthError = 0.0f;

            // 1. 1次固有周期 T1（重力静定後、微小 5° 横傾斜解放）
            float naturalPeriod;
            using (var solver = new PonytailSolver(profile, config, tie, Allocator.Temp))
            {
                int settleSteps = (int)math.round(1.5f / dt);
                StepAndAuditSubsteps(solver, settleSteps, dt, stationary, profile.LengthMeters, ref allFinite, ref maxLengthError);

                ApplyRigidLateralTiltAroundTie(solver.State, tie.Position, math.radians(5.0f));

                int measureSteps = (int)math.round(4.0f / dt);
                float[] tipX = new float[measureSteps];
                int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

                for (int k = 0; k < measureSteps; k++)
                {
                    solver.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    tipX[k] = solver.State.Positions[tipIdx].x - tie.Position.x;
                    AuditCurrentState(solver.State, profile.LengthMeters, ref allFinite, ref maxLengthError);
                }

                naturalPeriod = PhysicsKpiMetrics.EstimateFundamentalPeriodSeconds(tipX, dt, 0.0f, 0.20f);
            }

            // 2. 30° 解放 10% 減衰時間
            float decayTime10;
            using (var solver = new PonytailSolver(profile, config, tie, Allocator.Temp))
            {
                int settleSteps = (int)math.round(1.5f / dt);
                StepAndAuditSubsteps(solver, settleSteps, dt, stationary, profile.LengthMeters, ref allFinite, ref maxLengthError);

                ApplyRigidLateralTiltAroundTie(solver.State, tie.Position, math.radians(30.0f));

                int measureSteps = (int)math.round(8.0f / dt);
                float[] tipX = new float[measureSteps];
                int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);

                for (int k = 0; k < measureSteps; k++)
                {
                    solver.StepSubsteps(1, dt, stationary, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                    tipX[k] = solver.State.Positions[tipIdx].x - tie.Position.x;
                    AuditCurrentState(solver.State, profile.LengthMeters, ref allFinite, ref maxLengthError);
                }

                decayTime10 = PhysicsKpiMetrics.EstimateDecayTimeToRatioSeconds(tipX, dt, 0.10f, 0.0f);
            }

            // 3. 根元→毛先 伝播遅延（静定後に根元へ 80ms の滑らかな横パルス変位を与える）
            float onsetDelay;
            float xcorrDelay;
            using (var solver = new PonytailSolver(profile, config, tie, Allocator.Temp))
            {
                int settleSteps = (int)math.round(1.5f / dt);
                StepAndAuditSubsteps(solver, settleSteps, dt, stationary, profile.LengthMeters, ref allFinite, ref maxLengthError);

                const float pulseDuration = 0.08f;
                const float pulseAmplitude = 0.03f;
                int measureSteps = (int)math.round(0.60f / dt);
                float[] rootX = new float[measureSteps];
                float[] tipX = new float[measureSteps];
                int tipIdx = solver.State.GetNodeIndex(0, profile.SegmentsPerRod);
                float prePulseTipX = solver.State.Positions[tipIdx].x - tie.Position.x;

                TieFrame prevTie = tie;
                for (int k = 0; k < measureSteps; k++)
                {
                    float t = (k + 1) * dt;
                    float dx = t <= pulseDuration
                        ? pulseAmplitude * math.sin(math.PI * (t / pulseDuration))
                        : 0.0f;

                    TieFrame currTie = new TieFrame(tie.Position + new float3(dx, 0.0f, 0.0f), tie.Rotation);
                    TieFramePair pair = new TieFramePair(prevTie, currTie);

                    solver.StepSubsteps(1, dt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);

                    rootX[k] = dx;
                    tipX[k] = solver.State.Positions[tipIdx].x - tie.Position.x;
                    AuditCurrentState(solver.State, profile.LengthMeters, ref allFinite, ref maxLengthError);

                    prevTie = currTie;
                }

                onsetDelay = PhysicsKpiMetrics.EstimateOnsetPropagationDelaySeconds(rootX, tipX, dt, 0.15f, 0.0f, prePulseTipX);
                xcorrDelay = PhysicsKpiMetrics.EstimateCrossCorrelationLagSeconds(rootX, tipX, dt, 0.40f);
            }

            bool kpisFinite = math.isfinite(naturalPeriod) &&
                              math.isfinite(decayTime10) &&
                              math.isfinite(onsetDelay) &&
                              math.isfinite(xcorrDelay) &&
                              math.isfinite(maxLengthError);

            return new PonytailKpiReport
            {
                NaturalPeriodSeconds = naturalPeriod,
                DecayTimeTo10PercentSeconds = decayTime10,
                OnsetPropagationDelaySeconds = onsetDelay,
                CrossCorrelationDelaySeconds = xcorrDelay,
                MaxLengthErrorRatio = maxLengthError,
                IsAllFinite = allFinite && kpisFinite
            };
        }

        private static void StepAndAuditSubsteps(
            PonytailSolver solver,
            int substepCount,
            float dt,
            in TieFramePair pair,
            float expectedLength,
            ref bool allFinite,
            ref float maxLengthError)
        {
            for (int k = 0; k < substepCount; k++)
            {
                solver.StepSubsteps(1, dt, pair, BodySdfRigPair.Empty, WindField.Calm, Stage2Input.Empty);
                AuditCurrentState(solver.State, expectedLength, ref allFinite, ref maxLengthError);
            }
        }

        private static void AuditCurrentState(
            PonytailState state,
            float expectedLength,
            ref bool allFinite,
            ref float maxLengthError)
        {
            allFinite &= PhysicsKpiMetrics.AreAllValuesFinite(state);
            float err = PhysicsKpiMetrics.ComputeMaxRelativeLengthError(state, expectedLength);
            if (!math.isfinite(err))
            {
                allFinite = false;
                maxLengthError = float.NaN;
                return;
            }

            if (math.isfinite(maxLengthError))
            {
                maxLengthError = math.max(maxLengthError, err);
            }
        }
    }
}
