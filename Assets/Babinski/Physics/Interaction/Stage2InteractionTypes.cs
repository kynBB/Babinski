using System;
using Babinski.Physics.Collision;
using Babinski.Physics.Data;
using Babinski.Physics.Solver;
using Unity.Mathematics;

namespace Babinski.Physics.Interaction
{
    /// <summary>
    /// Stage 1 / Stage 2 スタジオのインタラクションモード。
    /// </summary>
    public enum Stage2InteractionMode : byte
    {
        /// <summary>観察モード（左ドラッグ＝カメラオービット、LookAt IK・プリセット動作有効）。</summary>
        Observe = 0,

        /// <summary>掴むモード（レイキャストで毛束を摘まんで引っ張る＆張力超過ですり抜け）。</summary>
        Grab = 1,

        /// <summary>撫でる／かき分けるモード（見えない動的球体コリジョンで押す・割る・肩前へ運ぶ）。</summary>
        Stroke = 2,

        /// <summary>頭を振るモード（LookAt IK・プリセット動作と排他で頭部を直接ドラッグ振り）。</summary>
        HeadDrag = 3
    }

    /// <summary>
    /// 撫でる・かき分ける動的球体コリジョンのサイズプリセット。
    /// </summary>
    public enum StrokeSphereSizePreset : byte
    {
        /// <summary>指（半径 2.2 cm）：毛束を細かくかき分ける・割る用途。</summary>
        Finger = 0,

        /// <summary>手のひら（半径 5.5 cm）：毛束をまとめて撫でる・肩の前へ運ぶ用途。</summary>
        Palm = 1,

        /// <summary>カスタム半径。</summary>
        Custom = 2
    }

    /// <summary>
    /// レイキャストで選択された単一ガイドロッド節のヒット情報。
    /// </summary>
    public struct GrabPickHit
    {
        public bool Valid;
        public int RodIndex;
        public int NodeIndex;
        public float3 NodeWorldPos;
        public float RayDistance;
        public float DistanceToRay;
    }

    /// <summary>
    /// 最大 4 本（Stage2Input.MaxGrabPins）のガイドロッド節を同時保持する掴みクラスタ（Zero-GC 値型）。
    /// </summary>
    public struct GrabPinCluster
    {
        public int Count;
        public float3 AnchorWorldPos;
        public float3 PrevAnchorWorldPos;

        public int Rod0, Rod1, Rod2, Rod3;
        public int Node0, Node1, Node2, Node3;
        public float3 Offset0, Offset1, Offset2, Offset3;

        public static GrabPinCluster Empty => default;

        public bool HasSelection => Count > 0;

        public void GetSlot(int index, out int rodIndex, out int nodeIndex, out float3 localOffset)
        {
            switch (index)
            {
                case 0: rodIndex = Rod0; nodeIndex = Node0; localOffset = Offset0; break;
                case 1: rodIndex = Rod1; nodeIndex = Node1; localOffset = Offset1; break;
                case 2: rodIndex = Rod2; nodeIndex = Node2; localOffset = Offset2; break;
                case 3: rodIndex = Rod3; nodeIndex = Node3; localOffset = Offset3; break;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "GrabPinCluster slot must be in [0, 3].");
            }
        }

        public void SetSlot(int index, int rodIndex, int nodeIndex, float3 localOffset)
        {
            switch (index)
            {
                case 0: Rod0 = rodIndex; Node0 = nodeIndex; Offset0 = localOffset; break;
                case 1: Rod1 = rodIndex; Node1 = nodeIndex; Offset1 = localOffset; break;
                case 2: Rod2 = rodIndex; Node2 = nodeIndex; Offset2 = localOffset; break;
                case 3: Rod3 = rodIndex; Node3 = nodeIndex; Offset3 = localOffset; break;
                default: throw new ArgumentOutOfRangeException(nameof(index), index, "GrabPinCluster slot must be in [0, 3].");
            }

            if (index >= Count)
            {
                Count = index + 1;
            }
        }

        /// <summary>
        /// 掴みクラスタから Stage2Input の GrabPin スロット群を構築する（サブステップ補間対応）。
        /// 再利用される Stage2Input に旧フレームの有効ピンが残留しないよう、[Count, MaxGrabPins) の
        /// 未使用スロットも必ず Active = false で上書きし、GrabPinCount も更新する。
        /// </summary>
        public void WriteToStage2Input(
            ref Stage2Input stage2Input,
            float compliance,
            float maxTensionNewtons,
            bool active)
        {
            int count = math.clamp(Count, 0, Stage2Input.MaxGrabPins);
            float safeCompliance = math.max(0.0f, compliance);
            float safeMaxTension = math.max(0.0f, maxTensionNewtons);

            for (int p = 0; p < count; p++)
            {
                GetSlot(p, out int rod, out int node, out float3 offset);
                stage2Input.SetGrabPin(p, new GrabPinInput
                {
                    RodIndex = rod,
                    NodeIndex = node,
                    PrevTargetWorldPos = PrevAnchorWorldPos + offset,
                    TargetWorldPos = AnchorWorldPos + offset,
                    InterpolateTarget = true,
                    Compliance = safeCompliance,
                    MaxTensionNewtons = safeMaxTension,
                    Active = active
                });
            }

            for (int p = count; p < Stage2Input.MaxGrabPins; p++)
            {
                stage2Input.SetGrabPin(p, default);
            }

            stage2Input.GrabPinCount = active ? count : 0;
        }
    }

    /// <summary>
    /// 画面レイからガイドロッドの自由節（i >= 1）を選択する純粋 C# ピッカー（UnityEngine 非依存・Zero-GC）。
    /// </summary>
    public static class Stage2RayPicker
    {
        /// <summary>
        /// レイに最も近い自由ガイドロッド節（第0固定根元を除外）を探索する。
        /// </summary>
        public static GrabPickHit PickClosestNode(
            PonytailState state,
            float3 rayOrigin,
            float3 rayDirection,
            float maxPickRadiusMeters = 0.065f)
        {
            if (state == null || !state.IsCreated ||
                !math.all(math.isfinite(rayOrigin)) || !math.all(math.isfinite(rayDirection)))
            {
                return default;
            }

            float dirLenSq = math.lengthsq(rayDirection);
            if (dirLenSq <= 1e-10f)
            {
                return default;
            }

            float3 dir = rayDirection * math.rsqrt(dirLenSq);
            float maxRadius = math.max(0.005f, maxPickRadiusMeters);
            float maxRadiusSq = maxRadius * maxRadius;

            GrabPickHit best = default;
            float bestScore = float.PositiveInfinity;

            for (int r = 0; r < state.RodCount; r++)
            {
                // 第0粒子は TieFrame 固定端（InvMass == 0）のため掴み対象から除外
                for (int i = 1; i < state.NodesPerRod; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 p = state.Positions[idx];
                    float3 toNode = p - rayOrigin;
                    float along = math.dot(toNode, dir);
                    if (along <= 0.02f)
                    {
                        continue;
                    }

                    float3 closestOnRay = rayOrigin + dir * along;
                    float distSq = math.distancesq(p, closestOnRay);
                    if (distSq > maxRadiusSq)
                    {
                        continue;
                    }

                    float distToRay = math.sqrt(distSq);
                    // レイからの垂直距離を主指標とし、ほぼ同距離なら手前側を優先
                    float score = distToRay + along * 0.015f;
                    if (score < bestScore)
                    {
                        bestScore = score;
                        best = new GrabPickHit
                        {
                            Valid = true,
                            RodIndex = r,
                            NodeIndex = i,
                            NodeWorldPos = p,
                            RayDistance = along,
                            DistanceToRay = distToRay
                        };
                    }
                }
            }

            return best;
        }

        /// <summary>
        /// レイヒットを主節とし、指先つまみ半径内にある近接ガイドロッドを最大 maxClusterPins 本（1..4）収集する。
        /// 各ロッドの相対オフセットを保持するため、複数ロッドを掴んでも1点へ潰れず自然な束感を保つ。
        /// </summary>
        public static GrabPinCluster BuildPinchCluster(
            PonytailState state,
            in GrabPickHit primaryHit,
            int maxClusterPins = Stage2Input.MaxGrabPins,
            float clusterRadiusMeters = 0.040f)
        {
            if (state == null || !state.IsCreated || !primaryHit.Valid)
            {
                return GrabPinCluster.Empty;
            }

            int limit = math.clamp(maxClusterPins, 1, Stage2Input.MaxGrabPins);
            float radiusSq = math.max(0.005f, clusterRadiusMeters);
            radiusSq *= radiusSq;

            GrabPinCluster cluster = GrabPinCluster.Empty;
            cluster.AnchorWorldPos = primaryHit.NodeWorldPos;
            cluster.PrevAnchorWorldPos = primaryHit.NodeWorldPos;
            cluster.SetSlot(0, primaryHit.RodIndex, primaryHit.NodeIndex, float3.zero);

            if (limit == 1 || state.RodCount <= 1)
            {
                return cluster;
            }

            // 最大 3 本の追加近接ロッドを選択ソート（ヒープ確保ゼロ）
            int candRod0 = -1, candRod1 = -1, candRod2 = -1;
            int candNode0 = -1, candNode1 = -1, candNode2 = -1;
            float candDist0 = float.PositiveInfinity, candDist1 = float.PositiveInfinity, candDist2 = float.PositiveInfinity;
            float3 candOff0 = float3.zero, candOff1 = float3.zero, candOff2 = float3.zero;

            for (int r = 0; r < state.RodCount; r++)
            {
                if (r == primaryHit.RodIndex)
                {
                    continue;
                }

                // 同じ弧長近傍（±2 節）で最も近い自由節を探す
                int minNode = math.max(1, primaryHit.NodeIndex - 2);
                int maxNode = math.min(state.NodesPerRod - 1, primaryHit.NodeIndex + 2);

                int bestNodeForRod = -1;
                float bestDistSqForRod = float.PositiveInfinity;
                float3 bestOffsetForRod = float3.zero;

                for (int i = minNode; i <= maxNode; i++)
                {
                    int idx = state.GetNodeIndex(r, i);
                    if (state.InvMasses[idx] <= 0.0f)
                    {
                        continue;
                    }

                    float3 offset = state.Positions[idx] - primaryHit.NodeWorldPos;
                    float dSq = math.lengthsq(offset);
                    if (dSq <= radiusSq && dSq < bestDistSqForRod)
                    {
                        bestDistSqForRod = dSq;
                        bestNodeForRod = i;
                        bestOffsetForRod = offset;
                    }
                }

                if (bestNodeForRod < 0)
                {
                    continue;
                }

                if (bestDistSqForRod < candDist0)
                {
                    candDist2 = candDist1; candRod2 = candRod1; candNode2 = candNode1; candOff2 = candOff1;
                    candDist1 = candDist0; candRod1 = candRod0; candNode1 = candNode0; candOff1 = candOff0;
                    candDist0 = bestDistSqForRod; candRod0 = r; candNode0 = bestNodeForRod; candOff0 = bestOffsetForRod;
                }
                else if (bestDistSqForRod < candDist1)
                {
                    candDist2 = candDist1; candRod2 = candRod1; candNode2 = candNode1; candOff2 = candOff1;
                    candDist1 = bestDistSqForRod; candRod1 = r; candNode1 = bestNodeForRod; candOff1 = bestOffsetForRod;
                }
                else if (bestDistSqForRod < candDist2)
                {
                    candDist2 = bestDistSqForRod; candRod2 = r; candNode2 = bestNodeForRod; candOff2 = bestOffsetForRod;
                }
            }

            if (cluster.Count < limit && candRod0 >= 0) cluster.SetSlot(cluster.Count, candRod0, candNode0, candOff0);
            if (cluster.Count < limit && candRod1 >= 0) cluster.SetSlot(cluster.Count, candRod1, candNode1, candOff1);
            if (cluster.Count < limit && candRod2 >= 0) cluster.SetSlot(cluster.Count, candRod2, candNode2, candOff2);

            return cluster;
        }

        /// <summary>
        /// 掴みターゲット位置を最大並進速度でクランプ更新し、急なマウス移動による数値ショックを防ぐ。
        /// </summary>
        public static float3 StepGrabAnchor(
            float3 currentAnchor,
            float3 desiredTarget,
            float deltaTime,
            float maxSpeedMetersPerSec = 4.0f,
            float responsiveness = 36.0f)
        {
            if (!math.all(math.isfinite(currentAnchor)))
            {
                return math.all(math.isfinite(desiredTarget)) ? desiredTarget : float3.zero;
            }

            if (!math.all(math.isfinite(desiredTarget)))
            {
                return currentAnchor;
            }

            float dt = math.clamp(deltaTime, 0.0f, 0.05f);
            if (dt <= 1e-6f)
            {
                return currentAnchor;
            }

            float alpha = 1.0f - math.exp(-math.max(1.0f, responsiveness) * dt);
            float3 rawDelta = (desiredTarget - currentAnchor) * alpha;
            float maxStep = math.max(0.25f, maxSpeedMetersPerSec) * dt;
            return currentAnchor + CosseratMath.ClampMagnitude(rawDelta, maxStep);
        }

        /// <summary>
        /// 全ガイドロッド中腹ノードのワールド重心を算出する（撫で操作の既定ドラッグ面深度算出用）。
        /// </summary>
        public static float3 ComputeBundleCentroid(PonytailState state, float3 fallback)
        {
            if (state == null || !state.IsCreated || state.RodCount <= 0)
            {
                return fallback;
            }

            int midNode = math.clamp(state.SegmentsPerRod / 2, 1, state.NodesPerRod - 1);
            float3 sum = float3.zero;
            int valid = 0;

            for (int r = 0; r < state.RodCount; r++)
            {
                float3 p = state.Positions[state.GetNodeIndex(r, midNode)];
                if (math.all(math.isfinite(p)))
                {
                    sum += p;
                    valid++;
                }
            }

            return valid > 0 ? sum / valid : fallback;
        }
    }

    /// <summary>
    /// 撫でる・かき分ける動的球体コリジョンの移動・速度クランプ・ボディ保護設定（SI 単位系）。
    /// </summary>
    public struct DynamicSphereMotionConfig
    {
        public float RadiusMeters;
        public float Friction;
        public float MaxSpeedMetersPerSec;
        public float Responsiveness;

        /// <summary>
        /// ボディ SDF 表面に対する球体「中心」の最小クリアランス比（球体半径に対する倍率）。
        /// 既定 0.35 では球体中心を体表から 0.35 * Radius 以上外側へ保ちつつ、球体表面は最大 0.65 * Radius まで
        /// 肩・首元のくぼみへ重なることを許容することで、体表に密着した毛束をすくい上げやすくし、
        /// かつ球体中心が胴体内部へ深く潜り込むのを防ぐ（毛束の非貫通は後段の BodySdfCollision.Project が担保する）。
        /// </summary>
        public float BodySurfaceCenterMarginRatio;

        public static DynamicSphereMotionConfig Finger => new DynamicSphereMotionConfig
        {
            RadiusMeters = 0.022f,
            Friction = 0.28f,
            MaxSpeedMetersPerSec = 3.2f,
            Responsiveness = 42.0f,
            BodySurfaceCenterMarginRatio = 0.35f
        };

        public static DynamicSphereMotionConfig Palm => new DynamicSphereMotionConfig
        {
            RadiusMeters = 0.055f,
            Friction = 0.42f,
            MaxSpeedMetersPerSec = 3.2f,
            Responsiveness = 36.0f,
            BodySurfaceCenterMarginRatio = 0.35f
        };

        public DynamicSphereMotionConfig Sanitized()
        {
            DynamicSphereMotionConfig c = this;
            c.RadiusMeters = math.clamp(c.RadiusMeters, 0.012f, 0.12f);
            c.Friction = math.clamp(c.Friction, 0.0f, 1.0f);
            c.MaxSpeedMetersPerSec = math.clamp(c.MaxSpeedMetersPerSec, 0.25f, 6.0f);
            c.Responsiveness = math.clamp(c.Responsiveness, 4.0f, 120.0f);
            c.BodySurfaceCenterMarginRatio = math.clamp(c.BodySurfaceCenterMarginRatio, 0.0f, 1.2f);
            return c;
        }
    }

    /// <summary>
    /// 動的インタラクション球の連続移動状態（Zero-GC 値型）。
    /// </summary>
    public struct DynamicSphereMotionState
    {
        public bool IsActive;
        public float3 PrevCenter;
        public float3 CurrCenter;

        public static DynamicSphereMotionState Inactive => default;
    }

    /// <summary>
    /// 撫でる・かき分ける動的球体コリジョンの速度クランプ＆ボディ表面ガイド付きドライバ（純粋 C# / Zero-GC）。
    /// </summary>
    public static class DynamicSphereDriver
    {
        public static float GetPresetRadiusMeters(StrokeSphereSizePreset preset)
        {
            switch (preset)
            {
                case StrokeSphereSizePreset.Finger: return DynamicSphereMotionConfig.Finger.RadiusMeters;
                case StrokeSphereSizePreset.Palm: return DynamicSphereMotionConfig.Palm.RadiusMeters;
                default: return DynamicSphereMotionConfig.Finger.RadiusMeters;
            }
        }

        public static float GetPresetFriction(StrokeSphereSizePreset preset)
        {
            switch (preset)
            {
                case StrokeSphereSizePreset.Finger: return DynamicSphereMotionConfig.Finger.Friction;
                case StrokeSphereSizePreset.Palm: return DynamicSphereMotionConfig.Palm.Friction;
                default: return DynamicSphereMotionConfig.Finger.Friction;
            }
        }

        /// <summary>
        /// 球体接触を開始する（開始フレームでワープ速度を発生させないよう Prev == Curr で初期化）。
        /// </summary>
        public static void Begin(
            ref DynamicSphereMotionState state,
            float3 initialWorldPos,
            in DynamicSphereMotionConfig rawConfig,
            in BodySdfRigPair bodySdfRigPair)
        {
            DynamicSphereMotionConfig cfg = rawConfig.Sanitized();
            float3 safePos = math.all(math.isfinite(initialWorldPos)) ? initialWorldPos : float3.zero;
            safePos = ProjectCenterOutsideDeepBody(safePos, cfg, bodySdfRigPair);

            state.IsActive = true;
            state.PrevCenter = safePos;
            state.CurrCenter = safePos;
        }

        /// <summary>
        /// 1 フレーム分だけ動的球体を目標位置へ安全速度クランプ付きで追従させ、Stage2Input 用の DynamicSphereInput を生成する。
        /// </summary>
        public static DynamicSphereInput Step(
            ref DynamicSphereMotionState state,
            float3 desiredWorldPos,
            float deltaTime,
            in DynamicSphereMotionConfig rawConfig,
            in BodySdfRigPair bodySdfRigPair)
        {
            DynamicSphereMotionConfig cfg = rawConfig.Sanitized();
            if (!state.IsActive)
            {
                Begin(ref state, desiredWorldPos, cfg, bodySdfRigPair);
            }

            float3 prev = state.CurrCenter;
            float3 target = math.all(math.isfinite(desiredWorldPos)) ? desiredWorldPos : prev;
            target = ProjectCenterOutsideDeepBody(target, cfg, bodySdfRigPair);

            float dt = math.clamp(deltaTime, 0.0f, 0.05f);
            float3 next = prev;

            if (dt > 1e-6f)
            {
                float alpha = 1.0f - math.exp(-cfg.Responsiveness * dt);
                float3 rawDelta = (target - prev) * alpha;
                float maxStep = cfg.MaxSpeedMetersPerSec * dt;
                next = prev + CosseratMath.ClampMagnitude(rawDelta, maxStep);
                next = ProjectCenterOutsideDeepBody(next, cfg, bodySdfRigPair);

                // ボディ SDF 押し出し補正後も実効移動量が MaxSpeedMetersPerSec * dt を超過しないよう再クランプする
                next = prev + CosseratMath.ClampMagnitude(next - prev, maxStep);
            }

            state.PrevCenter = prev;
            state.CurrCenter = next;

            return new DynamicSphereInput
            {
                PrevCenter = prev,
                CurrCenter = next,
                Radius = cfg.RadiusMeters,
                Friction = cfg.Friction,
                Active = true
            };
        }

        public static void End(ref DynamicSphereMotionState state)
        {
            state.IsActive = false;
        }

        /// <summary>
        /// 球体中心がボディ SDF 内部へ深く潜らないよう、中心の最小クリアランス（RadiusMeters * BodySurfaceCenterMarginRatio）へ押し戻す。
        /// </summary>
        private static float3 ProjectCenterOutsideDeepBody(
            float3 center,
            in DynamicSphereMotionConfig cfg,
            in BodySdfRigPair bodySdfRigPair)
        {
            if (bodySdfRigPair.PrimitiveCount <= 0 || cfg.BodySurfaceCenterMarginRatio <= 0.0f)
            {
                return center;
            }

            float minDist = cfg.RadiusMeters * cfg.BodySurfaceCenterMarginRatio;
            SdfSample sample = BodySdfEvaluator.Evaluate(bodySdfRigPair, 1.0f, 1.0f, center);
            if (math.isfinite(sample.Distance) && sample.Distance < minDist)
            {
                float push = minDist - sample.Distance;
                return center + sample.Normal * push;
            }

            return center;
        }
    }
}
