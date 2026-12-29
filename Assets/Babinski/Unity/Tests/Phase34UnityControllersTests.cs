using System;
using System.Reflection;
using Babinski.Physics.Data;
using Babinski.Physics.Interaction;
using Babinski.Unity.Character;
using Babinski.Unity.Interaction;
using Babinski.Unity.UI;
using NUnit.Framework;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// Issue #42（PR #26・#28 Unity コントローラ §7 Minor 回収）の EditMode 回帰テストスイート。
    /// - HumanoidLookAtIkController: 首・頭 rest 取得フラグと目ボーン解決済みフラグの分離
    /// - HumanoidStandardMotionDriver: 絶対適用フォールバック -> additive 切替直後の Animator 未評価ガード
    /// - Stage2InteractionController: モード別解放フラグ分離・ResetInteractionState 明示ゼロ化・プリセット同期・Zero-GC 表示名
    /// - DebugOrbitCamera: ExternalSuppressLeftDragOrbit の左ドラッグ＋Shift+ホイール抑止契約
    /// </summary>
    public sealed class Phase34UnityControllersTests
    {
        [Test]
        public void HumanoidLookAtIkController_SeparatesNeckHeadRestPoseFromEyeBoneResolution()
        {
            GameObject root = new GameObject("LookAtTestRoot");
            GameObject neckGo = new GameObject("Neck");
            GameObject headGo = new GameObject("Head");
            GameObject otherRoot = new GameObject("LookAtOtherRoot");
            try
            {
                neckGo.transform.SetParent(root.transform, false);
                headGo.transform.SetParent(neckGo.transform, false);

                Quaternion initialNeckRot = Quaternion.Euler(5.0f, -8.0f, 2.0f);
                Quaternion initialHeadRot = Quaternion.Euler(-4.0f, 12.0f, 0.0f);
                neckGo.transform.localRotation = initialNeckRot;
                headGo.transform.localRotation = initialHeadRot;

                Hs2CharacterRigBinding rig = root.AddComponent<Hs2CharacterRigBinding>();
                // TargetAnimator は null（非 Humanoid）のまま、Neck/Head だけ解決済みの状態を模擬
                SetPrivateField(rig, "_hasResolvedBones", true);
                SetPrivateField(rig, "_isBound", true);
                SetPrivateField(rig, "_neck", neckGo.transform);
                SetPrivateField(rig, "_head", headGo.transform);

                HumanoidLookAtIkController lookAt = root.AddComponent<HumanoidLookAtIkController>();
                lookAt.Configure(rig);

                // 首・頭 rest は取得済みだが、非 Humanoid のため目ボーン解決フラグは false のまま維持されること
                Assert.IsTrue(lookAt.HasCapturedRestPose, "Neck/Head rest pose should be captured independently of Humanoid eye resolution.");
                Assert.IsFalse(lookAt.HasResolvedEyeBones, "Eye bone resolution flag must stay false while TargetAnimator is null / non-Humanoid.");
                Assert.IsNull(lookAt.LeftEyeBone);
                Assert.IsNull(lookAt.RightEyeBone);

                // 非 Humanoid Animator を割り当てて再 Configure しても、首・頭 rest 姿勢は上書きされず目ボーン未解決のまま再試行可能であること
                Animator nonHumanAnim = root.AddComponent<Animator>();
                SetPrivateField(rig, "_animator", nonHumanAnim);
                neckGo.transform.localRotation = Quaternion.Euler(20.0f, 30.0f, 0.0f);
                headGo.transform.localRotation = Quaternion.Euler(15.0f, -25.0f, 0.0f);

                lookAt.Configure(rig);
                Assert.IsTrue(lookAt.HasCapturedRestPose);
                Assert.IsFalse(lookAt.HasResolvedEyeBones, "Non-Humanoid Animator must not mark eye bones as resolved.");

                // ResetLookAt() で初回取得した rest 回転（上書きされていないこと）へ正確に戻ること
                lookAt.ResetLookAt();
                Assert.Less(Quaternion.Angle(initialNeckRot, neckGo.transform.localRotation), 1e-3f, "Neck rest pose must not be overwritten by later Configure calls.");
                Assert.Less(Quaternion.Angle(initialHeadRot, headGo.transform.localRotation), 1e-3f, "Head rest pose must not be overwritten by later Configure calls.");

                // 別リグへ Configure で切り替えた場合は両フラグがリセットされること
                Hs2CharacterRigBinding otherRig = otherRoot.AddComponent<Hs2CharacterRigBinding>();
                lookAt.Configure(otherRig);
                Assert.IsFalse(lookAt.HasCapturedRestPose);
                Assert.IsFalse(lookAt.HasResolvedEyeBones);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(otherRoot);
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void HumanoidStandardMotionDriver_ResolveAdditiveFrameBase_PreventsSingleFrameCarryoverFromAbsoluteFallback()
        {
            Quaternion restRot = Quaternion.Euler(4.0f, -6.0f, 2.0f);
            Quaternion prevAbsDelta = Quaternion.Euler(0.0f, 35.0f, 0.0f);
            Quaternion writtenByAbsFallback = Quaternion.Normalize(restRot * prevAbsDelta);

            // 1. 絶対適用フォールバック直後に additive へ切替、かつ Animator 未評価（current == writtenByAbsFallback）の場合:
            //    直前の絶対適用姿勢ではなく静止基準姿勢 restRot が frameBase として選ばれること
            Quaternion baseAfterAbsUnupdated = HumanoidStandardMotionDriver.ResolveAdditiveFrameBase(
                current: writtenByAbsFallback,
                restLocalRot: restRot,
                hasPrevAdditive: false,
                lastAdditiveWritten: Quaternion.identity,
                lastAdditiveDelta: Quaternion.identity,
                hasPrevAbsoluteFallback: true,
                lastAbsoluteWritten: writtenByAbsFallback);

            Assert.Less(
                Quaternion.Angle(restRot, baseAfterAbsUnupdated),
                1e-3f,
                "Switching from absolute fallback to additive while Animator has not evaluated must not bake the prior absolute delta into frameBase.");

            // 2. 切替直後に Animator が新姿勢 animPose を既に書き込んでいた場合は、animPose をそのまま基準として尊重すること
            Quaternion animPose = Quaternion.Euler(12.0f, 18.0f, -5.0f);
            Quaternion baseAfterAbsUpdatedByAnimator = HumanoidStandardMotionDriver.ResolveAdditiveFrameBase(
                current: animPose,
                restLocalRot: restRot,
                hasPrevAdditive: false,
                lastAdditiveWritten: Quaternion.identity,
                lastAdditiveDelta: Quaternion.identity,
                hasPrevAbsoluteFallback: true,
                lastAbsoluteWritten: writtenByAbsFallback);

            Assert.Less(
                Quaternion.Angle(animPose, baseAfterAbsUpdatedByAnimator),
                1e-3f,
                "When Animator has written a new pose after switching to additive, that Animator pose must be used as frameBase.");

            // 3. 通常の additive 連続フレームで Animator が未更新（カリング／カーブ未駆動）だった場合は直前デルタを逆回転除去すること
            Quaternion prevAddDelta = Quaternion.Euler(10.0f, 20.0f, 0.0f);
            Quaternion writtenByAdditive = Quaternion.Normalize(animPose * prevAddDelta);
            Quaternion baseAfterAddUnupdated = HumanoidStandardMotionDriver.ResolveAdditiveFrameBase(
                current: writtenByAdditive,
                restLocalRot: restRot,
                hasPrevAdditive: true,
                lastAdditiveWritten: writtenByAdditive,
                lastAdditiveDelta: prevAddDelta,
                hasPrevAbsoluteFallback: false,
                lastAbsoluteWritten: Quaternion.identity);

            Assert.Less(
                Quaternion.Angle(animPose, baseAfterAddUnupdated),
                1e-3f,
                "Unupdated additive bone must strip the previous additive delta rather than drifting.");
        }

        [Test]
        public void Stage2InteractionController_DecouplesReleaseFlagsResetsAllInputFlagsSyncsPresetAndZeroGcNames()
        {
            GameObject root = new GameObject("Stage2ControllerTestRoot");
            GameObject camGo = new GameObject("Stage2TestCamera");
            try
            {
                camGo.AddComponent<Camera>();
                DebugOrbitCamera orbitCam = camGo.AddComponent<DebugOrbitCamera>();
                HumanoidLookAtIkController lookAt = root.AddComponent<HumanoidLookAtIkController>();
                HumanoidStandardMotionDriver motionDriver = root.AddComponent<HumanoidStandardMotionDriver>();
                Stage2InteractionController controller = root.AddComponent<Stage2InteractionController>();
                controller.Configure(
                    runner: null,
                    rigBinding: null,
                    humanoidMotionDriver: motionDriver,
                    lookAtIkController: lookAt,
                    orbitCamera: orbitCam,
                    targetCamera: camGo.GetComponent<Camera>(),
                    hudOverlay: null);

                // 1. GetModeDisplayName は全モードおよび未定義 enum 値で定数文字列を返し、ToString() アロケーションを行わないこと
                Assert.AreEqual("観察", Stage2InteractionController.GetModeDisplayName(Stage2InteractionMode.Observe));
                Assert.AreEqual("掴む", Stage2InteractionController.GetModeDisplayName(Stage2InteractionMode.Grab));
                Assert.AreEqual("撫でる", Stage2InteractionController.GetModeDisplayName(Stage2InteractionMode.Stroke));
                Assert.AreEqual("頭を振る", Stage2InteractionController.GetModeDisplayName(Stage2InteractionMode.HeadDrag));

                string unknownA = Stage2InteractionController.GetModeDisplayName((Stage2InteractionMode)99);
                string unknownB = Stage2InteractionController.GetModeDisplayName((Stage2InteractionMode)255);
                Assert.AreEqual("不明", unknownA);
                Assert.IsTrue(ReferenceEquals(unknownA, unknownB), "Default branch must return a constant interned string (Zero-GC).");

                // 2. Awake / SetStrokeSizePreset で半径・摩擦がプリセット仕様値と同期し、手動変更で Custom へ遷移すること
                Assert.AreEqual(StrokeSphereSizePreset.Palm, controller.StrokeSizePreset);
                Assert.AreEqual(DynamicSphereDriver.GetPresetRadiusMeters(StrokeSphereSizePreset.Palm), controller.StrokeRadiusMeters, 1e-5f);
                Assert.AreEqual(DynamicSphereDriver.GetPresetFriction(StrokeSphereSizePreset.Palm), controller.StrokeFriction, 1e-5f);

                controller.SetStrokeSizePreset(StrokeSphereSizePreset.Finger);
                Assert.AreEqual(StrokeSphereSizePreset.Finger, controller.StrokeSizePreset);
                Assert.AreEqual(DynamicSphereDriver.GetPresetRadiusMeters(StrokeSphereSizePreset.Finger), controller.StrokeRadiusMeters, 1e-5f);
                Assert.AreEqual(DynamicSphereDriver.GetPresetFriction(StrokeSphereSizePreset.Finger), controller.StrokeFriction, 1e-5f);

                controller.StrokeRadiusMeters = 0.040f;
                Assert.AreEqual(StrokeSphereSizePreset.Custom, controller.StrokeSizePreset);
                Assert.AreEqual(0.040f, controller.StrokeRadiusMeters, 1e-5f);

                // 3. モード別解放フラグ分離: HeadDrag モードで BuildStage2InputForStep を先に呼んでも
                //    _pendingHeadDragRelease および _isLeftDragging を誤消費しないこと
                controller.SetMode(Stage2InteractionMode.HeadDrag);
                Assert.IsTrue(orbitCam.ExternalSuppressLeftDragOrbit);
                Assert.IsTrue(lookAt.ExternalSuppression);
                Assert.IsTrue(motionDriver.ExternalSuppression);

                SetPrivateField(controller, "_isLeftDragging", true);
                SetPrivateField(controller, "_pendingHeadDragRelease", true);

                controller.BuildStage2InputForStep(1.0f / 60.0f, state: null, BodySdfRigPair.Empty);
                Assert.IsTrue(GetPrivateField<bool>(controller, "_pendingHeadDragRelease"), "BuildStage2InputForStep must not consume HeadDrag release flag.");
                Assert.IsTrue(GetPrivateField<bool>(controller, "_isLeftDragging"), "BuildStage2InputForStep must not clear HeadDrag _isLeftDragging before head-drag evaluation.");

                controller.EvaluateAndApplyHeadDragBeforePhysics(1.0f / 60.0f);
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingHeadDragRelease"), "EvaluateAndApplyHeadDragBeforePhysics must consume _pendingHeadDragRelease.");
                Assert.IsFalse(GetPrivateField<bool>(controller, "_isLeftDragging"), "HeadDrag release must clear _isLeftDragging.");

                // 逆に Grab モードの解放フラグは BuildStage2InputForStep が確実に消費すること
                controller.SetMode(Stage2InteractionMode.Grab);
                Assert.IsTrue(orbitCam.ExternalSuppressLeftDragOrbit);
                Assert.IsFalse(lookAt.ExternalSuppression);
                Assert.IsFalse(motionDriver.ExternalSuppression);

                SetPrivateField(controller, "_isLeftDragging", true);
                SetPrivateField(controller, "_pendingPhysicsDragRelease", true);
                controller.EvaluateAndApplyHeadDragBeforePhysics(1.0f / 60.0f);
                Assert.IsTrue(GetPrivateField<bool>(controller, "_pendingPhysicsDragRelease"), "HeadDrag evaluation must not consume physics drag release flag.");

                controller.BuildStage2InputForStep(1.0f / 60.0f, state: null, BodySdfRigPair.Empty);
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingPhysicsDragRelease"));
                Assert.IsFalse(GetPrivateField<bool>(controller, "_isLeftDragging"));

                // 4. ResetInteractionState() が全入力フラグ群を明示ゼロ化すること
                SetPrivateField(controller, "_isLeftDragging", true);
                SetPrivateField(controller, "_pendingGrabPick", true);
                SetPrivateField(controller, "_pendingStrokeBegin", true);
                SetPrivateField(controller, "_pendingPhysicsDragRelease", true);
                SetPrivateField(controller, "_pendingHeadDragRelease", true);

                controller.ResetInteractionState();
                Assert.IsFalse(GetPrivateField<bool>(controller, "_isLeftDragging"));
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingGrabPick"));
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingStrokeBegin"));
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingPhysicsDragRelease"));
                Assert.IsFalse(GetPrivateField<bool>(controller, "_pendingHeadDragRelease"));

                // 5. OnDisable で外部抑止フラグがすべて解除されること
                controller.SetMode(Stage2InteractionMode.HeadDrag);
                controller.enabled = false;
                typeof(Stage2InteractionController)
                    .GetMethod("OnDisable", BindingFlags.Instance | BindingFlags.NonPublic)
                    .Invoke(controller, null);
                Assert.IsFalse(orbitCam.ExternalSuppressLeftDragOrbit);
                Assert.IsFalse(lookAt.ExternalSuppression);
                Assert.IsFalse(motionDriver.ExternalSuppression);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(camGo);
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        [Test]
        public void DebugOrbitCamera_ExternalSuppressLeftDragOrbit_MatchesLeftDragAndShiftScrollContract()
        {
            GameObject camGo = new GameObject("OrbitCameraContractTest");
            try
            {
                camGo.AddComponent<Camera>();
                DebugOrbitCamera cam = camGo.AddComponent<DebugOrbitCamera>();

                // 既定状態（抑止 OFF、AllowLeftDragOrbit = true）: 左・右ドラッグおよび通常／Shift ホイールすべて許可
                Assert.IsTrue(cam.AllowLeftDragOrbit);
                Assert.IsFalse(cam.ExternalSuppressLeftDragOrbit);
                Assert.IsTrue(cam.ShouldConsumeOrbitDrag(mouseButton: 0));
                Assert.IsTrue(cam.ShouldConsumeOrbitDrag(mouseButton: 1));
                Assert.IsFalse(cam.ShouldConsumeOrbitDrag(mouseButton: 2));
                Assert.IsTrue(cam.ShouldConsumeScrollWheel(shiftHeld: false));
                Assert.IsTrue(cam.ShouldConsumeScrollWheel(shiftHeld: true));

                // 抑止 ON: 左ドラッグオービットと Shift + ホイールのみ譲歩し、右ドラッグと通常ホイールは維持
                cam.ExternalSuppressLeftDragOrbit = true;
                Assert.IsFalse(cam.ShouldConsumeOrbitDrag(mouseButton: 0), "Left-drag orbit must be suppressed when ExternalSuppressLeftDragOrbit is true.");
                Assert.IsTrue(cam.ShouldConsumeOrbitDrag(mouseButton: 1), "Right-drag orbit must remain active under external suppression.");
                Assert.IsTrue(cam.ShouldConsumeScrollWheel(shiftHeld: false), "Plain scroll wheel zoom must remain active under external suppression.");
                Assert.IsFalse(cam.ShouldConsumeScrollWheel(shiftHeld: true), "Shift + scroll wheel zoom must yield to Stage 2 depth adjustment when ExternalSuppressLeftDragOrbit is true.");

                // 抑止 OFF + AllowLeftDragOrbit = false: 左ドラッグのみ不可、Shift+ホイールは許可
                cam.ExternalSuppressLeftDragOrbit = false;
                cam.AllowLeftDragOrbit = false;
                Assert.IsFalse(cam.ShouldConsumeOrbitDrag(mouseButton: 0));
                Assert.IsTrue(cam.ShouldConsumeOrbitDrag(mouseButton: 1));
                Assert.IsTrue(cam.ShouldConsumeScrollWheel(shiftHeld: true));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(camGo);
            }
        }

        private static void SetPrivateField(object target, string fieldName, object value)
        {
            FieldInfo fi = target.GetType().GetField(fieldName, BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.IsNotNull(fi, $"Private field '{fieldName}' not found on {target.GetType().Name}.");
            fi.SetValue(target, value);
        }

        private static T GetPrivateField<T>(object target, string fieldName)
        {
            FieldInfo fi = target.GetType().GetField(fieldName, BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.IsNotNull(fi, $"Private field '{fieldName}' not found on {target.GetType().Name}.");
            return (T)fi.GetValue(target);
        }
    }
}
