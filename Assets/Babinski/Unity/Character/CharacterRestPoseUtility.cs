using System;
using System.Reflection;
using UnityEngine;

namespace Babinski.Unity.Character
{
    /// <summary>
    /// インポート直後の Humanoid 素体（VRM / FBX）に対する静止姿勢補正・競合コンポーネント抑止ユーティリティ。
    /// UniVRM 等の外部パッケージへコンパイル依存せず、リフレクションのみで安全に動作する。
    /// </summary>
    public static class CharacterRestPoseUtility
    {
        private const float HorizontalArmDotThreshold = 0.55f;

        /// <summary>
        /// T-Pose のように腕が水平方向へ伸びている Humanoid 素体の両腕を、
        /// ボーンのローカル軸規約に依存しないワールド空間回転で自然な立ち姿へ下ろす。
        /// 既に十分腕が下がっている場合は何も変更せず false を返す。
        /// </summary>
        public static bool ApplyRelaxedStandingArmPose(
            Animator animator,
            float targetArmDownDegrees = 68.0f,
            float elbowForwardBendDegrees = 6.0f,
            float shoulderDropDegrees = 4.0f)
        {
            if (animator == null || !animator.isHuman)
            {
                return false;
            }

            Transform leftUpperArm = animator.GetBoneTransform(HumanBodyBones.LeftUpperArm);
            Transform leftLowerArm = animator.GetBoneTransform(HumanBodyBones.LeftLowerArm);
            Transform rightUpperArm = animator.GetBoneTransform(HumanBodyBones.RightUpperArm);
            Transform rightLowerArm = animator.GetBoneTransform(HumanBodyBones.RightLowerArm);
            if (leftUpperArm == null || leftLowerArm == null || rightUpperArm == null || rightLowerArm == null)
            {
                return false;
            }

            Transform refTransform = animator.GetBoneTransform(HumanBodyBones.UpperChest);
            if (refTransform == null) refTransform = animator.GetBoneTransform(HumanBodyBones.Chest);
            if (refTransform == null) refTransform = animator.GetBoneTransform(HumanBodyBones.Spine);
            if (refTransform == null) refTransform = animator.transform;

            Vector3 charUp = refTransform.up.sqrMagnitude > 1e-6f ? refTransform.up.normalized : Vector3.up;
            Vector3 charDown = -charUp;

            Vector3 leftDir = leftLowerArm.position - leftUpperArm.position;
            Vector3 rightDir = rightLowerArm.position - rightUpperArm.position;
            if (leftDir.sqrMagnitude < 1e-6f || rightDir.sqrMagnitude < 1e-6f)
            {
                return false;
            }

            leftDir.Normalize();
            rightDir.Normalize();

            float leftDownDot = Vector3.Dot(leftDir, charDown);
            float rightDownDot = Vector3.Dot(rightDir, charDown);
            if (leftDownDot >= HorizontalArmDotThreshold && rightDownDot >= HorizontalArmDotThreshold)
            {
                return false;
            }

            Vector3 charRight = rightUpperArm.position - leftUpperArm.position;
            if (charRight.sqrMagnitude < 1e-6f)
            {
                charRight = refTransform.right;
            }

            charRight = Vector3.ProjectOnPlane(charRight, charUp);
            if (charRight.sqrMagnitude < 1e-6f)
            {
                charRight = animator.transform.right;
            }
            else
            {
                charRight.Normalize();
            }

            Vector3 charForward = Vector3.Cross(charRight, charUp);
            if (charForward.sqrMagnitude < 1e-6f)
            {
                charForward = animator.transform.forward;
            }
            else
            {
                charForward.Normalize();
            }

            float clampedArmDown = Mathf.Clamp(targetArmDownDegrees, 0.0f, 88.0f);
            float clampedShoulderDrop = Mathf.Clamp(shoulderDropDegrees, 0.0f, 15.0f);
            float clampedElbowBend = Mathf.Clamp(elbowForwardBendDegrees, 0.0f, 45.0f);

            Transform leftShoulder = animator.GetBoneTransform(HumanBodyBones.LeftShoulder);
            Transform rightShoulder = animator.GetBoneTransform(HumanBodyBones.RightShoulder);

            if (leftDownDot < HorizontalArmDotThreshold)
            {
                if (leftShoulder != null && clampedShoulderDrop > 0.0f)
                {
                    ApplyWorldAngleAxis(leftShoulder, charForward, clampedShoulderDrop);
                }

                float curLeftDown = Vector3.Dot((leftLowerArm.position - leftUpperArm.position).normalized, charDown);
                float curAngleFromHorizontal = Mathf.Asin(Mathf.Clamp(curLeftDown, -1.0f, 1.0f)) * Mathf.Rad2Deg;
                float neededDrop = Mathf.Max(0.0f, clampedArmDown - curAngleFromHorizontal);
                if (neededDrop > 0.5f)
                {
                    // Left (-charRight) -> Down (-charUp): cross(-right, -up) = +forward
                    ApplyWorldAngleAxis(leftUpperArm, charForward, neededDrop);
                }

                if (clampedElbowBend > 0.0f)
                {
                    Vector3 bendAxis = Vector3.Cross((leftLowerArm.position - leftUpperArm.position).normalized, charForward);
                    if (bendAxis.sqrMagnitude > 1e-6f)
                    {
                        ApplyWorldAngleAxis(leftLowerArm, bendAxis.normalized, clampedElbowBend);
                    }
                }
            }

            if (rightDownDot < HorizontalArmDotThreshold)
            {
                if (rightShoulder != null && clampedShoulderDrop > 0.0f)
                {
                    ApplyWorldAngleAxis(rightShoulder, charForward, -clampedShoulderDrop);
                }

                float curRightDown = Vector3.Dot((rightLowerArm.position - rightUpperArm.position).normalized, charDown);
                float curAngleFromHorizontal = Mathf.Asin(Mathf.Clamp(curRightDown, -1.0f, 1.0f)) * Mathf.Rad2Deg;
                float neededDrop = Mathf.Max(0.0f, clampedArmDown - curAngleFromHorizontal);
                if (neededDrop > 0.5f)
                {
                    // Right (+charRight) -> Down (-charUp): cross(+right, -up) = -forward
                    ApplyWorldAngleAxis(rightUpperArm, charForward, -neededDrop);
                }

                if (clampedElbowBend > 0.0f)
                {
                    Vector3 bendAxis = Vector3.Cross((rightLowerArm.position - rightUpperArm.position).normalized, charForward);
                    if (bendAxis.sqrMagnitude > 1e-6f)
                    {
                        ApplyWorldAngleAxis(rightLowerArm, bendAxis.normalized, clampedElbowBend);
                    }
                }
            }

            return true;
        }

        /// <summary>
        /// 外部 VRM パッケージ（UniVRM10 / VRM 0.x）の LookAt コンポーネントが
        /// Babinski の HumanoidLookAtIkController / HumanoidStandardMotionDriver と LateUpdate で競合するのを防ぐ。
        /// コンパイル依存ゼロのリフレクションベースで、Vrm10Instance は LookAtTargetType を SpecifiedTransform + null に切り替える。
        /// </summary>
        public static int DisableConflictingThirdPartyLookAt(GameObject characterRoot)
        {
            if (characterRoot == null)
            {
                return 0;
            }

            int adjustedCount = 0;
            MonoBehaviour[] behaviours = characterRoot.GetComponentsInChildren<MonoBehaviour>(includeInactive: true);
            for (int i = 0; i < behaviours.Length; i++)
            {
                MonoBehaviour mb = behaviours[i];
                if (mb == null)
                {
                    continue;
                }

                Type type = mb.GetType();
                string fullName = type.FullName;
                if (string.IsNullOrEmpty(fullName))
                {
                    continue;
                }

                if (string.Equals(fullName, "UniVRM10.Vrm10Instance", StringComparison.Ordinal))
                {
                    bool modified = TryClearVrm10LookAtTarget(mb, type);
                    if (modified)
                    {
                        adjustedCount++;
                    }
                }
                else if (string.Equals(fullName, "VRM.VRMLookAtHead", StringComparison.Ordinal) ||
                         string.Equals(fullName, "VRM.VRMLookAtBoneApplyer", StringComparison.Ordinal) ||
                         string.Equals(fullName, "VRM.VRMLookAtBlendShapeApplyer", StringComparison.Ordinal))
                {
                    if (mb.enabled)
                    {
                        mb.enabled = false;
                        adjustedCount++;
                    }
                }
            }

            return adjustedCount;
        }

        private static bool TryClearVrm10LookAtTarget(MonoBehaviour instance, Type type)
        {
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
            bool changed = false;

            PropertyInfo targetProp = type.GetProperty("LookAtTarget", flags);
            if (targetProp != null && targetProp.CanWrite && targetProp.PropertyType == typeof(Transform))
            {
                object current = targetProp.CanRead ? targetProp.GetValue(instance, null) : null;
                if (current != null)
                {
                    targetProp.SetValue(instance, null, null);
                    changed = true;
                }
            }
            else
            {
                FieldInfo targetField = type.GetField("LookAtTarget", flags);
                if (targetField != null && targetField.FieldType == typeof(Transform))
                {
                    if (targetField.GetValue(instance) != null)
                    {
                        targetField.SetValue(instance, null);
                        changed = true;
                    }
                }
            }

            PropertyInfo typeProp = type.GetProperty("LookAtTargetType", flags);
            if (typeProp != null && typeProp.CanWrite && typeProp.PropertyType.IsEnum)
            {
                try
                {
                    object specified = Enum.Parse(typeProp.PropertyType, "SpecifiedTransform", ignoreCase: true);
                    object current = typeProp.CanRead ? typeProp.GetValue(instance, null) : null;
                    if (!Equals(current, specified))
                    {
                        typeProp.SetValue(instance, specified, null);
                        changed = true;
                    }
                }
                catch (ArgumentException)
                {
                    // 列挙値が見つからないバージョン差は安全に無視する
                }
            }
            else
            {
                FieldInfo typeField = type.GetField("LookAtTargetType", flags);
                if (typeField != null && typeField.FieldType.IsEnum)
                {
                    try
                    {
                        object specified = Enum.Parse(typeField.FieldType, "SpecifiedTransform", ignoreCase: true);
                        object current = typeField.GetValue(instance);
                        if (!Equals(current, specified))
                        {
                            typeField.SetValue(instance, specified);
                            changed = true;
                        }
                    }
                    catch (ArgumentException)
                    {
                        // 列挙値が見つからないバージョン差は安全に無視する
                    }
                }
            }

            return changed;
        }

        private static void ApplyWorldAngleAxis(Transform bone, Vector3 worldAxis, float degrees)
        {
            if (bone == null || worldAxis.sqrMagnitude < 1e-6f || Mathf.Abs(degrees) < 1e-4f)
            {
                return;
            }

            Quaternion worldDelta = Quaternion.AngleAxis(degrees, worldAxis.normalized);
            bone.rotation = worldDelta * bone.rotation;
        }
    }
}
