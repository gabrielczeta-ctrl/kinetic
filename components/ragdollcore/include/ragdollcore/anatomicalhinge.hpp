#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ANATOMICALHINGE_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_ANATOMICALHINGE_H

#include "profile.hpp"
#include <cmath>

namespace RagdollCore
{
    // Give a two-segment hinge an anatomical zero at full extension. The
    // captured pose supplies the bend plane, not a new zero for its limits.
    // Explicitly authored frames are left to their author. Elbows use positive
    // flexion; the opt-in knee adapter uses negative flexion and supplies the
    // actor's anatomical lateral axis when a straight pose has no bend plane.
    inline bool setAnatomicalHingeFrame(ConstraintProfile& joint, const Transform& upper,
        const Transform& lower, const Transform& end, JPH::Vec3Arg parentCom, JPH::Vec3Arg childCom,
        float bendSign = 1.0f, std::optional<JPH::Vec3> straightAxis = std::nullopt)
    {
        const auto upperOffset = lower.mTranslation - upper.mTranslation;
        const auto lowerOffset = end.mTranslation - lower.mTranslation;
        if (joint.mType != ConstraintType::Hinge || !joint.mDeriveFrameFromSkeleton
            || !std::isfinite(upperOffset.LengthSq()) || upperOffset.LengthSq() < 1e-8f
            || !std::isfinite(lowerOffset.LengthSq()) || lowerOffset.LengthSq() < 1e-8f
            || !upper.mRotation.IsNormalized() || !lower.mRotation.IsNormalized()
            || (bendSign != 1.0f && bendSign != -1.0f)
            || (straightAxis && (!std::isfinite(straightAxis->LengthSq()) || straightAxis->IsNearZero())))
            return false;
        const auto proximal = upperOffset.Normalized();
        const auto distal = lowerOffset.Normalized();
        auto hinge = proximal.Cross(distal) * bendSign;
        bool useFallback = hinge.LengthSq() < 1e-6f;
        JPH::Vec3 projectedStraight = JPH::Vec3::sZero();
        bool hasProjectedStraight = false;
        if (straightAxis)
        {
            projectedStraight = *straightAxis - proximal * proximal.Dot(*straightAxis);
            if (projectedStraight.LengthSq() >= 1e-8f)
            {
                projectedStraight = projectedStraight.Normalized();
                hasProjectedStraight = true;
                // Nearly-straight limbs (< ~10 deg bend, or < ~20 deg downward
                // hanging arm with an outward carrying angle) produce a noisy or
                // rotated cross product; prefer the actor's anatomical lateral
                // axis instead. Never override a genuinely bent elbow (such as an
                // internally rotated two-handed support arm or deep bow draw).
                const float alignment = proximal.Dot(distal);
                if (hinge.LengthSq() < 0.03f && alignment > 0.0f)
                    useFallback = true;
                else if (bendSign > 0.0f && alignment > 0.94f && proximal.GetZ() < -0.65f
                    && hinge.Normalized().Dot(projectedStraight) < 0.35f)
                    useFallback = true;
            }
            else if (useFallback)
                return false;
        }
        if (useFallback)
        {
            if (straightAxis)
            {
                if (!hasProjectedStraight)
                    return false;
                hinge = projectedStraight;
            }
            else
            {
                const auto reference = std::abs(proximal.Dot(JPH::Vec3::sAxisZ())) < 0.9f
                    ? JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisX();
                hinge = reference - proximal * proximal.Dot(reference);
                if (hinge.LengthSq() < 1e-8f)
                    return false;
            }
        }
        hinge = hinge.Normalized();
        const auto parentInverse = upper.mRotation.Conjugated();
        const auto childInverse = lower.mRotation.Conjugated();
        joint.mParentAnchor = parentInverse * upperOffset - parentCom;
        joint.mChildAnchor = -childCom;
        joint.mParentTwistAxis = parentInverse * proximal;
        joint.mParentPlaneAxis = parentInverse * proximal.Cross(hinge).Normalized();
        joint.mChildTwistAxis = childInverse * distal;
        joint.mChildPlaneAxis = childInverse * distal.Cross(hinge).Normalized();
        joint.mDeriveFrameFromSkeleton = false;
        return true;
    }
}
#endif
