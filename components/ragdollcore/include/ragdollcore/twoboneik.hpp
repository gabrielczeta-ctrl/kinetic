#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_TWOBONEIK_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_TWOBONEIK_HPP

// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>
// clang-format on

#include <ragdollcore/controller.hpp>
#include <ragdollcore/passiveragdoll.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace RagdollCore
{
    struct TwoBoneLegTargetInput
    {
        std::size_t mHipBodyIndex = 0;
        std::size_t mKneeBodyIndex = 0;
        std::size_t mFootBodyIndex = 0;
        // Model-space target for the foot/hand origin.
        JPH::Vec3 mTargetFootPosition = JPH::Vec3::sZero();
        JPH::Vec3 mPreferredBendDirection = JPH::Vec3::sAxisY();
        std::optional<HingeLegGeometry> mHingeGeometry;
    };

    // Copies measured leg joint orientations into target pose relative to pelvis rotation.
    bool applyMeasuredLegJointTargets(std::span<Transform> target, std::span<const Transform> measured,
        std::size_t pelvis, std::span<const std::size_t> leg);

    // Analytic two-bone IK solver for hinged leg and arm chains in model space.
    bool applyTwoBoneLegTarget(std::span<Transform> pose, const TwoBoneLegTargetInput& input);

    struct LegFrameTargetInput
    {
        Transform mBasePelvis;
        Transform mBaseHip;
        Transform mMeasuredPelvis;
        Transform mMeasuredHip;
        JPH::Vec3 mTargetFootPosition = JPH::Vec3::sZero();
        JPH::Vec3 mPreferredBendDirection = JPH::Vec3::sAxisY();
    };

    struct LegFrameTargetOutput
    {
        JPH::Vec3 mTargetFootPosition = JPH::Vec3::sZero();
        JPH::Vec3 mPreferredBendDirection = JPH::Vec3::sAxisY();
        JPH::Quat mPelvisRotationDelta = JPH::Quat::sIdentity();
    };

    // Converts a measured-frame limb target into the base pose frame.
    std::optional<LegFrameTargetOutput> resolveLegFrameTarget(const LegFrameTargetInput& input);

    struct LevelFootTargetInput
    {
        JPH::Quat mBaseFootRotation = JPH::Quat::sIdentity();
        JPH::Quat mTargetCalfRotation = JPH::Quat::sIdentity();
        JPH::Quat mMeasuredCalfRotation = JPH::Quat::sIdentity();
        JPH::Quat mPelvisRotationDelta = JPH::Quat::sIdentity();
    };

    std::optional<JPH::Quat> calculateLevelFootTarget(const LevelFootTargetInput& input);

    // Joint-limit descriptors for projecting a leg posture into native bounds.
    struct LegJointLimits
    {
        std::size_t mHip = 0;
        std::size_t mKnee = 0;
        std::size_t mFoot = 0;
        std::optional<HingeLegGeometry> mHingeGeometry;
        std::optional<SwingTwistJointGeometry> mHipGeometry;
        std::optional<SwingTwistJointGeometry> mAnkleGeometry;
    };

    // Projects leg joint rotations into native swing-twist/hinge limits and
    // rebuilds knee/foot positions from hinge geometry.
    std::optional<RagdollPose> projectLegPosture(std::span<const Transform> pose, std::size_t pelvis,
        const LegJointLimits& left, const LegJointLimits& right);

    struct SupportMotionReference
    {
        JPH::RVec3 mPosition = JPH::RVec3::sZero();
        JPH::Vec3 mVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mAcceleration = JPH::Vec3::sZero();
        std::optional<std::size_t> mSupportFoot;
    };

    std::optional<JointSupportOutput> calculateStandingJointSupport(const RagdollTelemetry& telemetry,
        std::span<const GroundContact> contacts, FootBodyIndices feet, float gravity, float friction,
        const ActiveControllerProfile& profile,
        const std::optional<SupportMotionReference>& motion = std::nullopt);

    struct UprightReactionBodies
    {
        std::vector<std::size_t> mVertical;
        std::vector<std::size_t> mHorizontal;
        std::optional<std::size_t> mAngular;
        std::optional<std::size_t> mSecondaryAngular;
    };

    UprightReactionBodies selectUprightReactionBodies(bool requireInternalAngularReaction,
        const SupportEstimate& support, FootBodyIndices feet, std::size_t leftHip, std::size_t rightHip,
        bool settlingRecovery = false);

    void configureStandingSupportBudget(bool locomoting, bool correctTranslation,
        std::span<const GroundContact> contacts, FootBodyIndices feet, UprightControllerInput& upright);
}

#endif
