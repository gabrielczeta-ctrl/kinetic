#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_LOCOMOTIONSTEERING_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_LOCOMOTIONSTEERING_HPP

// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>
// clang-format on

#include <ragdollcore/passiveragdoll.hpp>
#include <ragdollcore/twoboneik.hpp>

#include <optional>

namespace RagdollCore
{
    // Steering rate limits, standing handover blend duration, and hit-stun
    // thresholds used by powered locomotion and hit reaction banding.
    struct LocomotionSteeringProfile
    {
        float mSteeringTurnRate = 0.5f;
        float mSteeringSpeedChangeRate = 0.0f;
        float mSteeringStopDeceleration = 98.51f;
        float mSteeringStopSpeed = 3.0f;
        float mSteeringTurnSlowdown = 0.0f;
        float mSteeringStopTimeout = 3.0f;
        float mStandingHandoverDuration = 0.5f;
        float mHitStunMinimumImpulse = 400.0f;
        float mHitStunDuration = 0.35f;
        float mHitStunReferenceImpulse = 1500.0f;
        float mHitStunStaggerImpulse = 1250.0f;
        float mHitStunFallImpulse = 1750.0f;
    };

    // Rate-limits gameplay velocity and facing requests for powered actors.
    struct LocomotionSteering
    {
        JPH::Vec3 mCommand = JPH::Vec3::sZero();
        bool mStopping = false;
        float mStoppingTime = 0.0f;
        JPH::Vec3 mLastHeading = JPH::Vec3::sZero();
        JPH::Vec3 mFacing = JPH::Vec3::sZero();

        bool stopping() const { return mStopping; }
        JPH::Vec3 facing() const { return mFacing; }

        void stepFacing(JPH::Vec3Arg requestedFacing, float duration, const LocomotionSteeringProfile& profile);

        JPH::Vec3 step(JPH::Vec3Arg request, float duration, const LocomotionSteeringProfile& profile,
            bool standingReady = true, bool standingReadyIgnoringSpeed = true, bool directTravel = false,
            std::optional<JPH::Vec3> measuredVelocity = std::nullopt);

        void reset()
        {
            mCommand = JPH::Vec3::sZero();
            mStopping = false;
            mStoppingTime = 0.0f;
            mLastHeading = JPH::Vec3::sZero();
            mFacing = JPH::Vec3::sZero();
        }
    };

    // Brief locomotion request suppression after a qualifying impact.
    struct HitStunState
    {
        float mRemaining = 0.0f;

        bool active() const { return mRemaining > 0.0f; }
        void begin(float impulseMagnitude, const LocomotionSteeringProfile& profile);
        void step(float duration);
        void reset() { mRemaining = 0.0f; }
    };

    // Timed blend from measured pose/height/COM into standing after recovery.
    struct StandingHandover
    {
        std::optional<RagdollPose> mSourcePose;
        float mSourcePelvisHeight = 0.0f;
        JPH::RVec3 mSourceCenterOfMass = JPH::RVec3::sZero();
        float mTime = 0.0f;

        bool active() const { return mSourcePose.has_value(); }

        void begin(const RagdollPose& measuredPose, float pelvisHeight, JPH::RVec3Arg centerOfMass,
            const LocomotionSteeringProfile& profile);
        void step(float duration, const LocomotionSteeringProfile& profile);
        float factor(const LocomotionSteeringProfile& profile) const;
        bool blendPose(const RagdollPose& standing, const LocomotionSteeringProfile& profile, RagdollPose& out) const;
        float blendPelvisHeight(float standingTarget, const LocomotionSteeringProfile& profile) const;
        std::optional<SupportMotionReference> supportReference(JPH::RVec3Arg supportCenter,
            JPH::Vec3Arg centerOfMassVelocity, const LocomotionSteeringProfile& profile) const;

        void reset()
        {
            mSourcePose.reset();
            mSourcePelvisHeight = 0.0f;
            mTime = 0.0f;
        }
    };
}

#endif
