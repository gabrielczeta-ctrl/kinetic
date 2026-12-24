#include <ragdollcore/uprightholder.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    float torsoTiltDegrees(float torsoUpDot)
    {
        return std::acos(std::clamp(torsoUpDot, -1.0f, 1.0f)) * (180.0f / std::numbers::pi_v<float>);
    }

    float updateTiltHold(TiltHoldState& state, const TiltHoldInput& input, const TiltHoldSettings& settings, float dt)
    {
        float want = 0.0f;
        if (settings.mFrom > 0.0f && input.mKnown && !input.mHit && input.mBodySpeed < 25.0f
            && input.mRequestSpeed < 25.0f)
        {
            const float tilt = torsoTiltDegrees(input.mTorsoUpDot);
            if (!state.mHolding)
            {
                state.mTiltTime = tilt > settings.mFrom ? state.mTiltTime + dt : 0.0f;
                state.mHolding = state.mTiltTime >= settings.mAfter;
                state.mUprightTime = 0.0f;
            }
            else
            {
                state.mUprightTime = tilt < settings.mFrom - 3.0f ? state.mUprightTime + dt : 0.0f;
                if (state.mUprightTime >= 0.5f)
                {
                    state.mHolding = false;
                    state.mTiltTime = 0.0f;
                }
            }
            if (state.mHolding)
                want = std::max(0.5f,
                    std::clamp((tilt - settings.mFrom) / std::max(1.0f, settings.mFull - settings.mFrom), 0.0f, 1.0f));
        }
        else
        {
            state.mTiltTime = 0.0f;
            state.mHolding = false;
            if (input.mHit)
                state.mShare = 0.0f;
        }
        state.mShare += std::clamp(want - state.mShare, -dt / 0.4f, dt / 0.4f);
        return state.mShare;
    }

    UprightControllerInput assembleUprightInput(const UprightAssembly& a)
    {
        UprightControllerInput upright;
        // Joint motors only control bodies relative to the pelvis; the free
        // pelvis needs a world-space torque to follow a get-up, so recovery
        // keeps bounded orientation control even without foot support.
        // Without a support surface translation is not corrected. The get-up's
        // lift-only unweighting is off under the soft root: its spring
        // already carries the get-up, and the extra 2.5 g lift threw a
        // kneeling body 50 units above the clip (2026-09-24 R5).
        upright.mRecoveryUnweight = a.mRecovering && (a.mSoftRootUnweight || !a.mSoftRoot) && !a.mRecoveryHeight
            && a.mGettingUp && a.mGroundContact
            && (!a.mRecoveryHeightAssist || a.mPelvisUpDot < a.mStandingMinimumUpDot);
        upright.mTargetPelvisHeight = a.mCorrectTranslation ? a.mTargetPelvisHeight
            : a.mGroundContact                               ? a.mPelvisHeight
                                                             : a.mTargetPelvisHeight;
        if (a.mCorrectTranslation && a.mHandoverPelvisHeight)
            upright.mTargetPelvisHeight = *a.mHandoverPelvisHeight;
        upright.mPelvisHeight = a.mGroundContact ? a.mPelvisHeight : a.mTargetPelvisHeight;
        if (a.mCorrectTranslation)
            upright.mPelvisVerticalVelocity = a.mPelvisVerticalVelocity;
        if (a.mCorrectTranslation && a.mHasSupport)
            upright.mCenterOfMassOffset = a.mCenterOfMassOffset;
        if (a.mCorrectTranslation)
            upright.mCenterOfMassVelocity = a.mCenterOfMassVelocity;
        // In a brief gait flight the decision's target keeps orientation
        // torque alive without accelerating the body through the air.
        upright.mTargetHorizontalVelocity = a.mTargetHorizontalVelocity;
        upright.mPelvisUp = a.mPelvisUp;
        upright.mPelvisAngularVelocity = a.mPelvisAngularVelocity;
        upright.mTorsoUp = a.mTorsoUp;
        upright.mTorsoAngularVelocity = a.mTorsoAngularVelocity;
        // Standing and gait balance against world up: following the animated
        // pelvis up would make the walk cycle's lean the physical upright and
        // can topple the body. Only the get-up follows the clip.
        if (a.mGetUpTargetUp)
            upright.mTargetUp = *a.mGetUpTargetUp;
        else if (a.mHeldFollowTargetUp)
            upright.mTargetUp = *a.mHeldFollowTargetUp;
        if (a.mTorsoTargetUp && !a.mGetUpTargetUp)
            upright.mTorsoTargetUp = *a.mTorsoTargetUp;
        upright.mTotalMass = a.mTotalMass;
        upright.mSupportFriction = a.mSupportFriction;
        upright.mGravityMagnitude = a.mGravity;
        upright.mCenterOfMassPosition = a.mCenterOfMassPosition;
        upright.mCenterOfMassHeight = a.mCenterOfMassHeight;
        return upright;
    }

    void limitStandingFriction(UprightControllerInput& input, float standFriction, bool correctTranslation)
    {
        if (standFriction > 0.0f && correctTranslation && !input.mLimitToSupportFriction)
        {
            input.mLimitToSupportFriction = true;
            input.mSupportFriction = standFriction;
        }
    }

    std::optional<UprightControllerOutput> planUprightControl(UprightControllerInput& input, bool locomoting,
        bool correctTranslation, std::span<const GroundContact> contacts, FootBodyIndices feet, float standFriction,
        const ActiveControllerProfile& profile)
    {
        configureStandingSupportBudget(locomoting, correctTranslation, contacts, feet, input);
        limitStandingFriction(input, standFriction, correctTranslation);
        return calculateUprightControl(input, profile);
    }

    UprightControllerOutput composeUprightControl(const UprightControllerOutput& output, bool heldAssisted,
        float heldSpineScale, bool horizontalReactions, bool verticalReactions)
    {
        UprightControllerOutput control = output;
        if (heldAssisted)
        {
            control.mPelvisForce = JPH::Vec3::sZero();
            control.mPelvisTorque = JPH::Vec3::sZero();
            control.mSpineTorque *= heldSpineScale;
        }
        if (!horizontalReactions)
        {
            control.mPelvisForce.SetX(0.0f);
            control.mPelvisForce.SetY(0.0f);
        }
        if (!verticalReactions)
            control.mPelvisForce.SetZ(0.0f);
        return control;
    }

    bool judgeWalkLean(float tiltDegrees, float requestSpeed, bool walking, const WalkLeanSettings& settings,
        WalkLeanState& state, float dt)
    {
        if (!(settings.mDegrees > 0.0f) || !(dt > 0.0f))
            return false;
        state.mSince += dt;
        const bool leaning = walking && requestSpeed > settings.mSpeed && tiltDegrees > settings.mDegrees;
        if (!leaning)
        {
            state.mTime = 0.0f;
            state.mPeak = 0.0f;
            return false;
        }
        state.mTime += dt;
        state.mPeak = std::max(state.mPeak, tiltDegrees);
        if (state.mTime < settings.mSeconds || state.mSince < 1.0f)
            return false;
        state.mSince = 0.0f;
        return true;
    }

    JPH::Vec3 blendClampedTorsoTargetUp(JPH::Vec3Arg poseTorsoUp, float blend, float maxAngleRadians) noexcept
    {
        const float w = std::clamp(std::isfinite(blend) ? blend : 0.0f, 0.0f, 1.0f);
        const float maxAng = std::clamp(std::isfinite(maxAngleRadians) ? maxAngleRadians : 0.0f, 0.0f, 1.2f);
        if (w <= 1e-4f || maxAng <= 1e-4f)
            return JPH::Vec3::sAxisZ();
        const float lenSq = poseTorsoUp.LengthSq();
        if (!std::isfinite(lenSq) || lenSq < 1e-6f)
            return JPH::Vec3::sAxisZ();
        const JPH::Vec3 up = poseTorsoUp / std::sqrt(lenSq);
        const float ang = std::acos(std::clamp(up.GetZ(), -1.0f, 1.0f));
        if (ang <= 1e-4f)
            return JPH::Vec3::sAxisZ();
        const JPH::Vec3 horiz(up.GetX(), up.GetY(), 0.0f);
        const float horizLenSq = horiz.LengthSq();
        if (horizLenSq < 1e-8f)
            return JPH::Vec3::sAxisZ();
        const float targetAng = std::min(ang, maxAng) * w;
        const JPH::Vec3 dir = horiz / std::sqrt(horizLenSq);
        return (JPH::Vec3::sAxisZ() * std::cos(targetAng) + dir * std::sin(targetAng)).Normalized();
    }
}
