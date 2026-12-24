#include <ragdollcore/jumpcharge.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace RagdollCore
{
    JumpChargeSettings jumpChargeSettings()
    {
        JumpChargeSettings s;
        const char* text = tuningText("OPENMW_RAGDOLL_K2_JUMP_CHARGE");
        if (!text || text[0] == '\0')
            return s;
        char* end = nullptr;
        const float first = std::strtof(text, &end);
        if (end == text || !std::isfinite(first))
            return s;
        if (first <= 0.0f)
        {
            s.mEnabled = false;
            return s;
        }
        // "1" uses defaults; "tap,full" (e.g. "0.14,0.45") overrides timings.
        if (*end == ',')
        {
            char* secondEnd = nullptr;
            const float second = std::strtof(end + 1, &secondEnd);
            if (secondEnd != end + 1 && std::isfinite(second) && first < 1.0f && second > first)
            {
                s.mTapCutoff = std::clamp(first, 0.02f, 0.5f);
                s.mFullHold = std::clamp(second, s.mTapCutoff + 0.05f, 2.0f);
                s.mCoilStart = std::min(s.mCoilStart, s.mTapCutoff * 0.5f);
            }
        }
        return s;
    }

    void JumpChargeController::reset()
    {
        mPhase = Phase::Idle;
        mHoldTime = 0.0f;
        mOffGroundTime = 0.0f;
        mRecentKeyTime = 0.0f;
        mPendingAge = 0.0f;
        mCharge = 0.0f;
        mCoil = 0.0f;
        mWaitKeyRelease = false;
        mLaunchedOnFrame = false;
        mPendingHeight.reset();
    }

    JumpChargeOutput JumpChargeController::step(const JumpChargeInput& in, const JumpChargeSettings& s)
    {
        JumpChargeOutput out;
        out.mEffectiveJumpHeight = in.mFullJumpHeight;

        const float dt = std::isfinite(in.mDt) && in.mDt > 0.0f ? in.mDt : 0.0f;

        if (!s.mEnabled || !in.mCanJump)
        {
            reset();
            return out;
        }

        const bool hasHighJump = in.mLowJumpHeight > 0.0f && in.mFullJumpHeight > in.mLowJumpHeight * s.mMinRatio;

        // Launching phase: persist a committed Ctrl+Jump small-hop height across
        // >60 fps non-physics render frames until handleJump() consumes
        // movementSettings.mPosition[2] (so jumpRequested drops back to false)
        // or the actor leaves the ground, even if Ctrl is released before the tick.
        if (mPhase == Phase::Launching)
        {
            mPendingAge += dt;
            if (!in.mJumpRequested || !in.mGrounded || in.mInAirState || mPendingAge >= s.mPendingTimeout)
            {
                reset();
                return out;
            }
            out.mLaunchJump = true;
            out.mEffectiveJumpHeight = mPendingHeight.value_or(in.mFullJumpHeight);
            out.mCharge = 0.0f;
            out.mCoil = 0.0f;
            return out;
        }

        // Phase::Idle
        if (!in.mGrounded || in.mInAirState || !in.mJumpRequested)
            return out;

        // Ctrl + Jump: immediate controlled low-Acrobatics small hop.
        // Plain Jump (no Ctrl): passes straight through at full jump height with zero delay.
        if (in.mSmallHopModifier)
        {
            const float hopHeight = hasHighJump ? std::min(in.mLowJumpHeight, in.mFullJumpHeight) : in.mFullJumpHeight;
            mPhase = Phase::Launching;
            mHoldTime = 0.0f;
            mOffGroundTime = 0.0f;
            mPendingAge = 0.0f;
            mCharge = 0.0f;
            mCoil = 0.0f;
            mLaunchedOnFrame = true;
            mPendingHeight = hopHeight;
            out.mLaunchJump = true;
            out.mJustCommittedLaunch = true;
            out.mEffectiveJumpHeight = hopHeight;
            out.mCharge = 0.0f;
            out.mCoil = 0.0f;
            return out;
        }

        return out;
    }
}
