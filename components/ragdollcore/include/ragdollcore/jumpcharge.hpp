#ifndef RAGDOLLCORE_JUMPCHARGE_HPP
#define RAGDOLLCORE_JUMPCHARGE_HPP

#include <optional>

namespace RagdollCore
{
    struct JumpChargeSettings
    {
        bool mEnabled = true;
        // Quick tap up to this hold time launches at lowJump (charge = 0).
        float mTapCutoff = 0.14f;
        // Holding from mTapCutoff to mFullHold smoothsteps charge 0 -> 1.
        // Holding past mFullHold stays coiled at 100% until key release.
        float mFullHold = 0.45f;
        // Minimum fullJump / lowJump ratio required to engage jump charging.
        float mMinRatio = 1.06f;
        // Brief slope/curb off-ground grace while charging or waiting to launch.
        float mOffGroundGrace = 0.12f;
        // Window after a physical jump press so a sub-frame tap-and-release
        // still registers as a low hop rather than a full scripted jump.
        float mRecentKeyWindow = 0.18f;
        // Failsafe limit for waiting on a physics tick to consume a committed launch.
        float mPendingTimeout = 0.25f;
        // Hold duration when the visual knee coil starts ramping in.
        float mCoilStart = 0.04f;
    };

    JumpChargeSettings jumpChargeSettings();

    struct JumpChargeInput
    {
        float mDt = 0.0f;
        bool mCanJump = false;
        bool mGrounded = false;
        bool mInAirState = false;
        bool mJumpRequested = false;
        bool mSmallHopModifier = false; // Ctrl held while pressing Jump -> controlled low-Acrobatics hop
        bool mJumpKeyHeld = false;
        bool mJumpKeyPressedEdge = false;
        float mLowJumpHeight = 0.0f;
        float mFullJumpHeight = 0.0f;
    };

    struct JumpChargeOutput
    {
        bool mSuppressJump = false;
        bool mLaunchJump = false;
        bool mJustCommittedLaunch = false;
        float mEffectiveJumpHeight = 0.0f;
        float mCharge = 0.0f;
        float mCoil = 0.0f;
        float mHoldSeconds = 0.0f;
    };

    class JumpChargeController
    {
    public:
        enum class Phase
        {
            Idle,
            Charging,
            Launching,
        };

        void reset();
        JumpChargeOutput step(const JumpChargeInput& input, const JumpChargeSettings& settings);

        Phase phase() const { return mPhase; }
        float coil() const { return mCoil; }
        float charge() const { return mCharge; }
        bool isCharging() const { return mPhase == Phase::Charging; }

    private:
        Phase mPhase = Phase::Idle;
        float mHoldTime = 0.0f;
        float mOffGroundTime = 0.0f;
        float mRecentKeyTime = 0.0f;
        float mPendingAge = 0.0f;
        float mCharge = 0.0f;
        float mCoil = 0.0f;
        bool mWaitKeyRelease = false;
        bool mLaunchedOnFrame = false;
        std::optional<float> mPendingHeight;
    };
}

#endif
