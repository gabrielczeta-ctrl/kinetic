#include <ragdollcore/roothold.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace RagdollCore
{
    namespace
    {
        bool is(const std::optional<ActiveControllerMode>& mode, ActiveControllerMode which)
        {
            return mode && *mode == which;
        }
    }

    RootRetake judgeRootRetake(const RootHoldInput& input, const RootHoldSettings& settings, RootHoldState& state, float dt)
    {
        using M = ActiveControllerMode;
        RootRetake r;
        if (input.mParalyzed)
        {
            state.mReacquireTimer = 0.0f;
            state.mBracedTime = 0.0f;
            state.mReheld = false;
            return r;
        }
        // Driven modes keep the root kinematic: getting up and blending back
        // too (their clips carry the pelvis path; released, the get-up ended
        // lying). Falling and fallen stay released so a real fall is physical.
        r.mDriven = is(input.mMode, M::Standing) || is(input.mMode, M::Bracing) || is(input.mMode, M::Stumbling)
            || is(input.mMode, M::GettingUp) || is(input.mMode, M::BlendBack);
        // Re-taking the root after physics owned it needs a short settled
        // standing (the "levitating in ragdoll mode" lock after repeated hits).
        const bool standingSlow = is(input.mMode, M::Standing) && input.mKnown && input.mCenterOfMassSpeed < 30.0f;
        state.mReacquireTimer = standingSlow ? state.mReacquireTimer + dt : 0.0f;
        const bool bracedUpright = settings.mBraceReacquire > 0.0f && state.mPhysicsOwned
            && is(input.mMode, M::Bracing) && input.mKnown && input.mTorsoUpDot > 0.85f
            && input.mCenterOfMassSpeed < 60.0f;
        state.mBracedTime = bracedUpright ? state.mBracedTime + dt : 0.0f;
        const bool bracedReacquire = settings.mBraceReacquire > 0.0f && state.mBracedTime >= settings.mBraceReacquire;
        r.mReacquired = state.mReacquireTimer >= 0.25f || bracedReacquire
            || (settings.mBraceReacquire > 0.0f && state.mReheld);
        r.mBraceOrRehold = r.mReacquired && state.mPhysicsOwned && (bracedReacquire || state.mReheld)
            && !state.mLandingReleased && !state.mToppled;
        r.mByRehold = state.mReheld;
        state.mReheld = false;
        // Recovery re-takes the root at once: the get-up clip is the only
        // thing that raises the body, and it must own the root from its first
        // frame; it also ends a hard landing's release.
        r.mRecoveryOwns = is(input.mMode, M::GettingUp) || is(input.mMode, M::BlendBack);
        if (r.mRecoveryOwns && settings.mGetUpEndsLanding)
            state.mLandingReleased = false;
        return r;
    }

    float toppleUpDotPastBend(float measuredUpDot, float askedUpDot)
    {
        if (!std::isfinite(measuredUpDot) || !std::isfinite(askedUpDot) || askedUpDot > 0.866f)
            return measuredUpDot;
        const float past = std::acos(std::clamp(measuredUpDot, -1.0f, 1.0f)) - std::acos(std::clamp(askedUpDot, -1.0f, 1.0f));
        return std::cos(std::max(0.0f, past));
    }

    ToppleEvents judgeTopple(const RootHoldInput& input, bool recoveryOwns, const RootHoldSettings& settings,
        RootHoldState& state, float dt)
    {
        using M = ActiveControllerMode;
        ToppleEvents events;
        const bool tipped = input.mRootKinematic && input.mKnown && input.mTorsoUpDot < settings.mToppleUpDot
            && !input.mRollOwns;
        const float upNow = input.mKnown ? input.mTorsoUpDot : 1.0f;
        const bool stillTipping = !settings.mToppleRising || upNow <= state.mToppleLastUp + 1e-4f;
        state.mToppleLastUp = upNow;
        state.mFallDecidedTime += dt;
        if (recoveryOwns && settings.mRecoveryClearsToppleClocks)
        {
            state.mToppleTime = 0.0f;
            state.mTippedFor = 0.0f;
        }
        else
        {
            state.mToppleTime = tipped ? state.mToppleTime + (stillTipping ? dt : 0.0f) : 0.0f;
            // A lean past the line that rises too slowly to matter still falls
            // after 1 s (review 10-08: no stuck lean).
            state.mTippedFor = tipped ? state.mTippedFor + dt : 0.0f;
            if (state.mTippedFor >= 1.0f)
                state.mToppleTime = std::max(state.mToppleTime, 0.15f);
        }
        if (input.mParalyzed)
        {
            // The stiff fall stays decided (RootHoldInput::mParalyzed); its
            // decision was the paralysis's own, so no topple event.
            state.mToppled = true;
            state.mToppledStandTime = 0.0f;
            return events;
        }
        if (state.mToppleTime >= 0.15f && !state.mToppled && !recoveryOwns)
        {
            state.mToppled = true;
            events.mToppled = true;
        }
        if (recoveryOwns)
            state.mToppled = false;
        const bool standingMode
            = is(input.mMode, M::Standing) || is(input.mMode, M::Bracing) || is(input.mMode, M::Stumbling);
        if (state.mToppled && settings.mRehold[1] > 0.0f && standingMode && input.mKnown
            && input.mTorsoUpDot > settings.mRehold[0] && state.mFallDecidedTime > input.mReholdAfter)
            state.mToppledStandTime += dt;
        else
            state.mToppledStandTime = 0.0f;
        if (state.mToppledStandTime > settings.mRehold[1])
        {
            state.mToppled = false;
            state.mToppledStandTime = 0.0f;
            state.mReheld = true;
            events.mReheld = true;
        }
        return events;
    }

    bool rootHeld(const RootRetake& retake, const RootHoldState& state, bool routeMatches, bool powered,
        bool interrupted)
    {
        return routeMatches && powered && !interrupted && retake.mDriven && !state.mToppled
            && (retake.mRecoveryOwns
                || (!state.mLandingReleased && (!state.mPhysicsOwned || retake.mReacquired)));
    }

    bool firmRiseEnabled()
    {
        const char* text = tuningText("OPENMW_RAGDOLL_K2_FIRM_RISE");
        return !(text && std::atoi(text) == 0);
    }

    bool allowHillPelvisAllowance(std::optional<ActiveControllerMode> mode, float torsoUpDot, float uprightUpDot,
        bool enabled)
    {
        if (!enabled)
            return true;
        if (is(mode, ActiveControllerMode::GettingUp) || is(mode, ActiveControllerMode::BlendBack)
            || is(mode, ActiveControllerMode::Fallen))
            return torsoUpDot >= uprightUpDot;
        return true;
    }

    FirmRiseResult stepFirmRise(const FirmRiseInput& input, const FirmRiseSettings& settings, FirmRiseState& state,
        float dt)
    {
        using M = ActiveControllerMode;
        FirmRiseResult result;
        if (!settings.mEnabled)
            return result;
        const float stepDt = (std::isfinite(dt) && dt > 0.0f) ? dt : 0.0f;

        if (input.mNewBlow)
        {
            state.mFailedGetUps = 0;
            state.mBlowDuringAttempt = true;
        }

        const bool gettingUp = is(input.mMode, M::GettingUp);
        const bool recovering = gettingUp || is(input.mMode, M::BlendBack);
        const bool down = is(input.mMode, M::Falling) || is(input.mMode, M::Fallen);

        if (gettingUp && !state.mWasGettingUp)
        {
            state.mRisingAttemptOpen = true;
            state.mBlowDuringAttempt = input.mNewBlow;
            state.mSinceRecoveryEnded = 0.0f;
        }
        state.mWasGettingUp = gettingUp;

        if (recovering)
        {
            state.mSinceRecoveryEnded = 0.0f;
        }
        else if (down)
        {
            if (state.mRisingAttemptOpen)
            {
                if (!state.mBlowDuringAttempt && !input.mExempt && state.mSinceRecoveryEnded <= settings.mRefallWindow)
                    state.mFailedGetUps
                        = input.mSunkInGround ? settings.mRescueThreshold : state.mFailedGetUps + 1;
                state.mRisingAttemptOpen = false;
                state.mBlowDuringAttempt = false;
            }
        }
        else if (state.mRisingAttemptOpen)
        {
            state.mSinceRecoveryEnded += stepDt;
            if (state.mSinceRecoveryEnded > settings.mRefallWindow)
            {
                state.mRisingAttemptOpen = false;
                state.mFailedGetUps = 0;
                state.mBlowDuringAttempt = false;
            }
        }

        const bool firmStand = !input.mExempt && is(input.mMode, M::Standing) && input.mBothFeetSupported
            && input.mSlopeKnown && std::isfinite(input.mSlopeDegrees)
            && input.mSlopeDegrees < settings.mMaxFirmSlopeDegrees && !input.mOnMovingSurface;
        if (firmStand)
        {
            state.mFirmStandTime += stepDt;
            if (state.mFirmStandTime >= settings.mFirmStandDuration)
            {
                state.mLastFirmPosition = input.mActorPosition;
                result.mRecordedFirmSpot = true;
            }
        }
        else
            state.mFirmStandTime = 0.0f;

        if (!input.mExempt && state.mLastFirmPosition && state.mFailedGetUps >= settings.mRescueThreshold)
        {
            result.mTriggerRescue = true;
            result.mRescuePosition = *state.mLastFirmPosition;
            result.mFailedGetUps = state.mFailedGetUps;
            state.mFailedGetUps = 0;
            state.mRisingAttemptOpen = false;
            state.mBlowDuringAttempt = false;
        }
        return result;
    }
}
