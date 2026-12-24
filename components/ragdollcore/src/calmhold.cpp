#include <ragdollcore/calmhold.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <array>

namespace RagdollCore
{
    CalmHoldSettings calmHoldSettings()
    {
        // K2_CALM, settled (was a switch, "0.9,0.2,4,1,14,0.15").
        CalmHoldSettings s;
        s.mStrength = 0.9f;
        s.mEaseDown = 0.2f;
        s.mQuiet = 4.0f;
        s.mEaseUp = 1.0f;
        s.mBump = 14.0f;
        s.mBumpFor = 0.15f;
        s.mMaxDraw = 1.0f;
        return s;
    }

    CalmHoldSettings playerWalkCalmHoldSettings()
    {
        // Unbothered player walking: closer-to-vanilla walk (0.82 share -> ~91%
        // smoothstep blend, keeping subtle live physical grounding) with smooth
        // crossfades into/out of physical running, stairs, and combat.
        CalmHoldSettings s;
        s.mStrength = 0.9f;
        s.mEaseDown = 0.30f;
        s.mQuiet = 0.20f;
        s.mEaseUp = 0.50f;
        s.mBump = 14.0f;
        s.mBumpFor = 0.15f;
        s.mMaxDraw = 0.82f;
        return s;
    }

    CalmHold updateCalmHold(const CalmHoldInput& input, const CalmHoldSettings& settings, CalmHoldState& state, float dt)
    {
        CalmHold out;
        if (!(settings.mStrength > 0.0f) || !input.mAllowed)
        {
            state = {};
            state.mStarted = true;
            return out;
        }
        if (!state.mStarted)
        {
            state.mStarted = true;
            if (!input.mBothered && input.mUpright)
            {
                state.mLevel = 1.0f;
                state.mQuietFor = settings.mQuiet;
            }
        }
        // A bump counts only on a body the hold has (the kinetic body is
        // off the animation by design) and only when it lasts.
        const bool off = settings.mBump > 0.0f && input.mOffTarget > settings.mBump;
        state.mOffFor = off && state.mLevel >= 1.0f ? state.mOffFor + dt : 0.0f;
        out.mBumped = !input.mBothered && off && state.mLevel >= 1.0f && state.mOffFor >= settings.mBumpFor;
        if (out.mBumped)
            state.mLetGo = true;
        const bool bothered = input.mBothered || state.mLetGo;
        if (bothered)
        {
            state.mQuietFor = 0.0f;
            state.mLevel = settings.mEaseDown > 0.0f ? std::max(0.0f, state.mLevel - dt / settings.mEaseDown) : 0.0f;
            if (!(state.mLevel > 0.0f))
                state.mLetGo = false;
        }
        else
        {
            state.mQuietFor = input.mUpright ? state.mQuietFor + dt : 0.0f;
            // Taken back only from near the animation: a body the hold
            // would have to drag there is bumped again at once.
            if (state.mQuietFor >= settings.mQuiet && (!off || state.mLevel > 0.0f))
                state.mLevel = settings.mEaseUp > 0.0f ? std::min(1.0f, state.mLevel + dt / settings.mEaseUp) : 1.0f;
        }
        out.mLevel = state.mLevel;
        const float targetDraw = state.mLevel * std::clamp(settings.mMaxDraw, 0.0f, 1.0f);
        const float drawEase = settings.mEaseDown > 0.0f
            ? (dt * std::max(0.1f, std::clamp(settings.mMaxDraw, 0.0f, 1.0f)) / settings.mEaseDown)
            : 1.0f;
        state.mDraw = targetDraw >= state.mDraw || !(settings.mEaseDown > 0.0f)
            ? targetDraw
            : std::max(targetDraw, state.mDraw - drawEase);
        out.mDraw = state.mDraw;
        // Let go, the legs step at once from where the feet are; taken back,
        // the root holds first and the legs follow the clip from half way.
        out.mLegsOnClip = !bothered && state.mLevel > 0.5f;
        return out;
    }

    void breakCalmHold(CalmHoldState& state)
    {
        state.mLevel = 0.0f;
        state.mQuietFor = 0.0f;
        state.mOffFor = 0.0f;
        state.mLetGo = false;
    }
}
