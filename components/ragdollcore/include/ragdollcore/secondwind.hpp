#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_SECONDWIND_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_SECONDWIND_H

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    // Gradual post-get-up "Second Wind" stamina recovery:
    // Once a fallen/knocked-out actor finishes standing up, smoothly build
    // fatigue back up toward 20% of max over ~2.0 s instead of adding an
    // instant lump sum, stopping early if fatigue reaches 20% or the actor
    // falls/dies.
    inline constexpr float sSecondWindShare = 0.20f;
    inline constexpr float sSecondWindDuration = 2.0f;

    inline float beginGetUpSecondWind(float currentFatigue, float maxFatigue) noexcept
    {
        if (!std::isfinite(currentFatigue) || !std::isfinite(maxFatigue) || !(maxFatigue > 0.0f))
            return 0.0f;
        const float target = maxFatigue * sSecondWindShare;
        return currentFatigue < target ? (target - currentFatigue) : 0.0f;
    }

    inline float stepGetUpSecondWind(float& remaining, float currentFatigue, float maxFatigue, float dt) noexcept
    {
        if (!std::isfinite(remaining) || !(remaining > 0.0f) || !std::isfinite(currentFatigue)
            || !std::isfinite(maxFatigue) || !(maxFatigue > 0.0f))
        {
            remaining = 0.0f;
            return 0.0f;
        }
        if (!std::isfinite(dt) || !(dt > 0.0f))
            return 0.0f;
        const float target = maxFatigue * sSecondWindShare;
        if (currentFatigue >= target)
        {
            remaining = 0.0f;
            return 0.0f;
        }
        const float rate = target / sSecondWindDuration;
        const float gain = std::min({ remaining, rate * dt, target - currentFatigue });
        remaining = std::max(0.0f, remaining - gain);
        if (remaining <= 1e-4f)
            remaining = 0.0f;
        return gain;
    }
}

#endif
