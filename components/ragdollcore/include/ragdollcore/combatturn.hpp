#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_COMBATTURN_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_COMBATTURN_HPP

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    // Below this yaw error (0.05 deg), no turn step is emitted.
    inline constexpr float sCombatTurnDeadZoneDegrees = 0.05f;
    inline constexpr float sCombatTurnDeadZoneRadians
        = sCombatTurnDeadZoneDegrees * (3.14159265358979323846f / 180.0f);

    // An eased turn trails a target that keeps moving (by its speed times the ease:
    // 7 deg at 90 deg/s and 0.08 s). Up to here it still counts as aimed, or a guard
    // being circled would never get to strike.
    inline constexpr float sCombatTurnAimedRadians = 10.0f * (3.14159265358979323846f / 180.0f);

    // Frame-rate-independent exponential ease toward a target angle:
    //   turn = error * (1 - exp(-dt / seconds)),
    // capped to [-limitRadians, +limitRadians], returning 0 under 0.05 degrees.
    // seconds <= 0 applies the full error up to the limit.
    inline float combatTurnStep(float errorRadians, float limitRadians, float dt, float seconds)
    {
        if (!std::isfinite(errorRadians) || !std::isfinite(limitRadians) || !std::isfinite(dt)
            || !std::isfinite(seconds) || limitRadians <= 0.0f || dt <= 0.0f)
            return 0.0f;
        if (std::abs(errorRadians) < sCombatTurnDeadZoneRadians)
            return 0.0f;
        const float step = seconds > 0.0f ? errorRadians * (1.0f - std::exp(-dt / seconds)) : errorRadians;
        return std::clamp(step, -limitRadians, limitRadians);
    }
}

#endif
