#ifndef OPENMW_RAGDOLLCORE_STRAYSHOT_H
#define OPENMW_RAGDOLLCORE_STRAYSHOT_H

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    // A shot that fails Morrowind's hit roll leaves the bow a little off the aim and passes the body; a shot that
    // touches always counts (user 12-17: "the marksman % failure is a stray arrow instead of just contact not doing
    // damage"). OPENMW_RAGDOLL_K2_STRAY_SHOTS.

    // At arm's length no archer is this far off, so a shot from under ~3 m mostly lands whatever the roll.
    inline constexpr float sStrayMaxAngle = 0.16f; // rad, ~9 degrees
    // Wider than the body by this much: the nearest miss and the worst one.
    inline constexpr float sStrayNear = 12.0f, sStrayFar = 70.0f; // u

    struct StrayShot
    {
        float mYaw = 0.0f; // rad, + = to the right
        float mPitch = 0.0f; // rad, + = up
    };

    // `badness` 0..1: how far the roll missed the chance. `side` and `lift`: two rolls, 0..1.
    inline StrayShot strayShot(float distance, float halfWidth, float badness, float side, float lift) noexcept
    {
        const auto unit = [](float value) { return std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.0f; };
        const float past = std::max(0.0f, halfWidth) + sStrayNear + (sStrayFar - sStrayNear) * unit(badness);
        StrayShot out;
        out.mYaw = std::min(sStrayMaxAngle, std::atan2(past, std::max(1.0f, distance)));
        // Mostly wide, sometimes high too, seldom low: never over the sideways share.
        out.mPitch = out.mYaw * (0.75f * unit(lift) - 0.15f);
        if (unit(side) < 0.5f)
            out.mYaw = -out.mYaw;
        return out;
    }

    // How far a possible target is off the aim, as a share of what still counts as aimed at: 1 and over is not.
    // `along` and `across`: level distances along and across the aim; `rise`: the target's middle above the aim line
    // at that distance (a far target is aimed over, so the line may pass well above it, not well under).
    inline float strayAimMiss(float along, float across, float rise, float halfWidth, float halfHeight) noexcept
    {
        if (!(along > 0.0f))
            return 10.0f;
        const float wide = halfWidth + 24.0f + 0.04f * along;
        const float over = halfHeight + 24.0f + 0.25f * along, under = halfHeight + 24.0f + 0.04f * along;
        return std::max(std::abs(across) / wide, rise < 0.0f ? -rise / over : rise / under);
    }
}

#endif
