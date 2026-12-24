#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_FOOTWORK_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_FOOTWORK_HPP

#include <Jolt/Jolt.h>

#include <Jolt/Math/Vec3.h>

namespace RagdollCore
{
    // Fighting footwork (user 2026-12-22: "directional attack steps, body turn on sidesteps,
    // pivot, parry footwork, and yes give them to the enemy and balance it with stats and
    // leveling"): a short step that goes with a cut or a parry, for the player and the enemies.
    // Pure decisions; the engine adds the step's velocity to what the legs are asked for.

    // How good a fighter's feet are, 0..1.
    struct FootworkStats
    {
        float mSkill = 30.0f; // the weapon's (or Hand-to-hand), 0..100
        float mAgility = 40.0f, mSpeed = 40.0f; // 0..100
        float mLevel = 1.0f;
        float mFatigue = 1.0f; // current / maximum
        float mEncumbrance = 0.0f; // carried / capacity
    };
    float footworkQuality(const FootworkStats& stats);

    struct FootworkStep
    {
        bool mOn = false;
        JPH::Vec3 mDirection = JPH::Vec3::sZero(); // world, flat, unit
        float mLength = 0.0f; // u the step adds
        float mTime = 0.0f; // s it takes
        float mTurn = 0.0f; // the hips' turn that goes with it, rad, right positive
    };

    struct FootworkInput
    {
        bool mPlayer = false;
        // The movement keys (player) or what the AI asks (enemy): -1..1.
        float mAskRight = 0.0f, mAskForward = 0.0f;
        JPH::Vec3 mForward = JPH::Vec3::sAxisY(); // flat, unit
        float mDistance = -1.0f; // u to the foe, < 0 none
        float mQuality = 0.5f;
        float mRoll = 0.0f; // 0..1, the enemy's dice
        float mSideRoll = 0.0f; // 0..1, which side an enemy takes
    };
    // The step that goes with a cut. The player's goes the way of the keys, none without them.
    // An enemy takes one by its quality: round the foe, or out when crowded (closing the gap
    // is the strike lunge's, computeStrikeLungeVelocity).
    FootworkStep attackStep(const FootworkInput& input);
    // The step that goes with a parry or a block that held: the player's keys, else off the
    // line, back and to a side.
    FootworkStep parryStep(const FootworkInput& input);

    // The step's velocity `elapsed` s into it: in and out smoothly, mLength in all.
    JPH::Vec3 footworkVelocity(const FootworkStep& step, float elapsed);
    // The velocity added on top of `baseVelocity`: full boost from standstill or across the
    // current travel, tapered smoothly when already moving fast along `step.mDirection` so
    // walking attacks get a crisp lunge accent without double-stacking into walk-lean spikes.
    JPH::Vec3 footworkEffectiveVelocity(const FootworkStep& step, float elapsed, JPH::Vec3Arg baseVelocity);

    // The hips' turn toward the foe as a body steps sideways: a sidestep faces where it was, so
    // the foe is left over a shoulder. `right` < 0 = to the left.
    float sidestepTurn(float right, float quality);

    // The pivot: the second foot of a sidestep swings round the first by the angle the step
    // went round the foe, so the stance faces the foe again. `follow` is where it would land,
    // `lead` where the first foot stands, `from` and `to` the body before and after.
    JPH::Vec3 pivotLanding(
        JPH::Vec3Arg follow, JPH::Vec3Arg lead, JPH::Vec3Arg from, JPH::Vec3Arg to, JPH::Vec3Arg foe);
}

#endif
