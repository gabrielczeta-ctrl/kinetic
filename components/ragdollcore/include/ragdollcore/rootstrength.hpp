#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ROOTSTRENGTH_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_ROOTSTRENGTH_HPP

#include <ragdollcore/uprightholder.hpp>

#include <array>
#include <cstdint>

namespace RagdollCore
{
    // KINETIC-2 phase 4, root strength (PLAN.md "KINETIC-2": "root strength
    // becomes one function with named budget terms"). The soft root holds the
    // pelvis to the capsule with springs; three numbers say how hard:
    // - strength: scales every soft-root term (horizontal, tilt, vertical,
    //   weight support);
    // - horizontal: the horizontal hold's share on top of the strength;
    // - support: the share of the body's weight the root carries.
    // Each comes from named terms, every one reported (RootStrength), so a
    // trace says which term set the number. Moved from the old integration's
    // updateKinematicRoot. It is the only path: the old copy and its switch,
    // OPENMW_RAGDOLL_K2_ROOT, are gone. The weight budget (the support
    // handed to the legs) keeps its values: it waits on the legs carrying the
    // weight (MOVE-01 W3-W5).
    //
    // Pure: no engine types.

    // The drop roll's phases as the root sees them (None also while armed).
    enum class RootRollPhase : std::uint8_t
    {
        None,
        Absorb,
        Roll,
        Rise,
    };

    struct RootStrengthSettings
    {
        // A get-up's strength cap (the hit settings' get-up strength), reached
        // through the ramp below.
        float mGetUpStrength = 1.0f;
        // Getting up, and after a topple rehold, the strength grows from
        // [0] to full over [1] seconds: at full strength from the clip's first
        // frame it yanked the lying body to the clip's pose (2026-09-26).
        // OPENMW_RAGDOLL_GETUP_RAMP ([1] 0 = no ramp).
        std::array<float, 2> mGetUpRamp{ 0.2f, 1.2f };
        // PGC knob A, the root budget: standing, moving, braking (the body
        // 20+ u/s faster than its request). OPENMW_RAGDOLL_PGC_BUDGET.
        bool mBudget = true;
        std::array<float, 3> mBudgetShares{ 0.15f, 0.3f, 0.45f };
        // Above this speed (asked or the body's) the budget weakens only the
        // horizontal hold; weight and vertical stay whole (unarmed running
        // "choppy", 2026-09-30). OPENMW_RAGDOLL_PGC_MOVE_VERTICAL (0 = off).
        float mMoveVertical = 180.0f;
        // Climbing faster than this (u/s) the root keeps its whole strength
        // (STAIRS-01). OPENMW_RAGDOLL_PGC_CLIMB_HOLD (0 = off).
        float mClimbHold = 100.0f;
        TiltHoldSettings mTiltHold;
        // K2_UNEVEN: on uneven ground the lift's strength returns as the
        // pelvis hangs from [0] to [1] u under its target ([1] <= [0]: off).
        std::array<float, 2> mSagHold{ 0.0f, 0.0f };
        // The horizontal hold while a catch step runs
        // (OPENMW_RAGDOLL_CATCH_HOLD) and just after a jump lands
        // (OPENMW_RAGDOLL_LANDING_HOLD); 1 = whole.
        float mCatchHold = 1.0f;
        float mLandingHold = 1.0f;
        // LEGS_LEAD: the legs carry the body, the root only steadies it.
        float mLegsLeadShare = 0.0f;
        // The legs-lead share eased in and out over this many seconds (R3
        // Movement, 11-25). The lead flickers: 132 on/off episodes in the
        // 18:30 fight's 2 minutes, median 55 ms, 107 of them under 150 ms;
        // each one cut the hips' horizontal pull from whole to the share (0)
        // and back within a few steps while the capsule, debounced, kept
        // leading - a jolt every time. Eased, a 55 ms flicker moves the pull
        // by about half and a held lead still reaches its share.
        // OPENMW_RAGDOLL_LEGS_LEAD_EASE = seconds (0 = switched, as before).
        float mLegsLeadEase = 0.1f;
        // The catch-up (R3 Movement, 11-25): above the moving speed the root's
        // horizontal hold is budgeted to its moving share (0.3), and with it
        // the pull is at most 0.3 x 5 g - short of the 1400 u/s^2 the
        // player's capsule starts, turns and stops at. The pelvis trailed:
        // the 18:30 fight's charges 80-123 u behind, StrideSim at the 1400
        // ramp 14 / 30 / 20 u (run start / 90-degree turn / stop) and 67 / 96
        // / 58 at a 470 u/s charge. While the pelvis trails its target by
        // more than [0] units the budget rises toward [2], all of it at [1]
        // (smoothstep); a body on its target (a steady run: 2 u) keeps the
        // soft share. StrideSim at the 1400 ramp, start / turn / stop peaks:
        // 350 u/s 34 / 61 / 28 -> 28 / 41 / 29, 470 u/s 67 / 96 / 58 -> 40 /
        // 47 / 38, 230 u/s and every NPC ramp (350 u/s^2) unchanged, no fall
        // (8,24 tipped the 470 charge over; a flat 0.45 share holds tighter
        // but is stiffer at every step). OPENMW_RAGDOLL_ROOT_CATCH_UP =
        // "from u, full u, share" (share 0 = off).
        std::array<float, 3> mCatchUp{ 15.0f, 45.0f, 0.6f };
        // The drop roll (DROP-01): the root's strength while rolling.
        float mRollStrength = 0.35f;
        // K2_CALM: the strength of a root holding a calm NPC to the
        // animation (RootStrengthInput::mCalm blends it in).
        float mCalmStrength = 0.0f;
        // No snap-back (user 11-24 quality bar: "never righted faster than a
        // person could right themselves"; video 11-24 2:33, a parried guard
        // tipped 60-70 degrees was hauled upright in under half a second as
        // the hit strength grew back). Tipped past [1] degrees and coming back
        // up faster than [0] degrees a second, the root's strength and
        // horizontal hold yield by the over-speed's share (rate cap / rate,
        // at least [2]), within 0.05 s, and come back over 0.3 s: the body
        // rises at a person's pace or the legs must take it (a step, a
        // catch, a fall). Not while getting up, rolling or held calm.
        // OPENMW_RAGDOLL_RIGHTING_RATE = "deg/s, from deg, floor" ([0] 0 = off).
        std::array<float, 3> mRighting{ 0.0f, 20.0f, 0.3f };
    };

    struct RootStrengthInput
    {
        // The strength the hit rules leave (recoverRootStrength), 0-1.
        float mHitStrength = 1.0f;
        bool mRecoveryOwns = false; // getting up or blending back
        float mRequestSpeed = 0.0f; // asked, horizontal u/s
        float mBodySpeed = 0.0f; // the centre of mass's, horizontal u/s
        float mLandingFloor = 0.0f; // the PGC landing's floor on the strength
        bool mAirborne = false;
        float mVerticalVelocity = 0.0f; // the capsule's, u/s
        TiltHoldInput mTilt;
        bool mCatchRecovering = false;
        bool mLanding = false; // a jump's landing window runs
        float mStumble = 0.0f; // the bearings' stumble share (PGC_FALLS)
        bool mLegsLeading = false;
        float mTrail = 0.0f; // the pelvis off its target, horizontal u
        bool mUneven = false; // slope, stairs or rough ground (K2_UNEVEN)
        float mSag = 0.0f; // the pelvis under its target, u
        // BAL3_TUNE flat_sag (27 Nov, MOVEMENT-TARGET.html): the sag hold's band (from, full; u) on
        // flat ground too, for a body that walks on its own legs at the budget's 0.18 of the lift
        // (fighting NPCs from Balance V3 stage 4: their knees folded under the arena's walk);
        // {0, 0} = only on uneven ground, as before.
        std::array<float, 2> mFlatSag{ 0.0f, 0.0f };
        float mCalm = 0.0f; // the calm hold's level, 0-1 (calmhold.hpp)
        RootRollPhase mRoll = RootRollPhase::None;
        float mRollPhaseTime = 0.0f;
    };

    struct RootStrengthState
    {
        float mGetUpElapsed = 0.0f; // seconds in the current get-up
        float mReholdElapsed = 1000.0f; // seconds since a topple rehold
        float mHorizontalBudget = 1.0f; // the budget's horizontal share
        TiltHoldState mTilt;
        float mLastTilt = -1.0f; // degrees, the righting cap's last tilt (< 0: none)
        float mRighting = 1.0f; // the righting cap's eased share
        float mLegsLead = 0.0f; // the legs lead's eased level, 0-1
    };

    // The terms, in the order they apply.
    struct RootStrength
    {
        float mGetUpRamp = 1.0f;
        float mReholdRamp = 1.0f;
        float mHeld = 1.0f; // min(hit strength, rehold ramp)
        float mBudgeted = 1.0f; // after the budget, landing floor and climb hold
        bool mMovingVertical = false; // the budget weakened only the horizontal hold
        bool mClimbing = false;
        float mSagHold = 0.0f; // the share of the held strength a hanging pelvis got back (K2_UNEVEN)
        float mTiltShare = 0.0f;
        float mStrength = 1.0f; // final, after recovery and the roll
        float mHorizontalBudget = 1.0f;
        float mHorizontalHold = 1.0f; // catch, landing and stumble
        float mHorizontal = 1.0f; // final
        float mRighting = 1.0f; // the righting cap's share on both (1: not capped)
        float mLegsLead = 0.0f; // the legs lead's level on the horizontal hold, 0-1
        float mCatchUp = 0.0f; // the catch-up's level on the budget, 0-1
    };

    // The moving share with the catch-up (RootStrengthSettings::mCatchUp):
    // `share` raised toward catchUp[2] as `trail` goes from catchUp[0] to
    // catchUp[1]; `level` (optional) gets how far, 0-1.
    float rootCatchUpShare(float share, float trail, const std::array<float, 3>& catchUp, float* level = nullptr);

    // Hit recovery: the strength a hit took grows back at `perSecond`,
    // slower at low weapon control (user 2026-09-30: "takes more to recover
    // from a hit"; OPENMW_RAGDOLL_HIT_RECOVERY_SKILL = the share lost at no
    // control).
    float recoverRootStrength(
        float strength, float perSecond, float weaponControl, float recoverySkill, float dt);

    RootStrength updateRootStrength(
        const RootStrengthInput& input, const RootStrengthSettings& settings, RootStrengthState& state, float dt);

    // The weight the root carries (setSoftRootSupport), on a held root only.
    struct RootSupportSettings
    {
        // Weight goes to the ground only through a foot: with no ground
        // contact the support fades within 0.1 s (off: a held root is on its
        // feet, and the fade dropped jumps). OPENMW_RAGDOLL_SOFT_ROOT_AIRFADE.
        bool mAirFade = false;
        // Standing on a wounded leg alone the root carries less, so the leg
        // gives (a limp). OPENMW_RAGDOLL_ROOT_BUDGET_LIMP (0 = off).
        float mLimpBudget = 0.0f;
        // The weight budget (MOVE-01 4.6 `support`, W5): walking on the
        // ground (15-150 u/s asked) the root holds this share and the legs the
        // rest, eased over 0.3 s. OPENMW_RAGDOLL_ROOT_WALK_SUPPORT (1 = whole).
        float mWalkSupport = 1.0f;
        float mRollSupport = 0.3f; // the drop roll's
    };

    struct RootSupportInput
    {
        bool mGroundContact = false;
        bool mFootfall = false; // Footfall drives the legs
        std::array<bool, 2> mPinned{}; // left, right: Footfall's pins
        std::array<float, 2> mWound{}; // left, right leg wound 0-1
        float mRequestSpeed = 0.0f;
        bool mAirborne = false;
        // On a slope, stairs or rough ground (K2_UNEVEN): the walk keeps the
        // root's whole lift there.
        bool mUneven = false;
        float mCalm = 0.0f; // the calm hold's level: the root carries the whole weight at 1
        RootRollPhase mRoll = RootRollPhase::None;
        float mRollPhaseTime = 0.0f;
    };

    struct RootSupportState
    {
        float mAir = 1.0f; // the air fade's share
        float mLimp = 1.0f; // eased
        float mWalk = 1.0f; // eased
    };

    float updateRootSupport(
        const RootSupportInput& input, const RootSupportSettings& settings, RootSupportState& state, float dt);
}

#endif
