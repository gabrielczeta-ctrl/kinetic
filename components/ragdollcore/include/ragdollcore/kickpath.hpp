#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_KICKPATH_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_KICKPATH_HPP

// KICK-02 (user 2026-12-13: kicking back, as one of the "animations we're
// missing"): the push kick (teep) as a path of the kicking foot, so the
// move is one committed shape and can be tested without the engine. The
// weight goes onto the standing foot, the knee is drawn up high (the
// chamber), the hip drives the sole straight at the aim (the strike), and
// the leg is drawn back and set down on a ground point (the recover) -
// the engine has Footfall land it there as a real step.
//
// Pure: no Jolt or engine types. Lengths in one unit (the caller's), times
// in seconds, angles in radians.

namespace RagdollCore
{
    // A point relative to the kicking leg's hip joint in the actor's frame:
    // forward along its facing, side to its right, up.
    struct KickPoint
    {
        float mForward = 0.0f;
        float mSide = 0.0f;
        float mUp = 0.0f;
    };

    enum class KickPhase
    {
        Chamber, // the weight shifts, then the knee comes up
        Strike, // the foot goes straight at the aim and presses there
        Recover, // back to a low chamber, then down onto the landing
        Done,
    };

    // The shape of the move; lengths as shares of the leg's length.
    struct KickPathShape
    {
        // The share of the chamber the foot stays down while the weight
        // moves over the standing foot.
        float mLoad = 0.3f;
        // The chamber: the foot ahead of and below the hip, which puts the
        // knee at hip height.
        float mChamberForward = 0.25f, mChamberUp = -0.42f;
        // The low chamber the leg is drawn back to before it is set down.
        float mReturnForward = 0.22f, mReturnUp = -0.55f;
        // The most of the leg the strike asks for (never a locked knee).
        float mReach = 0.97f;
        // The share of the strike at which the foot is at the aim; it
        // presses there for the rest.
        float mArrive = 0.8f;
        // The share of the recover spent drawing the leg back; the rest
        // sets it down.
        float mReturn = 0.45f;
        // The share of the recover from which the leg is handed back to
        // the stepping (KickPathSample::mWeight falls to 0).
        float mRelease = 0.6f;
        // The pelvis: back in the chamber, forward into the strike.
        float mLeanBack = 0.05f, mLeanForward = 0.07f;
        // The pelvis' roll toward the standing foot at a full
        // KickPathSample::mOverStance.
        float mOverStanceLean = 0.05f;
    };

    struct KickPathInput
    {
        float mChamber = 0.3f, mStrike = 0.16f, mRecover = 0.45f;
        // Hip joint to foot with the leg straight.
        float mLegLength = 1.0f;
        KickPoint mStart; // the foot when the kick began (on the ground)
        KickPoint mAim; // what the foot drives at
        KickPoint mLanding; // where the foot is set down (on the ground)
        KickPathShape mShape;
    };

    struct KickPathSample
    {
        KickPhase mPhase = KickPhase::Done;
        KickPoint mFoot;
        // The way the knee bends, a unit vector in the forward/up plane
        // (square to the line from the hip to the foot).
        float mKneeForward = 1.0f, mKneeUp = 0.0f;
        // The pelvis' pitch: > 0 toward the target, < 0 back.
        float mLean = 0.0f;
        // 0-1: how far the weight is over the standing foot.
        float mOverStance = 0.0f;
        // 0-1: the share of this pose over the stepping's own (1 from the
        // start; 0 at the end, when the foot is the stepping's again).
        float mWeight = 0.0f;
    };

    float kickPathDuration(const KickPathInput& input);
    // The aim as the strike reaches it, at most KickPathShape::mReach of the
    // leg from the hip: an aim past that keeps its line out and comes up
    // toward hip height (a far target is kicked higher, not short); one
    // further out than the leg is long is brought in, level.
    KickPoint kickPathStrikePoint(const KickPathInput& input);
    // The path at `time` seconds into the kick (before 0: the start; past
    // the end: the landing, KickPhase::Done).
    KickPathSample kickPath(const KickPathInput& input, float time);

    // Whether a kick finds its target already off balance - the only kind
    // a kick fells or throws (K2_PUSH_KICK's mSteadyCarryCap): staggering,
    // in the air, on one leg in a kick of its own, caught in a stride at a
    // run, or spent.
    struct KickVictimBalance
    {
        bool mStaggered = false; // a stun or stagger from an earlier blow runs
        bool mAirborne = false;
        bool mOneLegged = false; // kicking
        bool mStepping = false; // a foot is in the air
        float mSpeed = 0.0f; // horizontal body speed, u/s
        float mFatigue = 1.0f; // current / maximum
    };
    // A foot in the air counts from this body speed (u/s): a guard's
    // shuffle does not, a stride at a run does.
    inline constexpr float sKickStrideSpeed = 150.0f;
    // Fatigue below this share of the maximum counts as spent.
    inline constexpr float sKickSpentFatigue = 0.15f;
    bool kickFindsOffBalance(const KickVictimBalance& victim);
}

#endif
