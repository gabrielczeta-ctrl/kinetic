#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_SHOVEPATH_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_SHOVEPATH_HPP

#include <array>
#include <cstddef>

// SHOVE-03 (user 2026-12-13: "proper shield bashing and shoving", among the
// "animations we're missing"): the bare-handed shove and the shield bash as
// one committed shape each, so the move can be tested without the engine.
// Before, both were a brace's reach: the hands went straight to the chest.
//
// The shove: the hands are drawn in to the chest with the elbows out (the
// wind-up), a foot steps in, both arms extend together with the pelvis
// driving forward (the strike), and the hands come back (the recover).
// The shield bash: the shield arm is cocked back to its shoulder with the
// elbow tucked and the trunk coiled away, the shield is punched along a
// straight line at the aim with a short step of the shield-side foot and
// the pelvis behind it, and the arm comes back to the guard.
//
// Pure: no Jolt or engine types. Lengths in one unit (the caller's), times
// in seconds, angles in radians.

namespace RagdollCore
{
    // A point relative to the arm's own shoulder in the chest's frame:
    // forward toward the target, side to the actor's right, up.
    struct ShovePoint
    {
        float mForward = 0.0f;
        float mSide = 0.0f;
        float mUp = 0.0f;
    };

    enum class ShoveKind
    {
        Shove, // both hands
        ShieldBash, // the shield arm alone
    };

    enum class ShovePhase
    {
        WindUp, // the hands to the chest / the shield arm cocked back
        Strike, // straight at the aim, and pressed there
        Recover, // back to the guard, the arms handed back
        Done,
    };

    // The shape of the move; lengths as shares of the arm's length. "In" is
    // toward the body's middle, "out" to the arm's own side.
    struct ShovePathShape
    {
        // Where the wind-up brings the hand.
        float mChamberForward = 0.28f, mChamberIn = 0.16f, mChamberUp = -0.14f;
        // The elbow's bend in the wind-up (out, up, behind) and in the
        // strike (out, up; a little behind the hand's line).
        float mChamberElbowOut = 0.75f, mChamberElbowUp = -0.55f, mChamberElbowBack = 0.35f;
        float mStrikeElbowOut = 0.6f, mStrikeElbowUp = -0.75f;
        // The most of the arm the strike asks for (never a locked elbow).
        float mReach = 0.92f;
        // The share of the strike at which the hand is at the aim; it
        // presses there for the rest.
        float mArrive = 0.9f;
        // Where the recover brings the hand.
        float mGuardForward = 0.34f, mGuardIn = 0.05f, mGuardUp = -0.42f;
        // The share of the recover from which the arm is handed back
        // (ShovePathSample::mWeight falls to 0); the body is back by then.
        float mRelease = 0.4f;
        // The pelvis' pitch: back in the wind-up, forward into the strike.
        float mLeanBack = 0.02f, mLeanForward = 0.12f;
        // The trunk's turn: the striking shoulder back in the wind-up,
        // forward in the strike (0: none, both shoulders work).
        float mCoil = 0.0f, mUncoil = 0.0f;
        // The pelvis' travel as a share of the arm: back, then forward.
        float mDriveBack = 0.03f, mDriveForward = 0.2f;
        // The drive step: the foot lifts mStepLead s before the strike,
        // swings mStepTime s and lands mStepLength of the leg ahead.
        float mStepLead = 0.06f, mStepTime = 0.18f, mStepLength = 0.28f;
    };

    struct ShoveArmInput
    {
        bool mDrives = false; // this arm takes part
        float mLength = 1.0f; // shoulder to hand with the arm straight
        ShovePoint mStart; // the hand when the move began
        ShovePoint mAim; // the point on the target the hand drives at
    };

    struct ShovePathInput
    {
        ShoveKind mKind = ShoveKind::Shove;
        float mWindUp = 0.12f, mStrike = 0.14f, mRecover = 0.28f;
        std::array<ShoveArmInput, 2> mArms; // 0 left, 1 right
        ShovePathShape mShape;
    };

    // The kind's own times and shape, and its arms taking part: both for a
    // shove, `bashArm` alone for a bash.
    ShovePathShape shovePathShape(ShoveKind kind);
    ShovePathInput shovePathInput(ShoveKind kind, std::size_t bashArm = 0);

    struct ShoveArmSample
    {
        bool mDrives = false;
        ShovePoint mHand;
        // The way the elbow bends: a unit vector in the same frame.
        ShovePoint mElbow{ 0.0f, 0.0f, -1.0f };
    };

    struct ShovePathSample
    {
        ShovePhase mPhase = ShovePhase::Done;
        std::array<ShoveArmSample, 2> mArms;
        // The pelvis' pitch: > 0 toward the target, < 0 back.
        float mLean = 0.0f;
        // The trunk's turn: > 0 the striking shoulder drawn back, < 0
        // driven forward.
        float mCoil = 0.0f;
        // The pelvis' travel toward the target as a share of the arm's
        // length: < 0 back in the wind-up.
        float mDrive = 0.0f;
        // The drive step: asked from a little before the strike to its end
        // (a foot swinging mStepTime s to mStepLength of the leg ahead).
        bool mStep = false;
        float mStepTime = 0.0f, mStepLength = 0.0f;
        // 0-1: the share of this pose over the arms' own (1 from the start;
        // 0 at the end, when the arms are the guard's again).
        float mWeight = 0.0f;
    };

    float shovePathDuration(const ShovePathInput& input);
    // The end of the strike: the push has landed by then.
    float shovePathStrikeEnd(const ShovePathInput& input);
    // The earliest a hand's arrival counts as the push: the strike under
    // way (a hand resting near the chest in the wind-up is not the push).
    float shovePathContactFrom(const ShovePathInput& input);
    // The aim as the strike reaches it: along the line from the shoulder,
    // at most ShovePathShape::mReach of the arm.
    ShovePoint shovePathStrikePoint(const ShovePathInput& input, std::size_t arm);
    // The path at `time` seconds into the move (before 0: the start; past
    // the end: the guard, ShovePhase::Done).
    ShovePathSample shovePath(const ShovePathInput& input, float time);

    // The foot the drive step is taken with (0 left, 1 right), from how far
    // each foot stands ahead of its hip along the line to the target: a
    // bash steps with the shield side's foot unless that one already leads
    // by a quarter of the leg; a shove steps with the foot further back
    // (the right when they stand level).
    std::size_t shoveDriveFoot(ShoveKind kind, std::size_t bashArm, float leftAhead, float rightAhead,
        float legLength);

    // Post-get-up grace window against chain shield-bash/shove knockdowns:
    // freshly risen fighters still take damped impact push, but cannot be
    // immediately chain-toppled before they can step or raise guard.
    struct PostGetUpShoveGrace
    {
        float mPushScale = 1.0f;
        bool mAllowKnockdown = true;
    };

    PostGetUpShoveGrace evaluatePostGetUpShoveGrace(float sinceGetUpSeconds, float graceSeconds = 1.8f) noexcept;

    // Shoves and shield bashes are space-making push-backs and guard-breakers,
    // never direct knockdowns (always returns false).
    struct ShoveKnockdownInput
    {
        float mShoverStrength = 50.0f;
        float mVictimStrength = 50.0f;
        float mVictimFatigue = 1.0f;
        float mRunIn = 0.0f;
        int mExtraClicks = 0;
        bool mShieldBash = false;
        bool mVictimGuarded = false;
        bool mBareGuarded = false;
        bool mAllowKnockdown = true;
        bool mVictimWasOffBalance = false;
        bool mVictimWasAirborne = false;
    };

    bool evaluateShoveKnockdown(const ShoveKnockdownInput& input) noexcept;

    // The shover's run is in the shove (play 12-17: "shoves or just straight
    // up being projected into a ragdoll with enough speed pushes it hard"):
    // the speed (u/s) the bodies' closing speed along the push adds to the
    // shove's blow - 0.6 of what is past a walk (120 u/s), at most 420. No
    // guard and no strength ratio takes this part away.
    float shoveRunIn(float closingSpeed) noexcept;

    // A body running or thrown into a standing one (BODY_RAM): there was no
    // rule, the limbs met as raw contacts and the struck fighter's root hold
    // cancelled the push within two steps.
    struct BodyRamInput
    {
        float mClosing = 0.0f; // the bodies' closing speed along the flat line between them, u/s
        float mFlatDistance = 1e6f; // centre of mass to centre of mass, flat
        float mHeightGap = 0.0f; // centres of mass, vertical
        float mRammerMass = 80.0f; // kg
        bool mVictimGuards = false;
        bool mVictimFreshlyUp = false; // within the get-up's grace: pushed less, never floored
        float mTrigger = 420.0f; // closing speed a ram begins at (above an NPC's run-in); <= 0 = off
        float mKnock = 700.0f; // closing speed that floors an unguarded fighter (x1.25 into a guard)
    };
    struct BodyRam
    {
        bool mHits = false;
        float mSpeed = 0.0f; // the blow's approach speed, u/s
        float mMass = 0.0f; // its carried mass, kg
        float mCarry = 0.0f; // the whole body's push along the line, u/s
        float mBack = 0.0f; // the share of the blow's speed the rammer takes back
        bool mFalls = false;
    };
    BodyRam evaluateBodyRam(const BodyRamInput& input) noexcept;
}

#endif
