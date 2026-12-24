#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_DROPROLL_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_DROPROLL_HPP

#include <ragdollcore/rootstrength.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <cstdint>
#include <optional>
#include <string_view>

namespace RagdollCore
{
    // KINETIC-2 phase 3, the reaction path's drop roll (PGC-03 C8b, DROP-01,
    // ACRO-01) upgraded with Kimodo-SOMA-RP-v1.2 directional roll profiles
    // (tools/kimodo-gaits/out/round3rp/roll-profiles.txt) and Acrobatics-gated
    // ukemi breakfall recovery.
    //
    // Pure: no engine types.

    enum class RollStyle : std::uint8_t
    {
        ForwardDrop = 0, // rolldrop: ledge drop shoulder roll
        ForwardCombat, // rollcombat: stationary / combat forward roll
        ForwardRun, // rollrun: running dive forward roll
        Left, // rollleft: sideways left dodge/breakfall roll
        Right, // rollright: sideways right dodge/breakfall roll
        Backward, // rollback: backward dodge / ukemi breakfall roll
    };

    std::string_view rollStyleName(RollStyle style) noexcept;
    std::string_view rollStyleTrackName(RollStyle style) noexcept;
    // Selects the exact Kimodo MotionTrack name for a combat/ukemi/drop roll,
    // including diagonal flanking rolls (`rollfwdleft` / `rollfwdright`).
    std::string_view selectCombatRollTrackName(RollStyle style, bool ukemi, JPH::Vec3Arg travelWorld,
        JPH::Vec3Arg facingWorld) noexcept;

    // NPCs roll, tumble out of a fall and flip from this Acrobatics up (user 12-17: "reserve it for
    // enemy npcs with 70+ acrobatics"). The rest side-step.
    inline constexpr float sNpcRollAcrobatics = 70.0f;

    // A side-step costs this share of a roll's fatigue.
    inline constexpr float sSideStepFatigueShare = 0.5f;

    struct CombatRollPolicyInput
    {
        bool mIsPlayer = false;
        bool mFromCrouch = false;
        bool mDoubleTap = false;
        bool mHasShield = false;
        float mAcrobatics = 0.0f;
        float mFatigueRatio = 1.0f;
        float mEncumbranceRatio = 0.0f;
        float mSpeed = 0.0f;
        float mRollSpeedThreshold = 240.0f;
        float mForwardDot = 1.0f;
    };

    struct CombatRollPolicyDecision
    {
        bool mRoll = false;
        bool mAllowAttackCancel = false;
        float mCounterWindowSeconds = 0.0f;
    };

    // Decides whether a combat dodge request executes a directional combat roll
    // (player double-tap Alt, crouch-roll, brisk directional dodge, or an acrobatic unshielded NPC)
    // vs. a crisp Half-Sword footwork sidestep.
    CombatRollPolicyDecision evaluateCombatRollPolicy(const CombatRollPolicyInput& input) noexcept;

    // Agility + Acrobatics combat/parkour roll scaling:
    // low-skill heavy builds stay weighty (~1.25s total), mid-level fighters
    // are brisk (~0.95s), and 80+ Agility/Acrobatics (70+ for Khajiit/Argonian)
    // unlock snappy ~0.60-0.75s combat rolls that keep sprint momentum.
    struct RollAgilityInput
    {
        float mAgility = 40.0f; // 0..100+
        float mAcrobatics = 30.0f; // 0..100+
        float mSpeed = 40.0f; // Speed attribute 0..100+
        float mFatigueTerm = 1.0f; // Morrowind fatigueTerm (~0.75..1.25)
        float mEncumbranceRatio = 0.0f; // 0..1+
        bool mBeastRace = false; // Khajiit / Argonian early agile mastery
        bool mFromCrouch = false;
    };

    struct RollAgilityTuning
    {
        float mMastery = 0.0f; // 0..1 combined Agility/Acrobatics roll mastery
        float mSpeedDemon = 0.0f; // 0..1 super-agile tier (80+, or 70+ Khajiit/Argonian)
        float mAbsorbTime = 0.115f; // Absorb tuck duration (s)
        float mRateCap = 7.9f; // Peak angular roll rate (rad/s)
        float mMinRateScale = 1.0f; // Scales Kimodo profile angular rates
        float mRiseTime = 0.48f; // Rise-to-feet duration (s)
        float mMinGroundSpeed = 175.0f; // Minimum ground combat roll impulse (u/s)
        float mMaxGroundSpeed = 235.0f; // Ground combat roll speed cap (u/s)
        float mSpeedKeep = 0.72f; // Share of entry speed preserved across roll
        float mTrackRateScale = 1.0f; // MotionTrack playback speed multiplier
    };

    RollAgilityTuning evaluateRollAgilityTuning(const RollAgilityInput& input) noexcept;

    struct RollStyleProfile
    {
        float mRadius = 36.0f; // effective rolling radius (game units at 70 u leg)
        float mPeakRateRad = 7.5f; // Kimodo mid-roll peak angular speed (rad/s)
        float mMinRateRad = 3.6f; // minimum progression angular speed (rad/s)
        float mHandStartRad = 1.17f; // ~67 deg: hands reach ground after dive entry
        float mHandEndRad = 4.64f; // ~266 deg: hands push off and release
        float mFootDownRad = 4.99f; // ~286 deg: recovery lead foot plants
        float mRiseThetaRad = 5.06f; // ~290 deg: Roll -> Rise transition angle
        float mMinRiseAlong = 0.0f; // minimum speed to stand (0 for stationary/side/back rolls)
        float mTimeout = 1.85f;
        float mShoulderBias = 0.35f; // diagonal roll-axis tilt over shoulder
    };

    RollStyleProfile rollStyleProfile(RollStyle style) noexcept;

    // Theta-varying Kimodo roll body posture sample (replaces static ball curl).
    struct RollPoseSample
    {
        float mPelvisHeightShare = 0.5f; // pelvis height / leg length
        float mLeadKneeRad = 1.2f; // positive flexion (rad)
        float mTrailKneeRad = 1.2f; // positive flexion (rad)
        float mLeadHipRad = 1.2f; // hip flexion (rad)
        float mTrailHipRad = 1.2f;
        float mTrunkCurlRad = 0.45f; // forward spine curl (rad)
        float mHandContactWeight = 0.0f; // [0..1] inside Kimodo hand-plant window
        float mFootLungeWeight = 0.0f; // [0..1] asymmetric lunge opening into Rise
        float mWhipRateScale = 1.0f; // non-uniform Kimodo angular speed profile
    };

    RollPoseSample sampleRollPoseProfile(RollStyle style, float thetaRad) noexcept;

    // The pelvis over the ground (leg lengths) in a low side roll, by the roll
    // angle: the Kimodo side rolls squat to half height before they tip over,
    // and pass over the shoulders at a quarter to a third.
    float lowSideRollPelvisHeight(float thetaRad) noexcept;

    // Classifies roll style from travel direction relative to facing and context.
    RollStyle classifyRollStyle(JPH::Vec3Arg travelWorld, JPH::Vec3Arg facingWorld, float entrySpeed,
        bool fromDrop) noexcept;

    // Acrobatics-gated ukemi breakfall recovery from non-fatal knockdowns.
    struct UkemiInput
    {
        float mAcrobatics = 0.0f; // 0..100+
        float mFatigueRatio = 1.0f; // 0..1
        float mHorizontalSpeed = 0.0f; // knockback speed along ground (u/s)
        bool mPlayerCrouching = false; // deliberate player ukemi trigger
        bool mNimblePlayer = false; // high Acrobatics and Agility: slower knocks roll too
        bool mHeadTrauma = false; // catastrophic head blow blocks ukemi
        bool mParalyzedOrDying = false;
        JPH::Vec3 mFallDirection = JPH::Vec3::sZero(); // horizontal knockback/fall dir
        JPH::Vec3 mFacing = JPH::Vec3::sAxisY();
    };

    struct UkemiDecision
    {
        bool mTrigger = false;
        RollStyle mStyle = RollStyle::Backward;
        JPH::Vec3 mTravel = JPH::Vec3::sAxisY();
        float mSkillShare = 0.0f; // 0..1 Acrobatics mastery
    };

    UkemiDecision evaluateUkemiBreakfall(const UkemiInput& input) noexcept;

    struct DropRollSettings
    {
        float mRadius = 24.0f; // the rolling ball's radius (the target's rate)
        float mLeadDeg = 50.0f; // the target at most this far ahead
        float mTimeout = 1.4f; // seconds
        // A twist: the torso's up this far along the roll axis for 0.25 s ends
        // the roll (0.7 for 0.15 s aborted 1 in 3 rolls that would have stood).
        float mTwist = 0.85f;
        // Kimodo-driven roll parameters (optional; defaults preserve legacy tests
        // unless mUseKimodoProfile is enabled by the caller).
        bool mUseKimodoProfile = false;
        RollStyle mStyle = RollStyle::ForwardDrop;
        float mMinRiseAlong = 20.0f; // 0 for combat/side/back/ukemi rolls
        // Seconds from the squat the roll ends in to standing, all of it the roll's own (the clips
        // take 0.5-0.6). 0: the roll lets go after 0.2 s, and the standing root has to fetch the
        // pelvis from a third of its height.
        float mRiseTime = 0.0f;
        // Absorb tuck duration (s); defaults to 0.12 s for legacy tests, shortened by Agility/Acrobatics.
        float mAbsorbTime = 0.12f;
        // Scales Kimodo profile min/peak angular rates (>1 for high Agility/Acrobatics).
        float mMinRateScale = 1.0f;
    };

    struct DropRollState
    {
        RootRollPhase mPhase = RootRollPhase::None;
        float mPhaseTime = 0.0f;
        float mTotal = 0.0f;
        float mTheta = 0.0f; // the measured roll angle, unwrapped (rad)
        float mThetaRawLast = 0.0f;
        float mRate = 0.0f; // filtered, rad/s
        float mTarget = 0.0f; // the root's roll angle (rad)
        float mTwistTime = 0.0f;
        float mStallTime = 0.0f;
        float mTuck = 0.0f;
        float mPosture = 0.0f;
        bool mHandsReleased = false;
    };

    struct DropRollInput
    {
        float mDt = 0.0f;
        JPH::Vec3 mAxis = JPH::Vec3::sAxisX(); // the roll axis (world)
        JPH::Vec3 mPelvisUp = JPH::Vec3::sAxisZ();
        JPH::Vec3 mTorsoUp = JPH::Vec3::sAxisZ();
        float mAlong = 0.0f; // the body's speed along the roll's travel, >= 0
        float mImpact = 0.0f; // the touchdown's vertical speed
        bool mToBack = false; // the plan ends on the back
        // ACRO-01: the turn rate's cap by skill (8 rad/s without the skill tier).
        float mRateCap = 8.0f;
        bool mFootSupported = false;
    };

    struct DropRollStep
    {
        bool mReleaseHands = false; // the planted hands let go (past 70 deg)
        bool mPlantHands = false; // the hands go to the ground ahead
        bool mToRoll = false;
        bool mToRise = false; // the caller records the pelvis height
        // Ended this step: the result ("back", "stalled", "twist", "timeout",
        // "slow", "stand", "rise") and whether the body falls.
        const char* mEnd = nullptr;
        bool mFall = false;
    };

    // A body vector's angle about the roll axis from straight up (positive
    // along the travel); atan2, so a twist off the axis does not drift it.
    float dropRollTheta(JPH::Vec3Arg axis, JPH::Vec3Arg v);

    // One step of a begun roll (Absorb, Roll or Rise), after the caller
    // advanced mPhaseTime and mTotal and found the root held, no hit and the
    // pose readable.
    DropRollStep stepDropRoll(DropRollState& state, const DropRollInput& input, const DropRollSettings& settings);

    // The root during the roll: pitched about the axis to the target from
    // the yaw at the touchdown (`base`), lowered on the absorb by the impact,
    // at the pelvis's own height rolling (the ground carries the body), eased
    // back up to the standing height on the rise; with the ACRO-01 skill tier
    // the run carried through by skill (`keep` x the entry speed).
    struct DropRollRootInput
    {
        RootRollPhase mPhase = RootRollPhase::None;
        float mPhaseTime = 0.0f;
        float mTarget = 0.0f;
        JPH::Vec3 mAxis = JPH::Vec3::sAxisX();
        JPH::Quat mBase = JPH::Quat::sIdentity();
        float mImpact = 0.0f;
        std::optional<JPH::Real> mPelvisZ;
        float mRiseZ = 0.0f;
        float mRiseTime = 0.4f; // seconds to the standing height
        float mAbsorbTime = 0.12f; // seconds of initial crouch/absorb drop
        // ACRO-01: the run's share kept (keep > 0), the entry speed, the
        // body's speed along the travel and the travel.
        float mKeep = 0.0f;
        float mEntrySpeed = 0.0f;
        float mAlong = 0.0f;
        JPH::Vec3 mTravel = JPH::Vec3::sAxisY();
    };
    void dropRollRootPose(const DropRollRootInput& input, JPH::RVec3& position, JPH::Quat& rotation);
}

#endif
