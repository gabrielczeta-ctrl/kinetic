#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_FISTCONTROL_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_FISTCONTROL_HPP

#include <ragdollcore/cutwheel.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

namespace RagdollCore
{
    // Bare-hand fighting primitives: stances, punch timing, trajectory curves,
    // crosshair aiming, and carried punch mass. Pure: no engine types.
    //
    // Frame: the cut wheel's (the chest centre, x right, y forward, z up).

    enum class FistHand
    {
        Left,
        Right,
    };

    enum class PunchKind
    {
        Straight, // the jab (left) or the cross (right)
        Hook,
        Uppercut,
        Body, // a straight to the body
    };

    // Unarmed fighting stances (player-switchable via G / A_PhysicalGrip,
    // assigned to NPCs by race, class, skill and deterministic seed).
    enum class UnarmedStance
    {
        Untrained = 0, // very bad low-H2H civilian posture: hands low, clumsy wide slaps/flails
        Brawler = 1,   // street brawler: wide forward-pressuring stance, hooks, backfists, haymakers
        Boxing = 2,    // orthodox boxing: tight chin guard, snappy 1-2-hook-uppercut chains, bob & weave
        Monk = 3,      // martial arts / monk: poised open-palm & chop chains, superior palm parry
        Beast = 4,     // Khajiit / Argonian feral claws: crouched predatory stance, rapid raking swipes
    };

    struct UnarmedComboStep
    {
        FistHand mHand = FistHand::Left;
        std::string_view mLineName = "cross";
        PunchKind mKind = PunchKind::Straight;
        float mTwistScale = 1.0f; // multiplier on trunk twist for this beat
        float mBobLateral = 0.0f; // subtle lateral torso slip/weave (-1 left, +1 right)
        float mForwardDip = 0.0f; // forward crouch/lunge dip during strike
    };

    struct UnarmedStanceProfile
    {
        UnarmedStance mStance = UnarmedStance::Boxing;
        std::string_view mName = "Boxing";
        // Shoulder-relative idle/guard hand targets (fractions of arm length):
        // { forward, inward (+ toward centerline), up }
        std::array<float, 3> mLeftGuard{ 0.48f, 0.14f, 0.18f };
        std::array<float, 3> mRightGuard{ 0.33f, 0.20f, 0.17f };
        float mElbowFlare = 0.12f;     // outward elbow bend share
        float mElbowDown = 1.25f;      // downward elbow tuck weight
        float mStanceYawDeg = -40.0f;  // fighting chest angle (negative = left shoulder forward)
        float mStanceLean = 0.08f;     // forward fighting torso lean (radians)
        float mWindScale = 0.88f;      // combo wind-up time multiplier
        float mCutScale = 0.88f;       // combo strike time multiplier
        float mBackScale = 0.86f;      // combo return time multiplier
        float mDriveScale = 1.12f;     // punch drive spring frequency multiplier
        float mMassScale = 1.05f;      // punch carried mass multiplier
        float mGuardBias = 1.15f;      // NPC guard discipline / tightness
        float mPalmParryBonus = 0.0f;  // extra skill bonus for bare-hand palm parries
        bool mClawSlashes = false;     // Beast claws leave slash wounds on unarmored flesh
        std::array<UnarmedComboStep, 4> mCombo{};
    };

    const UnarmedStanceProfile& unarmedStanceProfile(UnarmedStance stance);
    std::string_view unarmedStanceName(UnarmedStance stance);
    UnarmedStance defaultPlayerUnarmedStance(bool isBeastRace);
    UnarmedStance cyclePlayerUnarmedStance(UnarmedStance current, bool isBeastRace);
    UnarmedStance assignNpcUnarmedStance(
        std::uint64_t seed, float h2hSkill, bool isBeastRace, bool isMonkClass, bool isCivilian);

    // Align a commanded fist with the current camera ray, in shoulder-relative
    // coordinates. Keeps its authored extension and the arm's reach. When the
    // ray misses that reach sphere, aims at its nearest reachable point.
    // This changes a motor target only; collisions still decide whether it lands.
    JPH::Vec3 aimFistTarget(JPH::Vec3 target, JPH::Vec3 rayOrigin, JPH::Vec3 rayDirection,
        float reach, float weight);

    // A fist's commanded place `elapsed` s after its punch ended: from where
    // the punch left it to where it is held now, eased over `seconds` (the
    // right fist's hold eases in over 0.12 s on the wheel; the left's took
    // its held place at once). `seconds` 0 or less = the held place.
    JPH::Vec3 easeFistToHold(JPH::Vec3 from, JPH::Vec3 hold, float elapsed, float seconds);

    // K2_PUNCH_MASS (R3 Fists, 11-25; user 11-24: hand to hand "a 4/10"): the
    // mass a landed punch carries into the struck part. The contact priced a
    // punch as the fist alone (1 kg) and left it out of K2_BLOW_PRESS (the
    // body riding the blow), so in FIST-09 (11-25 02:35) 5 of 9 landed punches
    // left the dummy at tier=absorb (body dv 3.7-10 u/s) and a punch to the
    // head moved it 110 u/s where a straight punch moves a head ~4 m/s (280
    // u/s, the reaction's own cap comment). A punch is the fist with the
    // forearm and shoulder set behind it: about 2.9 kg measured on Olympic
    // boxers (Walilko et al. 2005). `mMass` kg at full control (Hand-to-hand,
    // Agility, fatigue: 0..1), `mLowControl` of it at none, never less than
    // the fist's own; `mPress` lets the body riding the punch (a step in)
    // add to it as it does for weapons (off: in trial 2 a lunging punch rode
    // it to 5.6-7.4 kg and knocked a dummy down with one tap to the head).
    // mMass 0 = the fist's mass (today).
    struct PunchMassSettings
    {
        float mMass = 2.6f;
        float mLowControl = 0.7f;
        bool mPress = false;
    };
    float punchCarriedMass(float fistMass, float control, const PunchMassSettings& settings);

    // FIST-02's jab-cross alternation (OPENMW_RAGDOLL_FIST_ALTERNATE), as a
    // rule so NPCs can share it (NPC_FISTS, R3 Fists 11-25: unarmed NPCs
    // threw every punch with the right hand, the jab was the player's only).
    // A click with bare fists is the left jab on the left hand's turn, the
    // right hand's punch otherwise; after `reset` s with no punch the next
    // click is the jab again, so every exchange opens with the jab. `forced`
    // (a drag to the left) takes the jab whoever's turn; `jabBusy`: the left
    // fist is still out. `dt`-free: the caller adds to mSince.
    struct JabTurn
    {
        bool mNextLeft = true;
        float mSince = 1.0e9f; // s since the last punch began
    };
    bool takeJabTurn(JabTurn& turn, bool forced, bool jabBusy, float reset = 1.0f);

    // NPC_FISTS (R3 Fists 11-25): what an unarmed NPC may do of the player's
    // fist play - the jab (the alternation above) and K2_FIST_STEP's lunge at
    // a foe out of reach. Both 0 = today (the player's only).
    struct NpcFistSettings
    {
        bool mJab = true;
        bool mStep = true;
    };
    bool fistJabAllowed(bool player, const NpcFistSettings& npc);

    // K2_FIST_STEP's lunge: the gap (u) a punch closes on a foe `chests` u
    // off, lunging to `lungeTo` and at most `maxStep`, for a foe up to 20 u
    // beyond that; 0 = no lunge. FIST_STEP_STEADY (R3 Fists 11-25): none
    // while the puncher is `troubled` (staggering or stunned from a blow) -
    // in FIST-09 at 04:08 the player, just shoved (a flinch), lunged 40 u at
    // a foe 92 u off and fell (cause=catch). `steady` false = as before.
    float fistLungeGap(float chests, float lungeTo, float maxStep, bool troubled, bool steady);
    bool fistStepAllowed(bool player, bool playerStepMode, const NpcFistSettings& npc);

    // The right hand's fist line a punch takes on the wheel (fistLines()).
    std::string_view fistLineName(PunchKind kind);
    const AttackLine* fistLine(PunchKind kind);

    // The left hand's version of a right-hand key or line: mirrored across
    // the body (x and the chest's turn reversed, the pole's x reversed).
    ChamberKey mirroredKey(const ChamberKey& key);
    AttackLine mirroredLine(const AttackLine& line);

    // A punch's timing: wind-up, the strike, the way back (s), and its
    // fatigue as a share of a click's. A haymaker (power 1) winds up 2.5
    // times as long, strikes 25% quicker and costs 3 times the fatigue; low
    // control (0..1: Hand-to-hand, Agility, fatigue) is up to 30% slower.
    struct PunchTiming
    {
        float mWind = 0.1f;
        float mCut = 0.12f;
        float mBack = 0.25f;
        float mFatigue = 1.0f;
        float mHold = 0.0f; // weighted hold at full extension before retraction (s)
    };
    PunchTiming punchTiming(PunchKind kind, float power, float control);
    // Stance-aware timing: when `rapidCombo` is true (spammed LMB combo taps),
    // uses snappy early-cancel boxing/martial cadence targeting vanilla attack
    // rate (~3-4 punches/sec across alternating hands).
    PunchTiming stancePunchTiming(
        PunchKind kind, float power, float control, UnarmedStance stance, bool rapidCombo);

    // K2_FIST_WOUND: a hook or an uppercut thrown from a held fist goes
    // round a curve, and its strike was commanded at 750-900 u/s over
    // 0.10-0.12 s where the hand peaks at 200-460 u/s (the user's 11-17
    // play: the hand covered 40-70% of the strike). Its strike takes at
    // least `seconds` (never quicker than `cut`; 0 = `cut`), and its wind-up
    // to the chamber this share of a quick punch's (0 = the half it has).
    // Straights and body shots keep their times.
    bool woundPunchPaced(PunchKind kind);
    float woundStrikeSeconds(float cut, PunchKind kind, float seconds);
    float woundWindShare(PunchKind kind, float share);

    // A hand's punch: where its fist is `time` s in (the chest-centre frame),
    // whether it strikes, and whether it is over. Through the wind-up and the
    // strike it runs the line's route; then it eases back to the line's guard.
    struct FistPunchPose
    {
        JPH::Vec3 mHand = JPH::Vec3::sZero();
        JPH::Vec3 mPole = -JPH::Vec3::sAxisZ();
        float mTwistDegrees = 0.0f;
        bool mStriking = false;
        bool mDone = false;
    };
    FistPunchPose fistPunchPose(PunchKind kind, FistHand hand, const PunchTiming& timing, float time);
    // The same on any of the right hand's fist lines (FIST-06); `from`: the
    // wind-up starts there (a held fist's place), not at the line's guard.
    // `through` (FIST_THROUGH, R3 Fists 11-25): the strike aims through its
    // end, along the line's last direction, by this share of its chord, and
    // the return starts from there - a hook or uppercut punched through the
    // target, as boxers are taught. FIST-13 (11-17): hooks commanded at
    // 750-900 u/s peaked at 200-460 and covered 40-70% of their strike; the
    // hand lags its command, so it stopped short of the line's end. 0 = the
    // line's own end (today). Straights are thrown with 0 by the caller.
    FistPunchPose fistLinePunchPose(const AttackLine& rightLine, FistHand hand, const PunchTiming& timing, float time,
        const JPH::Vec3* from = nullptr, float through = 0.0f);
    // The offset a strike aims through its end by (the frame of the pose).
    JPH::Vec3 fistThroughOffset(const AttackLine& rightLine, FistHand hand, float through);
    // FIST_THROUGH's share for a punch: `share` for hooks and uppercuts, 0 for
    // straights and body shots.
    float fistThroughShare(PunchKind kind, float share);

    // Dynamic switch-hitter boxing stance controller (orthodox <-> southpaw):
    //   - Coiling a right/left Aim Wheel punch loads that side into the rear power
    //     slot (right coil -> orthodox -1; left coil -> southpaw +1).
    //   - Throwing a right/left punch shifts weight forward onto that side so the
    //     opposite hand lands pre-loaded for the follow-up combination.
    //   - Sustained strafing left/right while idle leads with that shoulder.
    //   - Idle bladed stance yaw fades cleanly to 0 during active punches so the
    //     stance bias never fights or chokes either shoulder's punch twist!
    struct SwitchHitterInput
    {
        float mDt = 0.0f;
        bool mCoilingLeft = false;
        bool mCoilingRight = false;
        bool mPunchingLeft = false; // active Cut or Hold on left hand
        bool mPunchingRight = false; // active Cut or Hold on right hand
        bool mActiveAttack = false; // Wind, Cut, Hold, or ParrySweep on either hand
        float mMoveSide = 0.0f; // -1 = strafing left, +1 = strafing right
        float mBaseYawDegrees = 16.0f; // idle bladed angle magnitude (deg)
    };

    struct SwitchHitterOutput
    {
        float mStanceSign = -1.0f; // -1 = orthodox (left forward), +1 = southpaw (right forward)
        float mIdleStanceWeight = 1.0f; // 1 = idle bladed stance, 0 = square neutral during punches
        float mStanceYawDegrees = -16.0f; // signed yaw (deg, negative = left shoulder forward)
    };

    class SwitchHitterStance
    {
    public:
        SwitchHitterOutput step(const SwitchHitterInput& input) noexcept;
        void reset(float initialSign = -1.0f) noexcept;
        float stanceSign() const noexcept { return mCurrentSign; }
        float targetSign() const noexcept { return mTargetSign; }

    private:
        float mCurrentSign = -1.0f;
        float mTargetSign = -1.0f;
        float mIdleWeight = 1.0f;
        float mStrafeHold = 0.0f;
        int mStrafeDir = 0;
    };
}

#endif
