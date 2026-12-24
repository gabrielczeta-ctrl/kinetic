#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_AITHREAT_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_AITHREAT_HPP

#include <cstdint>

namespace RagdollCore
{
    // OPENMW_RAGDOLL_K2_THREAT (switch registry, default 1; 0 = as before):
    // high-level skilled melee enemies become dangerous through skill rather
    // than inflated health, weapon damage, or armour.
    bool aiThreatEnabled();

    // Pure rank in [0, 1] from actor level and active weapon skill:
    //   - 0 up to level 5
    //   - 1 from level 30 with skill 80
    //   - smooth between
    //   - at most 0.35 for a low skill at any level
    float threatRank(float level, float weaponSkill) noexcept;

    // Apex mastery step in [0, 1] above level 30 / skill 80 (levels ~30..50):
    // sharpens pauses, guard reading, riposte and chains without extra damage
    // or health.
    float threatApex(float level, float weaponSkill) noexcept;

    // Weak-fighter factor in [0, 1] for level <= 5 or low weapon skill (<= 25
    // full, smoothly fading out by level 10 / skill 40): slower starts, readable
    // wind-ups, single blows, longer pauses.
    float weakFighterFactor(float level, float weaponSkill) noexcept;

    // 1. Reach & timing: do not start an attack while off balance (unless
    // explicitly fighting through a stagger), do not start beyond contact
    // reach (step in first), and lead a moving target by the time to contact.
    bool threatHoldsAttackForBalance(float rank, bool selfOffBalance, bool fightThrough) noexcept;

    struct ThreatReachInput
    {
        float mRank = 0.0f;
        float mDistance = 0.0f; // bounds-to-bounds gap (units)
        float mStrikeReach = 40.0f; // weapon's strike distance (units)
        float mOpponentClosing = 0.0f; // opponent velocity toward striker (u/s, negative = retreating)
        float mOwnClosing = 0.0f; // striker velocity toward opponent (u/s)
        float mTimeToContact = 0.40f; // seconds from click to mid-cut
        bool mDowned = false;
    };

    float predictedContactGap(const ThreatReachInput& in) noexcept;
    bool threatWithinContactReach(const ThreatReachInput& in, float extraMargin = 0.0f) noexcept;

    float threatAimLeadSeconds(float rank, bool inWind, float windProgress, bool inCut, float cutProgress,
        float windDuration, float chamberHold, float cutDuration) noexcept;

    // 2. Nerve: a glancing or light blow does not interrupt an attack already
    // in its cut at high rank, and less often in its wind-up; solid and heavy
    // blows still do.
    struct ThreatInterruptInput
    {
        float mRank = 0.0f;
        int mTierIndex = 0; // 0=Absorb, 1=Flinch, 2=Stagger, 3=Down
        bool mCutting = false;
        float mWindShare = 0.0f; // 0..1 into wind-up
        float mCommittedWindShare = 0.6f;
        float mComDvMs = 0.0f; // whole-body velocity change (m/s)
        float mBalanceSeverity = 0.0f; // COM dv relative to step threshold
        float mLocalSeverity = 0.0f; // struck part dv / mLocalStaggerDv
        float mContinuousSeverity = -1.0f; // >= 0 in continuous mode
        bool mHeadHit = false;
        float mFatigue = 1.0f; // 0..1
    };

    bool threatAllowsInterrupt(const ThreatInterruptInput& in) noexcept;

    // 3. Power: fuller wind-up and harder cut on openings (recovering, off
    // balance, tired, guard broken, downed), quick cuts otherwise; never every
    // blow a full one.
    struct ThreatStrikePlanInput
    {
        float mRank = 0.0f;
        float mApex = 0.0f;
        float mWeakFactor = 0.0f;
        bool mOpponentRecovering = false;
        bool mOpponentOffBalance = false;
        bool mOpponentTired = false;
        bool mOpponentGuardBroken = false;
        bool mOpponentDowned = false;
        bool mRiposte = false;
        int mConsecutiveFull = 0;
    };

    struct ThreatStrikePlan
    {
        bool mFullWindUp = false;
        float mAiStrength = 0.05f;
        float mWindScale = 1.0f;
        float mChamberHoldScale = 1.0f;
        float mCutTimeScale = 1.0f;
        float mMinWindCap = 1.0f;
        float mReleaseHoldScale = 1.0f;
    };

    ThreatStrikePlan planThreatStrike(const ThreatStrikePlanInput& in) noexcept;

    // 4a. Reading (guard): guards the side recent blows came from sooner and
    // more accurately, using weapon skill when parrying without a shield.
    struct ThreatGuardInput
    {
        float mRank = 0.0f;
        float mApex = 0.0f;
        float mBaseChance = 0.0f;
        float mLineHits = 0.0f; // decayed recent body hits on this incoming line
        float mWeaponSkill = 0.0f;
        float mBlockSkill = 0.0f;
        bool mHasShield = false;
    };

    struct ThreatGuardAdjust
    {
        float mChance = 0.0f;
        float mRaiseDelay = 0.12f;
        float mCooldown = 0.38f;
        float mReadErrorScale = 1.0f;
        float mWindNotice = 0.50f;
    };

    ThreatGuardAdjust threatGuardAdjust(const ThreatGuardInput& in) noexcept;

    // 4b. Reading (riposte): high rank answers a won parry reliably.
    float threatRiposteChance(float rank, float baseChance, float apex = 0.0f) noexcept;

    // 4c. Reading (raised guard): never swing into a raised guard twice; go
    // round it with another side, a thrust, or a close-range shove.
    enum class ThreatGuardCounter : std::uint8_t
    {
        Keep,
        OtherSide,
        Thrust,
        Shove,
    };

    struct ThreatGuardCounterInput
    {
        float mRank = 0.0f;
        bool mFoeGuarding = false;
        int mFoeGuardZone = -1; // GuardRead as int; -1 = unknown/none
        bool mLastStrikeGuarded = false;
        float mLastGuardedAngle = -100.0f;
        float mPlannedAngle = 0.0f;
        float mDistance = 60.0f; // chest-to-chest flat distance (units)
        float mFatigue = 1.0f;
        float mSinceShove = 10.0f;
        bool mSpearThrusts = false;
        float mRoll = 0.5f; // deterministic draw in [0, 1)
    };

    struct ThreatGuardCounterResult
    {
        ThreatGuardCounter mAction = ThreatGuardCounter::Keep;
        float mAngle = 0.0f;
    };

    ThreatGuardCounterResult threatCounterRaisedGuard(const ThreatGuardCounterInput& in) noexcept;

    // Outcome of one NPC attack for RAGDOLL_STRIKE_RESULT logging.
    enum class StrikeOutcome : std::uint8_t
    {
        None,
        Touched,
        Guarded,
        Interrupted,
        Short,
        NotMade,
    };

    const char* strikeOutcomeName(StrikeOutcome outcome) noexcept;

    // OPENMW_RAGDOLL_K2_GETUP_REACT (switch registry, default 1; 0 = as before):
    // enemy NPCs attacked in late get-up (feet under them) or within 1.2 s of
    // standing decide once per fall whether to roll away, strike back with one
    // ordinary attack, or take the hit.
    bool getUpReactEnabled();

    // The full tumble out of a get-up (any direction, a somersault back or
    // forward) takes an acrobat: Acrobatics and Agility both this high (user
    // 12-21). An NPC below it makes a low, short side roll; the player none.
    inline constexpr float sFullGetUpRollSkill = 70.0f;
    bool fullGetUpRollUnlocked(float acrobatics, float agility) noexcept;

    enum class GetUpReaction : std::uint8_t
    {
        Nothing,
        Roll,
        StrikeBack,
    };

    struct GetUpReactionInput
    {
        float mThreatRank = 0.0f; // threatRank(level, weaponSkill) in [0, 1]
        float mThreatApex = 0.0f; // threatApex(level, weaponSkill) in [0, 1]
        float mAcrobatics = 30.0f; // 0..100+
        float mAgility = 40.0f; // 0..100+
        float mSpeed = 40.0f; // 0..100+
        float mStrength = 50.0f; // 0..100+
        float mEncumbranceRatio = 0.0f; // encumbrance / capacity, 0..1+
        float mFatigueRatio = 1.0f; // current / modified, 0..1
        bool mHasShield = false;
        bool mCanRoll = false;
        bool mCanStrike = false;
        float mReactDraw = 0.5f; // uniform [0, 1)
        float mChoiceDraw = 0.5f; // uniform [0, 1)
    };

    struct GetUpReactionDecision
    {
        GetUpReaction mAction = GetUpReaction::Nothing;
        float mReactChance = 0.0f;
        float mRollPreference = 0.5f;
    };

    float getUpReactChance(float threatRank, float threatApex) noexcept;
    float getUpRollPreference(const GetUpReactionInput& in) noexcept;
    GetUpReactionDecision decideGetUpReaction(const GetUpReactionInput& in) noexcept;
    const char* getUpReactionName(GetUpReaction action) noexcept;
}

#endif
