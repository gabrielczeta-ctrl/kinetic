#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ENDGAMEDEATH_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_ENDGAMEDEATH_HPP

#include <ragdollcore/anatomy.hpp>
#include <ragdollcore/wound.hpp>

#include <cstdint>
#include <optional>
#include <string_view>

namespace RagdollCore
{
    // Phase 4a: "Duels to the Death" endgame state (KneelExposed execution
    // window on near-death heavy stagger or 0-stamina guard shatter) and
    // three wound-specific physical fatal collapse profiles.
    struct KneelTriggerInput
    {
        bool mStandingAndAlive = true;
        bool mAlreadyKneeling = false;
        float mCooldownRemaining = 0.0f;
        float mHealthRatio = 1.0f;
        float mFatigueRatio = 1.0f;
        bool mArmSpent = false;
        bool mBlocked = false;
        bool mGuardBeaten = false;
        float mDamage = 0.0f;
        float mHorizontalDv = 0.0f;
    };

    struct KneelExposedPlan
    {
        float mDurationSeconds = 1.45f;
        float mCooldownSeconds = 8.5f;
        float mExecutionImpulseScale = 1.55f;
        const char* mReason = "low_hp_stagger";
    };

    std::optional<KneelExposedPlan> shouldEnterKneelExposed(const KneelTriggerInput& input) noexcept;

    enum class FatalProfile : std::uint8_t
    {
        ImpalePin, // Lodge/puncture: brief blade-pinned knee buckle before releasing limp
        AgonyClutch, // Neck/gut/torso slash bleed-out: forward curl & knee fold with decaying tone
        BrutalLaunch, // Catastrophic CNS/head trauma, kneeling execution, or massive overkill: instant limp launch
        TonicSpasm, // Shock electrocution or cervical/spine trauma: brief rigid arching tone before relaxing
    };

    std::string_view fatalProfileName(FatalProfile profile) noexcept;

    // Reads OPENMW_RAGDOLL_K2_DEATH_CALM (registered default 1).
    bool deathCalmEnabled();

    enum class DeathPhase : std::uint8_t
    {
        None,
        InstantDrop,
        Sinking,
        Toppling,
    };

    struct FatalCollapseInput
    {
        AnatomicalRegion mRegion = AnatomicalRegion::Chest;
        WoundKind mWoundKind = WoundKind::Slash;
        bool mHasActiveLodge = false;
        bool mWasKneelExposed = false;
        bool mTwoHandedAttacker = false;
        bool mWasShockKill = false;
        float mKillingDamage = 15.0f;
        float mApproachSpeed = 300.0f;
        // Horizontal dot product of blow travel direction with victim facing (+1 = from behind).
        float mBlowWithFacingDot = 0.0f;
    };

    struct FatalCollapsePlan
    {
        FatalProfile mProfile = FatalProfile::AgonyClutch;
        float mPoweredSeconds = 0.92f;
        float mDeathCarryShare = 0.20f;
        float mDeathCarryCap = 18.0f;
        float mUpperPushScale = 0.70f;
        // Positive = forward wound-clutch curl; negative = tonic backward arch.
        float mSpineForwardCurl = 0.0f;
        // Decaying active neuromuscular tone parameters (tapers cleanly to exact 0.0f on settle):
        float mInitialTrunkTone = 0.45f; // initial motor torque scale on trunk/head/arms
        float mInitialLegTone = 0.26f; // initial motor torque scale on legs (lets knees buckle)
        float mPostFallToneSeconds = 1.15f; // decaying residual anatomical tone duration after handoff (0 = instant limp)
        float mPostFallDampingBoost = 1.55f; // angular velocity damping boost while tone decays
        float mSettleSpeedThreshold = 18.0f; // u/s below which settle clock accelerates taper to 0.0f
        // OPENMW_RAGDOLL_K2_DEATH_CALM=1 two-part plan (zero/false when switch is 0):
        bool mCalmDeath = false;
        bool mUsesKneel = false;
        float mSinkSeconds = 0.0f;
        float mKneelDownSeconds = 0.24f;
        float mToppleToneSeconds = 0.0f;
        float mMaxTotalSeconds = 0.0f;
    };

    // Pure rule for OPENMW_RAGDOLL_K2_DEATH_CALM=1: only a serious wound to head,
    // neck, or spine drops a dying actor at once without sinking.
    bool isInstantDropFatalWound(const FatalCollapseInput& input) noexcept;

    FatalCollapsePlan classifyFatalCollapse(const FatalCollapseInput& input, bool calmDeath = false) noexcept;

    struct DeathSinkingEligibility
    {
        bool mOnFeet = true;
        bool mFallingOrLying = false;
        bool mRolling = false;
        bool mAirborne = false;
        bool mSwimming = false;
    };

    bool canStartDeathSinking(const FatalCollapsePlan& plan, const DeathSinkingEligibility& env) noexcept;

    struct CalmDeathPoseSample
    {
        bool mApplyTrack = false;
        const char* mTrackName = nullptr;
        float mClipPhase = 0.0f;
        float mTrackWeight = 0.0f;
        float mLegMask = 0.0f;
        float mToneFade = 0.0f;
    };

    float agonySinkClipPhase(float sinkElapsed, float sinkSeconds) noexcept;

    CalmDeathPoseSample sampleCalmDeathPose(const FatalCollapsePlan& plan, DeathPhase phase,
        float sinkElapsed, float toppleElapsed, float toppleClipStart, bool motorsOff) noexcept;

    struct CorpseToneState
    {
        float mElapsed = 0.0f;
        float mSettledTime = 0.0f;
        bool mMotorsOff = false;
    };

    struct CorpseToneOutput
    {
        float mTrunkTorqueScale = 0.0f; // tapers strictly to 0.0f when settled/expired
        float mLegTorqueScale = 0.0f; // tapers strictly to 0.0f when settled/expired
        float mAngularDampingRate = 0.0f; // extra passive settling drag (1/s), 0.0f when settled
        bool mMotorsOff = true; // true once tone reaches 0.0f so Jolt bodies sleep cleanly
    };

    // Advances decaying neuromuscular collapse tone. Guarantees torque scale and
    // damping rate reach exact 0.0f (and mMotorsOff = true) once either the tone
    // duration elapses or the body stays below mSettleSpeedThreshold for 0.30 s,
    // ensuring corpses never hold permanent springs and always sleep in Jolt.
    CorpseToneOutput stepCorpseTone(
        CorpseToneState& state, const FatalCollapsePlan& plan, float comSpeed, float dt) noexcept;

    // Decays motor tone smoothly to exact 0.0f over plan.mToppleToneSeconds during calm toppling.
    CorpseToneOutput stepCalmToppleTone(
        CorpseToneState& state, const FatalCollapsePlan& plan, float comSpeed, float dt) noexcept;
}

#endif
