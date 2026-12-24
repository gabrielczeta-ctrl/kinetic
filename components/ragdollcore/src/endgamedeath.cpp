#include <ragdollcore/endgamedeath.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    std::optional<KneelExposedPlan> shouldEnterKneelExposed(const KneelTriggerInput& input) noexcept
    {
        if (!input.mStandingAndAlive || input.mAlreadyKneeling || input.mCooldownRemaining > 0.0f)
            return std::nullopt;

        const bool lowHpStagger = !input.mBlocked && input.mHealthRatio > 0.0f && input.mHealthRatio <= 0.16f
            && (input.mDamage >= 8.0f || input.mHorizontalDv >= 32.0f);
        const bool exhaustedGuardShatter = input.mGuardBeaten
            && (input.mFatigueRatio <= 0.10f || (input.mArmSpent && input.mFatigueRatio <= 0.22f));

        if (!lowHpStagger && !exhaustedGuardShatter)
            return std::nullopt;

        KneelExposedPlan plan;
        plan.mDurationSeconds = 1.45f;
        plan.mCooldownSeconds = 8.5f;
        plan.mExecutionImpulseScale = 1.55f;
        plan.mReason = lowHpStagger ? "low_hp_stagger" : "guard_shatter";
        return plan;
    }

    std::string_view fatalProfileName(FatalProfile profile) noexcept
    {
        switch (profile)
        {
            case FatalProfile::ImpalePin:
                return "impale_pin";
            case FatalProfile::AgonyClutch:
                return "agony_clutch";
            case FatalProfile::BrutalLaunch:
                return "brutal_launch";
            case FatalProfile::TonicSpasm:
                return "tonic_spasm";
        }
        return "agony_clutch";
    }

    namespace
    {
        constexpr float sAgonySinkClipEnd = 0.42f;
        constexpr float sPlainDeathCarryShare = 0.15f;
        constexpr float sPlainDeathCarryCap = 15.0f;
        constexpr float sCalmSinkSeconds = 0.95f;
        constexpr float sCalmKneelDownSeconds = 0.42f;
        constexpr float sCalmToppleToneSeconds = 0.70f;
        constexpr float sCalmMaxTotalSeconds = 2.20f;
    }

    bool deathCalmEnabled()
    {
        return tuningBool("OPENMW_RAGDOLL_K2_DEATH_CALM", true);
    }

    bool isInstantDropFatalWound(const FatalCollapseInput& input) noexcept
    {
        const float dmg = std::isfinite(input.mKillingDamage) ? std::max(0.0f, input.mKillingDamage) : 0.0f;
        const float spd = std::isfinite(input.mApproachSpeed) ? std::max(0.0f, input.mApproachSpeed) : 0.0f;
        const float dot = std::isfinite(input.mBlowWithFacingDot) ? input.mBlowWithFacingDot : -1.0f;

        const bool headOrNeck
            = input.mRegion == AnatomicalRegion::Head || input.mRegion == AnatomicalRegion::Neck;
        if (headOrNeck && (dmg >= 20.0f || (spd >= 620.0f && dmg >= 8.0f)))
            return true;

        const bool spine = input.mRegion == AnatomicalRegion::Chest
            || input.mRegion == AnatomicalRegion::Abdomen
            || input.mRegion == AnatomicalRegion::Pelvis;
        if (spine && dot > 0.35f && dmg >= 30.0f)
            return true;

        return false;
    }

    FatalCollapsePlan classifyFatalCollapse(const FatalCollapseInput& input, bool calmDeath) noexcept
    {
        const float dmg = std::isfinite(input.mKillingDamage) ? std::max(0.0f, input.mKillingDamage) : 0.0f;
        const float spd = std::isfinite(input.mApproachSpeed) ? std::max(0.0f, input.mApproachSpeed) : 0.0f;

        if (calmDeath)
        {
            FatalCollapsePlan plan;
            plan.mCalmDeath = true;
            plan.mDeathCarryShare = sPlainDeathCarryShare;
            plan.mDeathCarryCap = sPlainDeathCarryCap;
            plan.mUpperPushScale = 0.0f;

            if (isInstantDropFatalWound(input))
            {
                plan.mProfile = FatalProfile::BrutalLaunch;
                plan.mPoweredSeconds = 0.07f;
                plan.mSpineForwardCurl = 0.0f;
                plan.mInitialTrunkTone = 0.06f;
                plan.mInitialLegTone = 0.05f;
                plan.mPostFallToneSeconds = 0.0f;
                plan.mPostFallDampingBoost = 1.0f;
                plan.mUsesKneel = false;
                plan.mSinkSeconds = 0.0f;
                plan.mKneelDownSeconds = 0.0f;
                plan.mToppleToneSeconds = 0.0f;
                plan.mMaxTotalSeconds = 0.07f;
                return plan;
            }

            if (input.mWasShockKill)
            {
                plan.mProfile = FatalProfile::TonicSpasm;
                plan.mUsesKneel = false;
                plan.mSinkSeconds = sCalmSinkSeconds;
                plan.mKneelDownSeconds = 0.0f;
                plan.mToppleToneSeconds = sCalmToppleToneSeconds;
                plan.mMaxTotalSeconds = sCalmMaxTotalSeconds;
                plan.mPoweredSeconds = sCalmSinkSeconds + sCalmToppleToneSeconds;
                plan.mSpineForwardCurl = -0.32f;
                plan.mInitialTrunkTone = 0.62f;
                plan.mInitialLegTone = 0.42f;
                plan.mPostFallToneSeconds = sCalmToppleToneSeconds;
                plan.mPostFallDampingBoost = 1.75f;
                return plan;
            }

            const bool puncture = input.mHasActiveLodge || input.mWoundKind == WoundKind::Puncture;
            plan.mProfile = puncture ? FatalProfile::ImpalePin : FatalProfile::AgonyClutch;
            plan.mUsesKneel = true;
            plan.mSinkSeconds = sCalmSinkSeconds;
            plan.mKneelDownSeconds = sCalmKneelDownSeconds;
            plan.mToppleToneSeconds = sCalmToppleToneSeconds;
            plan.mMaxTotalSeconds = sCalmMaxTotalSeconds;
            plan.mPoweredSeconds = sCalmSinkSeconds + sCalmToppleToneSeconds;
            plan.mSpineForwardCurl = puncture ? 0.36f : 0.52f;
            plan.mInitialTrunkTone = 0.45f;
            plan.mInitialLegTone = 0.26f;
            plan.mPostFallToneSeconds = sCalmToppleToneSeconds;
            plan.mPostFallDampingBoost = puncture ? 1.45f : 1.55f;
            return plan;
        }

        const bool headDestroy = input.mRegion == AnatomicalRegion::Head && (dmg >= 20.0f || spd >= 620.0f);
        const bool heavyTwoHandFinish = input.mTwoHandedAttacker && dmg >= 24.0f
            && !input.mHasActiveLodge && input.mWoundKind != WoundKind::Puncture;
        const bool brutal = input.mWasKneelExposed || dmg >= 32.0f || headDestroy || heavyTwoHandFinish;

        if (brutal)
        {
            FatalCollapsePlan plan;
            plan.mProfile = FatalProfile::BrutalLaunch;
            plan.mPoweredSeconds = 0.07f;
            plan.mDeathCarryShare = 0.55f;
            plan.mDeathCarryCap = 68.0f;
            plan.mUpperPushScale = 1.55f;
            plan.mSpineForwardCurl = 0.0f;
            plan.mInitialTrunkTone = 0.06f;
            plan.mInitialLegTone = 0.05f;
            plan.mPostFallToneSeconds = 0.0f;
            plan.mPostFallDampingBoost = 1.0f;
            return plan;
        }

        if (input.mWasShockKill
            || (input.mRegion == AnatomicalRegion::Neck && input.mWoundKind == WoundKind::Bruise && spd >= 420.0f))
        {
            FatalCollapsePlan plan;
            plan.mProfile = FatalProfile::TonicSpasm;
            plan.mPoweredSeconds = 0.78f;
            plan.mDeathCarryShare = 0.22f;
            plan.mDeathCarryCap = 22.0f;
            plan.mUpperPushScale = 0.45f;
            plan.mSpineForwardCurl = -0.32f; // rigid backward arch before relaxing
            plan.mInitialTrunkTone = 0.62f;
            plan.mInitialLegTone = 0.42f;
            plan.mPostFallToneSeconds = 1.25f;
            plan.mPostFallDampingBoost = 1.75f;
            return plan;
        }

        if (input.mHasActiveLodge || input.mWoundKind == WoundKind::Puncture)
        {
            FatalCollapsePlan plan;
            plan.mProfile = FatalProfile::ImpalePin;
            plan.mPoweredSeconds = 0.36f;
            plan.mDeathCarryShare = 0.15f;
            plan.mDeathCarryCap = 14.0f;
            plan.mUpperPushScale = 0.30f;
            plan.mSpineForwardCurl = 0.36f;
            plan.mInitialTrunkTone = 0.32f;
            plan.mInitialLegTone = 0.20f;
            plan.mPostFallToneSeconds = 0.90f;
            plan.mPostFallDampingBoost = 1.45f;
            return plan;
        }

        FatalCollapsePlan plan;
        plan.mProfile = FatalProfile::AgonyClutch;
        plan.mPoweredSeconds = 0.92f;
        plan.mDeathCarryShare = 0.20f;
        plan.mDeathCarryCap = 18.0f;
        plan.mUpperPushScale = 0.60f;
        plan.mSpineForwardCurl = 0.52f;
        plan.mInitialTrunkTone = 0.45f;
        plan.mInitialLegTone = 0.26f;
        plan.mPostFallToneSeconds = 1.15f;
        plan.mPostFallDampingBoost = 1.55f;
        return plan;
    }

    bool canStartDeathSinking(const FatalCollapsePlan& plan, const DeathSinkingEligibility& env) noexcept
    {
        return plan.mCalmDeath && plan.mSinkSeconds > 0.0f && plan.mProfile != FatalProfile::BrutalLaunch
            && env.mOnFeet && !env.mFallingOrLying && !env.mRolling && !env.mAirborne && !env.mSwimming;
    }

    float agonySinkClipPhase(float sinkElapsed, float sinkSeconds) noexcept
    {
        const float safeElapsed = std::isfinite(sinkElapsed) ? std::max(0.0f, sinkElapsed) : 0.0f;
        const float safeDur = (std::isfinite(sinkSeconds) && sinkSeconds > 0.10f) ? sinkSeconds : 0.10f;
        return std::clamp(safeElapsed / safeDur, 0.0f, 1.0f) * sAgonySinkClipEnd;
    }

    CalmDeathPoseSample sampleCalmDeathPose(const FatalCollapsePlan& plan, DeathPhase phase,
        float sinkElapsed, float toppleElapsed, float toppleClipStart, bool motorsOff) noexcept
    {
        CalmDeathPoseSample out;
        if (!plan.mCalmDeath || phase == DeathPhase::None)
            return out;

        if (phase == DeathPhase::InstantDrop || plan.mProfile == FatalProfile::BrutalLaunch)
        {
            out.mTrackName = "headshotdrop";
            if (motorsOff)
                return out;
            const float safeTopple = std::isfinite(toppleElapsed) ? std::max(0.0f, toppleElapsed) : 0.0f;
            out.mToneFade = std::clamp(1.0f - safeTopple / std::max(0.07f, plan.mPoweredSeconds), 0.0f, 1.0f);
            out.mClipPhase = std::clamp(safeTopple / 0.25f, 0.0f, 1.0f);
            out.mTrackWeight = 0.78f * out.mToneFade;
            out.mLegMask = 0.70f;
            out.mApplyTrack = out.mTrackWeight > 0.02f;
            return out;
        }

        if (phase == DeathPhase::Sinking)
        {
            out.mToneFade = 1.0f;
            if (plan.mProfile == FatalProfile::TonicSpasm)
                return out;
            out.mApplyTrack = true;
            out.mTrackName = "agonycollapse";
            out.mClipPhase = agonySinkClipPhase(sinkElapsed, plan.mSinkSeconds);
            out.mTrackWeight = 0.80f;
            out.mLegMask = 0.0f;
            return out;
        }

        // DeathPhase::Toppling
        if (motorsOff || !(plan.mToppleToneSeconds > 0.05f))
            return out;
        const float safeTopple = std::isfinite(toppleElapsed) ? std::max(0.0f, toppleElapsed) : 0.0f;
        const float u = std::clamp(safeTopple / plan.mToppleToneSeconds, 0.0f, 1.0f);
        out.mToneFade = std::clamp(1.0f - u, 0.0f, 1.0f);
        if (plan.mProfile == FatalProfile::TonicSpasm || out.mToneFade <= 0.02f)
            return out;
        const float startS = std::isfinite(toppleClipStart) ? std::clamp(toppleClipStart, 0.0f, 0.95f) : 0.0f;
        out.mApplyTrack = true;
        out.mTrackName = "agonycollapse";
        out.mClipPhase = startS + (1.0f - startS) * u;
        out.mTrackWeight = 0.80f * out.mToneFade;
        out.mLegMask = 0.70f;
        return out;
    }

    CorpseToneOutput stepCorpseTone(
        CorpseToneState& state, const FatalCollapsePlan& plan, float comSpeed, float dt) noexcept
    {
        CorpseToneOutput out;
        const float safeDt = (std::isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
        const float totalDuration = std::max(0.0f, plan.mPoweredSeconds + plan.mPostFallToneSeconds);
        if (state.mMotorsOff || plan.mProfile == FatalProfile::BrutalLaunch || totalDuration <= 0.05f)
        {
            state.mMotorsOff = true;
            return out;
        }

        state.mElapsed += safeDt;
        const float speed = std::isfinite(comSpeed) ? std::max(0.0f, comSpeed) : 0.0f;
        if (speed <= plan.mSettleSpeedThreshold)
            state.mSettledTime += safeDt;
        else
            state.mSettledTime = std::max(0.0f, state.mSettledTime - safeDt * 2.0f);

        constexpr float settleCutoff = 0.30f;
        if (state.mElapsed >= totalDuration || state.mSettledTime >= settleCutoff)
        {
            state.mMotorsOff = true;
            return out;
        }

        const float timeRemain = std::clamp(1.0f - state.mElapsed / totalDuration, 0.0f, 1.0f);
        const float settleRemain = std::clamp(1.0f - state.mSettledTime / settleCutoff, 0.0f, 1.0f);
        // Quadratic decay guarantees smooth vanishing derivative as tone approaches 0.0f.
        const float env = timeRemain * timeRemain * settleRemain;
        if (env <= 0.015f)
        {
            state.mMotorsOff = true;
            return out;
        }

        out.mTrunkTorqueScale = plan.mInitialTrunkTone * env;
        out.mLegTorqueScale = plan.mInitialLegTone * env;
        out.mAngularDampingRate = std::max(0.0f, plan.mPostFallDampingBoost - 1.0f) * 3.5f * env;
        out.mMotorsOff = false;
        return out;
    }

    CorpseToneOutput stepCalmToppleTone(
        CorpseToneState& state, const FatalCollapsePlan& plan, float comSpeed, float dt) noexcept
    {
        CorpseToneOutput out;
        const float safeDt = (std::isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
        const float totalDuration = std::max(0.0f, plan.mToppleToneSeconds);
        if (state.mMotorsOff || plan.mProfile == FatalProfile::BrutalLaunch || totalDuration <= 0.05f)
        {
            state.mMotorsOff = true;
            return out;
        }

        state.mElapsed += safeDt;
        const float speed = std::isfinite(comSpeed) ? std::max(0.0f, comSpeed) : 0.0f;
        if (speed <= plan.mSettleSpeedThreshold)
            state.mSettledTime += safeDt;
        else
            state.mSettledTime = std::max(0.0f, state.mSettledTime - safeDt * 2.0f);

        constexpr float settleCutoff = 0.30f;
        if (state.mElapsed >= totalDuration || state.mSettledTime >= settleCutoff)
        {
            state.mMotorsOff = true;
            return out;
        }

        const float timeRemain = std::clamp(1.0f - state.mElapsed / totalDuration, 0.0f, 1.0f);
        const float settleRemain = std::clamp(1.0f - state.mSettledTime / settleCutoff, 0.0f, 1.0f);
        const float env = timeRemain * timeRemain * settleRemain;
        if (env <= 0.015f)
        {
            state.mMotorsOff = true;
            return out;
        }

        out.mTrunkTorqueScale = plan.mInitialTrunkTone * env;
        out.mLegTorqueScale = plan.mInitialLegTone * env;
        out.mAngularDampingRate = std::max(0.0f, plan.mPostFallDampingBoost - 1.0f) * 3.5f * env;
        out.mMotorsOff = false;
        return out;
    }
}
