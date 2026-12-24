#include <ragdollcore/aithreat.hpp>

#include <ragdollcore/duelread.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = std::numbers::pi_v<float>;
        constexpr float sTau = 2.0f * sPi;
        constexpr float sQuarter = 0.25f * sPi;
        constexpr float sThrustAngle = 1.5f * sPi;

        float smooth01(float x) noexcept
        {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        }

        float unitRank(float rank) noexcept
        {
            return std::isfinite(rank) ? std::clamp(rank, 0.0f, 1.0f) : 0.0f;
        }

        float angularGap(float a, float b) noexcept
        {
            float d = std::fmod(a - b + sPi, sTau);
            if (d < 0.0f)
                d += sTau;
            return std::abs(d - sPi);
        }
    }

    bool aiThreatEnabled()
    {
        static const auto enabled_tuned
            = RagdollCore::tuned<bool>([] { return tuningBool("OPENMW_RAGDOLL_K2_THREAT", true); });
        return enabled_tuned.get();
    }

    float threatRank(float level, float weaponSkill) noexcept
    {
        if (!std::isfinite(level) || !std::isfinite(weaponSkill) || level <= 5.0f)
            return 0.0f;
        const float levelT = smooth01((level - 5.0f) / 25.0f);
        // Low weapon skill (<= 35) stays <= 0.35 at any level; rises smoothly
        // from 0.15 (<= 15) to 1.0 at skill 80+.
        const float skillT = smooth01((weaponSkill - 15.0f) / 65.0f);
        const float skillCap = 0.15f + 0.85f * skillT;
        return std::clamp(levelT * skillCap, 0.0f, 1.0f);
    }

    float threatApex(float level, float weaponSkill) noexcept
    {
        if (!std::isfinite(level) || !std::isfinite(weaponSkill) || level <= 30.0f || weaponSkill <= 60.0f)
            return 0.0f;
        const float levelT = smooth01((level - 30.0f) / 20.0f);
        const float skillT = smooth01((weaponSkill - 60.0f) / 30.0f);
        return std::clamp(levelT * skillT, 0.0f, 1.0f);
    }

    float weakFighterFactor(float level, float weaponSkill) noexcept
    {
        if (!std::isfinite(level) || !std::isfinite(weaponSkill))
            return 0.0f;
        const float levelWeak = smooth01((10.0f - level) / 5.0f);
        const float skillWeak = smooth01((40.0f - weaponSkill) / 15.0f);
        return std::clamp(std::max(levelWeak, skillWeak), 0.0f, 1.0f);
    }

    bool threatHoldsAttackForBalance(float rank, bool selfOffBalance, bool fightThrough) noexcept
    {
        const float r = unitRank(rank);
        return r >= 0.15f && selfOffBalance && !fightThrough;
    }

    float predictedContactGap(const ThreatReachInput& in) noexcept
    {
        const float dist = std::isfinite(in.mDistance) ? in.mDistance : 0.0f;
        const float rawOppClose = std::isfinite(in.mOpponentClosing) ? in.mOpponentClosing : 0.0f;
        const float oppClose = std::clamp(rawOppClose, -220.0f, 100.0f);
        const float ownClose = std::isfinite(in.mOwnClosing) ? std::clamp(in.mOwnClosing, -120.0f, 160.0f) : 0.0f;
        const float ttc = std::isfinite(in.mTimeToContact) ? std::clamp(in.mTimeToContact, 0.0f, 0.65f) : 0.35f;
        // Conservative prediction at ordinary speeds (<= 400 u/s); for a high-rank
        // fighter facing a very fast-closing foe (> 400 u/s), smoothly credit the
        // uncredited closing speed so the swing begins early enough to meet the target.
        const float r = unitRank(in.mRank);
        const float fastRamp = smooth01((rawOppClose - 400.0f) / 60.0f);
        const float fastExcess = (r > 0.0f && rawOppClose > 400.0f)
            ? std::clamp(rawOppClose - 100.0f, 0.0f, 1200.0f) * fastRamp * r
            : 0.0f;
        const float closing = oppClose + ownClose;
        return dist - closing * (ttc * 0.65f) - fastExcess * (ttc * 0.90f);
    }

    bool threatWithinContactReach(const ThreatReachInput& in, float extraMargin) noexcept
    {
        const float r = unitRank(in.mRank);
        if (r <= 0.0f)
            return true;
        const float dist = std::isfinite(in.mDistance) ? in.mDistance : 1.0e6f;
        const float reach = std::isfinite(in.mStrikeReach) ? std::max(10.0f, in.mStrikeReach) : 40.0f;
        const float pad = std::isfinite(extraMargin) ? std::max(0.0f, extraMargin) : 0.0f;
        const float rawOppClose = std::isfinite(in.mOpponentClosing) ? in.mOpponentClosing : 0.0f;
        const float ttc = std::isfinite(in.mTimeToContact) ? std::clamp(in.mTimeToContact, 0.25f, 0.55f) : 0.35f;
        const float fastRamp = smooth01((rawOppClose - 400.0f) / 60.0f);
        const float fastCap = (rawOppClose > 400.0f)
            ? std::clamp(rawOppClose - 100.0f, 0.0f, 1200.0f) * fastRamp * r * ttc
            : 0.0f;
        const float hardCap = reach + 10.0f - 6.0f * r + pad + fastCap;
        if (dist > hardCap)
            return false;
        const float contactReach = reach * (1.0f - 0.25f * r) + pad;
        return predictedContactGap(in) <= contactReach;
    }

    float threatAimLeadSeconds(float rank, bool inWind, float windProgress, bool inCut, float cutProgress,
        float windDuration, float chamberHold, float cutDuration) noexcept
    {
        const float r = unitRank(rank);
        if (r <= 0.0f)
            return 0.0f;
        const float windS = std::isfinite(windDuration) ? std::clamp(windDuration, 0.05f, 1.0f) : 0.25f;
        const float holdS = std::isfinite(chamberHold) ? std::clamp(chamberHold, 0.0f, 0.4f) : 0.10f;
        const float cutS = std::isfinite(cutDuration) ? std::clamp(cutDuration, 0.05f, 0.6f) : 0.12f;
        float remaining = 0.0f;
        if (inCut)
        {
            const float c = std::isfinite(cutProgress) ? std::clamp(cutProgress, 0.0f, 1.0f) : 0.0f;
            remaining = std::max(0.0f, 0.55f - c) * cutS;
        }
        else if (inWind)
        {
            const float w = std::isfinite(windProgress) ? std::clamp(windProgress, 0.0f, 1.0f) : 0.0f;
            remaining = (1.0f - w) * windS + holdS + 0.5f * cutS;
        }
        else
        {
            remaining = std::min(0.45f, windS + holdS + 0.5f * cutS);
        }
        return std::clamp(remaining * r, 0.0f, 0.55f);
    }

    bool threatAllowsInterrupt(const ThreatInterruptInput& in) noexcept
    {
        if (in.mTierIndex < 1)
            return false;
        if (in.mTierIndex >= 3) // Down always interrupts
            return true;
        const float r = unitRank(in.mRank);
        if (r <= 0.0f)
        {
            const bool committed = in.mCutting || in.mWindShare >= in.mCommittedWindShare;
            const int needed = committed ? 2 : 1;
            return in.mTierIndex >= needed;
        }
        const float fat = std::isfinite(in.mFatigue) ? std::clamp(in.mFatigue, 0.0f, 1.0f) : 1.0f;
        const float nerve = r * (0.40f + 0.60f * std::clamp(fat / 0.35f, 0.0f, 1.0f));
        const bool continuous = std::isfinite(in.mContinuousSeverity) && in.mContinuousSeverity >= 0.0f;

        if (in.mCutting)
        {
            // Already in its cut: glancing/light blows never interrupt; a
            // solid stagger (or head stagger) still stops anyone.
            if (in.mTierIndex < 2)
                return false;
            if (in.mHeadHit)
                return true;
            if (continuous)
                return in.mContinuousSeverity >= 0.60f + 0.14f * nerve;
            const float dv = std::isfinite(in.mComDvMs) ? std::max(0.0f, in.mComDvMs) : 0.0f;
            return dv >= 0.55f + 0.25f * nerve;
        }

        // Wind-up: commits earlier with rank, and light/glancing blows in
        // early wind-up no longer stop high-rank fighters.
        const float wind = std::isfinite(in.mWindShare) ? std::clamp(in.mWindShare, 0.0f, 1.0f) : 0.0f;
        const float commitAt = std::clamp(in.mCommittedWindShare, 0.1f, 1.0f) * (1.0f - 0.55f * nerve);
        if (in.mTierIndex >= 2)
            return true; // solid/heavy stagger always stops wind-up
        if (wind >= commitAt)
            return false;
        if (in.mHeadHit && std::isfinite(in.mLocalSeverity) && in.mLocalSeverity >= 0.50f)
            return true;
        if (continuous)
            return in.mContinuousSeverity >= 0.225f + 0.225f * nerve;
        const float dv = std::isfinite(in.mComDvMs) ? std::max(0.0f, in.mComDvMs) : 0.0f;
        const float bal = std::isfinite(in.mBalanceSeverity) ? std::max(0.0f, in.mBalanceSeverity) : 0.0f;
        return dv >= 0.30f * nerve && bal >= 0.90f * nerve;
    }

    ThreatStrikePlan planThreatStrike(const ThreatStrikePlanInput& in) noexcept
    {
        ThreatStrikePlan plan;
        const float r = unitRank(in.mRank);
        if (r <= 0.0f)
        {
            const float w = unitRank(in.mWeakFactor);
            if (w > 0.0f)
            {
                plan.mWindScale = 1.0f + 0.28f * w;
                plan.mChamberHoldScale = 1.0f + 0.35f * w;
                plan.mCutTimeScale = 1.0f + 0.12f * w;
                plan.mReleaseHoldScale = 1.0f + 0.30f * w;
            }
            return plan;
        }
        const float apex = unitRank(in.mApex);
        plan.mReleaseHoldScale = std::clamp(1.0f - 0.15f * r - 0.22f * apex, 0.55f, 1.0f);
        const bool opening = !in.mRiposte
            && (in.mOpponentRecovering || in.mOpponentOffBalance || in.mOpponentTired || in.mOpponentGuardBroken
                || in.mOpponentDowned);
        if (opening && in.mConsecutiveFull < 1)
        {
            plan.mFullWindUp = true;
            plan.mAiStrength = 0.05f + 0.75f * r;
            plan.mWindScale = 1.0f + 0.25f * r;
            plan.mChamberHoldScale = std::max(0.25f, 1.0f - 0.20f * r - 0.30f * apex);
            plan.mCutTimeScale = 1.0f - 0.20f * r;
            plan.mMinWindCap = 1.0f;
        }
        else
        {
            plan.mFullWindUp = false;
            plan.mAiStrength = 0.05f + 0.15f * r;
            plan.mWindScale = 1.0f - 0.25f * r;
            plan.mChamberHoldScale = std::max(0.15f, 1.0f - 0.70f * r - 0.15f * apex);
            plan.mCutTimeScale = 1.0f;
            plan.mMinWindCap = 1.0f - 0.35f * r;
        }
        return plan;
    }

    ThreatGuardAdjust threatGuardAdjust(const ThreatGuardInput& in) noexcept
    {
        ThreatGuardAdjust out;
        out.mChance = std::isfinite(in.mBaseChance) ? std::clamp(in.mBaseChance, 0.0f, 1.0f) : 0.0f;
        const float r = unitRank(in.mRank);
        if (r <= 0.0f)
            return out;
        const float lineHits = std::isfinite(in.mLineHits) ? std::max(0.0f, in.mLineHits) : 0.0f;
        const float familiar = std::clamp(lineHits / 1.5f, 0.0f, 1.0f);
        const float wSkill = std::isfinite(in.mWeaponSkill) ? std::clamp(in.mWeaponSkill, 0.0f, 100.0f) : 0.0f;
        const float bSkill = std::isfinite(in.mBlockSkill) ? std::clamp(in.mBlockSkill, 0.0f, 100.0f) : 0.0f;
        const float effectiveSkill = in.mHasShield ? bSkill : std::max(bSkill, 0.5f * (bSkill + wSkill));
        const float skillFloor = std::clamp(effectiveSkill / 100.0f, 0.0f, 0.85f);
        const float base = out.mChance + std::max(0.0f, skillFloor - out.mChance) * r;
        const float apex = unitRank(in.mApex);
        out.mChance = std::clamp(base + 0.28f * r * lineHits + 0.04f * apex, 0.0f, 0.92f + 0.04f * apex);
        out.mRaiseDelay = std::max(0.015f, 0.12f - 0.06f * r - 0.04f * r * familiar - 0.015f * apex);
        out.mCooldown = std::max(0.09f, 0.38f - 0.22f * r - 0.05f * apex);
        out.mReadErrorScale
            = std::clamp((1.0f - 0.65f * r * (0.6f + 0.4f * familiar)) * (1.0f - 0.35f * apex), 0.12f, 1.0f);
        out.mWindNotice = std::clamp(0.50f - 0.12f * r - 0.16f * r * familiar - 0.06f * apex, 0.14f, 0.50f);
        return out;
    }

    float threatRiposteChance(float rank, float baseChance, float apex) noexcept
    {
        const float base = std::isfinite(baseChance) ? std::clamp(baseChance, 0.0f, 1.0f) : 0.0f;
        const float r = unitRank(rank);
        if (r <= 0.0f)
            return base;
        const float top = 0.95f + 0.04f * unitRank(apex);
        return std::clamp(base + (top - base) * r, 0.0f, top);
    }

    ThreatGuardCounterResult threatCounterRaisedGuard(const ThreatGuardCounterInput& in) noexcept
    {
        ThreatGuardCounterResult out;
        out.mAngle = in.mPlannedAngle;
        const float r = unitRank(in.mRank);
        if (r <= 0.0f || !in.mFoeGuarding)
            return out;

        const float cover = in.mFoeGuardZone >= 0 ? lineCover(in.mFoeGuardZone, in.mPlannedAngle) : 0.0f;
        const bool sameAsGuarded
            = in.mLastStrikeGuarded && in.mLastGuardedAngle > -50.0f && angularGap(in.mPlannedAngle, in.mLastGuardedAngle) < 0.85f;
        const bool hittingGuard = cover > 0.0f || sameAsGuarded;
        const float roll = std::isfinite(in.mRoll) ? std::clamp(in.mRoll, 0.0f, 1.0f) : 0.5f;

        // First swing into a raised guard: go round with probability r;
        // after already being guarded once: never repeat into the guard at high rank.
        if (!in.mLastStrikeGuarded)
        {
            if (!hittingGuard || roll >= r)
                return out;
        }
        else if (r < 0.35f && roll >= r)
        {
            return out;
        }

        const float dist = std::isfinite(in.mDistance) ? in.mDistance : 100.0f;
        const float fat = std::isfinite(in.mFatigue) ? std::clamp(in.mFatigue, 0.0f, 1.0f) : 0.0f;
        const float sinceShove = std::isfinite(in.mSinceShove) ? in.mSinceShove : 0.0f;
        const bool canShove = dist <= 82.0f && fat >= 0.20f && sinceShove >= 1.5f;

        if (in.mLastStrikeGuarded && canShove && (in.mFoeGuardZone == static_cast<int>(GuardRead::Middle) || roll < 0.35f * r))
        {
            out.mAction = ThreatGuardCounter::Shove;
            return out;
        }

        const bool middleBlocked = in.mFoeGuardZone == static_cast<int>(GuardRead::Middle);
        const bool lastWasThrust = in.mLastStrikeGuarded && in.mLastGuardedAngle > -50.0f
            && angularGap(sThrustAngle, in.mLastGuardedAngle) < 0.35f;
        if (!in.mSpearThrusts && !middleBlocked && !lastWasThrust
            && (roll < 0.65f || (in.mLastStrikeGuarded && in.mFoeGuardZone == static_cast<int>(GuardRead::High))))
        {
            out.mAction = ThreatGuardCounter::Thrust;
            out.mAngle = sThrustAngle;
            return out;
        }

        if (in.mSpearThrusts)
            return out;

        // Pick an uncovered 8-way line farthest from the last guarded line (and from the planned blocked line).
        constexpr std::array<float, 8> all{ 0.0f, sQuarter, 2.0f * sQuarter, 3.0f * sQuarter, 4.0f * sQuarter,
            5.0f * sQuarter, 6.0f * sQuarter, 7.0f * sQuarter };
        const float avoidRef = (in.mLastStrikeGuarded && in.mLastGuardedAngle > -50.0f)
            ? in.mLastGuardedAngle
            : in.mPlannedAngle;
        float bestAngle = in.mPlannedAngle;
        float bestScore = -1.0e9f;
        for (float candidate : all)
        {
            const float candCover = in.mFoeGuardZone >= 0 ? lineCover(in.mFoeGuardZone, candidate) : 0.0f;
            float score = 2.0f * (1.0f - candCover) + 0.6f * (angularGap(candidate, avoidRef) / sPi);
            if (in.mLastStrikeGuarded && in.mLastGuardedAngle > -50.0f
                && angularGap(candidate, in.mLastGuardedAngle) < 0.4f)
                score -= 2.0f;
            if (score > bestScore + 1e-4f)
            {
                bestScore = score;
                bestAngle = candidate;
            }
        }
        out.mAction = (std::abs(bestAngle - sThrustAngle) < 1e-3f)
            ? ThreatGuardCounter::Thrust
            : ThreatGuardCounter::OtherSide;
        out.mAngle = bestAngle;
        return out;
    }

    const char* strikeOutcomeName(StrikeOutcome outcome) noexcept
    {
        switch (outcome)
        {
            case StrikeOutcome::Touched:
                return "touched";
            case StrikeOutcome::Guarded:
                return "guarded";
            case StrikeOutcome::Interrupted:
                return "interrupted";
            case StrikeOutcome::Short:
                return "short";
            case StrikeOutcome::NotMade:
                return "not_made";
            case StrikeOutcome::None:
                break;
        }
        return "not_made";
    }

    bool getUpReactEnabled()
    {
        static const auto enabled_tuned
            = RagdollCore::tuned<bool>([] { return tuningBool("OPENMW_RAGDOLL_K2_GETUP_REACT", true); });
        return enabled_tuned.get();
    }

    bool fullGetUpRollUnlocked(float acrobatics, float agility) noexcept
    {
        return acrobatics >= sFullGetUpRollSkill && agility >= sFullGetUpRollSkill;
    }

    float getUpReactChance(float rank, float apex) noexcept
    {
        const float r = unitRank(rank);
        const float a = unitRank(apex);
        return std::clamp(0.15f + 0.59f * std::sqrt(r) + 0.11f * a, 0.0f, 0.90f);
    }

    float getUpRollPreference(const GetUpReactionInput& in) noexcept
    {
        const float acro01 = std::isfinite(in.mAcrobatics) ? std::clamp(in.mAcrobatics / 100.0f, 0.0f, 1.0f) : 0.3f;
        const float agil01 = std::isfinite(in.mAgility) ? std::clamp(in.mAgility / 100.0f, 0.0f, 1.0f) : 0.4f;
        const float spd01 = std::isfinite(in.mSpeed) ? std::clamp(in.mSpeed / 100.0f, 0.0f, 1.0f) : 0.4f;
        const float str01 = std::isfinite(in.mStrength) ? std::clamp(in.mStrength / 100.0f, 0.0f, 1.0f) : 0.5f;
        const float enc01
            = std::isfinite(in.mEncumbranceRatio) ? std::clamp(in.mEncumbranceRatio, 0.0f, 1.0f) : 0.0f;
        const float fat01 = std::isfinite(in.mFatigueRatio) ? std::clamp(in.mFatigueRatio, 0.0f, 1.0f) : 1.0f;
        const float tired01 = 1.0f - fat01;
        const float nimble = 0.55f * acro01 + 0.30f * agil01 + 0.15f * spd01;
        const float pref = 0.55f + 0.85f * (nimble - 0.40f) - 0.55f * enc01 - 0.55f * tired01
            - 0.12f * (str01 - 0.50f) - (in.mHasShield ? 0.15f : 0.0f);
        return std::clamp(pref, 0.08f, 0.92f);
    }

    GetUpReactionDecision decideGetUpReaction(const GetUpReactionInput& in) noexcept
    {
        GetUpReactionDecision out;
        out.mReactChance = getUpReactChance(in.mThreatRank, in.mThreatApex);
        out.mRollPreference = getUpRollPreference(in);
        if (!in.mCanRoll && !in.mCanStrike)
            return out;
        const float reactDraw = std::isfinite(in.mReactDraw) ? std::clamp(in.mReactDraw, 0.0f, 1.0f) : 1.0f;
        if (reactDraw >= out.mReactChance)
            return out;
        if (in.mCanRoll && in.mCanStrike)
        {
            const float choiceDraw = std::isfinite(in.mChoiceDraw) ? std::clamp(in.mChoiceDraw, 0.0f, 1.0f) : 0.5f;
            out.mAction = choiceDraw < out.mRollPreference ? GetUpReaction::Roll : GetUpReaction::StrikeBack;
        }
        else
        {
            out.mAction = in.mCanRoll ? GetUpReaction::Roll : GetUpReaction::StrikeBack;
        }
        return out;
    }

    const char* getUpReactionName(GetUpReaction action) noexcept
    {
        switch (action)
        {
            case GetUpReaction::Roll:
                return "roll";
            case GetUpReaction::StrikeBack:
                return "strike";
            case GetUpReaction::Nothing:
                break;
        }
        return "nothing";
    }
}
