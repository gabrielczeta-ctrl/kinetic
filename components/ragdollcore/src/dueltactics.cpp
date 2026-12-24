#include <ragdollcore/dueltactics.hpp>

#include <ragdollcore/aithreat.hpp>
#include <ragdollcore/staggerplan.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>

namespace RagdollCore
{
    namespace
    {
        float random01(std::uint32_t& seed) noexcept
        {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) * (1.0f / 16777216.0f);
        }

        float mix(float a, float b, float t) noexcept
        {
            return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
        }

        void enter(DuelTacticsState& state, DuelPhase phase) noexcept
        {
            state.mPhase = phase;
            state.mTimeInPhase = 0.0f;
            state.mStruck = false;
            state.mOpeningSeen = 0.0f;
            state.mPressCount = 0;
            state.mBackCutting = false;
            state.mBackCutRead = state.mBackCutOut = false;
            if (phase == DuelPhase::Measure)
                state.mPatience = -1.0f;
        }

        // Toward a distance: forward when too far, back when too close,
        // easing in over 25 units, at most `speed`.
        float hover(float distance, float wanted, float speed) noexcept
        {
            return std::clamp((distance - wanted) / 25.0f, -1.0f, 1.0f) * speed;
        }

        // Waiting at measure: close in when too far, but give way only when
        // pressed well inside the distance, and slowly. Backing off as fast as
        // an opponent stepped in kept every step-in from ever reaching strike
        // range (duel test 2026-09-29: step-ins gave up at 60 units).
        float measureMove(float distance, float hold) noexcept
        {
            if (distance > hold + 6.0f)
                return std::min(0.7f, (distance - hold) / 25.0f);
            if (distance < hold - 12.0f)
                return std::max(-0.35f, (distance - (hold - 12.0f)) / 25.0f);
            return 0.0f;
        }
    }

    std::string_view duelPhaseName(DuelPhase phase) noexcept
    {
        switch (phase)
        {
            case DuelPhase::Approach: return "approach";
            case DuelPhase::Measure: return "measure";
            case DuelPhase::StepIn: return "step-in";
            case DuelPhase::StepOut: return "step-out";
            case DuelPhase::Recover: return "recover";
            case DuelPhase::Chase: return "chase";
        }
        return "approach";
    }

    // Reads the opponent's swing once (dodge or not, by skill) and, dodging
    // while inside its reach, backs off and side-steps. True when it dodges.
    static bool readSwing(DuelTacticsState& state, const DuelSelfView& self, const DuelOpponentView& opponent,
        const DuelTacticsSettings& settings, DuelTacticsOutput& out, float dt)
    {
        if (settings.mDodgeRead > 0.0f)
        {
            // The wind-up is read, after the reaction delay, by footwork.
            const bool threat = opponent.mWindingUp || opponent.mSwinging;
            if (!threat)
            {
                state.mThreatTime = 0.0f;
                state.mSwingSeen = state.mGivingGround = state.mBurstSent = false;
                return false;
            }
            state.mThreatTime += dt;
            const float delay = mix(settings.mReactionSlow, settings.mReactionFast, self.mFootwork);
            if (!state.mSwingSeen && state.mThreatTime >= delay)
            {
                state.mSwingSeen = true;
                float chance = std::min(
                    0.9f, mix(settings.mDodgeUnskilled, settings.mDodgeSkilled, self.mFootwork) + self.mDodgeBonus);
                // Skilled threat-ranked weapon fighters parry & pressure rather than
                // leaping 100 u backward out of pocket on every incoming swing.
                if (self.mThreatRank > 0.0f)
                    chance *= (1.0f - 0.55f * std::clamp(self.mThreatRank, 0.0f, 1.0f));
                state.mGivingGround = random01(state.mSeed) < chance;
                // Away from the blade; a coin flip only for a centred one.
                state.mDodgeSideSign = std::abs(opponent.mBladeSide) > 5.0f ? (opponent.mBladeSide > 0.0f ? -1.0f : 1.0f)
                    : random01(state.mSeed) < 0.5f ? -1.0f : 1.0f;
            }
            if (state.mGivingGround && opponent.mDistance < opponent.mReach + settings.mDodgeRead)
            {
                const float r = std::clamp(self.mThreatRank, 0.0f, 1.0f);
                out.mForward = -0.8f * (1.0f - 0.65f * r);
                out.mStrafe = settings.mDodgeSide * state.mDodgeSideSign;
                out.mReason = "dodge";
                if (!state.mBurstSent)
                {
                    state.mBurstSent = true;
                    out.mDodgeBurst = true;
                    out.mDodgeSideways = state.mDodgeSideSign;
                    out.mDodgeBack = 0.5f * (1.0f - 0.70f * r);
                }
                return true;
            }
            return false;
        }
        if (opponent.mSwinging && !state.mSwingSeen)
        {
            state.mSwingSeen = true;
            state.mGivingGround
                = random01(state.mSeed)
                < std::min(0.9f, mix(settings.mDodgeUnskilled, settings.mDodgeSkilled, self.mSkill) + self.mDodgeBonus);
            state.mDodgeSideSign = random01(state.mSeed) < 0.5f ? -1.0f : 1.0f;
        }
        else if (!opponent.mSwinging)
            state.mSwingSeen = state.mGivingGround = false;
        if (opponent.mSwinging && state.mGivingGround && opponent.mDistance < opponent.mReach + 20.0f)
        {
            out.mForward = -0.8f;
            out.mStrafe = settings.mDodgeSide * state.mDodgeSideSign;
            out.mReason = settings.mDodgeSide > 0.0f ? "side-step" : "give ground";
            return true;
        }
        return false;
    }

    // AI-02 item 2 (OPENMW_RAGDOLL_AI_THREAT): tracks the opponent's charge -
    // its start (noticed after the reaction delay), its end (closing under
    // 40 u/s for 0.3 s, 1.2 s, or its strike arriving) - and reads it once:
    // threat T, then one seeded draw of the response.
    static void readCharge(DuelTacticsState& state, const DuelSelfView& self, const DuelOpponentView& opponent,
        const DuelTacticsSettings& settings, float hold, float dt, DuelTacticsOutput& out)
    {
        const bool charging = opponent.mClosing > settings.mChargeSpeed && opponent.mDistance <= hold + 150.0f;
        if (state.mCharge == 1)
        {
            state.mChargeTime += dt;
            state.mChargeQuiet = opponent.mClosing < 40.0f ? state.mChargeQuiet + dt : 0.0f;
            // Its strike arriving ends the read: the swing read (dodge) takes it.
            const bool strikes = opponent.mSwinging && opponent.mDistance < opponent.mReach + 20.0f;
            if (state.mChargeQuiet >= 0.3f || state.mChargeTime >= 1.2f || strikes)
            {
                state.mCharge = 2;
                state.mChargeResponse = 0;
            }
        }
        if (state.mCharge == 2 && !charging)
            state.mCharge = 0;
        if (state.mCharge != 0)
            return;
        const bool reads = !self.mAttacking
            && (state.mPhase == DuelPhase::Approach || state.mPhase == DuelPhase::Measure
                || (state.mPhase == DuelPhase::StepIn && !state.mStruck));
        state.mChargeSeen = charging && reads ? state.mChargeSeen + dt : 0.0f;
        if (state.mChargeSeen < mix(0.45f, 0.12f, self.mAttackSkill))
            return;
        state.mCharge = 1;
        state.mChargeSeen = state.mChargeTime = state.mChargeQuiet = 0.0f;
        const float threat = std::clamp(opponent.mClosing / 250.0f, 0.0f, 1.0f)
                * (opponent.mWindingUp || opponent.mSwinging ? 1.0f : 0.6f)
            + std::clamp((opponent.mReach - self.mReach) / 60.0f, 0.0f, 0.3f) + 0.4f * (1.0f - self.mHealth)
            + 0.2f * (1.0f - self.mFatigue);
        out.mThreat = threat;
        if (threat < settings.mThreatMin)
        {
            state.mChargeResponse = 0;
            out.mThreatRead = "none";
            return;
        }
        const float cutOff = std::max(0.0f, self.mNerve - 0.4f) * self.mAttackSkill
            * (self.mReach >= opponent.mReach - 10.0f ? 1.0f : 0.3f);
        const float sideStep = self.mFootwork * (1.0f - 0.3f * threat);
        const float backpedal = 0.2f + 0.8f * (1.0f - self.mNerve);
        const float roll = random01(state.mSeed) * (cutOff + sideStep + backpedal);
        state.mChargeResponse = static_cast<std::uint8_t>(roll < cutOff ? 1 : roll < cutOff + sideStep ? 2 : 3);
        // Toward the charger's off-hand (this fighter's right for a
        // right-handed foe), the other side 30%.
        state.mChargeSide = random01(state.mSeed) < 0.3f ? -1.0f : 1.0f;
        // K2_AI_BACK_CUT: a backpedal that strikes as it goes (drawn only
        // while on, so the old draws stay as they were).
        state.mBackCut = false;
        const auto& press = settings.mPress;
        if (state.mChargeResponse == 3 && self.mWeakFactor < 0.5f && (press.mBackCut0 > 0.0f || press.mBackCut100 > 0.0f))
            state.mBackCut = random01(state.mSeed) < mix(press.mBackCut0, press.mBackCut100, self.mAttackSkill);
        out.mThreatRead = state.mChargeResponse == 1 ? "cut-off"
            : state.mChargeResponse == 2             ? "side-step"
                                                     : "backpedal";
    }

    static bool threatInReachFor(const DuelSelfView& self, const DuelOpponentView& opponent, float strike,
        float extraMargin = 0.0f) noexcept
    {
        if (self.mThreatRank <= 0.0f)
            return true;
        ThreatReachInput in;
        in.mRank = self.mThreatRank;
        in.mDistance = opponent.mDistance;
        in.mStrikeReach = strike;
        in.mOpponentClosing = opponent.mClosing;
        in.mOwnClosing = self.mOwnClosing;
        in.mTimeToContact = self.mStrikeLead;
        in.mDowned = opponent.mDown;
        return threatWithinContactReach(in, extraMargin);
    }

    // The read charge's response, while it lasts and before its own attack
    // has started. True when it moves the fighter; a cut off strikes when the
    // charger will be in reach by the time its blow lands.
    static bool chargeResponse(const DuelTacticsState& state, const DuelSelfView& self,
        const DuelOpponentView& opponent, float strike, bool allowAttack, DuelTacticsOutput& out)
    {
        if (state.mCharge != 1 || self.mAttacking)
            return false;
        switch (state.mChargeResponse)
        {
            case 1:
                out.mForward = 0.0f;
                out.mStrafe = 0.0f;
                out.mRun = false;
                out.mAttack = allowAttack
                    && (self.mThreatRank > 0.0f
                            ? threatInReachFor(self, opponent, strike, 4.0f)
                            : opponent.mDistance <= strike + std::max(0.0f, opponent.mClosing) * self.mStrikeLead);
                out.mReason = "cut off";
                return true;
            case 2:
                if (state.mChargeTime >= 0.6f)
                    return false;
                out.mForward = -0.3f;
                out.mStrafe = state.mChargeSide;
                out.mRun = false;
                out.mReason = "side-step charge";
                return true;
            case 3:
            {
                // Walking back (never running backwards), guard up; a fighter
                // with nerve still cuts it off once it is in reach. A back cut
                // (K2_AI_BACK_CUT) strikes whatever its nerve, leading the
                // charger by its strike's time, and keeps walking back.
                out.mForward = -1.0f;
                out.mStrafe = 0.0f;
                out.mRun = false;
                const float lead = state.mBackCut ? std::max(0.0f, opponent.mClosing) * self.mStrikeLead : 0.0f;
                const bool inRange = self.mThreatRank > 0.0f
                    ? threatInReachFor(self, opponent, strike, 4.0f)
                    : opponent.mDistance <= strike + 5.0f + lead;
                out.mAttack = allowAttack && (self.mNerve > 0.6f || state.mBackCut) && inRange;
                // The guard only while not cutting off (raised into its own
                // attack it ended the cut: review 10-08).
                out.mGuard = !out.mAttack;
                out.mReason = !out.mAttack ? "backpedal" : state.mBackCut ? "back cut" : "cut off";
                out.mAttackNow = out.mAttack && state.mBackCut;
                return true;
            }
            default:
                return false;
        }
    }

    DuelTacticsOutput stepDuelTactics(DuelTacticsState& state, const DuelSelfView& self,
        const DuelOpponentView& opponent, float duration, const DuelTacticsSettings& settings)
    {
        DuelTacticsOutput out;
        const float dt = std::max(0.0f, duration);
        state.mTimeInPhase += dt;
        state.mRecoverCooldown = std::max(0.0f, state.mRecoverCooldown - dt);
        state.mBurstCooldown = std::max(0.0f, state.mBurstCooldown - dt);
        state.mInterceptCooldown = std::max(0.0f, state.mInterceptCooldown - dt);
        const bool burstResting = state.mBurstCooldown > 0.0f || self.mBurstCooldown > 0.0f || self.mBurstBlows >= 3;
        // Held just outside the longer of the two reaches; unarmed brawlers
        // tighten the hold margin so punches start in real boxing range
        // instead of swinging at air from 75+ u away.
        const float effectiveMargin = self.mReach <= 30.0f ? std::min(settings.mMargin, 12.0f) : settings.mMargin;
        const float hold = std::max(self.mReach, opponent.mReach) + effectiveMargin;
        // A prone/fallen target lies ~75 u lower than a standing torso, which
        // shrinks horizontal reach; close tighter before swinging down.
        const float strike = opponent.mDown
            ? std::max(std::min(self.mReach, 35.0f), self.mReach * 0.78f)
            : self.mReach;
        if (state.mPatience < 0.0f)
        {
            state.mPatience = mix(settings.mPatienceCalm, settings.mPatienceFierce, self.mAggression)
                * (0.6f + 0.8f * random01(state.mSeed))
                * (self.mAggression < settings.mFrenzy ? std::max(0.1f, settings.mPatienceScale) : 1.0f);
            // AI-02 item 3 (AI_STAMINA): a tiring fighter waits longer; an
            // exhausted opponent halves it.
            if (settings.mStamina)
            {
                state.mPatience *= 1.0f + settings.mStaminaPace * (1.0f - std::clamp(self.mFatigue, 0.0f, 1.0f));
                if (opponent.mFatigue < settings.mStaminaExploit)
                    state.mPatience *= 0.5f;
                out.mPaceRead = true;
            }
        }

        // Tired, or the opponent is down: keep the distance and strike nothing.
        // A knocked-down opponent is given the time to rise.
        // How fast the gap opens (smoothed over ~0.1 s). Only the opponent's
        // backing away counts: while this fighter steps out or recovers the
        // gap opens by its own doing.
        if (state.mLastDistance >= 0.0f && dt > 0.0f)
        {
            const float rate = (opponent.mDistance - state.mLastDistance) / dt;
            state.mOpening += (rate - state.mOpening) * std::min(1.0f, dt / 0.1f);
        }
        state.mLastDistance = opponent.mDistance;
        const bool ownRetreat = state.mPhase == DuelPhase::StepOut || state.mPhase == DuelPhase::Recover;
        state.mRetreatSeen = !ownRetreat && state.mOpening > settings.mRetreatSpeed ? state.mRetreatSeen + dt : 0.0f;
        // AI-02 item 3 (AI_STAMINA): the strong-willed tire later, the
        // enduring rest sooner.
        const bool stamina = settings.mStamina;
        const bool recoverOnTired = settings.mTiredBelow > 0.0f;
        const float tiredBelow = stamina ? settings.mTiredBelow - 0.1f * self.mWillpower : settings.mTiredBelow;
        const float restedAbove
            = stamina ? settings.mRestedAbove + 0.1f * (1.0f - self.mEndurance) : settings.mRestedAbove;
        const bool tiredRaw = recoverOnTired
            && (self.mFatigue < tiredBelow
                || (state.mPhase == DuelPhase::Recover && self.mFatigue < restedAbove));
        const bool tired = tiredRaw && state.mRecoverCooldown <= 0.0f;
        const bool spareDowned = opponent.mDown && self.mAggression < settings.mStrikeDownedAggression;
        const bool allowAttack = !burstResting;
        if ((tired || spareDowned) && state.mPhase != DuelPhase::Recover && !self.mAttacking
            && state.mPhase != DuelPhase::StepOut)
            enter(state, DuelPhase::Recover);
        // An exhausted opponent is pressed like a downed one (AI-02 item 3).
        const bool pressExhausted = stamina && opponent.mFatigue < 0.1f
            && self.mAggression >= settings.mStrikeDownedAggression;
        // Pressing a downed foe: close in and strike from wherever we are.
        if (((opponent.mDown && !spareDowned) || pressExhausted) && !tired && !burstResting
            && !self.mAttacking && (state.mPhase == DuelPhase::Measure || state.mPhase == DuelPhase::Recover))
            enter(state, DuelPhase::StepIn);

        // A retreating opponent is chased, from anywhere but a strike in
        // progress, a step-out or recovery (only gated on fatigue 0.35 when
        // legacy tired-recover is active).
        if (state.mRetreatSeen >= settings.mRetreatTime && state.mPhase != DuelPhase::Chase
            && state.mPhase != DuelPhase::Recover && !self.mAttacking && settings.mRetreatSpeed > 0.0f
            && !(recoverOnTired && stamina && self.mFatigue < 0.35f))
        {
            enter(state, DuelPhase::Chase);
            state.mStill = 0.0f;
        }

        // AI-02 item 2 (AI_THREAT): the opponent's charge, read once.
        if (settings.mThreat)
            readCharge(state, self, opponent, settings, hold, dt, out);
        bool chargeMove = false; // the charge response moves it this step

        // AI-02 item 5 (AI_RIPOSTE): a parry just won, in reach, is answered
        // at once (decided once per parry, by attack skill).
        bool riposteNow = false;
        if (settings.mRiposteWindow > 0.0f)
        {
            // A new parry - not another clash of the same exchange (each
            // bounce restarts the timer: re-rolled, a yes could flip to a no).
            if (self.mSinceParryWon < state.mLastSinceParryWon && state.mLastSinceParryWon > 0.25f)
                state.mRiposteRead = state.mRiposting = false;
            state.mLastSinceParryWon = self.mSinceParryWon;
            const bool riposteInReach
                = self.mThreatRank > 0.0f ? threatInReachFor(self, opponent, strike, 8.0f) : opponent.mDistance <= strike + 20.0f;
            const bool canRiposte = self.mSinceParryWon < settings.mRiposteWindow && !tired && allowAttack
                && !self.mAttacking && self.mSinceDown >= settings.mGetUpRest && riposteInReach
                && (state.mPhase == DuelPhase::Measure || state.mPhase == DuelPhase::StepOut
                    || (state.mPhase == DuelPhase::StepIn && !state.mStruck));
            if (!canRiposte)
                state.mRiposting = false;
            else if (!state.mRiposteRead)
            {
                state.mRiposteRead = true;
                const float baseChance = mix(settings.mRiposteChance0, settings.mRiposteChance100, self.mAttackSkill);
                const float chance = threatRiposteChance(self.mThreatRank, baseChance, self.mThreatApex);
                state.mRiposting = random01(state.mSeed) < chance;
                out.mRiposteRead = state.mRiposting ? "yes" : "no";
                out.mRiposteChance = chance;
            }
            if (state.mRiposting)
            {
                if (state.mPhase != DuelPhase::StepIn)
                    enter(state, DuelPhase::StepIn);
                riposteNow = true;
                out.mRiposte = true;
            }
        }

        // K2_AI_STAGGER_CUT: staggered with the foe in reach, it swings back
        // through the stagger (decided once per stagger, by attack skill).
        bool staggerCutNow = false;
        {
            const auto& press = settings.mPress;
            if (self.mWeakFactor < 0.5f && (press.mStaggerCut0 > 0.0f || press.mStaggerCut100 > 0.0f))
            {
                if (!self.mStaggered)
                {
                    state.mStaggerRead = state.mStaggerCutting = false;
                    state.mStaggerSeen = 0.0f;
                }
                else
                {
                    state.mStaggerSeen += dt;
                    if (!state.mStaggerRead)
                    {
                        state.mStaggerRead = true;
                        state.mStaggerCutting = random01(state.mSeed)
                            < mix(press.mStaggerCut0, press.mStaggerCut100, self.mAttackSkill);
                        out.mStaggerRead = state.mStaggerCutting ? "yes" : "no";
                    }
                    // Its attack started: this stagger's cut is spent.
                    if (self.mAttacking && state.mStaggerSeen >= press.mStaggerDelay)
                        state.mStaggerCutting = false;
                    const bool staggerInReach = self.mThreatRank > 0.0f
                        ? threatInReachFor(self, opponent, strike, 6.0f)
                        : opponent.mDistance <= strike + 20.0f;
                    if (state.mStaggerCutting && !self.mAttacking && !tired && allowAttack
                        && state.mPhase != DuelPhase::Recover && self.mSinceDown >= settings.mGetUpRest
                        && state.mStaggerSeen >= press.mStaggerDelay && staggerInReach)
                    {
                        if (state.mPhase != DuelPhase::StepIn)
                            enter(state, DuelPhase::StepIn);
                        staggerCutNow = true;
                    }
                }
            }
        }

        // High-rank fighter intercepting a very fast-approaching foe (> 400 u/s):
        // plant feet and start the cut early based on closing speed instead of
        // waiting for Measure/patience or stepping straight into a high-speed ram.
        // Limited to at most once every 2.0 s per fighter so ordinary fights are untouched.
        bool fastInterceptNow = false;
        if (self.mThreatRank >= 0.4f && opponent.mClosing > 400.0f && state.mInterceptCooldown <= 0.0f
            && !self.mAttacking && !tired && allowAttack && !self.mGuardBroken
            && state.mPhase != DuelPhase::Recover && self.mSinceDown >= settings.mGetUpRest
            && threatInReachFor(self, opponent, strike, 14.0f))
        {
            if (state.mPhase != DuelPhase::StepIn)
                enter(state, DuelPhase::StepIn);
            fastInterceptNow = true;
        }

        switch (state.mPhase)
        {
            case DuelPhase::Chase:
            {
                const bool chaseInReach = self.mThreatRank > 0.0f
                    ? threatInReachFor(self, opponent, strike, 4.0f)
                    : opponent.mDistance <= strike + settings.mLunge;
                out.mForward = 1.0f;
                out.mRun = !chaseInReach;
                out.mAttack = chaseInReach && allowAttack;
                out.mReason = out.mAttack ? "lunge" : "chase";
                if (self.mAttacking)
                    state.mStruck = true;
                // In reach without an attack starting: the chase is over. (The
                // gap stops opening whenever the chaser gains, so the rate
                // alone cannot tell a stopped opponent from a caught one.)
                state.mStill = chaseInReach && !self.mAttacking ? state.mStill + dt : 0.0f;
                if (state.mStruck && !self.mAttacking)
                {
                    enter(state, DuelPhase::StepOut);
                    out = {};
                    out.mForward = -1.0f;
                    out.mReason = "lunged";
                }
                else if (state.mStill >= settings.mChaseSettle || state.mTimeInPhase > settings.mChaseTimeout)
                {
                    enter(state, DuelPhase::Measure);
                    out.mAttack = false;
                    out.mRun = false;
                    out.mReason = "chase over";
                }
                break;
            }
            case DuelPhase::Approach:
                if (settings.mThreat && chargeResponse(state, self, opponent, strike, allowAttack, out))
                {
                    chargeMove = true;
                    if (out.mAttack)
                    {
                        enter(state, DuelPhase::StepIn);
                        state.mBackCutting = out.mReason == "back cut";
                    }
                    break;
                }
                if (opponent.mDistance <= hold + 30.0f)
                {
                    enter(state, DuelPhase::Measure);
                    out.mForward = measureMove(opponent.mDistance, hold);
                    out.mReason = "in measure";
                    break;
                }
                out.mForward = 1.0f;
                out.mRun = opponent.mDistance > hold + settings.mRunBeyond;
                out.mReason = "approach";
                break;
            case DuelPhase::Measure:
            {
                // A read charge is answered (AI-02 item 2; replaces the
                // composed back-off below while on).
                if (settings.mThreat)
                {
                    if (chargeResponse(state, self, opponent, strike, allowAttack, out))
                    {
                        chargeMove = true;
                        if (out.mAttack)
                        {
                            enter(state, DuelPhase::StepIn);
                            state.mBackCutting = out.mReason == "back cut";
                        }
                        break;
                    }
                }
                // An opponent closing in while winding up is backed away from
                // (read once per wind-up, by skill).
                else if (settings.mBackOffSkilled > 0.0f || settings.mBackOffUnskilled > 0.0f)
                {
                    if (opponent.mWindingUp && !state.mWindUpSeen)
                    {
                        state.mWindUpSeen = true;
                        state.mBackingOff = random01(state.mSeed)
                            < mix(settings.mBackOffUnskilled, settings.mBackOffSkilled, self.mSkill);
                    }
                    else if (!opponent.mWindingUp)
                        state.mWindUpSeen = state.mBackingOff = false;
                    if (state.mBackingOff && state.mOpening < -30.0f && opponent.mDistance < opponent.mReach + 60.0f)
                    {
                        out.mForward = -0.7f;
                        out.mReason = "back off";
                        break;
                    }
                }
                if (opponent.mDistance > hold + 60.0f)
                {
                    enter(state, DuelPhase::Approach);
                    out.mForward = 1.0f;
                    out.mReason = "lost measure";
                    break;
                }
                out.mForward = measureMove(opponent.mDistance, hold);
                out.mReason = "waiting";
                // Its blade is coming and we are inside its reach: give ground,
                // if this swing was read in time (once per swing, by skill).
                // Every fighter always backing away made every blow whiff.
                // When backed against a cliff/platform edge (mCornered), stand ground
                // and fight back instead of stalling forever on refused dodges.
                if (!self.mCornered && readSwing(state, self, opponent, settings, out, duration))
                    break;
                const bool recovering = !opponent.mSwinging && opponent.mSinceSwing < settings.mOpeningWindow;
                // An exhausted opponent is an opening too (AI-02 item 3).
                const bool opening = recovering || opponent.mSinceBounce < 0.5f || opponent.mOffBalance
                    || opponent.mCannotBlock || (stamina && opponent.mFatigue < settings.mStaminaExploit);
                state.mOpeningSeen = opening ? state.mOpeningSeen + dt : 0.0f;
                // Its own guard broken: give ground, no attack (M6).
                if (self.mGuardBroken && !self.mAttacking)
                {
                    enter(state, DuelPhase::StepOut);
                    out.mReason = "guard broken";
                    break;
                }
                state.mPatience -= dt;
                if (allowAttack && state.mOpeningSeen >= mix(settings.mReactionSlow, settings.mReactionFast, self.mSkill))
                {
                    enter(state, DuelPhase::StepIn);
                    out.mReason = "opening";
                }
                // Below mNoPatienceBelowFatigue (0.45 in legacy AI_STAMINA; 0 in live play)
                // no patience strikes: openings, cut offs and ripostes only (AI-02 item 3).
                else if (allowAttack && state.mPatience <= 0.0f
                    && !(stamina && self.mFatigue < settings.mNoPatienceBelowFatigue))
                {
                    enter(state, DuelPhase::StepIn);
                    out.mReason = "patience";
                }
                break;
            }
            case DuelPhase::StepIn:
                // A charge read before its own attack has started is answered
                // (AI-02 item 2), a cut off striking from here.
                if (settings.mThreat && !state.mStruck && chargeResponse(state, self, opponent, strike, allowAttack, out))
                {
                    chargeMove = true;
                    break;
                }
                // A swing coming before this fighter's own attack has started
                // is dodged rather than walked into (high-rank fighters or fighters
                // backed against a drop hold their step-in and parry or trade).
                if (!state.mStruck && !self.mAttacking && self.mThreatRank < 0.4f && !self.mCornered
                    && readSwing(state, self, opponent, settings, out, duration))
                    break;
                // Pressing in through the swing so the blade reaches.
                out.mForward = opponent.mDistance > strike - 5.0f ? 1.0f : 0.4f;
                out.mAttack = opponent.mDistance <= strike + 5.0f;
                // AI-02 item 1a (AI_AIM): the attack starts where the closing
                // foe will be in reach when it lands, and its own attack no
                // longer walks into the foe: it holds the strike distance.
                if (settings.mAim)
                {
                    out.mAttack = !state.mStruck
                        && opponent.mDistance
                            <= strike + 5.0f + std::max(0.0f, opponent.mClosing) * settings.mAimLead;
                    state.mAimQuiet = self.mAttacking ? 0.0f : state.mAimQuiet + dt;
                    if (self.mAttacking || state.mStruck)
                    {
                        const float near = opponent.mDown ? std::min(strike - settings.mAimDepth, 18.0f)
                                                          : (strike - settings.mAimDepth);
                        const float held = opponent.mDistance > near
                            ? 0.6f
                            : (!opponent.mDown && opponent.mDistance < near - 15.0f ? -0.4f : 0.0f);
                        out.mForward = mix(out.mForward, held, settings.mAimHoldShare);
                    }
                }
                if (self.mThreatRank > 0.0f)
                {
                    out.mAttack = !state.mStruck && threatInReachFor(self, opponent, strike, 0.0f);
                    if (!out.mAttack && !self.mAttacking && !state.mStruck)
                    {
                        out.mForward = 1.0f;
                        if (opponent.mDistance > strike * 0.85f
                            && (opponent.mClosing < -20.0f || opponent.mDistance > strike + 10.0f))
                            out.mRun = true;
                    }
                    else if ((self.mAttacking || state.mStruck)
                        && (opponent.mDistance > strike * 0.45f
                            || (opponent.mClosing < -25.0f && opponent.mDistance > 8.0f)))
                        out.mForward = std::max(out.mForward, 1.0f);
                }
                out.mReason = out.mAttack ? "strike" : "closing";
                // K2_AI_BACK_CUT: a cut at a charger keeps walking back.
                if (state.mBackCutting)
                {
                    out.mForward = -0.6f;
                    out.mRun = false;
                    out.mReason = out.mAttack || self.mAttacking ? "back cut" : out.mReason;
                }
                if (self.mAttacking)
                    state.mStruck = true;
                if ((state.mStruck && !self.mAttacking && (!settings.mAim || state.mAimQuiet >= settings.mAimGrace))
                    || (!self.mAttacking && !state.mStruck && state.mTimeInPhase > settings.mStrikeTimeout))
                {
                    // K2_AI_PRESS: its attack over, the foe still in reach,
                    // it attacks again instead of stepping out. Live fighters
                    // keep pressing down to 12% fatigue; truly winded (< 12%)
                    // enemies drop combos and throw telegraphed single swings.
                    const auto& press = settings.mPress;
                    const float pressMinFatigue = recoverOnTired ? 0.4f : 0.12f;
                    const bool pressNear = self.mThreatRank > 0.0f
                        ? opponent.mDistance <= strike + 45.0f
                        : opponent.mDistance <= strike + 30.0f;
                    // Cap quick-run chains at 3 blows at every level (counting both
                    // tactics presses and wheel combos), then enforce a >= 0.8 s gap.
                    const float weak = std::clamp(self.mWeakFactor, 0.0f, 1.0f);
                    const float apex = std::clamp(self.mThreatApex, 0.0f, 1.0f);
                    const int pressAttacks = self.mThreatRank > 0.0f
                        ? std::min(3, 2 + (self.mThreatRank >= 0.6f || apex >= 0.5f ? 1 : 0))
                        : std::min(3, press.mAttacks);
                    const float pressChance = mix(press.mChance0, press.mChance100, self.mAttackSkill);
                    const float effectivePressChance = weak >= 0.5f ? 0.0f
                        : self.mThreatRank > 0.0f
                            ? std::clamp((0.25f + 0.42f * self.mThreatRank + 0.25f * apex) * (1.0f - weak), 0.0f, 0.92f)
                            : std::clamp(pressChance * (1.0f - weak), 0.0f, 0.95f);
                    const int blowsSoFar = std::max(state.mPressCount + 1, self.mBurstBlows);
                    if (state.mStruck && allowAttack && blowsSoFar < pressAttacks && self.mFatigue >= pressMinFatigue
                        && !tired && !self.mGuardBroken && pressNear && effectivePressChance > 0.0f
                        && random01(state.mSeed) < effectivePressChance)
                    {
                        ++state.mPressCount;
                        state.mStruck = false;
                        state.mTimeInPhase = 0.0f;
                        state.mAimQuiet = 0.0f;
                        const bool canStrikeNow = self.mThreatRank <= 0.0f || threatInReachFor(self, opponent, strike, 4.0f);
                        out.mAttack = canStrikeNow;
                        out.mAttackNow = canStrikeNow;
                        if (!canStrikeNow)
                            out.mForward = 1.0f;
                        out.mReason = canStrikeNow ? "press" : "press close";
                        break;
                    }
                    if (state.mStruck && blowsSoFar >= 3)
                        state.mBurstCooldown = std::max(state.mBurstCooldown, 0.8f);
                    out.mReason = state.mStruck ? "struck" : "gave up";
                    enter(state, DuelPhase::StepOut);
                    out.mAttack = false;
                    out.mForward = -1.0f;
                }
                break;
            case DuelPhase::StepOut:
            {
                out.mForward = -1.0f;
                out.mReason = "step out";
                // K2_AI_BACK_CUT: the foe running after it is struck as it
                // comes into reach, still walking back (read once a step-out).
                const auto& press = settings.mPress;
                if (allowAttack && self.mWeakFactor < 0.5f && (press.mBackCut0 > 0.0f || press.mBackCut100 > 0.0f)
                    && !self.mAttacking && !tired && opponent.mClosing > settings.mChargeSpeed)
                {
                    if (!state.mBackCutRead)
                    {
                        state.mBackCutRead = true;
                        state.mBackCutOut
                            = random01(state.mSeed) < mix(press.mBackCut0, press.mBackCut100, self.mAttackSkill);
                    }
                    const bool backCutInReach = self.mThreatRank > 0.0f
                        ? threatInReachFor(self, opponent, strike, 4.0f)
                        : opponent.mDistance <= strike + 5.0f + opponent.mClosing * self.mStrikeLead;
                    if (state.mBackCutOut && backCutInReach)
                    {
                        enter(state, DuelPhase::StepIn);
                        state.mBackCutting = true;
                        out.mForward = -0.6f;
                        out.mAttack = true;
                        out.mAttackNow = true;
                        out.mReason = "back cut";
                        break;
                    }
                }
                const float weak = std::clamp(self.mWeakFactor, 0.0f, 1.0f);
                const float apex = std::clamp(self.mThreatApex, 0.0f, 1.0f);
                const float stepOut = (press.mStepOut > 0.0f ? press.mStepOut : settings.mStepOut)
                    * (1.0f - 0.25f * self.mThreatRank) * (1.0f - 0.45f * apex) * (1.0f + 1.15f * weak);
                // K2_THREAT: a foe who backs away makes the room by itself;
                // stepping out from it too left seconds without an attack.
                const float minStepOut = 0.32f - 0.20f * apex;
                const bool foeLeaves = self.mThreatRank >= 0.3f && state.mTimeInPhase >= minStepOut
                    && (opponent.mClosing < -30.0f || opponent.mDistance >= hold);
                if (foeLeaves || (state.mTimeInPhase >= stepOut && (opponent.mDistance >= hold - 10.0f || self.mCornered))
                    || state.mTimeInPhase >= 2.0f * stepOut)
                    enter(state, DuelPhase::Measure);
                break;
            }
            case DuelPhase::Recover:
            {
                // AI_STAMINA (AI-02 item 3) holds farther while recovering, but
                // never freezes a fighter permanently when stamina stays pinned near 0.
                out.mForward = hover(opponent.mDistance, hold + (stamina ? 80.0f : 50.0f), 0.7f);
                out.mReason = opponent.mDown ? "opponent down" : "catching breath";
                const bool recoverTimedOut = settings.mMaxRecoverTime > 0.0f && !spareDowned
                    && (state.mTimeInPhase >= settings.mMaxRecoverTime
                        || (state.mTimeInPhase >= 0.55f && opponent.mDistance <= strike + 25.0f));
                if (recoverTimedOut)
                {
                    state.mRecoverCooldown = settings.mRecoverCooldownTime;
                    enter(state, opponent.mDistance <= strike + 25.0f ? DuelPhase::StepIn : DuelPhase::Measure);
                }
                else if (!tired && !spareDowned)
                    enter(state, DuelPhase::Measure);
                break;
            }
        }
        // The riposte strikes now, stepping in (AI-02 item 5).
        if (riposteNow)
        {
            out.mAttack = true;
            out.mAttackNow = self.mThreatRank > 0.0f;
            out.mForward = self.mThreatRank > 0.0f ? 0.85f : 0.5f;
            out.mStrafe = 0.0f;
            out.mRun = false;
            out.mGuard = false;
            out.mReason = "riposte";
            chargeMove = false;
        }
        // The stagger cut swings now, where it stands.
        if (staggerCutNow)
        {
            out.mAttack = true;
            out.mAttackNow = true;
            out.mFightThrough = true;
            out.mForward = 0.0f;
            out.mStrafe = 0.0f;
            out.mRun = false;
            out.mGuard = false;
            out.mReason = "stagger cut";
            chargeMove = false;
        }
        // High-rank intercept against a very fast-approaching foe (> 400 u/s).
        if (fastInterceptNow && !riposteNow && !staggerCutNow)
        {
            state.mInterceptCooldown = 2.0f;
            out.mAttack = true;
            out.mAttackNow = true;
            out.mForward = 0.0f;
            out.mStrafe = 0.0f;
            out.mRun = false;
            out.mGuard = false;
            out.mReason = "intercept";
            chargeMove = false;
        }
        // Footwork: circle while measuring, leave sideways, never stay pressed
        // chest to chest.
        if (settings.mCircle > 0.0f)
        {
            if (state.mCircleLeft < 0.0f)
            {
                state.mCircleLeft = mix(settings.mCircleMin, settings.mCircleMax, random01(state.mSeed));
                state.mCircleSide = random01(state.mSeed) < 0.5f ? -1.0f : 1.0f;
            }
            state.mCircleLeft -= dt;
            if (state.mCircleLeft <= 0.0f)
            {
                state.mCircleSide = -state.mCircleSide;
                state.mCircleLeft = mix(settings.mCircleMin, settings.mCircleMax, random01(state.mSeed));
            }
            if (state.mPhase == DuelPhase::Measure && out.mReason != "side-step" && out.mReason != "dodge" && !chargeMove)
                out.mStrafe = settings.mCircle * state.mCircleSide;
            else if (state.mPhase == DuelPhase::StepOut)
                out.mStrafe = 0.8f * state.mCircleSide;
            if (opponent.mDistance < settings.mLockGap && !self.mAttacking && state.mPhase != DuelPhase::StepIn
                && state.mPhase != DuelPhase::Chase)
            {
                out.mForward = self.mCornered ? 0.0f : -1.0f;
                out.mStrafe = state.mCircleSide;
                out.mReason = "unlock";
            }
        }
        // K2_AI_ARRIVE: stop at the mark, strike from the weapon's distance.
        if (settings.mArriveDecel > 0.0f)
        {
            // `strike hold` 0: its own attack presses in as before (holding it
            // back cost hits - NPCHIT-01 0-13 a run against 8-13); only the run
            // in is braked.
            const bool holdStrike = settings.mStrikeHold > 0.0f;
            const float sweet = std::max(10.0f, strike * (holdStrike ? settings.mStrikeHold : 0.5f));
            const float holdSweet = std::clamp((opponent.mDistance - sweet) / 25.0f, -1.0f, 0.6f);
            if (holdStrike && self.mAttacking)
            {
                out.mForward = holdSweet;
                out.mRun = false;
            }
            else if (holdStrike && out.mAttack)
            {
                out.mForward = std::min(out.mForward, holdSweet);
                out.mRun = false;
            }
            const bool pressing = state.mPhase == DuelPhase::StepIn || state.mPhase == DuelPhase::Chase;
            const float mark = pressing ? sweet : hold;
            const float remaining = opponent.mDistance - mark;
            const float rawClosing = self.mThreatRank > 0.0f
                ? (self.mOwnClosing + std::min(0.0f, opponent.mClosing))
                : self.mOwnClosing;
            const float speed = std::max(0.0f, rawClosing);
            if (out.mForward > 0.0f && speed > 0.0f && (holdStrike || !self.mAttacking))
            {
                const float stopping = speed * speed / (2.0f * settings.mArriveDecel);
                if (stopping >= remaining)
                {
                    out.mRun = false;
                    out.mForward = remaining <= 0.0f ? 0.0f
                                                     : std::min(out.mForward, remaining / std::max(1.0f, stopping));
                }
                else if (stopping >= 0.5f * remaining)
                    out.mRun = false;
            }
            if (holdStrike && opponent.mDistance < 0.5f * strike && out.mForward > 0.0f)
                out.mForward = 0.0f;
        }
        // Post-flurry breather (>= 0.8 s after 3 blows in one quick run).
        if (burstResting && !self.mAttacking)
        {
            out.mAttack = false;
            out.mAttackNow = false;
            out.mRiposte = false;
            out.mFightThrough = false;
            if (state.mPhase == DuelPhase::StepIn)
            {
                enter(state, DuelPhase::StepOut);
                out.mForward = -1.0f;
                out.mReason = "burst pause";
            }
        }
        // Just back up: steady first - no attack, no pressing in, no running.
        // K2_GETUP_REACT: a decided strike-back when attacked is the sole exception.
        if (self.mGetUpStrike && !self.mAttacking)
        {
            if (state.mPhase != DuelPhase::StepIn)
                enter(state, DuelPhase::StepIn);
            out.mAttack = true;
            out.mAttackNow = true;
            out.mFightThrough = true;
            out.mRiposte = false;
            out.mForward = 0.0f;
            out.mStrafe = 0.0f;
            out.mRun = false;
            out.mGuard = false;
            out.mReason = "getup strike";
        }
        else if (self.mSinceDown < settings.mGetUpRest && !self.mAttacking)
        {
            out.mAttack = false;
            out.mRun = false;
            out.mForward = std::min(out.mForward, 0.0f);
            out.mReason = "steadying";
        }
        // K2_THREAT: steady balance steps before starting a fresh swing.
        else if (!self.mAttacking && threatHoldsAttackForBalance(self.mThreatRank, self.mOffBalance, out.mFightThrough))
        {
            out.mAttack = false;
            out.mAttackNow = false;
            out.mRiposte = false;
            out.mRun = false;
            out.mReason = "balancing";
        }
        out.mPhase = state.mPhase;
        return out;
    }

    float duelBearingsPace()
    {
        // K2_AI_BEARINGS, settled (was a switch, "0.35").
        return 0.35f;
    }

    void limitToBearings(DuelTacticsOutput& out, bool gettingBearings, float pace)
    {
        if (!gettingBearings || !(pace > 0.0f))
            return;
        out.mRun = false;
        out.mDodgeBurst = false;
        out.mForward = std::clamp(out.mForward, -pace, pace);
        out.mStrafe = std::clamp(out.mStrafe, -pace, pace);
    }

    bool staggerHoldOn()
    {
        static const auto on_tuned
            = tuned<bool>([] { return parseStaggerHold(tuningText("OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE")).mOn; });
        return on_tuned.get();
    }

    void holdForStaggerPlan(DuelTacticsOutput& out, bool planActive, bool enabled)
    {
        if (!enabled || !planActive)
            return;
        out.mForward = 0.0f;
        out.mStrafe = 0.0f;
        out.mRun = false;
        out.mDodgeBurst = false;
    }

    DuelPressSettings duelPressSettings()
    {
        const auto read = [](const char* name, auto& values, float most) {
            tuningList(name, values);
            for (float& v : values)
                v = std::isfinite(v) ? std::clamp(v, 0.0f, most) : 0.0f;
        };
        DuelPressSettings settings;
        std::array<float, 3> press{ 0.0f, 0.0f, 1.0f };
        read("OPENMW_RAGDOLL_K2_AI_PRESS", press, 6.0f);
        settings.mChance0 = std::min(press[0], 1.0f);
        settings.mChance100 = std::min(press[1], 1.0f);
        settings.mAttacks = std::max(1, static_cast<int>(std::lround(press[2])));
        std::array<float, 1> stepOut{ 0.0f };
        read("OPENMW_RAGDOLL_K2_AI_STEP_OUT", stepOut, 3.0f);
        settings.mStepOut = stepOut[0];
        std::array<float, 2> backCut{ 0.0f, 0.0f };
        read("OPENMW_RAGDOLL_K2_AI_BACK_CUT", backCut, 1.0f);
        settings.mBackCut0 = backCut[0];
        settings.mBackCut100 = backCut[1];
        std::array<float, 3> stagger{ 0.0f, 0.0f, 0.15f };
        read("OPENMW_RAGDOLL_K2_AI_STAGGER_CUT", stagger, 2.0f);
        settings.mStaggerCut0 = std::min(stagger[0], 1.0f);
        settings.mStaggerCut100 = std::min(stagger[1], 1.0f);
        settings.mStaggerDelay = stagger[2];
        return settings;
    }

    StrikeOpenerSettings strikeOpenerSettings()
    {
        StrikeOpenerSettings settings;
        if (const char* text = tuningText("OPENMW_RAGDOLL_STRIKE_OPENER"))
        {
            const float gap = static_cast<float>(std::atof(text));
            settings.mExchangeGap = std::isfinite(gap) ? std::clamp(gap, 0.0f, 30.0f) : 0.0f;
        }
        if (const char* text = tuningText("OPENMW_RAGDOLL_STRIKE_OPENER_WINDUP"))
        {
            const float windUp = static_cast<float>(std::atof(text));
            if (std::isfinite(windUp))
                settings.mOpenerWindUp = std::clamp(windUp, 0.0f, 1.0f);
        }
        if (const char* text = tuningText("OPENMW_RAGDOLL_STRIKE_OPENER_WIND"))
        {
            const float wind = static_cast<float>(std::atof(text));
            settings.mOpenerMinWind = std::isfinite(wind) ? std::clamp(wind, 0.0f, 1.5f) : 0.0f;
        }
        return settings;
    }

    std::string_view strikeRoleName(StrikeRole role) noexcept
    {
        switch (role)
        {
            case StrikeRole::Opener:
                return "opener";
            case StrikeRole::FollowUp:
                return "follow";
            case StrikeRole::Free:
                break;
        }
        return "free";
    }

    void advanceStrikeExchange(StrikeExchangeState& state, float dt) noexcept
    {
        if (state.mSinceStrike >= 0.0f && std::isfinite(dt) && dt > 0.0f)
            state.mSinceStrike = std::min(state.mSinceStrike + dt, 1.0e6f);
    }

    StrikeRole beginStrike(StrikeExchangeState& state, bool reply, const StrikeOpenerSettings& settings) noexcept
    {
        const bool fresh = state.mSinceStrike < 0.0f || state.mSinceStrike >= settings.mExchangeGap;
        state.mSinceStrike = 0.0f;
        if (!(settings.mExchangeGap > 0.0f))
        {
            state.mInExchange = 0;
            return StrikeRole::Free;
        }
        if (fresh && !reply)
        {
            state.mInExchange = 1;
            return StrikeRole::Opener;
        }
        ++state.mInExchange;
        return StrikeRole::FollowUp;
    }

    std::string_view weightedAttack(const AttackWeights& weights, float roll) noexcept
    {
        const int slash = std::max(0, weights.mSlash);
        const int chop = std::max(0, weights.mChop);
        const int thrust = std::max(0, weights.mThrust);
        const int total = slash + chop + thrust;
        if (total <= 0)
            return "thrust";
        const float at = std::clamp(std::isfinite(roll) ? roll : 0.0f, 0.0f, 1.0f) * static_cast<float>(total);
        if (slash > 0 && at <= static_cast<float>(slash))
            return "slash";
        if (thrust > 0 && at <= static_cast<float>(slash + thrust))
            return "thrust";
        if (chop > 0)
            return "chop";
        return thrust > 0 ? "thrust" : "slash";
    }

    std::uint32_t fighterKey(std::string_view fighter, std::string_view weapon) noexcept
    {
        std::uint32_t hash = 2166136261u;
        const auto mixIn = [&](std::string_view text) {
            for (const char c : text)
            {
                // Record ids are case-insensitive in the game's data.
                const char lower = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
                hash = (hash ^ static_cast<unsigned char>(lower)) * 16777619u;
            }
        };
        mixIn(fighter);
        hash = (hash ^ 0xFFu) * 16777619u;
        mixIn(weapon);
        return hash;
    }

    std::string_view openerAttack(const AttackWeights& weights, std::uint32_t key) noexcept
    {
        // A finalizer spreads neighbouring keys over the whole roll.
        std::uint32_t h = key;
        h ^= h >> 16;
        h *= 0x7FEB352Du;
        h ^= h >> 15;
        h *= 0x846CA68Bu;
        h ^= h >> 16;
        return weightedAttack(weights, static_cast<float>(h >> 8) * (1.0f / 16777216.0f));
    }

    std::optional<AllyArcSettings> allyArcSettings()
    {
        AllyArcSettings settings;
        const char* text = tuningText("OPENMW_RAGDOLL_STRIKE_ALLY_ARC");
        if (text && std::atof(text) <= 0.0f)
            return std::nullopt;
        std::array<float, 3> values{ settings.mReachScale, 100.0f, settings.mMaxWait };
        tuningList("OPENMW_RAGDOLL_STRIKE_ALLY_ARC", values);
        settings.mReachScale = std::isfinite(values[0]) ? std::clamp(values[0], 0.1f, 4.0f) : 1.3f;
        settings.mArc = std::isfinite(values[1]) ? std::clamp(values[1], 0.0f, 180.0f) * (3.14159265f / 180.0f) : 1.75f;
        settings.mMaxWait = std::isfinite(values[2]) ? std::clamp(values[2], 0.0f, 3.0f) : 0.6f;
        return settings;
    }

    void considerAllyInArc(AllyInArc& nearest, float right, float forward, float targetDistance, float range,
        const AllyArcSettings& settings, bool attacking) noexcept
    {
        const float distance = std::hypot(right, forward);
        if (!std::isfinite(distance) || distance < 1.0f)
            return;
        const float reach = settings.mReachScale * std::max(range, 1.0f);
        const float azimuth = std::atan2(right, forward);
        if (std::abs(azimuth) > settings.mArc)
            return;
        // Its body in this swing's way (someone past the target is not) ...
        const bool body = distance <= reach && forward <= targetDistance + 10.0f;
        // ... or its own strike at the same target, where the blades meet.
        const bool blade = attacking && std::hypot(right, forward - targetDistance) <= reach;
        if (!body && !blade)
            return;
        if (!nearest.mFound || distance < nearest.mDistance)
        {
            nearest.mFound = true;
            nearest.mAzimuth = azimuth;
            nearest.mDistance = distance;
        }
    }

    std::string_view allyArcActionName(AllyArcAction action) noexcept
    {
        switch (action)
        {
            case AllyArcAction::Wait:
                return "wait";
            case AllyArcAction::LineAway:
                return "line-away";
            case AllyArcAction::Clear:
                break;
        }
        return "clear";
    }

    AllyArcAction allyArcAction(const AllyInArc& ally, float waited, const AllyArcSettings& settings) noexcept
    {
        if (!ally.mFound)
            return AllyArcAction::Clear;
        return waited < settings.mMaxWait ? AllyArcAction::Wait : AllyArcAction::LineAway;
    }

    float lineAwayFrom(float azimuth) noexcept
    {
        constexpr float quarter = 3.14159265f * 0.25f;
        return azimuth > 0.0f ? quarter : 3.0f * quarter;
    }
}
