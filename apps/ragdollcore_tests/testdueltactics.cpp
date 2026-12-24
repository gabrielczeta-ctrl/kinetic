#include <gtest/gtest.h>

#include <ragdollcore/dueltactics.hpp>

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

namespace
{
    using namespace RagdollCore;

    TEST(DuelTacticsBearings, NoRunAndAPaceWhileGettingBearings)
    {
        DuelTacticsOutput out;
        out.mRun = true;
        out.mDodgeBurst = true;
        out.mForward = 1.0f;
        out.mStrafe = -0.9f;
        limitToBearings(out, true, 0.35f);
        EXPECT_FALSE(out.mRun);
        EXPECT_FALSE(out.mDodgeBurst);
        EXPECT_FLOAT_EQ(out.mForward, 0.35f);
        EXPECT_FLOAT_EQ(out.mStrafe, -0.35f);
    }

    TEST(DuelTacticsBearings, LeavesTheMoveAloneOtherwiseOrOff)
    {
        DuelTacticsOutput out;
        out.mRun = true;
        out.mForward = -1.0f;
        limitToBearings(out, false, 0.35f);
        EXPECT_TRUE(out.mRun);
        EXPECT_FLOAT_EQ(out.mForward, -1.0f);
        limitToBearings(out, true, 0.0f);
        EXPECT_TRUE(out.mRun);
        EXPECT_FLOAT_EQ(out.mForward, -1.0f);
    }

    constexpr float sStep = 1.0f / 60.0f;

    DuelOpponentView calmOpponent(float distance)
    {
        DuelOpponentView view;
        view.mDistance = distance;
        view.mReach = 40.0f;
        return view;
    }

    DuelSelfView fighter(float aggression = 0.0f, float skill = 1.0f)
    {
        DuelSelfView self;
        self.mReach = 40.0f;
        self.mAggression = aggression;
        self.mSkill = skill;
        return self;
    }

    // Runs until the tactics ask to attack or the time is up; returns the
    // seconds it took (or a negative value).
    float secondsUntilAttack(DuelTacticsState& state, const DuelSelfView& self, DuelOpponentView opponent,
        float seconds, bool closeOnStepIn = true)
    {
        for (float t = 0.0f; t < seconds; t += sStep)
        {
            const auto out = stepDuelTactics(state, self, opponent, sStep);
            if (out.mAttack)
                return t;
            if (closeOnStepIn && out.mPhase == DuelPhase::StepIn)
                opponent.mDistance = std::max(35.0f, opponent.mDistance - 200.0f * sStep);
        }
        return -1.0f;
    }
}

TEST(RagdollCoreDuelTacticsTest, farOpponentIsApproachedRunningWithoutAttacking)
{
    DuelTacticsState state;
    const auto out = stepDuelTactics(state, fighter(), calmOpponent(600.0f), sStep);
    EXPECT_EQ(out.mPhase, DuelPhase::Approach);
    EXPECT_FLOAT_EQ(out.mForward, 1.0f);
    EXPECT_TRUE(out.mRun);
    EXPECT_FALSE(out.mAttack);
}

TEST(RagdollCoreDuelTacticsTest, holdsAtTheEdgeOfReachInsteadOfCharging)
{
    DuelTacticsState state;
    stepDuelTactics(state, fighter(), calmOpponent(80.0f), sStep);
    // Hold distance: the longer reach (40) plus the margin (14) = 54.
    const auto atHold = stepDuelTactics(state, fighter(), calmOpponent(54.0f), sStep);
    EXPECT_EQ(atHold.mPhase, DuelPhase::Measure);
    EXPECT_NEAR(atHold.mForward, 0.0f, 1e-4f);
    EXPECT_FALSE(atHold.mAttack);
    const auto tooClose = stepDuelTactics(state, fighter(), calmOpponent(30.0f), sStep);
    EXPECT_LT(tooClose.mForward, 0.0f);
    // An opponent stepping in a little is not run from.
    const auto stepped = stepDuelTactics(state, fighter(), calmOpponent(46.0f), sStep);
    EXPECT_FLOAT_EQ(stepped.mForward, 0.0f);
}

TEST(RagdollCoreDuelTacticsTest, withoutAnOpeningACalmFighterWaitsSeconds)
{
    DuelTacticsState state;
    state.mSeed = 7;
    stepDuelTactics(state, fighter(0.0f), calmOpponent(54.0f), sStep);
    const float waited = secondsUntilAttack(state, fighter(0.0f), calmOpponent(54.0f), 20.0f);
    // Patience at aggression 0: 3.5 s x 0.6-1.4.
    EXPECT_GE(waited, 2.0f);
    EXPECT_LE(waited, 6.0f);
}

TEST(RagdollCoreDuelTacticsTest, aFierceFighterWaitsLess)
{
    DuelTacticsState calm, fierce;
    calm.mSeed = fierce.mSeed = 11;
    const float calmWait = secondsUntilAttack(calm, fighter(0.0f), calmOpponent(54.0f), 20.0f);
    const float fierceWait = secondsUntilAttack(fierce, fighter(1.0f), calmOpponent(54.0f), 20.0f);
    EXPECT_GT(fierceWait, 0.0f);
    EXPECT_LT(fierceWait, calmWait);
}

TEST(RagdollCoreDuelTacticsTest, anOpponentRecoveringFromItsSwingIsPunishedQuickly)
{
    DuelTacticsState state;
    stepDuelTactics(state, fighter(0.0f, 1.0f), calmOpponent(54.0f), sStep);
    DuelOpponentView recovering = calmOpponent(54.0f);
    recovering.mSinceSwing = 0.1f;
    const float waited = secondsUntilAttack(state, fighter(0.0f, 1.0f), recovering, 3.0f);
    EXPECT_GE(waited, 0.1f);
    EXPECT_LT(waited, 0.6f);
}

TEST(RagdollCoreDuelTacticsTest, aSlowReaderSeesTheSameOpeningLater)
{
    DuelTacticsState quick, slow;
    DuelOpponentView bounced = calmOpponent(54.0f);
    bounced.mSinceBounce = 0.0f;
    const float quickWait = secondsUntilAttack(quick, fighter(0.0f, 1.0f), bounced, 3.0f);
    const float slowWait = secondsUntilAttack(slow, fighter(0.0f, 0.0f), bounced, 3.0f);
    EXPECT_GT(slowWait, quickWait);
}

TEST(RagdollCoreDuelTacticsTest, anOpponentThatCannotBlockIsStruckQuickly)
{
    DuelTacticsState state;
    stepDuelTactics(state, fighter(0.0f, 1.0f), calmOpponent(54.0f), sStep);
    DuelOpponentView broken = calmOpponent(54.0f);
    broken.mCannotBlock = true;
    const float waited = secondsUntilAttack(state, fighter(0.0f, 1.0f), broken, 3.0f);
    EXPECT_GE(waited, 0.1f);
    EXPECT_LT(waited, 0.6f);
}

TEST(RagdollCoreDuelTacticsTest, givesGroundWhenItsGuardIsBroken)
{
    DuelTacticsState state;
    stepDuelTactics(state, fighter(), calmOpponent(54.0f), sStep);
    DuelSelfView broken = fighter();
    broken.mGuardBroken = true;
    const auto out = stepDuelTactics(state, broken, calmOpponent(54.0f), sStep);
    EXPECT_EQ(out.mPhase, DuelPhase::StepOut);
    EXPECT_FALSE(out.mAttack);
}

TEST(RagdollCoreDuelTacticsTest, givesGroundToAnIncomingBlade)
{
    DuelTacticsState state;
    stepDuelTactics(state, fighter(), calmOpponent(54.0f), sStep);
    DuelOpponentView swinging = calmOpponent(50.0f);
    swinging.mSwinging = true;
    swinging.mSinceSwing = 0.0f;
    const auto out = stepDuelTactics(state, fighter(), swinging, sStep);
    EXPECT_LT(out.mForward, 0.0f);
    EXPECT_FALSE(out.mAttack);
}

TEST(RagdollCoreDuelTacticsTest, stepsOutAfterItsStrike)
{
    DuelTacticsState state;
    DuelOpponentView recovering = calmOpponent(54.0f);
    recovering.mSinceSwing = 0.1f;
    ASSERT_GE(secondsUntilAttack(state, fighter(0.0f, 1.0f), recovering, 3.0f), 0.0f);
    DuelSelfView attacking = fighter(0.0f, 1.0f);
    attacking.mAttacking = true;
    DuelOpponentView close = calmOpponent(38.0f);
    stepDuelTactics(state, attacking, close, sStep);
    const auto after = stepDuelTactics(state, fighter(0.0f, 1.0f), close, sStep);
    EXPECT_EQ(after.mPhase, DuelPhase::StepOut);
    EXPECT_FLOAT_EQ(after.mForward, -1.0f);
    EXPECT_FALSE(after.mAttack);
}

TEST(RagdollCoreDuelTacticsTest, aDownedOpponentIsGivenTimeToRise)
{
    // A calm fighter (below mStrikeDownedAggression); fierce ones press in.
    DuelTacticsState state;
    stepDuelTactics(state, fighter(0.0f), calmOpponent(54.0f), sStep);
    DuelOpponentView down = calmOpponent(40.0f);
    down.mDown = true;
    for (int i = 0; i < 600; ++i)
    {
        const auto out = stepDuelTactics(state, fighter(0.0f), down, sStep);
        ASSERT_FALSE(out.mAttack);
        ASSERT_EQ(out.mPhase, DuelPhase::Recover);
    }
    const auto up = stepDuelTactics(state, fighter(0.0f), calmOpponent(54.0f), sStep);
    EXPECT_EQ(up.mPhase, DuelPhase::Measure);
}

TEST(RagdollCoreDuelTacticsTest, aTiredFighterCatchesItsBreathUntilRested)
{
    DuelTacticsState state;
    DuelSelfView tired = fighter(1.0f);
    tired.mFatigue = 0.2f;
    auto out = stepDuelTactics(state, tired, calmOpponent(54.0f), sStep);
    EXPECT_EQ(out.mPhase, DuelPhase::Recover);
    tired.mFatigue = 0.4f; // above the tired line, below rested
    out = stepDuelTactics(state, tired, calmOpponent(54.0f), sStep);
    EXPECT_EQ(out.mPhase, DuelPhase::Recover);
    tired.mFatigue = 0.6f;
    out = stepDuelTactics(state, tired, calmOpponent(54.0f), sStep);
    EXPECT_EQ(out.mPhase, DuelPhase::Measure);
}

// Alpha 0.4 item 4: an opponent backing away is run down and lunged at.
DuelTacticsSettings chaseOn()
{
    DuelTacticsSettings settings;
    settings.mRetreatSpeed = 45.0f;
    return settings;
}

TEST(RagdollCoreDuelTacticsTest, aRetreatingOpponentIsChasedAndLungedAt)
{
    DuelTacticsState state;
    DuelOpponentView opponent = calmOpponent(54.0f);
    // At measure first.
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, fighter(), opponent, sStep, chaseOn());
    ASSERT_EQ(state.mPhase, DuelPhase::Measure);
    // The opponent backs away at 150 u/s; the fighter follows at 250 u/s when running.
    bool ran = false, lunged = false;
    float lungeGap = -1.0f;
    for (int i = 0; i < 240 && !lunged; ++i)
    {
        const auto out = stepDuelTactics(state, fighter(), opponent, sStep, chaseOn());
        opponent.mDistance += 150.0f * sStep;
        if (out.mPhase == DuelPhase::Chase && out.mRun)
        {
            ran = true;
            opponent.mDistance -= 250.0f * sStep;
        }
        else
            opponent.mDistance -= 100.0f * out.mForward * sStep;
        if (out.mAttack)
        {
            lunged = true;
            lungeGap = opponent.mDistance;
        }
    }
    EXPECT_TRUE(ran);
    EXPECT_TRUE(lunged);
    EXPECT_LE(lungeGap, 40.0f + 30.0f + 5.0f);
}

TEST(RagdollCoreDuelTacticsTest, aStillOpponentIsNotChased)
{
    DuelTacticsState state;
    for (int i = 0; i < 240; ++i)
    {
        const auto out = stepDuelTactics(state, fighter(), calmOpponent(54.0f), sStep, chaseOn());
        EXPECT_NE(out.mPhase, DuelPhase::Chase);
    }
}

TEST(RagdollCoreDuelTacticsTest, itsOwnStepOutIsNotAChase)
{
    DuelTacticsState state;
    state.mPhase = DuelPhase::StepOut;
    DuelOpponentView opponent = calmOpponent(40.0f);
    for (int i = 0; i < 30; ++i)
    {
        const auto out = stepDuelTactics(state, fighter(), opponent, sStep, chaseOn());
        opponent.mDistance -= 100.0f * out.mForward * sStep;
        EXPECT_NE(out.mPhase, DuelPhase::Chase);
    }
}

TEST(RagdollCoreDuelTacticsTest, aFierceFighterStrikesADownedOpponent)
{
    DuelTacticsState state;
    DuelOpponentView opponent = calmOpponent(54.0f);
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, fighter(0.8f), opponent, sStep);
    opponent.mDown = true;
    EXPECT_GE(secondsUntilAttack(state, fighter(0.8f), opponent, 3.0f), 0.0f);
}

// Bookmark 8: fighters circle instead of standing chest to chest.
TEST(RagdollCoreDuelTacticsTest, circlesWhileMeasuringAndUnlocksWhenPressed)
{
    DuelTacticsState state;
    bool strafed = false;
    for (int i = 0; i < 120; ++i)
    {
        const auto out = stepDuelTactics(state, fighter(), calmOpponent(54.0f), sStep);
        strafed |= out.mPhase == DuelPhase::Measure && out.mStrafe != 0.0f;
    }
    EXPECT_TRUE(strafed);
    const auto pressed = stepDuelTactics(state, fighter(), calmOpponent(3.0f), sStep);
    EXPECT_LT(pressed.mForward, 0.0f);
    EXPECT_NE(pressed.mStrafe, 0.0f);
}

// User bookmark 13 (2026-09-30): "they should be able to sidestep and dodge the
// player attacks". A skilled fighter inside a swinging opponent's reach backs
// off AND side-steps, over many seeds both sides; also while stepping in.
TEST(RagdollCoreDuelTacticsTest, aReadSwingIsSideStepped)
{
    int left = 0, right = 0, dodges = 0;
    for (std::uint32_t seed = 1; seed <= 40; ++seed)
    {
        DuelTacticsState state;
        state.mSeed = seed;
        DuelOpponentView opponent = calmOpponent(48.0f);
        const DuelSelfView self = fighter(0.0f, 1.0f);
        for (int i = 0; i < 30; ++i)
            stepDuelTactics(state, self, opponent, sStep);
        opponent.mSwinging = true;
        const auto out = stepDuelTactics(state, self, opponent, sStep);
        if (out.mReason == "side-step")
        {
            ++dodges;
            EXPECT_LT(out.mForward, 0.0f);
            (out.mStrafe < 0.0f ? left : right) += 1;
        }
    }
    EXPECT_GE(dodges, 20); // skill 1: 75% of read swings
    EXPECT_GT(left, 0);
    EXPECT_GT(right, 0);
}

TEST(RagdollCoreDuelTacticsTest, aSwingDuringTheStepInIsDodgedBeforeItsOwnAttack)
{
    int dodges = 0;
    for (std::uint32_t seed = 1; seed <= 40; ++seed)
    {
        DuelTacticsState state;
        state.mSeed = seed;
        state.mPhase = DuelPhase::StepIn;
        DuelOpponentView opponent = calmOpponent(55.0f);
        opponent.mSwinging = true;
        const auto out = stepDuelTactics(state, fighter(0.0f, 1.0f), opponent, sStep);
        if (out.mReason == "side-step")
            ++dodges;
    }
    EXPECT_GE(dodges, 20);
}

// User bookmark 10 (2026-09-30): a fighter that has just got up steadies
// before attacking or pressing in again.
TEST(RagdollCoreDuelTacticsTest, aFighterJustUpSteadiesBeforeAttacking)
{
    DuelTacticsState state;
    DuelOpponentView opponent = calmOpponent(35.0f);
    DuelSelfView self = fighter(1.0f, 1.0f);
    self.mSinceDown = 0.3f;
    for (int i = 0; i < 30; ++i)
    {
        const auto out = stepDuelTactics(state, self, opponent, sStep);
        EXPECT_FALSE(out.mAttack);
        EXPECT_LE(out.mForward, 0.0f);
    }
    self.mSinceDown = 5.0f;
    EXPECT_GE(secondsUntilAttack(state, self, opponent, 6.0f), 0.0f);
}

TEST(RagdollCoreDuelTacticsTest, duelStatsTurnTheGameStatsIntoFighterTerms)
{
    RagdollCore::DuelStatsInput master;
    master.mWeaponSkill = 90.0f;
    master.mBlock = 80.0f;
    master.mShield = true;
    master.mAgility = 80.0f;
    master.mLuck = 60.0f;
    master.mSpeed = 70.0f;
    master.mWillpower = 70.0f;
    master.mFight = 90.0f;
    RagdollCore::DuelStatsInput novice;
    novice.mWeaponSkill = 15.0f;
    novice.mBlock = 5.0f;
    novice.mAgility = 30.0f;
    novice.mLuck = 30.0f;
    novice.mSpeed = 30.0f;
    novice.mWillpower = 30.0f;
    novice.mFight = 30.0f;
    novice.mFlee = 60.0f;
    const auto a = RagdollCore::duelStats(master);
    const auto b = RagdollCore::duelStats(novice);
    EXPECT_GT(a.mAttack, 0.9f); // capped at 1
    EXPECT_LT(b.mAttack, 0.3f);
    EXPECT_GT(a.mGuard, b.mGuard + 0.5f);
    EXPECT_GT(a.mNerve, 0.9f);
    EXPECT_LT(b.mNerve, 0.4f);
    EXPECT_GT(a.mFootwork, b.mFootwork);
    // Exhaustion takes the skill away.
    master.mFatigueTerm = 0.5f;
    EXPECT_LT(RagdollCore::duelStats(master).mAttack, 0.65f);
    // Without a shield the guard leans on the weapon skill too.
    novice.mShield = false;
    novice.mWeaponSkill = 60.0f;
    EXPECT_NEAR(RagdollCore::duelStats(novice).mGuard, (32.5f + 6.0f + 3.0f) / 100.0f, 1e-4f);
}

// AI-02 (docs/ragdoll/designs/AI-02-smart-duel-ai.md): items 1a, 2, 3 and 5.
namespace
{
    // A fixed charge: 80 units out (at measure, inside hold + 150), closing at
    // `closing` u/s, its weapon not raised.
    DuelOpponentView charger(float closing = 250.0f)
    {
        DuelOpponentView view = calmOpponent(80.0f);
        view.mClosing = closing;
        return view;
    }

    DuelSelfView duellist(float nerve, float attack, float footwork)
    {
        DuelSelfView self = fighter(0.0f, 1.0f);
        self.mNerve = nerve;
        self.mAttackSkill = attack;
        self.mFootwork = footwork;
        return self;
    }

    // secondsUntilAttack with settings.
    float secondsUntilAttackWith(DuelTacticsState& state, const DuelSelfView& self, DuelOpponentView opponent,
        float seconds, const DuelTacticsSettings& settings)
    {
        for (float t = 0.0f; t < seconds; t += sStep)
        {
            const auto out = stepDuelTactics(state, self, opponent, sStep, settings);
            if (out.mAttack)
                return t;
            if (out.mPhase == DuelPhase::StepIn)
                opponent.mDistance = std::max(35.0f, opponent.mDistance - 200.0f * sStep);
        }
        return -1.0f;
    }

    DuelTacticsSettings threatOn()
    {
        DuelTacticsSettings settings;
        settings.mThreat = true;
        return settings;
    }

    // Settles at measure, then faces the charge until it is read; returns the
    // read step's output (mThreatRead empty: never read).
    DuelTacticsOutput readTheCharge(std::uint32_t seed, const DuelSelfView& self, const DuelOpponentView& charge)
    {
        DuelTacticsState state;
        state.mSeed = (seed * 2654435761u) | 1u;
        for (int i = 0; i < 30; ++i)
            stepDuelTactics(state, self, calmOpponent(80.0f), sStep, threatOn());
        for (int i = 0; i < 60; ++i)
        {
            const auto out = stepDuelTactics(state, self, charge, sStep, threatOn());
            if (!out.mThreatRead.empty())
                return out;
        }
        return {};
    }

    struct ChargeResponses
    {
        int mCutOff = 0, mSideStep = 0, mBackpedal = 0, mNone = 0;
    };

    // Over 100 seeds, checking each response's own output on its read step.
    ChargeResponses responsesOf(const DuelSelfView& self)
    {
        ChargeResponses count;
        for (std::uint32_t seed = 1; seed <= 100; ++seed)
        {
            const auto out = readTheCharge(seed, self, charger());
            if (out.mThreatRead == "cut-off")
            {
                ++count.mCutOff;
                EXPECT_TRUE(out.mAttack); // 80 <= reach 40 + 250 x lead 0.45
                EXPECT_FLOAT_EQ(out.mForward, 0.0f);
                EXPECT_EQ(out.mReason, "cut off");
            }
            else if (out.mThreatRead == "side-step")
            {
                ++count.mSideStep;
                EXPECT_FLOAT_EQ(out.mForward, -0.3f);
                EXPECT_NE(out.mStrafe, 0.0f);
            }
            else if (out.mThreatRead == "backpedal")
            {
                ++count.mBackpedal;
                EXPECT_FLOAT_EQ(out.mForward, -1.0f);
                EXPECT_FALSE(out.mRun); // walks back, never runs backwards
                EXPECT_TRUE(out.mGuard);
            }
            else
                ++count.mNone;
        }
        return count;
    }
}

// AI-02 item 2: a fierce skilled fighter cuts a charge off, a timid one
// backpedals, an agile one side-steps.
TEST(RagdollCoreDuelTacticsTest, aChargeIsAnsweredByTheFightersStats)
{
    const auto fierce = responsesOf(duellist(1.0f, 1.0f, 0.1f));
    EXPECT_EQ(fierce.mNone, 0);
    EXPECT_GE(fierce.mCutOff, 50); // 0.6 / (0.6 + 0.082 + 0.2): 68%
    EXPECT_GT(fierce.mCutOff, fierce.mBackpedal);
    const auto timid = responsesOf(duellist(0.1f, 0.3f, 0.1f));
    EXPECT_EQ(timid.mCutOff, 0);
    EXPECT_GE(timid.mBackpedal, 75); // 92%
    const auto agile = responsesOf(duellist(0.9f, 0.2f, 1.0f));
    EXPECT_GE(agile.mSideStep, 50); // 0.82 / (0.1 + 0.82 + 0.28): 68%
    EXPECT_GT(agile.mSideStep, agile.mBackpedal);
}

TEST(RagdollCoreDuelTacticsTest, aWeakChargeIsNotAnswered)
{
    // A walking step-in (125 u/s, under the 180 charge speed) is no charge;
    // with the speed lowered to 100 it is one, T = 125/250 x 0.6 = 0.3 < 0.35:
    // read once, no response.
    DuelTacticsState state;
    const DuelSelfView self = duellist(0.1f, 1.0f, 0.1f);
    {
        DuelTacticsState walking;
        for (int i = 0; i < 90; ++i)
            EXPECT_TRUE(stepDuelTactics(walking, self, charger(125.0f), sStep, threatOn()).mThreatRead.empty());
    }
    DuelTacticsSettings slow = threatOn();
    slow.mChargeSpeed = 100.0f;
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, self, calmOpponent(80.0f), sStep, slow);
    int reads = 0;
    for (int i = 0; i < 90; ++i)
    {
        const auto out = stepDuelTactics(state, self, charger(125.0f), sStep, slow);
        if (!out.mThreatRead.empty())
        {
            ++reads;
            EXPECT_EQ(out.mThreatRead, "none");
            EXPECT_NEAR(out.mThreat, 0.3f, 1e-4f);
        }
        EXPECT_FALSE(out.mGuard);
        EXPECT_NE(out.mReason, "cut off");
        EXPECT_NE(out.mReason, "side-step charge");
        EXPECT_NE(out.mReason, "backpedal");
    }
    EXPECT_EQ(reads, 1); // past the 1.2 s limit it waits for the charge to stop: one read
}

// AI-02 item 3: stamina pacing.
DuelTacticsSettings staminaOn()
{
    DuelTacticsSettings settings;
    settings.mStamina = true;
    settings.mStaminaPace = 1.5f;
    settings.mStaminaExploit = 0.3f;
    return settings;
}

TEST(RagdollCoreDuelTacticsTest, patienceGrowsWithFatigue)
{
    DuelTacticsState fresh, tiring;
    fresh.mSeed = tiring.mSeed = 5;
    DuelSelfView rested = fighter(0.0f), tired = fighter(0.0f);
    tired.mFatigue = 0.5f;
    // Step 1 enters measure, step 2 draws its patience.
    bool paceRead = false;
    for (int i = 0; i < 2; ++i)
    {
        stepDuelTactics(fresh, rested, calmOpponent(54.0f), sStep, staminaOn());
        paceRead = stepDuelTactics(tiring, tired, calmOpponent(54.0f), sStep, staminaOn()).mPaceRead;
    }
    EXPECT_TRUE(paceRead);
    ASSERT_EQ(fresh.mPhase, DuelPhase::Measure);
    // x (1 + 1.5 x (1 - 0.5)) = x 1.75 (both have waited one step since).
    EXPECT_NEAR(tiring.mPatience + sStep, 1.75f * (fresh.mPatience + sStep), 1e-3f);
}

TEST(RagdollCoreDuelTacticsTest, belowFatigueHalfNoPatienceStrikes)
{
    DuelSelfView self = fighter(1.0f);
    self.mFatigue = 0.4f; // above the tired line (0.25 - 0.1 x 0.5), below 0.45
    DuelTacticsState paced, old;
    paced.mSeed = old.mSeed = 3;
    EXPECT_LT(secondsUntilAttackWith(paced, self, calmOpponent(54.0f), 20.0f, staminaOn()), 0.0f);
    // AI_STAMINA off: the fierce fighter's patience runs out as before.
    EXPECT_GE(secondsUntilAttack(old, self, calmOpponent(54.0f), 20.0f), 0.0f);
}

TEST(RagdollCoreDuelTacticsTest, anExhaustedOpponentIsAnOpening)
{
    DuelOpponentView spent = calmOpponent(54.0f);
    spent.mFatigue = 0.2f; // below the exploit line 0.3
    DuelTacticsState paced, old;
    paced.mSeed = old.mSeed = 9;
    const float pacedWait = secondsUntilAttackWith(paced, fighter(0.0f, 1.0f), spent, 6.0f, staminaOn());
    EXPECT_GE(pacedWait, 0.1f);
    EXPECT_LT(pacedWait, 0.6f);
    // Off: a calm fighter waits its patience (>= 2.1 s).
    EXPECT_GE(secondsUntilAttack(old, fighter(0.0f, 1.0f), spent, 6.0f), 2.0f);
}

TEST(RagdollCoreDuelTacticsTest, aSpentOpponentIsPressedLikeADownedOne)
{
    DuelTacticsState state;
    const DuelSelfView self = fighter(0.8f, 0.0f); // slow reader: an opening takes 0.45 s
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, self, calmOpponent(54.0f), sStep, staminaOn());
    ASSERT_EQ(state.mPhase, DuelPhase::Measure);
    DuelOpponentView tiring = calmOpponent(54.0f);
    tiring.mFatigue = 0.2f; // an opening only: still measuring after one step
    EXPECT_EQ(stepDuelTactics(state, self, tiring, sStep, staminaOn()).mPhase, DuelPhase::Measure);
    tiring.mFatigue = 0.05f; // spent: pressed at once
    EXPECT_EQ(stepDuelTactics(state, self, tiring, sStep, staminaOn()).mPhase, DuelPhase::StepIn);
}

// AI-02 item 5: a riposte right after its own parry won.
DuelTacticsSettings riposteOn(float chance = 1.0f)
{
    DuelTacticsSettings settings;
    settings.mRiposteWindow = 0.6f;
    settings.mRiposteChance0 = settings.mRiposteChance100 = chance;
    return settings;
}

TEST(RagdollCoreDuelTacticsTest, aParryWonInReachIsRipostedAtOnce)
{
    DuelTacticsState state;
    DuelSelfView self = fighter(0.0f, 1.0f);
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, self, calmOpponent(54.0f), sStep, riposteOn());
    ASSERT_EQ(state.mPhase, DuelPhase::Measure);
    self.mSinceParryWon = 0.05f;
    const auto out = stepDuelTactics(state, self, calmOpponent(50.0f), sStep, riposteOn());
    EXPECT_EQ(out.mReason, "riposte");
    EXPECT_TRUE(out.mAttack);
    EXPECT_FLOAT_EQ(out.mForward, 0.5f);
    EXPECT_EQ(out.mPhase, DuelPhase::StepIn);
    EXPECT_EQ(out.mRiposteRead, "yes");
    // Its attack runs, then it steps out as after any strike.
    self.mAttacking = true;
    self.mSinceParryWon += sStep;
    stepDuelTactics(state, self, calmOpponent(45.0f), sStep, riposteOn());
    self.mAttacking = false;
    self.mSinceParryWon += sStep;
    EXPECT_EQ(stepDuelTactics(state, self, calmOpponent(45.0f), sStep, riposteOn()).mPhase, DuelPhase::StepOut);
}

TEST(RagdollCoreDuelTacticsTest, noRiposteWhenTiredOrOutOfReach)
{
    DuelTacticsState tiredState, farState;
    DuelSelfView tired = fighter(0.0f, 1.0f);
    tired.mFatigue = 0.2f;
    DuelSelfView fresh = fighter(0.0f, 1.0f);
    for (int i = 0; i < 36; ++i)
    {
        tired.mSinceParryWon = fresh.mSinceParryWon = i * sStep;
        const auto a = stepDuelTactics(tiredState, tired, calmOpponent(50.0f), sStep, riposteOn());
        EXPECT_FALSE(a.mAttack);
        EXPECT_NE(a.mReason, "riposte");
        // 90 > reach 40 + 20
        const auto b = stepDuelTactics(farState, fresh, calmOpponent(90.0f), sStep, riposteOn());
        EXPECT_NE(b.mReason, "riposte");
    }
}

TEST(RagdollCoreDuelTacticsTest, theRiposteChanceGrowsWithAttackSkill)
{
    DuelTacticsSettings settings = riposteOn();
    settings.mRiposteChance0 = 0.3f;
    settings.mRiposteChance100 = 0.9f;
    int skilled = 0, unskilled = 0;
    for (std::uint32_t seed = 1; seed <= 100; ++seed)
        for (const float attack : { 0.0f, 1.0f })
        {
            DuelTacticsState state;
            state.mSeed = (seed * 2654435761u) | 1u;
            DuelSelfView self = fighter(0.0f, 1.0f);
            self.mAttackSkill = attack;
            for (int i = 0; i < 30; ++i)
                stepDuelTactics(state, self, calmOpponent(54.0f), sStep, settings);
            self.mSinceParryWon = 0.0f;
            if (stepDuelTactics(state, self, calmOpponent(50.0f), sStep, settings).mReason == "riposte")
                (attack > 0.5f ? skilled : unskilled) += 1;
        }
    EXPECT_GE(skilled, 75); // 90%
    EXPECT_LE(unskilled, 50); // 30%
}

// AI-02 item 1a: its own attack in progress holds the strike distance
// instead of walking into the foe, and is not left early.
TEST(RagdollCoreDuelTacticsTest, anAttackInProgressHoldsTheStrikeDistance)
{
    DuelTacticsSettings aim;
    aim.mAim = true;
    DuelSelfView attacking = fighter(0.0f, 1.0f);
    attacking.mAttacking = true;
    for (const bool on : { true, false })
    {
        DuelTacticsState state;
        state.mPhase = DuelPhase::StepIn;
        for (int i = 0; i < 30; ++i) // the wheel's wind-up and cut, 0.5 s
        {
            // Past the hold (strike 40 - depth 30 - 15).
            const auto out
                = stepDuelTactics(state, attacking, calmOpponent(-10.0f), sStep, on ? aim : DuelTacticsSettings{});
            ASSERT_EQ(out.mPhase, DuelPhase::StepIn); // no step-out while it attacks
            if (on)
                EXPECT_FLOAT_EQ(out.mForward, -0.4f);
            else
                EXPECT_FLOAT_EQ(out.mForward, 0.4f); // the old press
        }
    }
    // At the hold (strike - depth) it stands; beyond it, it follows.
    DuelTacticsState state;
    state.mPhase = DuelPhase::StepIn;
    EXPECT_FLOAT_EQ(stepDuelTactics(state, attacking, calmOpponent(5.0f), sStep, aim).mForward, 0.0f);
    EXPECT_FLOAT_EQ(stepDuelTactics(state, attacking, calmOpponent(20.0f), sStep, aim).mForward, 0.6f);
    // The AI attack over, the wheel's cut still to come: it waits the grace
    // before stepping out.
    DuelSelfView idle = fighter(0.0f, 1.0f);
    int steps = 0;
    while (stepDuelTactics(state, idle, calmOpponent(5.0f), sStep, aim).mPhase == DuelPhase::StepIn && steps < 100)
        ++steps;
    EXPECT_GE(steps * sStep, aim.mAimGrace - 2.0f * sStep);
    EXPECT_LE(steps * sStep, aim.mAimGrace + 2.0f * sStep);
}

TEST(RagdollCoreDuelTacticsTest, theStepInLeadsAClosingFoe)
{
    DuelTacticsSettings aim;
    aim.mAim = true;
    DuelOpponentView closing = calmOpponent(80.0f);
    closing.mClosing = 100.0f; // in reach by 40 + 5 + 100 x 0.45 = 90
    DuelTacticsState on, off;
    on.mPhase = off.mPhase = DuelPhase::StepIn;
    EXPECT_TRUE(stepDuelTactics(on, fighter(), closing, sStep, aim).mAttack);
    EXPECT_FALSE(stepDuelTactics(off, fighter(), closing, sStep).mAttack);
}

// Every AI-02 item off by default: the new inputs change nothing.
TEST(RagdollCoreDuelTacticsTest, theAi02InputsChangeNothingWhileOff)
{
    DuelTacticsState plain, fed;
    plain.mSeed = fed.mSeed = 21;
    const DuelSelfView self = fighter(0.6f, 0.7f);
    DuelSelfView selfFed = self;
    selfFed.mAttackSkill = selfFed.mNerve = selfFed.mFootwork = 1.0f;
    selfFed.mHealth = 0.3f;
    selfFed.mWillpower = selfFed.mEndurance = 1.0f;
    for (int i = 0; i < 900; ++i)
    {
        DuelOpponentView opponent = calmOpponent(60.0f + 50.0f * std::sin(static_cast<float>(i) * 0.02f));
        opponent.mSwinging = (i / 40) % 5 == 0;
        opponent.mWindingUp = (i / 40) % 5 == 4;
        DuelOpponentView opponentFed = opponent;
        opponentFed.mClosing = 250.0f;
        opponentFed.mFatigue = 0.05f;
        selfFed.mSinceParryWon = static_cast<float>(i % 60) * sStep;
        const auto a = stepDuelTactics(plain, self, opponent, sStep);
        const auto b = stepDuelTactics(fed, selfFed, opponentFed, sStep);
        ASSERT_EQ(a.mPhase, b.mPhase) << i;
        ASSERT_EQ(a.mReason, b.mReason) << i;
        ASSERT_EQ(a.mForward, b.mForward) << i;
        ASSERT_EQ(a.mStrafe, b.mStrafe) << i;
        ASSERT_EQ(a.mAttack, b.mAttack) << i;
        ASSERT_EQ(a.mRun, b.mRun) << i;
        ASSERT_FALSE(b.mGuard);
        ASSERT_TRUE(b.mThreatRead.empty());
        ASSERT_FALSE(b.mPaceRead);
        ASSERT_TRUE(b.mRiposteRead.empty());
    }
}

// STEPPING audit item 19: the wind-up is read after the reaction delay and the
// dodge goes away from the blade, with one committed-step burst per swing.
TEST(RagdollCoreDuelTactics, aReadDodgeStepsAwayFromTheBladeOnce)
{
    DuelTacticsSettings settings;
    settings.mDodgeRead = 40.0f;
    settings.mDodgeUnskilled = settings.mDodgeSkilled = 1.0f;
    int dodges = 0, bursts = 0;
    for (std::uint32_t seed = 1; seed <= 20; ++seed)
    {
        DuelTacticsState state;
        state.mSeed = seed;
        DuelSelfView self = fighter(0.0f, 0.5f);
        self.mFootwork = 1.0f;
        int burstsThisSwing = 0;
        bool before = true;
        for (int i = 0; i < 60; ++i)
        {
            DuelOpponentView opponent = calmOpponent(50.0f);
            opponent.mWindingUp = true;
            opponent.mBladeSide = 25.0f; // on this fighter's right
            const auto out = stepDuelTactics(state, self, opponent, sStep, settings);
            // Nothing is read before the reaction delay (0.12 s at footwork 1).
            if (static_cast<float>(i + 1) * sStep < settings.mReactionFast - 1e-4f)
                EXPECT_FALSE(out.mDodgeBurst) << seed << " " << i;
            if (out.mDodgeBurst)
            {
                ++burstsThisSwing;
                EXPECT_LT(out.mDodgeSideways, 0.0f) << seed; // to the left, away from the blade
            }
            if (out.mReason == "dodge")
            {
                EXPECT_LT(out.mStrafe, 0.0f) << seed;
                if (before)
                    ++dodges;
                before = false;
            }
        }
        EXPECT_LE(burstsThisSwing, 1) << seed;
        bursts += burstsThisSwing;
    }
    EXPECT_GE(dodges, 12); // the 0.9 cap: most of 20
    EXPECT_EQ(bursts, dodges);
}

TEST(RagdollCoreDuelTactics, theDodgeReadIsOffByDefault)
{
    DuelTacticsState state;
    state.mSeed = 3;
    for (int i = 0; i < 60; ++i)
    {
        DuelOpponentView opponent = calmOpponent(50.0f);
        opponent.mWindingUp = true;
        opponent.mBladeSide = 25.0f;
        EXPECT_FALSE(stepDuelTactics(state, fighter(), opponent, sStep).mDodgeBurst);
    }
}

// K2_AI_ARRIVE: a fast run-in brakes before its mark; its own cut holds the
// weapon's distance instead of pressing chest to chest.
TEST(RagdollCoreDuelTacticsTest, arrivingFastItBrakesInsteadOfRunningThrough)
{
    DuelTacticsSettings settings;
    settings.mArriveDecel = 900.0f;
    DuelTacticsState state;
    DuelSelfView self = fighter();
    self.mOwnClosing = 680.0f;
    // 680 u/s stops in ~257 u: at 200 u out it must not run or press on.
    const auto out = stepDuelTactics(state, self, calmOpponent(200.0f), sStep, settings);
    EXPECT_FALSE(out.mRun);
    EXPECT_LT(out.mForward, 1.0f);
    // Off: the old charge.
    DuelTacticsState old;
    EXPECT_FLOAT_EQ(stepDuelTactics(old, self, calmOpponent(400.0f), sStep).mForward, 1.0f);
}

TEST(RagdollCoreDuelTacticsTest, inItsOwnAttackItHoldsTheWeaponsDistance)
{
    DuelTacticsSettings settings;
    settings.mArriveDecel = 900.0f;
    settings.mStrikeHold = 0.85f;
    DuelTacticsState state;
    DuelSelfView self = fighter(1.0f);
    self.mAttacking = true;
    // Pressed to a gap of 2 u while cutting: it backs off, never presses in.
    const auto close = stepDuelTactics(state, self, calmOpponent(2.0f), sStep, settings);
    EXPECT_LT(close.mForward, 0.0f);
    EXPECT_FALSE(close.mRun);
    // At its strike reach's 0.85 it holds.
    const auto held = stepDuelTactics(state, self, calmOpponent(34.0f), sStep, settings);
    EXPECT_NEAR(held.mForward, 0.0f, 0.1f);
}

// Duel aggression (DuelPressSettings, user 11-07: "make them chain attacks,
// step out less ... attack while walking back, or try to attack when
// staggered").
namespace
{
    // Strikes once (an opening), then runs its attack for a step: returns
    // the output of the step after the attack ended.
    DuelTacticsOutput strikeOnce(DuelTacticsState& state, const DuelSelfView& self, const DuelTacticsSettings& settings,
        float gap = 38.0f)
    {
        DuelOpponentView recovering = calmOpponent(54.0f);
        recovering.mSinceSwing = 0.1f;
        EXPECT_GE(secondsUntilAttackWith(state, self, recovering, 3.0f, settings), 0.0f);
        DuelSelfView attacking = self;
        attacking.mAttacking = true;
        stepDuelTactics(state, attacking, calmOpponent(gap), sStep, settings);
        return stepDuelTactics(state, self, calmOpponent(gap), sStep, settings);
    }
}

TEST(RagdollCoreDuelTacticsTest, aPressChainsAttacksWhileTheFoeStaysInReach)
{
    DuelTacticsSettings settings;
    settings.mPress.mChance0 = settings.mPress.mChance100 = 1.0f;
    settings.mPress.mAttacks = 3;
    DuelTacticsState state;
    const DuelSelfView self = fighter(0.0f, 1.0f);
    DuelSelfView attacking = self;
    attacking.mAttacking = true;
    auto out = strikeOnce(state, self, settings);
    EXPECT_EQ(out.mPhase, DuelPhase::StepIn);
    EXPECT_EQ(out.mReason, "press");
    EXPECT_TRUE(out.mAttack);
    EXPECT_TRUE(out.mAttackNow); // no vanilla attack delay
    // The second press, then the third attack ends it: out it steps.
    stepDuelTactics(state, attacking, calmOpponent(38.0f), sStep, settings);
    out = stepDuelTactics(state, self, calmOpponent(38.0f), sStep, settings);
    EXPECT_EQ(out.mReason, "press");
    stepDuelTactics(state, attacking, calmOpponent(38.0f), sStep, settings);
    out = stepDuelTactics(state, self, calmOpponent(38.0f), sStep, settings);
    EXPECT_EQ(out.mPhase, DuelPhase::StepOut);
    EXPECT_FALSE(out.mAttack);
    // A foe out of reach, or a tired fighter, is not pressed.
    DuelTacticsState far;
    EXPECT_EQ(strikeOnce(far, self, settings, 90.0f).mPhase, DuelPhase::StepOut);
    DuelTacticsState spent;
    DuelSelfView tired = self;
    tired.mFatigue = 0.3f;
    EXPECT_EQ(strikeOnce(spent, tired, settings).mPhase, DuelPhase::StepOut);
    // Off (attacks 1): one attack, then the step-out.
    DuelTacticsState old;
    EXPECT_EQ(strikeOnce(old, self, DuelTacticsSettings{}).mPhase, DuelPhase::StepOut);
}

TEST(RagdollCoreDuelTacticsTest, theStepOutSettingShortensTheBackOff)
{
    const auto measureAfter = [](const DuelTacticsSettings& settings) {
        DuelTacticsState state;
        strikeOnce(state, fighter(0.0f, 1.0f), settings);
        for (float t = 0.0f; t < 3.0f; t += sStep)
            if (stepDuelTactics(state, fighter(0.0f, 1.0f), calmOpponent(60.0f), sStep, settings).mPhase
                == DuelPhase::Measure)
                return t;
        return -1.0f;
    };
    DuelTacticsSettings shorter;
    shorter.mPress.mStepOut = 0.3f;
    EXPECT_NEAR(measureAfter(shorter), 0.3f, 0.05f);
    EXPECT_NEAR(measureAfter(DuelTacticsSettings{}), 0.6f, 0.05f);
}

TEST(RagdollCoreDuelTacticsTest, aBackpedalCutsTheChargerAsItComes)
{
    DuelTacticsSettings settings = threatOn();
    settings.mPress.mBackCut0 = settings.mPress.mBackCut100 = 1.0f;
    // A timid fighter backpedals (nerve 0.1: before, no cut at all).
    const DuelSelfView timid = duellist(0.1f, 1.0f, 0.1f);
    int backCuts = 0, backpedals = 0;
    for (std::uint32_t seed = 1; seed <= 40; ++seed)
    {
        DuelTacticsState state;
        state.mSeed = (seed * 2654435761u) | 1u;
        for (int i = 0; i < 30; ++i)
            stepDuelTactics(state, timid, calmOpponent(80.0f), sStep, settings);
        DuelTacticsOutput read;
        for (int i = 0; i < 60 && read.mThreatRead.empty(); ++i)
            read = stepDuelTactics(state, timid, charger(), sStep, settings);
        if (read.mThreatRead != "backpedal")
            continue;
        ++backpedals;
        // 80 u out, closing 250: in reach of 40 + 5 + 250 x 0.45 - it cuts
        // now, walking back.
        EXPECT_TRUE(read.mAttack);
        EXPECT_TRUE(read.mAttackNow);
        EXPECT_FLOAT_EQ(read.mForward, -1.0f);
        EXPECT_FALSE(read.mGuard);
        if (read.mReason == "back cut")
            ++backCuts;
        // Its attack under way it keeps walking back.
        DuelSelfView attacking = timid;
        attacking.mAttacking = true;
        const auto during = stepDuelTactics(state, attacking, charger(), sStep, settings);
        EXPECT_EQ(during.mPhase, DuelPhase::StepIn);
        EXPECT_LT(during.mForward, 0.0f);
    }
    EXPECT_GE(backpedals, 20);
    EXPECT_EQ(backCuts, backpedals);
    // Off: the timid backpedal never strikes.
    const auto off = responsesOf(timid);
    EXPECT_GE(off.mBackpedal, 20);
}

TEST(RagdollCoreDuelTacticsTest, aFoeRunningAfterItsStepOutIsCutWalkingBack)
{
    DuelTacticsSettings settings;
    settings.mPress.mBackCut0 = settings.mPress.mBackCut100 = 1.0f;
    DuelTacticsState state;
    const DuelSelfView self = fighter(0.0f, 1.0f);
    ASSERT_EQ(strikeOnce(state, self, settings).mPhase, DuelPhase::StepOut);
    DuelOpponentView chasing = calmOpponent(120.0f);
    chasing.mClosing = 300.0f; // 120 <= 40 + 5 + 300 x 0.45
    const auto out = stepDuelTactics(state, self, chasing, sStep, settings);
    EXPECT_TRUE(out.mAttack);
    EXPECT_EQ(out.mReason, "back cut");
    EXPECT_EQ(out.mPhase, DuelPhase::StepIn);
    EXPECT_LT(out.mForward, 0.0f);
    // Off: the step-out goes on.
    DuelTacticsState old;
    strikeOnce(old, self, DuelTacticsSettings{});
    const auto plain = stepDuelTactics(old, self, chasing, sStep);
    EXPECT_FALSE(plain.mAttack);
    EXPECT_EQ(plain.mPhase, DuelPhase::StepOut);
}

TEST(RagdollCoreDuelTacticsTest, aStaggeredFighterSwingsBackOncePerStagger)
{
    DuelTacticsSettings settings;
    settings.mPress.mStaggerCut0 = settings.mPress.mStaggerCut100 = 1.0f;
    settings.mPress.mStaggerDelay = 0.15f;
    DuelTacticsState state;
    DuelSelfView self = fighter(0.0f, 1.0f);
    for (int i = 0; i < 30; ++i)
        stepDuelTactics(state, self, calmOpponent(56.0f), sStep, settings);
    self.mStaggered = true;
    float firstCut = -1.0f;
    bool readYes = false;
    for (float t = 0.0f; t < 0.5f && firstCut < 0.0f; t += sStep)
    {
        const auto out = stepDuelTactics(state, self, calmOpponent(56.0f), sStep, settings);
        readYes = readYes || out.mStaggerRead == "yes";
        if (out.mAttack)
        {
            firstCut = t;
            EXPECT_TRUE(out.mFightThrough);
            EXPECT_TRUE(out.mAttackNow);
            EXPECT_EQ(out.mReason, "stagger cut");
        }
    }
    EXPECT_TRUE(readYes);
    EXPECT_NEAR(firstCut, 0.15f, 0.03f);
    // Its attack ran: the same stagger brings no second one.
    DuelSelfView attacking = self;
    attacking.mAttacking = true;
    for (int i = 0; i < 10; ++i)
        stepDuelTactics(state, attacking, calmOpponent(56.0f), sStep, settings);
    for (int i = 0; i < 10; ++i)
        EXPECT_FALSE(stepDuelTactics(state, self, calmOpponent(56.0f), sStep, settings).mFightThrough);
    // Out of reach, or off: none.
    DuelTacticsState far;
    for (int i = 0; i < 30; ++i)
        EXPECT_FALSE(stepDuelTactics(far, self, calmOpponent(90.0f), sStep, settings).mFightThrough);
    DuelTacticsState old;
    for (int i = 0; i < 30; ++i)
        EXPECT_FALSE(stepDuelTactics(old, self, calmOpponent(56.0f), sStep).mFightThrough);
}

namespace
{
    using namespace RagdollCore;

    // R3 order 3: the opener of an exchange is learnable, the follow-ups draw.
    const AttackWeights sBroadsword{ 6, 4, 2 }; // slash, chop, thrust means
    const AttackWeights sDagger{ 4, 0, 5 };

    std::string_view followUp(std::uint32_t& seed)
    {
        seed = seed * 1664525u + 1013904223u;
        return weightedAttack(sBroadsword, static_cast<float>(seed >> 8) * (1.0f / 16777216.0f));
    }

    TEST(StrikeOpener, SameFighterOpensTheSameWayAcrossEngagementsAndSeeds)
    {
        const StrikeOpenerSettings settings;
        const std::uint32_t key = fighterKey("imperial guard", "imperial broadsword");
        const std::string_view first = openerAttack(sBroadsword, key);
        std::set<std::string> followUps;
        for (std::uint32_t engagement = 1; engagement <= 40; ++engagement)
        {
            std::uint32_t seed = engagement * 2654435761u; // the duel seed changes per engagement
            StrikeExchangeState state; // a new AiCombat package
            for (int exchange = 0; exchange < 3; ++exchange)
            {
                ASSERT_EQ(beginStrike(state, false, settings), StrikeRole::Opener);
                EXPECT_EQ(openerAttack(sBroadsword, key), first);
                for (int press = 0; press < 2; ++press)
                {
                    advanceStrikeExchange(state, 1.1f);
                    ASSERT_EQ(beginStrike(state, false, settings), StrikeRole::FollowUp);
                    followUps.insert(std::string(followUp(seed)));
                }
                EXPECT_EQ(state.mInExchange, 3);
                advanceStrikeExchange(state, 2.6f); // step out, measure, step in
            }
        }
        EXPECT_EQ(followUps.size(), 3u) << "follow-ups keep drawing every type the weapon has";
    }

    TEST(StrikeOpener, FightersDifferButNeverOpenWithWhatTheWeaponCannotDo)
    {
        std::set<std::string> openers;
        for (int i = 0; i < 64; ++i)
        {
            const std::string id = "fighter" + std::to_string(i);
            openers.insert(std::string(openerAttack(sBroadsword, fighterKey(id, "iron longsword"))));
            EXPECT_NE(openerAttack(sDagger, fighterKey(id, "iron dagger")), "chop");
        }
        EXPECT_EQ(openers.size(), 3u);
        EXPECT_EQ(fighterKey("Imperial Guard", "Imperial Broadsword"), fighterKey("imperial guard", "imperial broadsword"));
        EXPECT_NE(fighterKey("imperial guard", "iron dagger"), fighterKey("imperial guard", "iron longsword"));
    }

    TEST(StrikeOpener, AReplyIsAFollowUpAndZeroIsTodaysDraw)
    {
        StrikeOpenerSettings settings;
        EXPECT_FLOAT_EQ(settings.mExchangeGap, 2.0f);
        EXPECT_FLOAT_EQ(settings.mOpenerWindUp, 0.5f);
        EXPECT_FLOAT_EQ(settings.mOpenerMinWind, 0.3f);
        StrikeExchangeState state;
        EXPECT_EQ(beginStrike(state, true, settings), StrikeRole::FollowUp); // a riposte is not an opener
        advanceStrikeExchange(state, 5.0f);
        EXPECT_EQ(beginStrike(state, true, settings), StrikeRole::FollowUp);
        advanceStrikeExchange(state, 1.99f);
        EXPECT_EQ(beginStrike(state, false, settings), StrikeRole::FollowUp);
        advanceStrikeExchange(state, 2.0f);
        EXPECT_EQ(beginStrike(state, false, settings), StrikeRole::Opener);
        settings.mExchangeGap = 0.0f;
        StrikeExchangeState off;
        EXPECT_EQ(beginStrike(off, false, settings), StrikeRole::Free);
        advanceStrikeExchange(off, 10.0f);
        EXPECT_EQ(beginStrike(off, false, settings), StrikeRole::Free);
        EXPECT_EQ(strikeRoleName(StrikeRole::Opener), "opener");
        EXPECT_EQ(strikeRoleName(StrikeRole::FollowUp), "follow");
    }

    TEST(StrikeOpener, WeightedAttackIsTheOldDraw)
    {
        // total 12: slash up to 6/12, thrust up to 8/12, then chop
        EXPECT_EQ(weightedAttack(sBroadsword, 0.0f), "slash");
        EXPECT_EQ(weightedAttack(sBroadsword, 0.5f), "slash");
        EXPECT_EQ(weightedAttack(sBroadsword, 0.6f), "thrust");
        EXPECT_EQ(weightedAttack(sBroadsword, 0.7f), "chop");
        EXPECT_EQ(weightedAttack(sBroadsword, 1.0f), "chop");
        EXPECT_EQ(weightedAttack(AttackWeights{}, 0.5f), "thrust");
        EXPECT_EQ(weightedAttack(sDagger, 1.0f), "thrust");
    }
}

namespace
{
    using namespace RagdollCore;

    // Lead 03:36: a strike with someone in its arc waits, then takes a line away.
    TEST(StrikeAllyArc, FindsTheNearestInTheArcOnly)
    {
        const AllyArcSettings settings;
        AllyInArc ally;
        considerAllyInArc(ally, 200.0f, 0.0f, 80.0f, 100.0f, settings); // beyond 1.3 x range
        considerAllyInArc(ally, 0.0f, -90.0f, 80.0f, 100.0f, settings); // behind
        considerAllyInArc(ally, 5.0f, 120.0f, 80.0f, 100.0f, settings); // past the target
        EXPECT_FALSE(ally.mFound);
        considerAllyInArc(ally, 70.0f, 40.0f, 80.0f, 100.0f, settings); // right and ahead
        considerAllyInArc(ally, -40.0f, 30.0f, 80.0f, 100.0f, settings); // nearer, left
        ASSERT_TRUE(ally.mFound);
        EXPECT_LT(ally.mAzimuth, 0.0f);
        EXPECT_NEAR(ally.mDistance, 50.0f, 1e-3f);
    }

    TEST(StrikeAllyArc, WaitsThenStrikesAwayFromThem)
    {
        const AllyArcSettings settings;
        AllyInArc ally;
        EXPECT_EQ(allyArcAction(ally, 0.0f, settings), AllyArcAction::Clear);
        considerAllyInArc(ally, 60.0f, 50.0f, 80.0f, 100.0f, settings);
        EXPECT_EQ(allyArcAction(ally, 0.0f, settings), AllyArcAction::Wait);
        EXPECT_EQ(allyArcAction(ally, 0.59f, settings), AllyArcAction::Wait);
        EXPECT_EQ(allyArcAction(ally, 0.6f, settings), AllyArcAction::LineAway);
        // Someone on the right: the chop that comes down on the left (pi/4).
        EXPECT_NEAR(lineAwayFrom(ally.mAzimuth), 0.25f * 3.14159265f, 1e-5f);
        EXPECT_NEAR(lineAwayFrom(-0.5f), 0.75f * 3.14159265f, 1e-5f);
        EXPECT_EQ(allyArcActionName(AllyArcAction::LineAway), "line-away");
        ASSERT_TRUE(allyArcSettings().has_value()); // on by default
        EXPECT_NEAR(allyArcSettings()->mArc, 100.0f * 3.14159265f / 180.0f, 1e-4f);
    }
}

namespace
{
    using namespace RagdollCore;

    // Trial attacks2 CROWD-01: three fighters ~120 deg apart round the target;
    // an ally past the target counts only while its own strike is under way.
    TEST(StrikeAllyArc, AnAllyStrikingTheSameTargetCountsPastIt)
    {
        const AllyArcSettings settings;
        // Target 80 ahead; ally 80 from the target, 120 deg round: 120 ahead, 69 right.
        AllyInArc idle;
        considerAllyInArc(idle, 69.0f, 120.0f, 80.0f, 100.0f, settings, false);
        EXPECT_FALSE(idle.mFound);
        AllyInArc striking;
        considerAllyInArc(striking, 69.0f, 120.0f, 80.0f, 100.0f, settings, true);
        ASSERT_TRUE(striking.mFound);
        EXPECT_GT(striking.mAzimuth, 0.0f);
        // Far from the target, striking someone else: not this swing's business.
        AllyInArc far;
        considerAllyInArc(far, 60.0f, 400.0f, 80.0f, 100.0f, settings, true);
        EXPECT_FALSE(far.mFound);
    }

    // RXN2_HOLD_CAPSULE: no AI movement while the stagger plan steps.
    TEST(DuelTacticsTest, AStaggerPlanHoldsTheMoveWhenOn)
    {
        DuelTacticsOutput out;
        out.mForward = 0.8f;
        out.mStrafe = -0.5f;
        out.mRun = true;
        out.mDodgeBurst = true;
        out.mAttack = true;
        DuelTacticsOutput off = out;
        holdForStaggerPlan(off, true, false);
        EXPECT_FLOAT_EQ(off.mForward, 0.8f);
        EXPECT_TRUE(off.mRun);
        DuelTacticsOutput idle = out;
        holdForStaggerPlan(idle, false, true);
        EXPECT_FLOAT_EQ(idle.mStrafe, -0.5f);
        holdForStaggerPlan(out, true, true);
        EXPECT_EQ(out.mForward, 0.0f);
        EXPECT_EQ(out.mStrafe, 0.0f);
        EXPECT_FALSE(out.mRun);
        EXPECT_FALSE(out.mDodgeBurst);
        EXPECT_TRUE(out.mAttack); // a strike from where it stands is still allowed
    }

    // Bookmarks 3:46, 4:10, 5:37, 7:58, 10:09 (2026-12-05): an NPC pinned near
    // zero stamina breaks out of Recover after mMaxRecoverTime (or sooner when
    // pressed in melee) and attacks instead of freezing indefinitely.
    TEST(DuelTacticsTest, ExhaustedFighterWithRecoverCapDoesNotDeadlock)
    {
        DuelTacticsSettings settings = staminaOn();
        settings.mMaxRecoverTime = 1.75f;
        settings.mRecoverCooldownTime = 5.5f;
        settings.mNoPatienceBelowFatigue = 0.0f;

        DuelSelfView exhausted = fighter(1.0f, 1.0f);
        exhausted.mFatigue = 0.05f;

        // At standoff range (> strike + 25 = 65), catches breath up to 1.75 s, then fights.
        DuelTacticsState standoffState;
        standoffState.mSeed = 17;
        const auto first = stepDuelTactics(standoffState, exhausted, calmOpponent(80.0f), sStep, settings);
        EXPECT_EQ(first.mPhase, DuelPhase::Recover);

        float leftRecoverAt = -1.0f;
        for (float t = sStep; t < 2.5f; t += sStep)
        {
            const auto out = stepDuelTactics(standoffState, exhausted, calmOpponent(80.0f), sStep, settings);
            if (out.mPhase != DuelPhase::Recover)
            {
                leftRecoverAt = t;
                break;
            }
        }
        ASSERT_GT(leftRecoverAt, 1.6f);
        EXPECT_LE(leftRecoverAt, 1.85f);
        EXPECT_GT(standoffState.mRecoverCooldown, 5.0f);

        // During the cooldown, even at 5% stamina, patience still expires and triggers an attack.
        const float attackedAfter = secondsUntilAttackWith(standoffState, exhausted, calmOpponent(54.0f), 4.0f, settings);
        EXPECT_GE(attackedAfter, 0.0f);

        // Pressed inside melee reach (<= strike + 25), breaks out of Recover in ~0.55 s.
        DuelTacticsState pressedState;
        EXPECT_EQ(stepDuelTactics(pressedState, exhausted, calmOpponent(50.0f), sStep, settings).mPhase, DuelPhase::Recover);
        float pressedLeftAt = -1.0f;
        for (float t = sStep; t < 1.0f; t += sStep)
        {
            if (stepDuelTactics(pressedState, exhausted, calmOpponent(50.0f), sStep, settings).mPhase != DuelPhase::Recover)
            {
                pressedLeftAt = t;
                break;
            }
        }
        ASSERT_GT(pressedLeftAt, 0.45f);
        EXPECT_LE(pressedLeftAt, 0.65f);
    }

    // Winded / Rocked state (live gameplay): with mTiredBelow=0, a 0% fatigue
    // fighter never stalls in DuelPhase::Recover, continues swinging actively,
    // and switches off K2_AI_PRESS combo chaining into single desperate blows.
    TEST(DuelTacticsTest, WindedFighterWithDisabledTiredRecoverKeepsAttackingAndDropsCombos)
    {
        DuelTacticsSettings settings = staminaOn();
        settings.mTiredBelow = 0.0f;
        settings.mRestedAbove = 0.0f;
        settings.mStaminaPace = 0.35f;
        settings.mNoPatienceBelowFatigue = 0.0f;
        settings.mPress.mAttacks = 3;
        settings.mPress.mChance0 = 1.0f;
        settings.mPress.mChance100 = 1.0f;

        DuelSelfView winded = fighter(1.0f, 1.0f);
        winded.mFatigue = 0.0f;

        DuelTacticsState state;
        state.mSeed = 11;
        const auto first = stepDuelTactics(state, winded, calmOpponent(65.0f), sStep, settings);
        EXPECT_NE(first.mPhase, DuelPhase::Recover);

        const float attackedAt = secondsUntilAttackWith(state, winded, calmOpponent(54.0f), 3.0f, settings);
        EXPECT_GE(attackedAt, 0.0f);
        EXPECT_LT(attackedAt, 2.5f);

        // After finishing a strike at 0% fatigue, winded fighter steps out instead of chaining a press combo.
        DuelTacticsState comboState;
        comboState.mPhase = DuelPhase::StepIn;
        comboState.mStruck = true;
        comboState.mAimQuiet = 1.0f;
        winded.mAttacking = false;
        const auto afterStrike = stepDuelTactics(comboState, winded, calmOpponent(50.0f), sStep, settings);
        EXPECT_EQ(afterStrike.mPhase, DuelPhase::StepOut);
        EXPECT_NE(afterStrike.mReason, "press");
    }

    TEST(DuelTacticsTest, QuickRunCapsAtThreeBlowsWithPointEightSecondGap)
    {
        DuelTacticsSettings settings;
        settings.mPress.mAttacks = 5;
        settings.mPress.mChance0 = 1.0f;
        settings.mPress.mChance100 = 1.0f;

        DuelSelfView apex = fighter(1.0f, 1.0f);
        apex.mThreatRank = 1.0f;
        apex.mThreatApex = 1.0f;
        apex.mAttackSkill = 1.0f;

        DuelOpponentView close = calmOpponent(30.0f);
        DuelTacticsState state;
        state.mPhase = DuelPhase::StepIn;
        state.mSeed = 99;

        int presses = 0;
        for (int blow = 0; blow < 6; ++blow)
        {
            state.mStruck = true;
            apex.mAttacking = false;
            const auto out = stepDuelTactics(state, apex, close, sStep, settings);
            if (out.mPhase == DuelPhase::StepIn && out.mAttackNow)
                ++presses;
            else
                break;
        }
        // At most 2 follow-up presses after blow 1 -> 3 total blows in one quick run.
        EXPECT_LE(presses, 2);
        EXPECT_EQ(state.mPhase, DuelPhase::StepOut);
        EXPECT_GE(state.mBurstCooldown, 0.79f);

        // No new attack starts during the 0.8 s burst pause.
        for (float t = 0.0f; t < 0.75f; t += sStep)
        {
            const auto out = stepDuelTactics(state, apex, close, sStep, settings);
            EXPECT_FALSE(out.mAttack);
            EXPECT_FALSE(out.mAttackNow);
        }
    }

    TEST(DuelTacticsTest, GetUpRestHoldsWithoutAttackAndAllowsOnlyGetUpStrike)
    {
        DuelTacticsSettings settings;
        settings.mGetUpRest = 1.2f;

        DuelSelfView self = fighter(1.0f, 1.0f);
        self.mSinceDown = 0.2f;
        self.mGetUpStrike = false;

        DuelOpponentView close = calmOpponent(30.0f);
        close.mSinceSwing = 0.1f; // open opponent, but not attacking us

        // Without mGetUpStrike, mGetUpRest holds the fighter steady (no attack, no forward press).
        DuelTacticsState restState;
        restState.mPhase = DuelPhase::StepIn;
        const auto rested = stepDuelTactics(restState, self, close, sStep, settings);
        EXPECT_FALSE(rested.mAttack);
        EXPECT_LE(rested.mForward, 0.0f);
        EXPECT_FALSE(rested.mRun);
        EXPECT_EQ(rested.mReason, "steadying");

        // With mGetUpStrike set (the sole exception), one ordinary attack launches cleanly.
        self.mGetUpStrike = true;
        DuelTacticsState reactState;
        reactState.mPhase = DuelPhase::Measure;
        const auto struck = stepDuelTactics(reactState, self, close, sStep, settings);
        EXPECT_TRUE(struck.mAttack);
        EXPECT_TRUE(struck.mAttackNow);
        EXPECT_FALSE(struck.mRiposte); // normal visible wind-up, not shortened riposte
        EXPECT_EQ(struck.mReason, "getup strike");
    }
}
