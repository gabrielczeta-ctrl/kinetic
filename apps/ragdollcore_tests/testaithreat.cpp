#include <gtest/gtest.h>

#include <ragdollcore/aithreat.hpp>
#include <ragdollcore/cutwheel.hpp>
#include <ragdollcore/duelread.hpp>
#include <ragdollcore/dueltactics.hpp>
#include <ragdollcore/reactioncontroller.hpp>
#include <ragdollcore/wheelplanner.hpp>

#include <cmath>
#include <numbers>

namespace
{
    using namespace RagdollCore;

    constexpr float sPi = std::numbers::pi_v<float>;
    constexpr float sU = sReactionUnitsPerMetre;

    TEST(AiThreatTest, ThreatRankCurveAndLowSkillCap)
    {
        // Level <= 5 is always 0, even at high weapon skill.
        EXPECT_FLOAT_EQ(threatRank(1.0f, 100.0f), 0.0f);
        EXPECT_FLOAT_EQ(threatRank(3.0f, 25.0f), 0.0f);
        EXPECT_FLOAT_EQ(threatRank(5.0f, 95.0f), 0.0f);

        // Level >= 30 with skill >= 80 reaches full rank 1.
        EXPECT_FLOAT_EQ(threatRank(30.0f, 80.0f), 1.0f);
        EXPECT_FLOAT_EQ(threatRank(35.0f, 90.0f), 1.0f);

        // Smooth and strictly increasing across intermediate levels and skills.
        float prevLevel = threatRank(5.0f, 80.0f);
        for (int lvl = 8; lvl <= 30; lvl += 4)
        {
            const float cur = threatRank(static_cast<float>(lvl), 80.0f);
            EXPECT_GT(cur, prevLevel);
            prevLevel = cur;
        }
        float prevSkill = threatRank(30.0f, 15.0f);
        for (int sk = 25; sk <= 80; sk += 11)
        {
            const float cur = threatRank(30.0f, static_cast<float>(sk));
            EXPECT_GT(cur, prevSkill);
            prevSkill = cur;
        }

        // Low weapon skill stays <= 0.35 at any level.
        EXPECT_LE(threatRank(30.0f, 10.0f), 0.35f);
        EXPECT_LE(threatRank(50.0f, 25.0f), 0.35f);
        EXPECT_LE(threatRank(100.0f, 35.0f), 0.35f);
    }

    TEST(AiThreatTest, WeakAndApexLadderEndsSharpenBehaviorWithoutInflatingDamage)
    {
        // Weak end: level <= 5 or low weapon skill (<= 25) is full weak (1.0);
        // middle (level 15, skill 55) and strong (level 35, skill 90) are 0.
        EXPECT_FLOAT_EQ(weakFighterFactor(3.0f, 25.0f), 1.0f);
        EXPECT_FLOAT_EQ(weakFighterFactor(5.0f, 50.0f), 1.0f);
        EXPECT_FLOAT_EQ(weakFighterFactor(20.0f, 20.0f), 1.0f);
        EXPECT_FLOAT_EQ(weakFighterFactor(15.0f, 55.0f), 0.0f);
        EXPECT_FLOAT_EQ(weakFighterFactor(35.0f, 90.0f), 0.0f);

        // Weak strike plan gives readable wind-up, chamber tell, and longer post-swing opening without full power.
        ThreatStrikePlanInput weakPlanIn;
        weakPlanIn.mRank = 0.0f;
        weakPlanIn.mWeakFactor = 1.0f;
        const auto weakPlan = planThreatStrike(weakPlanIn);
        EXPECT_FALSE(weakPlan.mFullWindUp);
        EXPECT_GT(weakPlan.mWindScale, 1.15f);
        EXPECT_GT(weakPlan.mChamberHoldScale, 1.15f);
        EXPECT_GT(weakPlan.mCutTimeScale, 1.05f);
        EXPECT_GT(weakPlan.mReleaseHoldScale, 1.10f);

        // Apex trims post-swing release hold further than rank 1.0 alone, while never
        // dropping below player parity in attackPace.
        ThreatStrikePlanInput strongPlanIn;
        strongPlanIn.mRank = 1.0f;
        strongPlanIn.mApex = 0.0f;
        ThreatStrikePlanInput apexPlanIn = strongPlanIn;
        apexPlanIn.mApex = 1.0f;
        const auto strongPlan = planThreatStrike(strongPlanIn);
        const auto apexPlan = planThreatStrike(apexPlanIn);
        EXPECT_LT(strongPlan.mReleaseHoldScale, 1.0f);
        EXPECT_LT(apexPlan.mReleaseHoldScale, strongPlan.mReleaseHoldScale);
        PaceInput pWeak;
        pWeak.mPlayer = false;
        pWeak.mSkill = 25.0f;
        pWeak.mNpcReleaseHoldScale = weakPlan.mReleaseHoldScale;
        PaceInput pStrong = pWeak;
        pStrong.mSkill = 90.0f;
        pStrong.mNpcReleaseHoldScale = strongPlan.mReleaseHoldScale;
        PaceInput pApex = pStrong;
        pApex.mNpcReleaseHoldScale = apexPlan.mReleaseHoldScale;
        EXPECT_GT(attackPace(pWeak).mReleaseHold, attackPace(pStrong).mReleaseHold);
        EXPECT_GT(attackPace(pStrong).mReleaseHold, attackPace(pApex).mReleaseHold);
        EXPECT_GE(attackPace(pApex).mReleaseHold, 0.30f);

        // Apex end: 0 up to level 30, rises smoothly to 1 at level 50 / skill 90+,
        // stays 0 for low-skill level 50 actors.
        EXPECT_FLOAT_EQ(threatApex(30.0f, 90.0f), 0.0f);
        EXPECT_GT(threatApex(35.0f, 90.0f), 0.0f);
        EXPECT_LT(threatApex(35.0f, 90.0f), threatApex(42.0f, 90.0f));
        EXPECT_FLOAT_EQ(threatApex(50.0f, 90.0f), 1.0f);
        EXPECT_FLOAT_EQ(threatApex(50.0f, 40.0f), 0.0f);

        // Apex sharpens guard reading and riposte beyond rank 1.0.
        ThreatGuardInput g30;
        g30.mRank = 1.0f;
        g30.mApex = 0.0f;
        g30.mBaseChance = 0.5f;
        g30.mLineHits = 1.0f;
        g30.mWeaponSkill = 90.0f;
        g30.mBlockSkill = 75.0f;
        ThreatGuardInput g50 = g30;
        g50.mApex = 1.0f;
        const auto adj30 = threatGuardAdjust(g30);
        const auto adj50 = threatGuardAdjust(g50);
        EXPECT_GT(adj50.mChance, adj30.mChance);
        EXPECT_LT(adj50.mRaiseDelay, adj30.mRaiseDelay);
        EXPECT_LT(adj50.mCooldown, adj30.mCooldown);
        EXPECT_LT(adj50.mReadErrorScale, adj30.mReadErrorScale);
        EXPECT_LT(adj50.mWindNotice, adj30.mWindNotice);
        EXPECT_GT(threatRiposteChance(1.0f, 0.45f, 1.0f), threatRiposteChance(1.0f, 0.45f, 0.0f));

        // Weak fighters stick to single blows (no immediate press chain);
        // apex fighters step out faster and chain sharper.
        DuelTacticsSettings settings;
        settings.mPress.mChance0 = 0.8f;
        settings.mPress.mChance100 = 0.9f;
        settings.mPress.mAttacks = 3;
        DuelSelfView weakSelf;
        weakSelf.mReach = 40.0f;
        weakSelf.mWeakFactor = 1.0f;
        weakSelf.mAttacking = false;
        DuelOpponentView opp;
        opp.mDistance = 30.0f;
        opp.mReach = 40.0f;
        DuelTacticsState st;
        st.mPhase = DuelPhase::StepIn;
        st.mStruck = true;
        st.mSeed = 12345u;
        const auto outWeak = stepDuelTactics(st, weakSelf, opp, 1.0f / 60.0f, settings);
        EXPECT_EQ(outWeak.mPhase, DuelPhase::StepOut);
        EXPECT_FALSE(outWeak.mAttackNow);
    }

    TEST(AiThreatTest, ReachAndBalanceHoldStepInFirst)
    {
        DuelTacticsSettings settings;
        settings.mAim = true;
        settings.mAimLead = 0.45f;
        settings.mAimHoldShare = 1.0f;
        settings.mAimDepth = 30.0f;
        settings.mAimGrace = 0.3f;

        auto makeStateInStepIn = [] {
            DuelTacticsState st;
            st.mPhase = DuelPhase::StepIn;
            return st;
        };

        // 1) Off balance: rank 0 attacks anyway; rank 1 holds to steady first.
        {
            DuelSelfView lowSelf;
            lowSelf.mReach = 40.0f;
            lowSelf.mThreatRank = 0.0f;
            lowSelf.mOffBalance = true;
            DuelOpponentView opp;
            opp.mDistance = 24.0f;
            opp.mReach = 40.0f;

            DuelTacticsState sLow = makeStateInStepIn();
            const auto outLow = stepDuelTactics(sLow, lowSelf, opp, 1.0f / 60.0f, settings);
            EXPECT_TRUE(outLow.mAttack);

            DuelSelfView highSelf = lowSelf;
            highSelf.mThreatRank = 1.0f;
            DuelTacticsState sHigh = makeStateInStepIn();
            const auto outHigh = stepDuelTactics(sHigh, highSelf, opp, 1.0f / 60.0f, settings);
            EXPECT_FALSE(outHigh.mAttack);
            EXPECT_EQ(outHigh.mReason, "balancing");
        }

        // 2) Out of contact reach (or retreating player): rank 0 swings early under AI_AIM,
        // rank 1 holds and steps in first, then swings once within contact reach.
        {
            DuelSelfView lowSelf;
            lowSelf.mReach = 40.0f;
            lowSelf.mThreatRank = 0.0f;
            DuelOpponentView retreatingOpp;
            retreatingOpp.mDistance = 42.0f;
            retreatingOpp.mReach = 40.0f;
            retreatingOpp.mClosing = -90.0f;

            DuelTacticsState sLow = makeStateInStepIn();
            const auto outLow = stepDuelTactics(sLow, lowSelf, retreatingOpp, 1.0f / 60.0f, settings);
            EXPECT_TRUE(outLow.mAttack); // legacy AI_AIM ignored negative closing

            DuelSelfView highSelf = lowSelf;
            highSelf.mThreatRank = 1.0f;
            highSelf.mOwnClosing = 90.0f;
            DuelTacticsState sHigh = makeStateInStepIn();
            const auto outFar = stepDuelTactics(sHigh, highSelf, retreatingOpp, 1.0f / 60.0f, settings);
            EXPECT_FALSE(outFar.mAttack);
            EXPECT_FLOAT_EQ(outFar.mForward, 1.0f);

            DuelOpponentView closeOpp = retreatingOpp;
            closeOpp.mDistance = 24.0f;
            closeOpp.mClosing = 0.0f;
            const auto outClose = stepDuelTactics(sHigh, highSelf, closeOpp, 1.0f / 60.0f, settings);
            EXPECT_TRUE(outClose.mAttack);
        }

        // 3) Aim lead: 0 at rank 0, scales smoothly by remaining time-to-contact at rank 1.
        EXPECT_FLOAT_EQ(threatAimLeadSeconds(0.0f, true, 0.2f, false, 0.0f, 0.30f, 0.10f, 0.16f), 0.0f);
        const float windLead = threatAimLeadSeconds(1.0f, true, 0.2f, false, 0.0f, 0.30f, 0.10f, 0.16f);
        const float cutLead = threatAimLeadSeconds(1.0f, false, 1.0f, true, 0.2f, 0.30f, 0.10f, 0.16f);
        EXPECT_GT(windLead, 0.30f);
        EXPECT_GT(cutLead, 0.02f);
        EXPECT_LT(cutLead, windLead);
    }

    TEST(AiThreatTest, NerveGlancingDoesNotInterruptSolidDoes)
    {
        // Glancing limb tap (4.8 u/s COM dv, 3.0 m/s hand dv -> Flinch).
        Blow handBlow;
        handBlow.mId = 1;
        handBlow.mAttacker = 9;
        handBlow.mRegion = AnatomicalRegion::RightHand;
        handBlow.mDirection = JPH::Vec3(0.0f, -1.0f, 0.0f);

        BlowDisturbance glancing;
        glancing.mComVelocityChange = JPH::Vec3(0.0f, -4.8f, 0.0f);
        glancing.mPartVelocityChange = 3.0f * sU;
        glancing.mBodyMass = 75.0f;

        ReactionVictim windVictim;
        windVictim.mAttacking = true;
        windVictim.mCutting = false;
        windVictim.mWindShare = 0.20f;
        windVictim.mFatigue = 1.0f;

        // Rank 0 (legacy): glancing hand tap interrupts early wind-up.
        {
            ReactionController ctrl;
            windVictim.mThreatRank = 0.0f;
            const auto ev = ctrl.onBlow(handBlow, glancing, windVictim);
            EXPECT_EQ(ev.mTier, ReactionTier::Flinch);
            EXPECT_TRUE(ev.mInterrupt);
        }

        // Rank 1: glancing hand tap does NOT interrupt wind-up or cut.
        {
            ReactionController ctrl;
            windVictim.mThreatRank = 1.0f;
            const auto evWind = ctrl.onBlow(handBlow, glancing, windVictim);
            EXPECT_FALSE(evWind.mInterrupt);

            ctrl.reset();
            ReactionVictim cutVictim = windVictim;
            cutVictim.mCutting = true;
            const auto evCut = ctrl.onBlow(handBlow, glancing, cutVictim);
            EXPECT_FALSE(evCut.mInterrupt);
        }

        // Solid/heavy blow (Stagger, 1.0 m/s COM dv) STILL interrupts rank 1 in wind-up and cut!
        Blow chestBlow = handBlow;
        chestBlow.mId = 2;
        chestBlow.mRegion = AnatomicalRegion::Chest;

        BlowDisturbance heavy;
        heavy.mComVelocityChange = JPH::Vec3(0.0f, -1.0f * sU, 0.0f);
        heavy.mPartVelocityChange = 4.0f * sU;
        heavy.mBodyMass = 75.0f;
        heavy.mContinuous = true;

        {
            ReactionController ctrl;
            windVictim.mThreatRank = 1.0f;
            const auto evWind = ctrl.onBlow(chestBlow, heavy, windVictim);
            EXPECT_EQ(evWind.mTier, ReactionTier::Stagger);
            EXPECT_TRUE(evWind.mInterrupt);

            ctrl.reset();
            ReactionVictim cutVictim = windVictim;
            cutVictim.mCutting = true;
            const auto evCut = ctrl.onBlow(chestBlow, heavy, cutVictim);
            EXPECT_EQ(evCut.mTier, ReactionTier::Stagger);
            EXPECT_TRUE(evCut.mInterrupt);
        }
    }

    TEST(AiThreatTest, PowerFullWindUpOnOpeningsQuickOtherwise)
    {
        // Rank 0 preserves legacy defaults exactly.
        ThreatStrikePlanInput lowIn;
        lowIn.mRank = 0.0f;
        lowIn.mOpponentOffBalance = true;
        const auto lowPlan = planThreatStrike(lowIn);
        EXPECT_FALSE(lowPlan.mFullWindUp);
        EXPECT_FLOAT_EQ(lowPlan.mAiStrength, 0.05f);
        EXPECT_FLOAT_EQ(lowPlan.mWindScale, 1.0f);
        EXPECT_FLOAT_EQ(lowPlan.mCutTimeScale, 1.0f);

        // Rank 1 on opening -> fuller wind-up & faster cut.
        ThreatStrikePlanInput openIn;
        openIn.mRank = 1.0f;
        openIn.mOpponentRecovering = true;
        const auto fullPlan = planThreatStrike(openIn);
        EXPECT_TRUE(fullPlan.mFullWindUp);
        EXPECT_GT(fullPlan.mWindScale, 1.0f);
        EXPECT_LT(fullPlan.mCutTimeScale, 1.0f);

        // Not every blow a full one: after one full swing, follow-up is quick.
        openIn.mConsecutiveFull = 1;
        const auto followPlan = planThreatStrike(openIn);
        EXPECT_FALSE(followPlan.mFullWindUp);
        EXPECT_LT(followPlan.mWindScale, 1.0f);

        // Neutral exchange -> quick cut.
        ThreatStrikePlanInput neutralIn;
        neutralIn.mRank = 1.0f;
        const auto quickPlan = planThreatStrike(neutralIn);
        EXPECT_FALSE(quickPlan.mFullWindUp);
        EXPECT_LT(quickPlan.mWindScale, 1.0f);
        EXPECT_LT(quickPlan.mMinWindCap, 1.0f);

        // Verify attackPace reflects full vs quick timing.
        PaceInput pFull;
        pFull.mPlayer = false;
        pFull.mWeight = 20.0f;
        pFull.mSkill = 90.0f;
        pFull.mNpcWindScale = fullPlan.mWindScale;
        pFull.mNpcChamberHoldScale = fullPlan.mChamberHoldScale;
        pFull.mNpcCutTimeScale = fullPlan.mCutTimeScale;

        PaceInput pQuick = pFull;
        pQuick.mNpcWindScale = quickPlan.mWindScale;
        pQuick.mNpcChamberHoldScale = quickPlan.mChamberHoldScale;
        pQuick.mNpcCutTimeScale = quickPlan.mCutTimeScale;

        const Pace paceFull = attackPace(pFull);
        const Pace paceQuick = attackPace(pQuick);
        EXPECT_GT(paceFull.mWind, paceQuick.mWind);
        EXPECT_LT(paceFull.mCut, paceQuick.mCut);
    }

    TEST(AiThreatTest, ReadingGuardRiposteAndNeverSwingIntoGuardTwice)
    {
        // Guard: high rank reads repeated lines sooner and with smaller angular error.
        ThreatGuardInput gLow;
        gLow.mRank = 0.0f;
        gLow.mBaseChance = 0.25f;
        gLow.mLineHits = 2.0f;
        gLow.mWeaponSkill = 90.0f;
        gLow.mBlockSkill = 25.0f;
        const auto adjLow = threatGuardAdjust(gLow);
        EXPECT_FLOAT_EQ(adjLow.mChance, 0.25f);
        EXPECT_FLOAT_EQ(adjLow.mRaiseDelay, 0.12f);
        EXPECT_FLOAT_EQ(adjLow.mWindNotice, 0.50f);

        ThreatGuardInput gHigh = gLow;
        gHigh.mRank = 1.0f;
        const auto adjHigh = threatGuardAdjust(gHigh);
        EXPECT_GT(adjHigh.mChance, 0.80f);
        EXPECT_LT(adjHigh.mRaiseDelay, 0.05f);
        EXPECT_LT(adjHigh.mWindNotice, 0.30f);
        EXPECT_LT(adjHigh.mReadErrorScale, 0.50f);

        // Riposte: rank 1 answers won parries reliably vs rank 0 base.
        EXPECT_FLOAT_EQ(threatRiposteChance(0.0f, 0.45f), 0.45f);
        EXPECT_GE(threatRiposteChance(1.0f, 0.45f), 0.90f);

        // Raised guard counter: after being guarded once, never repeats into the raised guard.
        ThreatGuardCounterInput cIn;
        cIn.mRank = 1.0f;
        cIn.mFoeGuarding = true;
        cIn.mFoeGuardZone = static_cast<int>(GuardRead::High);
        cIn.mLastStrikeGuarded = true;
        cIn.mLastGuardedAngle = 0.5f * sPi; // overhead chop
        cIn.mPlannedAngle = 0.5f * sPi;
        cIn.mDistance = 95.0f; // out of shove range -> must pick thrust or other side
        cIn.mRoll = 0.4f;
        const auto cThrust = threatCounterRaisedGuard(cIn);
        EXPECT_EQ(cThrust.mAction, ThreatGuardCounter::Thrust);
        EXPECT_NEAR(cThrust.mAngle, 1.5f * sPi, 1e-3f);

        cIn.mRoll = 0.85f;
        const auto cOther = threatCounterRaisedGuard(cIn);
        EXPECT_TRUE(cOther.mAction == ThreatGuardCounter::OtherSide || cOther.mAction == ThreatGuardCounter::Thrust);
        EXPECT_GT(std::abs(cOther.mAngle - cIn.mLastGuardedAngle), 0.5f);

        // Close range against middle guard after being guarded -> shove!
        cIn.mFoeGuardZone = static_cast<int>(GuardRead::Middle);
        cIn.mDistance = 68.0f;
        cIn.mSinceShove = 3.0f;
        cIn.mFatigue = 0.8f;
        const auto cShove = threatCounterRaisedGuard(cIn);
        EXPECT_EQ(cShove.mAction, ThreatGuardCounter::Shove);

        // Rank 0 never overrides the planned angle.
        cIn.mRank = 0.0f;
        const auto cLow = threatCounterRaisedGuard(cIn);
        EXPECT_EQ(cLow.mAction, ThreatGuardCounter::Keep);
        EXPECT_FLOAT_EQ(cLow.mAngle, cIn.mPlannedAngle);
    }

    TEST(AiThreatTest, BlockRecoveryAndComboReachAndThreatStepInPlacement)
    {
        // 1) WheelPlanner distinguishes block recovery from attack recovery, lets an NPC
        // click directly out of block recovery, and cancels blind out-of-reach combo hits.
        WheelPlanner planner;
        WheelStriker striker;
        striker.mLines = &weaponLines();
        striker.mTip = 60.0f;
        WheelActor actor;
        actor.mPlayer = false;
        actor.mSkill = 95.0f;
        actor.mResponse = 1.5f;
        actor.mComboSecond = 1.0f;
        actor.mComboThird = 1.0f;
        WheelHooks hooks;
        hooks.mClickLine = [] { return 0.5f * sPi; };
        WheelInput in;
        in.mDt = 1.0f / 60.0f;
        in.mArmLength = 55.0f;
        WheelEvents ev;

        // Raise and lower block -> Recover with recoveringFromBlock() == true.
        in.mBlocking = true;
        planner.step(in, striker, actor, hooks, nullptr, ev);
        in.mBlocking = false;
        planner.step(in, striker, actor, hooks, nullptr, ev);
        EXPECT_EQ(planner.stage(), WheelStage::Recover);
        EXPECT_TRUE(planner.recoveringFromBlock());

        // NPC click out of block recovery starts Wind immediately instead of waiting out Recover.
        in.mNativeStarted = true;
        planner.step(in, striker, actor, hooks, nullptr, ev);
        EXPECT_EQ(planner.stage(), WheelStage::Wind);
        EXPECT_FALSE(planner.recoveringFromBlock());

        // Advance until the first cut finishes with a foe far out of reach (220 u away):
        // remaining combo hits must be dropped instead of swinging blindly at empty air.
        in.mNativeStarted = false;
        WheelAimInput farAim;
        farAim.mPlayer = false;
        farAim.mArmLength = 55.0f;
        farAim.mFoe = JPH::Vec3(0.0f, 220.0f, 0.0f);
        bool sawChained = false;
        for (int i = 0; i < 120; ++i)
        {
            planner.step(in, striker, actor, hooks, &farAim, ev);
            if (ev.mChained)
                sawChained = true;
        }
        EXPECT_FALSE(sawChained);
        EXPECT_EQ(planner.comboLeft(), 0);

        // 1b) Low-skill NPC (skill 25, combo 0) never queues a phantom second swing
        // via mWaitRecover when mHeld pulses during a committed attack.
        WheelPlanner weakPlanner;
        WheelActor weakActor = actor;
        weakActor.mSkill = 25.0f;
        weakActor.mComboSecond = 0.0f;
        weakActor.mComboThird = 0.0f;
        WheelInput weakIn;
        weakIn.mDt = 1.0f / 60.0f;
        weakIn.mArmLength = 55.0f;
        weakIn.mNativeStarted = true;
        weakIn.mHeld = false;
        int weakClicks = 0;
        weakPlanner.step(weakIn, striker, weakActor, hooks, nullptr, ev);
        weakClicks += ev.mClick ? 1 : 0;
        weakIn.mNativeStarted = false;
        for (int i = 0; i < 30; ++i)
        {
            weakPlanner.step(weakIn, striker, weakActor, hooks, nullptr, ev);
            weakClicks += ev.mClick ? 1 : 0;
        }
        weakIn.mHeld = true;
        weakPlanner.step(weakIn, striker, weakActor, hooks, nullptr, ev);
        weakClicks += ev.mClick ? 1 : 0;
        weakIn.mHeld = false;
        for (int i = 0; i < 180; ++i)
        {
            weakPlanner.step(weakIn, striker, weakActor, hooks, nullptr, ev);
            weakClicks += ev.mClick ? 1 : 0;
        }
        EXPECT_EQ(weakClicks, 1);

        // 2) High-rank StepIn does not abort to dodge-jump away, and K2_AI_ARRIVE does not
        // shut off run while chasing a retreating foe.
        DuelTacticsSettings settings;
        settings.mDodgeRead = 25.0f;
        settings.mArriveDecel = 900.0f;
        DuelSelfView strong;
        strong.mReach = 37.0f;
        strong.mThreatRank = 1.0f;
        strong.mFootwork = 0.9f;
        strong.mOwnClosing = 260.0f;
        DuelOpponentView swingingRetreating;
        swingingRetreating.mDistance = 80.0f;
        swingingRetreating.mReach = 40.0f;
        swingingRetreating.mWindingUp = true;
        swingingRetreating.mClosing = -180.0f;
        DuelTacticsState st;
        st.mPhase = DuelPhase::StepIn;
        st.mThreatTime = 1.0f;
        const auto out = stepDuelTactics(st, strong, swingingRetreating, 1.0f / 60.0f, settings);
        EXPECT_FALSE(out.mDodgeBurst);
        EXPECT_TRUE(out.mRun);
        EXPECT_GT(out.mForward, 0.9f);
    }

    TEST(AiThreatTest, GetUpReactChanceMatchesRankCurve)
    {
        // Weak (L3/25), middle (L15/55), strong (L35/90), level 50 (L50/95).
        const float weak = getUpReactChance(threatRank(3.0f, 25.0f), threatApex(3.0f, 25.0f));
        const float mid = getUpReactChance(threatRank(15.0f, 55.0f), threatApex(15.0f, 55.0f));
        const float strong = getUpReactChance(threatRank(35.0f, 90.0f), threatApex(35.0f, 90.0f));
        const float master = getUpReactChance(threatRank(50.0f, 95.0f), threatApex(50.0f, 95.0f));

        EXPECT_NEAR(weak, 0.15f, 0.02f);
        EXPECT_NEAR(mid, 0.45f, 0.03f);
        EXPECT_NEAR(strong, 0.75f, 0.03f);
        EXPECT_NEAR(master, 0.85f, 0.02f);
        EXPECT_LT(weak, mid);
        EXPECT_LT(mid, strong);
        EXPECT_LT(strong, master);
    }

    TEST(AiThreatTest, FullGetUpRollNeedsBothAcrobaticsAndAgility)
    {
        EXPECT_FALSE(fullGetUpRollUnlocked(34.0f, 50.0f));
        EXPECT_FALSE(fullGetUpRollUnlocked(90.0f, 50.0f));
        EXPECT_FALSE(fullGetUpRollUnlocked(50.0f, 90.0f));
        EXPECT_TRUE(fullGetUpRollUnlocked(70.0f, 70.0f));
    }

    TEST(AiThreatTest, GetUpRollPreferenceDiffersByStatsAndFallsBack)
    {
        GetUpReactionInput lightAcrobat;
        lightAcrobat.mThreatRank = 1.0f;
        lightAcrobat.mAcrobatics = 80.0f;
        lightAcrobat.mAgility = 85.0f;
        lightAcrobat.mSpeed = 80.0f;
        lightAcrobat.mStrength = 45.0f;
        lightAcrobat.mEncumbranceRatio = 0.10f;
        lightAcrobat.mFatigueRatio = 0.90f;
        lightAcrobat.mHasShield = false;
        lightAcrobat.mCanRoll = true;
        lightAcrobat.mCanStrike = true;

        GetUpReactionInput heavyKnight = lightAcrobat;
        heavyKnight.mAcrobatics = 20.0f;
        heavyKnight.mAgility = 45.0f;
        heavyKnight.mSpeed = 40.0f;
        heavyKnight.mStrength = 90.0f;
        heavyKnight.mEncumbranceRatio = 0.80f;
        heavyKnight.mHasShield = true;

        GetUpReactionInput tiredFighter = lightAcrobat;
        tiredFighter.mFatigueRatio = 0.15f;

        const float pLight = getUpRollPreference(lightAcrobat);
        const float pHeavy = getUpRollPreference(heavyKnight);
        const float pTired = getUpRollPreference(tiredFighter);
        EXPECT_GT(pLight, 0.65f);
        EXPECT_LT(pHeavy, 0.30f);
        EXPECT_LT(pTired, pLight - 0.30f);

        // Fallback: cannot roll -> strike back; cannot strike -> roll; neither -> nothing.
        GetUpReactionInput fallback = lightAcrobat;
        fallback.mReactDraw = 0.05f;
        fallback.mChoiceDraw = 0.05f;
        fallback.mCanRoll = false;
        fallback.mCanStrike = true;
        EXPECT_EQ(decideGetUpReaction(fallback).mAction, GetUpReaction::StrikeBack);

        fallback.mChoiceDraw = 0.99f;
        fallback.mCanRoll = true;
        fallback.mCanStrike = false;
        EXPECT_EQ(decideGetUpReaction(fallback).mAction, GetUpReaction::Roll);

        fallback.mCanRoll = false;
        fallback.mCanStrike = false;
        EXPECT_EQ(decideGetUpReaction(fallback).mAction, GetUpReaction::Nothing);

        // Above reactChance -> takes the hit (nothing).
        fallback.mCanRoll = true;
        fallback.mCanStrike = true;
        fallback.mThreatRank = 0.0f;
        fallback.mReactDraw = 0.20f;
        EXPECT_EQ(decideGetUpReaction(fallback).mAction, GetUpReaction::Nothing);
    }

    TEST(AiThreatTest, FastInterceptStartsAt400AndRateLimitsToTwoSeconds)
    {
        // Ordinary running speeds (<= 400 u/s) get zero fast-closing reach credit.
        ThreatReachInput baseIn;
        baseIn.mRank = 1.0f;
        baseIn.mDistance = 120.0f;
        baseIn.mStrikeReach = 40.0f;
        baseIn.mTimeToContact = 0.45f;
        baseIn.mOpponentClosing = 100.0f;
        const float gapAt100 = predictedContactGap(baseIn);

        ThreatReachInput ordinaryRun = baseIn;
        ordinaryRun.mOpponentClosing = 340.0f;
        EXPECT_FLOAT_EQ(predictedContactGap(ordinaryRun), gapAt100);
        EXPECT_FALSE(threatWithinContactReach(ordinaryRun, 14.0f));

        ThreatReachInput at400 = baseIn;
        at400.mOpponentClosing = 400.0f;
        EXPECT_FLOAT_EQ(predictedContactGap(at400), gapAt100);
        EXPECT_FALSE(threatWithinContactReach(at400, 14.0f));

        // 500 u/s sprinter gets reach credit and triggers an intercept cut.
        ThreatReachInput fast500 = baseIn;
        fast500.mOpponentClosing = 500.0f;
        EXPECT_LT(predictedContactGap(fast500), gapAt100 - 80.0f);
        EXPECT_TRUE(threatWithinContactReach(fast500, 14.0f));

        // Duel tactics intercept: silent at 350 and 400 u/s, fires at 500 u/s,
        // and rate-limits to at most once every 2.0 s.
        DuelTacticsSettings settings;
        DuelSelfView master;
        master.mReach = 40.0f;
        master.mThreatRank = 1.0f;
        master.mStrikeLead = 0.45f;

        DuelOpponentView opp350;
        opp350.mDistance = 120.0f;
        opp350.mReach = 40.0f;
        opp350.mClosing = 350.0f;
        DuelTacticsState st350;
        st350.mPhase = DuelPhase::Measure;
        const auto out350 = stepDuelTactics(st350, master, opp350, 1.0f / 60.0f, settings);
        EXPECT_NE(out350.mReason, "intercept");
        EXPECT_FALSE(out350.mAttackNow);

        DuelOpponentView opp500 = opp350;
        opp500.mClosing = 500.0f;
        DuelTacticsState st500;
        st500.mPhase = DuelPhase::Measure;
        const auto outFirst = stepDuelTactics(st500, master, opp500, 1.0f / 60.0f, settings);
        EXPECT_EQ(outFirst.mReason, "intercept");
        EXPECT_TRUE(outFirst.mAttack);
        EXPECT_TRUE(outFirst.mAttackNow);
        EXPECT_FLOAT_EQ(outFirst.mForward, 0.0f);

        // Immediately after (and 1.5 s later): intercept cooldown blocks a second intercept.
        st500.mPhase = DuelPhase::Measure;
        const auto outEarly = stepDuelTactics(st500, master, opp500, 1.5f, settings);
        EXPECT_NE(outEarly.mReason, "intercept");
        EXPECT_FALSE(outEarly.mAttackNow);

        // Once 2.0 s total has elapsed: intercept is allowed again.
        st500.mPhase = DuelPhase::Measure;
        const auto outAgain = stepDuelTactics(st500, master, opp500, 0.6f, settings);
        EXPECT_EQ(outAgain.mReason, "intercept");
        EXPECT_TRUE(outAgain.mAttackNow);

        // Duel re-entry (e.g. fast target moved > 120 u or target switched) must
        // preserve mInterceptCooldown unconditionally without resetting it.
        st500.mInterceptCooldown = std::max(0.0f, st500.mInterceptCooldown - 0.5f);
        resetDuelTacticsState(st500);
        EXPECT_NEAR(st500.mInterceptCooldown, 1.5f, 1e-4f);
        st500.mPhase = DuelPhase::Measure;
        const auto outReentryBlocked = stepDuelTactics(st500, master, opp500, 1.0f, settings);
        EXPECT_NE(outReentryBlocked.mReason, "intercept");
        EXPECT_FALSE(outReentryBlocked.mAttackNow);
        EXPECT_NEAR(st500.mInterceptCooldown, 0.5f, 1e-4f);

        // Another re-entry before the remaining 0.5 s expires still blocks.
        resetDuelTacticsState(st500);
        st500.mPhase = DuelPhase::Measure;
        const auto outReentryStillBlocked = stepDuelTactics(st500, master, opp500, 0.3f, settings);
        EXPECT_NE(outReentryStillBlocked.mReason, "intercept");
        EXPECT_FALSE(outReentryStillBlocked.mAttackNow);

        // Once the remaining cooldown elapses after re-entry, intercept fires again.
        st500.mPhase = DuelPhase::Measure;
        const auto outReentryAllowed = stepDuelTactics(st500, master, opp500, 0.3f, settings);
        EXPECT_EQ(outReentryAllowed.mReason, "intercept");
        EXPECT_TRUE(outReentryAllowed.mAttackNow);

        // Cornered fighter on a tight platform does not freeze in Measure on readSwing.
        DuelSelfView cornered;
        cornered.mReach = 40.0f;
        cornered.mFootwork = 0.9f;
        cornered.mCornered = true;
        DuelTacticsSettings dodgeSettings;
        dodgeSettings.mDodgeRead = 25.0f;
        DuelOpponentView swinging;
        swinging.mDistance = 30.0f;
        swinging.mReach = 40.0f;
        swinging.mWindingUp = true;
        swinging.mSwinging = true;
        DuelTacticsState stCorner;
        stCorner.mPhase = DuelPhase::Measure;
        stCorner.mPatience = 0.1f;
        bool enteredStepIn = false;
        for (int i = 0; i < 15; ++i)
        {
            const auto outC = stepDuelTactics(stCorner, cornered, swinging, 1.0f / 60.0f, dodgeSettings);
            EXPECT_FALSE(outC.mDodgeBurst);
            if (outC.mPhase == DuelPhase::StepIn)
            {
                enteredStepIn = true;
                break;
            }
        }
        EXPECT_TRUE(enteredStepIn);
    }
}
