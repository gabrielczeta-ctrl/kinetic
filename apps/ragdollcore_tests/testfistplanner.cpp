#include <ragdollcore/fistplanner.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <set>

namespace
{
    using namespace RagdollCore;

    constexpr float sDt = 1.0f / 60.0f;

    TEST(FistPlannerTest, SymmetricTimingCreatesPopCrackBoomCadenceAndScalesRecoveryWithSkillAndFatigue)
    {
        const PunchTiming jab = computeSymmetricFistTiming(
            PunchKind::Straight, true, false, 0.0f, 0.8f, 50.0f, 1.0f, UnarmedStance::Boxing, true);
        const PunchTiming cross = computeSymmetricFistTiming(
            PunchKind::Straight, false, false, 0.0f, 0.8f, 50.0f, 1.0f, UnarmedStance::Boxing, true);
        const PunchTiming finisher = computeSymmetricFistTiming(
            PunchKind::Hook, false, true, 0.35f, 0.8f, 50.0f, 1.0f, UnarmedStance::Boxing, true);

        // Distinct arcadey rhythm: snappy jab < crisp cross < heavy finisher.
        EXPECT_LT(jab.mWind, cross.mWind);
        EXPECT_LT(jab.mCut, cross.mCut);
        EXPECT_LT(jab.mHold, cross.mHold);
        EXPECT_GT(finisher.mHold, cross.mHold);

        const float jabGap = computeFistComboGap(PunchKind::Straight, true, false, 50.0f, 1.0f, UnarmedStance::Boxing);
        const float crossGap = computeFistComboGap(PunchKind::Straight, false, false, 50.0f, 1.0f, UnarmedStance::Boxing);
        const float finGap = computeFistComboGap(PunchKind::Hook, false, true, 50.0f, 1.0f, UnarmedStance::Boxing);
        EXPECT_LT(jabGap, crossGap);
        EXPECT_LT(crossGap, finGap);

        // Low skill / low fatigue slows punches symmetrically; high skill speeds up toward 2x!
        const PunchTiming tiredNovice = computeSymmetricFistTiming(
            PunchKind::Straight, false, false, 0.0f, 0.8f, 10.0f, 0.2f, UnarmedStance::Boxing, true);
        const PunchTiming freshMaster = computeSymmetricFistTiming(
            PunchKind::Straight, false, false, 0.0f, 0.8f, 95.0f, 1.0f, UnarmedStance::Boxing, true);
        EXPECT_GT(tiredNovice.mBack, freshMaster.mBack + 0.10f);
        EXPECT_GT(tiredNovice.mCut, freshMaster.mCut * 1.5f);
    }

    TEST(FistPlannerTest, Level30MatchesVanillaCadenceAndLevel100IsTwiceAsFast)
    {
        EXPECT_FLOAT_EQ(fistSkillCadenceScale(30.0f), 1.0f);
        EXPECT_FLOAT_EQ(fistSkillCadenceScale(100.0f), 2.0f);
        EXPECT_LT(fistSkillCadenceScale(10.0f), 1.0f);

        const auto meanCycleAt = [](float skill) {
            constexpr std::array<std::tuple<PunchKind, bool, bool>, 4> beats{ {
                { PunchKind::Straight, true, false },
                { PunchKind::Straight, false, false },
                { PunchKind::Hook, false, false },
                { PunchKind::Straight, false, true },
            } };
            float sum = 0.0f;
            for (const auto& [kind, isJab, isFinisher] : beats)
            {
                const PunchTiming t = computeSymmetricFistTiming(
                    kind, isJab, isFinisher, isFinisher ? 0.32f : 0.0f, 0.8f, skill, 1.0f, UnarmedStance::Boxing, true);
                const float gap = computeFistComboGap(kind, isJab, isFinisher, skill, 1.0f, UnarmedStance::Boxing);
                sum += std::max(t.mWind + t.mCut + t.mHold, gap);
            }
            return sum / 4.0f;
        };

        const float lv30 = meanCycleAt(30.0f);
        const float lv100 = meanCycleAt(100.0f);
        // Vanilla Morrowind H2H quick-tap mean (xbase_anim.kf) is 0.533 s/punch (~1.88/s).
        EXPECT_NEAR(lv30, 0.53f, 0.04f);
        // Level 100 is ~2x faster (~0.265 s/punch, ~3.8/s).
        EXPECT_NEAR(lv100, 0.265f, 0.025f);
        EXPECT_NEAR(lv30 / lv100, 2.0f, 0.08f);
    }

    TEST(FistPlannerTest, LeftAndRightHandsMirrorTimingTrajectoriesAndLungeIntent)
    {
        auto runHand = [](FistHand hand) {
            FistStrikePlanner planner;
            FistPlannerInput in;
            in.mDt = sDt;
            in.mPlayer = true;
            in.mSkill = 60.0f;
            FistSteerPunch punch;
            punch.mHand = hand;
            punch.mKind = PunchKind::Hook;
            punch.mLine = fistLineIndex(PunchKind::Hook);
            punch.mPower = 0.5f;
            punch.mRapidCombo = false;
            if (hand == FistHand::Left)
                in.mLeftPunch = punch;
            else
                in.mRightPunch = punch;

            const std::size_t side = hand == FistHand::Left ? 0 : 1;
            int cutStartSteps = 0;
            int strikingSteps = 0;
            float peakLungeBias = 0.0f;
            JPH::Vec3 peakHand = JPH::Vec3::sZero();
            bool sawPeak = false;
            for (int step = 0; step < 60; ++step)
            {
                const FistPlannerOutput out = planner.step(in);
                in.mLeftPunch.reset();
                in.mRightPunch.reset();
                if (out.mHands[side].mJustStartedCut)
                    ++cutStartSteps;
                if (out.mHands[side].mStriking)
                    ++strikingSteps;
                if (out.mLungeInCut && std::abs(out.mLungeSideBias) > std::abs(peakLungeBias))
                    peakLungeBias = out.mLungeSideBias;
                if (out.mHands[side].mPeakCommitted && !sawPeak)
                {
                    peakHand = out.mHands[side].mHand;
                    sawPeak = true;
                }
            }
            return std::tuple{ cutStartSteps, strikingSteps, peakLungeBias, peakHand, sawPeak };
        };

        const auto [lCut, lStrike, lBias, lPeak, lSaw] = runHand(FistHand::Left);
        const auto [rCut, rStrike, rBias, rPeak, rSaw] = runHand(FistHand::Right);
        EXPECT_EQ(lCut, 1);
        EXPECT_EQ(rCut, 1);
        EXPECT_EQ(lStrike, rStrike);
        EXPECT_GT(lStrike, 5);
        EXPECT_TRUE(lSaw && rSaw);
        // Exact left/right lateral mirror + opposite hook slip-step biases!
        EXPECT_NEAR(lPeak.GetX(), -rPeak.GetX(), 1e-2f);
        EXPECT_NEAR(lPeak.GetY(), rPeak.GetY(), 1e-2f);
        EXPECT_NEAR(lPeak.GetZ(), rPeak.GetZ(), 1e-2f);
        EXPECT_NEAR(lBias, -rBias, 1e-4f);
        EXPECT_GT(std::abs(lBias), 0.1f);
    }

    TEST(FistPlannerTest, NpcStancesRunMultiHandLearnableStringsAndRotateExchanges)
    {
        for (const UnarmedStance stance : { UnarmedStance::Boxing, UnarmedStance::Brawler, UnarmedStance::Monk,
                 UnarmedStance::Beast, UnarmedStance::Untrained })
        {
            const UnarmedString& s0 = selectUnarmedString(stance, 17u, 0u);
            const UnarmedString& s1 = selectUnarmedString(stance, 17u, 1u);
            EXPECT_GE(s0.mLength, 2);
            EXPECT_STRNE(s0.mName, s1.mName);
        }

        // Run an NPC boxer through a pulsed exchange and confirm BOTH hands fire!
        FistStrikePlanner planner;
        FistPlannerInput in;
        in.mDt = sDt;
        in.mPlayer = false;
        in.mStance = UnarmedStance::Boxing;
        in.mSkill = 55.0f;
        in.mNpcFighterKey = 101u;
        in.mNpcComboChance = 1.0f;

        std::set<std::size_t> handsLaunched;
        for (int step = 0; step < 120; ++step)
        {
            in.mNpcStrikePulse = (step == 2);
            const FistPlannerOutput out = planner.step(in);
            for (std::size_t s = 0; s < 2; ++s)
                if (out.mHands[s].mJustStartedCut)
                    handsLaunched.insert(s);
        }
        EXPECT_EQ(handsLaunched.size(), 2u);
    }

    TEST(FistPlannerTest, GuardPalmOverrideAndKnockBackCancelActivePunchesCleanly)
    {
        FistStrikePlanner planner;
        FistPlannerInput in;
        in.mDt = sDt;
        in.mPlayer = true;
        FistSteerPunch punch;
        punch.mHand = FistHand::Right;
        punch.mKind = PunchKind::Straight;
        punch.mLine = fistLineIndex(PunchKind::Straight);
        in.mRightPunch = punch;

        planner.step(in);
        in.mRightPunch.reset();
        EXPECT_TRUE(planner.busy(1));

        // Palm-deflect knockBack ends the stroke immediately and displaces the hand,
        // then settles cleanly onto the palm-parry override pose.
        planner.knockBack(-1, JPH::Vec3(12.0f, -8.0f, 4.0f), true);
        EXPECT_FALSE(planner.anyBusy());

        in.mGuardActive = true;
        in.mPalmOverride = true;
        in.mPalmHand[0] = JPH::Vec3(-14.0f, 26.0f, 12.0f);
        const FistPlannerOutput rightAfterKnock = planner.step(in);
        EXPECT_GT((rightAfterKnock.mHands[0].mHand - *in.mPalmHand[0]).Length(), 5.0f);
        FistPlannerOutput guarded;
        for (int i = 0; i < 15; ++i)
            guarded = planner.step(in);
        EXPECT_TRUE(guarded.mHands[0].mHand.IsClose(*in.mPalmHand[0], 1e-3f));
        EXPECT_FALSE(guarded.mAnyAttacking);
    }

    TEST(FistPlannerTest, BareHandParryDeflectSweepAndGuardRaiseCheckAnimateCleanly)
    {
        FistStrikePlanner planner;
        FistPlannerInput in;
        in.mDt = sDt;
        in.mPlayer = true;
        in.mGuardActive = true;
        in.mTimedParryWindow = false;

        // Baseline settled tight forearm shell pose.
        FistPlannerOutput baseline;
        for (int i = 0; i < 25; ++i)
            baseline = planner.step(in);
        const JPH::Vec3 baseLeft = baseline.mHands[0].mHand;

        // Dropping and raising RMB with timed-parry window active snaps the lead
        // left palm forward into a brief parry-check gesture before settling back.
        in.mGuardActive = false;
        planner.step(in);
        in.mGuardActive = true;
        in.mTimedParryWindow = true;

        float peakCheckFwd = 0.0f;
        float minCheckTwist = 0.0f;
        FistPlannerOutput settled;
        for (int i = 0; i < 20; ++i)
        {
            settled = planner.step(in);
            peakCheckFwd = std::max(peakCheckFwd, settled.mHands[0].mHand.GetY() - baseLeft.GetY());
            minCheckTwist = std::min(minCheckTwist, settled.mTrunkTwistRadians);
        }
        EXPECT_GT(peakCheckFwd, 6.0f);
        EXPECT_LT(minCheckTwist, -0.08f);
        EXPECT_TRUE(settled.mHands[0].mHand.IsClose(baseLeft, 1e-3f));

        // Triggering a timed bare-hand deflect sweeps the parrying palm sharply
        // forward & outward with counter-twist, then returns cleanly to guard.
        planner.triggerParryDeflect(0);
        EXPECT_TRUE(planner.parryDeflectActive(0));
        EXPECT_FALSE(planner.parryDeflectActive(1));

        float peakDeflectFwd = 0.0f;
        float peakDeflectOut = 0.0f;
        float peakDeflectTwist = 0.0f;
        FistPlannerOutput afterSweep;
        for (int i = 0; i < 18; ++i)
        {
            afterSweep = planner.step(in);
            peakDeflectFwd = std::max(peakDeflectFwd, afterSweep.mHands[0].mHand.GetY() - baseLeft.GetY());
            peakDeflectOut = std::max(peakDeflectOut, baseLeft.GetX() - afterSweep.mHands[0].mHand.GetX());
            peakDeflectTwist = std::max(peakDeflectTwist, std::abs(afterSweep.mTrunkTwistRadians));
        }
        EXPECT_GT(peakDeflectFwd, 12.0f);
        EXPECT_GT(peakDeflectOut, 10.0f);
        EXPECT_GT(peakDeflectTwist, 0.20f);
        EXPECT_FALSE(planner.parryDeflectActive(0));
        EXPECT_EQ(afterSweep.mHands[0].mStage, FistHandStage::Guard);
        EXPECT_TRUE(afterSweep.mHands[0].mHand.IsClose(baseLeft, 1e-3f));
    }

    TEST(FistPlannerTest, OneTwoComboHasDistinctJabCurveCheekTuckOffHandAndJabPrimedCrossBoost)
    {
        // 1. Dedicated jab line shoots forward from guard with zero backward pullback,
        // whereas rear cross cocks deeper & drives farther with stronger trunk rotation.
        const AttackLine& jab = fistJabLine();
        const AttackLine& cross = fistLines()[fistLineIndex(PunchKind::Straight)];
        EXPECT_GT(jab.mWind.back().mHand.GetY(), cross.mWind.back().mHand.GetY() + 5.0f);
        EXPECT_GT(cross.mCut.back().mHand.GetY(), jab.mCut.back().mHand.GetY() + 2.0f);
        EXPECT_GT(std::abs(cross.mCut.back().mTwistDegrees), std::abs(jab.mCut.back().mTwistDegrees) + 10.0f);

        // 2. While left jab is punching, the idle right hand pulls up & back into
        // a tight boxer's cheek-tuck guard compared to loose idle guard.
        FistStrikePlanner planner;
        FistPlannerInput in;
        in.mDt = sDt;
        in.mPlayer = true;
        in.mSkill = 50.0f;
        const FistPlannerOutput idle = planner.step(in);
        const JPH::Vec3 idleRight = idle.mHands[1].mHand;

        FistSteerPunch jabPunch;
        jabPunch.mHand = FistHand::Left;
        jabPunch.mKind = PunchKind::Straight;
        jabPunch.mLine = fistLineIndex(PunchKind::Straight);
        jabPunch.mIsJab = true;
        jabPunch.mRapidCombo = true;
        in.mLeftPunch = jabPunch;
        const FistPlannerOutput duringJab = planner.step(in);
        in.mLeftPunch.reset();
        EXPECT_GT(duringJab.mHands[1].mHand.GetZ(), idleRight.GetZ() + 2.5f); // tucked higher by cheek!
        EXPECT_LT(duringJab.mHands[1].mHand.GetY(), idleRight.GetY()); // pulled tighter back!

        // 3. Jab-primed rear cross runs strictly faster and flags mJabFollowUp + mConsumedJabPrime.
        const auto runCrossCutFrames = [](bool jabPrimed) {
            FistStrikePlanner p;
            FistPlannerInput ci;
            ci.mDt = sDt;
            ci.mPlayer = true;
            ci.mSkill = 40.0f;
            ci.mJabPrimed = jabPrimed;
            FistSteerPunch crossPunch;
            crossPunch.mHand = FistHand::Right;
            crossPunch.mKind = PunchKind::Straight;
            crossPunch.mLine = fistLineIndex(PunchKind::Straight);
            crossPunch.mRapidCombo = true;
            ci.mRightPunch = crossPunch;
            int framesToPeak = 0;
            bool consumed = false;
            bool flagged = false;
            for (int step = 0; step < 60; ++step)
            {
                const FistPlannerOutput out = p.step(ci);
                ci.mRightPunch.reset();
                ci.mJabPrimed = false;
                consumed |= out.mConsumedJabPrime;
                flagged |= out.mHands[1].mJabFollowUp;
                ++framesToPeak;
                if (out.mHands[1].mStage == FistHandStage::Hold)
                    break;
            }
            return std::tuple{ framesToPeak, consumed, flagged };
        };

        const auto [plainFrames, plainConsumed, plainFlagged] = runCrossCutFrames(false);
        const auto [primedFrames, primedConsumed, primedFlagged] = runCrossCutFrames(true);
        EXPECT_FALSE(plainConsumed);
        EXPECT_FALSE(plainFlagged);
        EXPECT_TRUE(primedConsumed);
        EXPECT_TRUE(primedFlagged);
        EXPECT_LT(primedFrames, plainFrames);
    }

    TEST(FistPlannerTest, GuardKnucklesAngleInwardAndStraightPunchesKeepTuckedElbows)
    {
        FistStrikePlanner planner;
        FistPlannerInput input;
        input.mDt = sDt;
        input.mPlayer = true;
        input.mSkill = 50.0f;
        const FistPlannerOutput guard = planner.step(input);
        // Left guard knuckles angle gently right (+X) and right guard knuckles gently left (-X)
        // along the natural forearm line so neither wrist bends awkwardly outward.
        EXPECT_GT(guard.mHands[0].mKnuckleDir.GetX(), 0.05f);
        EXPECT_LT(guard.mHands[1].mKnuckleDir.GetX(), -0.05f);
        EXPECT_NEAR(guard.mHands[0].mKnuckleDir.GetX(), -guard.mHands[1].mKnuckleDir.GetX(), 1e-4f);

        // Straight jab & cross keep elbows tucked below shoulder height (no 3P chicken-wing flare).
        const AttackLine& jab = fistJabLine();
        for (const ChamberKey& key : jab.mCut)
        {
            EXPECT_LE(key.mPole.GetX(), 0.45f);
            EXPECT_LT(key.mPole.GetZ(), -0.85f);
        }
        const AttackLine* cross = fistLine(PunchKind::Straight);
        ASSERT_NE(cross, nullptr);
        for (const ChamberKey& key : cross->mCut)
        {
            EXPECT_LE(key.mPole.GetX(), 0.45f);
            EXPECT_LT(key.mPole.GetZ(), -0.85f);
        }
    }

    TEST(FistPlannerTest, GuardHandsSwapLeadAndRearSymmetricallyWithSwitchHitterStanceSign)
    {
        FistStrikePlanner planner;
        FistPlannerInput input;
        input.mDt = sDt;
        input.mPlayer = true;
        input.mStance = UnarmedStance::Boxing;

        input.mStanceSign = -1.0f; // Orthodox: left hand leads ahead of right hand
        const FistPlannerOutput ortho = planner.step(input);
        EXPECT_GT(ortho.mHands[0].mHand.GetY(), ortho.mHands[1].mHand.GetY() + 2.0f);

        input.mStanceSign = 1.0f; // Southpaw: right hand leads ahead of left hand by exact mirror
        const FistPlannerOutput south = planner.step(input);
        EXPECT_GT(south.mHands[1].mHand.GetY(), south.mHands[0].mHand.GetY() + 2.0f);
        EXPECT_NEAR(ortho.mHands[0].mHand.GetY(), south.mHands[1].mHand.GetY(), 1e-4f);
        EXPECT_NEAR(ortho.mHands[1].mHand.GetY(), south.mHands[0].mHand.GetY(), 1e-4f);

        input.mStanceSign = 0.0f; // Mid-switch square: both hands sit symmetrically even
        const FistPlannerOutput square = planner.step(input);
        EXPECT_NEAR(square.mHands[0].mHand.GetY(), square.mHands[1].mHand.GetY(), 1e-4f);
    }

    TEST(FistPlannerTest, PostPunchReturnRetractsBrisklyWhilePreservingCadence)
    {
        const PunchTiming jabLv30 = computeSymmetricFistTiming(
            PunchKind::Straight, true, false, 0.0f, 1.0f, 30.0f, 1.0f, UnarmedStance::Boxing, true);
        const PunchTiming crossLv30 = computeSymmetricFistTiming(
            PunchKind::Straight, false, false, 0.0f, 1.0f, 30.0f, 1.0f, UnarmedStance::Boxing, true);
        const PunchTiming powerHookLv30 = computeSymmetricFistTiming(
            PunchKind::Hook, false, false, 1.0f, 1.0f, 30.0f, 1.0f, UnarmedStance::Boxing, false);

        // Fast snap-back recovery durations while keeping vanilla Lv 30 / 2x Lv 100 combo gap intact.
        EXPECT_LE(jabLv30.mBack, 0.13f);
        EXPECT_LE(jabLv30.mHold, 0.06f);
        EXPECT_LE(crossLv30.mBack, 0.17f);
        EXPECT_LE(powerHookLv30.mBack, 0.25f);
        EXPECT_NEAR(
            computeFistComboGap(PunchKind::Straight, true, false, 30.0f, 1.0f, UnarmedStance::Boxing), 0.50f, 0.02f);
        EXPECT_NEAR(
            computeFistComboGap(PunchKind::Straight, true, false, 100.0f, 1.0f, UnarmedStance::Boxing), 0.25f, 0.02f);
    }

    TEST(FistPlannerTest, FistSweepBucketSkipsUnguardedWeaponAndDefersLoweredShield)
    {
        // Unguarded held weapon must be in neither guard nor body list.
        FistSweepTargetPart unguardedSword;
        unguardedSword.mIsWeapon = true;
        unguardedSword.mWeaponActive = true;
        unguardedSword.mGuardActive = false;
        EXPECT_EQ(classifyFistSweepTarget(unguardedSword), FistSweepBucket::Skip);

        // Guarded weapon still stops the punch.
        FistSweepTargetPart guardedSword = unguardedSword;
        guardedSword.mGuardActive = true;
        EXPECT_EQ(classifyFistSweepTarget(guardedSword), FistSweepBucket::Guard);

        // Lowered shield only counts after the body was missed; raised shield stops first.
        FistSweepTargetPart loweredShield;
        loweredShield.mIsShield = true;
        loweredShield.mShieldActive = true;
        loweredShield.mGuardActive = false;
        EXPECT_EQ(classifyFistSweepTarget(loweredShield), FistSweepBucket::PassiveShield);

        FistSweepTargetPart raisedShield = loweredShield;
        raisedShield.mGuardActive = true;
        EXPECT_EQ(classifyFistSweepTarget(raisedShield), FistSweepBucket::Guard);

        // A passed guard never shadows the body; anatomical parts always belong to Body.
        raisedShield.mGuardPassed = true;
        EXPECT_EQ(classifyFistSweepTarget(raisedShield), FistSweepBucket::Skip);
        EXPECT_EQ(classifyFistSweepTarget(FistSweepTargetPart{}), FistSweepBucket::Body);

        EXPECT_STREQ(fistMetKindName(FistMetKind::Body), "body");
        EXPECT_STREQ(fistMetKindName(FistMetKind::Guard), "guard");
        EXPECT_STREQ(fistMetKindName(FistMetKind::Shield), "shield");
        EXPECT_STREQ(fistMetKindName(FistMetKind::None), "none");
    }

    TEST(FistPlannerTest, NpcChoosesJabOrPowerBySkillAndFatigueThroughSamePath)
    {
        const UnarmedStringStep finisher{ FistHand::Right, "hook", PunchKind::Hook, false, true, 0.16f, 0.55f };

        // Exhausted NPC stays on light jabs regardless of skill.
        EXPECT_FLOAT_EQ(npcPowerPunchChance(95.0f, 0.10f, finisher), 0.0f);
        const FistSteerPunch tired = chooseNpcFistPunch(finisher, 2, 95.0f, 0.10f, 0.01f);
        EXPECT_TRUE(tired.mIsJab);
        EXPECT_FALSE(tired.mWound);
        EXPECT_TRUE(tired.mRapidCombo);
        EXPECT_FLOAT_EQ(tired.mPower, 0.0f);

        // Power chance increases with both skill and fatigue.
        const float lowSkillFresh = npcPowerPunchChance(15.0f, 1.0f, finisher);
        const float highSkillTired = npcPowerPunchChance(90.0f, 0.35f, finisher);
        const float highSkillFresh = npcPowerPunchChance(90.0f, 1.0f, finisher);
        EXPECT_GT(highSkillFresh, lowSkillFresh + 0.35f);
        EXPECT_GT(highSkillFresh, highSkillTired + 0.45f);

        // Fresh skilled power punch uses the player's wound power FistSteerPunch contract.
        const FistSteerPunch power = chooseNpcFistPunch(finisher, 2, 90.0f, 1.0f, 0.10f);
        EXPECT_FALSE(power.mIsJab);
        EXPECT_TRUE(power.mWound);
        EXPECT_FALSE(power.mRapidCombo);
        EXPECT_GE(power.mPower, 0.70f);
        EXPECT_TRUE(power.mIsFinisher);

        // End-to-end through FistStrikePlanner::step: exhausted NPC throws only jabs,
        // while a fresh skilled NPC launches power punches across exchanges.
        auto runExchanges = [](float skill, float fatigue) {
            FistStrikePlanner planner;
            FistPlannerInput in;
            in.mDt = sDt;
            in.mPlayer = false;
            in.mStance = UnarmedStance::Brawler;
            in.mSkill = skill;
            in.mFatigue = fatigue;
            in.mNpcFighterKey = 42u;
            in.mNpcComboChance = 0.0f;
            int jabs = 0;
            int powers = 0;
            for (int ex = 0; ex < 6; ++ex)
            {
                for (int step = 0; step < 60; ++step)
                {
                    in.mNpcStrikePulse = (step == 0);
                    const FistPlannerOutput out = planner.step(in);
                    for (std::size_t s = 0; s < 2; ++s)
                        if (out.mHands[s].mJustStartedCut)
                        {
                            if (out.mHands[s].mIsJab)
                                ++jabs;
                            else if (out.mHands[s].mPower >= 0.35f)
                                ++powers;
                        }
                }
            }
            return std::pair{ jabs, powers };
        };

        const auto [exhaustedJabs, exhaustedPowers] = runExchanges(90.0f, 0.10f);
        const auto [freshJabs, freshPowers] = runExchanges(90.0f, 1.0f);
        EXPECT_EQ(exhaustedJabs, 6);
        EXPECT_EQ(exhaustedPowers, 0);
        EXPECT_GT(freshPowers, 0);
        EXPECT_EQ(freshJabs + freshPowers, 6);
    }
}
