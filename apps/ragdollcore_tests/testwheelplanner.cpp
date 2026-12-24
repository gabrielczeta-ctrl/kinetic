#include <ragdollcore/wheelplanner.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
    using namespace RagdollCore;

    constexpr float sPi = std::numbers::pi_v<float>;
    constexpr float sDt = 1.0f / 60.0f;

    // One fighter's hand on the wheel, stepped at 60 Hz.
    struct Rig
    {
        WheelPlanner mPlanner;
        WheelStriker mStriker;
        WheelActor mActor;
        WheelHooks mHooks;
        std::optional<WheelAimInput> mAim;
        float mClickAngle = 0.5f * sPi; // a standing click: the chop
        int mSteps = 0;
        std::optional<JPH::Vec3> mShoulder; // the weapon arm's shoulder (K2_CUT_REACH)
        std::optional<JPH::Vec3> mThreat; // an incoming blade (K2_GUARD_THREAT)
        std::optional<JPH::Vec3> mThreatStrike; // its striking part (K2_PARRY_STEER)
        JPH::Vec3 mThreatVelocity = JPH::Vec3::sZero();
        bool mShove = false; // K2_SHOVE_ARMS
        float mArmLength = 55.0f;
        std::optional<JPH::Vec3> mPoint; // the physical point (K2_POINT_AIM)
        std::optional<float> mTipGap; // the real tip from the commanded one (K2_ARM_LEASH)
        std::optional<FistSteerHold> mFistHold; // K2_FIST_STEER
        std::optional<FistSteerPunch> mFistPunch; // ... thrown on the next step

        Rig()
        {
            mStriker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
            mHooks.mClickLine = [this] { return mClickAngle; };
        }

        WheelEvents step(bool held, float dragRight = 0.0f, float dragUp = 0.0f, bool blocking = false,
            WheelGuardZone zone = WheelGuardZone::Middle, bool nativeStarted = false, bool clickTap = false)
        {
            WheelInput input;
            input.mDt = sDt;
            input.mHeld = held;
            input.mDragRight = dragRight;
            input.mDragUp = dragUp;
            input.mBlocking = blocking;
            input.mGuardZone = zone;
            input.mNativeStarted = nativeStarted;
            input.mClickTap = clickTap;
            input.mShoulder = mShoulder;
            input.mThreat = mThreat;
            input.mThreatStrike = mThreatStrike;
            input.mThreatVelocity = mThreatVelocity;
            input.mShove = mShove;
            input.mArmLength = mArmLength;
            input.mPoint = mPoint;
            input.mTipGap = mTipGap;
            input.mFistHold = mFistHold;
            input.mFistPunch = mFistPunch;
            mFistPunch.reset();
            WheelEvents events;
            mPlanner.step(input, mStriker, mActor, mHooks, mAim ? &*mAim : nullptr, events);
            ++mSteps;
            return events;
        }

        // A dragged wind-up struck back (the button held): on into the cut
        // until it shows its path.
        void releaseToPath()
        {
            for (int i = 0; i < 8 && mPlanner.stage() != WheelStage::Cut; ++i)
                step(true, 0.0f, -100.0f);
            for (int i = 0; i < 60 && mPlanner.preview().empty(); ++i)
                step(true);
        }

        // Steps until the stage is `stage` (at most `limit` s); the time taken.
        float until(WheelStage stage, float limit = 3.0f, bool held = false)
        {
            float t = 0.0f;
            while (mPlanner.stage() != stage && t < limit)
            {
                step(held);
                t += sDt;
            }
            return t;
        }

        // A tap: pressed for two steps, released without a drag.
        WheelEvents click()
        {
            step(true);
            step(true);
            return step(false);
        }

        float handTo(const JPH::Vec3& point) const { return (mPlanner.lastPose()->mHand - point).Length(); }
    };

    TEST(WheelPlannerTest, AClickPlaysThroughHoldsAndReturns)
    {
        Rig rig;
        rig.step(false);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        const WheelEvents events = rig.click();
        ASSERT_TRUE(events.mClick);
        EXPECT_NEAR(events.mClickAngle, 0.5f * sPi, 1e-5f);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_TRUE(rig.mPlanner.autoAttack());

        // The longsword's wind-up (0.203 s) and then the flow's arrival.
        PaceInput input;
        const Pace pace = attackPace(input);
        const float toCut = rig.until(WheelStage::Cut);
        EXPECT_GE(toCut, pace.mWind - 2.0f * sDt);
        EXPECT_LT(toCut, pace.mWind + 0.12f);
        // The cut (0.145 s), the hold (0.3 s) and the return (0.4 s).
        const float toRecover = rig.until(WheelStage::Recover);
        EXPECT_NEAR(toRecover, pace.mCut + pace.mReleaseHold, 0.1f);
        const float toGuard = rig.until(WheelStage::Guard);
        EXPECT_NEAR(toGuard, pace.mReturn, 2.0f * sDt);
        const auto guard = guardPose(weaponLines(), rig.mStriker.mAxes);
        ASSERT_TRUE(guard);
        EXPECT_LT(rig.handTo(guard->mHand), 1e-3f);
    }

    // K2_ARM_LEASH: a click's route waits for a real blade that is far behind
    // (the floor of its pace), runs on its clock for one that keeps up, and
    // still ends and returns; an NPC's, a thrust's and the switch off are as before.
    TEST(WheelPlannerTest, TheRouteWaitsForTheArmWithTheLeash)
    {
        const auto stepsToRouteEnd = [](bool leash, std::optional<float> gapShare, bool player, float angle) {
            Rig rig;
            rig.mStriker.mTip = 60.0f;
            rig.mActor.mPlayer = player;
            rig.mClickAngle = angle;
            if (leash)
            {
                rig.mActor.mArmLeashFree = 0.3f;
                rig.mActor.mArmLeashFull = 0.8f;
                rig.mActor.mArmLeashFloor = 0.1f;
            }
            if (gapShare)
                rig.mTipGap = *gapShare * rig.mStriker.mTip;
            rig.step(true);
            rig.step(false);
            int steps = 0;
            while (steps < 600 && !(rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.shownU() >= 1.9f))
            {
                rig.step(false);
                ++steps;
            }
            EXPECT_LT(steps, 600);
            EXPECT_LT(rig.until(WheelStage::Guard, 4.0f), 4.0f);
            return steps;
        };
        const float backhand = sPi, thrust = 1.5f * sPi;
        const int before = stepsToRouteEnd(false, 2.0f, true, backhand);
        EXPECT_EQ(stepsToRouteEnd(true, std::nullopt, true, backhand), before); // nothing measured
        EXPECT_EQ(stepsToRouteEnd(true, 0.25f, true, backhand), before); // the arm keeps up
        const int waited = stepsToRouteEnd(true, 2.0f, true, backhand); // the arm far behind
        EXPECT_GE(waited, 2 * before);
        EXPECT_LE(waited, 12 * before);
        const int between = stepsToRouteEnd(true, 0.55f, true, backhand);
        EXPECT_GT(between, before);
        EXPECT_LT(between, waited);
        EXPECT_EQ(stepsToRouteEnd(true, 2.0f, true, thrust), stepsToRouteEnd(false, 2.0f, true, thrust));
        EXPECT_EQ(stepsToRouteEnd(true, 2.0f, false, backhand), stepsToRouteEnd(false, 2.0f, false, backhand));
    }

    // K2_CLICK_LEASH (user 12-21, "too heavy ... bordering on unresponsive"): with an arm part of the
    // way behind, a click's route waits less than a held stroke's, which keeps K2_ARM_LEASH's wait.
    TEST(WheelPlannerTest, AClickWaitsLessForTheArmThanAHeldStroke)
    {
        const auto stepsToRouteEnd = [](bool own, bool held) {
            Rig rig;
            rig.mStriker.mTip = 60.0f;
            rig.mActor.mPlayer = true;
            rig.mClickAngle = sPi;
            rig.mActor.mArmLeashFree = 0.3f;
            rig.mActor.mArmLeashFull = 0.8f;
            rig.mActor.mArmLeashFloor = 0.1f;
            if (own)
            {
                rig.mActor.mClickLeashFree = 0.5f;
                rig.mActor.mClickLeashFull = 1.2f;
                rig.mActor.mClickLeashFloor = 0.4f;
                rig.mActor.mClickLeashLead = 110.0f;
            }
            rig.mTipGap = 0.7f * rig.mStriker.mTip;
            rig.step(true);
            if (held)
            {
                for (int i = 0; i < 12; ++i)
                    rig.step(true, 40.0f);
                for (int i = 0; i < 12; ++i)
                    rig.step(true, -290.0f);
            }
            else
                rig.step(false);
            int steps = 0;
            while (steps < 600 && !(rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.shownU() >= 1.9f))
            {
                rig.step(held);
                ++steps;
            }
            EXPECT_LT(steps, 600);
            return steps;
        };
        EXPECT_LT(1.5f * stepsToRouteEnd(true, false), stepsToRouteEnd(false, false));
        EXPECT_EQ(stepsToRouteEnd(true, true), stepsToRouteEnd(false, true));
    }

    // K2_ARM_LEASH and a second click (play 12-18: "the slash doesn't go all the way, it stops at the
    // middle then begins the next swing"): a click that comes when the cut's clock is nearly out but the
    // waiting route is not yet 0.78 of its way does not begin the next attack from there - the first cut
    // goes to its end, then the second is cut. With and without the skill to chain.
    TEST(WheelPlannerTest, ASecondClickLetsALeashedCutReachItsEnd)
    {
        for (const float skill : { 100.0f, 30.0f })
        {
            Rig rig;
            rig.mStriker.mTip = 60.0f;
            rig.mActor.mPlayer = true;
            rig.mActor.mSkill = skill;
            rig.mActor.mClickCommitCut = 0.78f;
            rig.mActor.mArmLeashFree = 0.3f;
            rig.mActor.mArmLeashFull = 0.8f;
            rig.mActor.mArmLeashFloor = 0.1f;
            rig.mClickAngle = sPi;
            rig.mTipGap = 0.65f * rig.mStriker.mTip; // the arm behind: the route at under a third of its pace
            rig.step(false);
            rig.step(true);
            rig.step(false);
            rig.until(WheelStage::Cut);
            while (rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.cut() < 0.9f)
                rig.step(false);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut) << skill;
            ASSERT_LT(rig.mPlanner.shownU(), 1.7f) << skill; // the blade is at mid-arc
            // The second click.
            rig.step(true);
            rig.step(false);
            int cuts = 0;
            float firstCutReached = rig.mPlanner.shownU();
            for (int i = 0; i < 600 && cuts < 1; ++i)
            {
                // The arm catches up over the last of the way.
                if (rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.shownU() >= 1.6f)
                    rig.mTipGap = 0.2f * rig.mStriker.mTip;
                if (rig.mPlanner.stage() == WheelStage::Cut)
                    firstCutReached = std::max(firstCutReached, rig.mPlanner.shownU());
                if (rig.step(false).mCutStarted)
                    ++cuts;
            }
            EXPECT_GE(firstCutReached, 1.9f) << skill;
            EXPECT_EQ(cuts, 1) << skill; // and the second click's cut came
        }
    }

    // ROLL_STRIKE: handed the arm with an attack asked for mid-roll, the wheel
    // winds up at once from the pose it took (no return first), button up or
    // down; without it the arm first returns to the guard; a block cancels it.
    TEST(WheelPlannerTest, ARollsAttackStartsAsTheArmIsHandedBack)
    {
        const ChamberPose taken{ JPH::Vec3(4.0f, 10.0f, -20.0f), JPH::Vec3(0.3f, 0.1f, -0.95f).Normalized(),
            JPH::Quat::sIdentity(), 0.0f };
        for (const bool held : { false, true })
        {
            Rig rig;
            rig.mActor.mPlayer = true;
            rig.mClickAngle = 0.0f;
            rig.mPlanner.take(taken);
            rig.mPlanner.primeFromRoll();
            const WheelEvents first = rig.step(held);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind) << held;
            EXPECT_FALSE(rig.mPlanner.rollPrimed());
            EXPECT_FALSE(first.mCutStarted);
            EXPECT_LT(rig.until(WheelStage::Cut, 1.0f, held), 0.6f) << held;
        }
        Rig plain;
        plain.mActor.mPlayer = true;
        plain.mPlanner.take(taken);
        plain.step(false);
        EXPECT_EQ(plain.mPlanner.stage(), WheelStage::Recover);
        Rig blocked;
        blocked.mActor.mPlayer = true;
        blocked.mPlanner.take(taken);
        blocked.mPlanner.primeFromRoll();
        blocked.step(false, 0.0f, 0.0f, true);
        EXPECT_FALSE(blocked.mPlanner.rollPrimed());
        for (int i = 0; i < 30; ++i)
            blocked.step(false);
        EXPECT_NE(blocked.mPlanner.stage(), WheelStage::Cut);
        EXPECT_NE(blocked.mPlanner.stage(), WheelStage::Wind);
    }

    TEST(WheelPlannerTest, ACutBeginningIsAnAttack)
    {
        Rig rig;
        rig.click();
        bool started = false;
        for (int i = 0; i < 60 && !started; ++i)
        {
            const WheelEvents events = rig.step(false);
            if (events.mCutStarted)
            {
                started = true;
                EXPECT_FLOAT_EQ(events.mSwishSize, 1.0f);
                EXPECT_FLOAT_EQ(events.mFatigueShare, 1.0f);
            }
        }
        EXPECT_TRUE(started);
    }

    TEST(WheelPlannerTest, AnNpcHoldsTheChamberBeforeItCuts)
    {
        // The tell: an NPC holds its chamber 0.15 s, and winds up 1.6x slower.
        const auto toCut = [](bool player) {
            Rig rig;
            rig.mActor.mPlayer = player;
            rig.step(false);
            rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
            return rig.until(WheelStage::Cut);
        };
        const float player = toCut(true);
        const float npc = toCut(false);
        EXPECT_GT(npc, player + 0.15f);
    }

    TEST(WheelPlannerTest, ADragWindsUpAndAStanceStays)
    {
        Rig rig;
        rig.step(true);
        for (int i = 0; i < 5; ++i)
            rig.step(true, 0.0f, 30.0f); // 150 counts up
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_NEAR(rig.mPlanner.angle(), 0.5f * sPi, 1e-4f);
        EXPECT_NEAR(rig.mPlanner.wind(), windAt(150.0f), 1e-5f);
        // Let go inside the circle: the stance stays.
        for (int i = 0; i < 90; ++i)
            rig.step(false);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_FALSE(rig.mPlanner.autoAttack());
    }

    TEST(WheelPlannerTest, APressThatDoesNotMoveIsAClickNotADrag)
    {
        Rig rig;
        rig.step(true);
        rig.step(true, 10.0f, 10.0f); // 14 counts: under the 40 that pick a line
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_TRUE(rig.step(false).mClick);
    }

    // Winds up past the circle (1200 counts up), then strokes back down fast.
    void windDeepAndCut(Rig& rig)
    {
        rig.step(true);
        for (int i = 0; i < 12; ++i)
            rig.step(true, 0.0f, 100.0f);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        ASSERT_GT(rig.mPlanner.wind(), 0.5f);
        for (int i = 0; i < 4 && rig.mPlanner.stage() != WheelStage::Cut; ++i)
            rig.step(true, 0.0f, -100.0f); // 6000 counts/s inward
    }

    TEST(WheelPlannerTest, AFastStrokeBackFromDeepCuts)
    {
        Rig rig;
        windDeepAndCut(rig);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        // The line whose wind-up is opposite the stroke (down): the chop.
        EXPECT_NEAR(rig.mPlanner.cutAngle(), 0.5f * sPi, 1e-3f);
        EXPECT_FALSE(rig.mPlanner.autoAttack());
    }

    // K2_THRUST_KEEP: a spear wound up on the thrust line (down) and pushed
    // 39 deg off straight up thrusts; without it the push is a shaft swing.
    TEST(WheelPlannerTest, ASpearsThrustWindUpStaysAThrustWithTheSwitch)
    {
        const auto cutAngle = [](float keep) {
            Rig rig;
            rig.mStriker.mSpearSwings = true;
            rig.mActor.mThrustKeep = keep;
            rig.step(true);
            for (int i = 0; i < 12; ++i)
                rig.step(true, 0.0f, -100.0f);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
            for (int i = 0; i < 4 && rig.mPlanner.stage() != WheelStage::Cut; ++i)
                rig.step(true, 90.0f, 110.0f);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
            return rig.mPlanner.cutAngle();
        };
        EXPECT_NEAR(cutAngle(1.05f), 1.5f * sPi, 1e-4f);
        EXPECT_GT(std::abs(cutAngle(0.0f) - 1.5f * sPi), 0.5f);
    }

    TEST(WheelPlannerTest, ASlowStrokeBackRetractsInstead)
    {
        Rig rig;
        rig.step(true);
        for (int i = 0; i < 12; ++i)
            rig.step(true, 0.0f, 100.0f);
        const float deep = rig.mPlanner.wind();
        for (int i = 0; i < 30; ++i)
            rig.step(true, 0.0f, -10.0f); // 600 counts/s: slower than a cut
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_LT(rig.mPlanner.wind(), deep);
    }

    TEST(WheelPlannerTest, AFlickInsideTheCircleSnapCuts)
    {
        Rig rig;
        rig.step(true);
        for (int i = 0; i < 10; ++i)
            rig.step(true, 0.0f, 28.0f); // 280 counts up: a guard near the circle's edge
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        for (int i = 0; i < 3 && rig.mPlanner.stage() != WheelStage::Cut; ++i)
            rig.step(true, 0.0f, -120.0f); // 7200 counts/s across the centre
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        EXPECT_GE(rig.mPlanner.cut(), 0.2f);
    }

    TEST(WheelPlannerTest, ACommittedCutFinishesAfterTheRelease)
    {
        Rig rig;
        windDeepAndCut(rig);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        const float before = rig.mPlanner.cut();
        rig.step(false);
        // At least the click's cut speed (0.25 s at the weight's pace).
        PaceInput input;
        const Pace pace = attackPace(input);
        float t = 0.0f;
        while (rig.mPlanner.cut() < 1.0f && rig.mPlanner.stage() == WheelStage::Cut && t < 1.0f)
        {
            rig.step(false);
            t += sDt;
        }
        EXPECT_GT(rig.mPlanner.cut(), before);
        EXPECT_LE(t, 0.25f * pace.mWeightPace + 2.0f * sDt);
        EXPECT_GT(rig.until(WheelStage::Recover), 0.0f);
    }

    TEST(WheelPlannerTest, DraggedBackACutIsAFeintThatCosts)
    {
        Rig rig;
        windDeepAndCut(rig);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        float fatigue = 0.0f;
        for (int i = 0; i < 20 && rig.mPlanner.stage() == WheelStage::Cut; ++i)
            fatigue += rig.step(true, 0.0f, 200.0f).mFeintFatigue; // back up the stroke
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_FLOAT_EQ(rig.mPlanner.wind(), 1.0f);
        EXPECT_FLOAT_EQ(fatigue, 4.0f);
    }

    // B14: a held cut, finished, with the button still down.
    TEST(WheelPlannerTest, AHeldFinishedCutRecoversWithTheSwitch)
    {
        for (const bool heldRecover : { false, true })
        {
            Rig rig;
            rig.mActor.mHeldRecover = heldRecover;
            windDeepAndCut(rig);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
            // Held, the mouse still: off, the follow-through waits for the
            // release; on, it recovers and returns to the guard.
            for (int i = 0; i < 120; ++i)
                rig.step(true);
            if (!heldRecover)
            {
                EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
                continue;
            }
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
            // Still held: a drag winds up from the guard again.
            for (int i = 0; i < 5; ++i)
                rig.step(true, 0.0f, 30.0f);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
            EXPECT_NEAR(rig.mPlanner.wind(), windAt(150.0f), 1e-4f);
        }
    }

    TEST(WheelPlannerTest, AFinishedCutIsNotDraggedBackWithTheSwitch)
    {
        Rig rig;
        rig.mActor.mHeldRecover = true;
        windDeepAndCut(rig);
        // Until the end of the cut, held.
        for (int i = 0; i < 30 && rig.mPlanner.cut() < 1.0f; ++i)
            rig.step(true);
        ASSERT_GE(rig.mPlanner.cut(), 1.0f);
        // Back up the stroke: no feint, no fatigue; the cut stays finished.
        float fatigue = 0.0f;
        for (int i = 0; i < 10; ++i)
            fatigue += rig.step(true, 0.0f, 200.0f).mFeintFatigue;
        EXPECT_FLOAT_EQ(fatigue, 0.0f);
        EXPECT_NE(rig.mPlanner.stage(), WheelStage::Wind);
        // Before its end a cut dragged back is still a feint.
        Rig early;
        early.mActor.mHeldRecover = true;
        windDeepAndCut(early);
        ASSERT_LT(early.mPlanner.cut(), 1.0f);
        for (int i = 0; i < 20 && early.mPlanner.stage() == WheelStage::Cut; ++i)
            early.step(true, 0.0f, 200.0f);
        EXPECT_EQ(early.mPlanner.stage(), WheelStage::Wind);
    }

    TEST(WheelPlannerTest, DraggingOnPastAHeldCutStillRunsOn)
    {
        Rig rig;
        rig.mActor.mHeldRecover = true;
        windDeepAndCut(rig);
        bool chained = false;
        for (int i = 0; i < 60 && !chained; ++i)
            chained = rig.step(true, 0.0f, -100.0f).mChained; // on down the stroke
        EXPECT_TRUE(chained);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
    }

    // K2_ARM_LEASH's wind-ups (play 12-20): the wait is the cut's. A click's wind-up is as quick as
    // with no leash; with 1 a wind-up from the guard waits, with 2 every one (before).
    TEST(WheelPlannerTest, TheLeashWaitsInTheCutNotInTheWindUp)
    {
        const auto stepsToCut = [](bool leash, int windUps) {
            Rig rig;
            rig.mStriker.mTip = 60.0f;
            rig.mActor.mPlayer = true;
            rig.mClickAngle = sPi;
            if (leash)
            {
                rig.mActor.mArmLeashFree = 0.3f;
                rig.mActor.mArmLeashFull = 0.8f;
                rig.mActor.mArmLeashFloor = 0.1f;
                rig.mActor.mArmLeashWind = windUps;
            }
            rig.mTipGap = 2.0f * rig.mStriker.mTip; // the arm far behind
            rig.step(true);
            rig.step(false);
            int steps = 0;
            while (steps < 600 && !(rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.shownU() >= 1.0f))
            {
                rig.step(false);
                ++steps;
            }
            return steps;
        };
        const int plain = stepsToCut(false, 0);
        EXPECT_EQ(stepsToCut(true, 0), plain);
        EXPECT_GT(stepsToCut(true, 1), 2 * plain);
        EXPECT_GT(stepsToCut(true, 2), 2 * plain);
    }

    // K2_SWING_FLOW's lead (play 12-20): past the limit the cut's route stands still, with no floor;
    // within it the floor creeps on; a cut 0.5 s late (a held blade) goes on and ends all the same.
    TEST(WheelPlannerTest, ACutsRouteStandsStillPastTheLeadLimit)
    {
        Rig rig;
        rig.mStriker.mTip = 60.0f;
        rig.mActor.mPlayer = true;
        rig.mActor.mArmLeashFree = 0.3f;
        rig.mActor.mArmLeashFull = 0.8f;
        rig.mActor.mArmLeashFloor = 0.1f;
        rig.mActor.mArmLeashLead = 75.0f; // the tips 1.22 blade lengths apart
        rig.mClickAngle = sPi;
        rig.step(true);
        rig.step(false);
        rig.until(WheelStage::Cut);
        rig.mTipGap = 1.5f * rig.mStriker.mTip; // 97 degrees behind
        rig.step(false);
        const float held = rig.mPlanner.shownU();
        for (int i = 0; i < 12; ++i)
            rig.step(false);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        EXPECT_NEAR(rig.mPlanner.shownU(), held, 1e-4f);
        rig.mTipGap = 1.0f * rig.mStriker.mTip; // 60 degrees: past the leash's length, within the limit
        for (int i = 0; i < 6; ++i)
            rig.step(false);
        EXPECT_GT(rig.mPlanner.shownU(), held + 0.01f);
        rig.mTipGap = 1.5f * rig.mStriker.mTip; // held there for good
        int steps = 0;
        while (steps < 600 && !(rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.shownU() >= 1.9f))
        {
            rig.step(false);
            ++steps;
        }
        EXPECT_LT(steps, 600);
        EXPECT_LT(rig.until(WheelStage::Guard, 4.0f), 4.0f);
    }

    // K2_SWING_FLOW's place (play 12-20: 33 of 33 hand-overs were held run-ons begun at mid-arc): a
    // stroke dragged on past its end runs on into the next wind-up only when the blade has got there.
    TEST(WheelPlannerTest, AHeldRunOnWaitsForTheBlade)
    {
        const auto run = [](float place, bool& early, bool& later, float& shownWhenChained) {
            Rig rig;
            rig.mStriker.mTip = 60.0f;
            rig.mActor.mPlayer = true;
            rig.mActor.mHeldRecover = true;
            rig.mActor.mArmLeashFree = 0.3f;
            rig.mActor.mArmLeashFull = 0.8f;
            rig.mActor.mArmLeashFloor = 0.1f;
            rig.mActor.mRunOnPlace = place;
            windDeepAndCut(rig);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
            rig.mTipGap = 0.7f * rig.mStriker.mTip; // the arm behind: the route at under a third of its pace
            early = later = false;
            shownWhenChained = 0.0f;
            float shown = rig.mPlanner.shownU();
            for (int i = 0; i < 10 && !early; ++i)
            {
                shown = rig.mPlanner.shownU();
                early = rig.step(true, 0.0f, -800.0f).mChained; // on down the stroke, as fast as in play
            }
            if (early)
            {
                shownWhenChained = shown;
                return;
            }
            rig.mTipGap = 0.2f * rig.mStriker.mTip; // the blade catches up
            for (int i = 0; i < 120 && !later; ++i)
            {
                shown = rig.mPlanner.shownU();
                later = rig.step(true, 0.0f, -800.0f).mChained;
            }
            shownWhenChained = shown;
        };
        bool early = false, later = false;
        float shown = 0.0f;
        run(0.0f, early, later, shown);
        EXPECT_TRUE(early); // by the mouse alone: 7 steps in, from mid-arc
        EXPECT_LT(shown, 1.4f);
        run(0.78f, early, later, shown);
        EXPECT_FALSE(early);
        EXPECT_TRUE(later);
        EXPECT_GT(shown, 1.6f);

        // The mouse stroked back while the run-on waits: the hand-over begins at once.
        Rig rig;
        rig.mStriker.mTip = 60.0f;
        rig.mActor.mPlayer = true;
        rig.mActor.mHeldRecover = true;
        rig.mActor.mArmLeashFree = 0.3f;
        rig.mActor.mArmLeashFull = 0.8f;
        rig.mActor.mArmLeashFloor = 0.1f;
        rig.mActor.mRunOnPlace = 0.78f;
        windDeepAndCut(rig);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        rig.mTipGap = 0.7f * rig.mStriker.mTip;
        for (int i = 0; i < 10; ++i)
            ASSERT_FALSE(rig.step(true, 0.0f, -800.0f).mChained);
        EXPECT_TRUE(rig.step(true, 0.0f, 400.0f).mChained);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
    }

    // K2_SWING_FLOW's straight hand-over (play 12-20: after a right-to-left cut the blade stood up over
    // the head before it went to the left shoulder): a chain's wind-up held shallow does not stand the
    // blade up at the wind-up's half-way key.
    TEST(WheelPlannerTest, AChainsWindUpGoesStraightToItsChamber)
    {
        const auto highestBlade = [](bool straight, float dragRight = -60.0f) {
            Rig rig;
            rig.mActor.mPlayer = true;
            rig.mActor.mSkill = 100.0f;
            rig.mActor.mChainStraight = straight;
            rig.mClickAngle = 0.0f; // the forehand, right to left
            rig.click();
            rig.until(WheelStage::Cut);
            while (rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.cut() < 0.9f)
                rig.step(false);
            EXPECT_TRUE(rig.step(true).mChained);
            for (int i = 0; i < 3; ++i)
                rig.step(true, dragRight, 0.0f); // a shallow drag to the left: the backhand's wind-up
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
            EXPECT_NEAR(std::abs(std::cos(rig.mPlanner.angle())), 1.0f, 1e-3f);
            float highest = -1.0f;
            for (int i = 0; i < 45; ++i)
            {
                rig.step(true);
                highest = std::max(highest, (rig.mPlanner.lastPose()->mRotation * rig.mStriker.mBladeAxis).GetZ());
            }
            return highest;
        };
        const float before = highestBlade(false), straight = highestBlade(true);
        EXPECT_GT(before, 0.6f); // over the top
        EXPECT_LT(straight, before - 0.25f);
        // Not to the same cut's chamber: the nearest way there from the cut's end is through
        // the body, so that hand-over still goes over the top.
        EXPECT_NEAR(highestBlade(true, 60.0f), highestBlade(false, 60.0f), 1e-4f);
    }

    // K2_SWING_WIDE (play 12-20, "arms/elbows stuck so close to the chest"): a level cut's hand goes
    // wider on the weapon's side and across the body, a chop's stays, and the hand is never further
    // from the shoulder than the line had it or 0.95 of the arm.
    TEST(WheelPlannerTest, ALevelCutsHandGoesWiderWithSwingWide)
    {
        struct Span
        {
            float mLeft = 1e9f, mRight = -1e9f, mReach = 0.0f;
        };
        const JPH::Vec3 shoulder(11.5f, 0.0f, 8.0f);
        const auto span = [&](float wide, float angle) {
            Rig rig;
            rig.mActor.mPlayer = true;
            rig.mActor.mSwingWide = wide;
            rig.mShoulder = shoulder;
            rig.mArmLength = 35.0f;
            rig.mClickAngle = angle;
            rig.click();
            Span result;
            for (int i = 0; i < 200 && rig.mPlanner.stage() != WheelStage::Recover; ++i)
            {
                rig.step(false);
                const JPH::Vec3 hand = rig.mPlanner.lastPose()->mHand;
                result.mLeft = std::min(result.mLeft, hand.GetX());
                result.mRight = std::max(result.mRight, hand.GetX());
                result.mReach = std::max(result.mReach, (hand - shoulder).Length());
            }
            return result;
        };
        for (const float level : { 0.0f, sPi })
        {
            const Span plain = span(0.0f, level), wide = span(1.0f, level);
            EXPECT_GT(wide.mRight, plain.mRight + 2.5f) << level;
            EXPECT_LT(wide.mLeft, plain.mLeft - 0.5f) << level;
            EXPECT_GT((wide.mRight - wide.mLeft) / (plain.mRight - plain.mLeft), 1.25f) << level;
            EXPECT_LE(wide.mReach, std::max(plain.mReach, 0.95f * 35.0f) + 1e-2f) << level;
        }
        const Span chop = span(0.0f, 0.5f * sPi), wideChop = span(1.0f, 0.5f * sPi);
        EXPECT_NEAR(wideChop.mRight, chop.mRight, 1e-3f);
        EXPECT_NEAR(wideChop.mLeft, chop.mLeft, 1e-3f);
    }

    TEST(WheelPlannerTest, ASkilledPressChainsWithMomentum)
    {
        Rig rig;
        rig.mActor.mSkill = 100.0f;
        rig.click();
        rig.until(WheelStage::Cut);
        const WheelEvents events = rig.step(true); // press mid-cut
        EXPECT_TRUE(events.mChained);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_TRUE(rig.mPlanner.chaining());
        // A drag now picks the next line from where the weapon is.
        for (int i = 0; i < 6; ++i)
            rig.step(true, 60.0f, 0.0f);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_NEAR(rig.mPlanner.angle(), 0.0f, 1e-3f);
    }

    TEST(WheelPlannerTest, AnUnskilledPressWaitsForTheReturn)
    {
        Rig rig;
        rig.mActor.mSkill = 30.0f;
        rig.click();
        rig.until(WheelStage::Cut);
        const WheelEvents events = rig.step(true); // press mid-cut
        EXPECT_FALSE(events.mChained);
        // The click's cut goes on, skips its hold, and the waiting press
        // starts 0.15 into the return, with nothing carried.
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        rig.until(WheelStage::Recover, 1.0f, true);
        const float wait = rig.until(WheelStage::Guard, 1.0f, true);
        EXPECT_NEAR(wait, 0.15f * rig.mPlanner.returnTime(), 2.0f * sDt);
        EXPECT_TRUE(rig.mPlanner.chaining());
    }

    TEST(WheelPlannerTest, AClickReleasedWhileWaitingPlaysAtTheGuard)
    {
        Rig rig;
        rig.mActor.mSkill = 30.0f;
        rig.click();
        rig.until(WheelStage::Cut);
        rig.step(true);
        rig.step(false); // released while it waits: queued
        int clicks = 0;
        for (int i = 0; i < 120; ++i)
            clicks += rig.step(false).mClick ? 1 : 0;
        EXPECT_EQ(clicks, 1);
    }

    TEST(WheelPlannerTest, TheBlockAndItsZones)
    {
        Rig rig;
        for (int i = 0; i < 12; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        EXPECT_TRUE(rig.mPlanner.blocking());
        EXPECT_LT(rig.handTo(JPH::Vec3(4.0f, 24.0f, 6.0f)), 1e-3f);
        for (int i = 0; i < 12; ++i)
            rig.step(false, 0.0f, 0.0f, true, WheelGuardZone::High);
        EXPECT_LT(rig.handTo(JPH::Vec3(6.0f, 20.0f, 22.0f)), 1e-3f);
        // Let go: the return to the guard.
        rig.step(false);
        EXPECT_FALSE(rig.mPlanner.blocking());
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Recover);
    }

    TEST(WheelPlannerTest, AnAttackPressEndingTheBlockAttacksFromIt)
    {
        Rig rig;
        for (int i = 0; i < 12; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        rig.step(true); // the block drops with the attack button held
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_TRUE(rig.mPlanner.chaining());
        EXPECT_LT(rig.handTo(JPH::Vec3(4.0f, 24.0f, 6.0f)), 1e-3f);
    }

    // "Never twice running" is per cut: the cut after a feint is a swing of
    // its own and never feints; the next attack may.
    TEST(WheelPlannerTest, AnNpcFeintsBySkillOncePerAttackAtMost)
    {
        Rig rig;
        rig.mActor.mPlayer = false;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mSerial = 12345;
        int feints = 0, attacks = 0;
        for (int attack = 0; attack < 40; ++attack)
        {
            rig.until(WheelStage::Guard);
            rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
            ++attacks;
            int feinted = 0;
            for (int i = 0; i < 180 && rig.mPlanner.stage() != WheelStage::Recover; ++i)
                feinted += rig.step(false).mNpcFeint ? 1 : 0;
            EXPECT_LE(feinted, 1) << "attack " << attack;
            feints += feinted;
        }
        // A quarter of the cuts at skill 100: a handful in 40 attacks.
        EXPECT_GT(feints, 2);
        EXPECT_LT(feints, 20);
    }

    // R3 order 3 (STRIKE_OPENER): an exchange's opener never feints and
    // winds up no quicker than the read; its combo still chains, and the
    // combo's own cuts are follow-ups that may feint.
    TEST(WheelPlannerTest, AnNpcOpenerNeverFeintsAndWindsUpToTheRead)
    {
        Rig rig;
        rig.mActor.mPlayer = false;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mSerial = 12345;
        bool opener = true;
        rig.mHooks.mClickLine = [&] {
            if (opener)
                rig.mPlanner.markNpcOpener(0.5f);
            return 0.5f * sPi;
        };
        Rig plain; // the same fighter, no opener
        plain.mActor = rig.mActor;
        int feints = 0, plainFeints = 0;
        for (int attack = 0; attack < 40; ++attack)
        {
            rig.until(WheelStage::Guard);
            rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
            ASSERT_TRUE(rig.mPlanner.openerSwing());
            EXPECT_GE(rig.mPlanner.clickRead(), 0.5f);
            for (int i = 0; i < 180 && rig.mPlanner.stage() != WheelStage::Recover; ++i)
                feints += rig.step(false).mNpcFeint ? 1 : 0;
            plain.until(WheelStage::Guard);
            plain.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
            EXPECT_FALSE(plain.mPlanner.openerSwing());
            for (int i = 0; i < 180 && plain.mPlanner.stage() != WheelStage::Recover; ++i)
                plainFeints += plain.step(false).mNpcFeint ? 1 : 0;
        }
        EXPECT_EQ(feints, 0);
        EXPECT_GT(plainFeints, 2);

        // The wind-up: click to cut at least the opener's 0.5 s (a quick
        // weapon's own is shorter).
        Rig quick;
        quick.mActor.mPlayer = false;
        quick.mActor.mSkill = 0.0f;
        quick.mStriker.mWeight = 4.0f;
        quick.mHooks.mClickLine = [&] {
            quick.mPlanner.markNpcOpener(0.5f);
            return 0.5f * sPi;
        };
        quick.until(WheelStage::Guard);
        quick.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
        const float openerToCut = quick.until(WheelStage::Cut);
        EXPECT_GE(openerToCut, 0.5f);
        Rig quickPlain;
        quickPlain.mActor = quick.mActor;
        quickPlain.mStriker.mWeight = 4.0f;
        quickPlain.until(WheelStage::Guard);
        quickPlain.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
        EXPECT_LT(quickPlain.until(WheelStage::Cut), openerToCut - 0.1f);

        // The combo after an opener chains, its clicks are no openers.
        Rig combo;
        combo.mActor.mPlayer = false;
        combo.mActor.mSkill = 100.0f;
        combo.mActor.mComboSecond = 1.0f;
        combo.mHooks.mClickLine = [&] {
            if (opener)
                combo.mPlanner.markNpcOpener(0.5f);
            opener = false;
            return 0.0f;
        };
        combo.until(WheelStage::Guard);
        combo.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, true);
        EXPECT_TRUE(combo.mPlanner.openerSwing());
        int chained = 0;
        bool openerAfterChain = false;
        for (int i = 0; i < 360; ++i)
        {
            chained += combo.step(false).mChained ? 1 : 0;
            if (chained > 0 && combo.mPlanner.stage() == WheelStage::Cut)
                openerAfterChain = openerAfterChain || combo.mPlanner.openerSwing();
        }
        EXPECT_EQ(chained, 1);
        EXPECT_FALSE(openerAfterChain);
    }

    // R3 order 3 (STRIKE_GUARD_CONTACT): an NPC's vanilla attack holds
    // `held` while its wheel waits at the guard; that blade is no swing until
    // the click winds it up. The player's held press still is one.
    TEST(WheelPlannerTest, AnNpcGuardBladeIsNoSwingUntilItsCut)
    {
        Rig npc;
        npc.mActor.mPlayer = false;
        npc.until(WheelStage::Guard);
        for (int i = 0; i < 40; ++i)
            npc.step(true);
        ASSERT_EQ(npc.mPlanner.stage(), WheelStage::Guard);
        EXPECT_FALSE(npc.mPlanner.swinging(true));
        npc.step(false); // the vanilla release: the click
        EXPECT_TRUE(npc.until(WheelStage::Cut) < 3.0f);
        EXPECT_TRUE(npc.mPlanner.swinging(true));
        EXPECT_TRUE(npc.mPlanner.swinging(false));

        Rig player;
        player.until(WheelStage::Guard);
        player.step(true);
        EXPECT_TRUE(player.mPlanner.swinging(true));
    }

    TEST(WheelPlannerTest, AnOpenedGuardDoesNotBlockUntilItCloses)
    {
        Rig rig;
        rig.mPlanner.openGuard(0.5f);
        // The block key held: nothing for half a second, then the block.
        for (int i = 0; i < 25; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        EXPECT_FALSE(rig.mPlanner.blocking());
        for (int i = 0; i < 10; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        EXPECT_TRUE(rig.mPlanner.blocking());
        // A shorter window does not shorten a longer one.
        rig.mPlanner.openGuard(1.0f);
        rig.mPlanner.openGuard(0.1f);
        EXPECT_FLOAT_EQ(rig.mPlanner.guardOpen(), 1.0f);
    }

    TEST(WheelPlannerTest, ASidewaysCutTurnsTheChestMore)
    {
        // The largest chest turn of one click, with and without K2_SIDE_TURN.
        const auto peakTurn = [](float angle, float sideTurn, float* settled) {
            Rig rig;
            rig.mActor.mSideTurn = sideTurn;
            rig.mClickAngle = angle;
            rig.step(false);
            rig.click();
            float peak = 0.0f;
            for (int i = 0; i < 150; ++i)
            {
                rig.step(false);
                peak = std::max(peak, std::abs(rig.mPlanner.trunk().mTwist));
                EXPECT_TRUE(std::isfinite(rig.mPlanner.trunk().mTwistLead));
            }
            if (settled)
                *settled = std::abs(rig.mPlanner.trunk().mTwist);
            return peak;
        };
        float settled = 1.0f;
        // A forehand (angle 0): nearly twice the keys' turn at 1, and back
        // to square in the guard.
        const float forehand = peakTurn(0.0f, 0.0f, nullptr);
        EXPECT_GT(forehand, 0.3f);
        EXPECT_GT(peakTurn(0.0f, 1.0f, &settled), 1.7f * forehand);
        EXPECT_LT(settled, 0.02f);
        // A backhand (angle pi) the same; a chop (pi/2) unchanged.
        EXPECT_GT(peakTurn(sPi, 1.0f, nullptr), 1.7f * peakTurn(sPi, 0.0f, nullptr));
        EXPECT_NEAR(peakTurn(0.5f * sPi, 1.0f, nullptr), peakTurn(0.5f * sPi, 0.0f, nullptr), 1e-4f);
    }

    TEST(WheelPlannerTest, TheHipsTakeTheirShareOfTheTurn)
    {
        // The same forehand without and with K2_HIP_TURN: the hips turn (no
        // more than 0.45 rad), the spine is asked that much less, and the
        // chest's sum from the actor is the same at every step.
        Rig spine, hips;
        hips.mActor.mHipShare = 0.5f;
        spine.mClickAngle = hips.mClickAngle = 0.0f;
        for (Rig* rig : { &spine, &hips })
        {
            rig->step(false);
            rig->click();
        }
        float most = 0.0f;
        for (int i = 0; i < 150; ++i)
        {
            spine.step(false);
            hips.step(false);
            const WheelTrunk& a = spine.mPlanner.trunk();
            const WheelTrunk& b = hips.mPlanner.trunk();
            EXPECT_FLOAT_EQ(a.mHipTurn, 0.0f);
            EXPECT_LE(std::abs(b.mHipTurn), 0.45f + 1e-6f);
            EXPECT_NEAR(b.mTwist + b.mHipTurn, a.mTwist, 1e-4f);
            EXPECT_NEAR(b.mTwistLead + b.mHipTurn, a.mTwistLead, 1e-4f);
            most = std::max(most, std::abs(b.mHipTurn));
        }
        EXPECT_GT(most, 0.2f);
    }

    TEST(WheelPlannerTest, AnNpcBlocksTheZoneTheBladeComesFromWithTheSwitch)
    {
        // A blade above the head: with K2_GUARD_THREAT an NPC's block takes
        // the high hanging block (hands at head height); without it, or for
        // the player, the middle block.
        const auto blockHandZ = [](bool npc, bool zones, JPH::Vec3 threat) {
            Rig rig;
            rig.mActor.mPlayer = !npc;
            rig.mActor.mThreatZone = zones;
            rig.mThreat = threat;
            rig.step(false);
            for (int i = 0; i < 60; ++i)
                rig.step(false, 0.0f, 0.0f, true);
            return rig.mPlanner.lastPose()->mHand.GetZ();
        };
        const JPH::Vec3 overhead(0.0f, 30.0f, 30.0f);
        EXPECT_GT(blockHandZ(true, true, overhead), 18.0f);
        EXPECT_LT(blockHandZ(true, false, overhead), 12.0f);
        EXPECT_LT(blockHandZ(false, true, overhead), 12.0f);
        // Low and to a side.
        EXPECT_LT(blockHandZ(true, true, JPH::Vec3(0.0f, 30.0f, -30.0f)), -8.0f);
        EXPECT_GT(blockHandZ(true, true, JPH::Vec3(0.0f, 30.0f, 0.0f)), 2.0f); // the middle
    }

    TEST(WheelPlannerTest, TheBlockSteersToTheIncomingBladeWithTheSwitch)
    {
        // The middle block's hand is at (4, 24, 6). A blade's striking part
        // to its right and above, at rest: with K2_PARRY_STEER the hand goes
        // toward it, no further than the switch's units; without, it stays.
        const auto hand = [](float steer, float control, JPH::Vec3 strike, JPH::Vec3 velocity) {
            Rig rig;
            rig.mActor.mParrySteer = steer;
            rig.mActor.mControl = control;
            rig.mThreatStrike = strike;
            rig.mThreatVelocity = velocity;
            rig.step(false);
            for (int i = 0; i < 90; ++i)
                rig.step(false, 0.0f, 0.0f, true);
            return rig.mPlanner.lastPose()->mHand;
        };
        const JPH::Vec3 key(4.0f, 24.0f, 6.0f);
        const JPH::Vec3 farRight(60.0f, 40.0f, 30.0f);
        EXPECT_LT((hand(0.0f, 1.0f, farRight, JPH::Vec3::sZero()) - key).Length(), 1e-3f);
        const JPH::Vec3 steered = hand(12.0f, 1.0f, farRight, JPH::Vec3::sZero());
        EXPECT_NEAR((steered - key).Length(), 12.0f, 0.05f);
        EXPECT_GT(steered.GetX(), key.GetX() + 6.0f);
        EXPECT_NEAR(steered.GetY(), key.GetY(), 1e-3f); // across the front only
        // Low weapon control reaches less far.
        EXPECT_NEAR((hand(12.0f, 0.0f, farRight, JPH::Vec3::sZero()) - key).Length(), 4.8f, 0.05f);
        // A blow coming in is read ahead: at rest to the left, moving right
        // and toward the guard, the hand goes right.
        const JPH::Vec3 crossing = hand(12.0f, 1.0f, JPH::Vec3(-30.0f, 64.0f, 20.0f), JPH::Vec3(300.0f, -200.0f, 0.0f));
        EXPECT_GT(crossing.GetX(), key.GetX() + 3.0f);
        // Letting go and blocking again starts from the zone's place.
        Rig rig;
        rig.mActor.mParrySteer = 12.0f;
        rig.mThreatStrike = farRight;
        rig.step(false);
        for (int i = 0; i < 60; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        rig.mThreatStrike.reset();
        for (int i = 0; i < 90; ++i)
            rig.step(false, 0.0f, 0.0f, true);
        EXPECT_LT((rig.mPlanner.lastPose()->mHand - key).Length(), 0.05f); // no blade: back to the zone
    }

    TEST(WheelPlannerTest, AShoveThrustsTheWeaponHandOut)
    {
        // The shove's thrust: the hand goes out from the shoulder, 0.97 of
        // the arm ahead of it, the trunk leaning in, with no guard up; then
        // back to the guard.
        Rig rig;
        rig.mShoulder = JPH::Vec3(11.5f, 0.0f, 8.0f);
        rig.step(false);
        const float rest = rig.mPlanner.lastPose()->mHand.GetY();
        rig.mShove = true;
        for (int i = 0; i < 12; ++i)
            rig.step(false);
        EXPECT_NEAR(rig.mPlanner.lastPose()->mHand.GetY(), 0.97f * 55.0f, 1e-2f);
        EXPECT_LT(rig.mPlanner.trunk().mLean, -0.1f);
        EXPECT_GT(rig.mPlanner.lastPose()->mHand.GetY(), rest + 15.0f);
        rig.mShove = false;
        rig.step(false);
        EXPECT_FALSE(rig.mPlanner.blocking());
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Recover);
        for (int i = 0; i < 90; ++i)
            rig.step(false);
        EXPECT_NEAR(rig.mPlanner.lastPose()->mHand.GetY(), rest, 0.5f);
    }

    TEST(WheelPlannerTest, AOneHandedCutReachesOutWithTheSwitch)
    {
        // A backhand and a forehand (the game's arm: shoulder 11.5 right and
        // 6 up of the chest centre, reach 35): with K2_CUT_REACH the grip
        // goes further from the shoulder through the cut (its mean); a
        // two-handed grip and a thrust are left as they were.
        const JPH::Vec3 shoulder(11.5f, 0.0f, 6.0f);
        const auto run = [&](float angle, float share, bool twoHanded) {
            Rig rig;
            rig.mShoulder = shoulder;
            rig.mArmLength = 35.0f;
            rig.mActor.mCutReach = share;
            rig.mStriker.mTwoHanded = twoHanded;
            rig.mClickAngle = angle;
            rig.step(false);
            rig.click();
            float sum = 0.0f;
            int n = 0;
            for (int i = 0; i < 120; ++i)
            {
                rig.step(false);
                if (rig.mPlanner.stage() != WheelStage::Cut)
                    continue;
                const float out = (rig.mPlanner.lastPose()->mHand - shoulder).Length();
                sum += out;
                ++n;
            }
            return n > 0 ? sum / n : 0.0f;
        };
        for (const float angle : { sPi, 0.0f })
        {
            const float keys = run(angle, 0.0f, false);
            const float reached = run(angle, 0.8f, false);
            EXPECT_GT(reached, keys + 1.0f) << angle;
            EXPECT_NEAR(run(angle, 0.8f, true), run(angle, 0.0f, true), 1e-3f) << angle;
        }
        EXPECT_NEAR(run(1.5f * sPi, 0.8f, false), run(1.5f * sPi, 0.0f, false), 1e-3f);
    }

    TEST(WheelPlannerTest, TheHipsTurnFurtherThroughTheCutWithTheSwitch)
    {
        // A forehand with the hips' share: capped at 0.45 rad throughout
        // without K2_CUT_HIP_CAP; with it at 0.6 they turn past 0.45 in the
        // follow-through, never past 0.6, and the cap is back at 0.45 (eased)
        // in the guard.
        const auto run = [](float cap, float* settled) {
            Rig rig;
            rig.mActor.mHipShare = 0.5f;
            rig.mActor.mSideTurn = 1.0f; // as played
            rig.mActor.mCutHipCap = cap;
            rig.mClickAngle = 0.0f;
            rig.step(false);
            rig.click();
            float most = 0.0f;
            for (int i = 0; i < 300; ++i)
            {
                rig.step(false);
                const float hip = std::abs(rig.mPlanner.trunk().mHipTurn);
                EXPECT_LE(hip, std::max(0.45f, cap) + 1e-5f);
                most = std::max(most, hip);
            }
            *settled = std::abs(rig.mPlanner.trunk().mHipTurn);
            return most;
        };
        float settled = 1.0f;
        EXPECT_LE(run(0.0f, &settled), 0.45f + 1e-5f);
        EXPECT_GT(run(0.6f, &settled), 0.5f);
        EXPECT_LT(settled, 0.02f);
    }

    TEST(WheelPlannerTest, TheCutsChestTurnRunsAheadWithTheSwitch)
    {
        // The same forehand without and with K2_CUT_LEAD: in the cut the
        // chest's turn is ahead of the blade's (the forehand's keys turn from
        // +35 to -35 deg, so ahead is lower); outside the cut nothing changes,
        // and both end square in the guard.
        Rig plain, lead;
        lead.mActor.mCutLead = 0.1f;
        plain.mClickAngle = lead.mClickAngle = 0.0f;
        for (Rig* rig : { &plain, &lead })
        {
            rig->step(false);
            rig->click();
        }
        float ahead = 0.0f;
        int cutSteps = 0;
        for (int i = 0; i < 150; ++i)
        {
            plain.step(false);
            lead.step(false);
            ASSERT_EQ(plain.mPlanner.stage(), lead.mPlanner.stage());
            const float a = plain.mPlanner.trunk().mTwist, b = lead.mPlanner.trunk().mTwist;
            if (plain.mPlanner.stage() == WheelStage::Cut)
            {
                ++cutSteps;
                EXPECT_LE(b, a + 1e-4f);
                ahead = std::max(ahead, a - b);
            }
            else if (plain.mPlanner.stage() == WheelStage::Wind)
                EXPECT_NEAR(a, b, 1e-4f);
        }
        EXPECT_GT(cutSteps, 3);
        EXPECT_GT(ahead, 0.1f);
        EXPECT_NEAR(lead.mPlanner.trunk().mTwist, plain.mPlanner.trunk().mTwist, 1e-4f);
    }

    // B6: a two-handed grip measures its step-in with a share of the arm.
    TEST(WheelPlannerTest, ATwoHandedGripStepsInSooner)
    {
        const auto gapWith = [](bool twoHanded, float share) {
            Rig rig;
            rig.mStriker.mTwoHanded = twoHanded;
            rig.mActor.mTwoHandReach = share;
            WheelAimInput aim;
            aim.mFoe = JPH::Vec3(0.0f, 110.0f, 0.0f);
            aim.mArmLength = 50.0f;
            rig.mAim = aim;
            rig.step(false);
            rig.click();
            for (int i = 0; i < 5; ++i)
                rig.step(false);
            return rig.mPlanner.aim().mLungeGap;
        };
        const float whole = gapWith(true, 1.0f);
        EXPECT_NEAR(gapWith(true, 0.6f) - whole, 0.4f * 50.0f, 1e-3f);
        // A one-handed grip keeps its whole arm.
        EXPECT_NEAR(gapWith(false, 0.6f), whole, 1e-4f);
    }

    // The play-6 bookmark: an NPC's attack can chain into two or three cuts.
    TEST(WheelPlannerTest, AnNpcAttackChainsItsCombo)
    {
        // The chains of one NPC attack (its own feints, by skill, add cuts
        // of their own: every chain is a cut more, not every cut a chain).
        const auto chainsOf = [](float second, float third, float skill) {
            Rig rig;
            rig.mActor.mPlayer = false;
            rig.mActor.mSkill = skill;
            rig.mActor.mComboSecond = second;
            rig.mActor.mComboThird = third;
            int turn = 0;
            const float slashes[] = { 0.0f, sPi };
            rig.mHooks.mClickLine = [&] { return slashes[turn++ % 2]; };
            rig.step(false);
            rig.click();
            int cuts = 0, chained = 0;
            for (int i = 0; i < 360; ++i)
            {
                const WheelEvents events = rig.step(false);
                cuts += events.mCutStarted ? 1 : 0;
                chained += events.mChained ? 1 : 0;
            }
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
            EXPECT_GE(cuts, chained + 1);
            // The combo's lines alternate (the hook's turn).
            EXPECT_EQ(turn, chained + 1);
            return chained;
        };
        EXPECT_EQ(chainsOf(0.0f, 0.0f, 100.0f), 0);
        EXPECT_EQ(chainsOf(1.0f, 0.0f, 100.0f), 1);
        EXPECT_EQ(chainsOf(1.0f, 1.0f, 100.0f), 2);
        // At skill 0 never.
        EXPECT_EQ(chainsOf(1.0f, 1.0f, 0.0f), 0);
    }

    // Video 2026-12-15 08-54-13: interrupting an NPC mid-combo (RAGDOLL_INTERRUPT ->
    // beginKnock(..., true)) must clear mComboLeft so isRagdollAiStrikeBlocked never
    // permanently locks the NPC out of attacking for the rest of its life.
    TEST(WheelPlannerTest, InterruptedNpcComboClearsComboLeftSoAiCanAttackAgain)
    {
        Rig rig;
        rig.mActor.mPlayer = false;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mComboSecond = 1.0f;
        rig.mActor.mComboThird = 1.0f;
        rig.step(false);
        rig.click();
        for (int i = 0; i < 4; ++i)
            rig.step(false);
        ASSERT_GT(rig.mPlanner.comboLeft(), 0);
        ASSERT_NE(rig.mPlanner.stage(), WheelStage::Guard);

        rig.mPlanner.beginKnock(JPH::Vec3(0.0f, -24.0f, 0.0f), true, false, 0.5f);
        for (int i = 0; i < 90; ++i)
            rig.step(false);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_EQ(rig.mPlanner.comboLeft(), 0);
    }

    // User 11-08 (tick 29223): no path while winding up; the cut has one.
    TEST(WheelPlannerTest, TheWindUpShowsNoPathTheCutDoes)
    {
        Rig rig;
        rig.mAim = WheelAimInput{};
        rig.step(true);
        for (int i = 0; i < 8; ++i)
            rig.step(true, 0.0f, 100.0f);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_EQ(rig.mPlanner.preview().size(), 0u);
        rig.releaseToPath();
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        EXPECT_EQ(rig.mPlanner.preview().size(), 16u);
    }

    // K2_WINDUP_RADIUS: a wider stance circle keeps a long drag aiming.
    TEST(WheelPlannerTest, AWiderStanceRadiusKeepsALongDragInTheStance)
    {
        const auto windAfter = [](float radius) {
            Rig rig;
            rig.mActor.mStanceRadius = radius;
            rig.step(true);
            for (int i = 0; i < 4; ++i)
                rig.step(true, 0.0f, 100.0f);
            return rig.mPlanner.wind();
        };
        EXPECT_NEAR(windAfter(0.0f), windAt(400.0f), 1e-3f);
        EXPECT_NEAR(windAfter(450.0f), windAt(400.0f, 450.0f), 1e-3f);
        EXPECT_LT(windAfter(450.0f), windAfter(0.0f));
    }

    TEST(WheelPlannerTest, ThePreviewMarksWhereTheBladeMeetsTheFoe)
    {
        // Winds a chop up, foe at `foe` (chest-centre frame), radius 16.
        const auto markWith = [](std::optional<JPH::Vec3> foe, std::vector<JPH::Vec3>* path) {
            Rig rig;
            rig.mActor.mPreviewFoeRadius = 16.0f;
            rig.mAim = WheelAimInput{};
            rig.mAim->mFoe = foe;
            rig.step(true);
            for (int i = 0; i < 8; ++i)
                rig.step(true, 0.0f, 100.0f);
            rig.releaseToPath();
            if (path)
                *path = rig.mPlanner.preview();
            return rig.mPlanner.mark();
        };
        std::vector<JPH::Vec3> path;
        EXPECT_FALSE(markWith(std::nullopt, &path).has_value());
        ASSERT_EQ(path.size(), 16u);
        // A foe whose chest sits on the chop's path: a hit, on the blade.
        const JPH::Vec3 onPath = path[8];
        const auto hit = markWith(onPath, nullptr);
        ASSERT_TRUE(hit.has_value());
        EXPECT_TRUE(hit->mHit);
        EXPECT_LT(hit->mGap, -10.0f); // through the body's middle
        // Far out of reach: the closest pass, short by about the distance.
        const JPH::Vec3 far(onPath.GetX(), onPath.GetY() + 300.0f, onPath.GetZ());
        const auto miss = markWith(far, nullptr);
        ASSERT_TRUE(miss.has_value());
        EXPECT_FALSE(miss->mHit);
        EXPECT_GT(miss->mGap, 200.0f);
        EXPECT_LT(miss->mGap, 300.0f);
    }

    TEST(WheelPlannerTest, OnlyTheHeadMarksAHit)
    {
        // An axe whose head is the outer 45%: a foe the haft would brush but
        // the head passes beyond is no hit.
        const auto hitWith = [](float strikeStart, const JPH::Vec3& foe) {
            Rig rig;
            rig.mStriker.mTip = 80.0f;
            rig.mStriker.mStrikeStart = strikeStart;
            rig.mActor.mPreviewFoeRadius = 8.0f;
            rig.mAim = WheelAimInput{};
            rig.mAim->mFoe = foe;
            rig.step(true);
            for (int i = 0; i < 8; ++i)
                rig.step(true, 0.0f, 100.0f);
            rig.releaseToPath();
            const auto mark = rig.mPlanner.mark();
            return mark && mark->mHit;
        };
        // The chop's tip at mid-cut.
        Rig rig;
        rig.mStriker.mTip = 80.0f;
        rig.mAim = WheelAimInput{};
        rig.step(true);
        for (int i = 0; i < 8; ++i)
            rig.step(true, 0.0f, 100.0f);
        rig.releaseToPath();
        ASSERT_EQ(rig.mPlanner.preview().size(), 16u);
        const JPH::Vec3 tip = rig.mPlanner.preview()[8];
        // A thin foe on the line from the chest centre to that tip that the
        // whole weapon meets but the head (the outer 45%) does not.
        std::optional<JPH::Vec3> haftOnly;
        for (float share = 0.05f; share < 0.95f && !haftOnly; share += 0.05f)
        {
            const JPH::Vec3 foe = tip * share;
            if (hitWith(0.0f, foe) && !hitWith(0.55f, foe))
                haftOnly = foe;
        }
        ASSERT_TRUE(haftOnly.has_value()) << "no point the haft meets and the head does not";
        EXPECT_TRUE(hitWith(0.0f, tip));
        EXPECT_TRUE(hitWith(0.55f, tip));
    }

    // K2_POINT_AIM: a long haft, the button held, is carried point-forward;
    // the mouse moves the point, the release thrusts straight down the shaft.
    void makePointRig(Rig& rig)
    {
        rig.mStriker.mSpearSwings = true;
        rig.mStriker.mPointGuard = true;
        rig.mStriker.mTip = 67.0f;
        rig.mActor.mPointCone = 0.35f;
        rig.mActor.mPointCounts = 1200.0f;
        rig.mActor.mPointFlick = 500.0f;
        rig.mShoulder = JPH::Vec3(11.5f, 0.0f, 8.0f);
        rig.mArmLength = 45.0f;
    }

    JPH::Vec3 pointOf(const Rig& rig)
    {
        const ChamberPose& pose = *rig.mPlanner.lastPose();
        return pose.mHand + pose.mRotation * rig.mStriker.mBladeAxis * rig.mStriker.mTip;
    }

    TEST(WheelPlannerTest, AHeldLongHaftPointsWhereTheMouseGoes)
    {
        Rig rig;
        makePointRig(rig);
        for (int i = 0; i < 30; ++i)
            rig.step(true);
        EXPECT_TRUE(rig.mPlanner.pointing());
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        // The shaft runs from the rear hand's place to the aim's point,
        // straight ahead of the chest centre: the point near that line.
        JPH::Vec3 point = pointOf(rig);
        EXPECT_NEAR(point.GetX(), 0.0f, 3.0f);
        EXPECT_NEAR(point.GetZ(), 0.0f, 3.0f);
        EXPECT_GT(point.GetY(), 80.0f);
        const JPH::Vec3 hand = rig.mPlanner.lastPose()->mHand;
        // A slow drag right and up: the point goes there.
        for (int i = 0; i < 12; ++i)
            rig.step(true, 20.0f, 10.0f);
        for (int i = 0; i < 12; ++i)
            rig.step(true);
        EXPECT_TRUE(rig.mPlanner.pointing());
        EXPECT_NEAR(rig.mPlanner.pointX(), 0.2f, 1e-3f);
        point = pointOf(rig);
        EXPECT_NEAR(std::atan2(point.GetX(), point.GetY()), 0.2f, 0.04f);
        EXPECT_GT(point.GetZ(), 5.0f);
        // The shaft turns about the rear hand's place, 21 behind the weapon hand's.
        const JPH::Vec3 rear = rig.mPlanner.lastPose()->mHand - (point - rig.mPlanner.lastPose()->mHand).Normalized() * 21.0f;
        EXPECT_LT((rear - (rig.mActor.mPointHand - JPH::Vec3(0.0f, 21.0f, 0.0f))).Length(), 0.01f);
        EXPECT_GT((rig.mPlanner.lastPose()->mHand - hand).Length(), 2.0f);
        // Never past the cone.
        for (int i = 0; i < 10; ++i)
            rig.step(true, 20.0f, 0.0f);
        EXPECT_TRUE(rig.mPlanner.pointing());
        EXPECT_NEAR(std::hypot(rig.mPlanner.pointX(), rig.mPlanner.pointY()), 0.35f, 1e-3f);
    }

    TEST(WheelPlannerTest, ThePointGuardsReleaseThrustsStraightDownTheShaft)
    {
        Rig rig;
        makePointRig(rig);
        for (int i = 0; i < 20; ++i)
            rig.step(true);
        for (int i = 0; i < 12; ++i)
            rig.step(true, -20.0f, 5.0f);
        for (int i = 0; i < 20; ++i)
            rig.step(true);
        EXPECT_NEAR(rig.mPlanner.pointX(), -0.2f, 1e-3f);
        const JPH::Vec3 hand = rig.mPlanner.lastPose()->mHand;
        const JPH::Vec3 shaft = (pointOf(rig) - hand).Normalized();
        bool cut = false, shown = false;
        float reach = 0.0f, drawn = 0.0f, turned = 0.0f, strayed = 0.0f;
        WheelEvents events = rig.step(false);
        EXPECT_TRUE(events.mClick);
        for (int i = 0; i < 90 && rig.mPlanner.stage() != WheelStage::Recover; ++i)
        {
            cut = cut || events.mCutStarted;
            shown = shown || !rig.mPlanner.preview().empty();
            EXPECT_TRUE(rig.mPlanner.pointThrusting());
            const JPH::Vec3 moved = rig.mPlanner.lastPose()->mHand - hand;
            const float along = moved.Dot(shaft);
            // The shaft never turns and the hand never leaves its line.
            turned = std::max(turned, 1.0f - (pointOf(rig) - rig.mPlanner.lastPose()->mHand).Normalized().Dot(shaft));
            strayed = std::max(strayed, (moved - shaft * along).Length());
            reach = std::max(reach, along);
            drawn = std::min(drawn, along);
            events = rig.step(false);
        }
        EXPECT_TRUE(cut);
        EXPECT_TRUE(shown);
        EXPECT_EQ(rig.mPlanner.cutAngle(), 1.5f * sPi);
        EXPECT_LT(turned, 1e-4f);
        EXPECT_LT(strayed, 0.05f);
        EXPECT_GT(reach, 10.0f);
        EXPECT_LT(drawn, -4.0f);
    }

    // The held weapon settles off its command; the point guard moves the
    // command until the real point is where it was asked.
    TEST(WheelPlannerTest, ThePointGuardTrimsItsCommandToTheRealPoint)
    {
        Rig rig;
        makePointRig(rig);
        for (int i = 0; i < 30; ++i)
            rig.step(true);
        const JPH::Vec3 asked = pointOf(rig);
        for (int i = 0; i < 400; ++i)
        {
            // The real point: the commanded one 0.1 rad further right, 0.05 lower.
            const JPH::Vec3 point = pointOf(rig);
            const float flat = std::hypot(point.GetX(), point.GetY());
            const float azimuth = std::atan2(point.GetX(), point.GetY()) + 0.1f;
            const float elevation = std::atan2(point.GetZ(), flat) - 0.05f;
            rig.mPoint = JPH::Vec3(std::sin(azimuth) * std::cos(elevation), std::cos(azimuth) * std::cos(elevation),
                             std::sin(elevation))
                * point.Length();
            rig.step(true);
        }
        EXPECT_NEAR(rig.mPlanner.pointTrimX(), -0.1f, 0.02f);
        EXPECT_NEAR(rig.mPlanner.pointTrimY(), 0.05f, 0.02f);
        EXPECT_NEAR(std::atan2(rig.mPoint->GetX(), rig.mPoint->GetY()), std::atan2(asked.GetX(), asked.GetY()), 0.01f);
    }

    // A swing's drag leaves the point guard: enough net travel within 0.2 s
    // (not the mouse's speed: its counts come in bursts), or a slow drag
    // pushed on past the cone's edge.
    TEST(WheelPlannerTest, ASwingsDragLeavesThePointGuard)
    {
        Rig rig;
        makePointRig(rig);
        for (int i = 0; i < 10; ++i)
            rig.step(true);
        EXPECT_TRUE(rig.mPlanner.pointing());
        for (int i = 0; i < 6; ++i)
            rig.step(true, 100.0f, 0.0f);
        EXPECT_FALSE(rig.mPlanner.pointing());
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_GT(rig.mPlanner.stanceX(), 100.0f);
        // A burst is not a swing: 300 counts in one step (18,000 counts/s),
        // then stillness - the point moved, the guard is kept.
        Rig burst;
        makePointRig(burst);
        for (int i = 0; i < 10; ++i)
            burst.step(true);
        burst.step(true, 300.0f, 0.0f);
        for (int i = 0; i < 20; ++i)
            burst.step(true);
        EXPECT_TRUE(burst.mPlanner.pointing());
        EXPECT_NEAR(burst.mPlanner.pointX(), 0.25f, 1e-3f);
        // A slow drag pushed on past the cone's edge is a swing's.
        Rig slow;
        makePointRig(slow);
        for (int i = 0; i < 10; ++i)
            slow.step(true);
        for (int i = 0; i < 40 && slow.mPlanner.pointing(); ++i)
            slow.step(true, 0.0f, 20.0f);
        EXPECT_FALSE(slow.mPlanner.pointing());
        EXPECT_EQ(slow.mPlanner.stage(), WheelStage::Wind);
        EXPECT_NEAR(slow.mPlanner.angle(), 0.5f * sPi, 0.05f);
    }

    TEST(WheelPlannerTest, AQuickPressIsStillAClickAndTheSwitchOffIsTheWheel)
    {
        Rig rig;
        makePointRig(rig);
        rig.step(true);
        rig.step(true);
        const WheelEvents events = rig.step(false);
        EXPECT_TRUE(events.mClick);
        EXPECT_NEAR(events.mClickAngle, 0.5f * sPi, 1e-4f);
        EXPECT_FALSE(rig.mPlanner.pointThrusting());
        // A click on the thrust line is the point guard's thrust at the aim.
        Rig thrust;
        makePointRig(thrust);
        thrust.mClickAngle = 1.5f * sPi;
        thrust.step(true);
        thrust.step(false);
        EXPECT_TRUE(thrust.mPlanner.pointThrusting());
        EXPECT_EQ(thrust.mPlanner.pointX(), 0.0f);
        // Off: a held drag winds up on the wheel.
        Rig off;
        makePointRig(off);
        off.mActor.mPointCone = 0.0f;
        for (int i = 0; i < 10; ++i)
            off.step(true, 20.0f, 0.0f);
        EXPECT_FALSE(off.mPlanner.pointing());
        EXPECT_EQ(off.mPlanner.stage(), WheelStage::Wind);
    }

    TEST(WheelPlannerTest, TakingTheArmEasesToTheGuard)
    {
        Rig rig;
        ChamberPose taken;
        taken.mHand = JPH::Vec3(30.0f, 10.0f, -20.0f);
        rig.mPlanner.take(taken);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Recover);
        rig.step(false);
        EXPECT_LT(rig.handTo(taken.mHand), 1.0f);
        EXPECT_GT(rig.until(WheelStage::Guard), 0.3f);
    }
    // FIST-06 (K2_FIST_STEER): the held right fist is shown where the mouse
    // has it, and its punch starts from there on its line.
    TEST(WheelPlannerTest, ASteeredFistIsShownWhereItIsHeldAndThrownFromThere)
    {
        Rig rig;
        rig.mStriker.mLines = &fistLines();
        rig.mStriker.mShort = true;
        rig.mStriker.mWeight = 0.0f;
        rig.mActor.mFistSteer = true;
        for (int i = 0; i < 5; ++i)
            rig.step(false);
        const JPH::Vec3 guard = rig.mPlanner.lastPose()->mHand;
        // The press itself is not the planner's: held with a drag, no wind-up.
        for (int i = 0; i < 10; ++i)
            rig.step(true, 80.0f, 0.0f);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_TRUE(rig.mPlanner.lastPose()->mHand.IsClose(guard, 1e-3f));
        // Held out to the hook's side.
        const FistSteerHold hold = fistHoldPlace(FistHand::Right, 0.0f, 1.0f);
        rig.mFistHold = hold;
        rig.step(false);
        // (taken from the guard over 0.12 s, not at a jump)
        EXPECT_LT((rig.mPlanner.lastPose()->mHand - guard).Length(), 4.0f);
        for (int i = 0; i < 10; ++i)
            rig.step(false);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        EXPECT_TRUE(rig.mPlanner.lastPose()->mHand.IsClose(hold.mHand, 1e-3f));
        EXPECT_GT(hold.mHand.GetX(), guard.GetX() + 10.0f);
        // Let go: the hook, from there.
        rig.mFistHold.reset();
        FistSteerPunch punch;
        punch.mLine = fistLineIndex(PunchKind::Hook);
        punch.mKind = PunchKind::Hook;
        punch.mPower = 1.0f;
        punch.mWound = true;
        punch.mCoilPrewound = 1.0f;
        punch.mFrom = hold.mHand;
        rig.mFistPunch = punch;
        const WheelEvents thrown = rig.step(false);
        EXPECT_TRUE(thrown.mPunch);
        EXPECT_EQ(thrown.mPunchHand, FistHand::Right);
        EXPECT_EQ(thrown.mPunchKind, PunchKind::Hook);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_LT((rig.mPlanner.lastPose()->mHand - hold.mHand).Length(), 4.0f); // no jump back to the guard
        // It strikes soon (its wind-up was done by hand) and across the body.
        bool cut = false;
        float least = 1e9f;
        const float wound = rig.until(WheelStage::Cut, 1.0f);
        EXPECT_LT(wound, 0.2f);
        for (int i = 0; i < 60 && rig.mPlanner.stage() != WheelStage::Guard; ++i)
        {
            const WheelEvents events = rig.step(false);
            cut = cut || events.mCutStarted || rig.mPlanner.stage() == WheelStage::Cut;
            least = std::min(least, rig.mPlanner.lastPose()->mHand.GetX());
        }
        EXPECT_TRUE(cut);
        EXPECT_LT(least, 2.0f);

        // A hold that ends with nothing thrown returns from where it was.
        Rig dropped;
        dropped.mStriker = rig.mStriker;
        dropped.mActor = rig.mActor;
        for (int i = 0; i < 5; ++i)
            dropped.step(false);
        dropped.mFistHold = hold;
        for (int i = 0; i < 10; ++i)
            dropped.step(false);
        dropped.mFistHold.reset();
        dropped.step(false);
        EXPECT_EQ(dropped.mPlanner.stage(), WheelStage::Recover);
        EXPECT_LT((dropped.mPlanner.lastPose()->mHand - hold.mHand).Length(), 4.0f);
        dropped.until(WheelStage::Guard);
        for (int i = 0; i < 5; ++i)
            dropped.step(false);
        EXPECT_TRUE(dropped.mPlanner.lastPose()->mHand.IsClose(guard, 1e-2f));
    }

    // Bookmark 6:42.8 (2026-12-05): rapid 1-click LMB presses during Wind or
    // early Cut commit to finishing the first swing before chaining the queued click.
    TEST(WheelPlannerTest, ClickCommitCutFinishesSwingBeforeChainingRapidClicks)
    {
        Rig rig;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mClickCommitCut = 0.78f;
        rig.step(false);
        ASSERT_TRUE(rig.click().mClick);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        // Rapid second tap right in the middle of Wind: must NOT abort to Guard.
        rig.step(false);
        rig.step(true);
        rig.step(true);
        rig.step(false);
        EXPECT_NE(rig.mPlanner.stage(), WheelStage::Guard);

        int cutsStarted = 0;
        float peakFirstCut = 0.0f;
        for (int i = 0; i < 180; ++i)
        {
            const WheelEvents events = rig.step(false);
            if (events.mCutStarted)
                ++cutsStarted;
            if (cutsStarted == 1 && rig.mPlanner.stage() == WheelStage::Cut)
            {
                peakFirstCut = std::max(peakFirstCut, rig.mPlanner.cut());
                // Another rapid tap early in Cut (< 0.78) also stays committed.
                if (rig.mPlanner.cut() > 0.15f && rig.mPlanner.cut() < 0.30f)
                {
                    rig.step(true);
                    rig.step(false);
                }
            }
        }
        EXPECT_GE(peakFirstCut, 0.78f);
        EXPECT_EQ(cutsStarted, 2);
    }

    // Bookmarks 0:03.9 & 0:05.8 (2026-12-06): player two-handed weapons return
    // briskly to ready stance instead of hanging 1.6 s in follow-through, and
    // chained clicks chamber back across before starting the next cut.
    TEST(WheelPlannerTest, PlayerTwoHandedRecoversBrisklyAndChambersBeforeChainedCut)
    {
        Rig rig;
        rig.mActor.mPlayer = true;
        rig.mActor.mSkill = 85.0f;
        rig.mActor.mResponse = 1.35f;
        rig.mStriker.mTwoHanded = true;
        rig.mStriker.mWeight = 24.0f;
        rig.step(false);

        ASSERT_TRUE(rig.click().mClick);
        rig.until(WheelStage::Cut);
        while (rig.mPlanner.stage() == WheelStage::Cut && rig.mPlanner.cut() < 1.0f)
            rig.step(false);
        const float postCutToGuard = rig.until(WheelStage::Guard, 2.5f);
        EXPECT_LT(postCutToGuard, 0.90f);

        // Chained click mid-cut: must spend >= 0.20 s chambering before the second cut starts.
        ASSERT_TRUE(rig.click().mClick);
        rig.until(WheelStage::Cut);
        ASSERT_TRUE(rig.step(true).mChained);
        rig.step(false);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        const float chamberTime = rig.until(WheelStage::Cut, 2.0f);
        EXPECT_GE(chamberTime, 0.20f);
    }

    // 10-15-01 Claymore fixes: greatswordLines() finish poised in front of the
    // torso/hips instead of wrapping behind the hip, and 2H overhead/high cuts
    // cap backward trunk arch so swings on slopes never topple the player backward.
    TEST(WheelPlannerTest, GreatswordLinesStayPoisedForwardAndCapBackwardSpineArch)
    {
        const auto& lines = greatswordLines();
        for (const auto& line : lines)
        {
            ASSERT_FALSE(line.mCut.empty());
            const auto& endKey = line.mCut.back();
            EXPECT_GT(endKey.mHand.GetY(), 20.0f) << line.mName;
            EXPECT_GT(endKey.mHand.GetZ(), -9.0f) << line.mName;
        }

        WheelPlanner planner;
        WheelStriker striker;
        striker.mLines = &greatswordLines();
        striker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
        striker.mTwoHanded = true;
        striker.mWeight = 27.0f;
        striker.mTip = 85.0f;
        WheelActor actor;
        actor.mPlayer = true;
        actor.mSkill = 40.0f;
        WheelHooks hooks;
        hooks.mClickLine = [] { return 0.5f * sPi; };
        WheelAimInput aim;
        aim.mPlayer = true;
        aim.mLookPitch = -0.65f; // aiming steeply upward

        auto stepWithLaggingHand = [&](bool held) {
            WheelInput in;
            in.mDt = sDt;
            in.mHeld = held;
            in.mArmLength = 58.0f;
            in.mHand = JPH::Vec3(8.0f, 20.0f, -18.0f); // physical hand lagging low
            WheelEvents ev;
            planner.step(in, striker, actor, hooks, &aim, ev);
            return ev;
        };

        stepWithLaggingHand(false);
        stepWithLaggingHand(true);
        ASSERT_TRUE(stepWithLaggingHand(false).mClick);
        float maxBackwardLean = -1.0f;
        for (int i = 0; i < 90; ++i)
        {
            stepWithLaggingHand(false);
            maxBackwardLean = std::max(maxBackwardLean, planner.trunk().mLean);
        }
        EXPECT_LE(maxBackwardLean, 0.14f);
    }

    // K2_REVERSE_CUT: player rig with the 450-count stance circle.
    Rig makeReverseCutRig(float speed = 900.0f)
    {
        Rig rig;
        rig.mActor.mPlayer = true;
        rig.mActor.mStanceRadius = 450.0f;
        rig.mActor.mReverseCutSpeed = speed;
        rig.step(false);
        return rig;
    }

    JPH::Vec3 bladeDirection(const Rig& rig)
    {
        const ChamberPose& pose = *rig.mPlanner.lastPose();
        return (pose.mRotation * rig.mStriker.mBladeAxis).Normalized();
    }

    TEST(WheelPlannerTest, ReverseCutLeftToRightFromShortCharge)
    {
        for (const float charge : { 100.0f, 260.0f })
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            const int chargeSteps = static_cast<int>(charge / 20.0f);
            for (int i = 0; i < chargeSteps; ++i)
                rig.step(true, -20.0f, 0.0f);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

            bool cutStarted = false;
            bool pointedBehindRight = false;
            const float stepCounts = 1500.0f * sDt;
            for (int i = 0; i < 36; ++i)
            {
                const WheelEvents ev = rig.step(true, stepCounts, 0.0f);
                cutStarted = cutStarted || ev.mCutStarted;
                const ChamberPose& pose = *rig.mPlanner.lastPose();
                const JPH::Vec3 blade = bladeDirection(rig);
                if (pose.mHand.GetX() > 0.0f && blade.GetY() < 0.0f)
                    pointedBehindRight = true;
            }
            EXPECT_TRUE(cutStarted) << "charge=" << charge;
            EXPECT_NEAR(rig.mPlanner.cutAngle(), sPi, 1e-3f) << "charge=" << charge;
            EXPECT_TRUE(rig.mPlanner.snapCut()) << "charge=" << charge;
            EXPECT_FALSE(pointedBehindRight) << "charge=" << charge;
        }
    }

    TEST(WheelPlannerTest, ReverseCutRightToLeftFromShortCharge)
    {
        for (const float charge : { 100.0f, 260.0f })
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            const int chargeSteps = static_cast<int>(charge / 20.0f);
            for (int i = 0; i < chargeSteps; ++i)
                rig.step(true, 20.0f, 0.0f);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

            bool cutStarted = false;
            bool pointedBehindLeft = false;
            const float stepCounts = 1500.0f * sDt;
            for (int i = 0; i < 36; ++i)
            {
                const WheelEvents ev = rig.step(true, -stepCounts, 0.0f);
                cutStarted = cutStarted || ev.mCutStarted;
                const ChamberPose& pose = *rig.mPlanner.lastPose();
                const JPH::Vec3 blade = bladeDirection(rig);
                if (pose.mHand.GetX() < 0.0f && blade.GetY() < 0.0f)
                    pointedBehindLeft = true;
            }
            EXPECT_TRUE(cutStarted) << "charge=" << charge;
            EXPECT_NEAR(std::cos(rig.mPlanner.cutAngle()), 1.0f, 1e-4f) << "charge=" << charge;
            EXPECT_NEAR(std::sin(rig.mPlanner.cutAngle()), 0.0f, 1e-3f) << "charge=" << charge;
            EXPECT_TRUE(rig.mPlanner.snapCut()) << "charge=" << charge;
            EXPECT_FALSE(pointedBehindLeft) << "charge=" << charge;
        }
    }

    TEST(WheelPlannerTest, ReverseCutOverheadStraightDown)
    {
        for (const float charge : { 100.0f, 260.0f })
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            const int chargeSteps = static_cast<int>(charge / 20.0f);
            for (int i = 0; i < chargeSteps; ++i)
                rig.step(true, 0.0f, 20.0f);
            ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

            bool cutStarted = false;
            const float stepCounts = 1500.0f * sDt;
            for (int i = 0; i < 36; ++i)
            {
                const WheelEvents ev = rig.step(true, 0.0f, -stepCounts);
                cutStarted = cutStarted || ev.mCutStarted;
            }
            EXPECT_TRUE(cutStarted) << "charge=" << charge;
            EXPECT_NEAR(rig.mPlanner.cutAngle(), 0.5f * sPi, 1e-3f) << "charge=" << charge;
            EXPECT_TRUE(rig.mPlanner.snapCut()) << "charge=" << charge;
        }
    }

    TEST(WheelPlannerTest, ReverseCutSlowStrokeStillReaims)
    {
        Rig rig = makeReverseCutRig();
        rig.step(true);
        for (int i = 0; i < 13; ++i)
            rig.step(true, -20.0f, 0.0f); // 260 counts left
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        const float stepCounts = 500.0f * sDt;
        for (int i = 0; i < 60; ++i)
        {
            const WheelEvents ev = rig.step(true, stepCounts, 0.0f);
            EXPECT_FALSE(ev.mCutStarted);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        }
        EXPECT_GT(rig.mPlanner.stanceX(), 200.0f);
    }

    TEST(WheelPlannerTest, ReverseCutAroundCircleStillReaims)
    {
        Rig rig = makeReverseCutRig();
        rig.step(true);
        const float radius = 260.0f;
        for (int i = 0; i < 13; ++i)
            rig.step(true, -20.0f, 0.0f); // (-260, 0)
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        float theta = sPi;
        const float stepTheta = (2000.0f * sDt) / radius;
        while (theta > 0.5f * sPi)
        {
            const float next = std::max(0.5f * sPi, theta - stepTheta);
            const float dx = radius * (std::cos(next) - std::cos(theta));
            const float dy = radius * (std::sin(next) - std::sin(theta));
            const WheelEvents ev = rig.step(true, dx, dy);
            EXPECT_FALSE(ev.mCutStarted);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
            theta = next;
        }
        EXPECT_NEAR(rig.mPlanner.angle(), 0.5f * sPi, 0.05f);
    }

    TEST(WheelPlannerTest, ReverseCutDisabledAtZeroChangesNothing)
    {
        Rig rig = makeReverseCutRig(0.0f);
        rig.step(true);
        for (int i = 0; i < 5; ++i)
            rig.step(true, -20.0f, 0.0f); // 100 counts left
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        bool pointedBehindRight = false;
        const float stepCounts = 1500.0f * sDt;
        for (int i = 0; i < 24; ++i)
        {
            const WheelEvents ev = rig.step(true, stepCounts, 0.0f);
            EXPECT_FALSE(ev.mCutStarted);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
            const ChamberPose& pose = *rig.mPlanner.lastPose();
            const JPH::Vec3 blade = bladeDirection(rig);
            if (pose.mHand.GetX() > 0.0f && blade.GetY() < 0.0f)
                pointedBehindRight = true;
        }
        EXPECT_GT(rig.mPlanner.stanceX(), 450.0f);
        EXPECT_TRUE(pointedBehindRight);
    }

    TEST(WheelPlannerTest, ReverseCutExclusionsAndOutsideCircle)
    {
        // Outside the stance circle (550 counts), raw drag still triggers even
        // though the stance point is held still for the first 120 counts.
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            for (int i = 0; i < 11; ++i)
                rig.step(true, -50.0f, 0.0f); // 550 counts left
            bool cutStarted = false;
            for (int i = 0; i < 12 && !cutStarted; ++i)
                cutStarted = rig.step(true, 1500.0f * sDt, 0.0f).mCutStarted;
            EXPECT_TRUE(cutStarted);
            EXPECT_NEAR(rig.mPlanner.cutAngle(), sPi, 1e-3f);
        }
        // Exclusions: fists, spear thrust-only lines, NPC, blocking.
        const auto runsCut = [](auto configure, bool blocking = false) {
            Rig rig = makeReverseCutRig();
            configure(rig);
            rig.step(true);
            for (int i = 0; i < 5; ++i)
                rig.step(true, -20.0f, 0.0f);
            for (int i = 0; i < 16; ++i)
                if (rig.step(true, 1500.0f * sDt, 0.0f, blocking).mCutStarted)
                    return true;
            return false;
        };
        EXPECT_FALSE(runsCut([](Rig& r) { r.mStriker.mLines = &fistLines(); }));
        EXPECT_FALSE(runsCut([](Rig& r) { r.mStriker.mSpearThrusts = true; }));
        EXPECT_FALSE(runsCut([](Rig& r) { r.mActor.mPlayer = false; }));
        EXPECT_FALSE(runsCut([](Rig&) {}, true));
    }

    TEST(WheelPlannerTest, ReverseCutResetsAndMinimumRadius)
    {
        // Under 60 counts does not trigger; 60 counts with 0 pause at 1000 counts/s does.
        {
            Rig shortRig = makeReverseCutRig();
            shortRig.step(true);
            shortRig.step(true, -50.0f, 0.0f);
            bool cut = false;
            for (int i = 0; i < 16; ++i)
                cut = cut || shortRig.step(true, 1500.0f * sDt, 0.0f).mCutStarted;
            EXPECT_FALSE(cut);

            Rig minRig = makeReverseCutRig();
            minRig.step(true);
            minRig.step(true, -60.0f, 0.0f);
            bool minCut = false;
            for (int i = 0; i < 16 && !minCut; ++i)
                minCut = minRig.step(true, 1000.0f * sDt, 0.0f).mCutStarted;
            EXPECT_TRUE(minCut);
            EXPECT_NEAR(minRig.mPlanner.cutAngle(), sPi, 1e-3f);
        }
        // Outward move (> 10 counts) restarts the run so one fast step is not enough.
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            for (int i = 0; i < 13; ++i)
                rig.step(true, -20.0f, 0.0f); // -260 (need = 104)
            for (int i = 0; i < 9; ++i)
                rig.step(true, 10.0f, 0.0f); // 90 back (< 104, px = -170)
            rig.step(true, -15.0f, 0.0f); // > 10 outward -> reset (px = -185, new need = 74)
            EXPECT_FALSE(rig.step(true, 30.0f, 0.0f).mCutStarted); // 30 < 74, would have been 120 >= 104
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        }
        // 0.1 s without movement restarts the run.
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            for (int i = 0; i < 13; ++i)
                rig.step(true, -20.0f, 0.0f); // -260 (need = 104)
            for (int i = 0; i < 9; ++i)
                rig.step(true, 10.0f, 0.0f); // 90 back (px = -170)
            for (int i = 0; i < 6; ++i)
                rig.step(true, 0.0f, 0.0f); // 0.1 s idle -> reset (new need = 68)
            EXPECT_FALSE(rig.step(true, 30.0f, 0.0f).mCutStarted);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        }
        // Leaving the 35-degree cone restarts the run.
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            for (int i = 0; i < 13; ++i)
                rig.step(true, -20.0f, 0.0f); // -260 (need = 104)
            for (int i = 0; i < 6; ++i)
                rig.step(true, 10.0f, 0.0f); // 60 back
            rig.step(true, 0.0f, 80.0f); // 53 deg > 35 deg -> reset
            EXPECT_FALSE(rig.step(true, 50.0f, 0.0f).mCutStarted);
            EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        }
        // Point guard stays in point guard on a modest drag, never reverse-cuts.
        {
            Rig rig = makeReverseCutRig();
            makePointRig(rig);
            rig.mActor.mStanceRadius = 450.0f;
            rig.mActor.mReverseCutSpeed = 900.0f;
            for (int i = 0; i < 10; ++i)
                rig.step(true);
            ASSERT_TRUE(rig.mPlanner.pointing());
            for (int i = 0; i < 5; ++i)
                rig.step(true, -20.0f, 0.0f);
            for (int i = 0; i < 8; ++i)
                EXPECT_FALSE(rig.step(true, 25.0f, 0.0f).mCutStarted);
            EXPECT_TRUE(rig.mPlanner.pointing());
        }
    }

    // Slow cross past the middle ends the back run at r0 + 40, so pushing on
    // outward on the opposite side never fires an unwanted reverse cut.
    TEST(WheelPlannerTest, ReverseCutSlowCrossThenOutwardPushNeverCuts)
    {
        for (const float charge : { 100.0f, 260.0f })
        {
            for (const float slowSpeed : { 300.0f, 500.0f, 800.0f })
            {
                for (const float fastSpeed : { 1200.0f, 2500.0f })
                {
                    Rig rig = makeReverseCutRig();
                    rig.step(true);
                    const int chargeSteps = static_cast<int>(charge / 20.0f);
                    for (int i = 0; i < chargeSteps; ++i)
                        rig.step(true, -20.0f, 0.0f);
                    ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

                    bool cut = false;
                    const float slowStep = slowSpeed * sDt;
                    while (rig.mPlanner.stanceX() < 60.0f)
                        cut = cut || rig.step(true, slowStep, 0.0f).mCutStarted;
                    const float fastStep = fastSpeed * sDt;
                    for (int i = 0; i < 18; ++i)
                        cut = cut || rig.step(true, fastStep, 0.0f).mCutStarted;
                    EXPECT_FALSE(cut) << "charge=" << charge << " slow=" << slowSpeed << " fast=" << fastSpeed;
                    EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
                }
            }
        }
    }

    TEST(WheelPlannerTest, ReverseCutMinimumChargeAt1000AndAccessors)
    {
        // Short charge of 60 swung at 1,000 counts/s still cuts cleanly.
        {
            Rig rig = makeReverseCutRig();
            rig.step(true);
            for (int i = 0; i < 3; ++i)
                rig.step(true, -20.0f, 0.0f);
            bool cut = false;
            for (int i = 0; i < 16 && !cut; ++i)
                cut = rig.step(true, 1000.0f * sDt, 0.0f).mCutStarted;
            EXPECT_TRUE(cut);
            EXPECT_STREQ(rig.mPlanner.lastCutBegan(), "reverse");
            EXPECT_GE(rig.mPlanner.strokeSpeed(), 900.0f);
        }
        // Verify the other three cut origins reported by lastCutBegan().
        {
            Rig clickRig = makeReverseCutRig();
            clickRig.click();
            clickRig.until(WheelStage::Cut);
            EXPECT_STREQ(clickRig.mPlanner.lastCutBegan(), "click");

            Rig strokeRig = makeReverseCutRig();
            strokeRig.mActor.mStanceRadius = 300.0f;
            strokeRig.mActor.mReverseCutSpeed = 0.0f;
            windDeepAndCut(strokeRig);
            EXPECT_STREQ(strokeRig.mPlanner.lastCutBegan(), "stroke");

            Rig flickRig = makeReverseCutRig();
            flickRig.step(true);
            for (int i = 0; i < 10; ++i)
                flickRig.step(true, -25.0f, 0.0f); // -250 (> 0.3 * 450 = 135)
            for (int i = 0; i < 6; ++i)
                flickRig.step(true, 0.0f, 0.0f); // settle velocity so 1st flick step > 3500
            flickRig.step(true, 110.0f, 0.0f); // 6600 counts/s -> filtered ~3667 > sSnapSpeed
            ASSERT_EQ(flickRig.mPlanner.stage(), WheelStage::Cut);
            EXPECT_STREQ(flickRig.mPlanner.lastCutBegan(), "flick");
        }
    }

    TEST(WheelPlannerTest, ExplicitClickTapWaitsForFullGuardAndIgnoresMidSwingSpam)
    {
        Rig rig;
        rig.mActor.mPlayer = true;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mClickCommitCut = 0.78f;
        rig.mActor.mExplicitClickTap = true;
        rig.mActor.mDaggerThrust = true;
        rig.step(false);

        // 1. Clean quick tap from Guard starts Wind -> Cut -> Recover -> Guard.
        const WheelEvents start = rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, false, true);
        ASSERT_TRUE(start.mClick);
        ASSERT_TRUE(start.mPress);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        // 2. Rapid spam taps during Wind, Cut (< 0.78 and > 0.78), follow-through
        //    hold, and Recover must ALL be ignored (never queued, never cutting short).
        int cutsStarted = 0;
        int spamIgnored = 0;
        bool sawWind = false;
        bool sawLateCut = false;
        bool sawRecover = false;
        for (int i = 0; i < 240; ++i)
        {
            const WheelStage st = rig.mPlanner.stage();
            const bool spamNow = (st == WheelStage::Wind) || (st == WheelStage::Cut) || (st == WheelStage::Recover);
            if (st == WheelStage::Wind)
                sawWind = true;
            if (st == WheelStage::Cut && rig.mPlanner.cut() >= 0.80f)
                sawLateCut = true;
            if (st == WheelStage::Recover)
                sawRecover = true;
            const WheelEvents ev = rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, false, spamNow);
            if (spamNow)
            {
                EXPECT_FALSE(ev.mClick);
                EXPECT_FALSE(ev.mPress);
                ++spamIgnored;
            }
            if (ev.mCutStarted)
                ++cutsStarted;
            if (sawRecover && rig.mPlanner.stage() == WheelStage::Guard)
                break;
        }
        EXPECT_TRUE(sawWind);
        EXPECT_TRUE(sawLateCut);
        EXPECT_TRUE(sawRecover);
        EXPECT_GT(spamIgnored, 10);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Guard);

        // Idle steps after reaching Guard: NO queued phantom second cut fires!
        for (int i = 0; i < 30; ++i)
        {
            const WheelEvents ev = rig.step(false);
            EXPECT_FALSE(ev.mClick);
            if (ev.mCutStarted)
                ++cutsStarted;
        }
        EXPECT_EQ(cutsStarted, 1);

        // 3. Once fully back in Guard, a fresh tap fires the second swing immediately.
        const WheelEvents second = rig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, false, true);
        EXPECT_TRUE(second.mClick);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Wind);

        // 4. Lowering a block into block-recovery still permits an immediate riposte tap.
        Rig riposteRig;
        riposteRig.mActor.mPlayer = true;
        riposteRig.mActor.mSkill = 100.0f;
        riposteRig.mActor.mExplicitClickTap = true;
        riposteRig.step(false);
        for (int i = 0; i < 10; ++i)
            riposteRig.step(false, 0.0f, 0.0f, true);
        riposteRig.step(false, 0.0f, 0.0f, false); // enters block Recover
        ASSERT_EQ(riposteRig.mPlanner.stage(), WheelStage::Recover);
        const WheelEvents riposte = riposteRig.step(false, 0.0f, 0.0f, false, WheelGuardZone::Middle, false, true);
        EXPECT_TRUE(riposte.mClick);
        EXPECT_EQ(riposteRig.mPlanner.stage(), WheelStage::Wind);
    }

    TEST(WheelPlannerTest, ExplicitClickTapCancelsUndraggedHoldAndKeepsDragCombos)
    {
        Rig rig;
        rig.mActor.mPlayer = true;
        rig.mActor.mSkill = 100.0f;
        rig.mActor.mClickCommitCut = 0.78f;
        rig.mActor.mExplicitClickTap = true;
        rig.mActor.mStanceRadius = 450.0f;
        rig.mActor.mReverseCutSpeed = 900.0f;
        rig.step(false);

        // 1. Holding mHeld without dragging (representing > 500 ms undragged hold)
        //    and releasing must cancel cleanly with ZERO click attack.
        for (int i = 0; i < 20; ++i)
            rig.step(true, 0.0f, 0.0f);
        const WheelEvents releaseEv = rig.step(false, 0.0f, 0.0f);
        EXPECT_FALSE(releaseEv.mClick);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Guard);
        for (int i = 0; i < 15; ++i)
        {
            const WheelEvents ev = rig.step(false);
            EXPECT_FALSE(ev.mClick);
            EXPECT_FALSE(ev.mCutStarted);
        }

        // 2. Held Aim Wheel drag + flick still winds up and cuts normally.
        rig.step(true, 0.0f, 0.0f);
        for (int i = 0; i < 10; ++i)
            rig.step(true, -25.0f, 0.0f);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        bool dragCut = false;
        for (int i = 0; i < 16 && !dragCut; ++i)
            dragCut = rig.step(true, 1000.0f * sDt, 0.0f).mCutStarted;
        EXPECT_TRUE(dragCut);
        EXPECT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
    }

    TEST(WheelPlannerTest, NpcQueuedComboChecksReachOnStart)
    {
        WheelPlanner planner;
        WheelStriker striker;
        striker.mTip = 55.0f;
        WheelActor actor;
        actor.mPlayer = false;
        actor.mSkill = 100.0f;
        actor.mComboSecond = 1.0f;
        actor.mComboThird = 1.0f;
        actor.mComboMaxFollowUps = 3;
        WheelHooks hooks;
        WheelAimInput aim;
        aim.mPlayer = false;
        aim.mFoe = JPH::Vec3(0.0f, 70.0f, 0.0f);

        WheelInput in;
        in.mDt = sDt;
        in.mArmLength = 55.0f;
        WheelEvents ev;
        planner.step(in, striker, actor, hooks, &aim, ev);

        // Press and release -> opener click with a 3-hit combo queued.
        in.mHeld = true;
        planner.step(in, striker, actor, hooks, &aim, ev);
        in.mHeld = false;
        planner.step(in, striker, actor, hooks, &aim, ev);
        ASSERT_TRUE(ev.mClick);
        ASSERT_EQ(planner.comboLeft(), 2);

        // Advance through cut 1; verify cut stage is reported as Cut even while comboLeft > 0.
        bool sawCutWithComboLeft = false;
        bool chainedToSecond = false;
        for (int i = 0; i < 120 && !chainedToSecond; ++i)
        {
            ev = {};
            planner.step(in, striker, actor, hooks, &aim, ev);
            if (planner.stage() == WheelStage::Cut && planner.comboLeft() > 0)
                sawCutWithComboLeft = true;
            if (ev.mChained)
                chainedToSecond = true;
        }
        EXPECT_TRUE(sawCutWithComboLeft);
        ASSERT_TRUE(chainedToSecond);
        EXPECT_TRUE(planner.comboQueued());

        // Move the foe far out of reach BEFORE the queued 2nd cut starts (while recovering
        // back to Guard): must cancel cleanly without clicking or starting a 2nd cut!
        aim.mFoe = JPH::Vec3(0.0f, 220.0f, 0.0f);
        bool secondClicked = false, secondCut = false;
        for (int i = 0; i < 60; ++i)
        {
            ev = {};
            planner.step(in, striker, actor, hooks, &aim, ev);
            secondClicked = secondClicked || ev.mClick;
            secondCut = secondCut || ev.mCutStarted;
        }
        EXPECT_FALSE(secondClicked);
        EXPECT_FALSE(secondCut);
        EXPECT_EQ(planner.stage(), WheelStage::Guard);
        EXPECT_EQ(planner.comboLeft(), 0);
        EXPECT_FALSE(planner.comboQueued());
    }

    TEST(WheelPlannerTest, PlayerNeverAutoStoopsInGuardAndCapsCombinedForwardLean)
    {
        WheelPlanner planner;
        WheelStriker striker;
        striker.mTip = 57.0f;
        striker.mTwoHanded = true;
        WheelActor actor;
        actor.mPlayer = true;
        actor.mSkill = 50.0f;
        WheelHooks hooks;
        WheelAimInput aim;
        aim.mPlayer = true;
        aim.mLookPitch = 0.65f; // looking down at a low creature / downed foe
        aim.mFoe = JPH::Vec3(0.0f, 55.0f, -35.0f);
        aim.mFoeDowned = true;

        WheelInput in;
        in.mDt = sDt;
        in.mArmLength = 55.0f;
        // Simulate hand lagging behind target so torso assist pushes forward lean too.
        in.mHand = JPH::Vec3(0.0f, -30.0f, 30.0f);
        WheelEvents ev;

        // 1. Standing in Guard over a downed foe/rat: zero automatic stoop, upright trunk.
        for (int i = 0; i < 60; ++i)
            planner.step(in, striker, actor, hooks, &aim, ev);
        ASSERT_EQ(planner.stage(), WheelStage::Guard);
        EXPECT_FLOAT_EQ(planner.trunk().mLow, 0.0f);
        EXPECT_GE(planner.trunk().mLean, -0.01f);

        // 2. Enter Wind and Cut: stoop eases in smoothly (no single-step snap) and combined
        //    forward lean (stoop + torso assist + 2H cut) never exceeds 0.52 rad.
        in.mHeld = true;
        planner.step(in, striker, actor, hooks, &aim, ev);
        in.mHeld = false;
        planner.step(in, striker, actor, hooks, &aim, ev);
        ASSERT_EQ(planner.stage(), WheelStage::Wind);

        float prevLow = planner.trunk().mLow;
        float maxLow = 0.0f;
        float minLean = 0.0f;
        bool sawCut = false;
        bool sawRecover = false;
        for (int i = 0; i < 180; ++i)
        {
            ev = {};
            planner.step(in, striker, actor, hooks, &aim, ev);
            const float low = planner.trunk().mLow;
            const float lean = planner.trunk().mLean;
            EXPECT_LE(std::abs(low - prevLow), 5.5f * sDt + 1e-4f);
            prevLow = low;
            maxLow = std::max(maxLow, low);
            minLean = std::min(minLean, lean);
            EXPECT_GE(lean, -0.50f - 1e-5f);
            if (lean < 0.0f)
                EXPECT_LE(std::hypot(-lean, planner.trunk().mRoll), 0.50f + 1e-5f);
            if (planner.stage() == WheelStage::Cut)
                sawCut = true;
            if (planner.stage() == WheelStage::Recover)
                sawRecover = true;
            if (sawRecover && planner.stage() == WheelStage::Guard)
                break;
        }
        EXPECT_TRUE(sawCut);
        EXPECT_TRUE(sawRecover);
        EXPECT_GT(maxLow, 0.5f); // still stoops during Wind/Cut to reach low targets
        EXPECT_GE(minLean, -0.52f - 1e-5f);

        // 3. After returning to Guard, stoop eases cleanly back to 0 without snapping.
        for (int i = 0; i < 45; ++i)
        {
            ev = {};
            planner.step(in, striker, actor, hooks, &aim, ev);
            const float low = planner.trunk().mLow;
            EXPECT_LE(std::abs(low - prevLow), 5.5f * sDt + 1e-4f);
            prevLow = low;
        }
        EXPECT_EQ(planner.stage(), WheelStage::Guard);
        EXPECT_NEAR(planner.trunk().mLow, 0.0f, 1e-4f);
        EXPECT_GE(planner.trunk().mLean, -0.01f);
    }

    TEST(WheelPlannerTest, RunningWideHaftCapsCombinedTrunkTilt)
    {
        WheelPlanner planner;
        WheelStriker striker;
        striker.mTip = 85.0f;
        striker.mTwoHanded = true;
        striker.mWideSpearGrip = true;
        WheelActor actor;
        actor.mPlayer = true;
        actor.mSkill = 80.0f;
        WheelHooks hooks;
        WheelAimInput aim;
        aim.mPlayer = true;
        aim.mLookPitch = 0.55f;

        WheelInput in;
        in.mDt = sDt;
        in.mArmLength = 55.0f;
        in.mHand = JPH::Vec3(35.0f, -25.0f, 35.0f);
        in.mBodyVelocity = JPH::Vec3(200.0f, 220.0f, 0.0f); // running (~297 u/s)
        WheelEvents ev;

        in.mHeld = true;
        planner.step(in, striker, actor, hooks, &aim, ev);
        in.mHeld = false;
        planner.step(in, striker, actor, hooks, &aim, ev);
        for (int i = 0; i < 120; ++i)
        {
            ev = {};
            planner.step(in, striker, actor, hooks, &aim, ev);
            const float tilt = std::hypot(planner.trunk().mLean, planner.trunk().mRoll);
            EXPECT_LE(tilt, 0.08f + 1e-4f);
        }
    }

    TEST(WheelPlannerTest, CommittedManualCutAdvancesAtWeaponPaceWithoutExtraDrag)
    {
        // A manual held drag that triggers a cut finishes at weapon cut pace even if the
        // mouse stops moving or jitters slightly backward, while a deliberate pull-back still feints.
        Rig cutRig;
        cutRig.until(WheelStage::Guard);
        for (int i = 0; i < 12 && cutRig.mPlanner.stage() != WheelStage::Wind; ++i)
            cutRig.step(true, 0.0f, 120.0f);
        for (int i = 0; i < 30 && cutRig.mPlanner.wind() < 0.85f; ++i)
            cutRig.step(true, 0.0f, 80.0f);
        for (int i = 0; i < 10 && cutRig.mPlanner.stage() != WheelStage::Cut; ++i)
            cutRig.step(true, 0.0f, -150.0f);
        ASSERT_EQ(cutRig.mPlanner.stage(), WheelStage::Cut);

        // Stop dragging (and add tiny -5 count jitter): cut must finish cleanly within 0.35 s!
        float elapsed = 0.0f;
        for (int i = 0; i < 25 && cutRig.mPlanner.cut() < 1.0f; ++i)
        {
            cutRig.step(true, 0.0f, 5.0f); // tiny opposite jitter (< 20 counts)
            elapsed += sDt;
        }
        EXPECT_GE(cutRig.mPlanner.cut(), 0.99f);
        EXPECT_LE(elapsed, 0.35f);

        // Deliberate pull-back while in early cut still retracts/feints.
        Rig feintRig;
        feintRig.until(WheelStage::Guard);
        for (int i = 0; i < 12 && feintRig.mPlanner.stage() != WheelStage::Wind; ++i)
            feintRig.step(true, 0.0f, 120.0f);
        for (int i = 0; i < 30 && feintRig.mPlanner.wind() < 0.85f; ++i)
            feintRig.step(true, 0.0f, 80.0f);
        for (int i = 0; i < 10 && feintRig.mPlanner.stage() != WheelStage::Cut; ++i)
            feintRig.step(true, 0.0f, -150.0f);
        ASSERT_EQ(feintRig.mPlanner.stage(), WheelStage::Cut);
        bool feinted = false;
        for (int i = 0; i < 20; ++i)
        {
            const WheelEvents ev = feintRig.step(true, 0.0f, 220.0f);
            feinted = feinted || ev.mFeintFatigue > 0.0f;
            if (feintRig.mPlanner.stage() == WheelStage::Wind)
                break;
        }
        EXPECT_TRUE(feinted || feintRig.mPlanner.stage() == WheelStage::Wind);
    }
}
