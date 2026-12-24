#include <ragdollcore/fiststeer.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    constexpr float sDt = 1.0f / 60.0f;

    struct WheelRig
    {
        FistSteer mSteer;
        FistSteerInput mInput;
        FistSteerSettings mSettings;
        FistSteerOutput mLast;
        std::vector<FistSteerPunch> mPunches;

        void stepOnce(float dx = 0.0f, float dy = 0.0f)
        {
            mInput.mDt = sDt;
            mInput.mDragRight = dx;
            mInput.mDragUp = dy;
            mLast = mSteer.step(mInput, mSettings);
            if (mLast.mLeftPunch)
                mPunches.push_back(*mLast.mLeftPunch);
            if (mLast.mRightPunch)
                mPunches.push_back(*mLast.mRightPunch);
            mInput.mLeft.mTap = mInput.mRight.mTap = false;
            mInput.mDragRight = mInput.mDragUp = 0.0f;
        }

        void run(int steps, float dxPerStep = 0.0f, float dyPerStep = 0.0f)
        {
            for (int i = 0; i < steps; ++i)
                stepOnce(dxPerStep, dyPerStep);
        }

        // Quick LMB tap pulse (RagdollTapDrag::QuickAttack).
        void tap()
        {
            mInput.mRight.mHeld = false;
            mInput.mRight.mTap = true;
            stepOnce();
        }
    };

    TEST(FistSteerTest, QuickTapAlternatesSnappyLeftAndRightJabs)
    {
        WheelRig rig;
        rig.tap();
        ASSERT_EQ(rig.mPunches.size(), 1u);
        EXPECT_EQ(rig.mPunches[0].mHand, FistHand::Left);
        EXPECT_EQ(rig.mPunches[0].mKind, PunchKind::Straight);
        EXPECT_TRUE(rig.mPunches[0].mIsJab);
        EXPECT_FALSE(rig.mPunches[0].mIsFinisher);
        EXPECT_TRUE(rig.mPunches[0].mRapidCombo);
        EXPECT_FALSE(rig.mPunches[0].mWound);

        // Consecutive light LMB taps strictly alternate Left Jab <-> Right Jab.
        rig.run(18);
        rig.tap();
        rig.run(18);
        rig.tap();
        rig.run(18);
        rig.tap();

        ASSERT_EQ(rig.mPunches.size(), 4u);
        const std::array<FistHand, 4> expectedHands{
            FistHand::Left, FistHand::Right, FistHand::Left, FistHand::Right
        };
        for (std::size_t i = 0; i < 4; ++i)
        {
            EXPECT_EQ(rig.mPunches[i].mHand, expectedHands[i]);
            EXPECT_EQ(rig.mPunches[i].mKind, PunchKind::Straight);
            EXPECT_TRUE(rig.mPunches[i].mIsJab);
            EXPECT_FALSE(rig.mPunches[i].mIsFinisher);
            EXPECT_FALSE(rig.mPunches[i].mWound);
        }

        // Crouched taps alternate Left <-> Right body jabs.
        rig.run(20);
        rig.mInput.mCrouched = true;
        rig.tap();
        rig.run(18);
        rig.tap();
        ASSERT_EQ(rig.mPunches.size(), 6u);
        EXPECT_EQ(rig.mPunches[4].mHand, FistHand::Left);
        EXPECT_EQ(rig.mPunches[4].mKind, PunchKind::Body);
        EXPECT_EQ(rig.mPunches[5].mHand, FistHand::Right);
        EXPECT_EQ(rig.mPunches[5].mKind, PunchKind::Body);
    }

    TEST(FistSteerTest, LeftClicksAlwaysAlternateHandsAndOverlapOppositeHandLaunch)
    {
        // 1. Slow casual clicks (1.2 s apart, past combo reset) still alternate L -> R -> L -> R.
        WheelRig slow;
        for (int i = 0; i < 4; ++i)
        {
            slow.tap();
            slow.run(72);
        }
        ASSERT_EQ(slow.mPunches.size(), 4u);
        EXPECT_EQ(slow.mPunches[0].mHand, FistHand::Left);
        EXPECT_EQ(slow.mPunches[1].mHand, FistHand::Right);
        EXPECT_EQ(slow.mPunches[2].mHand, FistHand::Left);
        EXPECT_EQ(slow.mPunches[3].mHand, FistHand::Right);

        // 2. Overlapping 1-2 launch: while left jab is still busy in peak/hold
        // (mBusy=true) but no longer blocking opposite (mBlocksOpposite=false),
        // the queued right cross launches immediately once the beat gap elapses!
        WheelRig overlap;
        overlap.mSettings.mComboMinGap = 0.20f;
        overlap.tap(); // Left jab
        ASSERT_EQ(overlap.mPunches.size(), 1u);
        EXPECT_EQ(overlap.mPunches[0].mHand, FistHand::Left);

        overlap.mInput.mLeft.mBusy = true;
        overlap.mInput.mLeft.mBlocksOpposite = true;
        overlap.tap(); // spam click 1
        overlap.tap(); // spam click 2 (must NOT skip Right!)
        overlap.run(12); // past 0.20 s gap, still blocked by early cut
        EXPECT_EQ(overlap.mPunches.size(), 1u);

        overlap.mInput.mLeft.mBlocksOpposite = false; // jab passes 72% cut while still busy!
        overlap.stepOnce();
        ASSERT_EQ(overlap.mPunches.size(), 2u);
        EXPECT_EQ(overlap.mPunches[1].mHand, FistHand::Right);
    }

    TEST(FistSteerTest, AimWheelDragFlickThrowsAndGentleReleaseCancelsLikeWeapons)
    {
        // 1. Drag right to wind up Right Hook -> flick left across -> throws Right Hook while still held!
        WheelRig rig;
        rig.mInput.mRight.mHeld = true;
        rig.run(10, 28.0f, 0.0f); // +280 counts right (~87.5% full wind-up)
        EXPECT_TRUE(rig.mLast.mWheelActive);
        EXPECT_GT(rig.mLast.mWheelDraw, 0.80f);
        EXPECT_EQ(rig.mLast.mWheelHand, FistHand::Right);
        EXPECT_EQ(rig.mLast.mWheelKind, PunchKind::Hook);
        ASSERT_TRUE(rig.mLast.mRight.has_value());
        EXPECT_FALSE(rig.mLast.mLeft.has_value());
        EXPECT_TRUE(rig.mPunches.empty());

        // Fast flick back to the left (-45 counts/frame x 2 = -90 counts at 2700 counts/s).
        rig.run(2, -45.0f, 0.0f);
        ASSERT_EQ(rig.mPunches.size(), 1u);
        EXPECT_EQ(rig.mPunches[0].mHand, FistHand::Right);
        EXPECT_EQ(rig.mPunches[0].mKind, PunchKind::Hook);
        EXPECT_TRUE(rig.mPunches[0].mWound);
        EXPECT_GT(rig.mPunches[0].mPower, 0.85f);
        EXPECT_TRUE(rig.mPunches[0].mIsFinisher);

        // Follow-through motion right after flick must NOT wind a ghost opposite punch until settled.
        rig.run(3, -35.0f, 0.0f);
        EXPECT_FALSE(rig.mLast.mWheelActive);

        // Quiet down for settle (~0.10 s), then wind Left Hook (drag left) and flick right!
        rig.run(8, 0.0f, 0.0f);
        rig.run(10, -26.0f, 0.0f); // drag left -> Left Hook!
        EXPECT_TRUE(rig.mLast.mWheelActive);
        EXPECT_EQ(rig.mLast.mWheelHand, FistHand::Left);
        ASSERT_TRUE(rig.mLast.mLeft.has_value());
        rig.run(2, 45.0f, 0.0f); // flick right!
        ASSERT_EQ(rig.mPunches.size(), 2u);
        EXPECT_EQ(rig.mPunches[1].mHand, FistHand::Left);
        EXPECT_EQ(rig.mPunches[1].mKind, PunchKind::Hook);
        EXPECT_TRUE(rig.mPunches[1].mWound);

        // 2. Gentle release without flicking cancels cleanly back to guard (ZERO punch!).
        WheelRig cancelRig;
        cancelRig.mInput.mRight.mHeld = true;
        cancelRig.run(10, 0.0f, -25.0f); // wind uppercut down
        EXPECT_TRUE(cancelRig.mLast.mWheelActive);
        EXPECT_EQ(cancelRig.mLast.mWheelKind, PunchKind::Uppercut);
        cancelRig.mInput.mRight.mHeld = false;
        cancelRig.run(3);
        EXPECT_TRUE(cancelRig.mPunches.empty());
        EXPECT_FALSE(cancelRig.mLast.mWheelActive);
        EXPECT_FALSE(cancelRig.mLast.mLeft.has_value());
        EXPECT_FALSE(cancelRig.mLast.mRight.has_value());
    }

    TEST(FistSteerTest, AimWheelMapsAllEightBoxingSectorsNaturally)
    {
        constexpr float deg = std::numbers::pi_v<float> / 180.0f;

        const auto rightHook = fistWheelSector(0.0f * deg, FistHand::Left, false);
        EXPECT_EQ(rightHook.mHand, FistHand::Right);
        EXPECT_EQ(rightHook.mKind, PunchKind::Hook);

        const auto rightCross = fistWheelSector(45.0f * deg, FistHand::Left, false);
        EXPECT_EQ(rightCross.mHand, FistHand::Right);
        EXPECT_EQ(fistLines()[rightCross.mLine].mName, "long cross");

        const auto overhand = fistWheelSector(90.0f * deg, FistHand::Right, false);
        EXPECT_EQ(overhand.mHand, FistHand::Right);
        EXPECT_EQ(fistLines()[overhand.mLine].mName, "overhand");

        const auto leftCross = fistWheelSector(135.0f * deg, FistHand::Right, false);
        EXPECT_EQ(leftCross.mHand, FistHand::Left);
        EXPECT_EQ(fistLines()[leftCross.mLine].mName, "long cross");

        const auto leftHook = fistWheelSector(180.0f * deg, FistHand::Right, false);
        EXPECT_EQ(leftHook.mHand, FistHand::Left);
        EXPECT_EQ(leftHook.mKind, PunchKind::Hook);

        const auto leftUpper = fistWheelSector(225.0f * deg, FistHand::Right, false);
        EXPECT_EQ(leftUpper.mHand, FistHand::Left);
        EXPECT_EQ(leftUpper.mKind, PunchKind::Uppercut);

        const auto downUpper = fistWheelSector(270.0f * deg, FistHand::Left, false);
        EXPECT_EQ(downUpper.mHand, FistHand::Left);
        EXPECT_EQ(downUpper.mKind, PunchKind::Uppercut);

        const auto crouchedBody = fistWheelSector(270.0f * deg, FistHand::Right, true);
        EXPECT_EQ(crouchedBody.mHand, FistHand::Right);
        EXPECT_EQ(crouchedBody.mKind, PunchKind::Body);

        const auto rightUpper = fistWheelSector(315.0f * deg, FistHand::Left, false);
        EXPECT_EQ(rightUpper.mHand, FistHand::Right);
        EXPECT_EQ(rightUpper.mKind, PunchKind::Uppercut);
    }

    TEST(FistSteerTest, SlowInwardDragReAimsWithoutPrematureFlickAndGuardCancelsWheel)
    {
        WheelRig rig;
        rig.mInput.mRight.mHeld = true;
        rig.run(10, 24.0f, 0.0f); // wind right (+240)
        EXPECT_EQ(rig.mLast.mWheelHand, FistHand::Right);

        // Slowly glide back across center (3 counts/step = 180 counts/s < 520 flick speed).
        rig.run(120, -3.5f, 0.0f);
        EXPECT_TRUE(rig.mPunches.empty());
        EXPECT_EQ(rig.mLast.mWheelHand, FistHand::Left);

        // Raising guard cancels wheel cleanly with zero ghost punch.
        rig.mInput.mBlocked = true;
        rig.mInput.mRight.mHeld = false;
        rig.run(3);
        EXPECT_TRUE(rig.mPunches.empty());
        EXPECT_FALSE(rig.mLast.mWheelActive);
    }

    TEST(FistSteerTest, BufferedTapWaitsForBusyHandWithoutCancellingActivePunch)
    {
        WheelRig rig;
        rig.mInput.mLeft.mBusy = true;
        rig.tap();
        EXPECT_TRUE(rig.mPunches.empty());

        rig.run(10);
        EXPECT_TRUE(rig.mPunches.empty());
        rig.mInput.mLeft.mBusy = false;
        rig.stepOnce();
        ASSERT_EQ(rig.mPunches.size(), 1u);
        EXPECT_EQ(rig.mPunches[0].mHand, FistHand::Left);

        // Stale buffer (> 0.60 s) expires cleanly instead of firing late.
        WheelRig stale;
        stale.mInput.mLeft.mBusy = true;
        stale.tap();
        stale.run(40);
        stale.mInput.mLeft.mBusy = false;
        stale.run(2);
        EXPECT_TRUE(stale.mPunches.empty());
    }

    TEST(FistSteerTest, LinePunchStartsSeamlesslyFromCoilOrigin)
    {
        const AttackLine& hook = fistLines()[fistLineIndex(PunchKind::Hook)];
        const PunchTiming timing = punchTiming(PunchKind::Hook, 0.5f, 1.0f);
        const JPH::Vec3 from(-20.0f, 9.0f, 12.0f);
        const FistPunchPose start = fistLinePunchPose(hook, FistHand::Left, timing, 0.0f, &from);
        EXPECT_TRUE(start.mHand.IsClose(from, 1e-3f));
        const FistPunchPose plain = fistLinePunchPose(hook, FistHand::Left, timing, timing.mWind + 0.5f * timing.mCut);
        const FistPunchPose wound
            = fistLinePunchPose(hook, FistHand::Left, timing, timing.mWind + 0.5f * timing.mCut, &from);
        EXPECT_TRUE(wound.mHand.IsClose(plain.mHand, 1e-3f));
        EXPECT_TRUE(wound.mStriking);
    }

    TEST(FistSteerTest, SingleClickAndNoDragShortHoldThrowQuickJabWhileDraggedReleaseCancels)
    {
        // 1. Single click with a simultaneous press-latch (mTap=true, mHeld=true) still jabs immediately.
        WheelRig clickRig;
        clickRig.mInput.mRight.mTap = true;
        clickRig.mInput.mRight.mHeld = true;
        clickRig.stepOnce();
        clickRig.mInput.mRight.mTap = false;
        clickRig.mInput.mRight.mHeld = false;
        ASSERT_EQ(clickRig.mPunches.size(), 1u);
        EXPECT_TRUE(clickRig.mPunches[0].mIsJab);
        EXPECT_EQ(clickRig.mPunches[0].mHand, FistHand::Left);

        // 2. Casual slightly-slower click (~0.20s hold with zero drag, then release) also throws a quick jab.
        WheelRig slowClickRig;
        slowClickRig.mInput.mRight.mHeld = true;
        slowClickRig.run(12, 0.0f, 0.0f);
        EXPECT_TRUE(slowClickRig.mPunches.empty());
        slowClickRig.mInput.mRight.mHeld = false;
        slowClickRig.stepOnce();
        ASSERT_EQ(slowClickRig.mPunches.size(), 1u);
        EXPECT_TRUE(slowClickRig.mPunches[0].mIsJab);
        EXPECT_EQ(slowClickRig.mPunches[0].mHand, FistHand::Left);

        // 3. Releasing after an Aim Wheel flick must NOT throw a second ghost jab.
        WheelRig flickRig;
        flickRig.mInput.mRight.mHeld = true;
        flickRig.run(10, 26.0f, 0.0f); // drag right -> Right Hook
        flickRig.run(2, -45.0f, 0.0f); // flick left -> throws hook
        ASSERT_EQ(flickRig.mPunches.size(), 1u);
        flickRig.run(10, 0.0f, 0.0f); // settle
        flickRig.mInput.mRight.mHeld = false;
        flickRig.run(3);
        EXPECT_EQ(flickRig.mPunches.size(), 1u);
    }

    TEST(FistSteerTest, DualHandButtonsMapLmbToLeftHandAndRmbToRightHandForTapsAndAimWheel)
    {
        // 1. Quick taps: LMB (mLeft) always throws Left, RMB (mRight) always throws Right!
        WheelRig rig;
        rig.mInput.mDualHandButtons = true;
        rig.mSettings.mComboMinGap = 0.20f;

        rig.mInput.mLeft.mTap = true;
        rig.stepOnce();
        ASSERT_EQ(rig.mPunches.size(), 1u);
        EXPECT_EQ(rig.mPunches[0].mHand, FistHand::Left);
        EXPECT_TRUE(rig.mPunches[0].mIsJab);

        // Double Left jab (LMB -> LMB) stays on Left!
        rig.run(14);
        rig.mInput.mLeft.mTap = true;
        rig.stepOnce();
        ASSERT_EQ(rig.mPunches.size(), 2u);
        EXPECT_EQ(rig.mPunches[1].mHand, FistHand::Left);

        // Right click (RMB) throws Right!
        rig.run(12);
        rig.mInput.mRight.mTap = true;
        rig.stepOnce();
        ASSERT_EQ(rig.mPunches.size(), 3u);
        EXPECT_EQ(rig.mPunches[2].mHand, FistHand::Right);
        EXPECT_TRUE(rig.mPunches[2].mIsJab);

        // Double Right (RMB -> RMB) stays on Right!
        rig.run(14);
        rig.mInput.mRight.mTap = true;
        rig.stepOnce();
        ASSERT_EQ(rig.mPunches.size(), 4u);
        EXPECT_EQ(rig.mPunches[3].mHand, FistHand::Right);

        // 2. LMB Aim Wheel drag in ANY direction coils & throws Left Hand (drag left = Left Hook,
        //    drag right across chest = Left Backfist)!
        WheelRig leftWheel;
        leftWheel.mInput.mDualHandButtons = true;
        leftWheel.mInput.mLeft.mHeld = true;
        leftWheel.run(10, -26.0f, 0.0f); // drag left -> Left Hook
        EXPECT_TRUE(leftWheel.mLast.mWheelActive);
        EXPECT_EQ(leftWheel.mLast.mWheelHand, FistHand::Left);
        EXPECT_EQ(leftWheel.mLast.mWheelKind, PunchKind::Hook);
        ASSERT_TRUE(leftWheel.mLast.mLeft.has_value());
        EXPECT_FALSE(leftWheel.mLast.mRight.has_value());
        leftWheel.run(2, 45.0f, 0.0f); // flick right -> throws Left Hook!
        ASSERT_EQ(leftWheel.mPunches.size(), 1u);
        EXPECT_EQ(leftWheel.mPunches[0].mHand, FistHand::Left);
        EXPECT_EQ(leftWheel.mPunches[0].mKind, PunchKind::Hook);
        EXPECT_TRUE(leftWheel.mPunches[0].mWound);

        // 3. RMB Aim Wheel drag in ANY direction coils & throws Right Hand (drag right = Right Hook,
        //    drag left across chest = Right Backfist)!
        WheelRig rightWheel;
        rightWheel.mInput.mDualHandButtons = true;
        rightWheel.mInput.mRight.mHeld = true;
        rightWheel.run(10, -26.0f, 0.0f); // drag left (across chest) with RMB -> Right Backfist!
        EXPECT_TRUE(rightWheel.mLast.mWheelActive);
        EXPECT_EQ(rightWheel.mLast.mWheelHand, FistHand::Right);
        EXPECT_EQ(fistLines()[rightWheel.mLast.mWheelLine].mName, "backfist");
        ASSERT_TRUE(rightWheel.mLast.mRight.has_value());
        EXPECT_FALSE(rightWheel.mLast.mLeft.has_value());
        rightWheel.run(2, 45.0f, 0.0f); // flick right -> throws Right Backfist!
        ASSERT_EQ(rightWheel.mPunches.size(), 1u);
        EXPECT_EQ(rightWheel.mPunches[0].mHand, FistHand::Right);
        EXPECT_TRUE(rightWheel.mPunches[0].mWound);

        // 4. Casual no-drag hold release on RMB throws Right Jab (not Left).
        WheelRig rightCasual;
        rightCasual.mInput.mDualHandButtons = true;
        rightCasual.mInput.mRight.mHeld = true;
        rightCasual.run(10, 0.0f, 0.0f);
        rightCasual.mInput.mRight.mHeld = false;
        rightCasual.stepOnce();
        ASSERT_EQ(rightCasual.mPunches.size(), 1u);
        EXPECT_EQ(rightCasual.mPunches[0].mHand, FistHand::Right);
        EXPECT_TRUE(rightCasual.mPunches[0].mIsJab);
    }

    TEST(FistSteerTest, CancelUndraggedHoldCancelsCleanlyWhileQuickTapAndDragFlickWork)
    {
        // Dual-hand mode: releasing an undragged hold (> 500 ms) cancels with zero punch.
        WheelRig dual;
        dual.mInput.mDualHandButtons = true;
        dual.mSettings.mCancelUndraggedHold = true;
        dual.mInput.mLeft.mHeld = true;
        dual.run(12, 0.0f, 0.0f);
        dual.mInput.mLeft.mHeld = false;
        dual.run(4, 0.0f, 0.0f);
        EXPECT_TRUE(dual.mPunches.empty());

        // Quick tap still throws cleanly.
        dual.mInput.mLeft.mTap = true;
        dual.stepOnce();
        ASSERT_EQ(dual.mPunches.size(), 1u);
        EXPECT_EQ(dual.mPunches[0].mHand, FistHand::Left);

        // Single-button mode: undragged hold release cancels cleanly too.
        WheelRig single;
        single.mSettings.mCancelUndraggedHold = true;
        single.mInput.mRight.mHeld = true;
        single.run(12, 0.0f, 0.0f);
        single.mInput.mRight.mHeld = false;
        single.run(4, 0.0f, 0.0f);
        EXPECT_TRUE(single.mPunches.empty());
    }
}
