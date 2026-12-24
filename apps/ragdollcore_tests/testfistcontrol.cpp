#include <ragdollcore/fistcontrol.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    using namespace RagdollCore;

    TEST(FistControlTest, CrosshairAimKeepsBothShouldersOnTheCameraRayWithinReach)
    {
        const JPH::Vec3 eye(0.0f, -5.0f, 18.0f);
        for (float side : { -12.0f, 12.0f })
            for (float pitch : { -0.35f, 0.0f, 0.25f })
            {
                const JPH::Vec3 shoulder(side, 0.0f, 0.0f);
                const JPH::Vec3 ray = JPH::Vec3(0.12f, 1.0f, pitch).Normalized();
                const JPH::Vec3 result = aimFistTarget(JPH::Vec3(-side, 40, 8), eye - shoulder, ray, 36, 1);
                const JPH::Vec3 fromEye = shoulder + result - eye;
                EXPECT_LT(fromEye.Cross(ray).Length(), 0.001f);
                EXPECT_GT(fromEye.Dot(ray), 0.0f);
                EXPECT_LE(result.Length(), 36.001f);
            }
    }

    TEST(FistControlTest, CrosshairAimFollowsMovingShouldersAndRotatedViews)
    {
        const JPH::Vec3 eye(0, -10, 20), ray = JPH::Vec3(0.1f, 1, -0.1f).Normalized();
        const JPH::Vec3 target(10, 35, 8);
        const auto turn = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.8f);
        for (float x : { -8.0f, 0.0f, 8.0f })
        {
            const JPH::Vec3 shoulder(x, 0, 0);
            const JPH::Vec3 result = aimFistTarget(target, eye - shoulder, ray, 40, 1);
            EXPECT_LT((shoulder + result - eye).Cross(ray).Length(), 0.001f);
            const JPH::Vec3 rotated = aimFistTarget(turn * target, turn * (eye - shoulder), turn * ray, 40, 1);
            EXPECT_LT((rotated - turn * result).Length(), 0.001f);
        }
    }

    TEST(FistControlTest, UnreachableCrosshairAndPartialCorrectionNeverExtendTheArm)
    {
        const JPH::Vec3 target(10, 30, 0), origin(0, 0, 100), ray = JPH::Vec3::sAxisY();
        for (float weight : { 0.1f, 0.5f, 1.0f })
        {
            const auto result = aimFistTarget(target, origin, ray, 28, weight);
            EXPECT_FALSE(result.IsNaN());
            EXPECT_LE(result.Length(), 28.001f);
        }
        EXPECT_EQ(aimFistTarget(target, origin, ray, 28, 0), target);
        EXPECT_EQ(aimFistTarget(target, origin, JPH::Vec3::sZero(), 28, 1), target);
        EXPECT_EQ(aimFistTarget(target, origin, ray, std::numeric_limits<float>::quiet_NaN(), 1), target);
    }

    TEST(FistControlTest, EveryPunchKindCanFinishOnTheRay)
    {
        for (auto kind : { PunchKind::Straight, PunchKind::Body, PunchKind::Hook, PunchKind::Uppercut })
            for (auto hand : { FistHand::Left, FistHand::Right })
            {
                const auto timing = punchTiming(kind, 0.5f, 1.0f);
                const auto pose = fistPunchPose(kind, hand, timing, timing.mWind + timing.mCut - 0.001f);
                const auto result = aimFistTarget(pose.mHand, JPH::Vec3(0, -10, 10), JPH::Vec3::sAxisY(), 40, 1);
                EXPECT_NEAR(result.GetX(), 0.0f, 0.001f);
                EXPECT_NEAR(result.GetZ(), 10.0f, 0.001f);
                EXPECT_LE(result.Length(), 40.001f);
            }
    }

    TEST(FistControlTest, AFistEasesFromItsPunchsEndToWhereItIsHeld)
    {
        const JPH::Vec3 from(-6, 14, 13), hold(-20, 20, 15);
        // It starts where the punch left it, ends where it is held, and no
        // step of a 60 Hz run is longer than a fifth of the way.
        EXPECT_TRUE(easeFistToHold(from, hold, 0.0f, 0.12f).IsClose(from, 1e-6f));
        EXPECT_TRUE(easeFistToHold(from, hold, 0.12f, 0.12f).IsClose(hold, 1e-6f));
        EXPECT_TRUE(easeFistToHold(from, hold, 1.0f, 0.12f).IsClose(hold, 1e-6f));
        JPH::Vec3 last = from;
        float longest = 0.0f;
        for (int step = 1; step <= 8; ++step)
        {
            const JPH::Vec3 at = easeFistToHold(from, hold, step / 60.0f, 0.12f);
            longest = std::max(longest, (at - last).Length());
            last = at;
        }
        EXPECT_TRUE(last.IsClose(hold, 1e-6f));
        EXPECT_LT(longest, 0.25f * (hold - from).Length());
        // Off, or nothing to ease from: the held place at once.
        EXPECT_TRUE(easeFistToHold(from, hold, 0.0f, 0.0f).IsClose(hold, 1e-6f));
        EXPECT_TRUE(easeFistToHold(JPH::Vec3::sNaN(), hold, 0.0f, 0.12f).IsClose(hold, 1e-6f));
    }

    TEST(FistControlTest, AWoundHookOrUppercutStrikesNoQuickerThanItsSeconds)
    {
        for (auto kind : { PunchKind::Hook, PunchKind::Uppercut })
        {
            EXPECT_FLOAT_EQ(woundStrikeSeconds(0.10f, kind, 0.18f), 0.18f);
            EXPECT_FLOAT_EQ(woundStrikeSeconds(0.25f, kind, 0.18f), 0.25f); // never quicker than it was
            EXPECT_FLOAT_EQ(woundStrikeSeconds(0.10f, kind, 0.0f), 0.10f); // off
            EXPECT_FLOAT_EQ(woundWindShare(kind, 1.0f), 1.0f);
            EXPECT_FLOAT_EQ(woundWindShare(kind, 0.0f), 0.5f); // off: the half it has
        }
        // Straights and body shots keep their times.
        for (auto kind : { PunchKind::Straight, PunchKind::Body })
        {
            EXPECT_FLOAT_EQ(woundStrikeSeconds(0.10f, kind, 0.18f), 0.10f);
            EXPECT_FLOAT_EQ(woundWindShare(kind, 1.0f), 0.5f);
        }
    }

    TEST(FistControlTest, AHaymakerWindsLongerStrikesQuickerAndTires)
    {
        const PunchTiming quick = punchTiming(PunchKind::Hook, 0.0f, 1.0f);
        const PunchTiming hay = punchTiming(PunchKind::Hook, 1.0f, 1.0f);
        EXPECT_NEAR(hay.mWind, 2.5f * quick.mWind, 1e-5f);
        EXPECT_LT(hay.mCut, quick.mCut);
        EXPECT_NEAR(hay.mFatigue, 3.0f * quick.mFatigue, 1e-5f);
        EXPECT_GT(punchTiming(PunchKind::Hook, 0.0f, 0.0f).mWind, quick.mWind);
    }

    TEST(FistControlTest, TheLeftHandMirrorsTheRightAcrossTheBody)
    {
        const PunchTiming timing = punchTiming(PunchKind::Hook, 0.0f, 1.0f);
        const float mid = timing.mWind + 0.5f * timing.mCut;
        const FistPunchPose right = fistPunchPose(PunchKind::Hook, FistHand::Right, timing, mid);
        const FistPunchPose left = fistPunchPose(PunchKind::Hook, FistHand::Left, timing, mid);
        EXPECT_NEAR(left.mHand.GetX(), -right.mHand.GetX(), 1e-4f);
        EXPECT_NEAR(left.mHand.GetY(), right.mHand.GetY(), 1e-4f);
        EXPECT_NEAR(left.mTwistDegrees, -right.mTwistDegrees, 1e-4f);
        EXPECT_TRUE(left.mStriking);
    }

    TEST(FistControlTest, APunchGoesOutStrikesAndComesBackToItsGuard)
    {
        const PunchTiming timing = punchTiming(PunchKind::Straight, 0.0f, 1.0f);
        const FistPunchPose start = fistPunchPose(PunchKind::Straight, FistHand::Left, timing, 0.0f);
        const FistPunchPose out = fistPunchPose(PunchKind::Straight, FistHand::Left, timing, timing.mWind + timing.mCut);
        const FistPunchPose done
            = fistPunchPose(PunchKind::Straight, FistHand::Left, timing, timing.mWind + timing.mCut + timing.mBack + 0.01f);
        EXPECT_FALSE(start.mStriking);
        EXPECT_GT(out.mHand.GetY(), start.mHand.GetY() + 30.0f); // the straight reaches out
        EXPECT_TRUE(done.mDone);
        EXPECT_FALSE(done.mStriking);
        EXPECT_TRUE(done.mHand.IsClose(start.mHand, 1e-3f));
    }
    // K2_PUNCH_MASS: FIST-09 (11-25) priced every punch at the fist's 1 kg.
    TEST(FistControlTest, APunchCarriesTheArmBehindTheFistByControl)
    {
        const PunchMassSettings on;
        EXPECT_FLOAT_EQ(punchCarriedMass(1.0f, 1.0f, on), 2.6f);
        EXPECT_FLOAT_EQ(punchCarriedMass(1.0f, 0.0f, on), 2.6f * 0.7f);
        EXPECT_GT(punchCarriedMass(1.0f, 0.8f, on), punchCarriedMass(1.0f, 0.3f, on));
        // Never lighter than the fist itself.
        PunchMassSettings light;
        light.mMass = 0.5f;
        EXPECT_FLOAT_EQ(punchCarriedMass(1.0f, 1.0f, light), 1.0f);
        // Off: today's fist alone, whatever the control.
        PunchMassSettings off;
        off.mMass = 0.0f;
        EXPECT_FLOAT_EQ(punchCarriedMass(1.0f, 0.2f, off), 1.0f);
        EXPECT_FLOAT_EQ(punchCarriedMass(1.0f, 1.0f, off), 1.0f);
        // Bad input stays finite.
        EXPECT_TRUE(std::isfinite(punchCarriedMass(1.0f, std::numeric_limits<float>::quiet_NaN(), on)));
    }
    // FIST-02's alternation, now shared with NPCs (NPC_FISTS).
    TEST(FistControlTest, ClicksAlternateJabAndCrossAndReopenWithTheJab)
    {
        JabTurn turn;
        EXPECT_TRUE(takeJabTurn(turn, false, false)); // the first click: the jab
        turn.mSince += 0.3f;
        EXPECT_FALSE(takeJabTurn(turn, false, false)); // the cross
        turn.mSince += 0.3f;
        EXPECT_TRUE(takeJabTurn(turn, false, false)); // jab again
        turn.mSince += 0.3f;
        EXPECT_FALSE(takeJabTurn(turn, false, true)); // jab still out: the right hand
        EXPECT_TRUE(turn.mNextLeft);
        // A pause longer than the reset: the jab opens again.
        turn.mSince += 0.2f;
        EXPECT_TRUE(takeJabTurn(turn, false, false));
        turn.mSince += 1.5f;
        EXPECT_TRUE(takeJabTurn(turn, false, false));
        // Forced: the jab whoever's turn, unless it is out.
        EXPECT_TRUE(takeJabTurn(turn, true, false));
        const JabTurn before = turn;
        EXPECT_FALSE(takeJabTurn(turn, true, true));
        EXPECT_EQ(turn.mNextLeft, before.mNextLeft);
        EXPECT_EQ(turn.mSince, before.mSince);
    }

    TEST(FistControlTest, NpcsJabAndStepOnlyWhenSwitchedOn)
    {
        const NpcFistSettings on;
        NpcFistSettings off;
        off.mJab = off.mStep = false;
        EXPECT_TRUE(fistJabAllowed(true, off));
        EXPECT_FALSE(fistJabAllowed(false, off));
        EXPECT_TRUE(fistJabAllowed(false, on));
        // The player's step follows its own control mode, the NPC's the switch.
        EXPECT_TRUE(fistStepAllowed(true, true, off));
        EXPECT_FALSE(fistStepAllowed(true, false, on));
        EXPECT_TRUE(fistStepAllowed(false, false, on));
        EXPECT_FALSE(fistStepAllowed(false, true, off));
    }

    TEST(FistControlTest, ALungeClosesTheGapButNotWhileStaggering)
    {
        EXPECT_FLOAT_EQ(fistLungeGap(60.0f, 42.0f, 40.0f, false, true), 18.0f);
        EXPECT_FLOAT_EQ(fistLungeGap(43.0f, 42.0f, 40.0f, false, true), 0.0f); // in reach
        EXPECT_FLOAT_EQ(fistLungeGap(110.0f, 42.0f, 40.0f, false, true), 0.0f); // too far
        EXPECT_FLOAT_EQ(fistLungeGap(92.0f, 42.0f, 40.0f, false, true), 50.0f);
        // FIST-09 04:08: shoved, then a 40 u lunge, then a fall.
        EXPECT_FLOAT_EQ(fistLungeGap(92.0f, 42.0f, 40.0f, true, true), 0.0f);
        // Off: as before, troubled or not.
        EXPECT_FLOAT_EQ(fistLungeGap(92.0f, 42.0f, 40.0f, true, false), 50.0f);
    }

    // FIST_THROUGH: a hook aims through its end; straights and the guard are untouched.
    TEST(FistControlTest, AHookAimsThroughItsEndAndComesBackToTheSameGuard)
    {
        const AttackLine* hook = fistLine(PunchKind::Hook);
        ASSERT_NE(hook, nullptr);
        const PunchTiming timing = punchTiming(PunchKind::Hook, 0.0f, 1.0f);
        const float strikeEnd = timing.mWind + timing.mCut;
        for (FistHand hand : { FistHand::Left, FistHand::Right })
        {
            const FistPunchPose plain = fistLinePunchPose(*hook, hand, timing, strikeEnd - 1e-4f);
            const FistPunchPose through = fistLinePunchPose(*hook, hand, timing, strikeEnd - 1e-4f, nullptr, 0.35f);
            const JPH::Vec3 past = fistThroughOffset(*hook, hand, 0.35f);
            EXPECT_GT(past.Length(), 1.0f);
            EXPECT_TRUE(through.mHand.IsClose(plain.mHand + past, 0.05f));
            // The wind-up is the same, and so is the guard it returns to.
            EXPECT_TRUE(fistLinePunchPose(*hook, hand, timing, 0.5f * timing.mWind, nullptr, 0.35f)
                            .mHand.IsClose(fistLinePunchPose(*hook, hand, timing, 0.5f * timing.mWind).mHand, 1e-6f));
            const float done = strikeEnd + timing.mBack + 0.01f;
            EXPECT_TRUE(fistLinePunchPose(*hook, hand, timing, done, nullptr, 0.35f)
                            .mHand.IsClose(fistLinePunchPose(*hook, hand, timing, done).mHand, 1e-4f));
        }
        EXPECT_FLOAT_EQ(fistThroughShare(PunchKind::Straight, 0.35f), 0.0f);
        EXPECT_FLOAT_EQ(fistThroughShare(PunchKind::Body, 0.35f), 0.0f);
        EXPECT_FLOAT_EQ(fistThroughShare(PunchKind::Hook, 0.35f), 0.35f);
        EXPECT_FLOAT_EQ(fistThroughShare(PunchKind::Uppercut, 0.0f), 0.0f);
        EXPECT_TRUE(fistThroughOffset(*hook, FistHand::Left, 0.0f).IsClose(JPH::Vec3::sZero(), 1e-6f));
    }

    TEST(FistControlTest, StancePunchesHoldPeakExtensionForMultipleFramesBeforeRetracting)
    {
        const AttackLine* hook = fistLine(PunchKind::Hook);
        ASSERT_NE(hook, nullptr);
        const PunchTiming rapid = stancePunchTiming(PunchKind::Hook, 0.0f, 1.0f, UnarmedStance::Boxing, true);
        const PunchTiming power = stancePunchTiming(PunchKind::Hook, 0.8f, 1.0f, UnarmedStance::Boxing, false);
        EXPECT_GE(rapid.mHold, 0.08f);
        EXPECT_GE(power.mHold, 0.11f);

        const float strikeEnd = power.mWind + power.mCut;
        const FistPunchPose atPeak = fistLinePunchPose(*hook, FistHand::Left, power, strikeEnd);
        const FistPunchPose midHold = fistLinePunchPose(*hook, FistHand::Left, power, strikeEnd + 0.5f * power.mHold);
        const FistPunchPose done
            = fistLinePunchPose(*hook, FistHand::Left, power, strikeEnd + power.mHold + power.mBack + 0.01f);
        EXPECT_TRUE(midHold.mHand.IsClose(atPeak.mHand, 1e-3f));
        EXPECT_NEAR(midHold.mTwistDegrees, atPeak.mTwistDegrees, 1e-3f);
        EXPECT_TRUE(midHold.mStriking);
        EXPECT_FALSE(midHold.mDone);
        EXPECT_TRUE(done.mDone);
    }

    TEST(FistControlTest, FistLinesStayWithinAnatomicalSpineTwistAndGroundedCadence)
    {
        for (const AttackLine& line : fistLines())
        {
            for (const ChamberKey& k : line.mWind)
                EXPECT_LE(std::abs(k.mTwistDegrees), 35.0f) << line.mName;
            for (const ChamberKey& k : line.mCut)
                EXPECT_LE(std::abs(k.mTwistDegrees), 35.0f) << line.mName;
            if (line.mName == "uppercut")
                EXPECT_LT(line.mCut.back().mTwistDegrees, 0.0f); // right shoulder drives forward, never backward
        }

        const PunchTiming tapStraight = stancePunchTiming(PunchKind::Straight, 0.0f, 1.0f, UnarmedStance::Boxing, true);
        EXPECT_NEAR(tapStraight.mWind, 0.110f, 0.015f);
        EXPECT_NEAR(tapStraight.mCut, 0.125f, 0.015f);
        EXPECT_NEAR(tapStraight.mHold, 0.085f, 0.015f);
        EXPECT_NEAR(tapStraight.mBack, 0.175f, 0.015f);
    }

    TEST(FistControlTest, SwitchHitterStancePivotsOnCoilsPunchesAndStrafeAndZeroesYawDuringAttack)
    {
        SwitchHitterStance sh;
        SwitchHitterInput in;
        in.mDt = 1.0f / 60.0f;
        in.mBaseYawDegrees = 16.0f;

        // Starts orthodox (-1, left shoulder forward = -16 deg).
        SwitchHitterOutput out = sh.step(in);
        EXPECT_FLOAT_EQ(out.mStanceSign, -1.0f);
        EXPECT_NEAR(out.mStanceYawDegrees, -16.0f, 1e-3f);

        // Coiling a LEFT punch loads left into rear power slot (Southpaw +1) AND fades idle yaw to 0!
        in.mCoilingLeft = true;
        in.mActiveAttack = true;
        for (int i = 0; i < 25; ++i)
            out = sh.step(in);
        EXPECT_GT(out.mStanceSign, 0.95f);
        EXPECT_NEAR(out.mIdleStanceWeight, 0.0f, 1e-3f);
        EXPECT_NEAR(out.mStanceYawDegrees, 0.0f, 1e-3f);

        // Returning to idle settles cleanly in Southpaw (+16 deg, right shoulder forward).
        in.mCoilingLeft = false;
        in.mActiveAttack = false;
        for (int i = 0; i < 25; ++i)
            out = sh.step(in);
        EXPECT_NEAR(out.mStanceYawDegrees, 16.0f, 1e-2f);

        // Throwing a LEFT punch shifts weight back onto left side (Orthodox -1, right loaded!).
        in.mPunchingLeft = true;
        in.mActiveAttack = true;
        for (int i = 0; i < 35; ++i)
            out = sh.step(in);
        EXPECT_LT(out.mStanceSign, -0.95f);
        EXPECT_NEAR(out.mStanceYawDegrees, 0.0f, 1e-3f);

        // Returning to idle settles into Orthodox (-16 deg).
        in.mPunchingLeft = false;
        in.mActiveAttack = false;
        for (int i = 0; i < 25; ++i)
            out = sh.step(in);
        EXPECT_NEAR(out.mStanceYawDegrees, -16.0f, 1e-2f);

        // Tiny strafe tap (< 0.14 s) must NOT twitch stance, while sustained right strafe switches to Southpaw.
        in.mMoveSide = 0.8f;
        for (int i = 0; i < 4; ++i)
            out = sh.step(in);
        EXPECT_FLOAT_EQ(sh.targetSign(), -1.0f);
        for (int i = 0; i < 40; ++i)
            out = sh.step(in);
        EXPECT_FLOAT_EQ(sh.targetSign(), 1.0f);
        EXPECT_GT(out.mStanceSign, 0.95f);
        EXPECT_NEAR(out.mStanceYawDegrees, 16.0f, 1e-2f);
    }
}
