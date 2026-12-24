#include <ragdollcore/secondwind.hpp>
#include <ragdollcore/shovepath.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{
    using namespace RagdollCore;

    constexpr float sArm = 62.0f;
    constexpr float sStep = 1.0f / 240.0f;

    // A shield held in the guard ahead of the left shoulder, a foe's upper
    // chest 70 u ahead (past the arm's reach), a little toward the middle.
    ShovePathInput bash()
    {
        ShovePathInput in = shovePathInput(ShoveKind::ShieldBash, 0);
        in.mArms[0].mLength = sArm;
        in.mArms[0].mStart = { 30.0f, 6.0f, -12.0f };
        in.mArms[0].mAim = { 70.0f, 8.0f, 2.0f };
        return in;
    }

    // Both hands up in front of the chest, the foe's chest 66 u ahead, each
    // hand's place on it a hand's width to its own side.
    ShovePathInput shove()
    {
        ShovePathInput in = shovePathInput(ShoveKind::Shove);
        for (std::size_t arm = 0; arm < 2; ++arm)
        {
            const float in1 = arm == 0 ? 1.0f : -1.0f;
            in.mArms[arm].mLength = sArm;
            in.mArms[arm].mStart = { 26.0f, 4.0f * in1, -20.0f };
            in.mArms[arm].mAim = { 66.0f, 5.0f * in1, -6.0f };
        }
        return in;
    }

    float distance(const ShovePoint& a, const ShovePoint& b)
    {
        return std::sqrt((a.mForward - b.mForward) * (a.mForward - b.mForward)
            + (a.mSide - b.mSide) * (a.mSide - b.mSide) + (a.mUp - b.mUp) * (a.mUp - b.mUp));
    }

    float length(const ShovePoint& p)
    {
        return distance(p, {});
    }

    TEST(RagdollCoreShovePath, theHandsNeverAskForMoreThanTheArm)
    {
        for (ShovePathInput in : { bash(), shove() })
        {
            const float total = shovePathDuration(in);
            for (float t = -0.1f; t <= total + 0.1f; t += sStep)
            {
                const ShovePathSample s = shovePath(in, t);
                for (std::size_t arm = 0; arm < 2; ++arm)
                {
                    if (!s.mArms[arm].mDrives)
                        continue;
                    EXPECT_LE(length(s.mArms[arm].mHand), sArm + 1e-3f) << "t=" << t;
                    EXPECT_NEAR(length(s.mArms[arm].mElbow), 1.0f, 1e-4f) << "t=" << t;
                }
                EXPECT_GE(s.mWeight, 0.0f);
                EXPECT_LE(s.mWeight, 1.0f);
            }
            // The strike stops short of a locked elbow, on the line to the aim.
            for (std::size_t arm = 0; arm < 2; ++arm)
            {
                if (!in.mArms[arm].mDrives)
                    continue;
                const ShovePoint strike = shovePathStrikePoint(in, arm);
                EXPECT_NEAR(length(strike), in.mShape.mReach * sArm, 1e-3f);
                EXPECT_NEAR(strike.mUp / strike.mForward, in.mArms[arm].mAim.mUp / in.mArms[arm].mAim.mForward, 1e-4f);
            }
            // An aim inside the reach is struck where it is.
            in.mArms[0].mAim = { 40.0f, 3.0f, -5.0f };
            EXPECT_FLOAT_EQ(shovePathStrikePoint(in, 0).mForward, 40.0f);
            // A start given out of reach is drawn in, never passed on.
            in.mArms[0].mStart = { 0.0f, -20.0f, -80.0f };
            for (float t = 0.0f; t <= total + 0.1f; t += sStep)
                EXPECT_LE(length(shovePath(in, t).mArms[0].mHand), sArm + 1e-3f) << "t=" << t;
            // Nonsense in, something finite out.
            in.mArms[0].mLength = std::nanf("");
            in.mArms[0].mAim.mForward = std::nanf("");
            in.mWindUp = std::nanf("");
            in.mShape.mArrive = std::nanf("");
            const ShovePathSample odd = shovePath(in, std::nanf(""));
            EXPECT_TRUE(std::isfinite(odd.mArms[0].mHand.mForward) && std::isfinite(odd.mArms[0].mHand.mUp)
                && std::isfinite(odd.mLean) && std::isfinite(odd.mDrive) && std::isfinite(odd.mCoil));
            EXPECT_TRUE(std::isfinite(shovePathDuration(in)) && std::isfinite(shovePathContactFrom(in)));
        }
    }

    TEST(RagdollCoreShovePath, theWindUpDrawsTheHandBackBeforeItGoesForward)
    {
        for (const ShovePathInput& in : { bash(), shove() })
        {
            const std::size_t arm = 0;
            const ShovePathSample start = shovePath(in, 0.0f);
            EXPECT_EQ(start.mPhase, ShovePhase::WindUp);
            EXPECT_NEAR(distance(start.mArms[arm].mHand, in.mArms[arm].mStart), 0.0f, 1e-4f);
            EXPECT_FLOAT_EQ(start.mLean, 0.0f);
            EXPECT_FLOAT_EQ(start.mDrive, 0.0f);
            EXPECT_FLOAT_EQ(start.mWeight, 1.0f);
            // Back all the way through the wind-up: toward the shoulder and
            // away from the aim, the weight going back with it.
            const ShovePoint strike = shovePathStrikePoint(in, arm);
            float forward = start.mArms[arm].mHand.mForward;
            float gap = distance(start.mArms[arm].mHand, strike);
            for (float t = sStep; t < in.mWindUp; t += sStep)
            {
                const ShovePathSample s = shovePath(in, t);
                EXPECT_EQ(s.mPhase, ShovePhase::WindUp);
                EXPECT_LE(s.mArms[arm].mHand.mForward, forward + 1e-4f) << "t=" << t;
                EXPECT_GE(distance(s.mArms[arm].mHand, strike), gap - 1e-4f) << "t=" << t;
                EXPECT_LE(s.mLean, 1e-6f);
                EXPECT_LE(s.mDrive, 1e-6f);
                forward = s.mArms[arm].mHand.mForward;
                gap = distance(s.mArms[arm].mHand, strike);
            }
            const ShovePathSample cocked = shovePath(in, in.mWindUp - 1e-4f);
            EXPECT_LT(cocked.mArms[arm].mHand.mForward, in.mArms[arm].mStart.mForward - 5.0f);
            EXPECT_NEAR(cocked.mArms[arm].mHand.mForward, in.mShape.mChamberForward * sArm, 0.05f);
            EXPECT_NEAR(cocked.mLean, -in.mShape.mLeanBack, 1e-3f);
            EXPECT_NEAR(cocked.mDrive, -in.mShape.mDriveBack, 1e-3f);
            // ... and forward from the strike's first moment.
            const ShovePathSample driven = shovePath(in, in.mWindUp + 0.25f * in.mStrike);
            EXPECT_EQ(driven.mPhase, ShovePhase::Strike);
            EXPECT_GT(driven.mArms[arm].mHand.mForward, cocked.mArms[arm].mHand.mForward + 1.0f);
        }
    }

    TEST(RagdollCoreShovePath, theStrikeGoesStraightAtTheAimAndNeverBacksOff)
    {
        for (const ShovePathInput& in : { bash(), shove() })
            for (std::size_t arm = 0; arm < 2; ++arm)
            {
                if (!in.mArms[arm].mDrives)
                    continue;
                const ShovePoint strike = shovePathStrikePoint(in, arm);
                const ShovePoint chamber = shovePath(in, in.mWindUp).mArms[arm].mHand;
                const float line = distance(chamber, strike);
                ASSERT_GT(line, 20.0f);
                float gap = line;
                float lean = shovePath(in, in.mWindUp).mLean;
                float drive = shovePath(in, in.mWindUp).mDrive;
                for (float t = in.mWindUp; t < in.mWindUp + in.mStrike; t += sStep)
                {
                    const ShovePathSample s = shovePath(in, t);
                    ASSERT_EQ(s.mPhase, ShovePhase::Strike);
                    const ShovePoint& hand = s.mArms[arm].mHand;
                    // Closer every step ...
                    EXPECT_LE(distance(hand, strike), gap + 1e-4f) << "t=" << t;
                    gap = distance(hand, strike);
                    // ... on the one line from the chamber to the aim ...
                    EXPECT_NEAR(distance(chamber, hand) + gap, line, 1e-3f) << "t=" << t;
                    // ... with the body going in behind it.
                    EXPECT_GE(s.mLean, lean - 1e-6f) << "t=" << t;
                    EXPECT_GE(s.mDrive, drive - 1e-6f) << "t=" << t;
                    lean = s.mLean;
                    drive = s.mDrive;
                    EXPECT_FLOAT_EQ(s.mWeight, 1.0f);
                }
                // There by the arrival, and pressed there to the strike's end.
                const ShovePathSample there = shovePath(in, in.mWindUp + in.mShape.mArrive * in.mStrike);
                EXPECT_NEAR(distance(there.mArms[arm].mHand, strike), 0.0f, 1e-3f);
                EXPECT_NEAR(there.mLean, in.mShape.mLeanForward, 1e-4f);
                EXPECT_NEAR(there.mDrive, in.mShape.mDriveForward, 1e-4f);
                const ShovePathSample pressed = shovePath(in, shovePathStrikeEnd(in) - 1e-4f);
                EXPECT_NEAR(distance(pressed.mArms[arm].mHand, strike), 0.0f, 1e-3f);
            }
    }

    TEST(RagdollCoreShovePath, thePushCountsOnlyWithTheStrikeUnderWay)
    {
        for (const ShovePathInput& in : { bash(), shove() })
        {
            const float from = shovePathContactFrom(in);
            EXPECT_GT(from, in.mWindUp);
            EXPECT_LT(from, shovePathStrikeEnd(in));
            EXPECT_FLOAT_EQ(shovePathStrikeEnd(in), in.mWindUp + in.mStrike);
            const ShovePathSample s = shovePath(in, from);
            EXPECT_EQ(s.mPhase, ShovePhase::Strike);
            EXPECT_GT(s.mArms[0].mHand.mForward, shovePath(in, in.mWindUp).mArms[0].mHand.mForward + 5.0f);
        }
    }

    TEST(RagdollCoreShovePath, theRecoverEndsInTheGuardWithTheArmsHandedBack)
    {
        for (const ShovePathInput& in : { bash(), shove() })
        {
            const float total = shovePathDuration(in);
            const ShovePathSample late = shovePath(in, total - 1e-4f);
            EXPECT_EQ(late.mPhase, ShovePhase::Recover);
            EXPECT_NEAR(late.mArms[0].mHand.mForward, in.mShape.mGuardForward * sArm, 0.05f);
            EXPECT_NEAR(late.mWeight, 0.0f, 1e-3f);
            EXPECT_NEAR(late.mLean, 0.0f, 1e-4f);
            EXPECT_NEAR(late.mDrive, 0.0f, 1e-4f);
            EXPECT_NEAR(late.mCoil, 0.0f, 1e-4f);
            const ShovePathSample done = shovePath(in, total + 1.0f);
            EXPECT_EQ(done.mPhase, ShovePhase::Done);
            EXPECT_FLOAT_EQ(done.mWeight, 0.0f);
            EXPECT_FALSE(done.mStep);
            EXPECT_NEAR(distance(done.mArms[0].mHand, late.mArms[0].mHand), 0.0f, 0.05f);
            // The body is back before the arms are let go.
            const ShovePathSample released
                = shovePath(in, shovePathStrikeEnd(in) + in.mShape.mRelease * in.mRecover);
            EXPECT_NEAR(released.mLean, 0.0f, 1e-4f);
            EXPECT_NEAR(released.mDrive, 0.0f, 1e-4f);
            EXPECT_NEAR(released.mWeight, 1.0f, 1e-4f);
        }
    }

    TEST(RagdollCoreShovePath, thePathHasNoJumpsAtTheJoinsOrAnywhere)
    {
        for (const ShovePathInput& in : { bash(), shove() })
        {
            const float total = shovePathDuration(in);
            ShovePathSample before = shovePath(in, 0.0f);
            for (float t = sStep; t <= total + 0.05f; t += sStep)
            {
                const ShovePathSample s = shovePath(in, t);
                for (std::size_t arm = 0; arm < 2; ++arm)
                {
                    EXPECT_LT(distance(s.mArms[arm].mHand, before.mArms[arm].mHand), 4.0f) << "t=" << t;
                    EXPECT_LT(distance(s.mArms[arm].mElbow, before.mArms[arm].mElbow), 0.2f) << "t=" << t;
                }
                EXPECT_LT(std::abs(s.mLean - before.mLean), 0.012f) << "t=" << t;
                EXPECT_LT(std::abs(s.mCoil - before.mCoil), 0.02f) << "t=" << t;
                EXPECT_LT(std::abs(s.mDrive - before.mDrive), 0.02f) << "t=" << t;
                EXPECT_LT(std::abs(s.mWeight - before.mWeight), 0.05f) << "t=" << t;
                before = s;
            }
            for (const float join : { in.mWindUp, shovePathStrikeEnd(in), total })
            {
                const ShovePathSample a = shovePath(in, join - 1e-5f);
                const ShovePathSample b = shovePath(in, join + 1e-5f);
                for (std::size_t arm = 0; arm < 2; ++arm)
                {
                    EXPECT_LT(distance(a.mArms[arm].mHand, b.mArms[arm].mHand), 0.05f) << "join=" << join;
                    EXPECT_LT(distance(a.mArms[arm].mElbow, b.mArms[arm].mElbow), 0.01f) << "join=" << join;
                }
                EXPECT_NEAR(a.mLean, b.mLean, 1e-3f) << "join=" << join;
                EXPECT_NEAR(a.mCoil, b.mCoil, 1e-3f) << "join=" << join;
                EXPECT_NEAR(a.mDrive, b.mDrive, 1e-3f) << "join=" << join;
                EXPECT_NEAR(a.mWeight, b.mWeight, 1e-3f) << "join=" << join;
            }
        }
    }

    TEST(RagdollCoreShovePath, aBashIsOneCockedArmAndAShoveIsBothHandsFromTheChest)
    {
        const ShovePathInput b = bash();
        const ShovePathInput s = shove();
        // The bash: the shield arm alone; the shove: both, as one.
        EXPECT_TRUE(shovePath(b, 0.1f).mArms[0].mDrives);
        EXPECT_FALSE(shovePath(b, 0.1f).mArms[1].mDrives);
        EXPECT_TRUE(shovePathInput(ShoveKind::ShieldBash, 1).mArms[1].mDrives);
        EXPECT_FALSE(shovePathInput(ShoveKind::ShieldBash, 1).mArms[0].mDrives);
        for (float t = 0.0f; t <= shovePathDuration(s); t += sStep)
        {
            const ShovePathSample both = shovePath(s, t);
            ASSERT_TRUE(both.mArms[0].mDrives && both.mArms[1].mDrives);
            EXPECT_NEAR(both.mArms[0].mHand.mForward, both.mArms[1].mHand.mForward, 1e-4f) << "t=" << t;
            EXPECT_NEAR(both.mArms[0].mHand.mUp, both.mArms[1].mHand.mUp, 1e-4f) << "t=" << t;
            EXPECT_NEAR(both.mArms[0].mHand.mSide, -both.mArms[1].mHand.mSide, 1e-4f) << "t=" << t;
            EXPECT_NEAR(both.mArms[0].mElbow.mSide, -both.mArms[1].mElbow.mSide, 1e-4f) << "t=" << t;
            // No turn of the trunk: both shoulders push.
            EXPECT_FLOAT_EQ(both.mCoil, 0.0f);
        }
        // Cocked: the bash's hand is closer to its shoulder, its elbow
        // tucked down and behind; the shove's hands are at the chest, drawn
        // in toward the middle, the elbows out to the sides.
        const ShoveArmSample bashCocked = shovePath(b, b.mWindUp - 1e-4f).mArms[0];
        const ShoveArmSample shoveCocked = shovePath(s, s.mWindUp - 1e-4f).mArms[0];
        const ShoveArmSample shoveCockedRight = shovePath(s, s.mWindUp - 1e-4f).mArms[1];
        EXPECT_LT(length(bashCocked.mHand), length(shoveCocked.mHand));
        EXPECT_LT(bashCocked.mElbow.mUp, -0.85f);
        EXPECT_LT(bashCocked.mElbow.mForward, -0.3f);
        EXPECT_LT(std::abs(bashCocked.mElbow.mSide), 0.3f);
        EXPECT_LT(shoveCocked.mElbow.mSide, -0.6f); // the left elbow out to the left
        EXPECT_GT(shoveCockedRight.mElbow.mSide, 0.6f);
        EXPECT_GT(shoveCocked.mHand.mSide, 0.0f); // the left hand in toward the middle
        EXPECT_LT(shoveCockedRight.mHand.mSide, 0.0f);
        // The bash coils the trunk away, then drives the shoulder through.
        EXPECT_NEAR(shovePath(b, b.mWindUp - 1e-4f).mCoil, b.mShape.mCoil, 1e-3f);
        EXPECT_GT(b.mShape.mCoil, 0.05f);
        EXPECT_NEAR(shovePath(b, shovePathStrikeEnd(b) - 1e-4f).mCoil, -b.mShape.mUncoil, 1e-3f);
        // The shove drives the pelvis further; the bash strikes faster
        // from a longer wind-up.
        EXPECT_GT(s.mShape.mDriveForward, b.mShape.mDriveForward);
        EXPECT_GT(b.mWindUp, s.mWindUp);
        EXPECT_LT(b.mStrike, s.mStrike);
        EXPECT_FLOAT_EQ(shovePathDuration(b), 0.58f);
        EXPECT_FLOAT_EQ(shovePathDuration(s), 0.54f);
    }

    TEST(RagdollCoreShovePath, theDriveStepIsAskedIntoTheStrike)
    {
        for (const ShovePathInput& in : { bash(), shove() })
        {
            EXPECT_FALSE(shovePath(in, 0.0f).mStep);
            EXPECT_FALSE(shovePath(in, in.mWindUp - in.mShape.mStepLead - 0.01f).mStep);
            // The foot lifts a moment before the arms go, and is asked
            // through the strike - never in the recover.
            EXPECT_TRUE(shovePath(in, in.mWindUp - in.mShape.mStepLead + 1e-4f).mStep);
            EXPECT_TRUE(shovePath(in, shovePathStrikeEnd(in) - 1e-4f).mStep);
            EXPECT_FALSE(shovePath(in, shovePathStrikeEnd(in) + 1e-4f).mStep);
            const ShovePathSample s = shovePath(in, in.mWindUp);
            EXPECT_GT(s.mStepTime, 0.1f);
            EXPECT_GT(s.mStepLength, 0.15f);
            EXPECT_LT(s.mStepLength, 0.45f); // a short step, not a lunge
        }
        // The bash steps with the shield side's foot ...
        EXPECT_EQ(shoveDriveFoot(ShoveKind::ShieldBash, 0, 0.0f, 0.0f, 80.0f), 0u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::ShieldBash, 1, 0.0f, 0.0f, 80.0f), 1u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::ShieldBash, 0, 10.0f, 0.0f, 80.0f), 0u);
        // ... unless that foot already leads by a quarter of the leg.
        EXPECT_EQ(shoveDriveFoot(ShoveKind::ShieldBash, 0, 25.0f, 0.0f, 80.0f), 1u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::ShieldBash, 1, 0.0f, 25.0f, 80.0f), 0u);
        // The shove steps with the foot further back.
        EXPECT_EQ(shoveDriveFoot(ShoveKind::Shove, 0, -12.0f, 6.0f, 80.0f), 0u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::Shove, 0, 6.0f, -12.0f, 80.0f), 1u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::Shove, 0, 0.0f, 0.0f, 80.0f), 1u);
        EXPECT_EQ(shoveDriveFoot(ShoveKind::Shove, 0, std::nanf(""), 0.0f, std::nanf("")), 1u);
    }

    TEST(RagdollCoreShovePath, postGetUpGraceBlocksChainKnockdownAndDampsPush)
    {
        const auto fresh = evaluatePostGetUpShoveGrace(0.25f);
        EXPECT_FALSE(fresh.mAllowKnockdown);
        EXPECT_FLOAT_EQ(fresh.mPushScale, 0.55f);

        const auto nearEnd = evaluatePostGetUpShoveGrace(1.79f);
        EXPECT_FALSE(nearEnd.mAllowKnockdown);
        EXPECT_FLOAT_EQ(nearEnd.mPushScale, 0.55f);

        const auto expired = evaluatePostGetUpShoveGrace(1.80f);
        EXPECT_TRUE(expired.mAllowKnockdown);
        EXPECT_FLOAT_EQ(expired.mPushScale, 1.0f);

        const auto disabled = evaluatePostGetUpShoveGrace(0.0f, 0.0f);
        EXPECT_TRUE(disabled.mAllowKnockdown);
        EXPECT_FLOAT_EQ(disabled.mPushScale, 1.0f);
    }

    TEST(RagdollCoreShovePath, aRunAddsToTheShoveOnlyPastAWalk)
    {
        EXPECT_FLOAT_EQ(shoveRunIn(-200.0f), 0.0f);
        EXPECT_FLOAT_EQ(shoveRunIn(120.0f), 0.0f);
        EXPECT_FLOAT_EQ(shoveRunIn(420.0f), 180.0f);
        EXPECT_FLOAT_EQ(shoveRunIn(5000.0f), 420.0f);
        EXPECT_FLOAT_EQ(shoveRunIn(std::numeric_limits<float>::quiet_NaN()), 0.0f);
    }

    TEST(RagdollCoreShovePath, aBodyRamNeedsSpeedAndContactAndFloorsOnlyAtASprint)
    {
        BodyRamInput in;
        in.mFlatDistance = 50.0f;
        in.mClosing = 400.0f; // an ordinary run-in
        EXPECT_FALSE(evaluateBodyRam(in).mHits);
        in.mClosing = 420.0f;
        const auto light = evaluateBodyRam(in);
        EXPECT_TRUE(light.mHits);
        EXPECT_FALSE(light.mFalls);
        EXPECT_FLOAT_EQ(light.mSpeed, 120.0f);
        EXPECT_FLOAT_EQ(light.mMass, 20.0f);
        in.mClosing = 750.0f;
        const auto sprint = evaluateBodyRam(in);
        EXPECT_TRUE(sprint.mFalls);
        EXPECT_GT(sprint.mSpeed * sprint.mMass, 2.0f * light.mSpeed * light.mMass);
        // Into a guard: less of it, and floored only by more speed.
        in.mVictimGuards = true;
        const auto guarded = evaluateBodyRam(in);
        EXPECT_TRUE(guarded.mHits);
        EXPECT_FALSE(guarded.mFalls);
        EXPECT_LT(guarded.mSpeed, sprint.mSpeed);
        in.mClosing = 900.0f;
        EXPECT_TRUE(evaluateBodyRam(in).mFalls);
        // Fresh on its feet: never floored.
        in.mVictimFreshlyUp = true;
        EXPECT_FALSE(evaluateBodyRam(in).mFalls);
        in.mVictimFreshlyUp = in.mVictimGuards = false;
        // Apart, on another floor, or switched off: nothing.
        in.mFlatDistance = 80.0f;
        EXPECT_FALSE(evaluateBodyRam(in).mHits);
        in.mFlatDistance = 50.0f;
        in.mHeightGap = 90.0f;
        EXPECT_FALSE(evaluateBodyRam(in).mHits);
        in.mHeightGap = 0.0f;
        in.mTrigger = 0.0f;
        EXPECT_FALSE(evaluateBodyRam(in).mHits);
    }

    TEST(RagdollCoreShovePath, shoveIsPushBackOnlyAndNeverDirectlyFloorsOpponent)
    {
        ShoveKnockdownInput base;
        base.mShoverStrength = 50.0f;
        base.mVictimStrength = 50.0f;
        base.mVictimFatigue = 0.85f;
        base.mRunIn = 0.0f;
        base.mExtraClicks = 1;
        base.mShieldBash = true;
        EXPECT_FALSE(evaluateShoveKnockdown(base));

        ShoveKnockdownInput offBalance = base;
        offBalance.mVictimWasOffBalance = true;
        EXPECT_FALSE(evaluateShoveKnockdown(offBalance));

        ShoveKnockdownInput brute = base;
        brute.mShoverStrength = 100.0f;
        brute.mVictimStrength = 40.0f;
        EXPECT_FALSE(evaluateShoveKnockdown(brute));

        ShoveKnockdownInput spent = base;
        spent.mVictimFatigue = 0.05f;
        EXPECT_FALSE(evaluateShoveKnockdown(spent));

        ShoveKnockdownInput airborne = base;
        airborne.mVictimWasAirborne = true;
        EXPECT_FALSE(evaluateShoveKnockdown(airborne));

        ShoveKnockdownInput sprint = base;
        sprint.mRunIn = 350.0f;
        EXPECT_FALSE(evaluateShoveKnockdown(sprint));
    }

    TEST(RagdollCoreShovePath, getUpSecondWindBuildsSmoothlyToTwentyPercent)
    {
        // Already at or above 20% -> no second wind granted.
        EXPECT_FLOAT_EQ(beginGetUpSecondWind(40.0f, 200.0f), 0.0f);
        EXPECT_FLOAT_EQ(beginGetUpSecondWind(120.0f, 200.0f), 0.0f);

        // From 0/200 -> 40 fatigue budget that builds gradually over ~2.0 s, never instant.
        float remaining = beginGetUpSecondWind(0.0f, 200.0f);
        EXPECT_FLOAT_EQ(remaining, 40.0f);
        EXPECT_FLOAT_EQ(stepGetUpSecondWind(remaining, 0.0f, 200.0f, 0.0f), 0.0f);

        float fatigue = 0.0f;
        const float firstStep = stepGetUpSecondWind(remaining, fatigue, 200.0f, 0.1f);
        EXPECT_NEAR(firstStep, 2.0f, 1e-4f);
        fatigue += firstStep;
        EXPECT_LT(fatigue, 5.0f);

        for (int i = 0; i < 25; ++i)
            fatigue += stepGetUpSecondWind(remaining, fatigue, 200.0f, 0.1f);
        EXPECT_NEAR(fatigue, 40.0f, 1e-3f);
        EXPECT_FLOAT_EQ(remaining, 0.0f);

        // Starting at 12% (24/200) only builds the remaining 8% (16) up to 20% (40).
        float partial = beginGetUpSecondWind(24.0f, 200.0f);
        EXPECT_FLOAT_EQ(partial, 16.0f);
        float pFat = 24.0f;
        for (int i = 0; i < 8; ++i)
            pFat += stepGetUpSecondWind(partial, pFat, 200.0f, 0.1f);
        EXPECT_NEAR(pFat, 40.0f, 1e-3f);
        EXPECT_FLOAT_EQ(partial, 0.0f);

        // External regen/potion pushing fatigue past 20% cancels remaining buildup early.
        float early = beginGetUpSecondWind(0.0f, 200.0f);
        EXPECT_FLOAT_EQ(stepGetUpSecondWind(early, 50.0f, 200.0f, 0.1f), 0.0f);
        EXPECT_FLOAT_EQ(early, 0.0f);

        // Negative KO fatigue climbs smoothly through 0 toward 20%.
        float negRem = beginGetUpSecondWind(-10.0f, 200.0f);
        EXPECT_FLOAT_EQ(negRem, 50.0f);
        float negFat = -10.0f;
        negFat += stepGetUpSecondWind(negRem, negFat, 200.0f, 0.25f);
        EXPECT_NEAR(negFat, -5.0f, 1e-4f);
        for (int i = 0; i < 30; ++i)
            negFat += stepGetUpSecondWind(negRem, negFat, 200.0f, 0.1f);
        EXPECT_NEAR(negFat, 40.0f, 1e-3f);
        EXPECT_FLOAT_EQ(negRem, 0.0f);
    }
}
