#include <ragdollcore/balancecontroller.hpp>
#include <ragdollcore/staggerplan.hpp>
#include <ragdollcore/tuning.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <limits>
#include <optional>
#include <string>

namespace
{
    using namespace RagdollCore;

    constexpr float sAnkle = 8.0f; // the feet's z
    constexpr float sPi = 3.14159265f;

    // A body facing +Y (left = -X) with the left foot at `left` and the right
    // at `right` (x, y), both on the ground, the centre of mass at `com` (x, y)
    // moving at `velocity` (x, y).
    BalanceV3Input body(float lx, float ly, float rx, float ry, float cx, float cy, float vx = 0.0f, float vy = 0.0f)
    {
        BalanceV3Input input;
        input.mFeet[0].mPosition = JPH::RVec3(lx, ly, sAnkle);
        input.mFeet[0].mContact = true;
        input.mFeet[1].mPosition = JPH::RVec3(rx, ry, sAnkle);
        input.mFeet[1].mContact = true;
        input.mCom = JPH::RVec3(cx, cy, sAnkle + 77.0f);
        input.mComVelocity = JPH::Vec3(vx, vy, 0.0f);
        return input;
    }

    float x(const JPH::RVec3& v)
    {
        return static_cast<float>(v.GetX());
    }
    float y(const JPH::RVec3& v)
    {
        return static_cast<float>(v.GetY());
    }

    // The whole scene turned about z by `angle`.
    BalanceV3Input rotated(BalanceV3Input input, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        const auto turnR = [&](const JPH::RVec3& v) {
            return JPH::RVec3(c * x(v) - s * y(v), s * x(v) + c * y(v), static_cast<float>(v.GetZ()));
        };
        const auto turnV = [&](const JPH::Vec3& v) {
            return JPH::Vec3(c * v.GetX() - s * v.GetY(), s * v.GetX() + c * v.GetY(), v.GetZ());
        };
        input.mFeet[0].mPosition = turnR(input.mFeet[0].mPosition);
        input.mFeet[1].mPosition = turnR(input.mFeet[1].mPosition);
        input.mCom = turnR(input.mCom);
        input.mComVelocity = turnV(input.mComVelocity);
        input.mFacing = turnV(input.mFacing);
        return input;
    }

    BalanceV3Settings defaults()
    {
        return BalanceV3Settings{};
    }

    TEST(RagdollCoreBalanceController, standingStillSquareIsBalanced)
    {
        BalanceController controller(defaults());
        const BalanceV3Input input = body(-12, 0, 12, 0, 0, 0);
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        const BalanceV3Estimate& e = controller.lastEstimate();
        EXPECT_TRUE(e.mValid);
        EXPECT_EQ(e.mSupportFeet, 2);
        EXPECT_NEAR(e.mOmega, std::sqrt(627.2f / 77.0f), 1e-4f);
        EXPECT_GT(e.mMargin, 0.0f);
        EXPECT_NEAR(e.mMargin, 8.0f, 1e-3f); // the feet's half length to the toe/heel line
        EXPECT_NEAR(e.mPredictedMargin, e.mMargin, 1e-3f);
        EXPECT_NEAR(e.mStanceWidth, 24.0f, 1e-3f);
        EXPECT_NEAR(e.mStanceLength, 0.0f, 1e-3f);
        EXPECT_FALSE(e.mCrossed);
        EXPECT_NEAR(e.mLoad[0], 0.5f, 1e-3f);
        EXPECT_NEAR(e.mLoad[1], 0.5f, 1e-3f);
        EXPECT_NEAR(static_cast<float>(e.mCapture.GetZ()), sAnkle, 1e-3f);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::None);
        EXPECT_FALSE(choice.mStep);
        EXPECT_EQ(choice.mFoot, -1);
    }

    TEST(RagdollCoreBalanceController, loadFollowsTheCentreOfMass)
    {
        BalanceController controller(defaults());
        const BalanceV3Estimate e = controller.estimate(body(-12, 0, 12, 0, -6, 0));
        EXPECT_NEAR(e.mLoad[0], 0.75f, 1e-3f);
        EXPECT_NEAR(e.mLoad[1], 0.25f, 1e-3f);
        const BalanceV3Estimate past = controller.estimate(body(-12, 0, 12, 0, -30, 0));
        EXPECT_NEAR(past.mLoad[0], 1.0f, 1e-3f);
        EXPECT_NEAR(past.mLoad[1], 0.0f, 1e-3f);
    }

    // 0:16.9: the weight over the left (shield) foot, the body going back at
    // 100 u/s with the capture point about 10 u behind the heels: the right
    // foot steps long and straight back, at stance width.
    TEST(RagdollCoreBalanceController, weightOnTheLeftGoingBackStepsTheRightFootBack)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const BalanceV3Input input = body(-12, 0, 12, 0, -10, 17, 0, -100);
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        const BalanceV3Estimate& e = controller.lastEstimate();
        EXPECT_NEAR(y(e.mCapture), 17.0f - 100.0f / e.mOmega, 1e-2f);
        EXPECT_NEAR(e.mMargin, y(e.mCapture) + 8.0f, 1e-2f); // ~10 u behind the heel line
        EXPECT_LT(e.mPredictedMargin, -s.mMargin);
        EXPECT_GT(e.mLoad[0], 0.8f);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::Capture);
        EXPECT_TRUE(choice.mStep);
        EXPECT_EQ(choice.mFoot, 1);
        EXPECT_FALSE(choice.mCannotCapture);
        EXPECT_LT(y(choice.mTarget), y(e.mPredictedCapture)); // past the capture point: the overshoot
        EXPECT_GE(x(choice.mTarget) - (-12.0f), s.mStanceWidth - 1e-3f); // at stance width right of the left foot
        EXPECT_NEAR(static_cast<float>(choice.mTarget.GetZ()), sAnkle, 1e-3f);
        EXPECT_LT(choice.mCost[1], choice.mCost[0]);
        EXPECT_FALSE(choice.mPathBlocked[1]);
        EXPECT_GE(choice.mSwingTime, s.mSwingMin);
        EXPECT_LE(choice.mSwingTime, s.mSwingMax);
    }

    // The same at any facing: the frame is the facing's, not the world's.
    TEST(RagdollCoreBalanceController, theChoiceTurnsWithTheFacing)
    {
        BalanceController controller(defaults());
        const BalanceV3Input base = body(-12, 0, 12, 0, -10, 17, 0, -100);
        const BalanceV3Choice reference = controller.choose(base, controller.estimate(base), false);
        for (const float angle : { 0.5f * sPi, sPi, -0.7f, 2.4f })
        {
            const BalanceV3Input input = rotated(base, angle);
            const BalanceV3Choice choice = controller.choose(input, controller.estimate(input), false);
            EXPECT_EQ(choice.mReason, BalanceV3Reason::Capture) << angle;
            EXPECT_EQ(choice.mFoot, reference.mFoot) << angle;
            const float c = std::cos(angle);
            const float sn = std::sin(angle);
            EXPECT_NEAR(x(choice.mTarget), c * x(reference.mTarget) - sn * y(reference.mTarget), 1e-2f) << angle;
            EXPECT_NEAR(y(choice.mTarget), sn * x(reference.mTarget) + c * y(reference.mTarget), 1e-2f) << angle;
        }
    }

    // A push to the left past the left foot: the left foot steps out left; the
    // right does not cross over through it.
    TEST(RagdollCoreBalanceController, sidewaysPushStepsTheNearFootNotACrossover)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const BalanceV3Input input = body(-12, 0, 12, 0, -5, 0, -60, 0);
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(choice.mFoot, 0);
        EXPECT_LT(x(choice.mTarget), -12.0f - s.mStanceWidth + 1e-3f);
        EXPECT_FALSE(choice.mPathBlocked[0]);
        // The right foot's option crosses through the left: blocked and dearer.
        EXPECT_TRUE(choice.mPathBlocked[1]);
        EXPECT_GT(choice.mCost[1], choice.mCost[0] + s.mBlockedCost);
    }

    // Tandem feet, the right a little ahead in line with the left, the weight
    // on the left and going back: the right's way back runs through the left
    // foot, so it is marked blocked and the left steps although it is loaded.
    TEST(RagdollCoreBalanceController, aPathThroughThePlantedFootIsBlocked)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const BalanceV3Input input = body(0, 0, 0, 12, 0, -2, 0, -50);
        const BalanceV3Estimate e = controller.estimate(input);
        EXPECT_NEAR(e.mLoad[0], 1.0f, 1e-3f);
        const BalanceV3Choice choice = controller.choose(input, e, false);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::Capture);
        EXPECT_TRUE(choice.mPathBlocked[1]);
        EXPECT_FALSE(choice.mPathBlocked[0]);
        EXPECT_EQ(choice.mFoot, 0);
        // Without the blocked cost the right would have been the cheaper.
        EXPECT_LT(choice.mCost[1] - s.mBlockedCost, choice.mCost[0]);
        EXPECT_LT(y(choice.mTarget), 0.0f);
        EXPECT_LE(x(choice.mTarget), -s.mStanceWidth + 1e-3f);
    }

    // Feet 8 u apart, slow: after the repair delay one foot steps back out to
    // stance width (0:35.9, 1:19.7).
    TEST(RagdollCoreBalanceController, narrowStanceIsRepairedAfterTheDelay)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const BalanceV3Input input = body(-4, 0, 4, 0, 0, 0, 3, 0);
        EXPECT_EQ(controller.update(input, 0.1f).mReason, BalanceV3Reason::None);
        EXPECT_EQ(controller.update(input, 0.1f).mReason, BalanceV3Reason::None);
        const BalanceV3Choice& choice = controller.update(input, 0.1f);
        ASSERT_EQ(choice.mReason, BalanceV3Reason::Repair);
        EXPECT_TRUE(choice.mStep);
        ASSERT_TRUE(choice.mFoot == 0 || choice.mFoot == 1);
        const float other = choice.mFoot == 0 ? 4.0f : -4.0f;
        const float width = std::abs(x(choice.mTarget) - other);
        EXPECT_GE(width, s.mMinStanceWidth);
        EXPECT_NEAR(width, s.mStanceWidth, 1e-3f);
        // On its own side, keeping its place along the facing.
        EXPECT_EQ(choice.mFoot == 0, x(choice.mTarget) < other);
        EXPECT_NEAR(y(choice.mTarget), 0.0f, 1e-3f);
        // Moving or a reset restarts the clock.
        controller.reset();
        EXPECT_EQ(controller.update(input, 0.1f).mReason, BalanceV3Reason::None);
        EXPECT_EQ(controller.update(body(-4, 0, 4, 0, 0, 0, 25, 0), 0.5f).mReason, BalanceV3Reason::None);
        EXPECT_EQ(controller.update(input, 0.2f).mReason, BalanceV3Reason::None);
    }

    TEST(RagdollCoreBalanceController, fightingRepairsToTheFightStance)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        BalanceV3Input input = body(-10, 0, 10, 0, 0, 0);
        input.mFighting = true;
        const BalanceV3Estimate e = controller.estimate(input);
        // 20 u is wide enough to stand: no repair however long.
        EXPECT_EQ(controller.choose(input, e, true).mReason, BalanceV3Reason::None);
        BalanceV3Input narrow = body(-6, 0, 6, 0, 0, 0);
        narrow.mFighting = true;
        const BalanceV3Choice choice = controller.choose(narrow, controller.estimate(narrow), true);
        ASSERT_EQ(choice.mReason, BalanceV3Reason::Repair);
        const float other = choice.mFoot == 0 ? 6.0f : -6.0f;
        EXPECT_NEAR(std::abs(x(choice.mTarget) - other), s.mFightStanceWidth, 1e-3f);
    }

    TEST(RagdollCoreBalanceController, crossedFeetAreRepaired)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        // The left foot right of the right one, a little ahead.
        const BalanceV3Input input = body(6, 10, -6, -10, 0, 0);
        BalanceV3Choice choice;
        for (int i = 0; i < 4; ++i)
            choice = controller.update(input, 0.1f);
        EXPECT_TRUE(controller.lastEstimate().mCrossed);
        EXPECT_NEAR(controller.lastEstimate().mStanceWidth, -12.0f, 1e-3f);
        ASSERT_EQ(choice.mReason, BalanceV3Reason::Repair);
        const float otherX = choice.mFoot == 0 ? -6.0f : 6.0f;
        // Uncrossed: the left foot ends left of the right (smaller x), and the
        // reverse; on its own side of the weight, half the width out (a
        // second repair widens it: the whole width past the other foot would
        // leave the weight outside both feet).
        const float width = choice.mFoot == 0 ? otherX - x(choice.mTarget) : x(choice.mTarget) - otherX;
        EXPECT_GT(width, 0.0f);
        EXPECT_NEAR(std::abs(x(choice.mTarget)), 0.5f * s.mStanceWidth, 1e-3f);
        EXPECT_EQ(choice.mFoot == 0, x(choice.mTarget) < 0.0f);
        // Then the narrow stance (12 u) is repaired to the width.
        BalanceV3Input after = choice.mFoot == 0 ? body(-12, 10, -6, -10, -6, 0) : body(6, 10, 12, -10, 6, 0);
        BalanceV3Choice next;
        for (int i = 0; i < 4; ++i)
            next = controller.update(after, 0.1f);
        ASSERT_EQ(next.mReason, BalanceV3Reason::Repair);
        EXPECT_FALSE(controller.lastEstimate().mCrossed);
    }

    TEST(RagdollCoreBalanceController, aCapturePointBeyondReachCannotBeCaptured)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const float omega = std::sqrt(627.2f / 77.0f);
        // Capture point three reaches behind the feet.
        const BalanceV3Input input = body(-12, 0, 12, 0, 0, 0, 0, -3.0f * s.mReach * omega);
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::CannotCapture);
        EXPECT_TRUE(choice.mCannotCapture);
        EXPECT_TRUE(choice.mStep); // the best clamped step is still reported
        ASSERT_TRUE(choice.mFoot == 0 || choice.mFoot == 1);
        const JPH::RVec3 stance = input.mFeet[static_cast<std::size_t>(1 - choice.mFoot)].mPosition;
        const float dx = x(choice.mTarget) - x(stance);
        const float dy = y(choice.mTarget) - y(stance);
        EXPECT_NEAR(std::sqrt(dx * dx + dy * dy), s.mReach, 1e-2f);
        EXPECT_LT(y(choice.mTarget), 0.0f);
        EXPECT_NEAR(choice.mSwingTime, s.mSwingMax, 1e-3f);

        // Weak legs shorten the reach.
        BalanceV3Input weak = body(-12, 0, 12, 0, 0, 0, 0, -68); // lands ~52 u from the stance foot
        EXPECT_EQ(controller.update(weak, 0.01f).mReason, BalanceV3Reason::Capture);
        weak.mStrength = 0.4f;
        EXPECT_EQ(controller.update(weak, 0.01f).mReason, BalanceV3Reason::CannotCapture);
    }

    TEST(RagdollCoreBalanceController, aSwingingFootIsReAimed)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        BalanceV3Input input = body(-12, 0, 12, 10, -8, 0, 0, -60);
        input.mFeet[1].mContact = false;
        input.mFeet[1].mSwinging = true;
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        const BalanceV3Estimate& e = controller.lastEstimate();
        EXPECT_EQ(e.mSupportFeet, 1);
        EXPECT_NEAR(e.mLoad[0], 1.0f, 1e-3f);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::Swinging);
        EXPECT_TRUE(choice.mStep);
        EXPECT_EQ(choice.mFoot, 1);
        // Re-aimed behind (where the weight goes), at stance width right of the left foot.
        EXPECT_LT(y(choice.mTarget), y(e.mPredictedCapture));
        EXPECT_GE(x(choice.mTarget), -12.0f + s.mStanceWidth - 1e-3f);
        // Moving the weight moves the landing.
        input.mComVelocity = JPH::Vec3(0, -90, 0);
        const float before = y(choice.mTarget);
        EXPECT_LT(y(controller.update(input, 0.01f).mTarget), before);
    }

    TEST(RagdollCoreBalanceController, noFootOnTheGroundIsAirborne)
    {
        BalanceController controller(defaults());
        BalanceV3Input input = body(-12, 0, 12, 0, 0, 0, 0, -300);
        input.mFeet[0].mContact = false;
        input.mFeet[1].mContact = false;
        const BalanceV3Choice& choice = controller.update(input, 0.01f);
        EXPECT_FALSE(controller.lastEstimate().mValid);
        EXPECT_EQ(controller.lastEstimate().mSupportFeet, 0);
        EXPECT_EQ(choice.mReason, BalanceV3Reason::Airborne);
        EXPECT_FALSE(choice.mStep);
        EXPECT_EQ(choice.mFoot, -1);
    }

    TEST(RagdollCoreBalanceController, settingsParse)
    {
        const BalanceV3Settings d;
        const BalanceV3Settings none = parseBalanceV3Settings(nullptr);
        EXPECT_EQ(none.mMargin, d.mMargin);
        EXPECT_EQ(parseBalanceV3Settings("").mReach, d.mReach);

        const BalanceV3Settings s = parseBalanceV3Settings("4,5,,30,40,60");
        EXPECT_FLOAT_EQ(s.mMargin, 4.0f);
        EXPECT_FLOAT_EQ(s.mOvershoot, 5.0f);
        EXPECT_FLOAT_EQ(s.mMinStanceWidth, d.mMinStanceWidth);
        EXPECT_FLOAT_EQ(s.mStanceWidth, 30.0f);
        EXPECT_FLOAT_EQ(s.mFightStanceWidth, 40.0f);
        EXPECT_FLOAT_EQ(s.mReach, 60.0f);
        EXPECT_FLOAT_EQ(s.mSwingMin, d.mSwingMin);
        EXPECT_FLOAT_EQ(s.mRepairSpeed, d.mRepairSpeed);

        const BalanceV3Settings bad = parseBalanceV3Settings("x, 7 ,-3,2a,inf,,0.2,0.1,,,,,0.5,15");
        EXPECT_FLOAT_EQ(bad.mMargin, d.mMargin);
        EXPECT_FLOAT_EQ(bad.mOvershoot, 7.0f);
        EXPECT_FLOAT_EQ(bad.mMinStanceWidth, d.mMinStanceWidth);
        EXPECT_FLOAT_EQ(bad.mStanceWidth, d.mStanceWidth);
        EXPECT_FLOAT_EQ(bad.mFightStanceWidth, d.mFightStanceWidth);
        EXPECT_FLOAT_EQ(bad.mReach, d.mReach);
        EXPECT_FLOAT_EQ(bad.mSwingMin, 0.2f);
        EXPECT_FLOAT_EQ(bad.mSwingMax, 0.2f); // below swing_min: raised to it
        EXPECT_FLOAT_EQ(bad.mRepairDelay, 0.5f);
        EXPECT_FLOAT_EQ(bad.mRepairSpeed, 15.0f);
    }

    // Stage 3: the chain bound - one step leaves nothing, each further step
    // catches its reach less the run-away during its swing.
    TEST(RagdollCoreBalanceController, theChainBoundGrowsWithTheSteps)
    {
        const float omega = std::sqrt(627.2f / 77.0f);
        const float shrink = std::exp(-omega * 0.25f);
        EXPECT_FLOAT_EQ(balanceV3ChainBound(75.0f, omega, 0.25f, 1), 0.0f);
        EXPECT_NEAR(balanceV3ChainBound(75.0f, omega, 0.25f, 2), 75.0f * shrink, 1e-3f);
        EXPECT_NEAR(balanceV3ChainBound(75.0f, omega, 0.25f, 3), (75.0f + 75.0f * shrink) * shrink, 1e-3f);
        EXPECT_FLOAT_EQ(balanceV3ChainBound(0.0f, omega, 0.25f, 3), 0.0f);
        EXPECT_FLOAT_EQ(balanceV3ChainBound(75.0f, 0.0f, 0.25f, 3), 0.0f);
    }

    // Stage 3 (0:26.6, a 4-step chest-blow stagger): a capture point a little
    // past one step's reach is the first step of a chain, as far as the leg
    // reaches; stages 1-2 (one step) call it cannot capture. Three reaches
    // out is past any chain.
    TEST(RagdollCoreBalanceController, aChainOfStepsCatchesWhatOneCannot)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        const float omega = std::sqrt(627.2f / 77.0f);
        // Capture point 49 u behind: ~91 u at touchdown, a landing ~100 u from the stance foot.
        BalanceV3Input input = body(-12, 0, 12, 0, 0, 0, 0, -0.65f * s.mReach * omega);
        const BalanceV3Estimate e = controller.estimate(input);
        const BalanceV3Choice one = controller.choose(input, e, false);
        EXPECT_EQ(one.mReason, BalanceV3Reason::CannotCapture);
        input.mCaptureSteps = 3;
        const BalanceV3Choice chain = controller.choose(input, e, false);
        ASSERT_EQ(chain.mReason, BalanceV3Reason::Capture);
        EXPECT_TRUE(chain.mChained);
        EXPECT_FALSE(chain.mCannotCapture);
        EXPECT_GT(chain.mBeyond, 0.0f);
        EXPECT_LE(chain.mBeyond, balanceV3ChainBound(s.mReach, e.mOmega, s.mSwingMin, 3) + 1e-3f);
        const JPH::RVec3 stance = input.mFeet[static_cast<std::size_t>(1 - chain.mFoot)].mPosition;
        EXPECT_NEAR(std::hypot(x(chain.mTarget) - x(stance), y(chain.mTarget) - y(stance)), s.mReach, 1e-2f);
        EXPECT_LT(y(chain.mTarget), 0.0f);

        BalanceV3Input far = body(-12, 0, 12, 0, 0, 0, 0, -3.0f * s.mReach * omega);
        far.mCaptureSteps = 3;
        EXPECT_EQ(controller.choose(far, controller.estimate(far), false).mReason, BalanceV3Reason::CannotCapture);
        // A weak body (the knockdown dip) chains less far.
        input.mStrength = 0.4f;
        EXPECT_EQ(controller.choose(input, controller.estimate(input), false).mReason, BalanceV3Reason::CannotCapture);
    }

    TEST(RagdollCoreBalanceController, aSwingIsReAimedOnlyEarly)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        BalanceV3Input input = body(-12, 0, 12, 10, -8, 0, 0, -60);
        input.mFeet[1].mContact = false;
        input.mFeet[1].mSwinging = true;
        input.mFeet[1].mPhase = 0.3f;
        EXPECT_TRUE(controller.update(input, 0.01f).mReaim);
        input.mFeet[1].mPhase = s.mReaimUntil + 0.05f;
        const BalanceV3Choice& late = controller.update(input, 0.01f);
        EXPECT_EQ(late.mReason, BalanceV3Reason::Swinging);
        EXPECT_FALSE(late.mReaim);
    }

    // Stage 3: a swing is never re-aimed across the stance foot (the capture
    // point drifting past it is left to the other foot's next step); stages
    // 1-2 (one step, shadow) keep the crossover.
    TEST(RagdollCoreBalanceController, aReAimedSwingStaysOnItsOwnSide)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        // The right foot in the air; the weight going left past the planted left foot.
        BalanceV3Input input = body(-12, 0, 12, 0, -14, 0, -90, 0);
        input.mFeet[1].mContact = false;
        input.mFeet[1].mSwinging = true;
        input.mFeet[1].mPhase = 0.2f;
        const BalanceV3Choice shadow = controller.choose(input, controller.estimate(input), false);
        ASSERT_EQ(shadow.mReason, BalanceV3Reason::Swinging);
        EXPECT_LT(x(shadow.mTarget), -12.0f); // stages 1-2: the crossover
        input.mCaptureSteps = 3;
        const BalanceV3Choice stage3 = controller.choose(input, controller.estimate(input), false);
        ASSERT_EQ(stage3.mReason, BalanceV3Reason::Swinging);
        EXPECT_GE(x(stage3.mTarget) - (-12.0f), s.mStanceWidth - 1e-3f); // right of the left foot, at width
    }

    // Stage 3, the reaction's end: no step wanted for mEndHold while slow.
    TEST(RagdollCoreBalanceController, aReactionEndsWhenNothingIsWantedAndSlow)
    {
        const BalanceV3Settings s = defaults();
        BalanceV3Reaction reaction(s);
        EXPECT_FALSE(reaction.running());
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 0.0f, 0.1f));
        EXPECT_TRUE(reaction.repairAllowed()); // at rest, never repaired: allowed
        reaction.start();
        EXPECT_TRUE(reaction.running());
        EXPECT_FALSE(reaction.repairAllowed()); // not while it runs
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Capture, 80.0f, 0.1f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Swinging, 60.0f, 0.1f));
        // Nothing wanted, still moving: not over.
        for (int i = 0; i < 5; ++i)
            EXPECT_FALSE(reaction.step(BalanceV3Reason::None, s.mSettleSpeed + 5.0f, 0.1f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 5.0f, 0.1f));
        EXPECT_TRUE(reaction.step(BalanceV3Reason::None, 5.0f, 0.1f)); // 0.2 s quiet
        EXPECT_FALSE(reaction.running());
        // A repair may follow (two: crossed feet take one step each), then the gap.
        EXPECT_TRUE(reaction.repairAllowed());
        reaction.repairTaken();
        EXPECT_TRUE(reaction.repairAllowed());
        reaction.repairTaken();
        EXPECT_FALSE(reaction.repairAllowed());
        for (int i = 0; i < 16; ++i)
            reaction.step(BalanceV3Reason::None, 0.0f, 0.1f);
        EXPECT_TRUE(reaction.repairAllowed());
        // A wanted step restarts the quiet clock; the maximum ends it anyway.
        reaction.start();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 5.0f, 0.15f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Capture, 5.0f, 0.01f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 5.0f, 0.15f));
        bool ended = false;
        for (int i = 0; i < 60 && !ended; ++i)
            ended = reaction.step(BalanceV3Reason::Capture, 100.0f, 0.1f);
        EXPECT_TRUE(ended);
        EXPECT_GE(reaction.age(), s.mReactionMax - 1e-3f);
    }

    // Stage 3, the knockdown dice: a "down" roll dips the legs' strength (the
    // reach) for mDipTime and starts the reaction.
    TEST(RagdollCoreBalanceController, aKnockdownDipsTheStrength)
    {
        const BalanceV3Settings s = defaults();
        BalanceV3Reaction reaction(s);
        EXPECT_FLOAT_EQ(reaction.strength(1.0f), 1.0f);
        reaction.knockdown();
        EXPECT_TRUE(reaction.running());
        EXPECT_FLOAT_EQ(reaction.strength(1.0f), s.mDipStrength);
        EXPECT_FLOAT_EQ(reaction.strength(0.3f), 0.3f);
        reaction.step(BalanceV3Reason::Capture, 50.0f, 0.3f);
        EXPECT_FLOAT_EQ(reaction.strength(1.0f), s.mDipStrength);
        reaction.step(BalanceV3Reason::Capture, 50.0f, 0.3f);
        EXPECT_FLOAT_EQ(reaction.strength(1.0f), 1.0f);
        reaction.reset();
        EXPECT_FALSE(reaction.running());
    }

    TEST(RagdollCoreBalanceController, stageThreeSettingsParse)
    {
        const BalanceV3Settings d;
        const BalanceV3Settings s
            = parseBalanceV3Settings(",,,,,,,,,,,,,,2,0.6,15,0.3,0.4,0.7,3,2,0");
        EXPECT_FLOAT_EQ(s.mChainSteps, 2.0f);
        EXPECT_FLOAT_EQ(s.mReaimUntil, 0.6f);
        EXPECT_FLOAT_EQ(s.mSettleSpeed, 15.0f);
        EXPECT_FLOAT_EQ(s.mEndHold, 0.3f);
        EXPECT_FLOAT_EQ(s.mDipStrength, 0.4f);
        EXPECT_FLOAT_EQ(s.mDipTime, 0.7f);
        EXPECT_FLOAT_EQ(s.mReactionMax, 3.0f);
        EXPECT_FLOAT_EQ(s.mRepairGap, 2.0f);
        EXPECT_FLOAT_EQ(s.mKnockdownFalls, 0.0f);
        EXPECT_FLOAT_EQ(d.mKnockdownFalls, 1.0f);
        EXPECT_FLOAT_EQ(s.mMargin, d.mMargin);
        EXPECT_FLOAT_EQ(parseBalanceV3Settings(",,,,,,,,,,,,,,0").mChainSteps, 1.0f); // at least one step
        EXPECT_FLOAT_EQ(d.mChainSteps, 3.0f);
    }

    // Stage 3: the stagger plan carries only its posture and clock (the
    // controller takes the steps): it eases in, counts the controller's steps,
    // never ends by itself before its time limit, and eases out after stop().
    TEST(RagdollCoreBalanceController, aCarriedPlanKeepsItsPostureOnly)
    {
        StaggerSettings settings;
        settings.mEnabled = true;
        StaggerStart start;
        start.mTier = ReactionTier::Stagger;
        start.mDv = 120.0f;
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start, settings));
        for (int i = 0; i < 10; ++i)
            EXPECT_FALSE(plan.carry(0.02f));
        EXPECT_TRUE(plan.active());
        EXPECT_FLOAT_EQ(plan.posture(), 1.0f);
        plan.noteStep();
        plan.noteStep();
        EXPECT_EQ(plan.stepsTaken(), 2);
        // Past the time limit it ends on its own ("timeout").
        bool ended = false;
        for (int i = 0; i < 400 && !ended; ++i)
            ended = plan.carry(0.02f);
        EXPECT_TRUE(ended);
        EXPECT_FALSE(plan.active());
        ASSERT_NE(plan.endReason(), nullptr);
        EXPECT_STREQ(plan.endReason(), "timeout");
        // Stopped: the posture eases out over 0.4 s.
        ASSERT_TRUE(plan.begin(start, settings));
        for (int i = 0; i < 10; ++i)
            plan.carry(0.02f);
        plan.stop();
        plan.carry(0.2f);
        EXPECT_NEAR(plan.posture(), 0.5f, 1e-3f);
        plan.carry(0.4f);
        EXPECT_FLOAT_EQ(plan.posture(), 0.0f);
        plan.noteStep(); // not counted once stopped
        EXPECT_EQ(plan.stepsTaken(), 0);
    }

    TEST(RagdollCoreBalanceController, describesTheChoice)
    {
        BalanceController controller(defaults());
        controller.update(body(-12, 0, 12, 0, -10, 17, 0, -100), 0.01f);
        const std::string line = describeBalanceV3(controller.lastEstimate(), controller.lastChoice());
        EXPECT_EQ(line.rfind("margin=", 0), 0u) << line;
        for (const char* key : { " pmargin=", " width=24.0", " crossed=0", " load=", " want=capture", " foot=1",
                 " target=", " swing=", " cost=", " blocked=0," })
            EXPECT_NE(line.find(key), std::string::npos) << key << " in " << line;
        EXPECT_STREQ(balanceV3ReasonName(BalanceV3Reason::CannotCapture), "cannot_capture");
        EXPECT_STREQ(balanceV3ReasonName(BalanceV3Reason::Airborne), "airborne");
    }

    // ---- Stage 6: the bladed fighting stance and step-and-drag ------------

    BalanceV3Input bladed(BalanceV3Input input, float dx = 0.0f, float dy = 0.0f)
    {
        input.mBladed = true;
        input.mFighting = true;
        input.mDesiredVelocity = JPH::Vec3(dx, dy, 0.0f);
        input.mFootwork = dx * dx + dy * dy > 15.0f * 15.0f;
        return input;
    }

    TEST(RagdollCoreBalanceController, theBladedSpotsPutTheShieldFootForward)
    {
        const BalanceV3Settings s = defaults();
        // Facing +Y, left = -X: the left foot ahead and to the left.
        const JPH::RVec3 l = balanceV3BladeSpot(s, JPH::RVec3(0, 0, 8), JPH::Vec3::sAxisY(), 0);
        const JPH::RVec3 r = balanceV3BladeSpot(s, JPH::RVec3(0, 0, 8), JPH::Vec3::sAxisY(), 1);
        EXPECT_NEAR(x(l), -13.0f, 1e-3f);
        EXPECT_NEAR(y(l), 15.0f, 1e-3f);
        EXPECT_NEAR(x(r), 13.0f, 1e-3f);
        EXPECT_NEAR(y(r), -15.0f, 1e-3f);
        // 35-45 u between the feet.
        const float apart = std::hypot(x(l) - x(r), y(l) - y(r));
        EXPECT_GT(apart, 35.0f);
        EXPECT_LT(apart, 45.0f);
    }

    TEST(RagdollCoreBalanceController, aSquareFightingStanceIsRepairedToTheBlade)
    {
        BalanceController controller(defaults());
        const BalanceV3Input input = bladed(body(-12, 0, 12, 0, 0, 0));
        EXPECT_EQ(controller.update(input, 0.2f).mReason, BalanceV3Reason::None);
        const BalanceV3Choice& choice = controller.update(input, 0.2f);
        ASSERT_EQ(choice.mReason, BalanceV3Reason::Repair);
        ASSERT_TRUE(choice.mStep);
        const JPH::RVec3 spot = balanceV3BladeSpot(defaults(), input.mCom, input.mFacing, choice.mFoot);
        EXPECT_NEAR(x(choice.mTarget), x(spot), 1e-3f);
        EXPECT_NEAR(y(choice.mTarget), y(spot), 1e-3f);
        // Not fighting: the same square stance is fine (24 u wide).
        BalanceController calm(defaults());
        calm.update(body(-12, 0, 12, 0, 0, 0), 0.2f);
        EXPECT_EQ(calm.update(body(-12, 0, 12, 0, 0, 0), 0.2f).mReason, BalanceV3Reason::None);
    }

    TEST(RagdollCoreBalanceController, aBladedStanceInShapeIsLeftAlone)
    {
        BalanceController controller(defaults());
        const BalanceV3Input input = bladed(body(-13, 15, 13, -15, 0, 0));
        for (int i = 0; i < 10; ++i)
            EXPECT_EQ(controller.update(input, 0.2f).mReason, BalanceV3Reason::None);
        EXPECT_NEAR(controller.lastEstimate().mStanceLength, 30.0f, 1e-3f);
        EXPECT_NEAR(controller.lastEstimate().mStanceWidth, 26.0f, 1e-3f);
    }

    TEST(RagdollCoreBalanceController, wrongFootForwardIsRepairedWhileFighting)
    {
        BalanceController controller(defaults());
        const BalanceV3Input input = bladed(body(-13, -15, 13, 15, 0, 0));
        controller.update(input, 0.2f);
        EXPECT_EQ(controller.update(input, 0.2f).mReason, BalanceV3Reason::Repair);
    }

    TEST(RagdollCoreBalanceController, stepAndDragLeadsWithTheFootTowardTheMotion)
    {
        BalanceController controller(defaults());
        // Forward: the left (front) foot steps first, to its spot ahead.
        const BalanceV3Choice& forward = controller.update(bladed(body(-13, 15, 13, -15, 0, 0), 0, 60), 0.01f);
        ASSERT_EQ(forward.mReason, BalanceV3Reason::Footwork);
        EXPECT_EQ(forward.mFoot, 0);
        EXPECT_NEAR(x(forward.mTarget), -13.0f, 1e-3f);
        EXPECT_NEAR(y(forward.mTarget), 15.0f + 60.0f * 0.35f, 1e-3f);
        EXPECT_NEAR(forward.mSwingTime, defaults().mSwingMin, 1e-4f);
        // Backward: the right (rear) foot leads.
        const BalanceV3Choice& back = controller.update(bladed(body(-13, 15, 13, -15, 0, 0), 0, -60), 0.01f);
        ASSERT_EQ(back.mReason, BalanceV3Reason::Footwork);
        EXPECT_EQ(back.mFoot, 1);
        EXPECT_NEAR(y(back.mTarget), -15.0f - 60.0f * 0.35f, 1e-3f);
    }

    TEST(RagdollCoreBalanceController, theOtherFootIsDraggedAfterTheLead)
    {
        BalanceController controller(defaults());
        // The lead foot has landed at its spot ahead; the rear follows the
        // same way and keeps the stance (never passes the lead).
        const BalanceV3Choice& choice
            = controller.update(bladed(body(-13, 36, 13, -15, 0, 0), 0, 60), 0.01f);
        ASSERT_EQ(choice.mReason, BalanceV3Reason::Footwork);
        EXPECT_EQ(choice.mFoot, 1);
        EXPECT_NEAR(x(choice.mTarget), 13.0f, 1e-3f);
        EXPECT_NEAR(y(choice.mTarget), 6.0f, 1e-3f);
        EXPECT_LT(y(choice.mTarget), 36.0f);
        // Feet at their spots and the centre not yet ahead (a crawl just
        // over the line, look 0): no step.
        BalanceV3Settings look0 = defaults();
        look0.mShuffleLook = 0.0f;
        BalanceController still(look0);
        EXPECT_EQ(still.update(bladed(body(-13, 15, 13, -15, 0, 0), 0, 20), 0.01f).mReason, BalanceV3Reason::None);
    }

    TEST(RagdollCoreBalanceController, footworkTakesTheAskedMotionOffTheCapturePoint)
    {
        BalanceController controller(defaults());
        // Moving at the asked 70 u/s: not a fall, a footwork step.
        const BalanceV3Input moving = bladed(body(-13, 15, 13, -15, 0, 10, 0, 70), 0, 70);
        EXPECT_EQ(controller.update(moving, 0.01f).mReason, BalanceV3Reason::Footwork);
        EXPECT_GT(controller.lastEstimate().mPredictedMargin, 0.0f);
        // Far faster than asked: the excess is a capture need.
        const BalanceV3Input shoved = bladed(body(-13, 15, 13, -15, 0, 10, 0, 120), 0, 70);
        EXPECT_EQ(controller.update(shoved, 0.01f).mReason, BalanceV3Reason::Capture);
    }

    TEST(RagdollCoreBalanceController, stageSixSettingsParse)
    {
        BalanceV3Settings s;
        parseBalanceV6Settings("20,40,,90,0.5,4,30,6,15,0.8", s);
        EXPECT_FLOAT_EQ(s.mBladeWidth, 20.0f);
        EXPECT_FLOAT_EQ(s.mBladeLength, 40.0f);
        EXPECT_FLOAT_EQ(s.mBladeSlack, 12.0f);
        EXPECT_FLOAT_EQ(s.mShuffleMax, 90.0f);
        EXPECT_FLOAT_EQ(s.mShuffleLook, 0.5f);
        EXPECT_FLOAT_EQ(s.mShuffleMinStep, 4.0f);
        EXPECT_FLOAT_EQ(s.mShuffleMaxStep, 30.0f);
        EXPECT_FLOAT_EQ(s.mFightCrouch, 6.0f);
        EXPECT_FLOAT_EQ(s.mFightKnee, 15.0f);
        EXPECT_FLOAT_EQ(s.mRootRamp, 0.8f);
        BalanceV3Settings d;
        parseBalanceV6Settings("x,-1", d);
        EXPECT_FLOAT_EQ(d.mBladeWidth, 26.0f);
        EXPECT_FLOAT_EQ(d.mBladeLength, 30.0f);
        EXPECT_STREQ(balanceV3ReasonName(BalanceV3Reason::Footwork), "footwork");
    }

    // Stage 7: a body asked to move (the player holding a key) ends its
    // reaction once the weight is caught after its capture step landed, with
    // no end hold and no speed test; NPCs (no margin passed) keep the old end.
    TEST(RagdollCoreBalanceController, anAskedReactionEndsOnceCaughtAfterItsStepLanded)
    {
        const BalanceV3Settings s = balanceV3PlayerDefaults();
        BalanceV3Reaction reaction(s);
        reaction.start();
        reaction.captureIssued();
        // Caught but the step is still in the air: not over.
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 150.0f, 0.05f, 3.0f));
        reaction.captureLanded();
        // Outside the support: not over.
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 150.0f, 0.05f, -2.0f));
        // A step still wanted: not over.
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Capture, 150.0f, 0.05f, 3.0f));
        // Caught, walking at 150 u/s: over at once.
        EXPECT_TRUE(reaction.step(BalanceV3Reason::None, 150.0f, 0.01f, 0.0f));
        EXPECT_FALSE(reaction.running());
        // Without the margin (the NPCs' call) the same walking body is not slow: it runs on.
        reaction.start();
        reaction.captureIssued();
        reaction.captureLanded();
        for (int i = 0; i < 10; ++i)
            EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 150.0f, 0.05f));
        // Walking as asked (10 u/s past the request) with the weight still
        // ahead of the feet: over once no foot is in the air.
        reaction.reset();
        reaction.start();
        reaction.captureIssued();
        reaction.captureLanded();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Swinging, 10.0f, 0.05f, -12.0f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Capture, 45.0f, 0.05f, -12.0f));
        EXPECT_TRUE(reaction.step(BalanceV3Reason::Capture, 10.0f, 0.05f, -12.0f));
        // A new reaction forgets the last one's steps.
        reaction.reset();
        reaction.start();
        reaction.captureIssued();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 150.0f, 0.5f, 3.0f));
    }

    TEST(RagdollCoreBalanceController, anAskedReactionWithNoStepEndsAfterTheMinimum)
    {
        const BalanceV3Settings s = balanceV3PlayerDefaults();
        BalanceV3Reaction reaction(s);
        reaction.start();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 120.0f, 0.1f, 4.0f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 120.0f, 0.1f, 4.0f));
        EXPECT_TRUE(reaction.step(BalanceV3Reason::None, 120.0f, 0.1f, 4.0f)); // 0.3 s
        // Standing still (no margin passed): the player's 0.1 s hold under 30 u/s.
        reaction.start();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::None, 25.0f, 0.05f));
        EXPECT_TRUE(reaction.step(BalanceV3Reason::None, 25.0f, 0.05f));
        // And 1.5 s at most.
        reaction.start();
        bool ended = false;
        for (int i = 0; i < 20 && !ended; ++i)
            ended = reaction.step(BalanceV3Reason::Capture, 100.0f, 0.1f, -10.0f);
        EXPECT_TRUE(ended);
        EXPECT_NEAR(reaction.age(), 1.5f, 0.11f);
    }

    TEST(RagdollCoreBalanceController, thePlayersSettings)
    {
        const BalanceV3Settings d;
        const BalanceV3Settings p = balanceV3PlayerDefaults();
        EXPECT_FLOAT_EQ(p.mReactionMax, 1.5f);
        EXPECT_FLOAT_EQ(p.mEndHold, 0.1f);
        EXPECT_FLOAT_EQ(p.mSettleSpeed, 30.0f);
        EXPECT_FLOAT_EQ(p.mRepairGap, 3.0f);
        EXPECT_FLOAT_EQ(p.mRepairDelay, 0.5f);
        EXPECT_FLOAT_EQ(p.mSwingMin, 0.22f);
        EXPECT_FLOAT_EQ(p.mSwingMax, 0.35f);
        EXPECT_FLOAT_EQ(p.mIdleRepair, 0.5f);
        EXPECT_FLOAT_EQ(p.mMargin, d.mMargin);
        EXPECT_FLOAT_EQ(p.mMinStanceWidth, 15.0f);
        EXPECT_FLOAT_EQ(p.mStanceWidth, d.mStanceWidth);
        EXPECT_FLOAT_EQ(p.mKnockdownFalls, d.mKnockdownFalls);
        EXPECT_FLOAT_EQ(d.mIdleRepair, 0.0f);
        EXPECT_FLOAT_EQ(d.mMinReaction, 0.3f);
        // Over a base: unset fields keep the base's; fields 24-25.
        const BalanceV3Settings q = parseBalanceV3Settings("6,,,,,,,,,,,,,,,,,,,,,,,0.4,1", p);
        EXPECT_FLOAT_EQ(q.mMargin, 6.0f);
        EXPECT_FLOAT_EQ(q.mReactionMax, 1.5f);
        EXPECT_FLOAT_EQ(q.mMinReaction, 0.4f);
        EXPECT_FLOAT_EQ(q.mIdleRepair, 1.0f);
        EXPECT_FLOAT_EQ(parseBalanceV3Settings("", p).mSwingMin, 0.22f);
    }

    // KNEEL.md (27 Nov): cannot capture gave up 0.07 s after a blow, before
    // any catch step had landed. It now waits for a landed step, or a hold.
    TEST(RagdollCoreBalanceController, giveUpWaitsForALandedStepOrTheHold)
    {
        const BalanceV3Settings d;
        EXPECT_FLOAT_EQ(d.mGiveUpSteps, 1.0f);
        EXPECT_FLOAT_EQ(d.mGiveUpHold, 0.6f);
        EXPECT_FLOAT_EQ(d.mNpcAsked, 1.0f);
        EXPECT_FALSE(balanceV3GivesUp(d, 0, 0.05f)); // the bench's 0.07 s give-up: not yet
        EXPECT_FALSE(balanceV3GivesUp(d, 0, 0.59f));
        EXPECT_TRUE(balanceV3GivesUp(d, 0, 0.6f)); // a body that cannot step still goes
        // a catch step landed and it still cannot - once that has held give_up_min_hold (field 37)
        EXPECT_FALSE(balanceV3GivesUp(d, 1, 0.02f));
        EXPECT_TRUE(balanceV3GivesUp(d, 1, 0.15f));

        const BalanceV3Settings old = parseBalanceV3Settings(",,,,,,,,,,,,,,,,,,,,,,,,,0,,0");
        EXPECT_FLOAT_EQ(old.mGiveUpSteps, 0.0f);
        EXPECT_FLOAT_EQ(old.mNpcAsked, 0.0f);
        EXPECT_FLOAT_EQ(old.mGiveUpHold, 0.6f);
        EXPECT_TRUE(balanceV3GivesUp(old, 0, 0.0f)); // 0 = at once, as before

        const BalanceV3Settings two = parseBalanceV3Settings(",,,,,,,,,,,,,,,,,,,,,,,,,2.4,1");
        EXPECT_FLOAT_EQ(two.mGiveUpSteps, 2.0f);
        EXPECT_FALSE(balanceV3GivesUp(two, 1, 0.9f));
        EXPECT_FALSE(balanceV3GivesUp(two, 2, 0.0f));
        EXPECT_TRUE(balanceV3GivesUp(two, 2, 0.15f));
        EXPECT_TRUE(balanceV3GivesUp(two, 0, 1.0f));
        EXPECT_FLOAT_EQ(balanceV3PlayerDefaults().mGiveUpSteps, 1.0f);
    }

    TEST(RagdollCoreBalanceController, reactionCountsItsLandedSteps)
    {
        BalanceV3Reaction reaction;
        reaction.stepLanded(); // before the reaction: not counted once it starts
        reaction.start();
        EXPECT_EQ(reaction.stepsLanded(), 0);
        reaction.stepLanded();
        reaction.start(); // a second blow during the reaction keeps the count
        EXPECT_EQ(reaction.stepsLanded(), 1);
        reaction.reset();
        EXPECT_EQ(reaction.stepsLanded(), 0);
    }

    // npc_asked: a body running as asked has its capture point under it.
    TEST(RagdollCoreBalanceController, askedMotionLeavesTheRunOutOfTheCapturePoint)
    {
        BalanceController controller;
        BalanceV3Input in;
        in.mFeet[0].mPosition = JPH::RVec3(-12.0, 0.0, 0.0);
        in.mFeet[1].mPosition = JPH::RVec3(12.0, 0.0, 0.0);
        in.mFeet[0].mContact = in.mFeet[1].mContact = true;
        in.mCom = JPH::RVec3(0.0, 0.0, 77.0);
        in.mComVelocity = JPH::Vec3(0.0f, 150.0f, 0.0f);
        in.mDesiredVelocity = JPH::Vec3(0.0f, 150.0f, 0.0f);
        const BalanceV3Estimate whole = controller.estimate(in);
        in.mAskedMotion = true;
        const BalanceV3Estimate asked = controller.estimate(in);
        EXPECT_LT(whole.mPredictedMargin, -BalanceV3Settings{}.mMargin);
        EXPECT_GT(asked.mMargin, 0.0f);
    }

    // Movement fixes (27 Nov, MOVEMENT-TARGET.html): BAL3_TUNE fields 29-42.
    TEST(RagdollCoreBalanceController, movementFixFieldsParseAndSwitchOff)
    {
        const BalanceV3Settings d;
        EXPECT_FLOAT_EQ(d.mKneeRise, 0.8f);
        EXPECT_FLOAT_EQ(d.mLiftCost, 2.0f);
        EXPECT_FLOAT_EQ(d.mAskedLead, 1.0f);
        EXPECT_FLOAT_EQ(d.mAskedEnd, 1.0f);
        EXPECT_FLOAT_EQ(d.mMaxStance, 50.0f);
        EXPECT_FLOAT_EQ(d.mStillSpeed, 20.0f);
        EXPECT_FLOAT_EQ(d.mReaimRemaining, 1.0f);
        EXPECT_FLOAT_EQ(d.mAskedRelease, 0.3f);
        EXPECT_FLOAT_EQ(d.mGiveUpMinHold, 0.15f);
        EXPECT_FLOAT_EQ(d.mFeetHold, 2.0f);
        EXPECT_FLOAT_EQ(d.mRestMargin, 5.0f);
        EXPECT_FLOAT_EQ(d.mClipHold, 0.0f);
        EXPECT_FLOAT_EQ(d.mSettleAlternate, 1.0f);
        EXPECT_FLOAT_EQ(d.mGaitAlternate, 1.0f);
        EXPECT_FLOAT_EQ(d.mCalmStride, 0.0f);
        EXPECT_FLOAT_EQ(d.mTrailLift, 0.0f);
        EXPECT_FLOAT_EQ(d.mBackMax, 130.0f);
        EXPECT_FLOAT_EQ(d.mSideMax, 120.0f);
        EXPECT_FLOAT_EQ(d.mNpcRunMax, 260.0f);
        EXPECT_FLOAT_EQ(d.mFlatSagFrom, 6.0f);
        EXPECT_FLOAT_EQ(d.mFlatSagFull, 20.0f);
        // 28 commas reach field 29; every movement field set to 0 (as before)
        const BalanceV3Settings off
            = parseBalanceV3Settings(",,,,,,,,,,,,,,,,,,,,,,,,,,,,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
        EXPECT_FLOAT_EQ(off.mKneeRise, 0.0f);
        EXPECT_FLOAT_EQ(off.mLiftCost, 0.0f);
        EXPECT_FLOAT_EQ(off.mGiveUpMinHold, 0.0f);
        EXPECT_FLOAT_EQ(off.mFeetHold, 0.0f);
        EXPECT_FLOAT_EQ(off.mNpcRunMax, 0.0f);
        EXPECT_FLOAT_EQ(off.mNpcAsked, 1.0f); // field 28 untouched
        EXPECT_TRUE(balanceV3GivesUp(off, 1, 0.02f)); // min hold 0: a landed step is enough, as before
    }

    // lift_cost: walking forward with the weight over the front foot, lifting the front foot leaves
    // only the back one far behind the weight - it costs more than without the term.
    TEST(RagdollCoreBalanceController, liftCostPrefersTheTrailingFoot)
    {
        BalanceV3Input in;
        in.mFeet[0].mPosition = JPH::RVec3(-12.0, 20.0, 0.0); // left, in front, loaded
        in.mFeet[1].mPosition = JPH::RVec3(12.0, -25.0, 0.0); // right, behind
        in.mFeet[0].mContact = in.mFeet[1].mContact = true;
        in.mCom = JPH::RVec3(-4.0, 16.0, 77.0);
        in.mComVelocity = JPH::Vec3(0.0f, 70.0f, 0.0f);
        const auto difference = [&](const BalanceV3Settings& s) {
            BalanceController controller(s);
            const BalanceV3Choice& c = controller.update(in, 1.0f / 60.0f);
            return c.mCost[0] - c.mCost[1];
        };
        const BalanceV3Settings with;
        BalanceV3Settings without;
        without.mLiftCost = 0.0f;
        EXPECT_GT(difference(with), difference(without) + 10.0f);
    }

    // max_stance + still_speed: a still body 74 u wide gathers the far foot in instead of
    // stepping it back out (guard 0x6, 20:36:10: six left steps, the stance stayed 74 u).
    TEST(RagdollCoreBalanceController, wideStillStanceGathersIn)
    {
        BalanceV3Input in;
        in.mFeet[0].mPosition = JPH::RVec3(-37.0, 0.0, 0.0);
        in.mFeet[1].mPosition = JPH::RVec3(37.0, 0.0, 0.0);
        in.mFeet[0].mContact = in.mFeet[1].mContact = true;
        in.mCom = JPH::RVec3(8.0, 12.0, 77.0);
        in.mComVelocity = JPH::Vec3(0.0f, 2.0f, 0.0f);
        BalanceController controller;
        const BalanceV3Choice& c = controller.update(in, 1.0f / 60.0f);
        ASSERT_TRUE(c.mStep);
        EXPECT_EQ(c.mFoot, 0); // the far foot from the weight
        const JPH::RVec3 other = in.mFeet[1].mPosition;
        const double apart = std::hypot(c.mTarget.GetX() - other.GetX(), c.mTarget.GetY() - other.GetY());
        EXPECT_LE(apart, 0.8 * BalanceV3Settings{}.mMaxStance + 0.5);
        EXPECT_GE(apart, BalanceV3Settings{}.mStanceWidth - 0.5);
    }

    // 17-07-01 3:23 Matrix lean: movesAsAsked must NEVER prematurely end a balance reaction
    // while deeply outside support (margin = -31.7 u) or when CannotCapture is reported.
    TEST(RagdollCoreBalanceController, reactionDoesNotEndEarlyDuringSevereLean)
    {
        BalanceV3Settings s = balanceV3PlayerDefaults();
        BalanceV3Reaction reaction(s);
        reaction.start();
        reaction.captureIssued();
        reaction.captureLanded();
        EXPECT_FALSE(reaction.step(BalanceV3Reason::Capture, 10.0f, 0.05f, -31.7f));
        EXPECT_FALSE(reaction.step(BalanceV3Reason::CannotCapture, 10.0f, 0.05f, -10.0f));
        // Normal walking lead margin (-12 u) still ends cleanly once moving as asked.
        EXPECT_TRUE(reaction.step(BalanceV3Reason::Capture, 10.0f, 0.05f, -12.0f));
    }

    // 17-07-01 0:58 & 3:58: right after one foot finishes a capture swing, penalize
    // immediately repeating the exact same foot when the other foot can reach without clamping.
    TEST(RagdollCoreBalanceController, capturePrefersAlternatingFootAfterLanding)
    {
        BalanceController controller;
        BalanceV3Input in;
        in.mFeet[0].mPosition = JPH::RVec3(-12.0, 0.0, 0.0);
        in.mFeet[1].mPosition = JPH::RVec3(12.0, 0.0, 0.0);
        in.mFeet[0].mContact = in.mFeet[1].mContact = true;
        in.mCom = JPH::RVec3(0.0, 14.0, 77.0);
        in.mComVelocity = JPH::Vec3(0.0f, 55.0f, 0.0f);

        // Simulate foot 1 finishing a swing on the previous frame.
        in.mFeet[1].mSwinging = true;
        controller.update(in, 1.0f / 60.0f);
        in.mFeet[1].mSwinging = false;
        const BalanceV3Choice& after = controller.update(in, 1.0f / 60.0f);
        ASSERT_EQ(after.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(after.mFoot, 0);
        EXPECT_GT(after.mCost[1], after.mCost[0] + 20.0f);
    }

    // BM6 (104.5 s right-leg wobble): in Stage 3+ (mCaptureSteps > 1), a near-side
    // unblocked chainable step must beat a wrong-side blocked/crossed step that only
    // looked unclamped because it measured across the planted stance foot.
    TEST(RagdollCoreBalanceController, stage3PrefersChainableNearFootOverBlockedCrossover)
    {
        BalanceV3Settings s = defaults();
        s.mReach = 60.0f;
        BalanceController controller(s);
        // Square stance: right foot's crossover runs straight through planted left foot.
        BalanceV3Input square = body(-15.0f, 5.0f, 15.0f, 5.0f, -22.0f, 5.0f, -65.0f, 0.0f);
        square.mCaptureSteps = 4;
        const BalanceV3Choice& cSquare = controller.update(square, 1.0f / 60.0f);
        ASSERT_EQ(cSquare.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(cSquare.mFoot, 0);
        EXPECT_TRUE(cSquare.mChained);
        EXPECT_FALSE(cSquare.mPathBlocked[0]);
        EXPECT_TRUE(cSquare.mPathBlocked[1]);

        // Bladed stance: diagonal crossover still rejected in favor of near-side chain step.
        controller.reset();
        BalanceV3Input bladedIn = body(-15.0f, 5.0f, 15.0f, -15.0f, -22.0f, 5.0f, -65.0f, 0.0f);
        bladedIn.mCaptureSteps = 4;
        const BalanceV3Choice& cBladed = controller.update(bladedIn, 1.0f / 60.0f);
        ASSERT_EQ(cBladed.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(cBladed.mFoot, 0);
        EXPECT_TRUE(cBladed.mChained);
        EXPECT_FALSE(cBladed.mPathBlocked[0]);
    }

    // 2026-12-08 21-55-47 capture (hlaalu guard_outside / balyn omavel):
    // When mTrailLift > 0 (FULL_PHYSICAL=1 sets 26 u) and BOTH feet trail behind
    // the moving CoM during a leftward lean, mTrailLift must never unconditionally
    // force foot=1 (right foot crossover) over the uncrossed near-side left foot.
    TEST(RagdollCoreBalanceController, trailLiftDoesNotForceRightFootWhenBothFeetTrail)
    {
        BalanceV3Settings s = defaults();
        s.mTrailLift = 26.0f;
        BalanceController controller(s);
        // Both feet > 26 u behind a CoM moving left-forward past foot 0 (chainable).
        BalanceV3Input in = body(-12.0f, -24.0f, 14.0f, -26.0f, -20.0f, 4.0f, -40.0f, 25.0f);
        in.mCaptureSteps = 3;
        const BalanceV3Choice& c = controller.update(in, 1.0f / 60.0f);
        ASSERT_EQ(c.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(c.mFoot, 0);

        // Severe leftward lean beyond chain reach: still picks near-side foot 0 (never
        // lets the wrong-side crossed right foot hijack canCatch via lateral clamping).
        controller.reset();
        BalanceV3Input severe = body(-12.0f, -28.0f, 14.0f, -30.0f, -24.0f, 4.0f, -65.0f, 45.0f);
        severe.mCaptureSteps = 3;
        const BalanceV3Choice& cSevere = controller.update(severe, 1.0f / 60.0f);
        EXPECT_EQ(cSevere.mFoot, 0);

        // Distinctly trailing uncrossed foot still steps through along forward velocity.
        controller.reset();
        BalanceV3Input stride = body(-12.0f, 16.0f, 12.0f, -34.0f, 0.0f, 4.0f, 0.0f, 90.0f);
        stride.mCaptureSteps = 3;
        const BalanceV3Choice& cStride = controller.update(stride, 1.0f / 60.0f);
        ASSERT_EQ(cStride.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(cStride.mFoot, 1);
    }

    // 2026-12-08 21-55-47 capture: in Stage 3+ (mCaptureSteps > 1), takeoff and
    // mid-swing re-aim must agree on allowCrossover=false so a foot launched with
    // only one stance foot in contact does not snap 50-80 u sideways 20 ms later.
    TEST(RagdollCoreBalanceController, stage3TakeoffMatchesReaimWithoutWrongSideSnap)
    {
        const BalanceV3Settings s = defaults();
        BalanceController controller(s);
        // Only left foot planted; CoM falling left past left foot so only right foot can step.
        BalanceV3Input takeoff = body(-12.0f, 0.0f, 12.0f, 0.0f, -18.0f, 0.0f, -80.0f, 0.0f);
        takeoff.mFeet[1].mContact = false;
        takeoff.mCaptureSteps = 3;
        const BalanceV3Choice cTakeoff = controller.update(takeoff, 1.0f / 60.0f);
        ASSERT_EQ(cTakeoff.mFoot, 1);

        // One frame later the right foot is swinging and re-aimed.
        BalanceV3Input reaim = takeoff;
        reaim.mFeet[1].mSwinging = true;
        reaim.mFeet[1].mPhase = 0.1f;
        const BalanceV3Choice cReaim = controller.update(reaim, 1.0f / 60.0f);
        ASSERT_EQ(cReaim.mReason, BalanceV3Reason::Swinging);
        ASSERT_EQ(cReaim.mFoot, 1);
        const float jump = std::hypot(x(cReaim.mTarget) - x(cTakeoff.mTarget), y(cReaim.mTarget) - y(cTakeoff.mTarget));
        EXPECT_LT(jump, 1.0f);
        EXPECT_GE(x(cTakeoff.mTarget) - (-12.0f), s.mStanceWidth - 1e-3f);
    }

    // 2026-12-08 21-55-47 capture: footworkStep must alternate to drag the rear
    // foot up after the lead foot lands (even when CoM advances ahead), preventing
    // 3-5x consecutive lead-foot steps into 65-79 u splits.
    TEST(RagdollCoreBalanceController, footworkAlternatesRearFootInsteadOfRepeatingLead)
    {
        BalanceController controller(defaults());
        // Lead foot (0) finishes a forward swing and lands while CoM also advanced to y=14.
        BalanceV3Input swinging = bladed(body(-13.0f, 36.0f, 13.0f, -15.0f, 0.0f, 14.0f), 0.0f, 60.0f);
        swinging.mFeet[0].mSwinging = true;
        controller.update(swinging, 1.0f / 60.0f);

        BalanceV3Input landed = swinging;
        landed.mFeet[0].mSwinging = false;
        const BalanceV3Choice& next = controller.update(landed, 1.0f / 60.0f);
        ASSERT_EQ(next.mReason, BalanceV3Reason::Footwork);
        EXPECT_EQ(next.mFoot, 1);
        EXPECT_GT(y(next.mTarget), -15.0f);
    }

    // ---- The stepping council of 17 December: BAL3_SETTLE, BAL3_STEP_SHAPE, BAL3_ALT_FOOT ----

    // A body drifting forward at 25 u/s, 4 u outside its feet: a 22 u step.
    BalanceV3Input smallDrift()
    {
        return body(-12, 0, 12, 0, 0, 3.24f, 0.0f, 25.0f);
    }

    BalanceV3Settings settleOn()
    {
        BalanceV3Settings s = defaults();
        s.mFidgetSpeed = 35.0f;
        s.mFidgetTravel = 30.0f;
        s.mFidgetMargin = -14.0f;
        return s;
    }

    TEST(RagdollCoreBalanceController, theSmallStepFilterWidensWithTheSettleBeat)
    {
        // Before: only a body under 18 u/s with a step under 10 u and a margin above -10 u is left alone.
        BalanceController before(defaults());
        const BalanceV3Choice& stepped = before.update(smallDrift(), 1.0f / 60.0f);
        const BalanceV3Estimate& e = before.lastEstimate();
        EXPECT_NEAR(e.mMargin, -4.0f, 0.2f);
        ASSERT_EQ(stepped.mReason, BalanceV3Reason::Capture);
        const float travel = std::hypot(x(stepped.mTarget) - (stepped.mFoot == 0 ? -12.0f : 12.0f), y(stepped.mTarget));
        EXPECT_GT(travel, 10.0f);
        EXPECT_LT(travel, 30.0f);

        // BAL3_SETTLE on: under 35 u/s, a step under 30 u, a margin above -14 u - no step.
        BalanceController widened(settleOn());
        const BalanceV3Choice& held = widened.update(smallDrift(), 1.0f / 60.0f);
        EXPECT_EQ(held.mReason, BalanceV3Reason::None);
        EXPECT_FALSE(held.mStep);

        // Each threshold still lets a real need through: faster, ...
        BalanceController fast(settleOn());
        EXPECT_EQ(fast.update(body(-12, 0, 12, 0, 0, 0.0f, 0.0f, 36.0f), 1.0f / 60.0f).mReason,
            BalanceV3Reason::Capture);
        // ... further outside (-15 u), ...
        BalanceController outside(settleOn());
        const BalanceV3Choice& outsideStep = outside.update(body(-12, 0, 12, 0, 0, 14.24f, 0.0f, 25.0f), 1.0f / 60.0f);
        EXPECT_LT(outside.lastEstimate().mMargin, -14.0f);
        EXPECT_EQ(outsideStep.mReason, BalanceV3Reason::Capture);
        // ... or a step of 30 u or more (a narrower filter on the same body).
        BalanceV3Settings shortTravel = settleOn();
        shortTravel.mFidgetTravel = travel - 1.0f;
        BalanceController longer(shortTravel);
        EXPECT_EQ(longer.update(smallDrift(), 1.0f / 60.0f).mReason, BalanceV3Reason::Capture);
    }

    TEST(RagdollCoreBalanceController, theSettleBeatHoldsAStepUnlessTheBodyIsReallyGoing)
    {
        const BalanceV3Settle settle = parseBalanceV3Settle("0.20,-16,100");
        ASSERT_TRUE(settle.on());
        EXPECT_NEAR(settle.mSeconds, 0.2f, 1e-6f);
        EXPECT_NEAR(settle.mMargin, -16.0f, 1e-6f);
        EXPECT_NEAR(settle.mSpeed, 100.0f, 1e-6f);
        // Within the beat, near balance and slow: the step waits.
        EXPECT_TRUE(balanceV3SettleHolds(settle, 0.05f, -8.0f, 40.0f, false, false));
        EXPECT_TRUE(balanceV3SettleHolds(settle, 0.19f, -15.9f, 99.0f, false, false));
        // The beat is over.
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.20f, -8.0f, 40.0f, false, false));
        EXPECT_FALSE(balanceV3SettleHolds(settle, 1.0f, -8.0f, 40.0f, false, false));
        // Really going: far outside, fast, cannot capture, a new blow.
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, -16.5f, 40.0f, false, false));
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, -8.0f, 101.0f, false, false));
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, -8.0f, 40.0f, true, false));
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, -8.0f, 40.0f, false, true));
        // An unreadable number never holds a step back.
        const float nan = std::numeric_limits<float>::quiet_NaN();
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, nan, 40.0f, false, false));
        EXPECT_FALSE(balanceV3SettleHolds(settle, 0.05f, -8.0f, nan, false, false));

        // 0, empty and unset: off, nothing is held (the caller's 0.03 s floor alone).
        for (const char* text : { "0", "", static_cast<const char*>(nullptr), "0,-16,100" })
        {
            const BalanceV3Settle off = parseBalanceV3Settle(text);
            EXPECT_FALSE(off.on());
            EXPECT_FALSE(balanceV3SettleHolds(off, 0.05f, -8.0f, 40.0f, false, false));
        }
        // A lone seconds field keeps the other two.
        const BalanceV3Settle lone = parseBalanceV3Settle("0.3");
        EXPECT_NEAR(lone.mSeconds, 0.3f, 1e-6f);
        EXPECT_NEAR(lone.mMargin, -16.0f, 1e-6f);
        EXPECT_NEAR(lone.mSpeed, 100.0f, 1e-6f);
    }

    TEST(RagdollCoreBalanceController, theEpisodeAloneDoesNotDisturbAnNpcThatAsksToMove)
    {
        const BalanceV3EpisodeGate gate = parseBalanceV3EpisodeGate("100,0.4,1");
        ASSERT_TRUE(gate.on());
        EXPECT_NEAR(gate.mAsked, 100.0f, 1e-6f);
        EXPECT_NEAR(gate.mQuiet, 0.4f, 1e-6f);
        EXPECT_NEAR(gate.mPush, 1.0f, 1e-6f);
        // No episode: never disturbed by it.
        EXPECT_FALSE(balanceV3EpisodeDisturbs(gate, false, 260.0f, 1.0f));
        // In the episode, asking to move, the blow long enough ago: not disturbed.
        EXPECT_FALSE(balanceV3EpisodeDisturbs(gate, true, 260.0f, 0.41f));
        EXPECT_FALSE(balanceV3EpisodeDisturbs(gate, true, 100.0f, 2.9f));
        // The blow is fresh, or he stands or creeps: the episode counts, as before.
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, 260.0f, 0.4f));
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, 260.0f, 0.0f));
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, 99.0f, 2.0f));
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, 0.0f, 2.0f));
        // An unreadable number keeps the episode's word.
        const float nan = std::numeric_limits<float>::quiet_NaN();
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, nan, 2.0f));
        EXPECT_TRUE(balanceV3EpisodeDisturbs(gate, true, 260.0f, nan));

        // The leg push stays on only for an NPC's own reaction while it asks to move.
        EXPECT_TRUE(balanceV3EpisodePushOn(gate, false, false, 260.0f));
        EXPECT_FALSE(balanceV3EpisodePushOn(gate, true, false, 260.0f)); // the player
        EXPECT_FALSE(balanceV3EpisodePushOn(gate, false, true, 260.0f)); // a blow began it
        EXPECT_FALSE(balanceV3EpisodePushOn(gate, false, false, 99.0f)); // he does not ask to move
        EXPECT_FALSE(balanceV3EpisodePushOn(gate, false, false, nan));
        EXPECT_FALSE(balanceV3EpisodePushOn(parseBalanceV3EpisodeGate("100,0.4,0"), false, false, 260.0f));

        // 0, empty and unset: off, the episode counts and the push is held (as before).
        for (const char* text : { "0", "", static_cast<const char*>(nullptr), "0,0.4,1" })
        {
            const BalanceV3EpisodeGate off = parseBalanceV3EpisodeGate(text);
            EXPECT_FALSE(off.on());
            EXPECT_TRUE(balanceV3EpisodeDisturbs(off, true, 260.0f, 2.0f));
            EXPECT_FALSE(balanceV3EpisodePushOn(off, false, false, 260.0f));
        }
        // A lone asked field keeps the other two.
        const BalanceV3EpisodeGate lone = parseBalanceV3EpisodeGate("120");
        EXPECT_NEAR(lone.mAsked, 120.0f, 1e-6f);
        EXPECT_NEAR(lone.mQuiet, 0.4f, 1e-6f);
        EXPECT_NEAR(lone.mPush, 0.0f, 1e-6f);
    }

    TEST(RagdollCoreBalanceController, aLandingIsLimitedToAStride)
    {
        const JPH::RVec3 other(0.0, 0.0, sAnkle);
        // Within both limits: untouched.
        bool limited = true;
        JPH::RVec3 at = balanceV3LimitLanding(JPH::RVec3(20.0, 30.0, 3.0), other, JPH::RVec3(5.0, 10.0, 80.0), nullptr,
            JPH::Vec3::sZero(), &limited);
        EXPECT_FALSE(limited);
        EXPECT_NEAR(x(at), 20.0f, 1e-4f);
        EXPECT_NEAR(y(at), 30.0f, 1e-4f);
        EXPECT_NEAR(static_cast<float>(at.GetZ()), 3.0f, 1e-6f);

        // 75 u from the other foot: back to 52 u, the same way (the centre of mass close by).
        at = balanceV3LimitLanding(JPH::RVec3(45.0, 60.0, 3.0), other, JPH::RVec3(20.0, 25.0, 80.0), nullptr,
            JPH::Vec3::sZero(), &limited);
        EXPECT_TRUE(limited);
        EXPECT_NEAR(std::hypot(x(at), y(at)), sBalanceV3StepApart, 1e-3f);
        EXPECT_NEAR(x(at) / y(at), 45.0f / 60.0f, 1e-4f);
        EXPECT_NEAR(static_cast<float>(at.GetZ()), 3.0f, 1e-6f);

        // Then 44 u from the centre of mass (here behind the other foot): 52 u out becomes 44 u from it.
        const JPH::RVec3 com(0.0, -10.0, 80.0);
        at = balanceV3LimitLanding(JPH::RVec3(0.0, 70.0, 3.0), other, com, nullptr, JPH::Vec3::sZero(), &limited);
        EXPECT_TRUE(limited);
        EXPECT_NEAR(x(at), 0.0f, 1e-4f);
        EXPECT_NEAR(y(at), -10.0f + sBalanceV3StepFromCom, 1e-3f);

        // A shape that is off, or no push to shape along: the same round limits.
        const BalanceV3StepShape off = parseBalanceV3StepShape("0");
        EXPECT_FALSE(off.on());
        at = balanceV3LimitLanding(JPH::RVec3(0.0, 70.0, 3.0), other, JPH::RVec3(0.0, 30.0, 80.0), &off,
            JPH::Vec3(0.0f, 1.0f, 0.0f));
        EXPECT_NEAR(y(at), 52.0f, 1e-3f);
        const BalanceV3StepShape shape = parseBalanceV3StepShape("64,38,48,0.34,0.55");
        at = balanceV3LimitLanding(JPH::RVec3(0.0, 70.0, 3.0), other, JPH::RVec3(0.0, 30.0, 80.0), &shape,
            JPH::Vec3::sZero());
        EXPECT_NEAR(y(at), 52.0f, 1e-3f);
    }

    TEST(RagdollCoreBalanceController, theFirstCatchStepIsLongAlongThePushAndNarrowAcross)
    {
        const BalanceV3StepShape shape = parseBalanceV3StepShape("64,38,48,0.34,0.55");
        ASSERT_TRUE(shape.on());
        EXPECT_NEAR(shape.mAlong, 64.0f, 1e-6f);
        EXPECT_NEAR(shape.mAcross, 38.0f, 1e-6f);
        EXPECT_NEAR(shape.mFromCom, 48.0f, 1e-6f);
        EXPECT_NEAR(shape.mSwing, 0.34f, 1e-6f);
        EXPECT_NEAR(shape.mFreeze, 0.55f, 1e-6f);
        const JPH::RVec3 other(0.0, 0.0, sAnkle);
        const JPH::Vec3 push(0.0f, 2.0f, 0.0f); // any length: only its direction counts
        bool limited = false;

        // Along the push: 75 u asked, 64 u given (the round limit gave 52), the centre of mass riding ahead.
        JPH::RVec3 at = balanceV3LimitLanding(JPH::RVec3(0.0, 75.0, 3.0), other, JPH::RVec3(0.0, 30.0, 80.0), &shape,
            push, &limited);
        EXPECT_TRUE(limited);
        EXPECT_NEAR(x(at), 0.0f, 1e-4f);
        EXPECT_NEAR(y(at), 64.0f, 1e-3f);
        EXPECT_NEAR(static_cast<float>(at.GetZ()), 3.0f, 1e-6f);

        // Across it: 50 u asked, under 38 u given (the round limit allowed 52). An ellipse: the
        // landing is drawn in along its own line from the other foot, onto 64 along by 38 across.
        at = balanceV3LimitLanding(JPH::RVec3(-50.0, 20.0, 3.0), other, JPH::RVec3(-20.0, 15.0, 80.0), &shape, push,
            &limited);
        EXPECT_TRUE(limited);
        EXPECT_NEAR(x(at), -36.9716f, 1e-3f);
        EXPECT_NEAR(y(at), 14.7886f, 1e-3f);
        EXPECT_NEAR(x(at) * x(at) / (38.0f * 38.0f) + y(at) * y(at) / (64.0f * 64.0f), 1.0f, 1e-4f);
        at = balanceV3LimitLanding(JPH::RVec3(50.0, 20.0, 3.0), other, JPH::RVec3(20.0, 15.0, 80.0), &shape, push,
            &limited);
        EXPECT_NEAR(x(at), 36.9716f, 1e-3f);
        // The corner of the old box (64 along and 38 across, 74 u away) is outside it.
        at = balanceV3LimitLanding(JPH::RVec3(38.0, 64.0, 3.0), other, JPH::RVec3(25.0, 40.0, 80.0), &shape, push,
            &limited);
        EXPECT_TRUE(limited);
        EXPECT_LT(std::hypot(x(at), y(at)), 53.0f);

        // Inside the shape and near the weight: untouched, also past the round 52 u.
        at = balanceV3LimitLanding(JPH::RVec3(10.0, 60.0, 3.0), other, JPH::RVec3(5.0, 30.0, 80.0), &shape, push,
            &limited);
        EXPECT_FALSE(limited);
        EXPECT_NEAR(x(at), 10.0f, 1e-4f);
        EXPECT_NEAR(y(at), 60.0f, 1e-4f);

        // At most 48 u from the centre of mass (the round limit's 44).
        at = balanceV3LimitLanding(JPH::RVec3(0.0, 60.0, 3.0), other, JPH::RVec3(0.0, 0.0, 80.0), &shape, push,
            &limited);
        EXPECT_TRUE(limited);
        EXPECT_NEAR(y(at), 48.0f, 1e-3f);

        // The push turned: the long way turns with it.
        at = balanceV3LimitLanding(JPH::RVec3(-75.0, 0.0, 3.0), other, JPH::RVec3(-30.0, 0.0, 80.0), &shape,
            JPH::Vec3(-1.0f, 0.0f, 0.0f), &limited);
        EXPECT_NEAR(x(at), -64.0f, 1e-3f);
        EXPECT_NEAR(y(at), 0.0f, 1e-3f);
    }

    // Stage 3, the weight going left and forward off a stance with the left foot ahead: the left
    // (near) foot's capture step lands uncrossed, the right (far) foot's would cross.
    BalanceV3Input leftwardStagger()
    {
        BalanceV3Input in = body(-12.0f, 20.0f, 12.0f, -20.0f, -14.0f, 14.0f, -40.0f, 20.0f);
        in.mCaptureSteps = 3;
        return in;
    }

    BalanceV3Settings altFootOn(const char* text = "0.7,0.75")
    {
        BalanceV3Settings s = defaults();
        parseBalanceV3AltFoot(text, s);
        return s;
    }

    // The left foot's swing ends, then the controller chooses again.
    const BalanceV3Choice& afterTheLeftFootLanded(BalanceController& controller, const BalanceV3Input& in,
        float later = 0.0f)
    {
        BalanceV3Input swinging = in;
        swinging.mFeet[0].mSwinging = true;
        controller.update(swinging, 1.0f / 60.0f);
        controller.update(in, 1.0f / 60.0f);
        return controller.update(in, later);
    }

    TEST(RagdollCoreBalanceController, theOtherFootTakesItsTurnAfterTheNearFootStepped)
    {
        const BalanceV3Input in = leftwardStagger();
        EXPECT_NEAR(altFootOn().mAltFootTime, 0.7f, 1e-6f);
        EXPECT_NEAR(altFootOn().mAltFootLoad, 0.75f, 1e-6f);
        // The time rule by itself: this body's left foot carries 0.91 of the weight.
        const BalanceV3Settings s = altFootOn("0.7,0.95");

        // Switch off (as before): the crossed right foot is barred, the left foot steps again.
        BalanceController before(defaults());
        const BalanceV3Choice again = afterTheLeftFootLanded(before, in);
        ASSERT_EQ(again.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(again.mFoot, 0);
        EXPECT_FALSE(again.mStepCrossed[0]);
        EXPECT_TRUE(again.mStepCrossed[1]);
        EXPECT_TRUE(again.mWrongSide[1]);
        EXPECT_EQ(again.mAltFoot, -1);
        EXPECT_NEAR(before.lastEstimate().mLoad[0], 0.91f, 0.01f);

        // On: the left foot landed a moment ago, so the right foot steps, on its own side of the left.
        BalanceController controller(s);
        const BalanceV3Choice turn = afterTheLeftFootLanded(controller, in);
        ASSERT_EQ(turn.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(turn.mFoot, 1);
        EXPECT_EQ(turn.mAltFoot, 1);
        EXPECT_TRUE(turn.mStepCrossed[1]); // as first worked out
        EXPECT_FALSE(turn.mWrongSide[1]);
        EXPECT_FALSE(turn.mPathBlocked[1]);
        // Facing +Y the right side is +x: at least the stance width right of the left foot.
        EXPECT_GE(x(turn.mTarget), -12.0f + s.mStanceWidth - 1e-3f);
        EXPECT_GT(std::hypot(x(turn.mTarget) - 12.0f, y(turn.mTarget) + 20.0f), s.mAltFootMinStep);

        // Long after the left foot's step (and its load under the share): the bar is back.
        BalanceController later(s);
        const BalanceV3Choice old = afterTheLeftFootLanded(later, in, 0.8f);
        ASSERT_EQ(old.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(old.mFoot, 0);
        EXPECT_TRUE(old.mWrongSide[1]);
        EXPECT_EQ(old.mAltFoot, -1);

        // The load rule (0.75): with no step before, a near foot that carries 0.91 of the weight
        // lets the far foot step, on its own side; under the share (0.95) the bar stands.
        BalanceController loaded(altFootOn());
        const BalanceV3Choice& byLoad = loaded.update(in, 1.0f / 60.0f);
        ASSERT_EQ(byLoad.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(byLoad.mAltFoot, 1);
        EXPECT_FALSE(byLoad.mWrongSide[1]);
        EXPECT_EQ(byLoad.mFoot, 1);
        EXPECT_GE(x(byLoad.mTarget), -12.0f + s.mStanceWidth - 1e-3f);
        BalanceController unloaded(s);
        const BalanceV3Choice& barred = unloaded.update(in, 1.0f / 60.0f);
        ASSERT_EQ(barred.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(barred.mFoot, 0);
        EXPECT_TRUE(barred.mWrongSide[1]);
        EXPECT_EQ(barred.mAltFoot, -1);
    }

    TEST(RagdollCoreBalanceController, theNearFootRepeatsWhenTheOtherCannotStep)
    {
        const BalanceV3Settings s = altFootOn();

        // The other foot in the air: no rule (only a foot whose other foot holds the ground steps),
        // the choice is the one from before the switch.
        BalanceV3Input airborne = leftwardStagger();
        airborne.mFeet[1].mContact = false;
        BalanceController before(defaults());
        BalanceController controller(s);
        const BalanceV3Choice was = afterTheLeftFootLanded(before, airborne);
        const BalanceV3Choice now = afterTheLeftFootLanded(controller, airborne);
        EXPECT_EQ(now.mAltFoot, -1);
        EXPECT_EQ(now.mReason, was.mReason);
        EXPECT_EQ(now.mFoot, was.mFoot);
        EXPECT_NEAR(x(now.mTarget), x(was.mTarget), 1e-4f);
        EXPECT_NEAR(y(now.mTarget), y(was.mTarget), 1e-4f);

        // The other foot already stands where its own-side landing would be (a square stance pushed
        // straight left): it has nowhere to go, the left foot steps again.
        BalanceV3Input square = body(-12.0f, 0.0f, 12.0f, 0.0f, -14.0f, 0.0f, -40.0f, 0.0f);
        square.mCaptureSteps = 3;
        BalanceController squared(s);
        const BalanceV3Choice repeat = afterTheLeftFootLanded(squared, square);
        ASSERT_EQ(repeat.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(repeat.mFoot, 0);
        EXPECT_EQ(repeat.mAltFoot, -1);
        EXPECT_TRUE(repeat.mWrongSide[1]);

        // The other foot's own-side path runs through the planted left foot: blocked, the left repeats.
        BalanceV3Input behind = body(-12.0f, 0.0f, -28.0f, -30.0f, -16.0f, 2.0f, -40.0f, 20.0f);
        behind.mCaptureSteps = 3;
        BalanceController blocked(s);
        const BalanceV3Choice held = afterTheLeftFootLanded(blocked, behind);
        ASSERT_EQ(held.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(held.mFoot, 0);
        EXPECT_TRUE(held.mStepCrossed[1]);
        EXPECT_FALSE(held.mStepCrossed[0]);
        EXPECT_EQ(held.mAltFoot, -1);
        // The same stance with the right foot clear of that path: its own-side landing (12, 14)
        // lies further from where the body falls (-44, 12) than the foot stands now (-18, -30),
        // a step away from the fall. The left foot repeats, which catches (review of 18 Dec).
        BalanceV3Input clear = body(-12.0f, 0.0f, -18.0f, -30.0f, -16.0f, 2.0f, -40.0f, 20.0f);
        clear.mCaptureSteps = 3;
        BalanceController cleared(s);
        const BalanceV3Choice away = afterTheLeftFootLanded(cleared, clear);
        ASSERT_EQ(away.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(away.mFoot, 0);
        EXPECT_EQ(away.mAltFoot, -1);
        // (Without that rule it took the turn: the rule is what holds it.)
        BalanceV3Settings anyLanding = s;
        anyLanding.mAltFootGain = -1000.0f;
        BalanceController loose(anyLanding);
        const BalanceV3Choice turn = afterTheLeftFootLanded(loose, clear);
        EXPECT_EQ(turn.mFoot, 1);
        EXPECT_EQ(turn.mAltFoot, 1);
    }

    // The duel film of 18 December, 0:38: the loaded foot hopped while the other stood.
    TEST(RagdollCoreBalanceController, theOtherFootGathersInWhenItsWideLandingIsNoNearerTheFall)
    {
        BalanceV3Settings parsed = defaults();
        parseBalanceV3AltFoot("0.7,0,16", parsed);
        EXPECT_NEAR(parsed.mGatherWidth, 16.0f, 1e-6f);
        EXPECT_NEAR(altFootOn().mGatherWidth, 0.0f, 1e-6f); // two fields: off

        // The right foot well behind a left foot that just stepped, the body falling left and
        // forward: its landing at the aimed width lies no nearer the fall, so the left repeats ...
        BalanceV3Input in = body(-12.0f, 0.0f, -8.0f, -36.0f, -16.0f, 2.0f, -40.0f, 20.0f);
        in.mCaptureSteps = 3;
        BalanceController wide(altFootOn());
        const BalanceV3Choice hop = afterTheLeftFootLanded(wide, in);
        ASSERT_EQ(hop.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(hop.mFoot, 0);
        EXPECT_EQ(hop.mAltFoot, -1);
        EXPECT_EQ(hop.mAltRefused, 5);
        EXPECT_LT(hop.mAltGain, 6.0f);
        EXPECT_FALSE(hop.mGathered);

        // ... and with the gathering step it comes in beside the left foot, on its own side.
        const BalanceV3Settings s = altFootOn("0.7,0.75,16");
        BalanceController controller(s);
        const BalanceV3Choice gather = afterTheLeftFootLanded(controller, in);
        ASSERT_EQ(gather.mReason, BalanceV3Reason::Capture);
        EXPECT_EQ(gather.mFoot, 1);
        EXPECT_EQ(gather.mAltFoot, 1);
        EXPECT_EQ(gather.mAltRefused, 0);
        EXPECT_GE(gather.mAltGain, 6.0f);
        EXPECT_TRUE(gather.mGathered);
        // Facing +Y the right side is +x: the gather width right of the left foot, not the stance width.
        EXPECT_NEAR(x(gather.mTarget), -12.0f + 16.0f, 0.5f);

        // It keeps that aim while it swings (the usual re-aim would push it out to the stance width).
        BalanceV3Input swinging = in;
        swinging.mFeet[1].mSwinging = true;
        swinging.mFeet[1].mPhase = 0.3f;
        const BalanceV3Choice& reaim = controller.update(swinging, 1.0f / 60.0f);
        ASSERT_EQ(reaim.mReason, BalanceV3Reason::Swinging);
        EXPECT_EQ(reaim.mFoot, 1);
        EXPECT_TRUE(reaim.mGathered);
        EXPECT_NEAR(x(reaim.mTarget), -12.0f + 16.0f, 0.5f);
        // Landed: the next swing of that foot is an ordinary one.
        controller.update(in, 1.0f / 60.0f);
        const BalanceV3Choice& next = controller.update(swinging, 1.0f / 60.0f);
        EXPECT_FALSE(next.mGathered);

        // A gathering step is a real step: in the square stance pushed straight left the right foot
        // would only shuffle 8 u in, so the left repeats.
        BalanceV3Input square = body(-12.0f, 0.0f, 12.0f, 0.0f, -14.0f, 0.0f, -40.0f, 0.0f);
        square.mCaptureSteps = 3;
        BalanceController squared(s);
        const BalanceV3Choice repeat = afterTheLeftFootLanded(squared, square);
        EXPECT_EQ(repeat.mFoot, 0);
        EXPECT_FALSE(repeat.mGathered);
    }

    TEST(RagdollCoreBalanceController, theStepSwitchesPlayOnAndZeroIsAsBefore)
    {
        ASSERT_EQ(std::getenv("OPENMW_RAGDOLL_BAL3_SETTLE"), nullptr) << "unset it to run this test";
        ASSERT_EQ(std::getenv("OPENMW_RAGDOLL_BAL3_ALT_FOOT"), nullptr) << "unset it to run this test";
        ASSERT_EQ(std::getenv("OPENMW_RAGDOLL_BAL3_STEP_SHAPE"), nullptr) << "unset it to run this test";
        const BalanceV3Settings before = defaults();
        // The game plays with them on (the registered defaults), the NPCs and the player.
        for (const BalanceV3Settings* played : { &balanceV3Settings(), &balanceV3PlayerSettings() })
        {
            EXPECT_NEAR(played->mFidgetSpeed, 35.0f, 1e-6f);
            EXPECT_NEAR(played->mFidgetTravel, 30.0f, 1e-6f);
            EXPECT_NEAR(played->mFidgetMargin, -14.0f, 1e-6f);
            EXPECT_NEAR(played->mAltFootTime, 0.7f, 1e-6f);
            EXPECT_NEAR(played->mAltFootLoad, 0.0f, 1e-6f); // the weight rule is off by default (18 Dec)
        }
        EXPECT_NEAR(balanceV3Settle().mSeconds, 0.2f, 1e-6f);
        EXPECT_NEAR(balanceV3Settle().mMargin, -16.0f, 1e-6f);
        EXPECT_NEAR(balanceV3Settle().mSpeed, 100.0f, 1e-6f);
        EXPECT_NEAR(balanceV3StepShape().mAlong, 64.0f, 1e-6f);
        EXPECT_NEAR(balanceV3StepShape().mAcross, 38.0f, 1e-6f);
        EXPECT_NEAR(balanceV3StepShape().mFromCom, 48.0f, 1e-6f);
        EXPECT_NEAR(balanceV3StepShape().mSwing, 0.34f, 1e-6f);
        EXPECT_NEAR(balanceV3StepShape().mFreeze, 0.55f, 1e-6f);

        // 0: as before.
        for (const char* name :
            { "OPENMW_RAGDOLL_BAL3_SETTLE", "OPENMW_RAGDOLL_BAL3_ALT_FOOT", "OPENMW_RAGDOLL_BAL3_STEP_SHAPE" })
            setTuningOverride(name, std::string("0"));
        refreshTuning();
        for (const BalanceV3Settings* played : { &balanceV3Settings(), &balanceV3PlayerSettings() })
        {
            EXPECT_EQ(played->mFidgetSpeed, before.mFidgetSpeed);
            EXPECT_EQ(played->mFidgetTravel, before.mFidgetTravel);
            EXPECT_EQ(played->mFidgetMargin, before.mFidgetMargin);
            EXPECT_EQ(played->mAltFootTime, 0.0f);
        }
        EXPECT_FALSE(balanceV3Settle().on());
        EXPECT_FALSE(balanceV3StepShape().on());
        EXPECT_EQ(before.mFidgetSpeed, 18.0f);
        EXPECT_EQ(before.mFidgetTravel, 10.0f);
        EXPECT_EQ(before.mFidgetMargin, -10.0f);
        EXPECT_EQ(before.mAltFootTime, 0.0f);

        for (const char* name :
            { "OPENMW_RAGDOLL_BAL3_SETTLE", "OPENMW_RAGDOLL_BAL3_ALT_FOOT", "OPENMW_RAGDOLL_BAL3_STEP_SHAPE" })
            setTuningOverride(name, std::nullopt);
        refreshTuning();
        EXPECT_TRUE(balanceV3Settle().on());
        EXPECT_TRUE(balanceV3StepShape().on());
        EXPECT_NEAR(balanceV3Settings().mAltFootTime, 0.7f, 1e-6f);
    }
}
