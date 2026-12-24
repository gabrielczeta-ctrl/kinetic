#include <ragdollcore/activebody.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>

namespace
{
    using namespace RagdollCore;

    // Pelvis, chest, two feet: enough to exercise roles and routing.
    ActiveBodyInput standingBody()
    {
        ActiveBodyInput input;
        input.mParts.resize(4);
        input.mParts[0] = { 10.0f, JPH::Vec3::sZero(), JPH::Vec3::sZero(), true, true, false, false };
        input.mParts[1] = { 40.0f, JPH::Vec3::sZero(), JPH::Vec3::sZero(), true, true, false, false };
        input.mParts[2] = { 12.5f, JPH::Vec3::sZero(), JPH::Vec3::sZero(), false, false, true, true };
        input.mParts[3] = { 12.5f, JPH::Vec3::sZero(), JPH::Vec3::sZero(), false, false, true, true };
        return input;
    }

    TEST(RagdollCoreActiveBody, pelvisHoldIsOffByDefault)
    {
        EXPECT_EQ(parsePelvisHold(nullptr), 0.0f);
        EXPECT_EQ(parsePelvisHold("x"), 0.0f);
        EXPECT_EQ(parsePelvisHold("-2"), 0.0f);
        EXPECT_EQ(pelvisHoldScale(0.0f, 0.3f), 1.0f);
    }

    TEST(RagdollCoreActiveBody, pelvisHoldGivesBackTheDeficit)
    {
        const float k = parsePelvisHold("2");
        EXPECT_EQ(k, 2.0f);
        EXPECT_EQ(pelvisHoldScale(k, 1.0f), 1.0f); // strength back: no raise
        EXPECT_NEAR(pelvisHoldScale(k, 0.5f), 2.0f, 1e-6f);
        EXPECT_EQ(pelvisHoldScale(k, 0.0f), 3.0f); // times a zero cap: still nothing at a fall
        EXPECT_EQ(pelvisHoldScale(k, 1.5f), 1.0f);
    }

    TEST(RagdollCoreActiveBody, holdsUpperWeightExternallyWithoutRouting)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 0.0f;
        const ActiveBodyOutput out = computeActiveBodyWrench(settings, standingBody());
        ASSERT_TRUE(out.mValid);
        // Upper parts (50 mass) get their weight; feet get nothing.
        EXPECT_NEAR(out.mNetForce.GetZ(), 50.0f * 686.0f, 1.0f);
        EXPECT_TRUE(out.mForces[2].IsNearZero());
    }

    TEST(RagdollCoreActiveBody, fullRoutingSendsTheWeightThroughGroundedFeet)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 1.0f;
        settings.mGroundRoutingHorizontal = 1.0f;
        const ActiveBodyOutput out = computeActiveBodyWrench(settings, standingBody());
        ASSERT_TRUE(out.mValid);
        // No external force remains: the feet are pressed down by the weight
        // the upper body is lifted by, so the ground carries it.
        EXPECT_NEAR(out.mNetForce.Length(), 0.0f, 1e-2f);
        EXPECT_NEAR(out.mForces[2].GetZ(), -25.0f * 686.0f, 1.0f);
        EXPECT_NEAR(out.mForces[3].GetZ(), -25.0f * 686.0f, 1.0f);
    }

    TEST(RagdollCoreActiveBody, fullRoutingHoldsNothingInTheAir)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 1.0f;
        settings.mGroundRoutingHorizontal = 1.0f;
        ActiveBodyInput input = standingBody();
        input.mParts[2].mGrounded = input.mParts[3].mGrounded = false;
        const ActiveBodyOutput out = computeActiveBodyWrench(settings, input);
        ASSERT_TRUE(out.mValid);
        EXPECT_NEAR(out.mNetForce.Length(), 0.0f, 1e-2f);
        EXPECT_TRUE(out.mForces[0].IsNearZero());
    }

    TEST(RagdollCoreActiveBody, airCatchRestoresSupportAfterLongFlight)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 1.0f;
        ActiveBodyInput input = standingBody();
        input.mParts[2].mGrounded = input.mParts[3].mGrounded = false;
        input.mAirborneTime = 0.05f; // a stride's flight: no support
        EXPECT_NEAR(computeActiveBodyWrench(settings, input).mNetForce.GetZ(), 0.0f, 1.0f);
        input.mAirborneTime = 0.5f; // flung off its feet: caught
        EXPECT_NEAR(computeActiveBodyWrench(settings, input).mNetForce.GetZ(), 50.0f * 686.0f, 1.0f);
    }

    TEST(RagdollCoreActiveBody, theFieldPullsEveryPartButAGroundedFootByMass)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 0.0f;
        settings.mGroundRoutingHorizontal = 0.0f;
        ActiveBodyInput input = standingBody();
        input.mParts[3].mGrounded = false; // the swing foot
        input.mTargetPosition = JPH::Vec3(2.0f, 0.0f, 0.0f);
        const ActiveBodyOutput hips = computeActiveBodyWrench(settings, input);
        input.mFieldShare = 1.0f;
        const ActiveBodyOutput field = computeActiveBodyWrench(settings, input);
        ASSERT_TRUE(hips.mValid && field.mValid);
        // Off: the upper parts carry it all, the swing foot is towed.
        EXPECT_NEAR(hips.mForces[3].GetX(), 0.0f, 1e-3f);
        // On: the same net pull, each free part by its mass; the planted foot
        // gets none.
        EXPECT_NEAR(field.mNetForce.GetX(), hips.mNetForce.GetX(), 1e-2f * std::abs(hips.mNetForce.GetX()));
        const float perMass = field.mForces[0].GetX() / 10.0f;
        EXPECT_GT(perMass, 0.0f);
        EXPECT_NEAR(field.mForces[1].GetX() / 40.0f, perMass, 1e-3f * perMass);
        EXPECT_NEAR(field.mForces[3].GetX() / 12.5f, perMass, 1e-3f * perMass);
        EXPECT_NEAR(field.mForces[2].GetX(), 0.0f, 1e-3f);
        // The weight is still the upper parts'.
        EXPECT_NEAR(field.mNetForce.GetZ(), hips.mNetForce.GetZ(), 1.0f);
    }

    TEST(RagdollCoreActiveBody, horizontalPullIsCappedInG)
    {
        ActiveBodySettings settings;
        settings.mHorizontalCap = 1.0f;
        settings.mWeightSupport = 0.0f;
        ActiveBodyInput input = standingBody();
        input.mTargetPosition = JPH::Vec3(1000.0f, 0.0f, 0.0f);
        const ActiveBodyOutput out = computeActiveBodyWrench(settings, input);
        ASSERT_TRUE(out.mValid);
        EXPECT_TRUE(out.mSaturated);
        // Whole-body acceleration is at most 1 g (75 mass).
        EXPECT_NEAR(out.mNetForce.GetX(), 75.0f * 686.0f, 1.0f);
    }

    TEST(RagdollCoreActiveBody, stiffSpringDoesNotRingAtTheStep)
    {
        // A single body integrated at 60 Hz with a 30 Hz spring: explicit PD
        // would flip sign every step; stable PD settles.
        ActiveBodySettings settings;
        settings.mHorizontalFrequency = 30.0f;
        settings.mHorizontalCap = 1000.0f;
        settings.mWeightSupport = 0.0f;
        ActiveBodyInput input;
        input.mParts = { { 10.0f, JPH::Vec3::sZero(), JPH::Vec3::sZero(), true, true, false, false } };
        float x = -10.0f;
        float v = 0.0f;
        int flips = 0;
        float previous = 0.0f;
        for (int step = 0; step < 120; ++step)
        {
            input.mRootPosition = JPH::Vec3(x, 0.0f, 0.0f);
            input.mParts[0].mVelocity = JPH::Vec3(v, 0.0f, 0.0f);
            const ActiveBodyOutput out = computeActiveBodyWrench(settings, input);
            v += out.mForces[0].GetX() / 10.0f * input.mDuration;
            x += v * input.mDuration;
            if (step > 0 && v * previous < 0.0f)
                ++flips;
            previous = v;
        }
        EXPECT_LE(flips, 1);
        EXPECT_NEAR(x, 0.0f, 0.1f);
    }

    TEST(RagdollCoreActiveBody, rampCrestOvershootKeepsDownwardBrakingWhenNotJumping)
    {
        ActiveBodySettings settings;
        settings.mGroundRouting = 1.0f;
        ActiveBodyInput input = standingBody();
        // Feet briefly lost contact at a ramp crest while pelvis sits above
        // target with leftover upward spring velocity (not a jump).
        input.mParts[2].mGrounded = input.mParts[3].mGrounded = false;
        input.mRootPosition = JPH::Vec3(0.0f, 0.0f, 20.0f);
        input.mTargetPosition = JPH::Vec3::sZero();
        input.mParts[0].mVelocity = JPH::Vec3(0.0f, 0.0f, 300.0f);
        input.mParts[1].mVelocity = JPH::Vec3(0.0f, 0.0f, 300.0f);
        input.mJumping = false;
        const ActiveBodyOutput rampOut = computeActiveBodyWrench(settings, input);
        ASSERT_TRUE(rampOut.mValid);
        EXPECT_LT(rampOut.mNetForce.GetZ(), -1000.0f);

        // During an actual jump, do not pull the jumping body back down.
        input.mJumping = true;
        const ActiveBodyOutput jumpOut = computeActiveBodyWrench(settings, input);
        ASSERT_TRUE(jumpOut.mValid);
        EXPECT_NEAR(jumpOut.mNetForce.GetZ(), 0.0f, 1.0f);
    }

    TEST(RagdollCoreActiveBody, loadsSettingsFileAndReportsBadKeys)
    {
        const char* path = "activebody-test.cfg";
        {
            std::ofstream file(path);
            file << "# comment\nground_routing = 0.75\ntilt_cap=12 # trailing\nnot_a_key = 1\n";
        }
        ActiveBodySettings settings;
        const auto problems = settings.load(path);
        std::remove(path);
        EXPECT_FLOAT_EQ(settings.mGroundRouting, 0.75f);
        EXPECT_FLOAT_EQ(settings.mTiltCap, 12.0f);
        ASSERT_EQ(problems.size(), 1u);
    }

    // COMBAT_GROUNDING (guard-movement fix, cause 4; 11-25 review: guards in
    // the leap pose over kerbs, PLAY_METRICS air=0.18).
    TEST(CombatGroundingTest, ParsesAndUnsetIsAsBefore)
    {
        const CombatGroundingSettings off = parseCombatGrounding(nullptr);
        EXPECT_FALSE(off.mOn);
        const CombatGroundingSettings on = parseCombatGrounding("1,0.3,-200,24");
        EXPECT_TRUE(on.mOn);
        EXPECT_FLOAT_EQ(on.mLedgeTime, 0.3f);
        EXPECT_FLOAT_EQ(on.mLedgeSpeed, -200.0f);
        EXPECT_FLOAT_EQ(on.mReach, 24.0f);
        EXPECT_FALSE(parseCombatGrounding("0,0.3,-200,24").mOn);
    }

    TEST(CombatGroundingTest, AKerbIsNoLedgeJumpForAFighter)
    {
        const CombatGroundingSettings on = parseCombatGrounding("1,0.3,-200,24");
        // As before (not fighting, or the switch off): 0.15 s and -100 u/s.
        EXPECT_TRUE(ledgeDropCounts(0.16f, -120.0f, 0.15f, false, on));
        EXPECT_TRUE(ledgeDropCounts(0.16f, -120.0f, 0.15f, true, CombatGroundingSettings{}));
        EXPECT_FALSE(ledgeDropCounts(0.10f, -120.0f, 0.15f, false, on));
        // A fighter: a kerb's short, slow drop no longer counts; a real one does.
        EXPECT_FALSE(ledgeDropCounts(0.16f, -120.0f, 0.15f, true, on));
        EXPECT_FALSE(ledgeDropCounts(0.35f, -150.0f, 0.15f, true, on));
        EXPECT_TRUE(ledgeDropCounts(0.35f, -260.0f, 0.15f, true, on));
    }

    TEST(CombatGroundingTest, TheLeapPoseGrowsWithTheFall)
    {
        const CombatGroundingSettings on = parseCombatGrounding("1,0.3,-200,24");
        EXPECT_FLOAT_EQ(ledgeDropPoseScale(0.3f, on), 0.0f);
        EXPECT_FLOAT_EQ(ledgeDropPoseScale(0.45f, on), 0.5f);
        EXPECT_FLOAT_EQ(ledgeDropPoseScale(0.9f, on), 1.0f);
        EXPECT_FLOAT_EQ(ledgeDropPoseScale(0.1f, CombatGroundingSettings{}), 1.0f);
    }
}
