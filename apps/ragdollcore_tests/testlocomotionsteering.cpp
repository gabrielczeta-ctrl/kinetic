#include <ragdollcore/locomotionsteering.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace
{
    using namespace RagdollCore;

    TEST(LocomotionSteeringTest, rateLimitsAiTurnsAndStopsSmoothly)
    {
        LocomotionSteeringProfile profile;
        LocomotionSteering steering;

        const JPH::Vec3 first = steering.step(JPH::Vec3(0.0f, 120.0f, 0.0f), 1.0f / 60.0f, profile, true, true, false);
        EXPECT_NEAR(first.GetY(), 120.0f, 1e-3f);

        // Request a 90-degree turn: AI heading rotates at mSteeringTurnRate (0.5 rad/s).
        const JPH::Vec3 turned = steering.step(JPH::Vec3(120.0f, 0.0f, 0.0f), 0.1f, profile, true, true, false);
        const float angle = std::atan2(turned.GetX(), turned.GetY());
        EXPECT_NEAR(angle, 0.05f, 1e-3f);

        // Zero request decelerates toward creep and stops once standingReady is true.
        JPH::Vec3 cmd = turned;
        for (int i = 0; i < 180; ++i)
            cmd = steering.step(JPH::Vec3::sZero(), 1.0f / 60.0f, profile, true, true, false);
        EXPECT_TRUE(cmd.IsNearZero());
        EXPECT_FALSE(steering.stopping());
    }

    TEST(LocomotionSteeringTest, playerDirectTravelRespondsImmediately)
    {
        LocomotionSteeringProfile profile;
        LocomotionSteering steering;

        (void)steering.step(JPH::Vec3(0.0f, 150.0f, 0.0f), 1.0f / 60.0f, profile, true, true, true);
        const JPH::Vec3 strafe = steering.step(JPH::Vec3(150.0f, 0.0f, 0.0f), 1.0f / 60.0f, profile, true, true, true);
        EXPECT_NEAR(strafe.GetX(), 150.0f, 1e-2f);
        EXPECT_NEAR(strafe.GetY(), 0.0f, 1e-2f);
    }

    TEST(LocomotionSteeringTest, facingTurnsAtProfileTurnRate)
    {
        LocomotionSteeringProfile profile;
        profile.mSteeringTurnRate = 2.0f;
        LocomotionSteering steering;

        steering.stepFacing(JPH::Vec3(0.0f, 1.0f, 0.0f), 0.1f, profile);
        EXPECT_NEAR(steering.facing().GetY(), 1.0f, 1e-4f);

        steering.stepFacing(JPH::Vec3(1.0f, 0.0f, 0.0f), 0.25f, profile);
        const float yaw = std::atan2(steering.facing().GetX(), steering.facing().GetY());
        EXPECT_NEAR(yaw, 0.5f, 1e-3f);
    }

    TEST(HitStunStateTest, ignoresSubThresholdAndNeverShortensActiveStun)
    {
        LocomotionSteeringProfile profile;
        HitStunState stun;

        stun.begin(profile.mHitStunMinimumImpulse - 1.0f, profile);
        EXPECT_FALSE(stun.active());

        stun.begin(profile.mHitStunReferenceImpulse, profile);
        ASSERT_TRUE(stun.active());
        EXPECT_NEAR(stun.mRemaining, profile.mHitStunDuration, 1e-5f);

        // Smaller follow-up hit does not shorten remaining stun.
        stun.begin(profile.mHitStunMinimumImpulse, profile);
        EXPECT_NEAR(stun.mRemaining, profile.mHitStunDuration, 1e-5f);

        stun.step(profile.mHitStunDuration + 0.1f);
        EXPECT_FALSE(stun.active());
    }

    TEST(StandingHandoverTest, blendsHeightAndPoseAndCompletes)
    {
        LocomotionSteeringProfile profile;
        profile.mStandingHandoverDuration = 0.5f;
        StandingHandover handover;

        RagdollPose source;
        source.mBodyTransforms.push_back({ JPH::Vec3(0.0f, 0.0f, 40.0f), JPH::Quat::sIdentity() });
        RagdollPose standing;
        standing.mBodyTransforms.push_back({ JPH::Vec3(0.0f, 0.0f, 66.0f), JPH::Quat::sIdentity() });

        handover.begin(source, 40.0f, JPH::RVec3(0.0, 0.0, 40.0), profile);
        ASSERT_TRUE(handover.active());
        EXPECT_NEAR(handover.blendPelvisHeight(66.0f, profile), 40.0f, 1e-4f);

        handover.step(0.25f, profile);
        EXPECT_TRUE(handover.active());
        EXPECT_NEAR(handover.factor(profile), 0.5f, 1e-4f);
        EXPECT_NEAR(handover.blendPelvisHeight(66.0f, profile), 53.0f, 1e-3f);

        RagdollPose blended;
        ASSERT_TRUE(handover.blendPose(standing, profile, blended));
        EXPECT_NEAR(blended.mBodyTransforms[0].mTranslation.GetZ(), 53.0f, 1e-3f);

        handover.step(0.25f, profile);
        EXPECT_FALSE(handover.active());
        EXPECT_NEAR(handover.blendPelvisHeight(66.0f, profile), 66.0f, 1e-4f);
    }
}
