#include <ragdollcore/twoboneik.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace
{
    using namespace RagdollCore;

    std::vector<Transform> makeSimpleLegPose()
    {
        std::vector<Transform> pose(4);
        pose[0] = { JPH::Vec3(0.0f, 0.0f, 66.0f), JPH::Quat::sIdentity() }; // pelvis
        pose[1] = { JPH::Vec3(0.0f, 0.0f, 60.0f), JPH::Quat::sIdentity() }; // hip
        pose[2] = { JPH::Vec3(0.0f, 0.0f, 30.0f), JPH::Quat::sIdentity() }; // knee
        pose[3] = { JPH::Vec3(0.0f, 0.0f, 0.0f), JPH::Quat::sIdentity() }; // foot
        return pose;
    }

    HingeLegGeometry makeKneeGeometry()
    {
        HingeLegGeometry geom;
        geom.mUpperOffset = JPH::Vec3(0.0f, 0.0f, -30.0f);
        geom.mLowerOffset = JPH::Vec3(0.0f, 0.0f, -30.0f);
        geom.mLowerRotation = JPH::Quat::sIdentity();
        geom.mHingeAxis = JPH::Vec3::sAxisX();
        geom.mMinimumAngle = -2.1f;
        geom.mMaximumAngle = 0.05f;
        return geom;
    }

    TEST(TwoBoneIkTest, reachesInteriorTargetWithExactSegmentLengths)
    {
        auto pose = makeSimpleLegPose();
        TwoBoneLegTargetInput input;
        input.mHipBodyIndex = 1;
        input.mKneeBodyIndex = 2;
        input.mFootBodyIndex = 3;
        input.mTargetFootPosition = JPH::Vec3(0.0f, 15.0f, 18.0f);
        input.mPreferredBendDirection = JPH::Vec3::sAxisY();
        input.mHingeGeometry = makeKneeGeometry();

        ASSERT_TRUE(applyTwoBoneLegTarget(pose, input));
        EXPECT_NEAR((pose[2].mTranslation - pose[1].mTranslation).Length(), 30.0f, 1e-3f);
        EXPECT_NEAR((pose[3].mTranslation - pose[2].mTranslation).Length(), 30.0f, 1e-3f);
        EXPECT_NEAR((pose[3].mTranslation - input.mTargetFootPosition).Length(), 0.0f, 1e-2f);
        EXPECT_TRUE(pose[1].mRotation.IsNormalized());
        EXPECT_TRUE(pose[2].mRotation.IsNormalized());
    }

    TEST(TwoBoneIkTest, clampsBeyondFullReachWithoutNaN)
    {
        auto pose = makeSimpleLegPose();
        TwoBoneLegTargetInput input;
        input.mHipBodyIndex = 1;
        input.mKneeBodyIndex = 2;
        input.mFootBodyIndex = 3;
        input.mTargetFootPosition = JPH::Vec3(0.0f, 80.0f, 0.0f);
        input.mPreferredBendDirection = JPH::Vec3::sAxisY();
        input.mHingeGeometry = makeKneeGeometry();

        ASSERT_TRUE(applyTwoBoneLegTarget(pose, input));
        const float dist = (pose[3].mTranslation - pose[1].mTranslation).Length();
        EXPECT_LE(dist, 60.01f);
        EXPECT_GT(dist, 55.0f);
    }

    TEST(TwoBoneIkTest, rejectsInvalidIndicesAndNonFiniteInput)
    {
        auto pose = makeSimpleLegPose();
        TwoBoneLegTargetInput input;
        input.mHipBodyIndex = 1;
        input.mKneeBodyIndex = 1;
        input.mFootBodyIndex = 3;
        EXPECT_FALSE(applyTwoBoneLegTarget(pose, input));

        input.mKneeBodyIndex = 2;
        input.mTargetFootPosition = JPH::Vec3(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);
        EXPECT_FALSE(applyTwoBoneLegTarget(pose, input));
    }

    TEST(TwoBoneIkTest, resolvesLegFrameAcrossPelvisRotation)
    {
        const JPH::Quat delta = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.5f);
        LegFrameTargetInput input;
        input.mBasePelvis = { JPH::Vec3::sZero(), JPH::Quat::sIdentity() };
        input.mBaseHip = { JPH::Vec3(-8.0f, 0.0f, 60.0f), JPH::Quat::sIdentity() };
        input.mMeasuredPelvis = { JPH::Vec3(1.0f, 2.0f, 60.0f), delta };
        input.mMeasuredHip = { JPH::Vec3(-5.0f, 2.0f, 60.0f), delta };
        input.mTargetFootPosition = input.mMeasuredHip.mTranslation + delta * JPH::Vec3(0.0f, 12.0f, -45.0f);
        input.mPreferredBendDirection = delta * JPH::Vec3::sAxisY();

        const auto resolved = resolveLegFrameTarget(input);
        ASSERT_TRUE(resolved.has_value());
        EXPECT_NEAR((resolved->mTargetFootPosition - (input.mBaseHip.mTranslation + JPH::Vec3(0.0f, 12.0f, -45.0f))).Length(),
            0.0f, 1e-4f);
        EXPECT_NEAR((resolved->mPreferredBendDirection - JPH::Vec3::sAxisY()).Length(), 0.0f, 1e-4f);
    }

    TEST(TwoBoneIkTest, appliesMeasuredLegJointTargetsRelativeToPelvis)
    {
        auto target = makeSimpleLegPose();
        auto measured = makeSimpleLegPose();
        const JPH::Quat pelvisTurn = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.4f);
        const JPH::Quat hipBend = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.3f);
        target[0].mRotation = pelvisTurn;
        measured[1].mRotation = hipBend;
        const std::array<std::size_t, 3> leg{ 1, 2, 3 };

        ASSERT_TRUE(applyMeasuredLegJointTargets(target, measured, 0, leg));
        const JPH::Quat expected = (pelvisTurn * hipBend).Normalized();
        EXPECT_GT(std::abs(target[1].mRotation.Dot(expected)), 0.9999f);
    }

    TEST(TwoBoneIkTest, selectsUprightReactionBodiesForSupportAndRecovery)
    {
        SupportEstimate support;
        support.mLeftFootSupported = true;
        support.mRightFootSupported = true;
        const auto standing = selectUprightReactionBodies(false, support, { 16, 19 }, 14, 17, false);
        EXPECT_EQ(standing.mVertical.size(), 2u);
        EXPECT_EQ(standing.mHorizontal.size(), 2u);
        EXPECT_FALSE(standing.mAngular.has_value());

        const auto recovering = selectUprightReactionBodies(true, support, { 16, 19 }, 14, 17, false);
        ASSERT_TRUE(recovering.mAngular.has_value());
        ASSERT_TRUE(recovering.mSecondaryAngular.has_value());
        EXPECT_EQ(*recovering.mAngular, 14u);
        EXPECT_EQ(*recovering.mSecondaryAngular, 17u);

        const auto settling = selectUprightReactionBodies(true, support, { 16, 19 }, 14, 17, true);
        ASSERT_TRUE(settling.mAngular.has_value());
        ASSERT_TRUE(settling.mSecondaryAngular.has_value());
        EXPECT_EQ(*settling.mAngular, 16u);
        EXPECT_EQ(*settling.mSecondaryAngular, 19u);
    }
}
