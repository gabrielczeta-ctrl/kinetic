#include <ragdollcore/impulsereaction.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    constexpr float sBody = 76.0f;
    constexpr float sScale = 3.36f; // 1.4 x 1.5 x 1.6, the play visibility

    float bodyDv(AnatomicalRegion region, float partMass, float momentum, float brace = 0.0f)
    {
        const float t = chainTransfer(region, brace);
        return impulsePush(momentum, 4.68f, sScale, partMass, sBody, t, JPH::Vec3(0.0f, 1.0f, 0.0f)).mApplied / sBody;
    }

    TEST(ImpulseReaction, RegionsOrderHandArmTrunk)
    {
        const float momentum = 3880.0f; // the 2:01.4 chest hit
        const float hand = bodyDv(AnatomicalRegion::RightHand, 0.44f, momentum);
        const float forearm = bodyDv(AnatomicalRegion::RightForearm, 1.2f, momentum);
        const float upper = bodyDv(AnatomicalRegion::RightUpperArm, 2.1f, momentum);
        const float trunk = bodyDv(AnatomicalRegion::Chest, 7.4f, momentum);
        EXPECT_LT(hand, forearm);
        EXPECT_LT(forearm, upper);
        EXPECT_LT(upper, trunk);
        // No part cap: below the whole-body knee the trunk takes nearly the
        // whole scaled momentum (a solid s3 blow).
        EXPECT_GT(bodyDv(AnatomicalRegion::Chest, 7.4f, 1280.0f) * sBody, 0.85f * sScale * 1280.0f);
    }

    TEST(ImpulseReaction, BodyKneeSoftensOnlyTheHeaviest)
    {
        // Below the knee as is; above it still rising, at the slope.
        const float s4 = bodyDv(AnatomicalRegion::Chest, 7.4f, 2.4f * 1600.0f);
        const float s5 = bodyDv(AnatomicalRegion::Chest, 7.4f, 4.0f * 2600.0f);
        EXPECT_GT(s5, s4);
        EXPECT_LT(s5, 230.0f);
        ImpulseReactionSettings off;
        off.mBodyKneeSlope = 1.0f;
        EXPECT_GT(impulsePush(10400.0f, 4.0f, sScale, 7.4f, sBody, 0.85f, JPH::Vec3(0.0f, 1.0f, 0.0f), off).mApplied / sBody,
            400.0f);
    }

    TEST(ImpulseReaction, MonotonicInStrength)
    {
        float last = 0.0f;
        for (float momentum : { 500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f })
        {
            const float dv = bodyDv(AnatomicalRegion::LeftUpperArm, 2.1f, momentum);
            EXPECT_GT(dv, last);
            last = dv;
        }
    }

    TEST(ImpulseReaction, BracedArmPassesMore)
    {
        ImpulseBrace held;
        held.mGuarding = true;
        held.mShield = true;
        const float braced = impulseBrace(AnatomicalRegion::LeftForearm, held);
        const float loose = impulseBrace(AnatomicalRegion::RightHand, held);
        EXPECT_FLOAT_EQ(braced, 1.0f);
        EXPECT_FLOAT_EQ(loose, 0.0f);
        EXPECT_GT(chainTransfer(AnatomicalRegion::LeftForearm, braced),
            chainTransfer(AnatomicalRegion::LeftForearm, 0.0f) + 0.5f);
        EXPECT_GT(bodyDv(AnatomicalRegion::LeftForearm, 1.2f, 2000.0f, braced),
            bodyDv(AnatomicalRegion::LeftForearm, 1.2f, 2000.0f, 0.0f));
        // A tired arm passes less.
        held.mArmStrength = 0.5f;
        EXPECT_FLOAT_EQ(impulseBrace(AnatomicalRegion::LeftForearm, held), 0.5f);
        // A beaten guard is the arm driven in: fully braced.
        ImpulseBrace beaten;
        beaten.mBlocked = true;
        beaten.mGuardBeaten = true;
        beaten.mArmStrength = 0.2f;
        EXPECT_FLOAT_EQ(impulseBrace(AnatomicalRegion::LeftForearm, beaten), 1.0f);
    }

    TEST(ImpulseReaction, DownwardPartGoesToTheKnees)
    {
        const JPH::Vec3 chop = JPH::Vec3(0.0f, 0.4f, -0.9f).Normalized();
        const ImpulsePush push = impulsePush(3000.0f, 4.0f, sScale, 7.4f, sBody, 0.85f, chop);
        EXPECT_GT(push.mKneeGive, 0.5f);
        EXPECT_NEAR(push.mDirection.GetZ(), 0.0f, 1e-5f);
        EXPECT_LT(push.mApplied, 0.5f * push.mImpulse);
        EXPECT_NEAR(push.mLocal + push.mTransferred, push.mApplied, 1e-2f);
        const ImpulsePush flat = impulsePush(3000.0f, 4.0f, sScale, 7.4f, sBody, 0.85f, JPH::Vec3(0.0f, 1.0f, 0.0f));
        EXPECT_FLOAT_EQ(flat.mKneeGive, 0.0f);
        EXPECT_FLOAT_EQ(flat.mApplied, flat.mImpulse);
    }

    TEST(ImpulseReaction, SeverityMatchesTodaysTiersAndState)
    {
        const ImpulseState calm;
        const JPH::Vec3 none = JPH::Vec3::sZero();
        // 0.3 m/s = flinch, 0.8 m/s = stagger (70 u per metre).
        EXPECT_EQ(severityTierIndex(impulseSeverity(JPH::Vec3(0.0f, 20.0f, 0.0f), none, sBody, 0.0f, false, calm)), 0);
        EXPECT_EQ(severityTierIndex(impulseSeverity(JPH::Vec3(0.0f, 22.0f, 0.0f), none, sBody, 0.0f, false, calm)), 1);
        EXPECT_EQ(severityTierIndex(impulseSeverity(JPH::Vec3(0.0f, 57.0f, 0.0f), none, sBody, 0.0f, false, calm)), 2);
        // A hand knocked hard flinches, never staggers on its own; a head can.
        EXPECT_EQ(severityTierIndex(impulseSeverity(none, none, sBody, 3000.0f, false, calm)), 1);
        EXPECT_EQ(severityTierIndex(impulseSeverity(none, none, sBody, 3000.0f, true, calm)), 2);
        // Moving, staggering or tired reacts more to the same blow.
        const float base = impulseSeverity(JPH::Vec3(0.0f, 30.0f, 0.0f), none, sBody, 0.0f, false, calm);
        ImpulseState moving;
        moving.mSpeed = 200.0f;
        ImpulseState tired;
        tired.mFatigue = 0.2f;
        EXPECT_GT(impulseSeverity(JPH::Vec3(0.0f, 30.0f, 0.0f), none, sBody, 0.0f, false, moving), base);
        EXPECT_GT(impulseSeverity(JPH::Vec3(0.0f, 30.0f, 0.0f), none, sBody, 0.0f, false, tired), base);
        // An off-centre blow's spin adds.
        EXPECT_GT(impulseSeverity(JPH::Vec3(0.0f, 30.0f, 0.0f), JPH::Vec3(60000.0f, 0.0f, 0.0f), sBody, 0.0f, false, calm),
            base);
    }
}
