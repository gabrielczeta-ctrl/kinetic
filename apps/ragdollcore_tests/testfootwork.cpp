#include <ragdollcore/footwork.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    TEST(RagdollCoreFootwork, qualityGrowsWithSkillAndLevelAndFallsWithFatigueAndLoad)
    {
        FootworkStats rat{ 15.0f, 30.0f, 30.0f, 1.0f, 1.0f, 0.2f };
        FootworkStats master{ 95.0f, 90.0f, 80.0f, 30.0f, 1.0f, 0.2f };
        EXPECT_LT(footworkQuality(rat), 0.25f);
        EXPECT_GT(footworkQuality(master), 0.85f);
        FootworkStats tired = master;
        tired.mFatigue = 0.0f;
        EXPECT_LT(footworkQuality(tired), 0.5f * footworkQuality(master));
        FootworkStats loaded = master;
        loaded.mEncumbrance = 1.0f;
        EXPECT_LT(footworkQuality(loaded), 0.6f * footworkQuality(master));
        FootworkStats bad = master;
        bad.mSkill = std::nanf("");
        EXPECT_TRUE(std::isfinite(footworkQuality(bad)));
    }

    TEST(RagdollCoreFootwork, playersAttackStepGoesWithTheKeysOnly)
    {
        FootworkInput in;
        in.mPlayer = true;
        in.mDistance = 90.0f;
        EXPECT_FALSE(attackStep(in).mOn);
        in.mAskRight = 1.0f;
        const FootworkStep right = attackStep(in);
        ASSERT_TRUE(right.mOn);
        EXPECT_GT(right.mDirection.GetX(), 0.99f); // facing +y: right is +x
        EXPECT_LT(right.mTurn, 0.0f); // the hips turn back at the foe
        in.mAskRight = 0.0f;
        in.mAskForward = 1.0f;
        EXPECT_GT(attackStep(in).mDirection.GetY(), 0.99f);
        in.mDistance = 50.0f;
        EXPECT_FALSE(attackStep(in).mOn) << "a step through the foe";
    }

    TEST(RagdollCoreFootwork, betterEnemiesStepMoreOftenAndFurther)
    {
        const auto count = [](float quality, float& length) {
            int steps = 0;
            for (int i = 0; i < 100; ++i)
            {
                FootworkInput in;
                in.mDistance = 75.0f;
                in.mQuality = quality;
                in.mRoll = static_cast<float>(i) / 100.0f;
                in.mSideRoll = static_cast<float>(i % 2);
                const FootworkStep step = attackStep(in);
                steps += step.mOn;
                if (step.mOn)
                    length = step.mLength;
            }
            return steps;
        };
        float weak = 0.0f, strong = 0.0f;
        const int novice = count(0.1f, weak), master = count(0.95f, strong);
        EXPECT_LT(novice, 25);
        EXPECT_GT(master, 60);
        EXPECT_GT(strong, 1.5f * weak);
        FootworkInput close;
        close.mDistance = 50.0f;
        close.mQuality = 1.0f;
        EXPECT_LT(attackStep(close).mDirection.GetY(), -0.3f) << "crowded, it steps out";
    }

    TEST(RagdollCoreFootwork, aParryStepLeavesTheLine)
    {
        FootworkInput in;
        in.mPlayer = true;
        in.mDistance = 80.0f;
        const FootworkStep step = parryStep(in);
        ASSERT_TRUE(step.mOn);
        EXPECT_LT(step.mDirection.GetY(), 0.0f);
        EXPECT_GT(std::abs(step.mDirection.GetX()), 0.3f);
    }

    TEST(RagdollCoreFootwork, theStepCoversItsLength)
    {
        FootworkStep step;
        step.mOn = true;
        step.mDirection = JPH::Vec3::sAxisX();
        step.mLength = 30.0f;
        step.mTime = 0.3f;
        float covered = 0.0f;
        for (int i = 0; i < 600; ++i)
            covered += footworkVelocity(step, static_cast<float>(i) / 600.0f).GetX() / 600.0f;
        EXPECT_NEAR(covered, 30.0f, 0.5f);
        EXPECT_TRUE(footworkVelocity(step, 0.31f).IsNearZero());
    }

    TEST(RagdollCoreFootwork, thePivotTurnsTheStanceRoundToTheFoe)
    {
        // A stance side on to a foe 80 ahead steps 40 to the right.
        const JPH::Vec3 foe(0.0f, 80.0f, 0.0f), from = JPH::Vec3::sZero(), to(40.0f, 0.0f, 0.0f);
        const JPH::Vec3 lead(50.0f, 0.0f, 0.0f), follow(30.0f, 0.0f, 0.0f);
        const JPH::Vec3 landed = pivotLanding(follow, lead, from, to, foe);
        // As square to the foe as before the step: the feet's line against the line to it.
        const JPH::Vec3 line = (lead - landed).Normalized();
        EXPECT_NEAR(line.Dot((foe - to).Normalized()), 0.0f, 0.02f);
        EXPECT_NEAR((lead - landed).Length(), 20.0f, 0.01f);
        EXPECT_LT(landed.GetY(), -5.0f) << "the back foot goes round behind";
    }

    TEST(RagdollCoreFootwork, closeDiagonalAttackStepCurvesAroundFoeInsteadOfCancelling)
    {
        FootworkInput in;
        in.mPlayer = true;
        in.mDistance = 50.0f;
        in.mQuality = 0.6f;
        in.mAskRight = 1.0f;
        in.mAskForward = 1.0f;
        const FootworkStep step = attackStep(in);
        ASSERT_TRUE(step.mOn) << "diagonal W+D close to a foe should curve laterally rather than cancelling";
        EXPECT_GT(step.mDirection.GetX(), 0.99f);
        EXPECT_LE(step.mDirection.GetY(), 0.01f);
        EXPECT_GT(step.mLength, 15.0f);
    }

    TEST(RagdollCoreFootwork, effectiveVelocityTapersWhenAlreadyMovingAlongStep)
    {
        FootworkStep step;
        step.mOn = true;
        step.mDirection = JPH::Vec3::sAxisX();
        step.mLength = 32.0f;
        step.mTime = 0.28f;
        const float mid = 0.14f;
        const float rawPeak = footworkVelocity(step, mid).Length();
        ASSERT_GT(rawPeak, 160.0f);

        // From standstill: full crisp step boost.
        const JPH::Vec3 fromStand = footworkEffectiveVelocity(step, mid, JPH::Vec3::sZero());
        EXPECT_NEAR(fromStand.Length(), rawPeak, 0.5f);

        // Already walking along the step: tapered lunge accent instead of double-stacking to 320+ u/s.
        const JPH::Vec3 walking(140.0f, 0.0f, 0.0f);
        const JPH::Vec3 onWalk = footworkEffectiveVelocity(step, mid, walking);
        EXPECT_GT(onWalk.Length(), 45.0f);
        EXPECT_LE((walking + onWalk).Length(), 196.0f);

        // Moving perpendicular or opposite: full redirection boost applies.
        const JPH::Vec3 perp(0.0f, 160.0f, 0.0f);
        EXPECT_NEAR(footworkEffectiveVelocity(step, mid, perp).Length(), rawPeak, 0.5f);
    }
}
