#include <ragdollcore/combatturn.hpp>

#include <cmath>
#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

    TEST(CombatTurnTest, frameRateIndependent)
    {
        constexpr float seconds = 0.08f;
        constexpr float startError = 0.25f;
        constexpr float largeLimit = 10.0f;

        const float oneStep = combatTurnStep(startError, largeLimit, 1.0f / 30.0f, seconds);
        const float firstHalf = combatTurnStep(startError, largeLimit, 1.0f / 60.0f, seconds);
        const float secondHalf = combatTurnStep(startError - firstHalf, largeLimit, 1.0f / 60.0f, seconds);
        const float twoSteps = firstHalf + secondHalf;

        EXPECT_GT(oneStep, 0.0f);
        EXPECT_NEAR(twoSteps, oneStep, std::abs(oneStep) * 0.01f);

        // Also when rate-limited by angular velocity * dt.
        constexpr float omega = 2.0f;
        const float oneLimited = combatTurnStep(1.0f, omega * (1.0f / 30.0f), 1.0f / 30.0f, seconds);
        const float halfA = combatTurnStep(1.0f, omega * (1.0f / 60.0f), 1.0f / 60.0f, seconds);
        const float halfB = combatTurnStep(1.0f - halfA, omega * (1.0f / 60.0f), 1.0f / 60.0f, seconds);
        EXPECT_NEAR(halfA + halfB, oneLimited, std::abs(oneLimited) * 0.01f);
    }

    TEST(CombatTurnTest, deadZoneAndSmoothSmallErrors)
    {
        constexpr float dt = 1.0f / 60.0f;
        constexpr float seconds = 0.08f;

        EXPECT_FLOAT_EQ(combatTurnStep(0.04f * kDegToRad, 1.0f, dt, seconds), 0.0f);
        EXPECT_FLOAT_EQ(combatTurnStep(-0.04f * kDegToRad, 1.0f, dt, seconds), 0.0f);

        const float err3p5 = 3.5f * kDegToRad;
        const float expected = err3p5 * (1.0f - std::exp(-dt / seconds));
        const float posStep = combatTurnStep(err3p5, 1.0f, dt, seconds);
        const float negStep = combatTurnStep(-err3p5, 1.0f, dt, seconds);
        EXPECT_NEAR(posStep, expected, 1e-6f);
        EXPECT_NEAR(negStep, -expected, 1e-6f);
        // Smooth fraction of 3.5 deg, not a full snap.
        EXPECT_LT(posStep, 0.25f * err3p5);
        // Small error above 0.05 deg still turns smoothly instead of waiting for 3 deg.
        EXPECT_GT(combatTurnStep(0.5f * kDegToRad, 1.0f, dt, seconds), 0.0f);
    }

    TEST(CombatTurnTest, respectsLimitAndZeroSeconds)
    {
        constexpr float dt = 1.0f / 60.0f;
        EXPECT_FLOAT_EQ(combatTurnStep(1.0f, 0.05f, dt, 0.08f), 0.05f);
        EXPECT_FLOAT_EQ(combatTurnStep(-1.0f, 0.05f, dt, 0.08f), -0.05f);
        EXPECT_FLOAT_EQ(combatTurnStep(0.03f, 0.05f, dt, 0.0f), 0.03f);
        EXPECT_FLOAT_EQ(combatTurnStep(0.2f, 0.05f, dt, 0.0f), 0.05f);
    }
}
