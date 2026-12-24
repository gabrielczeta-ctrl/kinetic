#include <ragdollcore/stancefade.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
    using namespace RagdollCore;

    TEST(StanceFadeTest, OscillatingSpeedDampsShare)
    {
        StanceFade oldFade;
        StanceFade newFade;
        constexpr float dt = 1.0f / 60.0f;
        constexpr float twoPi = 2.0f * std::numbers::pi_v<float>;
        float oldMin = 1.0f, oldMax = 0.0f;
        float newMin = 1.0f, newMax = 0.0f;
        float turnMin = 1.0f, turnMax = 0.0f;

        for (int step = 0; step < 240; ++step)
        {
            const float t = static_cast<float>(step) * dt;
            const float speed = 82.5f + 47.5f * std::sin(twoPi * 3.0f * t);
            oldFade.step(speed, true, dt, 0.0f);
            newFade.step(speed, true, dt, StanceFade::sDefaultSeconds);
            if (step >= 120)
            {
                const float oldShare = oldFade.share(65.0f, 85.0f);
                const float newShare = newFade.share(65.0f, 85.0f);
                const float turnShare = newFade.share(85.0f, 100.0f);
                oldMin = std::min(oldMin, oldShare);
                oldMax = std::max(oldMax, oldShare);
                newMin = std::min(newMin, newShare);
                newMax = std::max(newMax, newShare);
                turnMin = std::min(turnMin, turnShare);
                turnMax = std::max(turnMax, turnShare);
            }
        }

        EXPECT_GT(oldMax - oldMin, 0.5f);
        // 1st-order low-pass at tau=0.35 s on 35..130 u/s @ 3 Hz yields steady-state
        // speed swing ~14.3 u/s (75..90 u/s, unclipped by 65), so share(65, 85) span is ~0.168
        // and share(85, 100) span is ~0.047.
        EXPECT_LT(newMax - newMin, 0.18f);
        EXPECT_LT(turnMax - turnMin, 0.06f);
    }

    TEST(StanceFadeTest, StandingStillGivesOne)
    {
        StanceFade fade;
        constexpr float dt = 1.0f / 60.0f;
        for (int step = 0; step < 60; ++step)
            fade.step(0.0f, true, dt);
        EXPECT_FLOAT_EQ(fade.share(65.0f, 85.0f), 1.0f);
        EXPECT_FLOAT_EQ(fade.share(85.0f, 100.0f), 1.0f);
    }

    TEST(StanceFadeTest, SteadySprintGivesZeroWithinOneSecond)
    {
        StanceFade fade;
        constexpr float dt = 1.0f / 60.0f;
        fade.step(0.0f, true, dt);
        EXPECT_FLOAT_EQ(fade.share(65.0f, 85.0f), 1.0f);
        for (int step = 0; step < 60; ++step)
            fade.step(200.0f, true, dt);
        EXPECT_FLOAT_EQ(fade.share(65.0f, 85.0f), 0.0f);
        EXPECT_FLOAT_EQ(fade.share(85.0f, 100.0f), 0.0f);
    }

    TEST(StanceFadeTest, SingleDisallowedStepDropsShareLittle)
    {
        StanceFade fade;
        constexpr float dt = 1.0f / 60.0f;
        fade.step(0.0f, true, dt);
        const float before = fade.share(65.0f, 85.0f);
        fade.step(0.0f, false, dt);
        const float after = fade.share(65.0f, 85.0f);
        EXPECT_FLOAT_EQ(before, 1.0f);
        EXPECT_LE(before - after, 0.15f);
        EXPECT_LT(after, before);

        // Sustained disallowed eases to 0 over ~0.15 s, then back to 1 over ~0.35 s.
        for (int step = 0; step < 12; ++step)
            fade.step(0.0f, false, dt);
        EXPECT_FLOAT_EQ(fade.share(65.0f, 85.0f), 0.0f);
        for (int step = 0; step < 25; ++step)
            fade.step(0.0f, true, dt);
        EXPECT_FLOAT_EQ(fade.share(65.0f, 85.0f), 1.0f);
    }

    TEST(StanceFadeTest, ZeroSecondsMatchesInstantFormula)
    {
        StanceFade fade;
        constexpr float dt = 1.0f / 60.0f;
        const float speeds[] = { 0.0f, 50.0f, 65.0f, 100.0f, 150.0f, 220.0f };
        for (bool allowed : { true, false, true })
        {
            for (float speed : speeds)
            {
                fade.step(speed, allowed, dt, 0.0f);
                const float expectedStance = allowed ? std::clamp(1.0f - (speed - 65.0f) / 85.0f, 0.0f, 1.0f) : 0.0f;
                // The shoulders' turn never had the stagger's on/off.
                const float expectedTurn = std::clamp(1.0f - (speed - 85.0f) / 100.0f, 0.0f, 1.0f);
                EXPECT_NEAR(fade.share(65.0f, 85.0f), expectedStance, 1e-6f);
                EXPECT_NEAR(fade.turnShare(85.0f, 100.0f), expectedTurn, 1e-6f);
            }
        }
    }

    TEST(StanceFadeTest, FirstStepStartsAtGivenSpeed)
    {
        StanceFade running;
        running.step(200.0f, true, 1.0f / 60.0f);
        EXPECT_FLOAT_EQ(running.speed(), 200.0f);
        EXPECT_FLOAT_EQ(running.share(65.0f, 85.0f), 0.0f);
        EXPECT_FLOAT_EQ(running.share(85.0f, 100.0f), 0.0f);

        StanceFade walking;
        walking.step(100.0f, true, 1.0f / 60.0f);
        EXPECT_FLOAT_EQ(walking.speed(), 100.0f);
        EXPECT_NEAR(walking.share(65.0f, 85.0f), 1.0f - (100.0f - 65.0f) / 85.0f, 1e-6f);
    }
}
