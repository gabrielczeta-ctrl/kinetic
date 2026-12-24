#include <ragdollcore/strayshot.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    TEST(RagdollCoreStrayShot, passesTheBodyFromThreeMetresOn)
    {
        for (const float distance : { 350.0f, 700.0f, 2000.0f, 6000.0f })
            for (const float badness : { 0.0f, 0.4f, 1.0f })
                for (const float side : { 0.1f, 0.9f })
                {
                    const StrayShot shot = strayShot(distance, 30.0f, badness, side, 0.5f);
                    EXPECT_GT(std::abs(distance * std::tan(shot.mYaw)), 30.0f) << distance << " " << badness;
                    EXPECT_EQ(shot.mYaw > 0.0f, side >= 0.5f);
                }
    }

    TEST(RagdollCoreStrayShot, staysBelievable)
    {
        // Never off by more than ~9 degrees; a worse roll goes wider; a far miss is a narrow one.
        EXPECT_LE(std::abs(strayShot(20.0f, 60.0f, 1.0f, 0.9f, 1.0f).mYaw), sStrayMaxAngle);
        EXPECT_GT(strayShot(1500.0f, 30.0f, 1.0f, 0.9f, 0.0f).mYaw, strayShot(1500.0f, 30.0f, 0.0f, 0.9f, 0.0f).mYaw);
        EXPECT_LT(strayShot(3000.0f, 30.0f, 0.0f, 0.9f, 0.0f).mYaw, 0.02f);
        for (const float lift : { 0.0f, 0.5f, 1.0f })
            EXPECT_LE(std::abs(strayShot(800.0f, 30.0f, 0.5f, 0.9f, lift).mPitch), strayShot(800.0f, 30.0f, 0.5f, 0.9f, lift).mYaw);
    }

    TEST(RagdollCoreStrayShot, knowsWhoIsAimedAt)
    {
        EXPECT_LT(strayAimMiss(800.0f, 10.0f, 0.0f, 30.0f, 65.0f), 1.0f);
        EXPECT_LT(strayAimMiss(3000.0f, 40.0f, -600.0f, 30.0f, 65.0f), 1.0f); // aimed over a far target
        EXPECT_GE(strayAimMiss(3000.0f, 40.0f, 600.0f, 30.0f, 65.0f), 1.0f); // well under it: not aimed at
        EXPECT_GE(strayAimMiss(800.0f, 300.0f, 0.0f, 30.0f, 65.0f), 1.0f);
        EXPECT_GE(strayAimMiss(-50.0f, 0.0f, 0.0f, 30.0f, 65.0f), 1.0f); // behind
    }
}
