#include <ragdollcore/bladebind.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    TEST(BladeBindTest, HeavyTwoHanderCompressesLightOneHanderMoreAndLonger)
    {
        BladeBindInput heavyVsLight;
        heavyVsLight.mAttackerMass = 2.6f;
        heavyVsLight.mAttackerTwoHanded = true;
        heavyVsLight.mDefenderMass = 1.1f;
        heavyVsLight.mApproachSpeed = 1100.0f;

        BladeBindInput lightVsHeavy = heavyVsLight;
        lightVsHeavy.mAttackerMass = 0.9f;
        lightVsHeavy.mAttackerTwoHanded = false;
        lightVsHeavy.mDefenderMass = 2.4f;
        lightVsHeavy.mDefenderTwoHanded = true;

        const BladeBindPlan pHeavy = planBladeBind(heavyVsLight);
        const BladeBindPlan pLight = planBladeBind(lightVsHeavy);
        ASSERT_TRUE(pHeavy.mActive);
        ASSERT_TRUE(pLight.mActive);
        EXPECT_GT(pHeavy.mDuration, pLight.mDuration);
        EXPECT_GT(pHeavy.mCompressionUnits, pLight.mCompressionUnits + 4.0f);
        EXPECT_GT(pHeavy.mPushImpulseRate, pLight.mPushImpulseRate);
        EXPECT_GT(pHeavy.mSparkIntensity, 0.4f);
    }

    TEST(BladeBindTest, StateCompressesAndRecoversMonotonicallyWithoutRinging)
    {
        BladeBindInput in;
        in.mAttackerMass = 2.2f;
        in.mAttackerTwoHanded = true;
        in.mDefenderMass = 1.2f;
        in.mApproachSpeed = 950.0f;
        const BladeBindPlan plan = planBladeBind(in);

        BladeBindState state;
        state.begin(plan);
        ASSERT_TRUE(state.active());

        float totalPush = 0.0f;
        float peakOffset = 0.0f;
        bool inDecay = false;
        float prevMag = 0.0f;
        for (int i = 0; i < 40; ++i)
        {
            JPH::Vec3 push = JPH::Vec3::sZero();
            const JPH::Vec3 offset = state.step(1.0f / 60.0f, push);
            // Offset must NEVER invert sign along YieldDirection (zero ringing!).
            EXPECT_GE(offset.Dot(plan.mYieldDirection), -1e-5f);
            const float mag = offset.Length();
            if (push.Length() > 0.0f)
                totalPush += push.Length();
            else if (inDecay)
                EXPECT_LE(mag, prevMag + 1e-4f);
            else
                inDecay = true;
            peakOffset = std::max(peakOffset, mag);
            prevMag = mag;
        }
        EXPECT_NEAR(peakOffset, plan.mCompressionUnits, 0.5f);
        EXPECT_GT(totalPush, 400.0f);
        EXPECT_FALSE(state.active());
    }

    TEST(BladeBindTest, GuardStrainYieldsTargetDownAndInward)
    {
        EXPECT_TRUE(guardStrainYieldOffset(1.0f, JPH::Vec3::sAxisY(), JPH::Vec3::sAxisZ()).IsNearZero());
        const JPH::Vec3 strained = guardStrainYieldOffset(0.45f, JPH::Vec3::sAxisY(), JPH::Vec3::sAxisZ());
        EXPECT_LT(strained.GetY(), -3.0f);
        EXPECT_LT(strained.GetZ(), -5.0f);
    }
}
