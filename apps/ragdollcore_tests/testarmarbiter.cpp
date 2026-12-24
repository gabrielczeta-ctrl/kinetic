#include <ragdollcore/armarbiter.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    TEST(RagdollCoreArmArbiter, theBraceOutranksAStrikeAndAStrikeAGuard)
    {
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Brace, ArmClaim::Strike));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Strike, ArmClaim::Guard));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Guard, ArmClaim::Support));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Support, ArmClaim::Wound));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Wound, ArmClaim::Rest));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Rest, ArmClaim::Animation));
        EXPECT_FALSE(armClaimReplaces(ArmClaim::Guard, ArmClaim::Brace));
        EXPECT_FALSE(armClaimReplaces(ArmClaim::Rest, ArmClaim::Strike));
        EXPECT_FALSE(armClaimReplaces(ArmClaim::Wound, ArmClaim::Guard));
        // The same family: the later claim, as before.
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Strike, ArmClaim::Strike));
        EXPECT_TRUE(armClaimReplaces(ArmClaim::Brace, ArmClaim::Brace));
    }

    TEST(RagdollCoreArmArbiter, anEmptyHandTakesEveryLayer)
    {
        for (std::size_t u = 0; u < static_cast<std::size_t>(ArmUse::Count); ++u)
            EXPECT_EQ(armUseWeight(static_cast<ArmUse>(u), ArmClaim::Animation, false, false), 1.0f)
                << armUseName(static_cast<ArmUse>(u));
    }

    TEST(RagdollCoreArmArbiter, anNpcsWeaponArmBetweenAttacksGetsNoPosture)
    {
        EXPECT_EQ(armUseWeight(ArmUse::PostureOverlay, ArmClaim::Animation, true, false), 0.0f);
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Animation, true, false), 0.3f);
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexCover, ArmClaim::Animation, true, false), 0.5f);
        EXPECT_EQ(armUseWeight(ArmUse::WoundHand, ArmClaim::Animation, true, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::FallGrab, ArmClaim::Animation, true, false), 1.0f);
    }

    TEST(RagdollCoreArmArbiter, theShieldArmGetsNoPostureButItsFling)
    {
        EXPECT_EQ(armUseWeight(ArmUse::PostureOverlay, ArmClaim::Animation, false, true), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::PostureOverlay, ArmClaim::Rest, false, true), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Guard, false, true), 1.0f);
        EXPECT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Brace, false, true), 0.0f);
        // Its other uses are the owner's.
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexCover, ArmClaim::Guard, false, true), 0.5f);
        EXPECT_EQ(armUseWeight(ArmUse::FallGrab, ArmClaim::Animation, false, true), 1.0f);
    }

    TEST(RagdollCoreArmArbiter, heldArmsTakeOnlyTheirShareOfTheReflex)
    {
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Guard, false, false), 0.2f);
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexCover, ArmClaim::Guard, false, false), 0.5f);
        EXPECT_EQ(armUseWeight(ArmUse::PostureOverlay, ArmClaim::Guard, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::SupportReach, ArmClaim::Guard, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Strike, true, false), 0.0f);
        EXPECT_FLOAT_EQ(armUseWeight(ArmUse::ReflexCover, ArmClaim::Strike, true, false), 0.5f);
        EXPECT_EQ(armUseWeight(ArmUse::FallGrab, ArmClaim::Strike, true, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::FallGrab, ArmClaim::Support, false, false), 0.0f);
    }

    TEST(RagdollCoreArmArbiter, aBraceTakesNothingOnTopButItsOwnFamily)
    {
        EXPECT_EQ(armUseWeight(ArmUse::PostureOverlay, ArmClaim::Brace, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::ReflexFling, ArmClaim::Brace, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::ReflexCover, ArmClaim::Brace, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::WoundHand, ArmClaim::Brace, false, false), 0.0f);
        EXPECT_EQ(armUseWeight(ArmUse::FallGrab, ArmClaim::Brace, false, false), 1.0f);
        EXPECT_EQ(armUseWeight(ArmUse::SupportReach, ArmClaim::Brace, false, false), 1.0f);
    }

    TEST(RagdollCoreArmArbiter, theCoverOfAHeldArmIsTodaysVisibilityShare)
    {
        EXPECT_EQ(armReflexCover(1.0f, 1.6f), 1.0f);
        EXPECT_EQ(armReflexCover(0.0f, 3.0f), 0.0f);
        // Today's held arm: clamp(0.35 x (vis - 1), 0, 0.5).
        EXPECT_FLOAT_EQ(armReflexCover(0.5f, 1.6f), 0.35f * 0.6f);
        EXPECT_FLOAT_EQ(armReflexCover(0.5f, 3.0f), 0.5f);
        EXPECT_EQ(armReflexCover(0.5f, 1.0f), 0.0f);
        EXPECT_FLOAT_EQ(armReflexCover(0.3f, 3.0f), 0.3f);
    }

    TEST(RagdollCoreArmArbiter, theTraceReportsAnOwnerThatHeldATenthOfASecond)
    {
        ArmOwnerTrace trace(0);
        const float dt = 1.0f / 60.0f;
        // A one-step flicker is not reported.
        EXPECT_FALSE(trace.step({ 3, 0 }, dt)[0]);
        EXPECT_FALSE(trace.step({ 0, 0 }, dt)[0]);
        std::optional<ArmOwnerTrace::Change> seen;
        int steps = 0;
        for (; steps < 20 && !seen; ++steps)
            seen = trace.step({ 3, 0 }, dt)[0];
        ASSERT_TRUE(seen);
        EXPECT_EQ(seen->mOwner, 3);
        EXPECT_EQ(seen->mPrevious, 0);
        EXPECT_GE(steps, 6);
        EXPECT_LE(steps, 8);
        // Held on: no second line.
        for (int i = 0; i < 30; ++i)
            EXPECT_FALSE(trace.step({ 3, 0 }, dt)[0]);
    }

    TEST(RagdollCoreArmArbiter, theTraceKeepsToItsBudgetAMinute)
    {
        ArmOwnerTrace trace(0, 0.0f, 4, 60.0f);
        int lines = 0;
        for (int i = 0; i < 20; ++i)
        {
            const auto out = trace.step({ i % 2 + 1, i % 3 + 1 }, 0.5f);
            lines += (out[0] ? 1 : 0) + (out[1] ? 1 : 0);
        }
        EXPECT_EQ(lines, 4);
        // A new window: lines again.
        const auto later = trace.step({ 7, 7 }, 60.0f);
        EXPECT_TRUE(later[0] && later[1]);
    }
}
