#include <gtest/gtest.h>

#include <ragdollcore/physicaldefense.hpp>

#include <limits>

namespace
{
    RagdollCore::PhysicalDefenseInput direct(std::uint64_t contactStep = 100)
    {
        return { true, false, false, contactStep, 0, 12.0f, 15.0f, 1.0f };
    }

    void record(const char* control, const RagdollCore::PhysicalDefenseResult& result)
    {
        ::testing::Test::RecordProperty("control", control);
        ::testing::Test::RecordProperty("outcome",
            std::string(RagdollCore::physicalDefenseOutcomeName(result.mOutcome)));
        ::testing::Test::RecordProperty("disposition",
            std::string(RagdollCore::physicalContactDispositionName(result.mDisposition)));
        ::testing::Test::RecordProperty("event_count", result.emitsOutcome() ? 1 : 0);
        ::testing::Test::RecordProperty("damage_scale", result.mDamageScale);
        ::testing::Test::RecordProperty("guard_facing_alignment", result.mGuardFacingAlignment);
        ::testing::Test::RecordProperty("impulse_scale", result.mImpulseScale);
        ::testing::Test::RecordProperty("redirect_scale", result.mRedirectScale);
    }
}

TEST(RagdollCorePhysicalDefenseTest, directContactProducesOneHit)
{
    const auto result = RagdollCore::classifyPhysicalDefense(direct());
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::Hit);
    EXPECT_EQ(result.mDisposition, RagdollCore::PhysicalContactDisposition::Direct);
    EXPECT_FLOAT_EQ(result.mDamageScale, 1.0f);
    EXPECT_FLOAT_EQ(result.mImpulseScale, 1.0f);
    record("hit", result);
}

TEST(RagdollCorePhysicalDefenseTest, establishedGuardProducesOneBlock)
{
    auto input = direct();
    input.mGuardActive = true;
    input.mGuardStartStep = 80;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::Block);
    EXPECT_FLOAT_EQ(result.mDamageScale, 0.0f);
    EXPECT_GT(result.mRedirectScale, 0.0f);
    record("block", result);
}

TEST(RagdollCorePhysicalDefenseTest, shallowContactProducesOneReducedHit)
{
    auto input = direct();
    input.mRelativeNormalSpeed = 2.0f;
    input.mRelativeSpeed = 10.0f;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::Hit);
    EXPECT_EQ(result.mDisposition, RagdollCore::PhysicalContactDisposition::Glancing);
    EXPECT_GT(result.mDamageScale, 0.0f);
    EXPECT_LT(result.mDamageScale, 1.0f);
    EXPECT_GT(result.mImpulseScale, 0.0f);
    EXPECT_LT(result.mImpulseScale, 1.0f);
    record("glancing", result);
}

TEST(RagdollCorePhysicalDefenseTest, newlyRaisedGuardProducesOneParry)
{
    auto input = direct();
    input.mGuardActive = true;
    input.mGuardStartStep = 94;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::Parry);
    EXPECT_FLOAT_EQ(result.mDamageScale, 0.0f);
    EXPECT_GT(result.mRedirectScale, 0.0f);
    record("timed_parry", result);
}

TEST(RagdollCorePhysicalDefenseTest, thePlayersParryWindowIsTheWiderOne)
{
    // A guard 12 steps old (0.2 s): a block in an NPC's window, a parry in the player's.
    auto input = direct();
    input.mGuardActive = true;
    input.mGuardStartStep = 88;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input).mOutcome, RagdollCore::PhysicalDefenseOutcome::Block);
    RagdollCore::PhysicalDefenseProfile player;
    player.mParryWindowSteps = RagdollCore::sPlayerParryWindowSteps;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input, player).mOutcome, RagdollCore::PhysicalDefenseOutcome::Parry);
    // One step later it is a block for both.
    input.mGuardStartStep = 87;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input, player).mOutcome, RagdollCore::PhysicalDefenseOutcome::Block);
}

TEST(RagdollCorePhysicalDefenseTest, lateGuardProducesOneHit)
{
    auto input = direct();
    input.mGuardActive = true;
    input.mGuardStartStep = 20;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::Hit);
    record("late_parry", result);
}

TEST(RagdollCorePhysicalDefenseTest, restProducesNoOutcome)
{
    auto input = direct();
    input.mRelativeNormalSpeed = 0.25f;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::None);
    EXPECT_EQ(result.mDisposition, RagdollCore::PhysicalContactDisposition::Rest);
    record("rest", result);
}

TEST(RagdollCorePhysicalDefenseTest, friendlyContactProducesNoOutcome)
{
    auto input = direct();
    input.mFriendlyContact = true;
    const auto result = RagdollCore::classifyPhysicalDefense(input);
    EXPECT_EQ(result.mOutcome, RagdollCore::PhysicalDefenseOutcome::None);
    EXPECT_EQ(result.mDisposition, RagdollCore::PhysicalContactDisposition::Friendly);
    record("friendly", result);
}

TEST(RagdollCorePhysicalDefenseTest, uncoveredAndInvalidGuardsCannotDefend)
{
    auto behind = direct();
    behind.mGuardActive = true;
    behind.mGuardStartStep = 95;
    behind.mGuardFacingAlignment = -1.0f;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(behind).mOutcome,
        RagdollCore::PhysicalDefenseOutcome::Hit);

    auto future = direct();
    future.mGuardActive = true;
    future.mGuardStartStep = 101;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(future).mOutcome,
        RagdollCore::PhysicalDefenseOutcome::Hit);

    auto invalid = direct();
    invalid.mRelativeSpeed = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(RagdollCore::classifyPhysicalDefense(invalid).emitsOutcome());
}

TEST(RagdollCorePhysicalDefenseTest, aHeldGuardKeepsBlockingWhatItCovers)
{
    // A guard raised at step 0, the blow at step 600 (10 s later).
    RagdollCore::PhysicalDefenseInput input = direct(600);
    input.mGuardActive = true;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input).mOutcome, RagdollCore::PhysicalDefenseOutcome::Hit);
    RagdollCore::PhysicalDefenseProfile held;
    held.mHeldGuardBlocks = true;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input, held).mOutcome, RagdollCore::PhysicalDefenseOutcome::Block);
    // Still only in front of it.
    input.mGuardFacingAlignment = 0.2f;
    EXPECT_EQ(RagdollCore::classifyPhysicalDefense(input, held).mOutcome, RagdollCore::PhysicalDefenseOutcome::Hit);
}

TEST(RagdollCorePhysicalDefenseTest, shieldSteerOrbitsAndRollsContinuouslyAroundBody)
{
    const auto center = RagdollCore::computeShieldSteerPose(0.0f, 0.0f);
    const auto left = RagdollCore::computeShieldSteerPose(-1.0f, 0.0f);
    const auto right = RagdollCore::computeShieldSteerPose(1.0f, 0.0f);
    const auto high = RagdollCore::computeShieldSteerPose(0.0f, 1.0f);
    const auto low = RagdollCore::computeShieldSteerPose(0.0f, -1.0f);

    // Sweeping left-to-right covers the front arc without flinging the arm
    // sideways behind the shoulder into an airplane-wing / ARM_BEHIND pose.
    EXPECT_LT(left.mHandRight, -0.05f);
    EXPECT_GT(left.mHandRight, -0.25f);
    EXPECT_GT(center.mHandRight, 0.20f);
    EXPECT_GT(right.mHandRight, 0.40f);
    EXPECT_GE(left.mHandForward, 0.40f);
    EXPECT_GE(right.mHandForward, 0.40f);
    EXPECT_LT(left.mHandForward, center.mHandForward);
    EXPECT_LT(right.mHandForward, center.mHandForward);
    EXPECT_LT(left.mShieldAzimuth, -0.60f);
    EXPECT_NEAR(center.mShieldAzimuth, 0.0f, 1e-5f);
    EXPECT_GT(right.mShieldAzimuth, 0.60f);
    EXPECT_LT(left.mSpineTwist, 0.0f);
    EXPECT_GT(right.mSpineTwist, 0.0f);

    // High and low stay within realistic defensive height (never overhead umbrella)
    // and keep the elbow pole strongly downward so the strapped shield stays upright.
    EXPECT_LT(low.mHandUp, -0.20f);
    EXPECT_GT(high.mHandUp, 0.05f);
    EXPECT_LE(high.mHandUp, 0.14f);
    EXPECT_LT(low.mShieldElevation, -0.25f);
    EXPECT_GT(high.mShieldElevation, 0.30f);
    EXPECT_GT(high.mPoleForward, low.mPoleForward);
    EXPECT_LT(high.mPoleUp, -0.80f);
    EXPECT_LT(low.mPoleUp, -0.85f);

    // Every angle around the 360-degree circle stays anatomically reachable,
    // in front of the body, with a normalized, continuous downward elbow pole.
    RagdollCore::ShieldSteerPose prev = RagdollCore::computeShieldSteerPose(1.0f, 0.0f);
    for (int step = 1; step <= 64; ++step)
    {
        const float angle = (2.0f * 3.14159265f * static_cast<float>(step)) / 64.0f;
        const auto cur = RagdollCore::computeShieldSteerPose(std::cos(angle), std::sin(angle));
        const float reach = std::sqrt(
            cur.mHandRight * cur.mHandRight + cur.mHandForward * cur.mHandForward + cur.mHandUp * cur.mHandUp);
        const float poleNorm = std::sqrt(
            cur.mPoleRight * cur.mPoleRight + cur.mPoleForward * cur.mPoleForward + cur.mPoleUp * cur.mPoleUp);
        EXPECT_GE(reach, 0.44f);
        EXPECT_LE(reach, 0.76f);
        EXPECT_GE(cur.mHandForward, 0.40f);
        EXPECT_LT(cur.mPoleUp, -0.75f);
        EXPECT_NEAR(poleNorm, 1.0f, 1e-4f);
        const float poleStep = std::sqrt((cur.mPoleRight - prev.mPoleRight) * (cur.mPoleRight - prev.mPoleRight)
            + (cur.mPoleForward - prev.mPoleForward) * (cur.mPoleForward - prev.mPoleForward)
            + (cur.mPoleUp - prev.mPoleUp) * (cur.mPoleUp - prev.mPoleUp));
        EXPECT_LT(poleStep, 0.25f);
        prev = cur;
    }
}
