#include <gtest/gtest.h>

#include <ragdollcore/impactdamage.hpp>
#include <ragdollcore/swingstats.hpp>

// Each formula pinned to the numbers the engine sites produced before they
// moved here (overnight item 9, 2026-11-24): behaviour must not change.

TEST(RagdollCoreSwingStatsTest, attackTermIsMorrowindsWithoutTheVictim)
{
    // 50 + 40/5 + 40/10 = 62, x 1.25 = 77.5, + 10 - 5.
    EXPECT_FLOAT_EQ(RagdollCore::attackTerm(50.0f, 40.0f, 40.0f, 1.25f, 10.0f, 5.0f), 82.5f);
    // The fatigue term scales skill and attributes, not the magic.
    EXPECT_FLOAT_EQ(RagdollCore::attackTerm(30.0f, 50.0f, 50.0f, 0.5f, 20.0f, 0.0f), 42.5f);
    EXPECT_FLOAT_EQ(RagdollCore::weaponControl(RagdollCore::attackTerm(100.0f, 100.0f, 100.0f, 1.0f, 0.0f, 0.0f)), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::weaponControl(RagdollCore::attackTerm(5.0f, 30.0f, 40.0f, 1.0f, 0.0f, 0.0f)), 0.2f);
    EXPECT_FLOAT_EQ(RagdollCore::weaponControl(82.5f), 0.825f);
}

TEST(RagdollCoreSwingStatsTest, fatigueRatioAndTiredSwing)
{
    EXPECT_FLOAT_EQ(RagdollCore::fatigueRatio(150.0f, 300.0f), 0.5f);
    EXPECT_FLOAT_EQ(RagdollCore::fatigueRatio(400.0f, 300.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::fatigueRatio(-10.0f, 300.0f), 0.0f);
    EXPECT_FLOAT_EQ(RagdollCore::fatigueRatio(10.0f, 0.0f), 1.0f);
    // Above half fatigue no loss; under it linearly to the floor (0.6) at empty.
    EXPECT_FLOAT_EQ(RagdollCore::tiredSwingScale(0.7f, 0.6f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::tiredSwingScale(0.5f, 0.6f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::tiredSwingScale(0.25f, 0.6f), 0.8f);
    EXPECT_FLOAT_EQ(RagdollCore::tiredSwingScale(0.0f, 0.6f), 0.6f);
    EXPECT_FLOAT_EQ(RagdollCore::tiredSwingScale(-1.0f, 0.6f), 0.6f);
}

TEST(RagdollCoreSwingStatsTest, strengthFactorsKeepTheirTwoClamps)
{
    EXPECT_FLOAT_EQ(RagdollCore::strengthFactor(50.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::strengthFactor(10.0f), 0.6f);
    EXPECT_FLOAT_EQ(RagdollCore::strengthFactor(100.0f), 1.5f);
    EXPECT_FLOAT_EQ(RagdollCore::strengthFactor(65.0f), 1.3f);
    // The shove caps at 1.4, not 1.5 (inconsistency kept, see the header).
    EXPECT_FLOAT_EQ(RagdollCore::shoveStrengthFactor(100.0f), 1.4f);
    EXPECT_FLOAT_EQ(RagdollCore::shoveStrengthFactor(10.0f), 0.6f);
    EXPECT_FLOAT_EQ(RagdollCore::shoveStrengthFactor(65.0f), 1.3f);
}

TEST(RagdollCoreSwingStatsTest, guardAndShieldByFatigueAndStrength)
{
    EXPECT_FLOAT_EQ(RagdollCore::clashGuardFreshness(1.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::clashGuardFreshness(0.0f), 0.5f);
    EXPECT_FLOAT_EQ(RagdollCore::clashGuardFreshness(0.4f), 0.7f);
    EXPECT_FLOAT_EQ(RagdollCore::shieldFirmnessScale(1.0f, 50.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::shieldFirmnessScale(0.0f, 50.0f), 0.4f);
    EXPECT_FLOAT_EQ(RagdollCore::shieldFirmnessScale(0.5f, 100.0f), 1.05f);
    // A fresh middling bearer holds 1050 kg u/s, as before.
    EXPECT_FLOAT_EQ(1050.0f * RagdollCore::shieldFirmnessScale(1.0f, 50.0f), 1050.0f);
}

TEST(RagdollCoreSwingStatsTest, controlShares)
{
    EXPECT_FLOAT_EQ(RagdollCore::controlInRange(0.1f), 0.2f);
    EXPECT_FLOAT_EQ(RagdollCore::controlInRange(1.3f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::controlMissing(0.6f), 0.4f);
    EXPECT_FLOAT_EQ(RagdollCore::controlMissing(0.0f), 0.8f);
    EXPECT_FLOAT_EQ(RagdollCore::controlMissing(1.0f), 0.0f);
    // The aim's wander at control 0.6: 16 degrees of the player's 40.
    EXPECT_FLOAT_EQ(RagdollCore::controlMissing(0.6f) * 40.0f, 16.0f);
    EXPECT_FLOAT_EQ(RagdollCore::knockSkillLoss(0.6f), 0.5f);
    EXPECT_FLOAT_EQ(RagdollCore::knockSkillLoss(0.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::knockSkillLoss(1.2f), 0.0f);
    EXPECT_FLOAT_EQ(RagdollCore::controlRank(0.6f), 0.5f);
    EXPECT_FLOAT_EQ(RagdollCore::controlRank(0.1f), 0.0f);
    EXPECT_FLOAT_EQ(RagdollCore::controlRank(1.0f), 1.0f);
}

TEST(RagdollCoreSwingStatsTest, dragSwingByControl)
{
    EXPECT_FLOAT_EQ(RagdollCore::dragAccelerationScale(1.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::dragAccelerationScale(0.0f), 0.68f);
    EXPECT_FLOAT_EQ(RagdollCore::dragAccelerationScale(0.5f), 0.8f);
    EXPECT_FLOAT_EQ(RagdollCore::dragTopSpeedScale(1.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::dragTopSpeedScale(0.0f), 0.76f);
    EXPECT_FLOAT_EQ(RagdollCore::dragTopSpeedScale(0.5f), 0.85f);
}

TEST(RagdollCoreSwingStatsTest, recordDefaultsAreAFreshMiddlingFullyControlledArm)
{
    const RagdollCore::SwingStats stats;
    EXPECT_FLOAT_EQ(stats.mControl, 1.0f);
    EXPECT_FLOAT_EQ(stats.mFatigue, 1.0f);
    EXPECT_FLOAT_EQ(stats.mStrength, 50.0f);
    EXPECT_FLOAT_EQ(RagdollCore::strengthFactor(stats.mStrength), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::clashGuardFreshness(stats.mFatigue), 1.0f);
}

TEST(RagdollCoreSwingStatsTest, weaponSkillCadenceScalesFromHalfAtFifteenToFullAtHundred)
{
    EXPECT_NEAR(RagdollCore::weaponSkillCadenceScale(0.0f), 0.46f, 1e-5f);
    EXPECT_LT(RagdollCore::weaponSkillCadenceScale(10.0f), 0.50f);
    EXPECT_NEAR(RagdollCore::weaponSkillCadenceScale(15.0f), 0.50f, 1e-5f);
    EXPECT_NEAR(RagdollCore::weaponSkillCadenceScale(30.0f), 0.68f, 1e-5f);
    EXPECT_GT(RagdollCore::weaponSkillCadenceScale(65.0f), 0.80f);
    EXPECT_LT(RagdollCore::weaponSkillCadenceScale(65.0f), 0.90f);
    EXPECT_FLOAT_EQ(RagdollCore::weaponSkillCadenceScale(100.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::weaponSkillCadenceScale(125.0f), 1.0f);
}

TEST(RagdollCoreSwingStatsTest, lowFatigueDragsCadenceDodgeAndAmplifiesGuardStrain)
{
    EXPECT_FLOAT_EQ(RagdollCore::fatigueCadenceScale(1.0f), 1.0f);
    EXPECT_FLOAT_EQ(RagdollCore::fatigueCadenceScale(0.45f), 1.0f);
    EXPECT_LT(RagdollCore::fatigueCadenceScale(0.20f), 0.85f);
    EXPECT_NEAR(RagdollCore::fatigueCadenceScale(0.0f), 0.62f, 1e-5f);

    EXPECT_FLOAT_EQ(RagdollCore::fatigueStrainMultiplier(0.50f), 1.0f);
    EXPECT_GT(RagdollCore::fatigueStrainMultiplier(0.20f), 1.35f);
    EXPECT_NEAR(RagdollCore::fatigueStrainMultiplier(0.0f), 1.75f, 1e-5f);

    EXPECT_FLOAT_EQ(RagdollCore::fatigueDodgeScale(0.40f), 1.0f);
    EXPECT_NEAR(RagdollCore::fatigueDodgeScale(0.0f), 0.55f, 1e-5f);
}
