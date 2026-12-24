#include <ragdollcore/combatconfig.hpp>
#include <ragdollcore/tuning.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    TEST(CombatConfigTest, DefaultTemplateHasZeroActiveOverridesUntilUncommented)
    {
        const std::string tmpl = formatDefaultKineticCombatConfigTemplate();
        const ParsedKineticCombatConfig parsed = parseKineticCombatConfig(tmpl);
        EXPECT_EQ(parsed.mAppliedKeys, 0u);
        EXPECT_TRUE(parsed.mWarnings.empty());
        EXPECT_LE(parsed.mConfig.mFistCounterDamageMult, 1.36f);
        EXPECT_GE(parsed.mConfig.mFistKoFatigueCushion, 6.0f);
        EXPECT_LE(parsed.mConfig.mFistKoFatigueCushion, 10.0f);
    }

    TEST(CombatConfigTest, RoundTripsSectionsClampsRangesAndReportsUnknownKeys)
    {
        KineticCombatConfig custom;
        custom.mReactionPushScale = 1.65f;
        custom.mReactionPushCap = 720.0f;
        custom.mBladeLunge = 22.0f;
        custom.mKneelHoldSeconds = 1.80f;
        custom.mBrutalLaunchCarryCap = 85.0f;
        custom.mHitSoundsEnabled = true;
        custom.mGuardHitSoundEnabled = false;
        custom.mFistTapSeconds = 0.14f;
        custom.mFistChargeSeconds = 0.25f;
        custom.mFistComboSpeedScale = 1.15f;
        custom.mFistLungeScale = 1.25f;
        custom.mFistCounterDamageMult = 1.60f;
        custom.mFistKoFatigueCushion = 24.0f;
        custom.mFistDriveHz = 10.5f;
        custom.mFistDriveG = 28.0f;

        const std::string text = serializeKineticCombatConfig(custom);
        const ParsedKineticCombatConfig parsed = parseKineticCombatConfig(text);
        EXPECT_TRUE(parsed.mWarnings.empty());
        EXPECT_GT(parsed.mAppliedKeys, 18u);
        EXPECT_NEAR(parsed.mConfig.mReactionPushScale, 1.65f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mReactionPushCap, 720.0f, 1e-3f);
        EXPECT_NEAR(parsed.mConfig.mBladeLunge, 22.0f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mKneelHoldSeconds, 1.80f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mBrutalLaunchCarryCap, 85.0f, 1e-4f);
        EXPECT_TRUE(parsed.mConfig.mHitSoundsEnabled);
        EXPECT_FALSE(parsed.mConfig.mGuardHitSoundEnabled);
        EXPECT_NEAR(parsed.mConfig.mFistTapSeconds, 0.14f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mFistChargeSeconds, 0.25f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mFistComboSpeedScale, 1.15f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mFistLungeScale, 1.25f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mFistCounterDamageMult, 1.60f, 1e-4f);
        EXPECT_NEAR(parsed.mConfig.mFistKoFatigueCushion, 24.0f, 1e-3f);
        EXPECT_NEAR(parsed.mConfig.mFistDriveHz, 10.5f, 1e-3f);
        EXPECT_NEAR(parsed.mConfig.mFistDriveG, 28.0f, 1e-3f);

        const ParsedKineticCombatConfig bad = parseKineticCombatConfig("[impulses]\nunknown_knob = 42\n");
        EXPECT_EQ(bad.mAppliedKeys, 0u);
        EXPECT_EQ(bad.mWarnings.size(), 1u);
    }

    TEST(CombatConfigTest, AppliesLiveTuningOverridesCleanly)
    {
        KineticCombatConfig custom;
        custom.mReactionPushScale = 1.50f;
        custom.mReactionPushCap = 640.0f;
        custom.mFistDriveHz = 10.5f;
        custom.mFistDriveG = 28.0f;
        applyKineticCombatConfigOverrides(custom);
        refreshTuning();
        ASSERT_NE(tuningText("OPENMW_RAGDOLL_REACTION_V2_PUSH"), nullptr);
        EXPECT_STREQ(tuningText("OPENMW_RAGDOLL_REACTION_V2_PUSH"), "1.5,640");
        ASSERT_NE(tuningText("OPENMW_RAGDOLL_K2_FIST_DRIVE"), nullptr);
        EXPECT_STREQ(tuningText("OPENMW_RAGDOLL_K2_FIST_DRIVE"), "10.5,28");

        // Restore defaults cleanly so subsequent tests see untouched environment.
        applyKineticCombatConfigOverrides(KineticCombatConfig{});
        setTuningOverride("OPENMW_RAGDOLL_REACTION_V2_PUSH", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_REACTION_V2_VIS", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_HSC_LUNGE", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_DEATH_PHYSICAL", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_HIT_SOUNDS", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_GUARD_HIT_SOUND", std::nullopt);
        setTuningOverride("OPENMW_RAGDOLL_K2_FIST_DRIVE", std::nullopt);
        refreshTuning();
    }
}
