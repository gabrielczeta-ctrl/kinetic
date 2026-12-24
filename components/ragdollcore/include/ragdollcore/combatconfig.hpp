#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_COMBATCONFIG_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_COMBATCONFIG_HPP

#include <string>
#include <string_view>
#include <vector>

namespace RagdollCore
{
    // Phase 4b: Strongly-typed, hot-reloadable combat configuration schema
    // replacing opaque positional CSV strings with self-documenting
    // [section] + key = value syntax (config/kinetic_combat.cfg).
    struct KineticCombatConfig
    {
        // [impulses]
        float mReactionPushScale = 1.35f;
        float mReactionPushCap = 580.0f;
        float mVisualReactionScale = 1.0f;

        // [blade_bind]
        float mMinBindApproachSpeed = 165.0f;
        float mMinBindSeconds = 0.08f;
        float mMaxBindSeconds = 0.195f;
        float mMaxGuardInwardYield = 8.5f;

        // [lunges]
        float mShortReachLunge = 12.0f;
        float mFistLunge = 14.0f;
        float mBladeLunge = 16.0f;

        // [endgame]
        float mKneelHpThreshold = 0.16f;
        float mKneelHoldSeconds = 1.45f;
        float mBrutalLaunchCarryCap = 68.0f;
        bool mPhysicalDeathEnabled = true;
        float mPhysicalDeathMaxSeconds = 1.4f;

        // [audio]
        bool mHitSoundsEnabled = true;
        bool mGuardHitSoundEnabled = true;

        // [hand_to_hand]
        float mFistTapSeconds = 0.15f;
        float mFistChargeSeconds = 0.27f;
        float mFistComboSpeedScale = 1.0f;
        float mFistLungeScale = 1.0f;
        float mFistCounterDamageMult = 1.35f;
        float mFistKoFatigueCushion = 8.5f;
        float mFistDriveHz = 9.5f;
        float mFistDriveG = 24.0f;
    };

    struct ParsedKineticCombatConfig
    {
        KineticCombatConfig mConfig{};
        std::size_t mAppliedKeys = 0;
        std::vector<std::string> mWarnings;
    };

    ParsedKineticCombatConfig parseKineticCombatConfig(std::string_view text);

    // Generates a commented reference template (all lines commented with '#'
    // by default so auto-creating the file never clobbers CLI/env defaults
    // until a user uncomments or edits a setting).
    std::string formatDefaultKineticCombatConfigTemplate(const KineticCombatConfig& defaults = {});

    // Serializes active uncommented [section] + key = value text for round-trip tests.
    std::string serializeKineticCombatConfig(const KineticCombatConfig& cfg);

    // Pushes typed config values into the live Tuning overrides (applied on
    // the next refreshTuning() tick) and updates activeKineticCombatConfig().
    void applyKineticCombatConfigOverrides(const KineticCombatConfig& cfg);

    const KineticCombatConfig& activeKineticCombatConfig() noexcept;
}

#endif
