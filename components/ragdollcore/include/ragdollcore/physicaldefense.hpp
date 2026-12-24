#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_PHYSICALDEFENSE_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_PHYSICALDEFENSE_H

#include <cstdint>
#include <string_view>

namespace RagdollCore
{
    enum class PhysicalDefenseOutcome
    {
        None,
        Hit,
        Block,
        Parry,
    };

    enum class PhysicalContactDisposition
    {
        Invalid,
        Rest,
        Friendly,
        Glancing,
        Direct,
    };

    // The parry window: a contact this many physics steps (60 a second) or
    // fewer after the guard rose is a parry, and the clash table's active
    // parry. An NPC's is 0.15 s - its timed parry rises a tuned lead before
    // the blade (AI_PARRY). The player's is 0.2 s (user 11-24: "lets widen
    // the window"): the guard takes 0.12 s to rise, which left 0.03 s of the
    // 0.15 with the blade in its place.
    inline constexpr std::uint64_t sParryWindowSteps = 9;
    inline constexpr std::uint64_t sPlayerParryWindowSteps = 12;

    struct PhysicalDefenseProfile final
    {
        float mMinimumNormalSpeed = 1.0f;
        float mMaximumGlancingAlignment = 0.35f;
        float mMinimumGuardFacingAlignment = 0.5f;
        std::uint64_t mParryWindowSteps = sParryWindowSteps;
        std::uint64_t mBlockWindowSteps = 36;
        // A guard held past the block window still blocks what it covers (the
        // right-click guard is held for seconds; the window was for the NPC's
        // per-swing raise). Off = the window only.
        bool mHeldGuardBlocks = false;
        float mGlancingDamageScale = 0.25f;
        float mGlancingImpulseScale = 0.35f;
        float mBlockRedirectScale = 0.35f;
        float mParryRedirectScale = 0.65f;
    };

    struct PhysicalDefenseInput final
    {
        bool mContactValid = false;
        bool mFriendlyContact = false;
        bool mGuardActive = false;
        std::uint64_t mContactStep = 0;
        std::uint64_t mGuardStartStep = 0;
        float mRelativeNormalSpeed = 0.0f;
        float mRelativeSpeed = 0.0f;
        // One means the attacker is directly in front of the defender, zero
        // means perpendicular and negative means behind the guard.
        float mGuardFacingAlignment = -1.0f;
    };

    struct PhysicalDefenseResult final
    {
        PhysicalDefenseOutcome mOutcome = PhysicalDefenseOutcome::None;
        PhysicalContactDisposition mDisposition = PhysicalContactDisposition::Invalid;
        float mApproachAlignment = 0.0f;
        float mGuardFacingAlignment = -1.0f;
        float mDamageScale = 0.0f;
        float mImpulseScale = 0.0f;
        float mRedirectScale = 0.0f;

        bool emitsOutcome() const noexcept { return mOutcome != PhysicalDefenseOutcome::None; }
    };

    // Classifies one already de-duplicated physical weapon contact. Rest and
    // friendly controls emit no combat outcome. Every other valid contact
    // emits exactly one hit, block, or parry for downstream combat logic.
    PhysicalDefenseResult classifyPhysicalDefense(const PhysicalDefenseInput& input,
        const PhysicalDefenseProfile& profile = {}) noexcept;

    std::string_view physicalDefenseOutcomeName(PhysicalDefenseOutcome outcome) noexcept;
    std::string_view physicalContactDispositionName(PhysicalContactDisposition disposition) noexcept;

    // Continuous RMB shield steering & roll around the body: maps unit-disk
    // mouse steer (steerRight in [-1, 1], steerUp in [-1, 1]) to a wrap-around
    // left-hand target (in arm-length units from the left shoulder), a forearm
    // roll pole (unit vector in actor right/forward/up frame) that angles the
    // strapped shield face, the shield's outward normal angles, and a subtle
    // upper-spine brace turn/roll.
    struct ShieldSteerPose final
    {
        float mHandRight = 0.28f;
        float mHandForward = 0.56f;
        float mHandUp = 0.03f;
        float mPoleRight = -0.226f;
        float mPoleForward = 0.0f;
        float mPoleUp = -0.974f;
        float mShieldAzimuth = 0.0f;
        float mShieldElevation = 0.0f;
        float mSpineTwist = 0.0f;
        float mSpineRoll = 0.0f;
    };

    ShieldSteerPose computeShieldSteerPose(float steerRight, float steerUp) noexcept;
}

#endif
