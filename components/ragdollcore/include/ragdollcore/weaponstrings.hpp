#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_WEAPONSTRINGS_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_WEAPONSTRINGS_HPP

#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec3.h>

#include <array>
#include <cstdint>
#include <string_view>

namespace RagdollCore
{
    // Phase 3: Physics-owned learnable multi-hit weapon strings per weapon
    // archetype and footwork-coupled strike lunge intent.
    enum class WeaponArchetype : std::uint8_t
    {
        SwordAndShield,
        OneHandBlade,
        BluntOneHand,
        Greatsword,
        HeavyAxeOrHammer,
        SpearOrStaff,
        ShortBlade,
        Unarmed,
    };

    std::string_view weaponArchetypeName(WeaponArchetype archetype) noexcept;

    struct WeaponArchetypeTraits
    {
        bool mTwoHanded = false;
        bool mHeavyAxeOrHammer = false;
        bool mSpear = false;
        bool mShortBlade = false;
        bool mBlunt = false;
        bool mHasShield = false;
        bool mUnarmed = false;
    };

    WeaponArchetype classifyWeaponArchetype(const WeaponArchetypeTraits& traits) noexcept;

    struct WeaponStringStep
    {
        float mWheelAngle = 1.5707963f; // radians on 8-way cut wheel
        float mMinWindSeconds = 0.30f; // readable physical windup
        float mLungeSpeed = 65.0f; // u/s committed step-in speed
        const char* mAttackType = "chop"; // "chop", "slash", "thrust"
    };

    struct WeaponString
    {
        const char* mName = "default";
        int mLength = 3;
        std::array<WeaponStringStep, 3> mSteps{};
    };

    // Deterministic learnable string selection per fighter + exchange cycle.
    const WeaponString& selectWeaponString(
        WeaponArchetype archetype, std::uint32_t fighterKey, std::uint32_t exchangeIndex) noexcept;

    WeaponStringStep weaponStringStepAt(const WeaponString& seq, int stepIndex) noexcept;

    // Maps an 8-way cut wheel angle (radians) to the Morrowind attack type
    // ("chop", "slash", "thrust") paid for that cut.
    std::string_view weaponAttackTypeForAngle(float wheelAngle) noexcept;

    // Stateful per-fighter weapon-string tracker: selects a string once at each
    // exchange opener, keeps that same string through all follow-up steps
    // (whether wheel auto-combos or AI follow-up clicks), visits all four
    // strings across exchanges, and never repeats the same string twice running.
    struct WeaponStringTracker
    {
        bool mActive = false;
        WeaponArchetype mArchetype = WeaponArchetype::OneHandBlade;
        std::uint32_t mFighterKey = 0;
        std::uint32_t mExchangeIndex = 0;
        std::uint32_t mActiveStringIndex = 0;
        int mStepIndex = 0;

        const WeaponString& next(
            WeaponArchetype archetype, std::uint32_t fighterKey, bool opener, WeaponStringStep& stepOut) noexcept;
    };

    struct StrikeLungeInput
    {
        WeaponArchetype mArchetype = WeaponArchetype::OneHandBlade;
        float mWheelAngle = 1.5707963f;
        float mWindProgress = 0.0f; // 0..1
        float mCutProgress = 0.0f; // 0..1
        bool mInWind = false;
        bool mInCut = false;
        float mDistanceToFoe = 90.0f; // u (horizontal)
        float mWeaponReach = 70.0f; // u
        JPH::Vec3 mForward = JPH::Vec3::sAxisY();
        JPH::Vec3 mRight = JPH::Vec3::sAxisX();
    };

    // Computes horizontal desired lunge velocity (u/s) to feed Footfall / BAL3
    // during late wind-up and active cut so fighters step into heavy strikes.
    JPH::Vec3 computeStrikeLungeVelocity(const StrikeLungeInput& input) noexcept;
}

#endif
