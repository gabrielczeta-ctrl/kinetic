#ifndef OPENMW_MWPHYSICS_KINETICCOMBATGLUE_HPP
#define OPENMW_MWPHYSICS_KINETICCOMBATGLUE_HPP

#include <ragdollcore/anatomy.hpp>
#include <ragdollcore/contactoutcome.hpp>
#include <ragdollcore/wound.hpp>

#include <cstdint>
#include <optional>

namespace MWWorld
{
    class Ptr;
    struct LiveCellRefBase;
}

namespace MWPhysics
{
    enum class WorldImpactMaterial : std::uint8_t
    {
        Stone,
        Wood,
        Metal,
        Clutter
    };

    struct ClassifiedWorldImpact
    {
        WorldImpactMaterial mMaterial = WorldImpactMaterial::Stone;
        const MWWorld::LiveCellRefBase* mHitRef = nullptr;
    };

    ClassifiedWorldImpact classifyWorldImpactMaterial(const MWWorld::Ptr& objPtr);

    struct LayeredHitAudioInput
    {
        bool mUnarmedStrike = false;
        bool mHeavyFist = false;
        bool mBlunt = false;
        bool mPoint = false;
        float mArmor = 0.0f;
        float mFinalDamage = 0.0f;
        float mEffectiveApproach = 0.0f;
        RagdollCore::AnatomicalRegion mTargetRegion = RagdollCore::AnatomicalRegion::Chest;
        std::optional<RagdollCore::BodyContactResult> mBodyOutcome;
        bool mMissedRollGlance = false;
    };

    void playLayeredPhysicalHitAudio(const MWWorld::Ptr& victim, const LayeredHitAudioInput& input);

    // Polls config/kinetic_combat.cfg every ~0.5 s for live hot-reload (and
    // writes the self-documenting reference template if absent).
    void pollKineticCombatConfig(float dt);
}

#endif
