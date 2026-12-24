#ifndef OPENMW_MWPHYSICS_JOLTLAYERS_H
#define OPENMW_MWPHYSICS_JOLTLAYERS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>

namespace MWPhysics
{
    // Layer that objects can be in, determines which other objects it can collide with
    // JPH::ObjectLayer is either uint16 or uint32 depending on JPH_OBJECT_LAYER_BITS
    namespace Layers
    {
        // Any static mesh (floors, walls, rocks etc)
        static constexpr JPH::ObjectLayer WORLD = 1 << 0;

        // Static geometry doors that animate
        static constexpr JPH::ObjectLayer DOOR = 1 << 1;

        // Any moving actors (player, NPCs, creatures)
        static constexpr JPH::ObjectLayer ACTOR = 1 << 2;

        // Static terrain collider
        static constexpr JPH::ObjectLayer HEIGHTMAP = 1 << 3;

        // A dynamic, moving projectile (magic bolt, arrows, bolts, throwing stars etc)
        static constexpr JPH::ObjectLayer PROJECTILE = 1 << 4;

        // Water body, detection primarily used for water walking
        static constexpr JPH::ObjectLayer WATER = 1 << 5;

        // Only camera collision checks pass for these objects
        static constexpr JPH::ObjectLayer CAMERA_ONLY = 1 << 6;

        // Only visual collision checks pass for these objects
        static constexpr JPH::ObjectLayer VISUAL_ONLY = 1 << 7;

        // Dynamic objects in the world, i.e sweet roll
        static constexpr JPH::ObjectLayer DYNAMIC_WORLD = 1 << 8;

        // Debris collides only with WORLD/HEIGHTMAP, useful for corpses and effects
        static constexpr JPH::ObjectLayer DEBRIS = 1 << 9;

        // Sensors only collide with DYNAMIC_WORLD objects
        static constexpr JPH::ObjectLayer SENSOR = 1 << 10;

        // A POWERED ragdoll: a body under active control that is expected to
        // hit things. Corpses stay on DEBRIS, which by design touches nothing
        // but the ground - correct for a body flopping in a corner, and the
        // reason a swung arm passed straight through its target. This layer
        // exists so two fighters can reach each other without every corpse in
        // the cell becoming a physics obstacle.
        static constexpr JPH::ObjectLayer RAGDOLL = 1 << 11;

        // The actor capsule of a POWERED kinematic-root body. It keeps the
        // ordinary world collision (stairs, slopes, walls) but does not collide
        // with other actor capsules, so powered bodies interact through their
        // physical limbs and can stumble into each other. Unpowered actors keep
        // the ordinary ACTOR capsule, and queries that look for actors include
        // this layer where they mean "a body that is present".
        static constexpr JPH::ObjectLayer POWERED_ACTOR = 1 << 12;

        // Passive corpse ragdoll bodies. Separated from DEBRIS (where dead
        // actors' disabled standing capsules live) so living ragdolls never
        // hit an invisible standing cylinder over a corpse, while weapons and
        // striking fists can still physically hit the corpse limbs on the floor.
        static constexpr JPH::ObjectLayer CORPSE_RAGDOLL = 1 << 13;
    }

    enum CollisionMask
    {
        CollisionMask_Default = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR,
        CollisionMask_AnyPhysical
        = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR | Layers::PROJECTILE | Layers::WATER
            | Layers::POWERED_ACTOR,
    };

    // Broadphase layers
    namespace BroadPhaseLayers
    {
        constexpr static JPH::BroadPhaseLayer WORLD{ 0 };
        constexpr static JPH::BroadPhaseLayer MOVING{ 1 };
        constexpr static JPH::BroadPhaseLayer DEBRIS{ 2 };
        constexpr static JPH::BroadPhaseLayer SENSOR{ 3 };
        constexpr static unsigned int NUM_LAYERS{ 4 };
    }

    // BroadPhaseLayerInterface implementation
    class JoltBPLayerInterface final : public JPH::BroadPhaseLayerInterface
    {
    public:
        JoltBPLayerInterface() {}

        virtual unsigned int GetNumBroadPhaseLayers() const override { return BroadPhaseLayers::NUM_LAYERS; }

        // Converts an object layer into broadphase layer
        virtual JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override
        {
            switch (inLayer)
            {
                case Layers::SENSOR:
                    return BroadPhaseLayers::SENSOR;
                case Layers::DEBRIS:
                case Layers::CORPSE_RAGDOLL:
                    return BroadPhaseLayers::DEBRIS;
                case Layers::ACTOR:
                case Layers::PROJECTILE:
                case Layers::RAGDOLL:
                case Layers::POWERED_ACTOR:
                    return BroadPhaseLayers::MOVING;
            }
            return BroadPhaseLayers::WORLD;
        }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
        virtual const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override
        {
            switch ((JPH::BroadPhaseLayer::Type)inLayer)
            {
                // case (JPH::BroadPhaseLayer::Type)BroadPhaseLayers::WORLD:    return "WORLD";
                // case (JPH::BroadPhaseLayer::Type)BroadPhaseLayers::DYNAMIC_WORLD:        return "DYNAMIC_WORLD";
                // case (JPH::BroadPhaseLayer::Type)BroadPhaseLayers::DEBRIS:        return "DEBRIS";
                // case (JPH::BroadPhaseLayer::Type)BroadPhaseLayers::SENSOR:        return "SENSOR";
                // case (JPH::BroadPhaseLayer::Type)BroadPhaseLayers::UNUSED:        return "UNUSED";
                default:
                    return "INVALID";
            }
        }
#endif
    };

    // This class defines a ObjectVsBroadPhaseLayerFilter::ShouldCollide function that checks if an ObjectLayer collides
    // with objects that reside in a particular BroadPhaseLayer. ObjectLayers can collide with as many BroadPhaseLayers
    // as needed, so it is possible for a collision query to visit multiple broad phase trees.
    class JoltObjectVsBroadPhaseLayerFilter : public JPH::ObjectVsBroadPhaseLayerFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer objectLayer, JPH::BroadPhaseLayer broadPhaseLayer) const override
        {
            switch (objectLayer)
            {
                case Layers::WORLD:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING;
                case Layers::ACTOR:
                case Layers::PROJECTILE:
                case Layers::POWERED_ACTOR:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING
                        || broadPhaseLayer == BroadPhaseLayers::SENSOR || broadPhaseLayer == BroadPhaseLayers::DEBRIS;
                case Layers::DOOR:
                    return broadPhaseLayer == BroadPhaseLayers::DEBRIS || broadPhaseLayer == BroadPhaseLayers::MOVING;
                case Layers::DEBRIS:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD;
                case Layers::CORPSE_RAGDOLL:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING;
                case Layers::RAGDOLL:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING
                        || broadPhaseLayer == BroadPhaseLayers::DEBRIS;
                case Layers::SENSOR:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING || broadPhaseLayer == BroadPhaseLayers::SENSOR;
                default:
                    return false;
            }
        }
    };

    // This class defines a ObjectLayerPairFilter::ShouldCollide function that checks if an ObjectLayer collides with
    // another ObjectLayer.
    class JoltObjectLayerPairFilter : public JPH::ObjectLayerPairFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override
        {
            // NOTE: This doesn't filter against actor/object collison masks, for that we use body filters and/or
            // contact validation callbacks Rather this is a high level group->group check
            switch (inObject1)
            {
                // Static layers should collide with dynamic layers
                case Layers::DOOR:
                case Layers::WORLD:
                case Layers::WATER:
                case Layers::HEIGHTMAP:
                    return inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::ACTOR
                        || inObject2 == Layers::PROJECTILE || inObject2 == Layers::DEBRIS
                        || inObject2 == Layers::CORPSE_RAGDOLL || inObject2 == Layers::RAGDOLL
                        || inObject2 == Layers::POWERED_ACTOR;

                // Any dynamic/moving layers should collide with all static geometry, sensors and other dynamics
                case Layers::DYNAMIC_WORLD:
                case Layers::ACTOR:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP || inObject2 == Layers::DOOR
                        || inObject2 == Layers::WATER || inObject2 == Layers::ACTOR || inObject2 == Layers::PROJECTILE
                        || inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::SENSOR;

                case Layers::PROJECTILE:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP || inObject2 == Layers::DOOR
                        || inObject2 == Layers::WATER || inObject2 == Layers::ACTOR || inObject2 == Layers::PROJECTILE
                        || inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::SENSOR
                        || inObject2 == Layers::RAGDOLL || inObject2 == Layers::CORPSE_RAGDOLL;

                // A powered actor's capsule: world collision and a mutual
                // capsule so two powered bodies cannot interpenetrate (the
                // limbs push through and the whole ragdoll spins when the
                // stand-ins overlap). Projectiles collide directly with the
                // powered actor's physical RAGDOLL limbs and shield instead.
                case Layers::POWERED_ACTOR:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP
                        || inObject2 == Layers::DOOR || inObject2 == Layers::WATER
                        || inObject2 == Layers::POWERED_ACTOR;

                // Sensors should collide with other sensors, actors and projectiles (not dynamic objects)
                case Layers::SENSOR:
                    return inObject2 == Layers::SENSOR || inObject2 == Layers::PROJECTILE || inObject2 == Layers::ACTOR;

                // Debris (including disabled dead-actor capsules) collides ONLY
                // with static world geometry — never with living ragdolls or projectiles.
                case Layers::DEBRIS:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP;

                // Passive corpse ragdoll limbs collide with world, projectiles,
                // and (filtered in OnContactValidate to weapons/fists) active ragdolls.
                case Layers::CORPSE_RAGDOLL:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP
                        || inObject2 == Layers::RAGDOLL || inObject2 == Layers::PROJECTILE;

                // A powered ragdoll stands on the world and can reach other
                // powered ragdolls. Deliberately NOT actor capsules or DEBRIS
                // (disabled corpse capsules): only CORPSE_RAGDOLL (weapons/fists).
                case Layers::RAGDOLL:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP
                        || inObject2 == Layers::DOOR || inObject2 == Layers::RAGDOLL
                        || inObject2 == Layers::PROJECTILE || inObject2 == Layers::CORPSE_RAGDOLL;

                default:
                    return false;
            }
        }
    };
}

#endif
