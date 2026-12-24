#include "aicombat.hpp"
#include <ragdollcore/combatturn.hpp>
#include <ragdollcore/crowdroom.hpp>
#include <ragdollcore/tuning.hpp>
#include <ragdollcore/weaponstrings.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

#include <components/debug/debuglog.hpp>
#include <components/detournavigator/navigatorutils.hpp>
#include <components/esm3/aisequence.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/misc/coordinateconverter.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/pathgridutils.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwphysics/raycasting.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/esmstore.hpp"

#include "../mwbase/dialoguemanager.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "actorutil.hpp"
#include "aicombataction.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "pathgrid.hpp"
#include "steering.hpp"
#include "weapontype.hpp"

namespace
{
    float npcTurnEaseSeconds()
    {
        static const auto seconds_tuned = RagdollCore::tuned<float>([] {
            return RagdollCore::tuningNonNegativeFloat("OPENMW_RAGDOLL_K2_NPC_TURN_EASE", 0.08f);
        });
        return seconds_tuned.get();
    }

    // CROWD (user 10-09: "better AI when fighting multiple enemies, they start
    // overlapping each other because they grab the same path to approach the
    // player"; chosen: all attack, spaced). Every melee attacker writes where
    // it stands about its target each frame; each one then keeps an angle
    // from the others round that target (all of them still attack, from
    // their own sides), heads for its own point on the way in instead of the
    // target's position, and holds its cut while an ally stands in the line.
    // OPENMW_RAGDOLL_CROWD=1 (0 = each fights alone, as before).
    bool crowdEnabled()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CROWD");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    struct CrowdMember
    {
        const void* mActor = nullptr;
        osg::Vec3f mPosition;
        std::chrono::steady_clock::time_point mSeen;
        std::uint32_t mTie = 0; // its temper's tie order (CROWD variety)
    };

    struct CrowdSteer
    {
        float mStrafe = 0.0f; // toward more room round the target (actor frame, facing the target)
        float mBearing = 0.0f; // the angle round the target to head for (radians, world)
        bool mHasOthers = false;
        bool mAllyInLine = false;
        float mAllyAhead = -1.0f; // the nearest ally in line ahead, within 200 units (negative = none)
    };

    std::map<const void*, std::vector<CrowdMember>>& crowdRings()
    {
        static std::map<const void*, std::vector<CrowdMember>> rings;
        return rings;
    }

    // CROWD variety (user 11-24: "combat AI formations are too 'stiff' or
    // 'predictable'"): each fighter's duel seed and crowd temper (side,
    // spacing, how soon it re-settles, tie order) are drawn per engagement
    // from the fighter and a count of engagements, not from its pointer
    // alone, so the same guards do not replay the same fight.
    // OPENMW_RAGDOLL_CROWD_VARIETY=1 (0 = pointer seeds and order, as before).
    bool crowdVarietyEnabled()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CROWD_VARIETY");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    std::uint32_t nextEngagement()
    {
        static std::uint32_t count = 0;
        return ++count;
    }

    // `temper`: this fighter's (nullptr = no variety: pointer order, the
    // plain spacing).
    CrowdSteer stepCrowd(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const RagdollCore::CrowdTemper* temper = nullptr)
    {
        CrowdSteer result;
        const auto now = std::chrono::steady_clock::now();
        const osg::Vec3f self = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f centre = target.getRefData().getPosition().asVec3();
        auto& ring = crowdRings()[target.mRef];
        ring.erase(std::remove_if(ring.begin(), ring.end(),
                       [&](const CrowdMember& m) {
                           return m.mActor == actor.mRef || now - m.mSeen > std::chrono::milliseconds(500);
                       }),
            ring.end());
        osg::Vec2f radial(self.x() - centre.x(), self.y() - centre.y());
        const float distance = radial.length();
        const float bearing = std::atan2(radial.y(), radial.x());
        result.mBearing = bearing;
        // Room enough for each: a share of the circle, 50-110 degrees.
        int others = 0;
        for (const auto& m : ring)
            if ((m.mPosition - centre).length() < 700.0f)
                ++others;
        result.mHasOthers = others > 0;
        float push = 0.0f;
        if (others > 0 && distance > 1.0f)
        {
            const float gap = std::clamp(2.0f * osg::PIf / static_cast<float>(others + 1),
                                  osg::DegreesToRadians(50.0f), osg::DegreesToRadians(110.0f))
                * (temper ? temper->mGapScale : 1.0f);
            const osg::Vec2f toTarget = -radial / distance;
            for (const auto& m : ring)
            {
                const osg::Vec2f r(m.mPosition.x() - centre.x(), m.mPosition.y() - centre.y());
                if (r.length() > 700.0f || r.length() < 1.0f)
                    continue;
                float d = bearing - std::atan2(r.y(), r.x());
                while (d > osg::PIf)
                    d -= 2.0f * osg::PIf;
                while (d < -osg::PIf)
                    d += 2.0f * osg::PIf;
                if (std::abs(d) < gap)
                {
                    // Even with both on one line, they part: the order of
                    // their records decides which way each goes.
                    const float byOrder = actor.mRef < m.mActor ? 1.0f : -1.0f;
                    const float side = std::abs(d) > 1e-3f
                        ? (d > 0.0f ? 1.0f : -1.0f)
                        : (temper ? RagdollCore::crowdTieSide(temper->mTie, m.mTie, byOrder) : byOrder);
                    push += side * (1.0f - std::abs(d) / gap);
                }
                // An ally between it and the target, near and in the line.
                const osg::Vec2f toAlly(m.mPosition.x() - self.x(), m.mPosition.y() - self.y());
                const float allyDistance = toAlly.length();
                if (allyDistance > 1.0f && allyDistance < 200.0f && allyDistance < distance
                    && (toAlly / allyDistance) * toTarget > std::cos(osg::DegreesToRadians(35.0f)))
                {
                    if (allyDistance < 120.0f)
                        result.mAllyInLine = true;
                    if (result.mAllyAhead < 0.0f || allyDistance < result.mAllyAhead)
                        result.mAllyAhead = allyDistance;
                }
            }
            result.mBearing = bearing + std::clamp(push, -1.0f, 1.0f) * gap;
        }
        // Facing the target, moving right turns the bearing up (x east, y north).
        result.mStrafe = std::clamp(1.5f * (temper ? temper->mSettle : 1.0f) * push, -1.0f, 1.0f);
        ring.push_back(CrowdMember{ actor.mRef, self, now, temper ? temper->mTie : 0u });
        return result;
    }

    // CROWD on narrow ground (user 11-23: on a bridge or narrow stairs the
    // spread-out attackers cannot follow, and they walk off platforms;
    // RagdollCore crowdroom.hpp decides, this measures). The walkable ground
    // from `from` along `direction` (unit, flat), at most `reach` units, by
    // the actor's navmesh: its edges are the bridge's sides, the stairs'
    // walls, the platform's rim. `end`: the point reached, on that ground.
    // Nothing where the navmesh has no ground under `from`.
    std::optional<float> navmeshRoom(const MWWorld::Ptr& actor, DetourNavigator::Flags flags, const osg::Vec3f& from,
        const osg::Vec3f& direction, float reach, osg::Vec3f* end = nullptr)
    {
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const auto hit = DetourNavigator::raycast(
            *world->getNavigator(), world->getPathfindingAgentBounds(actor), from, from + direction * reach, flags);
        if (!hit)
            return std::nullopt;
        if (end)
            *end = *hit;
        return std::clamp((*hit - from) * direction, 0.0f, reach);
    }

    // The same for a fighter's own defensive/evasive step that way (rolls,
    // dodges, back-steps, side-steps, circling, flight, obstacle evade).
    // Flying, swimming, and pure water creatures are never clamped by ground
    // navmesh rims.
    float stepRoom(const MWWorld::Ptr& actor, DetourNavigator::Flags flags, const osg::Vec3f& direction)
    {
        constexpr float reach = 96.0f;
        constexpr float drop = 28.0f; // tighter cliff/canal check so bridge parapets trigger pathing
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isFlying(actor) || world->isSwimming(actor) || actor.getClass().isPureWaterCreature(actor))
            return reach;
        const osg::Vec3f from = actor.getRefData().getPosition().asVec3();
        if (const auto room = navmeshRoom(actor, flags, from, direction, reach))
            return *room;
        const float height = 0.75f * world->getHalfExtents(actor).z();
        const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR;
        const bool checkWater = actor.isInCell() && !world->isWalkingOnWater(actor);
        const osg::Vec3f perp(-direction.y(), direction.x(), 0.0f);
        const auto floorSafeAt = [&](const osg::Vec3f& pt, float refZ, osg::Vec3f* hitPosOut = nullptr) -> bool {
            const osg::Vec3f top(pt.x(), pt.y(), refZ + height);
            const auto floor = world->getRayCasting()->castRay(
                top, top - osg::Vec3f(0.0f, 0.0f, height + drop), mask);
            if (!floor.mHit || !floor.mHitNormal.valid() || floor.mHitNormal.z() < 0.68f)
                return false;
            if (checkWater
                && world->isUnderwater(actor.getCell(), floor.mHitPos + osg::Vec3f(0.0f, 0.0f, 12.0f)))
                return false;
            if (hitPosOut)
                *hitPosOut = floor.mHitPos;
            return true;
        };
        float clear = 0.0f;
        osg::Vec3f prev = from;
        for (const float step : { 32.0f, 56.0f, reach })
        {
            const osg::Vec3f sample = from + direction * step;
            const osg::Vec3f chestFrom(prev.x(), prev.y(), prev.z() + height);
            const osg::Vec3f chestTo(sample.x(), sample.y(), prev.z() + height);
            if (world->getRayCasting()->castRay(chestFrom, chestTo, wallMask).mHit)
                break;
            osg::Vec3f hitPos;
            if (!floorSafeAt(sample, prev.z(), &hitPos))
                break;
            if (!floorSafeAt(sample + perp * 16.0f, hitPos.z()) || !floorSafeAt(sample - perp * 16.0f, hitPos.z()))
                break;
            clear = step;
            prev = hitPos;
        }
        return clear;
    }

    // True only when stepping along `direction` within `maxDist` ends at an
    // actual drop (> 28 u) or deep water (> 65 u), never at a wall, doorway,
    // closed door, or another actor. Used to gate mCornered so ordinary indoor
    // walls and corridors never suppress swing reads or step-outs.
    bool directionEndsAtDropOrWater(const MWWorld::Ptr& actor, const osg::Vec3f& direction, float maxDist)
    {
        constexpr float drop = 28.0f;
        constexpr float deepWaterDepth = 65.0f;
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isFlying(actor) || world->isSwimming(actor) || actor.getClass().isPureWaterCreature(actor))
            return false;
        const osg::Vec3f from = actor.getRefData().getPosition().asVec3();
        const float height = 0.75f * world->getHalfExtents(actor).z();
        const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR;
        const bool checkWater = actor.isInCell() && !world->isWalkingOnWater(actor);
        osg::Vec3f prev = from;
        for (const float step : { 32.0f, 56.0f, 96.0f })
        {
            if (step > maxDist + 0.5f)
                break;
            const osg::Vec3f sample = from + direction * step;
            const osg::Vec3f chestFrom(prev.x(), prev.y(), prev.z() + height);
            const osg::Vec3f chestTo(sample.x(), sample.y(), prev.z() + height);
            if (world->getRayCasting()->castRay(chestFrom, chestTo, wallMask).mHit)
                return false;
            const osg::Vec3f top(sample.x(), sample.y(), prev.z() + height);
            const auto floor = world->getRayCasting()->castRay(
                top, top - osg::Vec3f(0.0f, 0.0f, height + drop), mask);
            if (!floor.mHit)
                return true;
            if (checkWater
                && world->isUnderwater(actor.getCell(), floor.mHitPos + osg::Vec3f(0.0f, 0.0f, deepWaterDepth)))
                return true;
            prev = floor.mHitPos;
        }
        return false;
    }

    // Deliberate pursuit step toward the target: allows stepping down ordinary
    // ledges (<= 300 u) only when the target itself is lower (landing no more
    // than 40 u below the target's feet), steep stairs, small rocks/crates,
    // and knee-deep water, while refusing drops when the target is not down
    // there, drops > 300 u, and deep water (> 65 u).
    float pursuitForwardRoom(const MWWorld::Ptr& actor, DetourNavigator::Flags /*flags*/, const osg::Vec3f& direction,
        float targetZ, float reach = 96.0f)
    {
        constexpr float maxDrop = 300.0f;
        constexpr float normalDrop = 28.0f;
        constexpr float targetBelowSlack = 40.0f;
        constexpr float deepWaterDepth = 65.0f;
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isFlying(actor) || world->isSwimming(actor) || actor.getClass().isPureWaterCreature(actor))
            return reach;
        const osg::Vec3f from = actor.getRefData().getPosition().asVec3();
        const float height = 0.75f * world->getHalfExtents(actor).z();
        const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR;
        const bool checkWater = actor.isInCell() && !world->isWalkingOnWater(actor);
        const bool targetLower = targetZ < from.z() - normalDrop;
        const float minLandingZ = targetLower
            ? std::max(from.z() - maxDrop, targetZ - targetBelowSlack)
            : (from.z() - normalDrop);
        const osg::Vec3f perp(-direction.y(), direction.x(), 0.0f);
        const auto floorValidAt = [&](const osg::Vec3f& pt, float refZ, osg::Vec3f* hitPosOut = nullptr) -> bool {
            const osg::Vec3f top(pt.x(), pt.y(), refZ + height);
            const float rayDrop = std::max(normalDrop, refZ - minLandingZ);
            const auto floor
                = world->getRayCasting()->castRay(top, top - osg::Vec3f(0.0f, 0.0f, height + rayDrop), mask);
            if (!floor.mHit || floor.mHitPos.z() < minLandingZ)
                return false;
            if (!targetLower && floor.mHitPos.z() < from.z() - 4.0f
                && (!floor.mHitNormal.valid() || floor.mHitNormal.z() < 0.68f))
                return false;
            if (checkWater
                && world->isUnderwater(actor.getCell(), floor.mHitPos + osg::Vec3f(0.0f, 0.0f, deepWaterDepth)))
                return false;
            if (hitPosOut)
                *hitPosOut = floor.mHitPos;
            return true;
        };
        const float s1 = reach * (36.0f / 96.0f);
        const float s2 = reach * (64.0f / 96.0f);
        float clear = 0.0f;
        osg::Vec3f prev = from;
        for (const float step : { s1, s2, reach })
        {
            const osg::Vec3f sample = from + direction * step;
            const osg::Vec3f chestFrom(prev.x(), prev.y(), prev.z() + height);
            const osg::Vec3f chestTo(sample.x(), sample.y(), prev.z() + height);
            if (world->getRayCasting()->castRay(chestFrom, chestTo, wallMask).mHit)
                break;
            osg::Vec3f hitPos;
            if (!floorValidAt(sample, prev.z(), &hitPos))
                break;
            if (!targetLower
                && (!floorValidAt(sample + perp * 12.0f, prev.z()) || !floorValidAt(sample - perp * 12.0f, prev.z())))
                break;
            clear = step;
            prev = hitPos;
        }
        return clear;
    }

    float targetGroundZ(const MWWorld::Ptr& target)
    {
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
        if (world->isFlying(target) || world->isSwimming(target))
            return targetPos.z();
        const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const osg::Vec3f top = targetPos + osg::Vec3f(0.0f, 0.0f, 24.0f);
        const auto floor = world->getRayCasting()->castRay(top, targetPos - osg::Vec3f(0.0f, 0.0f, 300.0f), mask);
        return floor.mHit ? floor.mHitPos.z() : targetPos.z();
    }

    bool canPursueDirectly(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, DetourNavigator::Flags navFlags)
    {
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
        const float goalZ = targetGroundZ(target);
        const float dz = goalZ - selfPos.z();
        osg::Vec3f flatDir(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y(), 0.0f);
        const float flatDist = flatDir.normalize();
        if (flatDist < 1.0f || flatDist > 700.0f || std::abs(dz) > 300.0f)
            return false;
        if (actor.getClass().isPureWaterCreature(actor))
            return actor.isInCell() && world->isUnderwater(actor.getCell(), targetPos);
        if (world->isFlying(actor) || world->isSwimming(actor))
            return true;
        if (actor.isInCell() && !world->isWalkingOnWater(actor)
            && world->isUnderwater(actor.getCell(), targetPos + osg::Vec3f(0.0f, 0.0f, 65.0f)))
            return false;
        const float checkReach = std::min(96.0f, flatDist);
        return pursuitForwardRoom(actor, navFlags, flatDir, goalZ, checkReach) >= checkReach - 0.5f;
    }

    enum class GetUpReactOutcome
    {
        NotTriggered,
        Rolled,
        StrikeNow,
        StrikeQueued,
        Declined,
    };

    GetUpReactOutcome tryEvaluateGetUpReaction(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        MWMechanics::AiCombatStorage& storage, const MWMechanics::CharacterController& characterController,
        const RagdollCore::DuelBodyView& selfBody, DetourNavigator::Flags navFlags)
    {
        if (!RagdollCore::getUpReactEnabled() || storage.isFleeing())
            return GetUpReactOutcome::NotTriggered;
        const MWWorld::Class& actorClass = actor.getClass();
        if (!actorClass.isNpc() || actor == MWMechanics::getPlayer())
            return GetUpReactOutcome::NotTriggered;
        if (!selfBody.mGetUpReactArmed || (!selfBody.mGetUpLateReady && !selfBody.mGetUpPostStand))
            return GetUpReactOutcome::NotTriggered;

        const float distance = MWMechanics::getDistanceToBounds(actor, target);
        const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
        osg::Vec3f toTarget(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y(), 0.0f);
        const float flatDist = toTarget.normalize();
        const float oppYaw = target.getRefData().getPosition().rot[2];
        const osg::Vec3f oppFwd(std::sin(oppYaw), std::cos(oppYaw), 0.0f);
        const float oppFacingDot = flatDist > 1.0f ? (oppFwd * (-toTarget)) : 1.0f;

        static const auto weaponReachShare_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_WEAPON_REACH");
            return text ? static_cast<float>(std::atof(text)) : 0.0f;
        });
        const float reachShare = weaponReachShare_tuned.get();
        const auto bodyReach = [&](const RagdollCore::DuelBodyView& body) {
            constexpr float armedReach = 40.0f;
            constexpr float unarmedReach = 24.0f;
            const float base = body.mArmed ? armedReach : unarmedReach;
            if (!body.mArmed || body.mWeaponReach <= 0.0f || reachShare <= 0.0f)
                return base;
            return armedReach + std::clamp((body.mWeaponReach - 66.0f) * reachShare, -25.0f, 40.0f);
        };

        const auto targetBody = MWMechanics::getRagdollDuelView(target);
        float oppReach = 40.0f;
        bool oppWindingOrSwinging = false;
        float bladeSide = 0.0f;
        if (targetBody)
        {
            oppReach = bodyReach(*targetBody);
            oppWindingOrSwinging = targetBody->mWheel
                ? (targetBody->mWindingUp || targetBody->mWheelStage == 2)
                : (targetBody->mWindingUp || targetBody->mTipSpeed > 300.0f);
            bladeSide = -targetBody->mTipSide;
        }
        else if (target.getClass().isActor())
        {
            oppWindingOrSwinging = target.getClass().getCreatureStats(target).getAttackingOrSpell();
        }
        const bool incomingCut = oppWindingOrSwinging && distance < oppReach + 25.0f && oppFacingDot >= 0.35f;
        const bool landedBlow = selfBody.mGetUpRecentBlow && distance < oppReach + 45.0f;
        if (!incomingCut && !landedBlow)
            return GetUpReactOutcome::NotTriggered;

        const MWMechanics::CreatureStats& actorStats = actorClass.getCreatureStats(actor);
        const ESM::Weapon* weapon = nullptr;
        bool isRanged = false;
        if (actorClass.hasInventoryStore(actor))
        {
            ESM::RefId weaponTypeId;
            const auto slot = MWMechanics::getActiveWeapon(actor, &weaponTypeId);
            if (slot != actorClass.getInventoryStore(actor).end() && slot->getType() == ESM::Weapon::sRecordId)
            {
                weapon = slot->get<ESM::Weapon>()->mBase;
                MWMechanics::ActionWeapon(*slot).getCombatRange(isRanged);
            }
        }
        const ESM::RefId skill = weapon ? MWMechanics::getWeaponType(weapon->mData.mType)->mSkill : ESM::Skill::HandToHand;
        const float weaponSkillVal = actorClass.getSkill(actor, skill);
        const float levelVal = static_cast<float>(actorStats.getLevel());
        const float rank = RagdollCore::threatRank(levelVal, weaponSkillVal);
        const float apex = RagdollCore::threatApex(levelVal, weaponSkillVal);

        const float selfYaw = actor.getRefData().getPosition().rot[2];
        const osg::Vec3f selfFwd(std::sin(selfYaw), std::cos(selfYaw), 0.0f);
        const float selfFacingDot = flatDist > 1.0f ? (selfFwd * toTarget) : 1.0f;
        float selfReach = bodyReach(selfBody);
        if (rank > 0.0f && selfBody.mArmed && selfBody.mWeaponReach > 0.0f && reachShare <= 0.0f)
            selfReach += std::clamp((selfBody.mWeaponReach - 66.0f) * 0.35f * rank, -14.0f, 18.0f);
        const bool selfAttacking = storage.mAttack || !characterController.readyToStartAttack()
            || selfBody.mWheelStage == 1 || selfBody.mWheelStage == 2;
        const bool canStrike = !isRanged && !selfAttacking && !selfBody.mGuardBroken
            && distance <= selfReach + 12.0f && selfFacingDot >= 0.45f;

        const auto [reactDraw, choiceDraw] = MWMechanics::drawRagdollGetUpReactRolls(actor);
        const osg::Vec3f away = flatDist > 1.0f ? -toTarget : -selfFwd;
        const osg::Vec3f right(-away.y(), away.x(), 0.0f);
        float sideSign = 0.0f;
        if (incomingCut && std::abs(bladeSide) > 5.0f)
            sideSign = bladeSide > 0.0f ? -1.0f : 1.0f;
        else if (landedBlow
            && (std::abs(selfBody.mGetUpBlowDirX) > 0.05f || std::abs(selfBody.mGetUpBlowDirY) > 0.05f))
        {
            const float lat = osg::Vec3f(selfBody.mGetUpBlowDirX, selfBody.mGetUpBlowDirY, 0.0f) * right;
            sideSign = std::abs(lat) > 0.15f ? (lat > 0.0f ? 1.0f : -1.0f) : 0.0f;
        }
        if (sideSign == 0.0f)
            sideSign = choiceDraw < 0.5f ? -1.0f : 1.0f;
        const osg::Vec3f sideDir = right * sideSign;
        const auto norm2 = [](osg::Vec3f v) {
            v.z() = 0.0f;
            v.normalize();
            return v;
        };
        // Prefer low sideways/diagonal rolls (along >= -0.45 -> RollStyle::Left/Right)
        // over a straight backward somersault.
        std::vector<osg::Vec3f> candidates{
            norm2(away * 0.42f + sideDir * 0.91f),
            sideDir,
            norm2(away * 0.42f - sideDir * 0.91f),
            away,
        };
        // All but the acrobats roll low over their own side, and not into the attacker.
        const bool fullRoll
            = RagdollCore::fullGetUpRollUnlocked(actorClass.getSkill(actor, ESM::Skill::Acrobatics),
                actorStats.getAttribute(ESM::Attribute::Agility).getModified());
        if (!fullRoll)
        {
            const osg::Vec3f wanted = candidates.front();
            osg::Vec3f ownSide(selfFwd.y(), -selfFwd.x(), 0.0f);
            if (ownSide * wanted < 0.0f)
                ownSide = -ownSide;
            candidates = { ownSide, -ownSide };
            std::erase_if(candidates, [&](const osg::Vec3f& dir) { return dir * away < -0.5f; });
        }
        const float roomAhead = fullRoll ? 225.0f : 170.0f;
        const float roomBeside = fullRoll ? 185.0f : 140.0f;
        const auto navClearForRoll = [&](const osg::Vec3f& dir) -> bool {
            const osg::Vec3f perp(-dir.y(), dir.x(), 0.0f);
            if (const auto rCenter = navmeshRoom(actor, navFlags, selfPos, dir, 260.0f))
            {
                if (*rCenter < roomAhead)
                    return false;
                const auto rLeft = navmeshRoom(actor, navFlags, selfPos, norm2(dir + perp * 0.22f), 220.0f);
                const auto rRight = navmeshRoom(actor, navFlags, selfPos, norm2(dir - perp * 0.22f), 220.0f);
                if ((rLeft && *rLeft < roomBeside) || (rRight && *rRight < roomBeside))
                    return false;
                return true;
            }
            return stepRoom(actor, navFlags, dir) >= 88.0f;
        };
        std::optional<osg::Vec3f> chosenRollDir;
        for (const osg::Vec3f& dir : candidates)
        {
            if (navClearForRoll(dir) && MWMechanics::canRagdollGetUpRoll(actor, dir, landedBlow))
            {
                chosenRollDir = dir;
                break;
            }
        }
        const bool canRoll = chosenRollDir.has_value();

        RagdollCore::GetUpReactionInput in;
        in.mThreatRank = rank;
        in.mThreatApex = apex;
        in.mAcrobatics = actorClass.getSkill(actor, ESM::Skill::Acrobatics);
        in.mAgility = actorStats.getAttribute(ESM::Attribute::Agility).getModified();
        in.mSpeed = actorStats.getAttribute(ESM::Attribute::Speed).getModified();
        in.mStrength = actorStats.getAttribute(ESM::Attribute::Strength).getModified();
        const float cap = actorClass.getCapacity(actor);
        in.mEncumbranceRatio = cap > 0.0f ? actorClass.getEncumbrance(actor) / cap : 0.0f;
        const auto& fat = actorStats.getFatigue();
        in.mFatigueRatio
            = fat.getModified() > 0.0f ? std::clamp(fat.getCurrent() / fat.getModified(), 0.0f, 1.0f) : 1.0f;
        if (actorClass.hasInventoryStore(actor))
        {
            const auto& inv = actorClass.getInventoryStore(actor);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            in.mHasShield = left != inv.end() && left->getType() == ESM::Armor::sRecordId;
        }
        in.mCanRoll = canRoll;
        in.mCanStrike = canStrike;
        in.mReactDraw = reactDraw;
        in.mChoiceDraw = choiceDraw;

        RagdollCore::GetUpReactionDecision decision = RagdollCore::decideGetUpReaction(in);
        const char* trigger = incomingCut ? "swing" : "blow";
        const char* stage = selfBody.mGetUpLateReady
            ? (selfBody.mGetUpBlendBack ? "blend_back" : "late_getup")
            : "standing";

        if (decision.mAction == RagdollCore::GetUpReaction::Roll)
        {
            if (MWMechanics::beginRagdollGetUpRoll(actor, *chosenRollDir, landedBlow))
            {
                Log(Debug::Info) << "RAGDOLL_GETUP_REACT actor=" << actor.getCellRef().getRefId()
                                 << " action=roll trigger=" << trigger << " stage=" << stage
                                 << " rank=" << rank << " apex=" << apex << " chance=" << decision.mReactChance
                                 << " roll_pref=" << decision.mRollPreference << " can_roll=" << canRoll
                                 << " can_strike=" << canStrike << " acro=" << in.mAcrobatics
                                 << " enc=" << in.mEncumbranceRatio << " fatigue=" << in.mFatigueRatio
                                 << " dist=" << static_cast<int>(distance);
                return GetUpReactOutcome::Rolled;
            }
            decision.mAction = canStrike ? RagdollCore::GetUpReaction::StrikeBack : RagdollCore::GetUpReaction::Nothing;
        }
        if (decision.mAction == RagdollCore::GetUpReaction::StrikeBack)
        {
            const bool standNow = MWMechanics::beginRagdollGetUpStrikeBack(actor);
            Log(Debug::Info) << "RAGDOLL_GETUP_REACT actor=" << actor.getCellRef().getRefId()
                             << " action=strike trigger=" << trigger << " stage=" << stage
                             << " rank=" << rank << " apex=" << apex << " chance=" << decision.mReactChance
                             << " roll_pref=" << decision.mRollPreference << " can_roll=" << canRoll
                             << " can_strike=" << canStrike << " acro=" << in.mAcrobatics
                             << " enc=" << in.mEncumbranceRatio << " fatigue=" << in.mFatigueRatio
                             << " dist=" << static_cast<int>(distance);
            return standNow ? GetUpReactOutcome::StrikeNow : GetUpReactOutcome::StrikeQueued;
        }
        MWMechanics::markRagdollGetUpDeclined(actor);
        Log(Debug::Info) << "RAGDOLL_GETUP_REACT actor=" << actor.getCellRef().getRefId()
                         << " action=nothing trigger=" << trigger << " stage=" << stage
                         << " rank=" << rank << " apex=" << apex << " chance=" << decision.mReactChance
                         << " roll_pref=" << decision.mRollPreference << " can_roll=" << canRoll
                         << " can_strike=" << canStrike << " acro=" << in.mAcrobatics
                         << " enc=" << in.mEncumbranceRatio << " fatigue=" << in.mFatigueRatio
                         << " dist=" << static_cast<int>(distance);
        return GetUpReactOutcome::Declined;
    }

    // CROWD up stairs (user 11-24: "when a enemy lets say follows me up
    // stairs the other two couldnt go up the stairs and left the 'weakest'
    // one to 'solo' me"). Near its target a fighter that cannot reach it in
    // a straight line (RagdollCore::stepDuelPath) follows its navmesh path
    // instead of the duel steering, and queues behind an ally on a narrow
    // way. OPENMW_RAGDOLL_DUEL_PATH=1 (0 = the duel steering within 400
    // units whatever the ground, as before).
    bool duelPathEnabled()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_PATH");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    // Close-range detours (OPENMW_RAGDOLL_DUEL_PATH_NEAR = "near, commit,
    // cooldown"; unset = as before). 11-25 video review: guards 88-170 u from
    // the player followed 455-830 u navmesh detours and flipped duel/path 38
    // times in ~200 s (play_1125_2326.log). See RagdollCore::DuelPathSettings.
    const RagdollCore::DuelPathSettings& duelPathSettings()
    {
        static const auto settings_tuned = RagdollCore::tuned<RagdollCore::DuelPathSettings>(
            [] { return RagdollCore::parseDuelPathNear(RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_PATH_NEAR")); });
        return settings_tuned.get();
    }

    // chooses an attack depending on probability to avoid uniformity
    std::string_view chooseBestAttack(const ESM::Weapon* weapon);
    std::uint32_t strikeFighterKey(const MWWorld::Ptr& actor, const ESM::Weapon* weapon);
    std::string_view chooseOpenerAttack(const ESM::Weapon* weapon, std::uint32_t key);
    RagdollCore::WeaponArchetype weaponArchetypeForAi(const MWWorld::Ptr& actor, const ESM::Weapon* weapon);
    const std::optional<RagdollCore::AllyArcSettings>& allyArcTuned();

    bool hitAttemptMatchesTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        ESM::RefNum hitNum = actor.getClass().getCreatureStats(actor).getHitAttemptActor();
        return hitNum.isSet() && target.getCellRef().getRefNum() == hitNum;
    }
}

namespace MWMechanics
{
    AiCombat::AiCombat(const MWWorld::Ptr& actor)
    {
        mTargetActor = actor.getCellRef().getRefNum();
    }

    AiCombat::AiCombat(const ESM::AiSequence::AiCombat* combat)
    {
        mTargetActor = combat->mTargetActor;
    }

    void AiCombat::init() {}

    /*
     * Current AiCombat movement states (as of 0.29.0), ignoring the details of the
     * attack states such as CombatMove, Strike and ReadyToAttack:
     *
     *    +----(within strike range)----->attack--(beyond strike range)-->follow
     *    |                                 | ^                            | |
     *    |                                 | |                            | |
     *  pursue<---(beyond follow range)-----+ +----(within strike range)---+ |
     *    ^                                                                  |
     *    |                                                                  |
     *    +-------------------------(beyond follow range)--------------------+
     *
     *
     * Below diagram is high level only, the code detail is a little different
     * (but including those detail will just complicate the diagram w/o adding much)
     *
     *    +----------(same)-------------->attack---------(same)---------->follow
     *    |                                 |^^                            |||
     *    |                                 |||                            |||
     *    |       +--(same)-----------------+|+----------(same)------------+||
     *    |       |                          |                              ||
     *    |       |                          | (in range)                   ||
     *    |   <---+         (too far)        |                              ||
     *  pursue<-------------------------[door open]<-----+                  ||
     *    ^^^                                            |                  ||
     *    |||                                            |                  ||
     *    ||+----------evade-----+                       |                  ||
     *    ||                     |    [closed door]      |                  ||
     *    |+----> maybe stuck, check --------------> back up, check door    ||
     *    |         ^   |   ^                          |   ^                ||
     *    |         |   |   |                          |   |                ||
     *    |         |   +---+                          +---+                ||
     *    |         +-------------------------------------------------------+|
     *    |                                                                  |
     *    +---------------------------(same)---------------------------------+
     *
     * FIXME:
     *
     * The new scheme is way too complicated, should really be implemented as a
     * proper state machine.
     *
     * TODO:
     *
     * Use the observer pattern to coordinate attacks, provide intelligence on
     * whether the target was hit, etc.
     */

    bool AiCombat::execute(
        const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state, float duration)
    {
        // Get or create temporary storage
        AiCombatStorage& storage = state.get<AiCombatStorage>();

        const MWWorld::Class& actorClass = actor.getClass();
        if (!actorClass.isActor())
            return true;

        MWMechanics::CreatureStats& actorStats = actorClass.getCreatureStats(actor);

        // No combat for dead creatures
        if (actorStats.isDead())
            return true;

        const MWWorld::Ptr target = getTarget(); // The target to follow

        // Stop if the target doesn't exist
        if (target.isEmpty() || !target.getCellRef().getCount() || !target.getRefData().isEnabled()
            || target.getClass().getCreatureStats(target).isDead() || !target.getRefData().getBaseNode())
            return true;

        if (actor == target) // This should never happen.
            return true;

        // No actions for totally static creatures
        if (!actorClass.isMobile(actor))
        {
            storage.mFleeState = AiCombatStorage::FleeState_Idle;
            return false;
        }

        if (storage.mDirectChaseCooldown > 0.0f)
            storage.mDirectChaseCooldown = std::max(0.0f, storage.mDirectChaseCooldown - duration);

        if (actorStats.isParalyzed() || actorStats.getKnockedDown())
        {
            storage.mDuel.mInterceptCooldown = std::max(0.0f, storage.mDuel.mInterceptCooldown - duration);
            storage.mDirectChaseActive = false;
            storage.mDirectChaseStallTime = 0.0f;
            return false;
        }
        // A powered body clears Morrowind's knockdown (physics decides), so a
        // body falling, lying or getting up acts as knocked down here: no
        // attack, spell or move (bookmark 11-05: "npcs can cast spells when
        // downed"; K2_DOWN_STILL, settled).
        // K2_GETUP_REACT: in the last part of get-up with feet under it (or
        // BlendBack), an enemy NPC attacked by its opponent decides once per
        // fall to roll away, strike back, or take the hit.
        if (const auto body = getRagdollDuelView(actor); body && body->mDown)
        {
            storage.mDuel.mInterceptCooldown = std::max(0.0f, storage.mDuel.mInterceptCooldown - duration);
            storage.mDirectChaseActive = false;
            storage.mDirectChaseStallTime = 0.0f;
            if (RagdollCore::getUpReactEnabled())
            {
                storage.mDuelSinceDown = 0.0f;
                if (body->mGetUpReactArmed && body->mGetUpLateReady)
                {
                    const GetUpReactOutcome react = tryEvaluateGetUpReaction(
                        actor, target, storage, characterController, *body, getNavigatorFlags(actor));
                    if (react != GetUpReactOutcome::StrikeNow)
                        return false;
                }
                else
                    return false;
            }
            else
                return false;
        }

        if (!storage.isFleeing())
        {
            const ESM::Weapon* weapon = nullptr;
            bool isRangedCombat = false;

            // CROWD variety: a temper per fighter per engagement.
            const RagdollCore::CrowdTemper* temper = nullptr;
            if (crowdVarietyEnabled())
            {
                if (!storage.mCrowdTempered)
                {
                    storage.mCrowdTemper = RagdollCore::crowdTemper(RagdollCore::crowdEngagementSeed(
                        reinterpret_cast<std::uintptr_t>(actor.mRef), nextEngagement()));
                    storage.mCrowdTempered = true;
                    Log(Debug::Info) << "RAGDOLL_CROWD_TEMPER actor=" << actor.getCellRef().getRefId()
                                     << " side=" << storage.mCrowdTemper.mSide
                                     << " gap=" << storage.mCrowdTemper.mGapScale
                                     << " settle=" << storage.mCrowdTemper.mSettle;
                }
                temper = &storage.mCrowdTemper;
            }

            if (storage.mCurrentAction.get()) // need to wait to init action with its attack range
            {
                // Update every frame. UpdateLOS uses a timer, so the LOS check does not happen every frame.
                updateLOS(actor, target, duration, storage);
                const float targetReachedTolerance
                    = storage.mLOS && !storage.mUseCustomDestination ? storage.mAttackRange : 0.0f;
                osg::Vec3f destination = storage.mUseCustomDestination
                    ? storage.mCustomDestination
                    : target.getRefData().getPosition().asVec3();
                // CROWD: during mid-range approach in open ground, each fighter
                // angles slightly toward its own sector around the target. Quantize
                // the bearing so minor crowd jitter doesn't move the destination past
                // doesPathNeedRecalc's 10 u threshold every frame, and keep long-range
                // navigation (> 420 u) directly on Detour's street/bridge route.
                if (crowdEnabled() && !storage.mUseCustomDestination)
                {
                    const auto crowd = stepCrowd(actor, target, temper);
                    const float away = (actor.getRefData().getPosition().asVec3() - destination).length();
                    if (crowd.mHasOthers && away > 180.0f && away < 420.0f)
                    {
                        constexpr float sectorRad = 0.2617994f; // 15 deg bins prevent path thrashing
                        const float bearing = std::round(crowd.mBearing / sectorRad) * sectorRad;
                        const float wanted = std::min(0.35f * away, 110.0f);
                        const osg::Vec3f outward(std::cos(bearing), std::sin(bearing), 0.0f);
                        osg::Vec3f reached;
                        const auto clear
                            = navmeshRoom(actor, getNavigatorFlags(actor), destination, outward, wanted, &reached);
                        const float out = RagdollCore::crowdApproachOut(wanted, clear.value_or(-1.0f));
                        if (out > 0.0f)
                        {
                            const float rise = (reached.z() - destination.z()) * std::min(1.0f, out / *clear);
                            if (std::abs(rise) < 40.0f)
                                destination += outward * out + osg::Vec3f(0.0f, 0.0f, rise);
                        }
                    }
                }
                const bool isTargetReached = pathTo(actor, destination, duration,
                    characterController.getSupportedMovementDirections(), targetReachedTolerance);
                if (isTargetReached)
                    storage.mReadyToAttack = true;

                weapon = storage.mCurrentAction->getWeapon();
                storage.mCurrentAction->getCombatRange(isRangedCombat);

                if (!isRangedCombat && storage.mShouldApproach && storage.mReadyToAttack)
                {
                    if (getDistanceToBounds(actor, target) > 64.f)
                    {
                        storage.stopCombatMove();
                        const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
                        osg::Vec3f toT = targetPos - actor.getRefData().getPosition().asVec3();
                        toT.z() = 0.0f;
                        const float share = toT.normalize() > 1.0f
                            ? RagdollCore::crowdStepShare(
                                pursuitForwardRoom(actor, getNavigatorFlags(actor), toT, targetGroundZ(target)))
                            : 1.0f;
                        storage.mMovement.mPosition[1] = share;
                    }
                    else
                    {
                        storage.mShouldApproach = false;
                        storage.mMovement.mPosition[1] = 0.f;
                    }
                }
            }

            // DUEL-AI-01 stage 1 (user 2026-09-29: "the duels slower and more
            // thought out, instead of running and spamming at the player, they
            // wait for the correct moment"): a powered melee fighter near its
            // target holds at the edge of reach and steps in to strike on an
            // opening (RagdollCore::stepDuelTactics), where vanilla ran in and
            // attacked whenever the clip allowed, with random sidesteps.
            // OPENMW_RAGDOLL_DUEL_TACTICS=0 restores vanilla.
            static const auto duelTactics_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_TACTICS");
                return !(text && std::atoi(text) == 0);
            });
            static const auto& duelTactics = duelTactics_tuned.get();
            const bool wasDuelling = storage.mDuelActive;
            storage.mDuelActive = false;
            storage.mDuelGuardWanted = false;
            if (dynamic_cast<const ActionWeapon*>(storage.mCurrentAction.get()) == nullptr)
            {
                storage.mDuelThreatRank = 0.0f; // K2_THREAT is skill with a weapon: not for a spell in hand
                storage.mDuelThreatApex = 0.0f;
                storage.mDuelWeakFactor = 0.0f;
            }
            const bool unarmedNpcDuel = actorClass.isNpc() && storage.mCurrentAction
                && storage.mCurrentAction->getWeapon() == nullptr
                && dynamic_cast<const ActionWeapon*>(storage.mCurrentAction.get()) != nullptr
                && actorStats.getDrawState() == DrawState::Weapon;
            if (duelTactics && !isRangedCombat && storage.mCurrentAction
                && (storage.mCurrentAction->getWeapon() != nullptr || unarmedNpcDuel) && storage.mLOS
                && MWBase::Environment::get().getWorld()->isPoweredRagdoll(actor))
            {
                const float distance = getDistanceToBounds(actor, target);
                // Track target ground velocity & closing speed ahead of duelMaxDist
                // so a high-rank enemy sees a very fast approaching player in time to
                // enter duel tactics and start an intercept cut.
                float preClosing = storage.mDuelClosing;
                if (distance < 820.0f)
                {
                    const osg::Vec3f selfNow(actor.getRefData().getPosition().asVec3());
                    const osg::Vec3f targetNow(target.getRefData().getPosition().asVec3());
                    osg::Vec3f toSelf = selfNow - targetNow;
                    toSelf.z() = 0.0f;
                    const float gap = toSelf.normalize();
                    const bool sameTarget = storage.mDuelTargetRef == static_cast<const void*>(target.mRef);
                    const bool jumped = (targetNow - storage.mDuelTargetLast).length() > 120.0f;
                    if (sameTarget && storage.mDuelTargetLastValid && !jumped && duration > 0.0f && gap > 0.0f)
                    {
                        const osg::Vec3f rawVel = (targetNow - storage.mDuelTargetLast) / duration;
                        const float rawClosing = std::clamp(rawVel * toSelf, -600.0f, 1600.0f);
                        const float tau = rawClosing > 400.0f ? 0.04f : 0.1f;
                        const float alpha = std::min(1.0f, duration / tau);
                        storage.mDuelClosing += (rawClosing - storage.mDuelClosing) * alpha;
                        osg::Vec3f horizVel(rawVel.x(), rawVel.y(), 0.0f);
                        const float horizSpeed = horizVel.length();
                        if (horizSpeed > 1400.0f)
                            horizVel *= (1400.0f / horizSpeed);
                        storage.mDuelTargetVel += (horizVel - storage.mDuelTargetVel) * alpha;
                        preClosing = storage.mDuelClosing;
                    }
                    else if (!sameTarget || jumped)
                    {
                        storage.mDuelClosing = 0.0f;
                        storage.mDuelTargetVel = osg::Vec3f();
                        preClosing = 0.0f;
                    }
                    storage.mDuelTargetRef = target.mRef;
                    storage.mDuelTargetLast = targetNow;
                    storage.mDuelTargetLastValid = true;
                }
                const float fastBonus = preClosing > 400.0f
                    ? std::clamp((preClosing - 240.0f) * 0.55f, 0.0f, 380.0f)
                    : 0.0f;
                const float duelMaxDist = (wasDuelling ? 330.0f : 300.0f) + fastBonus;
                const auto selfBody = getRagdollDuelView(actor);
                // CROWD up stairs / obstacles: beyond melee engagement range or when
                // no continuous walkable navmesh line reaches the target, follow Detour
                // pathTo() instead of overriding it with straight-line duel steering.
                bool followPath = false;
                float duelPathForwardRoom = 1.0e9f;
                if (selfBody && distance < duelMaxDist && duelPathEnabled())
                {
                    const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
                    const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
                    RagdollCore::DuelPathView view;
                    view.mStraight = osg::Vec2f(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y()).length();
                    view.mRise = targetPos.z() - selfPos.z();
                    float endToTarget = -1.0f; // the path's end to the target (a stale path ends far off)
                    if (mPathFinder.isPathConstructed())
                    {
                        float length = 0.0f;
                        osg::Vec3f last = selfPos;
                        for (const osg::Vec3f& point : mPathFinder.getPath())
                        {
                            length += (point - last).length();
                            last = point;
                        }
                        view.mPath = length;
                        view.mPathStraight = (last - selfPos).length();
                        endToTarget = (targetPos - last).length();
                        // Incomplete Detour path (e.g. target perched off-navmesh):
                        // do not let its detour ratio pull the NPC away blindly.
                        if (endToTarget > 96.0f && endToTarget > view.mStraight * 0.45f)
                        {
                            view.mPath = -1.0f;
                            view.mPathStraight = -1.0f;
                        }
                    }
                    osg::Vec3f ahead(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y(), 0.0f);
                    if (ahead.normalize() > 1.0f)
                    {
                        const DetourNavigator::Flags flags = getNavigatorFlags(actor);
                        const float pursuitRoom = pursuitForwardRoom(actor, flags, ahead, targetGroundZ(target));
                        view.mForwardRoom = pursuitRoom;
                        // Verify continuous walkable navmesh directly to targetPos via
                        // DetourNavigator::raycast so real bridge/canal barriers take the
                        // Detour route around, without letting small 40 u crates/rocks or
                        // <= 300 u ledges with no Detour path thrash blocked <-> duel.
                        const MWBase::World* world = MWBase::Environment::get().getWorld();
                        if (const auto directRay = DetourNavigator::raycast(
                                *world->getNavigator(), world->getPathfindingAgentBounds(actor), selfPos, targetPos, flags))
                        {
                            const float directGap
                                = osg::Vec2f(targetPos.x() - directRay->x(), targetPos.y() - directRay->y()).length();
                            const float directZGap = std::abs(targetPos.z() - directRay->z());
                            const float directReach = std::max(0.0f, (*directRay - selfPos) * ahead);
                            const float gapLimit
                                = std::max(42.0f, (endToTarget >= 0.0f ? endToTarget : 0.0f) + 24.0f);
                            const bool hasCompletePath = endToTarget >= 0.0f && endToTarget <= 52.0f;
                            const bool pursuitBlocked = pursuitRoom < std::min(96.0f, view.mStraight);
                            if ((directGap > gapLimit || directZGap > 52.0f) && (pursuitBlocked || hasCompletePath))
                            {
                                view.mForwardRoom = std::min(view.mForwardRoom, directReach);
                                view.mDirectBlocked = true;
                            }
                        }
                        if (crowdEnabled())
                        {
                            const auto crowd = stepCrowd(actor, target, temper);
                            view.mAllyInLine = crowd.mAllyInLine;
                            if (crowd.mAllyInLine)
                            {
                                const osg::Vec3f right(ahead.y(), -ahead.x(), 0.0f); // facing the target
                                view.mSideRoom = std::max(stepRoom(actor, flags, right), stepRoom(actor, flags, -right));
                            }
                        }
                    }
                    // When the fighter has wide-open direct walkable room straight toward
                    // a nearby target (< 260 u) on level ground with no ally blocking the
                    // line, ignore Detour curb/stair-edge detours so the fighter never
                    // abandons a duel to run diagonally away for 1.5 s.
                    if (view.mStraight < 260.0f && !view.mDirectBlocked && view.mForwardRoom >= 64.0f
                        && std::abs(view.mRise) < 40.0f && !view.mAllyInLine)
                    {
                        view.mPath = -1.0f;
                        view.mPathStraight = -1.0f;
                    }
                    duelPathForwardRoom = view.mForwardRoom;
                    bool changed = false;
                    followPath
                        = RagdollCore::stepDuelPath(storage.mDuelPath, view, duration, changed, duelPathSettings());
                    if (changed)
                        Log(Debug::Info) << "RAGDOLL_DUEL_PATH actor=" << actor.getCellRef().getRefId()
                                         << " mode=" << (followPath ? "path" : "duel")
                                         << " reason=" << RagdollCore::duelPathReasonName(storage.mDuelPath.mReason)
                                         << " distance=" << static_cast<int>(view.mStraight)
                                         << " path=" << static_cast<int>(view.mPath)
                                         << " rise=" << static_cast<int>(view.mRise)
                                         << " forward=" << static_cast<int>(std::min(view.mForwardRoom, 999.0f))
                                         << " side=" << static_cast<int>(std::min(view.mSideRoom, 999.0f))
                                         << " end_to_target=" << static_cast<int>(endToTarget);
                }
                else
                    storage.mDuelPath = RagdollCore::DuelPathState{};
                if (selfBody && distance < duelMaxDist && !followPath)
                {
                    storage.mDuelActive = true;
                    if (!wasDuelling)
                    {
                        RagdollCore::resetDuelTacticsState(storage.mDuel);
                        // CROWD variety: a new duel, a new temper (next frame).
                        storage.mCrowdTempered = false;
                    }
                    if (storage.mDuel.mSeed == 1)
                        storage.mDuel.mSeed = temper
                            ? RagdollCore::crowdEngagementSeed(
                                reinterpret_cast<std::uintptr_t>(actor.mRef), nextEngagement())
                            : static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(actor.mRef)) | 1u;
                    const auto reachOf = [](bool armed) {
                        return armed ? cRagdollMeleePhysicalReach : cRagdollMeleeUnarmedReach;
                    };
                    // The reach by the weapon's length (user 10-05, build 57: enemies
                    // should connect more and approach more thoughtfully): an armed
                    // body's 40 units are a longsword's (tip 66 from the hand);
                    // others hold `share` of the difference nearer or farther
                    // (-25..+40). Off by default: at 0.6 the duels landed fewer blows
                    // (DUEL-A02/L01/W01 + ARMS-01, one run: impacts 45 vs 66), the
                    // long weapons holding too far. OPENMW_RAGDOLL_DUEL_WEAPON_REACH
                    // = share (0 = 40 for every weapon).
                    static const auto weaponReachShare_tuned = RagdollCore::tuned<float>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_WEAPON_REACH");
                        return text ? static_cast<float>(std::atof(text)) : 0.0f;
                    });
                    static const auto& weaponReachShare = weaponReachShare_tuned.get();
                    const auto bodyReach = [&](const RagdollCore::DuelBodyView& body) {
                        if (!body.mArmed || body.mWeaponReach <= 0.0f || weaponReachShare <= 0.0f)
                            return reachOf(body.mArmed);
                        return cRagdollMeleePhysicalReach
                            + std::clamp((body.mWeaponReach - 66.0f) * weaponReachShare, -25.0f, 40.0f);
                    };
                    RagdollCore::DuelSelfView self;
                    self.mReach = bodyReach(*selfBody);
                    const auto& fatigue = actorStats.getFatigue();
                    self.mFatigue = fatigue.getModified() > 0.0f
                        ? std::clamp(fatigue.getCurrent() / fatigue.getModified(), 0.0f, 1.0f)
                        : 1.0f;
                    self.mAttacking = storage.mAttack || !characterController.readyToStartAttack();
                    self.mAggression
                        = std::clamp(actorStats.getAiSetting(AiSetting::Fight).getModified() / 100.0f, 0.0f, 1.0f);
                    const ESM::RefId skill = !actorClass.isNpc()
                        ? ESM::Skill::LongBlade
                        : (weapon ? getWeaponType(weapon->mData.mType)->mSkill : ESM::Skill::HandToHand);
                    const float weaponSkillVal = actorClass.getSkill(actor, skill);
                    self.mSkill = std::clamp(weaponSkillVal / 100.0f, 0.0f, 1.0f);
                    const float levelVal = static_cast<float>(actorStats.getLevel());
                    const float threatRank = RagdollCore::aiThreatEnabled()
                        ? RagdollCore::threatRank(levelVal, weaponSkillVal)
                        : 0.0f;
                    const float threatApex = RagdollCore::aiThreatEnabled()
                        ? RagdollCore::threatApex(levelVal, weaponSkillVal)
                        : 0.0f;
                    const float weakFactor = RagdollCore::aiThreatEnabled()
                        ? RagdollCore::weakFighterFactor(levelVal, weaponSkillVal)
                        : 0.0f;
                    self.mThreatRank = threatRank;
                    self.mThreatApex = threatApex;
                    self.mWeakFactor = weakFactor;
                    self.mOffBalance = selfBody->mBalanceStepping;
                    self.mBurstBlows = selfBody->mBurstBlows;
                    self.mBurstCooldown = selfBody->mBurstCooldown;
                    if (threatRank > 0.0f && selfBody->mArmed && selfBody->mWeaponReach > 0.0f
                        && weaponReachShare <= 0.0f)
                        self.mReach += std::clamp((selfBody->mWeaponReach - 66.0f) * 0.35f * threatRank, -14.0f, 18.0f);
                    // Dodging learns like the guard (user 10-05, build 57: after
                    // repeated hits "guard that side, block or dodge"): each blow
                    // taken lately adds this much to the dodge chance (up to 0.9).
                    // OPENMW_RAGDOLL_DUEL_DODGE_LEARN (0 = off).
                    static const auto dodgeLearn_tuned = RagdollCore::tuned<float>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_DODGE_LEARN");
                        return text ? static_cast<float>(std::atof(text)) : 0.08f;
                    });
                    static const auto& dodgeLearn = dodgeLearn_tuned.get();
                    self.mDodgeBonus = dodgeLearn * selfBody->mHitsTaken;
                    self.mGuardBroken = selfBody->mGuardBroken;
                    self.mStaggered = selfBody->mStaggered;
                    // AI-02 fighter terms from the stats (read by the AI_* items).
                    {
                        RagdollCore::DuelStatsInput in;
                        in.mWeaponSkill = actorClass.getSkill(actor, skill);
                        in.mBlock = actorClass.getSkill(actor, ESM::Skill::Block);
                        if (actorClass.hasInventoryStore(actor))
                        {
                            const MWWorld::InventoryStore& inventory = actorClass.getInventoryStore(actor);
                            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                            in.mShield = left != inventory.end() && left->getType() == ESM::Armor::sRecordId;
                        }
                        in.mAgility = actorStats.getAttribute(ESM::Attribute::Agility).getModified();
                        in.mLuck = actorStats.getAttribute(ESM::Attribute::Luck).getModified();
                        in.mSpeed = actorStats.getAttribute(ESM::Attribute::Speed).getModified();
                        in.mWillpower = actorStats.getAttribute(ESM::Attribute::Willpower).getModified();
                        in.mFight = actorStats.getAiSetting(AiSetting::Fight).getModified();
                        in.mFlee = actorStats.getAiSetting(AiSetting::Flee).getModified();
                        if (target.getClass().isActor())
                            in.mLevelDifference = static_cast<float>(
                                actorStats.getLevel() - target.getClass().getCreatureStats(target).getLevel());
                        in.mFatigueTerm = actorStats.getFatigueTerm();
                        const RagdollCore::DuelStats terms = RagdollCore::duelStats(in);
                        self.mAttackSkill = terms.mAttack;
                        self.mGuardSkill = terms.mGuard;
                        self.mNerve = terms.mNerve;
                        self.mFootwork = terms.mFootwork;
                        const auto& health = actorStats.getHealth();
                        self.mHealth = health.getModified() > 0.0f
                            ? std::clamp(health.getCurrent() / health.getModified(), 0.0f, 1.0f)
                            : 1.0f;
                        // AI-02 item 3: when it tires and rests.
                        self.mWillpower = std::clamp(in.mWillpower / 100.0f, 0.0f, 1.0f);
                        self.mEndurance = std::clamp(
                            actorStats.getAttribute(ESM::Attribute::Endurance).getModified() / 100.0f, 0.0f, 1.0f);
                    }
                    // AI-02 item 5: the parry it just won (filled by the physics).
                    self.mSinceParryWon = selfBody->mSinceParryWon;
                    // AI-02 item 1a: seconds in the wheel's recover stage.
                    storage.mDuelWheelRecover
                        = selfBody->mWheelStage == 3 ? storage.mDuelWheelRecover + duration : 0.0f;
                    RagdollCore::DuelOpponentView opponent;
                    opponent.mDistance = distance;
                    if (const auto targetBody = getRagdollDuelView(target))
                    {
                        opponent.mReach = bodyReach(*targetBody);
                        opponent.mSwinging = targetBody->mTipSpeed > 300.0f;
                        opponent.mSinceSwing = targetBody->mSinceFast;
                        opponent.mSinceBounce = targetBody->mSinceBounce;
                        opponent.mOffBalance = targetBody->mOffBalance;
                        opponent.mDown = targetBody->mDown;
                        opponent.mWindingUp = targetBody->mWindingUp;
                        // Facing each other, its right is this fighter's left.
                        opponent.mBladeSide = -targetBody->mTipSide;
                        opponent.mCannotBlock = targetBody->mGuardBroken || targetBody->mStaggered;
                    }
                    else
                    {
                        const auto& targetStats = target.getClass().getCreatureStats(target);
                        opponent.mSwinging = targetStats.getAttackingOrSpell();
                        opponent.mDown = targetStats.getKnockedDown();
                    }
                    // AI-02 item 3: the target's fatigue share, as its own.
                    {
                        const auto& targetFatigue = target.getClass().getCreatureStats(target).getFatigue();
                        opponent.mFatigue = targetFatigue.getModified() > 0.0f
                            ? std::clamp(targetFatigue.getCurrent() / targetFatigue.getModified(), 0.0f, 1.0f)
                            : 1.0f;
                    }
                    // AI-02 item 2: target closing speed was sampled above before duelMaxDist
                    // (keeping high-speed approaches readable before 300 u); feed it in and
                    // measure own closing speed here.
                    {
                        const osg::Vec3f selfNow(actor.getRefData().getPosition().asVec3());
                        const osg::Vec3f targetNow(target.getRefData().getPosition().asVec3());
                        osg::Vec3f toSelf = selfNow - targetNow;
                        toSelf.z() = 0.0f;
                        const float gap = toSelf.normalize();
                        opponent.mClosing = storage.mDuelClosing;
                        // K2_AI_ARRIVE: its own speed toward the target, the same way.
                        const bool selfJumped = (selfNow - storage.mDuelSelfLast).length() > 120.0f;
                        if (wasDuelling && storage.mDuelSelfLastValid && !selfJumped && duration > 0.0f && gap > 0.0f)
                        {
                            const float own = std::clamp(
                                -((selfNow - storage.mDuelSelfLast) / duration) * toSelf, -900.0f, 900.0f);
                            storage.mDuelSelfClosing
                                += (own - storage.mDuelSelfClosing) * std::min(1.0f, duration / 0.1f);
                        }
                        else
                            storage.mDuelSelfClosing = 0.0f;
                        storage.mDuelSelfLast = selfNow;
                        storage.mDuelSelfLastValid = true;
                        self.mOwnClosing = storage.mDuelSelfClosing;
                    }
                    const RagdollCore::DuelPhase before = storage.mDuel.mPhase;
                    // OPENMW_RAGDOLL_DUEL_CHASE = retreat speed (units/s) that starts
                    // a chase (0 = no chase, the stage-1 tactics; see
                    // DuelTacticsSettings::mRetreatSpeed for the default).
                    static const auto tactics_tuned = RagdollCore::tuned<RagdollCore::DuelTacticsSettings>([] {
                        RagdollCore::DuelTacticsSettings value;
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_CHASE"))
                            value.mRetreatSpeed = static_cast<float>(std::atof(text));
                        // OPENMW_RAGDOLL_DUEL_CIRCLE = sideways share while
                        // measuring (0 = no footwork).
                        // OPENMW_RAGDOLL_DUEL_CIRCLE="share,lock gap".
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_CIRCLE"))
                            std::sscanf(text, "%f,%f", &value.mCircle, &value.mLockGap);
                        // OPENMW_RAGDOLL_DUEL_DODGE_SIDE = sideways share of a
                        // dodge (0 = straight back, the old give-ground).
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_DODGE_SIDE"))
                            value.mDodgeSide = static_cast<float>(std::atof(text));
                        // OPENMW_RAGDOLL_DUEL_DODGE_READ = units past reach within
                        // which a read wind-up is dodged with a committed step
                        // (DuelTacticsSettings::mDodgeRead; 0 = off, the old read
                        // of the cut). Needs OPENMW_RAGDOLL_DODGE for the step.
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_DODGE_READ"))
                            value.mDodgeRead = std::max(0.0f, static_cast<float>(std::atof(text)));
                        // OPENMW_RAGDOLL_DUEL_COMPOSED = "patience scale, back-off
                        // chance at skill 0, at skill 1" (build 59 bookmarks 4-5;
                        // off: 1,0,0).
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_COMPOSED"))
                            std::sscanf(text, "%f,%f,%f", &value.mPatienceScale, &value.mBackOffUnskilled,
                                &value.mBackOffSkilled);
                        // AI-02 (docs/ragdoll/designs/AI-02-smart-duel-ai.md), each item
                        // off when unset (or "0").
                        const auto aiKnob = [](const char* name) -> const char* {
                            const char* text = RagdollCore::tuningText(name);
                            return text && std::string_view(text) != "0" ? text : nullptr;
                        };
                        // OPENMW_RAGDOLL_AI_AIM = "lead s, hold share, depth, grace s" (item 1a,
                        // start 0.45,1,30,0.3).
                        if (const char* text = aiKnob("OPENMW_RAGDOLL_AI_AIM"))
                            value.mAim = std::sscanf(text, "%f,%f,%f,%f", &value.mAimLead, &value.mAimHoldShare,
                                             &value.mAimDepth, &value.mAimGrace)
                                >= 1;
                        // OPENMW_RAGDOLL_AI_THREAT = "1" or "charge speed u/s, threat min"
                        // (item 2; 1 = 180, 0.35).
                        if (const char* text = aiKnob("OPENMW_RAGDOLL_AI_THREAT"))
                        {
                            value.mThreat = true;
                            float speed = 0.0f, least = value.mThreatMin;
                            if (std::sscanf(text, "%f,%f", &speed, &least) >= 1 && speed > 1.0f)
                                value.mChargeSpeed = speed;
                            value.mThreatMin = least;
                        }
                        // OPENMW_RAGDOLL_AI_STAMINA = "pace, exploit below" (item 3, start 1.5,0.3).
                        if (const char* text = aiKnob("OPENMW_RAGDOLL_AI_STAMINA"))
                            value.mStamina
                                = std::sscanf(text, "%f,%f", &value.mStaminaPace, &value.mStaminaExploit) >= 1;
                        // OPENMW_RAGDOLL_AI_RIPOSTE = "window s, chance A0, A100, wind share"
                        // (item 5, start 0.6,0.3,0.9,0.5; window 0 = off).
                        if (const char* text = aiKnob("OPENMW_RAGDOLL_AI_RIPOSTE"))
                            std::sscanf(text, "%f,%f,%f,%f", &value.mRiposteWindow, &value.mRiposteChance0,
                                &value.mRiposteChance100, &value.mRiposteWindShare);
                        // Tighter duel cadence (review 12-01: Imperial Guard waited 9.3 s
                        // between strikes on a Guar because K2_AI_SPACE x1.5 patience +
                        // 3.5 s calm patience + 40 u hold margin + 0.9 s random cooldown
                        // stacked). Keep composed spacing while making fighters decisively
                        // press and exchange blows against both NPCs and the player.
                        value.mPatienceCalm = 1.75f;
                        value.mPatienceFierce = 0.65f;
                        value.mStepOut = 0.35f;
                        value.mGetUpRest = 0.75f;
                        value.mRetreatSpeed = 85.0f;
                        value.mRetreatTime = 0.35f;
                        value.mPatienceScale *= 0.7f;
                        value.mMargin = 22.0f;
                        // Winded/low-fatigue fighters stay in the fight instead of
                        // hiding in DuelPhase::Recover ("catching breath"): keep
                        // Recover strictly for sparing downed foes, while winded
                        // (< 12%) fighters switch off combos to telegraphed single swings.
                        value.mTiredBelow = 0.0f;
                        value.mRestedAbove = 0.0f;
                        value.mMaxRecoverTime = 1.75f;
                        value.mRecoverCooldownTime = 5.5f;
                        value.mNoPatienceBelowFatigue = 0.0f;
                        return value;
                    });
                    static const auto& tactics = tactics_tuned.get();
                    // K2_AI_ARRIVE (settled, was a switch) = "deceleration u/s^2,
                    // strike hold share" (DuelTacticsSettings::mArriveDecel; 0 = off).
                    // K2_AI_ARRIVE, settled (was a switch, "900,0").
                    static constexpr std::array<float, 2> arriveSettled{ 900.0f, 0.0f };
                    RagdollCore::DuelTacticsSettings arriving = tactics;
                    arriving.mArriveDecel = arriveSettled[0];
                    arriving.mStrikeHold = arriveSettled[1];
                    // K2_AI_PRESS, _STEP_OUT, _BACK_CUT, _STAGGER_CUT (registry,
                    // DuelPressSettings): attacks that chain, a shorter step-out,
                    // cuts while backing from a charge and through a stagger.
                    static const auto press_tuned = RagdollCore::tuned([] { return RagdollCore::duelPressSettings(); });
                    arriving.mPress = press_tuned.get();
                    // ROLL-02: nimble fighters without a shield read a wind-up and burst out of it
                    // (mDodgeRead, off for the rest); the body makes that a combat roll, by the same rule
                    // (evaluateCombatRollPolicy). With it off for everyone no NPC ever asked for a dodge.
                    if (!(arriving.mDodgeRead > 0.0f) && actorClass.isNpc()
                        && (actorClass.getSkill(actor, ESM::Skill::Acrobatics) >= 45.0f
                            || actorStats.getAttribute(ESM::Attribute::Agility).getModified() >= 55.0f))
                    {
                        const MWWorld::InventoryStore& worn = actorClass.getInventoryStore(actor);
                        const auto left = worn.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        if (left == worn.end() || left->getType() != ESM::Armor::sRecordId)
                            arriving.mDodgeRead = 25.0f;
                    }
                    // Higher-level skilled fighters press harder, wait less between
                    // exchanges, and close tighter instead of passively circling;
                    // weak (level <= 5 or low skill) fighters pause longer and start
                    // slower, while apex (level 30..50) fighters tighten cadence further.
                    if (threatRank > 0.0f)
                    {
                        arriving.mPatienceCalm *= (1.0f - 0.32f * threatRank);
                        arriving.mPatienceFierce *= (1.0f - 0.38f * threatRank);
                        arriving.mStepOut *= (1.0f - 0.25f * threatRank);
                        arriving.mMargin *= (1.0f - 0.35f * threatRank);
                        arriving.mRetreatTime *= (1.0f - 0.40f * threatRank);
                    }
                    if (weakFactor > 0.0f)
                    {
                        arriving.mPatienceCalm *= (1.0f + 1.35f * weakFactor);
                        arriving.mPatienceFierce *= (1.0f + 1.75f * weakFactor);
                        arriving.mStepOut *= (1.0f + 1.00f * weakFactor);
                        arriving.mReactionSlow += 0.35f * weakFactor;
                        arriving.mOpeningWindow *= (1.0f - 0.50f * weakFactor);
                    }
                    if (threatApex > 0.0f)
                    {
                        arriving.mPatienceCalm *= (1.0f - 0.50f * threatApex);
                        arriving.mPatienceFierce *= (1.0f - 0.55f * threatApex);
                        arriving.mStepOut *= (1.0f - 0.45f * threatApex);
                        arriving.mMargin *= (1.0f - 0.35f * threatApex);
                        arriving.mOpeningWindow *= (1.0f + 0.25f * threatApex);
                    }
                    // AI-02 item 1a (AI_AIM): its own attack lasts as long as the
                    // wheel's wind-up and cut (and the recover's first 0.2 s), not
                    // only the animation's attack (NPCHIT-01 10-07: that ended first,
                    // so it stepped out before the cut started).
                    if (tactics.mAim)
                    {
                        const int stage = selfBody->mWheelStage;
                        if (stage == 1 && storage.mDuelPrevWheelStage == 2)
                            storage.mDuelWheelTime = 0.0f;
                        storage.mDuelPrevWheelStage = stage;
                        storage.mDuelWheelTime = stage == 1 || stage == 2 ? storage.mDuelWheelTime + duration : 0.0f;
                        // At most 1.5 s per cut: a stalled wind-up must not hold the
                        // step-in for ever (review 10-08), while a 2nd/3rd combo cut
                        // resets the watchdog at its Cut->Wind handoff.
                        self.mAttacking = self.mAttacking || ((stage == 1 || stage == 2) && storage.mDuelWheelTime < 1.5f)
                            || (stage == 3 && storage.mDuelWheelRecover < 0.2f);
                        self.mStrikeLead = tactics.mAimLead;
                    }
                    storage.mDuelSinceDown
                        = (selfBody->mDown || selfBody->mGetUpRolling) ? 0.0f : storage.mDuelSinceDown + duration;
                    self.mSinceDown = storage.mDuelSinceDown;
                    // K2_GETUP_REACT: within 1.2 s back on its feet, if still armed
                    // for this fall and attacked by the opponent, decide once per fall.
                    bool getUpRolledThisFrame = false;
                    if (RagdollCore::getUpReactEnabled() && !selfBody->mDown && selfBody->mGetUpPostStand
                        && selfBody->mGetUpReactArmed)
                    {
                        const GetUpReactOutcome react = tryEvaluateGetUpReaction(
                            actor, target, storage, characterController, *selfBody, getNavigatorFlags(actor));
                        if (react == GetUpReactOutcome::Rolled)
                            getUpRolledThisFrame = true;
                        else if (react == GetUpReactOutcome::StrikeNow)
                            self.mGetUpStrike = true;
                    }
                    else if (RagdollCore::getUpReactEnabled() && !selfBody->mDown && selfBody->mGetUpStrikePending)
                    {
                        if (self.mAttacking)
                            clearRagdollGetUpStrikePending(actor);
                        else
                        {
                            const osg::Vec3f toT = target.getRefData().getPosition().asVec3()
                                - actor.getRefData().getPosition().asVec3();
                            osg::Vec3f flatToT(toT.x(), toT.y(), 0.0f);
                            const float flatLen = flatToT.normalize();
                            const float yaw = actor.getRefData().getPosition().rot[2];
                            const float facingDot
                                = flatLen > 1.0f ? (osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.0f) * flatToT) : 1.0f;
                            if (distance <= self.mReach + 12.0f && facingDot >= 0.45f)
                                self.mGetUpStrike = true;
                        }
                    }
                    if (getUpRolledThisFrame)
                    {
                        storage.stopCombatMove();
                        storage.mReadyToAttack = false;
                        storage.mMovement.mPosition[0] = 0.0f;
                        storage.mMovement.mPosition[1] = 0.0f;
                        storage.mDuelRun = false;
                        return false;
                    }
                    // Measure local ledge clearance once before tactics so a fighter
                    // backed against a platform rim flips circling onto walkable ground
                    // and fights back instead of freezing on refused dodges.
                    const osg::Vec3f duelToTarget = target.getRefData().getPosition().asVec3()
                        - actor.getRefData().getPosition().asVec3();
                    osg::Vec3f duelAway(-duelToTarget.x(), -duelToTarget.y(), 0.0f);
                    const bool duelHasDir = duelAway.normalize() > 1.0f;
                    const osg::Vec3f duelRight(-duelAway.y(), duelAway.x(), 0.0f);
                    const DetourNavigator::Flags duelNavFlags = getNavigatorFlags(actor);
                    const float preBackRoom = duelHasDir ? stepRoom(actor, duelNavFlags, duelAway) : 96.0f;
                    const float preRightRoom = duelHasDir ? stepRoom(actor, duelNavFlags, duelRight) : 96.0f;
                    const float preLeftRoom = duelHasDir ? stepRoom(actor, duelNavFlags, -duelRight) : 96.0f;
                    if (duelHasDir)
                    {
                        const bool backDrop56 = preBackRoom < 56.0f && directionEndsAtDropOrWater(actor, duelAway, 96.0f);
                        const bool backDrop96 = !backDrop56 && preBackRoom < 96.0f
                            && std::min(preLeftRoom, preRightRoom) < 56.0f
                            && directionEndsAtDropOrWater(actor, duelAway, 96.0f);
                        const bool sideDrop56 = backDrop96
                            && ((preLeftRoom < 56.0f && directionEndsAtDropOrWater(actor, -duelRight, 96.0f))
                                || (preRightRoom < 56.0f && directionEndsAtDropOrWater(actor, duelRight, 96.0f)));
                        self.mCornered = backDrop56 || sideDrop56;
                        if (storage.mDuel.mCircleSide > 0.0f && preRightRoom <= 24.0f && preLeftRoom > 24.0f)
                        {
                            storage.mDuel.mCircleSide = -1.0f;
                            storage.mDuel.mCircleLeft = 1.5f;
                        }
                        else if (storage.mDuel.mCircleSide < 0.0f && preLeftRoom <= 24.0f && preRightRoom > 24.0f)
                        {
                            storage.mDuel.mCircleSide = 1.0f;
                            storage.mDuel.mCircleLeft = 1.5f;
                        }
                    }
                    if (self.mCornered != storage.mDuelCornered)
                    {
                        storage.mDuelCornered = self.mCornered;
                        Log(Debug::Info) << "RAGDOLL_DUEL_CORNERED actor=" << actor.getCellRef().getRefId()
                                         << " cornered=" << (self.mCornered ? 1 : 0)
                                         << " back=" << static_cast<int>(preBackRoom)
                                         << " left=" << static_cast<int>(preLeftRoom)
                                         << " right=" << static_cast<int>(preRightRoom);
                    }
                    auto out = RagdollCore::stepDuelTactics(storage.mDuel, self, opponent, duration, arriving);
                    // K2_AI_BEARINGS: not at a run while it gets its bearings.
                    static const auto bearings_tuned = RagdollCore::tuned([] { return RagdollCore::duelBearingsPace(); });
                    RagdollCore::limitToBearings(out, selfBody->mGettingBearings, bearings_tuned.get());
                    // RXN2_HOLD_CAPSULE: not moved at all while its stagger plan steps.
                    RagdollCore::holdForStaggerPlan(out, selfBody->mStaggerPlanActive, RagdollCore::staggerHoldOn());
                    storage.stopCombatMove();
                    storage.mShouldApproach = false;
                    storage.mMovement.mPosition[0] = out.mStrafe;
                    bool crowdHold = false;
                    if (crowdEnabled())
                    {
                        // CROWD: room round the target; no cut through an ally.
                        const auto crowd = stepCrowd(actor, target, temper);
                        if (crowd.mHasOthers)
                        {
                            storage.mMovement.mPosition[0]
                                = std::clamp(out.mStrafe + crowd.mStrafe, -1.0f, 1.0f);
                            crowdHold = crowd.mAllyInLine;
                            if (crowdHold && std::abs(crowd.mStrafe) < 0.3f)
                                storage.mMovement.mPosition[0]
                                    = temper ? temper->mSide : (actor.mRef < target.mRef ? 1.0f : -1.0f);
                        }
                    }
                    storage.mMovement.mPosition[1] = out.mForward;
                    // Defensive/evasive steps (sideways, backpedal, circling, dodge)
                    // use strict stepRoom; deliberate forward pursuit steps use
                    // pursuitForwardRoom (refuses > 300 u drops and deep water only).
                    if (duelHasDir)
                    {
                        const osg::Vec3f& toTarget = duelToTarget;
                        const osg::Vec3f& away = duelAway;
                        const osg::Vec3f& right = duelRight;
                        const DetourNavigator::Flags flags = duelNavFlags;
                        float& strafe = storage.mMovement.mPosition[0];
                        float& forward = storage.mMovement.mPosition[1];
                        const float rawStrafe = strafe;
                        const float rawForward = forward;
                        const float rightShare = RagdollCore::crowdStepShare(preRightRoom);
                        const float leftShare = RagdollCore::crowdStepShare(preLeftRoom);
                        const float backShare = RagdollCore::crowdStepShare(preBackRoom);
                        const float fwdPursuitRoom = std::min(
                            pursuitForwardRoom(actor, flags, -away, targetGroundZ(target)),
                            duelPathForwardRoom);
                        const float flatDist = osg::Vec2f(toTarget.x(), toTarget.y()).length();
                        const float fwdShare = RagdollCore::crowdForwardShare(fwdPursuitRoom, flatDist, toTarget.z());
                        if (strafe != 0.0f)
                        {
                            const float strafeShare = strafe > 0.0f ? rightShare : leftShare;
                            const float oppShare = strafe > 0.0f ? leftShare : rightShare;
                            // Stepping round an ally, circling, or dodging on a bridge/platform:
                            // if the chosen side is a drop-off, redirect onto the opposite safe side.
                            if ((crowdHold || forward <= 0.05f) && strafeShare < 0.25f && oppShare >= 0.25f)
                                strafe = (strafe > 0.0f ? -std::abs(strafe) : std::abs(strafe)) * oppShare;
                            else
                                strafe *= strafeShare;
                        }
                        if (forward < 0.0f)
                            forward *= backShare;
                        else if (forward > 0.0f)
                        {
                            forward *= fwdShare;
                            if (fwdShare < 0.5f)
                                out.mRun = false;
                        }
                        // Combined diagonal ledge check: checking strafe and forward separately
                        // can still allow a diagonal step off the corner of a narrow platform.
                        if (std::abs(strafe) > 0.05f && std::abs(forward) > 0.05f)
                        {
                            osg::Vec3f combDir = right * strafe + (-away) * forward;
                            if (combDir.normalize() > 1e-3f)
                            {
                                const float combShare = RagdollCore::crowdStepShare(stepRoom(actor, flags, combDir));
                                if (combShare < 0.25f)
                                {
                                    const float fShare = forward > 0.0f ? fwdShare : backShare;
                                    const float sShare = strafe > 0.0f ? rightShare : leftShare;
                                    if (fShare >= sShare && fShare >= 0.25f)
                                        strafe = 0.0f;
                                    else if (sShare >= 0.25f)
                                        forward = 0.0f;
                                    else
                                    {
                                        strafe = 0.0f;
                                        forward = 0.0f;
                                    }
                                }
                                else if (combShare < 1.0f)
                                {
                                    strafe *= combShare;
                                    forward *= combShare;
                                }
                            }
                        }
                        // Narrow-ledge / bridge-rim rescue: if clamping sideways or backpedaling
                        // pinned movement to zero on a railing edge, step back onto walkable
                        // ground instead of freezing at asked=0.
                        if (std::abs(strafe) < 0.05f && std::abs(forward) < 0.05f && !selfBody->mStaggerPlanActive
                            && (std::abs(rawStrafe) > 0.15f || rawForward < -0.15f))
                        {
                            const float bestSideSign = rightShare >= leftShare ? 1.0f : -1.0f;
                            const float bestSideShare = std::max(rightShare, leftShare);
                            if (crowdHold && bestSideShare >= 0.25f)
                                strafe = bestSideSign * 0.65f * bestSideShare;
                            else if (bestSideShare >= 0.25f && distance <= self.mReach * 0.85f)
                                strafe = bestSideSign * 0.65f * bestSideShare;
                            else if (distance > self.mReach * 0.65f && fwdShare >= 0.25f)
                                forward = 0.65f * fwdShare;
                            else if (bestSideShare >= 0.25f)
                                strafe = bestSideSign * 0.65f * bestSideShare;
                        }
                        // A read dodge's committed step (AI dodges, DODGE_READ).
                        if (out.mDodgeBurst)
                        {
                            osg::Vec3f direction = right * out.mDodgeSideways + away * out.mDodgeBack;
                            if (direction.normalize() > 0.0f
                                && RagdollCore::crowdStepShare(stepRoom(actor, flags, direction)) > 0.0f)
                                MWBase::Environment::get().getWorld()->requestActorRagdollDodge(actor, direction);
                        }
                    }
                    storage.mReadyToAttack = out.mAttack && !crowdHold;
                    storage.mDuelRun = out.mRun;
                    // AI-02 item 2: a backpedal from a charge raises the guard.
                    storage.mDuelGuardWanted = out.mGuard;
                    if (out.mGuard)
                        requestRagdollAiGuard(actor, 0.3f);
                    // AI-02 item 5: the vanilla 0.1-1.0 s attack cooldown
                    // (updateAttack) would eat the riposte window.
                    if (out.mReason == "riposte" || out.mAttackNow)
                        storage.mAttackCooldown = 0.0f;
                    storage.mStrikeReply = out.mReason == "riposte" || out.mAttackNow || out.mRiposte;
                    // K2_AI_STAGGER_CUT: the reaction lets its weapon arm go.
                    if (out.mFightThrough)
                        requestRagdollAiFightThrough(actor);
                    // ... and only a decided riposte winds up short (review 10-08:
                    // every attack in the window did, also after a "no").
                    if (out.mRiposte)
                        requestRagdollAiRiposte(actor);
                    storage.mDuelGap = distance;
                    storage.mDuelThreatRank = threatRank;
                    storage.mDuelThreatApex = threatApex;
                    storage.mDuelWeakFactor = weakFactor;
                    storage.mDuelOppRecovering
                        = (!opponent.mSwinging && opponent.mSinceSwing < arriving.mOpeningWindow)
                        || opponent.mSinceBounce < 0.5f;
                    storage.mDuelOppOffBalance = opponent.mOffBalance;
                    storage.mDuelOppTired = opponent.mFatigue < 0.30f;
                    storage.mDuelOppGuardBroken = opponent.mCannotBlock;
                    storage.mDuelOppDowned = opponent.mDown;
                    storage.mDuelLastRiposte = out.mRiposte;
                    actorStats.setMovementFlag(CreatureStats::Flag_Run, out.mRun);
                    const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
                    osg::Vec3f aimPos(target.getRefData().getPosition().asVec3());
                    osg::Vec3f trackedVel = storage.mDuelTargetVel;
                    const float velCap = 360.0f + 1040.0f * threatRank;
                    if (trackedVel.length() > velCap)
                        trackedVel *= (velCap / trackedVel.length());
                    const float targetSpd = trackedVel.length();
                    if (threatRank > 0.0f
                        && (selfBody->mWheelStage == 1 || selfBody->mWheelStage == 2 || out.mAttack
                            || targetSpd > 260.0f))
                    {
                        const bool activeSwing = selfBody->mWheelStage == 1 || selfBody->mWheelStage == 2 || out.mAttack;
                        float leadSec = activeSwing
                            ? RagdollCore::threatAimLeadSeconds(threatRank, selfBody->mWheelStage == 1, 0.35f,
                                  selfBody->mWheelStage == 2, 0.25f, 0.28f, 0.08f, 0.14f)
                            : (0.16f * threatRank * std::clamp((targetSpd - 260.0f) / 400.0f, 0.0f, 1.0f));
                        // Never lead a straight-closing target past our own strike plane
                        // (which would flip aimPos behind our back and spin us away).
                        const float flatDist = osg::Vec2f(aimPos.x() - actorPos.x(), aimPos.y() - actorPos.y()).length();
                        if (storage.mDuelClosing > 50.0f)
                            leadSec = std::min(leadSec, std::max(0.0f, (flatDist - 38.0f) / storage.mDuelClosing));
                        osg::Vec3f offset = trackedVel * leadSec;
                        const float len = offset.length();
                        const float maxOff = 90.0f + (targetSpd > 260.0f ? 220.0f * threatRank : 0.0f);
                        if (len > maxOff)
                            offset *= (maxOff / len);
                        aimPos += offset;
                    }
                    storage.mMovement.mRotation[2] = getZAngleToDir(aimPos - actorPos);
                    updateActorsMovement(actor, target, duration, storage);
                    static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_DAMAGE_TRACE") != nullptr; });
                    static const auto& trace = trace_tuned.get();
                    // Dodges are logged too (they keep the phase).
                    const bool dodging = out.mReason == "side-step" || out.mReason == "give ground";
                    // ... and each immediate attack (press, back cut, stagger cut), once.
                    const bool attackNowNew = out.mAttackNow && out.mReason != storage.mDuelNowLogged;
                    storage.mDuelNowLogged = out.mAttackNow ? out.mReason : std::string_view();
                    if (trace
                        && (out.mPhase != before || !wasDuelling || (dodging && !storage.mDuelDodgeLogged)
                            || attackNowNew))
                        Log(Debug::Info) << "RAGDOLL_DUEL actor=" << actor.getCellRef().getRefId()
                                         << " phase=" << RagdollCore::duelPhaseName(out.mPhase)
                                         << " reason=" << out.mReason << " distance=" << static_cast<int>(distance)
                                         << " fatigue=" << self.mFatigue << " closing=" << opponent.mClosing;
                    storage.mDuelDodgeLogged = dodging;
                    // AI-02 trace: one line per decision (OPENMW_RAGDOLL_AI_TRACE=1).
                    static const auto ai2Trace_tuned = RagdollCore::tuned<bool>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_TRACE");
                        return text && std::atoi(text) != 0;
                    });
                    static const auto& ai2Trace = ai2Trace_tuned.get();
                    if (ai2Trace)
                    {
                        if (!out.mThreatRead.empty())
                            Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId()
                                             << " what=threat T=" << out.mThreat << " N=" << self.mNerve
                                             << " response=" << out.mThreatRead
                                             << " closing=" << static_cast<int>(opponent.mClosing)
                                             << " distance=" << static_cast<int>(distance);
                        if (out.mPaceRead)
                            Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId()
                                             << " what=pace fatigue=" << self.mFatigue
                                             << " patience=" << storage.mDuel.mPatience
                                             << " foe=" << opponent.mFatigue;
                        if (!out.mStaggerRead.empty())
                            Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId()
                                             << " what=stagger-cut chosen=" << out.mStaggerRead
                                             << " distance=" << static_cast<int>(distance);
                        if (!out.mRiposteRead.empty())
                            Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId()
                                             << " what=riposte chosen=" << out.mRiposteRead
                                             << " chance=" << out.mRiposteChance << " since=" << self.mSinceParryWon
                                             << " distance=" << static_cast<int>(distance);
                    }
                }
            }

            if (!storage.mDuelActive)
            {
                storage.mDuel.mInterceptCooldown = std::max(0.0f, storage.mDuel.mInterceptCooldown - duration);
                if (storage.mDuelCornered)
                {
                    storage.mDuelCornered = false;
                    Log(Debug::Info) << "RAGDOLL_DUEL_CORNERED actor=" << actor.getCellRef().getRefId()
                                     << " cornered=0 back=-1 left=-1 right=-1";
                }
            }
            // Direct pursuit when Detour has no path (e.g., player jumped off a <= 300 u
            // ledge with no stairs, or stood in knee-deep water beyond swim/walk navmesh).
            // If the fighter fails to come >= 30 u closer within 2.0 s, stop direct chase
            // for 6.0 s and let the old no-path flight rule decide.
            const bool directChaseCandidate = !isRangedCombat && storage.mLOS && !storage.mReadyToAttack
                && !mPathFinder.isPathConstructed()
                && (!storage.mDuelActive
                    || storage.mDuel.mPhase == RagdollCore::DuelPhase::Approach
                    || storage.mDuel.mPhase == RagdollCore::DuelPhase::Chase);
            if (directChaseCandidate && storage.mDirectChaseCooldown <= 0.0f)
            {
                const bool canDirect = canPursueDirectly(actor, target, getNavigatorFlags(actor));
                if (canDirect || storage.mDirectChaseActive)
                {
                    const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
                    const osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());
                    const float chaseDist = (targetPos - actorPos).length();
                    if (!storage.mDirectChaseActive)
                    {
                        storage.mDirectChaseActive = true;
                        storage.mDirectChaseBestDist = chaseDist;
                        storage.mDirectChaseStallTime = 0.0f;
                    }
                    else if (chaseDist <= storage.mDirectChaseBestDist - 30.0f)
                    {
                        storage.mDirectChaseBestDist = chaseDist;
                        storage.mDirectChaseStallTime = 0.0f;
                    }
                    else
                    {
                        storage.mDirectChaseStallTime += duration;
                    }

                    if (storage.mDirectChaseStallTime >= 2.0f)
                    {
                        storage.mDirectChaseActive = false;
                        storage.mDirectChaseStallTime = 0.0f;
                        storage.mDirectChaseCooldown = 6.0f;
                        storage.mActionCooldown = 0.0f;
                        storage.mDuelActive = false;
                        storage.stopCombatMove();
                        storage.mMovement.mPosition[0] = 0.0f;
                        storage.mMovement.mPosition[1] = 0.0f;
                        auto& move = actor.getClass().getMovementSettings(actor);
                        move.mPosition[0] = 0.0f;
                        move.mPosition[1] = 0.0f;
                        Log(Debug::Info) << "RAGDOLL_DIRECT_CHASE_GIVEUP actor=" << actor.getCellRef().getRefId()
                                         << " dist=" << static_cast<int>(chaseDist);
                    }
                    else if (canDirect && !storage.mDuelActive)
                    {
                        storage.stopCombatMove();
                        storage.mMovement.mPosition[0] = 0.0f;
                        storage.mMovement.mPosition[1] = 1.0f;
                        storage.mMovement.mRotation[0]
                            = getXAngleToDir(MWBase::Environment::get().getWorld()->aimToTarget(actor, target, false));
                        storage.mMovement.mRotation[2] = getZAngleToDir(targetPos - actorPos);
                        actorStats.setMovementFlag(CreatureStats::Flag_Run, true);
                        updateActorsMovement(actor, target, duration, storage);
                    }
                }
            }
            else
            {
                storage.mDirectChaseActive = false;
                storage.mDirectChaseStallTime = 0.0f;
            }

            storage.updateCombatMove(duration);
            // MAGIC-DESIGN.md Rule 11 (OPENMW_RAGDOLL_SPELL_AI): powered NPC ranged
            // spellcasters hold casting distance (~260-430 u), backpedal cleanly when
            // rushed (escaping laterally if backed against a wall/cliff), and weave
            // gently between casts instead of standing frozen like turrets.
            static const auto casterAi_tuned = RagdollCore::tuned([] { return RagdollCore::casterTacticsSettings(); });
            if (casterAi_tuned.get().mEnabled && isRangedCombat && storage.mLOS && storage.mReadyToAttack
                && actorStats.getDrawState() == DrawState::Spell
                && MWBase::Environment::get().getWorld()->isPoweredRagdoll(actor))
            {
                const MWBase::World* world = MWBase::Environment::get().getWorld();
                const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
                const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
                osg::Vec3f away(selfPos.x() - targetPos.x(), selfPos.y() - targetPos.y(), 0.0f);
                if (away.normalize() > 1.0f)
                {
                    const osg::Vec3f right(-away.y(), away.x(), 0.0f);
                    const DetourNavigator::Flags flags = getNavigatorFlags(actor);
                    bool targetRanged = false;
                    if (target.getClass().isActor())
                    {
                        const auto tDraw = target.getClass().getCreatureStats(target).getDrawState();
                        if (tDraw == DrawState::Spell)
                            targetRanged = true;
                        else if (tDraw == DrawState::Weapon && target.getClass().hasInventoryStore(target))
                        {
                            ESM::RefId wType;
                            MWWorld::ContainerStoreIterator wSlot = MWMechanics::getActiveWeapon(target, &wType);
                            if (isWeaponType(wType))
                                ActionWeapon(*wSlot).getCombatRange(targetRanged);
                        }
                    }
                    RagdollCore::CasterTacticsInput cIn;
                    cIn.mDt = duration;
                    cIn.mDistance = getDistanceToBounds(actor, target);
                    cIn.mTargetUsesRanged = targetRanged;
                    cIn.mTargetDown = target.getClass().isActor()
                        && target.getClass().getCreatureStats(target).getKnockedDown();
                    cIn.mSelfCasting = actorStats.getAttackingOrSpell();
                    cIn.mSelfUnderwater = world->isUnderwater(MWWorld::ConstPtr(actor), 0.5f);
                    cIn.mBackRoom = stepRoom(actor, flags, away);
                    cIn.mLeftRoom = stepRoom(actor, flags, -right);
                    cIn.mRightRoom = stepRoom(actor, flags, right);
                    const auto cOut = RagdollCore::stepCasterTactics(storage.mCasterTactics, cIn, casterAi_tuned.get());
                    if (cOut.mOverrideMovement)
                    {
                        storage.mMovement.mPosition[0] = cOut.mStrafe;
                        storage.mMovement.mPosition[1] = cOut.mForward;
                        actorStats.setMovementFlag(CreatureStats::Flag_Run, cOut.mRun);
                    }
                }
            }
            storage.mRotateMove = false;
            if (storage.mReadyToAttack)
            {
                MWBase::World* world = MWBase::Environment::get().getWorld();
                const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
                osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());
                const osg::Vec3f targetRelativePos = world->aimToTarget(actor, target, isRangedCombat);
                storage.mMovement.mRotation[0] = getXAngleToDir(targetRelativePos);
                // Preserve high-rank lead aim on fast targets instead of overwriting
                // duelTactics' leaded rotation with raw targetPos.
                if (storage.mDuelActive && storage.mDuelThreatRank > 0.0f && storage.mDuelTargetVel.length() > 260.0f)
                {
                    osg::Vec3f trackedVel = storage.mDuelTargetVel;
                    const float velCap = 360.0f + 1040.0f * storage.mDuelThreatRank;
                    if (trackedVel.length() > velCap)
                        trackedVel *= (velCap / trackedVel.length());
                    float leadSec = RagdollCore::threatAimLeadSeconds(
                        storage.mDuelThreatRank, false, 0.0f, false, 0.0f, 0.28f, 0.08f, 0.14f);
                    const float flatDist = osg::Vec2f(targetPos.x() - actorPos.x(), targetPos.y() - actorPos.y()).length();
                    if (storage.mDuelClosing > 50.0f)
                        leadSec = std::min(leadSec, std::max(0.0f, (flatDist - 38.0f) / storage.mDuelClosing));
                    osg::Vec3f offset = trackedVel * leadSec;
                    const float len = offset.length();
                    const float maxOff = 90.0f + 220.0f * storage.mDuelThreatRank;
                    if (len > maxOff)
                        offset *= (maxOff / len);
                    targetPos += offset;
                }
                // using targetRelativePos results in spastic movements since the head is animated
                storage.mMovement.mRotation[2] = getZAngleToDir(targetPos - actorPos);
                updateActorsMovement(actor, target, duration, storage);
                if (storage.mRotateMove)
                    return false;
            }

            // Close-range combat detour (e.g. stepping around a narrow arcade
            // pillar at < 260 u with LOS): keep facing the target and sidestep/arc
            // along the Detour waypoint in local axes instead of whipping 180 deg
            // back-to-player when Detour alternates sides of the pillar.
            if (storage.mDuelPath.mFollowing && !isRangedCombat && storage.mLOS
                && !mPathFinder.getPath().empty()
                && MWBase::Environment::get().getWorld()->isPoweredRagdoll(actor))
            {
                const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
                const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
                osg::Vec2f toTarget(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y());
                const float dist2d = toTarget.length();
                if (dist2d > 1.0f && dist2d < 260.0f)
                {
                    toTarget /= dist2d;
                    zTurn(actor, getZAngleToDir(targetPos - selfPos));
                    const osg::Vec3f nextPt = *mPathFinder.getPath().begin();
                    osg::Vec2f toNext(nextPt.x() - selfPos.x(), nextPt.y() - selfPos.y());
                    if (toNext.length() > 1.0f)
                    {
                        toNext.normalize();
                        const float yaw = actor.getRefData().getPosition().rot[2];
                        const osg::Vec2f bodyFwd(std::sin(yaw), std::cos(yaw));
                        const osg::Vec2f bodyRight(bodyFwd.y(), -bodyFwd.x());
                        const float rawFwd = toNext * bodyFwd;
                        const float rawSide = toNext * bodyRight;
                        const DetourNavigator::Flags navFlags = getNavigatorFlags(actor);
                        const osg::Vec3f rightWorld(bodyRight.x(), bodyRight.y(), 0.0f);
                        const bool behindArc = rawFwd < -0.45f && std::abs(rawSide) < 0.50f;
                        const float rightRoom
                            = (behindArc || rawSide > 0.0f) ? stepRoom(actor, navFlags, rightWorld) : 0.0f;
                        const float leftRoom
                            = (behindArc || rawSide < 0.0f) ? stepRoom(actor, navFlags, -rightWorld) : 0.0f;
                        const bool preferRight = ((reinterpret_cast<std::uintptr_t>(actor.mRef) >> 4) & 1u) != 0;
                        const RagdollCore::CloseDetourStep step
                            = RagdollCore::resolveCloseDetourStep(rawSide, rawFwd, rightRoom, leftRoom, preferRight);
                        auto& move = actor.getClass().getMovementSettings(actor);
                        move.mPosition[0] = step.mSide;
                        move.mPosition[1] = step.mForward;
                    }
                }
            }

            // Narrow-bridge / ledge guard on path-mode obstacle evasion:
            // ObstacleCheck::takeEvasiveAction can inject blind sideways, forward, or
            // backward steps for NPCs or creatures on a narrow bridge or platform.
            if (!storage.mDuelActive && !isRangedCombat && mObstacleCheck.isEvading())
            {
                auto& move = actor.getClass().getMovementSettings(actor);
                const float yaw = actor.getRefData().getPosition().rot[2];
                const osg::Vec3f bodyFwd(std::sin(yaw), std::cos(yaw), 0.0f);
                const osg::Vec3f bodyRight(bodyFwd.y(), -bodyFwd.x(), 0.0f);
                const DetourNavigator::Flags navFlags = getNavigatorFlags(actor);
                if (std::abs(move.mPosition[0]) > 0.05f)
                {
                    const osg::Vec3f sideDir = move.mPosition[0] > 0.0f ? bodyRight : -bodyRight;
                    move.mPosition[0] *= RagdollCore::crowdStepShare(stepRoom(actor, navFlags, sideDir));
                }
                if (std::abs(move.mPosition[1]) > 0.05f)
                {
                    const osg::Vec3f fbDir = move.mPosition[1] > 0.0f ? bodyFwd : -bodyFwd;
                    move.mPosition[1] *= RagdollCore::crowdStepShare(stepRoom(actor, navFlags, fbDir));
                }
                if (std::abs(move.mPosition[0]) > 0.05f && std::abs(move.mPosition[1]) > 0.05f)
                {
                    osg::Vec3f comb = bodyRight * move.mPosition[0] + bodyFwd * move.mPosition[1];
                    if (comb.normalize() > 1e-3f)
                    {
                        const float combShare = RagdollCore::crowdStepShare(stepRoom(actor, navFlags, comb));
                        move.mPosition[0] *= combShare;
                        move.mPosition[1] *= combShare;
                    }
                }
            }

            // CROWD up stairs: following the path behind an ally, it queues:
            // no cut through the ally's back, and it walks up only while the
            // one ahead is far enough on.
            if (storage.mDuelPath.mFollowing && crowdEnabled() && !isRangedCombat)
            {
                const auto crowd = stepCrowd(actor, target, temper);
                if (crowd.mAllyInLine)
                    storage.mReadyToAttack = false;
                float& forward = actor.getClass().getMovementSettings(actor).mPosition[1];
                if (forward > 0.0f)
                    forward *= RagdollCore::crowdQueueForward(crowd.mAllyAhead);
            }

            // STRIKE_ALLY_ARC (lead 03:36): who else stands in this strike's arc.
            storage.mAllyArc = {};
            if (const auto& allyArc = allyArcTuned(); allyArc && !isRangedCombat && storage.mReadyToAttack)
            {
                const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
                osg::Vec3f toTarget = target.getRefData().getPosition().asVec3() - selfPos;
                toTarget.z() = 0.0f;
                const float targetDistance = toTarget.normalize();
                if (targetDistance > 1.0f)
                {
                    const osg::Vec3f right(toTarget.y(), -toTarget.x(), 0.0f);
                    const float range = std::max(storage.mAttackRange, 1.0f);
                    std::vector<MWWorld::Ptr> nearby;
                    const auto mechanics = MWBase::Environment::get().getMechanicsManager();
                    mechanics->getActorsInRange(selfPos, allyArc->mReachScale * range + targetDistance + 10.0f, nearby);
                    for (const MWWorld::Ptr& other : nearby)
                    {
                        if (other == actor || other == target || !other.getClass().isActor()
                            || other.getClass().getCreatureStats(other).isDead())
                            continue;
                        const osg::Vec3f offset = other.getRefData().getPosition().asVec3() - selfPos;
                        // Its own strike under way: the blades meet at the target.
                        // An NPC's physical cut comes after its vanilla attack
                        // animation (trial attacks3: 2 waits, no fewer clashes
                        // from those flags alone), so its wheel's wind-up and
                        // cut count too.
                        const auto otherBody = getRagdollDuelView(other);
                        const bool attacking = other.getClass().getCreatureStats(other).getAttackingOrSpell()
                            || mechanics->isAttackAnimationActive(other)
                            || (otherBody && (otherBody->mWheelStage == 1 || otherBody->mWheelStage == 2));
                        RagdollCore::considerAllyInArc(storage.mAllyArc, offset * right, offset * toTarget,
                            targetDistance, range, *allyArc, attacking);
                    }
                }
            }
            if (!storage.mAllyArc.mFound)
                storage.mAllyWait = 0.0f;

            if (storage.mReadyToAttack && actor != MWMechanics::getPlayer())
            {
                if (const auto ownBody = getRagdollDuelView(actor);
                    ownBody && (ownBody->mBurstCooldown > 0.0f || ownBody->mBurstBlows >= 3))
                    storage.mReadyToAttack = false;
            }

            storage.updateAttack(actor, characterController, weapon, isRangedCombat, duration);
            if (storage.mAttack)
                clearRagdollGetUpStrikePending(actor);
        }
        else
        {
            storage.mDuel.mInterceptCooldown = std::max(0.0f, storage.mDuel.mInterceptCooldown - duration);
            storage.mDirectChaseActive = false;
            storage.mDirectChaseStallTime = 0.0f;
            updateFleeing(actor, target, duration, characterController.getSupportedMovementDirections(), storage);
        }
        storage.mActionCooldown -= duration;

        if (storage.mReaction.update(duration) == Misc::TimerStatus::Waiting)
            return false;

        return attack(actor, target, storage, characterController);
    }

    bool AiCombat::attack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
        CharacterController& characterController)
    {
        const MWWorld::CellStore*& currentCell = storage.mCell;
        bool cellChange = currentCell && (actor.getCell() != currentCell);
        if (!currentCell || cellChange)
        {
            currentCell = actor.getCell();
        }

        const MWWorld::Class& actorClass = actor.getClass();
        MWMechanics::CreatureStats& stats = actorClass.getCreatureStats(actor);

        bool forceFlee = false;
        if (!canFight(actor, target))
        {
            storage.stopAttack();
            stats.setAttackingOrSpell(false);
            storage.mActionCooldown = 0.f;
            // Continue combat if target is player or player follower/escorter and an attack has been attempted
            const auto& playerFollowersAndEscorters
                = MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(MWMechanics::getPlayer());
            bool targetSidesWithPlayer
                = (std::find(playerFollowersAndEscorters.begin(), playerFollowersAndEscorters.end(), target)
                    != playerFollowersAndEscorters.end());
            if ((target == MWMechanics::getPlayer() || targetSidesWithPlayer)
                && (hitAttemptMatchesTarget(actor, target) || hitAttemptMatchesTarget(target, actor)))
                forceFlee = true;
            else // Otherwise end combat
                return true;
        }

        // Duel tactics walk at measure and run only to close a long gap.
        stats.setMovementFlag(CreatureStats::Flag_Run, !storage.mDuelActive || storage.mDuelRun);
        float& actionCooldown = storage.mActionCooldown;
        std::unique_ptr<Action>& currentAction = storage.mCurrentAction;

        if (!forceFlee)
        {
            if (actionCooldown > 0)
                return false;

            if (characterController.readyToPrepareAttack())
            {
                currentAction = prepareNextAction(actor, target);
                actionCooldown = currentAction->getActionCooldown();
            }
        }
        else
        {
            currentAction = std::make_unique<ActionFlee>();
            actionCooldown = currentAction->getActionCooldown();
        }

        if (!currentAction)
            return false;

        if (storage.isFleeing() != currentAction->isFleeing())
        {
            if (currentAction->isFleeing())
            {
                storage.startFleeing();
                MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("flee"));
                return false;
            }
            else
                storage.stopFleeing();
        }

        bool isRangedCombat = false;
        float& rangeAttack = storage.mAttackRange;
        rangeAttack = currentAction->getCombatRange(isRangedCombat);
        // A powered ragdoll's armed melee, unarmed NPC hand-to-hand, or touch-spell
        // blows close to physical reach; creatures keep vanilla combat distance.
        if (!isRangedCombat && MWBase::Environment::get().getWorld()->isPoweredRagdoll(actor))
        {
            bool isTouchSpell = false;
            if (const ESM::RefId spellId = currentAction->getSpell(); !spellId.empty())
            {
                const ESM::Spell* spell
                    = MWBase::Environment::get().getESMStore()->get<ESM::Spell>().search(spellId);
                if (spell)
                    for (const auto& ef : spell->mEffects.mList)
                        if (ef.mData.mRange == ESM::RT_Touch)
                        {
                            isTouchSpell = true;
                            break;
                        }
            }
            if (isTouchSpell)
                rangeAttack = std::min(rangeAttack, cRagdollMeleeUnarmedReach);
            else if (currentAction->getWeapon() != nullptr)
                rangeAttack = std::min(rangeAttack, cRagdollMeleePhysicalReach);
            else if (actor.getClass().isNpc()
                && dynamic_cast<const ActionWeapon*>(currentAction.get()) != nullptr)
                rangeAttack = std::min(rangeAttack, cRagdollMeleeUnarmedReach);
        }

        ESM::Position pos = actor.getRefData().getPosition();
        const osg::Vec3f vActorPos(pos.asVec3());
        const osg::Vec3f vTargetPos(target.getRefData().getPosition().asVec3());

        float distToTarget = getDistanceToBounds(actor, target);

        storage.mReadyToAttack = (currentAction->isAttackingOrSpell() && distToTarget <= rangeAttack && storage.mLOS);

        if (storage.mReadyToAttack)
        {
            storage.startCombatMove(isRangedCombat, distToTarget, rangeAttack, actor, target);
        }
        else
        {
            storage.mShouldApproach = true;
        }

        // If actor uses custom destination it has to try to rebuild path because environment can change
        // (door is opened between actor and target) or target position has changed and current custom destination
        // is not good enough to attack target.
        if (storage.mCurrentAction->isAttackingOrSpell()
            && ((!storage.mReadyToAttack && !mPathFinder.isPathConstructed())
                || (storage.mUseCustomDestination && (storage.mCustomDestination - vTargetPos).length() > rangeAttack)))
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            // Try to build path to the target.
            const auto agentBounds = world->getPathfindingAgentBounds(actor);
            const DetourNavigator::Flags navigatorFlags = getNavigatorFlags(actor);
            const DetourNavigator::AreaCosts areaCosts = getAreaCosts(actor, navigatorFlags);
            const ESM::Pathgrid* pathgrid = world->getStore().get<ESM::Pathgrid>().search(*actor.getCell()->getCell());
            const auto& pathGridGraph = getPathGridGraph(pathgrid);
            mPathFinder.buildPath(actor, vActorPos, vTargetPos, pathGridGraph, agentBounds, navigatorFlags, areaCosts,
                storage.mAttackRange, PathType::Full);

            if (!mPathFinder.isPathConstructed())
            {
                // If there is no path, try to find a point on a line from the actor position to target projected
                // on navmesh to attack the target from there.
                const auto navigator = world->getNavigator();
                const auto hit
                    = DetourNavigator::raycast(*navigator, agentBounds, vActorPos, vTargetPos, navigatorFlags);

                if (hit.has_value() && (*hit - vTargetPos).length() <= rangeAttack)
                {
                    // If the point is close enough, try to find a path to that point.
                    mPathFinder.buildPath(actor, vActorPos, *hit, pathGridGraph, agentBounds, navigatorFlags, areaCosts,
                        storage.mAttackRange, PathType::Full);
                    if (mPathFinder.isPathConstructed())
                    {
                        // If path to that point is found use it as custom destination.
                        storage.mCustomDestination = *hit;
                        storage.mUseCustomDestination = true;
                    }
                }

                if (!mPathFinder.isPathConstructed()
                    && (isRangedCombat || !storage.mLOS || storage.mDirectChaseCooldown > 0.0f
                        || !canPursueDirectly(actor, target, navigatorFlags)))
                {
                    storage.mUseCustomDestination = false;
                    storage.stopAttack();
                    stats.setAttackingOrSpell(false);
                    currentAction = std::make_unique<ActionFlee>();
                    actionCooldown = currentAction->getActionCooldown();
                    storage.startFleeing();
                    MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("flee"));
                }
            }
            else
            {
                storage.mUseCustomDestination = false;
            }
        }

        return false;
    }

    void MWMechanics::AiCombat::updateLOS(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, MWMechanics::AiCombatStorage& storage)
    {
        const float losUpdateDuration = 0.5f;
        if (storage.mUpdateLOSTimer <= 0.f)
        {
            storage.mLOS = MWBase::Environment::get().getWorld()->getLOS(actor, target);
            storage.mUpdateLOSTimer = losUpdateDuration;
        }
        else
            storage.mUpdateLOSTimer -= duration;
    }

    void MWMechanics::AiCombat::updateFleeing(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration,
        MWWorld::MovementDirectionFlags supportedMovementDirections, AiCombatStorage& storage)
    {
        const float blindRunDuration = 1.0f;

        updateLOS(actor, target, duration, storage);

        AiCombatStorage::FleeState& state = storage.mFleeState;
        switch (state)
        {
            case AiCombatStorage::FleeState_None:
                return;

            case AiCombatStorage::FleeState_Idle:
            {
                float triggerDist = getMaxAttackDistance(target);
                const MWWorld::Cell* cellVariant = storage.mCell->getCell();
                if (storage.mLOS && (triggerDist >= 1000 || getDistanceMinusHalfExtents(actor, target) <= triggerDist))
                {
                    const ESM::Pathgrid* pathgrid
                        = MWBase::Environment::get().getESMStore()->get<ESM::Pathgrid>().search(*cellVariant);

                    bool runFallback = true;

                    if (pathgrid != nullptr && !pathgrid->mPoints.empty()
                        && !actor.getClass().isPureWaterCreature(actor))
                    {
                        ESM::Pathgrid::PointList points;
                        const Misc::CoordinateConverter coords
                            = Misc::makeCoordinateConverter(*storage.mCell->getCell());

                        osg::Vec3f localPos = actor.getRefData().getPosition().asVec3();
                        coords.toLocal(localPos);

                        const std::size_t closestPointIndex = Misc::getClosestPoint(*pathgrid, localPos);
                        for (std::size_t i = 0; i < pathgrid->mPoints.size(); i++)
                        {
                            if (i != closestPointIndex
                                && getPathGridGraph(pathgrid).isPointConnected(closestPointIndex, i))
                            {
                                points.push_back(pathgrid->mPoints[i]);
                            }
                        }

                        if (!points.empty())
                        {
                            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                            ESM::Pathgrid::Point dest = points[Misc::Rng::rollDice(points.size(), prng)];
                            coords.toWorld(dest);

                            state = AiCombatStorage::FleeState_RunToDestination;
                            storage.mFleeDest = ESM::Pathgrid::Point(dest.mX, dest.mY, dest.mZ);

                            runFallback = false;
                        }
                    }

                    if (runFallback)
                    {
                        state = AiCombatStorage::FleeState_RunBlindly;
                        storage.mFleeBlindRunTimer = 0.0f;
                    }
                }
            }
            break;

            case AiCombatStorage::FleeState_RunBlindly:
            {
                // timer to prevent twitchy movement that can be observed in vanilla MW
                if (storage.mFleeBlindRunTimer < blindRunDuration)
                {
                    storage.mFleeBlindRunTimer += duration;

                    storage.mMovement.mRotation[0] = -actor.getRefData().getPosition().rot[0];
                    storage.mMovement.mRotation[2] = osg::PIf
                        + getZAngleToDir(
                            target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3());
                    const float fleeYaw = storage.mMovement.mRotation[2];
                    const osg::Vec3f fleeDir(std::sin(fleeYaw), std::cos(fleeYaw), 0.0f);
                    storage.mMovement.mPosition[1]
                        = RagdollCore::crowdStepShare(stepRoom(actor, getNavigatorFlags(actor), fleeDir));
                    updateActorsMovement(actor, target, duration, storage);
                }
                else
                    state = AiCombatStorage::FleeState_Idle;
            }
            break;

            case AiCombatStorage::FleeState_RunToDestination:
            {
                static const float fFleeDistance = MWBase::Environment::get()
                                                       .getESMStore()
                                                       ->get<ESM::GameSetting>()
                                                       .find("fFleeDistance")
                                                       ->mValue.getFloat();

                float dist
                    = (actor.getRefData().getPosition().asVec3() - target.getRefData().getPosition().asVec3()).length();
                if ((dist > fFleeDistance && !storage.mLOS)
                    || pathTo(
                        actor, Misc::Convert::makeOsgVec3f(storage.mFleeDest), duration, supportedMovementDirections))
                {
                    state = AiCombatStorage::FleeState_Idle;
                }
            }
            break;
        };
    }

    void AiCombat::updateActorsMovement(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, AiCombatStorage& storage)
    {
        // apply combat movement
        float deltaAngle = storage.mMovement.mRotation[2] - actor.getRefData().getPosition().rot[2];
        osg::Vec2f movement = Misc::rotateVec2f(
            osg::Vec2f(storage.mMovement.mPosition[0], storage.mMovement.mPosition[1]), -deltaAngle);

        // Final ledge guard on the actual walked world direction (including after
        // aim-lead rotation in duel mode). For duel steps, cap magnitude to the
        // walked direction's safe share instead of re-multiplying so partial shares
        // applied pre-rotation are never squared.
        if (movement.length2() > 0.0025f)
        {
            const float yaw = actor.getRefData().getPosition().rot[2];
            const osg::Vec3f fwd(std::sin(yaw), std::cos(yaw), 0.0f);
            const osg::Vec3f right(fwd.y(), -fwd.x(), 0.0f);
            osg::Vec3f worldDir = right * movement.x() + fwd * movement.y();
            if (worldDir.normalize() > 1e-3f)
            {
                const osg::Vec3f selfPos = actor.getRefData().getPosition().asVec3();
                const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
                osg::Vec3f toTarget(targetPos.x() - selfPos.x(), targetPos.y() - selfPos.y(), 0.0f);
                const float flatDist = toTarget.normalize();
                const bool deliberateForward = !storage.isFleeing() && storage.mMovement.mPosition[1] > 0.05f
                    && std::abs(storage.mMovement.mPosition[0]) <= 0.05f
                    && (flatDist <= 1.0f || (worldDir * toTarget) > 0.7f);
                const DetourNavigator::Flags navFlags = getNavigatorFlags(actor);
                const float goalZ = deliberateForward ? targetGroundZ(target) : targetPos.z();
                const float room = deliberateForward
                    ? pursuitForwardRoom(actor, navFlags, worldDir, goalZ)
                    : stepRoom(actor, navFlags, worldDir);
                const float share = deliberateForward
                    ? RagdollCore::crowdForwardShare(room, flatDist, targetPos.z() - selfPos.z())
                    : RagdollCore::crowdStepShare(room);
                if (storage.mDuelActive)
                {
                    const float mag = movement.length();
                    if (mag > share)
                        movement *= (share / mag);
                }
                else
                {
                    movement *= share;
                }
            }
        }

        MWMechanics::Movement& actorMovementSettings = actor.getClass().getMovementSettings(actor);
        actorMovementSettings.mPosition[0] = movement.x();
        actorMovementSettings.mPosition[1] = movement.y();
        actorMovementSettings.mPosition[2] = storage.mMovement.mPosition[2];

        rotateActorOnAxis(actor, 2, duration, actorMovementSettings, storage);
        rotateActorOnAxis(actor, 0, duration, actorMovementSettings, storage);
    }

    void AiCombat::rotateActorOnAxis(const MWWorld::Ptr& actor, int axis, float duration,
        MWMechanics::Movement& actorMovementSettings, AiCombatStorage& storage)
    {
        actorMovementSettings.mRotation[axis] = 0;
        bool isRangedCombat = false;
        storage.mCurrentAction->getCombatRange(isRangedCombat);
        float eps = isRangedCombat ? osg::DegreesToRadians(0.5f) : osg::DegreesToRadians(3.f);
        float targetAngleRadians = storage.mMovement.mRotation[axis];
        if (axis == 2 && !isRangedCombat)
        {
            const float easeSeconds = npcTurnEaseSeconds();
            if (easeSeconds > 0.0f && MWBase::Environment::get().getWorld()->isPoweredRagdoll(actor))
            {
                const float diff = static_cast<float>(
                    Misc::normalizeAngle(targetAngleRadians - actor.getRefData().getPosition().rot[axis]));
                const float absDiff = std::abs(diff);
                float limit = getAngularVelocity(actor.getClass().getMaxSpeed(actor)) * duration;
                const float targetSpd = storage.mDuelTargetVel.length();
                const float fastTrack = (storage.mDuelThreatRank > 0.0f && targetSpd > 260.0f)
                    ? std::clamp((targetSpd - 260.0f) / 400.0f, 0.0f, 1.0f) * storage.mDuelThreatRank
                    : 0.0f;
                if (Settings::game().mSmoothMovement)
                {
                    const float baseScale = std::min(absDiff / osg::PIf + 0.1f, 0.5f);
                    const float fastScale = std::min(absDiff / osg::PIf + 0.55f, 0.85f);
                    limit *= baseScale + (fastScale - baseScale) * fastTrack;
                }
                const float effEase = easeSeconds * (1.0f - 0.45f * fastTrack);
                actorMovementSettings.mRotation[axis]
                    = RagdollCore::combatTurnStep(diff, limit, duration, effEase);
                const float aimedTol = RagdollCore::sCombatTurnAimedRadians * (1.0f + 1.4f * fastTrack);
                storage.mRotateMove = absDiff - std::abs(actorMovementSettings.mRotation[axis]) >= aimedTol;
                return;
            }
        }
        storage.mRotateMove = !smoothTurn(actor, targetAngleRadians, axis, eps);
    }

    void AiCombat::writeState(ESM::AiSequence::AiSequence& sequence) const
    {
        auto combat = std::make_unique<ESM::AiSequence::AiCombat>();
        combat->mTargetActor = mTargetActor;

        ESM::AiSequence::AiPackageContainer package;
        package.mType = ESM::AiSequence::Ai_Combat;
        package.mPackage = std::move(combat);
        sequence.mPackages.push_back(std::move(package));
    }

    AiCombatStorage::AiCombatStorage()
        : mAttackCooldown(0.0f)
        , mReaction(MWBase::Environment::get().getWorld()->getPrng())
        , mTimerCombatMove(0.0f)
        , mReadyToAttack(false)
        , mAttack(false)
        , mAttackRange(0.0f)
        , mCombatMove(false)
        , mRotateMove(false)
        , mCell(nullptr)
        , mCurrentAction()
        , mActionCooldown(0.0f)
        , mStrength()
        , mForceNoShortcut(false)
        , mShortcutFailPos()
        , mMovement()
        , mFleeState(FleeState_None)
        , mLOS(false)
        , mUpdateLOSTimer(0.0f)
        , mFleeBlindRunTimer(0.0f)
        , mUseCustomDestination(false)
        , mCustomDestination()
    {
    }

    void AiCombatStorage::startCombatMove(bool isDistantCombat, float distToTarget, float rangeAttack,
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();

        // get the range of the target's weapon
        MWWorld::Ptr targetWeapon = MWWorld::Ptr();
        const MWWorld::Class& targetClass = target.getClass();

        if (targetClass.hasInventoryStore(target))
        {
            ESM::RefId weaponTypeId;
            MWWorld::ContainerStoreIterator weaponSlot = MWMechanics::getActiveWeapon(target, &weaponTypeId);
            if (isWeaponType(weaponTypeId))
                targetWeapon = *weaponSlot;
        }

        bool targetUsesRanged = false;
        float rangeAttackOfTarget = ActionWeapon(targetWeapon).getCombatRange(targetUsesRanged);

        if (mMovement.mPosition[0] != 0.0f)
        {
            mTimerCombatMove = 0.1f + 0.1f * Misc::Rng::rollClosedProbability(prng);
            mCombatMove = true;
        }
        // dodge movements (for NPCs and bipedal creatures)
        // Note: do not use for ranged combat yet since in couple with back up behaviour can move actor out of cliff
        else if (actor.getClass().isBipedal(actor) && !isDistantCombat)
        {
            float moveDuration = 0;
            double angleToTarget
                = Misc::normalizeAngle(mMovement.mRotation[2] - actor.getRefData().getPosition().rot[2]);
            // Apply a big side step if enemy tries to get around and come from behind.
            // Otherwise apply a random side step (kind of dodging) with some probability
            // if actor is within range of target's weapon.
            if (std::abs(angleToTarget) > osg::PI / 4)
                moveDuration = 0.2f;
            else if (distToTarget <= rangeAttackOfTarget && Misc::Rng::rollClosedProbability(prng) < 0.25)
                moveDuration = 0.1f + 0.1f * Misc::Rng::rollClosedProbability(prng);
            if (moveDuration > 0)
            {
                const float side = Misc::Rng::rollProbability(prng) < 0.5 ? 1.0f : -1.0f;
                const float yaw = actor.getRefData().getPosition().rot[2];
                const osg::Vec3f right(std::cos(yaw), -std::sin(yaw), 0.0f);
                const DetourNavigator::Flags navFlags = DetourNavigator::Flag_walk | DetourNavigator::Flag_openDoor
                    | DetourNavigator::Flag_usePathgrid;
                const float chosenShare = RagdollCore::crowdStepShare(stepRoom(actor, navFlags, right * side));
                const float altShare = RagdollCore::crowdStepShare(stepRoom(actor, navFlags, right * (-side)));
                if (chosenShare >= 0.25f)
                {
                    mMovement.mPosition[0] = side * chosenShare;
                    mTimerCombatMove = moveDuration;
                    mCombatMove = true;
                }
                else if (altShare >= 0.25f)
                {
                    mMovement.mPosition[0] = -side * altShare;
                    mTimerCombatMove = moveDuration;
                    mCombatMove = true;
                }
            }
        }

        mMovement.mPosition[1] = 0;
        if (isDistantCombat)
        {
            // Backing up behaviour
            // Actor backs up slightly further away than opponent's weapon range
            // (in vanilla - only as far as opponent's weapon range),
            // or not at all if opponent is using a ranged weapon

            if (targetUsesRanged
                || distToTarget > rangeAttackOfTarget * 1.5) // Don't back up if the target is wielding ranged weapon
                return;

            // actor should not back up into water
            if (MWBase::Environment::get().getWorld()->isUnderwater(MWWorld::ConstPtr(actor), 0.5f))
                return;

            int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;

            // Actor can not back up if there is no free space behind
            // Currently we take the 35% of actor's height from the ground as vector height.
            // This approach allows us to detect small obstacles (e.g. crates) and curved walls.
            osg::Vec3f halfExtents = MWBase::Environment::get().getWorld()->getHalfExtents(actor);
            osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
            osg::Vec3f source = pos + osg::Vec3f(0, 0, 0.75f * halfExtents.z());
            osg::Vec3f fallbackDirection = actor.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, -1, 0);
            osg::Vec3f destination = source + fallbackDirection * (halfExtents.y() + 16);

            const auto* rayCasting = MWBase::Environment::get().getWorld()->getRayCasting();
            bool isObstacleDetected = rayCasting->castRay(source, destination, mask).mHit;
            if (isObstacleDetected)
                return;

            // Check if there is nothing behind - probably actor is near cliff.
            // A current approach: cast ray 1.5-yard ray down in 1.5 yard behind actor from 35% of actor's height.
            // If we did not hit anything, there is a cliff behind actor.
            source = pos + osg::Vec3f(0, 0, 0.75f * halfExtents.z()) + fallbackDirection * (halfExtents.y() + 96);
            destination = source - osg::Vec3f(0, 0, 0.75f * halfExtents.z() + 96);
            bool isCliffDetected = !rayCasting->castRay(source, destination, mask).mHit;
            if (isCliffDetected)
                return;

            mMovement.mPosition[1] = -1;
        }
    }

    void AiCombatStorage::updateCombatMove(float duration)
    {
        if (mCombatMove)
        {
            mTimerCombatMove -= duration;
            if (mTimerCombatMove <= 0)
            {
                stopCombatMove();
            }
        }
    }

    void AiCombatStorage::stopCombatMove()
    {
        mTimerCombatMove = 0;
        mMovement.mPosition[0] = 0;
        mCombatMove = false;
    }

    void AiCombatStorage::updateAttack(const MWWorld::Ptr& actor, CharacterController& characterController,
        const ESM::Weapon* weapon, bool distantCombat, float duration)
    {
        const MWWorld::Class& actorClass = actor.getClass();
        MWMechanics::CreatureStats& actorStats = actorClass.getCreatureStats(actor);

        // R3 order 3 (STRIKE_OPENER, user 11-25: "make it so the enemies are
        // more consistent on which attacks they'll do so they can be parried
        // by the player - once a hit is thrown the combos can be chained"):
        // an exchange's opener is fixed for the fighter and its weapon (type,
        // vanilla strength, and in the physics its line, no feint, a readable
        // wind-up); follow-ups draw as before. 0 = every strike drawn.
        const bool reply = mStrikeReply;
        mStrikeReply = false;
        RagdollCore::advanceStrikeExchange(mExchange, duration);
        static const auto opener_tuned = RagdollCore::tuned<RagdollCore::StrikeOpenerSettings>(
            [] { return RagdollCore::strikeOpenerSettings(); });
        const auto& openerSettings = opener_tuned.get();
        if (mAttack)
        {
            float attackStrength = characterController.calculateWindUp();
            if (characterController.readyToPrepareAttack() || attackStrength >= mStrength || attackStrength == -1.f)
                mAttack = false;
        }
        else if (mReadyToAttack && characterController.readyToStartAttack()
            && (distantCombat || !isRagdollAiStrikeBlocked(actor)))
        {
            // STRIKE_ALLY_ARC: someone else in the arc - the strike waits for
            // them to clear (at most AllyArcSettings::mMaxWait), then goes down
            // a line away from them.
            const auto& allyArc = allyArcTuned();
            const RagdollCore::AllyArcAction allyAction = allyArc && !distantCombat && mAttackCooldown <= 0
                ? RagdollCore::allyArcAction(mAllyArc, mAllyWait, *allyArc)
                : RagdollCore::AllyArcAction::Clear;
            if (allyAction == RagdollCore::AllyArcAction::Wait)
            {
                if (mAllyWait <= 0.0f)
                    Log(Debug::Info) << "RAGDOLL_STRIKE_ALLY actor=\"" << actor.getCellRef().getRefId()
                                     << "\" action=wait azimuth=" << osg::RadiansToDegrees(mAllyArc.mAzimuth)
                                     << " distance=" << mAllyArc.mDistance;
                mAllyWait += duration;
            }
            else if (mAttackCooldown <= 0)
            {
                mAttack = true; // attack starts just now
                MWWorld::Ptr combatTarget;
                actorStats.getAiSequence().getCombatTarget(combatTarget);
                const auto targetBodyForLine = combatTarget.isEmpty() ? std::nullopt : getRagdollDuelView(combatTarget);
                const bool targetDownedNow = (targetBodyForLine && targetBodyForLine->mDown);
                const float awayLine = allyAction == RagdollCore::AllyArcAction::LineAway
                    ? (targetDownedNow ? osg::PIf * 0.5f : RagdollCore::lineAwayFrom(mAllyArc.mAzimuth))
                    : -1.0f;
                if (awayLine >= 0.0f)
                    Log(Debug::Info) << "RAGDOLL_STRIKE_ALLY actor=\"" << actor.getCellRef().getRefId()
                                     << "\" action=line-away azimuth=" << osg::RadiansToDegrees(mAllyArc.mAzimuth)
                                     << " distance=" << mAllyArc.mDistance << " waited=" << mAllyWait
                                     << " line=" << osg::RadiansToDegrees(awayLine);
                mAllyWait = 0.0f;

                const float gap = mExchange.mSinceStrike;
                mStrikeRole = distantCombat ? RagdollCore::StrikeRole::Free
                                            : RagdollCore::beginStrike(mExchange, reply, openerSettings);
                const bool opener = mStrikeRole == RagdollCore::StrikeRole::Opener;
                const bool poweredMeleeRagdoll
                    = !distantCombat && MWMechanics::getRagdollCombatState(actor).has_value();
                std::uint32_t key = 0;
                std::string_view attackType;
                RagdollCore::ThreatStrikePlan strikePlan;
                if (!distantCombat)
                {
                    RagdollCore::ThreatStrikePlanInput planIn;
                    planIn.mRank = mDuelThreatRank;
                    planIn.mApex = mDuelThreatApex;
                    planIn.mWeakFactor = mDuelWeakFactor;
                    planIn.mOpponentRecovering = mDuelOppRecovering;
                    planIn.mOpponentOffBalance = mDuelOppOffBalance;
                    planIn.mOpponentTired = mDuelOppTired;
                    planIn.mOpponentGuardBroken = mDuelOppGuardBroken;
                    planIn.mOpponentDowned = mDuelOppDowned;
                    planIn.mRiposte = mDuelLastRiposte;
                    planIn.mConsecutiveFull = mThreatConsecutiveFull;
                    strikePlan = RagdollCore::planThreatStrike(planIn);
                    mThreatConsecutiveFull = strikePlan.mFullWindUp ? (mThreatConsecutiveFull + 1) : 0;

                    const std::uint32_t instanceSalt = mCrowdTempered
                        ? mCrowdTemper.mTie
                        : static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(actor.mRef) >> 4);
                    key = strikeFighterKey(actor, weapon) ^ (instanceSalt * 2654435761u);
                    if (poweredMeleeRagdoll && weapon != nullptr)
                    {
                        if (opener)
                        {
                            const std::uint32_t exchange = mOpenerCycle++;
                            const auto arch = weaponArchetypeForAi(actor, weapon);
                            const auto& seq = RagdollCore::selectWeaponString(arch, key, exchange);
                            const bool spearThrust = weapon->mData.mType == ESM::WeaponType::SpearTwoWide;
                            attackType = spearThrust
                                ? std::string_view("thrust")
                                : std::string_view(RagdollCore::weaponStringStepAt(seq, 0).mAttackType);
                        }
                        else
                            attackType = chooseBestAttack(weapon);
                        characterController.setAIAttackType(attackType);
                        requestRagdollAiStrike(
                            actor, opener, key, openerSettings.mOpenerMinWind, awayLine, mDuelGap, strikePlan);
                    }
                    else
                    {
                        const std::uint32_t openerKey = opener ? (key + (mOpenerCycle++) * 2654435761u) : key;
                        attackType = opener ? chooseOpenerAttack(weapon, openerKey) : chooseBestAttack(weapon);
                        characterController.setAIAttackType(attackType);
                        requestRagdollAiStrike(
                            actor, opener, openerKey, openerSettings.mOpenerMinWind, awayLine, mDuelGap, strikePlan);
                    }
                }

                auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                mStrength = distantCombat
                    ? (0.82f + 0.18f * Misc::Rng::rollClosedProbability(prng))
                    : poweredMeleeRagdoll ? strikePlan.mAiStrength : Misc::Rng::rollClosedProbability(prng);
                if (opener && !poweredMeleeRagdoll)
                    mStrength = openerSettings.mOpenerWindUp;
                if (!distantCombat && mStrikeRole != RagdollCore::StrikeRole::Free)
                    Log(Debug::Info) << "RAGDOLL_STRIKE_START actor=\"" << actor.getCellRef().getRefId()
                                     << "\" role=" << RagdollCore::strikeRoleName(mStrikeRole)
                                     << " type=" << attackType << " strength=" << mStrength
                                     << " n=" << mExchange.mInExchange << " gap=" << gap
                                     << " reply=" << reply;

                const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

                bool canShout = true;
                ESM::RefId spellId = mCurrentAction->getSpell();
                if (!spellId.empty())
                {
                    const ESM::Spell* spell = store.get<ESM::Spell>().find(spellId);
                    if (spell->mEffects.mList.empty() || spell->mEffects.mList[0].mData.mRange != ESM::RT_Target)
                        canShout = false;
                }

                if (canShout)
                {
                    // Say a provoking combat phrase
                    const int iVoiceAttackOdds
                        = store.get<ESM::GameSetting>().find("iVoiceAttackOdds")->mValue.getInteger();
                    if (Misc::Rng::roll0to99(prng) < iVoiceAttackOdds)
                    {
                        MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("attack"));
                    }
                }
                if (mCurrentAction->getActionCooldown() > 0.f)
                {
                    mAttackCooldown = mCurrentAction->getActionCooldown();
                }
                else
                {
                    std::string_view delayGmst = actor.getClass().isNpc() ? "fCombatDelayNPC" : "fCombatDelayCreature";
                    const float baseDelay = store.get<ESM::GameSetting>().find(delayGmst)->mValue.getFloat();
                    if (MWBase::Environment::get().getWorld()->isActorPoweredRagdoll(actor))
                    {
                        const float tempoScale = (1.0f - 0.35f * mDuelThreatRank)
                            * (1.0f + 1.35f * mDuelWeakFactor)
                            * (1.0f - 0.45f * mDuelThreatApex);
                        mAttackCooldown
                            = std::min(baseDelay * 0.6f + 0.0035f * Misc::Rng::roll0to99(prng), baseDelay * 0.6f + 0.35f)
                            * tempoScale;
                    }
                    else
                        mAttackCooldown = std::min(baseDelay + 0.01f * Misc::Rng::roll0to99(prng), baseDelay + 0.9f);
                }
            }
            else
                mAttackCooldown -= duration;
        }

        actorStats.setAttackingOrSpell(mAttack);
    }

    void AiCombatStorage::stopAttack()
    {
        mMovement.mPosition[0] = 0;
        mMovement.mPosition[1] = 0;
        mMovement.mPosition[2] = 0;
        mReadyToAttack = false;
        mAttack = false;
    }

    void AiCombatStorage::startFleeing()
    {
        stopFleeing();
        mFleeState = FleeState_Idle;
    }

    void AiCombatStorage::stopFleeing()
    {
        mMovement.mPosition[0] = 0;
        mMovement.mPosition[1] = 0;
        mMovement.mPosition[2] = 0;
        mFleeState = FleeState_None;
        mFleeDest = ESM::Pathgrid::Point(0, 0, 0);
    }

    bool AiCombatStorage::isFleeing() const
    {
        return mFleeState != FleeState_None;
    }
}

namespace
{

    const std::optional<RagdollCore::AllyArcSettings>& allyArcTuned()
    {
        static const auto settings_tuned
            = RagdollCore::tuned<std::optional<RagdollCore::AllyArcSettings>>([] { return RagdollCore::allyArcSettings(); });
        return settings_tuned.get();
    }

    // STRIKE_OPENER: the fighter (its record, so the guards of one record
    // open alike) and the weapon it holds.
    std::uint32_t strikeFighterKey(const MWWorld::Ptr& actor, const ESM::Weapon* weapon)
    {
        return RagdollCore::fighterKey(actor.getCellRef().getRefId().serializeText(),
            weapon != nullptr ? weapon->mId.serializeText() : std::string("hand-to-hand"));
    }

    // The opener: chooseBestAttack's weights, the roll fixed by the key.
    std::string_view chooseOpenerAttack(const ESM::Weapon* weapon, std::uint32_t key)
    {
        RagdollCore::AttackWeights weights{ 1, 1, 1 }; // unarmed: vanilla chop, slash, or thrust
        if (weapon != nullptr)
        {
            const MWMechanics::WeaponAttackCandidates candidates = MWMechanics::weaponAttackCandidates(weapon);
            weights.mSlash = candidates.mSlash ? (weapon->mData.mSlash[0] + weapon->mData.mSlash[1]) / 2 : 0;
            weights.mChop = candidates.mChop ? (weapon->mData.mChop[0] + weapon->mData.mChop[1]) / 2 : 0;
            weights.mThrust = candidates.mThrust ? (weapon->mData.mThrust[0] + weapon->mData.mThrust[1]) / 2 : 0;
        }
        return RagdollCore::openerAttack(weights, key);
    }

    RagdollCore::WeaponArchetype weaponArchetypeForAi(const MWWorld::Ptr& actor, const ESM::Weapon* weapon)
    {
        RagdollCore::WeaponArchetypeTraits traits;
        if (weapon == nullptr)
        {
            traits.mUnarmed = true;
            return RagdollCore::classifyWeaponArchetype(traits);
        }
        const ESM::RefId& type = weapon->mData.mType;
        const ESM::WeaponType* info = MWMechanics::getWeaponType(type);
        traits.mTwoHanded = info && (info->mFlags & ESM::WeaponType::TwoHanded) != 0;
        traits.mHeavyAxeOrHammer = type == ESM::WeaponType::AxeTwoHand || type == ESM::WeaponType::BluntTwoClose;
        traits.mSpear = type == ESM::WeaponType::SpearTwoWide || type == ESM::WeaponType::BluntTwoWide;
        traits.mShortBlade = type == ESM::WeaponType::ShortBladeOneHand;
        traits.mBlunt = info && info->mSkill == ESM::Skill::BluntWeapon;
        if (actor.getClass().hasInventoryStore(actor))
        {
            const MWWorld::InventoryStore& inv = actor.getClass().getInventoryStore(actor);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            traits.mHasShield = left != inv.end() && left->getType() == ESM::Armor::sRecordId;
        }
        return RagdollCore::classifyWeaponArchetype(traits);
    }

    std::string_view chooseBestAttack(const ESM::Weapon* weapon)
    {
        if (weapon != nullptr)
        {
            // Only the attack types this weapon class can actually perform,
            // weighted by the damage each deals. A dagger slashes and stabs;
            // it never plays a chop.
            const MWMechanics::WeaponAttackCandidates candidates
                = MWMechanics::weaponAttackCandidates(weapon);
            int slash = candidates.mSlash ? (weapon->mData.mSlash[0] + weapon->mData.mSlash[1]) / 2 : 0;
            int chop = candidates.mChop ? (weapon->mData.mChop[0] + weapon->mData.mChop[1]) / 2 : 0;
            int thrust = candidates.mThrust ? (weapon->mData.mThrust[0] + weapon->mData.mThrust[1]) / 2 : 0;
            const int total = slash + chop + thrust;
            if (total <= 0)
                return "thrust";

            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            const float roll = Misc::Rng::rollClosedProbability(prng) * static_cast<float>(total);
            if (slash > 0 && roll <= static_cast<float>(slash))
                return "slash";
            if (thrust > 0 && roll <= static_cast<float>(slash + thrust))
                return "thrust";
            if (chop > 0)
                return "chop";
            return thrust > 0 ? "thrust" : "slash";
        }
        // Unarmed: hooks and straights only, never a chop.
        return MWMechanics::CharacterController::getRandomHandToHandAttackType();
    }

}
