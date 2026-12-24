// Non-physics KINETIC gameplay glue: linked dropped weapons, multiplayer duel
// net-puppet queues, spell blows/contacts, live-palm touches, projectile deflect.

#include "ragdollentryincludes.hpp"
#include "../mwworld/worldmodel.hpp"

using namespace JPH;

namespace MWPhysics
{
    namespace
    {
        bool isSafeLinkedWorldDrop(const MWWorld::Ptr& ptr)
        {
            return !ptr.isEmpty() && !ptr.mRef->isDeleted()
                && !ptr.getCellRef().hasContentFile()
                && ptr.getContainerStore() == nullptr
                && ptr.isInCell()
                && ptr.getCellRef().getCount() > 0;
        }
    }

    void PhysicsSystem::clearLinkedDroppedWeapons()
    {
        mGameplay->mLinkedDroppedWeapons.clear();
        mGameplay->mDeferredLinkedDropDeletes.clear();
        mGameplay->mLinkedDropCheckAccum = 0.0f;
    }

    void PhysicsSystem::unlinkDroppedWeaponOnRemove(const MWWorld::Ptr& ptr)
    {
        const ESM::RefNum ptrRefNum = ptr.getCellRef().getRefNum();
        for (auto it = mGameplay->mDeferredLinkedDropDeletes.begin(); it != mGameplay->mDeferredLinkedDropDeletes.end();)
        {
            if (it->isSet() && ptrRefNum == *it)
            {
                if (!ptr.getCellRef().hasContentFile() && ptr.getCellRef().getCount() > 0)
                    ptr.getCellRef().setCount(0);
                it = mGameplay->mDeferredLinkedDropDeletes.erase(it);
                continue;
            }
            ++it;
        }
        // Only act on real deletions here (count == 0). Cell unloads and
        // disable-before-delete leave count > 0: cell unloads preserve the link
        // across unload/reload, while Lua disable+delete is caught by
        // stepLinkedDroppedWeapons once count reaches 0.
        if (!ptr.mRef->isDeleted())
            return;

        MWWorld::WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
        for (auto it = mGameplay->mLinkedDroppedWeapons.begin(); it != mGameplay->mLinkedDroppedWeapons.end();)
        {
            const bool matchesWorld = it->mWorldItemRef == ptr.mRef
                || (it->mWorldItemRefNum.isSet() && ptrRefNum == it->mWorldItemRefNum);
            if (matchesWorld)
            {
                if (!it->mDeletingWorld)
                {
                    const MWWorld::Ptr corpsePtr = it->mCorpseRefNum.isSet()
                        ? worldModel->getPtr(it->mCorpseRefNum)
                        : MWWorld::Ptr();
                    if (!corpsePtr.isEmpty() && !corpsePtr.mRef->isDeleted()
                        && corpsePtr.getClass().hasInventoryStore(corpsePtr))
                    {
                        corpsePtr.getClass().getInventoryStore(corpsePtr).remove(it->mRecordId, 1);
                        Log(Debug::Info) << "RAGDOLL_LINKED_DROP_LOOTED_WORLD corpse="
                                         << corpsePtr.getCellRef().getRefId() << " item=" << it->mRecordId;
                    }
                }
                it = mGameplay->mLinkedDroppedWeapons.erase(it);
                continue;
            }
            const bool matchesCorpse = it->mCorpseRef == ptr.mRef
                || (it->mCorpseRefNum.isSet() && ptrRefNum == it->mCorpseRefNum);
            if (matchesCorpse)
            {
                if (!it->mDeletingWorld && it->mWorldItemRefNum.isSet())
                {
                    const MWWorld::Ptr worldItem = worldModel->getPtr(it->mWorldItemRefNum);
                    if (isSafeLinkedWorldDrop(worldItem))
                    {
                        if (worldItem.getRefData().getBaseNode() == nullptr)
                        {
                            // Not inserted into scene (e.g. unloaded cell or
                            // CellStore::respawn -> clearCorpse before insertCell).
                            worldItem.getCellRef().setCount(0);
                            Log(Debug::Info) << "RAGDOLL_LINKED_DROP_DISPOSED corpse="
                                             << ptr.getCellRef().getRefId() << " item=" << it->mRecordId
                                             << " immediate=1";
                        }
                        else
                        {
                            mGameplay->mDeferredLinkedDropDeletes.push_back(it->mWorldItemRefNum);
                            Log(Debug::Info) << "RAGDOLL_LINKED_DROP_DISPOSED corpse="
                                             << ptr.getCellRef().getRefId() << " item=" << it->mRecordId
                                             << " deferred=1";
                        }
                    }
                }
                it = mGameplay->mLinkedDroppedWeapons.erase(it);
                continue;
            }
            ++it;
        }
    }

    bool PhysicsSystem::isNetPuppetEntry(const PassiveRagdollEntry& entry) const
    {
        return mGameplay->mNetPuppetRef != nullptr && entry.mSerial == mGameplay->mNetPuppetSerial;
    }

    bool PhysicsSystem::isNetPuppet(const MWWorld::ConstPtr& ptr) const
    {
        if (mGameplay->mNetPuppetRef == nullptr || ptr.isEmpty() || ptr.mRef != mGameplay->mNetPuppetRef)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && isNetPuppetEntry(*found->second);
    }

    MWWorld::Ptr PhysicsSystem::getNetPuppet() const
    {
        if (mGameplay->mNetPuppetRef == nullptr)
            return {};
        const auto found = mPassiveRagdolls.find(mGameplay->mNetPuppetRef);
        if (found == mPassiveRagdolls.end() || !isNetPuppetEntry(*found->second))
            return {};
        return found->second->getPtr();
    }

    bool PhysicsSystem::setNetPuppet(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || !ptr.getClass().isActor() || ptr == MWMechanics::getPlayer())
            return false;
        // Built fresh every time setNetPuppet is called (including after a loadout
        // or weapon/shield change): its parts must match the remote body one for one.
        if (mPassiveRagdolls.contains(ptr.mRef))
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            erasePassiveRagdoll(ptr.mRef);
        }
        MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
        if (animation == nullptr || animation->getSkeleton() == nullptr
            || !addPoweredRagdoll(ptr, *animation->getSkeleton()))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mRagdoll)
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        PassiveRagdollEntry& entry = *found->second;
        // Unpowered: no controller, balance, AI strike or population policy
        // touches it; the corpse path draws it and keeps its actor under it.
        entry.mPowered = false;
        entry.mRagdoll->disableMotors();
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (std::size_t i = 0; i < entry.mRagdoll->getBodyCount(); ++i)
            bodies.SetMotionType(entry.mRagdoll->getBodyId(i), JPH::EMotionType::Kinematic, JPH::EActivation::Activate);
        mGameplay->mNetPuppetRef = ptr.mRef;
        mGameplay->mNetPuppetSerial = entry.mSerial;
        mGameplay->mNetPuppetPoses.clear();
        mGameplay->mNetPlayback = -1;
        mGameplay->mNetBodyCountWarned = false;
        Log(Debug::Info) << "KINETIC_NET puppet actor=" << ptr.getCellRef().getRefId()
                         << " bodies=" << entry.mRagdoll->getBodyCount();
        return true;
    }

    void PhysicsSystem::clearNetPuppet()
    {
        if (mGameplay->mNetPuppetRef != nullptr && mPassiveRagdolls.contains(mGameplay->mNetPuppetRef))
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            if (isNetPuppetEntry(*mPassiveRagdolls.at(mGameplay->mNetPuppetRef)))
                erasePassiveRagdoll(mGameplay->mNetPuppetRef);
        }
        mGameplay->mNetPuppetRef = nullptr;
        mGameplay->mNetPuppetSerial = 0;
        mGameplay->mNetPuppetPoses.clear();
        mGameplay->mNetPlayback = -1;
    }

    void PhysicsSystem::setNetActive(bool active)
    {
        mGameplay->mNetActive = active;
        if (!active)
        {
            mGameplay->mNetPlayerPoses.clear();
            mGameplay->mNetBlowsOut.clear();
            mGameplay->mNetBlowsIn.clear();
            mGameplay->mNetClashesOut.clear();
            mGameplay->mNetClashesIn.clear();
            mGameplay->mNetWoundsOut.clear();
            mGameplay->mNetWoundsIn.clear();
        }
    }

    void PhysicsSystem::receiveNetPoses(std::vector<MWWorld::NetPose> poses)
    {
        for (auto& pose : poses)
        {
            if (!mGameplay->mNetPuppetPoses.empty() && pose.mStep <= mGameplay->mNetPuppetPoses.back().mStep)
            {
                // A restarted sender counts its steps from zero again.
                if (mGameplay->mNetPuppetPoses.back().mStep - pose.mStep < 600)
                    continue;
                mGameplay->mNetPuppetPoses.clear();
                mGameplay->mNetPlayback = -1;
            }
            mGameplay->mNetPuppetPoses.push_back(std::move(pose));
        }
        while (mGameplay->mNetPuppetPoses.size() > 120)
            mGameplay->mNetPuppetPoses.pop_front();
    }

    void PhysicsSystem::receiveNetBlows(std::vector<MWWorld::NetBlow> blows)
    {
        mGameplay->mNetBlowsIn.insert(mGameplay->mNetBlowsIn.end(), blows.begin(), blows.end());
    }

    void PhysicsSystem::receiveNetClashes(std::vector<MWWorld::NetClash> clashes)
    {
        mGameplay->mNetClashesIn.insert(mGameplay->mNetClashesIn.end(), clashes.begin(), clashes.end());
    }

    void PhysicsSystem::receiveNetWounds(std::vector<MWWorld::NetWound> wounds)
    {
        mGameplay->mNetWoundsIn.insert(mGameplay->mNetWoundsIn.end(), wounds.begin(), wounds.end());
    }

    std::vector<MWWorld::NetPose> PhysicsSystem::takeNetPlayerPoses()
    {
        return std::exchange(mGameplay->mNetPlayerPoses, {});
    }

    std::vector<MWWorld::NetBlow> PhysicsSystem::takeNetBlows()
    {
        return std::exchange(mGameplay->mNetBlowsOut, {});
    }

    std::vector<MWWorld::NetClash> PhysicsSystem::takeNetClashes()
    {
        return std::exchange(mGameplay->mNetClashesOut, {});
    }

    std::vector<MWWorld::NetWound> PhysicsSystem::takeNetWounds()
    {
        return std::exchange(mGameplay->mNetWoundsOut, {});
    }

    void PhysicsSystem::queueNetClash(const MWWorld::NetClash& clash)
    {
        mGameplay->mNetClashesOut.push_back(clash);
    }

    void PhysicsSystem::queueNetWound(const MWWorld::NetWound& wound)
    {
        mGameplay->mNetWoundsOut.push_back(wound);
    }

    void PhysicsSystem::queueNetBlow(const RagdollCore::Blow& blow)
    {
        MWWorld::NetBlow net;
        net.mKind = static_cast<std::uint8_t>(blow.mKind);
        net.mRegion = static_cast<std::uint8_t>(blow.mRegion);
        net.mBodyIndex = blow.mBodyIndex;
        net.mPoint = { static_cast<float>(blow.mPoint.GetX()), static_cast<float>(blow.mPoint.GetY()),
            static_cast<float>(blow.mPoint.GetZ()) };
        net.mDirection = { blow.mDirection.GetX(), blow.mDirection.GetY(), blow.mDirection.GetZ() };
        net.mAttackerToVictim
            = { blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY(), blow.mAttackerToVictim.GetZ() };
        net.mApproachSpeed = blow.mApproachSpeed;
        net.mCarriedMass = blow.mCarriedMass;
        net.mDamage = blow.mDamage;
        net.mReactionImpulse = blow.mReactionImpulse;
        net.mBlocked = blow.mBlocked;
        net.mParried = blow.mParried;
        net.mGuardBeaten = blow.mGuardBeaten;
        mGameplay->mNetBlowsOut.push_back(net);
    }

    void PhysicsSystem::captureNetPlayerPose()
    {
        if (!mGameplay->mNetActive)
            return;
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty())
            return;
        const auto found = mPassiveRagdolls.find(player.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mRagdoll)
            return;
        const PassiveRagdollEntry& entry = *found->second;
        const JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        MWWorld::NetPose pose;
        pose.mStep = static_cast<std::uint32_t>(mJoltStepSerial);
        const osg::Vec3f actor = player.getRefData().getPosition().asVec3();
        pose.mActor = { actor.x(), actor.y(), actor.z() };
        pose.mGuard = entry.mGuardActive;
        pose.mGuardForward = { entry.mGuardForward.GetX(), entry.mGuardForward.GetY() };
        pose.mBodies.resize(entry.mRagdoll->getBodyCount());
        for (std::size_t i = 0; i < pose.mBodies.size(); ++i)
        {
            JPH::RVec3 position;
            JPH::Quat rotation;
            bodies.GetPositionAndRotation(entry.mRagdoll->getBodyId(i), position, rotation);
            pose.mBodies[i].mPosition = { static_cast<float>(position.GetX()), static_cast<float>(position.GetY()),
                static_cast<float>(position.GetZ()) };
            pose.mBodies[i].mRotation = { rotation.GetX(), rotation.GetY(), rotation.GetZ(), rotation.GetW() };
        }
        mGameplay->mNetPlayerPoses.push_back(std::move(pose));
        if (mGameplay->mNetPlayerPoses.size() > 16)
            mGameplay->mNetPlayerPoses.erase(mGameplay->mNetPlayerPoses.begin());
    }

    void PhysicsSystem::stepNetPuppet()
    {
        if (mGameplay->mNetPuppetRef == nullptr && mGameplay->mNetBlowsIn.empty() && mGameplay->mNetClashesIn.empty() && mGameplay->mNetWoundsIn.empty())
            return;
        // Blows the remote game landed on the player: the player's body takes
        // them here, through the one entry point (damage comes as a Hit).
        if (!mGameplay->mNetBlowsIn.empty())
        {
            const MWWorld::Ptr player = MWMechanics::getPlayer();
            const auto self = player.isEmpty() ? mPassiveRagdolls.end() : mPassiveRagdolls.find(player.mRef);
            for (const MWWorld::NetBlow& net : mGameplay->mNetBlowsIn)
            {
                if (self == mPassiveRagdolls.end() || !self->second->mPowered)
                    break;
                PassiveRagdollEntry& victim = *self->second;
                RagdollCore::Blow blow;
                blow.mId = RagdollCore::nextBlowId();
                blow.mPhysicsStep = mJoltStepSerial;
                blow.mAttacker = mGameplay->mNetPuppetSerial;
                blow.mVictim = victim.mSerial;
                blow.mKind = static_cast<RagdollCore::BlowKind>(
                    std::min<int>(net.mKind, static_cast<int>(RagdollCore::BlowKind::Scripted)));
                blow.mRegion = static_cast<RagdollCore::AnatomicalRegion>(
                    std::min<int>(net.mRegion, static_cast<int>(RagdollCore::AnatomicalRegion::RightFoot)));
                blow.mBodyIndex = net.mBodyIndex < victim.mRagdoll->getBodyCount()
                    ? net.mBodyIndex : std::numeric_limits<std::uint32_t>::max();
                blow.mPoint = JPH::RVec3(net.mPoint[0], net.mPoint[1], net.mPoint[2]);
                blow.mDirection = JPH::Vec3(net.mDirection[0], net.mDirection[1], net.mDirection[2]);
                blow.mAttackerToVictim
                    = JPH::Vec3(net.mAttackerToVictim[0], net.mAttackerToVictim[1], net.mAttackerToVictim[2]);
                blow.mApproachSpeed = net.mApproachSpeed;
                blow.mCarriedMass = net.mCarriedMass;
                blow.mDamage = net.mDamage;
                blow.mReactionImpulse = net.mReactionImpulse;
                blow.mBlocked = net.mBlocked;
                blow.mParried = net.mParried;
                blow.mGuardBeaten = net.mGuardBeaten;
                blow.mVictimState = victim.blowVictimState();
                const float pushed = blow.valid() ? applyBlowReaction(victim, blow) : -1.0f;
                Log(Debug::Info) << "KINETIC_NET blow received region=" << static_cast<int>(net.mRegion)
                                 << " approach=" << net.mApproachSpeed << " damage=" << net.mDamage
                                 << " blocked=" << net.mBlocked << " pushed=" << pushed;
            }
            mGameplay->mNetBlowsIn.clear();
        }
        // NET-02: Weapon/shield clashes decided by the remote attacker's game
        // apply recoil, parry knock, lockout, arm strain, sparks and clang here.
        if (!mGameplay->mNetClashesIn.empty())
        {
            const MWWorld::Ptr player = MWMechanics::getPlayer();
            const auto self = player.isEmpty() ? mPassiveRagdolls.end() : mPassiveRagdolls.find(player.mRef);
            for (const MWWorld::NetClash& clash : mGameplay->mNetClashesIn)
            {
                if (self == mPassiveRagdolls.end() || !self->second->mPowered)
                    break;
                PassiveRagdollEntry& victim = *self->second;
                auto finite3 = [](const std::array<float, 3>& v) {
                    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
                };
                if (!finite3(clash.mPoint) || !finite3(clash.mImpulse))
                    continue;
                const JPH::RVec3 pt(clash.mPoint[0], clash.mPoint[1], clash.mPoint[2]);
                JPH::Vec3 imp(clash.mImpulse[0], clash.mImpulse[1], clash.mImpulse[2]);
                if (const float impLen = imp.Length(); impLen > 20000.0f)
                    imp *= 20000.0f / impLen;
                const float safeFreeze = std::isfinite(clash.mFreeze) ? std::clamp(clash.mFreeze, 0.0f, 0.35f) : 0.0f;
                const float safeHardness = std::isfinite(clash.mHardness) ? std::clamp(clash.mHardness, 0.0f, 2.0f) : 0.0f;
                const float safeLockout = std::isfinite(clash.mLockout) ? std::clamp(clash.mLockout, 0.0f, 1.5f) : 0.0f;
                const float safeStrain = std::isfinite(clash.mStrainRatio) ? std::clamp(clash.mStrainRatio, 0.0f, 2.0f) : 0.0f;
                if (clash.mBladeOnBlade && victim.mWeapon && victim.mWeapon->mAttached)
                    victim.beginWeaponImpact(safeFreeze, imp, safeHardness, pt);
                if (safeLockout > 0.0f)
                    victim.mClashLockout = std::max(victim.mClashLockout, safeLockout);
                if (clash.mGuardBroken)
                    victim.mGuardActive = false;
                if (safeStrain > 0.0f)
                {
                    if (const auto& strain = PassiveRagdollEntry::armStrainSettings(); strain.on())
                    {
                        const float fatigueStrain = RagdollCore::fatigueStrainMultiplier(victim.mSwingStats.mFatigue);
                        if (victim.mArmStrain.takeClash(safeStrain * fatigueStrain, strain.mPlayer, strain))
                            victim.mGuardActive = false;
                    }
                }
                const JPH::Vec3 nrm = imp.NormalizedOr(JPH::Vec3::sAxisZ());
                spawnSparks(pt, nrm, std::clamp(imp.Length() * 0.4f, 120.0f, 600.0f));
                static const ESM::RefId clang = ESM::RefId::stringRefId("Heavy Armor Hit");
                static const ESM::RefId shieldKnock = ESM::RefId::stringRefId("Medium Armor Hit");
                MWBase::Environment::get().getSoundManager()->playSound3D(player,
                    clash.mBladeOnBlade ? clang : shieldKnock, 0.85f, clash.mBladeOnBlade ? 1.25f : 1.0f);
            }
            mGameplay->mNetClashesIn.clear();
        }
        // NET-02: Wounds & blood bursts taken by the remote opponent appear on their puppet.
        if (!mGameplay->mNetWoundsIn.empty())
        {
            const auto foundPuppet = mGameplay->mNetPuppetRef ? mPassiveRagdolls.find(mGameplay->mNetPuppetRef) : mPassiveRagdolls.end();
            if (foundPuppet != mPassiveRagdolls.end() && isNetPuppetEntry(*foundPuppet->second))
            {
                PassiveRagdollEntry& puppet = *foundPuppet->second;
                const MWWorld::Ptr puppetPtr = puppet.getPtr();
                if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(puppetPtr))
                {
                    for (const MWWorld::NetWound& w : mGameplay->mNetWoundsIn)
                    {
                        auto finite3 = [](const std::array<float, 3>& v) {
                            return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
                        };
                        if (!finite3(w.mPoint) || !finite3(w.mNormal) || !finite3(w.mTangent)
                            || !std::isfinite(w.mSeverity) || !std::isfinite(w.mBloodAmount))
                            continue;
                        const auto region = static_cast<RagdollCore::AnatomicalRegion>(
                            std::min<int>(w.mRegion, static_cast<int>(RagdollCore::AnatomicalRegion::RightFoot)));
                        const float safeSeverity = std::clamp(w.mSeverity, 0.0f, 1.0f);
                        const float safeBlood = std::clamp(w.mBloodAmount, 0.0f, 4.0f);
                        animation->addLocalizedWound(RagdollCore::regionName(region), static_cast<int>(w.mWoundKind),
                            osg::Vec3f(w.mPoint[0], w.mPoint[1], w.mPoint[2]),
                            osg::Vec3f(w.mNormal[0], w.mNormal[1], w.mNormal[2]),
                            osg::Vec3f(w.mTangent[0], w.mTangent[1], w.mTangent[2]), safeSeverity);
                        if (safeBlood > 0.0f)
                            puppet.mPendingBlood.push_back(
                                { JPH::RVec3(w.mPoint[0], w.mPoint[1], w.mPoint[2]), safeBlood });
                    }
                }
            }
            mGameplay->mNetWoundsIn.clear();
        }
        const auto found = mGameplay->mNetPuppetRef ? mPassiveRagdolls.find(mGameplay->mNetPuppetRef) : mPassiveRagdolls.end();
        if (found == mPassiveRagdolls.end() || !isNetPuppetEntry(*found->second) || mGameplay->mNetPuppetPoses.empty())
            return;
        PassiveRagdollEntry& entry = *found->second;
        // Playback runs one sender step per step, 6 steps (100 ms at 60 Hz)
        // behind the newest pose, so a late packet still has a pose after it.
        constexpr double delay = 6.0;
        const double wanted = static_cast<double>(mGameplay->mNetPuppetPoses.back().mStep) - delay;
        if (mGameplay->mNetPlayback < 0.0 || std::abs(mGameplay->mNetPlayback - wanted) > 30.0)
            mGameplay->mNetPlayback = wanted;
        else
            mGameplay->mNetPlayback += 1.0 + std::clamp((wanted - mGameplay->mNetPlayback) * 0.05, -0.25, 0.25);
        while (mGameplay->mNetPuppetPoses.size() > 1 && mGameplay->mNetPuppetPoses[1].mStep <= mGameplay->mNetPlayback)
            mGameplay->mNetPuppetPoses.pop_front();
        const MWWorld::NetPose& from = mGameplay->mNetPuppetPoses.front();
        const MWWorld::NetPose& to = mGameplay->mNetPuppetPoses.size() > 1 ? mGameplay->mNetPuppetPoses[1] : from;
        const std::size_t count = entry.mRagdoll->getBodyCount();
        if (from.mBodies.size() != count || to.mBodies.size() != count)
        {
            if (!mGameplay->mNetBodyCountWarned)
                Log(Debug::Warning) << "KINETIC_NET puppet has " << count << " parts, the remote body "
                                    << from.mBodies.size() << " (different weapon or shield?)";
            mGameplay->mNetBodyCountWarned = true;
            return;
        }
        float t = to.mStep > from.mStep
            ? static_cast<float>(std::clamp((mGameplay->mNetPlayback - from.mStep) / (to.mStep - from.mStep), 0.0, 1.0))
            : 0.0f;
        const auto position = [](const MWWorld::NetBody& body) {
            return JPH::RVec3(body.mPosition[0], body.mPosition[1], body.mPosition[2]);
        };
        // A teleport (a round's reset) is not drawn as a flight.
        if (count > 0 && JPH::Vec3(position(to.mBodies[0]) - position(from.mBodies[0])).Length() > 150.0f)
            t = 1.0f;
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (std::size_t i = 0; i < count; ++i)
        {
            const MWWorld::NetBody& a = from.mBodies[i];
            const MWWorld::NetBody& b = to.mBodies[i];
            if (!std::isfinite(a.mPosition[0]) || !std::isfinite(a.mPosition[1]) || !std::isfinite(a.mPosition[2])
                || !std::isfinite(b.mPosition[0]) || !std::isfinite(b.mPosition[1]) || !std::isfinite(b.mPosition[2])
                || !std::isfinite(a.mRotation[0]) || !std::isfinite(a.mRotation[1])
                || !std::isfinite(a.mRotation[2]) || !std::isfinite(a.mRotation[3])
                || !std::isfinite(b.mRotation[0]) || !std::isfinite(b.mRotation[1])
                || !std::isfinite(b.mRotation[2]) || !std::isfinite(b.mRotation[3]))
                continue;
            const JPH::RVec3 target = position(a) + JPH::RVec3(JPH::Vec3(position(b) - position(a)) * t);
            JPH::Quat qa(a.mRotation[0], a.mRotation[1], a.mRotation[2], a.mRotation[3]);
            JPH::Quat qb(b.mRotation[0], b.mRotation[1], b.mRotation[2], b.mRotation[3]);
            if (qa.LengthSq() < 1e-6f || qb.LengthSq() < 1e-6f)
                continue;
            qa = qa.Normalized();
            qb = qb.Normalized();
            if (qa.Dot(qb) < 0.0f)
                qb = -qb;
            const JPH::Quat rotation = qa.SLERP(qb, t).Normalized();
            if (rotation.IsNaN())
                continue;
            const JPH::BodyID id = entry.mRagdoll->getBodyId(i);
            if (JPH::Vec3(bodies.GetPosition(id) - target).Length() > 150.0f)
                bodies.SetPositionAndRotation(id, target, rotation, JPH::EActivation::Activate);
            else
                bodies.MoveKinematic(id, target, rotation, mPhysicsDt);
        }
        const MWWorld::NetPose& guard = t < 0.5f ? from : to;
        if (guard.mGuard && !entry.mGuardActive)
            entry.mGuardStartPhysicsStep = mJoltStepSerial;
        entry.mGuardActive = guard.mGuard;
        if (std::isfinite(guard.mGuardForward[0]) && std::isfinite(guard.mGuardForward[1]))
        {
            const JPH::Vec3 forward(guard.mGuardForward[0], guard.mGuardForward[1], 0.0f);
            if (forward.LengthSq() > 1e-6f)
                entry.mGuardForward = forward.Normalized();
        }
    }


    // Magic on the body (docs/ragdoll/MAGIC-DESIGN.md, agreed 2026-11-25;
    // rules in spellblow.hpp). Before: a fireball cost health and moved
    // nothing, the bolt left the chest, a blow never stopped a cast.
    namespace
    {
        // A note is used for the spell whose effects land within this many
        // physics steps (effects apply a frame or two after the hit).
        constexpr std::uint64_t sSpellNoteSteps = 90;

        bool freshSpellNote(std::uint64_t noted, std::uint64_t now)
        {
            return noted != 0 && now >= noted && now - noted <= sSpellNoteSteps;
        }

        const RagdollCore::SpellCastSettings& spellCastSettingsTuned()
        {
            static const auto tuned = RagdollCore::tuned([] { return RagdollCore::spellCastSettings(); });
            return tuned.get();
        }
    }

    void PhysicsSystem::noteSpellContact(const MWWorld::ConstPtr& target, const osg::Vec3f& point,
        const osg::Vec3f& travel, bool isBolt)
    {
        if (target.isEmpty() || !point.valid() || !travel.valid() || !mPassiveRagdolls.contains(target.mRef))
            return;
        SpellContactNote& note = mGameplay->mSpellContacts[target.mRef];
        note.mPoint = point;
        note.mTravel = travel;
        note.mIsBolt = isBolt;
        note.mContactStep = std::max<std::uint64_t>(1, mJoltStepSerial);
    }

    void PhysicsSystem::noteSpellBurst(const MWWorld::ConstPtr& target, const osg::Vec3f& centre, float radius)
    {
        if (target.isEmpty() || !centre.valid() || !std::isfinite(radius))
            return;
        const auto found = mPassiveRagdolls.find(target.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        const std::uint64_t now = std::max<std::uint64_t>(1, mJoltStepSerial);
        // Area bursts also blast passive corpses outward from the explosion centre.
        if (!found->second->mPowered && found->second->mRagdoll && found->second->mRagdoll->isAdded() && radius > 0.0f)
        {
            SpellContactNote& note = mGameplay->mSpellContacts[target.mRef];
            if (note.mBurstStep == now && (note.mCentre - centre).length2() < 1.0f)
                return;
            note.mCentre = centre;
            note.mRadius = radius;
            note.mBurstStep = now;
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            if (!found->second->mRagdoll || !found->second->mRagdoll->isAdded())
                return;
            const JPH::RVec3 blastCentre = Misc::Convert::toJolt<JPH::RVec3>(centre);
            auto& bi = mPhysicsSystem.GetBodyInterface();
            for (std::size_t i = 0; i < found->second->mRagdoll->getBodyCount(); ++i)
            {
                const JPH::BodyID id = found->second->mRagdoll->getBodyId(i);
                const JPH::RVec3 pos = bi.GetCenterOfMassPosition(id);
                const JPH::Vec3 away(pos - blastCentre);
                const float dist = away.Length();
                const float falloff = RagdollCore::spellBurstFalloff(dist, radius);
                if (falloff > 0.0f)
                {
                    const JPH::Vec3 dir = dist > 1e-3f ? away / dist : JPH::Vec3::sAxisZ();
                    bi.ActivateBody(id);
                    bi.AddImpulse(id, (dir + JPH::Vec3(0.0f, 0.0f, 0.35f)).Normalized() * (450.0f * falloff));
                }
            }
            return;
        }
        SpellContactNote& note = mGameplay->mSpellContacts[target.mRef];
        // One spell may burst several effects of different areas: the widest.
        if (note.mBurstStep != now || radius > note.mRadius)
        {
            note.mCentre = centre;
            note.mRadius = std::max(0.0f, radius);
        }
        note.mBurstStep = now;
    }

    bool PhysicsSystem::queueSpellBlow(const MWWorld::ConstPtr& target, const MWWorld::ConstPtr& caster,
        RagdollCore::SpellFamily family, float magnitude)
    {
        static const auto settings_tuned = RagdollCore::tuned([] { return RagdollCore::spellBlowSettings(); });
        const RagdollCore::SpellBlowSettings& settings = settings_tuned.get();
        if (!settings.on() || family == RagdollCore::SpellFamily::None || !(magnitude > 0.0f) || target.isEmpty())
            return false;
        // Defer snipe-ragdoll promotions when called from inside Stage 4 combat
        // (e.g. On-Strike AoE enchantments) so mPassiveRagdolls never rehashes
        // mid-iteration.
        if (mInStage4Combat && !mPassiveRagdolls.contains(target.mRef))
        {
            mDeferredSnipePromotions.push_back({ target, caster, family, magnitude });
            return true;
        }
        PassiveRagdollEntry* promoted = ensureSnipeRagdoll(target);
        if (!promoted || !promoted->mPowered || !promoted->mRagdoll)
            return false;
        const auto found = mPassiveRagdolls.find(target.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRagdoll)
            return false;
        const osg::Vec3f targetPosition = target.getRefData().getPosition().asVec3();
        float falloff = 1.0f;
        if (const auto note = mGameplay->mSpellContacts.find(target.mRef); note != mGameplay->mSpellContacts.end()
            && freshSpellNote(note->second.mBurstStep, mJoltStepSerial) && note->second.mRadius > 0.0f
            && (!freshSpellNote(note->second.mContactStep, mJoltStepSerial)
                || note->second.mBurstStep > note->second.mContactStep))
        {
            // Measure burst falloff to the physical body COM when known.
            const osg::Vec3f chest = found->second->mSituationKnown
                ? Misc::Convert::toOsg(found->second->mSituationCom)
                : targetPosition + osg::Vec3f(0.0f, 0.0f, 80.0f);
            falloff = RagdollCore::spellBurstFalloff((chest - note->second.mCentre).length(), note->second.mRadius);
        }
        const RagdollCore::SpellBlowShape shape = RagdollCore::spellBlowShape({ family, magnitude, falloff }, settings);
        if (!shape.moves())
            return false;
        for (PendingSpellBlow& pending : mGameplay->mPendingSpellBlows)
            if (pending.mTarget == target.mRef)
            {
                RagdollCore::mergeSpellBlow(pending.mShape, shape, settings);
                pending.mMagnitude += magnitude;
                return true;
            }
        PendingSpellBlow pending;
        pending.mTarget = target.mRef;
        pending.mCaster = caster.isEmpty() ? std::string("<none>") : caster.getCellRef().getRefId().toDebugString();
        if (!caster.isEmpty())
            pending.mFromCaster = targetPosition - caster.getRefData().getPosition().asVec3();
        pending.mShape = shape;
        pending.mMagnitude = magnitude;
        pending.mFalloff = falloff;
        mGameplay->mPendingSpellBlows.push_back(std::move(pending));
        return true;
    }

    void PhysicsSystem::flushSpellBlows()
    {
        if (mGameplay->mPendingSpellBlows.empty())
        {
            // Notes of spells that moved nothing (resisted, harmless) age out.
            if (mGameplay->mSpellContacts.size() > 64)
                std::erase_if(mGameplay->mSpellContacts, [&](const auto& note) {
                    return !freshSpellNote(note.second.mContactStep, mJoltStepSerial)
                        && !freshSpellNote(note.second.mBurstStep, mJoltStepSerial);
                });
            return;
        }
        std::vector<PendingSpellBlow> pendingBlows;
        pendingBlows.swap(mGameplay->mPendingSpellBlows);
        const RagdollCore::SpellCastSettings& castSettings = spellCastSettingsTuned();
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (const PendingSpellBlow& pending : pendingBlows)
        {
            const auto found = mPassiveRagdolls.find(pending.mTarget);
            if (found == mPassiveRagdolls.end() || !found->second->mRagdoll)
                continue;
            PassiveRagdollEntry& entry = *found->second;
            const bool powered = entry.mPowered;
            const std::size_t count = entry.mRagdoll->getBodyCount();
            const auto& masses = entry.mRagdoll->getBodyMasses();
            const auto excluded = [&](std::size_t i) {
                return entry.isDetachedWeaponBody(i) || (entry.mWeapon && entry.mWeapon->mWeaponBody == i)
                    || (entry.mShield && entry.mShield->mShieldBody == i);
            };
            JPH::RVec3 weighted = JPH::RVec3::sZero();
            float mass = 0.0f;
            for (std::size_t i = 0; i < count && i < masses.size(); ++i)
                if (!excluded(i))
                {
                    weighted += bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(i)) * masses[i];
                    mass += masses[i];
                }
            if (!(mass > 0.0f))
                continue;
            const JPH::RVec3 com = weighted / mass;

            // Where and which way: the bolt's (or the touch's) contact, else
            // out from the burst's centre, else from the caster.
            const auto note = mGameplay->mSpellContacts.find(pending.mTarget);
            const bool freshContact = note != mGameplay->mSpellContacts.end() && freshSpellNote(note->second.mContactStep, mJoltStepSerial);
            const bool freshBurst = note != mGameplay->mSpellContacts.end() && freshSpellNote(note->second.mBurstStep, mJoltStepSerial);
            const bool burst = freshBurst && (!freshContact || note->second.mBurstStep > note->second.mContactStep);
            const bool contact = freshContact && !burst;
            JPH::Vec3 direction = Misc::Convert::toJolt<JPH::Vec3>(pending.mFromCaster);
            JPH::RVec3 point = com;
            const char* source = "caster";
            if (contact)
            {
                point = Misc::Convert::toJolt<JPH::RVec3>(note->second.mPoint);
                if (note->second.mTravel.length2() > 1e-6f)
                    direction = Misc::Convert::toJolt<JPH::Vec3>(note->second.mTravel);
                source = "contact";
            }
            else if (burst)
            {
                const JPH::RVec3 centre = Misc::Convert::toJolt<JPH::RVec3>(note->second.mCentre);
                direction = JPH::Vec3(com - centre);
                point = centre;
                source = "burst";
            }
            direction = direction.NormalizedOr(JPH::Vec3(entry.reactionForward().GetX(), entry.reactionForward().GetY(), 0.0f)
                                                   .NormalizedOr(JPH::Vec3::sAxisY()) * -1.0f);

            // The part struck: the one nearest the contact (a burst: nearest
            // its centre). A bolt that passed a guarding shield bursts on it.
            std::size_t struck = count;
            float nearest = std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < count; ++i)
            {
                if (excluded(i))
                    continue;
                const float d = static_cast<float>(
                    (bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(i)) - point).LengthSq());
                if (d < nearest)
                {
                    nearest = d;
                    struck = i;
                }
            }
            bool shieldBurst = false;
            if (powered && contact && note->second.mIsBolt && castSettings.mShieldBurst && entry.mGuardActive
                && entry.shieldActive()
                && entry.mShield->mShieldBody < count && entry.mShield->mForearmBody < count)
            {
                const JPH::RVec3 shield = bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(entry.mShield->mShieldBody));
                if (RagdollCore::spellPathMeetsShield(JPH::Vec3(point), direction, JPH::Vec3(shield),
                        castSettings.mShieldRadius, castSettings.mShieldLookBack))
                {
                    shieldBurst = true;
                    struck = entry.mShield->mForearmBody;
                    point = shield;
                }
            }
            if (struck >= count)
                continue;
            if (burst)
            {
                // The surface facing the burst.
                point = bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(struck)) - JPH::RVec3(direction * 6.0f);
            }

            static const auto blowSettings_tuned = RagdollCore::tuned([] { return RagdollCore::spellBlowSettings(); });
            const RagdollCore::SpellBlowSettings& blowSettings = blowSettings_tuned.get();
            const RagdollCore::ElementalMotorEffect elem = RagdollCore::evaluateElementalMotorEffect(
                pending.mShape.mFamily, pending.mMagnitude, pending.mFalloff, shieldBurst);
            const float rawSpeed = pending.mShape.mApproachSpeed;
            const float lift = elem.mLiftRatio;
            const float totalBlastDv = RagdollCore::spellBlastVelocity(
                pending.mShape, blowSettings, elem.mMaxBlastDv, shieldBurst);
            const float fellThreshold
                = (entry.getPtr() == MWMechanics::getPlayer()) ? elem.mFellThresholdPlayer : elem.mFellThresholdNpc;
            const bool spellKnockdownImmune = entry.mSpellKnockdownImmunity > 0.0f;
            const bool willFell = powered && !shieldBurst && !spellKnockdownImmune && totalBlastDv >= fellThreshold
                && !entry.mSoftRootToppled && entry.mFallDecidedTime >= 1.2f && !entry.getPtr().isEmpty()
                && entry.getPtr().getClass().isActor()
                && !entry.getPtr().getClass().getCreatureStats(entry.getPtr()).isDead();

            RagdollCore::Blow blow;
            blow.mId = RagdollCore::nextBlowId();
            blow.mPhysicsStep = mJoltStepSerial;
            blow.mVictim = entry.mSerial;
            blow.mKind = RagdollCore::BlowKind::Magic;
            blow.mRegion = struck < entry.mBodyRegions.size() ? entry.mBodyRegions[struck]
                                                             : RagdollCore::AnatomicalRegion::Unknown;
            // For grounded (non-ragdoll) spell hits, route upper-body impacts to
            // Head (Fire face-shielding recoil) or Chest (Frost/Harm/Shock trunk fold)
            // instead of whipping a single hand or forearm while the torso runs on.
            if (powered && !shieldBurst && !willFell && pending.mShape.mFamily != RagdollCore::SpellFamily::None)
            {
                const bool legHit = blow.mRegion == RagdollCore::AnatomicalRegion::LeftThigh
                    || blow.mRegion == RagdollCore::AnatomicalRegion::RightThigh
                    || blow.mRegion == RagdollCore::AnatomicalRegion::LeftCalf
                    || blow.mRegion == RagdollCore::AnatomicalRegion::RightCalf
                    || blow.mRegion == RagdollCore::AnatomicalRegion::LeftFoot
                    || blow.mRegion == RagdollCore::AnatomicalRegion::RightFoot;
                if (!legHit)
                {
                    if (pending.mShape.mFamily == RagdollCore::SpellFamily::Fire)
                        blow.mRegion = RagdollCore::AnatomicalRegion::Head;
                    else if (blow.mRegion != RagdollCore::AnatomicalRegion::Head
                        && blow.mRegion != RagdollCore::AnatomicalRegion::Neck
                        && blow.mRegion != RagdollCore::AnatomicalRegion::Abdomen)
                        blow.mRegion = RagdollCore::AnatomicalRegion::Chest;
                }
            }
            blow.mBodyIndex = static_cast<std::uint32_t>(struck);
            blow.mDirection = direction;
            blow.mPoint = point;
            blow.mAttackerToVictim = JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f);
            // Keep the concentrated single-limb strike moderate so a spell doesn't
            // violently whip only one struck hand/head while leaving the rest of the
            // body behind; route the main force through broad whole-body carry + wave.
            blow.mApproachSpeed = std::min(rawSpeed * 0.18f, 1200.0f);
            blow.mCarriedMass = pending.mShape.mCarriedMass;
            blow.mBodyCarry = powered ? totalBlastDv * (willFell ? 0.55f : 0.42f) : 0.0f;
            blow.mDamage = pending.mShape.mDamage;
            blow.mReactionImpulse = pending.mShape.mDamage * pending.mShape.mReactionShare
                * MWMechanics::getPhysicalReactionPerDamage() * regionReactionScale(blow.mRegion);
            // On a shield: at most a flinch (as any guarded blow), no limb damage or daze.
            blow.mBlocked = shieldBurst;
            blow.mTierCap = static_cast<std::int8_t>(
                shieldBurst ? std::min(pending.mShape.mTierCap, RagdollCore::ReactionTier::Flinch) : pending.mShape.mTierCap);
            if (!shieldBurst && !spellKnockdownImmune && totalBlastDv >= fellThreshold)
                blow.mTierCap = static_cast<std::int8_t>(RagdollCore::ReactionTier::Down);
            else if (!shieldBurst && totalBlastDv >= 42.0f
                && blow.mTierCap < static_cast<std::int8_t>(RagdollCore::ReactionTier::Stagger))
                blow.mTierCap = static_cast<std::int8_t>(RagdollCore::ReactionTier::Stagger);

            float pushed = -1.0f;
            bool felled = false;
            if (powered)
            {
                blow.mVictimState = entry.blowVictimState();
                pushed = blow.valid() ? applyBlowReaction(entry, blow) : -1.0f;
                // Strong unblocked magic blasts knock standing targets off their feet
                // so the soft-root anchor releases and lets the whole body fly back.
                if (willFell)
                {
                    const JPH::Vec3 flat = JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisY());
                    entry.decideFall("spell", { flat.GetX(), flat.GetY() });
                    entry.mSpellKnockdownImmunity = RagdollCore::sSpellKnockdownImmunitySeconds;
                    felled = true;
                }
            }
            // Broad-surface blast wave across ALL non-excluded body parts with a wide
            // Gaussian falloff (~85 u radius). When the target stays on their feet, keep
            // lift near zero and anchor the planted feet (spellStandingWaveShare) so the
            // upper body and pelvis recoil over the feet and trigger real backward catch
            // steps rather than yanking both feet airborne into a sliding puck.
            const float waveLift = (felled || !powered) ? lift : 0.02f;
            const float waveDv = totalBlastDv * (!powered ? 0.90f : (felled ? 0.65f : 0.38f));
            if (waveDv > 10.0f)
            {
                const JPH::Vec3 flatDir = JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f).NormalizedOr(direction);
                const JPH::Vec3 baseDir = (felled || !powered) ? direction : flatDir;
                const JPH::Vec3 blastDir = (baseDir + JPH::Vec3(0.0f, 0.0f, waveLift)).NormalizedOr(baseDir);
                constexpr float invTwoRadiusSq = 1.0f / (2.0f * 85.0f * 85.0f);
                for (std::size_t i = 0; i < count && i < masses.size(); ++i)
                {
                    if (excluded(i))
                        continue;
                    const auto region = i < entry.mBodyRegions.size()
                        ? entry.mBodyRegions[i]
                        : RagdollCore::AnatomicalRegion::Unknown;
                    const float regionShare = (!felled && powered) ? RagdollCore::spellStandingWaveShare(region) : 1.0f;
                    if (regionShare <= 0.0f)
                        continue;
                    const JPH::BodyID bid = entry.mRagdoll->getBodyId(i);
                    const float distSq = static_cast<float>((bodies.GetCenterOfMassPosition(bid) - point).LengthSq());
                    const float surfaceWeight = (0.45f + 0.55f * std::exp(-distSq * invTwoRadiusSq)) * regionShare;
                    JPH::Vec3 addVel = blastDir * (waveDv * surfaceWeight);
                    // Strictly cap vertical pop so explosive magic feels punchy without
                    // ever launching actors out of the cell.
                    if (addVel.GetZ() > elem.mMaxVerticalPop)
                        addVel.SetZ(elem.mMaxVerticalPop);
                    bodies.ActivateBody(bid);
                    bodies.AddLinearVelocity(bid, addVel);
                }
            }
            // Elemental neuromuscular reaction across all four families (Fire face-shield,
            // Shock tetanic lockup + <= 12 Hz pulse -> knee release, Frost viscous ice-slip,
            // Harm leg-strength sap + gut-clutch).
            float give = 0.0f;
            if (powered && elem.active())
            {
                entry.beginElementalReaction(elem);
                if (!shieldBurst && pending.mShape.mFamily == RagdollCore::SpellFamily::Shock)
                {
                    give = std::clamp(std::max(pending.mShape.mGive / 260.0f, pending.mMagnitude / 25.0f), 0.35f, 1.0f);
                    for (std::size_t i = 0; i < count && i < entry.mBodyRegions.size(); ++i)
                    {
                        const auto region = entry.mBodyRegions[i];
                        if (region == RagdollCore::AnatomicalRegion::RightHand
                            || region == RagdollCore::AnatomicalRegion::LeftHand)
                            entry.beginHitGive(i, give * 0.5f);
                    }
                }
            }
            if (powered)
                entry.beginSpellHitRecoil(RagdollCore::spellHitMoveHold(totalBlastDv, give, shieldBurst, felled));
            Log(Debug::Info) << "RAGDOLL_SPELL_BLOW victim=" << entry.getPtr().getCellRef().getRefId()
                             << " caster=" << pending.mCaster
                             << " family=" << RagdollCore::spellFamilyName(pending.mShape.mFamily)
                             << " magnitude=" << pending.mMagnitude << " falloff=" << pending.mFalloff
                             << " source=" << source << " region=" << RagdollCore::regionName(blow.mRegion)
                             << " speed=" << rawSpeed << " blast_dv=" << totalBlastDv << " carry=" << blow.mBodyCarry
                             << " felled=" << felled << " cap="
                             << RagdollCore::reactionTierName(static_cast<RagdollCore::ReactionTier>(blow.mTierCap))
                             << " shield=" << shieldBurst << " give=" << give << " pushed=" << pushed;
            if (note != mGameplay->mSpellContacts.end())
                mGameplay->mSpellContacts.erase(note);
        }
    }

    std::optional<std::uint32_t> PhysicsSystem::getCastSpoils(const MWWorld::ConstPtr& actor) const
    {
        const auto found = mPassiveRagdolls.find(actor.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return std::nullopt;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        return found->second->mCastSpoils;
    }

    std::optional<std::pair<osg::Vec3f, osg::Vec3f>> PhysicsSystem::getSpellLaunch(
        const MWWorld::ConstPtr& caster, const osg::Vec3f& aimPoint)
    {
        const RagdollCore::SpellCastSettings& settings = spellCastSettingsTuned();
        if (!(settings.mAimGain > 0.0f) || caster.isEmpty() || !aimPoint.valid())
            return std::nullopt;
        const auto found = mPassiveRagdolls.find(caster.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRagdoll)
            return std::nullopt;
        PassiveRagdollEntry& entry = *found->second;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        const JPH::Vec3 aim = Misc::Convert::toJolt<JPH::Vec3>(aimPoint);
        const JPH::Vec3 base = Misc::Convert::toJolt<JPH::Vec3>(caster.getRefData().getPosition().asVec3());
        const JPH::Vec3 towards = (aim - base).NormalizedOr(JPH::Vec3::sAxisY());
        // The casting hand: the one further along the aim.
        std::optional<std::size_t> hand;
        float best = -std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < entry.mRagdoll->getBodyCount() && i < entry.mBodyRegions.size(); ++i)
        {
            const auto region = entry.mBodyRegions[i];
            if (region != RagdollCore::AnatomicalRegion::RightHand && region != RagdollCore::AnatomicalRegion::LeftHand)
                continue;
            const JPH::Vec3 at(bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(i)));
            const float along = (at - base).Dot(towards);
            if (along > best)
            {
                best = along;
                hand = i;
            }
        }
        if (!hand)
            return std::nullopt;
        const JPH::Vec3 palm(bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(*hand)));
        // The hand's error from its pose (physical - posed), both as body
        // origins of the same frame.
        JPH::Vec3 error = JPH::Vec3::sZero();
        if (entry.mCurrentPhysicsPoseCaptured && entry.mMotorTargetCaptured)
        {
            const auto physical = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *hand);
            const auto posed = entry.mRagdoll->getWorldBodyPosition(entry.mMotorTargetPose, *hand);
            if (physical && posed)
                error = JPH::Vec3(*physical - *posed);
        }
        // Start a little ahead of the palm, clear of the fingers.
        const JPH::Vec3 plain = (aim - palm).NormalizedOr(towards);
        const JPH::Vec3 origin = palm + plain * 10.0f;
        const JPH::Vec3 direction = RagdollCore::spellThrownAim(origin, aim, error, settings);
        const float thrown = std::acos(std::clamp(direction.Dot(plain), -1.0f, 1.0f)) * 57.29578f;
        Log(Debug::Info) << "RAGDOLL_SPELL_LAUNCH actor=" << caster.getCellRef().getRefId() << " hand="
                         << (entry.mBodyRegions[*hand] == RagdollCore::AnatomicalRegion::RightHand ? "right" : "left")
                         << " error=" << error.Length() << " thrown_deg=" << thrown
                         << " aim_distance=" << (aim - origin).Length();
        entry.mCastTrackTimer = std::max(entry.mCastTrackTimer, 0.55f);
        return std::make_pair(Misc::Convert::toOsg(origin), Misc::Convert::toOsg(direction));
    }

    namespace
    {
        bool effectsHaveHarmfulTouch(const ESM::EffectList& effects, const MWWorld::ESMStore& store)
        {
            for (const ESM::IndexedENAMstruct& ef : effects.mList)
            {
                if (ef.mData.mRange != ESM::RT_Touch)
                    continue;
                if (const ESM::MagicEffect* mgef = store.get<ESM::MagicEffect>().search(ef.mData.mEffectID))
                    if ((mgef->mData.mFlags & ESM::MagicEffect::Harmful) != 0)
                        return true;
            }
            return false;
        }
    }

    std::optional<PhysicsSystem::SpellTouch> PhysicsSystem::getSpellTouch(
        const MWWorld::ConstPtr& caster, float reach, bool logMiss, bool harmfulSpell)
    {
        if (caster.isEmpty() || !(reach > 0.0f))
            return std::nullopt;
        reach = std::max(reach, 30.0f);
        const auto found = mPassiveRagdolls.find(caster.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRagdoll)
            return std::nullopt;
        PassiveRagdollEntry& self = *found->second;
        const MWWorld::Ptr casterPtr = self.getPtr();
        const bool npcHarmful = harmfulSpell && !casterPtr.isEmpty() && casterPtr.getClass().isActor()
            && casterPtr != MWMechanics::getPlayer();
        const float casterYaw = caster.getRefData().getPosition().rot[2];
        const JPH::Vec3 casterForward(std::sin(casterYaw), std::cos(casterYaw), 0.0f);
        const osg::Vec3f casterOriginOsg = caster.getRefData().getPosition().asVec3();

        struct PalmSample
        {
            JPH::Vec3 mPos;
            bool mPhysical = true;
        };
        struct TouchCandidate
        {
            MWWorld::Ptr mPtr;
            float mGap = std::numeric_limits<float>::max();
            std::size_t mPalmIdx = 0;
            float mPhysicalGap = std::numeric_limits<float>::max();
            std::size_t mPhysicalPalmIdx = 0;
            float mFacingDot = 1.0f;
        };

        std::vector<PalmSample> palms;
        std::vector<TouchCandidate> candidates;
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
            // Each palm where it is and where the cast animation has it: at the
            // release the powered arm trails the animation's palm by 40-50 u
            // (SPELL-03, 11-26: a target 75 u away was never reached), and it
            // closes that gap within the release's next moments - the palm's
            // path through the release, not one frame of it.
            for (std::size_t i = 0; i < self.mRagdoll->getBodyCount() && i < self.mBodyRegions.size(); ++i)
                if (self.mBodyRegions[i] == RagdollCore::AnatomicalRegion::RightHand
                    || self.mBodyRegions[i] == RagdollCore::AnatomicalRegion::LeftHand)
                {
                    palms.push_back({ JPH::Vec3(bodies.GetCenterOfMassPosition(self.mRagdoll->getBodyId(i))), true });
                    if (self.mMotorTargetCaptured)
                        if (const auto posed = self.mRagdoll->getWorldBodyPosition(self.mMotorTargetPose, i))
                            palms.push_back({ JPH::Vec3(*posed), false });
                }
            if (palms.empty())
                return std::nullopt;

            const auto computeFacingDot = [&](const MWWorld::Ptr& targetPtr) -> float {
                const osg::Vec3f delta = targetPtr.getRefData().getPosition().asVec3() - casterOriginOsg;
                const float flat = std::hypot(delta.x(), delta.y());
                if (flat < 1e-3f)
                    return 1.0f;
                return (delta.x() * casterForward.GetX() + delta.y() * casterForward.GetY()) / flat;
            };

            // A body part's half thickness, roughly: the gap is to its surface.
            constexpr float partRadius = 9.0f;
            for (const auto& [ref, other] : mPassiveRagdolls)
            {
                if (ref == caster.mRef || !other->mRagdoll || !other->mPowered)
                    continue;
                const MWWorld::Ptr oPtr = other->getPtr();
                if (oPtr.isEmpty() || !oPtr.getClass().isActor()
                    || oPtr.getClass().getCreatureStats(oPtr).isDead())
                    continue;
                TouchCandidate cand;
                cand.mPtr = oPtr;
                cand.mFacingDot = computeFacingDot(oPtr);
                for (std::size_t i = 0; i < other->mRagdoll->getBodyCount(); ++i)
                {
                    if (other->isDetachedWeaponBody(i))
                        continue;
                    const JPH::Vec3 at(bodies.GetCenterOfMassPosition(other->mRagdoll->getBodyId(i)));
                    for (std::size_t p = 0; p < palms.size(); ++p)
                    {
                        const float gap = std::max(0.0f, (at - palms[p].mPos).Length() - partRadius);
                        if (gap < cand.mGap)
                        {
                            cand.mGap = gap;
                            cand.mPalmIdx = p;
                        }
                        if (palms[p].mPhysical && gap < cand.mPhysicalGap)
                        {
                            cand.mPhysicalGap = gap;
                            cand.mPhysicalPalmIdx = p;
                        }
                    }
                }
                if (cand.mGap < std::numeric_limits<float>::max())
                    candidates.push_back(std::move(cand));
            }
            // Unpowered actors: their capsule.
            for (const auto& [ref, actor] : mActors)
            {
                if (ref == caster.mRef || !actor)
                    continue;
                if (const auto powered = mPassiveRagdolls.find(ref);
                    powered != mPassiveRagdolls.end() && powered->second->mPowered)
                    continue;
                const MWWorld::Ptr aPtr = actor->getPtr();
                if (aPtr.isEmpty() || !aPtr.getClass().isActor()
                    || aPtr.getClass().getCreatureStats(aPtr).isDead())
                    continue;
                const osg::Vec3f centre = actor->getCollisionObjectPosition();
                const osg::Vec3f half = actor->getHalfExtents();
                TouchCandidate cand;
                cand.mPtr = aPtr;
                cand.mFacingDot = computeFacingDot(aPtr);
                for (std::size_t p = 0; p < palms.size(); ++p)
                {
                    const osg::Vec3f palm = Misc::Convert::toOsg(palms[p].mPos);
                    const osg::Vec3f flat(palm.x() - centre.x(), palm.y() - centre.y(), 0.0f);
                    const float across = std::max(0.0f, flat.length() - std::max(half.x(), half.y()));
                    const float above = std::max(0.0f, std::abs(palm.z() - centre.z()) - half.z());
                    const float gap = std::hypot(across, above);
                    if (gap < cand.mGap)
                    {
                        cand.mGap = gap;
                        cand.mPalmIdx = p;
                    }
                    if (palms[p].mPhysical && gap < cand.mPhysicalGap)
                    {
                        cand.mPhysicalGap = gap;
                        cand.mPhysicalPalmIdx = p;
                    }
                }
                if (cand.mGap < std::numeric_limits<float>::max())
                    candidates.push_back(std::move(cand));
            }
        }

        // For NPC harmful touch spells, prioritize actual hostiles over allies
        // standing shoulder-to-shoulder, prevent behind-the-back slaps, and only
        // allow accidental friendly-fire touch when an ally is squarely dead-center
        // in front and physically pressed right into the real palm (<= 5 u).
        constexpr float sNpcFriendlyTouchMaxGap = 5.0f;
        constexpr float sNpcFriendlyTouchMinDot = 0.85f;
        constexpr float sNpcHostileTouchMinDot = -0.15f;

        SpellTouch bestHostile;
        bestHostile.mGap = std::numeric_limits<float>::max();
        std::size_t hostilePalm = 0;

        SpellTouch bestFriendly;
        bestFriendly.mGap = std::numeric_limits<float>::max();
        std::size_t friendlyPalm = 0;

        SpellTouch nearestAny;
        nearestAny.mGap = std::numeric_limits<float>::max();

        for (const TouchCandidate& cand : candidates)
        {
            if (cand.mGap < nearestAny.mGap)
            {
                nearestAny.mGap = cand.mGap;
                nearestAny.mTarget = cand.mPtr;
            }
            if (npcHarmful)
            {
                if (MWMechanics::isFriendlyPhysicalContact(casterPtr, cand.mPtr))
                {
                    if (cand.mFacingDot >= sNpcFriendlyTouchMinDot && cand.mPhysicalGap <= sNpcFriendlyTouchMaxGap
                        && cand.mPhysicalGap < bestFriendly.mGap)
                    {
                        bestFriendly.mGap = cand.mPhysicalGap;
                        bestFriendly.mTarget = cand.mPtr;
                        friendlyPalm = cand.mPhysicalPalmIdx;
                    }
                    continue;
                }
                if (cand.mFacingDot < sNpcHostileTouchMinDot)
                    continue;
            }
            if (cand.mGap < bestHostile.mGap)
            {
                bestHostile.mGap = cand.mGap;
                bestHostile.mTarget = cand.mPtr;
                hostilePalm = cand.mPalmIdx;
            }
        }

        SpellTouch touch;
        std::size_t touchPalm = 0;
        if (!bestHostile.mTarget.isEmpty() && bestHostile.mGap <= reach)
        {
            touch = bestHostile;
            touchPalm = hostilePalm;
        }
        else if (npcHarmful && !bestFriendly.mTarget.isEmpty() && bestFriendly.mGap <= std::min(reach, sNpcFriendlyTouchMaxGap))
        {
            touch = bestFriendly;
            touchPalm = friendlyPalm;
        }
        else
        {
            // A miss: the palm further forward.
            std::size_t front = 0;
            for (std::size_t p = 1; p < palms.size(); ++p)
                if (palms[p].mPos.Dot(casterForward) > palms[front].mPos.Dot(casterForward))
                    front = p;
            touch.mPalm = Misc::Convert::toOsg(palms[front].mPos);
            const float gap = !bestHostile.mTarget.isEmpty() ? bestHostile.mGap : nearestAny.mGap;
            const MWWorld::Ptr nearestPtr = !bestHostile.mTarget.isEmpty() ? bestHostile.mTarget : nearestAny.mTarget;
            const std::string nearestId
                = nearestPtr.isEmpty() ? std::string("<none>") : nearestPtr.getCellRef().getRefId().toDebugString();
            touch.mTarget = MWWorld::Ptr();
            touch.mGap = gap;
            if (logMiss)
                Log(Debug::Info) << "RAGDOLL_SPELL_TOUCH actor=" << caster.getCellRef().getRefId()
                                 << " touched=0 nearest=" << nearestId << " gap=" << gap << " reach=" << reach;
            return touch;
        }
        touch.mPalm = Misc::Convert::toOsg(palms[touchPalm].mPos);
        self.mCastTrackTimer = std::max(self.mCastTrackTimer, 0.45f);
        Log(Debug::Info) << "RAGDOLL_SPELL_TOUCH actor=" << caster.getCellRef().getRefId()
                         << " touched=1 target=" << touch.mTarget.getCellRef().getRefId() << " gap=" << touch.mGap
                         << " reach=" << reach;
        return touch;
    }

    void PhysicsSystem::armLivePalmTouch(const MWWorld::Ptr& caster, const ESM::RefId& spellId, float duration,
        bool isEnchantment, const std::string& sourceName, const ESM::RefId& enchantmentId, ESM::RefNum item)
    {
        if (!sActiveInstance || caster.isEmpty() || spellId.empty() || !(duration > 0.0f))
            return;
        auto& self = *sActiveInstance;
        const auto found = self.mPassiveRagdolls.find(caster.mRef);
        if (found == self.mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRagdoll)
            return;
        found->second->mLivePalmTime = duration;
        for (LivePalmTouch& existing : self.mGameplay->mLivePalmTouches)
            if (existing.mCaster == caster.mRef)
            {
                existing.mSpellId = spellId;
                existing.mTimeLeft = duration;
                existing.mDuration = duration;
                existing.mIsEnchantment = isEnchantment;
                existing.mSourceName = sourceName;
                existing.mEnchantmentId = enchantmentId;
                existing.mItem = item;
                Log(Debug::Info) << "RAGDOLL_LIVE_PALM_ARM actor=" << caster.getCellRef().getRefId()
                                 << " spell=" << spellId << " ench=" << isEnchantment << " window=" << duration;
                return;
            }
        self.mGameplay->mLivePalmTouches.push_back(
            LivePalmTouch{ caster.mRef, spellId, duration, duration, isEnchantment, sourceName, enchantmentId, item });
        Log(Debug::Info) << "RAGDOLL_LIVE_PALM_ARM actor=" << caster.getCellRef().getRefId()
                         << " spell=" << spellId << " ench=" << isEnchantment << " window=" << duration;
    }

    bool PhysicsSystem::hasLivePalmTouch(const MWWorld::ConstPtr& caster)
    {
        if (!sActiveInstance || caster.isEmpty())
            return false;
        for (const LivePalmTouch& item : sActiveInstance->mGameplay->mLivePalmTouches)
            if (item.mCaster == caster.mRef && item.mTimeLeft > 0.0f)
                return true;
        return false;
    }

    void PhysicsSystem::stepLivePalmTouches(float dt)
    {
        if (mGameplay->mLivePalmTouches.empty() || !(dt > 0.0f))
            return;
        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
        // Snapshot active entries so spell execution (explodeTouchOnly/castTouchOnly)
        // cannot invalidate our iterator or caster reference if it teleports/kills an actor.
        std::vector<LivePalmTouch> snapshot;
        snapshot.swap(mGameplay->mLivePalmTouches);
        std::vector<LivePalmTouch> remaining;
        remaining.reserve(snapshot.size());

        const auto resolveEffects = [&](const LivePalmTouch& item, std::string& sourceName) -> const ESM::EffectList* {
            sourceName = item.mSourceName;
            if (item.mIsEnchantment)
            {
                if (const ESM::Enchantment* ench = store.get<ESM::Enchantment>().search(item.mEnchantmentId))
                    return &ench->mEffects;
            }
            else if (const ESM::Spell* spell = store.get<ESM::Spell>().search(item.mSpellId))
            {
                sourceName = spell->mName;
                return &spell->mEffects;
            }
            return nullptr;
        };

        for (LivePalmTouch& item : snapshot)
        {
            item.mTimeLeft -= dt;
            const auto found = mPassiveRagdolls.find(item.mCaster);
            if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRagdoll)
                continue;
            const MWWorld::Ptr casterPtr = found->second->getPtr();
            const bool alive = !casterPtr.isEmpty() && casterPtr.getClass().isActor()
                && !casterPtr.getClass().getCreatureStats(casterPtr).isDead();
            std::string sourceName;
            const ESM::EffectList* effects = resolveEffects(item, sourceName);
            const bool harmful = effects != nullptr && effectsHaveHarmfulTouch(*effects, store);

            if (!alive || item.mTimeLeft <= 0.0f)
            {
                // MAGIC-DESIGN.md Rule 7: if a live-palm area touch spell expires
                // without hitting a target, burst its area touch effects at the palm.
                found->second->mLivePalmTime = 0.0f;
                found->second->mLivePalmAt.reset();
                if (alive && item.mTimeLeft <= 0.0f && effects)
                {
                    bool hasAreaTouch = false;
                    for (const auto& ef : effects->mList)
                        if (ef.mData.mRange == ESM::RT_Touch && ef.mData.mArea > 0)
                        {
                            hasAreaTouch = true;
                            break;
                        }
                    if (hasAreaTouch)
                    {
                        osg::Vec3f burstPos = casterPtr.getRefData().getPosition().asVec3() + osg::Vec3f(0, 0, 88.0f);
                        if (const auto palm = getSpellTouch(casterPtr, 36.0f, false, harmful);
                            palm && palm->mPalm.length2() > 0.0f)
                            burstPos = palm->mPalm;
                        MWMechanics::CastSpell cast(casterPtr, MWWorld::Ptr(), false, false);
                        cast.mAlwaysSucceed = true;
                        cast.mId = item.mSpellId;
                        cast.mItem = item.mItem;
                        cast.mSourceName = sourceName;
                        cast.mHitPosition = burstPos;
                        cast.explodeTouchOnly(*effects);
                        Log(Debug::Info) << "RAGDOLL_LIVE_PALM_EXPIRE actor=" << casterPtr.getCellRef().getRefId()
                                         << " spell=" << item.mSpellId << " area_burst=1";
                    }
                }
                continue;
            }

            PassiveRagdollEntry& casterEntry = *found->second;
            casterEntry.mLivePalmTime = item.mTimeLeft;
            casterEntry.mCastTrackTimer = std::max(casterEntry.mCastTrackTimer, 0.40f);
            // Drive the casting hand via IK toward the closest hostile in front
            // (never steering an enemy's harmful touch palm onto a teammate!).
            const bool npcHarmful = harmful && casterPtr != MWMechanics::getPlayer();
            if (casterEntry.mSituationKnown)
            {
                const float yaw = casterPtr.getRefData().getPosition().rot[2];
                const JPH::Vec3 fwd(std::sin(yaw), std::cos(yaw), 0.0f);
                float bestDist = 140.0f;
                std::optional<JPH::RVec3> bestAim;
                for (const auto& [oRef, other] : mPassiveRagdolls)
                {
                    if (oRef == item.mCaster || !other || !other->mPowered || !other->mSituationKnown)
                        continue;
                    const MWWorld::Ptr oPtr = other->getPtr();
                    if (oPtr.isEmpty() || !oPtr.getClass().isActor()
                        || oPtr.getClass().getCreatureStats(oPtr).isDead())
                        continue;
                    if (npcHarmful && MWMechanics::isFriendlyPhysicalContact(casterPtr, oPtr))
                        continue;
                    const JPH::Vec3 to(other->mSituationCom - casterEntry.mSituationCom);
                    const float flat = std::hypot(to.GetX(), to.GetY());
                    if (flat < 1.0f || flat >= bestDist)
                        continue;
                    const JPH::Vec3 flatDir(to.GetX() / flat, to.GetY() / flat, 0.0f);
                    if (flatDir.Dot(fwd) < 0.35f)
                        continue;
                    bestDist = flat;
                    bestAim = other->mSituationCom + JPH::RVec3(0.0, 0.0, 18.0);
                }
                if (bestAim)
                {
                    const JPH::Vec3 back = JPH::Vec3(casterEntry.mSituationCom - *bestAim).NormalizedOr(-fwd);
                    casterEntry.mLivePalmAt = std::make_pair(*bestAim, back);
                }
                else
                {
                    casterEntry.mLivePalmAt = std::make_pair(
                        casterEntry.mSituationCom + JPH::RVec3(fwd * 55.0f) + JPH::RVec3(0.0, 0.0, 22.0), -fwd);
                }
            }
            // Check live palm-to-body contact; discharge immediately on touch!
            if (const auto touch = getSpellTouch(casterPtr, 36.0f, false, harmful); touch && !touch->mTarget.isEmpty())
            {
                const float elapsed = item.mDuration - item.mTimeLeft;
                casterEntry.mLivePalmTime = 0.0f;
                casterEntry.mLivePalmAt.reset();
                const osg::Vec3f dir
                    = touch->mTarget.getRefData().getPosition().asVec3() - casterPtr.getRefData().getPosition().asVec3();
                noteSpellContact(touch->mTarget, touch->mPalm, dir, false);
                MWMechanics::CastSpell cast(casterPtr, touch->mTarget, false, false);
                cast.mAlwaysSucceed = true;
                cast.mHitPosition = touch->mPalm;
                if (item.mIsEnchantment)
                {
                    if (const ESM::Enchantment* ench = store.get<ESM::Enchantment>().search(item.mEnchantmentId))
                        cast.castTouchOnly(ench, item.mSpellId, item.mItem, item.mSourceName);
                }
                else if (const ESM::Spell* spell = store.get<ESM::Spell>().search(item.mSpellId))
                {
                    cast.castTouchOnly(spell);
                }
                Log(Debug::Info) << "RAGDOLL_LIVE_PALM_HIT actor=" << casterPtr.getCellRef().getRefId()
                                 << " target=" << touch->mTarget.getCellRef().getRefId()
                                 << " spell=" << item.mSpellId << " ench=" << item.mIsEnchantment
                                 << " gap=" << touch->mGap << " after=" << elapsed;
                continue;
            }
            remaining.push_back(std::move(item));
        }

        // Preserve any newly-armed live palm touches created during callbacks above.
        for (auto& added : mGameplay->mLivePalmTouches)
            remaining.push_back(std::move(added));
        mGameplay->mLivePalmTouches = std::move(remaining);
    }

    void PhysicsSystem::stepLinkedDroppedWeapons(float dt)
    {
        MWWorld::WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
        if (!mGameplay->mDeferredLinkedDropDeletes.empty())
        {
            std::vector<ESM::RefNum> deferred;
            deferred.swap(mGameplay->mDeferredLinkedDropDeletes);
            for (const ESM::RefNum& worldRefNum : deferred)
            {
                const MWWorld::Ptr worldItem = worldRefNum.isSet() ? worldModel->getPtr(worldRefNum) : MWWorld::Ptr();
                if (isSafeLinkedWorldDrop(worldItem))
                    MWBase::Environment::get().getWorld()->deleteObject(worldItem);
            }
        }
        if (mGameplay->mLinkedDroppedWeapons.empty())
            return;
        mGameplay->mLinkedDropCheckAccum += std::max(0.0f, dt);
        if (mGameplay->mLinkedDropCheckAccum < 0.1f)
            return;
        mGameplay->mLinkedDropCheckAccum = 0.0f;

        std::vector<MWWorld::Ptr> toDelete;
        for (auto it = mGameplay->mLinkedDroppedWeapons.begin(); it != mGameplay->mLinkedDroppedWeapons.end();)
        {
            const MWWorld::Ptr corpsePtr
                = it->mCorpseRefNum.isSet() ? worldModel->getPtr(it->mCorpseRefNum) : MWWorld::Ptr();
            const MWWorld::Ptr worldItem
                = it->mWorldItemRefNum.isSet() ? worldModel->getPtr(it->mWorldItemRefNum) : MWWorld::Ptr();

            const bool corpseGone = corpsePtr.isEmpty() || corpsePtr.mRef->isDeleted()
                || !corpsePtr.getClass().isActor()
                || !corpsePtr.getClass().getCreatureStats(corpsePtr).isDead()
                || !corpsePtr.getClass().hasInventoryStore(corpsePtr);
            if (corpseGone)
            {
                if (!it->mDeletingWorld && isSafeLinkedWorldDrop(worldItem))
                {
                    toDelete.push_back(worldItem);
                    Log(Debug::Info) << "RAGDOLL_LINKED_DROP_DISPOSED corpse="
                                     << (corpsePtr.isEmpty() ? ESM::RefId() : corpsePtr.getCellRef().getRefId())
                                     << " item=" << it->mRecordId << " step=1";
                }
                it = mGameplay->mLinkedDroppedWeapons.erase(it);
                continue;
            }

            if (!isSafeLinkedWorldDrop(worldItem))
            {
                const bool worldTaken = worldItem.isEmpty() || worldItem.mRef->isDeleted()
                    || worldItem.getContainerStore() != nullptr;
                if (!it->mDeletingWorld && worldTaken)
                {
                    corpsePtr.getClass().getInventoryStore(corpsePtr).remove(it->mRecordId, 1);
                    Log(Debug::Info) << "RAGDOLL_LINKED_DROP_LOOTED_WORLD corpse="
                                     << corpsePtr.getCellRef().getRefId() << " item=" << it->mRecordId
                                     << " step=1";
                }
                it = mGameplay->mLinkedDroppedWeapons.erase(it);
                continue;
            }

            const int curCount = corpsePtr.getClass().getInventoryStore(corpsePtr).count(it->mRecordId);
            if (curCount < it->mInitialInvCount)
            {
                toDelete.push_back(worldItem);
                Log(Debug::Info) << "RAGDOLL_LINKED_DROP_LOOTED_CORPSE corpse="
                                 << corpsePtr.getCellRef().getRefId() << " item=" << it->mRecordId
                                 << " inv_count=" << curCount << "/" << it->mInitialInvCount;
                it = mGameplay->mLinkedDroppedWeapons.erase(it);
                continue;
            }
            ++it;
        }
        for (const MWWorld::Ptr& worldItem : toDelete)
        {
            if (isSafeLinkedWorldDrop(worldItem))
                MWBase::Environment::get().getWorld()->deleteObject(worldItem);
        }
    }

    void PhysicsSystem::prepareLinkedDroppedWeaponsForSave(std::vector<MWWorld::Ptr>& hiddenOut)
    {
        MWWorld::WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
        auto hideWorldCopy = [&](const MWWorld::Ptr& worldItem) {
            if (!isSafeLinkedWorldDrop(worldItem))
                return;
            worldItem.getCellRef().setCount(0);
            hiddenOut.push_back(worldItem);
        };
        for (const LinkedDroppedWeapon& link : mGameplay->mLinkedDroppedWeapons)
        {
            if (link.mDeletingWorld || !link.mWorldItemRefNum.isSet())
                continue;
            hideWorldCopy(worldModel->getPtr(link.mWorldItemRefNum));
        }
        for (const ESM::RefNum& pendingRefNum : mGameplay->mDeferredLinkedDropDeletes)
        {
            if (pendingRefNum.isSet())
                hideWorldCopy(worldModel->getPtr(pendingRefNum));
        }
    }

    void PhysicsSystem::restoreLinkedDroppedWeaponsAfterSave(const std::vector<MWWorld::Ptr>& hidden)
    {
        for (const MWWorld::Ptr& worldItem : hidden)
        {
            if (!worldItem.isEmpty())
                worldItem.getCellRef().setCount(1);
        }
    }

    void PhysicsSystem::stepWeaponProjectileDeflect(float dt)
    {
        if (mProjectiles.empty() || mPassiveRagdolls.empty())
            return;

        // Closest points between segments [a0, a1] and [b0, b1].
        const auto segSegClosest = [](const JPH::RVec3& a0, const JPH::RVec3& a1,
            const JPH::RVec3& b0, const JPH::RVec3& b1, JPH::RVec3& outA, JPH::RVec3& outB) -> float {
            const JPH::Vec3 d1 = JPH::Vec3(a1 - a0);
            const JPH::Vec3 d2 = JPH::Vec3(b1 - b0);
            const JPH::Vec3 r = JPH::Vec3(a0 - b0);
            const float a = d1.Dot(d1);
            const float e = d2.Dot(d2);
            const float f = d2.Dot(r);
            float s = 0.0f, t = 0.0f;
            if (a <= 1e-6f && e <= 1e-6f)
            {
                s = t = 0.0f;
            }
            else if (a <= 1e-6f)
            {
                s = 0.0f;
                t = std::clamp(f / e, 0.0f, 1.0f);
            }
            else
            {
                const float c = d1.Dot(r);
                if (e <= 1e-6f)
                {
                    t = 0.0f;
                    s = std::clamp(-c / a, 0.0f, 1.0f);
                }
                else
                {
                    const float b = d1.Dot(d2);
                    const float denom = a * e - b * b;
                    s = denom != 0.0f ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
                    t = (b * s + f) / e;
                    if (t < 0.0f)
                    {
                        t = 0.0f;
                        s = std::clamp(-c / a, 0.0f, 1.0f);
                    }
                    else if (t > 1.0f)
                    {
                        t = 1.0f;
                        s = std::clamp((b - c) / a, 0.0f, 1.0f);
                    }
                }
            }
            outA = a0 + d1 * s;
            outB = b0 + d2 * t;
            return static_cast<float>((outA - outB).Length());
        };

        auto& bi = mPhysicsSystem.GetBodyInterface();
        const float sweepBack = std::clamp(dt, 0.01f, 0.045f);
        constexpr float sweepAhead = 0.008f;

        for (auto& [projId, projectile] : mProjectiles)
        {
            if (!projectile || !projectile->isActive())
                continue;
            // Physical projectiles only (arrows, bolts, thrown weapons) — never magic bolts.
            if (!mPhysicalProjectileIds.contains(projId))
                continue;
            const JPH::BodyID projBody = projectile->getPhysicsBody();
            if (projBody.IsInvalid())
                continue;
            const JPH::RVec3 curPos = Misc::Convert::toJolt<JPH::RVec3>(projectile->getSimulationPosition());
            const JPH::Vec3 projVel = bi.GetLinearVelocity(projBody);
            const JPH::RVec3 pA = curPos - projVel * sweepBack;
            const JPH::RVec3 pB = curPos + projVel * sweepAhead;
            const MWWorld::Ptr caster = projectile->getCaster();

            for (auto& [ragRef, entryPtr] : mPassiveRagdolls)
            {
                (void)ragRef;
                if (!entryPtr || !entryPtr->mPowered || !entryPtr->mRagdoll || !entryPtr->mRagdoll->isAdded())
                    continue;
                PassiveRagdollEntry& entry = *entryPtr;
                const MWWorld::Ptr actor = entry.getPtr();
                if (actor.isEmpty() || actor == caster)
                    continue;
                if (actor.getClass().isActor() && actor.getClass().getCreatureStats(actor).isDead())
                    continue;

                const bool weaponDrawn = actor.getClass().isActor()
                    && actor.getClass().getCreatureStats(actor).getDrawState() == MWMechanics::DrawState::Weapon;

                // 1) Actively swinging melee weapon swats physical arrows / bolts out of mid-air:
                // strictly on the outer striking blade away from hands/forearms, during live mid-cut!
                if (weaponDrawn && entry.mWeapon && entry.mWeapon->mAttached && entry.mWeapon->tipDistanceFromHand() > 10.0f)
                {
                    const JPH::BodyID wid = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
                    if (!wid.IsInvalid())
                    {
                        const JPH::RVec3 wPos = bi.GetCenterOfMassPosition(wid);
                        const JPH::Quat wRot = bi.GetRotation(wid);
                        const JPH::Vec3 axis = (wRot * entry.mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                        const float gripToTip = std::max(10.0f, entry.mWeapon->tipDistanceFromHand());
                        const JPH::RVec3 gripWorld = wPos - JPH::RVec3(wRot * entry.mWeapon->mCenterFromHand);
                        float startAlong = std::min(gripToTip * 0.75f, std::max(10.0f, 0.28f * gripToTip));
                        for (const auto* armChain : { &entry.mRightArm, &entry.mLeftArm })
                        {
                            if (!*armChain)
                                continue;
                            const JPH::BodyID hid = entry.mRagdoll->getBodyId((*armChain)->mHand);
                            if (!hid.IsInvalid())
                            {
                                const JPH::RVec3 hPos = bi.GetCenterOfMassPosition(hid);
                                const float handAlong = JPH::Vec3(hPos - gripWorld).Dot(axis);
                                if (handAlong > 0.0f && handAlong + 8.5f < gripToTip * 0.85f)
                                    startAlong = std::max(startAlong, handAlong + 8.5f);
                            }
                        }
                        const JPH::RVec3 segA = gripWorld + JPH::RVec3(axis * startAlong);
                        const JPH::RVec3 segB = gripWorld + JPH::RVec3(axis * gripToTip);
                        const float tipSpeed = bi.GetPointVelocity(wid, segB).Length();
                        const bool activeCutNow = entry.mHscActive
                            ? (entry.mAttackStage == PassiveRagdollEntry::AttackStage::Cut
                                  && entry.mAttackCut >= 0.08f && entry.mAttackCut <= 0.86f)
                            : (entry.mSwing.mSwinging || entry.mAiStrikeActive);
                        const bool swinging = activeCutNow && tipSpeed >= 440.0f;
                        if (swinging)
                        {
                            JPH::RVec3 onProj, onBlade;
                            const float dist = segSegClosest(pA, pB, segA, segB, onProj, onBlade);
                            const float bladePointSpeed = bi.GetPointVelocity(wid, onBlade).Length();
                            const JPH::Vec3 incomingDir = projVel.NormalizedOr(entry.reactionForward() * -1.0f);
                            const JPH::Vec3 flatDir = JPH::Vec3(incomingDir.GetX(), incomingDir.GetY(), 0.0f).NormalizedOr(incomingDir);
                            const bool frontalParry = flatDir.Dot(entry.reactionForward()) < -0.35f;
                            bool hitHandOrArm = false;
                            if (dist <= 7.5f)
                            {
                                for (const auto* armChain : { &entry.mRightArm, &entry.mLeftArm })
                                {
                                    if (!*armChain)
                                        continue;
                                    const JPH::BodyID hid = entry.mRagdoll->getBodyId((*armChain)->mHand);
                                    if (!hid.IsInvalid())
                                    {
                                        const JPH::RVec3 hPos = bi.GetCenterOfMassPosition(hid);
                                        const float dHand = static_cast<float>((onProj - hPos).Length());
                                        if (dHand <= 9.5f || dHand <= dist + 1.5f)
                                            hitHandOrArm = true;
                                    }
                                    const JPH::BodyID eid = entry.mRagdoll->getBodyId((*armChain)->mElbow);
                                    if (!eid.IsInvalid())
                                    {
                                        const JPH::RVec3 ePos = bi.GetCenterOfMassPosition(eid);
                                        if (static_cast<float>((onProj - ePos).Length()) <= 8.5f)
                                            hitHandOrArm = true;
                                    }
                                }
                            }
                            if (dist <= 7.5f && !hitHandOrArm && bladePointSpeed >= 260.0f && frontalParry)
                            {
                                const JPH::Vec3 hitNorm = (-incomingDir).NormalizedOr(JPH::Vec3::sAxisZ());
                                projectile->hit(JPH::BodyID(), Misc::Convert::toOsg(onBlade), Misc::Convert::toOsg(hitNorm));
                                spawnSparks(onBlade, hitNorm, 720.0f);
                                bi.AddImpulse(wid, incomingDir * 110.0f, onBlade);
                                static const ESM::RefId clang = ESM::RefId::stringRefId("Heavy Armor Hit");
                                MWBase::Environment::get().getSoundManager()->playSound3D(actor, clang, 0.95f, 1.52f);
                                Log(Debug::Info) << "RAGDOLL_PROJECTILE_DEFLECT actor=" << actor.getCellRef().getRefId()
                                                 << " by=blade dist=" << dist << " tip_speed=" << tipSpeed;
                                break;
                            }
                        }
                    }
                }

                // 2) Raised shield catches incoming physical arrows / bolts right on the shield face.
                if (entry.shieldActive() && entry.mGuardActive)
                {
                    const JPH::BodyID sid = entry.mRagdoll->getBodyId(entry.mShield->mShieldBody);
                    if (!sid.IsInvalid())
                    {
                        const JPH::RVec3 sPos = bi.GetCenterOfMassPosition(sid);
                        const JPH::Vec3 ab = JPH::Vec3(pB - pA);
                        const float abLenSq = std::max(1e-4f, ab.LengthSq());
                        const float t = std::clamp(JPH::Vec3(sPos - pA).Dot(ab) / abLenSq, 0.0f, 1.0f);
                        const JPH::RVec3 closest = pA + ab * t;
                        const float dist = static_cast<float>((sPos - closest).Length());
                        const JPH::Vec3 incomingDir = projVel.NormalizedOr(entry.reactionForward() * -1.0f);
                        const JPH::Vec3 flatDir = JPH::Vec3(incomingDir.GetX(), incomingDir.GetY(), 0.0f).NormalizedOr(incomingDir);
                        if (dist <= 20.0f && flatDir.Dot(entry.reactionForward()) < -0.20f)
                        {
                            const JPH::Vec3 hitNorm = (-incomingDir).NormalizedOr(JPH::Vec3::sAxisZ());
                            projectile->hit(JPH::BodyID(), Misc::Convert::toOsg(sPos), Misc::Convert::toOsg(hitNorm));
                            spawnSparks(sPos, hitNorm, 480.0f);
                            bi.AddImpulse(sid, incomingDir * 140.0f, sPos);
                            static const ESM::RefId thud = ESM::RefId::stringRefId("Medium Armor Hit");
                            MWBase::Environment::get().getSoundManager()->playSound3D(actor, thud, 1.0f, 1.15f);
                            if (actor == MWMechanics::getPlayer())
                                actor.getClass().skillUsageSucceeded(actor, ESM::Skill::Block, ESM::Skill::Block_Success);
                            Log(Debug::Info) << "RAGDOLL_PROJECTILE_DEFLECT actor=" << actor.getCellRef().getRefId()
                                             << " by=shield dist=" << dist;
                            break;
                        }
                    }
                }
            }
        }
    }

}
