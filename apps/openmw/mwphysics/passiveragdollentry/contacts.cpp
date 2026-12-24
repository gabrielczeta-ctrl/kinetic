// PassiveRagdollEntry: contacts implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
        auto PassiveRagdollEntry::isSoftRootCoreBody(const JPH::BodyID& id) const -> bool
    {
        return std::binary_search(mSoftRootCoreBodies.begin(), mSoftRootCoreBodies.end(), id);
    }

        auto PassiveRagdollEntry::consumeWorldImpact() -> std::optional<PendingWorldImpact>
    {
        std::scoped_lock lock(mWorldImpactMutex);
        auto out = mPendingWorldImpact;
        mPendingWorldImpact.reset();
        return out;
    }

        auto PassiveRagdollEntry::consumeHeadBonk() -> std::optional<PendingHeadBonk>
    {
        std::scoped_lock lock(mHeadBonkMutex);
        auto out = mPendingHeadBonk;
        mPendingHeadBonk.reset();
        return out;
    }

        void PassiveRagdollEntry::updateSheathedWeaponMass(bool sheathed)
    {
        if (!mWeapon || !mRagdoll)
            return;
        // A released (dropped) weapon keeps its body: give it its mass back.
        if (!mWeapon->mAttached)
            sheathed = false;
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHEATHED_MASS");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || sheathed == mWeaponMassSheathed)
            return;
        const auto& masses = mRagdoll->getBodyMasses();
        if (!mWeaponDrawnMass && mWeapon->mWeaponBody < masses.size())
            mWeaponDrawnMass = masses[mWeapon->mWeaponBody];
        if (!mWeaponDrawnMass)
            return;
        if (mRagdoll->setBodyMass(mWeapon->mWeaponBody, sheathed ? 0.02f * *mWeaponDrawnMass : *mWeaponDrawnMass))
            mWeaponMassSheathed = sheathed;
    }

        void PassiveRagdollEntry::updateSheathedArmSprings(bool sheathed)
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHEATHED_ARM");
            return !(text && std::atoi(text) == 0);
        });
        if (!enabled_tuned.get() || !mRagdoll || !mRuntimeProfile || !mLeftArm || !mRightArm || mFallProtectRunning)
            return;
        if (!mWeapon || !mWeapon->mAttached)
            sheathed = false;
        if (!sheathed && !mSheathedArmMirrored)
            return;
        const auto& bodies = mRuntimeProfile->mBodies;
        const std::array<std::pair<std::size_t, std::size_t>, 4> pairs{ { { mRightArm->mFrame, mLeftArm->mFrame },
            { mRightArm->mShoulder, mLeftArm->mShoulder }, { mRightArm->mElbow, mLeftArm->mElbow },
            { mRightArm->mHand, mLeftArm->mHand } } };
        for (const auto& [right, left] : pairs)
        {
            const std::size_t from = sheathed ? left : right;
            if (right >= bodies.size() || from >= bodies.size() || !bodies[from].mConstraint
                || !bodies[right].mConstraint)
                continue;
            const auto& motor = bodies[from].mConstraint->mMotor;
            mRagdoll->setMotorSpring(right, motor.mFrequency, motor.mDamping);
            mRagdoll->setMotorMaximumTorque(right, motor.mMaximumTorque);
        }
        // While sheathed, keep both clavicles in their tight neutral cones
        // (two-handed weapon builds widen both clavicles to 0.5 rad) and
        // open the right shoulder cone so an actor whose weapon rig was
        // built mid-draw can never get their sheathed right arm trapped
        // high and out to the side.
        if (!mRangedShouldersOpen)
        {
            for (const std::size_t clav : { mLeftArm->mFrame, mRightArm->mFrame })
            {
                if (clav >= bodies.size() || !bodies[clav].mConstraint)
                    continue;
                const auto& c = *bodies[clav].mConstraint;
                if (sheathed)
                    mRagdoll->setSwingTwistJointLimits(clav, std::min(c.mNormalHalfConeAngle, 0.25f),
                        std::min(c.mPlaneHalfConeAngle, 0.20f), std::max(c.mTwistMinAngle, -0.15f),
                        std::min(c.mTwistMaxAngle, 0.15f));
                else
                    mRagdoll->setSwingTwistJointLimits(
                        clav, c.mNormalHalfConeAngle, c.mPlaneHalfConeAngle, c.mTwistMinAngle, c.mTwistMaxAngle);
            }
        }
        mSheathedArmMirrored = sheathed;
        restoreRestingShoulderLimits(*mRuntimeProfile, 1);
    }

        void PassiveRagdollEntry::restoreRestingShoulderLimits(const RagdollCore::RagdollProfile& profile, std::size_t side)
    {
        const auto& arm = side == 0 ? mLeftArm : mRightArm;
        if (!arm || !mRagdoll || arm->mShoulder >= profile.mBodies.size()
            || !profile.mBodies[arm->mShoulder].mConstraint)
            return;
        const auto& c = *profile.mBodies[arm->mShoulder].mConstraint;
        float normalCone = c.mNormalHalfConeAngle;
        float planeCone = c.mPlaneHalfConeAngle;
        float twistMin = c.mTwistMinAngle;
        float twistMax = c.mTwistMaxAngle;
        const bool reachingOpen = side == 0 ? mLeftShoulderOpen : mRightShoulderOpen;
        if (reachingOpen)
        {
            const auto& active = profile.mActiveController;
            normalCone = std::max(normalCone, active.mBraceShoulderNormalHalfCone);
            planeCone = std::max(planeCone, active.mBraceShoulderPlaneHalfCone);
            twistMin = std::min(twistMin, -active.mBraceShoulderTwistLimit);
            twistMax = std::max(twistMax, active.mBraceShoulderTwistLimit);
        }
        if (mRangedShouldersOpen)
        {
            normalCone = std::max(normalCone, 1.95f);
            planeCone = std::max(planeCone, 1.90f);
            twistMin = std::min(twistMin, -2.70f);
            twistMax = std::max(twistMax, 2.70f);
        }
        else if (!reachingOpen && mSheathedArmMirrored && side == 1)
        {
            normalCone = std::max(normalCone, 1.55f);
            planeCone = std::max(planeCone, 1.45f);
            twistMin = std::min(twistMin, -1.15f);
            twistMax = std::max(twistMax, 1.15f);
        }
        mRagdoll->setSwingTwistJointLimits(arm->mShoulder, normalCone, planeCone, twistMin, twistMax);
    }

        void PassiveRagdollEntry::restoreRestingClavicleAndWristLimits(const RagdollCore::RagdollProfile& profile, std::size_t side)
    {
        const auto& arm = side == 0 ? mLeftArm : mRightArm;
        if (!arm || !mRagdoll)
            return;
        const auto& bodies = profile.mBodies;
        if (arm->mFrame < bodies.size() && bodies[arm->mFrame].mConstraint)
        {
            const auto& c = *bodies[arm->mFrame].mConstraint;
            if (mRangedShouldersOpen)
                mRagdoll->setSwingTwistJointLimits(arm->mFrame, std::max(c.mNormalHalfConeAngle, 0.65f),
                    std::max(c.mPlaneHalfConeAngle, 0.50f), std::min(c.mTwistMinAngle, -0.90f),
                    std::max(c.mTwistMaxAngle, 0.90f));
            else if (mSheathedArmMirrored)
                mRagdoll->setSwingTwistJointLimits(arm->mFrame, std::min(c.mNormalHalfConeAngle, 0.25f),
                    std::min(c.mPlaneHalfConeAngle, 0.20f), std::max(c.mTwistMinAngle, -0.15f),
                    std::min(c.mTwistMaxAngle, 0.15f));
            else
                mRagdoll->setSwingTwistJointLimits(
                    arm->mFrame, c.mNormalHalfConeAngle, c.mPlaneHalfConeAngle, c.mTwistMinAngle, c.mTwistMaxAngle);
        }
        if (arm->mHand < bodies.size() && bodies[arm->mHand].mConstraint)
        {
            const auto& c = *bodies[arm->mHand].mConstraint;
            if (mRangedShouldersOpen)
                mRagdoll->setSwingTwistJointLimits(arm->mHand, std::max(c.mNormalHalfConeAngle, 1.85f),
                    std::max(c.mPlaneHalfConeAngle, 1.85f), std::min(c.mTwistMinAngle, -2.60f),
                    std::max(c.mTwistMaxAngle, 2.60f));
            else
                mRagdoll->setSwingTwistJointLimits(
                    arm->mHand, c.mNormalHalfConeAngle, c.mPlaneHalfConeAngle, c.mTwistMinAngle, c.mTwistMaxAngle);
        }
    }

        void PassiveRagdollEntry::restoreRestingElbowLimits(const RagdollCore::RagdollProfile& profile, std::size_t side)
    {
        const auto& arm = side == 0 ? mLeftArm : mRightArm;
        if (!arm || !mRagdoll || arm->mElbow >= profile.mBodies.size()
            || !profile.mBodies[arm->mElbow].mConstraint)
            return;
        const auto& c = *profile.mBodies[arm->mElbow].mConstraint;
        float minAngle = c.mHingeMinAngle;
        float maxAngle = c.mHingeMaxAngle;
        if (mRangedShouldersOpen)
        {
            minAngle = std::min(minAngle, -0.15f);
            maxAngle = std::max(maxAngle, 2.80f);
        }
        else if (side == 1 && mHscElbowOpen && mHscElbowAuthored)
        {
            static const auto hscElbow_tuned = RagdollCore::tuned<float>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_ELBOW", 2.5f); });
            minAngle = mHscElbowAuthored->first;
            maxAngle = std::max(mHscElbowAuthored->second, hscElbow_tuned.get());
        }
        mRagdoll->setHingeJointLimits(arm->mElbow, minAngle, maxAngle);
    }

        void PassiveRagdollEntry::updateRangedShoulderLimits()
    {
        if (!mRagdoll || !mRuntimeProfile || mFallProtectRunning)
            return;
        const bool open = rangedWeaponDrawn() && mRagdoll->isRootKinematic();
        if (open == mRangedShouldersOpen)
            return;
        mRangedShouldersOpen = open;
        for (std::size_t side = 0; side < 2; ++side)
        {
            restoreRestingShoulderLimits(*mRuntimeProfile, side);
            restoreRestingClavicleAndWristLimits(*mRuntimeProfile, side);
            restoreRestingElbowLimits(*mRuntimeProfile, side);
        }
    }

        void PassiveRagdollEntry::publishContactState()
    {
        if (!getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
            const float weight = (stats.getAttribute(ESM::Attribute::Strength).getModified()
                                     + stats.getAttribute(ESM::Attribute::Endurance).getModified())
                / 100.0f;
            mContactBodyWeight.store(std::clamp(weight, 0.5f, 2.0f), std::memory_order_relaxed);
        }
        mContactSwinging.store(
            mSwing.mSwinging || (mHscActive && hscStrikeOpen()), std::memory_order_relaxed);
        mContactGuard.store(mGuardActive, std::memory_order_relaxed);
        mContactWeaponSheathed.store(mWeapon && mWeapon->mAttached && !getPtr().isEmpty()
                && getPtr().getClass().isActor()
                && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() != MWMechanics::DrawState::Weapon,
            std::memory_order_relaxed);
        updateSheathedWeaponMass(mContactWeaponSheathed.load(std::memory_order_relaxed));
        updateSheathedArmSprings(mContactWeaponSheathed.load(std::memory_order_relaxed));
        updateRangedShoulderLimits();
        mContactWeaponBody.store(mWeapon && mWeapon->mAttached && mRagdoll
                ? mRagdoll->getBodyId(mWeapon->mWeaponBody).GetIndexAndSequenceNumber()
                : JPH::BodyID::cInvalidBodyID,
            std::memory_order_relaxed);
        mContactWeaponWideSpearGrip.store(
            mWeapon && mWeapon->mAttached && mWeapon->mWideSpearGrip, std::memory_order_relaxed);
    }

    void PassiveRagdollEntry::onContactSettings(const JPH::Body& selfBody, const JPH::Body& withBody,
        const JPH::ContactManifold& manifold, JPH::ContactSettings& ioSettings)
    {
        static const auto embedDepth_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_EMBED_RELEASE_DEPTH");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        static const auto& embedDepth = embedDepth_tuned.get();
        if (selfBody.GetID().GetIndexAndSequenceNumber() != mContactWeaponBody.load(std::memory_order_relaxed)
            || !withBody.IsDynamic())
            return;
        // K2_LODGE: a weapon in a body goes through it (the pin holds it).
        if (const JPH::uint64 lodged = mContactLodgeVictim.load(std::memory_order_relaxed);
            lodged != 0 && withBody.GetUserData() == lodged)
        {
            ioSettings.mIsSensor = true;
            return;
        }
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_EMBED_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace)
        {
            static std::atomic<int> rows{ 0 };
            if (rows.fetch_add(1) < 3000)
                Log(Debug::Info) << "RAGDOLL_EMBED depth=" << manifold.mPenetrationDepth
                                 << " swinging=" << mContactSwinging.load(std::memory_order_relaxed)
                                 << " other=" << (withBody.GetUserData() != selfBody.GetUserData());
        }
        if (embedDepth <= 0.0f || manifold.mPenetrationDepth <= embedDepth
            || mContactSwinging.load(std::memory_order_relaxed))
            return;
        PtrHolder* other = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData());
        if (other != nullptr && other != this && dynamic_cast<const PassiveRagdollEntry*>(other) != nullptr)
            ioSettings.mIsSensor = true;
    }

    void PassiveRagdollEntry::onContactSettingsSided(const JPH::Body& selfBody, const JPH::Body& withBody,
        const JPH::ContactManifold& manifold, JPH::ContactSettings& ioSettings, bool selfIsFirst)
    {
        onContactSettings(selfBody, withBody, manifold, ioSettings);
        // A long wide-grip haft (spear, staff) grazing a floor while swinging
        // or running must glance smoothly instead of snagging like a pole-vault
        // spike and throwing the wielder over onto their face. Floors only
        // (upward surface normal > 0.65), not ceilings or other weapons.
        const float floorNormalZ = selfIsFirst ? -manifold.mWorldSpaceNormal.GetZ() : manifold.mWorldSpaceNormal.GetZ();
        if (!ioSettings.mIsSensor && !withBody.IsDynamic()
            && mContactWeaponWideSpearGrip.load(std::memory_order_relaxed)
            && selfBody.GetID().GetIndexAndSequenceNumber() == mContactWeaponBody.load(std::memory_order_relaxed)
            && floorNormalZ > 0.65f)
        {
            ioSettings.mCombinedFriction = 0.0f;
            ioSettings.mCombinedRestitution = 0.0f;
            (selfIsFirst ? ioSettings.mInvMassScale1 : ioSettings.mInvMassScale2) = 8.0f;
            (selfIsFirst ? ioSettings.mInvInertiaScale1 : ioSettings.mInvInertiaScale2) = 8.0f;
            return;
        }
        // CLASH-SLIDE: two blades meeting with no guard held on either
        // side slide off each other - no friction, no bounce, and the
        // slower blade gives way (its inverse mass x `yield`), so the
        // faster keeps its line (clashSlideSettings).
        if (!ioSettings.mIsSensor && withBody.IsDynamic() && clashSlideSettings().mOn
            && selfBody.GetID().GetIndexAndSequenceNumber() == mContactWeaponBody.load(std::memory_order_relaxed)
            && !mContactGuard.load(std::memory_order_relaxed))
        {
            PtrHolder* other = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData());
            const auto* otherEntry
                = other != nullptr && other != this ? dynamic_cast<const PassiveRagdollEntry*>(other) : nullptr;
            if (otherEntry != nullptr && !otherEntry->mContactGuard.load(std::memory_order_relaxed)
                && withBody.GetID().GetIndexAndSequenceNumber()
                    == otherEntry->mContactWeaponBody.load(std::memory_order_relaxed))
            {
                ioSettings.mCombinedFriction = 0.0f;
                ioSettings.mCombinedRestitution = 0.0f;
                if (!manifold.mRelativeContactPointsOn1.empty() && !manifold.mRelativeContactPointsOn2.empty())
                {
                    const JPH::RVec3 point = selfIsFirst ? manifold.GetWorldSpaceContactPointOn1(0)
                                                         : manifold.GetWorldSpaceContactPointOn2(0);
                    if (selfBody.GetPointVelocity(point).LengthSq() < withBody.GetPointVelocity(point).LengthSq())
                    {
                        const float yield = clashSlideSettings().mYield;
                        (selfIsFirst ? ioSettings.mInvMassScale1 : ioSettings.mInvMassScale2) = yield;
                        (selfIsFirst ? ioSettings.mInvInertiaScale1 : ioSettings.mInvInertiaScale2) = yield;
                    }
                }
                return;
            }
        }
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            // On: BODYPUSH-01 x2 - strong into weak shoves it 284-298 u in
            // 3 s (83-85 with equal masses), weak into strong 3-5 u (79-83).
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BODY_PUSH_STATS");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || ioSettings.mIsSensor || !withBody.IsDynamic()
            || selfBody.GetID().GetIndexAndSequenceNumber() == mContactWeaponBody.load(std::memory_order_relaxed))
            return;
        PtrHolder* other = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData());
        const auto* otherEntry = other != nullptr && other != this ? dynamic_cast<const PassiveRagdollEntry*>(other) : nullptr;
        if (otherEntry == nullptr
            || withBody.GetID().GetIndexAndSequenceNumber() == otherEntry->mContactWeaponBody.load(std::memory_order_relaxed))
            return;
        // Relative to the other body: equal fighters keep their own masses
        // (scale 1); the stronger side is heavier only against a weaker one.
        const float selfWeight = std::max(0.25f, mContactBodyWeight.load(std::memory_order_relaxed));
        const float otherWeight = std::max(0.25f, otherEntry->mContactBodyWeight.load(std::memory_order_relaxed));
        const float inverse = 2.0f * otherWeight / (selfWeight + otherWeight);
        if (selfIsFirst)
        {
            ioSettings.mInvMassScale1 = inverse;
            ioSettings.mInvInertiaScale1 = inverse;
        }
        else
        {
            ioSettings.mInvMassScale2 = inverse;
            ioSettings.mInvInertiaScale2 = inverse;
        }
    }


    auto PassiveRagdollEntry::onContactValidatePair(const JPH::Body& selfBody, const JPH::Body& withBody) -> bool
    {
        if (mContactWeaponSheathed.load(std::memory_order_relaxed)
            && selfBody.GetID().GetIndexAndSequenceNumber() == mContactWeaponBody.load(std::memory_order_relaxed))
            return false;
        // Living ragdoll bodies walk smoothly over passive corpses on
        // CORPSE_RAGDOLL without tripping; only weapons and hands collide
        // with corpses so you can still physically slash or punch them.
        if (selfBody.GetObjectLayer() == Layers::RAGDOLL
            && withBody.GetObjectLayer() == Layers::CORPSE_RAGDOLL)
        {
            const std::uint32_t selfId = selfBody.GetID().GetIndexAndSequenceNumber();
            const bool isWeapon = selfId == mContactWeaponBody.load(std::memory_order_relaxed);
            bool isHand = false;
            if (!isWeapon && mRagdoll)
            {
                if (mLeftArm && mLeftArm->mHand < mRagdoll->getBodyCount()
                    && mRagdoll->getBodyId(mLeftArm->mHand) == selfBody.GetID())
                    isHand = true;
                else if (mRightArm && mRightArm->mHand < mRagdoll->getBodyCount()
                    && mRagdoll->getBodyId(mRightArm->mHand) == selfBody.GetID())
                    isHand = true;
            }
            return isWeapon || isHand;
        }
        if (armSelfNoCollideTest() != 0 && mRagdoll && armBodyIndex(selfBody.GetID()))
        {
            // A test (round 4 shield arm): 1 = an arm body ignores the
            // actor's other bodies; 2 = and its own capsule.
            if (withBody.GetUserData() == selfBody.GetUserData())
                return false;
            if (armSelfNoCollideTest() >= 2)
                if (PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData()))
                    if (holder->getPtr() == getPtr())
                        return false;
        }
        if (mSoftRootCoreBodies.empty() || !isSoftRootCoreBody(selfBody.GetID()))
            return true;
        PtrHolder* other = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData());
        if (other == nullptr || other == this)
            return true;
        const auto* otherEntry = dynamic_cast<const PassiveRagdollEntry*>(other);
        return otherEntry == nullptr || !otherEntry->isSoftRootCoreBody(withBody.GetID());
    }


    PassiveRagdollEntry::PassiveRagdollEntry(
        const MWWorld::Ptr& ptr, std::uint64_t serial, MWRender::JoltDebugDrawer* debugDrawer)
        : PtrHolder(ptr, ptr.getRefData().getPosition().asVec3())
        , mDebugDrawer(debugDrawer)
        , mSerial(serial)
    {
    }


    void PassiveRagdollEntry::onContactAdded(const JPH::Body&, const JPH::ContactManifold& manifold, JPH::ContactSettings&)
    {
        if (mDebugDrawer == nullptr)
            return;
        JPH::RVec3 position = manifold.mBaseOffset;
        if (!manifold.mRelativeContactPointsOn1.empty() && !manifold.mRelativeContactPointsOn2.empty())
        {
            const JPH::RVec3 point1 = manifold.GetWorldSpaceContactPointOn1(0);
            const JPH::RVec3 point2 = manifold.GetWorldSpaceContactPointOn2(0);
            position = point1 + (point2 - point1) * 0.5f;
        }
        mDebugDrawer->addCollision(
            Misc::Convert::toOsg(position), Misc::Convert::toOsg(manifold.mWorldSpaceNormal));
    }


    void PassiveRagdollEntry::onContactObserved(const JPH::Body& selfBody, const JPH::Body& withBody,
        const JPH::ContactManifold& manifold, bool firstBody, float friction)
    {
        static const auto replayPoseTrace_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_REPLAY_POSE_TRACE") != nullptr; });
        if (mRagdoll && (firstBody || selfBody.GetUserData() != withBody.GetUserData()) && mFixedSteps < 16
            && replayPoseTrace_tuned.get())
        {
            int first = -1, second = -1;
            for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
            {
                if (mRagdoll->getBodyId(i) == selfBody.GetID()) first = static_cast<int>(i);
                if (mRagdoll->getBodyId(i) == withBody.GetID()) second = static_cast<int>(i);
            }
            if (!firstBody) std::swap(first, second);
            const auto& one = firstBody ? selfBody : withBody;
            const auto& two = firstBody ? withBody : selfBody;
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_STARTUP_CONTACT step=" << mFixedSteps << " first=" << first << " second=" << second
                << " first_id=" << one.GetID().GetIndexAndSequenceNumber()
                << " second_id=" << two.GetID().GetIndexAndSequenceNumber()
                << " sub1=" << manifold.mSubShapeID1.GetValue() << " sub2=" << manifold.mSubShapeID2.GetValue()
                << " points=" << manifold.mRelativeContactPointsOn1.size() << " depth=" << manifold.mPenetrationDepth
                << " normal=" << manifold.mWorldSpaceNormal.GetX() << ',' << manifold.mWorldSpaceNormal.GetY() << ',' << manifold.mWorldSpaceNormal.GetZ();
        }
        static const auto replayShapeDir_tuned = RagdollCore::tuned<std::string>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REPLAY_SHAPE_DIR");
            return text ? std::string(text) : std::string();
        });
        if (mRagdoll && mFixedSteps < 16 && withBody.IsStatic())
            if (const std::string& directory = replayShapeDir_tuned.get(); !directory.empty())
            {
                std::scoped_lock lock(mContactMutex);
                const auto id = withBody.GetID().GetIndexAndSequenceNumber();
                if (mReplayShapeIds.size() < 8 && std::find(mReplayShapeIds.begin(), mReplayShapeIds.end(), id) == mReplayShapeIds.end())
                {
                    mReplayShapeIds.push_back(id);
                    const auto path = std::filesystem::path(directory) / ("ground-" + std::to_string(id) + ".jolt");
                    std::ofstream file(path, std::ios::binary);
                    JPH::StreamOutWrapper stream(file);
                    JPH::Shape::ShapeToIDMap shapes;
                    JPH::Shape::MaterialToIDMap materials;
                    withBody.GetShape()->SaveWithChildren(stream, shapes, materials);
                    const auto p = withBody.GetPosition(); const auto q = withBody.GetRotation();
                    Log(Debug::Info) << std::dec << std::setprecision(17)
                        << "RAGDOLL_REPLAY_GROUND body_id=" << id << " saved=" << !stream.IsFailed()
                        << " position=" << p.GetX() << ',' << p.GetY() << ',' << p.GetZ()
                        << " rotation=" << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW()
                        << " friction=" << withBody.GetFriction() << " restitution=" << withBody.GetRestitution();
                }
            }
        if (mRagdoll == nullptr)
            return;
        if (armAbsTraceOn())
            noteArmAbsContact(selfBody, withBody, manifold, firstBody);
        if (selfBody.GetUserData() == withBody.GetUserData())
        {
            // Self contact. Count leg-against-leg contacts: a swing leg
            // that brushes the stance leg is held back by it, which is
            // invisible in every other channel.
            const auto indexOf = [&](const JPH::BodyID& id) -> std::optional<std::size_t> {
                for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
                    if (mRagdoll->getBodyId(i) == id)
                        return i;
                return std::nullopt;
            };
            const auto inLeg = [](const std::optional<RagdollLegChain>& leg, std::size_t body) {
                return leg && (body == leg->mHip || body == leg->mKnee || body == leg->mFoot);
            };
            const auto self = indexOf(selfBody.GetID());
            const auto other = indexOf(withBody.GetID());
            // A retained dropped weapon still shares userData, but is no
            // longer in the measured actor assembly. Its contacts can
            // support a foot. Observe only this external-assembly pair in
            // the BAL meter; preserve the production self-contact path.
            if (balanceMeasurementEnabled() && self && other && mWeapon && !mWeapon->mAttached
                && *other == mWeapon->mWeaponBody)
            {
                std::scoped_lock lock(mContactMutex);
                observeBalanceContact(*self, selfBody, withBody, manifold, firstBody, friction);
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            // Observe the two-hand grip without suppressing any collision.
            // The normal contact channel intentionally excludes self contacts.
            if (self && other && mWeapon
                && (*self == mWeapon->mWeaponBody || *other == mWeapon->mWeaponBody)
                && (RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_TRACE")
                    || RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_GEOMETRY_TRACE")))
            {
                std::scoped_lock lock(mContactMutex);
                const std::uint64_t traceRow = mWeaponSelfTraceRows++;
                if (traceRow < 2048)
                {
                    Log(Debug::Info) << "RAGDOLL_WEAPON_SELF_CONTACT actor=" << mSerial
                        << " step=" << mCurrentContactPhysicsStep << " first=" << *self
                        << " second=" << *other << " depth=" << manifold.mPenetrationDepth
                        << " support=" << mWeaponSupportActive;
                    // Emit once per canonical manifold orientation. These are
                    // collision-time transforms, not the later solved telemetry.
                    if (firstBody && RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_GEOMETRY_TRACE"))
                    {
                        std::ostringstream row;
                        row << std::dec << std::setprecision(17)
                            << "RAGDOLL_WEAPON_CONTACT_GEOMETRY schema=1 actor_serial=" << mSerial
                            << " geometry_id=" << mWeapon->mGeometryTraceId
                            << " step=" << mCurrentContactPhysicsStep << " trace_row=" << traceRow
                            << " timing=narrowphase_before_solve first=" << *self << " second=" << *other
                            << " first_id=" << selfBody.GetID().GetIndexAndSequenceNumber()
                            << " second_id=" << withBody.GetID().GetIndexAndSequenceNumber()
                            << " sub1=" << manifold.mSubShapeID1.GetValue()
                            << " sub2=" << manifold.mSubShapeID2.GetValue()
                            << " depth=" << manifold.mPenetrationDepth
                            << " normal_1_to_2=" << manifold.mWorldSpaceNormal.GetX() << ','
                            << manifold.mWorldSpaceNormal.GetY() << ',' << manifold.mWorldSpaceNormal.GetZ()
                            << " points=" << manifold.mRelativeContactPointsOn1.size();
                        unsigned bodyNumber = 1;
                        for (const JPH::Body* body : { &selfBody, &withBody })
                        {
                            const auto p = body->GetPosition();
                            const auto com = body->GetCenterOfMassPosition();
                            const auto q = body->GetRotation();
                            const auto bounds = body->GetShape()->GetLocalBounds();
                            row << " body" << bodyNumber << "_origin=" << p.GetX() << ',' << p.GetY() << ',' << p.GetZ()
                                << " body" << bodyNumber << "_com=" << com.GetX() << ',' << com.GetY() << ',' << com.GetZ()
                                << " body" << bodyNumber << "_quat_xyzw=" << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW()
                                << " body" << bodyNumber << "_shape_subtype=" << static_cast<unsigned>(body->GetShape()->GetSubType())
                                << " body" << bodyNumber << "_shape_com=" << body->GetShape()->GetCenterOfMass().GetX() << ','
                                << body->GetShape()->GetCenterOfMass().GetY() << ',' << body->GetShape()->GetCenterOfMass().GetZ()
                                << " body" << bodyNumber << "_local_min=" << bounds.mMin.GetX() << ',' << bounds.mMin.GetY() << ',' << bounds.mMin.GetZ()
                                << " body" << bodyNumber << "_local_max=" << bounds.mMax.GetX() << ',' << bounds.mMax.GetY() << ',' << bounds.mMax.GetZ();
                            ++bodyNumber;
                        }
                        Log(Debug::Info) << row.str();
                        for (JPH::uint point = 0; point < manifold.mRelativeContactPointsOn1.size(); ++point)
                        {
                            const auto one = manifold.GetWorldSpaceContactPointOn1(point);
                            const auto two = manifold.GetWorldSpaceContactPointOn2(point);
                            Log(Debug::Info) << std::dec << std::setprecision(17)
                                << "RAGDOLL_WEAPON_CONTACT_POINT schema=1 actor_serial=" << mSerial
                                << " geometry_id=" << mWeapon->mGeometryTraceId
                                << " step=" << mCurrentContactPhysicsStep << " trace_row=" << traceRow
                                << " point=" << point
                                << " world1=" << one.GetX() << ',' << one.GetY() << ',' << one.GetZ()
                                << " world2=" << two.GetX() << ',' << two.GetY() << ',' << two.GetZ();
                        }
                    }
                }
                else if (traceRow == 2048 && RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_GEOMETRY_TRACE"))
                    Log(Debug::Info) << std::dec << "RAGDOLL_WEAPON_CONTACT_GEOMETRY_TRUNCATED schema=1 actor_serial="
                        << mSerial << " geometry_id=" << mWeapon->mGeometryTraceId
                        << " step=" << mCurrentContactPhysicsStep << " callback_row_cap=2048";
            }
#endif
            if (self && other
                && ((inLeg(mLeftLeg, *self) && inLeg(mRightLeg, *other))
                    || (inLeg(mRightLeg, *self) && inLeg(mLeftLeg, *other))))
            {
                std::scoped_lock lock(mContactMutex);
                ++mLegSelfContacts;
                mLegSelfContactDepth = std::max(mLegSelfContactDepth, manifold.mPenetrationDepth);
            }
            return;
        }
        std::optional<std::size_t> bodyIndex;
        for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
        {
            if (mRagdoll->getBodyId(i) == selfBody.GetID())
            {
                bodyIndex = i;
                break;
            }
        }
        if (!bodyIndex)
            return;
#ifdef OPENMW_RAGDOLL_DEV_API
        // Hand-strike contact diagnosis: why a fist contact does or does
        // not become a published strike event.
        static const auto handContactTrace_tuned
            = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_HAND_CONTACT_TRACE") != nullptr; });
        if (mRightArm && *bodyIndex == mRightArm->mHand && handContactTrace_tuned.get())
        {
            static std::atomic<unsigned> handRows{ 0 };
            if (handRows.fetch_add(1, std::memory_order_relaxed) < 300)
            {
                Log(Debug::Info) << "RAGDOLL_HAND_CONTACT ai_strike=" << mAiStrikeActive
                    << " player_strike=" << mPlayerStrikeActive
                    << " weapon=" << (mWeapon ? 1 : 0)
                    << " with_layer=" << static_cast<int>(withBody.GetObjectLayer())
                    << " with_static=" << withBody.IsStatic()
                    << " swing=" << mSwing.mSwinging
                    << " self_layer=" << static_cast<int>(selfBody.GetObjectLayer());
            }
        }
#endif
        std::scoped_lock lock(mContactMutex);
        if (withBody.GetObjectLayer() == Layers::RAGDOLL || withBody.GetObjectLayer() == Layers::DEBRIS)
            ++mOtherRagdollContacts;
        // Head-bonk check: when a fast-moving powered actor's head slams into static
        // world geometry (e.g. jumping into a stone archway/ceiling/rock), queue a
        // light physical bonk for main-thread chip damage, thud sound, and hit flash.
        if (mPowered && !mDying && mHeadBodyIndex && *bodyIndex == *mHeadBodyIndex && withBody.IsStatic()
            && !rollOwnsBody())
        {
            JPH::RVec3 headPt = manifold.mBaseOffset;
            if (!manifold.mRelativeContactPointsOn1.empty() && !manifold.mRelativeContactPointsOn2.empty())
            {
                const JPH::RVec3 p1 = manifold.GetWorldSpaceContactPointOn1(0);
                const JPH::RVec3 p2 = manifold.GetWorldSpaceContactPointOn2(0);
                headPt = p1 + (p2 - p1) * 0.5f;
            }
            const JPH::Vec3 headNorm
                = firstBody ? manifold.mWorldSpaceNormal : -manifold.mWorldSpaceNormal;
            const JPH::Vec3 headRelVel = selfBody.GetPointVelocity(headPt) - withBody.GetPointVelocity(headPt);
            const float headApproach = std::max(0.0f, -headRelVel.Dot(headNorm));
            if (headApproach >= 240.0f)
            {
                std::scoped_lock hlock(mHeadBonkMutex);
                if (!mPendingHeadBonk || headApproach > mPendingHeadBonk->mApproach)
                    mPendingHeadBonk = PendingHeadBonk{ headPt, headNorm, headApproach, mFixedSteps };
            }
        }
        const bool weaponStrike
            = mWeapon && mWeapon->mCallbackArmed && *bodyIndex == mWeapon->mWeaponBody;
        const bool fistStrike = (!mWeapon || !mWeapon->mAttached) && mPowered
            && ((mLeftArm && *bodyIndex == mLeftArm->mHand) || (mRightArm && *bodyIndex == mRightArm->mHand));
        if (weaponStrike || fistStrike)
        {
            if (weaponStrike)
            {
                ++mWeapon->mContacts;
                if (withBody.IsStatic())
                    ++mWeapon->mGroundContacts;
                if (withBody.GetObjectLayer() == Layers::RAGDOLL
                    || withBody.GetObjectLayer() == Layers::DEBRIS)
                    ++mWeapon->mOtherRagdollContacts;
            }
            JPH::RVec3 point = manifold.mBaseOffset;
            if (!manifold.mRelativeContactPointsOn1.empty() && !manifold.mRelativeContactPointsOn2.empty())
            {
                const JPH::RVec3 first = manifold.GetWorldSpaceContactPointOn1(0);
                const JPH::RVec3 second = manifold.GetWorldSpaceContactPointOn2(0);
                point = first + (second - first) * 0.5f;
            }
            const JPH::Vec3 normal
                = firstBody ? manifold.mWorldSpaceNormal : -manifold.mWorldSpaceNormal;
            const JPH::Vec3 relativeVelocity
                = selfBody.GetPointVelocity(point) - withBody.GetPointVelocity(point);
            const PtrHolder* targetHolder
                = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData());
            const auto* targetActor = dynamic_cast<const PassiveRagdollEntry*>(targetHolder);
            const std::optional<std::uint64_t> targetIdentity
                = targetActor && targetActor != this ? std::optional(targetActor->mSerial) : std::nullopt;
            std::uint32_t targetBodyIndex = RagdollCore::WeaponContactEvent::sInvalidBodyIndex;
            RagdollCore::AnatomicalRegion targetRegion = RagdollCore::AnatomicalRegion::Unknown;
            if (targetActor && targetActor != this && targetActor->mRagdoll)
            {
                for (std::size_t i = 0; i < targetActor->mRagdoll->getBodyCount(); ++i)
                {
                    if (targetActor->mRagdoll->getBodyId(i).GetIndexAndSequenceNumber()
                        == withBody.GetID().GetIndexAndSequenceNumber())
                    {
                        targetBodyIndex = static_cast<std::uint32_t>(i);
                        break;
                    }
                }
                if (targetBodyIndex < targetActor->mBodyRegions.size())
                    targetRegion = targetActor->mBodyRegions[targetBodyIndex];
            }
            bool skipFistHeldSurface = false;
            if (fistStrike && targetActor && targetActor != this
                && targetBodyIndex != RagdollCore::WeaponContactEvent::sInvalidBodyIndex)
            {
                RagdollCore::FistSweepTargetPart part;
                part.mIsWeapon = targetActor->mWeapon && targetBodyIndex == targetActor->mWeapon->mWeaponBody;
                part.mWeaponActive = targetActor->weaponActive();
                part.mIsShield = targetActor->mShield && targetBodyIndex == targetActor->mShield->mShieldBody;
                part.mShieldActive = targetActor->shieldActive();
                part.mGuardActive = targetActor->mGuardActive;
                part.mGuardPassed = targetActor->mCoverPassedBy == mSerial
                    && mCurrentContactPhysicsStep <= targetActor->mCoverPassedUntil;
                const RagdollCore::FistSweepBucket bucket = RagdollCore::classifyFistSweepTarget(part);
                // Unguarded weapons are never fist targets; lowered shields are
                // tested only after body capsules miss in sweepFistsAgainstRagdolls.
                skipFistHeldSurface = bucket == RagdollCore::FistSweepBucket::Skip
                    || bucket == RagdollCore::FistSweepBucket::PassiveShield;
            }
            if ((fistStrike && !targetIdentity) || skipFistHeldSurface)
            {
                // Bare hands against world geometry/self, unguarded weapons, or
                // lowered shields do not short-circuit the fist body sweep.
            }
            else
            {
            if (targetIdentity)
                mWeaponContactVictimsStep.push_back(*targetIdentity);
            // World / static geometry & clutter weapon impact (walls, pillars, trees, wood, stone, items):
            // queue the strongest swinging static hit this step for material-aware sound/sparks/recoil/knock.
            if (weaponStrike && withBody.IsStatic() && !targetActor && mContactSwinging.load(std::memory_order_relaxed))
            {
                const float staticApproach = std::max(0.0f, -relativeVelocity.Dot(normal));
                if (staticApproach > 90.0f)
                {
                    ClassifiedWorldImpact classified;
                    if (targetHolder)
                        classified = classifyWorldImpactMaterial(targetHolder->getPtr());
                    std::scoped_lock wlock(mWorldImpactMutex);
                    if (!mPendingWorldImpact || staticApproach > mPendingWorldImpact->mApproach)
                        mPendingWorldImpact = PendingWorldImpact{ point, normal, staticApproach,
                            classified.mMaterial, classified.mHitRef, mFixedSteps };
                }
            }
            RagdollCore::WoundContactSnapshot wound;
            if (fistStrike || (mWeapon && mWeapon->mWoundProfile.mClass != RagdollCore::WoundClass::None))
            {
                JPH::RVec3 weaponPoint = point;
                JPH::RVec3 targetPoint = point;
                if (!manifold.mRelativeContactPointsOn1.empty() && !manifold.mRelativeContactPointsOn2.empty())
                {
                    weaponPoint = firstBody ? manifold.GetWorldSpaceContactPointOn1(0)
                                            : manifold.GetWorldSpaceContactPointOn2(0);
                    targetPoint = firstBody ? manifold.GetWorldSpaceContactPointOn2(0)
                                            : manifold.GetWorldSpaceContactPointOn1(0);
                }
                // Read cached stance only (precomputed on main thread before
                // mPhysicsSystem.Update) so Jolt worker threads never query
                // OpenMW gameplay APIs or race on mutable cache flags.
                const bool beastClaws
                    = fistStrike && RagdollCore::unarmedStanceProfile(mUnarmedStance).mClawSlashes;
                wound.mKind = beastClaws ? RagdollCore::WoundKind::Slash : RagdollCore::WoundKind::Bruise;
                JPH::Vec3 tangent = relativeVelocity - normal * relativeVelocity.Dot(normal);
                if (weaponStrike)
                {
                    // Measured in the weapon's own axes (blade toward the
                    // tip, edge across it), for every weapon class.
                    // A measured head shape (claymore, axe, hammer) gives the
                    // striking axes and where the head starts.
                    const JPH::Quat inverse = selfBody.GetRotation().Conjugated();
                    const float gripToTip = mWeapon->tipDistanceFromHand();
                    const auto shape = RagdollCore::weaponShapeProfile(mWeapon->mRecordId);
                    const JPH::Vec3 bladeAxis = shape ? shape->mStrikeAxis : mWeapon->mBladeAxis;
                    const JPH::Vec3 edgeAxis = shape ? shape->mEdgeAxis : mWeapon->mEdgeAxis;
                    const JPH::Vec3 flatAxis = shape ? bladeAxis.Cross(edgeAxis).Normalized() : mWeapon->mFlatAxis;
                    RagdollCore::WoundProfile woundProfile = mWeapon->mWoundProfile;
                    if (shape && woundProfile.mClass == RagdollCore::WoundClass::Axe)
                        woundProfile.mStrikeStart = shape->mStrikeStart;
                    woundProfile.mEdgeLead = k2EdgeBite()[0];
                    if (woundProfile.mClass == RagdollCore::WoundClass::Spear && k2PointLead()[0] > 0.0f
                        && (mSwing.mSwinging || hasPhysicalFollowThrough()))
                    {
                        woundProfile.mPointLead = k2PointLead()[0];
                        if (k2PointLead()[1] > 0.0f)
                            woundProfile.mTipStart = k2PointLead()[1];
                    }
                    const JPH::Vec3 local = inverse * JPH::Vec3(weaponPoint - selfBody.GetCenterOfMassPosition())
                        + mWeapon->mCenterFromHand;
                    const JPH::Vec3 n = inverse * normal;
                    const JPH::Vec3 v = inverse * relativeVelocity;
                    wound.mKind = std::isfinite(gripToTip) && gripToTip > 0.0f
                        ? RagdollCore::classifyWeaponContact({ local.Dot(bladeAxis) / gripToTip,
                              n.Dot(bladeAxis), n.Dot(edgeAxis), n.Dot(flatAxis),
                              v.Dot(bladeAxis), relativeVelocity.Length(), relativeVelocity.Dot(normal),
                              v.Dot(edgeAxis) },
                            woundProfile)
                        : RagdollCore::WoundKind::None;
#ifdef OPENMW_RAGDOLL_DEV_API
                    if (RagdollCore::tuningText("OPENMW_RAGDOLL_WOUND_TRACE"))
                        Log(Debug::Info) << "RAGDOLL_WOUND_CLASS weapon=" << mWeapon->mRecordId
                                         << " along=" << local.Dot(bladeAxis) / gripToTip
                                         << " n_tip=" << n.Dot(bladeAxis) << " n_edge=" << n.Dot(edgeAxis)
                                         << " n_flat=" << n.Dot(flatAxis) << " v_tip=" << v.Dot(bladeAxis)
                                         << " speed=" << relativeVelocity.Length() << " approach="
                                         << relativeVelocity.Dot(normal) << " swinging=" << mSwing.mSwinging
                                         << " line=" << mPlayerAttackType << " kind="
                                         << RagdollCore::woundKindName(wound.mKind);
#endif
                    if (tangent.LengthSq() < 1e-4f)
                        tangent = selfBody.GetRotation() * JPH::Vec3::sAxisZ();
                }
                if (tangent.LengthSq() < 1e-4f)
                    tangent = normal.Cross(JPH::Vec3::sAxisX());
                if (tangent.LengthSq() < 1e-4f)
                    tangent = JPH::Vec3::sAxisZ();
                const JPH::Quat targetInverse = withBody.GetRotation().Conjugated();
                wound.mTargetLocalPoint = targetInverse * JPH::Vec3(targetPoint - withBody.GetCenterOfMassPosition());
                wound.mTargetLocalNormal = targetInverse * -normal;
                wound.mTargetLocalTangent = targetInverse * tangent.Normalized();
                wound.mRelativeVelocity = relativeVelocity;
            }
            const auto contactIdentity = ++mWeaponContactIdentity;
            mStepWeaponResponses.emplace(contactIdentity, std::pair{
                JPH::SubShapeIDPair(firstBody ? selfBody.GetID() : withBody.GetID(), manifold.mSubShapeID1,
                    firstBody ? withBody.GetID() : selfBody.GetID(), manifold.mSubShapeID2),
                static_cast<JPH::uint>(std::min(manifold.mRelativeContactPointsOn1.size(),
                    manifold.mRelativeContactPointsOn2.size())) });
            const std::string strikeRecord = weaponStrike ? mWeapon->mRecordId : std::string{};
            const bool strikeSwingActive = fistStrike
                ? (fistHandOpenForSweep(0) || fistHandOpenForSweep(1) || mHscFistStrike || mAiStrikeActive
                    || mPlayerStrikeActive)
                : (mSwing.mSwinging || hasPhysicalFollowThrough());
            const float rawNormalSpeed = std::max(relativeVelocity.Dot(normal),
                fistStrike ? std::max(0.0f, selfBody.GetPointVelocity(point).Length() * 0.85f) : 0.0f);
            const float rawDamageSpeed = std::max(relativeVelocity.Length(), rawNormalSpeed);
            mPendingWeaponContacts.publish(RagdollCore::WeaponContactEvent(contactIdentity,
                mSerial, targetIdentity, strikeRecord,
                selfBody.GetID().GetIndexAndSequenceNumber(),
                withBody.GetID().GetIndexAndSequenceNumber(), mCurrentContactPhysicsStep, mSwingIdentity,
                strikeSwingActive, point, normal,
                rawNormalSpeed,
                rawDamageSpeed,
                contactAxisEffectiveMass(selfBody, withBody, point, normal),
                targetBodyIndex, targetRegion, targetActor ? targetActor->mSerial : 0, wound));
            }
        }
        observeBalanceContact(*bodyIndex, selfBody, withBody, manifold, firstBody, friction);
        // K2_HELD_NOT_GROUND (registry): a contact of this body's weapon
        // or shield, or with another fighter's, is never ground.
        static const auto heldNotGround_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_HELD_NOT_GROUND");
            return text && std::atoi(text) != 0;
        });
        const bool selfHeld = heldItemBody(*bodyIndex);
        bool otherHeld = false;
        if (const auto* other = dynamic_cast<const PassiveRagdollEntry*>(
                Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData()));
            other && other != this && other->mRagdoll)
            for (std::size_t i = 0; i < other->mRagdoll->getBodyCount(); ++i)
                if (other->mRagdoll->getBodyId(i) == withBody.GetID())
                {
                    otherHeld = other->heldItemBody(i);
                    break;
                }
        if (!RagdollCore::countsAsGroundContact(selfHeld, otherHeld, heldNotGround_tuned.get()))
        {
            ++mHeldGroundContactsDropped;
            return;
        }
        RagdollCore::appendGroundContactObservations(mStepContacts, *bodyIndex,
            firstBody ? selfBody : withBody, firstBody ? withBody : selfBody, manifold, firstBody, friction);
    }



    // BAL-01: diagnostic data only. Contact collection and cache publication
    // never move bodies, change motor targets or consume a control budget.
        auto PassiveRagdollEntry::balanceTelemetryEnabled() -> bool
    {
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_BALANCE_TRACE") != nullptr; });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
#else
        return false;
#endif
    }


        auto PassiveRagdollEntry::balanceAuthorityEnabled() -> bool
    {
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* value = RagdollCore::tuningText("OPENMW_RAGDOLL_BALANCE_AUTHORITY");
            return value != nullptr && std::string_view(value) != "0";
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
#else
        return false;
#endif
    }

}
