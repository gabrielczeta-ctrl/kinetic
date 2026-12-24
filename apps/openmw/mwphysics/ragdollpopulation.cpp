// Ragdoll profile loading, creation/teardown, weapon attach/release, stuck/swim
// fallbacks, powered population management, and corpse death limits/drag.

#include "ragdollentryincludes.hpp"
#include "../mwworld/worldmodel.hpp"
#include <ragdollcore/secondwind.hpp>

using namespace JPH;

namespace MWPhysics
{
    bool PhysicsSystem::rebuildPoweredRagdoll(const MWWorld::Ptr& ptr)
    {
        // An actor put somewhere else at once (a rest, wait or jail term's AI
        // fast-forward sets each wandering NPC on another pathgrid node every
        // hour) left its powered body where it stood. Under updatePosition's
        // teleport distance the body stayed, and was hauled to the new place
        // by the root's spring when the game went on (user 11-24: "the npc
        // bodies bounce onto their updated position from the previous one,
        // violently"). The body is dropped here and powered again where the
        // actor now stands (the swim fallback's resume).
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || found->second->mDying)
            return false;
        Log(Debug::Info) << "RAGDOLL_PLACED actor=" << ptr.getCellRef().getRefId() << " repower=1";
        removePassiveRagdoll(ptr);
        mSwimSuspended[ptr.mRef] = -1.0;
        if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
            actor->second->enableCollisionBody(true);
        return true;
    }


    const RagdollCore::RagdollProfile* PhysicsSystem::getPassiveRagdollProfile()
    {
        if (mPassiveRagdollProfileLoadAttempted)
            return mPassiveRagdollProfile.get();

        mPassiveRagdollProfileLoadAttempted = true;
        const VFS::Manager* vfs = mResourceSystem->getVFS();
        if (vfs == nullptr)
        {
            Log(Debug::Warning) << "Passive ragdoll profile load failed: VFS is unavailable";
            return nullptr;
        }

        RagdollProfile::LoadResult loaded
            = RagdollProfile::load(*vfs, VFS::Path::NormalizedView("ragdoll/humanoid-v1.yaml"));
        if (!loaded.isValid())
        {
            for (const RagdollProfile::LoadIssue& issue : loaded.mIssues)
                Log(Debug::Warning) << "Passive ragdoll profile load failed at " << issue.mPath << ": "
                                    << issue.mMessage;
            return nullptr;
        }

        mPassiveRagdollProfile = std::make_unique<RagdollCore::RagdollProfile>(std::move(*loaded.mProfile));
        return mPassiveRagdollProfile.get();
    }

    void PhysicsSystem::samplePassiveRagdollMotion(
        const MWWorld::Ptr& ptr, SceneUtil::Skeleton& skeleton, float duration)
    {
        // How long the weapon has been drawn, with or without a body (the
        // ready-stance rebuild below).
        // A weapon swapped while drawn starts again (the play hub swaps the
        // dagger for the longsword without lowering the stance).
        if (ptr.getClass().isActor())
        {
            std::string held;
            if (ptr.getClass().hasInventoryStore(ptr))
            {
                const auto& inventory = ptr.getClass().getInventoryStore(ptr);
                const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (right != inventory.end())
                    held = right->getCellRef().getRefId().serializeText();
            }
            if (ptr.getClass().getCreatureStats(ptr).getDrawState() == MWMechanics::DrawState::Weapon)
            {
                auto& drawn = mWeaponDrawnFor[ptr.mRef];
                if (drawn.first != held)
                    drawn = { held, 0.0f };
                drawn.second += duration;
            }
            else
                mWeaponDrawnFor.erase(ptr.mRef);
        }
        const auto isMeleeRagdollWeapon = [](const MWWorld::ConstPtr& item) -> bool {
            if (item.isEmpty() || item.getType() != ESM::Weapon::sRecordId)
                return false;
            const ESM::RefId wtype = item.get<ESM::Weapon>()->mBase->mData.mType;
            return wtype != ESM::WeaponType::MarksmanBow
                && wtype != ESM::WeaponType::MarksmanCrossbow
                && wtype != ESM::WeaponType::MarksmanThrown
                && wtype != ESM::WeaponType::Arrow
                && wtype != ESM::WeaponType::Bolt;
        };
        if (const auto ragdoll = mPassiveRagdolls.find(ptr.mRef); ragdoll != mPassiveRagdolls.end())
        {
            if (const auto sw = mGameplay->mSecondWindRemaining.find(ptr.mRef);
                sw != mGameplay->mSecondWindRemaining.end())
            {
                const auto& swEntry = *ragdoll->second;
                const bool standingAlive = swEntry.mPowered && !swEntry.mDying && !swEntry.mSoftRootToppled
                    && swEntry.mControllerOutput
                    && swEntry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                    && ptr.getClass().isActor() && !ptr.getClass().getCreatureStats(ptr).isDead();
                if (!standingAlive)
                    mGameplay->mSecondWindRemaining.erase(sw);
                else if (duration > 0.0f)
                {
                    auto& stats = ptr.getClass().getCreatureStats(ptr);
                    MWMechanics::DynamicStat<float> fat = stats.getFatigue();
                    const float gain = RagdollCore::stepGetUpSecondWind(
                        sw->second, fat.getCurrent(), fat.getModified(), duration);
                    if (gain > 0.0f)
                    {
                        const float next = fat.getCurrent() + gain;
                        fat.setCurrent(next, next < 0.0f);
                        stats.setFatigue(fat);
                    }
                    if (!(sw->second > 0.0f))
                        mGameplay->mSecondWindRemaining.erase(sw);
                }
            }
            // The development rig includes the grip in its creation profile.
            // Reconcile equipment changes at a quiet standing boundary, rather
            // than silently keeping the old fist/weapon contact surface. Never
            // rebuild a falling/recovering body or an attack in progress.
            // NPCs too: with OPENMW_RAGDOLL_POWER_NPCS an NPC is powered as
            // soon as it is near, often before its weapon is equipped, and
            // then fought bare-handed with a claymore in its hand (2026-09-24
            // play test Q3: every NPC strike was a fist, `bare=1`).
            // The weapon arm is built from the ready stance (2026-10-05). The
            // body is built from the animation pose of the moment, and the
            // wrist's range is centred on it and the arm's springs are sized
            // from it: rebuilt at an equipment change mid-draw or sheathed,
            // the user's longsword wrist got a load of 19-26 against the 7.2
            // of every test (built from the ready stance), and in play the
            // guard stuck with the wrist backwards and wind-ups spun to the
            // wrong side (builds 47-48; REPLAY-08 reproduces it). The player's
            // rig under hand control built sheathed or mid-draw is rebuilt
            // once the weapon has been drawn READY seconds. An equipment
            // change still rebuilds at once (deferring it left FIX-08's
            // first-person hits and a warhammer test without the weapon's rig
            // for 0.8 s: sentinel combat 7 vs 4, walk 9 vs 4 over 4 / 3 runs).
            // OPENMW_RAGDOLL_READY_REBUILD = READY (0.8 s; 0 = off).
            static const auto readyAfter_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_READY_REBUILD");
                return text ? static_cast<float>(std::atof(text)) : 0.8f;
            });
            static const auto& readyAfter = readyAfter_tuned.get();
            // CONTROLLER_SILENT (root.inl): a powered, living body whose
            // controller has said nothing for half a second is built again
            // where the actor stands, whatever kept the controller quiet.
            if (ragdoll->second->mControllerSilentRebuild)
            {
                ragdoll->second->mControllerSilentRebuild = false;
                int& rebuilds = mControllerSilentRebuilds[ptr.mRef];
                const int most = static_cast<int>(PassiveRagdollEntry::controllerSilentSettings()[2]);
                const bool again = rebuilds < most && !ptr.getClass().getCreatureStats(ptr).isDead();
                Log(Debug::Info) << "RAGDOLL_CONTROLLER_SILENT rebuild actor=" << ptr.getCellRef().getRefId()
                                 << " n=" << rebuilds + 1 << " of=" << most << " rebuilt=" << again;
                if (again)
                {
                    ++rebuilds;
                    if (rebuildPoweredRagdoll(ptr))
                        return;
                }
            }
            if (ragdoll->second->mPowered && ptr.getClass().hasInventoryStore(ptr))
            {
                auto& entry = *ragdoll->second;
                const float drawnFor = weaponDrawnFor(ptr);
                const bool readyNow = readyAfter > 0.0f && drawnFor >= readyAfter;
                const bool handControl = PassiveRagdollEntry::halfSwordMode() > 0
                    && (ptr == MWMechanics::getPlayer()
                        || (PassiveRagdollEntry::halfSwordNpcs() && PassiveRagdollEntry::kineticHumanoid(ptr)));
                const auto& inventory = ptr.getClass().getInventoryStore(ptr);
                const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                const std::string equippedId = equipped != inventory.end()
                        && isMeleeRagdollWeapon(*equipped)
                    ? equipped->getCellRef().getRefId().serializeText() : std::string{};
                const std::string shieldId = equippedShieldId(ptr);
                // If the weapon was detached due to a transient unequip/drop
                // (e.g. script or inventory swap replacing an item with the
                // same refId while busy/in-menu) and a melee weapon is now
                // equipped again, treat the detached state as a rig change so
                // the weapon reattaches instead of leaving the body bare-handed.
                const bool reequippedAfterRelease = entry.mWeapon && !entry.mWeapon->mAttached
                    && (entry.mWeapon->mReleaseReason == PassiveRagdollWeaponReleaseReason::Unequip
                        || entry.mWeapon->mReleaseReason == PassiveRagdollWeaponReleaseReason::Drop)
                    && !equippedId.empty();
                const bool changed = equippedId != entry.mEquippedWeaponAtCreation
                    || shieldId != entry.mEquippedShieldAtCreation
                    || reequippedAfterRelease;
                const bool unready
                    = RagdollCore::needsReadyRebuild(handControl, readyNow, entry.mBuiltReady, !equippedId.empty());
                // K2_REGRIP (registry): a broken grip on the weapon still equipped.
                // K2_REGRIP, settled (was a switch, "0.5").
                static constexpr float regripAfterSettled = 0.5f;
                RagdollCore::RegripInput regripIn;
                if (entry.mWeapon && !entry.mWeapon->mAttached)
                {
                    regripIn.mReleased = true;
                    regripIn.mBroke = entry.mWeapon->mReleaseReason == PassiveRagdollWeaponReleaseReason::Break;
                    regripIn.mStillEquipped = !equippedId.empty() && equippedId == entry.mWeapon->mRecordId;
                    regripIn.mSinceRelease
                        = static_cast<float>(mJoltStepSerial - entry.mWeapon->mReleasedAtStep) * mPhysicsDt;
                }
                const bool regrip = RagdollCore::regripAfterRelease(regripIn, regripAfterSettled);
                RagdollCore::RebuildInput rebuildIn;
                rebuildIn.mRigChanged = changed;
                rebuildIn.mUnready = unready;
                rebuildIn.mRegrip = regrip;
                rebuildIn.mBusy = entry.mSwing.mSwinging || entry.mAiStrikeActive || entry.mSwingInput.mHeld
                    || entry.mHitStun.active();
                const auto rebuildLc = entry.currentBodyLifecycle();
                rebuildIn.mStanding = rebuildLc.mAllowsRigRebuild
                    && entry.mControllerOutput
                    && entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing;
                rebuildIn.mRootKinematic = entry.mRagdoll->isRootKinematic();
                // K2_REBUILD_QUIET (ragdollcore lifecycle, item 7 11-24): nor
                // while the body staggers, is off balance or was just let go
                // by its calm hold - a rebuild throws all of that away.
                rebuildIn.mStaggering = rebuildLc.mIsReacting || entry.mStaggerPosture.active()
                    || entry.bearingsStumble() > 0.0f || entry.mCatchRecovering || entry.stumbleCatching();
                rebuildIn.mOffBalance
                    = entry.mSoftRootStrength < 0.98f || entry.mSoftRootToppled || entry.mFallDecidedTime < 1.5f;
                rebuildIn.mSinceCalmLetGo = entry.mSinceCalmLetGo;
                // K2_REBUILD_WAIT_FIX (lifecycle; the 11-24 day play's stuck
                // hand, 3:34.9-3:56.4): the wait runs from the first deferral
                // of a change until the rig matches (it restarted whenever a
                // hit stun held the rebuild between staggers: 3.3 s against
                // the 1.5 s cap), and a rig change built late is not counted
                // as built from the ready stance, so the ready rebuild follows
                // as after a quiet swap (none did; the hand stayed stuck).
                static const auto waitFix_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::rebuildWaitFix(); });
                const bool waitFix = waitFix_tuned.get();
                rebuildIn.mWaited = waitFix ? entry.mRebuildWait.mWaited : entry.mRebuildWaited;
                static const auto quiet_tuned
                    = RagdollCore::tuned([] { return RagdollCore::rebuildQuietSettings(); });
                const bool wanted = RagdollCore::rebuildForRig(rebuildIn);
                // R3 (Falls, research trials.md): a rig change that had waited
                // its 1.5 s cap was rebuilt 0.4 s into a stumble catch (lost) and
                // mid-kneel (the body kept the kneel's height and later played a
                // get-up with no fall). A running catch always holds the
                // rebuild; it lasts 2.5 s at most.
                const char* deferred = !wanted ? nullptr
                    : entry.stumbleCatching()  ? "catch"
                                               : RagdollCore::rebuildDeferral(rebuildIn, quiet_tuned.get());
                const bool rebuild = wanted && deferred == nullptr;
                if (deferred && !(waitFix ? entry.mRebuildWait.mDeferred : entry.mRebuildWaited > 0.0f))
                    Log(Debug::Info) << "RAGDOLL_REBUILD_DEFERRED actor=" << ptr.getCellRef().getRefId()
                                     << " why=" << deferred << " rig=" << changed << " unready=" << unready
                                     << " regrip=" << regrip << " waited=" << rebuildIn.mWaited;
                if (waitFix)
                    RagdollCore::stepRebuildWait(
                        entry.mRebuildWait, changed || unready || regrip, deferred != nullptr, duration);
                else if (deferred)
                    entry.mRebuildWaited += std::max(duration, 1e-4f);
                else if (!wanted)
                    entry.mRebuildWaited = 0.0f;
                const float rebuildWaited = waitFix ? entry.mRebuildWait.mWaited : entry.mRebuildWaited;
                const bool rebuildWasDeferred = waitFix ? entry.mRebuildWait.mDeferred : rebuildWaited > 0.0f;
                if (rebuild)
                {
                    const auto damage = entry.mRegionDamage;
                    // The rebuilt body keeps the standing pelvis height the old
                    // one learned. A fresh tracker learns it only standing still
                    // on supported feet; until then no upright control, so the
                    // body took the idle drive, the legs never stepped and the
                    // feet hung off the floor with the root carrying the whole
                    // weight - the user's "stuck in a frame" (11-03: every
                    // freeze over 1.5 s began at a rebuild, 1.5-18 s, "unstuck
                    // after stopping"). OPENMW_RAGDOLL_REBUILD_KEEPS_HEIGHT=0
                    // = the old rule.
                    static const auto keepsHeight_tuned = RagdollCore::tuned<bool>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REBUILD_KEEPS_HEIGHT");
                        return !text || std::atoi(text) != 0;
                    });
                    const auto heightTracker = entry.mPelvisHeightTracker;
                    const auto heightOutput = entry.mPelvisHeightOutput;
                    // K2_REBUILD_KEEPS_MOTION (lifecycle): the old body's
                    // motion and the root's capsule measurement, for the new.
                    const JPH::Vec3 oldBodyVelocity = entry.mControllerInput
                        ? entry.mControllerInput->mCenterOfMassVelocity
                        : JPH::Vec3::sZero();
                    const bool oldBodyMoving = entry.mControllerInput.has_value();
                    const JPH::Vec3 oldCapsuleVelocity = entry.mKinematicRootActualVelocity;
                    const JPH::RVec3 oldCapsuleAt = entry.mKinematicRootLastActorPosition;
                    const bool oldCapsuleKnown = entry.mKinematicRootHasLastPosition;
                    const auto oldCapsulePrevious = entry.mSoftRootCapsulePrevious;
                    const auto oldFollower = entry.mSoftRootFollower;
                    const JPH::Vec3 oldFollowerVelocity = entry.mSoftRootFollowerVelocity;
                    {
                        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                        erasePassiveRagdoll(ptr.mRef, PassiveRagdollWeaponReleaseReason::Unequip);
                    }
                    prepareEquippedRagdollWeapon(ptr);
                    if (addRagdoll(ptr, skeleton, true))
                    {
                        auto& replacement = *mPassiveRagdolls.at(ptr.mRef);
                        // Accept the rig as matching even when this weapon could
                        // not get a body (no weight, no mesh): otherwise it was
                        // erased and rebuilt every standing frame.
                        replacement.mEquippedWeaponAtCreation = equippedId;
                        replacement.mEquippedShieldAtCreation = shieldId;
                        replacement.mBuiltReady = RagdollCore::rebuiltReady(readyNow,
                            equippedId.empty() || readyAfter <= 0.0f || !handControl, changed, rebuildWasDeferred,
                            waitFix);
                        if (unready)
                            Log(Debug::Info) << "RAGDOLL_READY_REBUILD actor=" << ptr.getCellRef().getRefId()
                                             << " weapon=" << equippedId << " drawn_for=" << drawnFor;
                        if (regrip)
                            Log(Debug::Info) << "RAGDOLL_WEAPON_REGRIP actor=" << ptr.getCellRef().getRefId()
                                             << " weapon=" << equippedId << " after=" << regripIn.mSinceRelease
                                             << " attached="
                                             << (replacement.mWeapon && replacement.mWeapon->mAttached ? 1 : 0);
                        for (std::size_t region = 0; region < damage.size(); ++region)
                            replacement.addRegionDamage(static_cast<RagdollCore::AnatomicalRegion>(region), damage[region]);
                        const bool keepsHeight = RagdollCore::rebuildKeepsHeight(
                            keepsHeight_tuned.get(), heightOutput.mTargetHeight.has_value());
                        if (keepsHeight)
                        {
                            replacement.mPelvisHeightTracker = heightTracker;
                            replacement.mPelvisHeightOutput = heightOutput;
                        }
                        // The round-2 play's planking guards: rebuilt mid-run,
                        // the new body started near rest behind a 320-600 u/s
                        // capsule and was hauled after it.
                        static const auto keepsMotion_tuned
                            = RagdollCore::tuned<float>([] { return RagdollCore::rebuildKeepsMotionCap(); });
                        float keptSpeed = -1.0f;
                        if (keepsMotion_tuned.get() > 0.0f && oldBodyMoving)
                        {
                            RagdollCore::RagdollTelemetry fresh;
                            if (replacement.mRagdoll->captureTelemetry(fresh) && !fresh.mBodies.empty())
                            {
                                JPH::Vec3 momentum = JPH::Vec3::sZero();
                                float mass = 0.0f;
                                for (const auto& body : fresh.mBodies)
                                {
                                    momentum += body.mMotion.mLinearVelocity * body.mMass;
                                    mass += body.mMass;
                                }
                                const JPH::Vec3 now = mass > 0.0f ? momentum / mass : JPH::Vec3::sZero();
                                const JPH::Vec3 change = RagdollCore::rebuildVelocityChange(
                                    oldBodyVelocity, now, keepsMotion_tuned.get());
                                std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                                if (!change.IsNearZero() && replacement.mRagdoll->addLinearVelocity(change))
                                    keptSpeed = (now + change).Length();
                            }
                            replacement.mKinematicRootActualVelocity = oldCapsuleVelocity;
                            replacement.mKinematicRootLastActorPosition = oldCapsuleAt;
                            replacement.mKinematicRootHasLastPosition = oldCapsuleKnown;
                            replacement.mSoftRootCapsulePrevious = oldCapsulePrevious;
                            replacement.mSoftRootFollower = oldFollower;
                            replacement.mSoftRootFollowerVelocity = oldFollowerVelocity;
                        }
                        Log(Debug::Info) << "RAGDOLL_REBUILD actor=" << ptr.getCellRef().getRefId()
                                         << " kept_height=" << (keepsHeight_tuned.get() && heightOutput.mTargetHeight)
                                         << " height=" << heightOutput.mTargetHeight.value_or(-1.0f)
                                         << " waited=" << rebuildWaited << " deferred=" << rebuildWasDeferred
                                         << " rig=" << changed << " ready=" << replacement.mBuiltReady
                                         << " old_speed=" << oldBodyVelocity.Length() << " kept_speed=" << keptSpeed
                                         << " capsule_speed=" << oldCapsuleVelocity.Length();
                        replacement.mRebuildWatch = 3.0f; // RAGDOLL_REBUILD_WATCH
                    }
                    else if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                        actor->second->enableCollisionBody(true);
                    return;
                }
            }
            if (ragdoll->second->mWeapon && ragdoll->second->mWeapon->mAttached)
            {
                MWWorld::InventoryStore& inventory = ptr.getClass().getInventoryStore(ptr);
                const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                const std::string equippedId = equipped != inventory.end()
                    ? equipped->getCellRef().getRefId().serializeText()
                    : std::string{};
                if (equippedId != ragdoll->second->mWeapon->mRecordId)
                {
                    const ESM::RefId weaponId
                        = ESM::RefId::stringRefId(ragdoll->second->mWeapon->mRecordId);
                    const PassiveRagdollWeaponReleaseReason reason = inventory.search(weaponId).isEmpty()
                        ? PassiveRagdollWeaponReleaseReason::Drop
                        : PassiveRagdollWeaponReleaseReason::Unequip;
                    std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                    releaseWeapon(*ragdoll->second, reason);
                }
            }
            if (ragdoll->second->mPowered && !ragdoll->second->capturePoweredTarget(mJoltStepSerial))
            {
                // An animation fallback can replace the live skeleton while
                // the persistent physics body remains valid. Bind the new
                // skeleton before treating the missing animation target as a
                // controller failure. If traversal has not completed yet,
                // retain the last validated target and retry next frame.
                const RagdollCore::RagdollProfile* profile = getPassiveRagdollProfile();
                RagdollProfile::SkeletonSnapshotResult snapshot;
                if (profile != nullptr)
                    snapshot = RagdollProfile::snapshotSkeleton(*profile, skeleton);
                if (snapshot.isValid() && snapshot.mSkeleton->mBones.size() == ragdoll->second->mPoseBindingBodyCount)
                {
                    ragdoll->second->mSupportGripResetPending = true;
                    ragdoll->second->mPoseBinding = std::move(snapshot.mPoseBinding);
                    ragdoll->second->mPoweredTargetCaptureFailureCount = 0;
                    if (ragdoll->second->capturePoweredTarget(mJoltStepSerial))
                        return;
                }
                if (!ragdoll->second->mMotorTargetCaptured || !ragdoll->second->mCurrentPhysicsPoseCaptured)
                    ragdoll->second->failPoweredControl(__LINE__);
            }
            return;
        }
        const auto foundActor = mActors.find(ptr.mRef);
        const RagdollCore::RagdollProfile* profile = getPassiveRagdollProfile();
        if (foundActor == mActors.end() || profile == nullptr)
            return;

        auto found = mPassiveRagdollMotionHistory.find(ptr.mRef);
        if (found != mPassiveRagdollMotionHistory.end() && found->second->mSkeleton != &skeleton)
        {
            mPassiveRagdollMotionHistory.erase(found);
            found = mPassiveRagdollMotionHistory.end();
        }

        if (found == mPassiveRagdollMotionHistory.end())
        {
            auto history = std::make_unique<PassiveRagdollMotionHistory>();
            history->mSkeleton = &skeleton;
            RagdollProfile::SkeletonSnapshotResult snapshot = RagdollProfile::snapshotSkeleton(*profile, skeleton);
            if (snapshot.isValid())
            {
                std::vector<RagdollCore::Transform> bodyTransforms;
                bodyTransforms.reserve(snapshot.mSkeleton->mBones.size());
                for (const RagdollCore::SkeletonBone& bone : snapshot.mSkeleton->mBones)
                    bodyTransforms.push_back(bone.mModelTransform);
                if (auto pose = makeMotionPose(ptr, *foundActor->second, std::move(bodyTransforms)))
                {
                    history->mPreviousPose = std::move(*pose);
                    history->mPoseBinding = std::move(snapshot.mPoseBinding);
                    ++mPassiveRagdollMotionSamples;
                }
            }
            mPassiveRagdollMotionHistory.emplace(ptr.mRef, std::move(history));
            return;
        }

        PassiveRagdollMotionHistory& history = *found->second;
        if (!history.mPoseBinding)
            return;
        std::vector<RagdollCore::Transform> bodyTransforms;
        if (!history.mPoseBinding->capturePose(bodyTransforms))
        {
            mPassiveRagdollMotionHistory.erase(found);
            return;
        }
        std::optional<RagdollCore::MotionPose> current
            = makeMotionPose(ptr, *foundActor->second, std::move(bodyTransforms));
        if (!current)
        {
            history.mLatestMotion.clear();
            return;
        }
        if (auto motion
            = RagdollCore::estimateBodyMotions(history.mPreviousPose, *current, duration, profile->mMotionTransfer))
            history.mLatestMotion = std::move(*motion);
        else
            history.mLatestMotion.clear();
        history.mPreviousPose = std::move(*current);
        ++mPassiveRagdollMotionSamples;
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::takeFinishedDeaths()
    {
        std::vector<MWWorld::Ptr> done;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        for (auto& [ref, entry] : mPassiveRagdolls)
            if (entry->mPowered && entry->mDying && entry->mDyingDone)
                done.push_back(entry->getPtr());
        return done;
    }


    bool PhysicsSystem::addPassiveRagdoll(const MWWorld::Ptr& ptr, SceneUtil::Skeleton& skeleton, bool force)
    {
        // A physical death (OPENMW_RAGDOLL_DEATH_PHYSICAL): the powered body
        // dies on its feet first; takeFinishedDeaths hands it back here.
        if (!force)
            if (const auto dying = mPassiveRagdolls.find(ptr.mRef);
                dying != mPassiveRagdolls.end() && dying->second->mPowered)
            {
                std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                if (dying->second->mDying)
                    return true;
                osg::Vec3f direction;
                float killingDamage = 0.0f;
                if (const auto impact = mPendingRagdollImpacts.find(ptr.mRef); impact != mPendingRagdollImpacts.end())
                {
                    direction = impact->second.mDirection;
                    killingDamage = impact->second.mHealthDamage;
                }
                bool victimLodged = false;
                for (const auto& [_, cand] : mPassiveRagdolls)
                    if (cand->mLodge && cand->mLodge->mVictimSerial == dying->second->mSerial)
                        victimLodged = true;
                if (dying->second->beginDying(direction, killingDamage, victimLodged))
                {
                    // Drop the held weapon immediately when fatal collapse begins instead
                    // of keeping sword/shield raised for the whole powered death window.
                    releaseWeapon(*dying->second, PassiveRagdollWeaponReleaseReason::Death);
                    return true;
                }
            }
        // Death of a powered body (user 2026-09-30 bookmark: "on death characters
        // dont maintain their current ragdoll position they get restarted as
        // standing then ragdoll"): the limp ragdoll was built from the
        // skeleton's animation pose. The powered bodies' world state (by body
        // name) is carried over, so the body goes limp where it is.
        // OPENMW_RAGDOLL_DEATH_CARRY=0 = the old rebuild.
        struct BodyState
        {
            JPH::RVec3 mPosition;
            JPH::Quat mRotation;
            JPH::Vec3 mLinear, mAngular;
        };
        std::map<std::string, BodyState> carried;
        static const auto carry_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DEATH_CARRY");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& carry = carry_tuned.get();
        // K2_DEATH_JOINTS (settled): the corpse is built on the living body's joints.
        std::optional<LivingBuild> living;
        // K2_DEATH_DRAW: the pose the living body is drawn in this frame, by
        // body, and its drawn root bone in the world.
        std::map<std::string, RagdollCore::Transform> livingDrawn;
        const auto drawnRoot = [&]() -> std::optional<osg::Matrixf> {
            MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            const osg::Node* bone = animation ? animation->getNode("bip01 pelvis") : nullptr;
            if (!bone || bone->getParentalNodePaths().empty())
                return std::nullopt;
            return osg::Matrixf(osg::computeLocalToWorld(bone->getParentalNodePaths().front()));
        };
        std::optional<osg::Matrixf> livingRoot;
        std::optional<RagdollCore::FatalCollapsePlan> fatalCollapsePlan;
        if (const auto existing = mPassiveRagdolls.find(ptr.mRef); existing != mPassiveRagdolls.end())
        {
            if (!existing->second->mPowered)
                return true;
            {
                std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                const PassiveRagdollEntry& old = *existing->second;
                fatalCollapsePlan = old.mFatalCollapsePlan;
                const RagdollCore::RagdollProfile* profile
                    = old.mRuntimeProfile ? old.mRuntimeProfile.get() : mPassiveRagdollProfile.get();
                if (carry && old.mRagdoll && profile && !old.mReplayCreationSkeleton.mBones.empty())
                    living = LivingBuild{ old.mReplayCreationSkeleton, old.mFrameKey, old.mFramesFromStanding };
                if (living && old.mPoseBinding)
                {
                    std::vector<RagdollCore::Transform> pose;
                    if (old.mPoseBinding->captureEvaluatedPose(pose))
                        for (std::size_t i = 0;
                             i < pose.size() && i < old.mPoseBindingBodyCount && i < profile->mBodies.size(); ++i)
                            livingDrawn[profile->mBodies[i].mName] = pose[i];
                    livingRoot = drawnRoot();
                }
                if (carry && old.mRagdoll && profile)
                {
                    JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                    for (std::size_t i = 0; i < old.mRagdoll->getBodyCount() && i < profile->mBodies.size(); ++i)
                    {
                        const JPH::BodyID id = old.mRagdoll->getBodyId(i);
                        BodyState state;
                        bodies.GetPositionAndRotation(id, state.mPosition, state.mRotation);
                        state.mLinear = bodies.GetLinearVelocity(id);
                        state.mAngular = bodies.GetAngularVelocity(id);
                        carried[profile->mBodies[i].mName] = state;
                    }
                }
                erasePassiveRagdoll(ptr.mRef, PassiveRagdollWeaponReleaseReason::Death);
            }
            // Drop held weapon on death onto the ground AFTER releasing mSimulationMutex
            // (cell-boundary dropObjectOnGround can call PhysicsSystem::remove() -> re-lock).
            // Keep it in the corpse's inventory linked to the world copy so players
            // can always loot it from the body (which deletes the world copy) or pick
            // it off the ground (which removes the inventory copy) with zero dupes.
            if (ptr != MWMechanics::getPlayer() && ptr.getClass().hasInventoryStore(ptr))
            {
                const bool alreadyLinked = std::any_of(mGameplay->mLinkedDroppedWeapons.begin(),
                    mGameplay->mLinkedDroppedWeapons.end(), [&](const LinkedDroppedWeapon& link) {
                        return link.mCorpseRef == ptr.mRef
                            || (link.mCorpseRefNum.isSet() && ptr.getCellRef().getRefNum() == link.mCorpseRefNum);
                    });
                auto& inv = ptr.getClass().getInventoryStore(ptr);
                const auto rightSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (!alreadyLinked && rightSlot != inv.end() && rightSlot->getType() == ESM::Weapon::sRecordId)
                {
                    const ESM::RefId recordId = rightSlot->getCellRef().getRefId();
                    const std::string recId = recordId.serializeText();
                    if (recId.rfind("bound_", 0) != 0)
                    {
                        MWWorld::Ptr dropped = *rightSlot;
                        inv.unequipSlot(MWWorld::InventoryStore::Slot_CarriedRight, true);
                        const MWWorld::Ptr worldItem
                            = MWBase::Environment::get().getWorld()->dropObjectOnGround(ptr, dropped, 1, true);
                        if (!worldItem.isEmpty())
                        {
                            MWWorld::WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
                            worldModel->registerPtr(ptr);
                            worldModel->registerPtr(worldItem);
                            const int invCount = inv.count(recordId);
                            mGameplay->mLinkedDroppedWeapons.push_back(LinkedDroppedWeapon{ ptr.mRef, worldItem.mRef,
                                ptr.getCellRef().getRefNum(), worldItem.getCellRef().getRefNum(), recordId, invCount,
                                false });
                            Log(Debug::Info) << "RAGDOLL_LINKED_DROP actor=" << ptr.getCellRef().getRefId()
                                             << " item=" << recordId << " inv_count=" << invCount
                                             << " corpse_ref=" << ptr.getCellRef().getRefNum().toString()
                                             << " world_ref=" << worldItem.getCellRef().getRefNum().toString();
                        }
                        else
                        {
                            inv.remove(dropped, 1);
                        }
                    }
                }
            }
        }
        if (carried.empty())
            living.reset();
        const bool added = addRagdoll(ptr, skeleton, false, living ? &*living : nullptr);
        if (added && !carried.empty())
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            const auto created = mPassiveRagdolls.find(ptr.mRef);
            if (created != mPassiveRagdolls.end() && created->second->mRagdoll)
            {
                const PassiveRagdollEntry& fresh = *created->second;
                const RagdollCore::RagdollProfile* profile
                    = fresh.mRuntimeProfile ? fresh.mRuntimeProfile.get() : mPassiveRagdollProfile.get();
                JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                std::size_t placed = 0;
                float snap = 0.0f; // how far the rebuilt pose was from the living body
                // The dying shuffle (user bookmark 20, 2026-09-30: "they don't
                // just die, they have some sort of momentum"): the living
                // bodies' velocities carried the root's drag and the killing
                // blow's kick. The body keeps its common velocity and a share of
                // each part's own, capped. OPENMW_RAGDOLL_DEATH_CARRY_VELOCITY =
                // "share,cap" (1,0 = all, uncapped: the old carry).
                static const auto carryVelocity_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                    // 0.3, 50 since 2026-10-01: SOAK-02 (10 min of duels, 38-52
                    // deaths each) median/max slide in the first 1.5 s dead:
                    // 1,0 (old) 93/240 u, 0.3,100 72/113, 0.3,50 51/88,
                    // 0,1 (no carry_tuned.get()) 17/41.
                    // 0.15, 15 since 10-30 (user bookmark: "upon dying the npc
                    // corpse will travel/be drag the entire ragdoll around a
                    // bit before stopping"): 29 of 30 deaths in the 10-30 play
                    // carried the full 50 u/s cap (the killing blow's stagger)
                    // and slid 12-126 units, median 50.
                    std::array<float, 2> value{ 0.15f, 15.0f };
                    if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DEATH_CARRY_VELOCITY"))
                        std::sscanf(text, "%f,%f", &value[0], &value[1]);
                    return value;
                });
                static const auto& carryVelocityOld = carryVelocity_tuned.get();
                RagdollCore::DeathMotion deathMotion = deathMotionSettings(carryVelocityOld);
                static const auto deathCalmCarry_tuned
                    = RagdollCore::tuned<bool>([] { return RagdollCore::deathCalmEnabled(); });
                if (fatalCollapsePlan && !deathCalmCarry_tuned.get())
                {
                    deathMotion.mCarry.mShare
                        = std::max(deathMotion.mCarry.mShare, fatalCollapsePlan->mDeathCarryShare);
                    deathMotion.mCarry.mCap = std::max(deathMotion.mCarry.mCap, fatalCollapsePlan->mDeathCarryCap);
                }
                const bool trueCap = deathMotion.mCarry.mTrueCap;
                std::vector<JPH::Vec3> parts;
                parts.reserve(carried.size());
                for (const auto& [name, state] : carried)
                    parts.push_back(state.mLinear);
                const RagdollCore::DeathCarry k2Carry = RagdollCore::deathCarry(parts, deathMotion.mCarry);
                const JPH::Vec3 common = k2Carry.mCommon;
                const JPH::Vec3 uncapped = k2Carry.mUncapped;
                JPH::Vec3 carriedSum = JPH::Vec3::sZero();
                for (std::size_t i = 0; profile && i < fresh.mRagdoll->getBodyCount() && i < profile->mBodies.size(); ++i)
                {
                    const auto found = carried.find(profile->mBodies[i].mName);
                    if (found == carried.end())
                        continue;
                    const JPH::BodyID id = fresh.mRagdoll->getBodyId(i);
                    snap = std::max(snap, static_cast<float>((bodies.GetPosition(id) - found->second.mPosition).Length()));
                    const JPH::Vec3 linear = k2Carry.linear(found->second.mLinear);
                    bodies.SetPositionRotationAndVelocity(id, found->second.mPosition, found->second.mRotation,
                        linear, k2Carry.angular(found->second.mAngular));
                    carriedSum += linear;
                    ++placed;
                }
                Log(Debug::Info) << "RAGDOLL_DEATH_CARRY actor=" << ptr.getCellRef().getRefId() << " bodies=" << placed
                                 << " snap_avoided=" << snap << " common_speed=" << common.Length()
                                 << " uncapped_speed=" << uncapped.Length() << " carried_speed="
                                 << (placed > 0 ? (carriedSum / static_cast<float>(placed)).Length() : 0.0f)
                                 << " true_cap=" << trueCap << " living_joints=" << (living ? 1 : 0)
                                 << " drag=" << deathMotion.mDragRate;
                // K2_DEATH_JOINTS draws the corpse from the physics at once,
                // and the poses it draws from were captured at the build, in
                // the build skeleton's standing pose (`snap_avoided` away,
                // 94-128 u on 11-12): the corpse was drawn standing on the
                // swap's frame and between standing and lying until the next
                // step (user 11-12: the hand-off "pops or snaps"). They are
                // taken again from the placed bodies.
                if (living && placed > 0)
                {
                    PassiveRagdollEntry& drawn = *created->second;
                    drawn.mCurrentPhysicsPoseCaptured = drawn.mRagdoll->captureModelPose(drawn.mCurrentPhysicsPose);
                    if (drawn.mCurrentPhysicsPoseCaptured)
                    {
                        drawn.mPreviousPhysicsPose = drawn.mCurrentPhysicsPose;
                        drawn.mRenderPose = drawn.mCurrentPhysicsPose;
                    }
                    // K2_DEATH_DRAW (registry): this swap runs after the
                    // frame's poses were written to the skeletons. The living
                    // body's binding put the animation's pose (the death clip)
                    // back on the bones as it was destroyed, and the corpse's
                    // writes nothing before the next frame's update: the
                    // swap's frame drew the death clip at the actor, the next
                    // one the corpse on the floor (user 11-17: not "a
                    // continuous motion", "it almost looks like it rotates
                    // 180"). The corpse's binding is given the pose the living
                    // body was drawn in this frame (the physics pose where a
                    // body of it is missing), so this frame draws what the
                    // last one led to and the next continues from the swap's
                    // step.
                    // K2_DEATH_DRAW, settled.
                    int swapDrawn = 0; // 2 = the living body's drawn pose, 1 = the physics pose
                    if (drawn.mCurrentPhysicsPoseCaptured && drawn.mPoseBinding && profile
                        && drawn.mRenderPose.mBodyTransforms.size() >= drawn.mPoseBindingBodyCount)
                    {
                        std::vector<RagdollCore::Transform> pose(drawn.mRenderPose.mBodyTransforms.begin(),
                            drawn.mRenderPose.mBodyTransforms.begin()
                                + static_cast<std::ptrdiff_t>(drawn.mPoseBindingBodyCount));
                        std::vector<RagdollCore::Transform> asLiving = pose;
                        bool whole = pose.size() <= profile->mBodies.size();
                        for (std::size_t i = 0; whole && i < asLiving.size(); ++i)
                        {
                            const auto found = livingDrawn.find(profile->mBodies[i].mName);
                            whole = found != livingDrawn.end();
                            if (whole)
                                asLiving[i] = found->second;
                        }
                        if (whole && drawn.mPoseBinding->applyPose(asLiving))
                            swapDrawn = 2;
                        else if (drawn.mPoseBinding->applyPose(pose))
                            swapDrawn = 1;
                    }
                    // What this frame draws against what the living body drew:
                    // the root bone's move and turn over the swap, and the
                    // farthest any bone is from its corpse body.
                    if (const auto corpseRoot = drawnRoot(); corpseRoot && livingRoot)
                    {
                        const osg::Quat before = livingRoot->getRotate();
                        const osg::Quat after = corpseRoot->getRotate();
                        const double lengths = before.length() * after.length();
                        const double along = lengths > 0.0
                            ? std::abs(before.x() * after.x() + before.y() * after.y() + before.z() * after.z()
                                  + before.w() * after.w()) / lengths
                            : 1.0;
                        Log(Debug::Info) << "RAGDOLL_DEATH_SWAP actor=" << ptr.getCellRef().getRefId()
                                         << " drawn=" << swapDrawn << " drawn_moved="
                                         << (corpseRoot->getTrans() - livingRoot->getTrans()).length()
                                         << " drawn_turned_deg="
                                         << osg::RadiansToDegrees(2.0 * std::acos(std::min(1.0, along)))
                                         << " body_off="
                                         << drawnOffPhysics(drawn, drawn.mCurrentPhysicsPose, profile);
                    }
                    // K2_DEATH_LIMITS (ragdollcore lifecycle): the joints the
                    // placed bodies hold outside the corpse's ranges start in
                    // ranges opened to hold them (stepDeathLimits closes them).
                    {
                        constexpr float outsideFrom = 0.03f; // radians: a joint resting on its limit is inside
                        const float seconds = deathLimitSeconds();
                        int outside = 0;
                        float worst = 0.0f;
                        std::string worstBody = "-";
                        for (std::size_t i = 0; i < drawn.mRagdoll->getBodyCount(); ++i)
                        {
                            const auto joint = drawn.mRagdoll->getJointRange(i);
                            if (!joint)
                                continue;
                            const float excess = RagdollCore::jointExcess(joint->first, joint->second);
                            if (!(excess > outsideFrom))
                                continue;
                            ++outside;
                            if (excess > worst)
                            {
                                worst = excess;
                                worstBody = profile && i < profile->mBodies.size() ? profile->mBodies[i].mName : "?";
                            }
                            if (!(seconds > 0.0f))
                                continue;
                            const RagdollCore::JointRange opened
                                = RagdollCore::deathRangeOpened(joint->first, joint->second);
                            if (drawn.mRagdoll->setJointRange(i, opened))
                                drawn.mDeathLimits.push_back({ i, joint->first, opened });
                        }
                        drawn.mDeathLimitsTime = 0.0f;
                        Log(Debug::Info) << "RAGDOLL_DEATH_LIMITS actor=" << ptr.getCellRef().getRefId()
                                         << " outside=" << outside << " opened=" << drawn.mDeathLimits.size()
                                         << " worst=" << worstBody << " worst_deg=" << osg::RadiansToDegrees(worst)
                                         << " seconds=" << seconds;
                    }
                }
                created->second->mDeathWatchStart = created->second->mRagdoll->getBodyCount() > 0
                    ? std::optional(bodies.GetCenterOfMassPosition(fresh.mRagdoll->getBodyId(0)))
                    : std::nullopt;
                created->second->mDeathWatchStep = mJoltStepSerial;
                created->second->mDeathWatchActorStart = ptr.getRefData().getPosition().asVec3();
                // The death drag (deathMotionSettings): steps left of it.
                created->second->mDeathDragSteps
                    = RagdollCore::deathDragSteps(deathMotion.mDragRate, deathMotion.mDragSeconds, mPhysicsDt);
                created->second->mFatalCollapsePlan = fatalCollapsePlan;
                created->second->mCorpseTone = RagdollCore::CorpseToneState{};
                if (fatalCollapsePlan)
                    created->second->mCorpseTone.mElapsed = fatalCollapsePlan->mPoweredSeconds;
            }
        }
        // A corpse rebuilt with nothing carried (a cell load or saved game)
        // came from the skeleton's standing pose and fell again: 26 of 26
        // such builds in the 11-03 play started with the pelvis 76 units up,
        // and one guard slid 415 units. It is laid on its back on the floor
        // under it instead, at rest. OPENMW_RAGDOLL_CORPSE_LOAD_POSE=1
        // (unset = off).
        static const auto loadPose_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CORPSE_LOAD_POSE");
            return text && std::atoi(text) != 0;
        });
        if (added && carried.empty() && loadPose_tuned.get() && ptr.getClass().isActor()
            && ptr.getType() != ESM::REC_CREA && ptr.getClass().getCreatureStats(ptr).isDead()
            && ptr.getClass().getCreatureStats(ptr).isDeathAnimationFinished())
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            if (const auto created = mPassiveRagdolls.find(ptr.mRef); created != mPassiveRagdolls.end()
                && created->second->mRagdoll && created->second->mRagdoll->getBodyCount() > 0
                && created->second->mSurfaceQuery)
            {
                const auto& ragdoll = *created->second->mRagdoll;
                JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                const JPH::RVec3 root = bodies.GetCenterOfMassPosition(ragdoll.getBodyId(0));
                const auto floor
                    = created->second->mSurfaceQuery(root + JPH::RVec3(0.0, 0.0, 10.0), -JPH::Vec3::sAxisZ(), 400.0f);
                // Only a body still standing: one already low was laid by its
                // own pose.
                std::optional<RagdollCore::CorpseLoadPose> k2Pose;
                if (floor)
                {
                    const ESM::Position& at = ptr.getRefData().getPosition();
                    k2Pose = RagdollCore::corpseLoadPose(
                        at.rot[2], JPH::RVec3(at.pos[0], at.pos[1], 0.0), root, floor->first.GetZ());
                }
                if (k2Pose)
                {
                    for (std::size_t i = 0; i < ragdoll.getBodyCount(); ++i)
                    {
                        const JPH::BodyID id = ragdoll.getBodyId(i);
                        JPH::RVec3 position;
                        JPH::Quat rotation;
                        bodies.GetPositionAndRotation(id, position, rotation);
                        bodies.SetPositionRotationAndVelocity(id, k2Pose->place(position, root),
                            k2Pose->turn(rotation), JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    }
                    const JPH::Vec3 offActor(bodies.GetCenterOfMassPosition(ragdoll.getBodyId(0)) - k2Pose->mPivot);
                    Log(Debug::Info) << "RAGDOLL_CORPSE_LOAD_POSE actor=" << ptr.getCellRef().getRefId()
                                     << " was_above_floor=" << root.GetZ() - floor->first.GetZ()
                                     << " root_off_actor_xy=" << std::hypot(offActor.GetX(), offActor.GetY());
                }
            }
        }
        // A limp build with nothing carried (a cell load or saved game: the
        // body is rebuilt from the skeleton's pose) starts as high as that
        // pose holds it: pelvis_above_floor near standing height is a corpse
        // that falls again.
        if (added && corpseTrace())
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            if (const auto created = mPassiveRagdolls.find(ptr.mRef); created != mPassiveRagdolls.end()
                && created->second->mRagdoll && created->second->mRagdoll->getBodyCount() > 0)
            {
                const JPH::RVec3 root = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(
                    created->second->mRagdoll->getBodyId(0));
                float above = -1.0f;
                if (created->second->mSurfaceQuery)
                    if (const auto floor = created->second->mSurfaceQuery(
                            root + JPH::RVec3(0.0, 0.0, 10.0), -JPH::Vec3::sAxisZ(), 400.0f))
                        above = static_cast<float>(root.GetZ() - floor->first.GetZ());
                const bool dead = ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).isDead();
                Log(Debug::Info) << "RAGDOLL_CORPSE_BUILD actor=" << ptr.getCellRef().getRefId()
                                 << " serial=" << created->second->mSerial << " carried=" << !carried.empty()
                                 << " force=" << force << " dead=" << dead << " death_anim_done="
                                 << (dead && ptr.getClass().getCreatureStats(ptr).isDeathAnimationFinished())
                                 << " pelvis_above_floor=" << above;
            }
        }
        return added;
    }

    bool PhysicsSystem::addPoweredRagdoll(const MWWorld::Ptr& ptr, SceneUtil::Skeleton& skeleton)
    {
        if (const auto existing = mPassiveRagdolls.find(ptr.mRef); existing != mPassiveRagdolls.end())
            return existing->second->mPowered;
        // An armed actor's ragdoll needs its weapon body from the start: it is
        // the physical strike surface, and without it a powered AI has nothing
        // to land blows with once the animation hit path is off.
        prepareEquippedRagdollWeapon(ptr);
        return addRagdoll(ptr, skeleton, true);
    }

    bool PhysicsSystem::prepareEquippedRagdollWeapon(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || mPassiveRagdolls.contains(ptr.mRef))
            return false;
        MWWorld::InventoryStore& inventory = ptr.getClass().getInventoryStore(ptr);
        const auto weapon = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inventory.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return false;
        const auto& data = weapon->get<ESM::Weapon>()->mBase->mData;
        // Ranged weapons (bows, crossbows, thrown) are not solid melee clash bars:
        // welding an 85-unit rigid longbow onto right_hand blocked melee swings
        // against archers via bogus RAGDOLL_CLASH_SLIDE / HELD_NOT_BODY contacts.
        const ESM::RefId wtype = data.mType;
        if (wtype == ESM::WeaponType::MarksmanBow || wtype == ESM::WeaponType::MarksmanCrossbow
            || wtype == ESM::WeaponType::MarksmanThrown || wtype == ESM::WeaponType::Arrow
            || wtype == ESM::WeaponType::Bolt)
            return false;
        const float itemWeight = weapon->getClass().getWeight(*weapon);
        if (!std::isfinite(itemWeight) || itemWeight <= 0)
            return false;
        const float speed = data.mSpeed;
        const float reach = data.mReach;
        if (!std::isfinite(speed) || speed <= 0.0f)
            return false;
        mPreparedRagdollWeapons.insert_or_assign(ptr.mRef,
            PreparedRagdollWeapon{ weapon->getCellRef().getRefId().serializeText(), itemWeight, speed,
                std::isfinite(reach) && reach > 0.0f ? reach : 0.8f });
        return true;
    }

    bool PhysicsSystem::releasePassiveRagdollWeapon(
        const MWWorld::ConstPtr& ptr, PassiveRagdollWeaponReleaseReason reason)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mWeapon)
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        return releaseWeapon(*found->second, reason);
    }

    namespace
    {
        bool earlyRun()
        {
            static const auto tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_EARLY_RUN");
                return !(text && std::atoi(text) == 0);
            });
            return tuned.get();
        }

        // The standing reference read from the actor's idle clip, without
        // playing it. Empty when the clip is missing or is not a plain stand.
        std::optional<RagdollCore::SkeletonDescriptor> idleFrames(const MWWorld::Ptr& ptr,
            const RagdollProfile::SkeletonSnapshotResult& snapshot, const RagdollCore::RagdollProfile& profile,
            const RagdollCore::RagdollProfile& runtimeProfile, RagdollCore::SkeletonDescriptor skeleton)
        {
            const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            if (!animation || !snapshot.mPoseBinding)
                return std::nullopt;
            const auto source = animation->getRagdollAnimationSource("idle");
            if (!source || !source->mKeyframes)
                return std::nullopt;
            const auto cycle = snapshot.mPoseBinding->sampleAnimationCycle(*source->mKeyframes, "idle",
                source->mAccumulationBone, Misc::Convert::toJolt<JPH::Vec3>(source->mAccumulationAxes), 2);
            if (!cycle.isValid() || cycle.mFrames.empty() || cycle.mFrames.front().size() != profile.mBodies.size())
                return std::nullopt;
            for (std::size_t i = 0; i < profile.mBodies.size(); ++i)
                for (auto& bone : skeleton.mBones)
                    if (bone.mName == profile.mBodies[i].mBone)
                        bone.mModelTransform = cycle.mFrames.front()[i];
            RagdollCore::BuildFrames frames = RagdollCore::buildFrames(profile, runtimeProfile, skeleton, true);
            if (!frames.mStanding)
                return std::nullopt;
            return std::move(frames.mFrames);
        }
    }

    bool PhysicsSystem::addRagdoll(
        const MWWorld::Ptr& ptr, SceneUtil::Skeleton& skeleton, bool powered, const LivingBuild* living)
    {
        if (!powered && Settings::game().mPassiveRagdollCap <= 0)
            return false;

        const auto foundActor = mActors.find(ptr.mRef);
        if (foundActor == mActors.end())
            return false;

        const RagdollCore::RagdollProfile* profile = getPassiveRagdollProfile();
        if (profile == nullptr)
            return false;

        std::unique_ptr<RagdollCore::RagdollProfile> genericCreatureProfile;
        RagdollProfile::SkeletonSnapshotResult snapshot = RagdollProfile::snapshotSkeleton(*profile, skeleton);
        if (!snapshot.isValid())
        {
            // Phase C: non-humanoid creatures (Guar, Kagouti, Mudcrab, Cliff
            // Racer, Centurions, Daedroth, etc.) do not use Bip01 humanoid bones.
            // Auto-build a passive death ragdoll directly from their NIF bone tree.
            if (!powered && ptr.getType() == ESM::REC_CREA)
            {
                const osg::Vec3f half = foundActor->second->getHalfExtents();
                const float radius = std::max(half.x(), half.y());
                auto generic = RagdollProfile::buildGenericCreatureRagdoll(
                    *profile, skeleton, ptr.getCellRef().getRefId().serializeText(), radius, half.z());
                if (generic.isValid())
                {
                    genericCreatureProfile = std::move(generic.mProfile);
                    snapshot = std::move(generic.mSnapshot);
                    Log(Debug::Info) << "RAGDOLL_CREATURE_DEATH_BUILD actor=" << ptr.getCellRef().getRefId()
                                     << " bodies=" << genericCreatureProfile->mBodies.size();
                }
                else
                {
                    logRagdollIssues(ptr, "generic creature skeleton snapshot", generic.mSnapshot.mIssues);
                    return false;
                }
            }
            else
            {
                logRagdollIssues(ptr, "skeleton snapshot", snapshot.mIssues);
                return false;
            }
        }

        const osg::Vec3f scale = foundActor->second->getScale();
        if (!std::isfinite(scale.x()) || !std::isfinite(scale.y()) || !std::isfinite(scale.z()) || scale.x() <= 0.0f
            || scale.y() <= 0.0f || scale.z() <= 0.0f || std::abs(scale.x() - scale.y()) > 1e-3f
            || std::abs(scale.x() - scale.z()) > 1e-3f)
        {
            Log(Debug::Warning) << "Passive ragdoll creation failed for " << ptr.getCellRef().getRefId()
                                << ": actor scale must be finite, positive, and uniform";
            return false;
        }

        RagdollCore::BuildOptions buildOptions;
        buildOptions.mTotalMass = 75.0f;
        if (ptr.getType() == ESM::REC_CREA)
        {
            const osg::Vec3f half = foundActor->second->getHalfExtents();
            buildOptions.mTotalMass = creatureCombatProfileFor(ptr, &half).mMassKg;
            if (!powered)
                buildOptions.mTotalMass = std::clamp(buildOptions.mTotalMass, 14.0f, 90.0f);
        }
        buildOptions.mUniformScale = scale.x();
        buildOptions.mRootPosition = Misc::Convert::toJolt<JPH::RVec3>(ptr.getRefData().getPosition().asVec3());
        buildOptions.mRootRotation = Misc::Convert::toJolt(
            powered ? poweredActorRotation(ptr) : limpActorRotation(ptr, *foundActor->second));
        // A powered body is a fighter and has to be able to reach another
        // one; a corpse is debris and should keep touching nothing but the
        // floor. Choosing here rather than switching later means a body never
        // changes what it can hit midway through its own simulation.
        buildOptions.mObjectLayer = powered ? Layers::RAGDOLL : Layers::CORPSE_RAGDOLL;

        RagdollCore::SkeletonDescriptor creationSkeleton = *snapshot.mSkeleton;
        const RagdollCore::RagdollProfile* creationProfile
            = genericCreatureProfile ? genericCreatureProfile.get() : profile;
        std::unique_ptr<RagdollCore::RagdollProfile> runtimeProfile = std::move(genericCreatureProfile);
        std::optional<LiveWeaponAttachment> weaponAttachment;
        std::optional<LiveShieldAttachment> shieldAttachment;
        std::string frameKey;
        if (powered)
        {
            runtimeProfile = std::make_unique<RagdollCore::RagdollProfile>(*profile);
            bool anatomicalKnees = true;
#ifdef OPENMW_RAGDOLL_DEV_API
            if (const char* option = RagdollCore::tuningText("OPENMW_RAGDOLL_ANATOMICAL_KNEES"))
                anatomicalKnees = std::string_view(option) != "0";
#endif
            // Resolve the standing reference skeleton BEFORE deriving anatomical
            // elbow and knee hinge frames: applyAnatomicalFrames sets
            // mDeriveFrameFromSkeleton = false, so running it on the live
            // creationSkeleton during a mid-combat weapon swap (e.g. warhammer ->
            // bow) baked the previous stance's arm geometry into the elbow hinge.
            static const auto buildFrames_tuned = RagdollCore::tuned<int>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BUILD_FRAMES");
                return text ? std::atoi(text) : 1;
            });
            if (buildFrames_tuned.get() != 0)
            {
                const auto& frameStats = ptr.getClass().getCreatureStats(ptr);
                const bool neutralStance = buildFrames_tuned.get() == 2
                    || (frameStats.getDrawState() == MWMechanics::DrawState::Nothing
                        && !frameStats.getStance(MWMechanics::CreatureStats::Stance_Sneak));
                const bool onGroundStill = neutralStance && foundActor->second->getOnGround()
                    && foundActor->second->getQueuedVelocity().length2() < 1.0f;
                RagdollCore::BuildFrames k2Frames
                    = RagdollCore::buildFrames(*profile, *runtimeProfile, creationSkeleton, onGroundStill);
                RagdollCore::SkeletonDescriptor frames = std::move(k2Frames.mFrames);
                const std::string key = std::move(k2Frames.mKey);
                // 3 (tests) = as if no standing pose was ever seen live.
                const bool standing = k2Frames.mStanding && buildFrames_tuned.get() != 3;
                auto reference = mStandingFrameSkeletons.find(key);
                const bool captured = standing && reference == mStandingFrameSkeletons.end();
                if (captured)
                    reference = mStandingFrameSkeletons.emplace(key, std::move(frames)).first;
                // K2_EARLY_RUN: no standing pose seen yet (a save loaded with
                // the weapon drawn never shows one), so read it from the idle
                // clip. Frames taken from a mid-stride pose skew the ankles for
                // the body's whole life: it ran on its toes (user 12-16).
                const bool sampled = reference == mStandingFrameSkeletons.end() && earlyRun();
                if (sampled)
                    if (auto idle = idleFrames(ptr, snapshot, *profile, *runtimeProfile, creationSkeleton); idle)
                        reference = mStandingFrameSkeletons.emplace(key, std::move(*idle)).first;
                if (reference != mStandingFrameSkeletons.end())
                    buildOptions.mFrameSkeleton = &reference->second;
                frameKey = key;
                Log(Debug::Info) << "RAGDOLL_BUILD_FRAMES actor=" << ptr.getCellRef().getRefId()
                                 << " standing=" << standing << " captured=" << captured
                                 << " source="
                                 << (!buildOptions.mFrameSkeleton ? "build" : sampled ? "idle_clip" : "standing")
                                 << " scale=" << buildOptions.mUniformScale << " mass=" << buildOptions.mTotalMass
                                 << " model_scale=" << [&] {
                                        osg::Vec3f s(1.0f, 1.0f, 1.0f);
                                        ptr.getClass().adjustScale(ptr, s, true);
                                        std::ostringstream text;
                                        text << s.x() << "," << s.y() << "," << s.z();
                                        return text.str();
                                    }()
                                 << " legs=" << key.substr(key.rfind(';') + 1);
            }
            RagdollCore::SkeletonDescriptor anatomicalSkeleton = creationSkeleton;
            if (buildOptions.mFrameSkeleton)
            {
                for (auto& bone : anatomicalSkeleton.mBones)
                    for (const auto& refBone : buildOptions.mFrameSkeleton->mBones)
                        if (refBone.mName == bone.mName)
                        {
                            bone.mModelTransform = refBone.mModelTransform;
                            break;
                        }
            }
            // The elbows' and knees' anatomical frames (shared with StrideSim).
            if (const auto failed = RagdollCore::applyAnatomicalFrames(*runtimeProfile, anatomicalSkeleton,
                    profile->mActiveController.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot
                        && anatomicalKnees))
            {
                Log(Debug::Warning) << "Powered ragdoll creation failed: invalid " << (*failed == "elbow" ? "elbow" : "anatomical knee")
                                    << " frame for " << ptr.getCellRef().getRefId();
                return false;
            }
            // Keep wrist cones open on both hands so bows and spells never slam
            // against corpse wrist limits (0.45/0.35 rad), while preserving the
            // authored humanoid-v1 arm springs (clavicle 40/10, upper_arm 70/16,
            // forearm 40/10, hand 30/7) so running arms track cleanly without
            // lagging/flaring outward or ringing.
            const bool highLevelDaedra = ptr.getType() == ESM::Creature::sRecordId
                && (ptr.getClass().getCreatureStats(ptr).getLevel() >= 12
                    || (ptr.get<ESM::Creature>()->mBase->mData.mType == ESM::Creature::Daedra));
            if (highLevelDaedra)
                buildOptions.mTotalMass *= 1.18f;
            for (auto& body : runtimeProfile->mBodies)
            {
                if (!body.mConstraint)
                    continue;
                auto& constraint = *body.mConstraint;
                auto& motor = constraint.mMotor;
                if (body.mName == "left_upper_arm" || body.mName == "right_upper_arm")
                    motor.mMaximumTorque = std::max(motor.mMaximumTorque, 78000.0f);
                else if (body.mName == "left_forearm" || body.mName == "right_forearm")
                    motor.mMaximumTorque = std::max(motor.mMaximumTorque, 24000.0f);
                else if (body.mName == "left_hand" || body.mName == "right_hand")
                {
                    constraint.mNormalHalfConeAngle = std::max(constraint.mNormalHalfConeAngle, 1.8f);
                    constraint.mPlaneHalfConeAngle = std::max(constraint.mPlaneHalfConeAngle, 1.8f);
                    constraint.mTwistMinAngle = std::min(constraint.mTwistMinAngle, -1.5f);
                    constraint.mTwistMaxAngle = std::max(constraint.mTwistMaxAngle, 1.5f);
                }
                // Greater Daedra / high-level humanoid creatures (e.g. Golden Saint,
                // Dremora) hold stiffer, more regal posture and stronger limbs.
                if (highLevelDaedra
                    && (body.mName == "spine" || body.mName == "spine1" || body.mName == "spine2"
                        || body.mName == "left_thigh" || body.mName == "right_thigh"
                        || body.mName == "left_calf" || body.mName == "right_calf"
                        || body.mName == "left_upper_arm" || body.mName == "right_upper_arm"
                        || body.mName == "left_clavicle" || body.mName == "right_clavicle"))
                {
                    const float freqCap
                        = (body.mName == "left_upper_arm" || body.mName == "right_upper_arm") ? 85.0f : 52.0f;
                    motor.mFrequency = std::max(motor.mFrequency, std::min(motor.mFrequency * 1.25f, freqCap));
                    motor.mDamping *= 1.20f;
                    motor.mMaximumTorque *= 1.65f;
                }
            }
            creationProfile = runtimeProfile.get();
            // Diagnostics (2026-10-05): a body built before the weapon is at its
            // ready stance (drawn under 0.8 s), as play builds it mid-draw,
            // gets its weapon hand turned by "x,y,z" degrees (hand frame): the
            // test stand-in for play's mid-draw build pose (REPLAY-08).
            // OPENMW_RAGDOLL_BUILD_WRIST_TEST.
            if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_BUILD_WRIST_TEST");
                spec && ptr == MWMechanics::getPlayer() && weaponDrawnFor(ptr) < 0.8f && profile->mLandmarks.mRightHand)
            {
                float x = 0, y = 0, z = 0, w = 0;
                const int read = std::sscanf(spec, "%f,%f,%f,%f", &x, &y, &z, &w);
                if (read >= 3)
                    for (const auto& body : runtimeProfile->mBodies)
                        if (body.mName == *profile->mLandmarks.mRightHand)
                            for (auto& bone : creationSkeleton.mBones)
                                if (bone.mName == body.mBone)
                                {
                                    // three values: degrees about x, y, z; four: a quaternion
                                    const JPH::Quat delta = read == 4 ? JPH::Quat(x, y, z, w).Normalized()
                                        : JPH::Quat::sEulerAngles(JPH::Vec3(osg::DegreesToRadians(x),
                                            osg::DegreesToRadians(y), osg::DegreesToRadians(z)));
                                    bone.mModelTransform.mRotation = (bone.mModelTransform.mRotation * delta).Normalized();
                                    Log(Debug::Info) << "RAGDOLL_BUILD_WRIST_TEST turned=" << spec
                                                     << " drawn_for=" << weaponDrawnFor(ptr);
                                }
            }
            // The whole weapon arm as play built it (REPLAY-08): "u:q;f:q;h:q",
            // each the upper arm's / forearm's / hand's rotation from its parent
            // (torso, upper arm, forearm) as quaternions; the bones below move
            // with their parents. OPENMW_RAGDOLL_BUILD_ARM_TEST.
            if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_BUILD_ARM_TEST");
                spec && ptr == MWMechanics::getPlayer() && weaponDrawnFor(ptr) < 0.8f && profile->mLandmarks.mRightHand)
            {
                std::array<JPH::Quat, 3> rel{ JPH::Quat::sIdentity(), JPH::Quat::sIdentity(), JPH::Quat::sIdentity() };
                std::array<bool, 3> have{};
                for (std::string part : { std::string(spec) })
                {
                    std::size_t from = 0;
                    while (from < part.size())
                    {
                        const std::size_t to = std::min(part.find(';', from), part.size());
                        char key = 0;
                        float x, y, z, w;
                        if (std::sscanf(part.substr(from, to - from).c_str(), "%c:%f,%f,%f,%f", &key, &x, &y, &z, &w) == 5)
                        {
                            const int i = key == 'u' ? 0 : key == 'f' ? 1 : key == 'h' ? 2 : -1;
                            if (i >= 0)
                            {
                                rel[i] = JPH::Quat(x, y, z, w).Normalized();
                                have[i] = true;
                            }
                        }
                        from = to + 1;
                    }
                }
                // the chain torso -> upper arm -> forearm -> hand, by body
                const auto boneOf = [&](const std::string& bodyName) -> RagdollCore::SkeletonBone* {
                    for (const auto& body : runtimeProfile->mBodies)
                        if (body.mName == bodyName)
                            for (auto& bone : creationSkeleton.mBones)
                                if (bone.mName == body.mBone)
                                    return &bone;
                    return nullptr;
                };
                const auto parentBody = [&](const std::string& bodyName) -> std::string {
                    for (const auto& body : runtimeProfile->mBodies)
                        if (body.mName == bodyName && body.mParentBody)
                            return *body.mParentBody;
                    return {};
                };
                const std::string hand = *profile->mLandmarks.mRightHand;
                const std::string forearm = parentBody(hand);
                const std::string upper = parentBody(forearm);
                const std::string torso = profile->mLandmarks.mSpine.empty() ? std::string() : profile->mLandmarks.mSpine.back();
                std::array<RagdollCore::SkeletonBone*, 4> chain{ boneOf(torso), boneOf(upper), boneOf(forearm), boneOf(hand) };
                if (chain[0] && chain[1] && chain[2] && chain[3])
                {
                    std::array<RagdollCore::Transform, 4> old;
                    for (int i = 0; i < 4; ++i)
                        old[i] = chain[i]->mModelTransform;
                    for (int i = 1; i < 4; ++i)
                    {
                        const JPH::Quat parentNew = chain[i - 1]->mModelTransform.mRotation;
                        if (i > 1)
                            chain[i]->mModelTransform.mTranslation = chain[i - 1]->mModelTransform.mTranslation
                                + parentNew * (old[i - 1].mRotation.Conjugated() * (old[i].mTranslation - old[i - 1].mTranslation));
                        if (have[i - 1])
                            chain[i]->mModelTransform.mRotation = (parentNew * rel[i - 1]).Normalized();
                        else
                            chain[i]->mModelTransform.mRotation
                                = (parentNew * (old[i - 1].mRotation.Conjugated() * old[i].mRotation)).Normalized();
                    }
                    Log(Debug::Info) << "RAGDOLL_BUILD_ARM_TEST drawn_for=" << weaponDrawnFor(ptr);
                }
            }
            if (const auto prepared = mPreparedRagdollWeapons.find(ptr.mRef); prepared != mPreparedRagdollWeapons.end())
            {
                weaponAttachment = appendLiveTrainingWeapon(creationSkeleton, *runtimeProfile, buildOptions,
                    prepared->second.mRecordId, prepared->second.mItemWeight, prepared->second.mSpeed,
                    prepared->second.mReach,
                    MWBase::Environment::get().getWorld()->getAnimation(ptr));
                if (!weaponAttachment)
                {
                    Log(Debug::Warning) << "Powered ragdoll weapon creation failed for " << ptr.getCellRef().getRefId()
                                        << ": live training fixture is invalid";
                    return false;
                }
                creationProfile = runtimeProfile.get();
            }
            // OPENMW_RAGDOLL_SHIELD_BODY=0: no shield body (the left arm
            // alone counts as the shield, as before).
            static const auto shieldBody_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHIELD_BODY");
                return !(text && std::atoi(text) == 0);
            });
            static const auto& shieldBody = shieldBody_tuned.get();
            if (shieldBody && ptr.getClass().hasInventoryStore(ptr))
            {
                MWWorld::InventoryStore& inventory = ptr.getClass().getInventoryStore(ptr);
                const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (left != inventory.end() && left->getType() == ESM::Armor::sRecordId)
                    shieldAttachment = appendLiveShield(creationSkeleton, *runtimeProfile,
                        left->getCellRef().getRefId().serializeText(), left->getClass().getWeight(*left),
                        MWBase::Environment::get().getWorld()->getAnimation(ptr),
                        ptr.getClass().getCorrectedModel(ptr), ptr.mRef,
                        ptr.getCellRef().getRefId().toDebugString(), mNextPassiveRagdollSerial);
            }
        }
        // K2_DEATH_JOINTS (ragdollcore lifecycle corpseBuild): a corpse carried
        // over from a living body is built on that body's joints - its build
        // skeleton, its standing frames and its anatomical elbows and knees -
        // so the carried pose starts inside every limit. The weapon and shield
        // bones the living build appended are not in this profile, so they
        // are not built.
        const RagdollCore::CorpseBuild corpse = RagdollCore::corpseBuild(living != nullptr, living != nullptr,
            living != nullptr && !living->mSkeleton.mBones.empty(), profile->mPoseTransition.mDeathBlendDuration);
        if (!powered && corpse.mLivingFrames)
        {
            auto corpseProfile = std::make_unique<RagdollCore::RagdollProfile>(*profile);
            bool anatomicalKnees = true;
#ifdef OPENMW_RAGDOLL_DEV_API
            if (const char* option = RagdollCore::tuningText("OPENMW_RAGDOLL_ANATOMICAL_KNEES"))
                anatomicalKnees = std::string_view(option) != "0";
#endif
            if (!RagdollCore::applyAnatomicalFrames(*corpseProfile, living->mSkeleton,
                    profile->mActiveController.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot
                        && anatomicalKnees))
            {
                creationSkeleton = living->mSkeleton;
                runtimeProfile = std::move(corpseProfile);
                creationProfile = runtimeProfile.get();
                if (living->mFramesFromStanding)
                    if (const auto reference = mStandingFrameSkeletons.find(living->mFrameKey);
                        reference != mStandingFrameSkeletons.end())
                        buildOptions.mFrameSkeleton = &reference->second;
            }
        }

        RagdollCore::PassiveRagdollInitialState initialState;
        initialState.mActorMotion.mLinearVelocity
            = Misc::Convert::toJolt<JPH::Vec3>(foundActor->second->getQueuedWorldVelocity());
        if (const auto history = mPassiveRagdollMotionHistory.find(ptr.mRef); !powered
            && history != mPassiveRagdollMotionHistory.end()
            && history->second->mLatestMotion.size() == creationProfile->mBodies.size())
            initialState.mBodyMotions = history->second->mLatestMotion;
        mPassiveRagdollMotionHistory.erase(ptr.mRef);
        if (!powered)
        {
            if (const auto impact = mPendingRagdollImpacts.find(ptr.mRef); impact != mPendingRagdollImpacts.end())
            {
                initialState.mKillingImpulse = RagdollCore::makeKillingImpulse(*snapshot.mSkeleton, *creationProfile,
                    buildOptions, Misc::Convert::toJolt<JPH::RVec3>(impact->second.mWorldPoint),
                    Misc::Convert::toJolt<JPH::Vec3>(impact->second.mDirection), impact->second.mHealthDamage);
            }
        }

        auto entry = std::make_unique<PassiveRagdollEntry>(ptr, mNextPassiveRagdollSerial++, mJoltDebugDrawer.get());
        PassiveRagdollEntry* rawEntry = entry.get();
        entry->mSurfaceQuery = [this, rawEntry](JPH::RVec3Arg origin, JPH::Vec3Arg direction, float distance)
            -> std::optional<std::pair<JPH::RVec3, JPH::Vec3>> {
            // Terrain is its own layer: without HEIGHTMAP every foot target
            // outdoors missed the ground and fell back to the actor's height,
            // so on Balmora's slopes the feet stepped on a flat plane (the
            // uphill foot in the ground, the downhill one hovering; play test
            // 2026-09-28). The test floor is a WORLD mesh, so tests never saw it.
            // OPENMW_RAGDOLL_FOOT_RAY_TERRAIN=0 restores the old mask (comparison).
            static const auto terrain_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOT_RAY_TERRAIN");
                return !(text && std::atoi(text) == 0);
            });
            static const auto& terrain = terrain_tuned.get();
            auto hit = castSurfaceRay(origin, direction, distance, terrain, rawEntry->mSurfaceWaterWalk);
            if (!hit)
                return std::nullopt;
            // What a ray straight down meets is stood on from above, whichever
            // way its triangles face: the duel arena's awnings are modelled
            // upside down, so their 8 degrees read 171.7 and every get-up on
            // them fell again (12-17, AWNING-01). K2_FIRM_RISE.
            if (direction.GetZ() < -0.99f && hit->second.GetZ() < 0.0f && PassiveRagdollEntry::k2FirmRise())
                hit->second = -hit->second;
            return hit;
        };
        entry->mPowered = powered;
        entry->mStrikeCooldown = RagdollCore::StrikeCooldown(contactHitCooldownSeconds(), mPhysicsDt);
        const float fistCooldown = std::min(contactHitCooldownSeconds(), 0.22f);
        entry->mLeftFistCooldown = RagdollCore::StrikeCooldown(fistCooldown, mPhysicsDt);
        entry->mRightFistCooldown = RagdollCore::StrikeCooldown(fistCooldown, mPhysicsDt);
        entry->mReplayCreationSkeleton = creationSkeleton;
        entry->mReplayCreationOptions = buildOptions;
        entry->mFrameKey = frameKey;
        entry->mFramesFromStanding = buildOptions.mFrameSkeleton != nullptr;
        if (buildOptions.mFrameSkeleton != nullptr)
            for (std::size_t i = 0; i < creationProfile->mBodies.size(); ++i)
                for (const auto& bone : buildOptions.mFrameSkeleton->mBones)
                    if (bone.mName == creationProfile->mBodies[i].mBone)
                    {
                        entry->mStandingBodyRotations[i] = bone.mModelTransform.mRotation;
                        entry->mStandingBodyPositions[i] = bone.mModelTransform.mTranslation;
                    }
        entry->mReplayCreationMotion = initialState.mActorMotion;
        entry->mExperimentalReferenceRotation = buildOptions.mRootRotation;
        entry->mExperimentalUniformScale = buildOptions.mUniformScale;
        entry->mTransitionSourcePose.mBodyTransforms.reserve(creationSkeleton.mBones.size());
        for (const RagdollCore::SkeletonBone& bone : creationSkeleton.mBones)
            entry->mTransitionSourcePose.mBodyTransforms.push_back(bone.mModelTransform);
        if (powered)
        {
            entry->mMotorTargetPose = entry->mTransitionSourcePose;
            entry->mMotorTargetCaptured = true;
            if (const auto spot = mFirmSpots.find(ptr.mRef); spot != mFirmSpots.end())
            {
                const MWWorld::CellStore* cell = ptr.isInCell() ? ptr.getCell() : nullptr;
                const bool compatible = cell != nullptr
                    && (spot->second.mIsExterior ? cell->isExterior() : (cell == spot->second.mCell));
                if (compatible)
                {
                    entry->mFirmRise.mLastFirmPosition = Misc::Convert::toJolt<JPH::RVec3>(spot->second.mPosition);
                    entry->mFirmRiseCell = spot->second.mCell;
                }
                else
                    mFirmSpots.erase(spot);
            }
        }
        entry->mModeTransitionDuration = powered ? profile->mPoseTransition.mDeathBlendDuration : corpse.mBlendSeconds;
        const std::uint64_t userData = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(entry.get()));
        const JPH::CollisionGroup::GroupID group = mNextPassiveRagdollGroup++;
        if (mNextPassiveRagdollGroup == 0)
            mNextPassiveRagdollGroup = 1;

        // The player's body as built, for StrideSim (MOVE-01 W1): the skeleton,
        // its standing frames when it had them, the scale and the mass, once
        // a run (the first powered build).
        // OPENMW_RAGDOLL_SKELETON_DUMP=path (unset = off).
        if (powered && ptr == MWMechanics::getPlayer())
            if (const char* dumpPath = RagdollCore::tuningText("OPENMW_RAGDOLL_SKELETON_DUMP"); dumpPath && *dumpPath)
            {
                static bool dumped = false;
                if (!dumped)
                {
                    RagdollCore::SkeletonDump dump;
                    dump.mSkeleton = creationSkeleton;
                    if (buildOptions.mFrameSkeleton)
                        dump.mFrames = *buildOptions.mFrameSkeleton;
                    dump.mUniformScale = buildOptions.mUniformScale;
                    dump.mTotalMass = buildOptions.mTotalMass;
                    dumped = RagdollCore::writeSkeletonDump(dumpPath, dump);
                    Log(Debug::Info) << "RAGDOLL_SKELETON_DUMP path=" << dumpPath << " written=" << dumped
                                     << " bones=" << creationSkeleton.mBones.size();
                }
            }

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        RagdollCore::PassiveRagdollCreateResult created = RagdollCore::createPassiveRagdoll(
            mPhysicsSystem, creationSkeleton, *creationProfile, buildOptions, initialState, group, userData);
        if (!created.isValid())
        {
            logRagdollIssues(ptr, "Jolt creation", created.mValidation);
            return false;
        }

        entry->mRagdoll = std::move(created.mRagdoll);
        if (profile->mActiveController.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot)
            entry->mRagdoll->setPoweredPositionSolverSteps(
                PassiveRagdollEntry::sKinematicRootPositionSolverSteps);
        entry->mPoseBinding = std::move(snapshot.mPoseBinding);
        entry->mPoseBindingBodyCount = snapshot.mSkeleton->mBones.size();
        entry->mRuntimeProfile = std::move(runtimeProfile);
        entry->mWeapon = std::move(weaponAttachment);
        entry->mShield = std::move(shieldAttachment);
#ifdef OPENMW_RAGDOLL_DEV_API
        if (entry->mWeapon && entry->mWeapon->mGeometryTraceId != 0)
        {
            const auto& weapon = *entry->mWeapon;
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_WEAPON_GEOMETRY_BIND schema=1 geometry_id=" << weapon.mGeometryTraceId
                << " actor_serial=" << entry->mSerial << " record=" << std::quoted(weapon.mRecordId)
                << " weapon_index=" << weapon.mWeaponBody
                << " weapon_body_id=" << entry->mRagdoll->getBodyId(weapon.mWeaponBody).GetIndexAndSequenceNumber()
                << " hand_index=" << weapon.mHandBody
                << " hand_body_id=" << entry->mRagdoll->getBodyId(weapon.mHandBody).GetIndexAndSequenceNumber()
                << " uniform_scale=" << buildOptions.mUniformScale
                << " unscaled_body_origin_in_hand=" << weapon.mCenterFromHand.GetX() << ','
                << weapon.mCenterFromHand.GetY() << ',' << weapon.mCenterFromHand.GetZ();
        }
#endif
        bool supportGripEnabled = true;
#ifdef OPENMW_RAGDOLL_DEV_API
        if (const char* supportGrip = RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_GRIP"))
            supportGripEnabled = std::string_view(supportGrip) != "0";
#endif
        // NPCs too with NPC_PARITY (their left hand had only an IK target and
        // drifted off the hilt: STEADY-02 claymore grip 0%).
        // GRIP-05: a one-handed weapon gets the support hand's grip too when a
        // grip that uses it can be taken (half-sword, murder-stroke).
        const bool gripTwoHands = PassiveRagdollEntry::gripHalfSettings()[0] > 0.0f
            || PassiveRagdollEntry::gripMurderSettings()[0] > 0.0f;
        entry->mSupportGripEnabled = supportGripEnabled
            && powered && (ptr == MWMechanics::getPlayer() || PassiveRagdollEntry::npcParity()) && entry->mWeapon
            && (entry->mWeapon->mTwoHanded || gripTwoHands)
            && profile->mActiveController.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot;
        entry->mAnimationAttackOwned = entry->mWeapon.has_value() && ptr == MWMechanics::getPlayer();
        entry->mEquippedWeaponAtCreation = entry->mWeapon ? entry->mWeapon->mRecordId : std::string{};
        const bool handControlAtBuild = PassiveRagdollEntry::halfSwordMode() > 0
            && (ptr == MWMechanics::getPlayer()
                || (PassiveRagdollEntry::halfSwordNpcs() && PassiveRagdollEntry::kineticHumanoid(ptr)));
        entry->mBuiltReady = !entry->mWeapon || !handControlAtBuild || weaponDrawnFor(ptr) >= 0.8f;
        entry->mEquippedShieldAtCreation = powered ? equippedShieldId(ptr) : std::string{};
        if (entry->mWeapon)
        {
            entry->mRagdoll->setPoweredVelocitySolverSteps(entry->mWeapon->mVelocitySolverSteps);
            if (!entry->mRagdoll->setConstraintPriority(entry->mWeapon->mWeaponBody, 1)
                || !entry->mRagdoll->setConstraintSolverSteps(entry->mWeapon->mWeaponBody,
                    PassiveRagdollEntry::sWeaponGripSolverSteps, PassiveRagdollEntry::sWeaponGripSolverSteps))
                return false;
        }
        entry->mInheritedAnimationMotion = !initialState.mBodyMotions.empty();
        const auto findBodyIndex = [&](std::string_view name) -> std::optional<std::size_t> {
            const auto body = std::find_if(creationProfile->mBodies.begin(), creationProfile->mBodies.end(),
                [&](const RagdollCore::BodyProfile& value) { return value.mName == name; });
            if (body == creationProfile->mBodies.end())
                return std::nullopt;
            return static_cast<std::size_t>(std::distance(creationProfile->mBodies.begin(), body));
        };
        if (creationProfile->mLandmarks.mLeftFoot)
            entry->mLeftFootBodyIndex = findBodyIndex(*creationProfile->mLandmarks.mLeftFoot);
        if (creationProfile->mLandmarks.mRightFoot)
            entry->mRightFootBodyIndex = findBodyIndex(*creationProfile->mLandmarks.mRightFoot);
        const auto findLegChain = [&](std::optional<std::size_t> footIndex) -> std::optional<RagdollLegChain> {
            if (!footIndex || *footIndex >= creationProfile->mBodies.size())
                return std::nullopt;
            const auto& foot = creationProfile->mBodies[*footIndex];
            if (!foot.mParentBody)
                return std::nullopt;
            const auto kneeIndex = findBodyIndex(*foot.mParentBody);
            if (!kneeIndex || *kneeIndex >= creationProfile->mBodies.size())
                return std::nullopt;
            const auto& knee = creationProfile->mBodies[*kneeIndex];
            if (!knee.mParentBody)
                return std::nullopt;
            const auto hipIndex = findBodyIndex(*knee.mParentBody);
            if (!hipIndex)
                return std::nullopt;
            return RagdollLegChain{ *hipIndex, *kneeIndex, *footIndex };
        };
        entry->mLeftLeg = findLegChain(entry->mLeftFootBodyIndex);
        entry->mRightLeg = findLegChain(entry->mRightFootBodyIndex);
#ifdef OPENMW_RAGDOLL_DEV_API
        // Experiment (DUEL-A01): the calf-foot joint opens 2-2.9 units when a
        // falling foot hits the floor. OPENMW_RAGDOLL_ANKLE_SOLVE =
        // "priority,velocitySteps,positionSteps" solves the ankles after the
        // rest of the leg with their own iterations, as the weapon grip is.
        if (powered)
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ANKLE_SOLVE"))
            {
                unsigned priority = 0, velocity = 0, position = 0;
                if (std::sscanf(text, "%u,%u,%u", &priority, &velocity, &position) == 3)
                    for (const auto& foot : { entry->mLeftFootBodyIndex, entry->mRightFootBodyIndex })
                        if (foot)
                        {
                            entry->mRagdoll->setConstraintPriority(*foot, priority);
                            entry->mRagdoll->setConstraintSolverSteps(*foot, velocity, position);
                        }
            }
#endif
        // The arm walks the same parent links as the leg, one further: hand,
        // forearm, upper arm, and the clavicle those hang from. The clavicle
        // is the frame, not part of the chain, so an arm on a profile that
        // attaches the shoulder straight to the spine still resolves.
        const auto findArmChain = [&](const std::optional<std::string>& handName)
            -> std::optional<RagdollArmChain> {
            if (!handName)
                return std::nullopt;
            const auto handIndex = findBodyIndex(*handName);
            if (!handIndex || *handIndex >= creationProfile->mBodies.size())
                return std::nullopt;
            const auto& hand = creationProfile->mBodies[*handIndex];
            if (!hand.mParentBody)
                return std::nullopt;
            const auto elbowIndex = findBodyIndex(*hand.mParentBody);
            if (!elbowIndex || *elbowIndex >= creationProfile->mBodies.size())
                return std::nullopt;
            const auto& elbow = creationProfile->mBodies[*elbowIndex];
            if (!elbow.mParentBody)
                return std::nullopt;
            const auto shoulderIndex = findBodyIndex(*elbow.mParentBody);
            if (!shoulderIndex || *shoulderIndex >= creationProfile->mBodies.size())
                return std::nullopt;
            const auto& shoulder = creationProfile->mBodies[*shoulderIndex];
            if (!shoulder.mParentBody)
                return std::nullopt;
            const auto frameIndex = findBodyIndex(*shoulder.mParentBody);
            if (!frameIndex)
                return std::nullopt;
            return RagdollArmChain{ *frameIndex, *shoulderIndex, *elbowIndex, *handIndex };
        };
        entry->mLeftArm = findArmChain(creationProfile->mLandmarks.mLeftHand);
        entry->mRightArm = findArmChain(creationProfile->mLandmarks.mRightHand);
        entry->mPelvisBodyIndex = findBodyIndex(creationProfile->mLandmarks.mPelvis);
        if (creationProfile->mLandmarks.mHead)
            entry->mHeadBodyIndex = findBodyIndex(*creationProfile->mLandmarks.mHead);
        entry->mTorsoBodyIndex = creationProfile->mLandmarks.mSpine.empty()
            ? entry->mPelvisBodyIndex
            : findBodyIndex(creationProfile->mLandmarks.mSpine.back());
        entry->mSpineBodyIndices.clear();
        entry->mChestCarried.clear();
        for (const auto& name : creationProfile->mLandmarks.mSpine)
            if (const auto index = findBodyIndex(name))
                entry->mSpineBodyIndices.push_back(*index);
        if (entry->mTorsoBodyIndex)
        {
            const std::string& chest = creationProfile->mBodies[*entry->mTorsoBodyIndex].mName;
            std::optional<std::string> neck;
            if (entry->mHeadBodyIndex)
                neck = creationProfile->mBodies[*entry->mHeadBodyIndex].mParentBody;
            for (std::size_t i = 0; i < creationProfile->mBodies.size(); ++i)
            {
                std::optional<std::string> parent = creationProfile->mBodies[i].mParentBody;
                for (int depth = 0; parent && depth < 12; ++depth)
                {
                    if (*parent == chest)
                    {
                        const bool head = (entry->mHeadBodyIndex && i == *entry->mHeadBodyIndex)
                            || (neck && creationProfile->mBodies[i].mName == *neck);
                        entry->mChestCarried.emplace_back(i, head);
                        break;
                    }
                    const auto next = findBodyIndex(*parent);
                    parent = next ? creationProfile->mBodies[*next].mParentBody : std::nullopt;
                }
            }
        }
        // DMG-01 anatomical registry snapshot: resolved once here so the
        // contact callback only reads immutable data. The appended weapon body
        // has no anatomical name and resolves to Unknown, which keeps the
        // legacy fallback for unsupported contacts.
        entry->mBodyRegions.clear();
        entry->mBodyRegions.reserve(creationProfile->mBodies.size());
        for (const auto& body : creationProfile->mBodies)
            entry->mBodyRegions.push_back(RagdollCore::regionForBodyName(body.mName));
        if (!entry->mRagdoll->addToPhysicsSystem())
            return false;
        if (!entry->updateGraspCollisionFilters(false))
        {
            entry->mRagdoll->removeFromPhysicsSystem();
            return false;
        }
        entry->refreshStanceItemActivity();
        if (powered && entry->mRagdoll)
        {
            auto& bi = mPhysicsSystem.GetBodyInterface();
            if (entry->mShield && entry->mShield->mShieldBody < entry->mRagdoll->getBodyCount())
            {
                const JPH::BodyID sid = entry->mRagdoll->getBodyId(entry->mShield->mShieldBody);
                if (!sid.IsInvalid())
                    bi.SetObjectLayer(sid, entry->shieldActive() ? Layers::RAGDOLL : Layers::VISUAL_ONLY);
            }
            if (entry->mWeapon && entry->mWeapon->mAttached
                && entry->mWeapon->mWeaponBody < entry->mRagdoll->getBodyCount())
            {
                const JPH::BodyID wid = entry->mRagdoll->getBodyId(entry->mWeapon->mWeaponBody);
                if (!wid.IsInvalid())
                    bi.SetObjectLayer(wid, entry->weaponActive() ? Layers::RAGDOLL : Layers::VISUAL_ONLY);
            }
        }
        if (!powered && ptr.getType() == ESM::REC_CREA && entry->mRagdoll && entry->mRagdoll->getBodyCount() > 0)
        {
            entry->mRagdoll->setPoweredPositionSolverSteps(8);
            if (entry->mSurfaceQuery)
            {
                auto& bi = mPhysicsSystem.GetBodyInterface();
                const auto& lockInterface = mPhysicsSystem.GetBodyLockInterface();
                const JPH::RVec3 rootPos = bi.GetCenterOfMassPosition(entry->mRagdoll->getBodyId(0));
                if (const auto floor
                    = entry->mSurfaceQuery(rootPos + JPH::RVec3(0.0, 0.0, 60.0), -JPH::Vec3::sAxisZ(), 460.0f))
                {
                    double lowestZ = std::numeric_limits<double>::infinity();
                    for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
                    {
                        JPH::BodyLockRead bodyLock(lockInterface, entry->mRagdoll->getBodyId(i));
                        if (bodyLock.Succeeded())
                            lowestZ = std::min(lowestZ, static_cast<double>(bodyLock.GetBody().GetWorldSpaceBounds().mMin.GetZ()));
                    }
                    const double minAllowedZ = floor->first.GetZ() + 1.5;
                    if (std::isfinite(lowestZ) && lowestZ < minAllowedZ)
                    {
                        const double liftZ = std::min(minAllowedZ - lowestZ, 180.0);
                        for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
                        {
                            const JPH::BodyID bid = entry->mRagdoll->getBodyId(i);
                            JPH::RVec3 pos;
                            JPH::Quat rot;
                            bi.GetPositionAndRotation(bid, pos, rot);
                            pos.SetZ(pos.GetZ() + liftZ);
                            bi.SetPositionRotationAndVelocity(
                                bid, pos, rot, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                        }
                    }
                }
            }
        }
        entry->initializeControllerObservation();
        entry->mCurrentPhysicsPoseCaptured = entry->mRagdoll->captureModelPose(entry->mCurrentPhysicsPose);
        if (!entry->mCurrentPhysicsPoseCaptured)
        {
            entry->mRagdoll->removeFromPhysicsSystem();
            return false;
        }
        // The kinematic-root route takes the root immediately and upright:
        // the game actor owns locomotion from the first tick, and the captured
        // insertion rotation must not be able to latch a physical fall before
        // the first root move.
        if (powered && profile->mActiveController.mLocomotionRoute
                == RagdollCore::LocomotionRoute::KinematicRoot
            && !entry->mCurrentPhysicsPose.mBodyTransforms.empty())
        {
            // The root keeps the pelvis bind orientation: the controller's
            // local-up axis is derived from it, so an identity rotation would
            // report an upright body as fallen. The per-tick update replaces
            // both values with the live animation pelvis.
            entry->mKinematicRootLocalOffset
                = entry->mCurrentPhysicsPose.mBodyTransforms[0].mTranslation;
            entry->mKinematicRootLocalRotation
                = entry->mCurrentPhysicsPose.mBodyTransforms[0].mRotation;
            entry->mRagdoll->setSoftRoot(softRootSettings());
            entry->mRagdoll->setSoftRootAnchorLayer(Layers::VISUAL_ONLY);
            if (mPassiveRagdollProfile)
            {
                std::vector<bool> upper, torso, feet;
                // The masks must cover the rig as built. An equipped weapon
                // (drawn or sheathed) appends a body to the runtime profile
                // only; masks from the base profile were one short, and
                // applySoftRootWrench then fell back for every body: legs
                // counted as upper parts (their weight carried by the balance
                // force) and no foot ever grounded (no ground routing, air
                // catch always on). Armed walking in every direction had both
                // feet >9 units up 26-37% of the time against 0-1% unarmed,
                // stance feet 8.6 units up against 2.9, the swing foot 33-36
                // high against the clip's 21 and 45-52 ahead of the pelvis
                // against 28 ("steps too long", 2026-09-24 play test R3).
                // OPENMW_RAGDOLL_SOFT_ROOT_RIG_MASKS=0 restores the old masks.
                static const auto rigMasks_tuned = RagdollCore::tuned<bool>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_RIG_MASKS");
                    return !(text && std::atoi(text) == 0);
                });
                static const auto& rigMasks = rigMasks_tuned.get();
                const RagdollCore::RagdollProfile& maskProfile = rigMasks && entry->mRuntimeProfile
                    ? *entry->mRuntimeProfile
                    : *mPassiveRagdollProfile;
                for (const auto& body : maskProfile.mBodies)
                {
                    const std::string& name = body.mName;
                    const bool leg = name.find("thigh") != std::string::npos || name.find("calf") != std::string::npos
                        || name.find("foot") != std::string::npos;
                    upper.push_back(!leg);
                    // OPENMW_RAGDOLL_SOFT_ROOT_TORSO_CHAIN = 0: the balance torque
                    // turns the pelvis alone, the spine motors carry the chest to
                    // the animation's lean (test knob, 2026-09-28).
                    static const auto torsoChain_tuned = RagdollCore::tuned<bool>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_TORSO_CHAIN");
                        return !(text && std::atoi(text) == 0);
                    });
                    static const auto& torsoChain = torsoChain_tuned.get();
                    torso.push_back(name == "pelvis"
                        || (torsoChain && (name == "spine" || name == "spine1" || name == "spine2")));
                    feet.push_back(name.find("foot") != std::string::npos);
                }
                std::vector<JPH::BodyID> core;
                const auto* activeProf = entry->mRuntimeProfile ? entry->mRuntimeProfile.get() : mPassiveRagdollProfile.get();
                for (std::size_t i = 0; activeProf && i < activeProf->mBodies.size()
                     && i < entry->mRagdoll->getBodyCount(); ++i)
                {
                    const std::string& name = activeProf->mBodies[i].mName;
                    // Hands (fists), weapons (not ragdoll bodies) and the torso
                    // and head touch another fighter, so bodies cannot pass
                    // through each other; arms and legs do not (arms caught the
                    // other body's legs and tripped both at walking speed).
                    static const auto torsoContact_tuned = RagdollCore::tuned<bool>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TORSO_CONTACT");
                        return !(text && std::atoi(text) == 0);
                    });
                    static const auto& torsoContact = torsoContact_tuned.get();
                    const bool torsoPart = name == "pelvis" || name == "spine" || name == "spine1"
                        || name == "spine2" || name == "neck" || name == "head";
                    const bool fighting = name.find("hand") != std::string::npos || (torsoContact && torsoPart);
                    if (!fighting)
                        core.push_back(entry->mRagdoll->getBodyId(i));
                }
                std::sort(core.begin(), core.end());
                entry->mSoftRootCoreBodies = std::move(core);
                entry->mRagdoll->setSoftRootBodies(std::move(upper), std::move(torso), std::move(feet));
                // OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST = 1: the arms', weapon's and
                // shield's share of the soft-root force acts on the chest (spine2), not on
                // them. On the arms it is an upward field of several g that the shoulder
                // motor cannot hold down past ~20 deg: a hanging arm "falls up" to its
                // cone edge and stays ("T" arms, round 4 shoulder 2026-11-25). 0 = as today.
                static const auto armToChest_tuned = RagdollCore::tuned<bool>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST");
                    return text && std::atoi(text) != 0;
                });
                std::vector<int> forceTargets;
                if (armToChest_tuned.get())
                {
                    int chest = -1;
                    for (std::size_t i = 0; i < maskProfile.mBodies.size(); ++i)
                        if (maskProfile.mBodies[i].mName == "spine2")
                            chest = static_cast<int>(i);
                    for (const auto& body : maskProfile.mBodies)
                    {
                        const std::string& name = body.mName;
                        const bool arm = name.find("clavicle") != std::string::npos
                            || name.find("arm") != std::string::npos || name.find("hand") != std::string::npos
                            || name.rfind("equipped_", 0) == 0;
                        forceTargets.push_back(arm ? chest : -1);
                    }
                }
                entry->mRagdoll->setSoftRootForceTargets(std::move(forceTargets));
            }
            entry->mRagdoll->setRootKinematic(true);
            const JPH::RVec3 rootTarget = buildOptions.mRootPosition
                + JPH::RVec3(buildOptions.mRootRotation * *entry->mKinematicRootLocalOffset);
            mPhysicsSystem.GetBodyInterface().SetPositionAndRotation(
                entry->mRagdoll->getBodyId(0), rootTarget,
                (buildOptions.mRootRotation * *entry->mKinematicRootLocalRotation).Normalized(),
                JPH::EActivation::Activate);
        }
        entry->mPreviousPhysicsPose = entry->mCurrentPhysicsPose;
        entry->mPreviousSynchronizedActorPosition = entry->mSynchronizedActorPosition;
        if (entry->mModeTransitionDuration > 0.0f)
            entry->mRenderPose = entry->mTransitionSourcePose;
        else
        {
            entry->mRenderPose = entry->mCurrentPhysicsPose;
            entry->mModeTransitionFactor = 1.0f;
        }
        entry->mRenderPosePrepared = true;

        // Transaction commit: only switch off the ordinary actor collider after
        // the complete ragdoll has entered broadphase successfully. The
        // kinematic-root route keeps the capsule: gameplay owns locomotion and
        // needs the ordinary world collision for stairs, slopes and walls.
        // The layer matrix already keeps RAGDOLL from colliding with ACTOR.
        {
            const bool keepActorCapsule = powered
                && profile->mActiveController.mLocomotionRoute
                    == RagdollCore::LocomotionRoute::KinematicRoot;
            // Powered kinematic bodies keep only world collision (stairs,
            // slopes, walls); other actor capsules no longer block them, so
            // physical limbs own body-to-body contact.
            foundActor->second->enableCollisionBody(keepActorCapsule, false);
        }
        const bool inheritedAnimationMotion = entry->mInheritedAnimationMotion;
        const bool weaponCreated = entry->mWeapon.has_value();
        entry->refreshBodyLifecycle(0.0f);
        mPassiveRagdolls.emplace(ptr.mRef, std::move(entry));
        mPreparedRagdollWeapons.erase(ptr.mRef);
#ifdef OPENMW_RAGDOLL_DEV_API
        if (powered && OMW::FpsFixture::requestedRate())
            OMW::FpsFixture::armed = true;
#endif
        ++mPassiveRagdollsCreated;
        if (weaponCreated)
        {
            ++mWeaponBodiesCreated;
            ++mWeaponCallbacksArmed;
        }
        mPassiveRagdollMotionTransfers += inheritedAnimationMotion;
        mPendingRagdollImpacts.erase(ptr.mRef);
        if (!powered)
            enforcePassiveRagdollCap();
        return true;
    }


    bool PhysicsSystem::releaseWeapon(PassiveRagdollEntry& entry, PassiveRagdollWeaponReleaseReason reason)
    {
        // Even duplicate/failed primary release must never retain the off-hand.
        entry.clearNativeSupportGrip("primary-release");
        entry.dropMurderGrip(); // GRIP-05: a reversed weapon goes too
        if (!entry.mWeapon)
            return false;
        LiveWeaponAttachment& weapon = *entry.mWeapon;
        ++weapon.mReleaseRequests;
        if (!weapon.mAttached)
        {
            if (!entry.updateGraspCollisionFilters(false, true))
                entry.failPoweredControl(__LINE__);
            ++mWeaponDuplicateReleaseRequests;
            return false;
        }
        const std::optional<bool> released = entry.mRagdoll->releaseConstraint(weapon.mWeaponBody);
        if (!released || !*released)
        {
            entry.failPoweredControl(__LINE__);
            return false;
        }

        weapon.mAttached = false;
        entry.invalidateBalanceSnapshot("weapon-released");
        if (!entry.updateGraspCollisionFilters(false, true))
            entry.failPoweredControl(__LINE__);
        weapon.mReleaseReason = reason;
        weapon.mReleasedAtStep = mJoltStepSerial;
        ++weapon.mReleaseCount;
        ++mWeaponReleases;
        // Every release, with the grip joint's last measured impulses against
        // its break limits (a break is the only release the body does itself).
        Log(Debug::Info) << "RAGDOLL_WEAPON_RELEASE actor=" << entry.getPtr().getCellRef().getRefId()
                         << " weapon=" << weapon.mRecordId << " reason=" << weaponReleaseReasonName(reason)
                         << " linear=" << weapon.mLastLinearImpulse << "/" << weapon.mLinearBreakImpulse
                         << " angular=" << weapon.mLastAngularImpulse << "/" << weapon.mAngularBreakImpulse
                         << " step=" << mJoltStepSerial;
        if (weapon.mCallbackArmed)
        {
            weapon.mCallbackArmed = false;
            ++mWeaponCallbacksDisarmed;
        }
        entry.mRagdoll->setPoweredVelocitySolverSteps(0);
        entry.mWeaponFixtureYaw.reset();
        entry.mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
        entry.mNativeStrikeHeld = false;
        entry.mClickExtensionRemaining = 0;
        entry.mPunchCycle = {};
        entry.mSwingHandRotation.reset();
        entry.mSwing = {};
        entry.mSwingInput = {};
        entry.mSwingInputActive = false;
        entry.mPlayerStrikeAimDepth.reset();
        entry.mSwingRestOffset.reset();
        entry.mWeaponStrikeFilter.reset();
        entry.mContactDamage.reset();
        entry.mStrikeCooldown.reset();
        entry.mLeftFistCooldown.reset();
        entry.mRightFistCooldown.reset();
        entry.mLastFistHitStep = 0;
        entry.mLastFistHitTarget = 0;
        if (entry.mSwingMotorsActive && mPassiveRagdollProfile)
        {
            const auto& arm = entry.mSwingArmIsRight ? entry.mRightArm : entry.mLeftArm;
            if (arm)
                setArmSwingMotors(*entry.mRagdoll,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    *arm, mRagdollWeaponSwing, false);
        }
        entry.mSwingMotorsActive = false;
        if (mPassiveRagdollProfile)
        {
            const auto& profile = entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile;
            if (entry.mAnimationAttackMotors && entry.mRightArm)
            {
                setArmSwingMotors(*entry.mRagdoll, profile, *entry.mRightArm, mRagdollWeaponSwing, false);
                entry.restoreRestingShoulderLimits(profile, 1);
            }
            if (entry.mWeaponSupportActive && entry.mLeftArm)
            {
                setArmSwingMotors(*entry.mRagdoll, profile, *entry.mLeftArm, mRagdollWeaponSwing, false);
                entry.mLeftShoulderOpen = false;
                entry.restoreRestingShoulderLimits(profile, 0);
            }
        }
        entry.mAnimationAttackMotors = false;
        entry.mWeaponSupportActive = false;
        if (entry.mLeftArmTarget && entry.mLeftArmTarget->mWeaponSupport && !entry.mLeftArmTarget->mBrace)
            entry.mLeftArmTarget.reset();
        auto& request = entry.mSwingArmIsRight ? entry.mRightArmTarget : entry.mLeftArmTarget;
        if (request && !request->mBrace)
            request->mReleasing = true;
        return true;
    }

    void PhysicsSystem::erasePassiveRagdoll(
        const MWWorld::LiveCellRefBase* ref, PassiveRagdollWeaponReleaseReason reason)
    {
        const auto found = mPassiveRagdolls.find(ref);
        if (found == mPassiveRagdolls.end())
            return;
        if (found->second->mWeapon)
        {
            releaseWeapon(*found->second, reason);
            ++mWeaponBodiesDestroyed;
        }
        if (const auto recording = mPassiveRagdollReplays.find(ref); recording != mPassiveRagdollReplays.end())
            recording->second->mFailed = true;
        if (found->second->getPtr() == MWMechanics::getPlayer())
            RagdollCore::setRollCameraPov(0.0f, 0.0f, false);
        clearShoulderStepRing(found->second.get());
        found->second->invalidateBalanceSnapshot("actor-erased");
        mPassiveRagdolls.erase(found);
        ++mPassiveRagdollsRemoved;
    }

    void PhysicsSystem::removePassiveRagdoll(const MWWorld::Ptr& ptr)
    {
        // An explicit unpower also ends a swim suspension (the fallback
        // re-marks the actor right after its own call).
        mSwimSuspended.erase(ptr.mRef);
        mPendingRagdollImpacts.erase(ptr.mRef);
        mPassiveRagdollMotionHistory.erase(ptr.mRef);
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        erasePassiveRagdoll(ptr.mRef);
        if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
            actor->second->enableCollisionBody(true);
    }

    bool PhysicsSystem::hasPassiveRagdoll(const MWWorld::ConstPtr& ptr) const
    {
        return mPassiveRagdolls.contains(ptr.mRef);
    }

    void PhysicsSystem::updateStuckFallback()
    {
        // A stuck NPC walks on the vanilla capsule (user 10-30 playthrough:
        // "the guard that greets you right after Jiub wasnt able to climb the
        // stairs" - the chargen escort; SHIP-01's powered walker climbs those
        // stairs as fast as a vanilla one, so the stall was not reproduced):
        // a powered NPC whose movement is requested but whose actor stays
        // within `units` of one spot for `seconds` is unpowered, and powered
        // again once it has stood still for 6 s or walked 300 units on.
        // OPENMW_RAGDOLL_NPC_STUCK = "seconds, units" (0 = off).
        static const auto settings_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 3.0f, 20.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_STUCK"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        const auto& settings = settings_tuned.get();
        if (!(settings[0] > 0.0f))
            return;
        const double now
            = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        std::vector<MWWorld::Ptr> stuck;
        std::vector<MWWorld::Ptr> refalling;
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!entry->mPowered)
                continue;
            const MWWorld::Ptr ptr = entry->getPtr();
            if (ptr.isEmpty() || ptr == player || !ptr.getClass().isActor()
                || ptr.getClass().getCreatureStats(ptr).isDead()
                // A fighter pressing into its foe is not stuck.
                || ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat())
            {
                mStuckWatch.erase(ref);
                continue;
            }
            // K2_NPC_REFALL (registry): down again right after a get-up, again
            // and again (a steep cave slope): the vanilla capsule, until it
            // has walked on.
            {
                // K2_NPC_REFALL, settled (was a switch, "2,60").
                static constexpr std::array<float, 2> refall{ 2.0f, 60.0f };
                {
                    const std::uint64_t window = static_cast<std::uint64_t>(std::max(1.0f, refall[1]) * 60.0f);
                    unsigned recent = 0;
                    for (const std::uint64_t step : entry->mRefallSteps)
                        if (entry->mFixedSteps - step <= window)
                            ++recent;
                    if (recent >= static_cast<unsigned>(refall[0]))
                    {
                        refalling.push_back(ptr);
                        continue;
                    }
                }
            }
            // Its own walking request (the movement settings are cleared
            // by the character controller before this reads them).
            const osg::Vec3f request(
                entry->mRawTargetHorizontalVelocity.GetX(), entry->mRawTargetHorizontalVelocity.GetY(), 0.0f);
            if (request.length() < 20.0f)
            {
                mStuckWatch.erase(ref);
                continue;
            }
            const osg::Vec3f position = ptr.getRefData().getPosition().asVec3();
            auto found = mStuckWatch.find(ref);
            if (found == mStuckWatch.end() || (position - found->second.mAnchor).length() > settings[1])
            {
                mStuckWatch[ref] = { position, now };
                continue;
            }
            if (now - found->second.mSince >= settings[0])
                stuck.push_back(ptr);
        }
        for (const MWWorld::Ptr& ptr : stuck)
        {
            Log(Debug::Info) << "RAGDOLL_NPC_STUCK actor=" << ptr.getCellRef().getRefId() << " vanilla=1";
            mStuckWatch.erase(ptr.mRef);
            removePassiveRagdoll(ptr);
            mStuckSuspended[ptr.mRef] = { ptr.getRefData().getPosition().asVec3(), -1.0,
                ptr.getRefData().getPosition().asVec3() };
            if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                actor->second->enableCollisionBody(true);
        }
        for (const MWWorld::Ptr& ptr : refalling)
        {
            Log(Debug::Info) << "RAGDOLL_NPC_REFALL actor=" << ptr.getCellRef().getRefId() << " vanilla=1";
            mStuckWatch.erase(ptr.mRef);
            removePassiveRagdoll(ptr);
            StuckWatch watch{ ptr.getRefData().getPosition().asVec3(), -1.0, ptr.getRefData().getPosition().asVec3() };
            watch.mWalkOnOnly = true;
            mStuckSuspended[ptr.mRef] = watch;
            if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                actor->second->enableCollisionBody(true);
        }
        for (auto it = mStuckSuspended.begin(); it != mStuckSuspended.end();)
        {
            const auto actor = mActors.find(it->first);
            if (actor == mActors.end())
            {
                it = mStuckSuspended.erase(it);
                continue;
            }
            const MWWorld::Ptr ptr = actor->second->getPtr();
            if (ptr.isEmpty() || ptr.getClass().getCreatureStats(ptr).isDead())
            {
                it = mStuckSuspended.erase(it);
                continue;
            }
            // Standing still: the actor has not moved 5 units since mSince
            // (the last place is kept in mLast).
            const osg::Vec3f position = ptr.getRefData().getPosition().asVec3();
            if (it->second.mSince < 0.0 || (position - it->second.mLast).length() > 5.0f)
            {
                it->second.mLast = position;
                it->second.mSince = now;
            }
            const bool walkedOn = (position - it->second.mAnchor).length() >= 300.0f;
            // A body that kept falling where it stood comes back only once it
            // has left the spot.
            const bool settled = !it->second.mWalkOnOnly && now - it->second.mSince >= 6.0;
            const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            if ((walkedOn || settled) && animation != nullptr && animation->getSkeleton() != nullptr
                && addPoweredRagdoll(ptr, *animation->getSkeleton()))
            {
                Log(Debug::Info) << "RAGDOLL_NPC_STUCK actor=" << ptr.getCellRef().getRefId() << " powered=1";
                it = mStuckSuspended.erase(it);
                continue;
            }
            ++it;
        }
    }

    void PhysicsSystem::updateSwimFallback()
    {
        // Phase C physical swimming: keep the powered body alive in water with
        // horizontal prone pitch, buoyant stability, flutter kicks, and arm
        // strokes (OPENMW_RAGDOLL_PHYSICAL_SWIM=1, default ON). Setting
        // OPENMW_RAGDOLL_PHYSICAL_SWIM=0 restores the legacy vanilla swim fallback.
        static const auto physicalSwim_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYSICAL_SWIM");
            return !(text && std::atoi(text) == 0);
        });
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWIM_FALLBACK");
            return !(text && std::atoi(text) == 0);
        });
        const bool legacySuspend = enabled_tuned.get() && !physicalSwim_tuned.get();
        MWBase::World* world = MWBase::Environment::get().getWorld();
        std::vector<MWWorld::Ptr> suspend;
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!legacySuspend)
                break;
            if (!entry->mPowered)
                continue;
            const MWWorld::Ptr ptr = entry->getPtr();
            if (!ptr.isEmpty() && ptr.getClass().isActor() && world->isSwimming(ptr))
                suspend.push_back(ptr);
        }
        for (const MWWorld::Ptr& ptr : suspend)
        {
            Log(Debug::Info) << "RAGDOLL_SWIM_SUSPEND actor=" << ptr.getCellRef().getRefId();
            removePassiveRagdoll(ptr);
            mSwimSuspended[ptr.mRef] = -1.0;
        }
        // Called once per frame, so dry time is wall-clock seconds.
        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        for (auto it = mSwimSuspended.begin(); it != mSwimSuspended.end();)
        {
            const auto actor = mActors.find(it->first);
            if (actor == mActors.end())
            {
                it = mSwimSuspended.erase(it);
                continue;
            }
            const MWWorld::Ptr ptr = actor->second->getPtr();
            if (ptr.isEmpty() || ptr.getClass().getCreatureStats(ptr).isDead())
            {
                it = mSwimSuspended.erase(it);
                continue;
            }
            const bool dry = !world->isSwimming(ptr) && (world->isOnGround(ptr) || world->isFlying(ptr));
            if (!dry)
                it->second = -1.0;
            else if (it->second < 0.0)
                it->second = now;
            const MWRender::Animation* animation = world->getAnimation(ptr);
            if (it->second >= 0.0 && now - it->second >= 0.25 && animation != nullptr && animation->getSkeleton() != nullptr
                && addPoweredRagdoll(ptr, *animation->getSkeleton()))
            {
                Log(Debug::Info) << "RAGDOLL_SWIM_RESUME actor=" << ptr.getCellRef().getRefId();
                it = mSwimSuspended.erase(it);
                continue;
            }
            ++it;
        }
    }

    bool PhysicsSystem::playerOnChargenShip()
    {
        // The player's body and the NPC bodies wait until the player is off
        // the prison ship (user 11-01: "turn on the ragdoll bodies until after
        // the player leaves the boat"; the hold's 40 deg ramp and the chargen
        // escort, RAMP-01). On the ship = character creation running and the
        // player in its hold, or standing on the ship, its plank or the
        // chargen props on the deck (the exterior's "chargen boat",
        // "chargen_plank", "CharGen..." references). Airborne keeps the last
        // answer. Bodies already powered stay. OPENMW_RAGDOLL_BOAT_START=0 = off.
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BOAT_START");
            return !(text && std::atoi(text) == 0);
        });
        if (!enabled_tuned.get())
            return false;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty() || player.getCell() == nullptr
            || world->getGlobalFloat(MWWorld::Globals::sCharGenState) == -1)
            return mOnChargenShip = false;
        if (!player.getCell()->isExterior())
            return mOnChargenShip
                = Misc::StringUtils::ciEqual(player.getCell()->getCell()->getNameId(), "Imperial Prison Ship");
        const auto actor = mActors.find(player.mRef);
        if (actor == mActors.end() || !actor->second->getOnGround())
            return mOnChargenShip;
        const MWWorld::Ptr standingOn = actor->second->getStandingOnPtr();
        mOnChargenShip = !standingOn.isEmpty()
            && (standingOn.getCellRef().getRefId().startsWith("chargen")
                || standingOn.getCellRef().getRefId().startsWith("ex_de_ship"));
        return mOnChargenShip;
    }

    void PhysicsSystem::updatePoweredRagdollPopulation()
    {
        updateSwimFallback();
        updateStuckFallback();
        const bool onShip = playerOnChargenShip();
        {
            static bool logged = false;
            if (onShip != logged)
                Log(Debug::Info) << "RAGDOLL_BOAT_START waiting=" << onShip;
            logged = onShip;
        }
        // The player's physical body without the development scripts (Beta
        // package): OPENMW_RAGDOLL_POWER_PLAYER=1 powers a living, dry player
        // whenever it is not powered (load, death and resurrection included;
        // swimming has its own fallback). Tried twice a second.
        static const auto powerPlayer_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_POWER_PLAYER");
            return text && std::atoi(text) != 0;
        });
        static const auto& powerPlayer = powerPlayer_tuned.get();
        if (powerPlayer && !onShip && getPassiveRagdollProfile())
        {
            static std::uint32_t playerTries = 0;
            const MWWorld::Ptr self = MWMechanics::getPlayer();
            if (!self.isEmpty() && ++playerTries % 30 == 0 && !mPassiveRagdolls.contains(self.mRef)
                && !mSwimSuspended.contains(self.mRef) && !self.getClass().getCreatureStats(self).isDead()
                && !MWBase::Environment::get().getWorld()->isSwimming(self))
            {
                const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(self);
                if (animation != nullptr && animation->getSkeleton() != nullptr
                    && addPoweredRagdoll(self, *animation->getSkeleton()))
                    Log(Debug::Info) << "RAGDOLL_POWER_PLAYER powered";
            }
        }
        // A stranded body (user 10-30 bookmark "I fell down and I cant get
        // up", right after the Smuggler Den door into Ashinabi: the body was
        // rebuilt, lay 40 units under the floor the player stood on, and the
        // player walked 180 units away from it for 20 s). When the player's
        // body has been more than `far` units from the player (flat), or
        // `below` units under its feet, for `seconds`, it is dropped and
        // powered again where the player stands (the door's resume).
        // OPENMW_RAGDOLL_STRANDED = "far, below, seconds" (0 = off).
        static const auto stranded_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 150.0f, 60.0f, 2.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STRANDED"))
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            return value;
        });
        // A powered body with no controller is stranded too (user 11-03
        // bookmark 1, "I was downed and im stuck on the floor": a weapon-ready
        // rebuild built the body from a pose with the feet 21-26 units off the
        // floor, the root was let go on its first frame, the controller never
        // ran, and the body lay on the floor for 22 s until the player had
        // walked 150 units away). OPENMW_RAGDOLL_STRANDED_UNDRIVEN=0 = only
        // the distance rule.
        static const auto undrivenRule_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STRANDED_UNDRIVEN");
            return !text || std::atoi(text) != 0;
        });
        if (const auto& stranded = stranded_tuned.get(); stranded[0] > 0.0f)
        {
            const MWWorld::Ptr self = MWMechanics::getPlayer();
            const auto found = self.isEmpty() ? mPassiveRagdolls.end() : mPassiveRagdolls.find(self.mRef);
            bool apart = false;
            bool undriven = false;
            if (found != mPassiveRagdolls.end() && found->second->mRagdoll
                && found->second->mRagdoll->getBodyCount() > 0 && !self.getClass().getCreatureStats(self).isDead())
            {
                const osg::Vec3f body = Misc::Convert::toOsg(
                    mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(found->second->mRagdoll->getBodyId(0)));
                const osg::Vec3f actor = self.getRefData().getPosition().asVec3();
                undriven = undrivenRule_tuned.get() && found->second->mPowered && !found->second->mControllerOutput
                    && !found->second->mRagdoll->isRootKinematic();
                apart = osg::Vec2f(body.x() - actor.x(), body.y() - actor.y()).length() > stranded[0]
                    || body.z() < actor.z() - stranded[1] || undriven;
                // Not in a jump's flight: a cell load hitch in an Icarian
                // Flight jump (ICARIAN-01 acro 1000, 5000 u/s) left the body
                // 300-575 units behind for 2 s while it caught up, and the
                // rig was dropped mid-air.
                if ((found->second->mJumpCommanded > 0.0f && found->second->mJumpAirborne)
                    || MWBase::Environment::get().getWorld()->isFlying(self)
                    || found->second->isPhysicalSwimming())
                    apart = false;
            }
            const double now
                = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            if (!apart)
                mStrandedSince = -1.0;
            else if (mStrandedSince < 0.0)
                mStrandedSince = now;
            else if (now - mStrandedSince >= stranded[2])
            {
                Log(Debug::Info) << "RAGDOLL_STRANDED actor=player powered=" << found->second->mPowered
                                 << " undriven=" << undriven << " fault=" << found->second->mPoweredControlFailureLine
                                 << " repower=1";
                mStrandedSince = -1.0;
                removePassiveRagdoll(self);
                mSwimSuspended[self.mRef] = -1.0;
                if (const auto actor = mActors.find(self.mRef); actor != mActors.end())
                    actor->second->enableCollisionBody(true);
            }
        }
        // OPENMW_RAGDOLL_K2_FIRM_RISE: bounded rescue to the last firm standing
        // spot after three failed get-ups with no new blow (player and NPCs).
        {
            struct RescueRequest
            {
                MWWorld::Ptr mPtr;
                osg::Vec3f mTo;
                unsigned mFailedGetUps = 0;
            };
            std::vector<RescueRequest> rescues;
            MWBase::World* world = MWBase::Environment::get().getWorld();
            for (const auto& [ref, entry] : mPassiveRagdolls)
            {
                const MWWorld::Ptr ptr = entry->getPtr();
                if (entry->mFirmRiseFirmUpdated)
                {
                    entry->mFirmRiseFirmUpdated = false;
                    if (!ptr.isEmpty() && ptr.isInCell() && entry->mFirmRise.mLastFirmPosition)
                    {
                        const MWWorld::CellStore* cell = entry->mFirmRiseCell ? entry->mFirmRiseCell : ptr.getCell();
                        mFirmSpots[ref] = FirmSpot{
                            Misc::Convert::toOsg(*entry->mFirmRise.mLastFirmPosition),
                            cell,
                            cell != nullptr && cell->isExterior(),
                            0
                        };
                    }
                }
                if (!entry->mFirmRiseRescueTarget)
                    continue;
                const osg::Vec3f target = Misc::Convert::toOsg(*entry->mFirmRiseRescueTarget);
                const unsigned failedGetUps = entry->mFirmRiseRescueCount;
                entry->mFirmRiseRescueTarget.reset();
                entry->mFirmRiseRescueCount = 0;
                if (!entry->mPowered || entry->mDying || ptr.isEmpty() || !ptr.isInCell() || !ptr.getClass().isActor()
                    || ptr.getClass().getCreatureStats(ptr).isDead())
                    continue;
                if ((entry->mJumpCommanded > 0.0f && entry->mJumpAirborne)
                    || world->isFlying(ptr) || entry->isPhysicalSwimming() || world->isSwimming(ptr))
                    continue;
                const auto spot = mFirmSpots.find(ref);
                if (spot == mFirmSpots.end())
                    continue;
                const MWWorld::CellStore* cell = ptr.getCell();
                const bool sameWorld = spot->second.mIsExterior ? cell->isExterior() : (cell == spot->second.mCell);
                if (!sameWorld || spot->second.mRescueStreak >= 3)
                    continue;
                const osg::Vec3f cur = ptr.getRefData().getPosition().asVec3();
                if (spot->second.mIsExterior && (cur - target).length() > 4096.0f)
                    continue;
                rescues.push_back(RescueRequest{ ptr, target, failedGetUps });
            }
            for (const RescueRequest& r : rescues)
            {
                const osg::Vec3f from = r.mPtr.getRefData().getPosition().asVec3();
                Log(Debug::Info) << "RAGDOLL_RESCUE actor=" << r.mPtr.getCellRef().getRefId()
                                 << " failed_getups=" << r.mFailedGetUps
                                 << " from=" << from.x() << ',' << from.y() << ',' << from.z()
                                 << " to=" << r.mTo.x() << ',' << r.mTo.y() << ',' << r.mTo.z();
                const MWWorld::LiveCellRefBase* oldRef = r.mPtr.mRef;
                removePassiveRagdoll(r.mPtr);
                const MWWorld::Ptr moved = world->moveObject(r.mPtr, r.mTo, true, false);
                if (!moved.isEmpty())
                {
                    if (const auto actor = mActors.find(moved.mRef); actor != mActors.end())
                    {
                        actor->second->enableCollisionBody(true);
                        actor->second->setInertialForce(osg::Vec3f(0.0f, 0.0f, 0.0f));
                    }
                    mSwimSuspended[moved.mRef] = -1.0;
                    if (moved.mRef != oldRef)
                    {
                        if (const auto it = mFirmSpots.find(oldRef); it != mFirmSpots.end())
                        {
                            FirmSpot carried = it->second;
                            mFirmSpots.erase(it);
                            mFirmSpots[moved.mRef] = carried;
                        }
                    }
                    if (const auto it = mFirmSpots.find(moved.mRef); it != mFirmSpots.end())
                        ++it->second.mRescueStreak;
                }
            }
        }
        // BUILD_FRAMES: a body built mid-stride before its skeleton's
        // standing pose was known is rebuilt once the actor has stood still
        // on the ground for a second and that pose is known (through the
        // swim fallback's resume, which powers it again where it stands).
        {
            const double now
                = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            std::vector<MWWorld::Ptr> reframe;
            std::vector<MWWorld::Ptr> failing;
            for (const auto& [ref, entry] : mPassiveRagdolls)
            {
                if (entry->mPowered && !entry->mDying && entry->mLegsFailing && !entry->isPhysicalSwimming())
                {
                    failing.push_back(entry->getPtr());
                    continue;
                }
                if (!entry->mPowered || entry->mDying || entry->mFramesFromStanding || entry->mFrameKey.empty())
                    continue;
                const MWWorld::Ptr ptr = entry->getPtr();
                const auto actor = mActors.find(ref);
                const bool still = !ptr.isEmpty() && ptr.getClass().isActor()
                    && !ptr.getClass().getCreatureStats(ptr).isDead() && actor != mActors.end()
                    && actor->second->getOnGround() && actor->second->getQueuedVelocity().length2() < 1.0f
                    && mStandingFrameSkeletons.contains(entry->mFrameKey)
                    // ... and not in a fight: the rebuild drops the weapon and
                    // the swing (R3 11-25, DEF-01 2 of 2: the player's body
                    // rebuilt 1 s into its swing, released the warhammer for
                    // cleanup and never struck the guard). Waits for 1 s idle.
                    && !(reframeIdleOnly() && (entry->mSwing.mSwinging || entry->mSwingInput.mHeld
                        || entry->mAiStrikeActive || entry->mGuardActive));
                if (!still)
                    entry->mReframeSince = -1.0;
                else if (entry->mReframeSince < 0.0)
                    entry->mReframeSince = now;
                else if (now - entry->mReframeSince >= 1.0)
                    reframe.push_back(ptr);
            }
            for (const MWWorld::Ptr& ptr : reframe)
            {
                Log(Debug::Info) << "RAGDOLL_BUILD_FRAMES rebuild actor=" << ptr.getCellRef().getRefId();
                removePassiveRagdoll(ptr);
                mSwimSuspended[ptr.mRef] = -1.0;
                if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                    actor->second->enableCollisionBody(true);
            }
            // LEGS_HEALTH (PassiveRagdollEntry::checkLegsHealth): rebuilt where
            // it stands; failing again within 20 s, 3 s on the default
            // animation first (the swim resume waits until `now` + 2.5).
            for (const MWWorld::Ptr& ptr : failing)
            {
                if (ptr.isEmpty())
                    continue;
                const auto last = mLegsHealthRebuilt.find(ptr.mRef);
                const bool again = last != mLegsHealthRebuilt.end() && now - last->second < 20.0;
                Log(Debug::Info) << "RAGDOLL_LEGS_HEALTH rebuild actor=" << ptr.getCellRef().getRefId()
                                 << " fallback=" << again;
                mLegsHealthRebuilt[ptr.mRef] = now;
                removePassiveRagdoll(ptr);
                mSwimSuspended[ptr.mRef] = again ? now + 2.5 : -1.0;
                if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                    actor->second->enableCollisionBody(true);
            }
        }
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            // "0" turns it off (the shipped ragdoll.cfg sets it; the lifecycle
            // tests need living NPCs without a ragdoll).
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_POWER_NPCS");
            return text != nullptr && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        // Loads the profile on first use: without the development scripts
        // nothing else did, and no NPC was ever powered (Beta package smoke).
        if (!enabled || onShip || !getPassiveRagdollProfile())
            return;
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty())
            return;
        const osg::Vec3f playerPosition = player.getRefData().getPosition().asVec3();
        // Which NPCs have bodies: ragdollcore npcpopulation (OPENMW_RAGDOLL_NPC_BODIES,
        // count and radius, live from the options page). The player's body is not counted.
        static const auto limits_tuned
            = RagdollCore::tuned<RagdollCore::NpcPopulationLimits>([] { return RagdollCore::npcPopulationLimits(); });
        const RagdollCore::NpcPopulationLimits& limits = limits_tuned.get();
        std::vector<MWWorld::Ptr> ptrs;
        std::vector<RagdollCore::NpcPopulationCandidate> candidates;
        const auto distanceTo = [&](const MWWorld::Ptr& ptr) {
            return (ptr.getRefData().getPosition().asVec3() - playerPosition).length();
        };
        const auto isCombatPriority = [](const MWWorld::Ptr& ptr, const PassiveRagdollEntry* entry) {
            if (entry && entry->currentBodyLifecycle().mIsReacting)
                return true;
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return false;
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            return stats.getAiSequence().isInCombat()
                || stats.getDrawState() != MWMechanics::DrawState::Nothing;
        };
        // Drop expired snipe promotions so far-away survivors release normally once settled.
        const double snipeNow
            = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        std::erase_if(mSnipePromoted, [&](const auto& item) {
            if (snipeNow >= item.second)
                return true;
            const auto found = mPassiveRagdolls.find(item.first);
            return found == mPassiveRagdolls.end() || !found->second->mPowered;
        });
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!entry->mPowered)
                continue;
            const MWWorld::Ptr& ptr = entry->getPtr();
            if (ptr == player)
                continue;
            RagdollCore::NpcPopulationCandidate candidate;
            candidate.mId = ptrs.size();
            candidate.mPowered = true;
            // A physical death in progress (DEATH_PHYSICAL) or an active
            // long-range snipe keeps its body regardless of population radius.
            if (ptr.isEmpty() || entry->mDying || mSnipePromoted.contains(ref))
                candidate.mHeld = true;
            else
            {
                candidate.mEligible = ptr.getClass().isActor() && !ptr.getClass().getCreatureStats(ptr).isDead();
                candidate.mDistance = distanceTo(ptr);
                candidate.mPinned = mPinnedBodies.contains(ref);
                candidate.mPriority = isCombatPriority(ptr, entry.get());
            }
            ptrs.push_back(ptr);
            candidates.push_back(candidate);
        }
        // Forget pinned bodies that are gone (death, swim, released).
        std::erase_if(mPinnedBodies, [&](const MWWorld::LiveCellRefBase* ref) {
            const auto found = mPassiveRagdolls.find(ref);
            return found == mPassiveRagdolls.end() || !found->second->mPowered;
        });
        for (const auto& [ref, actor] : mActors)
        {
            const MWWorld::Ptr ptr = actor->getPtr();
            if (ptr.isEmpty() || ptr == player || mPassiveRagdolls.contains(ptr.mRef)
                || !PassiveRagdollEntry::kineticHumanoid(ptr))
                continue;
            if (mSwimSuspended.contains(ptr.mRef) || mStuckSuspended.contains(ptr.mRef)
                || mFailedPoweredSkeletons.contains(ptr.mRef)
                || ptr.getClass().getCreatureStats(ptr).isDead()
                || MWBase::Environment::get().getWorld()->isSwimming(ptr))
                continue;
            const float distance = distanceTo(ptr);
            if (distance > limits.mAcquireRadius)
                continue;
            RagdollCore::NpcPopulationCandidate candidate;
            candidate.mId = ptrs.size();
            candidate.mDistance = distance;
            candidate.mPriority = isCombatPriority(ptr, nullptr);
            ptrs.push_back(ptr);
            candidates.push_back(candidate);
        }
        const RagdollCore::NpcPopulationPlan plan = RagdollCore::planNpcPopulation(candidates, limits);
        for (const std::size_t id : plan.mRelease)
            removePassiveRagdoll(ptrs[id]);
        std::size_t powered = 0;
        for (const std::size_t id : plan.mAcquire)
        {
            if (powered >= plan.mFreeSlots)
                break;
            const MWWorld::Ptr& ptr = ptrs[id];
            const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            if (animation == nullptr || animation->getSkeleton() == nullptr)
                continue;
            if (addPoweredRagdoll(ptr, *animation->getSkeleton()))
                ++powered;
            else
                mFailedPoweredSkeletons.insert(ptr.mRef);
        }
    }

    void PhysicsSystem::pinPoweredRagdoll(const MWWorld::Ptr& ptr)
    {
        if (!ptr.isEmpty())
            mPinnedBodies.insert(ptr.mRef);
    }

    PassiveRagdollEntry* PhysicsSystem::ensureSnipeRagdoll(const MWWorld::ConstPtr& target)
    {
        if (target.isEmpty())
            return nullptr;
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (const auto found = mPassiveRagdolls.find(target.mRef); found != mPassiveRagdolls.end())
        {
            if (mSnipePromoted.contains(target.mRef))
                mSnipePromoted[target.mRef] = now + 6.0;
            return found->second.get();
        }
        if (target == MWMechanics::getPlayer() || !getPassiveRagdollProfile())
            return nullptr;
        const auto actorIt = mActors.find(target.mRef);
        if (actorIt == mActors.end())
            return nullptr;
        const MWWorld::Ptr mutablePtr = actorIt->second->getPtr();
        if (mutablePtr.isEmpty() || !PassiveRagdollEntry::kineticHumanoid(mutablePtr))
            return nullptr;
        if (!mutablePtr.getClass().isActor() || mutablePtr.getClass().getCreatureStats(mutablePtr).isDead())
            return nullptr;
        if (mSwimSuspended.contains(mutablePtr.mRef) || MWBase::Environment::get().getWorld()->isSwimming(mutablePtr))
            return nullptr;
        const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(mutablePtr);
        if (animation == nullptr || animation->getSkeleton() == nullptr)
            return nullptr;
        if (!addPoweredRagdoll(mutablePtr, *animation->getSkeleton()))
            return nullptr;
        mSnipePromoted[target.mRef] = now + 6.0;
        Log(Debug::Info) << "RAGDOLL_SNIPE_PROMOTE actor=" << mutablePtr.getCellRef().getRefId();
        const auto created = mPassiveRagdolls.find(target.mRef);
        return created != mPassiveRagdolls.end() ? created->second.get() : nullptr;
    }


    void PhysicsSystem::stepDeathLimits(float dt)
    {
        const float seconds = deathLimitSeconds();
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            if (entry->mDeathLimits.empty() || !entry->mRagdoll)
                continue;
            entry->mDeathLimitsTime += dt;
            const float progress = seconds > 0.0f ? entry->mDeathLimitsTime / seconds : 1.0f;
            for (const RagdollCore::DeathLimit& limit : entry->mDeathLimits)
                entry->mRagdoll->setJointRange(
                    limit.mBody, RagdollCore::deathRangeEased(limit.mAuthored, limit.mOpened, progress));
            if (progress >= 1.0f)
                entry->mDeathLimits.clear();
        }
    }

    void PhysicsSystem::stepDeathDrag(float dt)
    {
        // The rate only (deathMotionSettings; the carry's share is not read).
        const float rate = deathMotionSettings({ 0.0f, 0.0f }).mDragRate;
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            if (entry->mPowered || !entry->mRagdoll)
                continue;
            // Residual post-fall anatomical joint damping from non-CNS deaths:
            // slows limb whip naturally during settling and decays strictly to 0.0f
            // (mMotorsOff = true) once settled so corpses always sleep cleanly in Jolt.
            if (entry->mFatalCollapsePlan && !entry->mCorpseTone.mMotorsOff)
            {
                const auto& masses = entry->mRagdoll->getBodyMasses();
                JPH::Vec3 mom = JPH::Vec3::sZero();
                float totMass = 0.0f;
                for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount() && i < masses.size(); ++i)
                {
                    mom += bodies.GetLinearVelocity(entry->mRagdoll->getBodyId(i)) * masses[i];
                    totMass += masses[i];
                }
                const float comSpeed = totMass > 0.0f ? (mom / totMass).Length() : 0.0f;
                const auto tone = RagdollCore::stepCorpseTone(entry->mCorpseTone, *entry->mFatalCollapsePlan, comSpeed, dt);
                if (!tone.mMotorsOff && tone.mAngularDampingRate > 1e-3f)
                {
                    const float damp = std::exp(-tone.mAngularDampingRate * dt);
                    for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
                    {
                        const JPH::BodyID id = entry->mRagdoll->getBodyId(i);
                        if (bodies.IsActive(id))
                            bodies.SetAngularVelocity(id, bodies.GetAngularVelocity(id) * damp);
                    }
                }
            }
            if (entry->mDeathDragSteps <= 0)
                continue;
            --entry->mDeathDragSteps;
            const auto& masses = entry->mRagdoll->getBodyMasses();
            JPH::Vec3 momentum = JPH::Vec3::sZero();
            float mass = 0.0f;
            for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount() && i < masses.size(); ++i)
            {
                momentum += bodies.GetLinearVelocity(entry->mRagdoll->getBodyId(i)) * masses[i];
                mass += masses[i];
            }
            if (!(mass > 0.0f))
                continue;
            const JPH::Vec3 drain = RagdollCore::deathDragDrain(momentum / mass, rate, dt);
            for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
            {
                const JPH::BodyID id = entry->mRagdoll->getBodyId(i);
                bodies.SetLinearVelocity(id, bodies.GetLinearVelocity(id) - drain);
            }
        }
    }


    void PhysicsSystem::enforcePassiveRagdollCap()
    {
        const std::size_t cap = static_cast<std::size_t>(std::max(0, Settings::game().mPassiveRagdollCap.get()));
        // The duel puppet is unpowered but no corpse.
        const auto passiveCount = [&] {
            return static_cast<std::size_t>(std::count_if(mPassiveRagdolls.begin(), mPassiveRagdolls.end(),
                [&](const auto& item) { return !item.second->mPowered && !isNetPuppetEntry(*item.second); }));
        };
        while (passiveCount() > cap)
        {
            auto candidate = mPassiveRagdolls.end();
            for (auto it = mPassiveRagdolls.begin(); it != mPassiveRagdolls.end(); ++it)
            {
                if (it->second->mPowered || isNetPuppetEntry(*it->second))
                    continue;
                if (candidate == mPassiveRagdolls.end()
                    || (candidate->second->mRagdoll->isActive() && !it->second->mRagdoll->isActive())
                    || (candidate->second->mRagdoll->isActive() == it->second->mRagdoll->isActive()
                        && it->second->mSerial < candidate->second->mSerial))
                    candidate = it;
            }
            ++mPassiveRagdollsEvicted;
            erasePassiveRagdoll(candidate->first);
        }
    }

}
