// Ragdoll state/balance/HUD telemetry queries, manual grab, weapon grip/blade
// inspection, and replay recording.

#include "ragdollentryincludes.hpp"
#include <ragdollcore/secondwind.hpp>

using namespace JPH;

namespace MWPhysics
{
    void PhysicsSystem::updatePassiveRagdolls()
    {
        updateNpcShoves();
        // Scene changes asked for from other threads (clearRegionDamage).
        for (auto& [_, entry] : mPassiveRagdolls)
            entry->applyPendingTintClear();
        // K2_WOUND_HEAL (registry): each body's limb damage follows its
        // health. The marks follow it by the same rule in
        // NpcAnimation::healWounds.
        {
            // K2_WOUND_HEAL, settled (was a switch).
            static const RagdollCore::WoundHealSettings settings = RagdollCore::parseWoundHealSettings("1,1");
            const MWWorld::TimeStamp stamp = MWBase::Environment::get().getWorld()->getTimeStamp();
            const double hours = stamp.getDay() * 24.0 + stamp.getHour();
            std::vector<std::pair<PassiveRagdollEntry*, float>> healed;
            for (auto& [_, entry] : mPassiveRagdolls)
            {
                const MWWorld::Ptr ptr = entry->getPtr();
                if (ptr.isEmpty() || !ptr.getClass().isActor())
                    continue;
                const auto& health = ptr.getClass().getCreatureStats(ptr).getHealth();
                const float share = RagdollCore::woundHealShare(
                    entry->mWoundHeal, health.getCurrent(), health.getModified(), hours, settings);
                if (share > 0.0f)
                    healed.emplace_back(entry.get(), share);
            }
            if (!healed.empty())
            {
                std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                for (const auto& [entry, share] : healed)
                    entry->healRegionDamage(share);
            }
        }
        // Gore (stage 6): bursts queued by the hit receipts, and bleeding.
        if (goreSettings()[0] > 0.0f)
        {
            static auto lastBleed = std::chrono::steady_clock::now();
            const auto now = std::chrono::steady_clock::now();
            const float elapsed
                = std::clamp(std::chrono::duration<float>(now - lastBleed).count(), 0.0f, 0.1f);
            lastBleed = now;
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            for (auto& [_, entry] : mPassiveRagdolls)
            {
                const MWWorld::Ptr ptr = entry->getPtr();
                if (ptr.isEmpty())
                {
                    entry->mPendingBlood.clear();
                    entry->mBleeds.clear();
                    continue;
                }
                for (const auto& burst : entry->mPendingBlood)
                    spawnRagdollBlood(ptr, Misc::Convert::toOsg(burst.mPoint), burst.mScale);
                entry->mPendingBlood.clear();
                const bool dead = ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).isDead();
                float bled = 0.0f;
                for (auto& bleed : entry->mBleeds)
                {
                    bleed.mRemaining -= elapsed;
                    bleed.mNextDrop -= elapsed;
                    if (!dead)
                        bled += goreSettings()[3] * bleed.mSeverity * elapsed;
                    if (bleed.mNextDrop <= 0.0f && bleed.mBody < entry->mRagdoll->getBodyCount())
                    {
                        bleed.mNextDrop = 0.5f;
                        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                        const JPH::BodyID id = entry->mRagdoll->getBodyId(bleed.mBody);
                        const JPH::RVec3 at = bodies.GetCenterOfMassPosition(id) + bodies.GetRotation(id) * bleed.mLocalPoint;
                        spawnRagdollBlood(ptr, Misc::Convert::toOsg(at), 0.45f * goreSettings()[0]);
                    }
                }
                std::erase_if(entry->mBleeds, [](const auto& bleed) { return bleed.mRemaining <= 0.0f; });
                if (bled > 0.0f && ptr.getClass().isActor())
                {
                    auto& stats = ptr.getClass().getCreatureStats(ptr);
                    MWMechanics::DynamicStat<float> health = stats.getHealth();
                    if (health.getCurrent() > 1.0f)
                    {
                        health.setCurrent(std::max(1.0f, health.getCurrent() - bled));
                        stats.setHealth(health);
                    }
                }
            }
        }
        updatePoweredRagdollPopulation();
        updateAutoDuel();
        updatePoweredAiStrikes();
        const float interpolationFactor = std::clamp(mTimeAccumJolt / mPhysicsDt, 0.0f, 1.0f);
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            static const auto renderTrace_tuned = RagdollCore::tuned<bool>(
                [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_RENDER_TRACE") != nullptr; });
            const bool renderTrace = renderTrace_tuned.get();
            for (auto& [_, entry] : mPassiveRagdolls)
            {
                // Skip redundant interpolation & rebase work for settled sleeping passive corpses.
                if (!entry->mPowered && entry->mRagdoll && !entry->mRagdoll->isActive() && entry->mRenderPosePrepared)
                    continue;
                entry->mRenderPosePrepared = entry->mCurrentPhysicsPoseCaptured
                    && RagdollCore::interpolateRagdollPoses(entry->mPreviousPhysicsPose, entry->mCurrentPhysicsPose,
                        interpolationFactor, entry->mInterpolatedPhysicsPose);
                if (!entry->mRenderPosePrepared)
                    continue;

                entry->mModeTransitionFactor = entry->mModeTransitionDuration > 0.0f
                    ? std::clamp(entry->mModeTransitionElapsed / entry->mModeTransitionDuration, 0.0f, 1.0f)
                    : 1.0f;
                if (entry->mModeTransitionFactor < 1.0f)
                    entry->mRenderPosePrepared = RagdollCore::interpolateRagdollPoses(entry->mTransitionSourcePose,
                        entry->mInterpolatedPhysicsPose, entry->mModeTransitionFactor, entry->mRenderPose);
                else
                    entry->mRenderPose = entry->mInterpolatedPhysicsPose;
                // Powered recovery remains rendered from the physical pose.
                // The settling phase must not conceal a failed rise by blending
                // the visible skeleton toward its animation motor target.
                // The skeleton is drawn at the actor's interpolated position
                // (its scene node only; moveActors placed it on the stepped
                // one), and the pose, relative to its Jolt step, is shifted by
                // the difference, so the body is drawn where the physics put it
                // at any frame rate. Above 60 fps the body shook 5.7 units a
                // frame against the camera (120 fps, RENDER_JITTER); 0.04 with
                // this (60 fps 0.17, unchanged). The actor's own position is
                // left alone (drawing actors interpolated also moved their
                // gameplay position and the Balmora hill stop fell 5 of 10).
                // A released root draws at its reference and needs none.
                // OPENMW_RAGDOLL_RENDER_REBASE=0 = off.
                static const auto renderRebase_tuned = RagdollCore::tuned<bool>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RENDER_REBASE");
                    return !(text && std::atoi(text) == 0);
                });
                entry->mRenderShift = JPH::Vec3::sZero();
                entry->mRenderActorDrawn.reset();
                // Align the drawn actor node & 3rd-person camera anchor with the exact
                // same Jolt sub-step interpolation factor used for `mRenderPose`.
                // Previously, `setPoweredRagdollPosition()` overwrote
                // `Actor::mSimulationPosition` to alpha=1.0 on every Jolt step, causing
                // the un-interpolated camera/node to beat against the smoothly
                // interpolated ragdoll mesh (±5-7 px 3rd-person vibration at != 60 fps).
                std::optional<osg::Vec3f> drawnActorPos;
                if (entry->mRenderPosePrepared)
                {
                    if (entry->mPowered && entry->mPoweredReferencePlaced && entry->mRagdoll->isRootKinematic()
                        && entry->mPreviousSynchronizedActorPosition && entry->mSynchronizedActorPosition)
                    {
                        const JPH::Vec3 stepDelta(
                            *entry->mSynchronizedActorPosition - *entry->mPreviousSynchronizedActorPosition);
                        if (stepDelta.LengthSq() < 300.0f * 300.0f)
                        {
                            const JPH::RVec3 interp = *entry->mPreviousSynchronizedActorPosition
                                + JPH::RVec3(stepDelta * interpolationFactor);
                            drawnActorPos = Misc::Convert::toOsg(interp);
                        }
                    }
                    if (!drawnActorPos)
                        if (const auto actor = mActors.find(entry->getPtr().mRef); actor != mActors.end())
                            drawnActorPos = actor->second->getInterpolatedPosition();
                }
                if (drawnActorPos && entry->mPowered && entry->mRagdoll->isRootKinematic())
                    entry->mRenderActorDrawn = Misc::Convert::toJolt<JPH::RVec3>(*drawnActorPos);
                if (drawnActorPos && renderRebase_tuned.get() && entry->mSynchronizedActorPosition
                    && !(entry->mPowered && !entry->mRagdoll->isRootKinematic()))
                {
                    // The position the pose was rebased to at its Jolt step
                    // (the actor's own stepped position can be a frame off
                    // with the async actor physics).
                    const osg::Vec3f stepped = Misc::Convert::toOsg(*entry->mSynchronizedActorPosition);
                    const osg::Vec3f drawn = *drawnActorPos;
                    const osg::Vec3f shift = stepped - drawn;
                    SceneUtil::PositionAttitudeTransform* node = entry->getPtr().getRefData().getBaseNode();
                    if (node && shift.length2() < 300.0f * 300.0f)
                    {
                        if (shift.length2() > 1e-8f)
                        {
                            if (const auto model
                                = entry->mRagdoll->getModelVector(Misc::Convert::toJolt<JPH::Vec3>(shift)))
                            {
                                for (auto& transform : entry->mRenderPose.mBodyTransforms)
                                    transform.mTranslation += *model;
                                entry->mRenderShift = Misc::Convert::toJolt<JPH::Vec3>(shift);
                            }
                        }
                        // Drawn there only: the actor's gameplay position stays stepped.
                        node->setPosition(drawn);
                    }
                }
                if (entry->mRenderPosePrepared)
                {
                    entry->mRenderInterpolationFactor = interpolationFactor;
                    entry->mRenderDiagnosticPhysicsStep = mJoltStepSerial;
                    if (renderTrace)
                    {
                        entry->mRenderDiagnosticWorldPositions.clear();
                        for (std::size_t body = 0; body < entry->mRagdoll->getBodyCount(); ++body)
                        {
                            const auto world = entry->mRagdoll->getWorldBodyPosition(entry->mRenderPose, body);
                            if (!world) break;
                            entry->mRenderDiagnosticWorldPositions.push_back(*world);
                        }
                    }
                }
            }
        }

#ifdef OPENMW_RAGDOLL_DEV_API
        // OPENMW_RAGDOLL_RENDER_JITTER: once a rendered frame, the player's
        // drawn pelvis (its scene graph world matrix, as last drawn) and the
        // camera, with the frame time and the step interpolation factor
        // (>60 fps body shake in third person, 10-30 playthrough).
        static const auto renderJitter_tuned = RagdollCore::tuned<bool>([] {
            return RagdollCore::tuningText("OPENMW_RAGDOLL_RENDER_JITTER") != nullptr;
        });
        if (renderJitter_tuned.get())
        {
            const MWWorld::Ptr player = MWMechanics::getPlayer();
            MWBase::World* world = MWBase::Environment::get().getWorld();
            MWRender::Animation* animation = player.isEmpty() ? nullptr : world->getAnimation(player);
            const osg::Node* pelvisNode = animation ? animation->getNode("bip01 pelvis") : nullptr;
            static osg::Timer_t lastFrame = osg::Timer::instance()->tick();
            const osg::Timer_t now = osg::Timer::instance()->tick();
            const double dt = osg::Timer::instance()->delta_s(lastFrame, now);
            lastFrame = now;
            if (pelvisNode && !pelvisNode->getWorldMatrices().empty() && world->getCamera())
            {
                const osg::Vec3f pelvis = pelvisNode->getWorldMatrices().front().getTrans();
                const osg::Vec3d camera = world->getCamera()->getPosition();
                const osg::Vec3f actor = player.getRefData().getPosition().asVec3();
                Log(Debug::Info) << std::fixed << std::setprecision(3) << "RAGDOLL_RENDER_JITTER dt=" << dt
                                 << " alpha=" << interpolationFactor << " pelvis=" << pelvis.x() << ',' << pelvis.y()
                                 << ',' << pelvis.z() << " camera=" << camera.x() << ',' << camera.y() << ','
                                 << camera.z() << " actor=" << actor.x() << ',' << actor.y() << ',' << actor.z();
            }
            // The nearest powered NPC's drawn pelvis in the world (its
            // smoothness frame to frame; the camera does not follow it).
            float nearest = 2000.0f;
            const osg::Node* npcPelvis = nullptr;
            for (const auto& [_, entry] : mPassiveRagdolls)
            {
                const MWWorld::Ptr npc = entry->getPtr();
                if (!entry->mPowered || npc.isEmpty() || npc == player)
                    continue;
                const float distance = (npc.getRefData().getPosition().asVec3()
                    - player.getRefData().getPosition().asVec3()).length();
                MWRender::Animation* npcAnimation = distance < nearest ? world->getAnimation(npc) : nullptr;
                if (const osg::Node* node = npcAnimation ? npcAnimation->getNode("bip01 pelvis") : nullptr)
                {
                    nearest = distance;
                    npcPelvis = node;
                }
            }
            if (npcPelvis && !npcPelvis->getWorldMatrices().empty())
            {
                const osg::Vec3f pelvis = npcPelvis->getWorldMatrices().front().getTrans();
                Log(Debug::Info) << std::fixed << std::setprecision(3) << "RAGDOLL_RENDER_JITTER_NPC dt=" << dt
                                 << " pelvis=" << pelvis.x() << ',' << pelvis.y() << ',' << pelvis.z();
            }
        }
#endif
        std::vector<std::pair<MWWorld::Ptr, bool>> failed;
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            const std::span<const RagdollCore::Transform> renderBodies(entry->mRenderPose.mBodyTransforms.data(),
                std::min(entry->mPoseBindingBodyCount, entry->mRenderPose.mBodyTransforms.size()));
            // K2_CALM_DRAW, settled (was a switch, "1"), plus per-arm visual
            // blend for unbothered free running arms.
            if (entry->mPoseBinding)
            {
                entry->mPoseBinding->setAnimationShare(entry->mPowered ? entry->mCalm.mDraw : 0.0f);
                if (entry->mPowered
                    && (entry->mFreeArmDraw[0] > 0.0f || entry->mFreeArmDraw[1] > 0.0f))
                {
                    std::vector<float> bodyShares(entry->mPoseBindingBodyCount, 0.0f);
                    const auto applyArm = [&](const auto& chain, float share) {
                        if (!chain || !(share > 0.0f))
                            return;
                        for (const std::size_t idx : { chain->mFrame, chain->mShoulder, chain->mElbow, chain->mHand })
                            if (idx < bodyShares.size())
                                bodyShares[idx] = share;
                    };
                    applyArm(entry->mLeftArm, entry->mFreeArmDraw[0]);
                    applyArm(entry->mRightArm, entry->mFreeArmDraw[1]);
                    entry->mPoseBinding->setBodyAnimationShares(bodyShares);
                }
                else
                    entry->mPoseBinding->setBodyAnimationShares({});
                entry->mPoseBinding->setBodyPostRotations({});
            }
            const bool poseApplied = entry->mRenderPosePrepared && renderBodies.size() == entry->mPoseBindingBodyCount
                && entry->mPoseBinding->applyPose(renderBodies);
            // Death watch, drawn: the root bone where the scene graph draws
            // it against where the physics put it; a change of that offset
            // is the corpse dragged by its actor (RAGDOLL_DEATH_DRAWN).
            if (poseApplied && !entry->mPowered && entry->mDeathWatchActorStart)
            {
                MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(entry->getPtr());
                const osg::Node* rootBone = animation ? animation->getNode("bip01 pelvis") : nullptr;
                const auto placed = entry->mRagdoll->getWorldBodyPosition(entry->mRenderPose, 0);
                if (rootBone && placed && !rootBone->getParentalNodePaths().empty())
                {
                    const osg::Vec3f drawn = osg::computeLocalToWorld(rootBone->getParentalNodePaths().front()).getTrans();
                    const osg::Vec3f offset = drawn - Misc::Convert::toOsg(*placed - JPH::RVec3(entry->mRenderShift));
                    if (!entry->mDeathDrawnOrigin)
                        entry->mDeathDrawnOrigin = offset;
                    entry->mDeathDrawnOff = std::max(entry->mDeathDrawnOff, (offset - *entry->mDeathDrawnOrigin).length());
                }
                entry->mDeathBodyOff = std::max(entry->mDeathBodyOff,
                    drawnOffPhysics(*entry, entry->mRenderPose,
                        entry->mRuntimeProfile ? entry->mRuntimeProfile.get() : mPassiveRagdollProfile.get()));
            }
            if (!entry->mPoweredControlFailureLine && poseApplied)
                continue;
            // Animation traversal may rebuild a player skeleton on the same
            // frame that a fall or retry changes animation state. A prepared
            // physics pose remains authoritative for a powered body even if
            // this frame's animation skeleton cannot accept it. Retain the
            // body and retry on later frames; actual controller failures and
            // missing prepared poses still use the safe actor fallback below.
            if (entry->mPowered && !entry->mPoweredControlFailureLine && entry->mRenderPosePrepared)
                continue;
            ++mPassiveRagdollPoseFailures;
            Log(Debug::Warning) << (entry->mPowered ? "Powered" : "Passive")
                                << " ragdoll synchronization failed for " << entry->getPtr().getCellRef().getRefId()
                                << "; control failure line=" << std::to_string(entry->mPoweredControlFailureLine)
                                << ", render pose prepared=" << entry->mRenderPosePrepared
                                << "; restoring "
                                << (entry->mPowered ? "ordinary actor collision" : "corpse fallback");
            failed.emplace_back(entry->getPtr(), entry->mPowered);
        }
        for (const auto& [ptr, powered] : failed)
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            erasePassiveRagdoll(ptr.mRef);
            if (const auto actor = mActors.find(ptr.mRef); actor != mActors.end())
                actor->second->enableCollisionBody(powered);
        }
    }


    std::optional<PassiveRagdollBalanceState> PhysicsSystem::getPassiveRagdollBalanceState(
        const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found == mPassiveRagdolls.end() ? std::nullopt : found->second->mBalanceSnapshot;
    }

    std::optional<PassiveRagdollDebugHud> PhysicsSystem::getPassiveRagdollDebugHud(const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return std::nullopt;
        const PassiveRagdollEntry& entry = *found->second;
        PassiveRagdollDebugHud hud;
        hud.mSigil = entry.hudBalanceSigil();
        hud.mDaze = entry.hudDaze();
        const JPH::Vec3 forward = entry.reactionForward();
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        hud.mVelocityRight = entry.mSituationVelocity.Dot(right);
        hud.mVelocityForward = entry.mSituationVelocity.Dot(forward);
        hud.mAskedRight = entry.mQueuedInputVelocity.Dot(right);
        hud.mAskedForward = entry.mQueuedInputVelocity.Dot(forward);
        hud.mSteps = entry.debugStepOwner();
        hud.mReaction = entry.mBal3Reaction.running() ? entry.mBal3Reaction.age() : 0.0f;
        const bool standingOrBracing = !entry.mControllerOutput
            || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
            || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing
            || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Stumbling;
        hud.mPush = entry.mLegsPushing && standingOrBracing && !(entry.mSituationKnown && entry.mSituation.mAirborne);
        hud.mSwingStage = static_cast<int>(entry.mWheel.stage());
        hud.mSwingX = entry.mWheel.stanceX();
        hud.mSwingY = entry.mWheel.stanceY();
        hud.mSwingAngle = entry.mWheel.angle();
        hud.mSwingSpeed = entry.mWheel.strokeSpeed();
        hud.mSwingBegan = entry.mWheel.lastCutBegan();
        hud.mHeldAttack = (entry.mNativeStrikeInput ? entry.mNativeStrikeHeld : entry.mSwingInput.mHeld)
            || (entry.mFistHudActive && (entry.mFistInputHeld[0] || entry.mFistInputHeld[1]));
        hud.mHeldGuard = entry.mGuardActive;
        hud.mStep = mJoltStepSerial;
        return hud;
    }

    std::optional<PassiveRagdollReticleHud> PhysicsSystem::getPassiveRagdollReticleHud(
        const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const PassiveRagdollEntry& entry = *found->second;
        PassiveRagdollReticleHud result;
        result.mHscActive = entry.mHscActive;
        result.mChamberLine = entry.mAttackLine;
        result.mHscStage = static_cast<int>(entry.mAttackStage);
        result.mFistHudActive = entry.mHscActive && entry.mFistHudActive;
        result.mFistHudCharge = entry.mFistHudCharge;
        for (std::size_t side = 0; side < 2; ++side)
            result.mFistHudKind[side] = static_cast<int>(entry.mFistHudKind[side]);
        result.mHscStanceX = entry.mStanceX;
        result.mHscStanceY = entry.mStanceY;
        result.mHscAngle = entry.mAttackAngle;
        result.mFistHudDrag = result.mFistHudActive && entry.mFistHudDrag;
        if (result.mFistHudDrag && entry.mFistHudDraw)
        {
            const auto& draw = *entry.mFistHudDraw;
            if (result.mHscStage != static_cast<int>(RagdollCore::WheelStage::Cut))
                result.mHscStage = static_cast<int>(RagdollCore::WheelStage::Wind);
            result.mHscStanceX = draw[0] * 1800.0f;
            result.mHscStanceY = draw[1] * 1800.0f;
            if (std::hypot(draw[0], draw[1]) > 0.02f)
                result.mHscAngle = std::atan2(draw[1], draw[0]);
        }
        result.mHscTrajectory.reserve(entry.mHscPreview.size());
        for (const JPH::RVec3& point : entry.mHscPreview)
            result.mHscTrajectory.push_back(Misc::Convert::toOsg(point));
        if (entry.mHscMark)
            result.mHscMark = Misc::Convert::toOsg(*entry.mHscMark);
        result.mHscMarkHit = entry.mHscMarkHit;
        result.mHscMarkGap = entry.mHscMarkGap;
        result.mGuardActive = entry.mGuardActive;
        result.mGuardZone = PassiveRagdollEntry::guardZoneName(entry.guardZone());
        const auto balance = entry.hudBalance();
        result.mBalanceRight = balance[0];
        result.mBalanceForward = balance[1];
        result.mBalanceTip = balance[2];
        if (entry.mControllerOutput)
            result.mBalanceRisk = RagdollCore::balanceRisk(balance[2], entry.mControllerOutput->mMode);
        const auto weight = entry.hudWeightShift();
        result.mWeightRight = weight[0];
        result.mWeightForward = weight[1];
        result.mWeightEdge = weight[2];
        if (k2BalanceSigil())
        {
            result.mBalanceSigil = entry.hudBalanceSigil();
            result.mBalanceDaze = entry.hudDaze();
        }
        result.mAttackReady = entry.attackReadiness();
        return result;
    }

    std::optional<PassiveRagdollDebugState> PhysicsSystem::getPassiveRagdollDebugState(
        const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        PassiveRagdollDebugState result;
        // RXN-01 (the old reaction layer) was removed 10-07: its debug state
        // stays at the defaults (off).
        result.mBalance = found->second->mBalanceSnapshot;
        result.mStrikeRightHand = found->second->mSwingArmIsRight;
        result.mThrustInput = found->second->mNativeThrust && found->second->mNativeStrikeHeld;
        result.mPlayerPressCount = found->second->mPlayerPressCount;
        result.mWristOutsideRight = found->second->wristOutsideDegrees(found->second->mRightArm, nullptr);
        result.mWristOutsideLeft = found->second->wristOutsideDegrees(found->second->mLeftArm, nullptr);
        result.mTipActive = false;
        result.mHscActive = found->second->mHscActive;
        result.mHscEl = found->second->mHscEl;
        result.mHscBladeEl = found->second->mHscBladeEl;
        result.mChamberS = found->second->mChamberS;
        result.mChamberHandError = found->second->mChamberHandError;
        result.mChamberWristError = found->second->mChamberWristError;
        result.mHscGrip = Misc::Convert::toOsg(found->second->mHscGrip);
        result.mChamberLine = found->second->mAttackLine;
        result.mHscStage = static_cast<int>(found->second->mAttackStage);
        result.mFistHudActive = found->second->mHscActive && found->second->mFistHudActive;
        result.mFistHudCharge = found->second->mFistHudCharge;
        result.mFistAimBlend = found->second->mFistAimBlend;
        if (found->second->mSwingAimRayOrigin)
            result.mFistAimOrigin = Misc::Convert::toOsg(*found->second->mSwingAimRayOrigin);
        result.mFistAimDirection = Misc::Convert::toOsg(found->second->mSwingAimRayDirection);
        for (std::size_t side = 0; side < 2; ++side)
            result.mFistHudKind[side] = static_cast<int>(found->second->mFistHudKind[side]);
        result.mHscStanceX = found->second->mStanceX;
        result.mHscStanceY = found->second->mStanceY;
        result.mHscAngle = found->second->mAttackAngle;
        // FIST-12 / Weapon-parity Aim Wheel: a fist wound on the 360-deg wheel
        // reads on the brass reticle identically to a weapon (1800 = full wind-up).
        result.mFistHudDrag = result.mFistHudActive && found->second->mFistHudDrag;
        if (result.mFistHudDrag && found->second->mFistHudDraw)
        {
            const auto& draw = *found->second->mFistHudDraw;
            if (result.mHscStage != static_cast<int>(RagdollCore::WheelStage::Cut))
                result.mHscStage = static_cast<int>(RagdollCore::WheelStage::Wind);
            result.mHscStanceX = draw[0] * 1800.0f;
            result.mHscStanceY = draw[1] * 1800.0f;
            if (std::hypot(draw[0], draw[1]) > 0.02f)
                result.mHscAngle = std::atan2(draw[1], draw[0]);
        }
        result.mHscDrivePhase = found->second->mHscDrivePhase;
        result.mHscPlaneMiss = found->second->mCutPlaneMiss;
        result.mHscSnap = found->second->mSnapCut;
        result.mHscChain = found->second->mChainFrom.has_value();
        result.mHscAuto = found->second->mAutoAttack;
        result.mHscRiposte = found->second->mPlayerRiposte;
        result.mHscFlow = found->second->mChainFlowGain;
        result.mHscSinceParryWon = found->second->mAiSinceParryWon;
        result.mHscGripMode = static_cast<int>(found->second->mGrip);
        result.mHscJabs = found->second->mJabCount;
        result.mHscPalmParries = found->second->mPalmParries;
        result.mHscJab = found->second->leftJabExtension();
        result.mHscRoute = found->second->mFlowU;
        result.mHscReseat = found->second->mReseatEase;
        result.mHscReseats = found->second->mReseatCount;
        result.mHscTrajectory.reserve(found->second->mHscPreview.size());
        for (const JPH::RVec3& point : found->second->mHscPreview)
            result.mHscTrajectory.push_back(Misc::Convert::toOsg(point));
        if (found->second->mHscMark)
            result.mHscMark = Misc::Convert::toOsg(*found->second->mHscMark);
        result.mHscMarkHit = found->second->mHscMarkHit;
        result.mHscMarkGap = found->second->mHscMarkGap;
        result.mArmOwnerLeft = found->second->armOwnerName(found->second->mArmOwner[0]);
        result.mOwnerLegs = found->second->armOwnerName(found->second->mBodyOwner[PassiveRagdollEntry::ChannelLegs]);
        result.mOwnerTrunk = found->second->armOwnerName(found->second->mBodyOwner[PassiveRagdollEntry::ChannelTrunk]);
        result.mOwnerHead = found->second->armOwnerName(found->second->mBodyOwner[PassiveRagdollEntry::ChannelHead]);
        result.mArmOwnerRight = found->second->armOwnerName(found->second->mArmOwner[1]);
        result.mHscBlade = Misc::Convert::toOsg(found->second->mHscBlade);
        if (found->second->mRightArmTarget)
            result.mHscPole = Misc::Convert::toOsg(found->second->mRightArmTarget->mWorldBend);
        result.mTipAz = 0.0f;
        result.mTipGap = 0.0f;
        result.mTipCommand = Misc::Convert::toOsg(found->second->mTipDesiredTip);
        result.mBlockStaggers = found->second->mBlockStaggerCount;
        result.mClashes = found->second->mParryBounceCount;
        result.mClashSlides = found->second->mClashSlideCount;
        result.mKicks = found->second->mKickCount;
        result.mKickHits = found->second->mKickHitCount;
        result.mDodges = found->second->mDodges;
        result.mDodgeRolls = found->second->mDodgeRolls;
        result.mRollStands = found->second->mRollStands;
        result.mStrikeResults.mAttacks = found->second->mStrikeResultAttacks;
        result.mStrikeResults.mTouched = found->second->mStrikeResultTouched;
        result.mStrikeResults.mGuarded = found->second->mStrikeResultGuarded;
        result.mStrikeResults.mInterrupted = found->second->mStrikeResultInterrupted;
        result.mStrikeResults.mShort = found->second->mStrikeResultShort;
        result.mStrikeResults.mNotMade = found->second->mStrikeResultNotMade;
        result.mDazeTime = found->second->mDazeTime;
        result.mDazeDrop = found->second->mDazeDrop;
        result.mDazeCount = found->second->mDazeCount;
        result.mTipEl = 0.0f;
        result.mTipRadius = 0.0f;
        result.mTipBodyTwist = 0.0f;
        result.mTipBodyLean = 0.0f;
        const auto& attack = found->second->mAnimationAttack;
        switch (attack.mPhase)
        {
            case MWMechanics::RagdollAttackPhase::Idle: break;
            case MWMechanics::RagdollAttackPhase::WindUp: result.mAttackPhase = "wind_up"; break;
            case MWMechanics::RagdollAttackPhase::Release: result.mAttackPhase = "release"; break;
            case MWMechanics::RagdollAttackPhase::FollowThrough: result.mAttackPhase = "follow_through"; break;
        }
        result.mAttackId = attack.mAttackId;
        result.mAttackStrength = attack.mStrength;
        result.mAttackType = attack.mAttackType;
        result.mPhysicsStep = mJoltStepSerial;
        result.mWoundReceiptCount = found->second->mWoundReceiptCount;
        result.mWoundMarkCount = found->second->mWoundMarkCount;
        result.mLastWoundKind = found->second->mLastWoundKind;
        result.mLastWoundRegion = found->second->mLastWoundRegion;
        result.mLastWoundHealth = found->second->mLastWoundHealth;
        result.mLastWoundFatigue = found->second->mLastWoundFatigue;
        result.mLocalReactionAngle = found->second->mLocalReactionAngle;
        result.mStepQuality = found->second->mStepQuality;
        result.mPendingImpact = mPendingRagdollImpacts.contains(ptr.mRef);
        result.mInheritedAnimationMotion = found->second->mInheritedAnimationMotion;
        result.mPowered = found->second->mPowered;
        result.mCombatReactionCount = found->second->mCombatReactions.count();
        result.mLastCombatReaction = found->second->mCombatReactions.last();
        result.mReferencePosition = Misc::Convert::toOsg(found->second->mRagdoll->getReferencePosition());
        if (found->second->mSynchronizedActorPosition)
            result.mPhysicsActorPosition = Misc::Convert::toOsg(*found->second->mSynchronizedActorPosition);
        RagdollCore::RagdollTelemetry telemetry;
        if (!found->second->mRagdoll->captureTelemetry(telemetry))
            return std::nullopt;
        const RagdollCore::RagdollProfile* debugProfile
            = found->second->mRuntimeProfile ? found->second->mRuntimeProfile.get() : mPassiveRagdollProfile.get();
        if (found->second->mWeapon)
        {
            const LiveWeaponAttachment& attached = *found->second->mWeapon;
            if (attached.mHandBody >= telemetry.mBodies.size() || attached.mWeaponBody >= telemetry.mBodies.size())
                return std::nullopt;
            const auto& hand = telemetry.mBodies[attached.mHandBody];
            const auto& weapon = telemetry.mBodies[attached.mWeaponBody];
            PassiveRagdollWeaponState item;
            item.mRecordId = attached.mRecordId;
            item.mBodyIndex = attached.mWeaponBody;
            item.mHandBodyIndex = attached.mHandBody;
            item.mItemWeight = attached.mItemWeight;
            item.mItemSpeed = attached.mItemSpeed;
            item.mPhysicalMass = weapon.mMass;
            item.mLength = attached.mLength;
            const JPH::RVec3 grip = weapon.mPosition - weapon.mRotation * attached.mCenterFromHand;
            item.mGripSeparation = JPH::Vec3(grip - hand.mPosition).Length();
            item.mGripAngularError
                = 2 * std::acos(std::clamp(std::abs(hand.mRotation.Dot(weapon.mRotation)), 0.0f, 1.0f));
            item.mTwoHanded = attached.mTwoHanded;
            item.mSupportActive = found->second->mWeaponSupportActive;
            if (found->second->mSupportGripEnabled)
                item.mSupportGrip = found->second->mSupportGripTelemetry;
            if (const auto& arm = found->second->mLeftArm)
            {
                item.mSupportHandBodyIndex = arm->mHand;
                if (const auto& request = found->second->mLeftArmTarget;
                    request && request->mWeaponSupport && item.mSupportActive)
                {
                    item.mSupportTarget = Misc::Convert::toOsg(request->mWorldTarget);
                    item.mSupportPositionError = JPH::Vec3(
                        telemetry.mBodies[arm->mHand].mPosition - request->mWorldTarget).Length();
                    const auto& entry = *found->second;
                    const auto& support = entry.mSupportGripTelemetry;
                    if (entry.mSupportGripEnabled && entry.mSupportGripFrame
                        && entry.mSupportGrip && entry.mSupportGrip->attached()
                        && support.mAttached && support.mConstraintActive && support.mSolvedObservation
                        && mJoltStepSerial > 0 && support.mObservationPhysicsStep == mJoltStepSerial - 1)
                    {
                        // Read both ends from this one current telemetry capture.
                        // The existing command still refers to the pre-solve pose;
                        // its tracking error includes ordinary weapon travel.
                        const auto& frame = *entry.mSupportGripFrame;
                        const JPH::RVec3 target
                            = weapon.mPosition + weapon.mRotation * (frame.mOffset * frame.mScale);
                        item.mSupportPhysical = PassiveRagdollWeaponState::SupportPhysicalObservation{
                            Misc::Convert::toOsg(target),
                            JPH::Vec3(telemetry.mBodies[arm->mHand].mPosition - target).Length(),
                            support.mObservationPhysicsStep };
                    }
                    if (request->mHandRotation && found->second->mCurrentPhysicsPoseCaptured)
                        item.mSupportRotationError = 2 * std::acos(std::clamp(std::abs(
                            found->second->mCurrentPhysicsPose.mBodyTransforms[arm->mHand].mRotation.Dot(
                                *request->mHandRotation)), 0.0f, 1.0f));
                }
            }
            item.mVelocitySolverSteps = attached.mAttached ? attached.mVelocitySolverSteps : 0;
            item.mLinearBreakImpulse = attached.mLinearBreakImpulse;
            item.mAngularBreakImpulse = attached.mAngularBreakImpulse;
            item.mLastLinearImpulse = attached.mLastLinearImpulse;
            item.mLastAngularImpulse = attached.mLastAngularImpulse;
            item.mAttached = attached.mAttached;
            item.mConstraintEnabled
                = found->second->mRagdoll->isConstraintEnabled(attached.mWeaponBody).value_or(false);
            item.mCallbackArmed = attached.mCallbackArmed;
            item.mBodyRetained = !attached.mAttached;
            item.mReleaseReason = attached.mReleaseReason
                ? std::string(weaponReleaseReasonName(*attached.mReleaseReason))
                : "attached";
            item.mReleaseRequests = attached.mReleaseRequests;
            item.mReleaseCount = attached.mReleaseCount;
            {
                std::scoped_lock contactLock(found->second->mContactMutex);
                item.mContacts = attached.mContacts;
                item.mGroundContacts = attached.mGroundContacts;
                item.mOtherRagdollContacts = attached.mOtherRagdollContacts;
            }
            item.mContactEventCount = found->second->mConsumedWeaponContactCount;
            item.mStrikeEventCount = found->second->mConsumedWeaponStrikeCount;
            item.mDamageEventCount = found->second->mConsumedWeaponDamageCount;
            item.mLastImpactFraction = found->second->mLastImpactFraction;
            item.mLastAuthoredDamage = found->second->mLastAuthoredDamage;
            item.mLastFinalDamage = found->second->mLastFinalDamage;
            item.mLastDamageBlocked = found->second->mLastDamageBlocked;
            item.mDefenseOutcomeCount = found->second->mConsumedWeaponDefenseOutcomeCount;
            if (const auto& defense = found->second->mLastPhysicalDefense)
            {
                item.mLastDefenseOutcome = RagdollCore::physicalDefenseOutcomeName(defense->mOutcome);
                item.mLastContactDisposition = RagdollCore::physicalContactDispositionName(defense->mDisposition);
                item.mLastApproachAlignment = defense->mApproachAlignment;
                item.mLastGuardFacingAlignment = defense->mGuardFacingAlignment;
                item.mLastDefenseDamageScale = defense->mDamageScale;
                item.mLastDefenseImpulseScale = defense->mImpulseScale;
                item.mLastRedirectScale = defense->mRedirectScale;
            }
            item.mLastRedirectImpulse = found->second->mLastWeaponRedirectImpulse;
            const auto copyContact = [](const RagdollCore::WeaponContactEvent& contact) {
                PassiveRagdollWeaponState::ContactEvent event;
                event.mContactIdentity = contact.contactIdentity();
                event.mAttackerActorIdentity = contact.attackerActorIdentity();
                event.mTargetActorIdentity = contact.targetActorIdentity();
                event.mWeaponRecordId = contact.weaponRecordId();
                event.mWeaponBodyIdentity = contact.weaponBodyIdentity();
                event.mTargetBodyIdentity = contact.targetBodyIdentity();
                event.mPhysicsStep = contact.physicsStep();
                event.mSwingIdentity = contact.swingIdentity();
                event.mSwingActive = contact.swingActive();
                event.mPoint = Misc::Convert::toOsg(contact.point());
                event.mNormal = Misc::Convert::toOsg(contact.normal());
                event.mRelativeNormalSpeed = contact.relativeNormalSpeed();
                event.mRelativeSpeed = contact.relativeSpeed();
                event.mEffectiveMass = contact.effectiveMass();
                event.mNormalImpulse = contact.normalImpulse();
                return event;
            };
#ifdef OPENMW_RAGDOLL_DEV_API
            if (found->second->mContactWindowAuditEnabled)
            {
                item.mContactWindows.emplace();
                item.mContactWindowsEvictedCount = found->second->mContactWindowsEvictedCount;
                for (const auto& sample : found->second->mContactWindowObservations)
                {
                    PassiveRagdollWeaponState::ContactWindowObservation row;
                    row.mPhysicsStep = sample.mPhysicsStep;
                    row.mActorSerial = sample.mActorSerial;
                    row.mLifecycleEpoch = sample.mLifecycleEpoch;
                    row.mWeaponBodyIdentity = sample.mWeaponBodyIdentity;
                    row.mAttackId = sample.mAttack.mAttackId;
                    row.mSwingIdentity = sample.mSwingIdentity;
                    static constexpr const char* phases[] = { "idle", "wind_up", "release", "follow_through" };
                    row.mPhase = phases[static_cast<unsigned>(sample.mAttack.mPhase)];
                    row.mNativeOwned = sample.mNativeOwned;
                    row.mOverflow = sample.mOverflow;
                    for (const auto& contact : sample.mContacts) row.mContacts.push_back(copyContact(contact));
                    for (const auto& contact : sample.mStrikes) row.mStrikes.push_back(copyContact(contact));
                    for (const auto& contact : sample.mDispatches) row.mDispatches.push_back(copyContact(contact));
                    row.mPhysicalHitIds = sample.mPhysicalHitIds;
                    item.mContactWindows->push_back(std::move(row));
                }
            }
#endif
            if (const auto& contact = found->second->mLastConsumedWeaponContact)
                item.mLastContactEvent = copyContact(*contact);
            if (const auto& contact = found->second->mLastConsumedWeaponStrike)
                item.mLastStrikeEvent = copyContact(*contact);
            result.mWeapon = std::move(item);
        }
        if (found->second->mHorizontalBodyWidth <= 0)
        {
            JPH::AABox bounds;
            for (std::size_t i = 0; i < found->second->mRagdoll->getBodyCount(); ++i)
                bounds.Encapsulate(mPhysicsSystem.GetBodyInterface().GetTransformedShape(found->second->mRagdoll->getBodyId(i)).GetWorldSpaceBounds());
            const auto size = bounds.GetSize();
            found->second->mHorizontalBodyWidth = std::max(size.GetX(), size.GetY());
        }
        result.mHorizontalBodyWidth = found->second->mHorizontalBodyWidth;
        result.mGuardActive = found->second->mGuardActive;
        result.mGuardZone = PassiveRagdollEntry::guardZoneName(found->second->guardZone());
        {
            const auto balance = found->second->hudBalance();
            result.mBalanceRight = balance[0];
            result.mBalanceForward = balance[1];
            result.mBalanceTip = balance[2];
            if (found->second->mControllerOutput)
                result.mBalanceRisk = RagdollCore::balanceRisk(balance[2], found->second->mControllerOutput->mMode);
            const auto weight = found->second->hudWeightShift();
            result.mWeightRight = weight[0];
            result.mWeightForward = weight[1];
            result.mWeightEdge = weight[2];
            if (k2BalanceSigil())
            {
                result.mBalanceSigil = found->second->hudBalanceSigil();
                result.mBalanceDaze = found->second->hudDaze();
            }
            result.mAttackReady = found->second->attackReadiness();
        }
        result.mGuardStartPhysicsStep = found->second->mGuardStartPhysicsStep;
        result.mCenterOfMass = Misc::Convert::toOsg(telemetry.mCenterOfMass);
        result.mTotalMass = telemetry.mTotalMass;
        if (found->second->mRagdoll->getSoftRoot().mEnabled)
        {
            const auto& soft = found->second->mRagdoll->getSoftRootTelemetry();
            PassiveRagdollDebugState::SoftRootState softRoot;
            softRoot.mForce = Misc::Convert::toOsg(soft.mForce);
            softRoot.mTorque = Misc::Convert::toOsg(soft.mTorque);
            softRoot.mPositionError = soft.mPositionError;
            softRoot.mAngleError = soft.mAngleError;
            softRoot.mStrength = found->second->mRagdoll->getSoftRootStrength();
            softRoot.mSaturated = soft.mSaturated;
            result.mSoftRoot = softRoot;
        }
        result.mRenderInterpolationFactor = found->second->mRenderInterpolationFactor;
        result.mModeTransitionFactor = found->second->mModeTransitionFactor;
        {
            std::scoped_lock contactLock(found->second->mContactMutex);
            result.mOtherRagdollContacts = found->second->mOtherRagdollContacts;
            for (const auto& contact : RagdollCore::resolveGroundContacts(found->second->mStepContacts, mPhysicsSystem))
                result.mContacts.push_back({ contact.mBodyIndex, Misc::Convert::toOsg(contact.mPosition),
                    Misc::Convert::toOsg(contact.mNormal), contact.mPenetrationDepth, contact.mNormalImpulse, contact.mFriction });
        }
        if (const auto& support = found->second->mSupportEstimate)
        {
            PassiveRagdollSupportState item;
            item.mLeftFootSupported = support->mLeftFootSupported;
            item.mRightFootSupported = support->mRightFootSupported;
            item.mCenterOfMassSupported = support->mCenterOfMassSupported;
            item.mFootContactCount = support->mFootContactCount;
            item.mGroundContactCount = support->mGroundContactCount;
            item.mCenter = Misc::Convert::toOsg(support->mCenter);
            item.mGroundCenter = Misc::Convert::toOsg(support->mGroundCenter);
            item.mCenterOfMassDistance = support->mCenterOfMassDistance;
            item.mCenterOfMassHeight = support->mCenterOfMassHeight;
            item.mFriction = support->mFriction;
            result.mSupport = item;
        }
        if (found->second->mControllerInput && found->second->mControllerOutput)
        {
            PassiveRagdollControllerState item;
            item.mMode = controllerModeName(found->second->mControllerOutput->mMode);
            if (found->second->mControllerOutput->mRecoveryDirection)
            {
                item.mRecoveryDirection = recoveryDirectionName(*found->second->mControllerOutput->mRecoveryDirection);
            }
            item.mTimeInMode = found->second->mControllerOutput->mTimeInMode;
            item.mFallingExitCandidateTime = found->second->mControllerOutput->mFallingExitCandidateTime;
            item.mPelvisUpDot = found->second->mControllerInput->mPelvisUpDot;
            if (found->second->mUprightControllerInput)
            {
                item.mTargetPelvisUpDot = std::clamp(
                    found->second->mUprightControllerInput->mTargetUp.Dot(JPH::Vec3::sAxisZ()), -1.0f, 1.0f);
            }
            item.mTorsoUpDot = found->second->mControllerInput->mTorsoUpDot;
            item.mTorsoFacingUpDot = found->second->mControllerInput->mTorsoFacingUpDot;
            item.mPelvisHeight = found->second->mControllerInput->mPelvisHeight;
            item.mCenterOfMassVelocity = Misc::Convert::toOsg(found->second->mControllerInput->mCenterOfMassVelocity);
            item.mTargetHorizontalVelocity
                = Misc::Convert::toOsg(found->second->mControllerInput->mTargetHorizontalVelocity);
            item.mRawTargetHorizontalVelocity = Misc::Convert::toOsg(found->second->mRawTargetHorizontalVelocity);
            item.mRootExternallyOwned = found->second->mControllerInput->mRootExternallyOwned;
            item.mOwnedRootVerticalVelocity = found->second->mControllerInput->mOwnedRootVerticalVelocity;
            item.mCenterOfMassSpeed = item.mCenterOfMassVelocity.length();
            item.mVelocityTrackingError = (item.mCenterOfMassVelocity - item.mTargetHorizontalVelocity).length();
            item.mDriveJointMotors = found->second->mControllerOutput->mDriveJointMotors;
            item.mJointMotorsApplied = found->second->mJointMotorsApplied;
            item.mJointSupportControlApplied = found->second->mJointSupportControlApplied;
            item.mJointSupportContact = found->second->mJointSupportContact;
            item.mJointSupportMotorUtilization = found->second->mJointSupportMotorUtilization;
            item.mJointMotorPeakUtilization = found->second->mJointMotorPeakUtilization;
            item.mPelvisHeightCandidateTime = found->second->mPelvisHeightOutput.mCandidateTime;
            item.mPelvisHeightCandidateValid = found->second->mPelvisHeightOutput.mCandidateValid;
            item.mPelvisHeightSettled = found->second->mPelvisHeightOutput.mSettled;
            item.mPelvisHeightFrozen = found->second->mPelvisHeightOutput.mFrozen;
            item.mTargetPelvisHeight = found->second->mPelvisHeightOutput.mTargetHeight;
            if (const auto& upright = found->second->mUprightControllerInput)
            {
                item.mUprightTargetPelvisHeight = upright->mTargetPelvisHeight;
                item.mRecoveryUnweight = upright->mRecoveryUnweight;
            }
            item.mRecoveryRequested = found->second->mRecoveryRequested;
            item.mRequestHeadingTravel = found->second->mRequestHeadingTravel;
            item.mCommandHeadingTravel = found->second->mCommandHeadingTravel;
            item.mReferenceYawTravel = found->second->mReferenceYawTravel;
            item.mBasePoseTravel = found->second->mBasePoseTravel;
            item.mReferenceHeightTravel = found->second->mReferenceHeightTravel;
            item.mReferenceGroundTravel = found->second->mReferenceGroundTravel;
            item.mFixedSteps = found->second->mFixedSteps;
            item.mRecoveryAnimationStarted = found->second->mRecoveryAnimationStarted;
            item.mRecoveryAnimationFinished = found->second->mRecoveryAnimationFinished;
            item.mGaitStage = "inactive";
            item.mGaitActuationStage = "inactive";
            item.mUprightActuationStage = "inactive";
            if (const auto& applied = found->second->mAppliedUprightControllerOutput)
            {
                item.mAppliedPelvisForce = Misc::Convert::toOsg(applied->mPelvisForce);
                item.mAppliedVerticalForceSaturated = applied->mPelvisVerticalForceSaturated;
                item.mAppliedSupportMomentSaturated = applied->mPelvisSupportMomentSaturated;
            }
            if (found->second->mUprightControllerInput && found->second->mUprightControllerOutput)
            {
                item.mPelvisForce = Misc::Convert::toOsg(found->second->mUprightControllerOutput->mPelvisForce);
                item.mPelvisTorque = Misc::Convert::toOsg(found->second->mUprightControllerOutput->mPelvisTorque);
                item.mSpineTorque = Misc::Convert::toOsg(found->second->mUprightControllerOutput->mSpineTorque);
                item.mPelvisForceSaturated = found->second->mUprightControllerOutput->mPelvisForceSaturated;
                item.mPelvisMagnitudeSaturated = found->second->mUprightControllerOutput->mPelvisMagnitudeSaturated;
                item.mPelvisHorizontalForceSaturated
                    = found->second->mUprightControllerOutput->mPelvisHorizontalForceSaturated;
                item.mPelvisVerticalForceSaturated
                    = found->second->mUprightControllerOutput->mPelvisVerticalForceSaturated;
                item.mPelvisTorqueSaturated = found->second->mUprightControllerOutput->mPelvisTorqueSaturated;
                item.mSpineTorqueSaturated = found->second->mUprightControllerOutput->mSpineTorqueSaturated;
                item.mUprightControlApplied = found->second->mUprightControlApplied;
            }
            item.mAnimationAssistedActuation = found->second->mAnimationAssistedActuation;
            item.mLocomotionInterrupted = found->second->mLocomotionInterrupted;
            result.mController = std::move(item);
        }
        result.mConstraints.reserve(telemetry.mConstraints.size());
        for (const RagdollCore::ConstraintTelemetry& constraint : telemetry.mConstraints)
        {
            PassiveRagdollConstraintState item;
            if (debugProfile && constraint.mParentBodyIndex < debugProfile->mBodies.size())
                item.mParentBody = debugProfile->mBodies[constraint.mParentBodyIndex].mName;
            if (debugProfile && constraint.mChildBodyIndex < debugProfile->mBodies.size())
                item.mChildBody = debugProfile->mBodies[constraint.mChildBodyIndex].mName;
            item.mAnchorSeparation = constraint.mAnchorSeparation;
            item.mHingeAngle = constraint.mHingeAngle;
            item.mHingeMinimum = constraint.mHingeMinimum;
            item.mHingeMaximum = constraint.mHingeMaximum;
            result.mConstraints.push_back(std::move(item));
        }
        if (telemetry.mBodies.size() != found->second->mRagdoll->getBodyCount())
            return std::nullopt;
        RagdollCore::RagdollPose diagnosticSkeleton;
        const bool renderTrace = RagdollCore::tuningText("OPENMW_RAGDOLL_RENDER_TRACE") != nullptr;
        const bool skeletonCaptured = found->second->mPoseBinding
            && found->second->mPoseBinding->captureEvaluatedPose(diagnosticSkeleton.mBodyTransforms);
        result.mRenderPhysicsStep = found->second->mRenderDiagnosticPhysicsStep;
        result.mBodies.reserve(telemetry.mBodies.size());
        for (std::size_t i = 0; i < telemetry.mBodies.size(); ++i)
        {
            const RagdollCore::BodyTelemetry& telemetryBody = telemetry.mBodies[i];
            const auto renderPosition = found->second->mRagdoll->getWorldBodyPosition(found->second->mRenderPose, i);
            const auto physicsRenderPosition = found->second->mRagdoll->getWorldBodyPosition(
                found->second->mInterpolatedPhysicsPose, i);
            const RagdollCore::RagdollPose& targetPose = found->second->mPowered
                ? (found->second->mAdaptedMotorTargetCaptured
                    ? found->second->mAdaptedMotorTargetPose : found->second->mMotorTargetPose)
                : found->second->mTransitionSourcePose;
            const auto targetPosition = found->second->mRagdoll->getWorldBodyPosition(targetPose, i);
            if (!found->second->mRenderPosePrepared || !renderPosition || !targetPosition || !physicsRenderPosition)
                return std::nullopt;
            PassiveRagdollBodyState body;
            if (debugProfile && i < debugProfile->mBodies.size())
                body.mName = debugProfile->mBodies[i].mName;
            body.mPosition = Misc::Convert::toOsg(telemetryBody.mPosition);
            body.mCenterOfMass = Misc::Convert::toOsg(telemetryBody.mCenterOfMass);
            body.mTargetPosition = Misc::Convert::toOsg(*targetPosition);
            if (const auto targetRotation = found->second->mRagdoll->getWorldBodyRotation(targetPose, i))
                body.mTargetRotation = osg::Quat(targetRotation->GetX(), targetRotation->GetY(),
                    targetRotation->GetZ(), targetRotation->GetW());
            if (i < found->second->mJointMotorUtilizations.size())
                body.mMotorUtilization = found->second->mJointMotorUtilizations[i];
            body.mRenderPosition = Misc::Convert::toOsg(*renderPosition);
            body.mPhysicsRenderPosition = Misc::Convert::toOsg(*physicsRenderPosition);
            if (skeletonCaptured)
                if (const auto position = found->second->mRagdoll->getWorldBodyPosition(diagnosticSkeleton, i))
                    body.mSkeletonPosition = Misc::Convert::toOsg(*position);
            if (renderTrace
                && i < found->second->mRenderDiagnosticWorldPositions.size())
            {
                static unsigned samples = 0;
                static float maximumError = -1;
                const auto prepared = found->second->mRenderDiagnosticWorldPositions[i];
                const float reframe = JPH::Vec3(*renderPosition - prepared).Length();
                const float error = JPH::Vec3(*renderPosition - telemetryBody.mPosition).Length();
                if (error > maximumError && samples < 80)
                {
                    ++samples;
                    maximumError = error;
                    const auto previous = found->second->mRagdoll->getWorldBodyPosition(found->second->mPreviousPhysicsPose, i);
                    const auto current = found->second->mRagdoll->getWorldBodyPosition(found->second->mCurrentPhysicsPose, i);
                    const auto skeleton = skeletonCaptured
                        ? found->second->mRagdoll->getWorldBodyPosition(diagnosticSkeleton, i) : std::nullopt;
                    Log(Debug::Info) << "RAGDOLL_RENDER_FRAME body=" << body.mName
                        << " physics=" << mJoltStepSerial << " prepared_physics=" << found->second->mRenderDiagnosticPhysicsStep
                        << " reference_delta=" << reframe
                        << " reported_error=" << error
                        << " prepared_error=" << JPH::Vec3(prepared - telemetryBody.mPosition).Length()
                        << " current_error=" << (current ? JPH::Vec3(*current - telemetryBody.mPosition).Length() : -1)
                        << " step_distance=" << (previous && current ? JPH::Vec3(*previous - *current).Length() : -1)
                        << " interpolation=" << found->second->mRenderInterpolationFactor
                        << " interpolation_error=" << (previous && current ? JPH::Vec3(*renderPosition
                            - (*previous + (*current - *previous) * found->second->mRenderInterpolationFactor)).Length() : -1)
                        << " skeleton_error=" << (skeleton ? JPH::Vec3(*skeleton - *renderPosition).Length() : -1);
                }
            }
            body.mRotation = osg::Quat(telemetryBody.mRotation.GetX(), telemetryBody.mRotation.GetY(),
                telemetryBody.mRotation.GetZ(), telemetryBody.mRotation.GetW());
            body.mLinearVelocity = osg::Vec3f(telemetryBody.mMotion.mLinearVelocity.GetX(),
                telemetryBody.mMotion.mLinearVelocity.GetY(), telemetryBody.mMotion.mLinearVelocity.GetZ());
            body.mAngularVelocity = osg::Vec3f(telemetryBody.mMotion.mAngularVelocity.GetX(),
                telemetryBody.mMotion.mAngularVelocity.GetY(), telemetryBody.mMotion.mAngularVelocity.GetZ());
            body.mMass = telemetryBody.mMass;
            body.mActive = telemetryBody.mActive;
            result.mBodies.push_back(std::move(body));
        }
        return result;
    }

    bool PhysicsSystem::isPoweredRagdoll(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && found->second->mPowered;
    }

    float PhysicsSystem::poweredMoveScale(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && found->second->mPowered ? found->second->mMoveScale : 1.f;
    }

    bool PhysicsSystem::hasAttachedRagdollWeapon(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && found->second->mPowered && found->second->mWeapon
            && found->second->mWeapon->mAttached;
    }

    std::optional<osg::Vec3f> PhysicsSystem::getPassiveRagdollCameraPosition(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const RagdollCore::RagdollProfile* activeProf
            = found->second->mRuntimeProfile ? found->second->mRuntimeProfile.get() : mPassiveRagdollProfile.get();
        if (activeProf == nullptr)
            return std::nullopt;

        const std::string& bodyName = activeProf->mLandmarks.mHead
            ? *activeProf->mLandmarks.mHead
            : activeProf->mLandmarks.mPelvis;
        const auto body = std::find_if(activeProf->mBodies.begin(), activeProf->mBodies.end(),
            [&](const RagdollCore::BodyProfile& value) { return value.mName == bodyName; });
        if (body == activeProf->mBodies.end())
            return std::nullopt;
        const std::size_t bodyIndex
            = static_cast<std::size_t>(std::distance(activeProf->mBodies.begin(), body));
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const PassiveRagdollEntry& entry = *found->second;
        if (!entry.mRenderPosePrepared)
            return std::nullopt;
        // The render pose carries the frame's shift to where the actor is
        // drawn (RENDER_REBASE); the camera takes it back out (it follows the
        // physical body, not the actor node).
        const auto shifted = entry.mRagdoll->getWorldBodyPosition(entry.mRenderPose, bodyIndex);
        if (!shifted)
            return std::nullopt;
        const std::optional<JPH::RVec3> position = *shifted - JPH::RVec3(entry.mRenderShift);
        JPH::RVec3 resolved = *position;
        // Active body: while the fighter is on its feet the camera ignores the
        // whole body's sway off its balance target (the pelvis offset), which
        // is exactly the rigid root's camera; a camera riding the soft body
        // read as floating on a harness. It blends to the plain physical head
        // when the body really falls.
        const auto pelvis = entry.mRagdoll->getWorldBodyPosition(entry.mRenderPose, 0);
        if (entry.mCameraPhysicalBlend < 1.0f && entry.mSoftRootLastTarget && pelvis)
        {
            // The balance target between its last two steps, as the pose
            // is (a stepped target moved the camera every other frame
            // above 60 fps).
            // Plus the smoothed absorb's offset (OPENMW_RAGDOLL_STOP_CAMERA):
            // the absorb is taken in one step at a stop.
            const float factor = entry.mRenderInterpolationFactor;
            JPH::RVec3 target = entry.mSoftRootPrevTarget
                + (*entry.mSoftRootLastTarget - entry.mSoftRootPrevTarget) * static_cast<double>(factor)
                + JPH::RVec3(entry.mCameraTargetOffsetPrevious
                    + (entry.mCameraTargetOffset - entry.mCameraTargetOffsetPrevious) * factor);
            // K2_CAMERA_STEADY: only apply the MovementSolver actor-offset
            // correction when `mRenderActorDrawn` was NOT already interpolated
            // on the Jolt step timeline (otherwise `mSoftRootPrevTarget ->
            // mSoftRootLastTarget` and `mRenderPose` are already locked to the
            // exact same `factor`, and adding `drawn - mSoftRootActor` injected
            // a 2-step sawtooth jump on multi-step frames!).
            const bool joltTimelineSynced = entry.mPowered && entry.mPoweredReferencePlaced
                && entry.mRagdoll->isRootKinematic() && entry.mPreviousSynchronizedActorPosition
                && entry.mSynchronizedActorPosition
                && (*entry.mSynchronizedActorPosition - *entry.mPreviousSynchronizedActorPosition).LengthSq()
                    < 300.0f * 300.0f;
            if (!joltTimelineSynced && entry.mRenderActorDrawn && entry.mSoftRootActorKnown)
            {
                const JPH::RVec3 stepped = entry.mSoftRootPrevActor
                    + (entry.mSoftRootLastActor - entry.mSoftRootPrevActor) * static_cast<double>(factor);
                const JPH::Vec3 correction(*entry.mRenderActorDrawn - stepped);
                // Not across a teleport or a cell change (allow up to 180 u for high-Speed/Jump launches).
                if (correction.LengthSq() < 180.0f * 180.0f)
                    target += JPH::RVec3(correction);
            }
            const JPH::RVec3 sway = *pelvis - JPH::RVec3(entry.mRenderShift) - target;
            resolved = *position - sway * static_cast<double>(1.0f - entry.mCameraPhysicalBlend);
        }
        // During a drop roll the physical head orbits 360 deg around the pelvis
        // and dips to floor height, causing 3rd-person camera whip and floor
        // collision flicker. Blend smoothly onto a steady pelvis-centered point
        // at chest/shoulder height above the roll ground.
        if (pelvis && entry.mRollPosture > 0.0f)
        {
            const JPH::RVec3 pelvisWorld = *pelvis - JPH::RVec3(entry.mRenderShift);
            const double steadyZ = std::max(pelvisWorld.GetZ() + 42.0, entry.mRollGround + 82.0);
            const JPH::RVec3 rollAnchor(pelvisWorld.GetX(), pelvisWorld.GetY(), steadyZ);
            const double blend = static_cast<double>(std::clamp(entry.mRollPosture, 0.0f, 1.0f));
            resolved = resolved + (rollAnchor - resolved) * blend;
        }
        return Misc::Convert::toOsg(resolved);
    }

    PassiveRagdollDebugCounters PhysicsSystem::getPassiveRagdollDebugCounters() const
    {
        return { mPassiveRagdolls.size(), mPendingRagdollImpacts.size(), mPassiveRagdollsCreated,
            mPassiveRagdollsRemoved, mPassiveRagdollsEvicted, mPassiveRagdollPoseFailures, mPassiveRagdollMotionSamples,
            mPassiveRagdollMotionTransfers, mWeaponBodiesCreated, mWeaponBodiesDestroyed, mWeaponReleases,
            mWeaponCallbacksArmed, mWeaponCallbacksDisarmed, mWeaponDuplicateReleaseRequests };
    }

    bool PhysicsSystem::applyPassiveRagdollImpulse(const MWWorld::ConstPtr& ptr, std::size_t bodyIndex,
        const osg::Vec3f& impulse, const std::optional<osg::Vec3f>& worldPoint)
    {
        if (!impulse.valid() || (worldPoint && !worldPoint->valid()))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || bodyIndex >= found->second->mRagdoll->getBodyCount())
            return false;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        const JPH::BodyID bodyId = found->second->mRagdoll->getBodyId(bodyIndex);
        const JPH::Vec3 joltImpulse = Misc::Convert::toJolt<JPH::Vec3>(impulse);
        if (worldPoint)
            bodyInterface.AddImpulse(bodyId, joltImpulse, Misc::Convert::toJolt<JPH::RVec3>(*worldPoint));
        else
            bodyInterface.AddImpulse(bodyId, joltImpulse);
        // Probe/spell pushes can soften the struck part like a blow
        // (OPENMW_RAGDOLL_HIT_GIVE_SCRIPTED=1; off so the push tests keep
        // their meaning).
        static const auto scriptedGive_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_GIVE_SCRIPTED");
            return text && std::atoi(text) == 1;
        });
        static const auto& scriptedGive = scriptedGive_tuned.get();
        if (scriptedGive)
        {
            const auto& masses = found->second->mRagdoll->getBodyMasses();
            if (bodyIndex < masses.size())
                found->second->beginHitGive(
                    bodyIndex, impulse.length() / std::max(1e-3f, masses[bodyIndex] * impactPushSetting()[1]));
        }
        if (mPassiveRagdollReplays.contains(ptr.mRef))
        {
            const auto point = worldPoint.value_or(osg::Vec3f());
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_REPLAY_EXTERNAL_IMPULSE schema=1 integer_radix=10"
                << " player=" << (ptr == MWMechanics::getPlayer())
                << " next_step=" << mJoltStepSerial << " body=" << bodyIndex
                << " impulse=" << impulse.x() << ',' << impulse.y() << ',' << impulse.z()
                << " point_present=" << worldPoint.has_value()
                << " point=" << point.x() << ',' << point.y() << ',' << point.z();
        }
        return true;
    }

    std::optional<osg::Vec3f> PhysicsSystem::pickPassiveRagdollAimPoint(const MWWorld::ConstPtr& ptr,
        const osg::Vec3f& rayFrom, const osg::Vec3f& rayDirection, float maxDistance) const
    {
        if (!rayFrom.valid() || !rayDirection.valid() || !std::isfinite(maxDistance) || maxDistance <= 0.0f)
            return std::nullopt;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        const JPH::RVec3 from = Misc::Convert::toJolt<JPH::RVec3>(rayFrom);
        JPH::Vec3 direction = Misc::Convert::toJolt<JPH::Vec3>(rayDirection);
        if (direction.IsNearZero())
            return std::nullopt;
        direction = direction.Normalized();
        std::optional<JPH::RVec3> best;
        float bestDistance = maxDistance;
        for (std::size_t body = 0; body < found->second->mRagdoll->getBodyCount(); ++body)
        {
            const JPH::RVec3 center = bodyInterface.GetCenterOfMassPosition(found->second->mRagdoll->getBodyId(body));
            const JPH::Vec3 offset(center - from);
            const float along = offset.Dot(direction);
            if (along < 0.0f)
                continue;
            const float distance = (offset - direction * along).Length();
            if (distance < bestDistance)
            {
                bestDistance = distance;
                // The point ON THE RAY beside that body: it reads as the spot
                // the attacker aimed at, and the impulse application maps it
                // back to the nearest body with its own lever-arm limit.
                best = from + direction * along;
            }
        }
        if (!best)
            return std::nullopt;
        return osg::Vec3f(static_cast<float>(best->GetX()), static_cast<float>(best->GetY()),
            static_cast<float>(best->GetZ()));
    }

    std::optional<std::pair<osg::Vec3f, RagdollCore::AnatomicalRegion>> PhysicsSystem::pickPassiveRagdollAimRegion(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f& rayFrom, const osg::Vec3f& rayDirection,
        float maxDistance) const
    {
        if (!rayFrom.valid() || !rayDirection.valid() || !std::isfinite(maxDistance) || maxDistance <= 0.0f)
            return std::nullopt;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        const JPH::RVec3 from = Misc::Convert::toJolt<JPH::RVec3>(rayFrom);
        JPH::Vec3 direction = Misc::Convert::toJolt<JPH::Vec3>(rayDirection);
        if (direction.IsNearZero())
            return std::nullopt;
        direction = direction.Normalized();
        std::optional<JPH::RVec3> best;
        RagdollCore::AnatomicalRegion bestRegion = RagdollCore::AnatomicalRegion::Unknown;
        float bestDistance = maxDistance;
        const auto& entry = *found->second;
        for (std::size_t body = 0; body < entry.mRagdoll->getBodyCount(); ++body)
        {
            const JPH::RVec3 center = bodyInterface.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(body));
            const JPH::Vec3 offset(center - from);
            const float along = offset.Dot(direction);
            if (along < 0.0f)
                continue;
            const float distance = (offset - direction * along).Length();
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = from + direction * along;
                bestRegion = body < entry.mBodyRegions.size() ? entry.mBodyRegions[body]
                                                              : RagdollCore::AnatomicalRegion::Unknown;
            }
        }
        if (!best)
            return std::nullopt;
        return std::pair{ osg::Vec3f(static_cast<float>(best->GetX()), static_cast<float>(best->GetY()),
                              static_cast<float>(best->GetZ())),
            bestRegion };
    }

    std::optional<osg::Vec3f> PhysicsSystem::getPassiveRagdollDownedPosition(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mRagdoll)
            return std::nullopt;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto& entry = *found->second;
        if (!entry.mCurrentPhysicsPoseCaptured)
            return std::nullopt;
        const MWWorld::Ptr actorPtr = entry.getPtr();
        const bool knockedOut = !actorPtr.isEmpty() && actorPtr.getClass().isActor()
            && actorPtr.getClass().getCreatureStats(actorPtr).getKnockedDown();
        const bool fallenMode = entry.mControllerOutput
            && !RagdollCore::isDrivenControllerMode(entry.mControllerOutput->mMode);
        const auto pelvis = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, 0);
        if (!pelvis)
            return std::nullopt;
        const double actorZ = ptr.getRefData().getPosition().pos[2];
        const bool lyingLow = (pelvis->GetZ() - actorZ) < 38.0;
        if (!knockedOut && !fallenMode && !entry.mSoftRootToppled && !lyingLow)
            return std::nullopt;
        const std::size_t targetBody = entry.mTorsoBodyIndex.value_or(0);
        const auto pos = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, targetBody);
        if (!pos)
            return std::nullopt;
        return osg::Vec3f(static_cast<float>(pos->GetX()), static_cast<float>(pos->GetY()),
            static_cast<float>(pos->GetZ()));
    }

    std::optional<osg::Vec3f> PhysicsSystem::getPassiveRagdollChestPosition(const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mRagdoll || !found->second->mCurrentPhysicsPoseCaptured)
            return std::nullopt;
        const auto& entry = *found->second;
        const std::size_t targetBody = entry.mTorsoBodyIndex.value_or(0);
        const auto pos = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, targetBody);
        if (!pos)
            return std::nullopt;
        return osg::Vec3f(static_cast<float>(pos->GetX()), static_cast<float>(pos->GetY()),
            static_cast<float>(pos->GetZ()));
    }

    PhysicsSystem::PassiveRagdollLockStatus PhysicsSystem::getPassiveRagdollLockStatus(
        const MWWorld::ConstPtr& ptr) const
    {
        PassiveRagdollLockStatus status;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return status;
        const auto& entry = *found->second;
        status.mDying = entry.mDying;
        status.mPassiveLimp = !entry.mPowered;
        if (entry.mPowered)
        {
            const bool modeDown = entry.mControllerOutput
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen);
            status.mFallenOrFalling = entry.mSoftRootToppled || modeDown;
        }
        return status;
    }


    bool PhysicsSystem::grabPassiveRagdoll(const MWWorld::ConstPtr& ptr, const osg::Vec3f& rayFrom,
        const osg::Vec3f& rayDirection, float maxForce)
    {
        if (!rayFrom.valid() || !rayDirection.valid() || !std::isfinite(maxForce) || maxForce <= 0.0f)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        const JPH::RVec3 from = Misc::Convert::toJolt<JPH::RVec3>(rayFrom);
        JPH::Vec3 direction = Misc::Convert::toJolt<JPH::Vec3>(rayDirection);
        if (direction.IsNearZero())
            return false;
        direction = direction.Normalized();
        std::optional<std::size_t> nearest;
        float nearestDistance = 60.0f;
        JPH::RVec3 nearestCenter = JPH::RVec3::sZero();
        for (std::size_t body = 0; body < found->second->mRagdoll->getBodyCount(); ++body)
        {
            const JPH::RVec3 center = bodyInterface.GetCenterOfMassPosition(found->second->mRagdoll->getBodyId(body));
            const JPH::Vec3 offset(center - from);
            const float along = offset.Dot(direction);
            if (along < 0.0f)
                continue;
            const float distance = (offset - direction * along).Length();
            if (distance < nearestDistance)
            {
                nearestDistance = distance;
                nearest = body;
                nearestCenter = center;
            }
        }
        if (!nearest)
            return false;
        found->second->mGrab = PassiveRagdollEntry::Grab{ *nearest, nearestCenter, maxForce };
        return true;
    }

    bool PhysicsSystem::updatePassiveRagdollGrab(const MWWorld::ConstPtr& ptr, const osg::Vec3f& anchor)
    {
        if (!anchor.valid())
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mGrab)
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        found->second->mGrab->mAnchor = Misc::Convert::toJolt<JPH::RVec3>(anchor);
        return true;
    }

    bool PhysicsSystem::setPassiveRagdollArmTarget(const MWWorld::ConstPtr& ptr, bool rightArm,
        const osg::Vec3f& worldTarget, float weight, float blendRate)
    {
        if (!worldTarget.valid() || !std::isfinite(weight) || !std::isfinite(blendRate) || blendRate < 0.0f)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        auto& entry = *found->second;
        if (!(rightArm ? entry.mRightArm : entry.mLeftArm))
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto& request = rightArm ? entry.mRightArmTarget : entry.mLeftArmTarget;
        if (!request)
            request.emplace();
        request->mWorldTarget = Misc::Convert::toJolt<JPH::RVec3>(worldTarget);
        request->mRequestedWeight = std::clamp(weight, 0.0f, 1.0f);
        request->mBlendRate = blendRate;
        request->mReleasing = false;
        request->mBrace = false;
        request->mWeaponSupport = false;
        request->mHandRotation.reset();
        // Elbows hang away from the body. Without a bend preference the
        // solver is free to choose the inside-out arm that reaches the same
        // point, which is anatomically valid and looks broken.
        request->mWorldBend = JPH::Vec3(0.0f, 0.0f, -1.0f);
        return true;
    }

    bool PhysicsSystem::setPassiveRagdollWeaponFixtureYaw(const MWWorld::ConstPtr& ptr, float angle)
    {
        if (!std::isfinite(angle))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mWeapon || !found->second->mRightArm)
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        found->second->mWeaponFixtureYaw = angle;
        return true;
    }

    void PhysicsSystem::releasePassiveRagdollArmTarget(const MWWorld::ConstPtr& ptr, bool rightArm)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto& request = rightArm ? found->second->mRightArmTarget : found->second->mLeftArmTarget;
        if (request)
            request->mReleasing = true;
    }

    bool PhysicsSystem::drivePassiveRagdollGuardZone(
        const MWWorld::ConstPtr& ptr, float countsRight, float countsUp, bool reset)
    {
        if (!std::isfinite(countsRight) || !std::isfinite(countsUp))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        found->second->moveGuardZone(countsRight, countsUp, reset);
        return true;
    }

    bool PhysicsSystem::setPassiveRagdollGuard(const MWWorld::ConstPtr& ptr, bool active,
        const std::optional<osg::Vec3f>& worldFacing)
    {
        if (worldFacing && !worldFacing->valid())
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto& entry = *found->second;
        // A guard broken in a clash cannot come back up yet (M7), nor one
        // whose arm is spent (K2_ARM_STRAIN).
        if (entry.mClashLockout > 0.0f || entry.mArmStrain.spent())
            active = false;
        if (active && !entry.mGuardActive)
            entry.mGuardStartPhysicsStep = mJoltStepSerial;
        if (active)
        {
            const osg::Vec3f requested = worldFacing.value_or(actorLookDirection(ptr));
            JPH::Vec3 forward(requested.x(), requested.y(), 0.0f);
            if (forward.LengthSq() <= 1e-6f)
                return false;
            entry.mGuardForward = forward.Normalized();
        }
        entry.mGuardActive = active;
        return true;
    }

    bool PhysicsSystem::isPassiveRagdollHandControlActive(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && found->second->mHscActive;
    }

    // K2_PALM_TAP: the bare-handed guard is up and reads a blow, or its palm is out.
    bool PhysicsSystem::isPassiveRagdollPalmBusy(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mGuardActive)
            return false;
        const RagdollCore::PalmParry& palm = found->second->mPalmParry;
        return palm.coming() || palm.phase() == RagdollCore::PalmPhase::Reach;
    }

    std::optional<float> PhysicsSystem::getPassiveRagdollArmReach(
        const MWWorld::ConstPtr& ptr, bool rightArm) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const auto& request = rightArm ? found->second->mRightArmTarget : found->second->mLeftArmTarget;
        static unsigned armTraceSamples = 0;
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TRACE") && armTraceSamples++ < 64)
        {
            const auto& arm = rightArm ? found->second->mRightArm : found->second->mLeftArm;
            if (arm)
            {
                const auto shoulder = found->second->mRagdoll->getWorldBodyPosition(
                    found->second->mCurrentPhysicsPose, arm->mShoulder);
                if (shoulder && request && request->mApplied)
                {
                    const JPH::Vec3 offset(request->mWorldTarget - *shoulder);
                    Log(Debug::Info) << "ARM_TARGET right=" << rightArm << " offset=" << offset.GetX()
                        << ',' << offset.GetY() << ',' << offset.GetZ() << " reach_error=" << request->mReachError;
                }
                for (const auto body : { arm->mFrame, arm->mShoulder, arm->mElbow, arm->mHand })
                {
                    RagdollCore::MotorTargetTelemetry motor;
                    if (found->second->mRagdoll->captureMotorTargetTelemetry(body, motor))
                        Log(Debug::Info) << "ARM_MOTOR body=" << body << " clamp=" << motor.mTargetClampDelta
                            << " error=" << motor.mAngularError << " hinge=" << motor.mCurrentHingeAngle.value_or(0)
                            << " target=" << motor.mTargetHingeAngle.value_or(0)
                            << " has_orientation=" << motor.mTargetOrientation.has_value()
                            << " orientation=" << motor.mTargetOrientation.value_or(JPH::Quat::sIdentity()).GetX() << ','
                            << motor.mTargetOrientation.value_or(JPH::Quat::sIdentity()).GetY() << ','
                            << motor.mTargetOrientation.value_or(JPH::Quat::sIdentity()).GetZ() << ','
                            << motor.mTargetOrientation.value_or(JPH::Quat::sIdentity()).GetW()
                            << " target_speed=" << motor.mTargetAngularVelocity.Length()
                            << " spring=" << motor.mSpring.mFrequencyOrStiffness
                            << " damping=" << motor.mSpring.mDamping
                            << " stiffness_mode=" << motor.mSpring.mStiffnessMode
                            << " arm_target_active=" << bool(request && request->mApplied);
                    JPH::Vec3 impulse;
                    float utilization;
                    if (found->second->mRagdoll->getMotorAngularImpulse(body, mPhysicsDt, impulse, utilization))
                        Log(Debug::Info) << "ARM_LOAD body=" << body << " step=" << mJoltStepSerial
                            << " impulse=" << impulse.GetX() << ',' << impulse.GetY() << ',' << impulse.GetZ()
                            << " utilization=" << utilization;
                }
            }
        }
        return request && request->mApplied ? std::optional<float>(request->mReachError) : std::nullopt;
    }

    std::optional<float> PhysicsSystem::driveRagdollWeaponSwing(const MWWorld::ConstPtr& ptr, bool rightArm,
        const osg::Vec3f& aimRight, const osg::Vec3f& aimForward, const osg::Vec3f& aimUp, float deltaRight,
        float deltaUp, bool held, float duration, bool playerInput, bool thrust)
    {
        if (!aimRight.valid() || !aimForward.valid() || !aimUp.valid() || !std::isfinite(deltaRight)
            || !std::isfinite(deltaUp) || !std::isfinite(duration) || duration <= 0.0f)
            return std::nullopt;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        auto& entry = *found->second;
        const bool native = playerInput && ptr == MWMechanics::getPlayer();
        const bool bare = !entry.mWeapon || !entry.mWeapon->mAttached;
        if (entry.rangedWeaponDrawn() || (bare && !PassiveRagdollEntry::halfSwordFists()))
            return std::nullopt;
        const bool pressed = native && held && !entry.mNativeStrikeHeld;
        // ROLL_STRIKE: the attack button down during a roll or its rise is remembered
        // here, before the checks below turn a rolling body away (a 0.12 s tap mid-roll
        // never reached the latch: ROLL-STRIKE-01).
        if (native && held && !bare
            && (entry.mRollPhase != PassiveRagdollEntry::RollPhase::None || entry.mRollCounterWindow > 0.0f))
            entry.mRollStrikeBuffer = 1.0f;
        if (native && bare && thrust)
            rightArm = entry.mSwingArmIsRight; // fixed-step punch sequence owns alternation
        const auto& arm = rightArm ? entry.mRightArm : entry.mLeftArm;
        if (!arm || !entry.mCurrentPhysicsPoseCaptured || !entry.mPowered)
            return std::nullopt;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (entry.mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
            || entry.mAnimationAttackMotors)
        {
            entry.mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
            if (entry.mAnimationAttackMotors && entry.mRightArm && mPassiveRagdollProfile)
                setArmSwingMotors(*entry.mRagdoll,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    *entry.mRightArm, mRagdollWeaponSwing, false);
            entry.mAnimationAttackMotors = false;
            entry.mSwing = {};
        }
        if (native)
        {
            entry.mNativeStrikeInput = true;
            if (pressed)
            {
                ++entry.mPlayerPressCount;
                if (bare && thrust) entry.mPunchCycle.mPendingPress = true;
                entry.mSwingHandRotation.reset();
                entry.mClickExtensionRemaining = bare || thrust ? 0.16f : 0;
                // Every press starts from this hand's measured pose. It must
                // never inherit the other arm's unfinished mouse trajectory.
                if (!bare || !thrust)
                {
                    entry.mSwing = {};
                    entry.mSwingInput = {};
                    entry.mSwingRestOffset.reset();
                    entry.mSwingExtension = 0;
                    entry.mPlayerAttackType.clear();
                }
            }
            if (held && thrust != entry.mNativeThrust) entry.mPlayerAttackType.clear();
            if (pressed)
                entry.mNativeStrikePressLatch = true;
            entry.mNativeStrikeHeld = held;
            // Keep orientation through withdrawal after a released thrust.
            if (held) entry.mNativeThrust = thrust;
        }
        else entry.mNativeStrikeInput = false;
        // An explicit physical gesture is an independent input route. Its
        // contact-work rules remain available after cancelling native charge.
        entry.mAnimationAttackOwned = false;
        entry.mAnimationPlaybackComplete = false;
        // Switching hands mid-swing would carry one arm's arc onto the other.
        // The symmetric bare-fist planner drives both arms together, so an NPC
        // click pulse on rightArm must not turn off an active left-hand jab.
        if (!entry.bareFistPlannerActive() && entry.mSwingArmIsRight != rightArm)
        {
            const auto& previousArm = entry.mSwingArmIsRight ? entry.mRightArm : entry.mLeftArm;
            if (previousArm && mPassiveRagdollProfile)
                setArmSwingMotors(*entry.mRagdoll,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    *previousArm, mRagdollWeaponSwing, false);
            entry.mSwingMotorsActive = false;
            entry.mSwing = RagdollCore::WeaponSwingState{};
            entry.mSwingArmIsRight = rightArm;
        }
        // Keep held motion directional, including bare hands. Stability is
        // enforced by the bounded physical target, not by discarding input.
        const bool wasHeld = entry.mSwingInput.mHeld;
        entry.mSwingInput.mAimRight += deltaRight;
        entry.mSwingInput.mAimUp += deltaUp;
        entry.mSwingInput.mHeld = held;
        // Latch an NPC rising-edge click pulse so render frames running faster
        // than the 60 Hz physics clock cannot drop the pulse before stepPhysicalFists.
        if (!native && held && !wasHeld)
            entry.mNativeStrikePressLatch = true;
        // Latch a bare-hand combo tap ONLY when press+release arrived together
        // (RagdollTapDrag::QuickAttack pulse); releasing an Aim Wheel drag
        // gently cancels back to guard with zero punch (exact weapon parity).
        if (native && wasHeld && !held && entry.mNativeStrikePressLatch && (!entry.mWeapon || !entry.mWeapon->mAttached))
            entry.mFistTapLatch = true;
        entry.mSwingRight = Misc::Convert::toJolt<JPH::Vec3>(aimRight);
        entry.mSwingForward = Misc::Convert::toJolt<JPH::Vec3>(aimForward);
        entry.mSwingUp = Misc::Convert::toJolt<JPH::Vec3>(aimUp);
        entry.mSwingInputActive = true;
        return entry.mSwing.mVelocity.Length();
    }

    bool PhysicsSystem::queueRagdollWeaponClickTap(const MWWorld::ConstPtr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        auto& entry = *found->second;
        const bool bare = !entry.mWeapon || !entry.mWeapon->mAttached;
        if (entry.rangedWeaponDrawn() || (bare && !PassiveRagdollEntry::halfSwordFists()))
            return false;
        if (!bare
            && (entry.mRollPhase != PassiveRagdollEntry::RollPhase::None || entry.mRollCounterWindow > 0.0f))
            entry.mRollStrikeBuffer = 1.0f;
        if (!entry.mRightArm || !entry.mCurrentPhysicsPoseCaptured || !entry.mPowered)
            return true;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (entry.mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
            || entry.mAnimationAttackMotors)
        {
            entry.mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
            if (entry.mAnimationAttackMotors && entry.mRightArm && mPassiveRagdollProfile)
                setArmSwingMotors(*entry.mRagdoll,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    *entry.mRightArm, mRagdollWeaponSwing, false);
            entry.mAnimationAttackMotors = false;
        }
        entry.mAnimationAttackOwned = false;
        entry.mAnimationPlaybackComplete = false;
        ++entry.mPlayerPressCount;
        if (bare)
            entry.mFistTapLatch = true;
        else
            entry.mWeaponClickTapLatch = true;
        return true;
    }

    bool PhysicsSystem::driveRagdollFistInput(const MWWorld::ConstPtr& ptr, bool rightHand,
        const osg::Vec3f& aimRight, const osg::Vec3f& aimForward, const osg::Vec3f& aimUp, float deltaRight,
        float deltaUp, bool held, bool tap)
    {
        if (!aimRight.valid() || !aimForward.valid() || !aimUp.valid() || !std::isfinite(deltaRight)
            || !std::isfinite(deltaUp))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        auto& entry = *found->second;
        if (entry.rangedWeaponDrawn() || (entry.mWeapon && entry.mWeapon->mAttached)
            || !PassiveRagdollEntry::halfSwordFists())
            return false;
        const std::size_t side = rightHand ? 1u : 0u;
        const auto& arm = rightHand ? entry.mRightArm : entry.mLeftArm;
        if (!arm || !entry.mCurrentPhysicsPoseCaptured || !entry.mPowered)
            return false;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (entry.mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
            || entry.mAnimationAttackMotors)
        {
            entry.mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
            if (entry.mAnimationAttackMotors && entry.mRightArm && mPassiveRagdollProfile)
                setArmSwingMotors(*entry.mRagdoll,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    *entry.mRightArm, mRagdollWeaponSwing, false);
            entry.mAnimationAttackMotors = false;
            entry.mSwing = {};
        }
        entry.mAnimationAttackOwned = false;
        entry.mAnimationPlaybackComplete = false;
        if (tap || (held && !entry.mFistInputHeld[side]))
            ++entry.mPlayerPressCount;
        entry.mFistInputHeld[side] = held;
        if (tap)
            entry.mFistInputTap[side] = true;
        entry.mFistInputDragRight[side] += deltaRight;
        entry.mFistInputDragUp[side] += deltaUp;
        entry.mSwingRight = Misc::Convert::toJolt<JPH::Vec3>(aimRight);
        entry.mSwingForward = Misc::Convert::toJolt<JPH::Vec3>(aimForward);
        entry.mSwingUp = Misc::Convert::toJolt<JPH::Vec3>(aimUp);
        entry.mSwingInputActive = true;
        return true;
    }

    void PhysicsSystem::setRagdollAttackAnimation(
        const MWWorld::ConstPtr& ptr, const MWMechanics::RagdollAttackState& state)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto& entry = *found->second;
        using Phase = MWMechanics::RagdollAttackPhase;
        const bool animationAttackMode = entry.mControllerOutput
            && RagdollCore::isDrivenControllerMode(entry.mControllerOutput->mMode);
        if (state.mPhase == Phase::Idle)
        {
            // An unconditional cancel must not erase a subsequent explicit
            // thrust. Only the animation-owned state is released here.
            if (state.mAttackId == 0 || state.mAttackId == entry.mAnimationAttack.mAttackId)
            {
                entry.mAnimationPlaybackComplete = state.mPlaybackComplete
                    && (entry.mAnimationAttack.mPhase == Phase::FollowThrough || entry.mAnimationPlaybackComplete);
                entry.mAnimationAttack.mPhase = Phase::Idle;
            }
            return;
        }
        const bool matchingWeapon = entry.mWeapon && entry.mWeapon->mAttached
            ? entry.mWeapon->mRecordId == state.mWeaponRecordId : state.mWeaponRecordId.empty();
        if (!entry.mPowered || !entry.mRightArm || !matchingWeapon || state.mAttackId == 0
            || !std::isfinite(state.mStrength) || !animationAttackMode)
        {
            entry.mAnimationPlaybackComplete = false;
            entry.mAnimationAttack.mPhase = Phase::Idle;
            return;
        }
        if (state.mAttackId != entry.mAnimationAttack.mAttackId)
        {
            if (state.mPhase != Phase::WindUp)
                return;
            entry.mAnimationPlaybackComplete = false;
            ++entry.mSwingIdentity;
            ++entry.mPlayerPressCount;
            entry.mSwing = {};
            entry.mSwingInput = {};
            entry.mSwingInputActive = false;
            entry.mNativeStrikeInput = false;
            entry.mNativeStrikeHeld = false;
            entry.mClickExtensionRemaining = 0;
            entry.mPunchCycle = {};
            entry.mSwingHandRotation.reset();
            entry.mSwingRestOffset.reset();
            entry.mSwingExtension = 0;
            entry.mSwingMotorsActive = false;
        }
        else if (entry.mAnimationAttack.mPhase == Phase::Idle)
            return; // A cancelled identity cannot be revived by a late text key.
        entry.mAnimationAttack = state;
        entry.mAnimationAttackOwned = true;
        entry.mAnimationAttack.mStrength = std::clamp(state.mStrength, 0.0f, 1.0f);
    }

    void PhysicsSystem::setRagdollSwingAimRay(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f& origin, const osg::Vec3f& direction)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (!origin.valid() || !direction.valid() || direction.length2() < 1e-6f)
        {
            found->second->mSwingAimRayOrigin.reset();
            return;
        }
        found->second->mSwingAimRayOrigin = Misc::Convert::toJolt<JPH::RVec3>(origin);
        found->second->mSwingAimRayDirection = Misc::Convert::toJolt<JPH::Vec3>(direction).Normalized();
    }

    std::vector<std::pair<std::string, float>> PhysicsSystem::getRagdollLimbDamage(const MWWorld::ConstPtr& ptr) const
    {
        std::vector<std::pair<std::string, float>> result;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return result;
        const auto& ledger = found->second->mRegionDamage;
        for (std::size_t index = 0; index < ledger.size(); ++index)
            if (ledger[index] > 0.0f)
                result.emplace_back(
                    RagdollCore::regionName(static_cast<RagdollCore::AnatomicalRegion>(index)), ledger[index]);
        return result;
    }

    std::pair<float, float> PhysicsSystem::takePlayerCameraKick()
    {
        static const auto degrees_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CAMERA_KICK");
            return text ? static_cast<float>(std::atof(text)) : 0.0f;
        });
        static const auto& degrees = degrees_tuned.get();
        if (!(degrees > 0.0f))
            return { 0.0f, 0.0f };
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty())
            return { 0.0f, 0.0f };
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(player.mRef);
        if (found == mPassiveRagdolls.end())
            return { 0.0f, 0.0f };
        const float kick = std::clamp(found->second->mCameraKick, 0.0f, 1.0f);
        const float roll = std::clamp(found->second->mCameraRoll, -1.0f, 1.0f);
        found->second->mCameraKick = 0.0f;
        found->second->mCameraRoll = 0.0f;
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_CAMERA_KICK_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace && (kick > 0.0f || roll != 0.0f))
            Log(Debug::Info) << "RAGDOLL_CAMERA_KICK nod=" << kick << " roll=" << roll;
        return { osg::DegreesToRadians(degrees) * kick, osg::DegreesToRadians(degrees) * roll };
    }

    void PhysicsSystem::addRagdollLimbDamage(const MWWorld::ConstPtr& ptr, std::string_view region, float damage)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        for (std::size_t index = 1; index < found->second->mRegionDamage.size(); ++index)
        {
            const auto value = static_cast<RagdollCore::AnatomicalRegion>(index);
            if (RagdollCore::regionName(value) == region)
                found->second->addRegionDamage(value, damage);
        }
    }

    void PhysicsSystem::clearRagdollLimbDamage()
    {
        for (auto& [_, entry] : mPassiveRagdolls)
            entry->clearRegionDamage();
    }

    void PhysicsSystem::setRagdollSwingStrength(float scale)
    {
        if (std::isfinite(scale) && scale >= 1.0f)
            mRagdollWeaponSwing.mMotorTorqueScale = scale;
    }

    float PhysicsSystem::getRagdollSwingStrength() const
    {
        return mRagdollWeaponSwing.mMotorTorqueScale;
    }

    std::optional<PhysicsSystem::RagdollLodgeView> PhysicsSystem::getRagdollLodge(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const PassiveRagdollEntry& entry = *found->second;
        RagdollLodgeView view;
        view.mKind = RagdollCore::lodgeKindName(entry.mLodge ? entry.mLodge->mKind : RagdollCore::LodgeKind::None);
        view.mLastKind = RagdollCore::lodgeKindName(entry.mLastLodgeKind);
        view.mLastRelease = RagdollCore::lodgeReleaseName(entry.mLastLodgeRelease);
        if (entry.mLodge)
        {
            view.mClearing = entry.mLodge->mClearing;
            view.mDepth = entry.mLodge->mDepth;
            view.mDeepest = entry.mLodge->mDeepest;
            view.mAge = entry.mLodge->mAge;
        }
        view.mLastDeepest = entry.mLastLodgeDeepest;
        view.mLastHeld = entry.mLastLodgeHeld;
        view.mCount = entry.mLodgeCount;
        return view;
    }

    std::optional<float> PhysicsSystem::getRagdollWeaponSwingSpeed(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end()
            || (!found->second->mSwing.mSwinging && !found->second->hasPhysicalFollowThrough()))
            return std::nullopt;
        return found->second->mSwing.mVelocity.Length();
    }

    std::optional<float> PhysicsSystem::getPassiveRagdollHeadingError(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mControllerObservationInitialized)
            return std::nullopt;
        return found->second->mHeadingError;
    }

    void PhysicsSystem::setRagdollRecoveryDirection(std::optional<bool> faceUp)
    {
        gForcedRecoveryDirection = faceUp
            ? std::optional<RagdollCore::RecoveryDirection>(
                  *faceUp ? RagdollCore::RecoveryDirection::FaceUp : RagdollCore::RecoveryDirection::FaceDown)
            : std::nullopt;
    }

    void PhysicsSystem::setRagdollBracingArms(bool bracing)
    {
        if (mPassiveRagdollProfile)
            mPassiveRagdollProfile->mActiveController.mBracingArms = bracing;
    }

    bool PhysicsSystem::getRagdollBracingArms() const
    {
        return mPassiveRagdollProfile && mPassiveRagdollProfile->mActiveController.mBracingArms;
    }

    std::optional<PhysicsSystem::RagdollArmDebug> PhysicsSystem::getPassiveRagdollArmDebug(
        const MWWorld::ConstPtr& ptr, bool rightArm) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const auto& request = rightArm ? found->second->mRightArmTarget : found->second->mLeftArmTarget;
        if (!request)
            return std::nullopt;
        RagdollArmDebug debug;
        debug.mReachError = request->mReachError;
        debug.mWeight = request->mWeight;
        debug.mApplied = request->mApplied;
        debug.mBrace = request->mBrace;
        debug.mTargetWorld = Misc::Convert::toOsg(request->mWorldTarget);
        debug.mReachWithoutShoulderModel = request->mReachWithoutShoulder;
        const auto& entry = *found->second;
        const auto& arm = rightArm ? entry.mRightArm : entry.mLeftArm;
        if (arm && entry.mCurrentPhysicsPoseCaptured)
        {
            const auto shoulder = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, arm->mShoulder);
            const auto hand = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, arm->mHand);
            if (hand)
                debug.mMeasuredErrorWorld = static_cast<float>((request->mWorldTarget - *hand).Length());
            if (shoulder)
            {
                const auto offset = entry.mRagdoll->getModelVector(JPH::Vec3(request->mWorldTarget - *shoulder));
                if (offset)
                    debug.mTargetDistanceModel = offset->Length();
            }
            const auto geometry = entry.mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
            if (range)
            {
                debug.mMinimumReachModel = range->first;
                debug.mMaximumReachModel = range->second;
            }
        }
        return debug;
    }

    void PhysicsSystem::setAutomaticRagdollRecovery(bool automatic)
    {
        if (mPassiveRagdollProfile)
            mPassiveRagdollProfile->mActiveController.mAutomaticRecovery = automatic;
    }

    bool PhysicsSystem::getAutomaticRagdollRecovery() const
    {
        return mPassiveRagdollProfile && mPassiveRagdollProfile->mActiveController.mAutomaticRecovery;
    }

    void PhysicsSystem::releasePassiveRagdollGrab(const MWWorld::ConstPtr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        found->second->mGrab.reset();
    }


    std::vector<std::pair<MWWorld::Ptr, std::optional<osg::Matrixf>>> PhysicsSystem::getWeaponGripTurns()
    {
        std::vector<std::pair<MWWorld::Ptr, std::optional<osg::Matrixf>>> out;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            const bool shifted = entry->mWeapon && entry->mWeapon->mGripShift > 0.0f;
            const bool turned = entry->mMurder.has_value() && entry->mWeapon;
            if (!turned && !shifted && !entry->mGripTurnShown)
                continue;
            entry->mGripTurnShown = turned || shifted;
            if (!turned && !shifted)
            {
                out.emplace_back(entry->getPtr(), std::nullopt);
                continue;
            }
            // K2_SPEAR_GRIP: the spear drawn where its body is.
            if (!turned)
            {
                out.emplace_back(entry->getPtr(),
                    osg::Matrixf::translate(Misc::Convert::toOsg(entry->mWeapon->mBladeAxis * entry->mWeapon->mGripShift)));
                continue;
            }
            // The weapon as drawn: the hold point to the hand, turned half
            // round about the blade's flat (as reconcileMurderGrip holds it).
            const auto& murder = *entry->mMurder;
            const osg::Vec3f hold = Misc::Convert::toOsg(murder.mBladeAxis * murder.mHold);
            const JPH::Quat& q = entry->mMurderTurn;
            const osg::Quat turn(q.GetX(), q.GetY(), q.GetZ(), q.GetW());
            out.emplace_back(entry->getPtr(), osg::Matrixf::translate(-hold) * osg::Matrixf::rotate(turn));
        }
        return out;
    }

    std::vector<PhysicsSystem::WeaponBlade> PhysicsSystem::getWeaponBlades()
    {
        std::vector<WeaponBlade> out;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!entry->mPowered || !entry->mWeapon || !entry->mWeapon->mAttached || !entry->mRagdoll
                || entry->mWeapon->mHandBody >= entry->mRagdoll->getBodyCount()
                // A sheathed weapon's body stays on the hand, unseen: no trail
                // (user 10-30: "when the weapon is sheathed it still shows the
                // weapon whoosh visual").
                || entry->mContactWeaponSheathed.load(std::memory_order_relaxed))
                continue;
            // As the sparks: the hand and the blade axis it holds - from the
            // pose the frame draws (between the last two steps), not the
            // newest step, which ran ahead of the drawn blade.
            const JPH::BodyID hand = entry->mRagdoll->getBodyId(entry->mWeapon->mHandBody);
            std::optional<JPH::RVec3> drawnPos;
            std::optional<JPH::Quat> drawnTurn;
            if (entry->mRenderPosePrepared)
            {
                drawnPos = entry->mRagdoll->getWorldBodyPosition(entry->mRenderPose, entry->mWeapon->mHandBody);
                drawnTurn = entry->mRagdoll->getWorldBodyRotation(entry->mRenderPose, entry->mWeapon->mHandBody);
            }
            const JPH::RVec3 handPos = drawnPos ? *drawnPos : bodies.GetCenterOfMassPosition(hand);
            const JPH::Vec3 blade = ((drawnTurn ? *drawnTurn : bodies.GetRotation(hand)) * entry->mWeapon->mBladeAxis)
                                        .NormalizedOr(JPH::Vec3::sAxisY());
            const float reach = std::max(10.0f, entry->mWeapon->tipDistanceFromHand());
            const JPH::RVec3 tip = handPos + JPH::RVec3(blade * reach);
            const JPH::RVec3 base = tip - JPH::RVec3(blade * (0.4f * entry->mWeapon->mLength));
            const bool enchanted = entry->mWeapon->mEnchantColor.has_value();
            const osg::Vec3f enchantColor = enchanted ? *entry->mWeapon->mEnchantColor : osg::Vec3f(1.0f, 1.0f, 1.0f);
            out.push_back({ ref, Misc::Convert::toOsg(base), Misc::Convert::toOsg(tip), enchanted, enchantColor });
        }
        return out;
    }


    bool PhysicsSystem::setPassiveRagdollActive(const MWWorld::ConstPtr& ptr, bool active)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        found->second->invalidateBalanceSnapshot("body-activation-changed");
        JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        for (std::size_t i = 0; i < found->second->mRagdoll->getBodyCount(); ++i)
        {
            const JPH::BodyID bodyId = found->second->mRagdoll->getBodyId(i);
            if (active)
                bodyInterface.ActivateBody(bodyId);
            else
                bodyInterface.DeactivateBody(bodyId);
        }
        return true;
    }

    bool PhysicsSystem::startPassiveRagdollReplay(
        const MWWorld::ConstPtr& ptr, std::uint64_t seed, std::optional<std::size_t> maximumFrames, bool concurrent)
    {
        if ((!concurrent && !mPassiveRagdollReplays.empty()) || mPassiveRagdollReplays.contains(ptr.mRef)
            || mPassiveRagdollReplays.size() >= 8 || mPassiveRagdollProfile == nullptr
            || (maximumFrames && (*maximumFrames == 0 || *maximumFrames > RagdollCore::MaximumReplayFrames)))
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto recording = std::make_unique<PassiveRagdollReplayRecording>();
        recording->mRef = ptr.mRef;
        recording->mMaximumFrames = maximumFrames;
        recording->mReplay.mMetadata.mSeed = seed;
        recording->mReplay.mMetadata.mProfileHash = RagdollCore::hashProfile(*mPassiveRagdollProfile);
        recording->mReplay.mMetadata.mFixedTimeStep = mPhysicsDt;
        recording->mReplay.mMetadata.mWorkerThreadCount = mPhysicsJobSystem->GetMaxConcurrency();
        recording->mReplay.mMetadata.mCollisionSteps = cCollisionSteps;
        recording->mReplay.mBodyCount = static_cast<std::uint32_t>(found->second->mRagdoll->getBodyCount());
        if (found->second->mPowered)
        {
            const std::uint64_t inputCount = RagdollCore::PoweredReplayGlobalInputChannels
                + static_cast<std::uint64_t>(recording->mReplay.mBodyCount)
                    * RagdollCore::PoweredReplayPoseChannelsPerBody;
            if (inputCount > RagdollCore::MaximumReplayChannels)
                return false;
            recording->mReplay.mInputCount = static_cast<std::uint32_t>(inputCount);
            recording->mReplay.mControllerStateCount = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTINUOUS_SWING") != nullptr
                ? RagdollCore::ContinuousSwingReplayControllerStateChannels : RagdollCore::PoweredReplayControllerStateChannels;
        }
        const auto& captured = *found->second;
        const auto& options = captured.mReplayCreationOptions;
        const auto& root = options.mRootPosition;
        const auto& rotation = options.mRootRotation;
        const auto& motion = captured.mReplayCreationMotion;
        Log(Debug::Info) << std::dec << std::setprecision(17)
            << "RAGDOLL_REPLAY_RIG schema=1 recovery_event_schema=2 direct_event_schema=1 seed=" << seed
            << " start_step=" << mJoltStepSerial << " controller_steps=" << captured.mFixedSteps
            << " profile_id=" << mPassiveRagdollProfile->mId
            << " profile_hash=" << RagdollCore::hashProfile(*mPassiveRagdollProfile)
            << " mass=" << options.mTotalMass << " scale=" << options.mUniformScale
            << " root=" << root.GetX() << ',' << root.GetY() << ',' << root.GetZ()
            << " rotation=" << rotation.GetX() << ',' << rotation.GetY() << ',' << rotation.GetZ() << ',' << rotation.GetW()
            << " velocity=" << motion.mLinearVelocity.GetX() << ',' << motion.mLinearVelocity.GetY() << ',' << motion.mLinearVelocity.GetZ()
            << " angular_velocity=" << motion.mAngularVelocity.GetX() << ',' << motion.mAngularVelocity.GetY() << ',' << motion.mAngularVelocity.GetZ();
        for (std::size_t i = 0; i < captured.mReplayCreationSkeleton.mBones.size(); ++i)
        {
            const auto& bone = captured.mReplayCreationSkeleton.mBones[i];
            const auto& t = bone.mModelTransform;
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_REPLAY_BONE index=" << i << " name=" << std::quoted(bone.mName)
                << " parent=" << bone.mParent
                << " position=" << t.mTranslation.GetX() << ',' << t.mTranslation.GetY() << ',' << t.mTranslation.GetZ()
                << " rotation=" << t.mRotation.GetX() << ',' << t.mRotation.GetY() << ',' << t.mRotation.GetZ() << ',' << t.mRotation.GetW();
        }
        mPassiveRagdollReplays.emplace(ptr.mRef, std::move(recording));
        return true;
    }

    std::optional<PassiveRagdollReplayResult> PhysicsSystem::finishPassiveRagdollReplay(const MWWorld::ConstPtr* ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (!ptr && mPassiveRagdollReplays.size() != 1)
            return std::nullopt;
        const auto found = ptr ? mPassiveRagdollReplays.find(ptr->mRef) : mPassiveRagdollReplays.begin();
        if (found == mPassiveRagdollReplays.end())
            return std::nullopt;
        auto recording = std::move(found->second);
        mPassiveRagdollReplays.erase(found);
        if (recording->mFailed)
            return std::nullopt;
        auto data = RagdollCore::serializeReplay(recording->mReplay);
        if (!data)
            return std::nullopt;

        const RagdollCore::ReplayMetadata& metadata = recording->mReplay.mMetadata;
        PassiveRagdollReplayResult result;
        result.mFirstFallingFrame = recording->mFirstFallingFrame;
        result.mVersion = metadata.mVersion;
        result.mSeed = metadata.mSeed;
        result.mProfileHash = metadata.mProfileHash;
        result.mFixedTimeStep = metadata.mFixedTimeStep;
        result.mWorkerThreadCount = metadata.mWorkerThreadCount;
        result.mCollisionSteps = metadata.mCollisionSteps;
        result.mInputCount = recording->mReplay.mInputCount;
        result.mControllerStateCount = recording->mReplay.mControllerStateCount;
        result.mBodyCount = recording->mReplay.mBodyCount;
        result.mFrameCount = recording->mReplay.mFrames.size();
        result.mData = std::move(*data);
        return result;
    }

#ifdef OPENMW_RAGDOLL_DEV_API
    RagdollProfile::AnimationCycleSample PhysicsSystem::sampleRagdollAnimationCycle(const MWWorld::ConstPtr& ptr,
        const SceneUtil::KeyframeHolder& source, std::string_view group, std::string_view accumulationBone,
        const osg::Vec3f& accumulationAxes, std::size_t sampleCount) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPoseBinding)
        {
            RagdollProfile::AnimationCycleSample result;
            result.mError = "Actor has no ragdoll skeleton binding";
            return result;
        }
        return found->second->mPoseBinding->sampleAnimationCycle(source, group, accumulationBone,
            Misc::Convert::toJolt<JPH::Vec3>(accumulationAxes), sampleCount);
    }

    bool PhysicsSystem::samplePoweredRecoveryTarget(const MWWorld::ConstPtr& ptr,
        const SceneUtil::KeyframeHolder& source, float time, std::string_view accumulationBone,
        const osg::Vec3f& accumulationAxes)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mPoseBinding)
            return false;
        auto& entry = *found->second;
        entry.mSampledRecoveryTarget.reset();
        std::vector<RagdollCore::Transform> pose;
        if (!entry.mPoseBinding->sampleAnimationPose(source, time, pose, accumulationBone,
                Misc::Convert::toJolt<JPH::Vec3>(accumulationAxes))
            || pose.size() != entry.mRagdoll->getBodyCount())
            return false;
        entry.mSampledRecoveryTarget = std::move(pose);
        if (entry.mSampledRecoveryTraceCount++ < 120)
            Log(Debug::Warning) << "RAGDOLL_RECOVERY_SOURCE time=" << time;
        return true;
    }

    bool PhysicsSystem::requestPoweredRagdollRecovery(const MWWorld::ConstPtr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mControllerOutput
            || found->second->mControllerOutput->mMode != RagdollCore::ActiveControllerMode::Fallen)
            return false;
        auto& entry = *found->second;
        // A previous standing/stop handover is not the source pose of a new
        // rise. Otherwise the ordinary motor path overwrites the recovery's
        // leg targets with cached pre-fall joint angles every fixed step.
        entry.mStandingLegPose.reset();
        entry.mHandover.reset();
        entry.mRecoveryHandoverPending = false;
        entry.mRecoveryRequested = true;
        if (mPassiveRagdollReplays.contains(ptr.mRef))
            Log(Debug::Info) << std::dec
                << "RAGDOLL_REPLAY_RECOVERY_REQUEST schema=1 integer_radix=10"
                << " player=" << (ptr == MWMechanics::getPlayer()) << " next_step=" << mJoltStepSerial;
        return true;
    }

    std::optional<RagdollCore::CombatState> PhysicsSystem::getRagdollCombatState(
        const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return std::nullopt;
        const auto& entry = *found->second;
        return RagdollCore::makeCombatState(entry.mPowered,
            entry.mControllerOutput ? &*entry.mControllerOutput : nullptr, mJoltStepSerial);
    }

    void PhysicsSystem::requestRagdollAiRiposte(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
            found->second->mRiposteGranted = 0.5f;
    }

    void PhysicsSystem::requestRagdollAiStrike(const MWWorld::ConstPtr& ptr, bool opener, std::uint32_t key,
        float minWind, float awayLine, float targetGap, RagdollCore::ThreatStrikePlan strikePlan)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
        {
            auto& entry = *found->second;
            entry.mStrikeOpener = opener;
            entry.mStrikeOpenerKey = key;
            entry.mStrikeOpenerWind = minWind;
            entry.mStrikeAwayLine = awayLine;
            entry.mStrikeOpenerJabs = entry.mJabCount;
            entry.mPendingStrikePlan = strikePlan;
            const MWWorld::Ptr actor = entry.getPtr();
            const int level = !actor.isEmpty() && actor.getClass().isActor()
                ? actor.getClass().getCreatureStats(actor).getLevel()
                : 1;
            const float rank = entry.aiThreatRank();
            float gap = targetGap;
            if (!(gap >= 0.0f) && entry.mHscFoe && entry.mTorsoBodyIndex && entry.mCurrentPhysicsPoseCaptured)
            {
                if (const auto torso
                    = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *entry.mTorsoBodyIndex))
                    gap = std::hypot(entry.mHscFoe->GetX() - torso->GetX(), entry.mHscFoe->GetY() - torso->GetY());
            }
            entry.beginAiStrikeTrack(level, rank, std::max(0.0f, gap));
            entry.mAiStrikePending = true;
            entry.mAiStrikePendingTime = 0.0f;
            // Do not let a lingering post-parry or idle weapon guard eat this click.
            if (!entry.mShield)
            {
                entry.mGuardActive = false;
                entry.mAiGuardRaiseIn = -1.0f;
                entry.mAiGuardLowerIn = -1.0f;
                entry.mAiGuardHoldFor = 0.0f;
                entry.mAiParryWait = nullptr;
            }
        }
    }

    bool PhysicsSystem::isRagdollAiStrikeBlocked(const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return false;
        const auto& e = *found->second;
        if (!e.currentBodyLifecycle().mAllowsNewStrike)
            return true;
        if (RagdollCore::aiThreatEnabled() && e.aiThreatRank() >= 0.15f && e.mFightThroughGranted <= 0.0f
            && (e.mBal3.lastChoice().mReason == RagdollCore::BalanceV3Reason::CannotCapture
                || e.mStaggerPosture.active() || e.mHitStun.active()))
            return true;
        const bool wheelBusy = e.mAiStrikePending || e.mWheel.comboLeft() > 0
            || (e.mWheel.stage() != RagdollCore::WheelStage::Guard
                && !(e.mWheel.stage() == RagdollCore::WheelStage::Recover && e.mWheel.recoveringFromBlock()));
        if (e.mHscActive && (e.bareFistPlannerActive() ? e.mFistPlanner.anyBusy() : wheelBusy))
            return true;
        return false;
    }

    void PhysicsSystem::requestRagdollAiFightThrough(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
            found->second->mFightThroughGranted = 0.5f;
    }

    bool PhysicsSystem::canActorGetUpRoll(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f& direction, bool allowAfterBlow) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return false;
        return found->second->canGetUpRollAlong(JPH::Vec3(direction.x(), direction.y(), 0.0f), allowAfterBlow);
    }

    bool PhysicsSystem::beginActorGetUpRoll(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f& direction, bool allowAfterBlow)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return false;
        return found->second->beginGetUpRoll(JPH::Vec3(direction.x(), direction.y(), 0.0f), allowAfterBlow);
    }

    bool PhysicsSystem::beginActorGetUpStrikeBack(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return false;
        auto& entry = *found->second;
        entry.mGetUpReactState = PassiveRagdollEntry::GetUpReactState::StruckBack;
        entry.mGetUpStrikePending = true;
        entry.mGetUpStrikeTimer = 0.0f;
        entry.mFightThroughGranted = std::max(entry.mFightThroughGranted, 0.65f);
        entry.mLastBearings = 0.0f;
        if (!entry.mShield)
            entry.mGuardActive = false;
        // If already in BlendBack or nearly upright at the end of GettingUp, finish
        // recovery straight into Standing so the ordinary attack starts right away.
        using Mode = RagdollCore::ActiveControllerMode;
        if (entry.mControllerOutput && entry.mControllerInput && entry.mSupportEstimate
            && (entry.mSupportEstimate->mLeftFootSupported || entry.mSupportEstimate->mRightFootSupported))
        {
            const Mode mode = entry.mControllerOutput->mMode;
            float standH = entry.mPelvisHeightOutput.mTargetHeight.value_or(68.0f);
            if (standH < 45.0f)
                standH = 68.0f;
            if ((mode == Mode::BlendBack && entry.mControllerInput->mPelvisUpDot >= 0.65f)
                || (mode == Mode::GettingUp && entry.mControllerInput->mPelvisUpDot >= 0.78f
                    && entry.mControllerInput->mPelvisHeight >= 0.72f * standH
                    && (!entry.mActiveGetUpTrack || entry.mGetUpTrackPlayer.phase() >= 0.78f)))
            {
                entry.finishGetUpForReaction("strike");
                return true;
            }
        }
        return entry.mControllerOutput
            && (entry.mControllerOutput->mMode == Mode::Standing || entry.mControllerOutput->mMode == Mode::Bracing);
    }

    void PhysicsSystem::clearActorGetUpStrikePending(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
        {
            found->second->mGetUpStrikePending = false;
            found->second->mGetUpStrikeTimer = 0.0f;
        }
    }

    void PhysicsSystem::markActorGetUpDeclined(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
        {
            found->second->mGetUpReactState = PassiveRagdollEntry::GetUpReactState::Declined;
            found->second->mGetUpStrikePending = false;
            found->second->mGetUpStrikeTimer = 0.0f;
        }
    }

    std::pair<float, float> PhysicsSystem::drawActorGetUpReactRolls(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return { 0.5f, 0.5f };
        return found->second->drawGetUpReactRolls();
    }

    bool PhysicsSystem::requestRagdollDodge(const MWWorld::ConstPtr& ptr, std::optional<osg::Vec3f> direction)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return false;
        const bool forceRoll = direction && direction->z() > 0.5f;
        if (forceRoll && found->second->rollOwnsBody())
            return true;
        std::optional<JPH::Vec3> wanted;
        if (direction && (direction->x() * direction->x() + direction->y() * direction->y()) > 1e-4f)
            wanted = JPH::Vec3(direction->x(), direction->y(), 0.0f);
        found->second->requestDodge(wanted, forceRoll);
        return true;
    }

    bool PhysicsSystem::cycleRagdollGrip(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        return found != mPassiveRagdolls.end() && found->second->cycleGrip();
    }

    void PhysicsSystem::markRagdollParryWon(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end())
            found->second->mAiSinceParryWon = 0.0f;
    }

    void PhysicsSystem::requestRagdollAiGuard(const MWWorld::ConstPtr& ptr, float seconds)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found != mPassiveRagdolls.end() && std::isfinite(seconds))
            found->second->mAiGuardHoldFor = std::max(found->second->mAiGuardHoldFor, seconds);
    }

    bool PassiveRagdollEntry::playerShoveProtected() const
    {
        if (getPtr() != MWMechanics::getPlayer() || !mPowered || !mControllerOutput)
            return false;
        using Mode = RagdollCore::ActiveControllerMode;
        const Mode mode = mControllerOutput->mMode;
        if (mode == Mode::Falling || mode == Mode::Fallen || mode == Mode::GettingUp || mode == Mode::BlendBack)
            return true;
        return mSinceDownFinished < 1.0f;
    }

    std::optional<RagdollCore::DuelBodyView> PhysicsSystem::getRagdollDuelView(const MWWorld::ConstPtr& ptr) const
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return std::nullopt;
        const auto& entry = *found->second;
        RagdollCore::DuelBodyView view;
        view.mTipSpeed = entry.mDuelTipSpeed;
        view.mSinceFast = entry.mDuelSinceFast;
        view.mSinceBounce = entry.mDuelSinceImpact;
        view.mArmed = entry.mWeapon && entry.mWeapon->mAttached;
        view.mWeaponReach = view.mArmed ? std::max(entry.mWeapon->tipDistanceFromHand(), 0.0f) : 0.0f;
        view.mWheel = entry.mHscActive;
        view.mHitsTaken = entry.mAiHitsTaken;
        view.mWindingUp = entry.mHscActive && entry.mAttackStage == PassiveRagdollEntry::AttackStage::Wind;
        // AI-02 item 1a: the wheel attack outlasts the AI's attack flag (the
        // cut came 0.4-0.8 s after it, while stepping out): the tactics read it.
        // Report the true active stage (Wind=1, Cut=2, non-block Recover=3)
        // first, and only bridge the 1-frame Guard handoff (stage 0) during a
        // pending click or queued combo cut so tactics never see a false idle
        // flicker while still seeing Cut=2 on a combo's 2nd and 3rd blows.
        if (entry.mHscActive)
        {
            using Stage = PassiveRagdollEntry::AttackStage;
            view.mWheelStage = entry.mAttackStage == Stage::Wind                                          ? 1
                : entry.mAttackStage == Stage::Cut                                                        ? 2
                : (entry.mAttackStage == Stage::Recover && !entry.mWheel.recoveringFromBlock())           ? 3
                                                                                                          : 0;
        }
        if (view.mWheelStage == 0
            && (entry.mAiStrikePending
                || (entry.mHscActive && (entry.mWheel.comboLeft() > 0 || entry.mWheel.comboQueued()))))
            view.mWheelStage = 1;
        view.mBurstBlows = entry.mNpcFlurryBlows;
        view.mBurstCooldown = entry.mNpcFlurryCooldown;
        view.mGuardBroken = entry.mClashLockout > 0.0f;
        view.mGettingBearings = entry.mLastBearings > 0.0f;
        // RXN2_HOLD_CAPSULE holds the AI only while the capsule follows the
        // stepping feet (the stance follow; test phase 11-26: in a catch or a
        // brace it does not follow, and held still the capsule was left
        // 280-290 u behind, then jumped 535-556 u at once).
        // Balance V3 stage 4: the capsule follows the body, so the AI is never
        // held (its move is the body's desired velocity, zeroed in a plan).
        view.mStaggerPlanActive = entry.mStaggerPosture.active() && (entry.mStanceFollow > 0.0f || entry.mBodyLeading)
            && !entry.capsuleFollowsBodyActor();
        view.mSinceParryWon = entry.mAiSinceParryWon;
        // The blade's side (NPC dodges): its tip across the body's facing.
        if (entry.mDuelTipPoint && entry.mPelvisBodyIndex && entry.mCurrentPhysicsPoseCaptured)
            if (const auto pelvis = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *entry.mPelvisBodyIndex))
            {
                const float yaw = ptr.getRefData().getPosition().rot[2];
                const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
                view.mTipSide = JPH::Vec3(*entry.mDuelTipPoint - *pelvis).Dot(right);
            }
        view.mStaggered = entry.mReactionV2Step.mTier >= RagdollCore::ReactionTier::Stagger
            || entry.mReactionV2Step.mWeaponArmBusy;
        if (entry.mControllerOutput)
        {
            using Mode = RagdollCore::ActiveControllerMode;
            const Mode mode = entry.mControllerOutput->mMode;
            view.mOffBalance = mode == Mode::Stumbling;
            // RXN-02 M6: a leg giving out (REACTION_V2_LEG) is an opening.
            view.mOffBalance = view.mOffBalance
                    || std::max(entry.mReactionV2Step.mLegGiveOut[0], entry.mReactionV2Step.mLegGiveOut[1]) >= 0.5f;
            view.mDown = mode == Mode::Falling || mode == Mode::Fallen || mode == Mode::GettingUp
                || mode == Mode::BlendBack;
            if (RagdollCore::getUpReactEnabled())
            {
                view.mGetUpReactArmed = entry.mGetUpReactState == PassiveRagdollEntry::GetUpReactState::Armed;
                view.mGetUpLateReady = entry.isInLateGetUpForReaction();
                view.mGetUpBlendBack = mode == Mode::BlendBack;
                view.mGetUpPostStand = (mode == Mode::Standing || mode == Mode::Bracing)
                    && entry.mSinceDownFinished <= 1.2f && !entry.rollOwnsBody();
                view.mGetUpRolling = entry.mRollFromGetUp && entry.rollOwnsBody();
                view.mGetUpStrikePending = entry.mGetUpStrikePending;
                view.mGetUpRecentBlow = entry.mGetUpLastBlowAge < 0.35f;
                view.mGetUpBlowDirX = entry.mGetUpLastBlowDir.GetX();
                view.mGetUpBlowDirY = entry.mGetUpLastBlowDir.GetY();
            }
        }
        const auto bal3Reason = entry.mBal3.lastChoice().mReason;
        // Really going over, not the single steps that catch every small push:
        // holding for those kept a strong fighter from attacking (12-17).
        view.mBalanceStepping = view.mOffBalance || entry.mStaggerPosture.active() || entry.mHitStun.active()
            || bal3Reason == RagdollCore::BalanceV3Reason::CannotCapture;
        return view;
    }

    std::optional<PoweredRagdollRecoveryState> PhysicsSystem::getPoweredRagdollRecoveryState(
        const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered)
            return std::nullopt;
        PoweredRagdollRecoveryState result;
        if (found->second->mControllerOutput && found->second->mControllerOutput->mRecoveryDirection)
        {
            result.mFaceUp
                = *found->second->mControllerOutput->mRecoveryDirection == RagdollCore::RecoveryDirection::FaceUp;
        }
        result.mAnimationStarted = found->second->mRecoveryAnimationStarted;
        result.mAnimationFinished = found->second->mRecoveryAnimationFinished;
        return result;
    }

    bool PhysicsSystem::setPoweredRagdollRecoveryAnimationStarted(const MWWorld::ConstPtr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mControllerOutput
            || !found->second->mControllerOutput->mRecoveryDirection || found->second->mRecoveryAnimationStarted)
            return false;
        found->second->mRecoveryAnimationStarted = true;
        return true;
    }

    bool PhysicsSystem::setPoweredRagdollRecoveryAnimationFinished(const MWWorld::ConstPtr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mRecoveryAnimationStarted
            || found->second->mRecoveryAnimationFinished)
            return false;
        found->second->mRecoveryAnimationFinished = true;
        return true;
    }

    std::optional<float> PhysicsSystem::finishPoweredRagdollRecovery(const MWWorld::Ptr& ptr)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered
            || !found->second->mRecoveryAnimationFinished || !found->second->mControllerOutput
            || found->second->mControllerOutput->mMode != RagdollCore::ActiveControllerMode::Standing
            || !found->second->mCurrentPhysicsPoseCaptured)
            return std::nullopt;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        auto& entry = *found->second;
        // The controller requires sustained supported standing. A timeout
        // cannot transfer ownership to animation or resurrect the capsule.
        if (mPassiveRagdollReplays.contains(ptr.mRef))
            Log(Debug::Info) << std::dec << "RAGDOLL_REPLAY_RECOVERY_FINISH integer_radix=10"
                << " player=" << (ptr == MWMechanics::getPlayer())
                << " next_step=" << mJoltStepSerial;
        // R3 (11-25 night, research falls.md 4): nothing marked a fallen actor
        // standing again; the fall -> standing time is read from this line.
        Log(Debug::Info) << "RAGDOLL_GETUP_END actor=" << ptr.getCellRef().getRefId()
                         << " since_fall=" << entry.mFallDecidedTime;
        entry.mSinceGetUp = 0.0f;
        // Second Wind on get-up: once a knocked-out / fallen fighter climbs back to
        // their feet, smoothly build fatigue back up toward 20% over ~2 s instead of
        // jumping instantly, so Round 2 is a real exchange without an abrupt bar snap.
        if (!ptr.isEmpty() && ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (!stats.isDead())
            {
                const MWMechanics::DynamicStat<float> fat = stats.getFatigue();
                const float budget = RagdollCore::beginGetUpSecondWind(fat.getCurrent(), fat.getModified());
                if (budget > 0.0f)
                    mGameplay->mSecondWindRemaining[ptr.mRef] = budget;
                else
                    mGameplay->mSecondWindRemaining.erase(ptr.mRef);
            }
            else
                mGameplay->mSecondWindRemaining.erase(ptr.mRef);
        }
        entry.mStandingLegPose = entry.mCurrentPhysicsPose;
        entry.mRecoveryHandoverPending = true;
        entry.mRecoveryRequested = false;
        entry.mRecoveryAnimationStarted = false;
        entry.mRecoveryAnimationFinished = false;
        float yaw = ptr.getRefData().getPosition().rot[2];
        // Player facing is input intent (and camera direction), not a pose
        // to inherit from a fallen body. The persistent rig turns toward that
        // intent through its normal locomotion controller after recovery.
        if (entry.mControllerObservationInitialized && std::isfinite(entry.mHeadingError))
        {
            const float physicalYaw = yaw - entry.mHeadingError;
            if (ptr == MWMechanics::getPlayer())
                entry.mSteering.mFacing = JPH::Vec3(std::sin(physicalYaw), std::cos(physicalYaw), 0.0f);
            else
                yaw = physicalYaw;
        }
        return yaw;
    }

    bool PhysicsSystem::consumePoweredRagdollRecoveryCancel(const MWWorld::ConstPtr& ptr)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mCancelRecoveryAnimation)
            return false;
        found->second->mCancelRecoveryAnimation = false;
        return true;
    }

    void PhysicsSystem::failPoweredRagdollControl(const MWWorld::ConstPtr& ptr)
    {
        if (const auto found = mPassiveRagdolls.find(ptr.mRef);
            found != mPassiveRagdolls.end() && found->second->mPowered)
            found->second->failPoweredControl(__LINE__);
    }
#endif

    void PhysicsSystem::recordPassiveRagdollReplayFrame()
    {
        const auto record = [&](PassiveRagdollReplayRecording& recording) {
            if (recording.mFailed)
                return;
            if (recording.mMaximumFrames
                && recording.mReplay.mFrames.size() >= *recording.mMaximumFrames)
                return;
            const auto found = mPassiveRagdolls.find(recording.mRef);
            if (found == mPassiveRagdolls.end() || !found->second->mCurrentPhysicsPoseCaptured)
            {
                recording.mFailed = true;
                return;
            }

            const PassiveRagdollEntry& entry = *found->second;
            if (entry.mCurrentPhysicsPose.mBodyTransforms.size() != entry.mRagdoll->getBodyCount())
            {
                recording.mFailed = true;
                return;
            }

            RagdollCore::ReplayFrame frame;
            frame.mStepIndex = recording.mReplay.mFrames.size();
            if (recording.mFirstFallingFrame < 0 && entry.mControllerOutput
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp))
                recording.mFirstFallingFrame = static_cast<std::int64_t>(frame.mStepIndex);
            if (entry.mPowered)
            {
                if (!entry.mMotorTargetCaptured
                    || entry.mMotorTargetPose.mBodyTransforms.size() != entry.mRagdoll->getBodyCount()
                    || !entry.mControllerOutput || !entry.mSupportEstimate)
                {
                    recording.mFailed = true;
                    return;
                }
                const auto appendVec3 = [](std::vector<float>& values, JPH::Vec3Arg value) {
                    values.push_back(value.GetX());
                    values.push_back(value.GetY());
                    values.push_back(value.GetZ());
                };
                frame.mInputs.reserve(recording.mReplay.mInputCount);
                appendVec3(frame.mInputs, entry.mTargetHorizontalVelocity);
                appendVec3(frame.mInputs, entry.mRawTargetHorizontalVelocity);
                appendVec3(frame.mInputs, entry.mSteering.facing());
                frame.mInputs.push_back(entry.mLastRecoveryAnimationFinishedInput ? 1.0f : 0.0f);
                for (const RagdollCore::Transform& target : entry.mMotorTargetPose.mBodyTransforms)
                {
                    appendVec3(frame.mInputs, target.mTranslation);
                    frame.mInputs.push_back(target.mRotation.GetX());
                    frame.mInputs.push_back(target.mRotation.GetY());
                    frame.mInputs.push_back(target.mRotation.GetZ());
                    frame.mInputs.push_back(target.mRotation.GetW());
                }

                frame.mControllerState.resize(RagdollCore::PoweredReplayControllerStateChannels);
                const auto setControllerState = [&](RagdollCore::PoweredReplayControllerChannel channel, float value) {
                    frame.mControllerState[static_cast<std::size_t>(channel)] = value;
                };
                using Channel = RagdollCore::PoweredReplayControllerChannel;
                setControllerState(Channel::Mode, static_cast<float>(entry.mControllerOutput->mMode));
                setControllerState(Channel::TimeInMode, entry.mControllerOutput->mTimeInMode);
                setControllerState(Channel::GaitPhase, 0.0f);
                setControllerState(Channel::TimeInGaitPhase, 0.0f);
                setControllerState(Channel::GaitPhaseProgress, 0.0f);
                setControllerState(Channel::SwingFootLifted, 0.0f);
                setControllerState(Channel::LeftFootSupported, entry.mSupportEstimate->mLeftFootSupported ? 1.0f : 0.0f);
                setControllerState(Channel::RightFootSupported, entry.mSupportEstimate->mRightFootSupported ? 1.0f : 0.0f);
                setControllerState(
                    Channel::CenterOfMassSupported, entry.mSupportEstimate->mCenterOfMassSupported ? 1.0f : 0.0f);
                setControllerState(Channel::GaitPhaseTimedOut, 0.0f);
                if (recording.mReplay.mControllerStateCount == RagdollCore::ContinuousSwingReplayControllerStateChannels)
                {
                    // Only the removed reference walker kept a swing history.
                    const auto history = RagdollCore::encodeSwingTrajectoryHistory(std::nullopt);
                    if (!history) { recording.mFailed = true; return; }
                    frame.mControllerState.insert(frame.mControllerState.end(), history->begin(), history->end());
                }
            }
            frame.mBodies.reserve(entry.mRagdoll->getBodyCount());
            const JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
            for (std::size_t i = 0; i < entry.mRagdoll->getBodyCount(); ++i)
            {
                const JPH::BodyID bodyId = entry.mRagdoll->getBodyId(i);
                if (bodyId.IsInvalid())
                {
                    recording.mFailed = true;
                    return;
                }
                RagdollCore::ReplayBodyState body;
                body.mTransform = entry.mCurrentPhysicsPose.mBodyTransforms[i];
                body.mLinearVelocity = bodies.GetLinearVelocity(bodyId);
                body.mAngularVelocity = bodies.GetAngularVelocity(bodyId);
                frame.mBodies.push_back(body);
            }
            const auto replayRoot = entry.mRagdoll->getReferencePosition();
            const auto replayRotation = entry.mExperimentalReferenceRotation;
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_REPLAY_FRAME frame=" << frame.mStepIndex << " step=" << mJoltStepSerial << " seed=" << recording.mReplay.mMetadata.mSeed
                << " root=" << replayRoot.GetX() << ',' << replayRoot.GetY() << ',' << replayRoot.GetZ()
                << " rotation=" << replayRotation.GetX() << ',' << replayRotation.GetY() << ',' << replayRotation.GetZ() << ',' << replayRotation.GetW();
            recording.mReplay.mFrames.push_back(std::move(frame));
        };
        for (auto& [ref, recording] : mPassiveRagdollReplays)
            record(*recording);
    }


    osg::Vec3f PhysicsSystem::getPassiveRagdollStumble(const MWWorld::ConstPtr& ptr) const
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || found->second->stumbleWalkHanded() <= 0.0f
            || !found->second->mRagdoll || !found->second->mRagdoll->isRootKinematic())
            return osg::Vec3f();
        const JPH::Vec3 d = found->second->mSoftRootStumbleDirection;
        return osg::Vec3f(d.GetX(), d.GetY(), 0.0f);
    }

    void PhysicsSystem::notePassiveRagdollSmallHop(const MWWorld::ConstPtr& ptr)
    {
        if (const auto found = mPassiveRagdolls.find(ptr.mRef); found != mPassiveRagdolls.end())
            found->second->mSmallHopTime = 1.2f;
    }

    void PhysicsSystem::setPassiveRagdollJumpChargeCoil(const MWWorld::ConstPtr& ptr, float coil)
    {
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        found->second->mJumpChargeCoil = std::isfinite(coil) ? std::clamp(coil, 0.0f, 1.0f) : 0.0f;
    }

}
