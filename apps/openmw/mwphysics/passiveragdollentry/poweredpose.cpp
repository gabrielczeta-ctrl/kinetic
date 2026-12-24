// PassiveRagdollEntry: poweredpose implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 6 of 12: the powered target pose and the powered root.
        auto PassiveRagdollEntry::capturePoweredTarget(std::uint64_t nextPhysicsStep) -> bool
    {
        mSupportGripReadySample = false;
        if (!mPowered || mPoseBinding == nullptr)
            return false;
        std::vector<RagdollCore::Transform> target;
        const bool recovering = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        const bool motorsReleased = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen);
        bool authoredTargetCaptured = false;
        if (recovering && mSampledRecoveryTarget)
            target = *mSampledRecoveryTarget;
        else if (!(authoredTargetCaptured = mPoseBinding->captureAnimationPose(target))
            && !mPoseBinding->capturePose(target))
        {
            // Animation groups can change on the same frame that the
            // physical controller enters a fall. Falling and Fallen do
            // not consume a motor target at all, so preserve the last
            // validated target until a driven mode resumes. In a driven
            // mode the same gap remains bounded and fails safely.
            if (motorsReleased && mMotorTargetCaptured)
                return true;
            if (mMotorTargetCaptured && ++mPoweredTargetCaptureFailureCount <= 6)
                return true;
            return false;
        }
        if (target.size() != mPoseBindingBodyCount)
            return false;
        if (mWeapon)
        {
            RagdollCore::Transform weapon;
            if (mWeapon->mAttached)
            {
                if (mWeapon->mHandBody >= target.size())
                    return false;
                weapon = target[mWeapon->mHandBody];
                weapon.mTranslation += weapon.mRotation * mWeapon->mCenterFromHand;
                weapon.mRotation = (weapon.mRotation * mMurderTurn).Normalized(); // GRIP-05 murder-stroke
            }
            else
            {
                if (!mCurrentPhysicsPoseCaptured
                    || mWeapon->mWeaponBody >= mCurrentPhysicsPose.mBodyTransforms.size())
                    return false;
                // The detached body remains owned by this ragdoll until
                // actor cleanup. Preserve its last physical pose only to
                // keep the full target transaction well-formed; its
                // disabled grip constraint consumes no target or force.
                weapon = mCurrentPhysicsPose.mBodyTransforms[mWeapon->mWeaponBody];
            }
            target.push_back(weapon);
        }
        if (mShield)
        {
            if (mShield->mForearmBody >= target.size())
                return false;
            RagdollCore::Transform shield = target[mShield->mForearmBody];
            shield.mTranslation += shield.mRotation * mShield->mCenterFromForearm;
            target.push_back(shield);
        }
        if (target.size() != mRagdoll->getBodyCount())
            return false;
        mPoweredTargetCaptureFailureCount = 0;
        if (mMotorTargetCaptured)
            mPreviousMotorTargetPose = mMotorTargetPose;
        mMotorTargetPose.mBodyTransforms = std::move(target);
        mMotorTargetCaptured = true;
        observeBalanceAnimationInput(authoredTargetCaptured, recovering && mSampledRecoveryTarget.has_value(), nextPhysicsStep);
        if (mSupportGripEnabled)
        {
            const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr());
            mSupportGripReadySample = authoredTargetCaptured && animation && animation->upperBodyReady()
                && mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle;
        }
#ifdef OPENMW_RAGDOLL_DEV_API
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_ANIMATION_INPUT_TRACE"))
        {
            ++mAnimationInputSerial;
            if (mAnimationInputSerial <= 3600)
            {
                const auto tracePose = [&](const RagdollCore::RagdollPose& pose, std::uint64_t serial) {
                    for (std::size_t body = 0; body < pose.mBodyTransforms.size(); ++body)
                    {
                        const auto& t = pose.mBodyTransforms[body];
                        Log(Debug::Info) << std::dec << std::setprecision(17)
                            << "RAGDOLL_ANIMATION_INPUT schema=1 player=" << (getPtr() == MWMechanics::getPlayer())
                            << " actor=" << getPtr().getCellRef().getRefId()
                            << " serial=" << serial << " next_step=" << nextPhysicsStep
                            << " body=" << body << " bodies=" << pose.mBodyTransforms.size()
                            << " position=" << t.mTranslation.GetX() << ',' << t.mTranslation.GetY() << ',' << t.mTranslation.GetZ()
                            << " rotation=" << t.mRotation.GetX() << ',' << t.mRotation.GetY() << ',' << t.mRotation.GetZ() << ',' << t.mRotation.GetW();
                    }
                };
                if (mAnimationInputSerial == 1 && mPreviousMotorTargetPose)
                    tracePose(*mPreviousMotorTargetPose, 0);
                tracePose(mMotorTargetPose, mAnimationInputSerial);
            }
            else if (mAnimationInputSerial == 3601)
                Log(Debug::Info) << "RAGDOLL_ANIMATION_INPUT_TRUNCATED player=" << (getPtr() == MWMechanics::getPlayer());
        }
#endif
        return true;
    }


        auto PassiveRagdollEntry::captureLocomotionTarget(const Actor& actor, float frameDuration,
        std::uint64_t nextPhysicsStep, unsigned renderFrame) -> bool
    {
        mLocomotionInterrupted = false;
        if (balanceMeasurementEnabled())
            clearPendingBalanceIntent("uncaptured");
        if (mStaggerPosture.active() && !currentBodyLifecycle().mIsStandingControlled)
            mStaggerPosture.reset();
        if (!mPowered)
            return false;
        const osg::Vec3f velocity = actor.getQueuedWorldVelocity();
        if (!velocity.valid())
        {
            if (balanceMeasurementEnabled())
                clearPendingBalanceIntent("invalid-queued-velocity");
            return false;
        }
        observeBalanceQueuedIntent(velocity, nextPhysicsStep, renderFrame);
        // The actor's own intent: its movement settings (the player's
        // keys, the AI's command) as well as the queued velocity - a hit
        // state zeroes the queued velocity while the player still holds
        // forward (sentinel: a skid step after a walking push, 3.05 s).
        {
            const auto& movement = getPtr().getClass().getMovementSettings(getPtr());
            mQueuedInputSpeed = std::max(std::hypot(velocity.x(), velocity.y()),
                128.0f * std::hypot(movement.mPosition[0], movement.mPosition[1]));
            // Its direction too (round 2 A, E: a stagger judges balance
            // against the body's own travel): the queued velocity, or the
            // movement settings turned by the facing when they ask more.
            const JPH::Vec3 queued(velocity.x(), velocity.y(), 0.0f);
            const JPH::Vec3 forward = reactionForward();
            const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
            const JPH::Vec3 settingsAsk
                = (right * movement.mPosition[0] + forward * movement.mPosition[1]) * 128.0f;
            // A hit zeroes the queued velocity and the settings say only
            // the way (128 u/s at most): then the recent travel speed.
            mQueuedInputVelocity = queued.Length() >= settingsAsk.Length()
                ? queued
                : settingsAsk.NormalizedOr(JPH::Vec3::sZero()) * std::max(settingsAsk.Length(), mStopTravelSpeed);
            if (mSpellHitRecoilTime > 0.0f && getPtr() != MWMechanics::getPlayer())
            {
                mQueuedInputSpeed = 0.0f;
                mQueuedInputVelocity = JPH::Vec3::sZero();
            }
        }
        // A hit interrupts: hold the request at zero while the stun
        // lasts, so the victim stops driving forward and spends the
        // moment balancing. Balance authority is untouched, so the
        // physics still decides whether it absorbs, staggers or falls.
        // The interruption lasts exactly as long as the stun. Flagging the
        // frame on which the stun runs out left one tick that was
        // interrupted but no longer stunned, and the kinematic root reads
        // that combination as a knock-down: every stagger ended in a fall.
        if (mHitStun.active())
            mHitStun.step(frameDuration);
        if (mHitStun.active())
        {
            mLocomotionInterrupted = true;
            mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
            return true;
        }
        decayHitReaction(frameDuration);
        if (mStaggerPosture.active() || mSpellHitRecoilTime > 0.0f || mantling()
            || (rollOwnsBody() && !rollGivesKeysBack()))
        {
            mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
            return true;
        }
        constexpr float locomotionDeadZone = 1.0f;
        const bool wasLocomoting
            = mRawTargetHorizontalVelocity.LengthSq() > locomotionDeadZone * locomotionDeadZone;
        JPH::Vec3 target(velocity.x(), velocity.y(), 0.0f);
        if (mDazeTime > 0.0f)
            target *= 0.5f;
        const bool isLocomoting = target.LengthSq() > locomotionDeadZone * locomotionDeadZone;
        if (!isLocomoting)
            target = JPH::Vec3::sZero();
        if (!wasLocomoting && isLocomoting && mMotorTargetCaptured)
        {
            mLocomotionBasePose = mPreviousMotorTargetPose ? *mPreviousMotorTargetPose : mMotorTargetPose;
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_STEP_TRACE"))
            {
                static unsigned samples = 0;
                for (std::size_t body = 0; body < mLocomotionBasePose->mBodyTransforms.size() && samples < 128; ++body)
                {
                    ++samples;
                    const auto& pose = mLocomotionBasePose->mBodyTransforms[body];
                    Log(Debug::Info) << "RAGDOLL_START_REFERENCE actor=" << getPtr().getCellRef().getRefId()
                        << " step=" << mFixedSteps << " body=" << body
                        << " previous=" << mPreviousMotorTargetPose.has_value()
                        << " position=" << pose.mTranslation.GetX() << ',' << pose.mTranslation.GetY()
                        << ',' << pose.mTranslation.GetZ()
                        << " rotation=" << pose.mRotation.GetX() << ',' << pose.mRotation.GetY()
                        << ',' << pose.mRotation.GetZ() << ',' << pose.mRotation.GetW();
                }
            }
        }
        else if (wasLocomoting && !isLocomoting)
            // Holding this until the FILTERED velocity also reached zero
            // was tried and measured neutral: the scripted-path stop
            // passed 1 of 5 either way. The discontinuity is real - the
            // steering filter keeps braking after the raw request drops,
            // so the plan's reference pose does change mid-deceleration -
            // but it is not what fails that test. See
            // docs/ragdoll/history/stop-base-pose-2026-09-07.txt.
            mLocomotionBasePose.reset();
        // OPENMW_RAGDOLL_ASK_SLEW "NPC,player" (u/s^2; council of 18 Dec): the asked velocity changes
        // at most this fast (the AI's request jumps at once, 50 reversals in 3.5 min of duels, and
        // the push follows it at 20/s up to 1.45 g). The stun and stagger zeroing above stay
        // immediate. 0 = no limit, as before.
        static const auto slew_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_ASK_SLEW", v);
            return v;
        });
        if (const float rate = slew_tuned.get()[getPtr() == MWMechanics::getPlayer() ? 1 : 0];
            rate > 0.0f && frameDuration > 0.0f)
        {
            const JPH::Vec3 change = target - mRawTargetHorizontalVelocity;
            const float most = rate * frameDuration;
            if (const float length = change.Length(); length > most)
                target = mRawTargetHorizontalVelocity + change * (most / length);
        }
        mRawTargetHorizontalVelocity = target;
        return true;
    }


        auto PassiveRagdollEntry::bodyLeadsSettings() -> const std::array<bool, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<bool, 3>>([] {
            std::array<bool, 3> v{ false, false, false };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BODY_LEADS"))
            {
                int a = 0, b = 0, c = 0;
                const int n = std::sscanf(text, "%d,%d,%d", &a, &b, &c);
                v = { n >= 1 && a != 0, n >= 2 ? b != 0 : n >= 1 && a != 0, n >= 3 ? c != 0 : n >= 1 && a != 0 };
            }
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::bodyLeadsNow() const -> bool
    {
        const auto& on = bodyLeadsSettings();
        if (!mSituationKnown || !mControllerOutput)
            return false;
        if (!getPtr().isEmpty())
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            if (world && (world->isSwimming(getPtr()) || world->isFlying(getPtr())))
                return false;
        }
        if (isPhysicalSwimming() || mSwimBlend > 0.05f)
            return false;
        const auto mode = mControllerOutput->mMode;
        if (mode != RagdollCore::ActiveControllerMode::Standing && mode != RagdollCore::ActiveControllerMode::Bracing
            && mode != RagdollCore::ActiveControllerMode::Stumbling)
            return false;
        // Rolling, dodging, or stumble catching: the capsule follows the
        // body immediately (zero debounce lag) so the soft root never pulls
        // the actor back to the starting spot mid-dodge.
        if (rollLeads() || stumbleCatching() || mDodgeTime > 0.0f || mFootwork.mOn || mFootworkFollow)
            return true;
        // A commanded jump keeps the capsule's travel (user 10-30 play:
        // "jumping while running doesnt conserve the running momentum" -
        // jumps count as real drops, so the capsule followed the lagging
        // body through the air and lost 16-60% of a run's speed).
        // OPENMW_RAGDOLL_JUMP_KEEPS_TRAVEL=0 = the body leads jumps too.
        static const auto jumpKeeps_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_JUMP_KEEPS_TRAVEL");
            return !(text && std::atoi(text) == 0);
        });
        const bool jumping = jumpKeeps_tuned.get() && mJumpCommanded > 0.0f;
        return (on[0] && mSituation.mAirTime > 0.1f && inRealDrop() && !jumping)
            || ((on[1] || slopeStanceSettings().mOn) && mSituation.mCapsuleSliding)
            || (on[2] && mStaggerPosture.active())
            // LEGS_LEAD: walking, the legs set the speed (debounced).
            || mLegsLeadCapsule;
    }

    // Round 4 B2 (synchronizePoweredRoot): "seconds, trunk release s".
        auto PassiveRagdollEntry::rxn2SettleSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_RXN2_SETTLE", v);
            return v;
        });
        return value_tuned.get();
    }

    // Balance V3 stage 4 (BALANCE-V3-DESIGN.md; root-causes.md part 2
    // section 3; controller-map.md (b), conflicts b-1..b-6): a powered
    // NPC's capsule is computed from its body (ragdollcore capsulefollow),
    // the only writer; the stumble walk, STAGGER_SETTLE's capsule side, the
    // stance follow, body leads and its debounce, the leashes, the anchor
    // yield, the stop carry and the AI's stagger hold are off for it, and
    // the root leads the pelvis by the desired velocity instead of pulling
    // it to the capsule (root.inl). The player only from stage 7, and
    // then by OPENMW_RAGDOLL_BAL7_CAPSULE: by default only while a balance
    // reaction runs (balancev3.inl balanceV7CapsuleFollows; STAGE7-PLAN.md
    // section 2: full stage 4 would make every start and stop the legs'
    // work, input lag under his camera).
        auto PassiveRagdollEntry::capsuleFollowsBodyActor() const -> bool
    {
        if (!RagdollCore::balanceV3At(4) || !mPowered)
            return false;
        if (getPtr() != MWMechanics::getPlayer())
            return true;
        return balanceV7CapsuleFollows();
    }

    // CAPSULE4's numbers, or the player's copy (CAPSULE4_PLAYER).
        auto PassiveRagdollEntry::capsuleFollowSettingsHere() const -> const RagdollCore::CapsuleFollowSettings&
    {
        static const auto npc_tuned
            = RagdollCore::tuned<RagdollCore::CapsuleFollowSettings>([] { return RagdollCore::capsuleFollowSettings(); });
        static const auto player_tuned = RagdollCore::tuned<RagdollCore::CapsuleFollowSettings>(
            [] { return RagdollCore::capsuleFollowPlayerSettings(); });
        return getPtr() == MWMechanics::getPlayer() ? player_tuned.get() : npc_tuned.get();
    }

    // ... and now: upright on a held root (falls, get-ups, rolls and
    // mantles keep their own capsule rules).
        auto PassiveRagdollEntry::capsuleFollowsBodyNow() const -> bool
    {
        if (!capsuleFollowsBodyActor() || !mRagdoll || !mRagdoll->isRootKinematic() || !mControllerOutput)
            return false;
        // Jumps, drop-rolls, mantles, swimming, and levitating keep their
        // own capsule rules so body-led locomotion never drags aerial or
        // swimming movement backward.
        if (mJumpAirborne || mJumpCommanded > 0.0f || mSoftRootJumpWindow > 0.0f || rollOwnsBody() || mantling())
            return false;
        if (const auto world = MWBase::Environment::get().getWorld();
            !getPtr().isEmpty() && (world->isSwimming(getPtr()) || world->isFlying(getPtr())))
            return false;
        const auto mode = mControllerOutput->mMode;
        return mode == RagdollCore::ActiveControllerMode::Standing
            || mode == RagdollCore::ActiveControllerMode::Bracing
            || mode == RagdollCore::ActiveControllerMode::Stumbling;
    }

    // Stage 4's capsule: the support centre toward the whole-body centre
    // of mass (both from this step's telemetry), capped at the body's
    // speed plus CAPSULE4's margin. Returns the new reference (z = the
    // movement solver's).
        auto PassiveRagdollEntry::capsuleFollowReference(const RagdollCore::RagdollTelemetry& telemetry,
        const osg::Vec3d& actorPosition, float dt) -> JPH::RVec3
    {
        // From the last reference (where this rule left the capsule), not
        // where the movement solver moved it this frame on the AI's
        // command; the solver's height (ground, steps) is kept.
        const JPH::RVec3 reference = mRagdoll->getReferencePosition();
        const JPH::RVec3 capsule(reference.GetX(), reference.GetY(), actorPosition.z());
        const auto& masses = mRagdoll->getBodyMasses();
        double mass = 0.0;
        JPH::RVec3 com = JPH::RVec3::sZero();
        JPH::Vec3 momentum = JPH::Vec3::sZero();
        for (std::size_t body = 0; body < telemetry.mBodies.size() && body < masses.size(); ++body)
        {
            if (isDetachedWeaponBody(body))
                continue;
            com += telemetry.mBodies[body].mPosition * masses[body];
            momentum += telemetry.mBodies[body].mMotion.mLinearVelocity * masses[body];
            mass += masses[body];
        }
        if (!(mass > 0.0) || !mLeftLeg || !mRightLeg || mLeftLeg->mFoot >= telemetry.mBodies.size()
            || mRightLeg->mFoot >= telemetry.mBodies.size())
            return capsule;
        com /= mass;
        const JPH::Vec3 velocity = momentum / static_cast<float>(mass);
        const RagdollCore::CapsuleFollowSettings& settings = capsuleFollowSettingsHere();
        RagdollCore::CapsuleFollowInput in;
        in.mCapsule = capsule;
        in.mCom = com;
        in.mFeet = { telemetry.mBodies[mLeftLeg->mFoot].mPosition, telemetry.mBodies[mRightLeg->mFoot].mPosition };
        in.mContact = { mSupportEstimate && mSupportEstimate->mLeftFootSupported,
            mSupportEstimate && mSupportEstimate->mRightFootSupported };
        in.mBodyVelocity = JPH::Vec3(velocity.GetX(), velocity.GetY(), 0.0f);
        in.mBodySpeed = std::hypot(velocity.GetX(), velocity.GetY());
        in.mMoving = in.mBodySpeed > 30.0f
            || std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()) > 15.0f;
        in.mDt = dt;
        // The clip's same point (its feet's middle toward its centre of
        // mass) from the capsule: the animation pose is placed on the
        // current reference, so a body standing as the clip stands keeps
        // its capsule.
        {
            const RagdollCore::RagdollPose& clip = motorBasePose();
            double clipMass = 0.0;
            JPH::RVec3 clipCom = JPH::RVec3::sZero();
            for (std::size_t body = 0; body < masses.size(); ++body)
            {
                if (isDetachedWeaponBody(body))
                    continue;
                if (const auto p = mRagdoll->getWorldBodyPosition(clip, body))
                {
                    clipCom += *p * masses[body];
                    clipMass += masses[body];
                }
            }
            const auto clipLeft = mRagdoll->getWorldBodyPosition(clip, mLeftLeg->mFoot);
            const auto clipRight = mRagdoll->getWorldBodyPosition(clip, mRightLeg->mFoot);
            if (clipMass > 0.0 && clipLeft && clipRight)
            {
                clipCom /= clipMass;
                const JPH::RVec3 feet = (*clipLeft + *clipRight) * 0.5;
                const double w = settings.mComWeight;
                in.mClipOffset = JPH::Vec3(static_cast<float>(feet.GetX() + (clipCom.GetX() - feet.GetX()) * w - capsule.GetX()),
                    static_cast<float>(feet.GetY() + (clipCom.GetY() - feet.GetY()) * w - capsule.GetY()), 0.0f);
            }
        }
        RagdollCore::CapsuleFollowSettings runtimeSettings = settings;
        if (runtimeSettings.mSmoothing <= 0.0f)
            runtimeSettings.mSmoothing = (getPtr() == MWMechanics::getPlayer()) ? 0.095f : 0.055f;
        const RagdollCore::CapsuleFollowResult r = RagdollCore::followCapsule(in, runtimeSettings);
        JPH::RVec3 placed = r.mPlaced;
        // Sweep horizontally against static geometry before placing the
        // capsule so leaning near walls, corners, or posts cannot embed
        // the capsule, while stepping over low risers/curbs, sliding
        // tangentially past pillars/urns, and resyncing if the ragdoll
        // walks around an obstacle onto verified open ground.
        if (mSurfaceQuery)
        {
            const JPH::Vec3 delta(static_cast<float>(placed.GetX() - capsule.GetX()),
                static_cast<float>(placed.GetY() - capsule.GetY()), 0.0f);
            const float moveLen = delta.Length();
            if (moveLen > 0.25f)
            {
                constexpr float capsulePad = 22.0f;
                const auto probeHorizontal = [&](const JPH::RVec3& from, const JPH::Vec3& dir, float len,
                                                 JPH::Vec3& hitNormal) {
                    float allowed = len;
                    hitNormal = JPH::Vec3::sZero();
                    float chestAllowed = len;
                    const JPH::RVec3 chestFrom(from.GetX(), from.GetY(), from.GetZ() + 50.0);
                    if (const auto chestWall = mSurfaceQuery(chestFrom, dir, len + capsulePad))
                    {
                        if (!(len > 35.0f && chestWall->second.GetZ() > 0.68f))
                        {
                            const float hitDist = JPH::Vec3(chestWall->first - chestFrom).Dot(dir);
                            chestAllowed = std::min(chestAllowed, std::max(0.0f, hitDist - capsulePad));
                            if (chestAllowed < allowed)
                            {
                                allowed = chestAllowed;
                                hitNormal = chestWall->second;
                            }
                        }
                    }
                    const JPH::RVec3 shinFrom(from.GetX(), from.GetY(), from.GetZ() + 18.0);
                    if (const auto shinWall = mSurfaceQuery(shinFrom, dir, len + capsulePad))
                    {
                        if (shinWall->second.GetZ() <= 0.68f)
                        {
                            const float hitDist = JPH::Vec3(shinWall->first - shinFrom).Dot(dir);
                            const float shinAllowed = std::max(0.0f, hitDist - capsulePad);
                            if (shinAllowed < allowed)
                            {
                                // If chest height is clear and walkable ground exists at the destination
                                // within step-up/down height, the low hit is a stair riser or threshold.
                                bool stepRiser = false;
                                if (chestAllowed >= len - 0.1f)
                                {
                                    const JPH::RVec3 destTop(from.GetX() + dir.GetX() * len,
                                        from.GetY() + dir.GetY() * len, from.GetZ() + 52.0);
                                    if (const auto floor = mSurfaceQuery(destTop, -JPH::Vec3::sAxisZ(), 96.0f))
                                    {
                                        const double dz = floor->first.GetZ() - from.GetZ();
                                        stepRiser = floor->second.GetZ() >= 0.68f && dz <= 34.0 && dz >= -36.0;
                                    }
                                }
                                if (!stepRiser)
                                {
                                    allowed = shinAllowed;
                                    hitNormal = shinWall->second;
                                }
                            }
                        }
                    }
                    return allowed;
                };

                const JPH::Vec3 dir = delta / moveLen;
                JPH::Vec3 blockNormal = JPH::Vec3::sZero();
                const float allowed = probeHorizontal(capsule, dir, moveLen, blockNormal);
                if (allowed < moveLen)
                {
                    placed.SetX(capsule.GetX() + dir.GetX() * allowed);
                    placed.SetY(capsule.GetY() + dir.GetY() * allowed);
                    // Tangential slide along the blocking surface so pillars,
                    // urns, and door jambs deflect the capsule instead of freezing it.
                    blockNormal.SetZ(0.0f);
                    if (blockNormal.LengthSq() > 1e-4f)
                    {
                        blockNormal = blockNormal.Normalized();
                        const JPH::Vec3 rem = delta - dir * allowed;
                        const JPH::Vec3 slide = rem - blockNormal * rem.Dot(blockNormal);
                        const float slideLen = slide.Length();
                        if (slideLen > 0.5f)
                        {
                            const JPH::Vec3 slideDir = slide / slideLen;
                            JPH::Vec3 slideNormal = JPH::Vec3::sZero();
                            const float slideAllowed = probeHorizontal(placed, slideDir, slideLen, slideNormal);
                            if (slideAllowed > 0.1f)
                            {
                                placed.SetX(placed.GetX() + slideDir.GetX() * slideAllowed);
                                placed.SetY(placed.GetY() + slideDir.GetY() * slideAllowed);
                            }
                        }
                    }
                    // Detached-capsule escape: if the ragdoll has walked around a
                    // pillar/urn onto open walkable ground (gap > 48 u), resync the
                    // capsule directly to r.mPlaced once open ground is verified.
                    const float remainingGap = static_cast<float>(
                        std::hypot(r.mPlaced.GetX() - placed.GetX(), r.mPlaced.GetY() - placed.GetY()));
                    if (r.mGap > 48.0f && remainingGap > 24.0f)
                    {
                        const double minFootZ = std::min(in.mFeet[0].GetZ(), in.mFeet[1].GetZ());
                        const JPH::RVec3 floorStart(
                            r.mPlaced.GetX(), r.mPlaced.GetY(), std::max(com.GetZ(), minFootZ + 48.0) + 12.0);
                        if (const auto floor = mSurfaceQuery(floorStart, -JPH::Vec3::sAxisZ(), 140.0f))
                        {
                            const double floorZ = floor->first.GetZ();
                            if (floor->second.GetZ() >= 0.65f && std::abs(floorZ - minFootZ) <= 36.0)
                            {
                                bool openAir = true;
                                const JPH::RVec3 chestAt(r.mPlaced.GetX(), r.mPlaced.GetY(), floorZ + 50.0);
                                for (const JPH::Vec3& card : { JPH::Vec3(1.0f, 0.0f, 0.0f),
                                         JPH::Vec3(-1.0f, 0.0f, 0.0f), JPH::Vec3(0.0f, 1.0f, 0.0f),
                                         JPH::Vec3(0.0f, -1.0f, 0.0f) })
                                {
                                    if (const auto nearWall = mSurfaceQuery(chestAt, card, 16.0f))
                                    {
                                        if (nearWall->second.GetZ() <= 0.68f
                                            && JPH::Vec3(nearWall->first - chestAt).Length() < 12.0f)
                                        {
                                            openAir = false;
                                            break;
                                        }
                                    }
                                }
                                if (openAir)
                                {
                                    placed.SetX(r.mPlaced.GetX());
                                    placed.SetY(r.mPlaced.GetY());
                                    if (std::abs(floorZ - capsule.GetZ()) > 8.0)
                                        placed.SetZ(floorZ);
                                }
                            }
                        }
                    }
                }
            }
        }
        // RAGDOLL_CAPSULE4: on a gap over 10 u (4 a second at most), and
        // twice a second while the NPC fights.
        mCapsule4LogClock += dt;
        mCapsule4FightClock += dt;
        const MWWorld::Ptr ptr = getPtr();
        const bool fighting = ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat();
        const bool severeCapsuleGap = r.mGap >= 38.0f && mCapsule4LogClock >= 0.25f;
        if (severeCapsuleGap
            || (verboseTelemetryEnabled()
                && ((r.mGap > 10.0f && mCapsule4LogClock >= 0.25f) || (fighting && mCapsule4FightClock >= 0.5f))))
        {
            mCapsule4LogClock = 0.0f;
            mCapsule4FightClock = 0.0f;
            Log(Debug::Info) << "RAGDOLL_CAPSULE4 actor=" << ptr.getCellRef().getRefId() << " serial=" << mSerial
                             << " gap=" << r.mGap << " support=" << r.mSupport.GetX() << ',' << r.mSupport.GetY()
                             << " supported=" << r.mSupported << " com=" << com.GetX() << ',' << com.GetY()
                             << " capsule=" << placed.GetX() << ',' << placed.GetY()
                             << " speed=" << in.mBodySpeed << " asked="
                             << std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY())
                             << " capped=" << r.mCapped;
        }
        return placed;
    }

    // The capsule's last part, shared by every rule: the mantle's place,
    // the poses rebased on the new reference, and the actor placed there
    // when a rule moved it (`place`) or a mantle holds it.
        auto PassiveRagdollEntry::placePoweredReference(Actor& actor, JPH::RVec3 newReference, bool place) -> bool
    {
        const auto mantle = mantleCapsule();
        const auto wallRun = !mantle ? wallRunCapsule() : std::nullopt;
        if (mantle)
            newReference = *mantle;
        else if (wallRun)
            newReference = *wallRun;
        const JPH::Quat newRotation = Misc::Convert::toJolt(poweredActorRotation(getPtr()));

        RagdollCore::RagdollPose previous = mPreviousPhysicsPose;
        RagdollCore::RagdollPose current = mCurrentPhysicsPose;
        if ((!previous.mBodyTransforms.empty() && !mRagdoll->rebaseModelPose(previous, newReference, newRotation))
            || (mCurrentPhysicsPoseCaptured && !mRagdoll->rebaseModelPose(current, newReference, newRotation))
            || !mRagdoll->setReferenceTransform(newReference, newRotation))
            return false;

        mPreviousPhysicsPose = std::move(previous);
        mCurrentPhysicsPose = std::move(current);
        mExperimentalReferenceRotation = newRotation;
        mPoweredReferencePlaced = (place || mantle || wallRun);
        if (mPoweredReferencePlaced)
        {
            actor.setPoweredRagdollPosition(osg::Vec3f(static_cast<float>(newReference.GetX()),
                static_cast<float>(newReference.GetY()), static_cast<float>(newReference.GetZ())));
        }
        const osg::Vec3f synchronizedActorPosition = actor.getPhysicsPosition();
        mSynchronizedActorPosition = JPH::RVec3(
            synchronizedActorPosition.x(), synchronizedActorPosition.y(), synchronizedActorPosition.z());
        return true;
    }

        auto PassiveRagdollEntry::synchronizePoweredRoot(Actor& actor, float dt,
        const RagdollCore::RagdollTelemetry* cachedTelemetry) -> bool
    {
        if (!mPowered || !mMotorTargetCaptured || !mPelvisBodyIndex
            || *mPelvisBodyIndex >= mMotorTargetPose.mBodyTransforms.size())
            return false;

        RagdollCore::RagdollTelemetry localTelemetry;
        const RagdollCore::RagdollTelemetry* telemetryPtr = cachedTelemetry;
        if (!telemetryPtr)
        {
            if (!mRagdoll->captureTelemetry(localTelemetry))
                return false;
            telemetryPtr = &localTelemetry;
        }
        const RagdollCore::RagdollTelemetry& telemetry = *telemetryPtr;
        if (*mPelvisBodyIndex >= telemetry.mBodies.size())
            return false;
        const RagdollCore::RagdollPose& rootTarget = motorBasePose();
        const auto targetPosition = mRagdoll->getWorldBodyPosition(rootTarget, *mPelvisBodyIndex);
        if (!targetPosition)
            return false;

        const osg::Vec3d actorPosition = actor.getPosition();
        JPH::RVec3 newReference(actorPosition.x(), actorPosition.y(), actorPosition.z());
        // A kinematic root means gameplay owns the actor's translation;
        // the physical pelvis must not drag the reference (or the actor)
        // while the root follows the actor. After a release the root is
        // dynamic again and the physical body resumes ownership.
        const bool poweredLocomotionOwnsHorizontalRoot = mRagdoll
            && !mRagdoll->isRootKinematic()
            && mControllerOutput && mControllerOutput->mDriveJointMotors
            && !mTargetHorizontalVelocity.IsNearZero();
        // Getting up (and blending back) the root is held to the actor plus
        // the get-up clip's pelvis offset. Letting the pelvis carry the
        // actor there too closed a loop - the target ran ahead as fast as
        // the body followed it: the get-up slid the body 150-265 units
        // (path 400-590) at up to 430 units/s ("getting up takes like a
        // huge slinging slide motion", user 2026-09-28). While the root is
        // held the actor stays; a released root still carries it.
        // OPENMW_RAGDOLL_GETUP_FOLLOW=1 restores the old follow.
        static const auto getUpFollow_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GETUP_FOLLOW");
            return text && std::atoi(text) != 0;
        });
        static const auto& getUpFollow = getUpFollow_tuned.get();
        const bool recovering = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        const bool physicsOwnsHorizontalRoot = mControllerOutput
            && (poweredLocomotionOwnsHorizontalRoot
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen
                || (recovering && (getUpFollow || !mRagdoll || !mRagdoll->isRootKinematic())));
        // Swimming and levitating belong 100% to OpenMW's 3D MovementSolver:
        // never let ground capsule-follow, bodyLeads, feetLeash, or anchorYield
        // drag the actor capsule back toward a floating/swimming ragdoll body.
        {
            const MWBase::World* syncWorld = MWBase::Environment::get().getWorld();
            const bool swimOrFly = isPhysicalSwimming() || mSwimBlend > 0.05f
                || (!getPtr().isEmpty() && syncWorld != nullptr
                    && (syncWorld->isSwimming(getPtr()) || syncWorld->isFlying(getPtr())));
            if (swimOrFly)
            {
                mLegsLeadCapsule = false;
                mLegsLeadDebounce = RagdollCore::GateDebounceState{};
                mBodyLeading = false;
                mStaggerSettle = 0.0f;
                mStaggerSettling = 0.0f;
                mStanceFollow = 0.0f;
                mAnchorYieldTimer = 0.0f;
                mAnchorYielding = false;
                mStopHandingOff = false;
                mStopAbsorb = JPH::Vec3::sZero();
                mTurnLeashTime = 0.0f;
                mTurnLeashHeading.reset();
                mSoftRootStumbleTime = 0.0f;
                mCapsule4Lead.reset();
                mCapsule4JumpFade = JPH::Vec3::sZero();
                mLeashLastShare = 0.0f;
                mLeashLastWhy = 'w';
                return placePoweredReference(actor, newReference, false);
            }
        }
        // Balance V3 stage 4: the capsule from the body, the one writer
        // (none of the rules below runs; their state is cleared so none
        // resumes when the stage-4 rule lets go: a fall, a get-up).
        if (!physicsOwnsHorizontalRoot && capsuleFollowsBodyNow())
        {
            mLegsLeadCapsule = false;
            mLegsLeadDebounce = RagdollCore::GateDebounceState{};
            mBodyLeading = false;
            mStaggerSettle = 0.0f;
            mStaggerSettling = 0.0f;
            mStanceFollow = 0.0f;
            mAnchorYieldTimer = 0.0f;
            mAnchorYielding = false;
            mStopHandingOff = false;
            mTurnLeashTime = 0.0f;
            mTurnLeashHeading.reset();
            mLeashLastShare = 0.0f;
            mLeashLastWhy = '4';
            // Stage 7: the player's follow ends with his reaction; the
            // blow's stumble walk must not then resume and carry his
            // capsule along the blow (NPCs never walk it at stage 4).
            if (getPtr() == MWMechanics::getPlayer())
                mSoftRootStumbleTime = 0.0f;
            const JPH::RVec3 placed = capsuleFollowReference(telemetry, actorPosition, dt);
            newReference.SetX(placed.GetX());
            newReference.SetY(placed.GetY());
            return placePoweredReference(actor, newReference, true);
        }
        // The physical pelvis carries the capsule while a stagger settles
        // (STAGGER_SETTLE below; STAGGER_FOLLOW, never on in play, deleted 10-07).
        bool staggerFollow = false;
        // PGC-03 A3, body-led movement: while airborne, while the capsule
        // slides on steep ground, or in a hard stagger the body leads and
        // the capsule follows it horizontally (as in a fall), so the
        // capsule no longer carries an upright body down a slope or drags
        // a staggering one back. The capsule keeps its vertical (ground
        // collision, step-downs). OPENMW_RAGDOLL_BODY_LEADS = "air, slide,
        // stagger" (1 = on each; unset = off).
        {
            static const auto debounce_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                std::array<float, 2> v{ 0.1f, 0.15f };
                RagdollCore::tuningList("OPENMW_RAGDOLL_LEAD_DEBOUNCE", v);
                return v;
            });
            const auto& debounce = debounce_tuned.get();
            mLegsLeadCapsule
                = RagdollCore::debounceGate(mLegsLeadDebounce, mLegsLeading, debounce[0], debounce[1], dt);
        }
        const bool bodyLeads = !physicsOwnsHorizontalRoot && bodyLeadsNow();
        if (bodyLeads != mBodyLeading)
        {
            mBodyLeading = bodyLeads;
            static const auto leadTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_BODY_LEADS_TRACE") != nullptr; });
            if (leadTrace_tuned.get())
                Log(Debug::Info) << "RAGDOLL_BODY_LEADS actor=" << getPtr().getCellRef().getRefId() << " on=" << bodyLeads
                                 << " air=" << mSituation.mAirborne << " slide=" << mSituation.mCapsuleSliding
                                 << " stagger=" << mStaggerPosture.active();
        }
        // Stagger settle (10-05): the helper still brakes the stagger, but
        // once the body has stopped (pelvis below 20 u/s, at least 0.15 s
        // after the hit) the capsule moves to it, eased over 0.15 s, so the
        // helper does not then drag the body back to where it was hit
        // (NEARPUSH-01 standing: pulled back 20-100 units).
        // OPENMW_RAGDOLL_STAGGER_SETTLE (seconds after a hit it may start;
        // 0 = off).
        float settleShare = 1.0f;
        if (mStaggerSettle > 0.0f && !physicsOwnsHorizontalRoot && mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Stumbling))
        {
            mStaggerSettleTime += dt;
            const JPH::Vec3 v = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity;
            if (mStaggerSettling > 0.0f
                || (mStaggerSettleTime > 0.15f && std::hypot(v.GetX(), v.GetY()) < 20.0f))
            {
                // The share of the remaining gap closed this step.
                settleShare = std::clamp(dt / std::max(dt, 0.15f - mStaggerSettling), 0.0f, 1.0f);
                mStaggerSettling += dt;
                staggerFollow = true;
                if (mStaggerSettling >= 0.15f)
                    mStaggerSettle = 0.0f;
            }
            else if (mStaggerSettleTime > mStaggerSettle)
                mStaggerSettle = 0.0f;
        }
        // Round 4 B2 (bench 25 Nov, chest front solid: the trunk swung 16.6
        // deg back past upright after the stagger step; SOFT_ROOT=0 removed
        // it): the capsule stayed where the blow found the body while the
        // feet stepped away, so when the plan ended the root pulled the
        // pelvis back toward the attacker. BODY_LEADS' stagger follow puts
        // the capsule on the pelvis, not on the feet, and only while the
        // plan runs: no pull at all during the plan, the full pull back at
        // its end (settled 9 -> 5 of 28). Here, during a plan and for
        // `seconds` after it (until the pelvis is slow for 0.3 s), with both
        // feet down the capsule eases (0.25 s) so the clip's stance stands
        // on the feet where they are: the root then holds the pelvis over
        // the new stance. OPENMW_RAGDOLL_RXN2_SETTLE = "seconds, trunk
        // release s" (0 = off; the second value is ReactionSettings::
        // mTrunkRelease).
        bool stanceFollow = false;
        JPH::Vec3 stanceMove = JPH::Vec3::sZero();
        // RXN2_HOLD_CAPSULE: a fighting NPC's capsule follows its stepping
        // feet this way (0.6 s past the plan) when RXN2_SETTLE is off.
        // Test phase 11-26: putting it on the pelvis instead (BODY_LEADS'
        // stagger follow) took the root's pull from over the feet, and 12
        // of 128 guard plans gave up on lean and fell (0 of 136 off).
        const float settleWindow = rxn2SettleSettings()[0] > 0.0f ? rxn2SettleSettings()[0]
            : staggerHoldApplies()                                ? 0.6f
                                                                  : 0.0f;
        if (const float window = settleWindow; window > 0.0f && !physicsOwnsHorizontalRoot && dt > 0.0f && mLeftLeg
            && mRightLeg && mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing))
        {
            const JPH::Vec3 v = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity;
            if (mStaggerPosture.active())
            {
                if (mStanceFollow <= 0.0f)
                    mStanceFollowMoved = 0.0f;
                mStanceFollow = window;
                mStanceSlow = 0.0f;
            }
            else if (mStanceFollow > 0.0f)
            {
                mStanceFollow -= dt;
                mStanceSlow = std::hypot(v.GetX(), v.GetY()) < 15.0f ? mStanceSlow + dt : 0.0f;
                if (mStanceSlow >= 0.3f || mStanceFollow <= 0.0f)
                {
                    mStanceFollow = 0.0f;
                    Log(Debug::Info) << "RAGDOLL_RXN2_SETTLE actor=" << getPtr().getCellRef().getRefId()
                                     << " end=" << (mStanceSlow >= 0.3f ? "slow" : "time")
                                     << " moved=" << mStanceFollowMoved;
                }
            }
            const bool swinging = mFootfallLibrary
                && (mFootfallLibrary->feet()[0].mSwinging || mFootfallLibrary->feet()[1].mSwinging);
            if (mStanceFollow > 0.0f && !swinging)
            {
                const auto targetLeft = mRagdoll->getWorldBodyPosition(rootTarget, mLeftLeg->mFoot);
                const auto targetRight = mRagdoll->getWorldBodyPosition(rootTarget, mRightLeg->mFoot);
                const std::size_t lf = mLeftLeg->mFoot, rf = mRightLeg->mFoot;
                if (targetLeft && targetRight && lf < telemetry.mBodies.size() && rf < telemetry.mBodies.size())
                {
                    const JPH::RVec3 real = (telemetry.mBodies[lf].mPosition + telemetry.mBodies[rf].mPosition) * 0.5;
                    const JPH::RVec3 clip = (*targetLeft + *targetRight) * 0.5;
                    const float share = std::clamp(dt / 0.25f, 0.0f, 1.0f);
                    stanceMove = JPH::Vec3(static_cast<float>(real.GetX() - clip.GetX()) * share,
                        static_cast<float>(real.GetY() - clip.GetY()) * share, 0.0f);
                    stanceFollow = !stanceMove.IsNearZero(1e-6f);
                    mStanceFollowMoved += stanceMove.Length();
                }
            }
        }
        // K2_CAPSULE_LEASH (user bookmark 11-05: "a lot of slingshotting the
        // model with the capsule at least at high speed"; that session ran
        // the capsule at 547 u/s with the pelvis 100-110 u behind it, then
        // the body snapped up at ~770 u/s when the capsule stopped): the
        // capsule waits for the body - more than `leash` units ahead of the
        // physical pelvis, it is drawn back to that distance - only at a
        // run (the asked speed over 250 u/s) with the feet supported: at a
        // walk off a drop it pulled the stepping body over (the stairs
        // drop-off fell 2 of 2). 0 = off.
        // R3 Movement (11-25, ragdollcore roottarget.hpp capsuleLeashShare):
        // it holds through a run's flight, so the gap no longer builds up
        // to be drawn back at once (the guards' 53-101 u capsule jumps).
        // OPENMW_RAGDOLL_LEASH_FLIGHT = seconds (0 = supported only).
        double leashShare = 0.0;
        {
            static const auto leash_tuned = RagdollCore::tuned<RagdollCore::CapsuleLeashSettings>([] {
                RagdollCore::CapsuleLeashSettings v;
                v.mFlight = std::max(0.0f, weaponDriveSetting("OPENMW_RAGDOLL_LEASH_FLIGHT", v.mFlight));
                v.mWalkLeash = std::max(0.0f, weaponDriveSetting("OPENMW_RAGDOLL_LEASH_WALK", v.mWalkLeash));
                v.mMaxStep = std::max(0.0f, weaponDriveSetting("OPENMW_RAGDOLL_LEASH_STEP", v.mMaxStep));
                return v;
            });
            RagdollCore::CapsuleLeashInput in;
            in.mAsked = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            const JPH::RVec3 lag = telemetry.mBodies[*mPelvisBodyIndex].mPosition - *targetPosition;
            in.mGap = static_cast<float>(std::hypot(lag.GetX(), lag.GetY()));
            in.mSupported = mSituation.mSupported;
            in.mAirborne = mSituation.mAirborne;
            in.mAirTime = mSituation.mAirTime;
            in.mRealDrop = in.mAirborne && inRealDrop();
            in.mOtherwiseFollowed = physicsOwnsHorizontalRoot || staggerFollow || bodyLeads;
            leashShare = RagdollCore::capsuleLeashShare(in, leash_tuned.get());
            // For RAGDOLL_CAPSULE_JUMP: why the leash held or not this step.
            mLeashLast = in;
            mLeashLastShare = static_cast<float>(leashShare);
            mLeashLastWhy = physicsOwnsHorizontalRoot ? 'o' : staggerFollow ? 's' : bodyLeads ? 'l' : '-';
        }
        // K2_BLOW_TRACE: the capsule against the body after a blow.
        if (mBlowTrack > 0.0f)
        {
            mBlowTrack -= dt;
            if (++mBlowTrackSteps % 4 == 0)
            {
                const JPH::RVec3 pelvis = telemetry.mBodies[*mPelvisBodyIndex].mPosition;
                const JPH::Vec3 v = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity;
                Log(Debug::Info) << "RAGDOLL_BLOW_TRACK actor=" << getPtr().getCellRef().getRefId()
                                 << " left=" << mBlowTrack << " capsule=" << actorPosition.x() << ','
                                 << actorPosition.y() << " pelvis=" << pelvis.GetX() << ',' << pelvis.GetY()
                                 << " gap=" << std::hypot(pelvis.GetX() - targetPosition->GetX(), pelvis.GetY() - targetPosition->GetY())
                                 << " speed=" << std::hypot(v.GetX(), v.GetY()) << " asked="
                                 << std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY())
                                 << " plan=" << mStaggerPosture.active() << " settle=" << staggerFollow
                                 << " share=" << settleShare << " leash=" << leashShare << " leads=" << bodyLeads
                                 << " owns=" << physicsOwnsHorizontalRoot
                                 << " walk=" << stumbleWalkHanded() << '/' << mSoftRootStumbleTime
                                 << " mode=" << static_cast<int>(mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Standing);
            }
        }
        if (physicsOwnsHorizontalRoot || staggerFollow || bodyLeads || leashShare > 0.0 || stanceFollow)
        {
            // While balance is relinquished or powered locomotion is
            // active, let the physical pelvis carry the gameplay root.
            // The queued ordinary movement is still the desired-velocity
            // input, but must not independently drag the actor reference
            // away from the ragdoll that is trying to realize it.
            const JPH::RVec3 oldReference = mRagdoll->getReferencePosition();
            const JPH::RVec3 pelvisDisplacement = telemetry.mBodies[*mPelvisBodyIndex].mPosition - *targetPosition;
            const double share = physicsOwnsHorizontalRoot || bodyLeads ? 1.0
                : staggerFollow                                    ? settleShare
                                                                   : leashShare;
            double moveX = pelvisDisplacement.GetX() * share;
            double moveY = pelvisDisplacement.GetY() * share;
            if (stanceFollow && !physicsOwnsHorizontalRoot && !bodyLeads && !staggerFollow)
            {
                moveX = stanceMove.GetX(); // B2: the stance onto the feet
                moveY = stanceMove.GetY();
            }
            // A body that leads is followed at most its own speed plus
            // `cap` u/s (round 2 item C, ragdollcore capFollowStep): placed
            // in one step, the capsule went past a post or a rope fence the
            // body had gone around ("straight up teleporting", play 11-24
            // 4:30). A speed cap, not a sweep: no cheap capsule cast is at
            // hand here, and capped, the placement moves the capsule at most
            // a few units a step past where its movement solver last left
            // it; following a body at its own speed is untouched.
            // OPENMW_RAGDOLL_CAPSULE_FOLLOW_CAP = u/s (0 = the
            // placement as before).
            static const auto followCap_tuned = RagdollCore::tuned<float>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_CAPSULE_FOLLOW_CAP", 300.0f); });
            // The same cap when the physics owns the root (R3 Movement,
            // 11-25, Research player-jumps.md): 1.2 s after the player's
            // death the capsule, and the camera with it, was placed 115 u
            // in one step; Paralyze's going stiff placed it 80 u.
            // OPENMW_RAGDOLL_CAPSULE_FOLLOW_OWNED (0 = placed at once).
            // It was off from 06:05 to the afternoon of 11-25 on a wrong
            // reading: the capsules that left their bodies 1100 u and
            // 4980 u behind in the fights of 04:59 and 05:55 belonged to
            // bodies built with a silent controller (CONTROLLER_SILENT,
            // root.inl), and the same happened in play with this off.
            static const auto followOwned_tuned = RagdollCore::tuned<bool>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_CAPSULE_FOLLOW_OWNED", 1.0f) > 0.0f; });
            const bool capFollow = bodyLeads || (physicsOwnsHorizontalRoot && followOwned_tuned.get());
            if (capFollow && dt > 0.0f && followCap_tuned.get() > 0.0f)
            {
                const JPH::Vec3 v = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity;
                const JPH::Vec3 move(static_cast<float>(moveX), static_cast<float>(moveY), 0.0f);
                const JPH::Vec3 capped = RagdollCore::capFollowStep(
                    move, std::hypot(v.GetX(), v.GetY()), followCap_tuned.get(), dt);
                if (capped.LengthSq() < move.LengthSq())
                {
                    moveX = capped.GetX();
                    moveY = capped.GetY();
                }
            }
            newReference.SetX(oldReference.GetX() + moveX);
            newReference.SetY(oldReference.GetY() + moveY);
        }
        // Anchor yield: a body standing still well off its anchor (the
        // actor plus the clip's pelvis) for a second gives the anchor to
        // the body, eased. Play test 2026-09-28 ("I can't get up", "stuck
        // in smooth criminal lean"): after a fall the body stood 25 units
        // from the actor with no input for 5 s, torso pitched 29 degrees
        // and 11 units low as the root spring pulled it toward an actor
        // it never stepped to. Footfall's anchor settle steps toward the
        // anchor first (8 units, 0.15 s); this is the fallback when the
        // feet do not. OPENMW_RAGDOLL_ANCHOR_YIELD = "distance,seconds,
        // speed" (distance 0 = off). 6 units / 0.6 s (10-31) settled a run's
        // stop nearer (12.6 -> 8.5 units off) but on a slope the anchor
        // followed the sagging body downhill and the feet chased it into a
        // fall (Balmora hill stop, end lean 17-44 deg in 3 of 3); kept at 15.
        bool anchorYield = false;
        {
            static const auto yieldSettings_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> value{ 15.0f, 1.0f, 60.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ANCHOR_YIELD"))
                    std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                return value;
            });
            static const auto& yieldSettings = yieldSettings_tuned.get();
            const JPH::RVec3 displacement = telemetry.mBodies[*mPelvisBodyIndex].mPosition - *targetPosition;
            const float offset = static_cast<float>(
                std::hypot(displacement.GetX(), displacement.GetY()));
            const bool still = !physicsOwnsHorizontalRoot && mControllerOutput
                && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                && mTargetHorizontalVelocity.IsNearZero() && dt > 0.0f;
            if (yieldSettings[0] > 0.0f && still && (offset > yieldSettings[0] || (mAnchorYielding && offset > 3.0f)))
                mAnchorYieldTimer += dt;
            else
            {
                mAnchorYieldTimer = 0.0f;
                mAnchorYielding = false;
            }
            if (mAnchorYieldTimer > yieldSettings[1])
            {
                if (!mAnchorYielding)
                    Log(Debug::Info) << "RAGDOLL_ANCHOR_YIELD actor=" << getPtr().getCellRef().getRefId()
                                     << " offset=" << offset;
                mAnchorYielding = true;
                anchorYield = true;
                const float move = std::min(offset, yieldSettings[2] * dt) / std::max(offset, 1e-3f);
                newReference.SetX(newReference.GetX() + displacement.GetX() * move);
                newReference.SetY(newReference.GetY() + displacement.GetY() * move);
            }
        }
        // Stop carry (see stopCarryUnits): once the coast has ended (the
        // stop closed) the capsule takes the absorbed offset, at most 60
        // u/s. The balance target is the capsule plus the offset, so it
        // stays where it was and the body feels nothing. Taken in one step
        // (10 units) the drawn camera dipped 7 units and snapped back over
        // three frames. Not while travel is asked for or anything else
        // owns the capsule.
        bool stopCarry = false;
        if (stopCarryUnits() > 0.0f && !mStopAbsorbOpen && !mStopAbsorb.IsNearZero() && !physicsOwnsHorizontalRoot
            && !bodyLeads && !staggerFollow && !stanceFollow && !anchorYield && mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing)
            && std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()) <= 20.0f)
        {
            JPH::Vec3 move(mStopAbsorb.GetX(), mStopAbsorb.GetY(), 0.0f);
            if (!mStopHandingOff)
                Log(Debug::Info) << "RAGDOLL_STOP_CARRY actor=" << getPtr().getCellRef().getRefId()
                                 << " carry=" << move.Length();
            const float most = 60.0f * dt;
            if (move.Length() > most)
                move = move.Normalized() * most;
            newReference += JPH::RVec3(move);
            mStopAbsorb -= move;
            if (mStopAbsorb.Length() < 0.01f)
                mStopAbsorb = JPH::Vec3::sZero();
            mStopHandoffPending += move;
            mCameraAbsorb -= move;
            stopCarry = true;
        }
        mStopHandingOff = stopCarry;
        // Feet leash (PGC-03 C9): strafing up and down stairs the capsule
        // ran 55-75 u ahead of the feet along the travel (flat walking
        // 2-6 u median, 27-42 u at most), the soft root dragged the pelvis
        // after it and the torso tipped 30-50 deg until the body fell
        // (stairs up and back 3/3). Grounded and walking, the capsule
        // waits for the feet: past `base + perSpeed x speed` ahead of the
        // feet's middle it is pulled back by `share` of the excess per step.
        // On stairs and slopes only - while the capsule climbs or descends
        // (over 25 u/s in the last 0.5 s): on flat ground a walking body
        // pushed from the front was held back too (push walk front 2000
        // recovery 0.6-0.75 s -> 1.0-1.6 s).
        // OPENMW_RAGDOLL_FEET_LEASH = "base u, per speed, share" (unset = off).
        bool feetLeash = false;
        mLeashUneven = std::abs(mKinematicRootActualVerticalVelocity) > 25.0f
            ? 0.5f
            : std::max(0.0f, mLeashUneven - dt);
        {
            static const auto leash_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> v{ 0.0f, 0.06f, 0.3f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FEET_LEASH"))
                    std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
                return v;
            });
            // On the flat too (STEPPING audit 11-01, item 8: the capsule
            // never waits for the legs there; the chargen guard's body
            // trailed it ~35 u, the player's feet dragged): a looser leash,
            // and never while a hit moves the body (the pushed-walk case
            // above) - only a calm, fully held body.
            // OPENMW_RAGDOLL_FEET_LEASH_FLAT = "base u, per speed, share"
            // (unset = off: stairs and slopes only).
            static const auto flat_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> v{ 0.0f, 0.1f, 0.2f };
                RagdollCore::tuningList("OPENMW_RAGDOLL_FEET_LEASH_FLAT", v);
                return v;
            });
            const auto& flat = flat_tuned.get();
            const bool calm = mSoftRootStrength >= 0.98f && !mStaggerPosture.active() && !mHitStun.active();
            const float speed = std::hypot(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY());
            // Turn leash (user 11-01 bookmarks 14-15: "a 180 turn while
            // running causes the ragdoll to drift from the capsule ... the
            // ragdoll will slingshot into the model"; the play log and
            // "run turn 180": the body swung wide 50-76 u behind the capsule
            // and was yanked back). The capsule turns at the mouse's rate,
            // the body carries its momentum round a wider curve. Once the
            // request turns faster than `rate` deg/s at over 100 u/s, the
            // capsule waits for the feet on any ground until the body is
            // back within the leash or 2 s pass.
            // OPENMW_RAGDOLL_TURN_LEASH = "base u, per speed, share, rate"
            // (base 0 = off).
            static const auto turn_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
                std::array<float, 4> v{ 15.0f, 0.05f, 0.3f, 115.0f };
                RagdollCore::tuningList("OPENMW_RAGDOLL_TURN_LEASH", v);
                return v;
            });
            const auto& turnLeash = turn_tuned.get();
            if (turnLeash[0] > 0.0f && speed > 100.0f && dt > 0.0f && !mStaggerPosture.active() && !mHitStun.active())
            {
                const float heading = std::atan2(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY());
                if (mTurnLeashHeading)
                {
                    float change = heading - *mTurnLeashHeading;
                    change = std::atan2(std::sin(change), std::cos(change));
                    if (std::abs(change) / dt > osg::DegreesToRadians(turnLeash[3]))
                        mTurnLeashTime = 2.0f;
                }
                mTurnLeashHeading = heading;
            }
            else
            {
                mTurnLeashHeading.reset();
                if (speed <= 30.0f || mStaggerPosture.active() || mHitStun.active())
                    mTurnLeashTime = 0.0f;
            }
            mTurnLeashTime = std::max(0.0f, mTurnLeashTime - dt);
            const bool turning = turnLeash[0] > 0.0f && mTurnLeashTime > 0.0f;
            {
                static const auto turnTrace_tuned = RagdollCore::tuned<bool>(
                    [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_TURN_TRACE") != nullptr; });
                static unsigned turnRows = 0;
                if (turnTrace_tuned.get() && turning && getPtr() == MWMechanics::getPlayer() && ++turnRows % 6 == 0)
                    Log(Debug::Info) << "RAGDOLL_TURN_LEASH t=" << mTurnLeashTime << " speed=" << speed
                                     << " mode=" << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                                     << " owns=" << physicsOwnsHorizontalRoot << " leads=" << bodyLeads
                                     << " air=" << (mSituationKnown && mSituation.mAirborne) << " jump=" << mJumpAirborne
                                     << " mantle=" << (mantleCapsule().has_value());
            }
            const bool onFlat = !(mLeashUneven > 0.0f) && flat[0] > 0.0f && calm;
            const std::array<float, 3> turnValues{ turnLeash[0], turnLeash[1], turnLeash[2] };
            const auto& leash = turning ? turnValues : onFlat ? flat : leash_tuned.get();
            const bool upright = mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
            if (leash[0] > 0.0f && upright && (mLeashUneven > 0.0f || onFlat || turning) && !physicsOwnsHorizontalRoot && !bodyLeads && speed > 30.0f
                && mSituationKnown && (turning || !mSituation.mAirborne) && !mJumpAirborne && mLeftLeg && mRightLeg
                && std::max(mLeftLeg->mFoot, mRightLeg->mFoot) < telemetry.mBodies.size())
            {
                const JPH::Vec3 along(mTargetHorizontalVelocity.GetX() / speed,
                    mTargetHorizontalVelocity.GetY() / speed, 0.0f);
                const JPH::RVec3 feet = (telemetry.mBodies[mLeftLeg->mFoot].mPosition
                                            + telemetry.mBodies[mRightLeg->mFoot].mPosition)
                    * 0.5;
                const float ahead = static_cast<float>(
                    (newReference.GetX() - feet.GetX()) * along.GetX() + (newReference.GetY() - feet.GetY()) * along.GetY());
                const float limit = leash[0] + leash[1] * speed;
                if (turning)
                {
                    // A turning body swings wide to the side too: the
                    // capsule waits in any horizontal direction.
                    JPH::Vec3 apart(JPH::Vec3(newReference - feet));
                    apart.SetZ(0.0f);
                    const float distance = apart.Length();
                    if (distance > limit)
                    {
                        newReference -= JPH::RVec3(apart / distance
                            * ((distance - limit) * std::clamp(leash[2], 0.0f, 1.0f)));
                        feetLeash = true;
                        ++mFeetLeashSteps;
                    }
                    else if (mTurnLeashTime < 1.8f)
                        mTurnLeashTime = 0.0f;
                }
                else if (ahead > limit)
                {
                    const float pull = (ahead - limit) * std::clamp(leash[2], 0.0f, 1.0f);
                    newReference -= JPH::RVec3(along * pull);
                    feetLeash = true;
                    ++mFeetLeashSteps;
                    // K2_LEASH_GAIT (registry): the pull is no travel.
                    // K2_LEASH_GAIT, settled: the pull is no travel.
                    mLeashPullPending -= along * pull;
                }
            }
        }
        return placePoweredReference(actor, newReference,
            physicsOwnsHorizontalRoot || anchorYield || staggerFollow || bodyLeads || leashShare > 0.0 || feetLeash
                || stopCarry || stanceFollow);
    }


        void PassiveRagdollEntry::updateControllerObservation(const RagdollCore::ActiveControllerProfile& profile, float duration,
        const JPH::PhysicsSystem& physics, const RagdollCore::RagdollTelemetry* cachedTelemetry)
    {
        RagdollCore::RagdollTelemetry localTelemetry;
        // Which early way out a step took (RAGDOLL_CONTROLLER_SILENT, root.inl).
        mObservationExit = "later";
        const RagdollCore::RagdollTelemetry* telemetryPtr = cachedTelemetry;
        if (!telemetryPtr)
        {
            if (!mRagdoll->captureTelemetry(localTelemetry))
            {
                mObservationExit = "telemetry";
                return;
            }
            telemetryPtr = &localTelemetry;
        }
        const RagdollCore::RagdollTelemetry& telemetry = *telemetryPtr;
        ++mStepQuality.mSteps;
        updateObservationAxesFromAnimation(duration);
#ifdef OPENMW_RAGDOLL_DEV_API
        // Every step a joint is open by more than 1.2 units: what the two
        // bodies are doing (DUEL-A01 stretch spikes).
        static const auto traceStretch_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STRETCH_TRACE") != nullptr; });
        static const auto& traceStretch = traceStretch_tuned.get();
        if (traceStretch && getPtr() != MWMechanics::getPlayer())
            for (const auto& constraint : telemetry.mConstraints)
            {
                if (constraint.mAnchorSeparation <= 1.2f || constraint.mChildBodyIndex >= telemetry.mBodies.size()
                    || constraint.mParentBodyIndex >= telemetry.mBodies.size())
                    continue;
                const auto& parent = telemetry.mBodies[constraint.mParentBodyIndex];
                const auto& child = telemetry.mBodies[constraint.mChildBodyIndex];
                const JPH::Vec3 relative = child.mMotion.mLinearVelocity - parent.mMotion.mLinearVelocity;
                Log(Debug::Info) << std::dec << std::fixed << std::setprecision(2) << "RAGDOLL_STRETCH actor="
                                 << getPtr().getCellRef().getRefId() << " step=" << mStepQuality.mSteps
                                 << " sep=" << constraint.mAnchorSeparation << " parent=" << constraint.mParentBodyIndex
                                 << " child=" << constraint.mChildBodyIndex << " mode="
                                 << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                                 << " t_mode=" << (mControllerOutput ? mControllerOutput->mTimeInMode : -1.0f)
                                 << " root_kin=" << mRagdoll->isRootKinematic()
                                 << " parent_z=" << parent.mPosition.GetZ() << " child_z=" << child.mPosition.GetZ()
                                 << " pelvis_z=" << telemetry.mBodies[0].mPosition.GetZ()
                                 << " child_v=" << child.mMotion.mLinearVelocity.Length()
                                 << " rel_v=" << relative.Length()
                                 << " child_w=" << child.mMotion.mAngularVelocity.Length()
                                 << " stun=" << mHitStun.active();
            }
#endif
        for (const auto& constraint : telemetry.mConstraints)
        {
            if (constraint.mAnchorSeparation > mStepQuality.mMaximumAnchorSeparation)
            {
#ifdef OPENMW_RAGDOLL_DEV_API
                // Joint stretch diagnosis: a physical joint that opens by
                // more than a unit shows as a gap between body parts. One
                // row per new maximum that is at least half a unit worse.
                static const auto traceAnchors_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ANCHOR_TRACE") != nullptr; });
                static const auto& traceAnchors = traceAnchors_tuned.get();
                if (traceAnchors && constraint.mAnchorSeparation > 1.0f
                    && constraint.mAnchorSeparation > mStepQuality.mMaximumAnchorSeparation + 0.5f)
                    Log(Debug::Info) << std::dec << std::setprecision(4) << "RAGDOLL_ANCHOR_MAX player="
                                     << (getPtr() == MWMechanics::getPlayer())
                                     << " actor=" << getPtr().getCellRef().getRefId()
                                     << " separation=" << constraint.mAnchorSeparation
                                     << " parent=" << constraint.mParentBodyIndex
                                     << " child=" << constraint.mChildBodyIndex
                                     << " child_name=" << [&](std::size_t body) -> const char* {
                                            const auto arm = [&](const std::optional<RagdollArmChain>& c) {
                                                return c && (body == c->mFrame || body == c->mShoulder
                                                    || body == c->mElbow || body == c->mHand);
                                            };
                                            const auto leg = [&](const std::optional<RagdollLegChain>& c) {
                                                return c && (body == c->mHip || body == c->mKnee || body == c->mFoot);
                                            };
                                            if (arm(mLeftArm)) return "left_arm";
                                            if (arm(mRightArm)) return "right_arm";
                                            if (leg(mLeftLeg)) return "left_leg";
                                            if (leg(mRightLeg)) return "right_leg";
                                            if (mHeadBodyIndex && body == *mHeadBodyIndex) return "head";
                                            if (mWeapon && body == mWeapon->mWeaponBody) return "weapon";
                                            return "trunk";
                                        }(constraint.mChildBodyIndex)
                                     << " step=" << mStepQuality.mSteps << " powered=" << mPowered
                                     << " root_kin=" << (mRagdoll && mRagdoll->isRootKinematic())
                                     << " strike=" << (mAiStrikeActive || mPlayerStrikeActive)
                                     << " swinging=" << mSwing.mSwinging
                                     << " stun=" << mHitStun.active();
#endif
                mStepQuality.mMaximumAnchorSeparation = constraint.mAnchorSeparation;
                mStepQuality.mMaximumAnchorStep = mStepQuality.mSteps;
                mStepQuality.mMaximumAnchorParentBody = constraint.mParentBodyIndex;
                mStepQuality.mMaximumAnchorChildBody = constraint.mChildBodyIndex;
            }
            if (constraint.mHingeAngle && constraint.mHingeMinimum && constraint.mHingeMaximum)
                mStepQuality.mMaximumHingeViolation = std::max({ mStepQuality.mMaximumHingeViolation,
                    *constraint.mHingeMinimum - *constraint.mHingeAngle,
                    *constraint.mHingeAngle - *constraint.mHingeMaximum });
        }
        if (!mLeftFootBodyIndex || !mRightFootBodyIndex)
        {
            mObservationExit = "feet";
            return;
        }
        std::vector<RagdollCore::GroundContact> contacts;
        {
            std::scoped_lock lock(mContactMutex);
            contacts = RagdollCore::resolveGroundContacts(mStepContacts, physics);
        }
        mObservedGroundContacts = contacts;
        if (*mLeftFootBodyIndex >= telemetry.mBodies.size() || *mRightFootBodyIndex >= telemetry.mBodies.size())
        {
            mObservationExit = "feet_range";
            return;
        }
        auto estimate = RagdollCore::estimateFootSupport(
            telemetry.mCenterOfMass, contacts, { *mLeftFootBodyIndex, *mRightFootBodyIndex }, profile);
        if (!estimate)
        {
            mObservationExit = "estimate";
            return;
        }
        if (estimate->hasGroundContact() || mRagdoll->isActive() || !mSupportEstimate
            || !mSupportEstimate->hasGroundContact())
            mSupportEstimate = *estimate;

        // Who carries the weight (MOVE-01 diagnosis, 11-03): each foot's
        // vertical ground force and the soft root's force, in body
        // weights, and how fast each foot's loaded contacts slide.
        if (footfallTraced() && mPowered && telemetry.mTotalMass > 0.0f && duration > 0.0f)
        {
            const float weight = telemetry.mTotalMass * RagdollCore::UnitModel::GravityUnitsPerSecondSquared;
            float load[2] = { 0.0f, 0.0f };
            float slip[2] = { 0.0f, 0.0f };
            int footContacts = 0, withImpulse = 0;
            float otherLoad = 0.0f;
            std::optional<std::size_t> otherBody;
            for (const auto& contact : contacts)
            {
                const int side = contact.mBodyIndex == *mLeftFootBodyIndex ? 0
                    : contact.mBodyIndex == *mRightFootBodyIndex           ? 1
                                                                           : -1;
                if (side >= 0)
                {
                    ++footContacts;
                    withImpulse += contact.mNormalImpulse ? 1 : 0;
                }
                // Weight carried through any other body (a knee, a hip, the
                // weapon) - the hold walker's legs and root carried 0.54.
                else if (contact.mNormalImpulse && *contact.mNormalImpulse > 0.0f)
                {
                    otherLoad += *contact.mNormalImpulse * contact.mNormal.GetZ() / duration;
                    if (contact.mBodyIndex < telemetry.mBodies.size())
                        otherBody = contact.mBodyIndex;
                }
                if (side < 0 || !contact.mNormalImpulse || *contact.mNormalImpulse <= 0.0f)
                    continue;
                const float up = *contact.mNormalImpulse * contact.mNormal.GetZ() / duration;
                load[side] += up;
                if (contact.mPointVelocity)
                    slip[side] = std::max(slip[side],
                        std::hypot(contact.mPointVelocity->GetX(), contact.mPointVelocity->GetY()));
            }
            float rootV = 0.0f;
            float rootH = 0.0f;
            if (mRagdoll->getSoftRoot().mEnabled)
            {
                const JPH::Vec3 force = mRagdoll->getSoftRootTelemetry().mForce;
                rootV = force.GetZ() / weight;
                rootH = std::hypot(force.GetX(), force.GetY()) / weight;
            }
            // The pelvis over the lower foot (StrideSim writes the same, W1).
            float pelvisHeight = -1.0f;
            if (mPelvisBodyIndex && *mPelvisBodyIndex < telemetry.mBodies.size())
                pelvisHeight = static_cast<float>(telemetry.mBodies[*mPelvisBodyIndex].mPosition.GetZ()
                    - std::min(telemetry.mBodies[*mLeftFootBodyIndex].mPosition.GetZ(),
                        telemetry.mBodies[*mRightFootBodyIndex].mPosition.GetZ()));
            // The pelvis's side tilt: the left thigh's origin over the right's (W1 parity).
            float hipTilt = 0.0f;
            if (mLeftLeg && mRightLeg && mLeftLeg->mHip < telemetry.mBodies.size()
                && mRightLeg->mHip < telemetry.mBodies.size())
                hipTilt = static_cast<float>(telemetry.mBodies[mLeftLeg->mHip].mPosition.GetZ()
                    - telemetry.mBodies[mRightLeg->mHip].mPosition.GetZ());
            Log(Debug::Info) << std::fixed << std::setprecision(3) << "RAGDOLL_LOAD hipDZ=" << hipTilt << " left=" << load[0] / weight
                             << " right=" << load[1] / weight << " rootV=" << rootV << " rootH=" << rootH
                             << std::setprecision(1) << " slipL=" << slip[0] << " slipR=" << slip[1]
                             << " pelvisH=" << pelvisHeight
                             << " errZ=" << mRagdoll->getSoftRootTelemetry().mPositionErrorUp
                             << " contacts=" << footContacts << "/" << withImpulse
                             << std::setprecision(3) << " other=" << otherLoad / weight << " otherBody="
                             << (otherBody ? static_cast<int>(*otherBody) : -1)
                             << " kneeU=" << (mLeftLeg && mLeftLeg->mKnee < mJointMotorUtilizations.size() ? mJointMotorUtilizations[mLeftLeg->mKnee] : -1.0f)
                             << "," << (mRightLeg && mRightLeg->mKnee < mJointMotorUtilizations.size() ? mJointMotorUtilizations[mRightLeg->mKnee] : -1.0f)
                             << " actor=" << getPtr().getCellRef().getRefId().toDebugString();
        }

        // The observation's axes are set once, at the build. When that
        // failed nothing set them again: the controller never spoke, the
        // root was never "driven", and a living actor's body lay limp
        // while its AI walked the capsule away (play 11-25 08:54, Vodunius
        // Nuccius; fights 04:59 and 05:55: one build in about ninety,
        // RAGDOLL_BUILD_WATCH mode=-1). It is tried again each step.
        // OPENMW_RAGDOLL_CONTROLLER_SILENT's first field 0: as before.
        if (!mControllerObservationInitialized && controllerSilentSettings()[0] > 0.0f
            && initializeControllerObservation())
            Log(Debug::Info) << "RAGDOLL_OBSERVATION_INIT actor=" << getPtr().getCellRef().getRefId()
                             << " retried=1 silent_steps=" << mControllerSilentSteps;
        if (!mControllerObservationInitialized || !mSupportEstimate || !mPelvisBodyIndex || !mTorsoBodyIndex
            || *mPelvisBodyIndex >= telemetry.mBodies.size() || *mTorsoBodyIndex >= telemetry.mBodies.size())
        {
            mObservationExit = !mControllerObservationInitialized ? "axes"
                : !mSupportEstimate                               ? "support"
                                                                  : "trunk";
            return;
        }
        RagdollCore::ActiveControllerInput input;
        input.mSupport = *mSupportEstimate;
        // Snappy recovery scaled by both Fatigue and Acrobatics: a rested,
        // acrobatic fighter pops straight up (0.06 s beat); tired fighters
        // pause longer (up to 0.40 s); negative-fatigue knockouts stay calmly
        // in Fallen until fatigue crosses 0 (matching worldimp.cpp).
        float fatigueCur = 0.0f;
        float fatigueShare = 0.0f;
        if (!getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& fat = getPtr().getClass().getCreatureStats(getPtr()).getFatigue();
            fatigueCur = fat.getCurrent();
            fatigueShare = fat.getModified() > 0.0f ? std::clamp(fatigueCur / fat.getModified(), 0.0f, 1.0f) : 0.0f;
        }
        input.mRecoveryRequested = mRecoveryRequested && !paralyzeStiff() && fatigueCur >= 0.0f; // paralyzed or knocked-out bodies do not get up
        // Any negative-fatigue knockout (Power-Blow KO, Damage Fatigue spell, etc.)
        // drops an upright powered ragdoll cleanly on frame 1 so BAL3 never fights
        // an unconscious body into an awkward lean.
        if (fatigueCur < 0.0f && mPowered && !mDying && !mSoftRootToppled && mControllerOutput
            && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode) && !isPhysicalSwimming()
            && !getPtr().isEmpty() && !MWBase::Environment::get().getWorld()->isFlying(getPtr()))
        {
            const JPH::Vec3 back = -reactionForward();
            if (decideFall("knockout", { back.GetX(), back.GetY() }))
                mStaggerGaveUp = true;
        }
        if (fatigueCur > 0.0f && mRecoveryRequested && mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen)
        {
            const float athletic = std::clamp(0.55f * fatigueShare + 0.45f * acroSkill(), 0.0f, 1.0f);
            input.mRecoveryDelayOverride = 0.06f + 0.34f * (1.0f - athletic);
        }
        else if (const auto& acro = acroRollSettings(); acro.mOn && mRecoveryRequested && mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen)
        {
            const float lie = acro.mLieLow + (acro.mLieHigh - acro.mLieLow) * acroSkill();
            if (mControllerOutput->mTimeInMode < profile.mRecoveryDelay + lie)
                input.mRecoveryRequested = false;
        }
        input.mActuationInterrupted = mLocomotionInterrupted;
        input.mRecoveryInterrupted = mRecoveryInterrupted;
        input.mForcedRecoveryDirection = gForcedRecoveryDirection;
        input.mRecoveryAnimationFinished = mRecoveryAnimationFinished;
        input.mRootExternallyOwned = mRagdoll->isRootKinematic();
        if (profile.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot
            && input.mRootExternallyOwned && !telemetry.mBodies.empty())
        {
            // Body zero is the owned ragdoll root. This exact snapshot
            // also supplies COM velocity below, before updateKinematicRoot
            // schedules the next solve's prescribed root velocity.
            input.mOwnedRootVerticalVelocity = telemetry.mBodies.front().mMotion.mLinearVelocity.GetZ();
        }
        mLastRecoveryAnimationFinishedInput = input.mRecoveryAnimationFinished;
        input.mPelvisUpDot
            = std::clamp((telemetry.mBodies[*mPelvisBodyIndex].mRotation * mPelvisLocalUp).Dot(JPH::Vec3::sAxisZ()),
                -1.0f, 1.0f);
        input.mTorsoUpDot = std::clamp(
            (telemetry.mBodies[*mTorsoBodyIndex].mRotation * mTorsoLocalUp).Dot(JPH::Vec3::sAxisZ()), -1.0f, 1.0f);
        input.mTorsoFacingUpDot = std::clamp(
            (telemetry.mBodies[*mTorsoBodyIndex].mRotation * mTorsoLocalForward).GetZ(), -1.0f, 1.0f);
        // Active body: the legs swing the light pelvis around mid-stride
        // (49 deg in fast running turns) under an upright torso. Whether the
        // body stands or falls is the torso's call.
        if (mRagdoll && mRagdoll->getSoftRoot().mEnabled && mRagdoll->isRootKinematic())
            input.mPelvisUpDot = std::max(input.mPelvisUpDot, input.mTorsoUpDot);
        // A drop roll, physical swimming, or steep-hill quadrupedal scramble
        // tilts the body forward on purpose: not a fall while held.
        const bool swimmingNow = isPhysicalSwimming();
        const bool steepMountainHold = mSituationKnown && mSituation.mSlopeDegrees >= 26.0f
            && !mHitStun.active() && !mStaggerPosture.active() && !mDying;
        const bool hillPelvisAllowed = RagdollCore::allowHillPelvisAllowance(
            mControllerOutput ? std::optional(mControllerOutput->mMode) : std::nullopt, input.mTorsoUpDot,
            profile.mBracingMinimumUpDot, k2FirmRise());
        const bool climbingHillNow = hillPelvisAllowed && (mHillClimbBlend > 0.15f || steepMountainHold)
            && !mHitStun.active() && !mStaggerPosture.active();
        if ((rollOwnsBody() || swimmingNow || mSwimBlend > 0.05f || climbingHillNow) && mRagdoll
            && (mRagdoll->isRootKinematic() || swimmingNow))
        {
            input.mPelvisUpDot = std::max(input.mPelvisUpDot, profile.mStandingMinimumUpDot + 0.05f);
            if (swimmingNow && mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen))
            {
                // Buoyancy rescues an actor who jumped or fell into deep water
                // so they transition cleanly back to Standing instead of
                // remaining trapped in Falling/Fallen with no floor contact.
                input.mSupport.mLeftFootSupported = true;
                input.mSupport.mRightFootSupported = true;
                input.mSupport.mCenterOfMassSupported = true;
                input.mSupport.mCenterOfMassDistance = 0.0f;
                input.mPelvisHeight = std::max(input.mPelvisHeight, profile.mFallenMaximumPelvisHeight + 20.0f);
            }
        }
        {
            JPH::Vec3 pelvisForward = telemetry.mBodies[*mPelvisBodyIndex].mRotation * mPelvisLocalForward;
            pelvisForward.SetZ(0.0f);
            const osg::Vec3f look = actorLookDirection(getPtr());
            if (!pelvisForward.IsNearZero() && look.valid())
            {
                pelvisForward = pelvisForward.Normalized();
                const JPH::Vec3 gameplay(look.x(), look.y(), 0.0f);
                mHeadingError = std::atan2(gameplay.Cross(pelvisForward).GetZ(), gameplay.Dot(pelvisForward));
                if (!std::isfinite(mHeadingError))
                    mHeadingError = 0.0f;
            }
        }
        // K2_UPRIGHT_NOT_FALLEN (registry): the pelvis over the lower foot.
        {
            // K2_UPRIGHT_NOT_FALLEN, settled.
            if (mLeftFootBodyIndex && mRightFootBodyIndex
                && *mLeftFootBodyIndex < telemetry.mBodies.size() && *mRightFootBodyIndex < telemetry.mBodies.size())
            {
                const double lower = std::min(telemetry.mBodies[*mLeftFootBodyIndex].mCenterOfMass.GetZ(),
                    telemetry.mBodies[*mRightFootBodyIndex].mCenterOfMass.GetZ());
                const float above
                    = static_cast<float>(telemetry.mBodies[*mPelvisBodyIndex].mCenterOfMass.GetZ() - lower);
                if (std::isfinite(above))
                    input.mPelvisAboveFeet = above;
            }
        }
        // Under full-physical dynamic root, a momentary pelvis wiggle under an
        // upright torso standing well over its feet must not falsely clear
        // onItsFeet into RAGDOLL_FALLEN_FROM_FEET.
        if (mRagdoll && mRagdoll->getSoftRoot().mEnabled && !mRagdoll->isRootKinematic()
            && std::isfinite(input.mPelvisAboveFeet)
            && input.mPelvisAboveFeet > profile.mFallenMaximumPelvisHeight
            && input.mTorsoUpDot >= profile.mStandingMinimumUpDot)
            input.mPelvisUpDot = std::max(input.mPelvisUpDot, input.mTorsoUpDot);
        if (input.mSupport.hasGroundContact())
        {
            const double pelvisZ = telemetry.mBodies[*mPelvisBodyIndex].mCenterOfMass.GetZ();
            const double groundZ = input.mSupport.mGroundCenter.GetZ();
            // An overhead/upper-body contact above the pelvis (e.g. brushing a
            // doorway arch, shelf, or tall urn with foot_contacts=0) is not the
            // floor under the actor; do not let it zero out pelvisHeight into
            // a false RAGDOLL_FALLEN_FROM_FEET collapse.
            if (input.mSupport.mFootContactCount == 0 && groundZ > pelvisZ - 4.0
                && std::isfinite(input.mPelvisAboveFeet) && input.mPelvisAboveFeet > 22.0f)
                input.mPelvisHeight = input.mPelvisAboveFeet;
            else
                input.mPelvisHeight = std::max(0.0f, static_cast<float>(pelvisZ - groundZ));
        }
        const bool voluntaryCrouch = !getPtr().isEmpty() && getPtr().getClass().isActor()
            && getPtr().getClass().getCreatureStats(getPtr()).getStance(
                MWMechanics::CreatureStats::Stance_Sneak)
            && !mSoftRootToppled && !mHitStun.active() && !mDying
            && input.mPelvisUpDot >= profile.mBracingMinimumUpDot;
        input.mHeldInCatch = stumbleCatching() || voluntaryCrouch; // R3: a kneel or voluntary deep crouch is not a fall
        JPH::Vec3 centerOfMassVelocity = JPH::Vec3::sZero();
        if (mRecoveryHandoverPending)
        {
            // Gameplay yaw has now been synchronized and the measured
            // model pose rebased. Start the motor/support transition in
            // this frame, rather than retaining a pose in the old basis.
            if (mControllerOutput && mControllerOutput->mDriveJointMotors
                && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                && mCurrentPhysicsPoseCaptured)
                mHandover.begin(mCurrentPhysicsPose, input.mPelvisHeight,
                    telemetry.mCenterOfMass, mSteeringProfile);
            mRecoveryHandoverPending = false;
        }
        // The controller reads this speed as "is the body being carried
        // off its feet". On a held root, arms that the actor itself is
        // swinging are not that: two arms and a weapon at attack speed are
        // worth 75 units/s of whole-body speed against a standing limit
        // of 60, so every real attack read as bracing (staff tap: 140-180
        // for three steps). Their momentum is left out while an attack or
        // a dragged swing owns them; trunk and legs still count in full.
        const bool ownSwing = (mAnimationAttackMotors || mSwingMotorsActive) && mRagdoll->isRootKinematic();
        const auto swungByActor = [&](std::size_t index) {
            if (!ownSwing)
                return false;
            if (mWeapon && mWeapon->mAttached && index == mWeapon->mWeaponBody)
                return true;
            for (const auto* arm : { &mLeftArm, &mRightArm })
                if (*arm && (index == (*arm)->mShoulder || index == (*arm)->mElbow || index == (*arm)->mHand))
                    return true;
            return false;
        };
        for (std::size_t index = 0; index < telemetry.mBodies.size(); ++index)
            if (!swungByActor(index))
                centerOfMassVelocity += telemetry.mBodies[index].mMotion.mLinearVelocity
                    * telemetry.mBodies[index].mMass;
        centerOfMassVelocity /= telemetry.mTotalMass;
        input.mCenterOfMassVelocity = centerOfMassVelocity;
        input.mTargetHorizontalVelocity = JPH::Vec3::sZero();
        // Steering: the gameplay request becomes the command the gait
        // follows, turning and stopping at the profile's rates.
        {
            const JPH::Vec3 horizontalVelocity(centerOfMassVelocity.GetX(), centerOfMassVelocity.GetY(), 0.0f);
            // The removed reference walker was the only source of a
            // stance here; without it the body always counts as planted.
            const bool bothFeetPlanted = true;
            const bool standingReady = true;
            // A player's input is not swept round at the turn rate: it
            // takes effect at once and the body accelerates into it,
            // while the body's FACING turns behind at the turn rate
            // (plan item 2.3b). AI walkers keep the filtered heading
            // their gates were measured on.
            const bool playerBody = getPtr() == MWMechanics::getPlayer();
            mTargetHorizontalVelocity = mSteering.step(mRawTargetHorizontalVelocity, duration,
                mSteeringProfile, standingReady, bothFeetPlanted, playerBody, horizontalVelocity);
            if (playerBody)
            {
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const osg::Vec3f look = osg::Quat(yaw, osg::Vec3(0, 0, -1)) * osg::Vec3f(0, 1, 0);
                if (look.valid())
                {
                    mRawFacingRequest = JPH::Vec3(look.x(), look.y(), 0.0f);
                    mSteering.stepFacing(mRawFacingRequest, duration, mSteeringProfile);
                }
            }
            else if (static const bool npcFacingLatch = [] { const char* t = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_FACING_LATCH"); return !(t && std::atoi(t) == 0); }(); npcFacingLatch)  // default ON since 2026-09-11; =0 disables
            {
                // ENV-GATED (default off): the latch regressed the scripted
                // turn-and-stop smoke test on 2026-09-11, so AI walkers keep
                // the historical behaviour (no facing request, facing =
                // travel) unless OPENMW_RAGDOLL_NPC_FACING_LATCH is set.
                // Non-player bodies (2026-09-11, strafe-search doc): their
                // actor yaw inherits the physical heading, so it cannot be
                // a facing request while the body turns - feeding it back
                // made an NPC strafe spin (heading error -> 3 rad in 2 s).
                // Follow the actor yaw only while the travel request is
                // idle or within 45 degrees of it; while the travel is
                // sideways or backward, hold the last facing. That is the
                // held facing the offline strafe/backpedal gates use.
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const osg::Vec3f look = osg::Quat(yaw, osg::Vec3(0, 0, -1)) * osg::Vec3f(0, 1, 0);
                if (look.valid())
                {
                    const JPH::Vec3 candidate(look.x(), look.y(), 0.0f);
                    JPH::Vec3 travel = mRawTargetHorizontalVelocity;
                    travel.SetZ(0.0f);
                    const bool idle = travel.LengthSq() < 1.0f;
                    const bool aligned = !idle && candidate.Dot(travel.Normalized()) > 0.7071f;
                    if (mRawFacingRequest.IsNearZero() || idle || aligned)
                        mRawFacingRequest = candidate;
                    mSteering.stepFacing(mRawFacingRequest, duration, mSteeringProfile);
                }
            }
            // Plan item 1.6: sample the three headings once per fixed
            // step so their totals can be compared across frame rates.
            ++mFixedSteps;
            if (!mRawTargetHorizontalVelocity.IsNearZero())
                accumulateHeading(mLastRequestHeading,
                    std::atan2(mRawTargetHorizontalVelocity.GetY(), mRawTargetHorizontalVelocity.GetX()),
                    mRequestHeadingTravel);
            if (!mTargetHorizontalVelocity.IsNearZero())
                accumulateHeading(mLastCommandHeading,
                    std::atan2(mTargetHorizontalVelocity.GetY(), mTargetHorizontalVelocity.GetX()),
                    mCommandHeadingTravel);
            const JPH::Vec3 referenceForward = mExperimentalReferenceRotation * JPH::Vec3::sAxisY();
            accumulateHeading(mLastReferenceYaw,
                std::atan2(referenceForward.GetY(), referenceForward.GetX()), mReferenceYawTravel);
            // The authored base pose the plan builds its targets from,
            // and the reference height: both are refreshed once per
            // rendered frame, so a frame-rate path would show here.
            if (mMotorTargetCaptured)
            {
                const RagdollCore::RagdollPose& basePose
                    = mLocomotionBasePose ? *mLocomotionBasePose : mMotorTargetPose;
                if (mLastBasePose.size() == basePose.mBodyTransforms.size())
                {
                    for (std::size_t body = 0; body < basePose.mBodyTransforms.size(); ++body)
                    {
                        const float dot = std::clamp(
                            std::abs(mLastBasePose[body].Dot(basePose.mBodyTransforms[body].mRotation)),
                            -1.0f, 1.0f);
                        mBasePoseTravel += 2.0f * std::acos(dot);
                    }
                }
                mLastBasePose.clear();
                mLastBasePose.reserve(basePose.mBodyTransforms.size());
                for (const RagdollCore::Transform& transform : basePose.mBodyTransforms)
                    mLastBasePose.push_back(transform.mRotation);
            }
            const JPH::RVec3 referenceOrigin = mRagdoll->getReferencePosition();
            const float referenceHeight = static_cast<float>(referenceOrigin.GetZ());
            if (mLastReferenceHeight)
                mReferenceHeightTravel += std::abs(referenceHeight - *mLastReferenceHeight);
            mLastReferenceHeight = referenceHeight;
            const JPH::Vec3 referenceGround(
                static_cast<float>(referenceOrigin.GetX()), static_cast<float>(referenceOrigin.GetY()), 0.0f);
            if (mLastReferenceGround)
                mReferenceGroundTravel += (referenceGround - *mLastReferenceGround).Length();
            mLastReferenceGround = referenceGround;
        }

        if (mRagdoll->isActive())
        {
            mUprightControllerInput.reset();
            mUprightControllerOutput.reset();
        }
        const bool recovering = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        const bool locomotionRequested = !recovering && !mTargetHorizontalVelocity.IsNearZero();
        RagdollCore::SettledPelvisHeightInput heightInput;
        heightInput.mSupport = input.mSupport;
        heightInput.mMode = mControllerOutput ? mControllerOutput->mMode
                                              : RagdollCore::ActiveControllerMode::Standing;
        heightInput.mPelvisHeight = input.mPelvisHeight;
        heightInput.mPelvisVerticalVelocity
            = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity.Dot(JPH::Vec3::sAxisZ());
        heightInput.mLocomotionRequested = locomotionRequested;
        static const auto earlyRun_tuned = RagdollCore::tuned<bool>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_K2_EARLY_RUN", 1.0f) > 0.0f; });
        // The ready stance stands up to 4 units below the idle clip.
        if (const auto standing = mStandingBodyPositions.find(*mPelvisBodyIndex);
            earlyRun_tuned.get() && standing != mStandingBodyPositions.end() && standing->second.GetZ() > 10.0f)
            heightInput.mReferenceHeight
                = (standing->second.GetZ() - 4.0f) * mReplayCreationOptions.mUniformScale;
        const bool settledBefore = mPelvisHeightOutput.mSettled;
        // R3 (11-25 night), trial 2's get-up with no decided fall: a body
        // held on one knee is "standing, feet supported, pelvis still", so
        // the tracker learned the kneel (53 u, then 39.7 u) as its standing
        // height, the next rebuild kept it, and the guard was taken for
        // fallen and played the get-up clip. No learning while a catch
        // runs: the learned height stays the standing one.
        const MWBase::World* heightWorld = MWBase::Environment::get().getWorld();
        const bool swimOrFlyHeight = isPhysicalSwimming() || mSwimBlend > 0.05f
            || (!getPtr().isEmpty() && heightWorld != nullptr
                && (heightWorld->isSwimming(getPtr()) || heightWorld->isFlying(getPtr())));
        if (stumbleCatching() || swimOrFlyHeight)
        {
        }
        else if (!mPelvisHeightTracker.step(heightInput, duration, profile, mPelvisHeightOutput))
        {
            failPoweredControl(__LINE__);
            return;
        }
        std::optional<float> targetPelvisHeight = mPelvisHeightOutput.mTargetHeight;
        if (!settledBefore && mPelvisHeightOutput.mSettled && mPelvisHeightOutput.mFrozen)
            Log(Debug::Info) << "RAGDOLL_EARLY_RUN actor=" << getPtr().getCellRef().getRefId()
                             << " height=" << targetPelvisHeight.value_or(-1.0f)
                             << " reference=" << heightInput.mReferenceHeight.value_or(-1.0f)
                             << " pelvis=" << input.mPelvisHeight;
        mRecoveryReferencePose.reset();
        const auto recoveryHeight = recovering ? projectRecoveryReference() : std::nullopt;
        // A learned standing height is not a ceiling for a different
        // articulated pose. Capping the floor bound can request that a
        // collision shape pass below the floor during recovery.
        if (recoveryHeight)
            targetPelvisHeight = *recoveryHeight;
        // The pelvis height only settles standing still, so a player who
        // ran straight out of a get-up was never "locomoting": the target
        // velocity stayed zero, the running body read as a 200 u/s
        // tracking error, and the controller stayed in Bracing until they
        // stopped (user bookmarks 2026-09-30 "stuck in a pose", "legs just
        // don't work", "I had to wait until it settled"; KNOCKRUN-01).
        // While the soft root holds the body upright and no recovery owns
        // it, a request is locomotion without the settle.
        // OPENMW_RAGDOLL_HELD_LOCOMOTION=0 = the old rule.
        static const auto heldLocomotion_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HELD_LOCOMOTION", 1.0f) > 0.0f; });
        static const auto& heldLocomotion = heldLocomotion_tuned.get();
        const bool heldUpright = heldLocomotion && mRagdoll->getSoftRoot().mEnabled && mRagdoll->isRootKinematic()
            && !recovering;
        const bool locomoting = locomotionRequested && (mPelvisHeightOutput.mSettled || heldUpright);
        if (locomoting)
            input.mTargetHorizontalVelocity = mTargetHorizontalVelocity;
        const bool preservingGaitOrientation
            = locomoting && mControllerOutput && mControllerOutput->mDriveJointMotors;
        // With the soft root the get-up clip is carried by the balance
        // spring toward the animated root. The height assist latched at
        // pelvis up-dot 0.65 while still kneeling and, with no authored
        // recovery height, retargeted the upright controller at the
        // standing height (73.5): a saturated 150000 pelvis force threw
        // the pelvis from 14 to 53 units in 0.2 s at 250 u/s, 12-30
        // units above the clip, and the feet off the floor (knockdown
        // cases). Without it the soft root alone tracked the clip to
        // standing (warhammer knockdown 6000, where it never latched).
        // OPENMW_RAGDOLL_SOFT_ROOT_GETUP_HEIGHT_ASSIST=1 restores it.
        static const auto softRootGetUpHeightAssist_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_GETUP_HEIGHT_ASSIST");
            return text && std::atoi(text) != 0;
        });
        static const auto& softRootGetUpHeightAssist = softRootGetUpHeightAssist_tuned.get();
        const bool heightAssist = mControllerOutput && mControllerOutput->mRecoveryHeightAssist
            && (softRootGetUpHeightAssist || !mRagdoll->getSoftRoot().mEnabled
                || mControllerOutput->mMode != RagdollCore::ActiveControllerMode::GettingUp);
        const bool correctTranslation
            = input.mSupport.hasGroundContact() && (!recovering || recoveryHeight || heightAssist
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        const bool driveMotors = mControllerOutput && mControllerOutput->mDriveJointMotors;
        mUprightUseJointSupport = driveMotors && !locomotionRequested && !recovering;
        mUprightLocomoting = !recovering && locomotionRequested && mPelvisHeightOutput.mSettled;
        mUprightRequireInternalAngular = recovering;
        mJointSupportControllerOutput.reset();
        // Standing support is for a body on its feet. Between the get-up
        // request and the get-up it ran saturated on a body lying on the
        // floor, flipped it over and threw the pelvis up at 170-260 u/s,
        // back into Falling - the retry loop (an NPC needed four tries,
        // 2026-09-24 N10; "the stand up animation is crazy", R5).
        const bool lying = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen);
        // Dev switch (PGC skate check 2026-09-30): OPENMW_RAGDOLL_STAND_JOINT_SUPPORT=0
        // skips the standing joint support plan.
        static const auto standJointSupport_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STAND_JOINT_SUPPORT", 1.0f) > 0.0f; });
        static const auto& standJointSupport = standJointSupport_tuned.get();
        if (mPowered && mUprightUseJointSupport && !lying && standJointSupport)
        {
            // After a stop the hand-over blend moves the standing support
            // target from the center of mass at the hand-over to the
            // mid-foot center (plan item 1.5).
            mJointSupportControllerOutput = RagdollCore::calculateStandingJointSupport(telemetry, contacts,
                { *mLeftFootBodyIndex, *mRightFootBodyIndex },
                RagdollCore::UnitModel::GravityUnitsPerSecondSquared, input.mSupport.mFriction.value_or(0), profile,
                mHandover.supportReference(input.mSupport.mCenter, centerOfMassVelocity, mSteeringProfile));
            if (!mJointSupportControllerOutput)
            {
                failPoweredControl(__LINE__);
                return;
            }
        }
        if (targetPelvisHeight
            && (input.mSupport.hasSupport() || recovering || (locomoting && input.mSupport.hasGroundContact())
                || preservingGaitOrientation))
        {
            RagdollCore::UprightControllerInput upright;
            // The input through ragdollcore uprightholder.
            {
                RagdollCore::UprightAssembly a;
                a.mRecovering = recovering;
                a.mGettingUp = mControllerOutput
                    && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp;
                a.mSoftRoot = mRagdoll->getSoftRoot().mEnabled;
                a.mRecoveryHeight = recoveryHeight.has_value();
                a.mRecoveryHeightAssist = mControllerOutput && mControllerOutput->mRecoveryHeightAssist;
                a.mCorrectTranslation = correctTranslation;
                a.mGroundContact = input.mSupport.hasGroundContact();
                a.mHasSupport = input.mSupport.hasSupport();
                a.mSoftRootUnweight = k2SoftRootUnweight();
                a.mPelvisUpDot = input.mPelvisUpDot;
                a.mStandingMinimumUpDot = profile.mStandingMinimumUpDot;
                a.mTargetPelvisHeight = *targetPelvisHeight;
                if (correctTranslation && mHandover.active())
                    a.mHandoverPelvisHeight
                        = mHandover.blendPelvisHeight(*targetPelvisHeight, mSteeringProfile);
                a.mPelvisHeight = input.mPelvisHeight;
                a.mPelvisVerticalVelocity
                    = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity.Dot(JPH::Vec3::sAxisZ());
                if (correctTranslation && input.mSupport.hasSupport())
                {
                    a.mCenterOfMassOffset = JPH::Vec3(telemetry.mCenterOfMass - input.mSupport.mCenter);
                }
                a.mCenterOfMassVelocity = centerOfMassVelocity;
                a.mTargetHorizontalVelocity = (mUprightLocomoting && correctTranslation)
                    ? JPH::Vec3(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY(), 0.0f)
                    : JPH::Vec3::sZero();
                a.mPelvisUp = telemetry.mBodies[*mPelvisBodyIndex].mRotation * mPelvisLocalUp;
                a.mPelvisAngularVelocity = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mAngularVelocity;
                a.mTorsoUp = telemetry.mBodies[*mTorsoBodyIndex].mRotation * mTorsoLocalUp;
                a.mTorsoAngularVelocity = telemetry.mBodies[*mTorsoBodyIndex].mMotion.mAngularVelocity;
                if (a.mGettingUp && mMotorTargetCaptured)
                {
                    if (const auto rotation = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mPelvisBodyIndex))
                        a.mGetUpTargetUp = *rotation * mPelvisLocalUp;
                }
                else if (mMotorTargetCaptured && mRagdoll->isRootKinematic() && k2HeldSpineFollow())
                {
                    if (const auto rotation = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mTorsoBodyIndex))
                        a.mHeldFollowTargetUp = *rotation * mTorsoLocalUp;
                }
                // During active melee strikes and duck-slip weaves, smoothly aim the
                // chest upright spring toward the overlay's commanded torso-up vector
                // (clamped <= 35 deg, snapping immediately back to +Z on hit/stagger/stumble)
                // so upright.mSpineTorque assists torso commitment instead of holding
                // the fighter straight as a stick while pelvis upright stays on +Z.
                if (!a.mGettingUp && !a.mRecovering && mCombatCommandedTorsoUp && !mSoftRootToppled
                    && !mStaggerPosture.active() && !mHitStun.active() && !stumbleCatching()
                    && !(mSoftRootStumbleTime > 0.0f) && !rollOwnsBody())
                {
                    float followFade = 0.0f;
                    const CombatOverlayChoice combatOverlay = resolveCombatMotionTrackOverlay();
                    if (combatOverlay.mIsStrike && combatOverlay.mStrikeShare > 1e-3f)
                        followFade = std::clamp(
                            combatOverlay.mStrikeShare / std::max(0.05f, strikeCommitment().first), 0.0f, 1.0f)
                            * mStrikeSettled;
                    else if (mDuckSlipTimer > 0.0f && mDuckSlipDuration > 1e-3f)
                        followFade = std::sin(
                            osg::PIf * (1.0f - std::clamp(mDuckSlipTimer / mDuckSlipDuration, 0.0f, 1.0f)));
                    if (followFade > 1e-3f)
                        a.mTorsoTargetUp = RagdollCore::blendClampedTorsoTargetUp(
                            *mCombatCommandedTorsoUp, followFade,
                            osg::DegreesToRadians(35.0f + (combatOverlay.mIsStrike ? 15.0f * strikeHeaviness() : 0.0f)));
                }
                a.mTotalMass = telemetry.mTotalMass;
                a.mSupportFriction = input.mSupport.mFriction.value_or(0);
                a.mGravity = RagdollCore::UnitModel::GravityUnitsPerSecondSquared;
                a.mCenterOfMassPosition = telemetry.mCenterOfMass;
                a.mCenterOfMassHeight = input.mSupport.mCenterOfMassHeight;
                upright = RagdollCore::assembleUprightInput(a);
            }
            // Standing too, the upright controller's horizontal pull on the
            // pelvis is limited to what the feet can hold (walking already
            // is). Unlimited, after a push it braked at up to ~1 g and its
            // reaction dragged both planted feet through their grip: the
            // standing skate, mostly in double support (PGC session,
            // 2026-09-30, reproduced offline). OPENMW_RAGDOLL_STAND_FRICTION
            // = the limit as a share of weight (0 = unlimited, the old law).
            static const auto standFriction_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STAND_FRICTION", 0.0f); });
            static const auto& standFriction = standFriction_tuned.get();
            // The stage's order - the support budget, this limit, the
            // controller - is ragdollcore's (planUprightControl).
            if (auto correction = RagdollCore::planUprightControl(upright, mUprightLocomoting,
                    correctTranslation, contacts, { *mLeftFootBodyIndex, *mRightFootBodyIndex }, standFriction,
                    profile))
            {
                mUprightControllerInput = upright;
                mUprightControllerOutput = *correction;
            }
        }

#ifdef OPENMW_RAGDOLL_DEV_API
        // Bodies under the floor while down (play test 2026-09-29: "the
        // enemy fell in the stairs and clipped into the ground").
        // OPENMW_RAGDOLL_SINK_TRACE: every 0.25 s while falling, fallen or
        // getting up, the body whose centre lies deepest under the
        // collision surface straight above it (negative = above it) and
        // the deepest floor contact.
        static const auto traceSink_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_SINK_TRACE") != nullptr; });
        static const auto& traceSink = traceSink_tuned.get();
        if (traceSink && mSurfaceQuery && mControllerOutput && mFixedSteps % 15 == 0
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp))
        {
            float deepest = -1.0e9f;
            std::size_t deepestBody = 0;
            for (std::size_t i = 0; i < telemetry.mBodies.size(); ++i)
            {
                const JPH::RVec3 centre = telemetry.mBodies[i].mCenterOfMass;
                const auto hit = mSurfaceQuery(
                    JPH::RVec3(centre.GetX(), centre.GetY(), centre.GetZ() + 80.0), -JPH::Vec3::sAxisZ(), 160.0f);
                if (!hit)
                    continue;
                const float depth = static_cast<float>(hit->first.GetZ() - centre.GetZ());
                if (depth > deepest)
                {
                    deepest = depth;
                    deepestBody = i;
                }
            }
            float penetration = 0.0f;
            for (const auto& contact : mObservedGroundContacts)
                penetration = std::max(penetration, contact.mPenetrationDepth);
            const JPH::RVec3 root = telemetry.mBodies.front().mCenterOfMass;
            Log(Debug::Info) << std::dec << std::fixed << std::setprecision(1) << "RAGDOLL_SINK actor="
                             << getPtr().getCellRef().getRefId() << " powered=" << mPowered
                             << " mode=" << static_cast<int>(mControllerOutput->mMode)
                             << " t=" << mControllerOutput->mTimeInMode << " depth=" << deepest
                             << " body=" << deepestBody << " contact_pen=" << penetration
                             << " ground=" << (mSupportEstimate && mSupportEstimate->hasGroundContact())
                             << " request=" << mRecoveryRequested << " anim=" << mRecoveryAnimationStarted
                             << mRecoveryAnimationFinished << " root=" << root.GetX() << ',' << root.GetY()
                             << ',' << root.GetZ();
        }
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_RECOVERY_TRACE") && mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
            && mFixedSteps % 6 == 0)
        {
            static unsigned inputSamples = 0;
            if (inputSamples < 400)
            {
                ++inputSamples;
                Log(Debug::Info) << std::dec << std::setprecision(4)
                    << "RAGDOLL_RECOVERY_INPUT step=" << mFixedSteps
                    << " player=" << (getPtr() == MWMechanics::getPlayer() ? 1 : 0)
                    << " prev_mode=" << static_cast<int>(mControllerOutput->mMode)
                    << " root_owned=" << input.mRootExternallyOwned
                    << " height=" << input.mPelvisHeight
                    << " fallen_max=" << profile.mFallenMaximumPelvisHeight
                    << " up=" << input.mPelvisUpDot
                    << " feet=" << static_cast<int>(input.mSupport.mLeftFootSupported)
                        + static_cast<int>(input.mSupport.mRightFootSupported);
            }
        }
#endif
        if (!getPtr().isEmpty() && MWBase::Environment::get().getWorld()->isFlying(getPtr()))
        {
            // Levitating actors are held upright by magic — keep the controller
            // in Standing instead of dropping into Falling/Bracing mid-air.
            input.mRootExternallyOwned = true;
            input.mSupport.mCenterOfMassSupported = true;
            input.mSupport.mLeftFootSupported = true;
            input.mSupport.mRightFootSupported = true;
        }
        RagdollCore::ActiveControllerOutput output;
        if (mController.step(input, duration, profile, output))
        {
            // A hit can arrive during the mode's minimum-duration guard.
            // Keep the one-shot latched until the controller actually
            // leaves recovery, then discard it before any later retry.
            mRecoveryInterrupted = input.mRecoveryInterrupted
                && (output.mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || output.mMode == RagdollCore::ActiveControllerMode::BlendBack);
            if (mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
                && (output.mMode == RagdollCore::ActiveControllerMode::Fallen
                    || output.mMode == RagdollCore::ActiveControllerMode::Falling))
            {
                // A collapsed or hit-interrupted rise must not leave its
                // animation flags latched into the next rise. Automatic
                // recovery requests a fresh floor get-up once settled again.
                mRecoveryRequested = false;
                mRecoveryAnimationStarted = false;
                mRecoveryAnimationFinished = false;
            }
            if (output.mMode != RagdollCore::ActiveControllerMode::GettingUp
                && output.mMode != RagdollCore::ActiveControllerMode::BlendBack)
                mSampledRecoveryTarget.reset();
            // An upright body called lying (the 11-16 play: seven drops
            // with no decided fall): what the ground was read from.
            if (output.mMode == RagdollCore::ActiveControllerMode::Fallen && input.mTorsoUpDot > 0.5f
                && mControllerOutput
                && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode)
                && mControllerOutput->mMode != RagdollCore::ActiveControllerMode::GettingUp
                && mControllerOutput->mMode != RagdollCore::ActiveControllerMode::BlendBack)
                Log(Debug::Info) << "RAGDOLL_FALLEN_FROM_FEET actor=" << getPtr().getCellRef().getRefId()
                                 << " from=" << static_cast<int>(mControllerOutput->mMode)
                                 << " ground_contacts=" << input.mSupport.mGroundContactCount
                                 << " foot_contacts=" << input.mSupport.mFootContactCount
                                 << " ground_z=" << input.mSupport.mGroundCenter.GetZ()
                                 << " pelvis_z=" << telemetry.mBodies[*mPelvisBodyIndex].mCenterOfMass.GetZ()
                                 << " pelvis_height=" << input.mPelvisHeight
                                 << " torso_up=" << input.mTorsoUpDot
                                 << " speed=" << input.mCenterOfMassVelocity.Length()
                                 << " held_dropped=" << mHeldGroundContactsDropped;
            // R3 (11-25 night, research bump-falls.md): the controller's own
            // Standing -> Stumbling -> Falling never decided a fall, so a body
            // bumped over (CALM why=bump, a guard charging past) got no
            // brace, grab or catch and no FALL_DECIDED (fight6 04:39:42:
            // GETUP_END since_fall=1070). Entering Falling from its feet
            // with no fall decided in the last second now decides one.
            // OPENMW_RAGDOLL_CONTROLLER_FALL = 0: as before.
            {
                static const auto controllerFall_tuned = RagdollCore::tuned<bool>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTROLLER_FALL");
                    return !(text && std::atoi(text) == 0);
                });
                using Mode = RagdollCore::ActiveControllerMode;
                const bool actorDead = !getPtr().isEmpty() && getPtr().getClass().isActor()
                    && getPtr().getClass().getCreatureStats(getPtr()).isDead();
                const bool inFallingNow = output.mMode == Mode::Falling;
                const bool swimmingGuard = isPhysicalSwimming() || mSwimBlend > 0.05f;
                const bool enteredFromFeet = mControllerOutput
                    && (mControllerOutput->mMode == Mode::Standing || mControllerOutput->mMode == Mode::Bracing
                        || mControllerOutput->mMode == Mode::Stumbling);
                if (inFallingNow && !swimmingGuard)
                {
                    if (enteredFromFeet)
                    {
                        mControllerFallPending = true;
                        mControllerFallGrace = 0.0f;
                    }
                    mControllerFallGrace += duration;
                }
                else
                {
                    mControllerFallPending = false;
                    mControllerFallGrace = 0.0f;
                }
                // Guard against hair-trigger 2-frame pebble trips (6:06.67) and 42 deg
                // downhill sprint falls (4:22.9): require either genuine severe tilt
                // (pelvis up < 0.55, > ~56 deg), active combat hit-stun, or sustained
                // unsupported Falling for >= 0.22 s before committing to a full fall.
                // On steep slopes (>= 24 deg) without combat hit-stun, stay actively
                // powered (climbing or scrambling/sliding down) rather than releasing
                // into limp ragdoll, which locked out player movement and risked clipping
                // through thin heightfield triangles.
                const bool onSteepSlopeNoCombat = mSituationKnown && mSituation.mSlopeDegrees >= 24.0f
                    && !mHitStun.active() && !mStaggerPosture.active();
                const bool peacefulNpc = !getPtr().isEmpty() && getPtr() != MWMechanics::getPlayer()
                    && getPtr().getClass().isActor()
                    && !getPtr().getClass().getCreatureStats(getPtr()).getAiSequence().isInCombat()
                    && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Nothing
                    && !mHitStun.active() && !mStaggerPosture.active();
                const bool genuineFall = !onSteepSlopeNoCombat
                    && (peacefulNpc
                        ? (input.mPelvisUpDot < 0.45f || mControllerFallGrace >= 0.40f)
                        : (input.mPelvisUpDot < 0.55f || mHitStun.active() || mControllerFallGrace >= 0.22f));
                const auto obsLifecycle = currentBodyLifecycle();
                if (controllerFall_tuned.get() && inFallingNow && mControllerFallPending && genuineFall
                    && obsLifecycle.mIsStandingControlled && !swimmingGuard && mFallDecidedTime > 1.0f)
                {
                    mControllerFallPending = false;
                    decideFall("controller",
                        { input.mCenterOfMassVelocity.GetX(), input.mCenterOfMassVelocity.GetY() });
                }
                // Seat-drop / butt-fall recovery (user bookmark 9:09): if an actor's
                // pelvis collapses onto flat ground (< 24.5 u height AND genuinely down
                // near the feet < 26.5 u — never on slopes >= 22 deg where feet/hands
                // plant high on angled rock ahead of the crouched pelvis!) while the spine
                // stays upright enough to fool Falling, release into a real fall.
                const bool sneakingNow = !getPtr().isEmpty() && getPtr().getClass().isActor()
                    && getPtr().getClass().getCreatureStats(getPtr()).getStance(
                        MWMechanics::CreatureStats::Stance_Sneak);
                const bool inRecoveryNow = output.mMode == Mode::GettingUp || output.mMode == Mode::BlendBack
                    || output.mMode == Mode::Fallen;
                const bool pelvisNearFeetLevel
                    = !std::isfinite(input.mPelvisAboveFeet) || input.mPelvisAboveFeet < 26.5f;
                const bool onSlopeNow = mSituationKnown && mSituation.mSlopeDegrees >= 22.0f;
                const bool seatedOnGround = obsLifecycle.mIsUprightStanding && !swimmingGuard && !sneakingNow
                    && !inRecoveryNow && mHillClimbBlend < 0.12f && !onSlopeNow && pelvisNearFeetLevel
                    && input.mPelvisHeight > 0.0f && input.mPelvisHeight < 24.5f
                    && input.mSupport.mGroundContactCount > input.mSupport.mFootContactCount;
                mSeatDropTimer = seatedOnGround ? (mSeatDropTimer + duration) : 0.0f;
                if (mSeatDropTimer >= 0.14f && mFallDecidedTime > 1.0f)
                {
                    mSeatDropTimer = 0.0f;
                    const JPH::Vec3 back = -reactionForward();
                    decideFall("seat_drop", { back.GetX(), back.GetY() });
                }
            }
            const auto prevModeForGetUp = mControllerOutput
                ? std::optional<RagdollCore::ActiveControllerMode>(mControllerOutput->mMode)
                : std::nullopt;
            mControllerInput = input;
            mControllerOutput = output;
            {
                using Mode = RagdollCore::ActiveControllerMode;
                if (output.mMode == Mode::Falling || output.mMode == Mode::Fallen || output.mMode == Mode::GettingUp
                    || output.mMode == Mode::BlendBack)
                    mSinceDownFinished = 0.0f;
                else
                    mSinceDownFinished = std::min(100.0f, mSinceDownFinished + duration);
                // K2_GETUP_REACT: arm once per fall when entering Fallen or GettingUp;
                // expire when > 1.2 s back on feet; hand over cleanly if a strike-back
                // was queued in late GettingUp once feet and pelvis are ready.
                if (RagdollCore::getUpReactEnabled())
                {
                mGetUpLastBlowAge = std::min(10.0f, mGetUpLastBlowAge + duration);
                const bool wasDown = prevModeForGetUp
                    && (*prevModeForGetUp == Mode::Fallen || *prevModeForGetUp == Mode::GettingUp
                        || *prevModeForGetUp == Mode::BlendBack);
                if (output.mMode == Mode::Fallen
                    || (output.mMode == Mode::GettingUp && !wasDown))
                {
                    if (mGetUpReactState != GetUpReactState::Armed)
                    {
                        mGetUpReactState = GetUpReactState::Armed;
                        ++mGetUpReactFallId;
                    }
                    mGetUpStrikePending = false;
                    mGetUpStrikeTimer = 0.0f;
                    mGetUpLastBlowAge = 10.0f;
                }
                else if (output.mMode == Mode::Falling)
                {
                    mGetUpStrikePending = false;
                    mGetUpStrikeTimer = 0.0f;
                }
                else if (output.mMode == Mode::Standing || output.mMode == Mode::Bracing
                    || output.mMode == Mode::Stumbling)
                {
                    if (mGetUpReactState == GetUpReactState::Armed && mSinceDownFinished > 1.2f)
                        mGetUpReactState = GetUpReactState::None;
                }
                if (mGetUpStrikePending)
                {
                    mGetUpStrikeTimer += duration;
                    if (mGetUpStrikeTimer > 0.90f || rollOwnsBody())
                    {
                        mGetUpStrikePending = false;
                        mGetUpStrikeTimer = 0.0f;
                    }
                    else if (output.mMode == Mode::BlendBack || output.mMode == Mode::GettingUp)
                    {
                        const bool footSupported = input.mSupport.mLeftFootSupported || input.mSupport.mRightFootSupported;
                        float standH = mPelvisHeightOutput.mTargetHeight.value_or(68.0f);
                        if (standH < 45.0f)
                            standH = 68.0f;
                        const bool readyForStrikeStand = footSupported
                            && ((output.mMode == Mode::BlendBack && input.mPelvisUpDot >= 0.70f)
                                || (output.mMode == Mode::GettingUp && input.mPelvisUpDot >= 0.78f
                                    && input.mPelvisHeight >= 0.72f * standH
                                    && (!mActiveGetUpTrack || mGetUpTrackPlayer.phase() >= 0.78f)));
                        if (readyForStrikeStand)
                        {
                            finishGetUpForReaction("strike");
                            output = *mControllerOutput;
                        }
                    }
                }
                if (mPlayerGetUpRollWait > 0.0f)
                {
                    mPlayerGetUpRollWait = std::max(0.0f, mPlayerGetUpRollWait - duration);
                    if (output.mMode == Mode::Falling || output.mMode == Mode::Fallen || rollOwnsBody())
                        mPlayerGetUpRollWait = 0.0f;
                    else if (output.mMode == Mode::Standing || output.mMode == Mode::Bracing
                        || isInLateGetUpForReaction())
                    {
                        mPlayerGetUpRollWait = 0.0f;
                        beginPlayerGetUpRoll();
                        output = *mControllerOutput;
                    }
                }
                }
                const bool downOrRising = mSoftRootToppled || mFallDecidedTime < 1.0f
                    || output.mMode == Mode::Falling || output.mMode == Mode::Fallen
                    || output.mMode == Mode::GettingUp || output.mMode == Mode::BlendBack;
                RagdollCore::stepSpellKnockdownImmunity(mSpellKnockdownImmunity, downOrRising, duration);
            }
            if (mPowered && !getPtr().isEmpty() && getPtr().getClass().isActor())
            {
                const bool actorDead = getPtr().getClass().getCreatureStats(getPtr()).isDead();
                const bool flying = MWBase::Environment::get().getWorld()->isFlying(getPtr());
                RagdollCore::FirmRiseSettings frSettings;
                frSettings.mEnabled = k2FirmRise();
                RagdollCore::FirmRiseInput frIn;
                frIn.mMode = output.mMode;
                frIn.mBothFeetSupported = input.mSupport.mLeftFootSupported && input.mSupport.mRightFootSupported;
                frIn.mSlopeKnown = mSituationKnown;
                frIn.mSlopeDegrees = mSituation.mSlopeDegrees;
                frIn.mOnMovingSurface = mStandingOnMovingSurface;
                frIn.mExempt = mDying || actorDead || paralyzeStiff()
                    || (mJumpCommanded > 0.0f && mJumpAirborne) || flying
                    || isPhysicalSwimming() || mSwimBlend > 0.05f;
                frIn.mNewBlow = mFirmRiseNewBlow;
                mFirmRiseNewBlow = false;
                // A failed rise: is the body through the surface? The arena's
                // awnings are two thin sheets; a body falling on them can end
                // between the two, 5 to 12 units under the top (12-17).
                if (mFirmRise.mRisingAttemptOpen && mSurfaceQuery && mPelvisBodyIndex && mTorsoBodyIndex
                    && (output.mMode == RagdollCore::ActiveControllerMode::Falling
                        || output.mMode == RagdollCore::ActiveControllerMode::Fallen))
                {
                    const auto under = [&](std::size_t body) {
                        return mSurfaceQuery(JPH::RVec3(telemetry.mBodies[body].mCenterOfMass)
                                       + JPH::RVec3(0.0, 0.0, 20.0),
                            -JPH::Vec3::sAxisZ(), 20.0f)
                            .has_value();
                    };
                    frIn.mSunkInGround = under(*mPelvisBodyIndex) && under(*mTorsoBodyIndex);
                }
                const osg::Vec3f actorPos = getPtr().getRefData().getPosition().asVec3();
                frIn.mActorPosition = Misc::Convert::toJolt<JPH::RVec3>(actorPos);
                const RagdollCore::FirmRiseResult frOut = RagdollCore::stepFirmRise(frIn, frSettings, mFirmRise, duration);
                if (frOut.mRecordedFirmSpot)
                {
                    mFirmRiseFirmUpdated = true;
                    mFirmRiseCell = getPtr().isInCell() ? getPtr().getCell() : nullptr;
                }
                if (frOut.mTriggerRescue)
                {
                    mFirmRiseRescueTarget = frOut.mRescuePosition;
                    mFirmRiseRescueCount = frOut.mFailedGetUps;
                }
            }
            refreshBodyLifecycle(0.0f);
            mObservationExit = nullptr;
        }
    }

        void PassiveRagdollEntry::moveGuardZone(float countsRight, float countsUp, bool reset)
    {
        if (reset)
        {
            mGuardZoneX = mGuardZoneY = 0.0f;
            mShieldSteerX = mShieldSteerY = 0.0f;
        }
        mGuardZoneX += countsRight;
        mGuardZoneY += countsUp;
        const float length = std::hypot(mGuardZoneX, mGuardZoneY);
        if (length > sGuardZoneMaxCounts)
        {
            mGuardZoneX *= sGuardZoneMaxCounts / length;
            mGuardZoneY *= sGuardZoneMaxCounts / length;
        }
        mShieldSteerX += countsRight / sShieldSteerMaxCounts;
        mShieldSteerY += countsUp / sShieldSteerMaxCounts;
        const float shieldLen = std::hypot(mShieldSteerX, mShieldSteerY);
        if (shieldLen > 1.0f)
        {
            mShieldSteerX /= shieldLen;
            mShieldSteerY /= shieldLen;
        }
    }

        void PassiveRagdollEntry::stepShieldSteer(float dt, float shieldWeight, bool active)
    {
        if (!(dt > 0.0f) || !std::isfinite(dt))
            return;
        // Gently drift shield steer back toward front-center while held so
        // turning the camera toward an attacker does not leave the shield
        // permanently pinned on the far flank or overhead.
        if (active)
        {
            const float recenter = std::exp(-dt / 0.85f);
            mShieldSteerX *= recenter;
            mShieldSteerY *= recenter;
        }
        const float targetX = active ? mShieldSteerX : 0.0f;
        const float targetY = active ? mShieldSteerY : 0.0f;
        const float tau = active ? std::clamp(0.032f + shieldWeight * 0.0018f, 0.035f, 0.095f) : 0.10f;
        const float alpha = 1.0f - std::exp(-dt / tau);
        mShieldSmoothX += (targetX - mShieldSmoothX) * alpha;
        mShieldSmoothY += (targetY - mShieldSmoothY) * alpha;
        if (!active && std::hypot(mShieldSmoothX, mShieldSmoothY) < 1e-3f)
            mShieldSmoothX = mShieldSmoothY = 0.0f;
    }

        auto PassiveRagdollEntry::activeGuardForward() const -> JPH::Vec3
    {
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        if (mShield && mGuardActive)
        {
            const auto steer = RagdollCore::computeShieldSteerPose(mShieldSmoothX, mShieldSmoothY);
            const float shieldYaw = yaw + steer.mShieldAzimuth;
            return JPH::Vec3(std::sin(shieldYaw), std::cos(shieldYaw), 0.0f);
        }
        if (mGuardActive && mGuardForward.LengthSq() > 1e-6f)
            return mGuardForward;
        return JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
    }

        auto PassiveRagdollEntry::guardZone() const -> GuardZone
    {
        if (std::hypot(mGuardZoneX, mGuardZoneY) < sGuardZoneDeadCounts)
            return GuardZone::Middle;
        if (std::abs(mGuardZoneY) >= std::abs(mGuardZoneX))
            return mGuardZoneY > 0.0f ? GuardZone::High : GuardZone::Low;
        return mGuardZoneX > 0.0f ? GuardZone::Right : GuardZone::Left;
    }

}
