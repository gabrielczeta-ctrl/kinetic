// PassiveRagdollEntry: rollanddodge implementation.
#include "../ragdollentryincludes.hpp"
#include <ragdollcore/targetlock.hpp>

namespace MWPhysics
{
    namespace
    {
        // From the squat to standing (the rise of the Kimodo combat rolls: hips 0.33 to 0.98 in 0.54 s).
        constexpr float sRollRiseTime = 0.5f;
        // The spine's motor torque in a roll, of its standing torque (3 curls late, 6 in time).
        constexpr float sRollTrunkStrength = 6.0f;
        // The low side roll out of a get-up (RagdollCore::fullGetUpRollUnlocked not met): its ground
        // speed (a combat roll has 170-235 u/s and up), and the time to squat before it tips over.
        constexpr float sLowSideRollSpeed = 130.0f;
        constexpr float sLowSideRollSquat = 0.24f;
    }
// PassiveRagdollEntry, part 3 of 12: the drop roll and the dodge.
        auto PassiveRagdollEntry::computeRollAgilityTuning(bool fromCrouch) const -> RagdollCore::RollAgilityTuning
    {
        RagdollCore::RollAgilityInput in;
        in.mFromCrouch = fromCrouch;
        const MWWorld::Ptr ptr = getPtr();
        if (!ptr.isEmpty() && ptr.getClass().isNpc())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            in.mAgility = stats.getAttribute(ESM::Attribute::Agility).getModified();
            in.mSpeed = stats.getAttribute(ESM::Attribute::Speed).getModified();
            in.mAcrobatics = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
            in.mFatigueTerm = stats.getFatigueTerm();
            const float cap = ptr.getClass().getCapacity(ptr);
            in.mEncumbranceRatio = cap > 0.0f ? ptr.getClass().getEncumbrance(ptr) / cap : 0.0f;
            in.mBeastRace = beastParkourRace();
        }
        return RagdollCore::evaluateRollAgilityTuning(in);
    }

        void PassiveRagdollEntry::applyRollAgilityTuning(const RagdollCore::RollAgilityTuning& tuning)
    {
        mRollRiseTime = std::clamp(tuning.mRiseTime, 0.16f, sRollRiseTime);
        mRollAbsorbTime = std::clamp(tuning.mAbsorbTime, 0.045f, 0.12f);
        mRollRateCap = std::max(5.5f, tuning.mRateCap);
        mRollRateScale = std::clamp(tuning.mMinRateScale, 0.85f, 1.85f);
        mRollSpeedKeep = std::clamp(tuning.mSpeedKeep, 0.65f, 0.96f);
        mRollTrackRateScale = std::clamp(tuning.mTrackRateScale, 0.85f, 1.85f);
    }

        auto PassiveRagdollEntry::rollOwnsBody() const -> bool
    {
        return mRollPhase == RollPhase::Absorb || mRollPhase == RollPhase::Roll || mRollPhase == RollPhase::Rise;
    }

    // Held for the one step: a roll that ends, or is cut short, gives the trunk its own strength back at once.
        void PassiveRagdollEntry::setRollTrunkStrength(float scale)
    {
        constexpr std::array<RagdollCore::BodyChannel, 2> channels{ RagdollCore::BodyChannel::Trunk,
            RagdollCore::BodyChannel::Head };
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            RagdollCore::LeaseRequest request;
            request.mTorqueScale = scale;
            auto& id = mRollTrunkLeases[i];
            if (mLeases.live(id))
            {
                mLeases.update(id, request);
                mLeases.renew(id, 0.02f);
            }
            else
            {
                RagdollCore::LeaseTiming timing;
                timing.mDuration = 0.02f;
                id = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Locomotion, request, timing);
            }
        }
    }

        auto PassiveRagdollEntry::rollOwnsLegs() const -> bool
    {
        const float riseTime = std::max(0.14f, mRollRiseTime);
        return mRollPhase == RollPhase::Absorb || mRollPhase == RollPhase::Roll
            || (mRollPhase == RollPhase::Rise && mRollPhaseTime < 0.6f * riseTime);
    }

        auto PassiveRagdollEntry::rollLeads() const -> bool
    {
        const float riseTime = std::max(0.14f, mRollRiseTime);
        return mRollPhase == RollPhase::Absorb || mRollPhase == RollPhase::Roll
            || (mRollPhase == RollPhase::Rise && mRollPhaseTime < 0.6f * riseTime);
    }

    // OPENMW_RAGDOLL_ROLL_RUN_OUT "on, from" (user 12-18: "returning from a roll makes us start from
    // full stop"): a roll that comes up while its actor asks to move runs out of it. Before, the
    // whole rise held the asked velocity at zero, and the roll's end (the body carried past its
    // feet, as every roll at speed is) began a flinch whose posture held it at zero for 0.7 s more:
    // in play 142 u/s at the end of the roll, 16 u/s 0.1 s later, the keys back after 0.75 s.
    // `from`: the share of the rise after which the keys count (0.6 = as the roll lets go of the legs).
    // `keep`: a dodge roll (from the ground, not a drop) whose actor asks to move keeps this share
    // of its entry speed, as ACRO_ROLL's keep does (0.28-0.45 there: the body came up at 60 u/s
    // out of a 220 u/s run, both feet planted under the rise). Measured 12-18, ROLL-01 run out,
    // 3 rolls each, the lowest speed in the roll and the speed 0.15 s after its end: before 6-53
    // and 8-124 u/s; "1,0.6,0" 53-80 and 71-177; "1,0,0" 55-80 and 184-188; "1,0,0.85" 104-117
    // and 142-176, back at the run's 220 u/s 0.3 s after the end. All stood.
        auto PassiveRagdollEntry::rollRunOut() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 1.0f, 0.0f, 0.85f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_ROLL_RUN_OUT", v);
            return v;
        });
        return value_tuned.get();
    }

    // Rising out of a roll onto the feet, far enough up for the asked velocity to count again.
        auto PassiveRagdollEntry::rollGivesKeysBack() const -> bool
    {
        const auto& runOut = rollRunOut();
        const float riseTime = std::max(0.14f, mRollRiseTime);
        return runOut[0] > 0.0f && mRollPhase == RollPhase::Rise && !mRollToBack
            && mRollPhaseTime >= std::clamp(runOut[1], 0.0f, 1.0f) * riseTime;
    }

        auto PassiveRagdollEntry::rollHoldsWeaponArms() const -> bool
    {
        if (mRollPhase == RollPhase::Absorb || mRollPhase == RollPhase::Roll)
            return true;
        if (mRollPhase != RollPhase::Rise)
            return false;
        // Keep weapon/shield arms tucked across the front of the chest through
        // the face-down early half of Rise so tipFrame()'s world-+Z standing
        // guard never wrenches the arms behind the back. Hand back once past
        // 55% of Rise and the torso is coming upright (or 85% ceiling).
        const float riseTime = std::max(0.14f, mRollRiseTime);
        if (mRollPhaseTime < 0.55f * riseTime)
            return true;
        if (mRollPhaseTime >= 0.85f * riseTime)
            return false;
        if (mTorsoBodyIndex)
            if (const auto up = rollBodyUp(*mTorsoBodyIndex, mTorsoLocalUp))
                return up->GetZ() < 0.55f;
        return false;
    }

        auto PassiveRagdollEntry::rollWeaponNoclip() const -> bool
    {
        // Noclip held weapons & shields through terrain/props/bodies during the
        // ground roll and tucked early rise (unless actively swinging a counter)
        // so long weapons/shields never snag on the floor and lever arms behind
        // the back. The actor's own body stays solid on Layers::RAGDOLL.
        return rollHoldsWeaponArms() && !mSwing.mSwinging;
    }

        auto PassiveRagdollEntry::armHoldsRollProtectedItem(std::size_t side) const -> bool
    {
        if (armWeaponInHand(side) || armShieldOn(side))
            return true;
        return side == 0 && armWeaponInHand(1) && mWeapon
            && (mWeapon->mTwoHanded || halfSwordGrip() || mMurder.has_value());
    }

    // A body vector's angle about the roll axis from straight up (positive
    // = pitched along the travel). atan2 of the vector, so a twist off
    // the axis does not drift it the way summed step rotations did.
        auto PassiveRagdollEntry::rollTheta(JPH::Vec3Arg v) const -> float
    {
        const JPH::Vec3 e = mRollAxis.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisY());
        return std::atan2(v.Dot(e), v.Dot(JPH::Vec3::sAxisZ()));
    }

        auto PassiveRagdollEntry::dropRollState() const -> RagdollCore::DropRollState
    {
        RagdollCore::DropRollState r;
        r.mPhase = rootRollPhase();
        r.mPhaseTime = mRollPhaseTime;
        r.mTotal = mRollTotal;
        r.mTheta = mRollTheta;
        r.mThetaRawLast = mRollThetaRawLast;
        r.mRate = mRollRate;
        r.mTarget = mRollTarget;
        r.mTwistTime = mRollTwistTime;
        r.mStallTime = mRollStallTime;
        r.mTuck = mRollTuck;
        r.mPosture = mRollPosture;
        r.mHandsReleased = mRollHandsReleased;
        return r;
    }

        void PassiveRagdollEntry::storeDropRollState(const RagdollCore::DropRollState& r)
    {
        switch (r.mPhase)
        {
            case RagdollCore::RootRollPhase::Absorb:
                mRollPhase = RollPhase::Absorb;
                break;
            case RagdollCore::RootRollPhase::Roll:
                mRollPhase = RollPhase::Roll;
                break;
            case RagdollCore::RootRollPhase::Rise:
                mRollPhase = RollPhase::Rise;
                break;
            default:
                break; // None and Armed are the integration's
        }
        mRollPhaseTime = r.mPhaseTime;
        mRollTotal = r.mTotal;
        mRollTheta = r.mTheta;
        mRollThetaRawLast = r.mThetaRawLast;
        mRollRate = r.mRate;
        mRollTarget = r.mTarget;
        mRollTwistTime = r.mTwistTime;
        mRollStallTime = r.mStallTime;
        mRollTuck = r.mTuck;
        mRollPosture = r.mPosture;
        mRollHandsReleased = r.mHandsReleased;
    }

        void PassiveRagdollEntry::publishRollCameraPov(bool active) const
    {
        if (!getPtr().isEmpty() && getPtr() == MWMechanics::getPlayer())
            RagdollCore::setRollCameraPov(mRollPovPitch, mRollPovRoll, active);
    }

        void PassiveRagdollEntry::setRollBodyFriction(bool low)
    {
        if (!mRagdoll || mRollFrictionReduced == low)
            return;
        mRollFrictionReduced = low;
        const float scale = low ? 0.15f : 1.0f;
        for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
        {
            if (isDetachedWeaponBody(i))
                continue;
            if ((mLeftFootBodyIndex && i == *mLeftFootBodyIndex)
                || (mRightFootBodyIndex && i == *mRightFootBodyIndex))
                continue;
            mRagdoll->setBodyFrictionScale(i, scale);
        }
    }

        void PassiveRagdollEntry::resetDropRoll(const char* why)
    {
        setRollBodyFriction(false);
        if (mRollPhase != RollPhase::None && dropRollTrace())
            Log(Debug::Info) << "RAGDOLL_ROLL reset actor=" << getPtr().getCellRef().getRefId() << " why=" << why;
        mRollPhase = RollPhase::None;
        mRollPhaseTime = 0.0f;
        mRollTuck = 0.0f;
        mRollPosture = 0.0f;
        mRollBaseSet = false;
        mRollFromGetUp = false;
        mRollLowSide = false;
        mRollEntryZSet = false;
        mRollTrackApplied = false;
        mRollTrackPlayer.reset();
        clearTrackLatchedContacts();
        // Wrap any residual somersault pitch to [-pi, pi] so the camera POV
        // settles upright smoothly over ~0.22 s instead of snapping or unwinding.
        constexpr float twoPi = 6.283185307f;
        mRollPovPitch = std::remainder(mRollPovPitch, twoPi);
        publishRollCameraPov(std::abs(mRollPovPitch) > 1e-3f || std::abs(mRollPovRoll) > 1e-3f);
        // The planted hands let go (as at the mantle's end).
        const std::array<std::optional<RagdollArmRequest>*, 2> requests{ &mLeftArmTarget, &mRightArmTarget };
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (mRollHands[side] && *requests[side] && (*requests[side])->mBrace)
                (*requests[side])->mReleasing = true;
            mRollHands[side] = false;
        }
        // The landing hold ends with the landing's fall state (the hard
        // landing branch clears it there); only a roll ended before that
        // started keeps nothing latched.
        if (!mKinematicRootFalling)
            mRollOwnsLanding = false;
    }

        auto PassiveRagdollEntry::npcCanCombatRoll() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        if (stats.isDead())
            return false;
        const float acro = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        return acro >= RagdollCore::sNpcRollAcrobatics;
    }

    // The roll may run: the powered player (or acrobatic NPCs for combat
    // rolls / ukemi breakfalls, or an enemy NPC in K2_GETUP_REACT) upright
    // on a held root, no hit, no mantle.
        auto PassiveRagdollEntry::dropRollCanRun(bool allowGetUpRoll, bool allowHitStun) const -> bool
    {
        const auto& s = dropRollSettings();
        if (!s.mOn || !mPowered || !mRagdoll || !mSituationKnown || !mPelvisBodyIndex || !mTorsoBodyIndex
            || !mRagdoll->isRootKinematic() || (!allowHitStun && mHitStun.active()) || mantling()
            || !getPtr().getClass().isNpc())
            return false;
        const bool getUpReact = RagdollCore::getUpReactEnabled();
        const bool isGetUpRoll = getUpReact && (allowGetUpRoll || mRollFromGetUp);
        const bool allowNpc = npcCanCombatRoll() || isGetUpRoll;
        if (s.mPlayerOnly && getPtr() != MWMechanics::getPlayer() && !allowNpc)
            return false;
        if (!getPtr().isEmpty())
        {
            if (isGetUpRoll)
            {
                const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
                if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown())
                    return false;
            }
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            if (world && (world->isSwimming(getPtr()) || world->isFlying(getPtr())))
                return false;
        }
        if (isPhysicalSwimming() || mSwimBlend > 0.05f)
            return false;
        const auto mode = mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Standing;
        if (mode == RagdollCore::ActiveControllerMode::Standing || mode == RagdollCore::ActiveControllerMode::Bracing
            || mode == RagdollCore::ActiveControllerMode::Stumbling)
            return true;
        if (getUpReact && allowGetUpRoll && isInLateGetUpForReaction())
            return true;
        return false;
    }

        auto PassiveRagdollEntry::isInLateGetUpForReaction() const -> bool
    {
        if (!mPowered || !mRagdoll || !mControllerOutput || !mControllerInput || !mSupportEstimate
            || mDying || mRecoveryInterrupted || !mRagdoll->isRootKinematic())
            return false;
        const bool footSupported = mSupportEstimate->mLeftFootSupported || mSupportEstimate->mRightFootSupported;
        if (!footSupported)
            return false;
        using Mode = RagdollCore::ActiveControllerMode;
        const Mode mode = mControllerOutput->mMode;
        if (mode == Mode::BlendBack)
            return mControllerInput->mPelvisUpDot >= 0.65f;
        if (mode != Mode::GettingUp || !mRecoveryAnimationStarted)
            return false;
        float standH = mPelvisHeightOutput.mTargetHeight.value_or(0.0f);
        if (standH < 45.0f && mPelvisBodyIndex)
        {
            if (const auto it = mStandingBodyPositions.find(*mPelvisBodyIndex); it != mStandingBodyPositions.end())
                standH = it->second.GetZ() * mReplayCreationOptions.mUniformScale;
        }
        if (standH < 45.0f)
            standH = 68.0f;
        const bool heightReady = mControllerInput->mPelvisHeight >= std::max(36.0f, 0.55f * standH);
        const bool uprightReady = mControllerInput->mPelvisUpDot >= 0.65f && mControllerInput->mTorsoUpDot >= 0.55f;
        const bool progressReady = mActiveGetUpTrack != nullptr
            ? (mGetUpTrackPlayer.phase() >= 0.62f || mControllerOutput->mTimeInMode >= 0.70f)
            : (mControllerOutput->mTimeInMode >= 0.60f);
        return heightReady && uprightReady && progressReady;
    }

        auto PassiveRagdollEntry::finishGetUpForReaction(const char* why) -> bool
    {
        if (!mPowered || !mRagdoll || !mControllerOutput)
            return false;
        using Mode = RagdollCore::ActiveControllerMode;
        const Mode mode = mControllerOutput->mMode;
        if (mode != Mode::GettingUp && mode != Mode::BlendBack)
            return true;
        mController.reset(Mode::Standing);
        mControllerOutput = mController.getOutput();
        mActiveGetUpTrack = nullptr;
        mGetUpTrackPlayer.reset();
        mGetUpTrackElapsed = 0.0f;
        mRecoveryRequested = false;
        mRecoveryAnimationStarted = false;
        mRecoveryAnimationFinished = false;
        mRecoveryInterrupted = false;
        mRecoveryReferencePose.reset();
        mSampledRecoveryTarget.reset();
        mCancelRecoveryAnimation = true;
        mRisePunishedThisFall = false;
        mHadRecovery = true;
        mSinceGetUp = 0.0f;
        mSinceDownFinished = 0.0f;
        if (mCurrentPhysicsPoseCaptured)
            mStandingLegPose = mCurrentPhysicsPose;
        Log(Debug::Info) << "RAGDOLL_GETUP_END actor=" << getPtr().getCellRef().getRefId()
                         << " since_fall=" << mFallDecidedTime << " via=getup_" << (why ? why : "react");
        refreshBodyLifecycle(0.0f);
        return true;
    }

        auto PassiveRagdollEntry::isNpcLaneSafe(
            JPH::Vec3Arg travelIn, float distance, float halfWidth, bool checkWall, const char* kind) const -> bool
    {
        if (!mSurfaceQuery || !mSituationKnown || !(distance > 0.0f))
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty())
            return false;
        JPH::Vec3 travel(travelIn.GetX(), travelIn.GetY(), 0.0f);
        if (travel.LengthSq() < 1e-4f)
            return false;
        travel = travel.Normalized();
        const JPH::Vec3 side(-travel.GetY(), travel.GetX(), 0.0f);
        const auto down = mSurfaceQuery(mSituationCom, -JPH::Vec3::sAxisZ(), 200.0f);
        if (!down)
            return false;
        const double ground = down->first.GetZ();
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool checkWater = world != nullptr && ptr.isInCell() && !world->isWalkingOnWater(ptr);
        const auto probeWalkable = [&](const JPH::RVec3& point, double refZ) -> std::optional<double> {
            const auto hit = mSurfaceQuery(
                JPH::RVec3(point.GetX(), point.GetY(), refZ + 40.0), -JPH::Vec3::sAxisZ(), 90.0f);
            if (!hit || hit->second.GetZ() < 0.80f)
                return std::nullopt;
            const double hitZ = hit->first.GetZ();
            if (std::abs(hitZ - refZ) > 22.0 || (ground - hitZ) > 36.0)
                return std::nullopt;
            if (checkWater
                && world->isUnderwater(ptr.getCell(),
                    osg::Vec3f(static_cast<float>(hit->first.GetX()), static_cast<float>(hit->first.GetY()),
                        static_cast<float>(hitZ) + 12.0f)))
                return std::nullopt;
            return hitZ;
        };
        const auto refuse = [&](const char* reason, float at) -> bool {
            if (kind)
                Log(Debug::Info) << "RAGDOLL_LEDGE_REFUSED kind=" << kind << " actor="
                                 << ptr.getCellRef().getRefId() << " reason=" << reason
                                 << " at=" << at << " dist=" << distance;
            return false;
        };
        const JPH::RVec3 startXY(mSituationCom.GetX(), mSituationCom.GetY(), ground);
        double prevZ = ground;
        float prevAhead = 0.0f;
        const float stepSize = 36.0f;
        for (float ahead = stepSize; ; ahead = std::min(distance, ahead + stepSize))
        {
            const JPH::RVec3 base = startXY + JPH::RVec3(travel * ahead);
            if (checkWall)
            {
                const float seg = ahead - prevAhead;
                const JPH::RVec3 rayStart = startXY + JPH::RVec3(travel * prevAhead) + JPH::RVec3(0.0, 0.0, (prevZ - ground) + 32.0);
                if (const auto wall = mSurfaceQuery(rayStart, travel, seg + 6.0f);
                    wall && std::abs(wall->second.GetZ()) < 0.5f)
                    return refuse("wall", ahead);
            }
            const auto centerZ = probeWalkable(base, prevZ);
            if (!centerZ)
                return refuse("drop_or_water", ahead);
            if (halfWidth > 1.0f)
            {
                if (!probeWalkable(base + JPH::RVec3(side * halfWidth), *centerZ)
                    || !probeWalkable(base - JPH::RVec3(side * halfWidth), *centerZ))
                    return refuse("side_drop", ahead);
            }
            prevZ = *centerZ;
            prevAhead = ahead;
            if (ahead >= distance - 1e-3f)
                break;
        }
        return true;
    }

        auto PassiveRagdollEntry::fullGetUpRoll() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return false;
        return RagdollCore::fullGetUpRollUnlocked(ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics),
            ptr.getClass().getCreatureStats(ptr).getAttribute(ESM::Attribute::Agility).getModified());
    }

    // The clear lane an NPC's roll at `speed` needs, run-out included.
        auto PassiveRagdollEntry::npcRollLane(float speed, bool lowSide) -> float
    {
        return lowSide ? 170.0f : std::clamp(speed * 1.15f + 50.0f, 220.0f, 360.0f);
    }

        auto PassiveRagdollEntry::canGetUpRollAlong(JPH::Vec3Arg travelIn, bool allowAfterBlow) const -> bool
    {
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        if (!RagdollCore::getUpReactEnabled() || mDying || rollOwnsBody() || mJumpAirborne
            || (!isPlayer && mNpcCombatRollCooldown > 0.0f))
            return false;
        if (!dropRollCanRun(/*allowGetUpRoll=*/true, /*allowHitStun=*/allowAfterBlow) || !mSurfaceQuery)
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return false;
        const bool full = fullGetUpRoll();
        if (isPlayer && !full)
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        const float cost = dodgeFatigueCost();
        if (stats.getFatigue().getCurrent() < cost)
            return false;
        // The player's roll needs only the room beginDodgeRoll asks of it.
        if (isPlayer)
            return isNpcLaneSafe(travelIn, 100.0f, /*halfWidth=*/0.0f, /*checkWall=*/true, "getup_roll");
        const auto rollTuning = computeRollAgilityTuning(/*fromCrouch=*/true);
        const float speed = mSituationKnown
            ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Length()
            : 0.0f;
        const float controlledSpeed = std::clamp(
            std::max(speed, rollTuning.mMinGroundSpeed), rollTuning.mMinGroundSpeed, rollTuning.mMaxGroundSpeed);
        // Cover the full roll + run-out travel distance (typically 220..340 u).
        const float rollDist = npcRollLane(controlledSpeed, !full);
        return isNpcLaneSafe(travelIn, rollDist, /*halfWidth=*/28.0f, /*checkWall=*/true, "getup_roll");
    }

        auto PassiveRagdollEntry::beginGetUpRoll(JPH::Vec3Arg travelIn, bool allowAfterBlow) -> bool
    {
        if (!canGetUpRollAlong(travelIn, allowAfterBlow))
            return false;
        JPH::Vec3 travel(travelIn.GetX(), travelIn.GetY(), 0.0f);
        travel = travel.Normalized();
        std::optional<double> entryPelvisZ;
        if (mPelvisBodyIndex && mCurrentPhysicsPoseCaptured)
            if (const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex))
                entryPelvisZ = pelvis->GetZ();
        using Mode = RagdollCore::ActiveControllerMode;
        const bool wasRecovering = mControllerOutput
            && (mControllerOutput->mMode == Mode::GettingUp || mControllerOutput->mMode == Mode::BlendBack);
        if (wasRecovering && !finishGetUpForReaction("roll"))
            return false;
        // Clear any lingering stun/posture from the triggering non-felling blow so
        // updateDropRoll does not immediately abort the roll on the same hit.
        mHitStun.reset();
        mStaggerPosture.reset();
        endBalanceV3Reaction();
        mRecoveryInterrupted = false;
        mRollFromGetUp = true;
        mRollLowSide = !fullGetUpRoll();
        mRollEntryZSet = entryPelvisZ.has_value();
        mRollEntryZ = entryPelvisZ.value_or(0.0);
        const float speed = mSituationKnown
            ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Length()
            : 0.0f;
        if (!beginDodgeRoll(travel, speed, /*fromCrouch=*/true))
        {
            mRollFromGetUp = false;
            mRollLowSide = false;
            mRollEntryZSet = false;
            return false;
        }
        const MWWorld::Ptr ptr = getPtr();
        auto& stats = ptr.getClass().getCreatureStats(ptr);
        auto fatigue = stats.getFatigue();
        const float rollCost = dodgeFatigueCost();
        fatigue.setCurrent(std::max(0.0f, fatigue.getCurrent() - rollCost));
        stats.setFatigue(fatigue);
        ++mDodges;
        ++mDodgeRolls;
        if (ptr != MWMechanics::getPlayer())
            mNpcCombatRollCooldown = 3.2f;
        mGetUpReactState = GetUpReactState::Rolled;
        mGetUpStrikePending = false;
        mGetUpStrikeTimer = 0.0f;
        refreshBodyLifecycle(0.0f);
        return true;
    }

    // The player's dodge key during a get-up (fullGetUpRoll only): once the
    // feet are under the body, roll the way the movement keys point, or back.
        auto PassiveRagdollEntry::beginPlayerGetUpRoll() -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        const float yaw = ptr.getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 right(facing.GetY(), -facing.GetX(), 0.0f);
        const auto& move = ptr.getClass().getMovementSettings(ptr);
        JPH::Vec3 travel = right * move.mPosition[0] + facing * move.mPosition[1];
        travel = travel.Length() > 0.1f ? travel.Normalized() : -facing;
        const bool rolled = beginGetUpRoll(travel, /*allowAfterBlow=*/true);
        Log(Debug::Info) << "RAGDOLL_GETUP_REACT actor=" << ptr.getCellRef().getRefId()
                         << " action=" << (rolled ? "roll" : "refused") << " trigger=dodge_key";
        return rolled;
    }

        auto PassiveRagdollEntry::drawGetUpReactRolls() -> std::pair<float, float>
    {
        if (mGetUpReactRng == 0)
            mGetUpReactRng = (static_cast<std::uint64_t>(mSerial) * 0x9e3779b97f4a7c15ull)
                ^ (mFixedSteps * 0xbf58476d1ce4e5b9ull) ^ 0x94d049bb133111ebull;
        const auto next01 = [&]() -> float {
            mGetUpReactRng = mGetUpReactRng * 6364136223846793005ull + 1442695040888963407ull
                + (mGetUpReactFallId * 2654435761ull);
            return static_cast<float>((mGetUpReactRng >> 40) & 0xffffffu) * (1.0f / 16777216.0f);
        };
        const float r1 = next01();
        const float r2 = next01();
        return { r1, r2 };
    }

        auto PassiveRagdollEntry::rollBodyUp(std::size_t body, JPH::Vec3Arg localUp) const -> std::optional<JPH::Vec3>
    {
        const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, body);
        if (!rotation)
            return std::nullopt;
        return (*rotation * localUp).Normalized();
    }

    // The touchdown speed from which the roll takes this landing: `from`,
    // or `runFrom` when the body left the ground running along the facing.
        auto PassiveRagdollEntry::dropRollFrom() const -> float
    {
        const auto& s = dropRollSettings();
        float from = s.mFrom;
        const float left = mRollGroundTravel.Length();
        if (s.mRunFrom > 0.0f && left >= s.mRunSpeed)
        {
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
            if ((mRollGroundTravel / left).Dot(facing) >= 0.7f)
                from = std::min(from, s.mRunFrom);
        }
        return from;
    }

        auto PassiveRagdollEntry::rollArmBusy(std::size_t side) const -> bool
    {
        // Balance V3 stage 2: owners are cleared each step, so read the holder
        // (this step's claim, else last step's owner) as the other busy checks do.
        const ArmOwner owner = RagdollCore::balanceV3At(2) ? armHolder(side) : mArmOwner[side];
        return owner == ArmOwner::HandControl || owner == ArmOwner::Tip || owner == ArmOwner::Guard
            || owner == ArmOwner::Support;
    }

        auto PassiveRagdollEntry::playerForcesRoll() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        return mSmallHopTime <= 0.0f && ptr == MWMechanics::getPlayer() && !ptr.isEmpty() && ptr.getClass().isActor()
            && ptr.getClass().getCreatureStats(ptr).getStance(MWMechanics::CreatureStats::Stance_Sneak);
    }

    // Arms the roll for a touchdown `timeToTouchdown` s ahead at
    // `touchdownSpeed`: travelling forward along the facing, with a clear
    // flat lane from the landing on (180 u, no wall). When `forced` (player
    // holding Ctrl/Sneak in the air), bypasses low-Acrobatics auto-roll
    // gates and relaxes takeoff direction so the player can roll on demand.
        auto PassiveRagdollEntry::dropRollArm(float touchdownSpeed, float timeToTouchdown, bool forced) -> bool
    {
        const auto& s = dropRollSettings();
        if (!dropRollCanRun() || !mSurfaceQuery)
            return false;
        const JPH::Vec3 flat(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
        const float vh = flat.Length();
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        // Travelling: along the travel, within 45 deg of the facing. A
        // long drop bleeds the run off (DROP-01 run off 800: 250 u/s at
        // the edge, ~15 at the touchdown): slower than `forward`, the roll
        // goes along the facing (the parachute landing roll turns the
        // fall itself), unless the body moves the other way.
        JPH::Vec3 travel = facing;
        if (vh >= s.mForward)
        {
            travel = flat / vh;
            if (!forced && travel.Dot(facing) < 0.7f)
                return false;
            if (forced && travel.Dot(facing) < 0.25f)
                travel = facing;
        }
        else if (!forced && vh > 10.0f && (flat / vh).Dot(facing) < 0.0f)
            return false;
        // How the body left the ground: off sideways or backward (a strafe
        // off a ledge; the drift bled off in the air) is no forward roll -
        // DROP-01 strafe off 500 rolled along the facing, ran out of
        // speed (result slow) and fell.
        const float leftSpeed = mRollGroundTravel.Length();
        if (!forced && leftSpeed > 50.0f && (mRollGroundTravel / leftSpeed).Dot(facing) < 0.7f)
            return false;
        const JPH::RVec3 landing = mSituationCom + JPH::RVec3(flat * timeToTouchdown);
        const auto down = mSurfaceQuery(landing, -JPH::Vec3::sAxisZ(), 400.0f);
        if (!down)
            return false;
        const double ground = down->first.GetZ();
        if (!forced && hasSlowFall() && -mSituationVelocity.GetZ() < 360.0f)
            return false;
        // Never arm a landing roll for a submerged seabed when plunging into water.
        if (const MWBase::World* world = MWBase::Environment::get().getWorld();
            world != nullptr && getPtr().isInCell() && !world->isWalkingOnWater(getPtr())
            && world->isUnderwater(getPtr().getCell(),
                osg::Vec3f(static_cast<float>(landing.GetX()), static_cast<float>(landing.GetY()),
                    static_cast<float>(ground) + 12.0f)))
            return false;
        const std::initializer_list<float> probes = forced
            ? std::initializer_list<float>{ 0.0f, 60.0f, 120.0f }
            : std::initializer_list<float>{ 0.0f, 60.0f, 120.0f, 180.0f };
        for (const float ahead : probes)
        {
            const JPH::RVec3 from(landing.GetX(), landing.GetY(), ground + 40.0);
            const auto hit = mSurfaceQuery(from + JPH::RVec3(travel * ahead), -JPH::Vec3::sAxisZ(), 90.0f);
            if (!hit || hit->second.GetZ() < 0.85f || std::abs(hit->first.GetZ() - ground) > 20.0)
                return false;
        }
        if (const auto wall = mSurfaceQuery(JPH::RVec3(landing.GetX(), landing.GetY(), ground + 30.0), travel,
                forced ? 130.0f : 200.0f);
            wall && std::abs(wall->second.GetZ()) < 0.5f)
            return false;
        mRollTravel = travel;
        mRollLand = JPH::RVec3(landing.GetX(), landing.GetY(), ground);
        mRollGround = ground;
        // Over the off-hand shoulder when the right hand is busy.
        mRollSide = (mWeapon && mWeapon->mAttached) || rollArmBusy(1) ? -1.0f : 1.0f;
        const float acrobatics = getPtr().getClass().isNpc()
            ? getPtr().getClass().getSkill(getPtr(), ESM::Skill::Acrobatics) : 0.0f;
        const auto& acro = acroRollSettings();
        const float rollMastery = parkourRollMastery();
        // Gate superhero parkour standing rolls behind Acrobatics skill
        // (review 12-01, bookmark 1:17.9), unless the player explicitly
        // holds Ctrl/Sneak to force a deliberate roll on touchdown:
        if (forced)
        {
            mRollToBack = touchdownSpeed >= 1300.0f;
        }
        else if (acrobatics < 35.0f && rollMastery <= 0.0f)
        {
            if (!vanillaLandingKnocksDown(touchdownSpeed))
                return false;
            mRollToBack = true;
        }
        else if (acrobatics < 70.0f && rollMastery <= 0.0f)
        {
            if (touchdownSpeed < 520.0f)
                return false;
            mRollToBack = vh < 110.0f || vanillaLandingKnocksDown(touchdownSpeed);
        }
        else
        {
            mRollToBack = acro.mOn && acro.mOutcome > 0.0f ? vanillaLandingKnocksDown(touchdownSpeed)
                                                           : touchdownSpeed >= s.mBackBase + s.mBackPerAcro * acrobatics;
            // Physics-driven master curl-roll (100+ Acrobatics or 75+ Khajiit/Argonian):
            // horizontal momentum converts downward drop cleanly into a full standing roll
            // instead of slamming onto the back on survivable drops.
            if (rollMastery > 0.0f && vh >= 75.0f && touchdownSpeed < 1450.0f)
                mRollToBack = false;
        }
        // Bias plan=back further across the shoulder-to-hip diagonal so high-speed
        // crash breakfalls roll over a shoulder instead of sticking a vertical
        // headstand / "lawn-dart" over the crown of the head (review 12-01, 4:13.4).
        const float shoulderBias = mRollToBack ? s.mShoulder * 1.45f : s.mShoulder;
        mRollStyle = RagdollCore::RollStyle::ForwardDrop;
        mRollUkemi = false;
        mRollAxis = (JPH::Vec3::sAxisZ().Cross(travel) + travel * (mRollSide * shoulderBias)).Normalized();
        const auto rollTuning = computeRollAgilityTuning(false);
        applyRollAgilityTuning(rollTuning);
        mRollSkill = acro.mOn
            ? std::max({ acroSkill(), rollTuning.mMastery,
                  (forced || rollMastery > 0.0f) ? std::max(0.65f, 0.85f + 0.15f * rollMastery) : 0.0f })
            : -1.0f;
        mRollEntrySpeed = forced ? std::max(vh, 140.0f) : vh;
        mRollFromGround = false;
        mRollPredicted = touchdownSpeed;
        mRollPhase = RollPhase::Armed;
        mRollPhaseTime = 0.0f;
        Log(Debug::Info) << "RAGDOLL_ROLL arm actor=" << getPtr().getCellRef().getRefId() << " v_td=" << touchdownSpeed
                         << " vh=" << vh << " ttd=" << timeToTouchdown << " acro=" << acrobatics
                         << " plan=" << (mRollToBack ? "back" : "stand") << " side=" << mRollSide
                         << " skill=" << mRollSkill;
        return true;
    }

        void PassiveRagdollEntry::beginDropRoll(float impact)
    {
        mRollPhase = RollPhase::Absorb;
        mRollPhaseTime = 0.0f;
        mRollTotal = 0.0f;
        mRollImpact = impact;
        // The roll owns the landing: no jump window, no PGC landing, no
        // smart-landing crouch, no hard-landing release.
        mRollOwnsLanding = true;
        mSoftRootJumpWindow = 0.0f;
        mJumpAirborne = false;
        mLedgeAirTime = 0.0f;
        mLandingTouchdown = false;
        mPgcLanding.reset();
        mLandingCrouchPeak = 0.0f;
        mRollTheta = 0.0f;
        mRollTarget = 0.0f;
        mRollRate = 0.0f;
        mRollStallTime = 0.0f;
        mRollTwistTime = 0.0f;
        mRollHandsReleased = false;
        const auto up = rollBodyUp(*mPelvisBodyIndex, mPelvisLocalUp);
        mRollThetaRawLast = up ? rollTheta(*up) : 0.0f;
        mRollBaseSet = false;
        mRollModelUp = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        mRollModelForward = mRagdoll->getModelVector(mRollTravel);
        // Lower torso/limb friction during the tucked roll so body parts
        // glide instead of snagging on the floor and bleeding 69% speed.
        setRollBodyFriction(true);
        // Drop stale standing world-space arm targets on roll entry so armed
        // arms immediately tuck across the chest instead of chasing pre-roll
        // standing world coordinates.
        if (mRightArmTarget && !mRightArmTarget->mBrace)
            mRightArmTarget.reset();
        if (mLeftArmTarget && !mLeftArmTarget->mBrace && !mLeftArmTarget->mWeaponSupport)
            mLeftArmTarget.reset();
        ++mRolls;
        if (mPowered && !mDying && mRollToBack && impact >= 680.0f)
        {
            mPendingFallImpact
                = PendingFallImpact{ impact, mAirborneHealthSnapshot, false, mFixedSteps };
            mAirborneHealthSnapshot = -1.0f;
        }
        Log(Debug::Info) << "RAGDOLL_ROLL begin actor=" << getPtr().getCellRef().getRefId() << " impact=" << impact
                         << " predicted=" << mRollPredicted << " plan=" << (mRollToBack ? "back" : "stand");
    }

        void PassiveRagdollEntry::endDropRoll(const char* result, bool fall)
    {
        const float vh = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
        Log(Debug::Info) << "RAGDOLL_ROLL end actor=" << getPtr().getCellRef().getRefId() << " result=" << result
                         << " theta=" << mRollTheta << " t=" << mRollTotal << " impact=" << mRollImpact << " vh=" << vh
                         << " skill=" << mRollSkill;
        const std::string_view r(result);
        if (r == "stand")
        {
            ++mRollStands;
            // K2_GETUP_REACT: a roll away after getting up gives no counter-attack
            // or riposte bonus (ordinary combat dodge rolls keep theirs).
            if (!mRollFromGetUp)
            {
                mRollCounterWindow = std::max(mRollCounterWindow, 0.90f);
                mH2hCounterWindow = std::max(mH2hCounterWindow, 0.90f);
                mRiposteGranted = std::max(mRiposteGranted, 0.90f);
                mAiSinceParryWon = 0.0f;
            }
        }
        else if (r == "back")
            ++mRollBacks;
        else
            ++mRollAborts;
        if (fall)
            decideFall("roll", RagdollCore::BalanceVec2{ mRollTravel.GetX(), mRollTravel.GetY() });
        resetDropRoll(result);
        // Up but carried past the feet: a step or two out of it - unless the actor asks to move
        // (rollRunOut): then the gait takes that speed on, as it does out of a run.
        const bool runsOut = r == "stand" && rollRunOut()[0] > 0.0f && mQueuedInputSpeed >= 15.0f;
        if (runsOut)
            Log(Debug::Info) << "RAGDOLL_ROLL run_out actor=" << getPtr().getCellRef().getRefId() << " vh=" << vh
                             << " asked=" << mQueuedInputSpeed
                             << " margin=" << (mSituationKnown ? mSituation.mCaptureMargin : 0.0f);
        if (r == "stand" && !runsOut && mSituationKnown
            && mSituation.mCaptureMargin < -25.0f - 25.0f * std::max(0.0f, mRollSkill))
            beginStaggerReaction(RagdollCore::ReactionTier::Flinch,
                JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f) - mRawTargetHorizontalVelocity,
                "roll");
        refreshBodyLifecycle(0.0f);
    }

    // One physics step of the drop roll (after the fall grab).
        void PassiveRagdollEntry::updateDropRoll(float dt, const RagdollCore::ActiveControllerProfile& profile)
    {
        const auto& s = dropRollSettings();
        const MWBase::World* rollWorld = MWBase::Environment::get().getWorld();
        const bool swimOrFlyRoll = isPhysicalSwimming() || mSwimBlend > 0.05f
            || (!getPtr().isEmpty() && rollWorld != nullptr
                && (rollWorld->isSwimming(getPtr()) || rollWorld->isFlying(getPtr())));
        if (!s.mOn || !mPowered || !mRagdoll || !mSituationKnown || !mPelvisBodyIndex || !mTorsoBodyIndex
            || swimOrFlyRoll
            || (s.mPlayerOnly && getPtr() != MWMechanics::getPlayer() && !npcCanCombatRoll() && !mRollFromGetUp)
            || !getPtr().getClass().isNpc())
        {
            if (mRollPhase != RollPhase::None)
                resetDropRoll("off");
            if (std::abs(mRollPovPitch) > 1e-3f || std::abs(mRollPovRoll) > 1e-3f)
            {
                mRollPovPitch = 0.0f;
                mRollPovRoll = 0.0f;
                publishRollCameraPov(false);
            }
            return;
        }
        mRollPhaseTime += dt;
        const auto ease = [dt](float& value, float wanted, float seconds) {
            value += std::clamp(wanted - value, -dt / seconds, dt / seconds);
        };
        switch (mRollPhase)
        {
            case RollPhase::None:
                // The travel while on the ground (how the body leaves it).
                if (!mSituation.mAirborne && mSituation.mSupported)
                    mRollGroundTravel = JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
                ease(mRollTuck, 0.0f, 0.2f);
                ease(mRollPosture, 0.0f, 0.3f);
                if (std::abs(mRollPovPitch) > 1e-4f || std::abs(mRollPovRoll) > 1e-4f)
                {
                    const float decay = std::exp(-dt * 12.0f);
                    mRollPovPitch *= decay;
                    mRollPovRoll *= decay;
                    if (std::abs(mRollPovPitch) < 1e-3f && std::abs(mRollPovRoll) < 1e-3f)
                    {
                        mRollPovPitch = 0.0f;
                        mRollPovRoll = 0.0f;
                        publishRollCameraPov(false);
                    }
                    else
                        publishRollCameraPov(true);
                }
                {
                    const bool allowDropArm = !s.mPlayerOnly || getPtr() == MWMechanics::getPlayer();
                    const bool forcedRoll = playerForcesRoll();
                    if (allowDropArm && mSituation.mAirborne && mSituation.mAirTime > (forcedRoll ? 0.12f : 0.1f)
                        && mSituation.mTimeToTouchdown > 0.0f
                        && mSituation.mTimeToTouchdown <= (forcedRoll ? 0.35f : 0.3f)
                        && mSituation.mTouchdownSpeed >= (forcedRoll ? 320.0f : dropRollFrom()))
                        dropRollArm(mSituation.mTouchdownSpeed, mSituation.mTimeToTouchdown, forcedRoll);
                }
                return;
            case RollPhase::Armed:
            {
                mRollPosture = std::min(0.4f, mRollPosture + dt / 0.1f);
                mRollPovPitch += (-0.12f * mRollPosture - mRollPovPitch) * std::clamp(dt * 14.0f, 0.0f, 1.0f);
                mRollPovRoll += (mRollSide * 0.08f * mRollPosture - mRollPovRoll) * std::clamp(dt * 14.0f, 0.0f, 1.0f);
                publishRollCameraPov(true);
                if (!dropRollCanRun() || mRollPhaseTime > 0.6f
                    || (mSituation.mAirborne && mSituation.mTimeToTouchdown > 0.5f))
                {
                    resetDropRoll("disarm");
                    return;
                }
                const bool touched = !mSituation.mAirborne
                    || (mSupportEstimate && (mSupportEstimate->mLeftFootSupported || mSupportEstimate->mRightFootSupported))
                    || MWBase::Environment::get().getWorld()->isOnGround(getPtr());
                if (!touched)
                    return;
                const float impact = std::max(0.0f, -mSituationVelocity.GetZ());
                const float minImpact = playerForcesRoll() ? 260.0f : 0.85f * dropRollFrom();
                if (impact < minImpact)
                    resetDropRoll("light");
                else
                    beginDropRoll(impact);
                return;
            }
            default:
                break;
        }
        mRollTotal += dt;
        if (!mRagdoll->isRootKinematic())
        {
            resetDropRoll("lost");
            return;
        }
        if (mHitStun.active())
        {
            endDropRoll("hit", true);
            return;
        }
        const auto pelvisUp = rollBodyUp(*mPelvisBodyIndex, mPelvisLocalUp);
        const auto torsoUp = rollBodyUp(*mTorsoBodyIndex, mTorsoLocalUp);
        if (!pelvisUp || !torsoUp)
        {
            resetDropRoll("pose");
            return;
        }
        // The roll's step through ragdollcore droproll.
        RagdollCore::DropRollState k2Roll = dropRollState();
        RagdollCore::DropRollInput in;
        in.mDt = dt;
        in.mAxis = mRollAxis;
        in.mPelvisUp = *pelvisUp;
        in.mTorsoUp = *torsoUp;
        in.mAlong = std::max(
            0.0f, JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Dot(mRollTravel));
        in.mImpact = mRollImpact;
        in.mToBack = mRollToBack;
        const auto& acro = acroRollSettings();
        const float acroCap = mRollSkill >= 0.0f ? acro.mRateLow + (acro.mRateHigh - acro.mRateLow) * mRollSkill : 8.0f;
        in.mRateCap = std::max(acroCap, mRollRateCap);
        in.mFootSupported = mSupportEstimate
            && (mSupportEstimate->mLeftFootSupported || mSupportEstimate->mRightFootSupported);
        const float riseTime = std::max(0.14f, mRollRiseTime);
        RagdollCore::DropRollSettings rollCfg{ s.mRadius, s.mLeadDeg, s.mTimeout, s.mTwist };
        rollCfg.mUseKimodoProfile = true;
        rollCfg.mStyle = mRollStyle;
        rollCfg.mMinRiseAlong = RagdollCore::rollStyleProfile(mRollStyle).mMinRiseAlong;
        rollCfg.mRiseTime = riseTime;
        rollCfg.mAbsorbTime = mRollAbsorbTime;
        rollCfg.mMinRateScale = mRollRateScale;
        {
            // The curl has a quarter of a second to take the chest over; back to 1 by the time the body stands.
            const float rise = mRollPhase == RollPhase::Rise ? std::clamp(mRollPhaseTime / riseTime, 0.0f, 1.0f) : 0.0f;
            setRollTrunkStrength(sRollTrunkStrength + (1.0f - sRollTrunkStrength) * rise);
        }
        const RagdollCore::DropRollStep k2RollStep
            = RagdollCore::stepDropRoll(k2Roll, in, rollCfg);
        storeDropRollState(k2Roll);
        if (k2RollStep.mReleaseHands)
            releaseRollHands();
        else if (k2RollStep.mPlantHands)
            plantRollHands(profile);
        if (dropRollTrace())
            Log(Debug::Info) << "RAGDOLL_ROLL_STEP phase=" << static_cast<int>(mRollPhase)
                             << " t=" << mRollPhaseTime << " theta=" << mRollTheta
                             << " target=" << mRollTarget << " rate=" << mRollRate
                             << " twist=" << torsoUp->Dot(mRollAxis) << " strength=" << mRollLastStrength;
        if (k2RollStep.mToRise)
        {
            const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
            mRollRiseZ = pelvis ? static_cast<float>(pelvis->GetZ()) : 0.0f;
            // Open the rolling counter-attack window as the fighter rises back to guard
            // (not for a K2_GETUP_REACT escape roll: roll away OR strike back, one per fall).
            if (!mRollFromGetUp)
            {
                mRollCounterWindow = std::max(mRollCounterWindow, 0.90f);
                mH2hCounterWindow = std::max(mH2hCounterWindow, 0.90f);
            }
        }
        // Drive player roll POV rotation smoothly through the somersault:
        // full forward pitch (-theta) + diagonal shoulder-wheel bank roll.
        {
            constexpr float twoPi = 6.283185307f;
            const float desiredPitch = (mRollPhase == RollPhase::Rise)
                ? std::remainder(-mRollTheta, twoPi)
                : -mRollTheta;
            const float desiredRoll = mRollSide * 0.35f * std::sin(mRollTheta);
            const float blend = std::clamp(dt * 24.0f, 0.0f, 1.0f);
            if (mRollPhase == RollPhase::Rise && std::abs(desiredPitch - mRollPovPitch) > 3.14159f)
                mRollPovPitch = std::remainder(mRollPovPitch, twoPi);
            mRollPovPitch += (desiredPitch - mRollPovPitch) * blend;
            mRollPovRoll += (desiredRoll - mRollPovRoll) * blend;
            publishRollCameraPov(true);
        }
        if (k2RollStep.mEnd)
            endDropRoll(k2RollStep.mEnd, k2RollStep.mFall);
    }

        void PassiveRagdollEntry::releaseRollHands()
    {
        const std::array<std::optional<RagdollArmRequest>*, 2> requests{ &mLeftArmTarget, &mRightArmTarget };
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (mRollHands[side] && *requests[side] && (*requests[side])->mBrace)
                (*requests[side])->mReleasing = true;
            mRollHands[side] = false;
        }
    }

        void PassiveRagdollEntry::plantRollHands(const RagdollCore::ActiveControllerProfile& profile)
    {
        {
            const auto pelvisWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
            const JPH::Vec3 right = mRollTravel.Cross(JPH::Vec3::sAxisZ());
            const auto plant = [&](std::size_t side, std::optional<RagdollArmRequest>& request,
                                   const std::optional<RagdollArmChain>& arm) {
                if (!arm || !pelvisWorld || rollArmBusy(side) || armHoldsRollProtectedItem(side))
                    return;
                const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
                const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
                const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
                if (!shoulder || !elbow || !hand)
                    return;
                // The rolling side's hand leads.
                const bool leading = (side == 1) == (mRollSide > 0.0f);
                const float sideSign = mRollSide;
                JPH::RVec3 point = leading ? mRollLand + JPH::RVec3(mRollTravel * 42.0f + right * (sideSign * 6.0f))
                                           : mRollLand + JPH::RVec3(mRollTravel * 32.0f - right * (sideSign * 14.0f));
                point.SetZ(mRollGround);
                const auto target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow,
                    *hand, point, JPH::Vec3::sAxisZ(),
                    mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand), profile);
                if (!target)
                    return;
                if (!request)
                    request.emplace();
                request->mBrace = true;
                request->mWeaponSupport = false;
                request->mHandRotation.reset();
                request->mReleasing = false;
                claimArm(*request, ArmOwner::Brace);
                request->mWorldTarget = target->mWorldTarget;
                request->mWorldBend = target->mWorldBend;
                request->mRequestedWeight = profile.mBraceWeight;
                request->mBlendRate = profile.mBraceBlendRate * 3.0f;
                mRollHands[side] = true;
            };
            plant(0, mLeftArmTarget, mLeftArm);
            plant(1, mRightArmTarget, mRightArm);
        }
    }

    // The root during the roll: pitched about the roll axis to the
    // target from the yaw at the touchdown, lowered on the absorb, at the
    // pelvis's own height rolling (the ground carries the body), eased
    // back up to the standing height on the rise.
        void PassiveRagdollEntry::dropRollRootTarget(JPH::RVec3& position, JPH::Quat& rotation)
    {
        if (!mRollBaseSet)
        {
            mRollBase = rotation;
            mRollBaseSet = true;
        }
        const JPH::Quat base = mRollBase;
        RagdollCore::DropRollRootInput in;
        in.mPhase = rootRollPhase();
        in.mPhaseTime = mRollPhaseTime;
        in.mTarget = mRollTarget;
        in.mAxis = mRollAxis;
        in.mBase = base;
        in.mImpact = mRollImpact;
        if (const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex))
            in.mPelvisZ = pelvis->GetZ();
        in.mRiseZ = mRollRiseZ;
        in.mRiseTime = std::max(0.14f, mRollRiseTime);
        in.mAbsorbTime = mRollAbsorbTime;
        const auto& acro = acroRollSettings();
        if (mRollSkill >= 0.0f && acro.mKeepHigh > 0.0f)
            in.mKeep = acro.mKeepLow + (acro.mKeepHigh - acro.mKeepLow) * mRollSkill;
        if (const auto& runOut = rollRunOut();
            runOut[0] > 0.0f && mRollFromGround && !mRollToBack && mQueuedInputSpeed >= 15.0f)
            in.mKeep = std::max({ in.mKeep, std::clamp(runOut[2], 0.0f, 1.0f), mRollSpeedKeep });
        in.mEntrySpeed = mRollEntrySpeed;
        in.mAlong = JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Dot(mRollTravel);
        in.mTravel = mRollTravel;
        if (mRollLowSide && mRollPhase == RollPhase::Absorb)
            in.mTarget = std::min(in.mTarget, 0.2f); // down first, over second
        RagdollCore::dropRollRootPose(in, position, rotation);
        if (mRollLowSide && (mRollPhase == RollPhase::Absorb || mRollPhase == RollPhase::Roll))
        {
            float legs = 60.0f;
            if (mLeftLeg)
                if (const auto lg = mRagdoll->getHingeLegGeometry(mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot))
                {
                    const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                    const float scale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
                    legs = (lg->mUpperOffset.Length() + lg->mLowerOffset.Length()) * scale;
                }
            const double low = mRollGround
                + legs * RagdollCore::lowSideRollPelvisHeight(mRollPhase == RollPhase::Roll ? mRollTheta : 0.0f);
            if (mRollPhase == RollPhase::Roll)
                position.SetZ(low);
            else
            {
                const float k = std::clamp(mRollPhaseTime / std::max(0.03f, mRollAbsorbTime), 0.0f, 1.0f);
                const double from = mRollEntryZSet ? mRollEntryZ : position.GetZ();
                position.SetZ(from + (low - from) * static_cast<double>(k * k * (3.0f - 2.0f * k)));
            }
            return;
        }
        // Smooth entry height from late get-up into Absorb and keep the roll low
        // instead of popping upward into an airborne somersault.
        if (mRollFromGetUp && mRollEntryZSet && mRollPhase == RollPhase::Absorb)
        {
            const float k = std::clamp(mRollPhaseTime / std::max(0.03f, mRollAbsorbTime), 0.0f, 1.0f);
            const float s = k * k * (3.0f - 2.0f * k);
            const double absorbTargetZ = position.GetZ();
            position.SetZ(mRollEntryZ + (absorbTargetZ - mRollEntryZ) * static_cast<double>(s));
        }
        else if (mRollFromGetUp && mRollPhase == RollPhase::Roll)
        {
            position.SetZ(std::min(position.GetZ(), mRollGround + 52.0));
        }
    }

        void PassiveRagdollEntry::onSmartTouchdown(float impact)
    {
        // The drop roll owns the landing; a hard touchdown its prediction
        // missed (or armed for) starts it here.
        if (rollOwnsBody())
            return;
        if (dropRollSettings().mOn)
        {
            const bool forcedRoll = playerForcesRoll();
            if (mRollPhase == RollPhase::Armed)
            {
                if (impact >= (forcedRoll ? 260.0f : 0.85f * dropRollFrom()) && dropRollCanRun())
                {
                    beginDropRoll(impact);
                    return;
                }
                resetDropRoll("light");
            }
            else if (impact >= (forcedRoll ? 320.0f : dropRollFrom()) && dropRollArm(impact, 0.0f, forcedRoll))
            {
                beginDropRoll(impact);
                return;
            }
        }
        const auto& l = smartLanding();
        if (!l.mOn)
            return;
        mLandingCrouchPeak = std::min(l.mMaximum, std::max(0.0f, impact) * l.mPerSpeed);
        mLandingCrouchAge = 0.0f;
        // A bad landing: the momentum carries the body past its feet.
        if (mSituationKnown && mSituation.mSupported && mSituation.mCaptureMargin < -l.mStumbleMargin)
        {
            const JPH::Vec3 command(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            JPH::Vec3 carried(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
            carried -= command;
            beginStaggerReaction(RagdollCore::ReactionTier::Stagger, carried, "landing");
        }
    }

        auto PassiveRagdollEntry::footfallRootDrop() const -> float
    {
        return footfallLibraryDrives() ? mFootfallLibrary->pelvisDrop() + mFootfallLibrary->cushionDrop() : 0.0f;
    }

        auto PassiveRagdollEntry::footfallAngularVelocity() const -> const std::unordered_map<std::size_t, JPH::Vec3>&
    {
        static const std::unordered_map<std::size_t, JPH::Vec3> none;
        return footfallLibraryDrives() ? mFootfallLibraryOutput.mAngularVelocity : none;
    }

        auto PassiveRagdollEntry::footfallDrivesLeg(std::size_t side) const -> bool
    { return footfallPinnedAt(side) || footfallSwingingAt(side); }


    // Scoped recovery (PGC zero-falls research, PORT-SCOPED-RECOVERY-2026-10-03.md):
    // after a hit of at least 25 u/s (impulse / mass), a recovery episode
    // runs until the body is balanced for 0.3 s, the catch reports
    // recovered, it falls, or 3 s pass. While it runs: shorter quicker
    // steps without the reference gait (procedural stride 0.5), the swing
    // finishes its travel by half the swing (planar finish 0.5), PGC's
    // swing spring follows the leg motors' foot goal as an implicit
    // (stable) spring, and planted supported ankles are twice as stiff.
    // Offline: fresh pushes 18 -> 3 falls of 64, plain gait unchanged.
    // OPENMW_RAGDOLL_SCOPED_RECOVERY=1 (default 0).
        auto PassiveRagdollEntry::scopedRecovery() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SCOPED_RECOVERY");
            return text && std::atoi(text) > 0;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // The pieces, for ablation: s procedural stride, p planar finish,
    // g the swing spring on the motors' foot goal (implicit), a stiff
    // ankles. OPENMW_RAGDOLL_SCOPED_PIECES (default "spga").
        auto PassiveRagdollEntry::scopedPiece(char piece) -> bool
    {
        static const auto pieces_tuned = RagdollCore::tuned<std::string>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SCOPED_PIECES");
            return std::string(text ? text : "spga");
        });
        static const auto& pieces = pieces_tuned.get();
        return scopedRecovery() && pieces.find(piece) != std::string::npos;
    }

        auto PassiveRagdollEntry::footfallLibrarySettings() -> RagdollCore::FootfallSettings
    {
        auto settings = RagdollCore::footfallTuningConfig();
        if (scopedPiece('s'))
            settings.mLoadProceduralStride = 0.5f;
        if (scopedPiece('p'))
            settings.mLoadPlanarFinish = 0.5f;
        if (scopedPiece('g'))
            settings.mObserveMotorFootGoal = true;
        return settings;
    }

        void PassiveRagdollEntry::beginScopedRecoveryDv(float deltaV)
    {
        if (!scopedRecovery() || !mRagdoll || !std::isfinite(deltaV)
            || (mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen)
            || getPtr().getClass().getCreatureStats(getPtr()).isDead())
            return;
        if (deltaV < 25.0f)
            return;
        if (!mScopedEpisode)
            Log(Debug::Info) << "RAGDOLL_SCOPED_RECOVERY begin actor=" << getPtr().getCellRef().getRefId()
                             << " dv=" << deltaV;
        mScopedEpisode = true;
        mScopedTime = mScopedBalanced = 0.0f;
        mScopedCatchSeen = false;
        mScopedStep.reset();
    }

        void PassiveRagdollEntry::beginScopedRecovery(float impulse)
    {
        if (!mRagdoll || !std::isfinite(impulse))
            return;
        float mass = 0.0f;
        for (const float m : mRagdoll->getBodyMasses())
            mass += m;
        beginScopedRecoveryDv(mass > 0.0f ? impulse / mass : 0.0f);
    }

    // Once per physics step, from the Footfall input: whether the episode
    // still runs.
        auto PassiveRagdollEntry::updateScopedRecovery(float dt) -> bool
    {
        if (!mScopedEpisode)
            return false;
        if (mScopedStep && *mScopedStep == mFixedSteps)
            return true;
        // Footfall did not run last step (a fall, a get-up): the episode
        // is over, not paused.
        const bool interrupted = mScopedStep && mFixedSteps > *mScopedStep + 1;
        mScopedStep = mFixedSteps;
        mScopedDt = dt;
        mScopedTime += dt;
        mScopedCatchSeen = mScopedCatchSeen || mCatchRecovering;
        using Mode = RagdollCore::ActiveControllerMode;
        const char* end = nullptr;
        if (!mControllerOutput
            || !(mControllerOutput->mMode == Mode::Standing || mControllerOutput->mMode == Mode::Bracing
                || mControllerOutput->mMode == Mode::Stumbling))
            end = "fallen";
        else if (interrupted)
            end = "interrupted";
        else if (mScopedCatchSeen && !mCatchRecovering)
            end = "caught";
        else if (mScopedTime > 1.5f)
            end = "timeout";
        else if (mControllerInput)
        {
            const JPH::Vec3 wanted = gaitCommandVelocity();
            JPH::Vec3 error = mControllerInput->mCenterOfMassVelocity - wanted;
            error.SetZ(0.0f);
            const JPH::Vec3 flat(wanted.GetX(), wanted.GetY(), 0.0f);
            const bool anyFootSupported = mSupportEstimate
                && (mSupportEstimate->mLeftFootSupported || mSupportEstimate->mRightFootSupported);
            const bool uprightMoving = flat.Length() >= 40.0f && mScopedTime >= 0.20f
                && mControllerInput->mTorsoUpDot > 0.90f && anyFootSupported
                && !mHitStun.active() && !mStaggerPosture.active() && !mBal3Reaction.running();
            bool balanced = footfallPinnedAt(0) && footfallPinnedAt(1) && mSupportEstimate
                && mSupportEstimate->mLeftFootSupported && mSupportEstimate->mRightFootSupported
                && mControllerInput->mTorsoUpDot > 0.9f && error.Length() < std::max(20.0f, 0.2f * flat.Length());
            RagdollCore::RagdollTelemetry telemetry;
            if (balanced && mPelvisBodyIndex && mRagdoll->captureTelemetry(telemetry)
                && *mPelvisBodyIndex < telemetry.mBodies.size())
                balanced = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mAngularVelocity.Length() < 1.5f;
            if (balanced || uprightMoving)
            {
                mScopedBalanced += dt;
                if (balanced && mScopedBalanced >= 0.3f)
                    end = "balanced";
                else if (uprightMoving && mScopedBalanced >= 0.15f)
                    end = "moving";
            }
            else
                mScopedBalanced = 0.0f;
        }
        if (!end)
            return true;
        Log(Debug::Info) << "RAGDOLL_SCOPED_RECOVERY end actor=" << getPtr().getCellRef().getRefId()
                         << " reason=" << end << " t=" << mScopedTime;
        mScopedEpisode = false;
        return false;
    }

    // Planted, supported ankles twice as stiff during the episode.
        void PassiveRagdollEntry::applyScopedAnkles()
    {
        if (!scopedRecovery() || !mRagdoll || !mRuntimeProfile)
            return;
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& leg = side == 0 ? mLeftLeg : mRightLeg;
            if (!leg || leg->mFoot >= mRuntimeProfile->mBodies.size()
                || !mRuntimeProfile->mBodies[leg->mFoot].mConstraint)
                continue;
            const bool supported = mSupportEstimate
                && (side == 0 ? mSupportEstimate->mLeftFootSupported : mSupportEstimate->mRightFootSupported);
            const bool stiff = mScopedEpisode && scopedPiece('a') && footfallPinnedAt(side) && supported;
            if (stiff == mScopedAnkle[side])
                continue;
            mScopedAnkle[side] = stiff;
            const auto& motor = mRuntimeProfile->mBodies[leg->mFoot].mConstraint->mMotor;
            mRagdoll->setMotorSpring(leg->mFoot, motor.mFrequency * (stiff ? 2.0f : 1.0f), motor.mDamping);
        }
    }


    // PGC package (alpha 0.5; ragdollcore/recoverycontrol from the offline
    // hybrid/pgc-footfall line, design-pgc-balance-helper-2026-09-28.md):
    // OPENMW_RAGDOLL_PGC="A,B,D,H" - A root budget (the soft root's strength
    // capped at 0.15 standing, 0.3 moving, weight support and vertical
    // spring included), B catch steps standing (CatchStepController, stat
    // scaled), D swing-foot spring (foot force + opposite on the pelvis).
    // C is OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_UNROUTE. H (with B) is the
    // hover decision (user bookmark 5: "this falling floating state ...
    // if not found, it should fall immediately"): a foot left hanging is
    // swung to a catch at once, a push no step can catch releases the
    // body to a fall, no hover lasts over 0.5 s, and the movement keys
    // steer the step. All off by default.
        auto PassiveRagdollEntry::pgcKnobs() -> const std::array<bool, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<bool, 4>>([] {
            std::array<float, 4> v{ 0.0f, 0.0f, 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC"))
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            return std::array<bool, 4>{ v[0] > 0.0f, v[1] > 0.0f, v[2] > 0.0f, v[3] > 0.0f };
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // An "uncatchable" verdict releases the body only after this many
    // steps of the catch were tried (PGC 3bd04bdd0d: every fall from a
    // push 0.3-0.8 s after stopping a walk was the planner's pessimistic
    // release, offline 35/120 falls at once, 2/120 after 2 steps; the
    // user, bookmark 1: it "will only fall if it fails the backstep").
    // OPENMW_RAGDOLL_PGC_RELEASE_AFTER = steps (0 = at once, the old rule).
    // Default 2: STOPPUSH-01 x2 (12 pushes each) falls 12/24 -> 3/24.
        auto PassiveRagdollEntry::pgcReleaseAfterSteps() -> int
    {
        static const auto value_tuned = RagdollCore::tuned<int>([] { return static_cast<int>(weaponDriveSetting("OPENMW_RAGDOLL_PGC_RELEASE_AFTER", 2.0f)); });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::pgcCapability() const -> RagdollCore::CatchCapability
    {
        RagdollCore::RecoveryStats stats;
        if (!getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& creature = getPtr().getClass().getCreatureStats(getPtr());
            stats.mAgility = creature.getAttribute(ESM::Attribute::Agility).getModified();
            stats.mAcrobatics = getPtr().getClass().isNpc()
                ? getPtr().getClass().getSkill(getPtr(), ESM::Skill::Acrobatics)
                : stats.mAgility;
        }
        RagdollCore::CatchCapability capability = RagdollCore::catchCapability(stats);
        // State on top of skill (10-09, PGC robustness step 6): a tired
        // body steps shorter, slower and later; a loaded one (encumbrance
        // against capacity: armour, a heavy pack) swings its feet slower.
        // Fresh and unloaded changes nothing.
        // OPENMW_RAGDOLL_PGC_STATS=1 (0 = skill only, the old).
        static const auto stateScaled_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_PGC_STATS", 0.0f) > 0.0f; });
        static const auto& stateScaled = stateScaled_tuned.get();
        if (stateScaled && !getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& creature = getPtr().getClass().getCreatureStats(getPtr());
            const auto& fatigue = creature.getFatigue();
            const float tired = fatigue.getModified() > 0.0f
                ? 1.0f - std::clamp(fatigue.getCurrent() / fatigue.getModified(), 0.0f, 1.0f)
                : 0.0f;
            const float capacity = getPtr().getClass().getCapacity(getPtr());
            const float load = capacity > 0.0f
                ? std::clamp(getPtr().getClass().getEncumbrance(getPtr()) / capacity, 0.0f, 1.0f)
                : 0.0f;
            capability.mReachFraction *= 1.0f - 0.2f * tired;
            const float slower = (1.0f + 0.35f * tired) * (1.0f + 0.25f * load);
            capability.mMinimumSwingTime *= slower;
            capability.mMaximumSwingTime *= slower;
            capability.mSwingFootSpeed /= slower;
            capability.mReactionDelay += 0.06f * tired;
        }
        return capability;
    }

    // OPENMW_RAGDOLL_PGC_TRACE=1 (10-09, PGC robustness): which PGC branch
    // ran (landing, moving, catch, hitcatch, brace) with the capture point
    // against the feet - at most every 0.1 s, and on every swing it
    // commands or release it decides.
        auto PassiveRagdollEntry::pgcTraceEnabled() -> bool
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_TRACE") != nullptr; });
        static const auto& on = on_tuned.get();
        return on;
    }

        void PassiveRagdollEntry::pgcTrace(const char* branch, float dt, const RagdollCore::BalanceState& state,
        const std::array<RagdollCore::BalanceVec2, 2>& feet, const std::array<bool, 2>& supported, int stage,
        int steps, bool swingNow, bool release)
    {
        if (!pgcTraceEnabled())
            return;
        mPgcTraceTime += dt;
        if (!swingNow && !release && mPgcTraceTime < 0.1f)
            return;
        mPgcTraceTime = 0.0f;
        const auto capture = RagdollCore::capturePoint(state);
        std::array<bool, 2> swinging{ false, false };
        if (mFootfallLibrary)
            for (std::size_t side = 0; side < 2; ++side)
                swinging[side] = mFootfallLibrary->feet()[side].mSwinging;
        Log(Debug::Info) << "RAGDOLL_PGC actor=" << getPtr().getCellRef().getRefId() << " step=" << mFixedSteps
                         << " branch=" << branch << " com=" << state.mCenterOfMass.mX << "," << state.mCenterOfMass.mY
                         << " v=" << state.mVelocity.mX << "," << state.mVelocity.mY << " h=" << state.mHeight
                         << " cap=" << (capture ? capture->mX : 0.0f) << "," << (capture ? capture->mY : 0.0f)
                         << " L=" << feet[0].mX << "," << feet[0].mY << "," << supported[0] << swinging[0]
                         << " R=" << feet[1].mX << "," << feet[1].mY << "," << supported[1] << swinging[1]
                         << " stage=" << stage << " steps=" << steps << " swing=" << swingNow << " release=" << release
                         << " req=" << pgcRequestSpeed() << " root=" << mSoftRootStrength
                         << " mode=" << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1);
    }

        auto PassiveRagdollEntry::pgcRequestSpeed() const -> float
    {
        return std::hypot(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY());
    }

        auto PassiveRagdollEntry::catchStepsEnabled() -> bool
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CATCH_STEPS");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }


    // Who takes each step (STEPPING audit 11-01, item 13): the balance
    // catches run in a declared order and the first that takes the step
    // owns it; each change of owner is logged with
    // OPENMW_RAGDOLL_STEP_TRACE (1 = the player, npc = NPCs).
    // OPENMW_RAGDOLL_STEP_ORDER = the five catches, highest first
    // (default "stuck,landing,moving,standing,stage", the old code order;
    // a stagger's give-up and plan always come first). A malformed order
    // keeps the default and logs once.
    // The dodge (STEPPING audit 11-01, item 17; the movement audit's item
    // 5, "missing entirely: a player dodge"): the dodge key (Left Alt) or
    // the AI asks for one; with the movement keys held it goes their way,
    // without them a step back. Standing or walking it is a committed step
    // - the leading foot steps `base + per Agility x Agility/100` units
    // (x the fatigue term) along it in a rushed swing, the other follows,
    // and for `burst` s the legs carry the body that way (the stance force
    // through the planted feet; the capsule follows). Running faster than
    // `roll speed` along the facing it is a dodge roll on the drop roll
    // (no drop needed). Each costs Morrowind's jump fatigue
    // (fFatigueJumpBase + encumbrance x fFatigueJumpMult); a body too tired
    // for it does not dodge. No invulnerability: a blade that meets the
    // body still hits.
    // OPENMW_RAGDOLL_DODGE = "on, base u, per Agility u, swing s, burst s,
    // roll speed u/s" (on 0 = off).
        auto PassiveRagdollEntry::dodgeSettings() -> const std::array<float, 6>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 6>>([] {
            std::array<float, 6> v{ 0.0f, 40.0f, 20.0f, 0.22f, 0.3f, 200.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_DODGE", v);
            return v;
        });
        return value_tuned.get();
    }

    // A dodge is asked for (the player's key, or the AI): `direction`
    // horizontal (world), or none = the movement keys (else back).
    // When `forceRoll` is true (Crouch held + E/Jump pressed), immediately
    // starts a controlled ground shoulder roll along the move/facing direction!
        void PassiveRagdollEntry::requestDodge(std::optional<JPH::Vec3> direction, bool forceRoll)
    {
        if (!(dodgeSettings()[0] > 0.0f) && !forceRoll)
            return;
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        // Pressed while getting up: an acrobat rolls out of it once the feet are down
        // (updatePoweredPose), so the press waits a moment.
        if (isPlayer && mControllerOutput && RagdollCore::getUpReactEnabled()
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
            && fullGetUpRoll())
        {
            mPlayerGetUpRollWait = 0.8f;
            return;
        }
        const bool doubleTap = isPlayer && !forceRoll && mSinceLastDodgeTap <= 0.38f;
        const bool crouchRoll = isPlayer && playerForcesRoll();
        mSinceLastDodgeTap = 0.0f;
        mDodgeWanted = true;
        mDodgeDoubleTap = doubleTap;
        mDodgeForceRoll = forceRoll || doubleTap || crouchRoll;
        mDodgeBuffer = 0.15f;
        mDodgeWantedDirection = direction;
    }

        auto PassiveRagdollEntry::dodgeFatigueCost() const -> float
    {
        const MWWorld::Ptr ptr = getPtr();
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        const float capacity = ptr.getClass().getCapacity(ptr);
        const float encumbrance = capacity > 0.0f ? std::clamp(ptr.getClass().getEncumbrance(ptr) / capacity, 0.0f, 1.0f) : 0.0f;
        return gmst.find("fFatigueJumpBase")->mValue.getFloat()
            + encumbrance * gmst.find("fFatigueJumpMult")->mValue.getFloat();
    }

    // A flat-ground dodge / crouch roll along `travel` (entered at its
    // absorb phase, no jump/fall needed): false when the roll may not run
    // or the lane ahead is not clear and level.
        auto PassiveRagdollEntry::beginDodgeRoll(JPH::Vec3Arg travel, float speed, bool fromCrouch) -> bool
    {
        if (!dropRollCanRun() || !mSurfaceQuery || !mSituationKnown)
            return false;
        const auto down = mSurfaceQuery(mSituationCom, -JPH::Vec3::sAxisZ(), 200.0f);
        if (!down)
            return false;
        const double ground = down->first.GetZ();
        const auto rollTuning = computeRollAgilityTuning(fromCrouch);
        const float controlledSpeed = mRollLowSide ? sLowSideRollSpeed : std::clamp(
            std::max(speed, rollTuning.mMinGroundSpeed), rollTuning.mMinGroundSpeed, rollTuning.mMaxGroundSpeed);
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        if (!isPlayer)
        {
            // Cover the full roll + run-out lane with shoulder-width margin, wall and water checks.
            const float rollDist = npcRollLane(controlledSpeed, mRollLowSide);
            if (!isNpcLaneSafe(travel, rollDist, /*halfWidth=*/28.0f, /*checkWall=*/true, "combat_roll"))
                return false;
        }
        else
        {
            const std::initializer_list<float> probes
                = fromCrouch ? std::initializer_list<float>{ 40.0f, 80.0f }
                             : std::initializer_list<float>{ 40.0f, 80.0f, 120.0f };
            for (const float ahead : probes)
            {
                const JPH::RVec3 from(mSituationCom.GetX(), mSituationCom.GetY(), ground + 40.0);
                const auto hit = mSurfaceQuery(from + JPH::RVec3(travel * ahead), -JPH::Vec3::sAxisZ(), 90.0f);
                if (!hit || hit->second.GetZ() < 0.85f || std::abs(hit->first.GetZ() - ground) > 20.0)
                    return false;
            }
            if (const auto wall = mSurfaceQuery(JPH::RVec3(mSituationCom.GetX(), mSituationCom.GetY(), ground + 30.0),
                    travel, fromCrouch ? 90.0f : 105.0f);
                wall && std::abs(wall->second.GetZ()) < 0.5f)
                return false;
        }
        // Agility + Acrobatics scaled ground-roll speed: low-skill heavy fighters
        // stay weighty (~175-235 u/s), while 80+ Agility/Acrobatics assassins and
        // Khajiit/Argonian speed demons whip through at 260-450+ u/s without
        // slamming into an artificial speed brake.
        applyRollAgilityTuning(rollTuning);
        if (mRollLowSide)
            mRollAbsorbTime = sLowSideRollSquat;
        if (mRagdoll)
        {
            const float alongNow = std::max(
                0.0f, JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Dot(travel));
            if (alongNow < controlledSpeed)
                mRagdoll->addLinearVelocity(travel * (controlledSpeed - alongNow));
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        mRollStyle = RagdollCore::classifyRollStyle(travel, facing, controlledSpeed, false);
        if (mRollLowSide) // never a somersault, whichever way the body came up facing
            mRollStyle = travel.Dot(JPH::Vec3(facing.GetY(), -facing.GetX(), 0.0f)) >= 0.0f
                ? RagdollCore::RollStyle::Right
                : RagdollCore::RollStyle::Left;
        mRollUkemi = false;
        const auto rollProf = RagdollCore::rollStyleProfile(mRollStyle);
        mRollTravel = travel;
        mRollLand = JPH::RVec3(mSituationCom.GetX(), mSituationCom.GetY(), ground);
        mRollGround = ground;
        mRollSide = (mWeapon && mWeapon->mAttached) || rollArmBusy(1) ? -1.0f : 1.0f;
        mRollAxis = (JPH::Vec3::sAxisZ().Cross(travel) + travel * (mRollSide * rollProf.mShoulderBias)).Normalized();
        mRollToBack = false;
        mRollSkill = acroRollSettings().mOn ? std::max(acroSkill(), rollTuning.mMastery) : -1.0f;
        mRollEntrySpeed = controlledSpeed;
        mRollFromGround = true;
        mRollPredicted = controlledSpeed;
        // Cancel any uncommitted swing or guard cleanly so combat rolls feel snappy
        // and WheelPlanner never pins a blade into the floor mid-somersault.
        mWheel = RagdollCore::WheelPlanner{};
        mGuardActive = false;
        mAttackStage = AttackStage::Guard;
        mHscActiveLineName.clear();
        mHscRecoverElapsed = 0.0f;
        beginDropRoll(controlledSpeed);
        Log(Debug::Info) << "RAGDOLL_DODGE roll actor=" << getPtr().getCellRef().getRefId()
                         << " style=" << RagdollCore::rollStyleName(mRollStyle)
                         << " speed=" << controlledSpeed << " rate_cap=" << mRollRateCap
                         << " rise=" << mRollRiseTime << " demon=" << rollTuning.mSpeedDemon
                         << " crouch=" << (fromCrouch ? 1 : 0) << " side=" << mRollSide
                         << " low_side=" << (mRollLowSide ? 1 : 0);
        return true;
    }

        auto PassiveRagdollEntry::tryUkemiBreakfall(const char* cause, const RagdollCore::BalanceVec2& direction) -> bool
    {
        if (!dropRollSettings().mOn || mDying || mRollPhase != RollPhase::None || !dropRollCanRun()
            || !mSurfaceQuery || !mSituationKnown || getPtr().isEmpty() || !getPtr().getClass().isNpc())
            return false;
        const std::string_view why(cause ? cause : "");
        if (why == "death" || why == "paralyze" || why == "roll" || why == "fatigue")
            return false;
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        if (stats.isDead() || stats.getKnockedDown())
            return false;
        const auto fatigue = stats.getFatigue();
        const float cost = dodgeFatigueCost();
        if (fatigue.getCurrent() < cost)
            return false;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        JPH::Vec3 fallDir(direction.mX, direction.mY, 0.0f);
        const JPH::Vec3 sitFlat(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
        if (fallDir.IsNearZero())
            fallDir = sitFlat;
        RagdollCore::UkemiInput uIn;
        uIn.mAcrobatics = getPtr().getClass().getSkill(getPtr(), ESM::Skill::Acrobatics);
        uIn.mFatigueRatio = RagdollCore::fatigueRatio(fatigue.getCurrent(), fatigue.getModified());
        uIn.mHorizontalSpeed = std::max(sitFlat.Length(), JPH::Vec3(direction.mX, direction.mY, 0.0f).Length());
        uIn.mPlayerCrouching = playerForcesRoll();
        uIn.mNimblePlayer = getPtr() == MWMechanics::getPlayer() && fullGetUpRoll();
        uIn.mHeadTrauma = RagdollCore::regionIsHead(mLastBlowReceived.mRegion) && mLastBlowReceived.mDamage >= 18.0f;
        uIn.mParalyzedOrDying = mDying || paralyzeStiff();
        uIn.mFallDirection = fallDir;
        uIn.mFacing = facing;
        const auto decision = RagdollCore::evaluateUkemiBreakfall(uIn);
        if (!decision.mTrigger)
            return false;
        if (!beginDodgeRoll(decision.mTravel, std::max(175.0f, uIn.mHorizontalSpeed), true))
            return false;
        mRollStyle = decision.mStyle;
        mRollUkemi = true;
        auto updatedFatigue = stats.getFatigue();
        updatedFatigue.setCurrent(std::max(0.0f, updatedFatigue.getCurrent() - cost));
        getPtr().getClass().getCreatureStats(getPtr()).setFatigue(updatedFatigue);
        refreshBodyLifecycle(0.0f);
        Log(Debug::Info) << "RAGDOLL_UKEMI begin actor=" << getPtr().getCellRef().getRefId()
                         << " cause=" << why << " style=" << RagdollCore::rollStyleName(mRollStyle)
                         << " acro=" << uIn.mAcrobatics << " speed=" << uIn.mHorizontalSpeed;
        return true;
    }

        auto PassiveRagdollEntry::footworkSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 1.0f, 1.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_FOOTWORK", v);
            for (float& x : v)
                x = std::isfinite(x) ? std::clamp(x, 0.0f, 2.0f) : 0.0f;
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::footworkFoe() const -> std::optional<JPH::RVec3>
    {
        if (mHscFoe)
            return mHscFoe;
        if (getPtr() == MWMechanics::getPlayer() && RagdollCore::targetLockEnabled())
            if (const MWBase::World* world = MWBase::Environment::get().getWorld())
                if (const auto at = world->getPlayerTargetLockPosition())
                    return JPH::RVec3(at->x(), at->y(), at->z());
        return std::nullopt;
    }

        auto PassiveRagdollEntry::footworkInput() -> RagdollCore::FootworkInput
    {
        RagdollCore::FootworkInput in;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return in;
        in.mPlayer = ptr == MWMechanics::getPlayer();
        const float yaw = ptr.getRefData().getPosition().rot[2];
        in.mForward = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
        // What the keys or the AI ask, as the physics got it (the movement settings are spent by now).
        if (mQueuedInputSpeed >= 15.0f)
        {
            const JPH::Vec3 asked = JPH::Vec3(mQueuedInputVelocity.GetX(), mQueuedInputVelocity.GetY(), 0.0f)
                                        .NormalizedOr(JPH::Vec3::sZero());
            in.mAskForward = asked.Dot(in.mForward);
            in.mAskRight = asked.Dot(JPH::Vec3(in.mForward.GetY(), -in.mForward.GetX(), 0.0f));
        }
        if (const auto foe = footworkFoe())
        {
            const JPH::Vec3 d(*foe - mSituationCom);
            in.mDistance = std::hypot(d.GetX(), d.GetY());
        }
        auto& stats = ptr.getClass().getCreatureStats(ptr);
        RagdollCore::FootworkStats s;
        s.mSkill = aiCombatSkill();
        s.mAgility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        s.mSpeed = stats.getAttribute(ESM::Attribute::Speed).getModified();
        s.mLevel = static_cast<float>(stats.getLevel());
        s.mFatigue = RagdollCore::fatigueRatio(stats.getFatigue().getCurrent(), stats.getFatigue().getModified());
        const float capacity = ptr.getClass().getCapacity(ptr);
        s.mEncumbrance = capacity > 0.0f ? ptr.getClass().getEncumbrance(ptr) / capacity : 0.0f;
        in.mQuality = RagdollCore::footworkQuality(s);
        const auto dice = [&] {
            mFootworkDice = mFootworkDice * 6364136223846793005ull + 1442695040888963407ull + mSerial;
            return static_cast<float>((mFootworkDice >> 40) & 0xffffff) / 16777216.0f;
        };
        in.mRoll = dice();
        in.mSideRoll = dice();
        return in;
    }

        void PassiveRagdollEntry::beginFootwork(const RagdollCore::FootworkStep& wanted, const char* why, bool wonParry)
    {
        const bool player = getPtr() == MWMechanics::getPlayer();
        const float size = footworkSettings()[player ? 0 : 1];
        RagdollCore::FootworkStep step = wanted;
        step.mLength *= size;
        if (!step.mOn || !(step.mLength > 1.0f))
            return;
        // Not off a ledge or into a wall: an enemy tries nothing else, the player's feet are his own.
        if (!player && !isNpcLaneSafe(step.mDirection, step.mLength + 45.0f, /*halfWidth=*/20.0f, /*checkWall=*/true, "footwork"))
            return;
        const float foeScale = footworkFoe() ? 1.0f : 0.45f;
        mFootwork = step;
        mFootworkElapsed = 0.0f;
        mFootworkCooldown = step.mTime + 0.15f;
        mFootworkWonParry = wonParry;
        mFootworkTurn = std::min(size, 1.5f) * foeScale * step.mTurn;
        mFootworkTurnLeft = step.mTime + 0.15f;
        mFootworkFrom = mSituationCom;
        mFootworkFollow.reset();
        const float bodySpeed = mSituationKnown
            ? std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY())
            : 0.0f;
        // From standstill or a combat shuffle, issue a crisp physical lead-foot step + trailing pivot
        // instead of dragging on pinned feet; while already walking/running, the live gait carries it.
        mFootworkStepPending = bodySpeed < 115.0f;
        // Gentle tapered initiation impulse so we never blast pinned ankles or double-stack onto walking speed.
        if (mRagdoll)
        {
            const float alongNow = mSituationKnown
                ? std::max(0.0f, JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Dot(step.mDirection))
                : 0.0f;
            const float pushWant = 0.25f * step.mLength / std::max(0.15f, step.mTime);
            const float pushRoom = std::max(0.0f, std::max(115.0f, alongNow + 25.0f) - alongNow);
            const float push = std::min(pushWant, pushRoom);
            if (push > 2.0f)
                mRagdoll->addLinearVelocity(step.mDirection * push);
        }
        Log(Debug::Info) << "RAGDOLL_FIGHT_STEP actor=" << getPtr().getCellRef().getRefId() << " why=" << why
                         << " length=" << step.mLength << " time=" << step.mTime << " dir=" << step.mDirection.GetX()
                         << "," << step.mDirection.GetY() << " turn=" << mFootworkTurn;
    }

        void PassiveRagdollEntry::beginAttackStep()
    {
        if (!mPowered || !mSituationKnown || mSituation.mAirborne || mFootworkCooldown > 0.0f || mDodgeTime > 0.0f
            || kicking() || rollOwnsBody() || mHitStun.active() || mStaggerPosture.active()
            || !currentBodyLifecycle().mAllowsLocomotionLead)
            return;
        // At a run the stride already carries the cut.
        if (std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()) > 260.0f)
            return;
        beginFootwork(RagdollCore::attackStep(footworkInput()), "attack");
    }

        void PassiveRagdollEntry::beginParryStep(bool won)
    {
        if (!mPowered || !mSituationKnown || mSituation.mAirborne || mDodgeTime > 0.0f || kicking() || rollOwnsBody()
            || mHitStun.active() || mSoftRootToppled || (!won && mStaggerPosture.active())
            || (mFootwork.mOn && mFootworkElapsed < mFootwork.mTime))
            return;
        const RagdollCore::FootworkInput in = footworkInput();
        if (in.mPlayer && !won && std::hypot(in.mAskRight, in.mAskForward) < 0.25f)
            return;
        beginFootwork(RagdollCore::parryStep(in), "parry", won);
    }

        void PassiveRagdollEntry::stepFootwork(float dt)
    {
        mFootworkCooldown = std::max(0.0f, mFootworkCooldown - dt);
        mFootworkTurnLeft = std::max(0.0f, mFootworkTurnLeft - dt);
        const bool broken = !mPowered || (mSituationKnown && mSituation.mAirborne) || rollOwnsBody() || mSoftRootToppled
            || mHitStun.active();
        if (broken)
        {
            mFootworkStepPending = false;
            mFootworkFollow.reset();
        }
        if (mFootwork.mOn)
        {
            mFootworkElapsed += dt;
            // A hard hit, fall, air, or non-parry stagger ends it.
            if (mFootworkElapsed >= mFootwork.mTime || broken || (!mFootworkWonParry && mStaggerPosture.active()))
            {
                mFootwork = {};
                mFootworkWonParry = false;
                mFootworkStepPending = false;
            }
        }
        const float wanted = mFootworkTurnLeft > 0.0f && !mSoftRootToppled ? mFootworkTurn : 0.0f;
        mFootworkTurnShown += (wanted - mFootworkTurnShown) * std::clamp(dt * 11.0f, 0.0f, 1.0f);
    }

        auto PassiveRagdollEntry::stepFootworkStep(const RagdollCore::FootfallInput& input) -> bool
    {
        if (!mFootworkStepPending && !mFootworkFollow)
            return false;
        if (!mFootfallLibrary || !input.mEligible || !mLeftLeg || !mRightLeg || mSoftRootToppled || rollOwnsBody()
            || (mSituationKnown && mSituation.mAirborne))
        {
            mFootworkStepPending = false;
            mFootworkFollow.reset();
            return false;
        }
        const auto& feetState = mFootfallLibrary->feet();
        // Trailing foot gathers & pivots round the newly planted lead foot to square back to the foe.
        if (mFootworkFollow)
        {
            if (!feetState[0].mSwinging && !feetState[1].mSwinging)
            {
                const std::size_t side = *mFootworkFollow;
                mFootworkFollow.reset();
                const JPH::RVec3 from = feetState[side].mPin;
                JPH::RVec3 landing = from + JPH::RVec3(mFootworkStepDir * (0.75f * mFootworkStepLength));
                if (const auto foe = footworkFoe())
                {
                    const JPH::RVec3 lead = feetState[1 - side].mPin;
                    landing = lead
                        + JPH::RVec3(RagdollCore::pivotLanding(JPH::Vec3(landing - lead), JPH::Vec3::sZero(),
                            JPH::Vec3(mFootworkFrom - lead), JPH::Vec3(mSituationCom - lead), JPH::Vec3(*foe - lead)));
                }
                const auto ground = input.mGround(landing, input.mActorZ);
                landing.SetZ(ground ? *ground : from.GetZ());
                RagdollCore::FootfallCommand command;
                command.mHoldClock = true;
                command.mSwingNow = side;
                command.mSwingTime = 0.14f;
                command.mLanding[side] = landing;
                commandFootfall(command);
                return true;
            }
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            commandFootfall(command);
            return true;
        }
        mFootworkStepPending = false;
        if (!mFootwork.mOn || feetState[0].mSwinging || feetState[1].mSwinging)
            return false;
        // Lead with the foot nearest the step direction so the legs stay uncrossed and grounded.
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 right(facing.GetY(), -facing.GetX(), 0.0f);
        const float across = mFootwork.mDirection.Dot(right);
        std::size_t lead;
        if (std::abs(across) > 0.45f)
            lead = across > 0.0f ? 1 : 0;
        else
        {
            const float a = JPH::Vec3(feetState[0].mPin).Dot(mFootwork.mDirection);
            const float b = JPH::Vec3(feetState[1].mPin).Dot(mFootwork.mDirection);
            lead = a >= b ? 0 : 1;
        }
        mFootworkStepDir = mFootwork.mDirection;
        mFootworkStepLength = mFootwork.mLength;
        mFootworkFollow = 1 - lead;
        JPH::RVec3 landing = feetState[lead].mPin + JPH::RVec3(mFootwork.mDirection * mFootwork.mLength);
        const auto ground = input.mGround(landing, input.mActorZ);
        landing.SetZ(ground ? *ground : feetState[lead].mPin.GetZ());
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        command.mSwingNow = lead;
        command.mSwingTime = std::clamp(0.55f * mFootwork.mTime, 0.12f, 0.18f);
        command.mLanding[lead] = landing;
        commandFootfall(command);
        return true;
    }

        auto PassiveRagdollEntry::footworkVelocityNow() const -> JPH::Vec3
    {
        return RagdollCore::footworkVelocity(mFootwork, mFootworkElapsed);
    }

        auto PassiveRagdollEntry::effectiveFootworkVelocity(JPH::Vec3Arg baseVelocity) const -> JPH::Vec3
    {
        return RagdollCore::footworkEffectiveVelocity(mFootwork, mFootworkElapsed, baseVelocity);
    }

    // One physics step of the dodge inside the catch steps: true while it
    // owns the feet.
        auto PassiveRagdollEntry::stepDodge(const RagdollCore::FootfallInput& input) -> bool
    {
        const auto& s = dodgeSettings();
        const float dt = input.mDt;
        mDodgeTime = std::max(0.0f, mDodgeTime - dt);
        mDodgeBuffer = std::max(0.0f, mDodgeBuffer - dt);
        const bool wanted = mDodgeWanted || mDodgeBuffer > 0.0f;
        mDodgeWanted = false;
        if (!mFootfallLibrary || !input.mEligible || !mLeftLeg || !mRightLeg)
        {
            mDodgeFollow.reset();
            return false;
        }
        const auto& feetState = mFootfallLibrary->feet();
        // The second foot follows once the lead has landed.
        if (mDodgeFollow && !feetState[0].mSwinging && !feetState[1].mSwinging)
        {
            const std::size_t side = *mDodgeFollow;
            mDodgeFollow.reset();
            const JPH::RVec3 from = feetState[side].mPin;
            JPH::RVec3 landing = from + JPH::RVec3(mDodgeDirection * (0.8f * mDodgeLength));
            // The pivot: round the lead foot, so the stance faces the foe again.
            if (footworkSettings()[getPtr() == MWMechanics::getPlayer() ? 0 : 1] > 0.0f)
                if (const auto foe = footworkFoe())
                {
                    const JPH::RVec3 lead = feetState[1 - side].mPin;
                    landing = lead
                        + JPH::RVec3(RagdollCore::pivotLanding(JPH::Vec3(landing - lead), JPH::Vec3::sZero(),
                            JPH::Vec3(mDodgeFrom - lead), JPH::Vec3(mSituationCom - lead), JPH::Vec3(*foe - lead)));
                }
            const auto ground = input.mGround(landing, input.mActorZ);
            landing.SetZ(ground ? *ground : from.GetZ());
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            command.mSwingNow = side;
            command.mSwingTime = std::max(0.14f, s[3]);
            command.mLanding[side] = landing;
            commandFootfall(command);
            return true;
        }
        const bool interruptStepIntoRoll = wanted && mDodgeForceRoll && !rollOwnsBody();
        if (!interruptStepIntoRoll && (mDodgeFollow || (mDodgeTime > 0.0f && (feetState[0].mSwinging || feetState[1].mSwinging))))
        {
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            commandFootfall(command);
            return true;
        }
        const auto mode = mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Fallen;
        const bool dodgeModeOk = mode == RagdollCore::ActiveControllerMode::Standing
            || mode == RagdollCore::ActiveControllerMode::Bracing;
        const bool forceRoll = mDodgeForceRoll;
        const bool doubleTap = mDodgeDoubleTap;
        const auto lc = currentBodyLifecycle();
        if (!wanted || (!(s[0] > 0.0f) && !forceRoll) || !lc.mAllowsDodgeOrRoll || !dodgeModeOk
            || mHitStun.active() || mStaggerPosture.active() || mJumpAirborne
            || getPtr().getClass().getCreatureStats(getPtr()).getKnockedDown())
            return false;
        mDodgeBuffer = 0.0f;
        mDodgeForceRoll = false;
        mDodgeDoubleTap = false;
        // Alt with no direction does nothing (user 12-22: "alt + direction is good, remove alt +
        // standing"; it was the duck). A crouched roll keeps its key.
        if (getPtr() == MWMechanics::getPlayer() && !(forceRoll && !doubleTap) && !mDodgeWantedDirection)
        {
            const auto& keys = getPtr().getClass().getMovementSettings(getPtr());
            if (std::hypot(keys.mPosition[0], keys.mPosition[1]) < 0.1f && mQueuedInputSpeed < 15.0f)
            {
                // Ignore standing Alt cleanly so a stray tap cannot arm a follow-up double-tap roll.
                mSinceLastDodgeTap = 10.0f;
                return false;
            }
        }
        mDodgeFollow.reset();
        mDodgeTime = 0.0f;
        auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        auto fatigue = stats.getFatigue();
        const float rollCost = dodgeFatigueCost();
        const float cost = rollCost * RagdollCore::sSideStepFatigueShare;
        if (fatigue.getCurrent() < (forceRoll && !doubleTap ? rollCost : cost))
        {
            Log(Debug::Info) << "RAGDOLL_DODGE tired actor=" << getPtr().getCellRef().getRefId()
                             << " fatigue=" << fatigue.getCurrent() << " cost=" << cost;
            return false;
        }
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 right(facing.GetY(), -facing.GetX(), 0.0f);
        JPH::Vec3 direction = JPH::Vec3::sZero();
        if (mDodgeWantedDirection)
            direction = *mDodgeWantedDirection;
        else if (mQueuedInputSpeed >= 15.0f)
            direction = JPH::Vec3(mQueuedInputVelocity.GetX(), mQueuedInputVelocity.GetY(), 0.0f);
        else
        {
            const auto& keys = getPtr().getClass().getMovementSettings(getPtr());
            if (std::hypot(keys.mPosition[0], keys.mPosition[1]) >= 0.1f)
                direction = right * keys.mPosition[0] + facing * keys.mPosition[1];
            else
                direction = JPH::Vec3(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        }
        direction.SetZ(0.0f);
        direction = direction.Length() > 1e-3f ? direction.Normalized() : (forceRoll ? facing : -facing);
        const float speed = mSituationKnown ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Length() : 0.0f;
        const float fatigueShare = RagdollCore::fatigueRatio(std::max(0.0f, fatigue.getCurrent() - cost), fatigue.getModified());
        const float capacity = getPtr().getClass().getCapacity(getPtr());
        const float encRatio = capacity > 0.0f ? getPtr().getClass().getEncumbrance(getPtr()) / capacity : 0.0f;
        RagdollCore::CombatRollPolicyInput rollPolicyIn;
        rollPolicyIn.mIsPlayer = isPlayer;
        rollPolicyIn.mFromCrouch = forceRoll && !doubleTap;
        rollPolicyIn.mDoubleTap = doubleTap;
        rollPolicyIn.mHasShield = armShieldOn(0) || armShieldOn(1);
        rollPolicyIn.mAcrobatics = getPtr().getClass().isNpc()
            ? getPtr().getClass().getSkill(getPtr(), ESM::Skill::Acrobatics)
            : 0.0f;
        rollPolicyIn.mFatigueRatio = fatigueShare;
        rollPolicyIn.mEncumbranceRatio = encRatio;
        rollPolicyIn.mSpeed = speed;
        rollPolicyIn.mRollSpeedThreshold = s[5];
        rollPolicyIn.mForwardDot = direction.Dot(facing);
        const auto rollPolicy = RagdollCore::evaluateCombatRollPolicy(rollPolicyIn);
        const bool npcRollAllowed
            = fatigue.getCurrent() >= rollCost && (isPlayer || mNpcCombatRollCooldown <= 0.0f);
        if (rollPolicy.mRoll && npcRollAllowed && beginDodgeRoll(direction, speed, rollPolicyIn.mFromCrouch || doubleTap))
        {
            fatigue.setCurrent(fatigue.getCurrent() - rollCost);
            stats.setFatigue(fatigue);
            ++mDodges;
            ++mDodgeRolls;
            if (!isPlayer)
                mNpcCombatRollCooldown = 3.2f;
            if (isHandToHandDrawn())
                mH2hCounterWindow = std::max(mH2hCounterWindow, rollPolicy.mCounterWindowSeconds);
            return true;
        }
        if (forceRoll && !doubleTap)
            return false;
        const float fatigueDodge = RagdollCore::fatigueDodgeScale(fatigueShare);
        const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        const float plannedDodgeLength
            = (s[1] + s[2] * std::clamp(agility, 0.0f, 100.0f) / 100.0f) * stats.getFatigueTerm() * fatigueDodge;
        // Refuse an NPC committed dodge step if the burst + foot step would carry it
        // over a drop or into water (the player's own dodge is never blocked).
        if (!isPlayer
            && !isNpcLaneSafe(
                direction, std::max(115.0f, plannedDodgeLength + 45.0f), /*halfWidth=*/26.0f, /*checkWall=*/true,
                "dodge_step"))
            return false;
        fatigue.setCurrent(fatigue.getCurrent() - cost);
        stats.setFatigue(fatigue);
        ++mDodges;
        // Arcadey H2H dodge-slip counter: dodging while bare-handed opens a
        // 0.90 s counter-punch window so slipping a swing rewards an instant crack back!
        if (isHandToHandDrawn())
            mH2hCounterWindow = std::max(mH2hCounterWindow, 0.90f);
        mDodgeLength = plannedDodgeLength;
        const JPH::Vec3 rawDirection = direction;
        if (isPlayer && RagdollCore::targetLockEnabled())
        {
            if (const MWBase::World* dodgeWorld = MWBase::Environment::get().getWorld())
            {
                if (const auto targetPos = dodgeWorld->getPlayerTargetLockPosition())
                {
                    const osg::Vec3f pPos = getPtr().getRefData().getPosition().asVec3();
                    const RagdollCore::TargetVec3 curved = RagdollCore::orbitStepDirection(
                        { pPos.x(), pPos.y(), pPos.z() }, { targetPos->x(), targetPos->y(), targetPos->z() },
                        { direction.GetX(), direction.GetY(), 0.0f }, mDodgeLength);
                    direction = JPH::Vec3(curved.mX, curved.mY, 0.0f);
                }
            }
        }
        mDodgeDirection = direction;
        mDodgeTime = std::max(0.05f, s[4]);
        mDodgeFrom = mSituationCom;
        // The body turns with a sidestep, back at the foe (subtle in open air).
        if (const float size = footworkSettings()[isPlayer ? 0 : 1]; size > 0.0f)
        {
            const float foeScale = footworkFoe() ? 1.0f : 0.45f;
            mFootworkTurn = std::min(size, 1.5f) * foeScale
                * RagdollCore::sidestepTurn(rawDirection.Dot(right), footworkInput().mQuality);
            mFootworkTurnLeft = mDodgeTime + 0.2f;
        }
        {
            const float dFwd = rawDirection.Dot(facing);
            const float dRight = rawDirection.Dot(right);
            const char* dodgeName = "dodgeback2";
            if (std::abs(dRight) > std::abs(dFwd))
                dodgeName = dRight > 0.0f ? "dodgeright2" : "dodgeleft2";
            else if (dFwd > 0.25f)
                dodgeName = "dashburst";
            if (const auto* track = motionTrackLibrary().find(dodgeName))
            {
                mDodgeTrack = track;
                mDodgeTrackElapsed = 0.0f;
                mDodgeTrackDuration = std::clamp(mDodgeTime * 1.15f, 0.28f, 0.65f);
            }
        }
        // Apply an immediate physical burst impulse along the dodge
        // direction so the body actually clears weapon reach even when
        // bracing or on slopes where strideLead is gated off.
        if (mRagdoll)
        {
            const float burst = (150.0f + 70.0f * std::clamp(agility, 0.0f, 100.0f) / 100.0f)
                * std::clamp(stats.getFatigueTerm(), 0.5f, 1.15f) * fatigueDodge;
            mRagdoll->addLinearVelocity(direction * burst);
        }
        // The lead: sideways the foot on that side, else the foot behind along it.
        const float across = rawDirection.Dot(right);
        std::size_t lead;
        if (std::abs(across) > 0.5f)
            lead = across > 0.0f ? 1 : 0;
        else
        {
            const float a = JPH::Vec3(feetState[0].mPin).Dot(direction), b = JPH::Vec3(feetState[1].mPin).Dot(direction);
            lead = a <= b ? 0 : 1;
        }
        mDodgeFollow = 1 - lead;
        JPH::RVec3 landing = feetState[lead].mPin + JPH::RVec3(direction * mDodgeLength);
        const auto ground = input.mGround(landing, input.mActorZ);
        landing.SetZ(ground ? *ground : feetState[lead].mPin.GetZ());
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        command.mSwingNow = lead;
        command.mSwingTime = std::max(0.15f, s[3]);
        command.mLanding[lead] = landing;
        commandFootfall(command);
        Log(Debug::Info) << "RAGDOLL_DODGE step actor=" << getPtr().getCellRef().getRefId() << " length=" << mDodgeLength
                         << " dir=" << direction.GetX() << "," << direction.GetY() << " lead=" << lead << " cost=" << cost;
        return true;
    }

        auto PassiveRagdollEntry::stepOrder() -> const RagdollCore::StepArbiter::Order&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StepArbiter::Order>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STEP_ORDER");
            if (text && *text)
            {
                if (const auto order = RagdollCore::StepArbiter::parseOrder(text))
                    return *order;
                Log(Debug::Warning) << "RAGDOLL_TUNING_WARNING OPENMW_RAGDOLL_STEP_ORDER \"" << text
                                    << "\" must name stuck, landing, moving, standing and stage once each";
            }
            return RagdollCore::StepArbiter::defaultOrder();
        });
        return value_tuned.get();
    }

    // A balance behaviour's command to Footfall, noting what it asked for.
        void PassiveRagdollEntry::commandFootfall(const RagdollCore::FootfallCommand& command)
    {
        mStepWhy = command.mSwingNow ? "swing"
            : (command.mLanding[0] || command.mLanding[1]) ? "aim"
            : command.mHoldClock ? "hold"
            : "none";
        mFootfallLibrary->command(command);
    }

        void PassiveRagdollEntry::noteStepOwner(std::optional<RagdollCore::StepSource> source)
    {
        const bool changed = source ? mStepArbiter.claim(*source, mStepWhy) : mStepArbiter.idle();
        static const auto trace_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STEP_TRACE");
            return !text ? 0 : text[0] == 'n' ? 2 : 1;
        });
        const int trace = trace_tuned.get();
        if (!changed || trace == 0 || (getPtr() == MWMechanics::getPlayer()) != (trace == 1))
            return;
        Log(Debug::Info) << "RAGDOLL_STEP_OWNER actor=" << getPtr().getCellRef().getRefId() << " owner="
                         << (source ? RagdollCore::stepSourceName(*source) : "gait") << " why="
                         << (source ? mStepWhy : "-") << " step=" << mFixedSteps;
    }

    // KINETIC-2 phase 2 (PLAN.md): the legs' decisions through ragdollcore
    // stride - the balance catches, the step planner's aim, the legs lead,
    // the legs' health, the swing spring and the braced legs - on the
    // entry's own members copied in and out.
    // The catches' switches.
        auto PassiveRagdollEntry::strideCatchSettings() -> const RagdollCore::StrideCatchSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StrideCatchSettings>([] {
            RagdollCore::StrideCatchSettings s;
            s.mCatchSteps = catchStepsEnabled();
            {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CATCH_ON_HIT");
                s.mCatchOnHit = text && std::atoi(text) != 0;
            }
            s.mStandingCatch = pgcKnobs()[1];
            s.mHover = pgcKnobs()[3];
            s.mLanding = weaponDriveSetting("OPENMW_RAGDOLL_PGC_LANDING", 1.0f) > 0.0f;
            s.mLandingRelative = weaponDriveSetting("OPENMW_RAGDOLL_PGC_LANDING_RELATIVE", 0.0f) > 0.0f;
            s.mMovingGain = weaponDriveSetting("OPENMW_RAGDOLL_PGC_MOVING_CATCH", 0.0f);
            {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_CONTACT_SUPPORT");
                s.mContactSupport = !(text && std::atoi(text) == 0);
            }
            s.mRealCom = weaponDriveSetting("OPENMW_RAGDOLL_PGC_REAL_COM", 0.0f) > 0.0f;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_STUCK"))
                std::sscanf(text, "%f,%f,%f", &s.mStuck[0], &s.mStuck[1], &s.mStuck[2]);
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CATCH_VETO"))
                std::sscanf(text, "%f,%f", &s.mVeto[0], &s.mVeto[1]);
            s.mReleaseAfterSteps = pgcReleaseAfterSteps();
            s.mStumbleSpeed = stumbleSettings().mSpeed;
            s.mOrder = stepOrder();
            return s;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::strideCatchInput(const RagdollCore::FootfallInput& input) const -> RagdollCore::StrideCatchInput
    {
        RagdollCore::StrideCatchInput in;
        in.mFootfall = mFootfallLibrary ? &input : nullptr;
        if (mFootfallLibrary)
            in.mFeet = mFootfallLibrary->feet();
        in.mPinned = mFootfallLibraryOutput.mPinned;
        in.mPelvisKnown = mPelvisBodyIndex.has_value();
        if (mRagdoll && mPelvisBodyIndex)
            in.mPelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        for (std::size_t side = 0; side < 2; ++side)
            if (mRagdoll && input.mLegs[side])
                in.mFootWorld[side] = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, input.mLegs[side]->mFoot);
        in.mHaveBody = mControllerInput.has_value();
        if (mControllerInput)
        {
            in.mBodyVelocity = mControllerInput->mCenterOfMassVelocity;
            in.mTorsoUpDot = mControllerInput->mTorsoUpDot;
        }
        if (mSupportEstimate)
            in.mFootContact
                = std::array<bool, 2>{ mSupportEstimate->mLeftFootSupported, mSupportEstimate->mRightFootSupported };
        if (mSituationKnown)
            in.mSituationCom = mSituationCom;
        in.mRequestSpeed = pgcRequestSpeed();
        in.mRawRequest = mRawTargetHorizontalVelocity;
        in.mHitWeakened = !balanceV3OwnsSteps() && (mSoftRootStrength < 0.98f || mHitStun.active() || bearingsStumble() > 0.0f);
        in.mSwingFootwork = !balanceV3OwnsSteps() && swingFootworkActive();
        in.mArmDriven = false;
        in.mCapability = pgcCapability();
        return in;
    }

        auto PassiveRagdollEntry::strideCatchState() const -> RagdollCore::StrideCatchState
    {
        RagdollCore::StrideCatchState s;
        s.mStanding = mPgcCatch;
        s.mMoving = mPgcMovingCatch;
        s.mLanding = mPgcLanding;
        s.mStage = mCatchStage;
        s.mStageTime = mCatchStageTime;
        s.mRecoveryTime = mCatchRecoveryTime;
        s.mHeld = mCatchHeld;
        s.mRecovering = mCatchRecovering;
        s.mStuckLeanTime = mStuckLeanTime;
        s.mStuckStepped = mStuckStepped;
        s.mLandingRootFloor = mLandingRootFloor;
        s.mLandingTouchdown = mLandingTouchdown;
        s.mLandingImpactSpeed = mLandingImpactSpeed;
        s.mStumbleLeft = mStumbleLeft;
        s.mStepCount = mCatchStepCount;
        s.mStuckSteps = mStuckSteps;
        s.mStuckFalls = mStuckFalls;
        s.mMovingTrails = mPgcMovingTrails;
        s.mVetoes = mCatchVetoes;
        s.mReleases = mPgcReleases;
        s.mStumbleSteps = mStumbleSteps;
        return s;
    }

        void PassiveRagdollEntry::storeStrideCatchState(const RagdollCore::StrideCatchState& s)
    {
        mPgcCatch = s.mStanding;
        mPgcMovingCatch = s.mMoving;
        mPgcLanding = s.mLanding;
        mCatchStage = s.mStage;
        mCatchStageTime = s.mStageTime;
        mCatchRecoveryTime = s.mRecoveryTime;
        mCatchHeld = s.mHeld;
        mCatchRecovering = s.mRecovering;
        mStuckLeanTime = s.mStuckLeanTime;
        mStuckStepped = s.mStuckStepped;
        mLandingRootFloor = s.mLandingRootFloor;
        mLandingTouchdown = s.mLandingTouchdown;
        mLandingImpactSpeed = s.mLandingImpactSpeed;
        mStumbleLeft = s.mStumbleLeft;
        mCatchStepCount = s.mStepCount;
        mStuckSteps = s.mStuckSteps;
        mStuckFalls = s.mStuckFalls;
        mPgcMovingTrails = s.mMovingTrails;
        mCatchVetoes = s.mVetoes;
        mPgcReleases = s.mReleases;
        mStumbleSteps = s.mStumbleSteps;
    }

    // The balance catches ran (RagdollCore::stepLegs): their state, their
    // traces and a fall they decided. Their command follows through
    // commandFootfall.
        void PassiveRagdollEntry::catchStepsDecided(const RagdollCore::FootfallInput& input, const RagdollCore::StrideCatchResult& result,
        const RagdollCore::StrideCatchState& state)
    {
        storeStrideCatchState(state);
        for (const auto& t : result.mTraces)
            pgcTrace(t.mBranch, input.mDt, t.mState, t.mFeet, t.mSupported, t.mStage, t.mSteps, t.mSwingNow,
                t.mRelease);
        if (result.mStuckStepFoot)
            Log(Debug::Info) << "RAGDOLL_PGC_STUCK step actor=" << getPtr().getCellRef().getRefId()
                             << " foot=" << *result.mStuckStepFoot << " up="
                             << (mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f);
        if (result.mVetoed && (mCatchVetoes <= 20 || mCatchVetoes % 100 == 0))
            Log(Debug::Info) << "RAGDOLL_CATCH_VETO actor=" << getPtr().getCellRef().getRefId()
                             << " up=" << (mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f)
                             << " speed=" << result.mVetoSpeed << " count=" << mCatchVetoes;
        if (result.mFall)
            decideFall(result.mFall->mCause, result.mFall->mDirection);
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_HELPER_TRACE") != nullptr; });
        if (result.mStageCapture && trace_tuned.get() && getPtr() == MWMechanics::getPlayer())
            Log(Debug::Info) << "RAGDOLL_CATCH stage=" << static_cast<int>(mCatchStage) << " cp="
                             << result.mStageCapture->mX << ',' << result.mStageCapture->mY
                             << " v=" << result.mStageVelocity.mX << ',' << result.mStageVelocity.mY << " now="
                             << (result.mCommand && result.mCommand->mSwingNow ? static_cast<int>(*result.mCommand->mSwingNow) : -1)
                             << " steps=" << mCatchStepCount;
#endif
    }

}
