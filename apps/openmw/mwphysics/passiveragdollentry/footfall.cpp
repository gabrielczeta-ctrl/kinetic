// PassiveRagdollEntry: footfall implementation.
#include "../ragdollentryincludes.hpp"
#include "../../mwbase/inputmanager.hpp"
#include "../../mwinput/actions.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 4 of 12: the steps ahead of the catches, Footfall's inputs, legs lead and the swing spring.
    // The steps other areas take ahead of the balance catches, in their
    // order (STEP_ORDER, item 13): a stagger's give-up, a stagger plan, a
    // dodge. Unset: none of them took this step.
        auto PassiveRagdollEntry::stepAheadOfCatches(const RagdollCore::FootfallInput& input) -> std::optional<RagdollCore::StepSource>
    {
        using RagdollCore::StepSource;
        mStepWhy = "no step";
        stepStumble(input.mDt);
        const auto lifecycle = currentBodyLifecycle();
        // STEP-01 S4: a balance give-up takes no more steps for a moment -
        // no new reaction, no catch, no gait step - so the body falls cleanly.
        if (staggerGaveUp() && lifecycle.mState == RagdollCore::BodyLifecycleState::FallingBrace && mFootfallLibrary)
        {
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            command.mNoAnchorSettle = true;
            commandFootfall(command);
            return StepSource::GaveUp;
        }
        // Item 4: the stumble catch owns the feet while it runs (the
        // stagger's rung below a fall; reported as the stagger's).
        if (stepStumbleCatch(input))
            return StepSource::Stagger;
        // Balance V3 (balancev3.cpp stepBalanceV3Steps) is the sole reaction
        // and rest balance stepper; a dodge goes first when it commands nothing.
        if (balanceV3OwnsSteps())
        {
            const int owned = stepBalanceV3Steps(input);
            if (owned == 2)
                return StepSource::Stagger;
            if (stepDodge(input))
                return StepSource::Dodge;
            // KICK-02: a kick holds the feet when no reaction and no dodge does.
            if (stepKickFootwork(input))
                return StepSource::Kick;
            // SHOVE-03: a shove's or a bash's drive step, when nothing above
            // holds the feet and the balance commands nothing.
            if (owned == 0 && stepShoveFootwork(input))
                return StepSource::Shove;
            // Standing/shuffling attack or parry footwork: crisp lead step + back-foot pivot.
            if (owned == 0 && stepFootworkStep(input))
                return StepSource::Shove;
            return owned == 1 ? std::optional<StepSource>(StepSource::Stagger) : std::nullopt;
        }
        mStaggerPosture.tick(input.mDt);
        if (stepDodge(input))
            return StepSource::Dodge;
        if (stepKickFootwork(input))
            return StepSource::Kick;
        if (stepShoveFootwork(input))
            return StepSource::Shove;
        if (stepFootworkStep(input))
            return StepSource::Shove;
        return std::nullopt;
    }

        auto PassiveRagdollEntry::debugStepOwner() const -> const char*
    {
        using Mode = RagdollCore::ActiveControllerMode;
        if (!mFootfallLibrary || (mSituationKnown && mSituation.mAirborne))
            return "none";
        if (mControllerOutput && mControllerOutput->mMode != Mode::Standing
            && mControllerOutput->mMode != Mode::Bracing && mControllerOutput->mMode != Mode::Stumbling)
            return "none";
        const auto owner = mStepArbiter.owner();
        if (!owner)
            return "walk";
        switch (*owner)
        {
            case RagdollCore::StepSource::Dodge:
                return "dodge";
            case RagdollCore::StepSource::Kick:
                return "kick";
            case RagdollCore::StepSource::Shove:
                return "shove";
            case RagdollCore::StepSource::GaveUp:
                return "none";
            case RagdollCore::StepSource::Stagger:
                return mStumbleCatch.active() ? "stumble" : "balance";
            case RagdollCore::StepSource::Stuck:
            case RagdollCore::StepSource::Landing:
            case RagdollCore::StepSource::MovingCatch:
            case RagdollCore::StepSource::StandingCatch:
            case RagdollCore::StepSource::StageCatch:
                return "balance";
            case RagdollCore::StepSource::Count:
                break;
        }
        return "none";
    }


    // This actor's legs are traced: OPENMW_RAGDOLL_FOOTFALL_TRACE = 1 the
    // player, "npc" the NPCs (RAMP-01), "all" both (MOVE-01 S1).
        auto PassiveRagdollEntry::footfallTraced() const -> bool
    {
        static const auto traceLibrary_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOTFALL_TRACE");
            return !text ? 0 : text[0] == 'n' ? 2 : text[0] == 'a' ? 3 : 1;
        });
        const int traceLibrary = traceLibrary_tuned.get();
        return traceLibrary == 3
            || (traceLibrary != 0 && (getPtr() == MWMechanics::getPlayer()) == (traceLibrary == 1));
    }


    // The library's inputs.
    // The velocity the legs step for: the capsule's (running a landing
    // out at the body's speed made no difference to JUMP-01; removed 10-12).
    // Balance V3 stage 6: the request (STAGE4.md: from stage 4 the
    // capsule's velocity is the body's own, so a gait stepping for it
    // started only once the body had already moved - slow starts).
        auto PassiveRagdollEntry::gaitCommandVelocity() const -> JPH::Vec3
    {
        // Capped at the body's own speed + 100 u/s: stepping for the whole
        // request (376 u/s from a stand) planted the feet far ahead of a
        // body still at 20 u/s and they braked it (fight-s6dbg: the guard
        // stood off at 400 u).
        if (balanceV6Footwork() || capsuleFollowsBodyNow())
        {
            JPH::Vec3 asked(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const JPH::Vec3 lunge = currentStrikeLungeVelocity();
            if (lunge.LengthSq() > 1.0f && asked.LengthSq() < lunge.LengthSq())
                asked = lunge;
            asked += effectiveFootworkVelocity(asked);
            const JPH::Vec3 actual(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
            const float body = actual.Length();
            const float askedSpeed = asked.Length();
            const float most = body + std::max(75.0f, 0.28f * askedSpeed);
            if (askedSpeed > most)
                asked = asked * (most / askedSpeed);
            // Sharp running pivot (> 40 deg off current travel at run speed):
            // temper the commanded stride speed slightly during the cut so
            // Footfall plants compact braking/redirection steps under the hips
            // instead of projecting 135 u sideways; <= 40 deg is untouched.
            if (body > 175.0f && asked.LengthSq() > 140.0f * 140.0f)
            {
                const float cosTurn = std::clamp(actual.Dot(asked) / (body * asked.Length()), -1.0f, 1.0f);
                if (cosTurn < 0.7660444f)
                {
                    const float cutShare = std::clamp((0.7660444f - cosTurn) / 1.0660444f, 0.0f, 1.0f);
                    asked *= (1.0f - 0.25f * cutShare);
                }
            }
            return asked;
        }
        return JPH::Vec3(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
    }

        void PassiveRagdollEntry::updateSituation(float dt, bool capsuleFresh)
    {
        mSituationKnown = false;
        stepLandingCrouch(dt);
        // OPENMW_RAGDOLL_SITUATION=0 (diagnostic): no situation reading.
        static const auto situationOn_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SITUATION");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& situationOn = situationOn_tuned.get();
        if (!situationOn || !mPowered || !mRagdoll || !mLeftLeg || !mRightLeg || !mCurrentPhysicsPoseCaptured
            || !mSurfaceQuery || !(dt > 0.0f))
            return;
        RagdollCore::SituationInput in;
        const auto left = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
        const auto right = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
        if (!left || !right)
            return;
        in.mFeet = { *left, *right };
        if (mSupportEstimate)
            in.mFootContact = { mSupportEstimate->mLeftFootSupported, mSupportEstimate->mRightFootSupported };
        {
            const bool planted = mSupportEstimate && mSupportEstimate->mLeftFootSupported
                && mSupportEstimate->mRightFootSupported && footfallPinnedAt(0) && footfallPinnedAt(1);
            // K2_STAIR_STRAFE: slow side-stepping on stairs eases slightly,
            // without braking fast sprinting/combat strafes over a street curb.
            static constexpr std::array<float, 3> strafe{ 0.68f, 10.0f, 0.45f };
            mSpellHitRecoilTime = std::max(0.0f, mSpellHitRecoilTime - dt);
            const bool isNpc = getPtr() != MWMechanics::getPlayer();
            const bool recoilingBack = isNpc && mBal3Reaction.running() && mBal3Struck && mSituationKnown
                && JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Dot(reactionForward())
                    < -22.0f;
            const bool holdNpcMove = isNpc && (mSpellHitRecoilTime > 0.0f || recoilingBack);
            float wanted = 1.0f;
            if (holdNpcMove)
                wanted = 0.0f;
            else
            {
                if (planted && std::abs(left->GetZ() - right->GetZ()) > strafe[1])
                    mStairTreads = strafe[2];
                else
                    mStairTreads = std::max(0.0f, mStairTreads - dt);
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
                const JPH::Vec3 asked(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
                const float speed = asked.Length();
                if (mStairTreads > 0.0f && speed > 15.0f && speed <= 165.0f
                    && std::abs(asked.Dot(right)) > 0.5f * speed)
                    wanted = strafe[0];
                // Pace steep-hill scrambling to a weighty, grounded climb speed
                // (~0.76x at normal run, and smoothly compressing console-boosted
                // 600+ u/s speeds to ~245-295 u/s so the climber claws up the
                // mountain on all fours instead of launching off rock crests).
                if (mHillClimbBlend > 0.05f && speed > 60.0f)
                {
                    float climbSpeed = speed * 0.78f;
                    if (speed > 230.0f)
                        climbSpeed = (230.0f + 0.18f * (speed - 230.0f)) * 0.85f;
                    const float climbScale = std::clamp(climbSpeed / speed, 0.32f, 1.0f);
                    wanted = std::min(wanted, 1.0f + (climbScale - 1.0f) * mHillClimbBlend);
                }
            }
            // KICK-02: a kick is thrown from a planted stance - the actor's
            // own movement is held for its time (a walk on under a pinned
            // standing foot would trip it).
            // (AERIAL-01: not a flying kick's - it has no stance, and the
            // jump keeps its travel.)
            const bool kickPlants = kicking() && !mKickFlying && !(mKickSteppedIn && !mKickSwung);
            if (kickPlants)
                wanted = 0.0f;
            const float moveTau = holdNpcMove ? 0.04f
                : kickPlants ? 0.06f
                : (mMoveScale < 0.95f && isNpc ? 0.22f : 0.15f);
            mMoveScale += (wanted - mMoveScale) * std::min(1.0f, dt / moveTau);
        }
        // The centre of mass from the pose and the body masses.
        const auto& masses = mRagdoll->getBodyMasses();
        double mass = 0.0;
        JPH::RVec3 com = JPH::RVec3::sZero();
        for (std::size_t body = 0; body < masses.size(); ++body)
        {
            if (isDetachedWeaponBody(body))
                continue;
            if (const auto p = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, body))
            {
                com += *p * masses[body];
                mass += masses[body];
            }
        }
        if (!(mass > 0.0))
            return;
        com /= mass;
        in.mVelocity = mSituationKnown || mSituationCom != JPH::RVec3::sZero()
            ? JPH::Vec3((com - mSituationCom) / dt) : JPH::Vec3::sZero();
        // A teleport or a first step: no velocity (command-aware so boosted
        // > 2000 u/s Fortify Speed running never zeroes situation velocity).
        const float askedSpeedNow
            = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        const float situationTeleportSpeed = std::max(2000.0f, askedSpeedNow * 2.5f);
        if (in.mVelocity.Length() > situationTeleportSpeed)
            in.mVelocity = JPH::Vec3::sZero();
        mSituationVelocity += (in.mVelocity - mSituationVelocity) * std::min(1.0f, dt / 0.03f);
        in.mVelocity = mSituationVelocity;
        mSituationCom = com;
        in.mCenterOfMass = com;
        in.mCommandVelocity = JPH::Vec3(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        in.mFacing = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
        const auto& position = getPtr().getRefData().getPosition().pos;
        in.mCapsule = JPH::RVec3(position[0], position[1], position[2]);
        in.mCapsuleFresh = capsuleFresh;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        in.mCapsuleOnGround = world->isOnGround(getPtr()) || world->isFlying(getPtr());
        in.mGravity = RagdollCore::UnitModel::GravityUnitsPerSecondSquared;
        in.mDt = dt;
        const SurfaceQuery query = mSurfaceQuery;
        mSituation = mSituationReader.read(in, [&query](const JPH::RVec3& from, float length)
            -> std::optional<RagdollCore::GroundHit> {
            const auto hit = query(from, -JPH::Vec3::sAxisZ(), length);
            if (!hit)
                return std::nullopt;
            return RagdollCore::GroundHit{ hit->first, hit->second };
        });
        mSituationKnown = true;
        updateBalanceBehaviours(dt);
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_SITUATION_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace && getPtr() == MWMechanics::getPlayer() && ++mSituationTraceStep % 30 == 0)
        {
            const auto& t = mSituation;
            Log(Debug::Info) << "RAGDOLL_SITUATION supported=" << t.mSupported << " margin=" << t.mCaptureMargin
                             << " slope=" << t.mSlopeDegrees << invertedSlopeSourceTag()
                             << " edge=" << t.mEdgeAhead << "@" << t.mEdgeDistance
                             << " drop=" << t.mEdgeDrop << " air=" << t.mAirborne << " t_air=" << t.mAirTime
                             << " touchdown=" << t.mTimeToTouchdown << "/" << t.mTouchdownSpeed
                             << " slip=" << t.mCapsuleSlip << " sliding=" << t.mCapsuleSliding
                             << " above=" << t.mBodyAboveGround << " rays=" << mSituationReader.raysCast();
        }
    }


        void PassiveRagdollEntry::footfallLibraryInput(RagdollCore::FootfallInput& input, const RagdollCore::RagdollPose& clipPose, float dt)
    {
        using Mode = RagdollCore::ActiveControllerMode;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        input.mDt = dt;
        // The library's own trace (landings, lifts, per-step feet with
        // pin and target heights) for the player: OPENMW_RAGDOLL_FOOTFALL_TRACE
        // ("npc": the NPCs' instead, RAMP-01; "all": both, MOVE-01 S1).
        if (footfallTraced())
        {
            input.mTrace = [id = getPtr().getCellRef().getRefId().toDebugString()](const std::string& line) {
                Log(Debug::Info) << line << " actor=" << id;
            };
            // Ground contact per foot this step, to time landings against
            // the swings in the lines that follow.
            if (mSupportEstimate)
                Log(Debug::Info) << "RAGDOLL_FOOTFALL_CONTACT left=" << mSupportEstimate->mLeftFootSupported
                                 << " right=" << mSupportEstimate->mRightFootSupported;
        }
        // The thrust's shift is the held root's (updateKinematicRoot).
        if (mRagdoll && mRagdoll->isRootKinematic())
        {
            input.mPlantedShift = mPlantedShift;
            input.mPlantedShiftVelocity = mPlantedShiftVelocity;
        }
        const bool actorOnGround = world->isOnGround(getPtr());
        mFootfallOffGroundTime = actorOnGround ? 0.0f : (mFootfallOffGroundTime + std::max(0.0f, dt));
        // Allow transient capsule bounce over bumpy hills (100 ms), downhill
        // stair nosings, and fast 40-49 deg stair/hill ramps (up to 420 ms while
        // walkable ground is still directly underneath and not plummeting off a
        // cliff) so Footfall does not wipe its alternating run cycle mid-staircase.
        float offGroundGrace = 0.10f;
        if (!actorOnGround && !mJumpAirborne && !(mJumpCommanded > 0.0f) && mSurfaceQuery)
        {
            const float horizSpeed
                = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
            const float graceProbeLen = 56.0f + std::clamp((horizSpeed - 220.0f) * 0.08f, 0.0f, 34.0f);
            const osg::Vec3f actorPos = getPtr().getRefData().getPosition().asVec3();
            const auto nearBelow = mSurfaceQuery(
                JPH::RVec3(actorPos.x(), actorPos.y(), actorPos.z() + 18.0), -JPH::Vec3::sAxisZ(), graceProbeLen);
            const float maxSafeFallSpeed = 260.0f + std::clamp((horizSpeed - 260.0f) * 0.45f, 0.0f, 320.0f);
            if (nearBelow && nearBelow->second.GetZ() >= 0.60f
                && mKinematicRootActualVerticalVelocity > -maxSafeFallSpeed)
                offGroundGrace = 0.42f;
        }
        const bool groundOkForFootfall
            = actorOnGround || (!mJumpAirborne && !(mJumpCommanded > 0.0f) && mFootfallOffGroundTime <= offGroundGrace);
        // Allow Footfall to re-engage immediately when touching down from a jump
        // (while mSoftRootJumpWindow's 0.15 s post-landing sustain still supports
        // the pelvis) instead of freezing catch/run-out steps for 150 ms.
        const bool landedFromJump = actorOnGround && !mJumpAirborne && mLandingTime > 0.0f
            && mSoftRootJumpWindow <= 0.20f && mKinematicRootActualVerticalVelocity <= 35.0f;
        const bool jumpBlocksFootfall = (mSoftRootJumpWindow > 0.0f || mJumpAirborne) && !landedFromJump;
        input.mEligible = footfallEnabled() && mLeftLeg && mRightLeg && mPelvisBodyIndex
            && mCurrentPhysicsPoseCaptured && mSurfaceQuery && mRagdoll->getSoftRoot().mEnabled
            && mRagdoll->isRootKinematic() && mControllerOutput
            && (mControllerOutput->mMode == Mode::Standing || mControllerOutput->mMode == Mode::Bracing)
            && !jumpBlocksFootfall && groundOkForFootfall
            && !world->isSwimming(getPtr()) && !world->isFlying(getPtr()) && dt > 0.0f && !rollOwnsLegs()
            && !mCalm.mLegsOnClip; // K2_CALM: a held NPC's legs follow the animation
        // Why the legs stopped stepping (MOVE-01 W0, the user's "stuck in
        // a frame": 13% of moving time with no foot pinned or swinging,
        // up to 13.7 s): each time eligibility flips, which terms fail.
        if (footfallTraced() && input.mEligible != mFootfallTracedEligible)
        {
            mFootfallTracedEligible = input.mEligible;
            Log(Debug::Info) << "RAGDOLL_FOOTFALL_ELIGIBLE on=" << input.mEligible
                             << " kin=" << mRagdoll->isRootKinematic()
                             << " mode=" << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                             << " jumpWindow=" << mSoftRootJumpWindow << " onGround=" << world->isOnGround(getPtr())
                             << " swim=" << world->isSwimming(getPtr()) << " fly=" << world->isFlying(getPtr())
                             << " roll=" << rollOwnsLegs() << " pose=" << mCurrentPhysicsPoseCaptured
                             << " actor=" << getPtr().getCellRef().getRefId().toDebugString();
        }
        if (!mPelvisBodyIndex || !mLeftLeg || !mRightLeg)
        {
            input.mEligible = false;
            return;
        }
        input.mPelvis = *mPelvisBodyIndex;
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        for (std::size_t side = 0; side < 2; ++side)
            input.mLegs[side] = RagdollCore::FootfallLeg{ legs[side]->mHip, legs[side]->mKnee, legs[side]->mFoot,
                mRagdoll->getHingeLegGeometry(legs[side]->mHip, legs[side]->mKnee, legs[side]->mFoot) };
        input.mSpine = mSpineBodyIndices;
        // Actively running uphill should stay tall and athletic so the
        // trailing stance leg can extend to push off the slope rather than
        // squatting 14 u down with a 28-deg stance knee cap (which made
        // uphill runners look crouched/kneeling on the incline).
        float uphillRunFade = 0.0f;
        if (mSlopeStance > 0.0f && !mSlopeDownhill.IsNearZero())
        {
            const JPH::Vec3 reqH(
                mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const float uphillSpd = std::max(0.0f, reqH.Dot((-mSlopeDownhill).Normalized()));
            uphillRunFade = std::clamp((uphillSpd - 70.0f) / 120.0f, 0.0f, 1.0f) * (1.0f - mHillClimbBlend);
        }
        const float slopeCrouch = mSlopeStance * slopeStanceSettings().mCrouch * (1.0f - 0.72f * uphillRunFade);
        const float slopeKnee = mSlopeStance * slopeStanceSettings().mCrouch * 2.0f * (1.0f - 0.88f * uphillRunFade);
        const float climbCrouch = 9.5f * mHillClimbBlend;
        const float climbKnee = 14.0f * mHillClimbBlend;
        const bool sneakingNow = !getPtr().isEmpty() && getPtr().getClass().isActor()
            && getPtr().getClass().getCreatureStats(getPtr()).getStance(MWMechanics::CreatureStats::Stance_Sneak);
        const float moveSpeed = std::max(
            std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
            std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY()));
        // Real physical stealth crouch (Stance_Sneak): vanilla's sneak clip already
        // drops the pelvis ~10 u and OPENMW_RAGDOLL_FOOTFALL_CROUCH_LEGS shortens
        // the planted legs to match it. Add a moderate extra athletic drop (+6 u idle,
        // +4 u sneak-walking -> ~15-17 u total depth, natural ~75-82 deg knee flex)
        // without crushing the pelvis into Jolt's 120 deg knee stop or retracting
        // foot targets above the floor (previously +30 u / 114 deg sank legs for 12 s).
        const float sneakWalkBlend = std::clamp((moveSpeed - 55.0f) / 70.0f, 0.0f, 1.0f);
        const float sneakDrop = sneakingNow ? (6.0f - 2.0f * sneakWalkBlend) : 0.0f;
        const float sneakKnee = 0.0f;
        const bool isPlayer = !getPtr().isEmpty() && getPtr() == MWMechanics::getPlayer();
        const bool foeDownedNow = mHscActive && hscFoeDowned();
        const float playerLookPitch = isPlayer ? getPtr().getRefData().getPosition().rot[0] : 0.0f;
        const float steepDownBlend = isPlayer ? std::clamp((playerLookPitch - 0.78f) / 0.17f, 0.0f, 1.0f) : 0.0f;
        const bool playerDownedBend = isPlayer && foeDownedNow && steepDownBlend > 0.0f;
        const float downedFlatFade = 1.0f - std::clamp(mSlopeStance, 0.0f, 1.0f);
        const float baseDownedCrouch = std::max(hscLowStance()[1] * 0.3f, foeDownedNow ? 16.0f : 0.0f);
        const float deepDownedCrouch = 32.0f + 14.0f * downedFlatFade;
        const float deepDownedKnee = 90.0f + 26.0f * downedFlatFade;
        const float playerDownedCrouch = baseDownedCrouch + (deepDownedCrouch - baseDownedCrouch) * steepDownBlend;
        const float playerDownedKnee = hscLowStance()[1] + (deepDownedKnee - hscLowStance()[1]) * steepDownBlend;
        const float hscCrouch = mHscActive
            ? mHscLow * (playerDownedBend ? playerDownedCrouch : baseDownedCrouch)
            : 0.0f;
        const float hscKnee = mHscActive ? mHscLow * (playerDownedBend ? playerDownedKnee : hscLowStance()[1]) : 0.0f;
        float combatCrouch = hscCrouch;
        float combatKnee = hscKnee;
        // Balance V3 stage 6 (0:42: he stood square and tall,
        // straight-legged): a fighting NPC stands bladed (the stance spots
        // Footfall's settle aims at, as the controller's repair does),
        // knees bent and the weight a little lower.
        // Fade combat stance crouch/knee out cleanly when transitioning
        // from combat shuffle (<= 80 u/s) into a run/sprint (>= 180 u/s)
        // so sprinting guards never stack fight crouch on top of run crouch
        // and splay off the floor (planted=0).
        // Athletic battle stance: grounded bladed feet, bent knees, and slightly
        // lowered center of mass for both fighting NPCs and the armed melee player
        // (independent of whether BAL3 Stage 6 full-carry is active), fading cleanly
        // into normal running gait at sprint speed (80..180 u/s).
        const float stanceBlend = std::clamp(1.0f - (moveSpeed - 115.0f) / 100.0f, 0.0f, 1.0f);
        const bool armedMelee = !getPtr().isEmpty() && getPtr().getClass().isActor()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
            && !rangedWeaponDrawn();
        const bool npcFighting = balanceV6Fighting()
            || (armedMelee && !isPlayer
                && getPtr().getClass().getCreatureStats(getPtr()).getAiSequence().isInCombat());
        if (npcFighting)
        {
            const auto& s = mBal3.settings();
            const float fightCrouch = std::max(s.mFightCrouch, fightStance()[2]);
            const float fightKnee = std::max(s.mFightKnee, fightStance()[3]);
            const float bladeW = std::max(s.mBladeWidth, 29.0f);
            const float bladeL = std::max(s.mBladeLength, 32.0f);
            combatCrouch = std::max(combatCrouch, fightCrouch * stanceBlend);
            combatKnee = std::max(combatKnee, fightKnee * stanceBlend);
            input.mStanceShape = std::array<float, 2>{ 0.5f * bladeW, 0.5f * bladeL };
        }
        else if (armedMelee && isPlayer)
        {
            // Player melee combat readiness: coiled knees, subtle hip drop, and
            // grounded bladed foot stance while standing/shuffling; fades out at a run.
            combatCrouch = std::max(combatCrouch, fightStance()[4] * stanceBlend);
            combatKnee = std::max(combatKnee, fightStance()[5] * stanceBlend);
            input.mStanceShape = std::array<float, 2>{ 13.5f, 14.5f };
        }
        // Pre-jump knee coil synced directly from CharacterController's JumpChargeController
        // while the player holds Jump to charge a high-Acrobatics / Jump-spell leap.
        float jumpCoilCrouch = 0.0f;
        float jumpCoilKnee = 0.0f;
        if (isPlayer && mPowered && !mSituation.mAirborne && !sneakingNow && getPtr().getClass().isNpc())
        {
            const float coil = std::clamp(mJumpChargeCoil, 0.0f, 1.0f);
            if (coil > 0.01f)
            {
                // Law of Cosines: ~68 deg knee bend shortens a ~69 u leg by ~12-14 u,
                // matching the pelvis drop so the legs physically squat into the coil.
                jumpCoilCrouch = 14.0f * coil;
                jumpCoilKnee = 68.0f * coil;
                if (!input.mStanceShape.has_value())
                    input.mStanceShape = std::array<float, 2>{ 12.5f * coil, 13.5f * coil };
            }
        }
        if (sneakingNow)
        {
            // Shoulder-width athletic crouch base (no 32 u sumo waddle) while keeping
            // solid lateral & front-back support for quiet stealth turns and punches.
            input.mStanceShape = std::array<float, 2>{ 11.0f, 10.0f };
        }
        // Coordinated physical pelvis dip and athletic knee flex during stationary
        // duck-slip weaves so armed and unarmed fighters alike physically duck under
        // high horizontal swings without stiff standing legs fighting the soft root.
        float duckCrouch = 0.0f;
        float duckKnee = 0.0f;
        if (mDuckSlipTimer > 0.0f && mDuckSlipDuration > 1e-3f)
        {
            const float u = 1.0f - std::clamp(mDuckSlipTimer / mDuckSlipDuration, 0.0f, 1.0f);
            const float s = std::sin(osg::PIf * u);
            duckCrouch = 18.0f * s;
            duckKnee = 48.0f * s;
        }
        // The overlay clip's hips going down (a guard's sway, a cut's sit into the step): the knees take it.
        if (!sneakingNow && !mSituation.mAirborne)
        {
            duckCrouch += mCombatHips.mDrop;
            duckKnee += 2.7f * mCombatHips.mDrop;
        }
        const float crouchCap = (sneakingNow
            ? (foeDownedNow ? 18.0f : 12.0f)
            : ((playerDownedBend ? std::max(playerDownedCrouch, 26.0f) : (foeDownedNow ? 26.0f : 22.0f))
                + 6.5f * mHillClimbBlend))
            + std::min(duckCrouch, 18.0f);
        const float kneeCap = sneakingNow && !(duckKnee > 0.0f)
            ? 86.0f
            : (playerDownedBend ? std::max(playerDownedKnee, 72.0f) : 72.0f) + std::min(0.5f * duckKnee, 24.0f);
        const float baseCrouch = sneakingNow ? std::max(hscCrouch, sneakDrop) : combatCrouch;
        const float baseKnee = sneakingNow ? std::max(hscKnee, sneakKnee) : combatKnee;
        input.mExtraCrouch = std::min(
            baseCrouch + mLandingCrouch + jumpCoilCrouch + duckCrouch + std::max(slopeCrouch, climbCrouch), crouchCap);
        input.mExtraKnee = std::min(
            baseKnee + jumpCoilKnee + duckKnee + std::max(mLandingCrouch * 2.0f + slopeKnee, climbKnee), kneeCap);
        input.mChestCarried = mChestCarried;
        input.mPhysicsPose = &mCurrentPhysicsPose;
        input.mClipPose = &clipPose;
        // The model frame, bit for bit the ragdoll's own. A rotation rebuilt
        // through getModelRotation is renormalised and a scale read off a
        // rotated unit vector rounds: the suspected source of the one lift
        // that split in the shadow run (course long, step 2805).
        input.mFrame.mReferencePosition = mRagdoll->getReferencePosition();
        input.mFrame.mInverseReferenceRotation = mRagdoll->getInverseReferenceRotation();
        input.mFrame.mInverseUniformScale = mRagdoll->getInverseUniformScale();
        if (mSurfaceQuery)
        {
            const SurfaceQuery query = mSurfaceQuery;
            // K2_GROUND_FOLLOW (registry): the ray reaches further down by
            // how far the physical pelvis hangs under the clip's, and by
            // how far the capsule comes down in a step's time.
            // K2_GROUND_FOLLOW, settled (was a switch, "60,10,0.4").
            static constexpr std::array<float, 3> follow{ 60.0f, 10.0f, 0.4f };
            float reach = 70.0f;
            mPelvisSag = 0.0f;
            {
                const auto wanted = mRagdoll->getWorldBodyPosition(clipPose, *mPelvisBodyIndex);
                const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
                // Not the drop the legs themselves ask for (crouch, descent).
                if (wanted && pelvis)
                {
                    mPelvisSag = static_cast<float>(wanted->GetZ() - pelvis->GetZ()) - footfallRootDrop();
                    mPelvisOffX = static_cast<float>(pelvis->GetX() - wanted->GetX());
                    mPelvisOffY = static_cast<float>(pelvis->GetY() - wanted->GetY());
                    mPelvisOff = static_cast<float>(
                        std::hypot(wanted->GetX() - pelvis->GetX(), wanted->GetY() - pelvis->GetY()));
                }
            }
            reach += std::clamp(std::max(mPelvisSag - follow[1], 0.0f)
                    + std::max(-mKinematicRootActualVerticalVelocity, 0.0f) * follow[2],
                0.0f, follow[0]);
            // Extend upward ray origin and steep-normal acceptance when running
            // uphill so fast strides onto 40-58 deg mountainsides never start their
            // probe underground (reference + 30) or reject >45.5 deg rock faces.
            float uphillSpeed = 0.0f;
            if (mSituationKnown && mSituation.mSlopeDegrees > 12.0f && mSituation.mDownhill.LengthSq() > 1e-4f)
            {
                const JPH::Vec3 reqH(
                    mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
                uphillSpeed = std::max(0.0f, reqH.Dot(-mSituation.mDownhill.Normalized()));
            }
            // Start ground probes 42 u above foot/actor reference so running from
            // flat ground into the base of a 43-49 deg staircase detects step 1-2
            // instead of firing underground, and accept walkable stair/ramp normals
            // down to 0.60 (~53 deg) going UP, DOWN, or standing still.
            const float uphillProbeUp
                = std::clamp(0.14f * uphillSpeed + 52.0f * mHillClimbBlend, 0.0f, 96.0f);
            const float probeReach = reach + 12.0f + uphillProbeUp;
            const double probeUpOffset = 42.0 + static_cast<double>(uphillProbeUp);
            const float minSlopeNormalZ = (uphillSpeed > 25.0f || mHillClimbBlend > 0.05f) ? 0.45f : 0.60f;
            mGroundReach = probeReach;
            mGroundProbeCache.mValid = false;
            GroundProbeCache* cache = &mGroundProbeCache;
            auto probeCached = [query, cache, probeReach, probeUpOffset](
                                   const JPH::RVec3& point, double reference)
                -> const std::optional<std::pair<JPH::RVec3, JPH::Vec3>>& {
                const double x = static_cast<double>(point.GetX());
                const double y = static_cast<double>(point.GetY());
                if (!cache->mValid || cache->mX != x || cache->mY != y || cache->mRef != reference)
                {
                    cache->mX = x;
                    cache->mY = y;
                    cache->mRef = reference;
                    cache->mHit = query(JPH::RVec3(x, y, reference + probeUpOffset), -JPH::Vec3::sAxisZ(), probeReach);
                    cache->mValid = true;
                }
                return cache->mHit;
            };
            input.mGround = [probeCached, minSlopeNormalZ](
                                const JPH::RVec3& point, double reference) -> std::optional<double> {
                const auto& hit = probeCached(point, reference);
                if (!hit || hit->second.GetZ() < minSlopeNormalZ)
                    return std::nullopt;
                return hit->first.GetZ();
            };
            // The same probe's surface normal (WALK-02 slopes), reusing the cached hit above.
            input.mGroundNormal = [probeCached, minSlopeNormalZ](
                                      const JPH::RVec3& point, double reference) -> std::optional<JPH::Vec3> {
                const auto& hit = probeCached(point, reference);
                if (!hit || hit->second.GetZ() < minSlopeNormalZ)
                    return std::nullopt;
                return hit->second;
            };
        }
        input.mActorZ = getPtr().getRefData().getPosition().pos[2];
        input.mYaw = getPtr().getRefData().getPosition().rot[2];
        input.mCommandVelocity = gaitCommandVelocity();
        input.mArmed = getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon;
        input.mSneaking = getPtr().getClass().getCreatureStats(getPtr()).getStance(MWMechanics::CreatureStats::Stance_Sneak);
        const auto& table = footfallGaitTable();
        input.mGaitTable = table ? &*table : nullptr;
        input.mLoadPolicyActive = updateScopedRecovery(dt);
        // A stop asked for: the landing goes where the pelvis comes to rest
        // (FOOTFALL_STOP_LEAD, ported from the retired adapter).
        input.mStopping = mStopAbsorbOpen && (mStopBraking || stopAsked());
        // Each foot's ground contact (FOOTFALL_CONTACT_LAND lands a swing on it).
        if (mSupportEstimate)
            input.mFootContact = std::array<bool, 2>{ mSupportEstimate->mLeftFootSupported,
                mSupportEstimate->mRightFootSupported };
        // Stagger steps clear the floor (Codex round 4 game candidate,
        // analysis-artifacts/codex-reactions-2026-10-05/PORT-STAGGER.md):
        // during a hit's scoped recovery episode a swing lifts at least
        // OPENMW_RAGDOLL_STAGGER_STEP_LIFT units (0 = off, the default;
        // Codex's recipe 12). Swung low, a stagger foot glided instead of
        // stepping (user 10-05: "more stepping").
        static const auto staggerLift_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STAGGER_STEP_LIFT", 0.0f); });
        static const auto& staggerLift = staggerLift_tuned.get();
        input.mMinimumSwingLift = input.mLoadPolicyActive && staggerLift > 0.0f ? staggerLift : 0.0f;
        // STEP-01 S3: a stagger plan's swings clear the floor.
        if (const auto& step = step01Settings(); step.mChain && mStaggerPosture.active())
            input.mMinimumSwingLift = std::max(input.mMinimumSwingLift, std::min(step.mLift, 20.0f));
    }


    // Shadow mode 2: the library's leg springs, applied over the adapter's
    // (which ran first on its own copy of the pose).
        void PassiveRagdollEntry::applyFootfallLibrarySprings()
    {
        if (!mRagdoll || !mRuntimeProfile)
            return;
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (mFootfallLibraryOutput.mSpringsChanged[side])
                mFootfallLibrarySprings[side] = mFootfallLibraryOutput.mSprings[side];
            const auto& springs = mFootfallLibrarySprings[side];
            // Off the profile's springs: applied every step (other drives
            // set the leg motors too).
            float elemFreq = 1.0f;
            float elemDamp = 1.0f;
            elementalSpringScales(elemFreq, elemDamp);
            const bool elemActive = std::abs(elemFreq - 1.0f) > 0.02f || std::abs(elemDamp - 1.0f) > 0.02f;
            const bool scaled = elemActive || std::abs(springs.mStiffness - 1.0f) > 1e-4f
                || std::abs(springs.mDamping - 1.0f) > 1e-4f || std::abs(springs.mKneeGive - 1.0f) > 1e-4f;
            if (!mFootfallLibraryOutput.mSpringsChanged[side] && !scaled)
                continue;
            const auto& leg = side == 0 ? mLeftLeg : mRightLeg;
            if (!leg)
                continue;
            for (const std::size_t body : { leg->mHip, leg->mKnee })
                if (body < mRuntimeProfile->mBodies.size() && mRuntimeProfile->mBodies[body].mConstraint)
                {
                    const auto& motor = mRuntimeProfile->mBodies[body].mConstraint->mMotor;
                    const float give = body == leg->mKnee ? springs.mKneeGive : 1.0f;
                    mRagdoll->setMotorSpring(body,
                        std::max(0.5f, motor.mFrequency * springs.mStiffness * give * elemFreq),
                        std::max(0.1f, motor.mDamping * springs.mDamping * elemDamp));
                }
        }
        const float sb = std::clamp(mFootfallLibraryOutput.mFastSprintBlend, 0.0f, 1.0f);
        if (sb > 0.0f || mFastSprintLimitsModified)
        {
            const bool canScaleTorque = mReactionMotorLimits.empty();
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& leg = side == 0 ? mLeftLeg : mRightLeg;
                if (!leg)
                    continue;
                // A roll or tuck holds the hips open (falls.cpp): they are its to close.
                const bool tuckOwnsHips = mDeepFlexionThighsOpen || !mDeepFlexionCloseLimits.empty();
                if (!tuckOwnsHips && leg->mHip < mRuntimeProfile->mBodies.size()
                    && mRuntimeProfile->mBodies[leg->mHip].mConstraint)
                {
                    const auto& c = *mRuntimeProfile->mBodies[leg->mHip].mConstraint;
                    const float planeCone = RagdollCore::fastSprintHipPlaneCone(
                        c.mPlaneHalfConeAngle, mFootfallLibraryOutput.mThighForwardRad[side], sb);
                    mRagdoll->setSwingTwistJointLimits(
                        leg->mHip, c.mNormalHalfConeAngle, planeCone, c.mTwistMinAngle, c.mTwistMaxAngle);
                }
                if (canScaleTorque)
                {
                    const float torqueScale = sb > 0.0f ? mFootfallLibraryOutput.mFastSprintTorqueScale[side] : 1.0f;
                    for (const std::size_t body : { leg->mHip, leg->mKnee })
                    {
                        if (body >= mRuntimeProfile->mBodies.size() || !mRuntimeProfile->mBodies[body].mConstraint)
                            continue;
                        const auto& c = *mRuntimeProfile->mBodies[body].mConstraint;
                        const float limit = c.mMotor.mMaximumTorque * torqueScale;
                        if (c.mType == RagdollCore::ConstraintType::Hinge)
                            mRagdoll->setMotorTorqueLimits(
                                body, JPH::Vec3(-limit, 0.0f, 0.0f), JPH::Vec3(limit, 0.0f, 0.0f));
                        else
                            mRagdoll->setMotorTorqueLimits(
                                body, JPH::Vec3(-limit, -limit, -limit), JPH::Vec3(limit, limit, limit));
                    }
                }
            }
            mFastSprintLimitsModified = sb > 0.0f;
        }
    }


    // MOVE-01 S3 (docs/ragdoll/designs/MOVE-01-movement-and-combat-controller.md):
    // on a step no balance behaviour owns, the step planner aims each
    // swing's landing from the whole body's momentum about the physical
    // stance foot (ALIP), through Footfall's command; Footfall still times
    // the steps. Offline (StrideSim) it walks and strafes without falls or
    // crossings; whether it walks better is the game's to show.
    // OPENMW_RAGDOLL_STRIDE_PLANNER = "on, reach u, minimum width u"
    // (on 0 = off).
        auto PassiveRagdollEntry::stridePlannerSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.0f, 70.0f, 4.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STRIDE_PLANNER", v);
            return v;
        });
        return value_tuned.get();
    }

    // The step planner's aim (off in play: STRIDE_PLANNER 0).
        auto PassiveRagdollEntry::strideAimInput(const RagdollCore::FootfallInput& input) const -> RagdollCore::StrideAimInput
    {
        RagdollCore::StrideAimInput in;
        in.mSettings = stridePlannerSettings();
        in.mEligible = input.mEligible && mFootfallLibrary && mRagdoll && mLeftLeg && mRightLeg;
        in.mStepOwned = mStepArbiter.owner().has_value();
        in.mYaw = input.mYaw;
        in.mCommandVelocity = input.mCommandVelocity;
        if (!(in.mSettings[0] > 0.0f) || !in.mEligible || in.mStepOwned || in.mCommandVelocity.Length() < 15.0f)
            return in;
        RagdollCore::RagdollMomentum momentum;
        if (mRagdoll->captureMomentum(momentum))
            in.mMomentum = momentum;
        in.mFeet = mFootfallLibrary->feet();
        in.mFootWorld[0] = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
        in.mFootWorld[1] = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
        return in;
    }


    // The legs lead.
        auto PassiveRagdollEntry::strideLeadSettings() -> const RagdollCore::StrideLeadSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StrideLeadSettings>([] {
            RagdollCore::StrideLeadSettings s;
            s.mLead = legsLeadSettings();
            s.mGrip = legsLeadGripSettings();
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_STRIDE_GRIP");
            s.mPlantedGrip = text && std::atoi(text) != 0;
            s.mDodgeTime = dodgeSettings()[4];
            // R3 Movement (11-25, ragdollcore stride.hpp mCapBand).
            s.mCapBand = std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_LEGS_LEAD_BAND", 0.1f), 0.0f, 0.9f);
            s.mVerticalBand
                = std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_LEGS_LEAD_VERTICAL_BAND", 0.6f), 0.0f, 4.0f);
            return s;
        });
        return value_tuned.get();
    }

    // Guard-movement fix, cause 3: OPENMW_RAGDOLL_LEGS_LEAD_COMBAT (ragdollcore
    // stride.hpp LegsLeadCombatSettings; unset = as before). 11-25 review:
    // guards' legs lead was on for 0.13 s at a time (132 spells, 70 under
    // the 0.1 s debounce), so in fights the capsule led and the body glided.
        auto PassiveRagdollEntry::legsLeadCombatSettings() -> const RagdollCore::LegsLeadCombatSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::LegsLeadCombatSettings>([] {
            return RagdollCore::parseLegsLeadCombat(RagdollCore::tuningText("OPENMW_RAGDOLL_LEGS_LEAD_COMBAT"));
        });
        return value_tuned.get();
    }

    // A fighting NPC (not the player, its AI in combat).
        auto PassiveRagdollEntry::fightingNpcNow() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || ptr == MWMechanics::getPlayer())
            return false;
        return ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat();
    }

        auto PassiveRagdollEntry::legsLeadCombatApplies() const -> bool
    {
        return legsLeadCombatSettings().mOn && fightingNpcNow();
    }

    // LEGS_LEAD_COMBAT: the slope under the gentler standing foot (the
    // situation's own slope is the steeper one); the body's if none stands.
        auto PassiveRagdollEntry::gentlerFootSlope() const -> float
    {
        float slope = -1.0f;
        for (const auto& f : mSituation.mFeet)
            if (f.mGround && f.mClearance < 12.0f)
                slope = slope < 0.0f ? f.mSlopeDegrees : std::min(slope, f.mSlopeDegrees);
        return slope < 0.0f ? mSituation.mSlopeDegrees : slope;
    }

    // legStepSettings() with LEGS_LEAD_COMBAT's speed cap.
        auto PassiveRagdollEntry::combatLegStepSettings() -> const RagdollCore::LegStepSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::LegStepSettings>([] {
            RagdollCore::LegStepSettings s = legStepSettings();
            s.mLead = RagdollCore::combatStrideLead(s.mLead, legsLeadCombatSettings());
            return s;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::strideLeadInput(
        const RagdollCore::FootfallInput& input, RagdollCore::RagdollTelemetry& telemetry) const -> RagdollCore::StrideLeadInput
    {
        RagdollCore::StrideLeadInput in;
        in.mEligible = input.mEligible;
        in.mDodging = mDodgeTime > 0.0f && mDodgeLength > 0.0f;
        // LEGS_LEAD_COMBAT: a fighting NPC's gate takes a touch (root
        // strength down to the floor), steeper ground and more vertical
        // bob; a stagger plan, hit stun, a jump and the air still close it.
        const bool combat = legsLeadCombatApplies();
        const auto& lc = legsLeadCombatSettings();
        const float strengthLine = combat ? lc.mStrengthFloor : 0.98f;
        const float slopeLine = combat ? lc.mSlope : 10.0f;
        const float verticalLine = combat ? lc.mVertical : 25.0f;
        // The first reason the gate is shut (logging only: PLAY_METRICS lead_shut).
        const char* shut = nullptr;
        // Balance V3 stage 6 (root-causes part 2 section 6; 1:43.7: six
        // lead flips in 0.13 s as a lunge began, the drive handed between
        // the root and the feet): the legs always carry the body. Only a
        // fall, a jump or a slope shuts the gate; a touch, a stagger plan,
        // its after-plan wait, hit stun, a running reaction and the air
        // keep the lead on with its push held; no speed tests
        // (stepStrideLead mAlways).
        const bool v6 = balanceV6Footwork();
        const bool fullPhys = fullPhysicalEnabled();
        bool pushHeld = false;
        if (v6)
        {
            using Mode = RagdollCore::ActiveControllerMode;
            if (!mControllerOutput || !mControllerInput || !mRagdoll || !mLeftLeg || !mRightLeg)
                shut = "rig";
            else if (mControllerOutput->mMode != Mode::Standing && mControllerOutput->mMode != Mode::Bracing
                && mControllerOutput->mMode != Mode::Stumbling)
                shut = mControllerOutput->mMode == Mode::Falling ? "falling" : "down";
            else if (mJumpAirborne || mJumpCommanded > 0.0f || mSoftRootJumpWindow > 0.0f)
                shut = "jump";
            else if (mSituationKnown && !mSituation.mAirborne
                && (mSituation.mCapsuleSliding
                    || gentlerFootSlope() > (fullPhys ? (mLegsLeading ? 50.5f : 48.0f) : 10.0f)))
                shut = "slope";
            else if (fullPhys ? (mHillClimbBlend > 0.25f || (mSlopeStance > 0.92f && gentlerFootSlope() > 48.0f))
                              : (mSlopeStance > (mLegsLeading ? 0.32f : 0.25f)))
                shut = "slope_stance";
            // Hold leg propulsion while an active hit/balance reaction runs
            // so the push never fights the balance capture step.
            const float askedSpeed
                = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            const bool asked = askedSpeed >= 15.0f;
            // BAL3_EPISODE_GATE push (film of 20 Dec 14:06: an enemy asking 260 u/s crept at 30-100
            // on catch steps, his push held for each reaction's 1.5 s): an NPC's own reaction, begun
            // by no blow while he asks to move, keeps the push.
            const bool ownReaction = RagdollCore::balanceV3EpisodePushOn(RagdollCore::balanceV3EpisodeGate(),
                !getPtr().isEmpty() && getPtr() == MWMechanics::getPlayer(), mBal3Struck, askedSpeed);
            pushHeld = mSoftRootToppled || mStaggerPosture.active() || mHitStun.active()
                || (mBal3Reaction.running() && (fullPhys || !asked) && !ownReaction) || !mSituationKnown
                || mSituation.mAirborne;
        }
        else if (!mControllerOutput || !mControllerInput || !mRagdoll || !mLeftLeg || !mRightLeg)
            shut = "rig";
        else if (mControllerOutput->mMode != RagdollCore::ActiveControllerMode::Standing
            && !(combat && lc.mBracing && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing))
        {
            using Mode = RagdollCore::ActiveControllerMode;
            const Mode mode = mControllerOutput->mMode;
            shut = mode == Mode::Bracing  ? "bracing"
                : mode == Mode::Stumbling ? "stumbling"
                : mode == Mode::Falling   ? "falling"
                                          : "down";
        }
        else if (mJumpAirborne)
            shut = "jump";
        else if (mSoftRootStrength < strengthLine)
            shut = "strength";
        else if (mStaggerPosture.active())
            shut = "stagger";
        // LEGS_LEAD_COMBAT after-plan: not while the body is still settling.
        else if (combat && lc.mAfterPlan > 0.0f && mStaggerSincePlan < lc.mAfterPlan)
            shut = "after_plan";
        else if (mHitStun.active())
            shut = "stun";
        else if (!mSituationKnown || mSituation.mAirborne)
            shut = "air";
        // Not on uneven ground: the push is horizontal and
        // friction-capped (11-01: the ship ramp).
        else if ((combat ? gentlerFootSlope() : mSituation.mSlopeDegrees) > slopeLine)
            shut = "slope";
        else if (mSlopeStance > 0.0f)
            shut = "slope_stance";
        // R3 Movement (11-25, ragdollcore stride.hpp mVerticalBand).
        else if (RagdollCore::strideLeadVerticalClosed(mKinematicRootActualVerticalVelocity, mLegsLeading,
                     verticalLine, strideLeadSettings().mVerticalBand))
            shut = "vertical";
        else if (leadGroundUneven())
            shut = "uneven";
        else if (!input.mEligible)
            shut = "eligible";
        mLeadShutReason = shut;
        const bool closed = shut != nullptr && std::string_view(shut) != "eligible";
        in.mGateOpen = !closed;
        in.mAlways = v6;
        in.mPushHeld = pushHeld || !input.mEligible;
        in.mFullPhysical = fullPhys;
        // NPCs only (capture 12-04 15:27, the fighter's lean): the
        // player's own acceleration under his keys stays as it is.
        // OPENMW_RAGDOLL_PUSH_TAPER "start,end,floor,player" (council of 18 Dec, the body pushed
        // ahead of its feet): the taper's numbers, and 1 = the player's push tapers too.
        static const auto taper_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 24.0f, 44.0f, 0.55f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_PUSH_TAPER", v);
            return v;
        });
        const auto& taper = taper_tuned.get();
        in.mLeadTaper = fullPhys && (getPtr() != MWMechanics::getPlayer() || taper[3] > 0.5f);
        in.mLeadTaperShape = { taper[0], taper[1], taper[2] };
        // OPENMW_RAGDOLL_NPC_LEG_DRIVE "friction share,damping" (council of 18 Dec): an NPC's leg
        // push in full physical mode, in place of the mode's floors 1.45 and 20. 0 = the floors.
        static const auto drive_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_NPC_LEG_DRIVE", v);
            return v;
        });
        if (getPtr() != MWMechanics::getPlayer())
            in.mDriveOverride = drive_tuned.get();
        if (closed)
            return in;
        in.mDodgeDirection = mDodgeDirection;
        in.mDodgeLength = mDodgeLength;
        in.mRequest = mRawTargetHorizontalVelocity + effectiveFootworkVelocity(mRawTargetHorizontalVelocity);
        in.mBodyVelocity = mControllerInput->mCenterOfMassVelocity;
        in.mCenterOfMass = { static_cast<float>(mSituationCom.GetX()), static_cast<float>(mSituationCom.GetY()) };
        const std::array<std::size_t, 2> footBodies{ mLeftLeg->mFoot, mRightLeg->mFoot };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const bool supported = mSupportEstimate
                && (side == 0 ? mSupportEstimate->mLeftFootSupported : mSupportEstimate->mRightFootSupported);
            if (supported && footfallPinnedAt(side))
                if (const auto foot = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, footBodies[side]))
                    in.mPlantedFeet[side]
                        = RagdollCore::BalanceVec2{ static_cast<float>(foot->GetX()), static_cast<float>(foot->GetY()) };
        }
        for (const auto& contact : mObservedGroundContacts)
            for (std::size_t side = 0; side < 2; ++side)
                if (contact.mBodyIndex == footBodies[side] && contact.mNormalImpulse && input.mDt > 0.0f)
                    in.mContacts.push_back(
                        { side, *contact.mNormalImpulse * contact.mNormal.GetZ() / input.mDt, contact.mFriction });
        const auto& s = legsLeadSettings();
        if ((s[0] > 0.0f || in.mDodging) && input.mEligible)
        {
            in.mTelemetry = mRagdoll->captureTelemetry(telemetry);
            in.mTotalMass = telemetry.mTotalMass;
        }
        return in;
    }

    // The push on the upper body by mass (it translates, not tips), the
    // reaction on the planted feet.
        void PassiveRagdollEntry::applyStrideLeadForce(const RagdollCore::StanceForceOutput& force,
        const RagdollCore::RagdollTelemetry& telemetry,
        const std::array<std::optional<RagdollCore::BalanceVec2>, 2>& planted)
    {
        std::vector<bool> leg(telemetry.mBodies.size(), false);
        for (const auto* chain : { &*mLeftLeg, &*mRightLeg })
            for (const std::size_t body : { chain->mHip, chain->mKnee, chain->mFoot })
                if (body < leg.size())
                    leg[body] = true;
        float upperMass = 0.0f;
        for (std::size_t i = 0; i < telemetry.mBodies.size(); ++i)
            if (!leg[i] && !isDetachedWeaponBody(i))
                upperMass += telemetry.mBodies[i].mMass;
        if (!(upperMass > 0.0f))
            return;
        // Pure horizontal Newton's-3rd-law leg push pair (zero vertical
        // lift so sprinting push-off never bounces the torso into false
        // ledge hops). Scale drive slightly up when sprinting or carrying
        // armor weight so legs drive hard forward instead of trailing behind.
        float driveBoost = 1.0f;
        if (!getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const float enc = getPtr().getClass().getEncumbrance(getPtr());
            const float encShare = std::clamp(enc / 120.0f, 0.0f, 1.0f);
            const float reqSpeed = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            const float bodySpeed = mControllerInput
                ? std::hypot(mControllerInput->mCenterOfMassVelocity.GetX(), mControllerInput->mCenterOfMassVelocity.GetY())
                : reqSpeed;
            const float sprintShare = std::clamp((std::min(reqSpeed, bodySpeed) - 160.0f) / 160.0f, 0.0f, 1.0f);
            driveBoost = 1.0f + 0.14f * sprintShare + 0.10f * encShare * sprintShare;
        }
        const JPH::Vec3 totalBodyForce(
            force.mBodyForce.mX * driveBoost, force.mBodyForce.mY * driveBoost, 0.0f);
        if (telemetry.mTotalMass > 0.0f)
            mLastStrideLeadAccel = totalBodyForce / telemetry.mTotalMass;
        float yaw = 0.0f;
        if (!getPtr().isEmpty())
            yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 fwdDir(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 fwdForce = fwdDir * totalBodyForce.Dot(fwdDir);
        const JPH::Vec3 latForce = totalBodyForce - fwdForce;
        const bool hasPelvisUpper = mPelvisBodyIndex && *mPelvisBodyIndex < telemetry.mBodies.size()
            && !leg[*mPelvisBodyIndex] && !isDetachedWeaponBody(*mPelvisBodyIndex);
        const float pelvisMassShare
            = hasPelvisUpper ? (telemetry.mBodies[*mPelvisBodyIndex].mMass / upperMass) : 0.0f;
        for (std::size_t i = 0; i < telemetry.mBodies.size(); ++i)
            if (!leg[i] && !isDetachedWeaponBody(i))
            {
                const float massShare = telemetry.mBodies[i].mMass / upperMass;
                // Route ~45% of forward and 50% of lateral upper-torso propulsion
                // down to the pelvis (hips) while preserving exact total force
                // conservation so sprinting & strafing drive from the hips instead
                // of pitching or banking the upper trunk over the planted feet.
                const float fwdShare = hasPelvisUpper
                    ? ((i == *mPelvisBodyIndex) ? (pelvisMassShare + 0.45f * (1.0f - pelvisMassShare))
                                                : (0.55f * massShare))
                    : massShare;
                const float latShare = hasPelvisUpper
                    ? ((i == *mPelvisBodyIndex) ? (pelvisMassShare + 0.50f * (1.0f - pelvisMassShare))
                                                : (0.50f * massShare))
                    : massShare;
                mRagdoll->applyExternalBodyWrench(
                    i, fwdForce * fwdShare + latForce * latShare, JPH::Vec3::sZero());
            }
        const std::array<std::size_t, 2> footBodies{ mLeftLeg->mFoot, mRightLeg->mFoot };
        for (std::size_t side = 0; side < 2; ++side)
            if (planted[side])
                mRagdoll->applyExternalBodyWrench(footBodies[side],
                    JPH::Vec3(force.mFootForce[side].mX * driveBoost, force.mFootForce[side].mY * driveBoost, 0.0f),
                    JPH::Vec3::sZero());
    }

    // The legs' lead ran (RagdollCore::stepLegs): its state and its push.
        void PassiveRagdollEntry::legsLeadDecided(const RagdollCore::StrideLeadResult& r, const RagdollCore::StrideLeadInput& in,
        const RagdollCore::StrideLeadState& state, const RagdollCore::RagdollTelemetry& telemetry)
    {
        mLegsLeading = state.mLeading;
        mLegsPushing = r.mLeading && in.mGateOpen && !in.mPushHeld;
        mLegsCruising = state.mCruising;
        mLegsLeadSteps = state.mSteps;
        if (r.mChanged)
            Log(Debug::Info) << "RAGDOLL_LEGS_LEAD actor=" << getPtr().getCellRef().getRefId()
                             << " on=" << (r.mLeading ? 1 : 0);
        if (r.mForce)
            applyStrideLeadForce(*r.mForce, telemetry, in.mPlantedFeet);
        // Stage 6: the legs carry the body only once it keeps up (within
        // 30% of the request, kept to 50%, or slower than 30 u/s with nothing asked)
        // and its push is not held; until then the root's horizontal
        // share and lead stay as at stage 4 (root.inl rootStrengthInput,
        // stepCapsuleFollowRoot). fight-s6dbg: with the root's share at 0
        // all the time the stance force alone (capped ~280 u/s^2) moved a
        // guard asked for 164-376 u/s at 20-60 u/s, and it never closed in.
        if (in.mAlways)
        {
            if (in.mFullPhysical)
            {
                // Full physical mode: whenever at least one foot is planted
                // and driving, the legs carry 100% of horizontal propulsion
                // so the soft root never falls back to external pelvis tow.
                mLegs6Carry = r.mLeading && in.mGateOpen && !in.mPushHeld
                    && (in.mPlantedFeet[0].has_value() || in.mPlantedFeet[1].has_value());
            }
            else
            {
                const float asked = JPH::Vec3(in.mRequest.GetX(), in.mRequest.GetY(), 0.0f).Length();
                const JPH::Vec3 body(in.mBodyVelocity.GetX(), in.mBodyVelocity.GetY(), 0.0f);
                const float off = (JPH::Vec3(in.mRequest.GetX(), in.mRequest.GetY(), 0.0f) - body).Length();
                mLegs6Carry = r.mLeading && in.mGateOpen && !in.mPushHeld
                    && (asked >= 15.0f ? off <= (mLegs6Carry ? 0.5f : 0.3f) * asked : body.Length() < 30.0f);
            }
        }
        else
            mLegs6Carry = false;
        // Stage 6: twice a second for a fighting NPC, what the always-on
        // lead did (RAGDOLL_LEGS6: is the body carried by its legs?).
        if (verboseTelemetryEnabled() && in.mAlways && fightingNpcNow())
        {
            mLegs6Clock += 1.0f / 60.0f;
            if (mLegs6Clock >= 0.5f)
            {
                mLegs6Clock = 0.0f;
                Log(Debug::Info) << "RAGDOLL_LEGS6 actor=" << getPtr().getCellRef().getRefId()
                                 << " on=" << r.mLeading << " gate=" << in.mGateOpen << " held=" << in.mPushHeld
                                 << " elig=" << in.mEligible << " tele=" << in.mTelemetry
                                 << " planted=" << (in.mPlantedFeet[0] ? 1 : 0) + (in.mPlantedFeet[1] ? 1 : 0)
                                 << " asked=" << in.mRequest.Length() << " body=" << in.mBodyVelocity.Length()
                                 << " force=" << (r.mForce ? std::hypot(r.mForce->mBodyForce.mX, r.mForce->mBodyForce.mY) : -1.0f)
                                 << " capped=" << (r.mForce ? r.mForce->mCapped : false) << " carry=" << mLegs6Carry
                                 << " shut=" << (mLeadShutReason ? mLeadShutReason : "-")
                                 << " stun=" << mHitStun.active() << " plan=" << mStaggerPosture.active()
                                 << " react=" << mBal3Reaction.running() << " air=" << mSituation.mAirborne;
            }
        }
    }


    // The legs' health.
        auto PassiveRagdollEntry::legsHealthSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 1.5f, 4.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_LEGS_HEALTH", v);
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::legsHealthInput(float dt) const -> RagdollCore::StrideHealthInput
    {
        RagdollCore::StrideHealthInput in;
        in.mDt = dt;
        in.mRequestSpeed = pgcRequestSpeed();
        if (mControllerInput)
        {
            const auto& v = mControllerInput->mCenterOfMassVelocity;
            in.mBodySpeed = std::hypot(v.GetX(), v.GetY());
        }
        // A kick's or a shove's own steps are no sign of legs that cannot
        // settle (in game, 12-13: a standing kick's plant and set-down made
        // the fourth "still" step and the body was rebuilt under the kicker).
        in.mDisturbed = mHitStun.active() || mScopedEpisode || kicking() || shovePathRuns();
        in.mSwingStarted = mFootfallLibraryOutput.mSwingStarted;
        return in;
    }

        void PassiveRagdollEntry::legsHealthDecided(bool failing, const RagdollCore::StrideHealthState& state)
    {
        mLegsFailing = state.mFailing;
        mLegsStillTime = state.mStillTime;
        mLegsStillSteps = state.mStillSteps;
        if (failing)
            Log(Debug::Info) << "RAGDOLL_LEGS_HEALTH failing actor=" << getPtr().getCellRef().getRefId()
                             << " still=" << mLegsStillTime << " steps=" << mLegsStillSteps;
    }


    // K2_UNEVEN (registry): slope, stairs or rough ground under the body,
    // held for a moment after (a staircase reads level between risers).
        auto PassiveRagdollEntry::unevenSettings() -> const std::array<float, 6>&
    {
        // K2_UNEVEN, settled (was a switch, "8,0.5,1,1,15,40").
        static constexpr std::array<float, 6> valueSettled{ 8.0f, 0.5f, 1.0f, 1.0f, 15.0f, 40.0f };
        return valueSettled;
    }

        void PassiveRagdollEntry::updateUneven()
    {
        const auto& u = unevenSettings();
        const std::uint64_t hold = static_cast<std::uint64_t>(std::max(0.0f, u[1]) * 60.0f) + 1;
        const bool now = (mSituationKnown && !mSituation.mAirborne && mSituation.mSlopeDegrees > u[0])
            || mSlopeStance > 0.0f || std::abs(mKinematicRootActualVerticalVelocity) > 25.0f;
        if (now)
            mUnevenUntilStep = mFixedSteps + hold;
        // LEGS_LEAD_COMBAT: for the legs-lead gate only, a fighting NPC's
        // paved steps and kerbs (a capsule bob over 25 u/s, a slope over
        // 8 deg) are not uneven. The root's own uneven reading (its sag
        // hold, rootstrength.cpp) stays as it was: relaxing that too took
        // the lift back from a body just hit hard and the reaction bench's
        // standing falls went 1-2 -> 5 of 40 cells (test phase 11-26).
        const bool combat = legsLeadCombatApplies();
        const float slopeLine = combat ? std::max(u[0], legsLeadCombatSettings().mSlope) : u[0];
        const float verticalLine = combat ? legsLeadCombatSettings().mVertical : 25.0f;
        const float slope = combat ? gentlerFootSlope() : (mSituationKnown ? mSituation.mSlopeDegrees : 0.0f);
        const bool leadNow = (mSituationKnown && !mSituation.mAirborne && slope > slopeLine) || mSlopeStance > 0.0f
            || std::abs(mKinematicRootActualVerticalVelocity) > verticalLine;
        if (leadNow)
            mLeadUnevenUntilStep = mFixedSteps + hold;
    }

        auto PassiveRagdollEntry::groundUneven() const -> bool
    {
        return mFixedSteps < mUnevenUntilStep;
    }

    // The legs-lead gate's uneven reading (LEGS_LEAD_COMBAT's lines for a
    // fighting NPC; the same as groundUneven() for everyone else).
        auto PassiveRagdollEntry::leadGroundUneven() const -> bool
    {
        return mFixedSteps < mLeadUnevenUntilStep;
    }

    // What bothers this body now (nullptr = nothing).
        auto PassiveRagdollEntry::calmBother(bool recoveryOwns) const -> const char*
    {
        using Mode = RagdollCore::ActiveControllerMode;
        const MWWorld::Ptr ptr = getPtr();
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        if (stats.isDead() || mDying)
            return "dying";
        if (stats.getAiSequence().isInCombat())
            return "combat";
        if (stats.getDrawState() != MWMechanics::DrawState::Nothing)
            return "armed";
        if (mHitStun.active() || mScopedEpisode || mSoftRootStrength < 0.98f)
            return "hit";
        if (mStaggerPosture.active() || bearingsStumble() > 0.0f || mCatchRecovering)
            return "stagger";
        if (recoveryOwns)
            return "getting up";
        if (!mRagdoll || !mRagdoll->isRootKinematic() || mSoftRootToppled || !mControllerOutput
            || (mControllerOutput->mMode != Mode::Standing && mControllerOutput->mMode != Mode::Bracing))
            return "falling";
        if (mJumpAirborne || mSoftRootJumpWindow > 0.0f || rollOwnsLegs() || mDodgeTime > 0.0f)
            return "air";
        if (kicking())
            return "kick"; // KICK-02: a kick stands on the physical legs
        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isSwimming(ptr) || world->isFlying(ptr))
            return "swimming";
        return nullptr;
    }

        auto PassiveRagdollEntry::isHandToHandDrawn() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return false;
        if (ptr.getClass().getCreatureStats(ptr).getDrawState() != MWMechanics::DrawState::Weapon)
            return false;
        if (mWeapon && mWeapon->mAttached)
            return false;
        if (ptr.getClass().hasInventoryStore(ptr))
        {
            const auto& inv = ptr.getClass().getInventoryStore(ptr);
            const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot != inv.end())
                return false;
        }
        return true;
    }

        auto PassiveRagdollEntry::canBareHandGuard() const -> bool
    {
        if (isHandToHandDrawn())
            return true;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return false;
        return ptr.getClass().getCreatureStats(ptr).getDrawState() == MWMechanics::DrawState::Spell;
    }

        void PassiveRagdollEntry::updateCalm(bool recoveryOwns, float dt)
    {
        mSinceCalmLetGo = std::min(mSinceCalmLetGo + dt, 1000.0f);
        static const auto npcSettings_tuned = RagdollCore::tuned([] { return RagdollCore::calmHoldSettings(); });
        static const auto playerSettings_tuned
            = RagdollCore::tuned([] { return RagdollCore::playerWalkCalmHoldSettings(); });
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const RagdollCore::CalmHoldSettings& settings
            = isPlayer ? playerSettings_tuned.get() : npcSettings_tuned.get();
        RagdollCore::CalmHoldInput in;
        in.mAllowed = mPowered;
        if (!in.mAllowed || !(settings.mStrength > 0.0f))
        {
            mCalm = RagdollCore::updateCalmHold(in, settings, mCalmState, dt);
            mFreeArmDraw = { 0.0f, 0.0f };
            return;
        }
        const char* const baseWhy = calmBother(recoveryOwns);
        const char* why = baseWhy;
        const MWWorld::Ptr calmPtr = getPtr();
        const float actorYaw = !calmPtr.isEmpty() ? calmPtr.getRefData().getPosition().rot[2] : 0.0f;
        const JPH::Vec3 actorRight(std::cos(actorYaw), -std::sin(actorYaw), 0.0f);
        const JPH::Vec3 calmHorizReq(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        const float calmReqSpeed = calmHorizReq.Length();
        const float strafeShare
            = calmReqSpeed >= 20.0f ? std::abs(calmHorizReq.Dot(actorRight)) / calmReqSpeed : 0.0f;
        if (isPlayer)
        {
            if (why != nullptr)
                mPlayerDisturbedTimer = 1.5f;
            else
                mPlayerDisturbedTimer = std::max(0.0f, mPlayerDisturbedTimer - dt);
            if (why == nullptr)
            {
                const auto& stats = calmPtr.getClass().getCreatureStats(calmPtr);
                const float reqSpeed = calmReqSpeed;
                const float bodySpeed
                    = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
                const bool runStance = stats.getStance(MWMechanics::CreatureStats::Stance_Run);
                const bool sneakStance = stats.getStance(MWMechanics::CreatureStats::Stance_Sneak);
                const bool stairsOrSlope = groundUneven() || mSlopeStance > 0.08f || mHillClimbBlend > 0.05f
                    || mStairTreads > 0.0f || (mSituationKnown && mSituation.mSlopeDegrees > 10.0f);
                const bool holdingCalm = mCalmState.mLevel > 0.25f;
                const bool walkPace = !runStance
                    || (reqSpeed >= 15.0f && reqSpeed <= (holdingCalm ? 165.0f : 135.0f)
                        && bodySpeed <= (holdingCalm ? 185.0f : 145.0f));
                if (mPlayerDisturbedTimer > 0.0f)
                    why = "disturbed";
                else if (sneakStance)
                    why = "sneak";
                else if (stairsOrSlope)
                    why = "stairs";
                else if (!walkPace)
                    why = "run";
                else if (strafeShare > (holdingCalm ? 0.55f : 0.45f))
                    why = "strafe";
            }
        }
        else if (why == nullptr)
        {
            const bool holdingCalm = mCalmState.mLevel > 0.25f;
            if (strafeShare > (holdingCalm ? 0.62f : 0.52f))
                why = "strafe";
        }
        in.mBothered = why != nullptr;
        in.mUpright = !mControllerInput || mControllerInput->mTorsoUpDot > 0.9f;
        // A walking body trails its capsule (which starts and turns at
        // once) by about a tenth of a second: not a bump.
        in.mOffTarget = std::max(0.0f, mPelvisOff
            - 0.1f * std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY()));
        // Peaceful townsfolk/caravaners/quest-givers tolerate harmless
        // shoulder brushes on narrow bridges and hallways without dropping
        // out of calm hold; deliberate shoves, kicks, blows, and spells
        // call breakCalmHold directly and still trigger immediately.
        RagdollCore::CalmHoldSettings effectiveSettings = settings;
        if (!isPlayer && baseWhy == nullptr)
        {
            effectiveSettings.mBump = std::max(effectiveSettings.mBump, 22.0f);
            effectiveSettings.mBumpFor = std::max(effectiveSettings.mBumpFor, 0.28f);
        }
        const float before = mCalmState.mStarted ? mCalmState.mLevel : -1.0f;
        mCalm = RagdollCore::updateCalmHold(in, effectiveSettings, mCalmState, dt);
        // Decay active bare-hand counter-punch window cleanly every step.
        mH2hCounterWindow = std::max(0.0f, mH2hCounterWindow - dt);
        const bool weaponClear = !mWeapon || !mWeapon->mAttached
            || mContactWeaponSheathed.load(std::memory_order_relaxed);
        const bool armsLocomotionCalm = baseWhy == nullptr && !mCalm.mBumped && in.mUpright
            && weaponClear && !mFallProtectRunning && mSlopeStance <= 0.65f && mTeeter <= 0.45f
            && mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing;
        const bool runningArmPace = calmReqSpeed > 155.0f;
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& armReq = side == 0 ? mLeftArmTarget : mRightArmTarget;
            const bool locoArmFree = armsLocomotionCalm && mArmOwner[side] == ArmOwner::Animation
                && !armReq.has_value();
            const float strafeArmRelax = std::clamp((strafeShare - 0.40f) / 0.45f, 0.0f, 1.0f);
            const float climbArmYield = std::clamp(mHillClimbBlend * 3.0f, 0.0f, 1.0f);
            // Keep running arm visual share lower (0.34 vs 0.68 walk) so physical
            // shoulder/elbow damping naturally attenuates Morrowind's wide run-clip
            // arm swing by ~35% without snapping on/off across slopes.
            const float baseLocoShare = runningArmPace ? 0.34f : 0.68f;
            const float locoArmShare
                = (baseLocoShare - 0.30f * (strafeArmRelax * strafeArmRelax * (3.0f - 2.0f * strafeArmRelax)))
                * (1.0f - climbArmYield);
            const float target = locoArmFree ? std::max(0.0f, locoArmShare) : 0.0f;
            const float rate = target > mFreeArmDraw[side] ? (dt / 0.24f) : (dt / 0.22f);
            mFreeArmDraw[side] += std::clamp(target - mFreeArmDraw[side], -rate, rate);
        }
        if (mCalm.mBumped)
            why = "bump";
        const bool letGo = before >= 1.0f && mCalm.mLevel < 1.0f;
        const bool taken = before < 1.0f && mCalm.mLevel >= 1.0f;
        if (letGo)
            mSinceCalmLetGo = 0.0f;
        if (letGo || taken)
            Log(Debug::Info) << "RAGDOLL_CALM actor=" << getPtr().getCellRef().getRefId() << " held=" << taken
                             << " why=" << (taken ? (before < 0.0f ? "start" : "quiet") : (why ? why : "?"))
                             << " off=" << mPelvisOff << " sag=" << mPelvisSag;
        if (footfallTraced() && (mFixedSteps % 12) == 0)
        {
            const osg::Vec3f at = getPtr().getRefData().getPosition().asVec3();
            Log(Debug::Info) << "RAGDOLL_CALM_STATE actor=" << getPtr().getCellRef().getRefId()
                             << " level=" << mCalm.mLevel << " clip=" << mCalm.mLegsOnClip << " off=" << mPelvisOff
                             << " sag=" << mPelvisSag << " why=" << (why ? why : "-") << " offxy=" << mPelvisOffX
                             << ',' << mPelvisOffY << " at=" << at.x() << ',' << at.y() << ',' << at.z()
                             << " root=" << mRollLastStrength << " slope="
                             << (mSituationKnown ? mSituation.mSlopeDegrees : -1.0f) << invertedSlopeSourceTag()
                             << " feet=" << (mSupportEstimate && mSupportEstimate->mLeftFootSupported)
                             << (mSupportEstimate && mSupportEstimate->mRightFootSupported);
        }
    }

    const char* PassiveRagdollEntry::invertedSlopeSourceTag()
    {
        if (!mSituationKnown || !(mSituation.mSlopeDegrees > 90.0f))
            return "";
        if (mInvertedSlopeLogStep && mFixedSteps - *mInvertedSlopeLogStep < 60)
            return "";
        mInvertedSlopeLogStep = mFixedSteps;
        switch (mSituation.mSlopeSource)
        {
            case RagdollCore::SlopeSource::Foot:
                return " slope_src=foot";
            case RagdollCore::SlopeSource::Body:
                return " slope_src=body";
            default:
                return " slope_src=none";
        }
    }

    // The legs' step runs in ragdollcore (legstep.hpp: who takes the step,
    // Footfall, what the legs push with - one order for the walking legs,
    // the braced legs and the offline StrideSim). This is the entry's side
    // of it: what each stage measures on this body and what it applies.
        auto PassiveRagdollEntry::legStepSettings() -> const RagdollCore::LegStepSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::LegStepSettings>([] {
            RagdollCore::LegStepSettings s;
            s.mCatch = strideCatchSettings();
            s.mLead = strideLeadSettings();
            s.mHealth = legsHealthSettings();
            return s;
        });
        return value_tuned.get();
    }

    struct LegPort final : RagdollCore::LegStepPort
    {
        explicit LegPort(PassiveRagdollEntry& entry)
            : mEntry(entry)
        {
        }

        std::optional<RagdollCore::StepSource> stepAhead(const RagdollCore::FootfallInput& input) override
        {
            return mEntry.stepAheadOfCatches(input);
        }
        bool measureCatches(const RagdollCore::FootfallInput& input, RagdollCore::StrideCatchInput& in,
            RagdollCore::StrideCatchState& state) override
        {
            // When Balance V3 owns steps, never let legacy catches (stageStep / standingCatch / stuckStep)
            // hijack normal walking or combat swings; only jump-landing run-out still uses PGC landing.
            if (mEntry.balanceV3OwnsSteps() && !mEntry.mLandingTouchdown && !mEntry.mPgcLanding.active())
                return false;
            state = mEntry.strideCatchState();
            in = mEntry.strideCatchInput(input);
            return true;
        }
        void catchesDecided(const RagdollCore::FootfallInput& input, const RagdollCore::StrideCatchResult& result,
            const RagdollCore::StrideCatchState& state) override
        {
            mEntry.catchStepsDecided(input, result, state);
        }
        // STEP_ORDER (item 13): whoever takes this step is logged; nobody
        // = Footfall's own gait.
        void stepOwner(std::optional<RagdollCore::StepSource> source) override { mEntry.noteStepOwner(source); }
        bool measureAim(const RagdollCore::FootfallInput& input, RagdollCore::StrideAimInput& in) override
        {
            in = mEntry.strideAimInput(input);
            return true;
        }
        void command(RagdollCore::FootfallController&, const RagdollCore::FootfallCommand& command) override
        {
            mEntry.commandFootfall(command);
        }

        bool stanceHolds() override { return mEntry.stanceHoldsWanted(); }
        void footfallStepped(const RagdollCore::FootfallOutput&, bool held) override
        {
            mEntry.applyFootfallLibrarySprings();
            if (!held)
                mEntry.applyScopedAnkles();
        }

        bool measureSwingSpring(bool braced, RagdollCore::StrideSpringInput& in,
            std::array<JPH::Vec3, 2>& goalVelocity) override
        {
            if (!mEntry.swingSpringInput(braced, in))
                return false;
            goalVelocity = mEntry.mScopedGoalVelocity;
            return true;
        }
        void applySwingSpring(const std::array<std::optional<RagdollCore::SwingSpringOutput>, 2>& springs,
            const std::array<JPH::Vec3, 2>& goalVelocity) override
        {
            mEntry.mScopedGoalVelocity = goalVelocity;
            mEntry.applySwingSpringForces(springs);
        }
        bool measureLead(const RagdollCore::FootfallInput& input, RagdollCore::StrideLeadInput& in,
            RagdollCore::StrideLeadState& state) override
        {
            in = mEntry.strideLeadInput(input, mTelemetry);
            state = RagdollCore::StrideLeadState{ mEntry.mLegsLeading, mEntry.mLegsCruising, mEntry.mLegsLeadSteps };
            return true;
        }
        void leadDecided(const RagdollCore::StrideLeadResult& result, const RagdollCore::StrideLeadInput& in,
            const RagdollCore::StrideLeadState& state) override
        {
            mEntry.legsLeadDecided(result, in, state, mTelemetry);
        }
        void legsHeld() override
        {
            mEntry.mLegsStillTime = 0.0f;
            mEntry.mLegsStillSteps = 0;
        }
        bool measureHealth(const RagdollCore::FootfallInput& input, RagdollCore::StrideHealthInput& in,
            RagdollCore::StrideHealthState& state) override
        {
            in = mEntry.legsHealthInput(input.mDt);
            state = RagdollCore::StrideHealthState{ mEntry.mLegsFailing, mEntry.mLegsStillTime,
                mEntry.mLegsStillSteps };
            return true;
        }
        void healthDecided(bool failing, const RagdollCore::StrideHealthState& state) override
        {
            mEntry.legsHealthDecided(failing, state);
        }

        PassiveRagdollEntry& mEntry;
        // The body as the lead (walking) or the brace measured it, kept
        // for applying what they decided.
        RagdollCore::RagdollTelemetry mTelemetry;
    };

        void PassiveRagdollEntry::syncLowerLegSelfCollision(bool disable)
    {
        if (!mRagdoll || !mLeftLeg || !mRightLeg)
        {
            mLowerLegSelfCollisionDisabled = false;
            mLowerLegCollisionRagdoll = nullptr;
            return;
        }
        const RagdollCore::PassiveRagdoll* current = mRagdoll.get();
        if (current == mLowerLegCollisionRagdoll && mLowerLegSelfCollisionDisabled == disable)
            return;
        const bool enabled = !disable;
        const std::array<std::pair<std::size_t, std::size_t>, 4> pairs{ {
            { mLeftLeg->mKnee, mRightLeg->mKnee },
            { mLeftLeg->mKnee, mRightLeg->mFoot },
            { mLeftLeg->mFoot, mRightLeg->mKnee },
            { mLeftLeg->mFoot, mRightLeg->mFoot },
        } };
        for (const auto& [a, b] : pairs)
            (void)mRagdoll->setBodyPairCollisionEnabled(a, b, enabled);
        mLowerLegSelfCollisionDisabled = disable;
        mLowerLegCollisionRagdoll = current;
    }

        auto PassiveRagdollEntry::applyFootfall(RagdollCore::RagdollPose& drivePose, const RagdollCore::RagdollPose& clipPose, float dt) -> bool
    {
        claimBody(ChannelLegs, BodyOwner::Footfall);
        updateUneven();
        if (!mFootfallLibrary)
            mFootfallLibrary.emplace(footfallLibrarySettings());
        RagdollCore::FootfallInput input;
        footfallLibraryInput(input, clipPose, dt);
        // K2_CALM: a held NPC's legs are the animation's - no steps, no
        // balance catches, no legs' health count.
        const bool held = mCalm.mLegsOnClip;
        // The step itself, in its one order (ragdollcore legstep.hpp).
        LegPort port(*this);
        RagdollCore::stepLegs(port, *mFootfallLibrary,
            legsLeadCombatApplies() ? combatLegStepSettings() : legStepSettings(),
            held ? RagdollCore::LegStepMode::Held : RagdollCore::LegStepMode::Walking, input, drivePose,
            mFootfallLibraryOutput);
        if (input.mEligible && !held)
        {
            mLastGroundedPinned = mFootfallLibraryOutput.mPinned;
            mLastGroundedSwinging = mFootfallLibraryOutput.mSwinging;
        }
        if (held)
        {
            mArmStep = {};
            if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                animation->setLocomotionLoop(0.0f);
            return false;
        }
        // K2_ARM_STEP (ragdollcore roottarget): continuously phase-lock the
        // locomotion clip (arms and torso twist) to the actual physical
        // feet every step so contralateral arm/leg swing stays in sync even
        // through turns, curbs, and Balance V3 capture steps.
        static const auto armStep_tuned = RagdollCore::tuned([] { return RagdollCore::armStepSettings(); });
        if (armStep_tuned.get().mOn && mLeftLeg && mRightLeg && mCurrentPhysicsPoseCaptured
            && !anyFistAttacking())
        {
            const JPH::Vec3 horizReq(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const float reqSpeed = horizReq.Length();
            const float bodySpeed
                = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
            const bool moving = reqSpeed >= 15.0f && bodySpeed >= 15.0f && !mJumpAirborne;
            const float yaw = !getPtr().isEmpty() ? getPtr().getRefData().getPosition().rot[2] : 0.0f;
            const JPH::Vec3 fwdDir(std::sin(yaw), std::cos(yaw), 0.0f);
            // Sideways physical steps gather without crossing, whereas vanilla
            // walkleft/walkright crosses feet across the midline; drive the
            // locomotion loop period directly from Footfall's gait cycle when
            // strafing so phase-lock never whips clip speed between 0.5x and 2.25x.
            const bool mostlySideways = moving && std::abs(horizReq.Dot(fwdDir)) < 0.58f * reqSpeed;
            if (mostlySideways)
            {
                mArmStep = {};
                if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                    animation->setLocomotionLoop(mFootfallLibraryOutput.mGaitCycle);
            }
            else
            {
                const JPH::Vec3 axis = reqSpeed >= 15.0f ? (horizReq / reqSpeed) : fwdDir;
                const auto clipLeft = mRagdoll->getWorldBodyPosition(clipPose, mLeftLeg->mFoot);
                const auto clipRight = mRagdoll->getWorldBodyPosition(clipPose, mRightLeg->mFoot);
                const auto physLeft = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
                const auto physRight = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
                const float clipAhead = clipLeft && clipRight ? JPH::Vec3(*clipLeft - *clipRight).Dot(axis) : 0.0f;
                const float physAhead = physLeft && physRight ? JPH::Vec3(*physLeft - *physRight).Dot(axis) : 0.0f;
                const float loop = RagdollCore::stepArmStepFromFeet(
                    mArmStep, physAhead, clipAhead, mFootfallLibraryOutput.mGaitCycle, moving, dt);
                if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                    animation->setLocomotionLoop(loop);
                if (footfallTraced() && mArmStep.mEvents != mArmStepTraced)
                {
                    mArmStepTraced = mArmStep.mEvents;
                    Log(Debug::Info) << "RAGDOLL_ARM_STEP actor=" << getPtr().getCellRef().getRefId()
                                     << " error=" << mArmStep.mError << " factor=" << mArmStep.mFactor
                                     << " loop=" << loop << " cycle=" << mArmStep.mMeasuredCycle;
                }
            }
        }
        return input.mEligible;
    }

    // The legs set the speed (STEPPING audit 11-01, item 16; a
    // body-led model): walking on the ground, calm and held, the capsule follows the
    // body (as BODY_LEADS does in the air), the root's horizontal pull drops
    // to `root share`, and the body is pushed toward the movement request
    // by a friction-capped force through the planted feet (the stance
    // force's pair: the feet are pushed back as the body goes forward), at
    // most `friction share` x its weight, `damping` 1/s toward the request.
    // A body whose legs cannot keep up moves slower instead of being dragged.
    // OPENMW_RAGDOLL_LEGS_LEAD = "on, root share, friction share, damping"
    // (on 0 = off: the capsule leads, the root pulls).
        auto PassiveRagdollEntry::legsLeadSettings() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 0.0f, 0.1f, 0.35f, 6.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_LEGS_LEAD", v);
            return v;
        });
        return value_tuned.get();
    }

    // MOVE-01 W4 (offline on the matched StrideSim, then the game): the
    // stance force split by each planted foot's measured load and capped
    // inside its grip (`margin` x friction x load), the capsule leading
    // while the body is off the asked velocity by more than `cruise` of it
    // (starts, stops, reversals stay immediate; the legs take over within
    // it and give back past twice it), and only up to `speed` u/s (the runs
    // fell). OPENMW_RAGDOLL_LEGS_LEAD_GRIP = "margin, cruise, speed"
    // (0 = LEGS_LEAD as before). In play since 11-03 with LEGS_LEAD
    // "1,0,0.45,10" (0.6, 0.25, 150): the fists course x2, the root's
    // sideways pull walking 0.40-0.42 -> 0.14-0.16 body weights, slip
    // 9.2-9.6 against 8.6-10.4 u/s, landing 1.6 u; the claymore run course
    // walking 0.35 -> 0.15-0.21, running slip 6-9 against 5-6; the ship
    // ramp, the armed running circle, the nine turn / stop / stairs
    // cases and the NPC duels (A02 x2, L01, X01) as before.
        auto PassiveRagdollEntry::legsLeadGripSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.0f, 0.25f, 150.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_LEGS_LEAD_GRIP", v);
            return v;
        });
        return value_tuned.get();
    }

    // PGC knob D: a spring pulls each swinging foot along its swing (the
    // opposite force on the pelvis, so the pair is internal). The feet as
    // the spring reads them; false = no spring this step (`force`: the
    // braced legs always have it).
        auto PassiveRagdollEntry::swingSpringInput(bool force, RagdollCore::StrideSpringInput& in) -> bool
    {
        if (!(pgcKnobs()[2] || force) || !mFootfallLibrary || !mRagdoll || !mPelvisBodyIndex || !mLeftLeg || !mRightLeg)
            return false;
        RagdollCore::RagdollTelemetry telemetry;
        if (!mRagdoll->captureTelemetry(telemetry))
            return false;
        const auto& masses = mRagdoll->getBodyMasses();
        in.mFrequency = pgcCapability().mSwingSpringFrequency;
        in.mRunSpeed = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        in.mScoped = mScopedEpisode;
        in.mScopedDt = mScopedDt;
        in.mHighSpeedRelativeBlend = mFootfallLibraryOutput.mHighSpeedRelativeBlend;
        in.mFastSprintBlend = mFootfallLibraryOutput.mFastSprintBlend;
        in.mTurnSpringBlend = mFootfallLibraryOutput.mTurnSpringBlend;
        JPH::Vec3 pelvisHorizVel = JPH::Vec3::sZero();
        if (*mPelvisBodyIndex < masses.size())
            in.mPelvisMass = masses[*mPelvisBodyIndex];
        if (*mPelvisBodyIndex < telemetry.mBodies.size())
        {
            const JPH::Vec3 v = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mLinearVelocity;
            pelvisHorizVel = JPH::Vec3(v.GetX(), v.GetY(), 0.0f);
        }
        const auto& feet = mFootfallLibrary->feet();
        for (std::size_t side = 0; side < 2; ++side)
        {
            auto& f = in.mFeet[side];
            f.mSwinging = feet[side].mSwinging;
            // KICK-02: the kicking leg is the kick's until it is drawn back
            // (this spring would pull its foot along Footfall's swing to the
            // landing, against the chamber and the strike).
            if (kicking() && mKickSwung && side == (mKickRight ? 1u : 0u)
                && mKickTime < kickSettings().mChamber + kickSettings().mStrike)
            {
                f.mValid = false;
                continue;
            }
            const auto& leg = side == 0 ? *mLeftLeg : *mRightLeg;
            f.mValid = leg.mFoot < telemetry.mBodies.size() && leg.mFoot < masses.size() && leg.mKnee < masses.size()
                && leg.mHip < masses.size();
            if (!f.mValid)
                continue;
            const auto& foot = telemetry.mBodies[leg.mFoot];
            f.mFoot = { static_cast<float>(foot.mCenterOfMass.GetX()), static_cast<float>(foot.mCenterOfMass.GetY()) };
            f.mFootVelocity = { foot.mMotion.mLinearVelocity.GetX(), foot.mMotion.mLinearVelocity.GetY() };
            f.mLiftOff = { static_cast<float>(feet[side].mPin.GetX()), static_cast<float>(feet[side].mPin.GetY()) };
            const JPH::RVec3& landing
                = (!feet[side].mTargetHeld
                      && (mFootfallLibraryOutput.mHighSpeedRelativeBlend > 0.0f
                          || mFootfallLibraryOutput.mFastSprintBlend > 0.0f))
                ? feet[side].mWorldTarget
                : feet[side].mTarget;
            f.mLanding = { static_cast<float>(landing.GetX()), static_cast<float>(landing.GetY()) };
            f.mPhase = feet[side].mPhase;
            f.mDuration = feet[side].mDuration;
            f.mLegMass = masses[leg.mHip] + masses[leg.mKnee] + masses[leg.mFoot];
            f.mFootMass = masses[leg.mFoot];
            f.mSwingStarted = mFootfallLibraryOutput.mSwingStarted[side];
            f.mTargetHeld = feet[side].mTargetHeld;
            f.mGoal = mFootfallLibraryOutput.mMotorFootGoal[side];
            f.mGoalVelocity = mFootfallLibraryOutput.mMotorFootVelocity[side];
            f.mHighSpeedGoal = mFootfallLibraryOutput.mHighSpeedSwingGoal[side];
            f.mHighSpeedGoalVelocity = pelvisHorizVel + mFootfallLibraryOutput.mHighSpeedSwingRelativeVelocity[side];
            f.mTurnGoal = mFootfallLibraryOutput.mTurnSwingGoal[side];
            f.mTurnGoalVelocity = mFootfallLibraryOutput.mTurnSwingVelocity[side];
            f.mPawFinish = mFootfallLibraryOutput.mSwingPawFinish[side];
        }
        return true;
    }

        void PassiveRagdollEntry::applySwingSpringForces(const std::array<std::optional<RagdollCore::SwingSpringOutput>, 2>& out)
    {
        for (std::size_t side = 0; side < 2; ++side)
            if (out[side])
            {
                const auto& leg = side == 0 ? *mLeftLeg : *mRightLeg;
                mRagdoll->applyExternalBodyWrench(leg.mFoot,
                    JPH::Vec3(out[side]->mFootForce.mX, out[side]->mFootForce.mY, 0.0f), JPH::Vec3::sZero());
                mRagdoll->applyExternalBodyWrench(*mPelvisBodyIndex,
                    JPH::Vec3(out[side]->mPelvisForce.mX, out[side]->mPelvisForce.mY, 0.0f), JPH::Vec3::sZero());
            }
    }

        auto PassiveRagdollEntry::applyBalanceLegCorrection(RagdollCore::RagdollPose& drivePose,
        const RagdollCore::RagdollPose& animationPose,
        const RagdollCore::ActiveControllerProfile& profile) -> bool
    {
        if (!balanceAuthorityEnabled())
            return false;
        const float authority = mBalanceAuthorityStep.mAuthority;
        if (!std::isfinite(authority) || authority <= 0.0f)
        {
            mBalanceAuthorityCorrection = "zero-authority";
            return false;
        }
        if (!mBalanceSnapshot || !mCurrentPhysicsPoseCaptured || !mPelvisBodyIndex
            || !mLeftLeg || !mRightLeg
            || mBalanceSnapshot->mActorSerial != mSerial
            || mBalanceSnapshot->mLifecycleEpoch != mBalanceLifecycleEpoch
            || mBalanceSnapshot->mPhysicsStep == std::numeric_limits<std::uint64_t>::max()
            || mBalanceSnapshot->mPhysicsStep + 1 != mCurrentContactPhysicsStep)
        {
            mBalanceFootAnchors = {};
            mBalanceAuthorityCorrection = "missing-previous-step-snapshot";
            return false;
        }
        if (mControllerOutput->mMode != RagdollCore::ActiveControllerMode::Standing
            || !mRagdoll->isRootKinematic())
        {
            mBalanceFootAnchors = {};
            mBalanceAuthorityCorrection = "ownership-ineligible";
            return false;
        }
        if (drivePose.mBodyTransforms.size() != animationPose.mBodyTransforms.size()
            || drivePose.mBodyTransforms.size() != mCurrentPhysicsPose.mBodyTransforms.size())
        {
            mBalanceFootAnchors = {};
            mBalanceAuthorityCorrection = "pose-size-mismatch";
            return false;
        }

        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        const std::array<std::optional<std::size_t>, 2> feet{ mLeftFootBodyIndex, mRightFootBodyIndex };
        std::array<bool, 2> eligible{};
        const auto woundOwns = [&](const RagdollLegChain& leg) {
            for (const auto body : { leg.mHip, leg.mKnee, leg.mFoot })
            {
                if (body >= mBodyRegions.size())
                    return true;
                const auto region = mBodyRegions[body];
                const auto index = static_cast<std::size_t>(region);
                if (index < mWoundReactions.size() && body == mWoundBodies[index]
                    && mWoundReactions[index].angle(region) > 0.00001f)
                    return true;
            }
            return false;
        };

        for (std::size_t side = 0; side < 2; ++side)
        {
            if (!feet[side] || woundOwns(*legs[side]))
            {
                mBalanceFootAnchors[side].reset();
                continue;
            }
            std::optional<JPH::BodyID> surfaceBody;
            JPH::RVec3 centroid = JPH::RVec3::sZero();
            double totalLoad = 0.0;
            bool stationary = true;
            for (std::size_t i = 0; i < mBalanceSnapshot->mContacts.size(); ++i)
            {
                const auto& contact = mBalanceSnapshot->mContacts[i].mContact;
                if (contact.mBodyIndex != *feet[side] || !contact.mNormalImpulse
                    || *contact.mNormalImpulse <= 0.0f
                    || contact.mNormal.Normalized().GetZ() < profile.mSupportNormalMinimumDot)
                    continue;
                if (i >= mBalanceSnapshot->mContactSources.size())
                {
                    stationary = false;
                    break;
                }
                const auto& source = mBalanceSnapshot->mContactSources[i];
                if (!source.mSurfaceStatic || !*source.mSurfaceStatic || !source.mSurfacePoint
                    || (surfaceBody && *surfaceBody != source.mSurfaceBodyId))
                {
                    stationary = false;
                    break;
                }
                surfaceBody = source.mSurfaceBodyId;
                const double load = *contact.mNormalImpulse;
                centroid += *source.mSurfacePoint * load;
                totalLoad += load;
            }
            if (!stationary || !surfaceBody || !std::isfinite(totalLoad) || totalLoad <= 0.0)
            {
                mBalanceFootAnchors[side].reset();
                continue;
            }
            centroid /= totalLoad;
            if (!mBalanceFootAnchors[side]
                || mBalanceFootAnchors[side]->mSurfaceBody != *surfaceBody)
            {
                const auto origin = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *feet[side]);
                const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *feet[side]);
                if (!origin || !rotation)
                {
                    mBalanceFootAnchors[side].reset();
                    continue;
                }
                mBalanceFootAnchors[side] = BalanceFootAnchor{ *surfaceBody, centroid,
                    rotation->Conjugated() * JPH::Vec3(centroid - *origin) };
            }
            eligible[side] = true;
        }
        if (!eligible[0] && !eligible[1])
        {
            mBalanceAuthorityCorrection = "no-stationary-loaded-foot";
            return false;
        }

        const auto referenceLeg = [&](const RagdollLegChain& chain) {
            RagdollCore::LegJointLimits result{ chain.mHip, chain.mKnee, chain.mFoot,
                mRagdoll->getHingeLegGeometry(chain.mHip, chain.mKnee, chain.mFoot) };
            result.mHipGeometry = mRagdoll->getSwingTwistJointGeometry(chain.mHip);
            result.mAnkleGeometry = mRagdoll->getSwingTwistJointGeometry(chain.mFoot);
            return result;
        };
        const auto leftReference = referenceLeg(*mLeftLeg);
        const auto rightReference = referenceLeg(*mRightLeg);
        if (!leftReference.mHingeGeometry || !leftReference.mHipGeometry || !leftReference.mAnkleGeometry
            || !rightReference.mHingeGeometry || !rightReference.mHipGeometry || !rightReference.mAnkleGeometry)
        {
            mBalanceAuthorityCorrection = "missing-native-leg-geometry";
            return false;
        }

        const auto angle = [](JPH::QuatArg first, JPH::QuatArg second) {
            const JPH::Quat relative = (first * second.Conjugated()).Normalized();
            return 2.0f * std::atan2(relative.GetXYZ().Length(), std::abs(relative.GetW()));
        };
        constexpr float pi = 3.14159265358979323846f;
        const float maximumAngle
            = mBalanceAuthorityProfile.mMaximumAnimationDeviationDegrees * pi / 180.0f * authority + 1e-4f;
        const float maximumDistance
            = mBalanceAuthorityProfile.mMaximumAnimationDeviationUnits * authority + 1e-4f;
        const auto withinBudget = [&](const RagdollCore::RagdollPose& candidate,
                                      const RagdollCore::RagdollPose& baseline) {
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (!eligible[side])
                    continue;
                const auto& leg = *legs[side];
                const std::array<std::size_t, 3> bodies{ leg.mHip, leg.mKnee, leg.mFoot };
                std::size_t parent = *mPelvisBodyIndex;
                for (const auto body : bodies)
                {
                    if (body >= candidate.mBodyTransforms.size() || parent >= candidate.mBodyTransforms.size())
                        return false;
                    const auto candidatePosition = mRagdoll->getWorldBodyPosition(candidate, body);
                    const auto animationPosition = mRagdoll->getWorldBodyPosition(animationPose, body);
                    const auto baselinePosition = mRagdoll->getWorldBodyPosition(baseline, body);
                    const auto candidateRotation = mRagdoll->getWorldBodyRotation(candidate, body);
                    const auto animationRotation = mRagdoll->getWorldBodyRotation(animationPose, body);
                    const auto baselineRotation = mRagdoll->getWorldBodyRotation(baseline, body);
                    if (!candidatePosition || !animationPosition || !baselinePosition
                        || !candidateRotation || !animationRotation || !baselineRotation
                        || JPH::Vec3(*candidatePosition - *animationPosition).Length() > maximumDistance
                        || JPH::Vec3(*candidatePosition - *baselinePosition).Length() > maximumDistance
                        || angle(*candidateRotation, *animationRotation) > maximumAngle
                        || angle(*candidateRotation, *baselineRotation) > maximumAngle)
                        return false;
                    const auto relative = [&](const RagdollCore::RagdollPose& pose) {
                        return pose.mBodyTransforms[parent].mRotation.Conjugated()
                            * pose.mBodyTransforms[body].mRotation;
                    };
                    if (angle(relative(candidate), relative(animationPose)) > maximumAngle
                        || angle(relative(candidate), relative(baseline)) > maximumAngle)
                        return false;
                    parent = body;
                }
            }
            return true;
        };
        if (!withinBudget(drivePose, drivePose))
        {
            mBalanceAuthorityCorrection = "baseline-outside-deviation-budget";
            return false;
        }

        for (int iteration = 0; iteration < 8; ++iteration)
        {
            const float fraction = authority * std::ldexp(1.0f, -iteration);
            RagdollCore::RagdollPose candidate = drivePose;
            bool solved = true;
            for (std::size_t side = 0; side < 2 && solved; ++side)
            {
                if (!eligible[side])
                    continue;
                const auto desiredOrigin = mRagdoll->getWorldBodyPosition(candidate, *feet[side]);
                const auto desiredRotation = mRagdoll->getWorldBodyRotation(candidate, *feet[side]);
                if (!desiredOrigin || !desiredRotation)
                {
                    solved = false;
                    break;
                }
                RagdollCore::StanceContactPositionInput positionInput;
                positionInput.mAnchorPosition = mBalanceFootAnchors[side]->mSurfacePoint;
                positionInput.mDesiredFootOrigin = *desiredOrigin;
                positionInput.mDesiredFootRotation = *desiredRotation;
                positionInput.mContactOffsetInFoot = mBalanceFootAnchors[side]->mContactOffsetInFoot;
                // Solve the complete bounded anchor request first. The
                // authority fraction is applied to the articulated result
                // below, so it scales both translation and rotation and
                // cannot be squared by the endpoint adapter.
                positionInput.mCorrectionFraction = 1.0f;
                positionInput.mMaximumEndpointCorrection
                    = mBalanceAuthorityProfile.mMaximumAnimationDeviationUnits;
                const auto target = RagdollCore::calculateStanceContactPositionTarget(positionInput);
                // Ground contact already owns the vertical axis. Stage C
                // opposes measured material-point slip in the support
                // plane; feeding the several-unit sole-height offset into
                // leg IK produced a large normal impulse despite a bounded
                // final pose.
                std::optional<JPH::RVec3> targetWorld;
                if (target)
                {
                    JPH::Vec3 tangent = target->mEndpointCorrection;
                    tangent.SetZ(0.0f);
                    targetWorld = *desiredOrigin + tangent;
                }
                const auto targetModel
                    = targetWorld ? mRagdoll->getModelPosition(*targetWorld) : std::nullopt;
                const auto& leg = *legs[side];
                const auto hinge = mRagdoll->getHingeLegGeometry(leg.mHip, leg.mKnee, leg.mFoot);
                JPH::Vec3 preferredBend = JPH::Vec3::sAxisY();
                if (targetModel && hinge && leg.mHip < candidate.mBodyTransforms.size())
                {
                    const auto& hip = candidate.mBodyTransforms[leg.mHip];
                    const auto line = (*targetModel - hip.mTranslation).NormalizedOr(JPH::Vec3::sAxisZ());
                    auto hingePlane = hip.mRotation * hinge->mHingeAxis;
                    hingePlane -= line * hingePlane.Dot(line);
                    if (!hingePlane.IsNearZero())
                        // The fixed-hinge solver compares direction cross
                        // preferredBend with its hinge-plane direction.
                        preferredBend = hingePlane.Normalized().Cross(line)
                            .NormalizedOr(JPH::Vec3::sAxisY());
                }
                const RagdollCore::TwoBoneLegTargetInput legInput{ leg.mHip, leg.mKnee, leg.mFoot,
                    targetModel.value_or(JPH::Vec3::sZero()), preferredBend, hinge };
                solved = targetModel
                    && RagdollCore::applyTwoBoneLegTarget(candidate.mBodyTransforms, legInput);
            }
            if (!solved)
                continue;
            const auto projected = RagdollCore::projectLegPosture(candidate.mBodyTransforms,
                *mPelvisBodyIndex, leftReference, rightReference);
            if (!projected)
                continue;
            RagdollCore::RagdollPose blended = drivePose;
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (!eligible[side])
                    continue;
                const auto& leg = *legs[side];
                for (const auto body : { leg.mHip, leg.mKnee, leg.mFoot })
                {
                    const auto& from = drivePose.mBodyTransforms[body];
                    const auto& to = projected->mBodyTransforms[body];
                    blended.mBodyTransforms[body].mTranslation
                        = from.mTranslation + (to.mTranslation - from.mTranslation) * fraction;
                    blended.mBodyTransforms[body].mRotation
                        = from.mRotation.SLERP(to.mRotation, fraction).Normalized();
                }
            }
            // Re-project after blending. A full IK endpoint is valid, but
            // quaternion interpolation across a swing/twist cone is not
            // itself proof that every intermediate joint remains valid.
            const auto bounded = RagdollCore::projectLegPosture(blended.mBodyTransforms,
                *mPelvisBodyIndex, leftReference, rightReference);
            if (!bounded)
                continue;
            RagdollCore::RagdollPose masked = drivePose;
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (!eligible[side])
                    continue;
                const auto& leg = *legs[side];
                for (const auto body : { leg.mHip, leg.mKnee, leg.mFoot })
                    masked.mBodyTransforms[body] = bounded->mBodyTransforms[body];
            }
            if (!withinBudget(masked, drivePose))
                continue;
            drivePose = std::move(masked);
            mBalanceAppliedAuthority = fraction;
            mBalanceCorrectedLegMask = (eligible[0] ? 1u : 0u) | (eligible[1] ? 2u : 0u);
            mBalanceAuthorityCorrection = "applied-stationary-support";
            return true;
        }
        mBalanceAuthorityCorrection = "no-feasible-bounded-leg-pose";
        return false;
    }


        void PassiveRagdollEntry::beginContactStep(std::uint64_t physicsStep, float duration)
    {
        std::scoped_lock lock(mContactMutex);
        mCurrentContactPhysicsStep = physicsStep;
        mContactStepDuration = duration;
        stepBalanceAuthority(physicsStep, duration);
        mStepContacts.clear();
        mBalanceContactObservations.clear();
        mBalanceFootGeometryComplete = { true, true };
        mBalanceComposedStep.reset();
        mBalanceComposedAngles = {};
        mBalanceComposedFeet = {};
        mBalanceComposedSource = "none";
        mStepWeaponResponses.clear();
        mWeaponContactVictimsStep.clear();
    }

}
