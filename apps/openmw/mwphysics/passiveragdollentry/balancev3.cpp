// PassiveRagdollEntry: balancev3 implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{

    // RAGDOLL_BAL3: what the controller sees and would choose, beside what
    // the plan did. At most 200 lines per actor per minute (a fight logs
    // twice a second plus its changes and plan steps). Stage 3 adds the
    // capsule (stage 4 needs its gap to the body) and `extra` (the step
    // and re-aim events' reason).
        void PassiveRagdollEntry::logBalanceV3(const char* event, const char* extra)
    {
        if (!verboseTelemetryEnabled()
            && (std::strcmp(event, "tick") == 0 || std::strcmp(event, "change") == 0))
            return;
        if (mBal3RateLines >= 200)
            return;
        ++mBal3RateLines;
        const auto& in = mBal3Input;
        const auto& estimate = mBal3.lastEstimate();
        const auto& l = in.mFeet[0].mPosition;
        const auto& r = in.mFeet[1].mPosition;
        const osg::Vec3f capsule = getPtr().getRefData().getPosition().asVec3();
        Log(Debug::Info) << "RAGDOLL_BAL3 actor=" << getPtr().getCellRef().getRefId() << " serial=" << mSerial
                         << " event=" << event << " com=" << in.mCom.GetX() << "," << in.mCom.GetY()
                         << " cap=" << estimate.mCapture.GetX() << "," << estimate.mCapture.GetY()
                         << " capsule=" << capsule.x() << "," << capsule.y()
                         << " facing=" << in.mFacing.GetX() << "," << in.mFacing.GetY() << " l=" << l.GetX() << ","
                         << l.GetY() << "," << l.GetZ() << " r=" << r.GetX() << "," << r.GetY() << "," << r.GetZ()
                         << " contact=" << in.mFeet[0].mContact << "," << in.mFeet[1].mContact << " "
                         << RagdollCore::describeBalanceV3(estimate, mBal3.lastChoice())
                         << " plan=" << (mStaggerPosture.active() ? 1 : 0)
                         << " reaction=" << (mBal3Reaction.running() ? 1 : 0) << (extra ? extra : "");
    }


    // The controller's input from this step's situation (mSituationCom is
    // already the whole-body centre of mass from every body's mass,
    // updateSituation) and feet. False: no reading this step.
        auto PassiveRagdollEntry::balanceV3Input(RagdollCore::BalanceV3Input& in) const -> bool
    {
        if (!mPowered || !mRagdoll || !mSituationKnown || !mLeftLeg || !mRightLeg || !mCurrentPhysicsPoseCaptured)
            return false;
        const auto left = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
        const auto right = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
        if (!left || !right)
            return false;
        in.mCom = mSituationCom;
        in.mComVelocity = mSituationVelocity;
        if (mSituation.mGroundUnderBody && mSituation.mBodyAboveGround > 1.0f)
            in.mComHeight = mSituation.mBodyAboveGround;
        in.mGravity = RagdollCore::UnitModel::GravityUnitsPerSecondSquared;
        const std::array<JPH::RVec3, 2> feet{ *left, *right };
        for (std::size_t side = 0; side < 2; ++side)
        {
            in.mFeet[side].mPosition = feet[side];
            in.mFeet[side].mContact = mSupportEstimate
                && (side == 0 ? mSupportEstimate->mLeftFootSupported : mSupportEstimate->mRightFootSupported);
            in.mFeet[side].mSwinging = mFootfallLibrary && mFootfallLibrary->feet()[side].mSwinging;
            // Stage 3: a foot Footfall holds planted counts as support
            // even when the contact estimate misses it (bench s3-a: a
            // lightly loaded planted foot read "no contact" and the
            // controller stepped seven times, the weight between the feet).
            if (balanceV3OwnsSteps() && !in.mFeet[side].mSwinging && footfallPinnedAt(side))
                in.mFeet[side].mContact = true;
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        in.mFacing = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
        in.mDesiredVelocity = JPH::Vec3(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        // Stage 7, the player: what his keys ask (the request is zeroed
        // while a hit stun or a plan runs, but he still holds the key),
        // and the capture point taken relative to it while he asks: a
        // body walking as asked is not falling (stage 6's rule for NPCs).
        if (balanceV7Player())
        {
            in.mDesiredVelocity = balanceV3Asked();
            in.mAskedMotion = in.mDesiredVelocity.Length() >= 15.0f;
        }
        // Stage 3, an NPC (BAL3_TUNE npc_asked; KNEEL.md): the same,
        // against what its AI asks (the request is zeroed while a plan
        // runs; the movement settings keep it), so a guard running as
        // asked is not read as falling.
        else if (balanceV6Footwork() || balanceV3NpcAsked())
        {
            in.mDesiredVelocity = balanceV3Asked();
            in.mAskedMotion = in.mDesiredVelocity.Length() >= 15.0f;
        }
        {
            const JPH::Vec3 lunge = currentStrikeLungeVelocity();
            if (lunge.LengthSq() > 1.0f && in.mDesiredVelocity.LengthSq() < lunge.LengthSq())
            {
                in.mDesiredVelocity = lunge;
                in.mAskedMotion = in.mDesiredVelocity.Length() >= 15.0f;
            }
            if (const JPH::Vec3 step = effectiveFootworkVelocity(in.mDesiredVelocity); step.LengthSq() > 1.0f)
            {
                in.mDesiredVelocity += step;
                in.mAskedMotion = in.mDesiredVelocity.Length() >= 15.0f;
            }
        }
        // The soft root's strength (0 once a fall is decided) scales the
        // reach; a held (kinematic) root counts as full strength.
        in.mStrength = mRagdoll->getSoftRoot().mEnabled ? std::clamp(mSoftRootStrength, 0.0f, 1.0f) : 1.0f;
        in.mFighting = false;
        const MWWorld::Ptr ptr = getPtr();
        if (!ptr.isEmpty() && ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            in.mFighting = stats.getDrawState() == MWMechanics::DrawState::Weapon
                && (ptr == MWMechanics::getPlayer() || stats.getAiSequence().isInCombat());
        }
        // Stage 6: a fighting NPC's stance is bladed (repairs aim at it).
        in.mBladed = in.mFighting && balanceV6Footwork();
        return true;
    }


    // Stage 2: the deferred knockdown, once per physics step. Its first
    // catch step has landed, or 0.35 s passed, or the plan ended: the
    // fall is decided as before, the plan stopped, and a body still
    // upright slumps along the blow at once (1:29.5 stood rootless for
    // 1.2 s; the give-up path's slump, reactions.inl slumpAfterGiveUp).
    // Open (bench v3-s2*-kd, 26 Nov): after the catch step the slump makes
    // an upright body buckle, but it does not go down: about 2 s later the
    // topple rehold (TOPPLE_REHOLD, up > 0.7) stands it up again. Leasing
    // the legs to 25% or even 5% did not change that, so something other
    // than the leg motors (the pelvis anchor or the upright holder: not
    // yet traced) carries the body after the root is cut.
        void PassiveRagdollEntry::stepKnockdownPending(float dt)
    {
        if (!mKnockdownPending)
            return;
        auto& p = *mKnockdownPending;
        p.mWaited += dt;
        if (mSoftRootToppled)
        {
            // Decided meanwhile by another route (the plan's give-up, a death).
            Log(Debug::Info) << "RAGDOLL_KNOCKDOWN_STEP actor=" << getPtr().getCellRef().getRefId()
                             << " serial=" << mSerial << " deferred=1 waited=" << p.mWaited
                             << " landed=" << p.mLanded << " slump=0 by=other";
            mKnockdownPending.reset();
            return;
        }
        bool swinging = false;
        if (mFootfallLibrary)
            for (const auto& foot : mFootfallLibrary->feet())
                swinging = swinging || foot.mSwinging;
        // Stage 3: the catch step is the controller's (its step count),
        // taken while the legs are dipped (BalanceV3Reaction::knockdown),
        // and the wait is the dip's. A body the dip already felled
        // (cannot capture) ended above (by=other).
        const bool v3 = balanceV3OwnsSteps();
        const int steps = v3 ? mBal3Steps : mStaggerPosture.stepsTaken();
        if (steps > p.mStepsAtStart && swinging)
            p.mSwung = true;
        if (p.mSwung && !swinging)
            p.mLanded = true;
        const float wait = v3 ? std::max(0.35f, mBal3.settings().mDipTime) : 0.35f;
        if (!p.mLanded && p.mWaited < wait && (v3 || mStaggerPosture.active()) && mPowered)
            return;
        const PendingKnockdown done = p;
        mKnockdownPending.reset();
        decideFall(done.mCause, done.mDirection);
        mStaggerPosture.stop();
        // Stage 3 (RECOVERY-DESIGN S3-2): the feet are held as after a
        // give-up (footfall.inl's GaveUp branch: no step, no new plan for
        // 1.5 s; the plan's steps after a knockdown held the body up).
        if (v3)
            mStaggerGaveUp = true;
        const bool slump = mControllerInput && mControllerInput->mTorsoUpDot > 0.8f;
        if (slump)
            slumpAfterGiveUp();
        if (slump && v3)
            tipAlongFall(done.mDirection); // stage 3 (research recovery-q1 B)
        Log(Debug::Info) << "RAGDOLL_KNOCKDOWN_STEP actor=" << getPtr().getCellRef().getRefId()
                         << " serial=" << mSerial << " deferred=1 waited=" << done.mWaited
                         << " landed=" << done.mLanded << " slump=" << slump;
    }


    // Once per physics step, after the legs and the stagger plan have
    // run (physicssystem.cpp, before prepareBalanceStep): the shadow
    // controller (stage 1) and the deferred knockdown (stage 2).
        void PassiveRagdollEntry::stepBalanceV3(float dt)
    {
        if (!RagdollCore::balanceV3At(1))
            return;
        tuneBalanceV7();
        if (RagdollCore::balanceV3At(2))
            stepKnockdownPending(dt);
        mBal3RateClock += dt;
        if (mBal3RateClock >= 60.0f)
        {
            mBal3RateClock = 0.0f;
            mBal3RateLines = 0;
        }
        // The stagger posture's steps and end, seen from here.
        const bool planActive = mStaggerPosture.active();
        const int planSteps = mStaggerPosture.stepsTaken();
        const bool planStep = planActive && planSteps > 0 && planSteps != mBal3PlanSteps;
        const bool planEnd = mBal3PlanActive && !planActive;
        mBal3PlanActive = planActive;
        mBal3PlanSteps = planActive ? planSteps : 0;
        // Stage 3: the hook ahead of the legs (stepBalanceV3Steps) already
        // updated the controller from this step's input; when it did not
        // run (braced or held legs, a fall), the shadow update below.
        const bool fresh = mBal3HookRan;
        mBal3HookRan = false;
        if (RagdollCore::balanceV3At(3) && !currentBodyLifecycle().mIsStandingControlled)
            endBalanceV3Reaction();
        RagdollCore::BalanceV3Input in;
        if (fresh)
            in = mBal3Input;
        else if (!balanceV3Input(in))
        {
            if (mBal3Running)
                mBal3.reset();
            mBal3Running = false;
            return;
        }
        mBal3Running = true;
        mBal3Input = in;
        const auto& choice = fresh ? mBal3.lastChoice() : mBal3.update(in, dt);
        // A reaction the hook did not step this time still runs its clock.
        if (!fresh && mBal3Reaction.running()
            && mBal3Reaction.step(choice.mReason,
                std::hypot(in.mComVelocity.GetX(), in.mComVelocity.GetY()), dt))
            finishBalanceV3Reaction("bal3");
        // A change of the wanted reason, held 2 steps (no flicker lines).
        if (choice.mReason == mBal3Logged)
            mBal3PendingSteps = 0;
        else if (choice.mReason == mBal3Pending && mBal3PendingSteps > 0)
        {
            if (++mBal3PendingSteps >= 2)
            {
                mBal3Logged = choice.mReason;
                mBal3PendingSteps = 0;
                logBalanceV3("change");
            }
        }
        else
        {
            mBal3Pending = choice.mReason;
            mBal3PendingSteps = 1;
        }
        if (planStep)
            logBalanceV3("plan_step");
        if (planEnd)
            logBalanceV3("plan_end");
        // Twice a second for a fighting NPC: the feet and the facing
        // outside the plans too (the 11-26 diagnosis had them only in
        // plan lines).
        mBal3TickClock += dt;
        if (mBal3TickClock >= 0.5f)
        {
            mBal3TickClock = 0.0f;
            if (in.mFighting && getPtr() != MWMechanics::getPlayer())
                logBalanceV3("tick");
        }
    }


    // ---- Stage 3: the controller owns the reaction steps -----------------

    // Stage 3 runs on powered NPCs; the player keeps today's steps until
    // stage 7 (BALANCE-V3-DESIGN.md: the player is migrated last;
    // STAGE7-PLAN.md: his own numbers, the early end while he walks,
    // repairs only when idle).
    // BAL3_TUNE feet_hold (field 38): planted feet held at their plant while V3 owns the steps.
        auto PassiveRagdollEntry::bal3FeetHold() const -> bool
    { return balanceV3OwnsSteps() && mBal3.settings().mFeetHold > 0.0f; }

        auto PassiveRagdollEntry::balanceV3OwnsSteps() const -> bool
    {
        if (!RagdollCore::balanceV3At(3) || !mPowered)
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty())
            return false;
        return ptr != MWMechanics::getPlayer() || RagdollCore::balanceV3At(7);
    }


    // ---- Stage 7: the player (STAGE7-PLAN.md) -----------------------------
    // The player's body under stage 3 (and, scoped, stage 4).
        auto PassiveRagdollEntry::balanceV7Player() const -> bool
    {
        if (!RagdollCore::balanceV3At(7) || !mPowered)
            return false;
        const MWWorld::Ptr ptr = getPtr();
        return !ptr.isEmpty() && ptr == MWMechanics::getPlayer();
    }

    auto PassiveRagdollEntry::balanceV3ReleaseBrake() -> float
    {
        static const auto brake_tuned = RagdollCore::tuned<float>([] {
            return std::clamp(RagdollCore::tuningNonNegativeFloat("OPENMW_RAGDOLL_BAL3_RELEASE_BRAKE", 1200.0f), 0.0f, 5000.0f);
        });
        return brake_tuned.get();
    }

        auto PassiveRagdollEntry::balanceV3Asked() const -> JPH::Vec3
    {
        const JPH::Vec3 queued(mQueuedInputVelocity.GetX(), mQueuedInputVelocity.GetY(), 0.0f);
        const float release = mBal3.settings().mAskedRelease;
        const int total = std::max(1, static_cast<int>(std::lround(std::max(0.0f, release) * 60.0f)));
        // OPENMW_RAGDOLL_BAL3_RELEASE_BRAKE (u/s^2; CHAOS-04, 18 Dec): the asked velocity taken out
        // of the capture point may shrink no faster than this. The keys' own ramp takes a 520 u/s
        // sprint to nothing in about 0.2 s, a body needs twice that, and the difference read as a
        // fall: the player was floored upright (bal3_cannot_capture, up 0.99) on letting go.
        // A turn or a reversal at the same speed passes through at once, as before.
        const float brake = balanceV3ReleaseBrake();
        if (brake > 0.0f && mBal3BrakeAt != mFixedSteps)
        {
            mBal3BrakeAt = mFixedSteps;
            const JPH::Vec3 target = mQueuedInputSpeed >= 15.0f ? queued : JPH::Vec3::sZero();
            const float held = mBal3BrakeVelocity.Length();
            const float least = held - brake / 60.0f;
            if (target.Length() >= least || held < 1.0f)
                mBal3BrakeVelocity = target;
            else
                mBal3BrakeVelocity = mBal3BrakeVelocity * (std::max(0.0f, least) / held);
        }
        const auto slower = [&](const JPH::Vec3& asked) {
            return brake > 0.0f && mBal3BrakeVelocity.LengthSq() > asked.LengthSq() ? mBal3BrakeVelocity : asked;
        };
        if (mQueuedInputSpeed >= 15.0f)
        {
            mBal3ReleaseVelocity = queued;
            mBal3ReleaseSteps = release > 0.0f ? total : 0;
            mBal3ReleaseAt = mFixedSteps;
            return slower(queued);
        }
        if (mBal3ReleaseSteps <= 0)
            return slower(JPH::Vec3::sZero());
        if (mBal3ReleaseAt != mFixedSteps)
        {
            mBal3ReleaseAt = mFixedSteps;
            --mBal3ReleaseSteps;
        }
        return slower(mBal3ReleaseVelocity * (static_cast<float>(mBal3ReleaseSteps) / static_cast<float>(total)));
    }

    // The controller and the reaction copy their settings when built; the
    // player's are swapped in once (BAL3_PLAYER_TUNE over his defaults).
    // Under Full Physical mode, both NPCs and the player also get quicker,
    // tighter capture-step response so fighters step under lateral shoves
    // instead of riding a 35-45 deg lean over stuck feet.
        void PassiveRagdollEntry::tuneBalanceV7()
    {
        const bool player7 = balanceV7Player();
        const bool fullPhys = fullPhysicalEnabled();
        if ((!player7 || mBal7Tuned) && (!fullPhys || mBal3FullPhysTuned))
            return;
        RagdollCore::BalanceV3Settings s
            = player7 ? RagdollCore::balanceV3PlayerSettings() : RagdollCore::balanceV3Settings();
        if (fullPhys)
        {
            s.mMargin = std::min(s.mMargin, 2.5f);
            // Keep mRestMargin generous enough (~5.5 u) that standing idle
            // settles cleanly without firing phantom stagger steps every 3 s.
            s.mRestMargin = std::min(s.mRestMargin, 5.5f);
            s.mSwingMin = std::min(s.mSwingMin, 0.16f);
            s.mSwingMax = std::min(s.mSwingMax, 0.27f);
            s.mRepairDelay = std::min(s.mRepairDelay, 0.14f);
            s.mTrailLift = std::max(s.mTrailLift, 26.0f);
            // Keep stagger reactions brisk so NPCs don't freeze in place
            // for 4 s after a blow.
            s.mReactionMax = std::min(s.mReactionMax, 1.5f);
            s.mEndHold = std::min(s.mEndHold, 0.12f);
            mBal3FullPhysTuned = true;
        }
        mBal3 = RagdollCore::BalanceController(s);
        mBal3Reaction = RagdollCore::BalanceV3Reaction(s);
        if (player7 && !mBal7Tuned)
        {
            mBal7Tuned = true;
            const auto& tuned = mBal3.settings();
            Log(Debug::Info) << "RAGDOLL_BAL7 actor=" << getPtr().getCellRef().getRefId() << " serial=" << mSerial
                             << " event=tuned reaction_max=" << tuned.mReactionMax << " end_hold=" << tuned.mEndHold
                             << " settle=" << tuned.mSettleSpeed << " repair_gap=" << tuned.mRepairGap
                             << " idle_repair=" << tuned.mIdleRepair << " swing=" << tuned.mSwingMin << "-"
                             << tuned.mSwingMax << " capsule=" << balanceV7CapsuleMode();
        }
    }

    // OPENMW_RAGDOLL_FULL_PHYSICAL: experimental fully-physical locomotion
    // prototype. Both player and NPCs run body-led capsules (BAL7_CAPSULE=2)
    // and ground-routed Stage 6 leg propulsion with stance-foot anchoring
    // and zero external pelvis tow while feet are planted.
        auto PassiveRagdollEntry::fullPhysicalEnabled() -> bool
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FULL_PHYSICAL");
            return text && std::atoi(text) > 0;
        });
        return on_tuned.get();
    }

    // OPENMW_RAGDOLL_FIGHT_STANCE (council of 18 Dec, 'the body leans and the steps catch up';
    // the lean and the deeper crouch came in on 16 Dec, the day the crouch shows in the play
    // records): the commanded fighting stance. NPC trunk lean forward (rad), the armed player's,
    // the NPC's crouch floor (u) and knee floor (degrees), the player's crouch and knee.
    auto PassiveRagdollEntry::fightStance() -> const std::array<float, 6>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 6>>([] {
            std::array<float, 6> v{ 0.0f, 0.11f, 4.0f, 22.0f, 7.5f, 28.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_FIGHT_STANCE", v);
            return v;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_BAL7_CAPSULE: the player's capsule at stage 7. 0 =
    // today's (the movement solver moves it from his keys); 1 (default) =
    // it follows his body while a balance reaction runs and while the
    // controller's step is in the air; 2 = always, as the NPCs'.
        auto PassiveRagdollEntry::balanceV7CapsuleMode() -> int
    {
        static const auto mode_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BAL7_CAPSULE");
            const int parsed = (text && *text) ? std::clamp(std::atoi(text), 0, 2) : 1;
            if (fullPhysicalEnabled() && parsed != 0)
                return 2;
            return parsed;
        });
        return mode_tuned.get();
    }

        auto PassiveRagdollEntry::balanceV7CapsuleFollows() const -> bool
    {
        if (!balanceV7Player())
            return false;
        const int mode = balanceV7CapsuleMode();
        return mode == 2 || (mode == 1 && (mBal3Reaction.running() || mBal3StepFoot.has_value()));
    }


    // ---- Stage 6: stance and footwork (root-causes part 2 section 6) ------
        auto PassiveRagdollEntry::balanceV6Footwork() const -> bool
    {
        if (!balanceV3OwnsSteps())
            return false;
        if (fullPhysicalEnabled())
            return true;
        return RagdollCore::balanceV3At(6) && getPtr() != MWMechanics::getPlayer();
    }

    // Stage 3+, an NPC outside stage 6's footwork, with BAL3_TUNE
    // npc_asked 1: its capture point and its reaction's settle are taken
    // relative to what its AI asks (balanceV3Input).
        auto PassiveRagdollEntry::balanceV3NpcAsked() const -> bool
    {
        return balanceV3OwnsSteps() && !balanceV6Footwork() && getPtr() != MWMechanics::getPlayer()
            && mBal3.settings().mNpcAsked > 0.5f;
    }

    // ... and fighting (a drawn weapon, its AI in combat): the bladed
    // stance (shield foot forward, knees bent) and step-and-drag.
        auto PassiveRagdollEntry::balanceV6Fighting() const -> bool
    {
        if (!balanceV6Footwork())
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        return stats.getDrawState() == MWMechanics::DrawState::Weapon && stats.getAiSequence().isInCombat();
    }


    // A blow landed (registerBlowV2): the reaction runs from here, whatever
    // its tier (no flinch line of dv 25 for steps: the capture point says
    // whether he steps).
        void PassiveRagdollEntry::noteBalanceV3Blow()
    {
        if (!balanceV3OwnsSteps())
            return;
        mBal3Reaction.start();
        mBal3Struck = true;
    }


    // Stage 3, the knockdown dice (hits.inl rollVanillaKnockdown): a "down"
    // roll dips the legs' strength, so the reach shrinks for
    // mDipTime and a marginal body cannot capture its weight and goes down
    // physically (balanceV3CannotCapture) while an upright one steps. With
    // knockdown_falls 1 (the default) an upright body is still felled after
    // its catch step or the dip, as at stage 2 (stepKnockdownPending), so
    // the dice keep their falls; the fall now really goes down (the
    // upright push is off while it is decided: balanceV3FallLimp, and the
    // rehold waits 4 s). True: deferred (or dipped only).
        auto PassiveRagdollEntry::deferKnockdownV3(const JPH::Vec3& along) -> bool
    {
        mBal3Reaction.knockdown();
        mBal3Struck = true;
        const float up = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        if (!(up > 0.9f))
            return false;
        // BAL3_TUNE knockdown_falls 0: the dip alone (the body falls only
        // by cannot capture, which now really falls: balanceV3FallLimp).
        if (!(mBal3.settings().mKnockdownFalls > 0.5f))
        {
            logBalanceV3("knockdown_dip");
            return true;
        }
        PendingKnockdown pending;
        pending.mDirection = { along.GetX(), along.GetY() };
        pending.mStepsAtStart = mBal3Steps;
        mKnockdownPending = pending;
        return true;
    }


    // The plan's end line for the bench (first plan end, the re-hit probe)
    // when the controller ends it: `end` = bal3 (the reaction is over),
    // timeout, or the cannot-capture fall.
        void PassiveRagdollEntry::logStaggerPlanEndV3(const char* end, const char* gaveUp)
    {
        const auto& e = mBal3.lastEstimate();
        const auto& in = mBal3Input;
        Log(Debug::Info) << "RAGDOLL_STAGGER_PLAN_END actor=" << getPtr().getCellRef().getRefId()
                         << " steps=" << mStaggerPosture.stepsTaken() << " capture_outside=" << (e.mMargin < 0.0f)
                         << " speed=" << std::hypot(in.mComVelocity.GetX(), in.mComVelocity.GetY())
                         << " capture_off=" << std::max(0.0f, -e.mMargin) << " lean=0 lead=0 recovery=0"
                         << " gave_up=" << (gaveUp ? gaveUp : "-") << " end=" << end
                         << " com=" << in.mCom.GetX() << "," << in.mCom.GetY() << "," << in.mCom.GetZ()
                         << " cap=" << e.mCapture.GetX() << "," << e.mCapture.GetY()
                         << " l=" << in.mFeet[0].mPosition.GetX() << "," << in.mFeet[0].mPosition.GetY() << ","
                         << in.mFeet[0].mPosition.GetZ() << " r=" << in.mFeet[1].mPosition.GetX() << ","
                         << in.mFeet[1].mPosition.GetY() << "," << in.mFeet[1].mPosition.GetZ()
                         << " contact=" << in.mFeet[0].mContact << in.mFeet[1].mContact << " source=bal3"
                         << staggerCapsuleTrace();
    }


    // The reaction is over (BalanceV3Reaction::step): the plan, which
    // only carried the reflex's posture and clock, ends with it and eases
    // its posture out (stop keeps it).
        void PassiveRagdollEntry::finishBalanceV3Reaction(const char* end)
    {
        if (mStaggerPosture.active())
        {
            logStaggerPlanEndV3(end);
            mStaggerPosture.stop();
        }
        mBal3Struck = false;
        logBalanceV3("reaction_end");
    }


    // A (RECOVERY-DESIGN S3-1): while a fall is decided and nothing
    // recovers it yet (no get-up, no blend back, no stumble catch, not a
    // paralysis), until the mode is Falling/Fallen or 2.5 s pass: no
    // upright push (ragdollstep.cpp, both composeUprightControl calls).
        auto PassiveRagdollEntry::balanceV3FallLimp() const -> bool
    {
        const auto lifecycle = currentBodyLifecycle();
        if (!balanceV3OwnsSteps() || lifecycle.mState != RagdollCore::BodyLifecycleState::FallingBrace
            || !(mFallDecidedTime < 2.5f))
            return false;
        if (mControllerOutput)
        {
            using M = RagdollCore::ActiveControllerMode;
            const M mode = mControllerOutput->mMode;
            if (mode != M::Standing && mode != M::Bracing && mode != M::Stumbling)
                return false;
        }
        return true;
    }


    // C: no rehold for a knockdown (or cannot-capture) fall before 4 s:
    // Morrowind's knockdown ends in the get-up (roothold.hpp mReholdAfter).
        void PassiveRagdollEntry::noteBalanceV3Fall(const char* cause)
    {
        const std::string_view c = cause ? cause : "";
        mBal3SlowRehold = balanceV3OwnsSteps() && (c == "knockdown" || c == "bal3_cannot_capture");
    }

        auto PassiveRagdollEntry::balanceV3ReholdAfter() const -> float
    { return mBal3SlowRehold && balanceV3OwnsSteps() ? 4.0f : 1.5f; }


    // B: tip the trunk along the fall (spine, neck, head, as the paralyze
    // push does), or a body whose catch step landed under it crumples
    // straight down onto its knees.
        void PassiveRagdollEntry::tipAlongFall(const RagdollCore::BalanceVec2& direction)
    {
        if (!mRagdoll || !mRuntimeProfile)
            return;
        const JPH::Vec3 along = JPH::Vec3(direction.mX, direction.mY, 0.0f).NormalizedOr(-reactionForward());
        std::vector<float> share(mRuntimeProfile->mBodies.size(), 0.0f);
        for (std::size_t i = 0; i < share.size(); ++i)
        {
            const std::string& name = mRuntimeProfile->mBodies[i].mName;
            if (name.find("spine") != std::string::npos || name == "neck" || name == "head")
                share[i] = 1.0f;
        }
        // OPENMW_RAGDOLL_KNOCKDOWN_TIP = u/s (80; 0 = off), RECOVERY-DESIGN S3-3.
        static const auto tip_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_KNOCKDOWN_TIP");
            const float value = text ? static_cast<float>(std::atof(text)) : 80.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 400.0f) : 80.0f;
        });
        if (tip_tuned.get() > 0.0f)
            mRagdoll->addLinearVelocity(along * tip_tuned.get(), share);
    }


    // A fall or a lost body: no reaction, no step in the air of ours.
        void PassiveRagdollEntry::endBalanceV3Reaction()
    {
        mBal3Reaction.reset();
        mBal3StepFoot.reset();
        mBal3CannotSteps = 0;
        mBal3CannotTime = 0.0f;
        mBal3SevereLeanTime = 0.0f;
        mBal3Struck = false;
        mBal3FirstCatch = false;
        mBal3StepShaped = false;
    }


    // ==== CANNOT CAPTURE (stage 3) ======================================
    // The controller finds no step, nor chain of mChainSteps steps, that
    // catches the weight during a reaction. First the stumble catch (a
    // knee and a hand along the capture direction, RECOVERY-DESIGN S3-6:
    // balanceV3StumbleCatch); if its judge refuses (too far gone, too
    // tired, moving 60-105 u/s where catches miss), today's fall along the
    // capture direction, as the plan's give-up did (decideFall, the
    // give-up hold that stops the steps, the slump, the tip along the
    // fall; with no upright push while it is decided: balanceV3FallLimp).
    // Keep this the one place that decides it.
        void PassiveRagdollEntry::balanceV3CannotCapture(const RagdollCore::FootfallInput& input)
    {
        const auto& e = mBal3.lastEstimate();
        const auto& in = mBal3Input;
        const RagdollCore::BalanceVec2 direction{ static_cast<float>(e.mCapture.GetX() - in.mCom.GetX()),
            static_cast<float>(e.mCapture.GetY() - in.mCom.GetY()) };
        if (balanceV3StumbleCatch(input, direction))
            return;
        logBalanceV3("cannot_capture");
        if (mStaggerPosture.active())
        {
            logStaggerPlanEndV3("gave_up", "bal3");
            mStaggerPosture.stop();
        }
        if (decideFall("bal3_cannot_capture", direction))
        {
            mStaggerGaveUp = true;
            refreshBodyLifecycle(0.0f);
            slumpAfterGiveUp();
            tipAlongFall(direction);
        }
        endBalanceV3Reaction();
    }


    // S3-6: the stumble catch as the cannot-capture route. Its "gave up"
    // input (the controller has decided: no after-hit or lean lines) but
    // the 60-105 u/s refusal kept (catches at that speed missed half the
    // time, catch-misses.md); the fall direction is the capture point's.
    // True: the catch owns the feet from the next step (stepStumbleCatch
    // runs ahead of this controller); its "fell" outcome decides the fall.
        auto PassiveRagdollEntry::balanceV3StumbleCatch(const RagdollCore::FootfallInput& input, const RagdollCore::BalanceVec2& direction) -> bool
    {
        const auto& settings = stumbleCatchSettingsHere();
        std::array<RagdollCore::StaggerFoot, 2> feet;
        if (!settings.mEnabled || mStumbleCatch.active() || mStumbleCooldown > 0.0f || stumbleCatchBlocked()
            || !currentBodyLifecycle().mAllowsStumbleCatch || !staggerFeet(input, feet))
            return false;
        auto catchIn = stumbleCatchInput(feet, true);
        catchIn.mFallDirection = JPH::Vec3(direction.mX, direction.mY, 0.0f).NormalizedOr(catchIn.mFallDirection);
        const float speed = std::hypot(catchIn.mVelocity.GetX(), catchIn.mVelocity.GetY());
        const bool band = settings.mNoCatchHigh > settings.mNoCatchLow && speed >= settings.mNoCatchLow
            && speed < settings.mNoCatchHigh;
        std::optional<RagdollCore::StumbleCatchChoice> choice;
        if (!band)
            choice = RagdollCore::judgeStumbleCatch(catchIn, settings);
        if (!choice)
        {
            Log(Debug::Info) << "RAGDOLL_BAL3 actor=" << getPtr().getCellRef().getRefId() << " serial=" << mSerial
                             << " event=catch_refused speed=" << speed << " band=" << band
                             << " up=" << catchIn.mTorsoUpDot << " lean=" << catchIn.mLean;
            return false;
        }
        choice->mCause = "cannot_capture";
        logBalanceV3("cannot_capture", " route=catch");
        if (mStaggerPosture.active())
        {
            logStaggerPlanEndV3("gave_up", "bal3_catch");
            mStaggerPosture.stop();
        }
        endBalanceV3Reaction();
        beginStumbleCatch(input, *choice, catchIn);
        return true;
    }


    // Stage 3, once per physics step ahead of the legs' catches (footfall.inl
    // stepAheadOfCatches, so before Footfall, from this step's input).
    // 0: not ours this step (walking under the actor's own input with no
    // reaction: the gait and its catches); 1: ours with nothing to
    // command (at rest and balanced: Footfall's tidy-up runs, the
    // standing, stage and stuck catches do not); 2: commanded (a step, a
    // re-aim or the held clock of a reaction).
    // What stands aside here: the stagger plan's own steps, STEP_NEED, its
    // recovery and give-up margins and the guard step caps (the plan only
    // carries posture and clock: StaggerPlan::carry); the standing, stage
    // and stuck catches and PGC_STUMBLE (no catch runs while this owns the
    // feet); poise debt (reactions.inl beginStaggerPlan).
        auto PassiveRagdollEntry::stepBalanceV3Steps(const RagdollCore::FootfallInput& input) -> int
    {
        using Reason = RagdollCore::BalanceV3Reason;
        const float dt = input.mDt;
        tuneBalanceV7();
        const bool player7 = balanceV7Player();
        mBal7Idle = mQueuedInputSpeed < 15.0f ? mBal7Idle + dt : 0.0f;
        // Stagger reflex posture envelope and clock (owned alongside BAL3).
        const bool planWas = mStaggerPosture.active();
        if (mStaggerPosture.tick(dt))
            logStaggerPlanEndV3("timeout");
        mStaggerSincePlan = planWas ? 0.0f : mStaggerSincePlan + dt;
        mStaggerSincePlanStart += dt;
        if (planWas)
            mShapePlanStep = mFixedSteps; // RXN2_SHAPE: the plan ran this step
        // BAL3_SETTLE, BAL3_STEP_SHAPE: a stagger began since the last step (reactions.cpp
        // beginStaggerReaction, where mBal3Struck is set: a blow, a teeter, a landing).
        // StaggerPosture::start() zeroes the posture's age, which the tick above then grows
        // by dt: an active posture whose age did not grow is a new one.
        bool struckNow = false;
        {
            const float age = mStaggerPosture.active() ? mStaggerPosture.age() : -1.0f;
            struckNow = age >= 0.0f && (mBal3PostureAge < 0.0f || age < mBal3PostureAge + 0.5f * dt);
            mBal3PostureAge = age;
            if (struckNow)
            {
                mBal3BlowSinceLanding = true;
                mBal3FirstCatch = true;
            }
            else if (age < 0.0f)
                mBal3FirstCatch = false;
        }
        mBal3ReaimClock += dt;
        mBal6RateClock += dt;
        if (mBal6RateClock >= 60.0f)
        {
            mBal6RateClock = 0.0f;
            mBal6RateLines = 0;
        }
        if (!mFootfallLibrary || !input.mEligible || !currentBodyLifecycle().mAllowsBal3Steps)
        {
            endBalanceV3Reaction();
            return 0;
        }
        RagdollCore::BalanceV3Input in;
        if (!balanceV3Input(in))
        {
            endBalanceV3Reaction();
            return 0;
        }
        const auto& feet = mFootfallLibrary->feet();
        for (std::size_t side = 0; side < 2; ++side)
            in.mFeet[side].mPhase = feet[side].mPhase;
        in.mStrength = mBal3Reaction.strength(in.mStrength);
        in.mCaptureSteps = static_cast<int>(mBal3.settings().mChainSteps);
        // Stage 6: step-and-drag while bladed and asked to move slower
        // than shuffle_max (left again 15% above it), not in a reaction.
        {
            const float asked = std::hypot(in.mDesiredVelocity.GetX(), in.mDesiredVelocity.GetY());
            const float most = mBal3.settings().mShuffleMax * (mBal6Shuffling ? 1.15f : 1.0f);
            mBal6Shuffling = in.mBladed && asked >= 15.0f && asked <= most;
            in.mFootwork = mBal6Shuffling && !mBal3Reaction.running();
            in.mAskedMotion = (balanceV6Footwork() || player7 || balanceV3NpcAsked()) && asked >= 15.0f;
        }
        mBal7Asked = player7 && in.mAskedMotion;
        mBal3Input = in;
        mBal3Running = true;
        mBal3HookRan = true;
        const RagdollCore::BalanceV3Choice choice = mBal3.update(in, dt);
        const float comSpeed = std::hypot(in.mComVelocity.GetX(), in.mComVelocity.GetY());
        // A stagger reaction of any cause (a blow, a teeter, a landing) starts BAL3.
        if (mStaggerPosture.active() && !mBal3Reaction.running())
        {
            mBal3Reaction.start();
            mBal3Struck = true;
        }
        // Stage 6: a body asked to move settles once it moves as asked
        // (its speed past the request's, not its whole speed): at stage 3
        // a reaction caught while the AI walked ran its whole 4 s, the
        // gait held, and the fighting stance and step-and-drag never came
        // back between exchanges (fight-s6r1: 2-7 footwork steps a fight).
        // Stage 7: the player's too, against what his keys ask (STAGE7-PLAN
        // item 1); and while he asks, the reaction ends as soon as the
        // weight is caught (BalanceV3Reaction::step's askedMargin).
        float settleSpeed = comSpeed;
        if (balanceV6Footwork() || player7 || balanceV3NpcAsked())
        {
            const JPH::Vec3 asked(in.mDesiredVelocity.GetX(), in.mDesiredVelocity.GetY(), 0.0f);
            const JPH::Vec3 body(in.mComVelocity.GetX(), in.mComVelocity.GetY(), 0.0f);
            if (asked.Length() >= 15.0f)
            {
                const JPH::Vec3 along = asked.Normalized();
                settleSpeed = (body - along * std::clamp(body.Dot(along), 0.0f, asked.Length())).Length();
            }
        }
        const Reason clockReason = choice.mReason == Reason::Footwork ? Reason::None : choice.mReason;
        const auto& estimateNow = mBal3.lastEstimate();
        // BAL3_TUNE asked_end (field 32): an NPC asked to move ends its reaction the player's way.
        const bool askedEnd = mBal7Asked || (in.mAskedMotion && mBal3.settings().mAskedEnd > 0.5f);
        const float askedMargin = askedEnd && estimateNow.mValid ? estimateNow.mMargin
                                                                 : std::numeric_limits<float>::quiet_NaN();
        const float reactionAge = mBal3Reaction.age();
        if (mBal3Reaction.step(clockReason, settleSpeed, dt, askedMargin))
        {
            if (player7)
                Log(Debug::Info) << "RAGDOLL_BAL7 actor=" << getPtr().getCellRef().getRefId()
                                 << " serial=" << mSerial << " event=reaction_end age=" << reactionAge + dt
                                 << " asked=" << mBal7Asked << " margin=" << estimateNow.mMargin
                                 << " settle=" << settleSpeed << " speed=" << comSpeed;
            finishBalanceV3Reaction("bal3");
        }
        const bool reaction = mBal3Reaction.running();

        // Our step in the air: swung, landed (the bench's foot-down line).
        const bool swinging = feet[0].mSwinging || feet[1].mSwinging;
        mBal3SinceLanding = mBal3WasSwinging && !swinging ? 0.0f : mBal3SinceLanding + dt;
        if (mBal3WasSwinging && !swinging)
        {
            // BAL3_SETTLE: the settle beat counts from this landing.
            // A stagger that began while this foot was in the air still has its first catch
            // step to come: the beat does not hold that one (review of 18 Dec).
            mBal3BlowSinceLanding = struckNow || mBal3FirstCatch;
            mBal3SettleHeld = 0;
        }
        mBal3WasSwinging = swinging;
        if (kicking() && !reaction && mBal3StepFoot && mBal3StepReason != Reason::Capture)
            mBal3StepFoot.reset();
        if (mBal3StepFoot)
        {
            const std::size_t foot = *mBal3StepFoot;
            mBal3StepAge += dt;
            if (feet[foot].mSwinging)
                mBal3StepSwung = true;
            else if (mBal3StepSwung || mBal3StepAge > 0.1f)
            {
                if (mBal3StepSwung && mBal3StepReason != Reason::Footwork)
                {
                    const auto& at = in.mFeet[foot].mPosition;
                    const auto& e = mBal3.lastEstimate();
                    Log(Debug::Info) << "RAGDOLL_STAGGER_STEP_LANDED actor=" << getPtr().getCellRef().getRefId()
                                     << " foot=" << foot << " at=" << at.GetX() << "," << at.GetY() << "," << at.GetZ()
                                     << " planned=" << mBal3StepTarget.GetX() << "," << mBal3StepTarget.GetY()
                                     << " miss=" << std::hypot(at.GetX() - mBal3StepTarget.GetX(), at.GetY() - mBal3StepTarget.GetY())
                                     << " apart=" << std::hypot(in.mFeet[0].mPosition.GetX() - in.mFeet[1].mPosition.GetX(),
                                            in.mFeet[0].mPosition.GetY() - in.mFeet[1].mPosition.GetY())
                                     << " width=" << e.mStanceWidth << " com=" << in.mCom.GetX() << "," << in.mCom.GetY()
                                     << " cap=" << e.mCapture.GetX() << "," << e.mCapture.GetY() << " speed=" << comSpeed
                                     << " source=bal3" << staggerCapsuleTrace();
                }
                if (mBal3StepSwung && mBal3StepReason == Reason::Capture)
                    mBal3Reaction.captureLanded();
                if (mBal3StepSwung && mBal3StepReason != Reason::Footwork)
                    mBal3Reaction.stepLanded();
                mBal3StepFoot.reset();
            }
        }

        // Walking under the actor's own input, no reaction: the gait's.
        // Stage 6: step-and-drag is ours too (the gait's clock held).
        const bool atRest = mQueuedInputSpeed < 15.0f;
        const bool footwork = in.mFootwork && !reaction;
        // Stage 7: the player's repairs at rest wait until he has been
        // idle for idle_repair (0.5 s): the stop after a key release stays
        // the gait's, as today (a step he did not ask for shows under the
        // camera). A capture step at rest does not wait (walk-7r1a,
        // STAGGER-01 approach front heavy: the approach stopped on crossed
        // feet, the capture step came 0.5 s late and he fell).
        const bool idle = !player7 || mBal7Idle + 1e-4f >= mBal3.settings().mIdleRepair;
        const bool captureNow = choice.mReason == Reason::Capture || choice.mReason == Reason::CannotCapture;
        const float torsoUpDot = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        // Only fire emergency moving capture when slow (< 95 u/s) and
        // shoved well outside support — OR when actually pitched into a
        // real physical lean (torsoUpDot < 0.88, > ~28 deg tilt) with deep
        // margin overrun so upright sprinters on bridges/slopes are never tripped.
        // Whole-body ankle lean check: even when spine motors keep torsoUpDot ~0.94,
        // a wide horizontal offset from support midpoint to COM during 145 u/s strafing
        // (6:23.7, 9:49.8) means the legs are tilting as a diagonal block and must step now.
        const JPH::Vec3 ankleSpan = (JPH::Vec3(in.mFeet[0].mPosition - in.mCom)
            + JPH::Vec3(in.mFeet[1].mPosition - in.mCom)) * 0.5f;
        const float ankleLeanRatio = std::hypot(ankleSpan.GetX(), ankleSpan.GetY())
            / std::max(35.0f, std::abs(ankleSpan.GetZ()));
        const float askedHorizSpeed = std::hypot(in.mDesiredVelocity.GetX(), in.mDesiredVelocity.GetY());
        // BAL3_EPISODE_GATE (film of 20 Dec 14:06, 0:59: for 3 s after a blow an enemy's own
        // walking push passed the slow-shove gate as a shove): with it on, the episode alone does
        // not count once he asks to move and the blow is `quiet` seconds old.
        const bool episodeDisturbs = RagdollCore::balanceV3EpisodeDisturbs(
            RagdollCore::balanceV3EpisodeGate(), mScopedEpisode, askedHorizSpeed, mScopedTime);
        const bool npcDisturbed = episodeDisturbs || mHitStun.active() || mStaggerPosture.active()
            || comSpeed > askedHorizSpeed + 45.0f;
        // BAL7_LEAN_CAPTURE (duel film of 18 Dec, 0:29: the player reversed at 318 u/s with a foot
        // in the air and fell with no catch step): 1 = the player's body may use the severe-lean
        // capture below as the NPCs' do. 0 = as before (never).
        static const auto playerLean_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BAL7_LEAN_CAPTURE");
            return text && std::atof(text) > 0.0;
        });
        const bool leanCaptureBody = !player7 || playerLean_tuned.get();
        const bool slowShoveCapture = fullPhysicalEnabled() && !player7 && captureNow && npcDisturbed
            && comSpeed < 165.0f && mQueuedInputSpeed < 175.0f
            && estimateNow.mValid
            && ((comSpeed < 95.0f && mQueuedInputSpeed < 110.0f && estimateNow.mPredictedMargin < -14.0f)
                || (ankleLeanRatio > 0.33f && estimateNow.mMargin < -9.5f)
                || estimateNow.mMargin < -14.5f
                || (comSpeed < 135.0f && estimateNow.mPredictedMargin < -20.0f));
        const bool runningUpright = askedHorizSpeed > 90.0f && !npcDisturbed && torsoUpDot >= 0.85f;
        const bool severeLeanCapture = fullPhysicalEnabled() && leanCaptureBody && captureNow
            && estimateNow.mValid
            && (runningUpright
                    ? (ankleLeanRatio > 0.62f && estimateNow.mMargin < -24.0f)
                    : ((torsoUpDot < 0.88f || ankleLeanRatio > 0.42f)
                        && (estimateNow.mMargin < -16.0f || estimateNow.mPredictedMargin < -28.0f)));
        if (!player7 && estimateNow.mValid && torsoUpDot < 0.85f && estimateNow.mMargin < -28.0f
            && !mSoftRootToppled)
            mBal3SevereLeanTime += dt;
        else
            mBal3SevereLeanTime = 0.0f;
        if (mBal3SevereLeanTime >= 0.45f)
        {
            Log(Debug::Info) << "RAGDOLL_BAL3 actor=" << getPtr().getCellRef().getRefId() << " serial=" << mSerial
                             << " event=severe_lean_fall margin=" << estimateNow.mMargin
                             << " up=" << torsoUpDot << " held=" << mBal3SevereLeanTime;
            mBal3SevereLeanTime = 0.0f;
            balanceV3CannotCapture(input);
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            command.mNoAnchorSettle = true;
            commandFootfall(command);
            return 2;
        }
        if (!reaction && (!atRest || (!idle && !captureNow)) && !footwork && !slowShoveCapture
            && !severeLeanCapture)
        {
            mBal3CannotSteps = 0;
            mBal3CannotTime = 0.0f;
            // The gait's (BAL3_TUNE gait_alternate, field 48: its overrun lifts alternate the feet)
            if (mBal3.settings().mGaitAlternate > 0.5f || mBal3.settings().mSettleAlternate > 0.5f)
            {
                RagdollCore::FootfallCommand command;
                command.mGaitAlternate = mBal3.settings().mGaitAlternate > 0.5f;
                command.mSettleAlternate = mBal3.settings().mSettleAlternate > 0.5f;
                commandFootfall(command);
            }
            return 0;
        }
        mStepWhy = "bal3";
        // Which gate let the controller's step in, and what counted the body as disturbed (the
        // step line; duel film of 18 Dec: catch steps with no blow, the voices named three gates).
        const char* const stepGate = reaction ? "reaction"
            : severeLeanCapture ? "severe_lean" : slowShoveCapture ? "slow_shove" : footwork ? "footwork" : "rest";
        const char* const disturbedBy = episodeDisturbs ? "episode"
            : mHitStun.active() ? "hitstun" : mStaggerPosture.active() ? "posture"
            : comSpeed > askedHorizSpeed + 45.0f ? "speed" : mScopedEpisode ? "episode_waived" : "none";
        // A dodge or kick in progress keeps the feet unless a blow has started a reaction.
        if (!reaction && (mDodgeFollow || mDodgeTime > 0.0f || kicking()))
            return 1;
        // BAL3_TUNE rest_margin (field 45, 27 Nov): at rest, nearly still and no reaction, a
        // capture step needs the weight this much further out than the margin; a weight just
        // past it is a lean, not a loss (with the feet held, an idle body crept forward one
        // foot every 1-2 s at -5 to -8 u). A body moving faster than still_speed steps as before.
        if (!reaction && atRest && choice.mReason == Reason::Capture)
        {
            const auto& s3 = mBal3.settings();
            if (s3.mRestMargin > 0.0f && comSpeed < s3.mStillSpeed
                && mBal3.lastEstimate().mPredictedMargin > -(s3.mMargin + s3.mRestMargin))
                return 1;
        }

        // Cannot capture, held two steps (no one-step flicker), during a
        // reaction begun by a blow (not by a balance step at rest) and not while the actor asks to move (a moving body's
        // capture point leads its feet by its own speed: the plan's
        // give-up hold, reactions.inl holdGiveUp). At rest without a blow
        // the best clamped step is taken instead.
        const bool cannot = choice.mReason == Reason::CannotCapture
            || (choice.mReason == Reason::Swinging && choice.mCannotCapture);
        // BAL3_RELEASE_BRAKE (CHAOS-04, 18 Dec): the give-up clock runs only once the body has had
        // time to brake (the asked velocity has left the capture point), not through an asked
        // sprint whose trailing feet read "cannot capture" and floored the player the moment the
        // keys were let go (held 0.2-1.0 s, up 0.99, capture point within 30 u of the weight).
        const bool braked = balanceV3ReleaseBrake() <= 0.0f || (atRest && !in.mAskedMotion);
        mBal3CannotSteps = cannot && braked ? mBal3CannotSteps + 1 : 0;
        mBal3CannotTime = cannot && braked ? mBal3CannotTime + dt : 0.0f;
        // ... and only once the reaction's catch steps have really failed
        // (BAL3_TUNE give_up_steps, give_up_hold; KNEEL.md): until then
        // the best clamped step below is taken toward the weight.
        if (cannot && reaction && mBal3Struck && atRest && mBal3CannotSteps >= 2
            && RagdollCore::balanceV3GivesUp(mBal3.settings(), mBal3Reaction.stepsLanded(), mBal3CannotTime))
        {
            Log(Debug::Info) << "RAGDOLL_BAL3 actor=" << getPtr().getCellRef().getRefId() << " serial=" << mSerial
                             << " event=give_up landed=" << mBal3Reaction.stepsLanded()
                             << " held=" << mBal3CannotTime << " age=" << mBal3Reaction.age();
            balanceV3CannotCapture(input);
            RagdollCore::FootfallCommand command;
            command.mHoldClock = true;
            command.mNoAnchorSettle = true;
            commandFootfall(command);
            return 2;
        }

        const bool ownSwing = mBal3StepFoot.has_value();
        const bool repairWanted = choice.mReason == Reason::Repair && mBal3Reaction.repairAllowed() && idle;
        const bool captureWanted = choice.mReason == Reason::Capture || choice.mReason == Reason::CannotCapture;
        const bool footworkWanted = footwork && choice.mReason == Reason::Footwork;
        // (Step-and-drag with nothing to step still holds the gait.)
        if (!reaction && !ownSwing && !captureWanted && !repairWanted && !footworkWanted && !footwork)
        {
            // balanced at rest: Footfall's own tidy-up (BAL3_TUNE settle_alternate, field 47:
            // alternating its settle steps)
            if (mBal3.settings().mSettleAlternate > 0.5f || mBal3.settings().mGaitAlternate > 0.5f)
            {
                RagdollCore::FootfallCommand command;
                command.mSettleAlternate = mBal3.settings().mSettleAlternate > 0.5f;
                command.mGaitAlternate = mBal3.settings().mGaitAlternate > 0.5f;
                commandFootfall(command);
            }
            return 1;
        }

        // Footfall executes: its own steps held (no gait lift, anchor
        // settle, spot error or heading turn while this wants a step or a
        // reaction runs), swings landing on contact (1:19.7: a swing ended
        // on its timer 17 u into a 46 u cross-over, beside the other foot).
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        command.mNoAnchorSettle = true;
        command.mContactLand = std::array<float, 3>{ 0.6f, 0.2f, 0.7f };
        const auto grounded = [&](const JPH::RVec3& target, std::size_t foot) {
            const auto ground = input.mGround(target, input.mActorZ);
            return JPH::RVec3(target.GetX(), target.GetY(), ground ? *ground : in.mFeet[foot].mPosition.GetZ());
        };
        const float footworkDebounce = askedHorizSpeed < 60.0f ? 0.16f : 0.06f;
        // BAL3_SETTLE (17 Dec: a new catch step started 0.03 s after a landing, 5-7 small quick
        // steps after one blow): within the settle beat of the last landing a new catch or repair
        // step waits unless the body is really going (the margin, the speed), the controller
        // cannot capture, or a new stagger began since that landing. The 0.03 s floor stays.
        const bool stepReady = (captureWanted || repairWanted) && choice.mStep && choice.mFoot >= 0 && !swinging
            && mBal3SinceLanding >= 0.03f;
        const bool settleHolds = stepReady
            && RagdollCore::balanceV3SettleHolds(RagdollCore::balanceV3Settle(), mBal3SinceLanding,
                estimateNow.mMargin, comSpeed, cannot, mBal3BlowSinceLanding);
        if (settleHolds)
            ++mBal3SettleHeld;
        // BAL3_STEP_SHAPE: the first catch step of a struck stagger (its landing limits along
        // and across the push, its longer swing, its landing frozen late in the swing).
        const auto& stepShape = RagdollCore::balanceV3StepShape();
        // The shaped step's reach from the centre of mass is taken from where the body will be
        // at touchdown (review of 18 Dec: from the body's place at take-off, the longer 0.34 s
        // swing landed short of a body moving faster than about 105 u/s). At most 45 u ahead.
        const auto comAtTouchdown = [&](float seconds) {
            JPH::Vec3 lead(in.mComVelocity.GetX(), in.mComVelocity.GetY(), 0.0f);
            lead *= std::clamp(seconds, 0.0f, 1.0f);
            const float length = lead.Length();
            if (!std::isfinite(length))
                return JPH::RVec3(in.mCom);
            if (length > 45.0f)
                lead *= 45.0f / length;
            return JPH::RVec3(in.mCom + lead);
        };
        const bool shapedSwing = stepShape.on() && ownSwing && mBal3StepShaped && mBal3StepReason == Reason::Capture;
        const bool reaimFrozen = shapedSwing && choice.mFoot >= 0
            && *mBal3StepFoot == static_cast<std::size_t>(choice.mFoot)
            && feet[*mBal3StepFoot].mPhase >= stepShape.mFreeze;
        if (footworkWanted && choice.mStep && choice.mFoot >= 0 && !swinging && mBal3SinceLanding >= footworkDebounce)
        {
            // Stage 6, a step-and-drag step: the controller's foot to its
            // bladed spot ahead; not a reaction, no stagger-step line.
            const auto foot = static_cast<std::size_t>(choice.mFoot);
            const JPH::RVec3 target = grounded(choice.mTarget, foot);
            command.mSwingNow = foot;
            command.mSwingTime = choice.mSwingTime;
            command.mLanding[foot] = target;
            mBal3StepFoot = foot;
            mBal3StepReason = Reason::Footwork;
            mBal3StepTarget = target;
            mBal3ReaimLogged = target;
            mBal3StepAge = 0.0f;
            mBal3StepSwung = false;
            ++mBal6Steps;
            if (mBal6RateLines < 120)
            {
                ++mBal6RateLines;
                const auto& e = mBal3.lastEstimate();
                Log(Debug::Info) << "RAGDOLL_FOOTWORK actor=" << getPtr().getCellRef().getRefId()
                                 << " serial=" << mSerial << " n=" << mBal6Steps << " foot=" << foot
                                 << " from=" << in.mFeet[foot].mPosition.GetX() << ","
                                 << in.mFeet[foot].mPosition.GetY() << " to=" << target.GetX() << ","
                                 << target.GetY() << " asked=" << std::hypot(in.mDesiredVelocity.GetX(), in.mDesiredVelocity.GetY())
                                 << " speed=" << comSpeed << " width=" << e.mStanceWidth
                                 << " length=" << e.mStanceLength << " pmargin=" << e.mPredictedMargin;
            }
        }
        else if (stepReady && !settleHolds)
        {
            // A new step: the controller's foot, landing and swing time.
            const auto foot = static_cast<std::size_t>(choice.mFoot);
            // Keep BAL3 capture/repair steps within realistic stride span (never a 75+ u cartoon split):
            // 52 u from the other foot, 44 u from the centre of mass (balanceV3LimitLanding), or for a
            // struck stagger's first catch step BAL3_STEP_SHAPE's limits along and across the push.
            const bool shaped = stepShape.on() && !repairWanted && mBal3FirstCatch && mBal3Struck
                && mStaggerPosture.active();
            const JPH::Vec3 push = shaped ? mStaggerPosture.direction() : JPH::Vec3::sZero();
            bool limited = false;
            const float swingTime = shaped ? std::max(choice.mSwingTime, stepShape.mSwing) : choice.mSwingTime;
            const JPH::RVec3 clampedTarget = RagdollCore::balanceV3LimitLanding(choice.mTarget,
                in.mFeet[1u - foot].mPosition, shaped ? comAtTouchdown(swingTime) : JPH::RVec3(in.mCom),
                shaped ? &stepShape : nullptr, push, &limited);
            const JPH::RVec3 target = grounded(clampedTarget, foot);
            command.mSwingNow = foot;
            command.mSwingTime = swingTime;
            command.mLanding[foot] = target;
            mBal3StepFoot = foot;
            mBal3StepShaped = shaped;
            mBal3StepPush = push;
            if (!repairWanted)
                mBal3FirstCatch = false;
            mBal3StepReason = repairWanted ? Reason::Repair : Reason::Capture;
            mBal3StepTarget = target;
            mBal3ReaimLogged = target;
            mBal3StepAge = 0.0f;
            mBal3StepSwung = false;
            ++mBal3Steps;
            ++mCatchStepCount;
            if (mStaggerPosture.active())
            {
                mStaggerPosture.noteStep();
                ++mStaggerPlanSteps;
            }
            mShapeIssued = static_cast<int>(foot);
            if (repairWanted)
                mBal3Reaction.repairTaken();
            else
            {
                mBal3Reaction.start(); // a balance step at rest is a reaction too (one repair after)
                mBal3Reaction.captureIssued();
            }
            const auto& e = mBal3.lastEstimate();
            // The bench's foot-off line (reaction_bench.py reads RAGDOLL_STAGGER_STEP).
            Log(Debug::Info) << "RAGDOLL_STAGGER_STEP actor=" << getPtr().getCellRef().getRefId()
                             << " n=" << mBal3Steps << " foot=" << foot
                             << " planned=" << target.GetX() << "," << target.GetY()
                             << " from=" << in.mFeet[foot].mPosition.GetX() << "," << in.mFeet[foot].mPosition.GetY()
                             << " other=" << in.mFeet[1 - foot].mPosition.GetX() << ","
                             << in.mFeet[1 - foot].mPosition.GetY() << " com=" << in.mCom.GetX() << ","
                             << in.mCom.GetY() << " cap=" << e.mCapture.GetX() << "," << e.mCapture.GetY()
                             << " speed=" << comSpeed << " lead=0 recovery=0 swing=" << swingTime
                             << " source=bal3 reason=" << RagdollCore::balanceV3ReasonName(choice.mReason)
                             << staggerCapsuleTrace();
            // The step line's own flags, per foot left,right (step_crossed and not crossed: the
            // line already has the stance's crossed=, which the bench scripts read by name).
            char flags[320];
            std::snprintf(flags, sizeof(flags),
                " reason=%s step_crossed=%d,%d step_clamped=%d,%d wrong_side=%d,%d alt=%d settle_held=%d shaped=%d "
                "limited=%d alt_refused=%d alt_gain=%.1f gather=%d gate=%s disturbed=%s",
                repairWanted ? "repair" : choice.mChained ? "chain" : "capture", choice.mStepCrossed[0] ? 1 : 0,
                choice.mStepCrossed[1] ? 1 : 0, choice.mStepClamped[0] ? 1 : 0, choice.mStepClamped[1] ? 1 : 0,
                choice.mWrongSide[0] ? 1 : 0, choice.mWrongSide[1] ? 1 : 0, choice.mAltFoot, mBal3SettleHeld,
                shaped ? 1 : 0, limited ? 1 : 0, choice.mAltRefused, choice.mAltGain, choice.mGathered ? 1 : 0,
                stepGate, disturbedBy);
            logBalanceV3("step", flags);
        }
        else if (choice.mReason == Reason::Swinging && choice.mFoot >= 0
            && feet[static_cast<std::size_t>(choice.mFoot)].mSwinging
            && (choice.mReaim
                || (!ownSwing && reaction
                    && feet[static_cast<std::size_t>(choice.mFoot)].mPhase < 0.85f))
            && !(ownSwing && (mBal3StepReason == Reason::Repair || mBal3StepReason == Reason::Footwork))
            && (reaction || (ownSwing && *mBal3StepFoot == static_cast<std::size_t>(choice.mFoot)))
            && !reaimFrozen)
        {
            // The landing follows the capture point until mReaimUntil of
            // the swing (a gait swing caught by a blow too: every step
            // after a blow is the controller's).
            const auto foot = static_cast<std::size_t>(choice.mFoot);
            JPH::RVec3 rawTarget = choice.mTarget;
            if (ownSwing && *mBal3StepFoot == foot)
            {
                // Rate-limit mid-swing re-aim slewing so a swinging leg never snaps
                // 60+ u sideways in one frame and wobbles in mid-air.
                const double dx = rawTarget.GetX() - mBal3StepTarget.GetX();
                const double dy = rawTarget.GetY() - mBal3StepTarget.GetY();
                const double dist = std::hypot(dx, dy);
                const double maxSlew = std::max(3.5, 220.0 * static_cast<double>(std::max(0.0f, input.mDt)));
                if (dist > maxSlew && dist > 1e-6)
                {
                    const double k = maxSlew / dist;
                    rawTarget = JPH::RVec3(mBal3StepTarget.GetX() + dx * k,
                        mBal3StepTarget.GetY() + dy * k, rawTarget.GetZ());
                }
            }
            // BAL3_STEP_SHAPE: the re-aimed landing passes the take-off's limits (before, only the
            // slew limit above: 34 of 77 landings ended wider than 52 u), the first catch step's its own.
            // The controller's own swings only: a gait swing caught by a blow on a running body
            // keeps its reach.
            if (stepShape.on() && ownSwing && *mBal3StepFoot == foot)
            {
                const bool shapedNow = shapedSwing;
                const float left = shapedNow ? stepShape.mSwing * (1.0f - feet[foot].mPhase) : 0.0f;
                rawTarget = RagdollCore::balanceV3LimitLanding(rawTarget, in.mFeet[1u - foot].mPosition,
                    shapedNow ? comAtTouchdown(left) : JPH::RVec3(in.mCom), shapedNow ? &stepShape : nullptr,
                    mBal3StepPush);
            }
            const JPH::RVec3 target = grounded(rawTarget, foot);
            command.mLanding[foot] = target;
            if (ownSwing && *mBal3StepFoot == foot)
                mBal3StepTarget = target;
            const float moved = static_cast<float>(std::hypot(target.GetX() - mBal3ReaimLogged.GetX(), target.GetY() - mBal3ReaimLogged.GetY()));
            if (moved > 4.0f && mBal3ReaimClock >= 0.1f)
            {
                mBal3ReaimLogged = target;
                mBal3ReaimClock = 0.0f;
                logBalanceV3("reaim", " reason=swinging");
            }
        }
        commandFootfall(command);
        return 2;
    }

}
