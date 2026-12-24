// PassiveRagdollEntry: hits implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 7 of 12: guard, wounds, blows, daze and hit give.
        auto PassiveRagdollEntry::guardZoneName(GuardZone zone) -> const char*
    {
        switch (zone)
        {
            case GuardZone::High: return "high";
            case GuardZone::Left: return "left";
            case GuardZone::Right: return "right";
            case GuardZone::Low: return "low";
            default: return "middle";
        }
    }

        auto PassiveRagdollEntry::weaponKnockSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.15f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_KNOCK"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::knockWeapon(float strength)
    {
        if (weaponKnockSettings()[0] > 0.0f && std::isfinite(strength) && mWeapon && mWeapon->mAttached)
            mWeaponKnock = std::max(mWeaponKnock, weaponKnockSettings()[0] * std::clamp(strength, 0.0f, 1.0f));
    }

        auto PassiveRagdollEntry::weaponKnockYield() const -> float
    {
        if (!(mWeaponKnock > 0.0f))
            return 1.0f;
        const float k = std::clamp(mWeaponKnock / 0.15f, 0.0f, 1.0f);
        return 1.0f - (1.0f - std::clamp(weaponKnockSettings()[1], 0.0f, 1.0f)) * k * k * (3.0f - 2.0f * k);
    }

        auto PassiveRagdollEntry::tiredSwingScale() const -> float
    {
        static const auto floor_tuned = RagdollCore::tuned<float>([] { return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_TIRED_SWING", 0.6f), 0.1f, 1.0f); });
        static const auto& floor = floor_tuned.get();
        return RagdollCore::tiredSwingScale(mSwingStats.mFatigue, floor);
    }

    // Wounds (alpha 0.4 item 7, user 2026-09-30: "hurt arms swing weaker
    // and slower, hurt legs limp"). A limb's wound is its damage ledger
    // (upper arm + forearm + hand, or thigh + calf + foot) over 40, capped
    // at 1. The weapon arm (both arms on a two-handed grip, the worse one)
    // scales the swing's speed and the weapon drive by 1 - arm x wound; a
    // leg's motors by 1 - leg x wound, so its stance gives (a limp).
    // OPENMW_RAGDOLL_WOUNDS="arm,leg,dip" (0,0,0 = off; dip in units, see
    // swingHipsAndWeight).
        auto PassiveRagdollEntry::woundSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            // Hurt arms swing weaker/slower and hurt legs yield & dip into a visible limp.
            std::array<float, 3> v{ 0.5f, 0.38f, 4.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WOUNDS"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::limbWound(bool left, bool arm) const -> float
    {
        using R = RagdollCore::AnatomicalRegion;
        const auto at = [&](R region) { return mRegionDamage[static_cast<std::size_t>(region)]; };
        const float sum = arm ? (left ? at(R::LeftUpperArm) + at(R::LeftForearm) + at(R::LeftHand)
                                      : at(R::RightUpperArm) + at(R::RightForearm) + at(R::RightHand))
                              : (left ? at(R::LeftThigh) + at(R::LeftCalf) + at(R::LeftFoot)
                                      : at(R::RightThigh) + at(R::RightCalf) + at(R::RightFoot));
        return std::clamp(sum / 40.0f, 0.0f, 1.0f);
    }

        auto PassiveRagdollEntry::armWoundScale() const -> float
    {
        float wound = limbWound(false, true);
        if (mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded)
            wound = std::max(wound, limbWound(true, true));
        return 1.0f - std::clamp(woundSettings()[0], 0.0f, 0.9f) * wound;
    }

        auto PassiveRagdollEntry::legWoundScale(bool left) const -> float
    {
        return 1.0f - std::clamp(woundSettings()[1], 0.0f, 0.9f) * limbWound(left, false);
    }

        auto PassiveRagdollEntry::palmParrySettings() -> const RagdollCore::PalmParrySettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::PalmParrySettings>([] {
            return RagdollCore::parsePalmParrySettings(RagdollCore::tuningText("OPENMW_RAGDOLL_K2_PALM_PARRY"));
        });
        return value_tuned.get();
    }

    // The palm parry has the guard: this body's hands are its own.
        auto PassiveRagdollEntry::palmParryUp() const -> bool
    { return mGuardActive && mPalmParry.phase() != RagdollCore::PalmPhase::Down; }

    // K2_PARRY_STEER (settled, was a switch): units, 0 = off.
        auto PassiveRagdollEntry::parrySteerSetting() -> float
    {
        // Responsive player parry aim-assist steer toward incoming threats (was 12).
        static constexpr float valueSettled = 18.0f;
        return valueSettled;
    }

        void PassiveRagdollEntry::stepGuardStiffness(float duration)
    {
        // Off by default: any stiffer drive (a faster spring or higher
        // caps) made the held guard shake (GUARD-01 weapon spin p50 4.9-6.1
        // vs 2.3 rad/s), though fewer blows got through (14 vs 19 over 3
        // runs).
        static const auto stiff_tuned = RagdollCore::tuned<float>([] { return std::max(1.0f, weaponDriveSetting("OPENMW_RAGDOLL_GUARD_STIFFNESS", 1.0f)); });
        static const auto& stiff = stiff_tuned.get();
        const float want = mGuardActive ? stiff : 1.0f;
        mGuardStiffness += (want - mGuardStiffness) * std::clamp(duration / 0.1f, 0.0f, 1.0f);
    }

    // Slow aim wander in -1..1 per axis: two incommensurate sines per axis,
    // phased by the body's serial so two fighters do not wander together.
        auto PassiveRagdollEntry::controlWander() const -> std::pair<float, float>
    {
        const float t = mControlWanderTime * 2.0f * osg::PIf;
        const float phase = static_cast<float>(mSerial % 97) * 0.37f;
        return { 0.6f * std::sin(0.73f * t + phase) + 0.4f * std::sin(1.91f * t + 2.1f * phase),
            0.6f * std::sin(0.61f * t + 1.3f * phase) + 0.4f * std::sin(1.37f * t + 0.7f * phase) };
    }


    // The old hit bands (absorb/stagger/fall from impulse sums, a fall-band
    // hit releasing the root) were deleted 2026-10-09: PGC owns balance and
    // falls (decideFall, the topple rule). Logs keep the field's name.
        auto PassiveRagdollEntry::hitBandName() const -> const char*
    { return mHitStun.active() ? "absorb" : "none"; }


    // How well this body takes a blow, Morrowind's way: its knockdown rule
    // reads Agility and a tired actor goes down more easily. Guards fell to
    // every claymore hit ("they may want to be a bit tougher", play test
    // 2026-09-28): a chest hit of ~20 damage (~2800) took 55% of the
    // balance and the weakened body tipped over. Agility 40 = 1, clamped
    // 1-1.8: it only ever toughens (a fatigue term made the fresh test
    // character with a warhammer fall to the 3000 pushes; fatigue belongs
    // to the damage pass).
    // OPENMW_RAGDOLL_HIT_TOUGHNESS = 0 turns it off.
        auto PassiveRagdollEntry::hitToughness() const -> float
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_TOUGHNESS");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || getPtr().isEmpty() || !getPtr().getClass().isActor())
            return 1.0f;
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        // Tired bodies go down easier (DMG-04): below half fatigue the
        // toughness falls to 0.7 of itself at none. Above half nothing
        // changes (a flat fatigue term made the test player fall to 3000
        // pushes). OPENMW_RAGDOLL_HIT_TIRED=0 turns it off.
        static const auto tired_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_TIRED");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& tired = tired_tuned.get();
        float fatigueScale = 1.0f;
        const auto& fatigue = stats.getFatigue();
        if (tired && fatigue.getModified() > 0.0f)
            fatigueScale = std::clamp(0.7f + 0.6f * fatigue.getCurrent() / fatigue.getModified(), 0.7f, 1.0f);
        return std::clamp(agility / 40.0f, 1.0f, 1.8f) * fatigueScale;
    }

    // The direction of a blow that can knock the body down (callers of
    // registerHitReaction that know it).
        void PassiveRagdollEntry::noteKnockingBlow(JPH::Vec3Arg direction, bool regionCanKnockDown)
    {
        if (regionCanKnockDown && !direction.IsNearZero())
            mLegBlowDirection = direction.Normalized();
    }

    // The bearings stumble: the share of the helper's horizontal hold
    // taken away while the bearings window runs, full for its first
    // second, easing out over the rest (0 outside it or without
    // PGC_FALLS). OPENMW_RAGDOLL_BEARINGS_STUMBLE = share (0 = off).
        auto PassiveRagdollEntry::bearingsStumble() const -> float
    {
        static const auto share_tuned = RagdollCore::tuned<float>([] { return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_BEARINGS_STUMBLE", 0.0f), 0.0f, 0.95f); });
        static const auto& share = share_tuned.get();
        if (!(share > 0.0f) || !(mLastBearings > 0.0f))
            return 0.0f;
        return share * std::clamp(mLastBearings, 0.0f, 1.0f);
    }

    // No step can capture the body: it falls now. The helper lets go and
    // the root is released as by a topple (latched: no rehold for a
    // moment, so the decision is not hauled back up).
    // Physical deaths (STEPPING audit 11-01, item 20;
    // "dying on the feet -> collapse -> catch -> limp"): a
    // powered body killed upright stays powered while it dies - its fall
    // decided along the killing blow, the motors held weak by the hit stun
    // (`stun` impulse, renewed each step), fall protection catching it with
    // the arms - and goes limp once it lies (Fallen) or after `most`
    // seconds (PhysicsSystem::takeFinishedDeaths; World converts it).
    // Before: limp the instant the blow landed.
    // OPENMW_RAGDOLL_DEATH_PHYSICAL = "on, most s, stun" (on 0 = off).
        auto PassiveRagdollEntry::deathPhysicalSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.0f, 1.4f, 6000.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_DEATH_PHYSICAL", v);
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::buildBodyLifecycleInput() const -> RagdollCore::BodyLifecycleInput
    {
        RagdollCore::BodyLifecycleInput in;
        in.mPowered = mPowered;
        in.mDying = mDying;
        const MWWorld::Ptr ptr = getPtr();
        if (!ptr.isEmpty() && ptr.getClass().isActor())
            in.mActorDead = ptr.getClass().getCreatureStats(ptr).isDead();
        in.mSwimming = isPhysicalSwimming();
        in.mFlying = !ptr.isEmpty() && MWBase::Environment::get().getWorld()->isFlying(ptr);
        in.mParalyzedStiff = paralyzeStiff();
        in.mRolling = rollOwnsBody();
        in.mMantling = mantling();
        in.mCalmHeld = mCalm.mLegsOnClip;
        in.mSoftRootToppled = mSoftRootToppled;
        in.mStaggerGaveUp = staggerGaveUp();
        in.mKneelExposed = mKneelExposedLeft > 0.0f;
        in.mStumbleCatchActive = mStumbleCatch.active() && mKneelExposedLeft <= 0.0f;
        in.mBal3ReactionRunning = mBal3Reaction.running();
        in.mHitStunActive = mHitStun.active();
        in.mStaggerPostureActive = mStaggerPosture.active();
        in.mWeaponAttached = mWeapon && mWeapon->mAttached && mWeapon->mCallbackArmed;
        in.mClashLockedOut = mClashLockout > 0.0f;
        in.mBearingsActive = mReactionV2Step.mBearings > 0.05f;
        in.mWeaponArmBusy = mReactionV2Step.mWeaponArmBusy;
        in.mFightThroughGranted = mFightThroughGranted > 0.0f;
        if (mControllerOutput)
            in.mControllerMode = mControllerOutput->mMode;
        return in;
    }

        auto PassiveRagdollEntry::refreshBodyLifecycle(float dt) -> RagdollCore::BodyLifecycleTransition
    {
        const auto tr = mLifecycle.update(buildBodyLifecycleInput(), fullPhysicalEnabled(), dt);
        if (!tr.mChanged)
            return tr;

        // Enforce exclusive whole-body state-entry invariants in one place so
        // overlapping reaction, fall, roll, and death subsystems cannot drift.
        if (tr.mEnteredDeath)
        {
            mStaggerPosture.reset();
            endBalanceV3Reaction();
            mKnockdownPending.reset();
            mKneelExposedLeft = 0.0f;
            if (!isDeathSinking())
            {
                endStumbleCatch("death");
                mKneelCatchPending.reset();
            }
        }
        else if (tr.mEnteredFallOrDown)
        {
            if (tr.mTo == RagdollCore::BodyLifecycleState::Fallen
                || tr.mTo == RagdollCore::BodyLifecycleState::ParalyzedStiff)
                mStaggerPosture.reset();
            else
                mStaggerPosture.stop();
            endBalanceV3Reaction();
        }
        else if (tr.mEnteredRollOrMantle)
        {
            mStaggerPosture.reset();
            endBalanceV3Reaction();
            mKnockdownPending.reset();
        }
        else if (tr.mEnteredGettingUp)
        {
            mStaggerGaveUp = false;
            mKnockdownPending.reset();
        }
        else if (tr.mExitedStanding)
        {
            mStaggerPosture.reset();
            endBalanceV3Reaction();
        }

        if (verboseTelemetryEnabled())
            Log(Debug::Info) << "RAGDOLL_LIFECYCLE actor=" << getPtr().getCellRef().getRefId()
                             << " serial=" << mSerial
                             << " from=" << RagdollCore::bodyLifecycleStateName(tr.mFrom)
                             << " to=" << RagdollCore::bodyLifecycleStateName(tr.mTo);
        return tr;
    }

        auto PassiveRagdollEntry::currentBodyLifecycle() const -> RagdollCore::BodyLifecyclePermissions
    {
        return RagdollCore::evaluateBodyLifecycle(buildBodyLifecycleInput(), fullPhysicalEnabled());
    }

    // Physical death through ragdollcore lifecycle.
        auto PassiveRagdollEntry::k2DeathSettings() -> RagdollCore::PhysicalDeathSettings
    {
        const auto& s = deathPhysicalSettings();
        return { s[0] > 0.0f, s[1], s[2] };
    }

        auto PassiveRagdollEntry::isDeathSinking() const -> bool
    {
        return mDying && !mDyingDone && mDeathPhase == RagdollCore::DeathPhase::Sinking
            && mFatalCollapsePlan && mFatalCollapsePlan->mCalmDeath;
    }

        void PassiveRagdollEntry::enterDeathTopple(const char* reason)
    {
        if (!mDying || mDyingDone || mDeathPhase == RagdollCore::DeathPhase::Toppling
            || mDeathPhase == RagdollCore::DeathPhase::InstantDrop)
            return;
        const bool wasSinking = mDeathPhase == RagdollCore::DeathPhase::Sinking;
        const float sinkSeconds = mFatalCollapsePlan ? mFatalCollapsePlan->mSinkSeconds : 0.95f;
        mDeathToppleClipStart = wasSinking ? RagdollCore::agonySinkClipPhase(mDyingTime, sinkSeconds) : 0.0f;
        mDeathPhase = RagdollCore::DeathPhase::Toppling;
        mDeathToppleTime = 0.0f;
        mCorpseTone = RagdollCore::CorpseToneState{};
        mKneelCatchPending.reset();
        mHitStun.reset();
        mLocomotionInterrupted = false;
        mJointSupportControllerOutput.reset();
        if (mUprightControllerOutput)
            mUprightControllerOutput = RagdollCore::UprightControllerOutput{};
        if (mStumbleCatch.active())
            endStumbleCatch("fall_decided");
        for (auto& id : mStumbleLeases)
        {
            if (id != RagdollCore::sNoLease && mLeases.live(id))
                mLeases.releaseNow(id);
            id = RagdollCore::sNoLease;
        }
        // Topple in the direction the body already leans, or along the killing blow when upright.
        JPH::Vec3 dir = JPH::Vec3::sZero();
        if (mRagdoll && mTorsoBodyIndex && mControllerObservationInitialized && mCurrentPhysicsPoseCaptured)
        {
            if (const auto torsoRot = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex))
            {
                const JPH::Vec3 torsoUp = (*torsoRot * mTorsoLocalUp).Normalized();
                const JPH::Vec3 lean(torsoUp.GetX(), torsoUp.GetY(), 0.0f);
                if (lean.Length() >= 0.14f)
                    dir = lean.Normalized();
            }
        }
        if (dir.IsNearZero() && mSituationKnown && mRagdoll && mLeftLeg && mRightLeg && mCurrentPhysicsPoseCaptured)
        {
            const auto lf = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
            const auto rf = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
            if (lf && rf)
            {
                const JPH::RVec3 footMid = (*lf + *rf) * 0.5;
                const JPH::Vec3 comLean(static_cast<float>(mSituationCom.GetX() - footMid.GetX()),
                    static_cast<float>(mSituationCom.GetY() - footMid.GetY()), 0.0f);
                if (comLean.Length() >= 8.0f)
                    dir = comLean.Normalized();
            }
        }
        if (dir.IsNearZero())
            dir = mDeathBlowDirection.NormalizedOr(-reactionForward());
        // No push: the lean and gravity do it.
        decideFall("death", { dir.GetX(), dir.GetY() });
        mStaggerGaveUp = true;
        endBalanceV3Reaction();
        Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL phase=topple actor=" << getPtr().getCellRef().getRefId()
                         << " t=" << mDyingTime << " reason=" << (reason ? reason : "sink_done");
    }

        auto PassiveRagdollEntry::beginDying(const osg::Vec3f& direction, float healthDamage, bool hasActiveLodge) -> bool
    {
        const auto& s = deathPhysicalSettings();
        using Mode = RagdollCore::ActiveControllerMode;
        RagdollCore::PhysicalDeathState state{ mDying, mDyingDone, mDyingTime };
        std::optional<Mode> mode;
        if (mControllerOutput)
            mode = mControllerOutput->mMode;
        if (!mRagdoll || !RagdollCore::beginPhysicalDeath(state, k2DeathSettings(), mPowered, mode))
            return false;
        mDying = state.mDying;
        mDyingDone = state.mDone;
        mDyingTime = state.mTime;

        osg::Vec3f flat(direction.x(), direction.y(), 0.0f);
        bool hasBlowDir = false;
        if (flat.length2() > 1e-6f)
        {
            flat.normalize();
            hasBlowDir = true;
        }
        else
        {
            JPH::Vec3 lastDir(mLastBlowReceived.mDirection.GetX(), mLastBlowReceived.mDirection.GetY(), 0.0f);
            if (lastDir.LengthSq() <= 1e-6f)
                lastDir = JPH::Vec3(
                    mLastBlowReceived.mAttackerToVictim.GetX(), mLastBlowReceived.mAttackerToVictim.GetY(), 0.0f);
            if (lastDir.LengthSq() > 1e-6f)
            {
                lastDir = lastDir.Normalized();
                flat.set(lastDir.GetX(), lastDir.GetY(), 0.0f);
                hasBlowDir = true;
            }
            else
            {
                const JPH::Vec3 back = -reactionForward();
                flat.set(back.GetX(), back.GetY(), 0.0f);
            }
        }
        const JPH::Vec3 facing = reactionForward().NormalizedOr(JPH::Vec3::sAxisY());

        RagdollCore::FatalCollapseInput fatalIn;
        fatalIn.mRegion = mLastBlowReceived.mRegion != RagdollCore::AnatomicalRegion::Unknown
            ? mLastBlowReceived.mRegion
            : RagdollCore::AnatomicalRegion::Chest;
        fatalIn.mWoundKind = mLastBlowReceived.mKind == RagdollCore::BlowKind::Point
            ? RagdollCore::WoundKind::Puncture
            : (mLastBlowReceived.mKind == RagdollCore::BlowKind::Edge ? RagdollCore::WoundKind::Slash
                                                                       : RagdollCore::WoundKind::Bruise);
        fatalIn.mHasActiveLodge = hasActiveLodge;
        fatalIn.mWasKneelExposed = mKneelExposedLeft > 0.0f;
        fatalIn.mTwoHandedAttacker = mLastBlowReceived.mCarriedMass >= 3.0f;
        fatalIn.mWasShockKill = (mElementalTimeLeft > 0.0f
                                    && mElementalEffect.mFamily == RagdollCore::SpellFamily::Shock)
            || mShockConvulseTime > 0.0f;
        fatalIn.mKillingDamage = healthDamage > 0.0f ? healthDamage : mLastBlowReceived.mDamage;
        fatalIn.mApproachSpeed = mLastBlowReceived.mApproachSpeed;
        fatalIn.mBlowWithFacingDot = hasBlowDir ? JPH::Vec3(flat.x(), flat.y(), 0.0f).Dot(facing) : -1.0f;

        static const auto deathCalm_tuned
            = RagdollCore::tuned<bool>([] { return RagdollCore::deathCalmEnabled(); });
        const bool calmDeath = deathCalm_tuned.get();
        const RagdollCore::FatalCollapsePlan fatalPlan = RagdollCore::classifyFatalCollapse(fatalIn, calmDeath);
        mFatalCollapsePlan = fatalPlan;
        mCorpseTone = RagdollCore::CorpseToneState{};
        mDeathPhase = RagdollCore::DeathPhase::None;
        mDeathToppleTime = 0.0f;
        mDeathToppleClipStart = 0.0f;
        mDeathBlowDirection = JPH::Vec3(flat.x(), flat.y(), 0.0f);
        mDeathSinkBasePose.reset();
        mKneelExposedLeft = 0.0f;
        mKneelCatchPending.reset();

        // Relax active weapon/guard arm drives immediately on death so the dying
        // wrist does not whip or propeller-spin the held sword before going limp.
        mHscActive = false;
        mHscWasHeld = false;
        mGuardActive = false;
        mRightArmTarget.reset();
        mLeftArmTarget.reset();

        if (calmDeath)
        {
            mAiStrikeActive = false;
            mSwing.mSwinging = false;
            mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
            mNativeStrikeHeld = false;
            mContactSwinging.store(false, std::memory_order_relaxed);
            mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
            mQueuedInputSpeed = 0.0f;
            mStaggerPosture.reset();
            endBalanceV3Reaction();
            mKnockdownPending.reset();
            for (auto& id : mDeathSlumpLeases)
            {
                if (id != RagdollCore::sNoLease && mLeases.live(id))
                    mLeases.releaseNow(id);
                id = RagdollCore::sNoLease;
            }
            if (mPreviousMotorTargetPose && mMotorTargetCaptured
                && mPreviousMotorTargetPose->mBodyTransforms.size() == mMotorTargetPose.mBodyTransforms.size())
                mDeathSinkBasePose = *mPreviousMotorTargetPose;
            else if (mMotorTargetCaptured)
                mDeathSinkBasePose = mMotorTargetPose;

            mDeathMaxTime = fatalPlan.mMaxTotalSeconds;
            if (fatalPlan.mProfile == RagdollCore::FatalProfile::BrutalLaunch)
            {
                mDeathPhase = RagdollCore::DeathPhase::InstantDrop;
                if (mStumbleCatch.active())
                    endStumbleCatch("death");
                decideFall("death", { flat.x(), flat.y() });
                mStaggerGaveUp = true;
                mCorpseTone.mMotorsOff = true;
                const std::array<RagdollCore::BodyChannel, 6> channels{
                    RagdollCore::BodyChannel::LeftLeg, RagdollCore::BodyChannel::RightLeg,
                    RagdollCore::BodyChannel::Trunk, RagdollCore::BodyChannel::Head,
                    RagdollCore::BodyChannel::LeftArm, RagdollCore::BodyChannel::RightArm
                };
                RagdollCore::LeaseTiming timing;
                timing.mDuration = 1.4f;
                timing.mFadeIn = 0.0f;
                timing.mFadeOut = 0.05f;
                for (std::size_t i = 0; i < channels.size(); ++i)
                {
                    RagdollCore::LeaseRequest req;
                    req.mExclusiveCompliance = true;
                    req.mTorqueScale = 0.0f;
                    mDeathSlumpLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, req, timing);
                }
                mHitStun.begin(s[2], mSteeringProfile);
                Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL begin actor=" << getPtr().getCellRef().getRefId()
                                 << " profile=" << RagdollCore::fatalProfileName(fatalPlan.mProfile)
                                 << " hold=" << mDeathMaxTime;
                return true;
            }

            const MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool swimming = isPhysicalSwimming() || mSwimBlend > 0.05f
                || (!getPtr().isEmpty() && world != nullptr && world->isSwimming(getPtr()));
            const bool airborne = mJumpAirborne || (mSituationKnown && mSituation.mAirborne)
                || (!getPtr().isEmpty() && world != nullptr
                    && (!world->isOnGround(getPtr()) || world->isFlying(getPtr())));
            const bool rolling = rollOwnsBody() || mantling();
            const bool fallingOrLying = mSoftRootToppled || !mRagdoll->isRootKinematic() || paralyzeStiff()
                || (mControllerInput && mControllerInput->mTorsoUpDot < 0.65f);
            RagdollCore::DeathSinkingEligibility env;
            env.mOnFeet = mRagdoll->isRootKinematic() && !mSoftRootToppled;
            env.mFallingOrLying = fallingOrLying;
            env.mRolling = rolling;
            env.mAirborne = airborne;
            env.mSwimming = swimming;

            Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL begin actor=" << getPtr().getCellRef().getRefId()
                             << " profile=" << RagdollCore::fatalProfileName(fatalPlan.mProfile)
                             << " hold=" << mDeathMaxTime;

            if (RagdollCore::canStartDeathSinking(fatalPlan, env))
            {
                // Replace any prior living stumble catch / kneel before entering Sinking.
                if (mStumbleCatch.active())
                    endStumbleCatch("death_replace");
                RagdollCore::breakCalmHold(mCalmState);
                mCalm = {};
                mHitStun.reset();
                mLocomotionInterrupted = false;
                mDeathPhase = RagdollCore::DeathPhase::Sinking;
                if (fatalPlan.mUsesKneel)
                {
                    mKneelCatchPending = mDeathBlowDirection;
                    RagdollCore::LeaseTiming armTiming;
                    armTiming.mDuration = 0.25f;
                    armTiming.mFadeIn = 0.04f;
                    armTiming.mFadeOut = 0.05f;
                    RagdollCore::LeaseRequest slackReq;
                    slackReq.mExclusiveCompliance = true;
                    slackReq.mTorqueScale = 0.08f;
                    mDeathSlumpLeases[5] = mLeases.acquire(
                        RagdollCore::BodyChannel::RightArm, RagdollCore::BodyOwner::Balance, slackReq, armTiming);
                }
                return true;
            }

            const char* skipReason = swimming ? "skip_swimming"
                : airborne                    ? "skip_airborne"
                : rolling                     ? "skip_rolling"
                                              : "skip_falling";
            enterDeathTopple(skipReason);
            return true;
        }

        mDeathMaxTime = std::min(s[1], fatalPlan.mPoweredSeconds);
        decideFall("death", { flat.x(), flat.y() });
        // BM7 (109.99 s): stop BAL3 catch steps from propping the dying body
        // upright over its feet and slump all 6 channels (legs, trunk, head,
        // and shield/weapon arms) immediately so knees fold and heavy armor
        // crashes down along the blow instead of melting vertically.
        mStaggerGaveUp = true;
        endBalanceV3Reaction();
        {
            RagdollCore::LeaseTiming timing;
            timing.mDuration = 1.4f;
            timing.mFadeIn = 0.04f;
            timing.mFadeOut = 0.35f;
            const std::array<RagdollCore::BodyChannel, 6> channels{
                RagdollCore::BodyChannel::LeftLeg, RagdollCore::BodyChannel::RightLeg,
                RagdollCore::BodyChannel::Trunk, RagdollCore::BodyChannel::Head,
                RagdollCore::BodyChannel::LeftArm, RagdollCore::BodyChannel::RightArm
            };
            for (std::size_t i = 0; i < channels.size(); ++i)
            {
                const bool isLeg = channels[i] == RagdollCore::BodyChannel::LeftLeg
                    || channels[i] == RagdollCore::BodyChannel::RightLeg;
                RagdollCore::LeaseRequest req;
                req.mTorqueScale = isLeg ? fatalPlan.mInitialLegTone : fatalPlan.mInitialTrunkTone;
                if (mLeases.live(mDeathSlumpLeases[i]))
                    mLeases.releaseNow(mDeathSlumpLeases[i]);
                mDeathSlumpLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, req, timing);
            }
        }
        tipAlongFall({ flat.x(), flat.y() });
        if (mRuntimeProfile)
        {
            // Add an off-axis upper-body pitch & twist impulse so fatal blows
            // pitch and crumple dramatically rather than dropping straight down.
            const JPH::Vec3 along(flat.x(), flat.y(), 0.0f);
            const JPH::Vec3 side(-flat.y(), flat.x(), 0.0f);
            const float spinSign = (mSerial & 1u) ? 1.0f : -1.0f;
            const float extraPush
                = std::clamp(55.0f + healthDamage * 2.2f, 55.0f, 155.0f) * fatalPlan.mUpperPushScale;
            std::vector<float> upperShare(mRuntimeProfile->mBodies.size(), 0.0f);
            for (std::size_t i = 0; i < upperShare.size(); ++i)
            {
                const std::string& bName = mRuntimeProfile->mBodies[i].mName;
                if (bName == "head" || bName == "neck")
                    upperShare[i] = 1.0f;
                else if (bName.find("spine") != std::string::npos)
                    upperShare[i] = 0.8f;
                else if (bName.find("clavicle") != std::string::npos || bName.find("upper_arm") != std::string::npos)
                    upperShare[i] = 0.5f;
            }
            mRagdoll->addLinearVelocity(
                along * extraPush + side * (spinSign * 28.0f * fatalPlan.mUpperPushScale)
                    + JPH::Vec3(0.0f, 0.0f, -35.0f),
                upperShare);
        }
        mHitStun.begin(s[2], mSteeringProfile);
        Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL begin actor=" << getPtr().getCellRef().getRefId()
                         << " profile=" << RagdollCore::fatalProfileName(fatalPlan.mProfile)
                         << " hold=" << mDeathMaxTime;
        return true;
    }

        void PassiveRagdollEntry::stepDying(float dt)
    {
        if (!mDying || mDyingDone)
            return;
        const auto& s = deathPhysicalSettings();
        const bool lying = mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen;

        if (mFatalCollapsePlan && mFatalCollapsePlan->mCalmDeath)
        {
            mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
            mQueuedInputSpeed = 0.0f;
            if ((mDeathPhase == RagdollCore::DeathPhase::Sinking || mDeathPhase == RagdollCore::DeathPhase::Toppling)
                && mDeathSinkBasePose && mMotorTargetCaptured
                && mDeathSinkBasePose->mBodyTransforms.size() == mMotorTargetPose.mBodyTransforms.size())
            {
                for (std::size_t i = 0; i < mMotorTargetPose.mBodyTransforms.size(); ++i)
                    if (!isDetachedWeaponBody(i))
                        mMotorTargetPose.mBodyTransforms[i] = mDeathSinkBasePose->mBodyTransforms[i];
            }

            if (mDeathPhase == RagdollCore::DeathPhase::InstantDrop)
            {
                mHitStun.begin(s[2], mSteeringProfile);
                mCorpseTone.mMotorsOff = true;
                if (mRagdoll)
                {
                    const std::array<RagdollCore::BodyChannel, 6> channels{
                        RagdollCore::BodyChannel::LeftLeg, RagdollCore::BodyChannel::RightLeg,
                        RagdollCore::BodyChannel::Trunk, RagdollCore::BodyChannel::Head,
                        RagdollCore::BodyChannel::LeftArm, RagdollCore::BodyChannel::RightArm
                    };
                    RagdollCore::LeaseTiming timing;
                    timing.mDuration = 0.25f;
                    timing.mFadeIn = 0.0f;
                    timing.mFadeOut = 0.05f;
                    for (std::size_t i = 0; i < channels.size(); ++i)
                    {
                        RagdollCore::LeaseRequest req;
                        req.mExclusiveCompliance = true;
                        req.mTorqueScale = 0.0f;
                        if (mLeases.live(mDeathSlumpLeases[i]))
                            mLeases.releaseNow(mDeathSlumpLeases[i]);
                        mDeathSlumpLeases[i]
                            = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, req, timing);
                    }
                }
                RagdollCore::PhysicalDeathState state{ mDying, mDyingDone, mDyingTime };
                RagdollCore::PhysicalDeathSettings effSettings = k2DeathSettings();
                if (mDeathMaxTime > 0.0f)
                    effSettings.mMost = std::min(effSettings.mMost, mDeathMaxTime);
                const bool ended = RagdollCore::stepPhysicalDeath(state, effSettings, lying, mPowered, dt);
                mDyingTime = state.mTime;
                if (ended)
                {
                    mDyingDone = true;
                    Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL limp actor=" << getPtr().getCellRef().getRefId()
                                     << " t=" << mDyingTime << " lying=" << lying;
                }
                return;
            }

            if (mDeathPhase == RagdollCore::DeathPhase::Sinking)
            {
                mHitStun.reset();
                mLocomotionInterrupted = false;
                const bool lostRoot = !mRagdoll || !mRagdoll->isRootKinematic() || mSoftRootToppled;
                const bool modeFalling
                    = mControllerOutput && !RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
                const bool kneelLost = mFatalCollapsePlan->mUsesKneel && mDyingTime > 0.15f
                    && !mStumbleCatch.active() && !mKneelCatchPending;
                const bool sinkElapsed = mDyingTime >= mFatalCollapsePlan->mSinkSeconds;
                if (lying || lostRoot || modeFalling || kneelLost || sinkElapsed)
                {
                    const char* why = lying ? "lying"
                        : lostRoot          ? "lost_root"
                        : modeFalling       ? "falling"
                        : kneelLost         ? "kneel_lost"
                                            : "sink_done";
                    enterDeathTopple(why);
                }
            }

            if (mDeathPhase == RagdollCore::DeathPhase::Sinking)
            {
                if (mFatalCollapsePlan->mUsesKneel)
                {
                    RagdollCore::LeaseTiming armTiming;
                    armTiming.mDuration = 0.25f;
                    armTiming.mFadeIn = 0.0f;
                    armTiming.mFadeOut = 0.05f;
                    RagdollCore::LeaseRequest slackReq;
                    slackReq.mExclusiveCompliance = true;
                    slackReq.mTorqueScale = 0.08f;
                    if (mLeases.live(mDeathSlumpLeases[5]))
                        mLeases.releaseNow(mDeathSlumpLeases[5]);
                    mDeathSlumpLeases[5] = mLeases.acquire(
                        RagdollCore::BodyChannel::RightArm, RagdollCore::BodyOwner::Balance, slackReq, armTiming);
                }
                RagdollCore::PhysicalDeathState state{ mDying, mDyingDone, mDyingTime };
                RagdollCore::PhysicalDeathSettings effSettings = k2DeathSettings();
                effSettings.mMost = mDeathMaxTime > 0.0f ? mDeathMaxTime : 2.20f;
                const bool ended = RagdollCore::stepPhysicalDeath(state, effSettings, false, mPowered, dt);
                mDyingTime = state.mTime;
                if (ended)
                {
                    mDyingDone = true;
                    Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL limp actor=" << getPtr().getCellRef().getRefId()
                                     << " t=" << mDyingTime << " lying=" << lying;
                }
                return;
            }

            // DeathPhase::Toppling: zero upright/support outputs so the dying body is
            // never propped upright, fade motor tone to exact 0.0f over ~0.7 s, then limp.
            mHitStun.reset();
            mLocomotionInterrupted = false;
            mJointSupportControllerOutput.reset();
            if (mUprightControllerOutput)
                mUprightControllerOutput = RagdollCore::UprightControllerOutput{};
            mDeathToppleTime += dt;
            if (mRagdoll)
            {
                const float comSpd = mSituationKnown ? mSituationVelocity.Length() : 40.0f;
                const auto tone = RagdollCore::stepCalmToppleTone(mCorpseTone, *mFatalCollapsePlan, comSpd, dt);
                const std::array<RagdollCore::BodyChannel, 6> channels{
                    RagdollCore::BodyChannel::LeftLeg, RagdollCore::BodyChannel::RightLeg,
                    RagdollCore::BodyChannel::Trunk, RagdollCore::BodyChannel::Head,
                    RagdollCore::BodyChannel::LeftArm, RagdollCore::BodyChannel::RightArm
                };
                RagdollCore::LeaseTiming timing;
                timing.mDuration = 0.25f;
                timing.mFadeIn = 0.0f;
                timing.mFadeOut = 0.05f;
                for (std::size_t i = 0; i < channels.size(); ++i)
                {
                    const bool isLeg = i < 2;
                    RagdollCore::LeaseRequest req;
                    req.mExclusiveCompliance = true;
                    req.mTorqueScale = tone.mMotorsOff ? 0.0f : (isLeg ? tone.mLegTorqueScale : tone.mTrunkTorqueScale);
                    if (mLeases.live(mDeathSlumpLeases[i]))
                        mLeases.releaseNow(mDeathSlumpLeases[i]);
                    mDeathSlumpLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, req, timing);
                }
            }
            RagdollCore::PhysicalDeathState state{ mDying, mDyingDone, mDyingTime };
            RagdollCore::PhysicalDeathSettings effSettings = k2DeathSettings();
            effSettings.mMost = mDeathMaxTime > 0.0f ? mDeathMaxTime : 2.20f;
            const bool ended = RagdollCore::stepPhysicalDeath(state, effSettings, lying, mPowered, dt);
            mDyingTime = state.mTime;
            if (ended)
            {
                mDyingDone = true;
                Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL limp actor=" << getPtr().getCellRef().getRefId()
                                 << " t=" << mDyingTime << " lying=" << lying;
            }
            return;
        }

        mHitStun.begin(s[2], mSteeringProfile);
        if (mFatalCollapsePlan && mRagdoll)
        {
            const float comSpd = mSituationKnown ? mSituationVelocity.Length() : 40.0f;
            const auto tone = RagdollCore::stepCorpseTone(mCorpseTone, *mFatalCollapsePlan, comSpd, dt);
            const std::array<RagdollCore::BodyChannel, 6> channels{
                RagdollCore::BodyChannel::LeftLeg, RagdollCore::BodyChannel::RightLeg,
                RagdollCore::BodyChannel::Trunk, RagdollCore::BodyChannel::Head,
                RagdollCore::BodyChannel::LeftArm, RagdollCore::BodyChannel::RightArm
            };
            RagdollCore::LeaseTiming timing;
            timing.mDuration = 0.25f;
            timing.mFadeIn = 0.0f;
            timing.mFadeOut = 0.05f;
            for (std::size_t i = 0; i < channels.size(); ++i)
            {
                const bool isLeg = i < 2;
                RagdollCore::LeaseRequest req;
                req.mTorqueScale = tone.mMotorsOff ? 0.0f : (isLeg ? tone.mLegTorqueScale : tone.mTrunkTorqueScale);
                if (mLeases.live(mDeathSlumpLeases[i]))
                    mLeases.releaseNow(mDeathSlumpLeases[i]);
                mDeathSlumpLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, req, timing);
            }
        }
        RagdollCore::PhysicalDeathState state{ mDying, mDyingDone, mDyingTime };
        RagdollCore::PhysicalDeathSettings effSettings = k2DeathSettings();
        if (mDeathMaxTime > 0.0f)
            effSettings.mMost = std::min(effSettings.mMost, mDeathMaxTime);
        const bool ended = RagdollCore::stepPhysicalDeath(state, effSettings, lying, mPowered, dt);
        mDyingTime = state.mTime;
        if (ended)
        {
            mDyingDone = true;
            Log(Debug::Info) << "RAGDOLL_DEATH_PHYSICAL limp actor=" << getPtr().getCellRef().getRefId()
                             << " t=" << mDyingTime << " lying=" << lying;
        }
    }

        bool PassiveRagdollEntry::decideFall(const char* cause, const RagdollCore::BalanceVec2& direction)
    {
        if (isPhysicalSwimming() && !paralyzeStiff() && !mDying && std::string_view(cause) != "paralyze")
            return false;
        // Acrobatics-gated ukemi breakfall recovery: skilled living actors convert
        // non-headshot knockdowns into a clean directional roll back to their feet
        // (exclusive BodyLifecycleState::Rolling ownership).
        if (tryUkemiBreakfall(cause, direction))
            return false;
        endStumbleCatch("fall_decided"); // a fall decided anywhere ends a catch
        mSoftRootStrength = 0.0f;
        mSoftRootToppled = true;
        mSoftRootToppledStandTime = 0.0f;
        mFallDecidedTime = 0.0f;
        mStaggerGaveUp = false;
        // Cancel any in-flight attack animation/strike immediately so a
        // shoved or knocked-down actor drops out of their swing and braces
        // to catch themselves instead of falling mid-attack.
        mAiStrikeActive = false;
        mAiStrikePending = false;
        if (getPtr() != MWMechanics::getPlayer())
            mNativeStrikePressLatch = false; // or the old press swings when the body is up again
        mWeaponClickTapLatch = false;
        mHscActive = false;
        mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
        if (const MWWorld::Ptr actorPtr = getPtr(); !actorPtr.isEmpty() && actorPtr.getClass().isActor())
            actorPtr.getClass().getCreatureStats(actorPtr).setAttackingOrSpell(false);
        noteBalanceV3Fall(cause); // Balance V3 stage 3: the rehold waits for a knockdown's get-up
        ++mFallsDecided;
        ++mCastSpoils; // a fall spoils a cast in its wind-up (SPELL_SPOIL)
        refreshBodyLifecycle(0.0f);
        Log(Debug::Info) << "RAGDOLL_FALL_DECIDED actor=" << getPtr().getCellRef().getRefId() << " cause=" << cause
                         << " dir=" << direction.mX << "," << direction.mY
                         << " up=" << (mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f);
        return true;
    }

    // Knockdowns (open since STEP-01: no single blow felled a standing
    // body, the 10-30 play had no blow falls at all). Physical hits skip
    // Morrowind's stagger roll (ignoreStagger); its knockdown half runs
    // here on the paid damage: damage >= Agility x fKnockDownMult and a
    // d100 >= Agility x iKnockDownOddsMult / 100 + iKnockDownOddsBase
    // (Agility 50: 30+ damage, 3 in 4) fells the body along the blow.
    // OPENMW_RAGDOLL_KNOCKDOWN = damage scale (0 = off, 1 = vanilla).
    // Only a blow that already staggers (catch steps) can fell: in the
    // duels the roll felled 17 of 97 blows, nearly all absorbed or
    // flinches (damage alone, a light push).
        void PassiveRagdollEntry::rollVanillaKnockdown(const RagdollCore::Blow& blow, RagdollCore::ReactionTier tier)
    {
        static const auto scale_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_KNOCKDOWN");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        const float scale = scale_tuned.get();
        const auto lifecycle = currentBodyLifecycle();
        if (!(scale > 0.0f) || tier < RagdollCore::ReactionTier::Stagger || blow.mBlocked || blow.mParried
            || blow.mKind == RagdollCore::BlowKind::Magic || !lifecycle.mIsStandingControlled
            || lifecycle.mState == RagdollCore::BodyLifecycleState::KneelExposed || mKnockdownPending
            || mFallDecidedTime < 1.5f || getPtr().isEmpty() || !getPtr().getClass().isActor())
            return;
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        if (stats.isDead())
            return;
        // Bare-hand punches use the Winded/Rocked + Power-Blow KO system:
        // standing punches stagger and rock foes without random RNG floor drops,
        // while Power Blows on winded foes trigger clean physical ragdoll KOs.
        if (blow.mKind == RagdollCore::BlowKind::Fist)
            return;
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        const auto& victimFatigue = stats.getFatigue();
        const float fatRatio = victimFatigue.getModified() > 0.0f
            ? std::clamp(victimFatigue.getCurrent() / victimFatigue.getModified(), 0.0f, 1.0f)
            : 1.0f;
        const bool vitalHead
            = blow.mRegion == RagdollCore::AnatomicalRegion::Head || blow.mRegion == RagdollCore::AnatomicalRegion::Neck;
        const bool heavyBluntTwoHand = blow.mKind == RagdollCore::BlowKind::Blunt && blow.mCarriedMass >= 2.2f;
        const float weaponScale = RagdollCore::weaponKnockdownDamageScale(
            heavyBluntTwoHand, fatRatio, vitalHead, blow.momentum());
        const float damage = blow.mDamage * scale * weaponScale;
        const float threshold = agility * gmst.find("fKnockDownMult")->mValue.getFloat();
        const float odds = agility * gmst.find("iKnockDownOddsMult")->mValue.getInteger() * 0.01f
            + gmst.find("iKnockDownOddsBase")->mValue.getInteger();
        const int roll = Misc::Rng::rollDice(100, MWBase::Environment::get().getWorld()->getPrng());
        const bool down = damage > 0.0f && damage >= threshold && odds <= static_cast<float>(roll);
        Log(Debug::Info) << "RAGDOLL_KNOCKDOWN actor=" << getPtr().getCellRef().getRefId() << " damage=" << damage
                         << " threshold=" << threshold << " odds=" << odds << " roll=" << roll << " down=" << down;
        if (!down)
            return;
        JPH::Vec3 along(blow.mDirection.GetX(), blow.mDirection.GetY(), 0.0f);
        if (along.Length() < 0.3f)
            along = JPH::Vec3(blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY(), 0.0f);
        along = along.NormalizedOr(JPH::Vec3::sZero());
        // R3 (Falls): near the threshold the stumble catch takes it
        // (reactions.inl knockdownCatch; off with the catch).
        if (knockdownCatch(damage, threshold, along))
            return;
        // Balance V3 stage 2, the knockdown's catch step (bookmarks 0:15
        // and 1:29.5): the fall cut the root in the frame the stagger plan
        // began, so the plan was reset before its catch step (0:15), or an
        // upright body stood rootless for 1.2 s while none of its steps
        // swung (1:29.5). An upright body with a plan running keeps its
        // root until the plan's first step has landed or 0.35 s passed;
        // then the fall is decided as below, the plan stopped and the body
        // slumped along the blow (balancev3.inl stepKnockdownPending).
        // Stage 3: the roll dips the legs' reach for the controller's
        // steps instead (balancev3.inl deferKnockdownV3); an upright body
        // still up after its catch step falls as at stage 2.
        if (balanceV3OwnsSteps())
        {
            if (deferKnockdownV3(along))
                return;
            mFirmRiseNewBlow = true;
            if (decideFall("knockdown", { along.GetX(), along.GetY() }))
            {
                mStaggerGaveUp = true; // the feet held as after a give-up (RECOVERY-DESIGN S3-2)
                refreshBodyLifecycle(0.0f);
            }
            Log(Debug::Info) << "RAGDOLL_KNOCKDOWN_STEP actor=" << getPtr().getCellRef().getRefId()
                             << " serial=" << mSerial << " deferred=0 waited=0 landed=0 slump=0";
            return;
        }
        mFirmRiseNewBlow = true;
        decideFall("knockdown", { along.GetX(), along.GetY() });
    }

        auto PassiveRagdollEntry::stumbleSettings() -> const StumbleSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<StumbleSettings>([] {
            StumbleSettings s;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_STUMBLE"))
                s.mEnabled = std::sscanf(text, "%f,%f,%f,%f,%f,%f", &s.mThresholds[0], &s.mThresholds[1],
                                 &s.mThresholds[2], &s.mThresholds[3], &s.mSpeed, &s.mWindow)
                        >= 1
                    && s.mThresholds[0] > 0.0f;
            return s;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::beginStumble(float bodyDv)
    {
        const auto& s = stumbleSettings();
        // Balance V3 stage 3: the controller's capture steps replace the
        // per-dv stumble steps (one of three step counters for one push).
        if (!s.mEnabled || !(bodyDv > 0.0f) || balanceV3OwnsSteps())
            return;
        int steps = 0;
        for (const float threshold : s.mThresholds)
            steps += threshold > 0.0f && bodyDv >= threshold ? 1 : 0;
        if (steps > 0)
        {
            mStumbleLeft = std::max(mStumbleLeft, steps);
            mStumbleAge = 0.0f;
        }
    }

        void PassiveRagdollEntry::stepStumble(float dt)
    {
        mStumbleAge += dt;
        if (mStumbleAge > stumbleSettings().mWindow)
            mStumbleLeft = 0;
    }

    // bodyDv: the blow's speed change of the whole body (u/s) when the
    // caller knows it (the contact path prices impulseMagnitude from it);
    // unset, impulseMagnitude is a raw impulse and dv = impulse / mass.
        void PassiveRagdollEntry::registerBlowV2(float impulseMagnitude, bool regionCanKnockDown, float bodyDv)
    {
        if (regionCanKnockDown)
        {
            mLastLegHitStep = mFixedSteps;
            mLegHit = true;
        }
        if (!std::isfinite(impulseMagnitude) || impulseMagnitude <= 0.0f)
            return;
        if (mDying && mFatalCollapsePlan && mFatalCollapsePlan->mCalmDeath)
        {
            if (!(bodyDv >= 0.0f) && mRagdoll)
            {
                float mass = 0.0f;
                for (const float m : mRagdoll->getBodyMasses())
                    mass += m;
                bodyDv = mass > 0.0f ? impulseMagnitude / mass : 0.0f;
            }
            if (isDeathSinking() && bodyDv >= 45.0f)
                enterDeathTopple("blow");
            return;
        }
        noteBalanceV3Blow(); // Balance V3 stage 3: the reaction runs from here (none below stage 3)
        RagdollCore::breakCalmHold(mCalmState); // K2_CALM: the push meets the kinetic body
        mCalm = {};
        mCalm.mDraw = mCalmState.mDraw; // the picture eases to the body (updateCalmHold)
        if (!isHandToHandDrawn())
            mFreeArmDraw = { 0.0f, 0.0f };
        if (!(bodyDv >= 0.0f) && mRagdoll)
        {
            float mass = 0.0f;
            for (const float m : mRagdoll->getBodyMasses())
                mass += m;
            bodyDv = mass > 0.0f ? impulseMagnitude / mass : 0.0f;
        }
        beginScopedRecoveryDv(bodyDv);
        static const auto staggerSettleFor_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STAGGER_SETTLE", 0.0f); });
        static const auto& staggerSettleFor = staggerSettleFor_tuned.get();
        if (staggerSettleFor > 0.0f && bodyDv >= 25.0f)
        {
            mStaggerSettle = staggerSettleFor;
            mStaggerSettleTime = mStaggerSettling = 0.0f;
        }
        static const auto blowTrace_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_K2_BLOW_TRACE") != nullptr; });
        if (blowTrace_tuned.get() && bodyDv >= 25.0f)
        {
            mBlowTrack = 3.0f;
            Log(Debug::Info) << "RAGDOLL_BLOW_TRACK actor=" << getPtr().getCellRef().getRefId() << " blow dv=" << bodyDv;
        }
        mFirmRiseNewBlow = true;
        beginStumble(bodyDv);
        mHitStun.begin(impulseMagnitude / std::max(0.1f, hitToughness()), mSteeringProfile);
    }

    // Old name kept for the clash branch's callers (dead under GUARD_BLOWS;
    // the clash redesign routes them): a blow like any other.
        void PassiveRagdollEntry::registerHitReaction(float impulseMagnitude, bool regionCanKnockDown)
    {
        registerBlowV2(impulseMagnitude, regionCanKnockDown);
    }

        auto PassiveRagdollEntry::dazeSettings() -> const DazeSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<DazeSettings>([] {
            DazeSettings result;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HEAD_DAZE"))
                std::sscanf(text, "%f,%f,%f,%f", &result.mPerImpulse, &result.mMaximum, &result.mSink,
                    &result.mBalance);
            return result;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::beginDaze(RagdollCore::AnatomicalRegion region, float reactionImpulse)
    {
        if (region != RagdollCore::AnatomicalRegion::Head && region != RagdollCore::AnatomicalRegion::Neck)
            return;
        const auto& daze = dazeSettings();
        if (daze.mPerImpulse <= 0.0f || !std::isfinite(reactionImpulse) || reactionImpulse <= 0.0f)
            return;
        const float seconds = std::min(daze.mMaximum,
            daze.mPerImpulse * reactionImpulse / (2500.0f * std::max(0.1f, hitToughness())));
        if (seconds < 0.25f)
            return;
        mDazeTime = std::max(mDazeTime, seconds);
        ++mDazeCount;
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_DAMAGE_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace)
            Log(Debug::Info) << "RAGDOLL_DAZE actor=" << getPtr().getCellRef().getRefId()
                             << " impulse=" << reactionImpulse << " seconds=" << seconds;
    }

        void PassiveRagdollEntry::stepDaze(float duration)
    {
        const auto& daze = dazeSettings();
        if (mDazeTime > 0.0f)
        {
            mDazeTime = std::max(0.0f, mDazeTime - duration);
            mSoftRootStrength = std::min(mSoftRootStrength, daze.mBalance);
        }
        // Sink in fast, rise back over the last 0.4 s.
        const float wanted = daze.mSink * std::clamp(mDazeTime / 0.4f, 0.0f, 1.0f);
        mDazeDrop += (wanted - mDazeDrop) * std::clamp(duration * 10.0f, 0.0f, 1.0f);
    }


        void PassiveRagdollEntry::decayHitReaction(float duration)
    {
        for (auto& reaction : mWoundReactions)
            reaction.step(duration);
        mImpactCounterbalanceStrength = std::max(0.0f,
            mImpactCounterbalanceStrength * std::max(0.0f, 1.0f - 2.0f * duration));
    }

    // Hit reactions (stage 7, video "still too spongy"; user 10-06: "the
    // main focus ... reacting to a hit"). [0] head snap (rad/s of spin at a
    // full push), [1] the push's lever cap on the chest and shoulders
    // (units; 10 before, so an off-centre blow barely turned the trunk),
    // [2] the interrupt: a blow of this many u/s of the body's mass
    // breaks its own wind-up or cut, [3] poise: seconds after an
    // interrupt in which no other blow interrupts (no stun-lock), [4] an
    // NPC hit in the head this hard (u/s) covers up - its guard up for
    // 0.6 s - if it is not attacking.
    // OPENMW_RAGDOLL_HIT_REACT = "head snap, lever, interrupt, poise,
    // cover" (0 = off for each).
        auto PassiveRagdollEntry::hitReactSettings() -> const std::array<float, 5>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            std::array<float, 5> v{ 0.0f, 10.0f, 0.0f, 1.2f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_REACT"))
                std::sscanf(text, "%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::hitGiveSetting() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.85f, 0.3f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_GIVE"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::beginHitGive(std::size_t struck, float force)
    {
        const auto& setting = hitGiveSetting();
        if (!(setting[0] > 0.0f) || !(setting[1] > 0.0f) || !(force > 0.0f) || !mPowered || !mRagdoll)
            return;
        force = std::min(force, 1.0f);
        std::size_t body = struck;
        for (int level = 0; level < 3 && body < mBodyRegions.size(); ++level)
        {
            if (body == 0 || RagdollCore::regionCanKnockDown(mBodyRegions[body]))
                break;
            const float seconds = setting[1] * (0.5f + 0.5f * force);
            const float soft = setting[0] * force * (level == 0 ? 1.0f : level == 1 ? 0.7f : 0.4f);
            auto found = std::find_if(mHitGives.begin(), mHitGives.end(),
                [&](const HitGive& g) { return g.mBody == body; });
            if (found == mHitGives.end())
                mHitGives.push_back({ body, seconds, seconds, soft });
            else if (soft > found->mSoft * found->mRemaining / found->mTotal)
                *found = { body, seconds, seconds, soft };
            const int parent = body < mReplayCreationSkeleton.mBones.size()
                ? mReplayCreationSkeleton.mBones[body].mParent : -1;
            if (parent < 0)
                break;
            body = static_cast<std::size_t>(parent);
        }
    }

        void PassiveRagdollEntry::stepHitGives(float duration)
    {
        for (auto it = mHitGives.begin(); it != mHitGives.end();)
        {
            it->mRemaining -= duration;
            if (it->mRemaining <= 0.0f || !mPowered)
            {
                it = mHitGives.erase(it);
                continue;
            }
            // Soft at once, strength back over the give.
            const float scale = 1.0f - it->mSoft * (it->mRemaining / it->mTotal);
            RagdollCore::MotorTargetTelemetry motor;
            mRagdoll->captureMotorTargetTelemetry(it->mBody, motor);
            if (motor.mDrive && mRagdoll->setMotorTorqueLimits(it->mBody,
                    motor.mDrive->mMinimumTorque * scale, motor.mDrive->mMaximumTorque * scale))
                mReactionMotorLimits.push_back({ it->mBody, motor.mDrive->mMinimumTorque, motor.mDrive->mMaximumTorque });
            ++it;
        }
    }


        void PassiveRagdollEntry::beginSpellHitRecoil(float holdSeconds)
    {
        if (!(holdSeconds > 0.0f) || !std::isfinite(holdSeconds))
            return;
        mSpellHitRecoilTime = std::max(mSpellHitRecoilTime, holdSeconds);
        noteBalanceV3Blow();
        if (getPtr() != MWMechanics::getPlayer())
        {
            // Drop poweredMoveScale immediately so CharacterController exits
            // CharState_RunForward (stops running in place while pushed back)
            // and resets K2_NPC_START to accelerate smoothly once balanced.
            mMoveScale = 0.0f;
            mAiStrikeActive = false;
            if (mHscActive && mAttackStage == AttackStage::Wind)
                beginHscKnock(-reactionForward() * 20.0f, true);
        }
    }


        void PassiveRagdollEntry::beginShockConvulsion(float duration, float strength)
    {
        mShockConvulseTime = std::max(mShockConvulseTime, duration);
        mShockConvulseStrength = std::clamp(std::max(mShockConvulseStrength, strength), 0.25f, 1.0f);
    }

        void PassiveRagdollEntry::beginElementalReaction(const RagdollCore::ElementalMotorEffect& effect)
    {
        const bool active = mElementalTimeLeft > 0.0f && mElementalEffect.active();
        const RagdollCore::ElementalMotorEffect filtered = RagdollCore::applyElementalDiminishingReturns(
            mElementalDr, effect, active, active ? mElementalEffect.mFamily : RagdollCore::SpellFamily::None,
            active ? mElementalEffect.mStrength : 0.0f);
        if (!filtered.active())
            return;
        const bool sameFamily = active && filtered.mFamily == mElementalEffect.mFamily;
        if (!active || sameFamily || filtered.mStrength >= mElementalEffect.mStrength * 0.85f)
        {
            mElementalEffect = filtered;
            // Only take max duration on same-family upgrades; never let a new element
            // (e.g. Shock after Frost) inherit the previous element's longer timer.
            mElementalTimeLeft = sameFamily ? std::max(mElementalTimeLeft, filtered.mDuration) : filtered.mDuration;
            mElementalStep = 0;
        }
    }

        auto PassiveRagdollEntry::elementalFootFrictionScale() const -> float
    {
        if (mElementalTimeLeft <= 0.0f || !mElementalEffect.active()
            || mElementalEffect.mFootFrictionScale >= 0.999f)
            return 1.0f;
        const float env = std::clamp(mElementalTimeLeft / std::max(0.15f, mElementalEffect.mDuration), 0.0f, 1.0f);
        return 1.0f + (mElementalEffect.mFootFrictionScale - 1.0f) * env;
    }

        void PassiveRagdollEntry::elementalSpringScales(float& freqScale, float& dampScale) const
    {
        freqScale = 1.0f;
        dampScale = 1.0f;
        if (mElementalTimeLeft <= 0.0f || !mElementalEffect.active())
            return;
        const auto& ef = mElementalEffect;
        const float env = std::clamp(mElementalTimeLeft / std::max(0.15f, ef.mDuration), 0.0f, 1.0f);
        const bool shockRelease = ef.mFamily == RagdollCore::SpellFamily::Shock
            && ef.mReleaseTailSeconds > 0.0f && mElementalTimeLeft <= ef.mReleaseTailSeconds;
        freqScale = shockRelease ? 0.75f : (1.0f + (ef.mSpringScale - 1.0f) * env);
        dampScale = shockRelease ? 1.0f : (1.0f + (ef.mDampingScale - 1.0f) * env);
    }

        void PassiveRagdollEntry::stepShockConvulsion(float dt, JPH::BodyInterface& bodies)
    {
        RagdollCore::stepElementalDr(mElementalDr, dt);
        auto restoreElementalSprings = [&]() {
            if (!mElementalSpringsModified || !mRagdoll || !mRuntimeProfile)
                return;
            for (std::size_t i = 1; i < mRagdoll->getBodyCount() && i < mRuntimeProfile->mBodies.size(); ++i)
            {
                if (isDetachedWeaponBody(i) || !mRuntimeProfile->mBodies[i].mConstraint)
                    continue;
                const auto& motor = mRuntimeProfile->mBodies[i].mConstraint->mMotor;
                mRagdoll->setMotorSpring(i, std::max(0.5f, motor.mFrequency), motor.mDamping);
            }
            mElementalSpringsModified = false;
        };

        if (!mPowered || !mRagdoll)
        {
            mElementalTimeLeft = 0.0f;
            mShockConvulseTime = 0.0f;
            mElementalSpringsModified = false;
            return;
        }

        // Unified elemental neuromuscular stepper (Shock tetanic lockup + <= 12 Hz pulse ->
        // knee-drop release; Frost viscous damping + sluggish drive + 6 Hz shiver; Harm leg sap).
        if (mElementalTimeLeft > 0.0f && mElementalEffect.active())
        {
            mElementalTimeLeft = std::max(0.0f, mElementalTimeLeft - dt);
            ++mElementalStep;
            const auto& ef = mElementalEffect;
            const float env = std::clamp(mElementalTimeLeft / std::max(0.15f, ef.mDuration), 0.0f, 1.0f);
            const bool shockRelease = ef.mFamily == RagdollCore::SpellFamily::Shock
                && ef.mReleaseTailSeconds > 0.0f && mElementalTimeLeft <= ef.mReleaseTailSeconds;

            const float upperTorque = shockRelease ? 0.55f : (1.0f + (ef.mUpperTorqueScale - 1.0f) * env);
            const float legTorque = shockRelease ? 0.38f : (1.0f + (ef.mLegTorqueScale - 1.0f) * env);
            float springScale = 1.0f;
            float dampScale = 1.0f;
            elementalSpringScales(springScale, dampScale);

            const std::size_t count = mRagdoll->getBodyCount();
            const bool changeSpring = std::abs(springScale - 1.0f) > 0.02f || std::abs(dampScale - 1.0f) > 0.02f;
            const bool changeTorque = std::abs(upperTorque - 1.0f) > 0.02f || std::abs(legTorque - 1.0f) > 0.02f;

            if (changeSpring && mRuntimeProfile)
            {
                const bool footfallOwnsLegSprings = footfallLibraryDrives();
                for (std::size_t i = 1; i < count && i < mRuntimeProfile->mBodies.size(); ++i)
                {
                    if (isDetachedWeaponBody(i) || !mRuntimeProfile->mBodies[i].mConstraint)
                        continue;
                    // When Footfall owns the legs, applyFootfallLibrarySprings composes
                    // elementalSpringScales directly so leg springs never fight call order.
                    if (footfallOwnsLegSprings
                        && ((mLeftLeg && (i == mLeftLeg->mHip || i == mLeftLeg->mKnee))
                            || (mRightLeg && (i == mRightLeg->mHip || i == mRightLeg->mKnee))))
                        continue;
                    const auto& motor = mRuntimeProfile->mBodies[i].mConstraint->mMotor;
                    // Never pass 0 Hz to Jolt (0 = rigid lock); enforce 0.5 Hz floor.
                    mRagdoll->setMotorSpring(i, std::max(0.5f, motor.mFrequency * springScale),
                        std::max(0.1f, motor.mDamping * dampScale));
                }
                mElementalSpringsModified = true;
            }
            else if (mElementalSpringsModified)
                restoreElementalSprings();

            if (changeTorque)
            {
                for (std::size_t i = 1; i < count && i < mBodyRegions.size(); ++i)
                {
                    if (isDetachedWeaponBody(i))
                        continue;
                    const auto r = mBodyRegions[i];
                    const bool isLeg = r == RagdollCore::AnatomicalRegion::LeftThigh
                        || r == RagdollCore::AnatomicalRegion::RightThigh
                        || r == RagdollCore::AnatomicalRegion::LeftCalf
                        || r == RagdollCore::AnatomicalRegion::RightCalf
                        || r == RagdollCore::AnatomicalRegion::LeftFoot
                        || r == RagdollCore::AnatomicalRegion::RightFoot;
                    const float tScale = isLeg ? legTorque : upperTorque;
                    if (std::abs(tScale - 1.0f) <= 0.02f)
                        continue;
                    RagdollCore::MotorTargetTelemetry motor;
                    mRagdoll->captureMotorTargetTelemetry(i, motor);
                    if (motor.mDrive && mRagdoll->setMotorTorqueLimits(i,
                            motor.mDrive->mMinimumTorque * tScale, motor.mDrive->mMaximumTorque * tScale))
                        mReactionMotorLimits.push_back({ i, motor.mDrive->mMinimumTorque, motor.mDrive->mMaximumTorque });
                }
            }

            // Edge-triggered alternating spasm / shiver pulse strictly <= 12 Hz
            // (fires once per half-period instead of stacking 3x per half-cycle).
            if (!shockRelease && ef.mSpasmHz > 0.0f && ef.mSpasmAmplitude > 0.0f)
            {
                const float clampedHz = std::min(ef.mSpasmHz, 12.0f);
                const std::uint32_t halfPeriodTicks
                    = std::max<std::uint32_t>(3u, static_cast<std::uint32_t>(std::lround(30.0f / clampedHz)));
                if (((mElementalStep - 1u) % halfPeriodTicks) == 0u)
                {
                    const float sign = (((mElementalStep - 1u) / halfPeriodTicks) & 1u) ? 1.0f : -1.0f;
                    const float amp = ef.mSpasmAmplitude * env;
                    for (std::size_t i = 0; i < count && i < mBodyRegions.size(); ++i)
                    {
                        const auto region = mBodyRegions[i];
                        float weight = 0.0f;
                        float sideSign = sign;
                        if (region == RagdollCore::AnatomicalRegion::Head)
                            weight = 0.90f;
                        else if (region == RagdollCore::AnatomicalRegion::Chest)
                            weight = 0.45f;
                        else if (region == RagdollCore::AnatomicalRegion::LeftUpperArm
                            || region == RagdollCore::AnatomicalRegion::LeftHand)
                        {
                            weight = 0.85f;
                            sideSign = sign;
                        }
                        else if (region == RagdollCore::AnatomicalRegion::RightUpperArm
                            || region == RagdollCore::AnatomicalRegion::RightHand)
                        {
                            weight = 0.85f;
                            sideSign = -sign;
                        }
                        if (weight <= 0.0f)
                            continue;
                        const JPH::BodyID bid = mRagdoll->getBodyId(i);
                        bodies.ActivateBody(bid);
                        const JPH::Vec3 spasm(sideSign * amp * weight * 0.65f, -sideSign * amp * weight * 0.45f,
                            sideSign * amp * weight);
                        bodies.SetAngularVelocity(bid, bodies.GetAngularVelocity(bid) + spasm);
                    }
                }
            }
            if (mElementalTimeLeft <= 0.0f)
                restoreElementalSprings();
            return;
        }
        else if (mElementalSpringsModified)
            restoreElementalSprings();

        // Legacy fallback when beginShockConvulsion was called directly.
        if (mShockConvulseTime <= 0.0f)
            return;
        mShockConvulseTime = std::max(0.0f, mShockConvulseTime - dt);
        ++mShockConvulseStep;
        const float env = std::clamp(mShockConvulseTime / 0.35f, 0.0f, 1.0f);
        // Flip direction every 3 physics ticks (10 Hz alternating tremor, <= 12 Hz).
        const float sign = ((mShockConvulseStep / 3u) & 1u) ? 1.0f : -1.0f;
        const float amp = (4.0f + 5.0f * mShockConvulseStrength) * env;
        const std::size_t count = mRagdoll->getBodyCount();
        for (std::size_t i = 0; i < count && i < mBodyRegions.size(); ++i)
        {
            const auto region = mBodyRegions[i];
            float weight = 0.0f;
            float sideSign = sign;
            if (region == RagdollCore::AnatomicalRegion::Head)
                weight = 0.95f;
            else if (region == RagdollCore::AnatomicalRegion::Chest)
                weight = 0.45f;
            else if (region == RagdollCore::AnatomicalRegion::LeftUpperArm
                || region == RagdollCore::AnatomicalRegion::LeftHand)
            {
                weight = 0.85f;
                sideSign = sign;
            }
            else if (region == RagdollCore::AnatomicalRegion::RightUpperArm
                || region == RagdollCore::AnatomicalRegion::RightHand)
            {
                weight = 0.85f;
                sideSign = -sign;
            }
            if (weight <= 0.0f)
                continue;
            const JPH::BodyID bid = mRagdoll->getBodyId(i);
            bodies.ActivateBody(bid);
            const JPH::Vec3 spasm(sideSign * amp * weight * 0.65f, -sideSign * amp * weight * 0.45f,
                sideSign * amp * weight);
            bodies.SetAngularVelocity(bid, bodies.GetAngularVelocity(bid) + spasm);
        }
    }


        void PassiveRagdollEntry::limitReactionMotors()
    {
        // (RXN-01's stabilization scale also lived here; removed 10-07,
        // user build 60 bookmark 14: "lets remove RXN".)
        if (mPowered && mRagdoll)
            stepHitGives(1.0f / 60.0f);
    }


        void PassiveRagdollEntry::restoreReactionMotors()
    {
        // Newest first: a body softened twice gets its original back.
        for (auto it = mReactionMotorLimits.rbegin(); it != mReactionMotorLimits.rend(); ++it)
            mRagdoll->setMotorTorqueLimits(it->mBody, it->mMinimum, it->mMaximum);
        mReactionMotorLimits.clear();
    }



        void PassiveRagdollEntry::addRegionDamage(RagdollCore::AnatomicalRegion region, float damage)
    {
        const std::size_t index = static_cast<std::size_t>(region);
        if (region == RagdollCore::AnatomicalRegion::Unknown || index >= mRegionDamage.size()
            || !std::isfinite(damage) || damage <= 0.0f)
            return;
        mRegionDamage[index] += damage;
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LIMB_DAMAGE_TINT");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled)
            return; // hiding the debug tint must not disable the damage ledger
        const float tint = 0.3f + 0.7f * std::min(1.0f, mRegionDamage[index] / sRegionDamageFullTint);
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
            animation->setAnatomicalDamageTint(RagdollCore::regionName(region), tint);
#endif
    }


        void PassiveRagdollEntry::clearRegionDamage()
    {
        mRegionDamage.fill(0.0f);
        // The marks and tints are scene graph: cleared on the main thread at
        // the next update (applyPendingTintClear). Called from a Lua script
        // (ragdoll.clearLimbDamage, the duel hub's reset), this ran on the
        // Lua thread while the main thread culled the scene, and removing
        // the wound marks crashed the renderer (10-06: RigGeometry::cull /
        // osg Group traversal at the hub's unarmed -> longsword reset, about
        // 3 runs in 4; build 57 too).
        mTintClearPending = true;
    }

        void PassiveRagdollEntry::applyPendingTintClear()
    {
        if (!mTintClearPending)
            return;
        mTintClearPending = false;
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
            animation->clearAnatomicalDamageTints();
    }

        void PassiveRagdollEntry::healRegionDamage(float share)
    {
        const float keep = 1.0f - std::clamp(share, 0.0f, 1.0f);
        for (std::size_t index = 0; index < mRegionDamage.size(); ++index)
        {
            float& damage = mRegionDamage[index];
            if (!(damage > 0.0f))
                continue;
            damage *= keep;
            if (damage >= 0.05f)
                continue;
            damage = 0.0f;
            if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                animation->setAnatomicalDamageTint(
                    RagdollCore::regionName(static_cast<RagdollCore::AnatomicalRegion>(index)), 0.0f);
        }
    }

}
