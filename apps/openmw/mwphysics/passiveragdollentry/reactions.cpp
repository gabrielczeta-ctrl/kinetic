// PassiveRagdollEntry: reactions implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 5 of 12: event transfer, reactions, the stumble catch and the stagger plan.
    // PhysicsSystem::Update has joined every callback job before this is
    // called. This is the single game-thread transfer of event ownership.
        auto PassiveRagdollEntry::hasPhysicalFollowThrough() const -> bool
    {
        return mAnimationPlaybackComplete && mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle
            && mAnimationAttackMotors && mAnimationAttackBraking > 0.0f
            && mPowered && mWeapon && mWeapon->mAttached;
    }


        auto PassiveRagdollEntry::contactAttackPhase() const -> MWMechanics::RagdollAttackPhase
    {
        return hasPhysicalFollowThrough() ? MWMechanics::RagdollAttackPhase::FollowThrough
                                         : mAnimationAttack.mPhase;
    }


        auto PassiveRagdollEntry::permitsNativeAttackContact(const RagdollCore::WeaponContactEvent& contact) const -> bool
    {
        if (bareFistPlannerActive() && contact.weaponRecordId().empty())
        {
            const bool leftMatch = mLeftArm
                && contact.weaponBodyIdentity() == mRagdoll->getBodyId(mLeftArm->mHand).GetIndexAndSequenceNumber();
            const bool rightMatch = mRightArm
                && contact.weaponBodyIdentity() == mRagdoll->getBodyId(mRightArm->mHand).GetIndexAndSequenceNumber();
            if (leftMatch)
                return fistHandOpenForSweep(0);
            if (rightMatch)
                return fistHandOpenForSweep(1);
            return false;
        }
        // Hand control's own swings and cuts strike whatever phase
        // the native attack a click started is in.
        if (mHscActive)
        {
            const bool idMatch = contact.swingIdentity() == mSwingIdentity
                || (mHscSinceCut <= connectSettings().mTrailing
                    && contact.swingIdentity() + 1 == mSwingIdentity);
            return contact.swingActive() && idMatch
                // The player's cuts only: NPC attacks do not run through
                // the wheel's cut stage the same way, and the window shut
                // every NPC blow out (NPCHIT-01: 0-1 blows on the player in
                // 30 s against 4-6; user build 62: "NPCs can't hit me").
                && (!connectSettings().mOn || getPtr() != MWMechanics::getPlayer() || hscStrikeOpen());
        }
        return MWMechanics::permitsRagdollAttackContact(mAnimationAttackOwned,
            contactAttackPhase(), contact.swingActive(), contact.swingIdentity(), mSwingIdentity);
    }

        auto PassiveRagdollEntry::bladeDistance(JPH::RVec3Arg point) const -> float
    {
        if (!mWeapon || !mWeapon->mAttached || mWeapon->mHandBody >= mRagdoll->getBodyCount())
            return std::numeric_limits<float>::infinity();
        const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody);
        const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mHandBody);
        if (!hand || !turn)
            return std::numeric_limits<float>::infinity();
        const JPH::Vec3 ab(*turn * mWeapon->mBladeAxis * std::max(mWeapon->tipDistanceFromHand(), 0.0f));
        const float lengthSq = ab.LengthSq();
        const float u
            = lengthSq > 1e-6f ? std::clamp(JPH::Vec3(point - *hand).Dot(ab) / lengthSq, 0.0f, 1.0f) : 0.0f;
        return static_cast<float>((point - (*hand + JPH::RVec3(ab * u))).Length());
    }

        void PassiveRagdollEntry::traceAiCut(float dt)
    {
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_AI_AIM_TRACE", 0.0f) > 0.0f; });
        static const auto& trace = trace_tuned.get();
        if (!trace || getPtr() == MWMechanics::getPlayer())
            return;
        const bool cutting = mHscActive && mAttackStage == AttackStage::Cut;
        const auto& id = getPtr().getCellRef().getRefId();
        if (!cutting && !mAiCutTracing)
            mAiCutArmed = true;
        const bool winding = mHscActive && mAttackStage == AttackStage::Wind;
        if (winding && !mAiCutWinding && mHscFoe)
        {
            const JPH::Vec3 to(*mHscFoe - mRagdoll->getReferencePosition());
            Log(Debug::Info) << "RAGDOLL_AI_WIND actor=" << id << " gap=" << std::hypot(to.GetX(), to.GetY());
        }
        mAiCutWinding = winding;
        if (cutting && !mAiCutTracing && mAiCutArmed)
        {
            mAiCutArmed = false;
            mAiCutTracing = true;
            mAiCutTime = 0.0f;
            mAiCutClosest = std::numeric_limits<float>::infinity();
            ++mAiCutCount;
            float gap = -1.0f, az = 0.0f, dz = 0.0f;
            if (mHscFoe)
            {
                const JPH::RVec3 self = mRagdoll->getReferencePosition();
                const JPH::Vec3 to(*mHscFoe - self);
                gap = std::hypot(to.GetX(), to.GetY());
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const float fx = std::sin(yaw), fy = std::cos(yaw);
                az = osg::RadiansToDegrees(std::atan2(to.GetX() * fy - to.GetY() * fx, to.GetX() * fx + to.GetY() * fy));
                dz = to.GetZ();
            }
            Log(Debug::Info) << "RAGDOLL_AI_CUT_BEGIN actor=" << id << " n=" << mAiCutCount
                             << " line=" << osg::RadiansToDegrees(mAttackAngle) << " foe=" << (mHscFoe ? 1 : 0)
                             << " gap=" << gap << " az=" << az << " dz=" << dz << " assist=" << mHscFoeAssist
                             << " el=" << mHscAimElevation << " control=" << mSwingStats.mControl;
        }
        if (!mAiCutTracing)
            return;
        mAiCutTime += dt;
        if (cutting)
            mAiCutCutTime = mAiCutTime;
        if (mHscFoe)
            mAiCutClosest = std::min(mAiCutClosest, bladeDistance(*mHscFoe));
        // To the recovery's end, at most 1.5 s (one cut is one line,
        // however long its stage lasts).
        const bool over = (!cutting && mAttackStage != AttackStage::Recover) || mAiCutTime > 1.5f;
        if (over)
        {
            mAiCutTracing = false;
            Log(Debug::Info) << "RAGDOLL_AI_CUT_END actor=" << id << " n=" << mAiCutCount
                             << " closest=" << (std::isfinite(mAiCutClosest) ? mAiCutClosest : -1.0f)
                             << " time=" << mAiCutTime << " cut_time=" << mAiCutCutTime;
        }
    }


    // GUARD-COVER: how far a contact point lies from what this body
    // guards with - its weapon (hand to tip), its shield, or with no
    // weapon its hands. Infinite when none is known.
        auto PassiveRagdollEntry::guardCoverDistance(JPH::RVec3Arg point) const -> float
    {
        float best = std::numeric_limits<float>::infinity();
        const auto pointTo = [&](JPH::RVec3Arg a, JPH::RVec3Arg b) {
            const JPH::Vec3 ab(b - a);
            const float lengthSq = ab.LengthSq();
            const float u = lengthSq > 1e-6f
                ? std::clamp(JPH::Vec3(point - a).Dot(ab) / lengthSq, 0.0f, 1.0f) : 0.0f;
            best = std::min(best, static_cast<float>((point - (a + JPH::RVec3(ab * u))).Length()));
        };
        if (mShield && mShield->mShieldBody < mRagdoll->getBodyCount())
        {
            if (const auto shield = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mShield->mShieldBody))
            {
                pointTo(*shield, *shield);
                if (mLeftArm)
                {
                    const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
                    const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mElbow);
                    if (hand && elbow)
                        pointTo(*elbow, *hand);
                }
                best = std::max(0.0f, best - 10.0f);
            }
        }
        if (mWeapon && mWeapon->mAttached && mWeapon->mHandBody < mRagdoll->getBodyCount())
        {
            const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody);
            const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mHandBody);
            if (hand && turn)
                pointTo(*hand,
                    *hand + JPH::RVec3(*turn * mWeapon->mBladeAxis * std::max(mWeapon->tipDistanceFromHand(), 0.0f)));
        }
        else
            for (const auto* arm : { &mLeftArm, &mRightArm })
                if (*arm)
                {
                    const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, (*arm)->mHand);
                    const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, (*arm)->mElbow);
                    if (hand && elbow)
                        pointTo(*elbow, *hand);
                    else if (hand)
                        pointTo(*hand, *hand);
                }
        return best;
    }


    // RXN-02 M2: what this body was doing when a blow landed.
        auto PassiveRagdollEntry::blowVictimState() const -> RagdollCore::BlowVictimState
    {
        RagdollCore::BlowVictimState state;
        state.mWindingUp = mHscActive && mAttackStage == AttackStage::Wind;
        state.mAttacking = state.mWindingUp || (mHscActive && mAttackStage == AttackStage::Cut)
            || mSwing.mSwinging || mAiStrikeActive;
        state.mGuarding = mGuardActive;
        state.mMoving = !mTargetHorizontalVelocity.IsNearZero();
        state.mReacting = mHitStun.active();
        if (mControllerOutput)
        {
            const auto mode = mControllerOutput->mMode;
            state.mDown = mode == RagdollCore::ActiveControllerMode::Falling
                || mode == RagdollCore::ActiveControllerMode::Fallen
                || mode == RagdollCore::ActiveControllerMode::GettingUp;
        }
        if (mControllerInput)
        {
            const JPH::Vec3 velocity = mControllerInput->mCenterOfMassVelocity;
            state.mSpeed = std::hypot(velocity.GetX(), velocity.GetY());
        }
        return state;
    }


    // RXN-02 V2 (docs/ragdoll/designs/RXN-02-reaction-controller.md):
    // the reaction controller answers every blow - the struck chain's
    // give, the snap, the region reflexes, the interrupt, the bearings.
    // (M8 10-07: the only path; the user kept it after build 67.)
    // The controller's sizes, tunable without a build:
    // OPENMW_RAGDOLL_REACTION_V2_TUNE = "head away, trunk fold, trunk
    // turn, arm fling, knee bend (rad at a heavy blow), head snap, trunk
    // snap (rad/s), give floor heavy, reflex onset (s)" (empty fields keep
    // the defaults).
        auto PassiveRagdollEntry::reactionSettingsV2() -> RagdollCore::ReactionSettings
    {
        RagdollCore::ReactionSettings settings;
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_TUNE"))
        {
            float* fields[] = { &settings.mHeadAway, &settings.mTrunkFold, &settings.mTrunkTurn, &settings.mArmFling,
                &settings.mKneeBend, &settings.mSnapHead, &settings.mSnapTrunk, &settings.mGiveFloorHeavy,
                &settings.mReflexOnset };
            std::string spec(text);
            std::size_t field = 0, start = 0;
            while (field < std::size(fields) && start <= spec.size())
            {
                const std::size_t end = std::min(spec.find(',', start), spec.size());
                const std::string item = spec.substr(start, end - start);
                if (!item.empty())
                    *fields[field] = static_cast<float>(std::atof(item.c_str()));
                ++field;
                start = end + 1;
            }
        }
        // How long a covering reflex holds (user 10-10: "I see them hold
        // their head for a bit after a hit but they should stay there a
        // little bit longer"): OPENMW_RAGDOLL_REACTION_V2_COVER_HOLD =
        // seconds the arms stay up over the face (before visibility's
        // sqrt(k); default 0.35).
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_COVER_HOLD"))
            if (const float value = static_cast<float>(std::atof(text)); value > 0.0f && value < 5.0f)
                settings.mArmsUpHold = value;
        // Visibility (user 10-07 on build 67: "the hit reactions ... are
        // barely doing anything"; REACT-05: an armed fighter's reaction
        // drowns in its own fighting): sizes and snaps x k (within caps),
        // holds longer by sqrt(k). The push scales with it
        // (applyBlowReaction). OPENMW_RAGDOLL_REACTION_V2_VIS = k (1 = off).
        if (const float k = reactionVisibility(); k != 1.0f)
        {
            settings.mHeadAway = std::min(settings.mHeadAway * k, 1.3f);
            settings.mTrunkFold = std::min(settings.mTrunkFold * k, 1.1f);
            settings.mTrunkTurn = std::min(settings.mTrunkTurn * k, 0.9f);
            settings.mArmFling = std::min(settings.mArmFling * k, 2.5f);
            settings.mKneeBend = std::min(settings.mKneeBend * k, 1.1f);
            settings.mSnapHead = std::min(settings.mSnapHead * k * 0.55f, settings.mHeadSpinCap);
            settings.mSnapTrunk = std::min(settings.mSnapTrunk * k * 0.70f, 10.0f);
            settings.mUnsnapRatio = std::min(settings.mUnsnapRatio, 0.28f);
            settings.mTrunkFold = std::max(settings.mTrunkFold, 0.38f);
            const float hold = std::sqrt(std::max(k, 0.1f));
            settings.mReflexHold *= hold;
            settings.mArmsUpHold *= hold;
            settings.mArmFlingHold *= hold;
            settings.mReflexRelease *= hold;
        }
        // M5 leg give-out (injury): a leg blow costing `share` of the
        // victim's health gives the leg out fully (onBlowV2 passes the
        // damage as a percentage of health). OPENMW_RAGDOLL_REACTION_V2_LEG
        // = "share, dip units, weakness, seconds, knee rad" (share 0 = off).
        // Bearings (user 10-07: "the opponent should take a second to get
        // their bearings ... stagger logic based on stamina and health").
        // OPENMW_RAGDOLL_REACTION_V2_BEARINGS = "base s, s per severity,
        // tired, hurt, poise floor, blunt" (base 0 = off).
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_BEARINGS"))
            std::sscanf(text, "%f,%f,%f,%f,%f,%f", &settings.mBearingsBase, &settings.mBearingsPerSeverity,
                &settings.mBearingsTired, &settings.mBearingsHurt, &settings.mPoiseFloor,
                &settings.mBluntConcussion);
        settings.mLegInjuryDamage = legGiveOutSettings()[0] * 100.0f;
        settings.mLegGiveOutWeakness = legGiveOutSettings()[2];
        settings.mLegGiveOutTime = legGiveOutSettings()[3];
        settings.mLegGiveOutKnee = legGiveOutSettings()[4];
        if (armsByTier())
            settings.mArmsUpTier = RagdollCore::ReactionTier::Stagger;
        settings.mTrunkRelease = std::max(0.0f, rxn2SettleSettings()[1]); // B2 (poweredpose.inl)
        settings.mGuardFlingCut = guardFlingCut();
        settings.mGuardTierBeaten = guardTierSettings().mBeaten;
        settings.mBeatenGuardFullFling = true;
        return settings;
    }

    // Round 4, blocked hits: OPENMW_RAGDOLL_RXN2_GUARD_TIER = "beaten, held"
    // (unset or 0,0 = as today). Beaten 1: a beaten guard's tier is its
    // measured tier raised by one (2: the measured tier), not a forced
    // stagger; held 1: a held block plans at most one step (ragdollcore
    // beatenGuardTier, StaggerStart::mHeldBlock).
        auto PassiveRagdollEntry::guardTierSettings() -> const RagdollCore::GuardTierSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::GuardTierSettings>(
            [] { return RagdollCore::parseGuardTier(RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_GUARD_TIER")); });
        return value_tuned.get();
    }

    // Round 4, blocked hits: OPENMW_RAGDOLL_RXN2_GUARD_FLING = cut, the share
    // of the struck arm's reflex fling a blocked blow loses (0 = as a body
    // hit's, 1 = none; ragdollcore guardFlingScale).
        auto PassiveRagdollEntry::guardFlingCut() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_GUARD_FLING");
            const float cut = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return std::isfinite(cut) ? std::clamp(cut, 0.0f, 1.0f) : 0.0f;
        });
        return value_tuned.get();
    }

    // Round 4: OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK = 1: while a stagger plan
    // runs, the blow's stumble walk (mSoftRootStumbleTime) is not handed to
    // the character controller and is cleared, so the capsule does not walk
    // with the push while the plan steps the feet (0 = as before).
        auto PassiveRagdollEntry::noStumbleWalk() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK");
            return text && std::atoi(text) != 0;
        });
        return value_tuned.get();
    }

    // Round 4 B1, arms by tier (bench 25 Nov: a light head blow, a flinch
    // with no plan, lifted the free arm 68 deg by the hands-to-face cover;
    // every plan, a one-step flinch's too, put both free arms out 63 deg).
    // On: the face is covered from a Stagger up, and the plan's arms-out
    // goes to the arm away from the fall on one step, both (unequal) on
    // more (ragdollcore staggerArmShares). OPENMW_RAGDOLL_RXN2_ARMS_TIER
    // (0 = as before).
    // Guard-movement fix, cause 2: OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE =
    // "on, gap s, flinch dv, arms by dv" (staggerplan.hpp
    // StaggerHoldSettings; unset = as before). 11-25 review: 64 guard
    // plans in ~200 s, the capsule running on while the feet stepped.
        auto PassiveRagdollEntry::staggerHoldSettings() -> const RagdollCore::StaggerHoldSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StaggerHoldSettings>([] {
            return RagdollCore::parseStaggerHold(RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE"));
        });
        return value_tuned.get();
    }

    // The hold applies to fighting NPCs only (the player's own body and
    // calm NPCs keep today's plans).
        auto PassiveRagdollEntry::staggerHoldApplies() const -> bool
    {
        if (!staggerHoldSettings().mOn)
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr == MWMechanics::getPlayer())
            return false;
        return ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat();
    }

        auto PassiveRagdollEntry::armsByTier() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_ARMS_TIER");
            return text && std::atoi(text) > 0;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::reactionVisibility() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_VIS");
            const float k = text ? static_cast<float>(std::atof(text)) : 1.0f;
            return std::isfinite(k) ? std::clamp(k, 0.5f, 3.0f) : 1.0f;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::legGiveOutSettings() -> const std::array<float, 5>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            std::array<float, 5> v{ 0.0f, 24.0f, 0.15f, 1.2f, 1.3f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_LEG"))
                std::sscanf(text, "%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::kneelTraceOn() -> bool
    {
        static const auto on_tuned
            = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_KNEEL_TRACE") != nullptr; });
        return on_tuned.get();
    }

    // The COM above the lower foot (0 when the feet are not known).
        auto PassiveRagdollEntry::kneelHeight() const -> float
    {
        if (!mSituationKnown || !mRagdoll || !mLeftLeg || !mRightLeg)
            return 0.0f;
        float lowest = std::numeric_limits<float>::max();
        for (const auto* leg : { &*mLeftLeg, &*mRightLeg })
            if (const auto p = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, leg->mFoot))
                lowest = std::min(lowest, static_cast<float>(p->GetZ()));
        return lowest == std::numeric_limits<float>::max() ? 0.0f
                                                           : static_cast<float>(mSituationCom.GetZ()) - lowest;
    }

        void PassiveRagdollEntry::beginKneelTrace(std::uint64_t blow, RagdollCore::ReactionTier tier, float dv)
    {
        if (!kneelTraceOn())
            return;
        mKneelAge = 0.0f;
        mKneelSample = 0.0f;
        mKneelStart = kneelHeight();
        mKneelLowest = mKneelStart;
        mKneelLowestAt = 0.0f;
        mKneelRootAtLowest = mRollLastStrength;
        mKneelDv = dv;
        mKneelStepsAtBlow = mStaggerPosture.stepsTaken();
        mKneelTier = RagdollCore::reactionTierName(tier);
        mKneelBlow = blow;
        mKneelHeights.clear();
        mKneelRoots.clear();
    }

        void PassiveRagdollEntry::stepKneelTrace(float dt)
    {
        if (mKneelAge < 0.0f)
            return;
        mKneelAge += dt;
        const float h = kneelHeight();
        if (h > 0.0f && h < mKneelLowest)
        {
            mKneelLowest = h;
            mKneelLowestAt = mKneelAge;
            mKneelRootAtLowest = mRollLastStrength;
        }
        mKneelSample += dt;
        if (mKneelSample >= 0.1f - 1e-4f)
        {
            mKneelSample = 0.0f;
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%s%.0f", mKneelHeights.empty() ? "" : ",", h);
            mKneelHeights += buf;
            std::snprintf(buf, sizeof(buf), "%s%.2f", mKneelRoots.empty() ? "" : ",", mRollLastStrength);
            mKneelRoots += buf;
        }
        if (mKneelAge >= 2.5f)
        {
            Log(Debug::Info) << "RAGDOLL_KNEEL actor=" << getPtr().getCellRef().getRefId() << " blow=" << mKneelBlow
                             << " tier=" << mKneelTier << " dv=" << mKneelDv << " start=" << mKneelStart
                             << " lowest=" << mKneelLowest << " drop=" << (mKneelStart - mKneelLowest)
                             << " at=" << mKneelLowestAt << " root_at_lowest=" << mKneelRootAtLowest
                             << " steps=" << (mStaggerPosture.stepsTaken() - mKneelStepsAtBlow)
                             << " plan=" << mStaggerPosture.active() << " toppled=" << mSoftRootToppled
                             << " h=" << mKneelHeights << " root=" << mKneelRoots;
            mKneelAge = -1.0f;
        }
    }

        auto PassiveRagdollEntry::pelvisHoldGain() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>(
            [] { return RagdollCore::parsePelvisHold(RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_PELVIS_HOLD")); });
        return value_tuned.get();
    }


        auto PassiveRagdollEntry::reactionVictimV2() const -> RagdollCore::ReactionVictim
    {
        RagdollCore::ReactionVictim victim;
        const RagdollCore::BlowVictimState state = blowVictimState();
        victim.mAttacking = state.mAttacking;
        victim.mCutting = mHscActive && mAttackStage == AttackStage::Cut;
        victim.mWindShare = mHscActive && mAttackStage == AttackStage::Wind ? std::clamp(mAttackWind, 0.0f, 1.0f) : 0.0f;
        victim.mGuarding = state.mGuarding;
        victim.mDown = state.mDown;
        // Staggering = getting its bearings (PGC owns balance; no bands).
        victim.mStaggering = mLastBearings > 0.0f;
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        const auto ratio = [](const auto& stat) {
            return stat.getModified() > 0.0f ? std::clamp(stat.getCurrent() / stat.getModified(), 0.0f, 1.0f) : 1.0f;
        };
        victim.mFatigue = ratio(stats.getFatigue());
        victim.mHealth = ratio(stats.getHealth());
        victim.mThreatRank = (getPtr() == MWMechanics::getPlayer()) ? 0.0f : aiThreatRank();
        return victim;
    }


    // The body's facing (from the actor's yaw) and up, world space.
        auto PassiveRagdollEntry::reactionForward() const -> JPH::Vec3
    {
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        return JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
    }


    // A counted blow: `impulse` is what the strike gave the struck part
    // (world), `com` and `mass` the whole body's.
    // PGC-03 B4-B7: the stagger plan (ragdollcore/staggerplan.hpp).
    // OPENMW_RAGDOLL_STAGGER_PLAN = "on, flinch dv, 3rd-step dv, 4th-step
    // dv, heavy dv, step per dv, swing s, under-recover share, lean rad,
    // arms rad, head rad, skid u/s" (unset or first 0 = off).
        auto PassiveRagdollEntry::staggerSettings() -> const RagdollCore::StaggerSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StaggerSettings>([] {
            RagdollCore::StaggerSettings s;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STAGGER_PLAN"))
            {
                float on = 0.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &on, &s.mFlinchDv, &s.mStaggerDv[1],
                    &s.mStaggerDv[2], &s.mHeavyDv, &s.mStepPerDv, &s.mSwingTime, &s.mUnderRecover, &s.mLean,
                    &s.mArms, &s.mHead, &s.mSkidSpeed);
                s.mEnabled = on > 0.0f;
            }
            // A flinch on a body running faster than this leaves its step
            // to the gait (staggerplan.hpp, mFlinchRunSpeed).
            // OPENMW_RAGDOLL_FLINCH_RUN = u/s (0 = every flinch steps).
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FLINCH_RUN"))
            {
                const float speed = static_cast<float>(std::atof(text));
                if (std::isfinite(speed) && speed >= 0.0f)
                    s.mFlinchRunSpeed = speed;
            }
            // Item 6 (11-24 night): a travelling body's unchained step
            // leads by its own travel over the swing (staggerplan.hpp,
            // mLead). OPENMW_RAGDOLL_STAGGER_LEAD = "share, travel"
            // (share 0 = the step lands off the body's start, as before).
            std::array<float, 2> lead{ s.mLead, s.mLeadTravel };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_LEAD", lead);
            if (std::isfinite(lead[0]) && lead[0] >= 0.0f)
                s.mLead = lead[0];
            if (std::isfinite(lead[1]) && lead[1] >= 0.0f)
                s.mLeadTravel = lead[1];
            // Never the same twice: the steps' reach and swing vary by the
            // seed, the arms counterbalance the lean (staggerplan.hpp).
            // OPENMW_RAGDOLL_STAGGER_VARIATION = "share, arms counter" (0 = off).
            std::array<float, 2> variation{ s.mVariation, s.mArmsCounter };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_VARIATION", variation);
            s.mVariation = std::clamp(variation[0], 0.0f, 0.4f);
            s.mArmsCounter = std::max(0.0f, variation[1]);
            // Round 2 A (user's play 11-24 morning, staggerplan.hpp):
            // OPENMW_RAGDOLL_STAGGER_STANCE = "half width, clearance";
            // OPENMW_RAGDOLL_STAGGER_CHAIN_LEAD = share;
            // OPENMW_RAGDOLL_STAGGER_RECOVER = "steps, moving give-up,
            // moving abort"; OPENMW_RAGDOLL_STAGGER_HARD_FLINCH = dv.
            // 0 restores the earlier rule each.
            std::array<float, 2> stance{ s.mStanceHalfWidth, s.mFootClearance };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_STANCE", stance);
            s.mStanceHalfWidth = std::max(0.0f, stance[0]);
            s.mFootClearance = std::max(0.0f, stance[1]);
            std::array<float, 1> chainLead{ s.mChainLead };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_CHAIN_LEAD", chainLead);
            s.mChainLead = std::max(0.0f, chainLead[0]);
            std::array<float, 3> recover{ static_cast<float>(s.mRecoverySteps), s.mMovingGiveUp ? 1.0f : 0.0f,
                s.mMovingAbortRatio };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_RECOVER", recover);
            s.mRecoverySteps = std::clamp(static_cast<int>(recover[0]), 0, 6);
            s.mMovingGiveUp = recover[1] > 0.0f;
            s.mMovingAbortRatio = std::max(0.0f, recover[2]);
            std::array<float, 1> hard{ s.mHardFlinchDv };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_HARD_FLINCH", hard);
            s.mHardFlinchDv = std::max(0.0f, hard[0]);
            // E: balance judged against the body's own travel.
            // OPENMW_RAGDOLL_STAGGER_OWN_TRAVEL = "on, trail seconds" (0 = the whole velocity).
            std::array<float, 2> own{ s.mJudgeOwnTravel ? 1.0f : 0.0f, s.mTrailTime };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_OWN_TRAVEL", own);
            s.mJudgeOwnTravel = own[0] > 0.0f;
            s.mTrailTime = std::clamp(own[1], 0.0f, 0.5f);
            return s;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // How fast the body travels under its own request: the lesser of what
    // the actor asks and what the body does.
        auto PassiveRagdollEntry::ownTravelSpeed() const -> float
    {
        if (!mSituationKnown)
            return 0.0f;
        return std::min(mQueuedInputSpeed, std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()));
    }

    // Item 4 (11-24 night), the stumble catch (ragdollcore
    // stumblecatch.hpp): a body too far off balance for its steps goes
    // down to a knee or a hand, holds, and pushes back up, instead of
    // the root hauling it upright or the fall. Off by default.
    // OPENMW_RAGDOLL_STUMBLE_CATCH = "on, catch lean, fall lean, catch
    // up-dot"; _TIME = "down, hold, push up, root yield" (base seconds,
    // the root's share left while down); _POSE = "knee drop, hand drop,
    // hips, trunk lean"; _BLOW = "break dv, hold per blow" (a blow from
    // the break dv fells a catch, a lighter one keeps it down longer).
        auto PassiveRagdollEntry::stumbleCatchSettings() -> const RagdollCore::StumbleCatchSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::StumbleCatchSettings>([] {
            RagdollCore::StumbleCatchSettings s;
            std::array<float, 6> on{ 0.0f, s.mCatchLean, s.mFallLean, s.mCatchUpDot, s.mCatchCapture, s.mCaptureLean };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STUMBLE_CATCH", on);
            s.mEnabled = on[0] > 0.0f;
            s.mCatchLean = on[1];
            s.mFallLean = on[2];
            s.mCatchUpDot = on[3];
            s.mCatchCapture = on[4];
            s.mCaptureLean = on[5];
            std::array<float, 5> time{ s.mDownTime, s.mHoldTime, s.mPushTime, s.mRootYield, s.mStanceYield };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STUMBLE_CATCH_TIME", time);
            s.mStanceYield = time[4];
            s.mDownTime = time[0];
            s.mHoldTime = time[1];
            s.mPushTime = time[2];
            s.mRootYield = time[3];
            std::array<float, 4> pose{ s.mKneeDrop, s.mHandDrop, s.mHipsToward, s.mTrunkLean };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STUMBLE_CATCH_POSE", pose);
            s.mKneeDrop = pose[0];
            s.mHandDrop = pose[1];
            s.mHipsToward = pose[2];
            s.mTrunkLean = pose[3];
            std::array<float, 2> blow{ s.mBreakDv, s.mBlowHold };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STUMBLE_CATCH_BLOW", blow);
            s.mBreakDv = blow[0];
            s.mBlowHold = blow[1];
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STUMBLE_CATCH_KNEE_BEHIND"))
                s.mKneeUnderHips = std::atoi(text) == 0;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STUMBLE_CATCH_HAND_ALONE"))
                s.mHandAlone = std::atoi(text) != 0;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STUMBLE_CATCH_DIPS"))
                s.mStartDips = std::atoi(text) != 0;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STUMBLE_CATCH_KNOCKDOWN"))
            {
                const float share = static_cast<float>(std::atof(text));
                s.mKnockdownShare = std::isfinite(share) ? std::max(0.0f, share) : s.mKnockdownShare;
            }
            std::array<float, 5> gate{ s.mAfterPlan, s.mShoveRequest, s.mCooldown, s.mNoCatchLow, s.mNoCatchHigh };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STUMBLE_CATCH_GATE", gate);
            s.mAfterPlan = gate[0];
            s.mShoveRequest = gate[1];
            s.mCooldown = gate[2];
            s.mNoCatchLow = gate[3];
            s.mNoCatchHigh = gate[4];
            s.mToppleUpDot = softRootHitSettings().mToppleUpDot;
            return s;
        });
        return value_tuned.get();
    }

    // Balance V3 stage 3 (RECOVERY-DESIGN S3-6): the catch is on for a
    // powered NPC as the controller's cannot-capture route only
    // (balancev3.inl balanceV3StumbleCatch); with the switch off no other
    // cause (lean, tilt, capture, a near-threshold knockdown) starts one.
        auto PassiveRagdollEntry::stumbleCatchV3Only() const -> bool
    { return !stumbleCatchSettings().mEnabled && balanceV3OwnsSteps(); }

        auto PassiveRagdollEntry::stumbleCatchSettingsHere() const -> const RagdollCore::StumbleCatchSettings&
    {
        static const auto on_tuned = RagdollCore::tuned<RagdollCore::StumbleCatchSettings>([] {
            RagdollCore::StumbleCatchSettings s = stumbleCatchSettings();
            s.mEnabled = true;
            if (fullPhysicalEnabled())
            {
                // Athletic knee/hand bracing: catch heavy stumbles on a
                // palm or knee and spring back up instead of going flat.
                s.mHandAlone = true;
                s.mDownTime = 0.22f;
                s.mHoldTime = 0.14f;
                s.mPushTime = 0.42f;
                s.mCooldown = 0.8f;
            }
            return s;
        });
        return stumbleCatchV3Only() ? on_tuned.get() : stumbleCatchSettings();
    }

    // Criterion 3 (user 11-24 quality bar): this share of a blow on a
    // standing, powered body goes to the pelvis instead of the part hit,
    // so the whole body is carried into its catch steps instead of
    // folding at the waist. The momentum the reaction reads is the same.
    // OPENMW_RAGDOLL_BLOW_PELVIS_SHARE (0 = off; suggested 0.3).
        auto PassiveRagdollEntry::blowPelvisShare(std::size_t struck) const -> float
    {
        static const auto share_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BLOW_PELVIS_SHARE");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 0.8f) : 0.0f;
        });
        const float share = share_tuned.get();
        if (!(share > 0.0f) || !mPelvisBodyIndex || *mPelvisBodyIndex == struck
            || !currentBodyLifecycle().mIsStandingControlled)
            return 0.0f;
        return share;
    }

        auto PassiveRagdollEntry::stumblePelvisZ() const -> std::optional<float>
    {
        if (!mRagdoll || !mPelvisBodyIndex)
            return std::nullopt;
        const auto p = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        if (!p)
            return std::nullopt;
        return static_cast<float>(p->GetZ());
    }

        auto PassiveRagdollEntry::stumbleCatching() const -> bool
    {
        return mStumbleCatch.active() && mStumbleOut.mPhase != RagdollCore::StumblePhase::None
            && mFixedSteps - mStumbleSteppedAt <= 10;
    }

        auto PassiveRagdollEntry::stumbleCatchDrop() const -> float
    { return stumbleCatching() ? mStumbleOut.mDrop : 0.0f; }

        auto PassiveRagdollEntry::stumbleCatchHips() const -> JPH::Vec3
    {
        if (!stumbleCatching())
            return JPH::Vec3::sZero();
        // Both knees buckle forward under a dying body: the hips follow them, not the blow.
        if (isDeathSinking())
            return reactionForward() * (8.0f * mStumbleOut.mDepth);
        return mStumbleOut.mHips;
    }

    // The feet as the stagger plan and the catch read them.
        auto PassiveRagdollEntry::staggerFeet(const RagdollCore::FootfallInput& input, std::array<RagdollCore::StaggerFoot, 2>& feet) const -> bool
    {
        if (!mFootfallLibrary || !mRagdoll || !input.mLegs[0] || !input.mLegs[1])
            return false;
        const auto& feetNow = mFootfallLibrary->feet();
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto p = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, input.mLegs[side]->mFoot);
            if (!p)
                return false;
            feet[side].mPosition = *p;
            feet[side].mSwinging = feetNow[side].mSwinging;
            feet[side].mContact = side == 0 ? mSupportEstimate && mSupportEstimate->mLeftFootSupported
                                            : mSupportEstimate && mSupportEstimate->mRightFootSupported;
        }
        return true;
    }

        auto PassiveRagdollEntry::stumbleCatchInput(
        const std::array<RagdollCore::StaggerFoot, 2>& feet, bool gaveUp) const -> RagdollCore::StumbleCatchInput
    {
        RagdollCore::StumbleCatchInput in;
        const auto flat = [](JPH::RVec3Arg p) {
            return JPH::Vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ()));
        };
        const JPH::Vec3 com = flat(mSituationCom), left = flat(feet[0].mPosition), right = flat(feet[1].mPosition);
        const bool swinging = feet[0].mSwinging || feet[1].mSwinging;
        in.mOnGround = mSituationKnown && mControllerInput && (feet[0].mContact || feet[1].mContact)
            && currentBodyLifecycle().mIsStandingControlled && mFallDecidedTime > 1.5f;
        // A blow being recovered from, the balance catch at work, or the
        // body moving 40+ u/s off its request (a shove that is no blow:
        // trial run 1, 11-24 02:40 - the suites' pushes are raw impulses
        // and no catch could start).
        // R3 trial 2 (11-25 02:54): with the balance episode, a root
        // under full strength and any 40 u/s off the request counted,
        // charging guards caught 27 times in 55 s. Now a
        // stagger plan or its last mAfterPlan s, or a shove on a body
        // asking to stand.
        const auto& gate = stumbleCatchSettings();
        // Not its own punch's lunge (R3 Fists FIST-09, 11-25: a player's
        // lunge into a tap read as a shove and went to a knee).
        const bool shoved = mControllerInput && !mFistStepping
            && std::hypot(mControllerInput->mTargetHorizontalVelocity.GetX(),
                   mControllerInput->mTargetHorizontalVelocity.GetY())
                < gate.mShoveRequest
            && JPH::Vec3(mControllerInput->mCenterOfMassVelocity.GetX() - mControllerInput->mTargetHorizontalVelocity.GetX(),
                   mControllerInput->mCenterOfMassVelocity.GetY() - mControllerInput->mTargetHorizontalVelocity.GetY(), 0.0f)
                    .Length() > 40.0f;
        // The trial's 27 catches had 2 within a stagger plan or 0.6 s
        // after it; the rest were flinches' hit stuns and charges. A
        // lost balance is a stagger: the hit stun alone no longer counts.
        in.mAfterHit = mStaggerPosture.active() || mStaggerSincePlan < gate.mAfterPlan || shoved;
        in.mLean = swinging ? 0.0f : RagdollCore::stumbleLean(com, left, right);
        const JPH::Vec3 capture(mSituation.mCapturePoint.mX, mSituation.mCapturePoint.mY, 0.0f);
        in.mCaptureOutside = RagdollCore::stumbleOutside(capture, left, right);
        in.mStepCanCatch = swinging;
        in.mTorsoUpDot = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        in.mStaggerGaveUp = gaveUp;
        // Where the weight goes: the capture point, else the centre of
        // mass outside the feet, else the stagger's push.
        JPH::Vec3 toward(capture.GetX() - com.GetX(), capture.GetY() - com.GetY(), 0.0f);
        if (toward.Length() < 5.0f)
        {
            const JPH::Vec3 mid = (left + right) * 0.5f;
            toward = JPH::Vec3(com.GetX() - mid.GetX(), com.GetY() - mid.GetY(), 0.0f);
            if (toward.Length() < 3.0f && mStaggerPosture.posture() > 0.0f)
                toward = mStaggerPosture.direction();
        }
        in.mFallDirection = toward.NormalizedOr(reactionForward());
        in.mFacing = reactionForward();
        in.mLeftFoot = left;
        in.mRightFoot = right;
        in.mCenterOfMass = com;
        in.mVelocity = JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        const auto& fatigue = stats.getFatigue();
        in.mFatigue = fatigue.getModified() > 0.0f
            ? std::clamp(fatigue.getCurrent() / fatigue.getModified(), 0.0f, 1.0f) : 1.0f;
        const auto& health = stats.getHealth();
        in.mHealth = health.getModified() > 0.0f
            ? std::clamp(health.getCurrent() / health.getModified(), 0.0f, 1.0f) : 1.0f;
        in.mAgility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        in.mWeaponControl = std::clamp(mSwingStats.mControl, 0.0f, 1.0f);
        in.mWeaponDrawn = stats.getDrawState() == MWMechanics::DrawState::Weapon;
        in.mSeed = static_cast<std::uint32_t>(std::hash<std::string>()(getPtr().getCellRef().getRefId().toDebugString()))
            ^ static_cast<std::uint32_t>(mStumbleCatches * 2654435761u);
        return in;
    }

    // How far the pelvis must go down for the support to reach the
    // probed ground at its point (< 0: not known).
        auto PassiveRagdollEntry::stumbleGroundDrop(const RagdollCore::FootfallInput& input, const RagdollCore::StumbleCatchChoice& c) const -> float
    {
        if (!mRagdoll || !input.mGround)
            return -1.0f;
        if (c.knee() && input.mLegs[c.mKneeSide])
        {
            const auto knee = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, input.mLegs[c.mKneeSide]->mKnee);
            const auto hip = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, input.mLegs[c.mKneeSide]->mHip);
            if (!knee || !hip)
                return -1.0f;
            const auto ground = input.mGround(JPH::RVec3(c.mKneePoint.GetX(), c.mKneePoint.GetY(), hip->GetZ()), input.mActorZ);
            if (!ground)
                return -1.0f;
            // R3 (11-25, 06:40, the 60-100 u/s misses): a kneel puts the
            // hip one thigh over the ground (the knee under it). The knee's
            // own height said it only for a straight leg: a body caught
            // mid-stride, its knee bent low, was asked 13-33 u with the
            // pelvis 56-70 u up, and missed (12 of 13 in that band). From
            // the hip: its height less the thigh, 2 u into the ground.
            const float thigh = JPH::Vec3(*hip - *knee).Length();
            return std::max(0.0f, static_cast<float>(hip->GetZ() - *ground) - thigh + 2.0f);
        }
        const auto& arm = c.mHandSide == 0 ? mLeftArm : mRightArm;
        if (!arm)
            return -1.0f;
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
        const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
        const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
        if (!shoulder || !elbow || !hand)
            return -1.0f;
        const auto ground = input.mGround(JPH::RVec3(c.mHandPoint.GetX(), c.mHandPoint.GetY(), shoulder->GetZ()), input.mActorZ);
        if (!ground)
            return -1.0f;
        const float reach = 0.9f
            * (JPH::Vec3(*elbow - *shoulder).Length() + JPH::Vec3(*hand - *elbow).Length());
        const JPH::Vec3 out(c.mHandPoint.GetX() - static_cast<float>(shoulder->GetX()),
            c.mHandPoint.GetY() - static_cast<float>(shoulder->GetY()), 0.0f);
        const float across = std::min(out.Length(), reach);
        const float below = std::sqrt(std::max(0.0f, reach * reach - across * across));
        return std::max(0.0f, static_cast<float>(shoulder->GetZ() - *ground) - below);
    }

    // The knee or the hand on the ground: the physics' measured ground
    // contacts of the kneeling leg's thigh and shank, or the supporting
    // arm's hand and forearm (lead's review: not a height guess).
        auto PassiveRagdollEntry::stumbleSupportTouching(const RagdollCore::FootfallInput& input) const -> bool
    {
        const auto& c = mStumbleCatch.choice();
        std::array<std::optional<std::size_t>, 4> bodies{};
        if (c.knee() && input.mLegs[c.mKneeSide])
        {
            bodies[0] = input.mLegs[c.mKneeSide]->mKnee;
            bodies[1] = input.mLegs[c.mKneeSide]->mHip;
        }
        const auto& arm = c.mHandSide == 0 ? mLeftArm : mRightArm;
        if (c.hand() && arm)
        {
            bodies[2] = arm->mHand;
            bodies[3] = arm->mElbow;
        }
        for (const auto& contact : mObservedGroundContacts)
            for (const auto& body : bodies)
                if (body && contact.mBodyIndex == *body)
                    return true;
        return false;
    }

    // Something else has the body: jumping, mantling, rolling, in the
    // air or dead - no catch starts, a running one is over.
        auto PassiveRagdollEntry::stumbleCatchBlocked() const -> bool
    {
        // In the air: for a running catch only with nothing at all on the
        // ground (R3 trial 11, 11-25 05:00: four guard catches at 138-435
        // u/s ended lost_blocked, one mid-hold with the knee down - the
        // folded legs lift the feet - and a body released at kneel height
        // was then called fallen and played the get-up clip).
        const auto lc = currentBodyLifecycle();
        const bool airborne = mSituation.mAirTime > 0.25f
            && (!mStumbleCatch.active() || mObservedGroundContacts.empty());
        if (isDeathSinking())
        {
            const bool swimming = isPhysicalSwimming() || mSwimBlend > 0.05f;
            const bool rootLost = !mPowered || !mRagdoll || !mRagdoll->isRootKinematic() || mSoftRootToppled;
            return mJumpCommanded > 0.0f || airborne || swimming || rootLost || rollLeads() || mantling()
                || paralyzeStiff();
        }
        return mJumpCommanded > 0.0f || airborne || !lc.mIsStandingControlled || rollLeads();
    }

        void PassiveRagdollEntry::beginStumbleCatch(const RagdollCore::FootfallInput& input, const RagdollCore::StumbleCatchChoice& c,
        const RagdollCore::StumbleCatchInput& in)
    {
        const float groundDrop = stumbleGroundDrop(input, c);
        // BAL3_TUNE field 29 (knee_rise, 27 Nov, MOVEMENT-TARGET.html): a Balance V3 catch rises
        // no quicker than this (a skilled guard's push up was 0.4 s, read as a pop back up).
        RagdollCore::StumbleCatchChoice choice = c;
        const bool deathSink = isDeathSinking() && c.mCause && std::string_view(c.mCause) == "death_sink";
        if (stumbleCatchV3Only() && !deathSink)
            choice.mPushUp = std::max(choice.mPushUp, mBal3.settings().mKneeRise);
        mStumbleCatch.begin(choice, stumbleCatchSettingsHere(), groundDrop);
        mStumbleOut = {};
        mStumblePelvisStart = stumblePelvisZ();
        mStumbleHandTarget.reset();
        if (c.hand() && input.mGround && mStumblePelvisStart)
            if (const auto ground = input.mGround(
                    JPH::RVec3(c.mHandPoint.GetX(), c.mHandPoint.GetY(), *mStumblePelvisStart), input.mActorZ))
                mStumbleHandTarget = JPH::RVec3(c.mHandPoint.GetX(), c.mHandPoint.GetY(), *ground + 2.0);
        mStumbleSteppedAt = mFixedSteps;
        ++mStumbleCatches;
        // The stagger posture ends; its lean and arms ease out under the catch's
        // pose (reset() dropped them in one step).
        if (mStaggerPosture.active())
            mStaggerPosture.stop();
        refreshBodyLifecycle(0.0f);
        // The limbs through the leases (Balance), faded in and out: a
        // swing, guard or AI strike on an arm it takes is suspended and
        // resumes after. A weapon arm that is not the support keeps its
        // owner (no lease, no write).
        using Channel = RagdollCore::BodyChannel;
        const std::array<Channel, 6> channels{ Channel::Trunk, Channel::Head, Channel::LeftArm, Channel::RightArm,
            Channel::LeftLeg, Channel::RightLeg };
        releaseStumbleLeases();
        RagdollCore::LeaseRequest request;
        request.mPose = true;
        RagdollCore::LeaseTiming timing;
        timing.mDuration = 0.3f; // renewed each step the catch runs
        timing.mFadeIn = 0.1f;
        timing.mFadeOut = 0.25f;
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            // During a death sinking kneel, only claim the legs so agonycollapse owns
            // trunk/head/arms and the weapon arm stays slack.
            if (deathSink && i < 4)
                continue;
            if (i == 2 || i == 3)
            {
                const int side = static_cast<int>(i - 2);
                if (!(c.hand() && c.mHandSide == side) && !armOverlayFree(static_cast<std::size_t>(side)))
                    continue;
            }
            if (!deathSink && (i == 4 || i == 5) && !(c.knee() && c.mKneeSide == static_cast<int>(i - 4)))
            {
                // A standing leg: no pose (its foot keeps it), only its
                // torque, yielding with the depth (mStanceStrength).
                RagdollCore::LeaseRequest stance;
                mStumbleLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, stance, timing);
                continue;
            }
            mStumbleLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, request, timing);
        }
        Log(Debug::Info) << "RAGDOLL_STUMBLE_CATCH actor=" << getPtr().getCellRef().getRefId() << " cause=" << c.mCause
                         << " support=" << RagdollCore::stumbleSupportName(c.mSupport) << " knee=" << c.mKneeSide
                         << " hand=" << c.mHandSide << " severity=" << c.mSeverity << " depth=" << c.mDepthScale
                         << " contact=" << c.mNeedsContact << " ground_drop=" << groundDrop
                         << " drop=" << mStumbleCatch.dropFull() << " lean=" << in.mLean << " up=" << in.mTorsoUpDot
                         << " capture_off=" << in.mCaptureOutside << " speed=" << in.mVelocity.Length()
                         << " lead=" << c.mLead.Length() << " down=" << c.mDown << " hold=" << c.mHold
                         << " push=" << c.mPushUp << " fatigue=" << in.mFatigue << " agility=" << in.mAgility
                         << " control=" << in.mWeaponControl;
    }

        void PassiveRagdollEntry::releaseStumbleLeases()
    {
        for (auto& id : mStumbleLeases)
        {
            if (id != RagdollCore::sNoLease && mLeases.live(id))
                mLeases.release(id);
            id = RagdollCore::sNoLease;
        }
    }

    // Over: "up", "dip", "fell" (the catch failed: the fall goes on, with
    // its protection), "lost" (released, not powered), "fall_decided"
    // (a fall was decided elsewhere: decideFall ends the catch).
        void PassiveRagdollEntry::endStumbleCatch(const char* outcome)
    {
        mKneelExposedLeft = 0.0f;
        const bool anyLease = std::any_of(mStumbleLeases.begin(), mStumbleLeases.end(),
            [](RagdollCore::LeaseId id) { return id != RagdollCore::sNoLease; });
        if (!mStumbleCatch.active() && !anyLease)
            return;
        Log(Debug::Info) << "RAGDOLL_STUMBLE_CATCH_END actor=" << getPtr().getCellRef().getRefId()
                         << " outcome=" << outcome << " phase=" << RagdollCore::stumblePhaseName(mStumbleCatch.phase())
                         << " time=" << mStumbleCatch.time() << " touched=" << mStumbleCatch.touched()
                         << " up=" << (mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f);
        const auto direction = mStumbleCatch.choice().mDirection;
        const bool wasDeathSinking = isDeathSinking();
        const bool calmDying = mDying && mFatalCollapsePlan && mFatalCollapsePlan->mCalmDeath;
        mStumbleCooldown = stumbleCatchSettings().mCooldown;
        mStumbleCatch.abort();
        mStumbleOut = {};
        if (wasDeathSinking || calmDying)
        {
            for (auto& id : mStumbleLeases)
            {
                if (id != RagdollCore::sNoLease && mLeases.live(id))
                    mLeases.releaseNow(id);
                id = RagdollCore::sNoLease;
            }
            if (wasDeathSinking && (!outcome || std::string_view(outcome) != "fall_decided"))
            {
                enterDeathTopple(outcome ? outcome : "kneel_lost");
                return;
            }
        }
        else
            releaseStumbleLeases();
        if (std::string_view(outcome) == "fell")
            decideFall("stumble_catch", { direction.GetX(), direction.GetY() });
        else
            refreshBodyLifecycle(0.0f);
    }

    // A vanilla knockdown near its threshold (mKnockdownShare): true when
    // the catch takes it instead of the fall. The catch starts on its
    // next step, as a lost balance (gave_up: all the way down).
        auto PassiveRagdollEntry::knockdownCatch(float damage, float threshold, JPH::Vec3Arg along) -> bool
    {
        const auto& settings = stumbleCatchSettings();
        if (!settings.mEnabled || !(settings.mKnockdownShare > 0.0f) || !(threshold > 0.0f)
            || damage >= settings.mKnockdownShare * threshold || mStumbleCatch.active()
            || !currentBodyLifecycle().mAllowsStumbleCatch || stumbleCatchBlocked())
            return false;
        mKnockdownCatch = JPH::Vec3(along.GetX(), along.GetY(), 0.0f);
        mKnockdownCatchAge = 0.0f;
        Log(Debug::Info) << "RAGDOLL_KNOCKDOWN_CATCH actor=" << getPtr().getCellRef().getRefId()
                         << " damage=" << damage << " threshold=" << threshold;
        return true;
    }

    // The handed knockdown could not become a catch: it falls.
        void PassiveRagdollEntry::knockdownCatchFalls()
    {
        if (!mKnockdownCatch)
            return;
        const JPH::Vec3 along = *mKnockdownCatch;
        mKnockdownCatch.reset();
        Log(Debug::Info) << "RAGDOLL_KNOCKDOWN_CATCH_FELL actor=" << getPtr().getCellRef().getRefId();
        decideFall("knockdown", { along.GetX(), along.GetY() });
    }

    // A blow during the catch: true when the catch took it (no stagger
    // plan starts).
        auto PassiveRagdollEntry::stumbleCatchBlow(JPH::Vec3Arg comVelocityChange) -> bool
    {
        if (!stumbleCatching())
            return false;
        const float dv = std::hypot(comVelocityChange.GetX(), comVelocityChange.GetY());
        if (isDeathSinking())
        {
            const bool broke = dv >= 45.0f || mStumbleCatch.blow(dv * 1.5f);
            Log(Debug::Info) << "RAGDOLL_STUMBLE_CATCH_BLOW actor=" << getPtr().getCellRef().getRefId() << " dv=" << dv
                             << " broke=" << broke << " phase=" << RagdollCore::stumblePhaseName(mStumbleCatch.phase());
            if (broke)
                enterDeathTopple("blow");
            return true;
        }
        const bool broke = mStumbleCatch.blow(dv);
        Log(Debug::Info) << "RAGDOLL_STUMBLE_CATCH_BLOW actor=" << getPtr().getCellRef().getRefId() << " dv=" << dv
                         << " broke=" << broke << " phase=" << RagdollCore::stumblePhaseName(mStumbleCatch.phase());
        return true;
    }

    // One step of the catch: true while it owns the feet (held planted
    // under a body that leads, no gait or catch step).
        auto PassiveRagdollEntry::stepStumbleCatch(const RagdollCore::FootfallInput& input) -> bool
    {
        const auto& settings = stumbleCatchSettingsHere();
        const bool deathSink = isDeathSinking();
        if (!settings.mEnabled && !deathSink)
            return false;
        mStumbleCooldown = std::max(0.0f, mStumbleCooldown - input.mDt);
        if (mKnockdownCatch)
        {
            mKnockdownCatchAge += input.mDt;
            if (mKnockdownCatchAge > 0.2f || mStumbleCatch.active())
                knockdownCatchFalls();
        }
        if (mStumbleCatch.active() && mFixedSteps - mStumbleSteppedAt > 10)
        {
            endStumbleCatch("lost_idle"); // not stepped for a while: over
            if (deathSink)
                return false;
        }
        std::array<RagdollCore::StaggerFoot, 2> feet;
        if (!mSituationKnown || !staggerFeet(input, feet))
        {
            endStumbleCatch("lost_feet");
            if (isDeathSinking() && mKneelCatchPending)
                enterDeathTopple("lost_feet");
            knockdownCatchFalls();
            return false;
        }
        if (!mStumbleCatch.active() && mKneelCatchPending)
        {
            auto in = stumbleCatchInput(feet, true);
            in.mFallDirection = *mKneelCatchPending;
            mKneelCatchPending.reset();
            if (!stumbleCatchBlocked())
            {
                RagdollCore::StumbleCatchChoice choice;
                choice.mSupport = RagdollCore::StumbleSupport::Knee;
                choice.mKneeSide = (mSerial & 1u) ? 0 : 1;
                choice.mHandSide = -1;
                choice.mDirection = in.mFallDirection;
                choice.mSeverity = 0.85f;
                choice.mDepthScale = 0.95f;
                choice.mNeedsContact = false;
                if (deathSink)
                {
                    choice.mDown = mFatalCollapsePlan ? mFatalCollapsePlan->mKneelDownSeconds : 0.42f;
                    choice.mHold = std::max(mFatalCollapsePlan ? mFatalCollapsePlan->mSinkSeconds : 0.95f, 2.0f);
                    choice.mPushUp = 10.0f;
                    choice.mCause = "death_sink";
                }
                else
                {
                    choice.mDown = 0.24f;
                    choice.mHold = 0.95f;
                    choice.mPushUp = 0.38f;
                    choice.mCause = "kneel_exposed";
                }
                beginStumbleCatch(input, choice, in);
            }
            else if (deathSink)
            {
                enterDeathTopple("lost_blocked");
                return false;
            }
        }
        else if (!mStumbleCatch.active() && mKnockdownCatch)
        {
            // A knockdown near its threshold: a lost balance along the
            // blow, all the way down - or the fall, if too far gone.
            auto in = stumbleCatchInput(feet, true);
            in.mFallDirection = *mKnockdownCatch;
            auto choice = RagdollCore::judgeStumbleCatch(in, settings);
            if (!choice || stumbleCatchBlocked())
            {
                knockdownCatchFalls();
                return false;
            }
            choice->mCause = "knockdown";
            mKnockdownCatch.reset();
            beginStumbleCatch(input, *choice, in);
        }
        else if (!mStumbleCatch.active())
        {
            if (!currentBodyLifecycle().mAllowsStumbleCatch || staggerGaveUp() || mStumbleCooldown > 0.0f
                || stumbleCatchBlocked() || stumbleCatchV3Only())
                return false;
            const auto in = stumbleCatchInput(feet, false);
            const auto choice = RagdollCore::judgeStumbleCatch(in, settings);
            // Why a near-catch did not start (every 0.25 s at most while
            // the body leans or tilts): OPENMW_RAGDOLL_STUMBLE_CATCH on only.
            mStumbleTraceTime += input.mDt;
            if (!choice && (in.mLean > 0.3f || in.mTorsoUpDot < 0.85f || in.mCaptureOutside > 30.0f)
                && mStumbleTraceTime >= 0.25f)
            {
                mStumbleTraceTime = 0.0f;
                Log(Debug::Info) << "RAGDOLL_STUMBLE_JUDGE actor=" << getPtr().getCellRef().getRefId()
                                 << " lean=" << in.mLean << " up=" << in.mTorsoUpDot
                                 << " capture_off=" << in.mCaptureOutside << " step_can=" << in.mStepCanCatch
                                 << " after_hit=" << in.mAfterHit << " on_ground=" << in.mOnGround
                                 << " fatigue=" << in.mFatigue;
            }
            if (!choice)
                return false;
            beginStumbleCatch(input, *choice, in);
        }
        else if ((!deathSink && !currentBodyLifecycle().mIsStandingControlled) || stumbleCatchBlocked())
        {
            // Which: trial 2 (R3) had two catches lost mid push-up.
            endStumbleCatch(stumbleCatchBlocked() ? "lost_blocked" : "lost_unpowered");
            return false;
        }
        float pelvisDrop = -1.0f;
        if (const auto z = stumblePelvisZ(); z && mStumblePelvisStart)
            pelvisDrop = std::max(0.0f, *mStumblePelvisStart - *z);
        // Keep NPCs (and any dying actor) from trying to strafe/walk while pinned on a knee,
        // and for living NPCs release early if COM drifts far outside the feet so BAL3 steps.
        if (deathSink || getPtr() != MWMechanics::getPlayer())
        {
            mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
            mQueuedInputSpeed = 0.0f;
            if (!deathSink && mStumbleCatch.time() > 0.20f)
            {
                const JPH::RVec3 footMid = (feet[0].mPosition + feet[1].mPosition) * 0.5;
                const float comOff = std::hypot(static_cast<float>(mSituationCom.GetX() - footMid.GetX()),
                    static_cast<float>(mSituationCom.GetY() - footMid.GetY()));
                const float upNow = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
                if (comOff > 27.0f || upNow < 0.85f)
                {
                    endStumbleCatch("lean_step");
                    return false;
                }
            }
        }
        mStumbleOut = mStumbleCatch.step(input.mDt, stumbleSupportTouching(input), pelvisDrop);
        mStumbleSteppedAt = mFixedSteps;
        // A dead actor never pushes back up from the kneel: go on to toppling at once.
        if (deathSink && (mStumbleOut.mPhase == RagdollCore::StumblePhase::PushUp || mStumbleOut.mEnded))
        {
            const char* outcome = mStumbleOut.mOutcome ? mStumbleOut.mOutcome : "no_pushup";
            endStumbleCatch(outcome);
            return false;
        }
        mStaggerPosture.easeOut(input.mDt); // a stopped stagger's posture eases out under the catch
        // Per-step trace of a catching actor (a miss says by how much and
        // when): OPENMW_RAGDOLL_STUMBLE_CATCH_TRACE=1.
        static const auto catchTrace_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STUMBLE_CATCH_TRACE") != nullptr; });
        if (catchTrace_tuned.get() && mRagdoll && input.mGround)
        {
            const auto heightOver = [&](std::optional<std::size_t> body) -> float {
                if (!body)
                    return -1.0f;
                const auto p = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *body);
                if (!p)
                    return -1.0f;
                const auto ground = input.mGround(*p, input.mActorZ);
                return ground ? static_cast<float>(p->GetZ() - *ground) : -1.0f;
            };
            const auto& tc = mStumbleCatch.choice();
            std::optional<std::size_t> kneeBody, handBody;
            if (tc.knee() && input.mLegs[tc.mKneeSide])
                kneeBody = input.mLegs[tc.mKneeSide]->mKnee;
            if (const auto& arm = tc.mHandSide == 0 ? mLeftArm : mRightArm; tc.hand() && arm)
                handBody = arm->mHand;
            Log(Debug::Info) << "RAGDOLL_STUMBLE_TRACE actor=" << getPtr().getCellRef().getRefId()
                             << " t=" << mStumbleCatch.time() << " phase=" << RagdollCore::stumblePhaseName(mStumbleOut.mPhase)
                             << " pelvis=" << heightOver(mPelvisBodyIndex) << " knee=" << heightOver(kneeBody)
                             << " hand=" << heightOver(handBody) << " touch=" << stumbleSupportTouching(input)
                             << " depth=" << mStumbleOut.mDepth << " drop=" << mStumbleOut.mDrop
                             << " root=" << mStumbleOut.mRootStrength << " up=" << (mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f)
                             << " held=" << (mRagdoll->isRootKinematic() ? 1 : 0) << " contacts=" << mObservedGroundContacts.size();
        }
        for (const auto id : mStumbleLeases)
            if (id != RagdollCore::sNoLease && mLeases.live(id))
                mLeases.renew(id, 0.3f);
        if (mStumbleOut.mEnded)
        {
            const char* outcome = mStumbleOut.mOutcome ? mStumbleOut.mOutcome : "up";
            endStumbleCatch(outcome); // logs, releases the leases; "fell" decides the fall
            return false;
        }
        const auto& c = mStumbleCatch.choice();
        // The standing legs' torque yields with the depth.
        for (std::size_t leg = 0; leg < 2; ++leg)
        {
            if (!deathSink && c.knee() && c.mKneeSide == static_cast<int>(leg))
                continue;
            const auto id = mStumbleLeases[4 + leg];
            if (id != RagdollCore::sNoLease && mLeases.live(id))
            {
                // A hand alone already sank its pelvis past the asked
                // drop (R3 trial 1: 18 u against 39): knees only.
                RagdollCore::LeaseRequest stance;
                stance.mPose = deathSink;
                stance.mTorqueScale = c.knee() ? mStumbleOut.mStanceStrength : 1.0f;
                if (deathSink) // both legs give way, they do not carry the body down
                    stance.mTorqueScale = 1.0f - 0.65f * std::clamp(mStumbleOut.mDepth, 0.0f, 1.0f);
                mLeases.update(id, stance);
            }
        }
        // The supporting arm stiffens on contact and gives (fall
        // protection's Impact): its lease's torque.
        if (c.hand())
        {
            const auto id = mStumbleLeases[2 + static_cast<std::size_t>(c.mHandSide)];
            if (id != RagdollCore::sNoLease && mLeases.live(id))
            {
                RagdollCore::LeaseRequest request;
                request.mPose = true;
                request.mTorqueScale = mStumbleOut.mArmStiffness;
                mLeases.update(id, request);
            }
        }
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        command.mNoAnchorSettle = true;
        commandFootfall(command);
        mStepWhy = "stumble catch";
        return true;
    }

    // The catch's pose (owner Balance, through its leases): the trunk
    // leans into the fall, the head stays up, the supporting arm reaches
    // out along the fall (its elbow giving under load), the free arm goes
    // out opposite, the kneeling leg folds.
        void PassiveRagdollEntry::applyStumbleCatchPose(RagdollCore::RagdollPose& pose)
    {
        if (!stumbleCatching() || !mRagdoll)
            return;
        const auto& o = mStumbleOut;
        const auto& c = mStumbleCatch.choice();
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 up = JPH::Vec3::sAxisZ();
        const JPH::Vec3 right = forward.Cross(up);
        const auto& skeleton = mReplayCreationSkeleton;
        const auto rotateModel = [&](std::size_t base, JPH::Vec3Arg modelAxis, float angle) {
            if (angle < 1e-4f || base >= pose.mBodyTransforms.size() || modelAxis.LengthSq() < 1e-8f)
                return;
            const JPH::Quat rotation = JPH::Quat::sRotation(modelAxis.Normalized(), angle);
            const auto pivot = pose.mBodyTransforms[base].mTranslation;
            for (std::size_t child = base; child < pose.mBodyTransforms.size(); ++child)
            {
                int ancestor = static_cast<int>(child);
                while (ancestor > 0 && ancestor != static_cast<int>(base))
                    ancestor = skeleton.mBones[ancestor].mParent;
                if (ancestor != static_cast<int>(base))
                    continue;
                auto& transform = pose.mBodyTransforms[child];
                transform.mRotation = (rotation * transform.mRotation).Normalized();
                transform.mTranslation = pivot + rotation * (transform.mTranslation - pivot);
            }
        };
        const auto rotateChain = [&](std::size_t base, JPH::Vec3Arg bodyFrame, float share) {
            const float angle = bodyFrame.Length() * share;
            if (angle < 1e-4f)
                return;
            const JPH::Vec3 world = right * bodyFrame.GetX() + forward * bodyFrame.GetY() + up * bodyFrame.GetZ();
            const auto model = mRagdoll->getModelVector(world);
            if (!model)
                return;
            rotateModel(base, *model, angle);
        };
        // R3 (11-25 night): turn a segment (base's origin to tip's) by
        // `share` of the way toward a world direction - a set pose, not a
        // fixed bend added to whatever the clip and the drop made of it.
        const auto aimChain = [&](std::size_t base, std::size_t tip, JPH::Vec3Arg worldDirection, float share) {
            if (!(share > 0.0f) || base >= pose.mBodyTransforms.size() || tip >= pose.mBodyTransforms.size())
                return;
            const auto model = mRagdoll->getModelVector(worldDirection);
            JPH::Vec3 now = pose.mBodyTransforms[tip].mTranslation - pose.mBodyTransforms[base].mTranslation;
            if (!model || model->LengthSq() < 1e-8f || now.LengthSq() < 1e-6f)
                return;
            now = now.Normalized();
            const JPH::Vec3 want = model->Normalized();
            const JPH::Vec3 axis = now.Cross(want);
            if (axis.LengthSq() < 1e-8f)
                return;
            rotateModel(base, axis, std::acos(std::clamp(now.Dot(want), -1.0f, 1.0f)) * std::min(share, 1.0f));
        };
        const auto firstOf = [&](RagdollCore::AnatomicalRegion region) -> std::optional<std::size_t> {
            for (std::size_t body = 1; body < mBodyRegions.size() && body < pose.mBodyTransforms.size(); ++body)
                if (mBodyRegions[body] == region)
                    return body;
            return std::nullopt;
        };
        const auto bodiesOf = [&](RagdollCore::AnatomicalRegion region) {
            std::vector<std::size_t> found;
            for (std::size_t body = 1; body < mBodyRegions.size() && body < pose.mBodyTransforms.size(); ++body)
                if (mBodyRegions[body] == region)
                    found.push_back(body);
            return found;
        };
        // During a death sinking kneel, leave trunk, head, and arms to agonycollapse;
        // only fold the kneeling leg below.
        const bool deathSink = isDeathSinking() && c.mCause && std::string_view(c.mCause) == "death_sink";
        if (!deathSink)
        {
            // The fall in the body's frame (x right, y forward).
            const JPH::Vec3 local(o.mDirection.Dot(right), o.mDirection.Dot(forward), 0.0f);
            // Trunk: a lean toward the fall is a rotation about the axis
            // across it (the reflex's convention).
            const JPH::Vec3 lean = JPH::Vec3(-local.GetY(), local.GetX(), 0.0f) * o.mTrunkLean;
            std::vector<std::size_t> spine = bodiesOf(RagdollCore::AnatomicalRegion::Abdomen);
            for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Chest))
                spine.push_back(body);
            for (std::size_t body : spine)
                rotateChain(body, lean, 1.0f / static_cast<float>(spine.size()));
            // Head up, away from the ground (against the trunk's lean).
            const JPH::Vec3 headUp = JPH::Vec3(local.GetY(), -local.GetX(), 0.0f) * o.mHeadUp;
            for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Neck))
                rotateChain(body, headUp, 0.4f);
            for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Head))
                rotateChain(body, headUp, 0.6f);
            // Arms (the stagger's convention: + y lifts the left arm out,
            // - y the right; + x lifts an arm forward).
            const std::array<RagdollCore::AnatomicalRegion, 2> upper{ RagdollCore::AnatomicalRegion::LeftUpperArm,
                RagdollCore::AnatomicalRegion::RightUpperArm };
            const std::array<RagdollCore::AnatomicalRegion, 2> fore{ RagdollCore::AnatomicalRegion::LeftForearm,
                RagdollCore::AnatomicalRegion::RightForearm };
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (mStumbleLeases[2 + side] == RagdollCore::sNoLease)
                    continue;
                const float out = side == 0 ? 1.0f : -1.0f;
                JPH::Vec3 arm = JPH::Vec3::sZero();
                if (c.hand() && c.mHandSide == static_cast<int>(side))
                {
                    const std::array<RagdollCore::AnatomicalRegion, 2> hands{ RagdollCore::AnatomicalRegion::LeftHand,
                        RagdollCore::AnatomicalRegion::RightHand };
                    const auto upperBody = firstOf(upper[side]);
                    const auto foreBody = firstOf(fore[side]);
                    const auto handBody = firstOf(hands[side]);
                    std::optional<JPH::RVec3> shoulder;
                    if (upperBody)
                        shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *upperBody);
                    if (o.mHandReach && mStumbleHandTarget && shoulder && foreBody && handBody)
                    {
                        // R3: the arm aimed at the hand's point on the ground,
                        // straight, the elbow's give on top (trial 5: a 0.5
                        // rad lift left the hand at hip height).
                        const JPH::Vec3 toward(*mStumbleHandTarget - *shoulder);
                        const float share = std::min(1.0f, 1.5f * o.mDepth);
                        aimChain(*upperBody, *foreBody, toward, share);
                        aimChain(*foreBody, *handBody, toward, share);
                    }
                    else if (o.mHandReach)
                        // Down toward the ground ahead or beside, not out
                        // level (trial 2: lifted 1.2 rad the hand stayed at
                        // shoulder height and never touched).
                        arm = JPH::Vec3(0.5f * local.GetY(), out * 0.5f * std::abs(local.GetX()), 0.0f) * o.mDepth;
                    for (std::size_t body : bodiesOf(fore[side]))
                        rotateChain(body, JPH::Vec3(o.mElbowBend, 0.0f, 0.0f), 1.0f); // flexion: the hand comes up
                }
                else
                    arm = JPH::Vec3(0.0f, out * o.mFreeArmOut, 0.0f);
                for (std::size_t body : bodiesOf(upper[side]))
                    rotateChain(body, arm, 1.0f);
            }
        }
        // The kneeling leg: a kneel, not a squat (R3, research falls.md
        // 3.1: with the calf alone folded both legs squatted under the
        // drop, the thigh near flat, and the knee reached the ground only
        // with the pelvis at 13 u). The thigh is set upright under the
        // hip, the shank back along the ground behind the fall; the other
        // leg is left to its foot and folds into the lunge.
        if (o.mKneeDown && c.knee())
        {
            const std::size_t k = static_cast<std::size_t>(c.mKneeSide);
            const std::array<RagdollCore::AnatomicalRegion, 2> thighs{ RagdollCore::AnatomicalRegion::LeftThigh,
                RagdollCore::AnatomicalRegion::RightThigh };
            const std::array<RagdollCore::AnatomicalRegion, 2> calves{ RagdollCore::AnatomicalRegion::LeftCalf,
                RagdollCore::AnatomicalRegion::RightCalf };
            const std::array<RagdollCore::AnatomicalRegion, 2> feet{ RagdollCore::AnatomicalRegion::LeftFoot,
                RagdollCore::AnatomicalRegion::RightFoot };
            const auto thigh = firstOf(thighs[k]), calf = firstOf(calves[k]), foot = firstOf(feet[k]);
            const float share = std::min(o.mDepth, 1.0f);
            // A dying body gives way over its own feet: both knees buckle
            // forward and go down, the feet stay. (A lunge asked feet planted
            // side by side to slide 35 u back and 20 u forward: they gripped,
            // the legs propped, and the body hung in a half squat, pelvis 66 u
            // against an asked 33 u, the knees never down.)
            if (deathSink)
            {
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const auto t = firstOf(thighs[side]), s = firstOf(calves[side]), f = firstOf(feet[side]);
                    if (!t || !s || !f)
                        continue;
                    aimChain(*t, *s, forward * 0.70f - up * 0.72f, share);
                    const JPH::Quat sole = pose.mBodyTransforms[*f].mRotation;
                    aimChain(*s, *f, -forward - up * 0.12f, share);
                    // The sole keeps part of its hold on the ground: the heel lifts late.
                    auto& footRotation = pose.mBodyTransforms[*f].mRotation;
                    footRotation = footRotation.SLERP(sole, 0.5f).Normalized();
                }
                return;
            }
            const JPH::Vec3 kneelDir = o.mDirection;
            if (thigh && calf && foot)
            {
                aimChain(*thigh, *calf, -up - kneelDir * 0.1f, share);
                aimChain(*calf, *foot, -kneelDir - up * 0.25f, share);
            }
            else
                for (std::size_t body : bodiesOf(calves[k]))
                    rotateChain(body, JPH::Vec3(-1.5f * share, 0.0f, 0.0f), 1.0f);
        }
    }

        auto PassiveRagdollEntry::staggerGaveUp() const -> bool
    { return mStaggerGaveUp && mFallDecidedTime < 1.5f; }

        void PassiveRagdollEntry::slumpAfterGiveUp()
    {
        const float slump = step01Settings().mSlump;
        if (!(slump < 0.999f))
            return;
        RagdollCore::LeaseRequest request;
        request.mTorqueScale = std::clamp(slump, 0.0f, 1.0f);
        RagdollCore::LeaseTiming timing;
        timing.mDuration = 1.5f;
        timing.mFadeIn = 0.1f;
        timing.mFadeOut = 0.5f;
        const std::array<RagdollCore::BodyChannel, 3> channels{ RagdollCore::BodyChannel::LeftLeg,
            RagdollCore::BodyChannel::RightLeg, RagdollCore::BodyChannel::Trunk };
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            if (mLeases.live(mSlumpLeases[i]))
                mLeases.releaseNow(mSlumpLeases[i]);
            mSlumpLeases[i] = mLeases.acquire(channels[i], RagdollCore::BodyOwner::Balance, request, timing);
        }
    }

    // Starts a Balance V3 reaction + stagger reflex posture overlay (lean,
    // head drop, arm counter-spread) while preserving the running-flinch filter
    // so light brushes while sprinting leave strides to the gait.
        void PassiveRagdollEntry::beginStaggerReaction(RagdollCore::ReactionTier tier, JPH::Vec3Arg comVelocityChange,
        const char* cause, float travelSpeed, bool heldBlock)
    {
        RagdollCore::StaggerSettings settings = staggerSettings();
        const auto lifecycle = currentBodyLifecycle();
        if (!settings.mEnabled || !lifecycle.mAllowsBal3Steps || staggerGaveUp())
            return;
        const auto& hold = staggerHoldSettings();
        const bool holdApplies = staggerHoldApplies();
        if (holdApplies && hold.mFlinchDv > 0.0f)
            settings.mFlinchDv = hold.mFlinchDv;
        static const auto runOn_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 1.0f, 0.6f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_STAGGER_RUN_ON", value);
            return value;
        });
        const auto& runOn = runOn_tuned.get();
        if (runOn[0] > 0.0f && !(travelSpeed > 0.0f))
            travelSpeed = ownTravelSpeed();
        RagdollCore::StaggerStart start;
        start.mTier = tier;
        const JPH::Vec3 flat(comVelocityChange.GetX(), comVelocityChange.GetY(), 0.0f);
        start.mDv = flat.Length();
        start.mDirection = flat.NormalizedOr(reactionForward());
        start.mFacing = reactionForward();
        start.mTravelSpeed = travelSpeed;
        start.mHeldBlock = heldBlock;
        if (RagdollCore::StaggerPlan::gaitCarries(start, settings))
        {
            Log(Debug::Info) << "RAGDOLL_STAGGER_PLAN_RUNS_ON actor=" << getPtr().getCellRef().getRefId()
                             << " cause=" << cause << " dv=" << start.mDv << " travel=" << start.mTravelSpeed
                             << " over=" << settings.mFlinchRunSpeed;
            return;
        }
        const int wantedSteps = RagdollCore::StaggerPlan::stepsFor(start, settings);
        if (wantedSteps <= 0)
            return;
        const bool was = mStaggerPosture.active();
        const float armScale = holdApplies && hold.mArmsByDv
            ? RagdollCore::staggerArmScale(start.mDv, settings.mFlinchDv, settings.mStaggerDv[1])
            : 1.0f;
        mStaggerPosture.start(start.mDirection, armScale, settings.mMaximumTime);
        if (balanceV3OwnsSteps())
        {
            mBal3Reaction.start();
            mBal3Struck = true;
        }
        if (!was)
        {
            ++mStaggerPlans;
            mStaggerSincePlanStart = 0.0f;
        }
        refreshBodyLifecycle(0.0f);
        Log(Debug::Info) << "RAGDOLL_STAGGER_PLAN actor=" << getPtr().getCellRef().getRefId() << " cause=" << cause
                         << " tier=" << RagdollCore::reactionTierName(tier) << " dv=" << start.mDv
                         << " steps=" << wantedSteps;
        if (armsByTier())
        {
            const auto one = RagdollCore::staggerArmShares(1, mStaggerPosture.direction(), reactionForward());
            const auto two = RagdollCore::staggerArmShares(2, mStaggerPosture.direction(), reactionForward());
            Log(Debug::Info) << "RAGDOLL_RXN2_ARMS actor=" << getPtr().getCellRef().getRefId()
                             << " planned=" << wantedSteps
                             << " one=" << one[0] << ',' << one[1] << " two=" << two[0] << ',' << two[1];
        }
    }

    // The game's actor position (the capsule) and its smoothed horizontal
    // speed, for the stagger trace lines: whether the capsule walks during a reaction.
        auto PassiveRagdollEntry::staggerCapsuleTrace() const -> std::string
    {
        const osg::Vec3f p = getPtr().getRefData().getPosition().asVec3();
        std::ostringstream text;
        text << " capsule=" << p.x() << "," << p.y() << " capsule_speed="
             << std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
        return text.str();
    }

        auto PassiveRagdollEntry::shapeTraceOn() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_SHAPE");
            return !(text && std::atoi(text) == 0);
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::shapeFrame() -> std::optional<RagdollCore::ShapeFrame>
    {
        if (!mRagdoll || !mCurrentPhysicsPoseCaptured || !mPelvisBodyIndex || !mHeadBodyIndex || !mLeftLeg
            || !mRightLeg || !mLeftArm || !mRightArm)
            return std::nullopt;
        std::optional<std::size_t> chest = mTorsoBodyIndex;
        if (mMotorLayerProfile)
            for (std::size_t i = 0; i < mMotorLayerProfile->mBodies.size(); ++i)
                if (mMotorLayerProfile->mBodies[i].mName == "spine2")
                    chest = i;
        if (!chest)
            return std::nullopt;
        const auto& pose = mCurrentPhysicsPose;
        const auto pelvis = mRagdoll->getWorldBodyPosition(pose, *mPelvisBodyIndex);
        const auto chestAt = mRagdoll->getWorldBodyPosition(pose, *chest);
        const auto chestTurn = mRagdoll->getWorldBodyRotation(pose, *chest);
        const auto headTurn = mRagdoll->getWorldBodyRotation(pose, *mHeadBodyIndex);
        const auto left = mRagdoll->getWorldBodyPosition(pose, mLeftLeg->mFoot);
        const auto right = mRagdoll->getWorldBodyPosition(pose, mRightLeg->mFoot);
        if (!pelvis || !chestAt || !chestTurn || !headTurn || !left || !right)
            return std::nullopt;
        RagdollCore::ShapeFrame f;
        f.mPelvis = *pelvis;
        f.mChest = *chestAt;
        f.mChestRotation = *chestTurn;
        f.mHeadRotation = *headTurn;
        f.mFoot = { *left, *right };
        const std::array<const RagdollArmChain*, 2> arms{ &*mLeftArm, &*mRightArm };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto shoulder = mRagdoll->getWorldBodyPosition(pose, arms[side]->mShoulder);
            const auto elbow = mRagdoll->getWorldBodyPosition(pose, arms[side]->mElbow);
            if (!shoulder || !elbow)
                return std::nullopt;
            f.mShoulder[side] = *shoulder;
            f.mElbow[side] = *elbow;
        }
        return f;
    }

        void PassiveRagdollEntry::writeShapeLine(std::optional<float> cut)
    {
        if (!mShapeTrace.active())
            return;
        std::ostringstream fields;
        mShapeTrace.write(fields, cut);
        Log(Debug::Info) << "RAGDOLL_RXN2_SHAPE actor=" << getPtr().getCellRef().getRefId() << " blow=" << mShapeBlow
                         << " region=" << mShapeRegion << " tier=" << mShapeTier << " dv=" << mShapeDv << ' '
                         << fields.str();
        mShapeTrace.end();
    }

        void PassiveRagdollEntry::beginShapeTrace(const RagdollCore::Blow& blow, RagdollCore::ReactionTier tier, float dv)
    {
        if (!shapeTraceOn() || !mPowered)
            return;
        if (mShapeTrace.active())
            writeShapeLine(mShapeTrace.age());
        const auto frame = shapeFrame();
        if (!frame)
            return;
        mShapeTrace.begin(*frame, blow.mDirection);
        mShapeBlow = blow.mId;
        mShapeRegion = std::string(RagdollCore::regionName(blow.mRegion));
        mShapeTier = std::string(RagdollCore::reactionTierName(tier));
        mShapeDv = dv;
        mShapeIssued.reset();
    }

    // Once per physics step (stepReactionV2).
        void PassiveRagdollEntry::stepShapeTrace(float dt)
    {
        if (!mShapeTrace.active())
            return;
        float advance = dt;
        while (const auto due = mShapeTrace.advance(advance))
        {
            advance = 0.0f;
            if (const auto frame = shapeFrame())
                mShapeTrace.sample(*due, *frame, armOwnerName(mArmOwner[0]), armOwnerName(mArmOwner[1]));
            else
                break;
        }
        std::array<bool, 2> swinging{ false, false };
        if (mFootfallLibrary)
            for (std::size_t side = 0; side < 2; ++side)
                swinging[side] = mFootfallLibrary->feet()[side].mSwinging;
        const bool bracing
            = mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing;
        const bool planStepped = mShapePlanStep + 1 >= mFixedSteps;
        mShapeTrace.observeLegs(mStaggerPosture.active(), mShapeIssued, swinging,
            RagdollCore::classifyShapeWait(mStumbleCatch.active(), bracing, swinging[0] || swinging[1], planStepped),
            dt);
        mShapeIssued.reset();
        if (mShapeTrace.age() >= RagdollCore::ReactionShapeTrace::sSampleTimes.back() - 1e-4f)
            writeShapeLine(std::nullopt);
    }

        auto PassiveRagdollEntry::onBlowV2(const RagdollCore::Blow& blow, JPH::Vec3Arg impulse, JPH::RVec3Arg com,
        float mass, float partMass, float kneeGive) -> RagdollCore::ReactionEvent
    {
        mLastBlowReceived = blow;
        mFirmRiseNewBlow = true;
        auto disturbance = RagdollCore::blowDisturbance(impulse, JPH::Vec3(blow.mPoint - com), mass, partMass,
            reactionForward(), JPH::Vec3::sAxisZ());
        // Balance V3 stage 5 (kneeGive >= 0, from the push): one continuous
        // severity in the controller, the chop's knee give, the speed before.
        if (kneeGive >= 0.0f)
        {
            disturbance.mContinuous = true;
            disturbance.mKneeGive = kneeGive;
            disturbance.mPriorSpeed = blow.mVictimState.mSpeed;
        }
        // Damage as a percentage of the victim's health (the leg give-out).
        RagdollCore::Blow priced = blow;
        const float health = getPtr().getClass().getCreatureStats(getPtr()).getHealth().getModified();
        priced.mDamage = health > 0.0f && std::isfinite(blow.mDamage) ? blow.mDamage / health * 100.0f : 0.0f;
        const auto event = mReactionV2.onBlow(priced, disturbance, reactionVictimV2());
        // RXN2_GUARD_FLING: the guard blow's region is the struck forearm.
        if (blow.mBlocked && event.mReflex && mReactionV2.settings().mGuardFlingCut > 0.0f)
        {
            const float effFlingScale = (blow.mGuardBeaten && mReactionV2.settings().mBeatenGuardFullFling)
                ? 1.20f
                : RagdollCore::guardFlingScale(true, mReactionV2.settings().mGuardFlingCut);
            Log(Debug::Info) << "RAGDOLL_GUARD_FLING actor=" << getPtr().getCellRef().getRefId()
                             << " blow=" << blow.mId << " region=" << RagdollCore::regionName(blow.mRegion)
                             << " beaten=" << blow.mGuardBeaten << " tier=" << static_cast<int>(event.mTier)
                             << " fling_scale=" << effFlingScale;
        }
        // Item 4: a blow during a stumble catch holds it down longer or
        // fells it (stumblecatch.hpp, mBreakDv); no stagger plan starts.
        // RXN2_GUARD_TIER: where a guard blow's tier is decided.
        const auto& guardTier = guardTierSettings();
        // Stage 5: no guard tier (a blocked blow is the same impulse on the arm).
        const bool heldBlock = guardTier.mHeld && blow.mBlocked && !blow.mGuardBeaten && kneeGive < 0.0f;
        if (blow.mBlocked && guardTier.on())
        {
            const JPH::Vec3 dv = disturbance.mComVelocityChange;
            Log(Debug::Info) << "RAGDOLL_RXN2_GUARD_TIER actor=" << getPtr().getCellRef().getRefId()
                             << " blow=" << blow.mId << " beaten=" << blow.mGuardBeaten
                             << " measured=" << RagdollCore::reactionTierName(event.mMeasuredTier)
                             << " tier=" << RagdollCore::reactionTierName(event.mTier)
                             << " dv=" << std::hypot(dv.GetX(), dv.GetY()) << " held_cap=" << heldBlock;
        }
        if (!stumbleCatchBlow(disturbance.mComVelocityChange
                * (mKneelExposedLeft > 0.0f && !blow.mBlocked && blow.mDamage >= 14.0f ? 1.85f : 1.0f)))
        {
            if (isDeathSinking())
            {
                const float dv
                    = std::hypot(disturbance.mComVelocityChange.GetX(), disturbance.mComVelocityChange.GetY());
                if (dv >= 45.0f)
                    enterDeathTopple("blow");
            }
            else
                beginStaggerReaction(event.mTier, disturbance.mComVelocityChange, "blow", ownTravelSpeed(), heldBlock);
        }
        // Phase 4a: Trigger KneelExposed one-knee execution window on near-death
        // heavy stagger (<= 16% HP) or exhausted guard shatter (NPCs only; never
        // drop the 1st-person player onto one knee in front of the camera).
        const auto blowLifecycle = currentBodyLifecycle();
        if (blowLifecycle.mIsUprightStanding && !getPtr().isEmpty()
            && getPtr() != MWMechanics::getPlayer() && getPtr().getClass().isActor())
        {
            const auto& cStats = getPtr().getClass().getCreatureStats(getPtr());
            if (!cStats.isDead())
            {
                const auto& hp = cStats.getHealth();
                const auto& ft = cStats.getFatigue();
                RagdollCore::KneelTriggerInput kIn;
                kIn.mStandingAndAlive = blowLifecycle.mIsUprightStanding;
                kIn.mAlreadyKneeling = mKneelExposedLeft > 0.0f || mStumbleCatch.active();
                kIn.mCooldownRemaining = mKneelExposedCooldown;
                kIn.mHealthRatio = hp.getModified() > 0.0f ? hp.getCurrent() / hp.getModified() : 1.0f;
                kIn.mFatigueRatio = ft.getModified() > 0.0f ? ft.getCurrent() / ft.getModified() : 1.0f;
                kIn.mArmSpent = mArmStrain.spent();
                kIn.mBlocked = blow.mBlocked;
                kIn.mGuardBeaten = blow.mGuardBeaten;
                kIn.mDamage = blow.mDamage;
                kIn.mHorizontalDv
                    = std::hypot(disturbance.mComVelocityChange.GetX(), disturbance.mComVelocityChange.GetY());
                if (const auto kPlan = RagdollCore::shouldEnterKneelExposed(kIn))
                {
                    mKneelExposedLeft = kPlan->mDurationSeconds;
                    mKneelExposedCooldown = kPlan->mCooldownSeconds;
                    JPH::Vec3 kneelDir(blow.mDirection.GetX(), blow.mDirection.GetY(), 0.0f);
                    if (kneelDir.LengthSq() < 0.04f)
                        kneelDir = -reactionForward();
                    mKneelCatchPending = kneelDir.NormalizedOr(-reactionForward());
                    mGuardActive = false;
                    mWheel.openGuard(kPlan->mDurationSeconds);
                    refreshBodyLifecycle(0.0f);
                    Log(Debug::Info) << "RAGDOLL_KNEEL_EXPOSED actor=" << getPtr().getCellRef().getRefId()
                                     << " reason=" << kPlan->mReason << " hp=" << kIn.mHealthRatio
                                     << " fatigue=" << kIn.mFatigueRatio << " hold=" << kPlan->mDurationSeconds;
                }
            }
        }
        // Punish heavy unblocked melee hits landed mid-get-up (at most once per knockdown
        // so enemies cannot be floor-locked forever by light taps; also respect post-spell
        // knockdown immunity so repeated spells cannot chain-drop during recovery).
        if (!blow.mBlocked && !blow.mParried && !mRisePunishedThisFall
            && !(blow.mKind == RagdollCore::BlowKind::Magic && mSpellKnockdownImmunity > 0.0f)
            && blowLifecycle.mState == RagdollCore::BodyLifecycleState::GettingUp
            && blow.mDamage >= 18.0f && disturbance.mComVelocityChange.Length() >= 25.0f)
        {
            mRecoveryInterrupted = true;
            mRisePunishedThisFall = true;
            Log(Debug::Info) << "RAGDOLL_GETUP_PUNISH actor=" << getPtr().getCellRef().getRefId()
                             << " damage=" << blow.mDamage << " dv=" << disturbance.mComVelocityChange.Length();
        }
        // K2_GETUP_REACT: record a non-felling blow so a rising or freshly stood NPC
        // can react to a hit that just landed without knocking it back down.
        if (RagdollCore::getUpReactEnabled())
        {
            const auto mode = mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Fallen;
            const bool felledByBlow = mDying || mRecoveryInterrupted || mSoftRootToppled
                || mKnockdownPending.has_value() || event.mTier >= RagdollCore::ReactionTier::Down
                || mode == RagdollCore::ActiveControllerMode::Falling
                || mode == RagdollCore::ActiveControllerMode::Fallen
                || (!getPtr().isEmpty() && getPtr().getClass().isActor()
                    && getPtr().getClass().getCreatureStats(getPtr()).isDead());
            if (!felledByBlow)
            {
                mGetUpLastBlowAge = 0.0f;
                JPH::Vec3 flatDir(blow.mDirection.GetX(), blow.mDirection.GetY(), 0.0f);
                if (flatDir.LengthSq() < 1e-4f)
                    flatDir = JPH::Vec3(blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY(), 0.0f);
                mGetUpLastBlowDir = flatDir.LengthSq() > 1e-4f ? flatDir.Normalized() : JPH::Vec3::sZero();
            }
        }
        noteWound(blow);
        // Select directional Kimodo hit / stagger reaction track (upper-body + free arms
        // only while standing so Footfall/BAL3 keep 100% foot control and armed hands stay clear).
        if (!blow.mBlocked && !blow.mParried && !mDying && event.mTier >= RagdollCore::ReactionTier::Flinch)
        {
            const JPH::Vec3 forward = reactionForward();
            const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
            const JPH::Vec3 into = blow.mDirection.IsNearZero() ? -forward : blow.mDirection.Normalized();
            const float fromFront = -into.Dot(forward);
            const float fromLeft = into.Dot(right);
            const float horizDv
                = std::hypot(disturbance.mComVelocityChange.GetX(), disturbance.mComVelocityChange.GetY());
            const bool heavy = event.mTier >= RagdollCore::ReactionTier::Stagger || horizDv >= 55.0f;
            const bool running = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()) > 170.0f;
            const char* trackName = nullptr;
            const bool legHit = blow.mRegion == RagdollCore::AnatomicalRegion::LeftThigh
                || blow.mRegion == RagdollCore::AnatomicalRegion::RightThigh
                || blow.mRegion == RagdollCore::AnatomicalRegion::LeftCalf
                || blow.mRegion == RagdollCore::AnatomicalRegion::RightCalf
                || blow.mRegion == RagdollCore::AnatomicalRegion::LeftFoot
                || blow.mRegion == RagdollCore::AnatomicalRegion::RightFoot;
            if (legHit && heavy)
                trackName = "hitlegsweep";
            else if (blow.mRegion == RagdollCore::AnatomicalRegion::Abdomen)
                trackName = heavy ? "staggergut" : "hitgut";
            else if ((blow.mRegion == RagdollCore::AnatomicalRegion::Head
                         || blow.mRegion == RagdollCore::AnatomicalRegion::Neck)
                && heavy)
                trackName = "staggerhead";
            else if (running && heavy && fromFront < -0.25f)
                trackName = "runshoved";
            else if (std::abs(fromLeft) > std::abs(fromFront) && std::abs(fromLeft) > 0.35f)
            {
                if (horizDv >= 85.0f)
                    trackName = fromLeft > 0.0f ? "staggersideright" : "staggersideleft";
                else
                    trackName = fromLeft > 0.0f ? "hitleftheavy" : "hitrightheavy";
            }
            else if (fromFront < -0.35f)
                trackName = horizDv >= 85.0f ? "staggerfwd2" : "hitbackheavy";
            else if (horizDv >= 90.0f)
                trackName = "staggerback2";
            else
                trackName = heavy ? "hitfrontheavy" : "hitfrontlight";
            if (const auto* track = trackName ? motionTrackLibrary().find(trackName) : nullptr)
            {
                mHitReactionTrack = track;
                mHitReactionElapsed = 0.0f;
                mHitReactionDuration
                    = std::clamp(track->mDuration * (heavy ? 0.65f : 0.45f), 0.28f, 0.85f);
                mHitReactionWeight = heavy ? 0.72f : 0.48f;
            }
        }
        // SHIELD_CLIPS (18 Dec, the user's film at 0:23: a beaten shield blow played nothing,
        // blocked blows were left out above): a blow blocked on the shield plays a shield clip
        // on the trunk, by its line and force. The legs stay Footfall's and BAL3's, the shield
        // and weapon hands their owners'. OPENMW_RAGDOLL_SHIELD_CLIPS=0: as before.
        static const auto shieldClips_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHIELD_CLIPS");
            return !text || std::atof(text) > 0.0;
        });
        // Not a blow stopped by the blade of a fighter who also carries a shield (duel film of
        // 18 Dec, 0:22 and 0:42: 2 of 5 clips played on blade parries): a guard blow lands on the
        // guard arm's forearm (applyGuardBlow), the right one for the blade.
        const bool onBlade = blow.mRegion == RagdollCore::AnatomicalRegion::RightForearm;
        if (blow.mBlocked && !blow.mParried && !onBlade && !mDying && mShield.has_value() && shieldClips_tuned.get()
            && (event.mTier >= RagdollCore::ReactionTier::Flinch || blow.mGuardBeaten))
        {
            const JPH::Vec3 forward = reactionForward();
            const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
            const JPH::Vec3 into = blow.mDirection.IsNearZero() ? -forward : blow.mDirection.Normalized();
            const float fromLeft = into.Dot(right);
            const float fromAbove = -into.GetZ();
            const float horizDv
                = std::hypot(disturbance.mComVelocityChange.GetX(), disturbance.mComVelocityChange.GetY());
            const bool heavy = event.mTier >= RagdollCore::ReactionTier::Stagger || horizDv >= 40.0f;
            const char* trackName = nullptr;
            if (blow.mGuardBeaten)
                trackName = "shieldbeaten";
            else if (heavy)
                trackName = fromAbove > 0.5f ? "shieldbracehigh"
                    : std::abs(fromLeft) > 0.5f ? (fromLeft > 0.0f ? "shieldbraceleft" : "shieldbraceright")
                    : "shieldbracemid";
            else
                trackName = fromAbove > 0.5f ? "shieldheldhigh" : fromAbove < -0.3f ? "shieldheldlow" : "shieldheldmid";
            const auto* track = motionTrackLibrary().find(trackName);
            // A heavier clip is not cut short by a lighter blow that follows.
            const bool heavierPlays = mShieldBraceTrack && mShieldBraceTimer > 0.25f * mShieldBraceLength
                && mShieldBraceWeight > (heavy || blow.mGuardBeaten ? 0.70f : 0.50f);
            if (track && !heavierPlays)
            {
                mShieldBraceTrack = track;
                mShieldBraceLength = std::clamp(track->mDuration * (heavy || blow.mGuardBeaten ? 0.65f : 0.45f), 0.28f, 0.85f);
                mShieldBraceTimer = mShieldBraceLength;
                mShieldBraceWeight = blow.mGuardBeaten ? 0.80f : heavy ? 0.72f : 0.52f;
            }
            Log(Debug::Info) << "RAGDOLL_SHIELD_CLIP actor=" << getPtr().getCellRef().getRefId() << " blow=" << blow.mId
                             << " clip=" << trackName << " found=" << (track != nullptr) << " played="
                             << (track && !heavierPlays) << " beaten=" << blow.mGuardBeaten << " heavy=" << heavy
                             << " from_left=" << fromLeft << " from_above=" << fromAbove << " dv=" << horizDv
                             << " tier=" << RagdollCore::reactionTierName(event.mTier);
        }
        // The player feels a blow taken: the view nods back and tilts away
        // from the blow's side, by how hard it struck the part (a head
        // blow harder).
        if (getPtr() == MWMechanics::getPlayer() && event.mTier >= RagdollCore::ReactionTier::Flinch)
        {
            const JPH::Vec3 forward = reactionForward();
            const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
            const JPH::Vec3 into = blow.mDirection.IsNearZero() ? -forward : blow.mDirection.Normalized();
            const bool head = blow.mRegion == RagdollCore::AnatomicalRegion::Head
                || blow.mRegion == RagdollCore::AnatomicalRegion::Neck;
            const float strength = std::clamp(
                (0.3f + 0.7f * std::max(event.mLocalSeverity, 0.5f * event.mBalanceSeverity)) * (head ? 1.3f : 1.0f),
                0.0f, 1.0f);
            mCameraKick = std::max(mCameraKick, strength * (into.Dot(forward) < 0.0f ? 1.0f : 0.6f));
            const float roll = -into.Dot(right) * strength;
            if (std::abs(roll) > std::abs(mCameraRoll))
                mCameraRoll = roll;
        }
        Log(Debug::Info) << "RAGDOLL_RXN2_BLOW actor=" << getPtr().getCellRef().getRefId() << " blow=" << blow.mId
                         << " region=" << RagdollCore::regionName(blow.mRegion)
                         << " tier=" << RagdollCore::reactionTierName(event.mTier) << " scale=" << event.mScale
                         << " reflex=" << event.mReflex << " interrupt=" << event.mInterrupt
                         << " balance=" << event.mBalanceSeverity << " local=" << event.mLocalSeverity
                         << " dv=" << disturbance.mComVelocityChange.Length()
                         << " part_dv=" << disturbance.mPartVelocityChange << " injury=" << event.mInjury;
        beginShapeTrace(blow, event.mTier, disturbance.mComVelocityChange.Length());
        beginKneelTrace(blow.mId, event.mTier, disturbance.mComVelocityChange.Length());
        mPelvisHoldAge = 0.0f;
        mPelvisHoldLowest = 1.0f;
        mPelvisHoldLowestAt = 0.0f;
        return event;
    }

        auto PassiveRagdollEntry::stepReactionV2(float dt) -> std::pair<JPH::Vec3, JPH::Vec3>
    {
        const bool wasKneeling = mKneelExposedLeft > 0.0f;
        mKneelExposedLeft = std::max(0.0f, mKneelExposedLeft - dt);
        mKneelExposedCooldown = std::max(0.0f, mKneelExposedCooldown - dt);
        if (wasKneeling && mKneelExposedLeft <= 0.0f && !mDying)
        {
            if (const auto* track = motionTrackLibrary().find("kneelrise"))
            {
                mLandTrack = track;
                mLandTrackElapsed = 0.0f;
                mLandTrackDuration = std::clamp(track->mDuration * 0.7f, 0.45f, 0.85f);
            }
        }
        if (mHitReactionTrack)
        {
            mHitReactionElapsed += dt;
            if (mHitReactionElapsed >= mHitReactionDuration)
                mHitReactionTrack = nullptr;
        }
        if (mLandTrack)
        {
            mLandTrackElapsed += dt;
            if (mLandTrackElapsed >= mLandTrackDuration)
                mLandTrack = nullptr;
        }
        if (mDodgeTrack)
        {
            mDodgeTrackElapsed += dt;
            if (mDodgeTrackElapsed >= mDodgeTrackDuration || mDodgeTime <= 0.0f)
                mDodgeTrack = nullptr;
        }
        const bool fallingBrace = mSoftRootToppled && !mDying && !rollOwnsBody() && mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling;
        mFallBraceElapsed = fallingBrace ? (mFallBraceElapsed + dt) : 0.0f;
        mLeases.step(dt);
        // The audit: writes by owners without a lease on the channel,
        // and the gate's blocks, every 10 s (OPENMW_RAGDOLL_LEASE_TRACE).
        // The value is the interval in steps (1 = every 600).
        static const auto leaseTrace_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEASE_TRACE");
            const int steps = text ? std::atoi(text) : 0;
            return steps <= 0 ? 0 : steps == 1 ? 600 : steps;
        });
        static const auto& leaseTrace = leaseTrace_tuned.get();
        if (leaseTrace > 0 && leasesOn() && ++mLeaseTraceSteps % leaseTrace == 0)
        {
            std::ostringstream conflicts;
            for (std::size_t c = 0; c < RagdollCore::sBodyChannelCount; ++c)
                for (std::size_t o = 0; o < RagdollCore::sBodyOwnerCount; ++o)
                    if (const auto n = mLeases.conflicts(static_cast<RagdollCore::BodyChannel>(c),
                            static_cast<RagdollCore::BodyOwner>(o)))
                        conflicts << ' ' << RagdollCore::bodyChannelName(static_cast<RagdollCore::BodyChannel>(c))
                                  << '/' << RagdollCore::bodyOwnerName(static_cast<RagdollCore::BodyOwner>(o)) << '=' << n;
            Log(Debug::Info) << "RAGDOLL_LEASES actor=" << getPtr().getCellRef().getRefId()
                             << " leases=" << mLeases.size() << " composed_steps=" << mComposerSteps
                             << " writes=" << mComposerTotals.mWrites
                             << " inversions=" << mComposerTotals.mInversions
                             << " fading=" << mComposerTotals.mFading
                             << " max_move=" << mComposerTotals.mMaxTranslation
                             << " max_turn=" << mComposerTotals.mMaxAngle
                             << " composer=" << composerEnabled()
                             << " conflicts=" << mLeases.conflicts() << conflicts.str();
            for (const auto& [key, count] : mComposerInversions)
                Log(Debug::Info) << "RAGDOLL_COMPOSER_INVERSION actor=" << getPtr().getCellRef().getRefId()
                                 << " channel=" << RagdollCore::bodyChannelName(static_cast<RagdollCore::BodyChannel>(std::get<0>(key)))
                                 << " sequential=" << RagdollCore::bodyOwnerName(static_cast<RagdollCore::BodyOwner>(std::get<1>(key)))
                                 << " composed=" << RagdollCore::bodyOwnerName(static_cast<RagdollCore::BodyOwner>(std::get<2>(key)))
                                 << " bodies=" << count;
        }
        stepShapeTrace(dt);
        stepKneelTrace(dt);
        if (mPelvisHoldAge >= 0.0f)
        {
            mPelvisHoldAge += dt;
            // One line per blow: the deepest root strength dip in 1.5 s and the
            // anchor factor it gave.
            if (mPelvisHoldAge >= 1.5f)
            {
                if (const float gain = pelvisHoldGain(); gain > 0.0f)
                    Log(Debug::Info) << "RAGDOLL_RXN2_PELVIS_HOLD actor=" << getPtr().getCellRef().getRefId()
                                     << " gain=" << gain << " lowest_strength=" << mPelvisHoldLowest
                                     << " at=" << mPelvisHoldLowestAt
                                     << " scale=" << RagdollCore::pelvisHoldScale(gain, mPelvisHoldLowest);
                mPelvisHoldAge = -1.0f;
            }
        }
        if (!mPowered || !mRagdoll)
            return { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
        if (const std::uint64_t generation = RagdollCore::tuningGeneration(); generation != mReactionV2Tuning)
        {
            mReactionV2Tuning = generation;
            mReactionV2.setSettings(reactionSettingsV2());
        }
        if (mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing)
            mRisePunishedThisFall = false;
        mReactionV2Step = mReactionV2.step(dt, reactionVictimV2());
        const auto& out = mReactionV2Step;
        // Getting the bearings back: no guard and no attack meanwhile.
        if (out.mBearings > 0.0f)
        {
            if (out.mBearings > mLastBearings + 0.05f)
                Log(Debug::Info) << "RAGDOLL_RXN2_BEARINGS actor=" << getPtr().getCellRef().getRefId()
                                 << " seconds=" << out.mBearings;
            mClashLockout = std::max(mClashLockout, out.mBearings * k2LockoutShare()); // K2_LOCKOUT
        }
        mLastBearings = out.mBearings;
        traceAiCut(dt);
        mWeaponKnock = std::max(0.0f, mWeaponKnock - dt);
        // The compliance: one Reaction lease per channel, its torque
        // scale this step (resolved and committed before the Update).
        const bool deathKneelLegs = isDeathSinking() && mFatalCollapsePlan && mFatalCollapsePlan->mUsesKneel;
        for (std::size_t c = 0; c < RagdollCore::sBodyChannelCount; ++c)
        {
            const auto channel = static_cast<RagdollCore::BodyChannel>(c);
            RagdollCore::LeaseRequest request;
            request.mTorqueScale = out.mTorqueScale[c];
            if (deathKneelLegs
                && (channel == RagdollCore::BodyChannel::LeftLeg || channel == RagdollCore::BodyChannel::RightLeg))
                request.mTorqueScale = std::max(request.mTorqueScale, 0.65f);
            if (request.mTorqueScale < 0.999f)
            {
                if (!mLeases.live(mReactionLeases[c]))
                    mReactionLeases[c] = mLeases.acquire(channel, RagdollCore::BodyOwner::Reaction, request);
                else
                    mLeases.update(mReactionLeases[c], request);
            }
            else if (mLeases.live(mReactionLeases[c]))
            {
                mLeases.release(mReactionLeases[c]);
                mReactionLeases[c] = RagdollCore::sNoLease;
            }
        }
        // The reflex: an additive Reaction pose lease on each channel it
        // moves (above the claims: it bends what they hold).
        {
            const auto& r = out.mReflex;
            const std::array<bool, RagdollCore::sBodyChannelCount> moves{ false,
                r.mKneeBend[0] > 1e-3f, r.mKneeBend[1] > 1e-3f, r.mTrunk.LengthSq() > 1e-6f,
                r.mHead.LengthSq() > 1e-6f,
                r.mArm[0].LengthSq() > 1e-6f || (r.mArmsUp > 1e-3f && !mShield.has_value()),
                r.mArm[1].LengthSq() > 1e-6f || r.mArmsUp > 1e-3f };
            for (std::size_t c = 0; c < RagdollCore::sBodyChannelCount; ++c)
            {
                if (!moves[c])
                    continue;
                if (mLeases.live(mReflexLeases[c]))
                    mLeases.renew(mReflexLeases[c], 0.05f);
                else
                {
                    RagdollCore::LeaseRequest request;
                    request.mPose = true;
                    request.mAdditive = true;
                    mReflexLeases[c] = mLeases.acquire(static_cast<RagdollCore::BodyChannel>(c),
                        RagdollCore::BodyOwner::Reaction, request, { 0.05f, 0.0f, 0.0f });
                }
            }
        }
        // The interrupt: the victim's own attack on the wheel breaks,
        // the hand thrown back along the last blow and the active swing closed.
        if (out.mInterrupt && mHscActive
            && (mAttackStage == AttackStage::Wind || mAttackStage == AttackStage::Cut))
        {
            JPH::Vec3 push = -reactionForward();
            beginHscKnock(push * 24.0f, true);
            mAnimationAttack.mPhase = MWMechanics::RagdollAttackPhase::Idle;
            mNativeStrikeHeld = false;
            mSwing.mSwinging = false;
            mContactSwinging.store(false, std::memory_order_relaxed);
            if (mWeapon && mWeapon->mAttached && mRagdoll && mWeapon->mWeaponBody < mRagdoll->getBodyCount())
            {
                std::vector<float> wShare(mRagdoll->getBodyCount(), 0.0f);
                wShare[mWeapon->mWeaponBody] = 1.0f;
                if (mRightArm && mRightArm->mHand < wShare.size())
                    wShare[mRightArm->mHand] = 0.6f;
                mRagdoll->addLinearVelocity(push * 85.0f, wShare);
            }
            mSinceInterrupt = 0.0f;
            ++mInterruptCount;
            if (getPtr() != MWMechanics::getPlayer())
                finishAiStrikeTrack(RagdollCore::StrikeOutcome::Interrupted);
            Log(Debug::Info) << "RAGDOLL_INTERRUPT actor=" << getPtr().getCellRef().getRefId() << " v2=1";
        }
        return { out.mTrunkSnap, out.mHeadSnap };
    }


    // The reflex pose: additive offsets on the composed pose (in place
    // of applyWoundReactions), each a rotation at the base of a chain
    // carried by its descendants.
        void PassiveRagdollEntry::applyReflexPoseV2(RagdollCore::RagdollPose& pose)
    {
        mLocalReactionAngle = 0.0f;
        // PGC-03 B4: the stagger's posture rides on the reflex - the torso
        // leads into the stagger, the arms fly out, the head drops.
        auto reflex = mReactionV2Step.mReflex;
        if (mRagdoll)
            balancePostureOverlay(reflex);
        const auto smooth01 = [](float x) {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        };
        const auto freeArmsMask = [&](float legW, float trunkW) {
            return std::array<float, RagdollCore::sMotionLimbChannelCount>{
                legW,
                legW,
                (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 1.0f,
                (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 1.0f,
                trunkW,
            };
        };
        // Directional melee hit / stagger Kimodo overlay (legs masked to 0 while standing so
        // Footfall/BAL3 execute real physical steps underneath the upper-body recoil).
        if (mHitReactionTrack && mRagdoll && !mDying && !rollOwnsBody() && !(mElementalTimeLeft > 0.0f))
        {
            if (const auto* rig = ensureMotionTrackRig())
            {
                const float dur = std::max(0.15f, mHitReactionDuration);
                const float s = std::clamp(mHitReactionElapsed / dur, 0.0f, 1.0f);
                const float env = smooth01(mHitReactionElapsed / 0.05f) * (1.0f - smooth01((s - 0.65f) / 0.35f));
                const float w = mHitReactionWeight * env;
                if (w > 0.02f
                    && RagdollCore::applyMotionTrackToPose(
                        pose, *rig, mHitReactionTrack->sample(s), freeArmsMask(0.0f, 1.0f), w))
                {
                    reflex.mTrunk *= 0.50f;
                    reflex.mHead *= 0.50f;
                }
            }
        }
        // Hard-landing / leap-land / kneel-rise Kimodo overlay (trunk + free arms only),
        // sliced to each track's actual grounded impact-crouch & spring-back window.
        if (mLandTrack && mRagdoll && !mDying && !rollOwnsBody() && !mSoftRootToppled)
        {
            if (const auto* rig = ensureMotionTrackRig())
            {
                const float dur = std::max(0.15f, mLandTrackDuration);
                const float u = std::clamp(mLandTrackElapsed / dur, 0.0f, 1.0f);
                float s0 = 0.0f, s1 = 1.0f;
                if (mLandTrack->mName == "landhard")
                {
                    s0 = 0.515f;
                    s1 = 0.850f;
                }
                else if (mLandTrack->mName == "leapland")
                {
                    s0 = 0.410f;
                    s1 = 0.740f;
                }
                const float s = s0 + (s1 - s0) * u;
                const float env = smooth01(mLandTrackElapsed / 0.05f) * (1.0f - smooth01((u - 0.60f) / 0.40f));
                const float w = 0.72f * env;
                if (w > 0.02f)
                    RagdollCore::applyMotionTrackToPose(
                        pose, *rig, mLandTrack->sample(s), freeArmsMask(0.0f, 0.85f), w);
            }
        }
        // Directional combat dodge Kimodo overlay (trunk + free arms; stepDodge owns feet).
        if (mDodgeTrack && mDodgeTime > 0.0f && mRagdoll && !mDying && !rollOwnsBody() && !mSoftRootToppled)
        {
            if (const auto* rig = ensureMotionTrackRig())
            {
                const float dur = std::max(0.15f, mDodgeTrackDuration);
                const float s = std::clamp(mDodgeTrackElapsed / dur, 0.0f, 1.0f);
                const float env = smooth01(mDodgeTrackElapsed / 0.05f) * (1.0f - smooth01((s - 0.65f) / 0.35f));
                const float w = 0.70f * env;
                if (w > 0.02f)
                    RagdollCore::applyMotionTrackToPose(
                        pose, *rig, mDodgeTrack->sample(s), freeArmsMask(0.0f, 0.85f), w);
            }
        }
        // Active falling brace (forward hands-out catch, forward collapse, or backward breakfall).
        if (mSoftRootToppled && !mDying && !rollOwnsBody() && mRagdoll && mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling && mFallBraceElapsed < 1.1f)
        {
            RagdollCore::FallenOrientation orient = RagdollCore::FallenOrientation::Prone;
            if (mTorsoBodyIndex && mControllerObservationInitialized)
            {
                if (const auto chestRot = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex))
                {
                    const JPH::Vec3 chestFwd = (*chestRot * mTorsoLocalForward).Normalized();
                    const JPH::Vec3 chestUp = (*chestRot * mTorsoLocalUp).Normalized();
                    const JPH::Vec3 chestRight = chestFwd.Cross(chestUp).NormalizedOr(JPH::Vec3::sAxisX());
                    orient = RagdollCore::classifyFallenOrientation(chestFwd, chestRight);
                }
            }
            const char* braceName = orient == RagdollCore::FallenOrientation::Supine
                ? "breakfallback"
                : (mFallBraceElapsed > 0.25f ? "bracefwdcatch" : "falldownfwd");
            if (const auto* track = motionTrackLibrary().find(braceName))
                if (const auto* rig = ensureMotionTrackRig())
                {
                    const float dur = std::max(0.45f, track->mDuration * 0.75f);
                    const float s = std::clamp(mFallBraceElapsed / dur, 0.0f, 1.0f);
                    const float env = smooth01(mFallBraceElapsed / 0.08f) * (1.0f - smooth01((s - 0.75f) / 0.25f));
                    if (env > 0.02f)
                        RagdollCore::applyMotionTrackToPose(
                            pose, *rig, track->sample(s), freeArmsMask(0.65f, 0.85f), 0.72f * env);
                }
        }
        // Steep uphill scramble upper-body overlay when crawling up a steep incline.
        if (!mDying && !mSoftRootToppled && !rollOwnsBody() && mRagdoll && mCrawling
            && mSituationKnown && mSituation.mSlopeDegrees >= 42.0f && !mHscActive && !mAiStrikeActive)
        {
            if (const auto* track = motionTrackLibrary().find("uphillscramble"))
                if (const auto* rig = ensureMotionTrackRig())
                {
                    const float s = std::fmod(mFixedSteps * (1.0f / 60.0f) / std::max(0.4f, track->mDuration), 1.0f);
                    RagdollCore::applyMotionTrackToPose(
                        pose, *rig, track->sample(s), freeArmsMask(0.0f, 0.65f), 0.48f);
                }
        }
        if (mElementalTimeLeft > 0.0f && mElementalEffect.active() && !mDying)
        {
            const auto& ef = mElementalEffect;
            const float env = std::clamp(mElementalTimeLeft / std::max(0.15f, ef.mDuration), 0.0f, 1.0f);
            const bool shockRelease = ef.mFamily == RagdollCore::SpellFamily::Shock
                && ef.mReleaseTailSeconds > 0.0f && mElementalTimeLeft <= ef.mReleaseTailSeconds;
            bool elementalTrackApplied = false;
            if (mRagdoll && !rollOwnsBody())
            {
                const auto& lib = motionTrackLibrary();
                const char* trackName = nullptr;
                switch (ef.mFamily)
                {
                    case RagdollCore::SpellFamily::Fire:
                        trackName = mSoftRootToppled ? "magicblast" : nullptr;
                        break;
                    case RagdollCore::SpellFamily::Shock:
                        trackName = "magicshock";
                        break;
                    case RagdollCore::SpellFamily::Frost:
                    {
                        const float horizSpeed
                            = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
                        trackName = (!mSoftRootToppled && horizSpeed > 80.0f && lib.find("slopeslip"))
                            ? "slopeslip"
                            : "magicfrost";
                        break;
                    }
                    case RagdollCore::SpellFamily::Harm:
                        trackName = "magicdrain";
                        break;
                    default:
                        break;
                }
                if (const auto* track = trackName ? lib.find(trackName) : nullptr)
                    if (const auto* rig = ensureMotionTrackRig())
                    {
                        const float s = std::clamp((ef.mDuration - mElementalTimeLeft) / std::max(0.35f, ef.mDuration),
                            0.0f, 1.0f);
                        const float legMask = mSoftRootToppled ? 0.85f : 0.0f;
                        const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                            legMask,
                            legMask,
                            (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 1.0f,
                            (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 1.0f,
                            1.0f,
                        };
                        const float trackWeight = (shockRelease ? 0.35f : 0.65f) * env;
                        if (trackWeight > 0.02f)
                            elementalTrackApplied = RagdollCore::applyMotionTrackToPose(
                                pose, *rig, track->sample(s), mask, trackWeight);
                    }
            }
            const float procScale = elementalTrackApplied ? 0.45f : 1.0f;
            if (std::abs(ef.mTrunkPitchRad) > 1e-3f)
                reflex.mTrunk += JPH::Vec3(
                    (shockRelease ? std::abs(ef.mTrunkPitchRad) * 0.6f : ef.mTrunkPitchRad) * env * procScale, 0.0f, 0.0f);
            if (std::abs(ef.mHeadPitchRad) > 1e-3f)
                reflex.mHead += JPH::Vec3(
                    (shockRelease ? std::abs(ef.mHeadPitchRad) * 0.5f : ef.mHeadPitchRad) * env * procScale, 0.0f, 0.0f);
            if (ef.mKneeBuckleRad > 1e-3f && (ef.mFamily != RagdollCore::SpellFamily::Shock || shockRelease))
            {
                const float kneeEnv = shockRelease
                    ? std::clamp(mElementalTimeLeft / std::max(0.05f, ef.mReleaseTailSeconds), 0.25f, 1.0f)
                    : env;
                reflex.mKneeBend[0] = std::max(reflex.mKneeBend[0], ef.mKneeBuckleRad * kneeEnv);
                reflex.mKneeBend[1] = std::max(reflex.mKneeBend[1], ef.mKneeBuckleRad * kneeEnv * 0.90f);
            }
            if (ef.mArmsUp > 1e-3f && !shockRelease && !elementalTrackApplied)
                reflex.mArmsUp = std::max(reflex.mArmsUp, ef.mArmsUp * env);
        }
        if (mDying && !mDyingDone && mFatalCollapsePlan)
        {
            if (mFatalCollapsePlan->mCalmDeath)
            {
                const auto sample = RagdollCore::sampleCalmDeathPose(*mFatalCollapsePlan, mDeathPhase,
                    mDyingTime, mDeathToppleTime, mDeathToppleClipStart, mCorpseTone.mMotorsOff);
                bool deathTrackApplied = false;
                if (sample.mApplyTrack && sample.mTrackName && sample.mTrackWeight > 0.02f && mRagdoll)
                {
                    if (const auto* track = motionTrackLibrary().find(sample.mTrackName))
                        if (const auto* rig = ensureMotionTrackRig())
                        {
                            const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                                sample.mLegMask, sample.mLegMask, 1.0f, 1.0f, 1.0f
                            };
                            deathTrackApplied = RagdollCore::applyMotionTrackToPose(
                                pose, *rig, track->sample(sample.mClipPhase), mask, sample.mTrackWeight);
                        }
                }
                if (mDeathPhase == RagdollCore::DeathPhase::Sinking && mFatalCollapsePlan->mUsesKneel)
                {
                    reflex.mKneeBend = { 0.0f, 0.0f };
                    if (deathTrackApplied)
                    {
                        reflex.mArmsUp = 0.0f;
                        reflex.mTrunk *= 0.25f;
                        reflex.mHead *= 0.25f;
                    }
                }
                if (sample.mToneFade > 0.01f && std::abs(mFatalCollapsePlan->mSpineForwardCurl) > 0.01f)
                {
                    const bool applyCurl = !deathTrackApplied || mDeathPhase == RagdollCore::DeathPhase::Toppling;
                    if (applyCurl)
                    {
                        const float procScale = deathTrackApplied ? 0.35f : 1.0f;
                        const float curl = mFatalCollapsePlan->mSpineForwardCurl * sample.mToneFade * procScale;
                        reflex.mTrunk += JPH::Vec3(curl, 0.0f, 0.0f);
                        reflex.mHead += JPH::Vec3(curl * 0.45f, 0.0f, 0.0f);
                        if (curl > 0.0f && mDeathPhase != RagdollCore::DeathPhase::Sinking)
                        {
                            reflex.mKneeBend[0] = std::max(reflex.mKneeBend[0], curl * 1.45f);
                            reflex.mKneeBend[1] = std::max(reflex.mKneeBend[1], curl * 1.25f);
                            if (!deathTrackApplied)
                                reflex.mArmsUp = std::max(reflex.mArmsUp, 0.72f * sample.mToneFade);
                        }
                        else if (mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::TonicSpasm)
                            reflex.mArmsUp = std::max(reflex.mArmsUp, 0.55f * sample.mToneFade);
                    }
                }
            }
            else
            {
                // Active neuromuscular collapse target pose: fades strictly to 0.0f with
                // active tone (never props a corpse up; soft root is already 0 and motor
                // torque tapers to exact 0.0f via stepCorpseTone).
                const float toneFade = mCorpseTone.mMotorsOff
                    ? 0.0f
                    : std::clamp(1.0f - mDyingTime / std::max(0.10f, mFatalCollapsePlan->mPoweredSeconds), 0.0f, 1.0f);
                bool deathTrackApplied = false;
                if (toneFade > 0.02f && mRagdoll)
                {
                    const char* trackName = nullptr;
                    if (mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::AgonyClutch)
                        trackName = "agonycollapse";
                    else if (mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::BrutalLaunch)
                        trackName = "headshotdrop";
                    if (const auto* track = trackName ? motionTrackLibrary().find(trackName) : nullptr)
                        if (const auto* rig = ensureMotionTrackRig())
                        {
                            const float span = mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::BrutalLaunch
                                ? 0.25f
                                : std::max(0.8f, track->mDuration * 0.55f);
                            const float s = std::clamp(mDyingTime / span, 0.0f, 1.0f);
                            const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{ 0.7f, 0.7f, 1.0f, 1.0f, 1.0f };
                            deathTrackApplied = RagdollCore::applyMotionTrackToPose(
                                pose, *rig, track->sample(s), mask, 0.78f * toneFade);
                        }
                }
                if (toneFade > 0.01f && std::abs(mFatalCollapsePlan->mSpineForwardCurl) > 0.01f)
                {
                    const float procScale = deathTrackApplied ? 0.35f : 1.0f;
                    const float curl = mFatalCollapsePlan->mSpineForwardCurl * toneFade * procScale;
                    reflex.mTrunk += JPH::Vec3(curl, 0.0f, 0.0f);
                    reflex.mHead += JPH::Vec3(curl * 0.45f, 0.0f, 0.0f);
                    if (curl > 0.0f)
                    {
                        reflex.mKneeBend[0] = std::max(reflex.mKneeBend[0], curl * 1.45f);
                        reflex.mKneeBend[1] = std::max(reflex.mKneeBend[1], curl * 1.25f);
                        if (mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::AgonyClutch && !deathTrackApplied)
                            reflex.mArmsUp = std::max(reflex.mArmsUp, 0.72f * toneFade);
                    }
                    else if (mFatalCollapsePlan->mProfile == RagdollCore::FatalProfile::TonicSpasm)
                        reflex.mArmsUp = std::max(reflex.mArmsUp, 0.55f * toneFade);
                }
            }
        }
        // Edge teeter Kimodo overlay: natural arm-windmilling near ledges (upper body +
        // free arms only so Footfall keeps 100% control of grounded feet).
        if (!mDying && mRagdoll && mTeeter > 0.12f && !rollOwnsBody() && !mHscActive && !mAiStrikeActive)
        {
            if (const auto* track = motionTrackLibrary().find("teeter"))
                if (const auto* rig = ensureMotionTrackRig())
                {
                    const float s = std::fmod(std::max(0.0f, mTeeterPhase) / 12.5663706f, 1.0f);
                    const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                        0.0f,
                        0.0f,
                        (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 1.0f,
                        (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 1.0f,
                        0.75f,
                    };
                    RagdollCore::applyMotionTrackToPose(pose, *rig, track->sample(s), mask, 0.60f * mTeeter);
                }
        }
        if (!reflex.any() || !mRagdoll)
            return;
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 up = JPH::Vec3::sAxisZ();
        const JPH::Vec3 right = forward.Cross(up);
        const auto& skeleton = mReplayCreationSkeleton;
        const auto rotateChain = [&](std::size_t base, JPH::Vec3Arg bodyFrame, float share) {
            const float angle = bodyFrame.Length() * share;
            if (angle < 1e-4f || base >= pose.mBodyTransforms.size())
                return;
            const JPH::Vec3 world = right * bodyFrame.GetX() + forward * bodyFrame.GetY() + up * bodyFrame.GetZ();
            const auto model = mRagdoll->getModelVector(world);
            if (!model || model->LengthSq() < 1e-8f)
                return;
            const JPH::Quat rotation = JPH::Quat::sRotation(model->Normalized(), angle);
            const auto pivot = pose.mBodyTransforms[base].mTranslation;
            for (std::size_t child = base; child < pose.mBodyTransforms.size(); ++child)
            {
                int ancestor = static_cast<int>(child);
                while (ancestor > 0 && ancestor != static_cast<int>(base))
                    ancestor = skeleton.mBones[ancestor].mParent;
                if (ancestor != static_cast<int>(base))
                    continue;
                auto& transform = pose.mBodyTransforms[child];
                transform.mRotation = (rotation * transform.mRotation).Normalized();
                transform.mTranslation = pivot + rotation * (transform.mTranslation - pivot);
            }
            mLocalReactionAngle = std::max(mLocalReactionAngle, angle);
        };
        const auto bodiesOf = [&](RagdollCore::AnatomicalRegion region) {
            std::vector<std::size_t> found;
            for (std::size_t body = 1; body < mBodyRegions.size() && body < pose.mBodyTransforms.size(); ++body)
                if (mBodyRegions[body] == region)
                    found.push_back(body);
            return found;
        };
        // Trunk: spread over the spine (abdomen and chest bodies).
        std::vector<std::size_t> spine = bodiesOf(RagdollCore::AnatomicalRegion::Abdomen);
        for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Chest))
            spine.push_back(body);
        for (std::size_t body : spine)
            rotateChain(body, reflex.mTrunk, 1.0f / static_cast<float>(spine.size()));
        // Head: 40% at the neck, 60% at the head.
        for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Neck))
            rotateChain(body, reflex.mHead, 0.4f);
        for (std::size_t body : bodiesOf(RagdollCore::AnatomicalRegion::Head))
            rotateChain(body, reflex.mHead, 0.6f);
        // Arms: the fling at the shoulder; covering the face lifts the
        // upper arms forward and folds the forearms up (rad at full
        // cover). OPENMW_RAGDOLL_REACTION_V2_ARMS = "shoulder, elbow".
        static const auto armsUpAngles_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 1.6f, 1.9f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_ARMS"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        static const auto& armsUpAngles = armsUpAngles_tuned.get();
        const std::array<RagdollCore::AnatomicalRegion, 2> upper{ RagdollCore::AnatomicalRegion::LeftUpperArm,
            RagdollCore::AnatomicalRegion::RightUpperArm };
        const std::array<RagdollCore::AnatomicalRegion, 2> fore{ RagdollCore::AnatomicalRegion::LeftForearm,
            RagdollCore::AnatomicalRegion::RightForearm };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& arm = side == 0 ? mLeftArm : mRightArm;
            // An arm the attack wheel or a guard holds keeps its target;
            // only a fling (a struck arm) moves it.
            const bool held = mArmOwner[side] == ArmOwner::HandControl || mArmOwner[side] == ArmOwner::Guard
                || mArmOwner[side] == ArmOwner::Tip || mArmOwner[side] == ArmOwner::Support;
            // An armed arm covers part way (VIS > 1): pulled in toward the
            // face with its weapon, then back to the guard.
            // Balance V3 stage 2 (controller-map (d): the fling applied to any
            // owner): the fling and the cover each take the arm's weight from the
            // one table (armarbiter) for its holder this step, weapon and shield.
            const bool v3 = RagdollCore::balanceV3At(2);
            const bool shieldArm = side == 0 && mShield.has_value();
            const float fling = v3 ? armUse(RagdollCore::ArmUse::ReflexFling, side, shieldArm) : 1.0f;
            // Keep a shield strapped in front of the torso instead of hoisting it 86 deg
            // upside-down overhead on head-blow face-cover reflexes.
            const float cover = shieldArm ? 0.10f
                : v3 ? RagdollCore::armReflexCover(
                           armUse(RagdollCore::ArmUse::ReflexCover, side, shieldArm), reactionVisibility())
                : !held ? 1.0f : std::clamp(0.35f * (reactionVisibility() - 1.0f), 0.0f, 0.5f);
            for (std::size_t body : bodiesOf(upper[side]))
            {
                rotateChain(body, reflex.mArm[side], fling);
                if (cover > 0.0f && arm)
                    rotateChain(body, JPH::Vec3(armsUpAngles[0] * reflex.mArmsUp * cover, 0.0f, 0.0f), 1.0f);
            }
            if (cover > 0.0f && arm)
                for (std::size_t body : bodiesOf(fore[side]))
                    rotateChain(body, JPH::Vec3(armsUpAngles[1] * reflex.mArmsUp * cover, 0.0f, 0.0f), 1.0f);
        }
        static const auto reflexTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_TRACE") != nullptr; });
        static const auto& reflexTrace = reflexTrace_tuned.get();
        if (reflexTrace && ++mReflexTraceSteps % 6 == 0)
            Log(Debug::Info) << "RAGDOLL_RXN2_REFLEX actor=" << getPtr().getCellRef().getRefId()
                             << " head=" << reflex.mHead.Length() << " trunk=" << reflex.mTrunk.Length()
                             << " arm_l=" << reflex.mArm[0].Length() << " arm_r=" << reflex.mArm[1].Length()
                             << " arms_up=" << reflex.mArmsUp << " knee_l=" << reflex.mKneeBend[0]
                             << " owner_l=" << armOwnerName(mArmOwner[0]) << " owner_r=" << armOwnerName(mArmOwner[1])
                             << " has_l=" << bool(mLeftArm) << " has_r=" << bool(mRightArm)
                             << " angle=" << mLocalReactionAngle << " blocked=" << mGateBlocked;
        // Knees: the shank swings back.
        const std::array<RagdollCore::AnatomicalRegion, 2> calves{ RagdollCore::AnatomicalRegion::LeftCalf,
            RagdollCore::AnatomicalRegion::RightCalf };
        for (std::size_t side = 0; side < 2; ++side)
            for (std::size_t body : bodiesOf(calves[side]))
                rotateChain(body, JPH::Vec3(-reflex.mKneeBend[side], 0.0f, 0.0f), 1.0f);
    }


    // The resolved channel compliance, before the Update (restored
    // after by restoreReactionMotors).
    // RXN-02 M1, compliance through the leases (OPENMW_RAGDOLL_LEASE_COMPLIANCE=1):
    // the gait route's leg torque scales (a wounded leg's limp, the swing
    // leg's boost) are Locomotion leases resolved in the one commit below,
    // with the reaction's, instead of absolute writes the reaction then
    // scaled. Same torques (both scale the limits symmetrically).
        auto PassiveRagdollEntry::leaseCompliance() -> bool
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEASE_COMPLIANCE");
            return text && std::atoi(text) != 0;
        });
        static const auto& on = on_tuned.get();
        return on;
    }

    // This step's leg torque scales ([0] left); a lease lives one step
    // unless renewed, so a step without the gait route has none.
        void PassiveRagdollEntry::setLocomotionLegScales(float left, float right)
    {
        const std::array<float, 2> scales{ left, right };
        mLocomotionLegFresh = true;
        for (std::size_t side = 0; side < 2; ++side)
        {
            RagdollCore::LeaseRequest request;
            request.mTorqueScale = scales[side];
            auto& id = mLocomotionLegLeases[side];
            if (mLeases.live(id))
            {
                mLeases.update(id, request);
                mLeases.renew(id, 0.02f);
            }
            else
            {
                RagdollCore::LeaseTiming timing;
                timing.mDuration = 0.02f;
                id = mLeases.acquire(side == 0 ? RagdollCore::BodyChannel::LeftLeg : RagdollCore::BodyChannel::RightLeg,
                    RagdollCore::BodyOwner::Locomotion, request, timing);
            }
        }
    }


        void PassiveRagdollEntry::commitLeaseComplianceV2()
    {
        if (!mPowered || !mRagdoll)
            return;
        // Leg scales count only in the step the gait route set them.
        if (!mLocomotionLegFresh)
            for (auto& id : mLocomotionLegLeases)
                if (mLeases.live(id))
                    mLeases.releaseNow(id);
        mLocomotionLegFresh = false;
        std::array<float, RagdollCore::sBodyChannelCount> scale{};
        bool any = false;
        for (std::size_t c = 0; c < RagdollCore::sBodyChannelCount; ++c)
        {
            scale[c] = mLeases.resolve(static_cast<RagdollCore::BodyChannel>(c)).mTorqueScale;
            any = any || std::abs(scale[c] - 1.0f) > 0.001f;
        }
        if (!any)
            return;
        for (std::size_t body = 1; body < mBodyRegions.size(); ++body)
        {
            const auto channel = RagdollCore::bodyChannelForRegion(mBodyRegions[body]);
            if (!channel || isDetachedWeaponBody(body))
                continue;
            const float s = scale[static_cast<std::size_t>(*channel)];
            if (std::abs(s - 1.0f) <= 0.001f)
                continue;
            RagdollCore::MotorTargetTelemetry motor;
            mRagdoll->captureMotorTargetTelemetry(body, motor);
            if (motor.mDrive
                && mRagdoll->setMotorTorqueLimits(body, motor.mDrive->mMinimumTorque * s, motor.mDrive->mMaximumTorque * s))
                mReactionMotorLimits.push_back({ body, motor.mDrive->mMinimumTorque, motor.mDrive->mMaximumTorque });
        }
    }


    // CONNECT-01: hand control strikes only in the cut and the trailing
    // window after it, not in the guard or the wind-up.
        auto PassiveRagdollEntry::hscStrikeOpen() const -> bool
    {
        const float drawCutGrace = (mWeapon && mWeapon->mContacts > 0) ? 0.14f : 0.0f;
        return mAttackStage == AttackStage::Cut || mHscSinceCut <= connectSettings().mTrailing + drawCutGrace;
    }

        auto PassiveRagdollEntry::consumeWeaponContacts(const JPH::PhysicsSystem& physics) -> std::vector<RagdollCore::WeaponContactEvent>
    {
        if (connectSettings().mOn && !mConnectConfigured)
        {
            mLocalizedStrikes.setSelectionWindow(connectSettings().mWindow);
            mLocalizedStrikes.setMinimumApproachSpeed(connectSettings().mApproach);
            mConnectConfigured = true;
        }
        // Slices (draw-cuts & pull-back slashes): a blade dragged across a
        // body it touches slices by tangential sliding speed (120 u/s, 0.55 share).
        // OPENMW_RAGDOLL_SLICE = "sliding speed u/s, share" (0 = off).
        static const auto slice_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 120.0f, 0.55f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SLICE"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        static const auto& slice = slice_tuned.get();
        if (slice[0] > 0.0f && !mSliceConfigured)
        {
            mLocalizedStrikes.setSlice(slice[0], slice[1]);
            mSliceConfigured = true;
        }
        auto contacts = mPendingWeaponContacts.consume();
        mConsumedWeaponContactCount += contacts.size();
        for (auto& contact : contacts)
        {
            const auto response = mStepWeaponResponses.find(contact.contactIdentity());
            if (response == mStepWeaponResponses.end()) continue;
            float totalImpulse = 0;
            bool known = response->second.second > 0;
            for (JPH::uint point = 0; point < response->second.second; ++point)
            {
                float impulse = 0;
                if (!physics.GetContactNormalImpulse(response->second.first, point, impulse)) known = false;
                else totalImpulse += std::max(0.0f, impulse);
            }
            if (known) contact = contact.withNormalImpulse(totalImpulse);
        }
        // DMG-01 deterministic aggregation: every qualifying observation
        // is recorded, then one strike per target actor commits from the
        // earliest contacting step with stable tie breakers. Raw arrival
        // order cannot decide which body was hit or produce a second hit.
        std::vector<RagdollCore::WeaponContactEvent> eligibleContacts;
        eligibleContacts.reserve(contacts.size());
        for (const auto& contact : contacts)
            if (permitsNativeAttackContact(contact))
                eligibleContacts.push_back(contact);
        // Ineligible native phases cannot spend impact credit or bank
        // cutting work. Keep raw observations for diagnostics and keep
        // episode lifetime tied to geometric separation, not button edges.
        // Pressure cuts (point-blank: a cut that starts with the blade
        // already against the body pushes the body along, so the contact
        // never approaches fast; FIX-08 10-07). During the cut stage a
        // contact under the approach speed strikes when the blade itself
        // is swung at `speed` or more (the commanded tip), priced at
        // `share` of it. OPENMW_RAGDOLL_PRESS_CUT = "tip speed u/s, share"
        // (0 = off).
        static const auto pressCut_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.0f, 0.5f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PRESS_CUT"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        static const auto& pressCut = pressCut_tuned.get();
        const float tipSpeed = mSwing.mVelocity.Length();
        const bool pressing = pressCut[0] > 0.0f && mHscActive && mAttackStage == AttackStage::Cut
            && std::isfinite(tipSpeed) && tipSpeed >= pressCut[0];
        for (const auto& contact : eligibleContacts)
            if (!contact.weaponRecordId().empty() && !RagdollCore::bladeSurfaceProfile(contact.weaponRecordId()))
            {
                if (pressing && contact.relativeNormalSpeed() < connectSettings().mApproach)
                    mLocalizedStrikes.observe(contact.withSliceSpeed(pressCut[1] * tipSpeed));
                else
                    mLocalizedStrikes.observe(contact);
            }
        std::vector<RagdollCore::WeaponContactEvent> strikes
            = mLocalizedStrikes.consume(mCurrentContactPhysicsStep);
        auto physical = mContactDamage.consume(eligibleContacts, mCurrentContactPhysicsStep, mContactStepDuration);
        strikes.insert(strikes.end(), physical.begin(), physical.end());
        if (ManualDiagnostics::recorder().enabled() && getPtr() == MWMechanics::getPlayer())
            for (const auto& contact : contacts)
                ManualDiagnostics::recorder().contact(contact.physicsStep(), mSerial,
                    contact.targetActorIdentity().value_or(0), contact.relativeNormalSpeed(),
                    permitsNativeAttackContact(contact),
                    std::any_of(strikes.begin(), strikes.end(), [&](const auto& strike) {
                        return strike.contactIdentity() == contact.contactIdentity();
                    }), Misc::Convert::toOsg(contact.point()));
#ifdef OPENMW_RAGDOLL_DEV_API
        // Calibration input for the contact work profile: every raw
        // observation against an actor, whether or not it was paid.
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_CONTACT_WORK_TRACE"))
        {
            static unsigned contactRows = 0;
            for (const auto& contact : contacts)
            {
                if (!contact.targetActorIdentity() || contactRows >= 6000)
                    continue;
                ++contactRows;
                const float approach
                    = RagdollCore::UnitModel::toMeters(std::max(0.0f, contact.relativeNormalSpeed()));
                const JPH::Vec3 tangent = contact.wound().mRelativeVelocity
                    - contact.normal() * contact.wound().mRelativeVelocity.Dot(contact.normal());
                Log(Debug::Info) << std::dec << std::setprecision(4) << "RAGDOLL_CONTACT_WORK attacker=" << mSerial
                    << " step=" << contact.physicsStep() << " swing=" << contact.swingActive()
                    << " weapon=" << contact.weaponRecordId() << " identity=" << contact.swingIdentity()
                    << " phase=" << static_cast<int>(contactAttackPhase())
                    << " hsc=" << mHscActive << " swinging_now=" << mSwing.mSwinging
                    << " eligible=" << permitsNativeAttackContact(contact)
                    << " fist=" << contact.weaponRecordId().empty()
                    << " region=" << RagdollCore::regionName(contact.region())
                    << " approach=" << contact.relativeNormalSpeed() << " tangent=" << tangent.Length()
                    << " mass=" << contact.effectiveMass()
                    << " energy=" << 0.5f * contact.effectiveMass() * approach * approach
                    << " normal_impulse=" << contact.normalImpulse().value_or(-1)
                    << " selected=" << std::count_if(strikes.begin(), strikes.end(), [&](const auto& selected) {
                           return selected.contactIdentity() == contact.contactIdentity();
                       })
                    << " paid=" << std::count_if(physical.begin(), physical.end(), [&](const auto& paid) {
                           return paid.contactIdentity() == contact.contactIdentity();
                       });
            }
        }
#endif
        for (const auto& strike : strikes)
        {
            ++mConsumedWeaponStrikeCount;
            mLastConsumedWeaponStrike = strike;
        }
#ifdef OPENMW_RAGDOLL_DEV_API
        if (mContactWindowAuditEnabled && mWeapon)
        {
            ContactWindowObservation sample;
            sample.mPhysicsStep = mCurrentContactPhysicsStep;
            sample.mActorSerial = mSerial;
            sample.mLifecycleEpoch = mBalanceLifecycleEpoch;
            if (mWeapon->mWeaponBody < mRagdoll->getBodyCount())
                sample.mWeaponBodyIdentity = mRagdoll->getBodyId(mWeapon->mWeaponBody).GetIndexAndSequenceNumber();
            else
                sample.mOverflow = true;
            sample.mAttack = mAnimationAttack;
            sample.mAttack.mPhase = contactAttackPhase();
            sample.mSwingIdentity = mSwingIdentity;
            sample.mNativeOwned = mAnimationAttackOwned;
            const auto copyBounded = [&](const auto& source, auto& destination) {
                for (const auto& contact : source)
                    if (contact.targetActorIdentity())
                    {
                        if (destination.size() == 64) { sample.mOverflow = true; break; }
                        destination.push_back(contact);
                    }
            };
            copyBounded(contacts, sample.mContacts);
            copyBounded(strikes, sample.mStrikes);
            if (mContactWindowObservations.size() == 96)
            {
                mContactWindowObservations.erase(mContactWindowObservations.begin());
                ++mContactWindowsEvictedCount;
            }
            mContactWindowObservations.push_back(std::move(sample));
        }
#endif
        for (auto& contact : contacts)
            mLastConsumedWeaponContact = std::move(contact);
        return strikes;
    }


        auto PassiveRagdollEntry::initializeControllerObservation() -> bool
    {
        if (!mPelvisBodyIndex || !mTorsoBodyIndex)
            return false;
        RagdollCore::RagdollTelemetry telemetry;
        if (!mRagdoll->captureTelemetry(telemetry) || *mPelvisBodyIndex >= telemetry.mBodies.size()
            || *mTorsoBodyIndex >= telemetry.mBodies.size())
            return false;
        mPelvisLocalUp = telemetry.mBodies[*mPelvisBodyIndex].mRotation.Conjugated() * JPH::Vec3::sAxisZ();
        mTorsoLocalUp = telemetry.mBodies[*mTorsoBodyIndex].mRotation.Conjugated() * JPH::Vec3::sAxisZ();
        // BUILD_FRAMES: "up" from the skeleton's standing pose (model
        // space, z up) rather than the build pose (a body built mid-run
        // took the run's forward lean as upright and held it: "rebuild
        // mid-run" ended 23-25 deg over, without the rebuild 0).
        if (const auto pelvis = mStandingBodyRotations.find(*mPelvisBodyIndex),
            torso = mStandingBodyRotations.find(*mTorsoBodyIndex);
            pelvis != mStandingBodyRotations.end() && torso != mStandingBodyRotations.end())
        {
            mPelvisLocalUp = (pelvis->second.Conjugated() * JPH::Vec3::sAxisZ()).Normalized();
            mTorsoLocalUp = (torso->second.Conjugated() * JPH::Vec3::sAxisZ()).Normalized();
        }
        // Which way the pelvis pointed while the actor still stood. The
        // recovery hands a position back to gameplay but never a heading,
        // so this is what lets the two be compared afterwards: the body
        // tumbles as it falls while the gameplay actor keeps its yaw.
        const osg::Vec3f armingLook = actorLookDirection(getPtr());
        mPelvisLocalForward = telemetry.mBodies[*mPelvisBodyIndex].mRotation.Conjugated()
            * JPH::Vec3(armingLook.x(), armingLook.y(), 0.0f);
        mTorsoLocalForward = telemetry.mBodies[*mTorsoBodyIndex].mRotation.Conjugated()
            * JPH::Vec3(armingLook.x(), armingLook.y(), 0.0f);
        // The axes are rotations of unit vectors by a float quaternion, so
        // their length is 1 only to about 1e-6: the check's own tolerance.
        // They are made unit before it (CONTROLLER_SILENT, poweredpose.inl;
        // its first field 0 = the bare check, as before).
        if (controllerSilentSettings()[0] > 0.0f)
        {
            if (!(mPelvisLocalUp.IsNormalized() && mTorsoLocalUp.IsNormalized()
                    && mPelvisLocalForward.IsNormalized() && mTorsoLocalForward.IsNormalized()))
                Log(Debug::Info) << "RAGDOLL_OBSERVATION_INIT actor=" << getPtr().getCellRef().getRefId()
                                 << " bare=0 pelvis_up=" << mPelvisLocalUp.LengthSq() - 1.0f
                                 << " torso_up=" << mTorsoLocalUp.LengthSq() - 1.0f
                                 << " pelvis_forward=" << mPelvisLocalForward.LengthSq() - 1.0f
                                 << " torso_forward=" << mTorsoLocalForward.LengthSq() - 1.0f;
            mPelvisLocalUp = mPelvisLocalUp.NormalizedOr(JPH::Vec3::sZero());
            mTorsoLocalUp = mTorsoLocalUp.NormalizedOr(JPH::Vec3::sZero());
            mPelvisLocalForward = mPelvisLocalForward.NormalizedOr(JPH::Vec3::sZero());
            mTorsoLocalForward = mTorsoLocalForward.NormalizedOr(JPH::Vec3::sZero());
        }
        mControllerObservationInitialized = mPelvisLocalUp.IsNormalized() && mTorsoLocalUp.IsNormalized()
            && mPelvisLocalForward.IsNormalized() && mTorsoLocalForward.IsNormalized();
        if (mObservationTestFails < static_cast<int>(controllerSilentSettings()[3]))
        {
            ++mObservationTestFails;
            mControllerObservationInitialized = false;
        }
        // These axes assume the actor stands while it is powered. The
        // manual hub re-powers a player it has just resurrected while the
        // animation still lies in the death pose (play test 2026-09-29, "I
        // cant get up"): the axes then read an upright body as tipped
        // about 70 degrees, every get-up ended in a fall, for 7 minutes.
        // A pose whose chest is not above its pelvis takes its axes from
        // the animation each step until the animation stands.
        const JPH::Vec3 spine(telemetry.mBodies[*mTorsoBodyIndex].mPosition
            - telemetry.mBodies[*mPelvisBodyIndex].mPosition);
        mObservationAxesFromAnimation = spine.LengthSq() < 1e-4f || spine.Normalized().GetZ() < 0.7f;
        mObservationUprightTime = 0.0f;
        return mControllerObservationInitialized;
    }


        void PassiveRagdollEntry::updateObservationAxesFromAnimation(float duration)
    {
        if (!mObservationAxesFromAnimation || !mPelvisBodyIndex || !mTorsoBodyIndex)
            return;
        const auto pelvisPosition = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *mPelvisBodyIndex);
        const auto torsoPosition = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *mTorsoBodyIndex);
        const auto pelvisRotation = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mPelvisBodyIndex);
        const auto torsoRotation = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mTorsoBodyIndex);
        if (!pelvisPosition || !torsoPosition || !pelvisRotation || !torsoRotation)
            return;
        const osg::Vec3f look = actorLookDirection(getPtr());
        const JPH::Vec3 flatLook(look.x(), look.y(), 0.0f);
        if (!flatLook.IsNormalized())
            return;
        mPelvisLocalUp = pelvisRotation->Conjugated() * JPH::Vec3::sAxisZ();
        mTorsoLocalUp = torsoRotation->Conjugated() * JPH::Vec3::sAxisZ();
        mPelvisLocalForward = pelvisRotation->Conjugated() * flatLook;
        mTorsoLocalForward = torsoRotation->Conjugated() * flatLook;
        // Frozen once the clip has stood still upright for 0.3 s (the idle
        // spine reads 1.00): frozen mid-rise at 25 degrees, the body then
        // stood leaning 25-28 degrees (powered lying, 2026-09-29).
        const JPH::Vec3 spine(*torsoPosition - *pelvisPosition);
        const bool upright = spine.LengthSq() > 1e-4f && spine.Normalized().GetZ() >= 0.98f;
        mObservationUprightTime = upright ? mObservationUprightTime + duration : 0.0f;
        if (mObservationUprightTime < 0.3f)
            return;
        mObservationAxesFromAnimation = false;
        Log(Debug::Info) << "RAGDOLL_OBSERVATION_AXES actor=" << getPtr().getCellRef().getRefId()
                         << " source=standing-animation";
    }


        auto PassiveRagdollEntry::motorBasePose() const -> const RagdollCore::RagdollPose&
    {
        const bool recovering = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        if (recovering && mRecoveryReferencePose) return *mRecoveryReferencePose;
        if (!recovering && mAnimationAssistedActuation) return mMotorTargetPose;
        return !recovering && mLocomotionBasePose ? *mLocomotionBasePose : mMotorTargetPose;
    }

}
