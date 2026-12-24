// PassiveRagdollEntry: root implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 8 of 12: STEP-01, heading, the soft root and updateKinematicRoot.
        auto PassiveRagdollEntry::step01Settings() -> const Step01&
    {
        static const auto value_tuned = RagdollCore::tuned<Step01>([] {
            Step01 value;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STEP01"))
            {
                float shove = 0.0f, hold = 0.0f, chain = 0.0f, budget = 6.0f, giveUp = 0.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &shove, &hold, &value.mPushScale,
                    &value.mGrip, &chain, &value.mLift, &value.mRecover, &value.mReach, &budget, &giveUp,
                    &value.mAbort, &value.mGiveUpMargin, &value.mSlump);
                value.mGiveUp = giveUp > 0.0f;
                value.mOneShove = shove > 0.0f;
                value.mFeetHold = hold > 0.0f;
                value.mChain = chain > 0.0f;
                value.mBudget = std::clamp(static_cast<int>(budget), 1, 12);
            }
            return value;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::step01Staggering() -> bool
    {
        if (staggerGaveUp())
            return false;
        return mScopedEpisode || mHitStun.active() || mSoftRootStrength < 0.98f || mStaggerPosture.active()
            || bearingsStumble() > 0.0f;
    }

    // RXN2_NO_STUMBLE_WALK: the stumble walk the controller may play now
    // (0 while a plan runs with the switch on).
    // Balance V3 stage 4: never for a powered NPC (the walk moved the
    // capsule along the blow while the body went its own way, conflict b-3;
    // the capsule now follows the body). Also gates character.cpp's walk,
    // which reads this through getPassiveRagdollStumble.
        auto PassiveRagdollEntry::stumbleWalkHanded() const -> float
    {
        if (capsuleFollowsBodyActor())
            return 0.0f;
        return noStumbleWalk() && mStaggerPosture.active() ? 0.0f : mSoftRootStumbleTime;
    }

        void PassiveRagdollEntry::stepCapsuleFollowRoot(JPH::RVec3& target, float duration)
    {
        const bool jumpActive = mJumpAirborne || (mSoftRootJumpWindow > 0.0f);
        const bool holds = capsuleFollowsBodyNow() && !rollOwnsBody() && !mantling() && !jumpActive
            && mPelvisBodyIndex && duration > 0.0f;
        const auto pelvis = holds ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex)
                                  : std::optional<JPH::RVec3>();
        if (!pelvis)
        {
            // Smoothly decay CAPSULE4's pelvis-lead offset over ~0.18 s when
            // taking off into a jump instead of snapping groundedTarget back
            // 44-68 u in one physics step (RAGDOLL_CAPSULE_JUMP).
            if (mCapsule4Lead && jumpActive && !rollOwnsBody() && !mantling() && !mSoftRootToppled)
            {
                mCapsule4JumpFade = JPH::Vec3(static_cast<float>(mCapsule4Lead->GetX() - target.GetX()),
                    static_cast<float>(mCapsule4Lead->GetY() - target.GetY()), 0.0f);
                if (mCapsule4JumpFade.Length() > 75.0f)
                    mCapsule4JumpFade = mCapsule4JumpFade.Normalized() * 75.0f;
            }
            mCapsule4Lead.reset();
            if (jumpActive && !rollOwnsBody() && !mantling() && !mSoftRootToppled && duration > 0.0f
                && mCapsule4JumpFade.LengthSq() > 0.25f)
            {
                mCapsule4JumpFade *= std::exp(-duration * 11.0f);
                target.SetX(target.GetX() + mCapsule4JumpFade.GetX());
                target.SetY(target.GetY() + mCapsule4JumpFade.GetY());
                mSoftRootLastTarget = target;
            }
            else
            {
                mCapsule4JumpFade = JPH::Vec3::sZero();
            }
            return;
        }
        mCapsule4JumpFade = JPH::Vec3::sZero();
        // (Stage 7: the player's copy for him, CAPSULE4_PLAYER.)
        const RagdollCore::CapsuleFollowSettings& followSettings = capsuleFollowSettingsHere();
        const JPH::Vec3 desired(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        // Stage 6 (BALANCE-V3-DESIGN stage 6, "the root's sideways pull
        // ramped down"): while the legs carry the body the root's lead
        // ramps to 0 over BAL6_TUNE root_ramp s (the root target sits on
        // the pelvis: no horizontal assist), and back when they stop.
        const float baseRamp = std::max(1e-3f, mBal3.settings().mRootRamp);
        const float ramp = fullPhysicalEnabled() ? std::min(baseRamp, 0.12f) : baseRamp;
        const bool carry = balanceV6Footwork() && mLegs6Carry;
        mCapsule6Carry = std::clamp(mCapsule6Carry + (carry ? duration : -duration) / ramp, 0.0f, 1.0f);
        const float rootLead = followSettings.mRootLead * (1.0f - mCapsule6Carry);
        const JPH::RVec3 lead = RagdollCore::leadRootTarget(
            mCapsule4Lead ? *mCapsule4Lead : *pelvis, *pelvis, desired, rootLead, duration);
        mCapsule4Lead = lead;
        target.SetX(lead.GetX());
        target.SetY(lead.GetY());
        mSoftRootLastTarget = target;
    }

    // RXN2_NO_STUMBLE_WALK: a plan running clears the stumble walk, so it
    // cannot resume after the plan ends. Each blow's walk is cleared (and
    // logged) once: the blow sets it before its plan begins, or during a
    // running plan; either way the next step's check clears it.
        void PassiveRagdollEntry::withholdStumbleWalk()
    {
        if (!noStumbleWalk() || !mStaggerPosture.active() || !(mSoftRootStumbleTime > 0.0f))
            return;
        Log(Debug::Info) << "RAGDOLL_RXN2_STUMBLE_WALK_WITHHELD actor=" << getPtr().getCellRef().getRefId()
                         << " band=" << mSoftRootStumbleBand << " seconds=" << mSoftRootStumbleTime
                         << " steps_taken=" << mStaggerPosture.stepsTaken();
        mSoftRootStumbleTime = 0.0f;
    }

        void PassiveRagdollEntry::addKinematicRootReactionKick(const JPH::Vec3& direction, float impulseMagnitude)
    {
        JPH::Vec3 flat(direction.GetX(), direction.GetY(), 0.0f);
        if (flat.LengthSq() < 1e-6f || !(impulseMagnitude > 0.0f))
            return;
        flat = flat.Normalized();
        if (step01Settings().mOneShove)
        {
            // S1: no whole-body shove and no capsule kick; the counterlean
            // and the stepping walk still play.
            const auto& hit = softRootHitSettings();
            const float band = std::clamp((impulseMagnitude - 300.0f) / (1750.0f - 300.0f), 0.0f, 1.3f);
            const float stumble = std::max(0.0f, band - hit.mStumbleThreshold) * hit.mStumbleSeconds;
            if (stumble > mSoftRootStumbleTime)
            {
                mSoftRootStumbleTime = stumble;
                mSoftRootStumbleDirection = flat;
                mSoftRootStumbleBand = band;
            }
            mImpactCounterbalanceDirection = flat;
            mImpactCounterbalanceStrength = std::clamp(impulseMagnitude / 2500.0f, 0.0f, 1.0f);
            return;
        }
        if (mRagdoll && mRagdoll->getSoftRoot().mEnabled && mRagdoll->isRootKinematic())
        {
            // Soft root: a registered hit shoves the whole body. The shove
            // grows from the stun band to the fall band; balance strength
            // drops at the same time (registerHitReaction), so the body
            // lurches or stumbles and the yielding anchor follows it.
            const auto& hit = softRootHitSettings();
            const float band = std::clamp((impulseMagnitude - 300.0f) / (1750.0f - 300.0f), 0.0f, 1.3f);
            // OPENMW_RAGDOLL_SHOVE_LEGS = s: calves and feet take s of
            // the upper body's shove, thighs halfway, same momentum (1 =
            // off). At 1 a chest push slid planted feet 50 units with the
            // body and no step (push stand front/back 2000-3000,
            // 2026-09-29).
            // Standing (under 15 u/s asked) the default is 0 since 2026-09-30:
            // the shove on planted feet was a real part of the standing
            // skate (push stand 2000-4000, 2 runs: double-support slide
            // 58-85 -> 33-56, total -30%, no falls); walking it was slightly
            // worse (double 164-202 -> 177-211), so moving keeps 1.
            // OPENMW_RAGDOLL_SHOVE_LEGS="standing,moving".
            static const auto shoveLegsSetting_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                std::array<float, 2> value{ 0.0f, 1.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHOVE_LEGS"))
                {
                    const int read = std::sscanf(text, "%f,%f", &value[0], &value[1]);
                    if (read == 1)
                        value[1] = value[0];
                }
                return std::array<float, 2>{ std::clamp(value[0], 0.0f, 1.0f), std::clamp(value[1], 0.0f, 1.0f) };
            });
            static const auto& shoveLegsSetting = shoveLegsSetting_tuned.get();
            const bool standingStill
                = std::hypot(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY()) < 15.0f;
            const float shoveLegs = standingStill ? shoveLegsSetting[0] : shoveLegsSetting[1];
            if (shoveLegs < 1.0f && mLeftLeg && mRightLeg)
            {
                std::vector<float> share(mRagdoll->getBodyCount(), 1.0f);
                for (const auto* leg : { &*mLeftLeg, &*mRightLeg })
                {
                    if (leg->mHip < share.size())
                        share[leg->mHip] = 0.5f * (1.0f + shoveLegs);
                    for (const std::size_t body : { leg->mKnee, leg->mFoot })
                        if (body < share.size())
                            share[body] = shoveLegs;
                }
                mRagdoll->addLinearVelocity(flat * (band * hit.mShoveSpeed), share);
            }
            else
                mRagdoll->addLinearVelocity(flat * (band * hit.mShoveSpeed));
            // Legs step instead of sliding: the ordinary walk/strafe clip
            // runs in the shove direction for a moment.
            const float stumble = std::max(0.0f, band - hit.mStumbleThreshold) * hit.mStumbleSeconds;
            if (stumble > mSoftRootStumbleTime)
            {
                mSoftRootStumbleTime = stumble;
                mSoftRootStumbleDirection = flat;
                mSoftRootStumbleBand = band;
            }
        }
        mImpactCounterbalanceDirection = flat;
        mImpactCounterbalanceStrength = std::clamp(impulseMagnitude / 2500.0f, 0.0f, 1.0f);
        // Peak excursion the blow should reach, then the launch speed that
        // produces it on the underdamped return spring:
        // x_peak = v0 / w * exp(-z * atan2(sqrt(1 - z^2), z) / sqrt(1 - z^2)).
        const float excursion = std::clamp(impulseMagnitude / 220.0f, 0.0f, 9.0f);
        const float frequency = std::sqrt(sKinematicRootReactionStiffness);
        const float ratio = std::clamp(sKinematicRootReactionDamping / (2.0f * frequency), 0.0f, 0.99f);
        const float damped = std::sqrt(1.0f - ratio * ratio);
        const float speed = excursion * frequency * std::exp(ratio * std::atan2(damped, ratio) / damped);
        // A second blow while the first still plays out adds to the motion
        // but stays inside what one full-strength blow can do.
        JPH::Vec3 velocity = mKinematicRootReactionVelocity + flat * speed;
        const float limit = 9.0f * frequency * std::exp(ratio * std::atan2(damped, ratio) / damped);
        if (velocity.Length() > limit)
            velocity *= limit / velocity.Length();
        mKinematicRootReactionVelocity = velocity;
    }


        void PassiveRagdollEntry::applyImpactCounterbalance(RagdollCore::RagdollPose& pose)
    {
        if (!mTorsoBodyIndex || mImpactCounterbalanceStrength <= 0.0f
            || mImpactCounterbalanceDirection.IsNearZero()
            || *mTorsoBodyIndex >= pose.mBodyTransforms.size())
            return;
        const auto axis = JPH::Vec3::sAxisZ().Cross(mImpactCounterbalanceDirection)
            .NormalizedOr(JPH::Vec3::sAxisX());
        const float angle = -0.22f * std::clamp(mImpactCounterbalanceStrength, 0.0f, 1.0f);
        pose.mBodyTransforms[*mTorsoBodyIndex].mRotation
            = (JPH::Quat::sRotation(axis, angle) * pose.mBodyTransforms[*mTorsoBodyIndex].mRotation).Normalized();
    }


        void PassiveRagdollEntry::accumulateHeading(std::optional<float>& previous, float current, float& travel)
    {
        if (previous)
        {
            float delta = current - *previous;
            while (delta > JPH::JPH_PI)
                delta -= 2.0f * JPH::JPH_PI;
            while (delta < -JPH::JPH_PI)
                delta += 2.0f * JPH::JPH_PI;
            travel += std::abs(delta);
        }
        previous = current;
    }


        void PassiveRagdollEntry::refreshStanceItemActivity()
    {
        bool weaponOn = false;
        bool shieldOn = false;
        const MWWorld::Ptr ptr = getPtr();
        if (mPowered && !ptr.isEmpty() && ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (!stats.isDead() && stats.getDrawState() == MWMechanics::DrawState::Weapon)
            {
                if (ptr.getClass().hasInventoryStore(ptr))
                {
                    auto& inv = ptr.getClass().getInventoryStore(ptr);
                    if (mWeapon && mWeapon->mAttached)
                    {
                        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        weaponOn = right != inv.end() && right->getType() == ESM::Weapon::sRecordId;
                    }
                    if (mShield)
                    {
                        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        shieldOn = left != inv.end() && left->getType() == ESM::Armor::sRecordId;
                    }
                }
                else
                {
                    weaponOn = mWeapon && mWeapon->mAttached;
                    shieldOn = mShield.has_value();
                }
            }
        }
        mWeaponStanceActive = weaponOn;
        mShieldStanceActive = shieldOn;
    }

        auto PassiveRagdollEntry::weaponActive() const noexcept -> bool
    { return mWeapon && mWeapon->mAttached && mWeaponStanceActive; }

        auto PassiveRagdollEntry::shieldActive() const noexcept -> bool
    { return mShield && mShieldStanceActive; }


        auto PassiveRagdollEntry::isDetachedWeaponBody(std::size_t body) const -> bool
    {
        return mWeapon && !mWeapon->mAttached && body == mWeapon->mWeaponBody;
    }

    // The held weapon's or shield's body.
        auto PassiveRagdollEntry::heldItemBody(std::size_t body) const -> bool
    {
        return (mWeapon && body == mWeapon->mWeaponBody) || (mShield && body == mShield->mShieldBody);
    }

    // Stop carry (user 10-31: "the player model goes beyond the capsule,
    // so when the character stops running forward it slingshots back a
    // bit and it needs to take a step back"): stopping from a run the
    // pelvis coasted 10-19 units past the capsule; the absorb held 12 of
    // it ahead of the capsule, the root spring hauled the rest back, and
    // Footfall's anchor settle then stepped a foot back toward the
    // capsule (pelvis more than 8 units off its drive pose). Now the
    // capsule follows the pelvis forward while it coasts after a stop
    // (along the last travel, until the pelvis stops moving forward), so
    // the body ends standing on its capsule. Replaces the absorb.
    // OPENMW_RAGDOLL_STOP_CARRY = most units carried per stop (0 = off).
        auto PassiveRagdollEntry::stopCarryUnits() -> float
    {
        static const auto carry_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STOP_CARRY", 40.0f); });
        return carry_tuned.get();
    }

    // A stop asked for: the queued travel below half the recent travel
    // speed - under any walk/run ratio (at most 0.57), so a run slowing
    // to a walk is no stop. It leads the measured capsule speed (smoothed;
    // stop probe: queued 160 while the capsule read 209 of 227). The
    // movement settings read 0 by the physics step, even running.
        auto PassiveRagdollEntry::stopAsked() const -> bool
    { return mQueuedInputSpeed < 0.5f * std::max(mStopTravelSpeed, 50.0f); }

        auto PassiveRagdollEntry::verboseTelemetryEnabled() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TELEMETRY");
            return text && std::atoi(text) != 0;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::physicalSwimEnabled() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYSICAL_SWIM");
            return !(text && std::atoi(text) == 0);
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::isPhysicalSwimming() const -> bool
    {
        if (!physicalSwimEnabled() || !mPowered || mDying || getPtr().isEmpty())
            return false;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        return world != nullptr && world->isSwimming(getPtr());
    }

        auto PassiveRagdollEntry::hasSlowFall() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return false;
        return ptr.getClass()
                   .getCreatureStats(ptr)
                   .getMagicEffects()
                   .getOrDefault(ESM::MagicEffect::SlowFall)
                   .getMagnitude()
            > 0.0f;
    }

        void PassiveRagdollEntry::notePlungeStrike()
    {
        if (mJumpAirborne || mPlungeRecentLandTimer > 0.0f)
            mPlungeStrikeTimer = std::max(mPlungeStrikeTimer, 0.75f);
    }

        auto PassiveRagdollEntry::plungeAttackBonus() const -> float
    {
        if (!mJumpAirborne && mPlungeRecentLandTimer <= 0.0f)
            return 0.0f;
        const float currentFall = std::max(0.0f,
            mControllerInput ? -mControllerInput->mCenterOfMassVelocity.GetZ()
                             : -mKinematicRootActualVerticalVelocity);
        const float fall = std::max(currentFall, mPlungePeakFall);
        return std::clamp((fall - 80.0f) / 370.0f, 0.0f, 1.0f);
    }

    // Guard-movement fix, cause 4: OPENMW_RAGDOLL_COMBAT_GROUNDING (ragdollcore
    // activebody.hpp CombatGroundingSettings; unset = as before). 11-25
    // review: guards in the leap pose or hanging with legs dangling over
    // kerbs and canal edges (PLAY_METRICS air=0.18, long_flights=3/60 s).
        auto PassiveRagdollEntry::combatGroundingSettings() -> const RagdollCore::CombatGroundingSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::CombatGroundingSettings>([] {
            return RagdollCore::parseCombatGrounding(RagdollCore::tuningText("OPENMW_RAGDOLL_COMBAT_GROUNDING"));
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::combatGroundingApplies() const -> bool
    {
        return combatGroundingSettings().mOn && fightingNpcNow();
    }


    // The soft root's strength, horizontal hold and weight support through
    // ragdollcore rootstrength. The settings are read here; the state is
    // the entry's own, copied in and out.
        auto PassiveRagdollEntry::k2RootStrengthSettings() -> RagdollCore::RootStrengthSettings
    {
        RagdollCore::RootStrengthSettings s;
        s.mGetUpStrength = softRootHitSettings().mGetUpStrength;
        static const auto ramp_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.2f, 1.2f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GETUP_RAMP"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        s.mGetUpRamp = ramp_tuned.get();
        // No snap-back, the righting cap (rootstrength.hpp, mRighting;
        // off). OPENMW_RAGDOLL_RIGHTING_RATE = "deg/s, from deg, floor".
        static const auto righting_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 0.0f, 20.0f, 0.3f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_RIGHTING_RATE", value);
            return value;
        });
        s.mRighting = righting_tuned.get();
        s.mBudget = pgcKnobs()[0];
        static const auto budget_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.15f, 0.3f, 0.45f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_BUDGET"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        s.mBudgetShares = budget_tuned.get();
        static const auto moveVertical_tuned = RagdollCore::tuned<float>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_PGC_MOVE_VERTICAL", 180.0f); });
        s.mMoveVertical = moveVertical_tuned.get();
        static const auto climbHold_tuned = RagdollCore::tuned<float>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_PGC_CLIMB_HOLD", 100.0f); });
        s.mClimbHold = climbHold_tuned.get();
        static const auto tiltHold_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 7.0f, 15.0f, 0.5f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PGC_TILT_HOLD"))
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            return value;
        });
        const auto& tilt = tiltHold_tuned.get();
        s.mTiltHold = { tilt[0], tilt[1], tilt[2] };
        static const auto catchHold_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CATCH_HOLD");
            return text ? std::clamp(static_cast<float>(std::atof(text)), 0.0f, 1.0f) : 1.0f;
        });
        s.mCatchHold = catchHold_tuned.get();
        static const auto landingHold_tuned = RagdollCore::tuned<float>(
            [] { return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_LANDING_HOLD", 1.0f), 0.0f, 1.0f); });
        s.mLandingHold = landingHold_tuned.get();
        s.mLegsLeadShare = legsLeadSettings()[1];
        // R3 Movement (11-25, rootstrength.hpp): the lead's share eased,
        // and the moving budget's catch-up while the pelvis trails.
        static const auto legsLeadEase_tuned = RagdollCore::tuned<float>(
            [] { return std::max(0.0f, weaponDriveSetting("OPENMW_RAGDOLL_LEGS_LEAD_EASE", 0.1f)); });
        s.mLegsLeadEase = legsLeadEase_tuned.get();
        static const auto catchUp_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v = RagdollCore::RootStrengthSettings{}.mCatchUp;
            RagdollCore::tuningList("OPENMW_RAGDOLL_ROOT_CATCH_UP", v);
            return v;
        });
        s.mCatchUp = catchUp_tuned.get();
        s.mRollStrength = dropRollSettings().mStrength;
        s.mSagHold = { unevenSettings()[4], unevenSettings()[5] };
        static const auto calm_tuned = RagdollCore::tuned([] { return RagdollCore::calmHoldSettings().mStrength; });
        s.mCalmStrength = calm_tuned.get();
        return s;
    }

        auto PassiveRagdollEntry::k2RootSupportSettings() -> RagdollCore::RootSupportSettings
    {
        RagdollCore::RootSupportSettings s;
        static const auto airFade_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_AIRFADE");
            return text != nullptr && std::atoi(text) != 0;
        });
        s.mAirFade = airFade_tuned.get();
        static const auto limp_tuned = RagdollCore::tuned<float>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_ROOT_BUDGET_LIMP", 0.0f); });
        s.mLimpBudget = limp_tuned.get();
        static const auto walk_tuned = RagdollCore::tuned<float>([] {
            return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_ROOT_WALK_SUPPORT", 1.0f), 0.0f, 1.0f);
        });
        s.mWalkSupport = walk_tuned.get();
        s.mRollSupport = dropRollSettings().mSupport;
        return s;
    }

        auto PassiveRagdollEntry::rootRollPhase() const -> RagdollCore::RootRollPhase
    {
        switch (mRollPhase)
        {
            case RollPhase::Absorb:
                return RagdollCore::RootRollPhase::Absorb;
            case RollPhase::Roll:
                return RagdollCore::RootRollPhase::Roll;
            case RollPhase::Rise:
                return RagdollCore::RootRollPhase::Rise;
            default:
                return RagdollCore::RootRollPhase::None;
        }
    }

        auto PassiveRagdollEntry::rootStrengthState() const -> RagdollCore::RootStrengthState
    {
        RagdollCore::RootStrengthState s;
        s.mGetUpElapsed = mGetUpElapsed;
        s.mReholdElapsed = mSoftRootReholdElapsed;
        s.mHorizontalBudget = mPgcHorizontalBudget;
        s.mTilt.mTiltTime = mPgcTiltTime;
        s.mTilt.mUprightTime = mPgcUprightTime;
        s.mTilt.mShare = mPgcTiltShare;
        s.mTilt.mHolding = mPgcTiltHolding;
        s.mLastTilt = mRightingLastTilt;
        s.mRighting = mRightingShare;
        s.mLegsLead = mLegsLeadLevel;
        return s;
    }

        void PassiveRagdollEntry::storeRootStrengthState(const RagdollCore::RootStrengthState& s)
    {
        mGetUpElapsed = s.mGetUpElapsed;
        mSoftRootReholdElapsed = s.mReholdElapsed;
        mPgcHorizontalBudget = s.mHorizontalBudget;
        mPgcTiltTime = s.mTilt.mTiltTime;
        mPgcUprightTime = s.mTilt.mUprightTime;
        mPgcTiltShare = s.mTilt.mShare;
        mPgcTiltHolding = s.mTilt.mHolding;
        mRightingLastTilt = s.mLastTilt;
        mRightingShare = s.mRighting;
        mLegsLeadLevel = s.mLegsLead;
    }

        auto PassiveRagdollEntry::rootStrengthInput(bool recoveryOwns, float bodySpeed) const -> RagdollCore::RootStrengthInput
    {
        RagdollCore::RootStrengthInput in;
        in.mHitStrength = mSoftRootStrength;
        in.mRecoveryOwns = recoveryOwns;
        in.mRequestSpeed = pgcRequestSpeed();
        in.mBodySpeed = bodySpeed;
        in.mLandingFloor = mLandingRootFloor;
        in.mAirborne = mJumpAirborne;
        in.mVerticalVelocity = mKinematicRootActualVerticalVelocity;
        in.mTilt.mKnown = mControllerInput.has_value();
        in.mTilt.mTorsoUpDot = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        in.mTilt.mHit = mHitStun.active() || mScopedEpisode;
        in.mTilt.mBodySpeed = bodySpeed;
        in.mTilt.mRequestSpeed = in.mRequestSpeed;
        in.mCatchRecovering = mCatchRecovering;
        in.mLanding = mLandingTime > 0.0f;
        in.mStumble = bearingsStumble();
        // Stage 6: the root's horizontal share goes only while the legs
        // really carry the body (footfall.inl mLegs6Carry; the lead itself
        // stays on).
        in.mLegsLeading = balanceV6Footwork() ? mLegs6Carry : mLegsLeadCapsule;
        in.mTrail = mRootTrail;
        in.mUneven = groundUneven();
        in.mSag = mPelvisSag;
        // BAL3_TUNE flat_sag (fields 43-44): from stage 4 a fighting NPC walking on its own legs
        // gets the lift back as its pelvis sags, flat ground or not (not while a blow's stun or
        // plan runs: relaxing "uneven" for a body just hit raised standing falls, footfall.inl).
        // The player too, in a fight or not (12-15 play: lifted at 0.18 while walking, twice their
        // hips sank to the floor on planted feet, cause=seat_drop). mSag leaves a crouch out.
        if (RagdollCore::balanceV3At(4) && (fightingNpcNow() || getPtr() == MWMechanics::getPlayer())
            && !mHitStun.active() && !mStaggerPosture.active())
        {
            const auto& b3 = mBal3.settings();
            if (b3.mFlatSagFull > b3.mFlatSagFrom)
                in.mFlatSag = { b3.mFlatSagFrom, b3.mFlatSagFull };
        }
        in.mCalm = mCalm.mLevel;
        in.mRoll = rootRollPhase();
        in.mRollPhaseTime = mRollPhaseTime;
        return in;
    }

        auto PassiveRagdollEntry::rootSupportInput() const -> RagdollCore::RootSupportInput
    {
        RagdollCore::RootSupportInput in;
        in.mGroundContact = mSupportEstimate && mSupportEstimate->hasGroundContact();
        in.mFootfall = footfallEnabled();
        in.mPinned = { footfallPinnedAt(0), footfallPinnedAt(1) };
        in.mWound = { limbWound(true, false), limbWound(false, false) };
        in.mRequestSpeed = pgcRequestSpeed();
        in.mAirborne = mJumpAirborne;
        in.mUneven = groundUneven();
        in.mCalm = mCalm.mLevel;
        in.mRoll = rootRollPhase();
        in.mRollPhaseTime = mRollPhaseTime;
        return in;
    }

    // OPENMW_RAGDOLL_K2_ROOT_TRACE: the player's terms every 0.5 s.
        void PassiveRagdollEntry::traceRootStrength(const RagdollCore::RootStrength& r)
    {
        static const auto trace_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_K2_ROOT_TRACE") != nullptr; });
        if (!trace_tuned.get() || getPtr() != MWMechanics::getPlayer() || (mFixedSteps % 30) != 0)
            return;
        Log(Debug::Info) << "RAGDOLL_K2_ROOT strength=" << r.mStrength << " held=" << r.mHeld
                         << " getup_ramp=" << r.mGetUpRamp << " rehold_ramp=" << r.mReholdRamp
                         << " budgeted=" << r.mBudgeted << " moving_vertical=" << r.mMovingVertical
                         << " climbing=" << r.mClimbing << " tilt=" << r.mTiltShare
                         << " horizontal=" << r.mHorizontal << " budget=" << r.mHorizontalBudget
                         << " hold=" << r.mHorizontalHold;
    }


    auto PassiveRagdollEntry::k2FirmRise() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::firmRiseEnabled(); });
        return value_tuned.get();
    }

    // The soft root's topple, rehold and retake through ragdollcore
    // roothold, on the entry's own members copied in and out.
        auto PassiveRagdollEntry::k2RootHoldSettings() -> RagdollCore::RootHoldSettings
    {
        RagdollCore::RootHoldSettings s;
        static const auto brace_tuned = RagdollCore::tuned<float>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_BRACE_REACQUIRE", 1.0f); });
        s.mBraceReacquire = brace_tuned.get();
        static const auto landing_tuned = RagdollCore::tuned<bool>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_GETUP_ENDS_LANDING", 1.0f) > 0.0f; });
        s.mGetUpEndsLanding = landing_tuned.get();
        s.mToppleUpDot = softRootHitSettings().mToppleUpDot;
        static const auto rising_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TOPPLE_RISING");
            return text ? std::atoi(text) != 0 : true;
        });
        s.mToppleRising = rising_tuned.get();
        static const auto rehold_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.7f, 0.5f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TOPPLE_REHOLD"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        s.mRehold = rehold_tuned.get();
        s.mRecoveryClearsToppleClocks = k2FirmRise();
        return s;
    }

        auto PassiveRagdollEntry::rootHoldState() const -> RagdollCore::RootHoldState
    {
        RagdollCore::RootHoldState s;
        s.mReacquireTimer = mKinematicRootReacquireTimer;
        s.mBracedTime = mKinematicRootBracedTime;
        s.mReheld = mSoftRootReheld;
        s.mLandingReleased = mKinematicRootLandingReleased;
        s.mPhysicsOwned = mKinematicRootPhysicsOwned;
        s.mToppleTime = mSoftRootToppleTime;
        s.mToppleLastUp = mSoftRootToppleLastUp;
        s.mTippedFor = mSoftRootTippedFor;
        s.mToppled = mSoftRootToppled;
        s.mToppledStandTime = mSoftRootToppledStandTime;
        s.mFallDecidedTime = mFallDecidedTime;
        return s;
    }

        void PassiveRagdollEntry::storeRootHoldState(const RagdollCore::RootHoldState& s)
    {
        mKinematicRootReacquireTimer = s.mReacquireTimer;
        mKinematicRootBracedTime = s.mBracedTime;
        mSoftRootReheld = s.mReheld;
        mKinematicRootLandingReleased = s.mLandingReleased;
        mKinematicRootPhysicsOwned = s.mPhysicsOwned;
        mSoftRootToppleTime = s.mToppleTime;
        mSoftRootToppleLastUp = s.mToppleLastUp;
        mSoftRootTippedFor = s.mTippedFor;
        mSoftRootToppled = s.mToppled;
        mSoftRootToppledStandTime = s.mToppledStandTime;
        mFallDecidedTime = s.mFallDecidedTime;
    }

    // How upright the playing clip holds the torso while a bow or crossbow is out and nothing has struck the body
    // (the crossbow's reload bends right down over it); 1 otherwise.
        auto PassiveRagdollEntry::askedReloadUpDot() const -> float
    {
        if (!mMotorTargetCaptured || !mTorsoBodyIndex || *mTorsoBodyIndex >= mMotorTargetPose.mBodyTransforms.size()
            || mHitStun.active() || mStaggerPosture.active() || mDying || !rangedWeaponDrawn())
            return 1.0f;
        return (mMotorTargetPose.mBodyTransforms[*mTorsoBodyIndex].mRotation * mTorsoLocalUp).GetZ();
    }

        auto PassiveRagdollEntry::rootHoldInput() const -> RagdollCore::RootHoldInput
    {
        RagdollCore::RootHoldInput in;
        if (mControllerOutput)
            in.mMode = mControllerOutput->mMode;
        in.mKnown = mControllerInput.has_value();
        in.mTorsoUpDot = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        in.mTorsoUpDot = RagdollCore::toppleUpDotPastBend(in.mTorsoUpDot, askedReloadUpDot());
        in.mCenterOfMassSpeed = mControllerInput ? mControllerInput->mCenterOfMassVelocity.Length() : 0.0f;
        in.mRootKinematic = mRagdoll && mRagdoll->isRootKinematic();
        in.mRollOwns = rollOwnsBody() || isPhysicalSwimming() || mSwimBlend > 0.05f;
        // R3 Movement (11-25, ragdollcore roothold.hpp mParalyzed).
        in.mParalyzed = paralyzeStiff();
        in.mReholdAfter = balanceV3ReholdAfter(); // Balance V3 stage 3 (balancev3.inl); 1.5 below it
        return in;
    }


    // The upright holder through ragdollcore uprightholder - the
    // controller's input, and (physicssystem.cpp) what of its output
    // reaches the body.
        auto PassiveRagdollEntry::k2SoftRootUnweight() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_UNWEIGHT");
            return text && std::atoi(text) != 0;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::k2HeldSpineFollow() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HELD_SPINE_FOLLOW");
            return text && std::atoi(text) != 0;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::k2HeldSpineUpright() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HELD_SPINE_UPRIGHT");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        return value_tuned.get();
    }


    // PLAY-01 architecture base. While the kinematic route owns a driven
    // body, the root follows the game actor exactly; every other body
    // stays dynamic and the limbs track the live animation. Any hit, loss
    // of drive or fall releases the root to dynamic motion carrying the
    // actor's velocity so the existing physical controller takes over.
    // The soft root's hold runs in ragdollcore (rootstep.hpp: the retake,
    // the strength, the topple, who owns the body - in their one order).
    // This is the entry's side of it: what each stage measures on this
    // body and what it applies.
        void PassiveRagdollEntry::rootRetakeDecided(const RagdollCore::RootRetake& retake, const RagdollCore::RootHoldState& hold)
    {
        if (retake.mBraceOrRehold)
            Log(Debug::Info) << "RAGDOLL_BRACE_REACQUIRE actor=" << getPtr().getCellRef().getRefId()
                             << " cause=" << (retake.mByRehold ? "rehold" : "braced")
                             << " braced=" << hold.mBracedTime;
        storeRootHoldState(hold);
    }

        void PassiveRagdollEntry::measureRootHitRecovery(RagdollCore::RootHitRecovery& in)
    {
        // Balance comes back after a hit, and a body that has really
        // tipped over while held falls instead of being hauled upright.
        const auto& hit = softRootHitSettings();
        // Low skill recovers slower (user 2026-09-30, skill design: "takes
        // more to recover from a hit"): the rate scales with weapon
        // control (skill, Agility, Luck, fatigue), 1 at full control.
        // OPENMW_RAGDOLL_HIT_RECOVERY_SKILL = share lost at no control.
        static const auto recoverySkill_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HIT_RECOVERY_SKILL", 0.4f); });
        static const auto& recoverySkill = recoverySkill_tuned.get();
        in.mStrength = mSoftRootStrength;
        in.mPerSecond = hit.mHitRecoveryPerSecond;
        in.mWeaponControl = mSwingStats.mControl;
        in.mRecoverySkill = recoverySkill;
    }

    // What the body steps between the hit recovery and the strength, then
    // the strength's terms as they stand.
        void PassiveRagdollEntry::measureRootStrength(const RagdollCore::RootRetake& retake, float duration,
        RagdollCore::RootStrengthInput& in, RagdollCore::RootStrengthState& state)
    {
        const bool recoveryOwns = retake.mRecoveryOwns;
        stepDaze(duration);
        mSoftRootStumbleTime = std::max(0.0f, mSoftRootStumbleTime - duration);
        withholdStumbleWalk();
        static const auto cameraAnchor_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CAMERA_ANCHOR");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& cameraAnchor = cameraAnchor_tuned.get();
        const bool onFeet = cameraAnchor && mRagdoll->isRootKinematic() && !mSoftRootToppled;
        mCameraPhysicalBlend = std::clamp(
            mCameraPhysicalBlend + (onFeet ? -1.0f : 1.0f) * duration / 0.3f, 0.0f, 1.0f);
        const float bodySpeed = mControllerInput
            ? std::hypot(mControllerInput->mCenterOfMassVelocity.GetX(), mControllerInput->mCenterOfMassVelocity.GetY())
            : 0.0f;
        mPgcSinceRecovery = recoveryOwns ? 0.0f : mPgcSinceRecovery + duration;
        {
            // A fall soon after a get-up (bookmark 10: "NPCs ... stumble
            // over and over after getting up").
            const bool falling = mControllerOutput
                && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling;
            if (falling && !mWasFallingForRefall && mPgcSinceRecovery < 3.0f && mHadRecovery)
            {
                Log(Debug::Info) << "RAGDOLL_REFALL actor=" << getPtr().getCellRef().getRefId()
                                 << " since_getup=" << mPgcSinceRecovery << " after_paralysis=" << mRecoveryFromParalysis;
                // K2_NPC_REFALL: the population reads these. Not a get-up
                // from a paralysis (R3 Movement 11-25: the Paralyze case's
                // body was removed as a refalling NPC after its get-up).
                if (!mRecoveryFromParalysis)
                    mRefallSteps.push_back(mFixedSteps);
                if (mRefallSteps.size() > 8)
                    mRefallSteps.erase(mRefallSteps.begin());
            }
            if (recoveryOwns)
                mHadRecovery = true;
            if (paralyzeStiff())
            {
                mRecoveryFromParalysis = true;
                mParalysisGetUpSeen = false;
            }
            else if (mRecoveryFromParalysis)
            {
                // Cleared 3 s after the get-up that followed it.
                if (recoveryOwns)
                    mParalysisGetUpSeen = true;
                else if (mParalysisGetUpSeen && mPgcSinceRecovery >= 3.0f)
                    mRecoveryFromParalysis = false;
            }
            mWasFallingForRefall = falling;
        }
        updateCalm(recoveryOwns, duration);
        state = rootStrengthState();
        in = rootStrengthInput(recoveryOwns, bodySpeed);
    }

        void PassiveRagdollEntry::rootStrengthDecided(const RagdollCore::RootStrength& root, const RagdollCore::RootStrengthState& rootState,
        bool recoveryOwns, float duration)
    {
        storeRootStrengthState(rootState);
        const float rootStrength = root.mStrength;
        mRollLastStrength = rootStrength;
        // STEP-01 S5 trace: what holds a body up after a decided fall.
        static const auto s5Trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STEP01_TRACE") != nullptr; });
        if (s5Trace_tuned.get() && mFallDecidedTime < 2.5f && mControllerInput && mControllerOutput)
        {
            mS5TraceTime += duration;
            if (mS5TraceTime >= 0.1f || mFallDecidedTime < duration * 1.5f)
            {
                mS5TraceTime = 0.0f;
                const auto& v = mControllerInput->mCenterOfMassVelocity;
                Log(Debug::Info) << "RAGDOLL_S5 actor=" << getPtr().getCellRef().getRefId()
                                 << " t=" << mFallDecidedTime << " kin=" << (mRagdoll->isRootKinematic() ? 1 : 0)
                                 << " toppled=" << mSoftRootToppled << " recovery=" << recoveryOwns
                                 << " root=" << rootStrength << " held=" << mSoftRootStrength
                                 << " mode=" << static_cast<int>(mControllerOutput->mMode)
                                 << " up=" << mControllerInput->mTorsoUpDot << " pelvis_up=" << mControllerInput->mPelvisUpDot
                                 << " com_z=" << mSituationCom.GetZ() << " vz=" << v.GetZ()
                                 << " v=" << std::hypot(v.GetX(), v.GetY())
                                 << " feet=" << (mSupportEstimate && mSupportEstimate->mLeftFootSupported) << (mSupportEstimate && mSupportEstimate->mRightFootSupported);
            }
        }
        // Item 4: the stumble catch's root yields while it is down and
        // comes back with its push up (no haul upright): the horizontal
        // hold by its share, the whole strength (weight, tilt) by half of
        // it so the legs and the knee or hand still find a carried body.
        const float catchYield = stumbleCatching() ? std::clamp(mStumbleOut.mRootStrength, 0.0f, 1.0f) : 1.0f;
        float appliedStrength = rootStrength * (1.0f - 0.5f * (1.0f - catchYield));
        const bool swimCarry = isPhysicalSwimming();
        if (swimCarry)
        {
            mSoftRootToppled = false;
            mSoftRootToppleTime = 0.0f;
            mSoftRootTippedFor = 0.0f;
            mKinematicRootLandingReleased = false;
            mKinematicRootPhysicsOwned = false;
            appliedStrength = 1.0f;
        }
        const bool jumpCarry = mJumpAirborne && !recoveryOwns && !mSoftRootToppled && !rollOwnsBody();
        if (jumpCarry)
            appliedStrength = std::max(appliedStrength, 0.9f);
        else if (!swimCarry && fullPhysicalEnabled() && !mSoftRootToppled && !recoveryOwns && !stumbleCatching()
            && !mStaggerGaveUp && mRagdoll->isRootKinematic() && appliedStrength > 0.01f)
        {
            // Keep enough torso upright authority on light/medium blows so
            // fighters take quick catch steps instead of flopping 40 deg sideways.
            appliedStrength = std::max(appliedStrength, 0.35f);
        }
        mRagdoll->setSoftRootStrength(appliedStrength);
        // RXN2_PELVIS_HOLD: the pelvis anchor's torque cap given back by the
        // strength deficit, not while getting up.
        mRagdoll->setSoftAnchorTorqueScale(
            recoveryOwns ? 1.0f : RagdollCore::pelvisHoldScale(pelvisHoldGain(), appliedStrength));
        if (mPelvisHoldAge >= 0.0f && appliedStrength < mPelvisHoldLowest)
        {
            mPelvisHoldLowest = appliedStrength;
            mPelvisHoldLowestAt = mPelvisHoldAge;
        }
        float rootHorizontal = root.mHorizontal * catchYield;
        // While actively jumping in mid-air or swimming buoyantly in water, keep
        // full horizontal carry so the body tracks the capsule cleanly.
        if (jumpCarry || swimCarry)
            rootHorizontal = 1.0f;
        // A shove must be able to carry the body off its feet's spot, or no step, stagger or
        // catch is ever needed: at its whole strength this hold takes the push away in one
        // or two steps (its damping's time constant is 13 ms). While a recovery runs the hold
        // yields by how much faster the body moves than it asked to, and returns as it slows.
        // OPENMW_RAGDOLL_SHOVE_CARRY = "share left, from u/s, full u/s" (1 = off, the default).
        // In game, 2026-12-15, a standing body pushed by 5000 / 10000: off 3 / 7 u; "0.05,10,40"
        // 14 / 32 u and pulled part of the way back; "0,5,25" 35 / 71 u in up to 7 steps, no fall.
        // With the last a kick carries its target ~105 u: weaken the kick before turning it on.
        static const auto shoveCarry_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 1.0f, 5.0f, 25.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHOVE_CARRY"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        const auto& shoveCarry = shoveCarry_tuned.get();
        if (mScopedEpisode && (mScopedTime < 0.70f || mBal3Reaction.running()) && shoveCarry[0] < 1.0f
            && mControllerInput && !recoveryOwns && !jumpCarry && !swimCarry)
        {
            JPH::Vec3 surplus = mControllerInput->mCenterOfMassVelocity - gaitCommandVelocity();
            surplus.SetZ(0.0f);
            const float u = std::clamp(
                (surplus.Length() - shoveCarry[1]) / std::max(1.0f, shoveCarry[2] - shoveCarry[1]), 0.0f, 1.0f);
            rootHorizontal *= 1.0f - (1.0f - std::max(0.0f, shoveCarry[0])) * u * u * (3.0f - 2.0f * u);
        }
        traceRootStrength(root);
        mRagdoll->setSoftRootHorizontalScale(rootHorizontal);
        mRootHorizontalApplied = rootHorizontal;
        // K2_ROOT_FIELD (roottarget.hpp): at a run the root's pull acts
        // on the whole body by mass, not on the hips.
        {
            static const auto field_tuned
                = RagdollCore::tuned([] { return RagdollCore::rootFieldSettings(); });
            const float asked
                = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            mRagdoll->setSoftRootFieldShare(RagdollCore::rootFieldShare(field_tuned.get(), asked));
        }
        // The stiff pelvis anchor (60 Hz, for the running torso) snapped
        // the lying pelvis to the get-up clip: legs flung up and the body
        // flipped at the start (look knockdown 2026-09-28); at 25 Hz it
        // rolled onto hands and knees as before.
        // OPENMW_RAGDOLL_GETUP_ANCHOR = anchor Hz cap while getting up.
        // Start gentle (13 Hz) while hands and knees push off the floor,
        // then ramp toward 20 Hz once the torso rises past ~45 deg so heavy
        // NPCs always finish standing cleanly instead of refalling at BlendBack.
        static const auto getUpAnchor_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GETUP_ANCHOR");
            return text ? static_cast<float>(std::atof(text)) : 13.0f;
        });
        static const auto& getUpAnchor = getUpAnchor_tuned.get();
        float activeGetUpAnchor = getUpAnchor;
        if (recoveryOwns && mControllerInput && getUpAnchor > 0.0f)
        {
            const float riseBlend = std::clamp((mControllerInput->mTorsoUpDot - 0.55f) / 0.35f, 0.0f, 1.0f);
            activeGetUpAnchor = getUpAnchor + (std::max(getUpAnchor, 20.0f) - getUpAnchor) * riseBlend;
        }
        mRagdoll->setSoftAnchorFrequencyCap(recoveryOwns ? activeGetUpAnchor : 0.0f);
    }

        void PassiveRagdollEntry::rootToppleDecided(const RagdollCore::ToppleEvents& events, const RagdollCore::RootHoldState& topple)
    {
        storeRootHoldState(topple);
        if (events.mToppled)
            Log(Debug::Info) << "RAGDOLL_TOPPLE actor=" << getPtr().getCellRef().getRefId() << " mode="
                             << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                             << " up=" << mControllerInput->mTorsoUpDot << " asked_up=" << askedReloadUpDot();
        if (events.mReheld)
        {
            mSoftRootReholdElapsed = 0.0f;
            Log(Debug::Info) << "RAGDOLL_TOPPLE_REHOLD actor=" << getPtr().getCellRef().getRefId()
                             << " up=" << mControllerInput->mTorsoUpDot;
        }
    }

    // A powered, living body whose controller has not spoken (play 11-25
    // 08:54: Vodunius Nuccius lay limp for a minute while his AI walked
    // the capsule 740 u away; one build in about ninety began so, with
    // RAGDOLL_BUILD_WATCH mode=-1 and the root given to the physics at
    // its second step). OPENMW_RAGDOLL_CONTROLLER_SILENT =
    // "log steps, rebuild steps, rebuilds at most" (10, 30, 3; 0 = as
    // before): after the first, one RAGDOLL_CONTROLLER_SILENT line says
    // which way out the observation took; after the second the body is
    // built again (physicssystem), at most that many times an actor.
    // A fourth field is for trying this out: each body's axes fail that
    // many times before they may succeed (0 in play).
        auto PassiveRagdollEntry::controllerSilentSettings() -> const std::array<float, 4>&
    {
        static const auto settings_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 10.0f, 30.0f, 3.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTROLLER_SILENT"))
            {
                value = { 0.0f, 0.0f, 0.0f, 0.0f };
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            }
            return value;
        });
        return settings_tuned.get();
    }

    // Only a powered body is held stiff: one unpowered meanwhile (a test
    // disabling it, a failed control) is not driven by a stale state.
        auto PassiveRagdollEntry::paralyzeStiff() const -> bool
    { return mPowered && mParalyzeState.mStiff; }

        void PassiveRagdollEntry::stepParalyze(float dt)
    {
        static const auto settings_tuned
            = RagdollCore::tuned([] { return RagdollCore::paralyzeStiffSettings(); });
        const auto& settings = settings_tuned.get();
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        RagdollCore::ParalyzeStiffInput in;
        in.mParalyzed = stats.isParalyzed();
        in.mPowered = mPowered && mRagdoll != nullptr;
        in.mDying = stats.isDead() || mDying;
        const auto step = RagdollCore::stepParalyzeStiff(in, settings, mParalyzeState, dt);
        if (step.mBegan)
        {
            mParalyzePose = mCurrentPhysicsPoseCaptured ? mCurrentPhysicsPose : mMotorTargetPose;
            mParalyzePushPending = settings.mPush > 0.0f;
            const JPH::Vec3 v = mControllerInput ? mControllerInput->mCenterOfMassVelocity : JPH::Vec3::sZero();
            const JPH::Vec3 along = RagdollCore::paralyzePush(reactionForward(), v, 1.0f);
            decideFall("paralyze", { along.GetX(), along.GetY() });
            Log(Debug::Info) << "RAGDOLL_PARALYZE_STIFF begin actor=" << ptr.getCellRef().getRefId()
                             << " pose=" << mCurrentPhysicsPoseCaptured << " push=" << settings.mPush;
        }
        if (step.mEnded)
        {
            refreshBodyLifecycle(0.0f);
            Log(Debug::Info) << "RAGDOLL_PARALYZE_STIFF end actor=" << ptr.getCellRef().getRefId()
                             << " t=" << mParalyzeState.mTime << " dead=" << in.mDying << " mode="
                             << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1);
        }
        // A fall kept decided while it lasts: no rehold of the root, no
        // knockdown, no unheld topple on top. Paralyzed mid get-up: the
        // get-up clip would hold the root (a recovery owns it whatever
        // the topple says), so the recovery is interrupted into a fall.
        if (step.mStiff)
        {
            mFallDecidedTime = 0.0f;
            if (mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack))
                mRecoveryInterrupted = true;
        }
    }

        void PassiveRagdollEntry::stepLifecycleWatch(float dt)
    {
        using Mode = RagdollCore::ActiveControllerMode;
        const bool kinematic = mRagdoll && mRagdoll->isRootKinematic();
        std::optional<Mode> mode;
        if (mControllerOutput)
            mode = mControllerOutput->mMode;
        const float up = mControllerInput ? mControllerInput->mTorsoUpDot : 1.0f;
        // RAGDOLL_BUILD_WATCH (R3 Movement, 11-25): a fresh body's first
        // ten steps, one line each - Research (combatfixes.md) reads a
        // fresh body as unheld for its first 0.3-0.5 s (CALM why=falling
        // 17 ms after every dummy build): a blow at 31 ms or a paralysis at
        // 82 ms landed in it. OPENMW_RAGDOLL_BUILD_WATCH_LOG = steps (0 = off).
        {
            static const auto steps_tuned = RagdollCore::tuned<float>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_BUILD_WATCH_LOG", 10.0f); });
            if ((verboseTelemetryEnabled() || !mode) && static_cast<float>(mBuildWatchSteps) < steps_tuned.get())
            {
                ++mBuildWatchSteps;
                Log(Debug::Info) << "RAGDOLL_BUILD_WATCH actor=" << getPtr().getCellRef().getRefId()
                                 << " step=" << mBuildWatchSteps
                                 << " mode=" << (mode ? static_cast<int>(*mode) : -1) << " kinematic=" << kinematic
                                 << " physics_owned=" << mKinematicRootPhysicsOwned
                                 << " reacquire=" << mKinematicRootReacquireTimer << " toppled=" << mSoftRootToppled
                                 << " strength=" << mSoftRootStrength << " up=" << up
                                 << " route=" << mPowered;
            }
        }
        // RAGDOLL_CONTROLLER_SILENT (see controllerSilentSettings).
        if (const auto& silent = controllerSilentSettings(); silent[0] > 0.0f)
        {
            if (mode || !mPowered || mDying)
            {
                if (mode && static_cast<float>(mControllerSilentSteps) >= silent[0])
                    Log(Debug::Info) << "RAGDOLL_CONTROLLER_SILENT end actor=" << getPtr().getCellRef().getRefId()
                                     << " steps=" << mControllerSilentSteps;
                mControllerSilentSteps = 0;
            }
            else
            {
                ++mControllerSilentSteps;
                if (mControllerSilentSteps == static_cast<int>(silent[0]))
                    Log(Debug::Info) << "RAGDOLL_CONTROLLER_SILENT actor=" << getPtr().getCellRef().getRefId()
                                     << " steps=" << mControllerSilentSteps
                                     << " why=" << (mObservationExit ? mObservationExit : "ran")
                                     << " axes=" << mControllerObservationInitialized
                                     << " pelvis_up=" << mPelvisLocalUp.Length()
                                     << " torso_up=" << mTorsoLocalUp.Length()
                                     << " pelvis_forward=" << mPelvisLocalForward.Length()
                                     << " torso_forward=" << mTorsoLocalForward.Length()
                                     << " support=" << static_cast<bool>(mSupportEstimate) << " kinematic=" << kinematic
                                     << " physics_owned=" << mKinematicRootPhysicsOwned;
                if (silent[1] > 0.0f && mControllerSilentSteps == static_cast<int>(silent[1]))
                    mControllerSilentRebuild = true;
            }
        }
        if (mRebuildWatch > 0.0f)
        {
            mRebuildAge += dt;
            const char* what = !kinematic ? "root"
                : !mode                    ? "no_mode"
                : (*mode != Mode::Standing && *mode != Mode::Bracing) ? "mode"
                : up < 0.7f                ? "tilt"
                : mRebuildAge >= mRebuildWatch ? "quiet"
                                           : nullptr;
            if (what)
            {
                Log(Debug::Info) << "RAGDOLL_REBUILD_WATCH actor=" << getPtr().getCellRef().getRefId()
                                 << " what=" << what << " t=" << mRebuildAge << " kin=" << kinematic
                                 << " mode=" << (mode ? static_cast<int>(*mode) : -1) << " up=" << up
                                 << " physics_owned=" << mKinematicRootPhysicsOwned
                                 << " landing=" << mKinematicRootLandingReleased << " toppled=" << mSoftRootToppled
                                 << " strength=" << mSoftRootStrength << " interrupted=" << mLocomotionInterrupted
                                 << " speed="
                                 << (mControllerInput ? mControllerInput->mCenterOfMassVelocity.Length() : -1.0f)
                                 << " height=" << mPelvisHeightOutput.mTargetHeight.value_or(-1.0f);
                mRebuildWatch = 0.0f;
            }
        }
        static const auto settings_tuned
            = RagdollCore::tuned([] { return RagdollCore::unheldToppleSettings(); });
        RagdollCore::UnheldToppleInput in;
        in.mPowered = mPowered;
        in.mRootKinematic = kinematic;
        in.mMode = mode;
        in.mKnown = mControllerInput.has_value();
        in.mTorsoUpDot = up;
        in.mSinceFallDecided = mFallDecidedTime;
        in.mRecoveryOwns = mode && (*mode == Mode::GettingUp || *mode == Mode::BlendBack);
        // stumble catch: skip (it lowers the topple line on purpose).
        in.mRollOwns = rollOwnsBody() || stumbleCatching();
        in.mDying = mDying;
        in.mAirborne = mJumpAirborne || (mSituationKnown && mSituation.mAirborne);
        if (RagdollCore::stepUnheldTopple(in, settings_tuned.get(), mUnheldTippedFor, dt)
            && (!mLegsLeading || up < 0.28f || mUnheldTippedFor >= 0.30f))
        {
            const JPH::Vec3 v = mControllerInput->mCenterOfMassVelocity;
            decideFall("unheld", { v.GetX(), v.GetY() });
        }
    }

    struct RootPort final : RagdollCore::RootStepPort
    {
        explicit RootPort(PassiveRagdollEntry& entry)
            : mEntry(entry)
        {
        }
        void measureHold(RagdollCore::RootHoldInput& in, RagdollCore::RootHoldState& state) override
        {
            state = mEntry.rootHoldState();
            in = mEntry.rootHoldInput();
        }
        void retakeDecided(const RagdollCore::RootRetake& retake, const RagdollCore::RootHoldState& state) override
        {
            mEntry.rootRetakeDecided(retake, state);
        }
        // A hit keeps the root animation-owned: the feet keep adjusting
        // and PGC decides a fall (no hit band releases the root).
        bool interrupted() override { return mEntry.mLocomotionInterrupted && !mEntry.mHitStun.active(); }
        bool softRoot() override { return mEntry.mRagdoll && mEntry.mRagdoll->getSoftRoot().mEnabled; }
        void measureHitRecovery(RagdollCore::RootHitRecovery& in) override { mEntry.measureRootHitRecovery(in); }
        void hitRecovered(float strength) override { mEntry.mSoftRootStrength = strength; }
        void measureStrength(const RagdollCore::RootRetake& retake, float dt, RagdollCore::RootStrengthInput& in,
            RagdollCore::RootStrengthState& state) override
        {
            mEntry.measureRootStrength(retake, dt, in, state);
        }
        void strengthDecided(const RagdollCore::RootStrength& strength, const RagdollCore::RootStrengthState& state,
            const RagdollCore::RootRetake& retake, float dt) override
        {
            mEntry.rootStrengthDecided(strength, state, retake.mRecoveryOwns, dt);
        }
        void toppleDecided(const RagdollCore::ToppleEvents& events, const RagdollCore::RootHoldState& state) override
        {
            mEntry.rootToppleDecided(events, state);
        }

        PassiveRagdollEntry& mEntry;
    };

    // ---- Where the held root goes (ragdollcore rootstep.hpp, stepRootTarget) ----
    // The rules' settings, each from its own tunable (roottarget.hpp says
    // what each rule is for).
        auto PassiveRagdollEntry::rootTargetSettings() -> RagdollCore::RootTargetSettings
    {
        RagdollCore::RootTargetSettings settings;
        // OPENMW_RAGDOLL_SUPPORT_DROP_RECOVER = units/s (0 = never).
        static const auto supportDropRecover_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_SUPPORT_DROP_RECOVER", 20.0f); });
        settings.mSupportDrop.mRecover = supportDropRecover_tuned.get();
        settings.mRecoil.mStiffness = sKinematicRootReactionStiffness;
        settings.mRecoil.mDamping = sKinematicRootReactionDamping;
        // OPENMW_RAGDOLL_ROOT_RISE_RATE units/s (0 = off).
        static const auto riseRate_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ROOT_RISE_RATE");
            return text ? static_cast<float>(std::atof(text)) : 90.0f;
        });
        settings.mRiseRate = riseRate_tuned.get();
        // OPENMW_RAGDOLL_RUN_BOB = "keep, sink, speed u/s" (1,0 = off).
        const auto& bob = runBobSettings();
        settings.mBob = { bob[0], bob[1], bob[2] };
        settings.mSupport = k2RootSupportSettings();
        // OPENMW_RAGDOLL_SOFT_ROOT_SWING_UNROUTE = lift in units (0 = off).
        static const auto swingUnrouteLift_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_SWING_UNROUTE");
            return text ? static_cast<float>(std::atof(text)) : 0.0f;
        });
        settings.mRoute.mSwingLift = swingUnrouteLift_tuned.get();
        // On by default since 2026-09-30 (push stand 2000-4000, 2 runs:
        // double-support slide 40-49 -> 33-44, a few more steps; walking
        // 173-239 -> 135-215; sentinel pass).
        // OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_UNROUTE=0 = off.
        static const auto footfallUnroute_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_UNROUTE");
            return !(text != nullptr && std::atoi(text) == 0);
        });
        settings.mRoute.mFootfallStanding = footfallUnroute_tuned.get();
        // Moving, Footfall's swinging foot takes no weight (roottarget.hpp).
        // OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_SWING_UNROUTE=0 = off.
        static const auto footfallSwingUnroute_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_SWING_UNROUTE");
            return !(text != nullptr && std::atoi(text) == 0);
        });
        settings.mRoute.mFootfallMoving = footfallSwingUnroute_tuned.get();
        // The cause of the late lift is not established (stance grounding
        // and phase lag are the other candidates): an experiment arm.
        // OPENMW_RAGDOLL_SOFT_ROOT_LIFT_UNROUTE="lift,rise,hold" (lift in
        // units, 0 = off; rise u/s, default 40; hold s, default 0.08).
        static const auto liftUnroute_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 0.0f, 40.0f, 0.08f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SOFT_ROOT_LIFT_UNROUTE"))
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            return value;
        });
        const auto& liftUnroute = liftUnroute_tuned.get();
        settings.mRoute.mLift = liftUnroute[0];
        settings.mRoute.mLiftRise = liftUnroute[1];
        settings.mRoute.mLiftHold = liftUnroute[2];
        const auto& yield = softRootYieldSettings();
        settings.mYieldDeadZone = yield.mDeadZone;
        settings.mYieldGain = yield.mGain;
        settings.mYieldMaximumSpeed = yield.mMaximumSpeed;
        settings.mInertia = softRootInertiaSettings();
        // OPENMW_RAGDOLL_STOP_ABSORB = most units absorbed (0 = off).
        static const auto stopAbsorb_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STOP_ABSORB", 12.0f); });
        settings.mStop.mAbsorb = stopAbsorb_tuned.get();
        // With the carry the absorb takes up to the carry's limit and the
        // capsule then takes it (synchronizePoweredRoot).
        settings.mStop.mCarry = stopCarryUnits();
        // OPENMW_RAGDOLL_STOP_CAMERA = rate (1/s; 0 = off).
        static const auto cameraRate_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STOP_CAMERA", 18.0f); });
        settings.mStop.mCameraRate = cameraRate_tuned.get();
        return settings;
    }

    // OPENMW_RAGDOLL_ROOT_TRACE: the player's root target, 4000 rows.
        void PassiveRagdollEntry::traceRootTarget([[maybe_unused]] JPH::RVec3Arg actorPosition, [[maybe_unused]] JPH::Vec3Arg localOffset,
        [[maybe_unused]] JPH::RVec3Arg groundedTarget)
    {
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto traceRoot_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ROOT_TRACE") != nullptr; });
        static const auto& traceRoot = traceRoot_tuned.get();
        static unsigned rootRows = 0;
        if (traceRoot && getPtr() == MWMechanics::getPlayer() && rootRows < 4000)
        {
            ++rootRows;
            Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_ROOT actor_z=" << actorPosition.GetZ()
                             << " local_z=" << localOffset.GetZ()
                             << " drop=" << mKinematicRootSupportDrop << " crouch=" << mJumpCrouch
                             << " reaction_z=" << mKinematicRootReactionOffset.GetZ()
                             << " target_z=" << groundedTarget.GetZ()
                             << " ground=" << MWBase::Environment::get().getWorld()->isOnGround(getPtr());
        }
#endif
    }

    // The soft root's jump window, the ledge landing, the body launch and
    // the touchdown (stepRootTarget's stage 6).
        void PassiveRagdollEntry::stepRootJump(float duration)
    {
        // For the jump window the body rides with the capsule: with
        // weight routed through the feet it rose 10 units of the
        // capsule's 38 (see PassiveRagdoll::setSoftRootJump).
        // OPENMW_RAGDOLL_JUMP_CAP = upward cap multiplier (0 = off).
        static const auto jumpCap_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_JUMP_CAP");
            return text ? static_cast<float>(std::atof(text)) : 2.0f;
        });
        static const auto& jumpCap = jumpCap_tuned.get();
        mSoftRootJumpWindow = std::max(0.0f, mSoftRootJumpWindow - duration);
        mJumpCommanded = std::max(0.0f, mJumpCommanded - duration);
        // A jump off a ledge flies longer than the window (JUMP-01: 1.2 s
        // against 0.8): while still airborne the window stays open, and
        // it closes 0.15 s after touchdown, so the body rides the
        // capsule through the landing instead of dropping onto folded
        // legs. OPENMW_RAGDOLL_JUMP_SUSTAIN=0 = the fixed window.
        static const auto jumpSustain_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_JUMP_SUSTAIN", 1.0f) > 0.0f; });
        static const auto& jumpSustain = jumpSustain_tuned.get();
        // Ledge landings (10-09 PGC matrix: walking or running off a
        // ledge fell 2-3 of 3 - stairs drop off, the armed Balmora
        // downhill course - while jumps off the same ledge were caught):
        // only a jump opened the landing path (ride the capsule while
        // airborne, the landing absorb and run-out steps). A body
        // airborne this long without jumping takes the same path.
        // OPENMW_RAGDOLL_LEDGE_LANDING = seconds airborne (0 = off).
        static const auto ledgeLanding_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_LEDGE_LANDING", 0.0f); });
        static const auto& ledgeLanding = ledgeLanding_tuned.get();
        if (ledgeLanding > 0.0f && !mJumpAirborne)
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool grounded = world->isOnGround(getPtr()) || world->isSwimming(getPtr()) || world->isFlying(getPtr());
            mLedgeAirTime = grounded ? 0.0f : mLedgeAirTime + duration;
            // Really dropping (10-10 candidate run: stair climbs are
            // airborne 0.15 s between steps and landed at 0-10 u/s,
            // and the landing path broke the climb - JUMP-01 low 0/3
            // -> 2/3 falls): the capsule falls faster than 100 u/s.
            // COMBAT_GROUNDING: a fighting NPC's drop counts only from
            // its ledge time and speed (kerbs, canal edges and steps no
            // longer start the leap pose); everyone else as before.
            const bool combat = combatGroundingApplies();
            // Prevent bumpy-hill running micro-hops (impact ~ 0-120 u/s),
            // downhill stair skips, and high-speed hill-crest skims from
            // falsely arming ledge drops and interrupting the running gait
            // into mid-air leap pose while preserving real cliff drops.
            const float horizSpeed
                = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
            bool stairFloorClose = false;
            bool slopeFloorVisible = false;
            if (!grounded && !combat && mSurfaceQuery)
            {
                const osg::Vec3f actorPos = getPtr().getRefData().getPosition().asVec3();
                const float closeLimit = 56.0f + std::clamp((horizSpeed - 360.0f) * 0.055f, 0.0f, 84.0f);
                const auto nearBelow = mSurfaceQuery(
                    JPH::RVec3(actorPos.x(), actorPos.y(), actorPos.z() + 18.0), -JPH::Vec3::sAxisZ(),
                    std::max(140.0f, closeLimit));
                if (nearBelow && nearBelow->second.GetZ() >= 0.60f)
                {
                    const float dropBelow = static_cast<float>((actorPos.z() + 18.0) - nearBelow->first.GetZ());
                    slopeFloorVisible = dropBelow <= std::max(140.0f, closeLimit);
                    if (dropBelow <= closeLimit
                        && (mKinematicRootActualVerticalVelocity > -280.0f || horizSpeed > 420.0f))
                        stairFloorClose = true;
                }
            }
            const float slopeDropAllowance
                = slopeFloorVisible ? std::clamp((horizSpeed - 360.0f) * 0.48f, 0.0f, 1200.0f) : 0.0f;
            const bool realLedgeDropSpeed = combat
                || (!stairFloorClose && mKinematicRootActualVerticalVelocity < -(175.0f + slopeDropAllowance));
            if (realLedgeDropSpeed
                && RagdollCore::ledgeDropCounts(mLedgeAirTime, mKinematicRootActualVerticalVelocity, ledgeLanding,
                    combat, combatGroundingSettings()))
            {
                mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.15f);
                mJumpAirborne = true;
                mLedgeDropCombat = combat;
                ++mLedgeDrops;
            }
        }
        if (jumpSustain && mSoftRootJumpWindow > 0.0f && !rollOwnsBody())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            if (!world->isOnGround(getPtr()) && !world->isSwimming(getPtr()) && !world->isFlying(getPtr()))
            {
                mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.15f);
                mJumpAirborne = true;
                // A commanded jump keeps its travel for the whole
                // flight: after 1.2 s the capsule followed the body
                // (BODY_LEADS air) and a 8 s Icarian Flight jump's
                // forward travel stopped 2 s in (user 11-01).
                // OPENMW_RAGDOLL_JUMP_TRAVEL_SUSTAIN=0 = 1.2 s.
                static const auto travelSustain_tuned = RagdollCore::tuned<bool>(
                    [] { return weaponDriveSetting("OPENMW_RAGDOLL_JUMP_TRAVEL_SUSTAIN", 1.0f) > 0.0f; });
                if (travelSustain_tuned.get() && mJumpCommanded > 0.0f)
                    mJumpCommanded = std::max(mJumpCommanded, 0.15f);
            }
        }
        // Body launch: the soft root lifts the body after the capsule
        // at a capped force and, past 2000 u/s, read the capsule's
        // motion as a teleport (no velocity feed-forward), so a fast
        // launch left the body behind and then flung it past the
        // capsule (Icarian Flight, 11-01 recording: capsule peak 4750
        // units up, torso 10000). The launch's speed beyond this goes
        // straight into the body, and while jumping the teleport
        // reading starts at 20000 u/s. OPENMW_RAGDOLL_JUMP_BODY_LAUNCH
        // = u/s the soft root still lifts (0 = off).
        static const auto bodyLaunch_tuned
            = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_JUMP_BODY_LAUNCH", 600.0f); });
        const float bodyLaunch = bodyLaunch_tuned.get();
        mJumpLaunchHold = std::max(0.0f, mJumpLaunchHold - duration);
        if (mJumpLaunch)
        {
            const JPH::Vec3 launch = *mJumpLaunch;
            mJumpLaunch.reset();
            const float speed = launch.Length();
            if (bodyLaunch > 0.0f && speed > bodyLaunch && mJumpLaunchHold <= 0.0f && !rollOwnsBody())
            {
                const JPH::Vec3 added = launch * (1.0f - bodyLaunch / speed);
                mRagdoll->addLinearVelocity(added);
                mJumpLaunchHold = 0.5f;
                Log(Debug::Info) << "RAGDOLL_JUMP_LAUNCH actor=" << getPtr().getCellRef().getRefId()
                                 << " speed=" << speed << " body_added=" << added.Length();
            }
        }
        mLandingTime = std::max(0.0f, mLandingTime - duration);
        mPlungeStrikeTimer = std::max(0.0f, mPlungeStrikeTimer - duration);
        mPlungeRecentLandTimer = std::max(0.0f, mPlungeRecentLandTimer - duration);
        if (mJumpAirborne)
        {
            if (mAirborneHealthSnapshot < 0.0f && !getPtr().isEmpty() && getPtr().getClass().isActor())
                mAirborneHealthSnapshot
                    = getPtr().getClass().getCreatureStats(getPtr()).getHealth().getCurrent();
            const float fallNow = std::max(0.0f,
                mControllerInput ? -mControllerInput->mCenterOfMassVelocity.GetZ()
                                 : -mKinematicRootActualVerticalVelocity);
            mPlungePeakFall = std::max(mPlungePeakFall, fallNow);
            if (mPlayerStrikeActive || mSwing.mSwinging)
                mPlungeStrikeTimer = std::max(mPlungeStrikeTimer, 0.65f);
        }
        else if (mPlungeRecentLandTimer <= 0.0f)
        {
            mPlungePeakFall = 0.0f;
            mAirborneHealthSnapshot = -1.0f;
        }
        if (mJumpAirborne && MWBase::Environment::get().getWorld()->isOnGround(getPtr()))
        {
            mJumpAirborne = false;
            mLandingImpactSpeed = std::max(0.0f,
                mControllerInput ? -mControllerInput->mCenterOfMassVelocity.GetZ()
                                 : -mKinematicRootActualVerticalVelocity);
            const float peakFall = std::max(mLandingImpactSpeed, mPlungePeakFall);
            const bool plungeLanding = mPlungeStrikeTimer > 0.0f || mPlayerStrikeActive || mSwing.mSwinging;
            if (peakFall >= 120.0f)
            {
                mPlungePeakFall = peakFall;
                mPlungeRecentLandTimer = 0.32f;
            }
            // Align PGC hard-landing arming with vanilla Morrowind knockdown
            // thresholds so survivable vanilla jumps stay composed on the feet.
            const float vanillaKo = vanillaKnockdownLandingSpeed();
            const float fallThreshold = plungeLanding ? std::max(560.0f, vanillaKo * 0.90f)
                                                      : std::max(520.0f, vanillaKo * 0.85f);
            mLandingTouchdown = mLandingImpactSpeed >= fallThreshold;
            mLandingTime = mLandingImpactSpeed >= fallThreshold ? 0.6f : 0.25f;
            Log(Debug::Info) << "RAGDOLL_JUMP_LANDED actor=" << getPtr().getCellRef().getRefId()
                             << " impact=" << mLandingImpactSpeed << " ledge=" << (mLedgeAirTime > 0.0f)
                             << " plunge=" << plungeLanding
                             << " margin=" << (mSituationKnown ? mSituation.mCaptureMargin : 0.0f);
            onSmartTouchdown(mLandingImpactSpeed);
            if (mPowered && !mDying && peakFall >= 680.0f)
            {
                const bool standRoll = rollOwnsBody() && !mRollToBack;
                mPendingFallImpact
                    = PendingFallImpact{ peakFall, mAirborneHealthSnapshot, standRoll, mFixedSteps };
            }
            mAirborneHealthSnapshot = -1.0f;
            if (plungeLanding && mLandingImpactSpeed >= 180.0f && !rollOwnsBody())
            {
                mLandingCrouchPeak = std::max(mLandingCrouchPeak, std::clamp(mLandingImpactSpeed * 0.045f, 10.0f, 22.0f));
                mLandingCrouchAge = 0.0f;
            }
            if (rollOwnsBody())
                mLandingTouchdown = false;
            mLedgeAirTime = 0.0f;
        }
        mRagdoll->setSoftRootJump(jumpCap > 0.0f && mSoftRootJumpWindow > 0.0f && !rollOwnsBody(), jumpCap,
            bodyLaunch > 0.0f ? 20000.0f : 2000.0f);
        // COMBAT_GROUNDING: while a fighting NPC's capsule stands on the
        // ground with no foot grounded, the air catch waits and the feet
        // reach down (applyFootGrounding) instead of the body hanging.
        {
            const auto& grounding = combatGroundingSettings();
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool standing = grounding.mOn && !mJumpAirborne && mSoftRootJumpWindow <= 0.0f
                && combatGroundingApplies() && world->isOnGround(getPtr());
            const bool noFoot = mSupportEstimate && !mSupportEstimate->mLeftFootSupported
                && !mSupportEstimate->mRightFootSupported;
            mGroundReachTime = standing && noFoot ? mGroundReachTime + duration : 0.0f;
            mRagdoll->setSoftRootAirCatchHold(standing ? grounding.mAirCatchHold : 0.0f);
        }
    }

    struct TargetPort final : RagdollCore::RootTargetPort
    {
        PassiveRagdollEntry& mEntry;
        const JPH::RVec3 mActor;
        const JPH::Quat mActorRotation;
        const JPH::PhysicsSystem& mPhysics;
        const float mDuration;
        // Hips share the chest's turn and the weight goes into big swings
        // (alpha 0.4 item 2, user 2026-09-30: "spread the turn over hips,
        // spine and chest ... step in and shift weight on big swings").
        float mHipTurn = 0.0f;
        JPH::Vec3 mSwingShift = JPH::Vec3::sZero();

        TargetPort(PassiveRagdollEntry& entry, JPH::RVec3Arg actor, JPH::QuatArg actorRotation,
            const JPH::PhysicsSystem& physics, float duration)
            : mEntry(entry)
            , mActor(actor)
            , mActorRotation(actorRotation)
            , mPhysics(physics)
            , mDuration(duration)
        {
        }

        void measureGround(RagdollCore::RootGroundInput& in, float& drop) override
        {
            in.mSupported = mEntry.mSupportEstimate
                && (mEntry.mSupportEstimate->mLeftFootSupported || mEntry.mSupportEstimate->mRightFootSupported);
            in.mStill = mEntry.mRawTargetHorizontalVelocity.Length() < 1.0f;
            in.mOnGround = MWBase::Environment::get().getWorld()->isOnGround(mEntry.getPtr());
            drop = mEntry.mKinematicRootSupportDrop;
        }
        void supportDropDecided(float drop) override { mEntry.mKinematicRootSupportDrop = drop; }
        void measureRecoil(RagdollCore::RootRecoilState& state) override
        {
            state.mOffset = mEntry.mKinematicRootReactionOffset;
            state.mVelocity = mEntry.mKinematicRootReactionVelocity;
        }
        void recoilDecided(const RagdollCore::RootRecoilState& state) override
        {
            mEntry.mKinematicRootReactionOffset = state.mOffset;
            mEntry.mKinematicRootReactionVelocity = state.mVelocity;
        }
        void measureOffset(RagdollCore::RootOffsetInput& in, std::optional<float>& rise,
            RagdollCore::RunBobState& bob) override
        {
            mEntry.mKinematicRootFollowedRotation = mActorRotation;
            in.mOffset = mActorRotation * *mEntry.mKinematicRootLocalOffset;
            in.mRequest = JPH::Vec3(
                mEntry.mRawTargetHorizontalVelocity.GetX(), mEntry.mRawTargetHorizontalVelocity.GetY(), 0.0f);
            in.mFootfall = PassiveRagdollEntry::footfallEnabled();
            rise = mEntry.mKinematicRootLocalRise;
            bob = RagdollCore::RunBobState{ mEntry.mRunBobMean, mEntry.mRunBobShare, mEntry.mRunBobHeading,
                mEntry.mRunBobTurnRate };
        }
        void offsetDecided(JPH::Vec3Arg, const std::optional<float>& rise, const RagdollCore::RunBobState& bob) override
        {
            mEntry.mKinematicRootLocalRise = rise;
            mEntry.mRunBobMean = bob.mMean;
            mEntry.mRunBobShare = bob.mShare;
            mEntry.mRunBobHeading = bob.mHeading;
            mEntry.mRunBobTurnRate = bob.mTurnRate;
        }
        void measureTarget(RagdollCore::RootTargetInput& in) override
        {
            // The landing and slope crouch reach the root once: through the
            // Footfall library's pelvis drop when it drives (mExtraCrouch),
            // else here (both, before: twice the crouch).
            float duckOwn = 0.0f;
            if (mEntry.mDuckSlipTimer > 0.0f && mEntry.mDuckSlipDuration > 1e-3f)
            {
                const float u = 1.0f - std::clamp(mEntry.mDuckSlipTimer / mEntry.mDuckSlipDuration, 0.0f, 1.0f);
                duckOwn = 18.0f * std::sin(osg::PIf * u);
            }
            const float ownCrouch = mEntry.footfallLibraryDrives()
                ? 0.0f
                : mEntry.mLandingCrouch + mEntry.mSlopeStance * PassiveRagdollEntry::slopeStanceSettings().mCrouch
                    + duckOwn;
            in.mActor = mActor;
            in.mDrop = in.mDrop + mEntry.footfallRootDrop() + mEntry.mDazeDrop + ownCrouch
                + mEntry.stumbleCatchDrop();
            in.mRecoil = in.mRecoil + mEntry.stumbleCatchHips(); // item 4: the hips toward the fall
            in.mTeeter = mEntry.mTeeter;
            in.mTeeterToward = mEntry.mTeeterToward;
            in.mTeeterHips = PassiveRagdollEntry::edgeTeeterSettings().mHips;
        }
        void measureJumpCrouch(RagdollCore::JumpCrouchState& state) override
        {
            state.mAnticipation = mEntry.mJumpAnticipation;
            state.mCrouch = mEntry.mJumpCrouch;
            state.mReleasePending = mEntry.mJumpReleasePending;
        }
        void jumpCrouchDecided(const RagdollCore::JumpCrouchState& state) override
        {
            mEntry.mJumpAnticipation = state.mAnticipation;
            mEntry.mJumpCrouch = state.mCrouch;
            mEntry.mJumpReleasePending = state.mReleasePending;
        }
        void targetPlanned(JPH::Vec3Arg offset, JPH::RVec3Arg target) override
        {
            mEntry.traceRootTarget(mActor, offset, target);
            const auto [hipTurn, swingShift] = mEntry.swingHipsAndWeight(mDuration);
            mHipTurn = hipTurn;
            mSwingShift = swingShift;
        }
        bool softRoot() override { return mEntry.mRagdoll->getSoftRoot().mEnabled; }
        void feetUnrouted() override
        {
            mEntry.mClipFootFloor.reset();
            mEntry.mClipFootLowest.reset();
            mEntry.mLiftUnrouteNoneTimer = 0.0f;
        }
        void measureSupport(RagdollCore::RootSupportInput& in, RagdollCore::RootSupportState& state) override
        {
            // Weight goes to the ground only through a foot: with no
            // ground contact the support fades within ~0.1 s and the body
            // falls instead of hanging from the spring. Off by default: a
            // held root is by definition on its feet (knockdowns release
            // it), and the fade dropped jumps.
            in = mEntry.rootSupportInput();
            state = RagdollCore::RootSupportState{ mEntry.mSoftRootSupport, mEntry.mRootLimpScale,
                mEntry.mRootWalkSupport };
        }
        void supportDecided(float support, const RagdollCore::RootSupportState& state) override
        {
            mEntry.mSoftRootSupport = state.mAir;
            mEntry.mRootLimpScale = state.mLimp;
            mEntry.mRootWalkSupport = state.mWalk;
            mEntry.mRagdoll->setSoftRootSupport(support);
        }
        void measureFeet(RagdollCore::FootRouteInput& in, RagdollCore::FootRouteState& state) override
        {
            in.mTouching[0] = mEntry.mSupportEstimate && mEntry.mSupportEstimate->mLeftFootSupported;
            in.mTouching[1] = mEntry.mSupportEstimate && mEntry.mSupportEstimate->mRightFootSupported;
            in.mClipFeetKnown = mEntry.mKinematicTargetFeetSeeded;
            in.mClipLeftOverRight = static_cast<float>(
                mEntry.mKinematicTargetLeftFoot.GetZ() - mEntry.mKinematicTargetRightFoot.GetZ());
            in.mClipFootHeight[0] = static_cast<float>(mEntry.mKinematicTargetLeftFoot.GetZ() - mActor.GetZ());
            in.mClipFootHeight[1] = static_cast<float>(mEntry.mKinematicTargetRightFoot.GetZ() - mActor.GetZ());
            in.mRequestSpeed = mEntry.pgcRequestSpeed();
            in.mFootfall = mEntry.footfallLibraryDrives();
            in.mSwinging[0] = mEntry.footfallSwingingAt(0);
            in.mSwinging[1] = mEntry.footfallSwingingAt(1);
            in.mJumpWindow = mEntry.mSoftRootJumpWindow > 0.0f;
            state.mFloor = mEntry.mClipFootFloor;
            state.mLowest = mEntry.mClipFootLowest;
            state.mNoneTimer = mEntry.mLiftUnrouteNoneTimer;
        }
        void feetRouted(const std::array<bool, 2>& routed, const RagdollCore::FootRouteState& state) override
        {
            mEntry.mClipFootFloor = state.mFloor;
            mEntry.mClipFootLowest = state.mLowest;
            mEntry.mLiftUnrouteNoneTimer = state.mNoneTimer;
            if (mEntry.mLeftFootBodyIndex)
                mEntry.mRagdoll->setSoftRootGrounded(*mEntry.mLeftFootBodyIndex, routed[0]);
            if (mEntry.mRightFootBodyIndex)
                mEntry.mRagdoll->setSoftRootGrounded(*mEntry.mRightFootBodyIndex, routed[1]);
        }
        JPH::RVec3 measurePelvis() override
        {
            JPH::RVec3 pelvis;
            JPH::Quat pelvisRotation;
            mPhysics.GetBodyInterface().GetPositionAndRotation(mEntry.mRagdoll->getBodyId(0), pelvis, pelvisRotation);
            return pelvis;
        }
        void yieldDecided(JPH::Vec3Arg velocity) override
        {
            // The anchor gives way: the actor capsule is carried toward a
            // pushed pelvis, so a shove displaces the fighter instead of
            // springing back to the same spot.
            mEntry.mSoftRootKnockback = velocity;
            mEntry.mRagdoll->setSoftRootVelocityBias(mEntry.mSoftRootKnockback);
        }
        void measureFollower(RagdollCore::RootFollowerState& state) override
        {
            state.mPrevious = mEntry.mSoftRootCapsulePrevious;
            state.mFollower = mEntry.mSoftRootFollower;
            state.mVelocity = mEntry.mSoftRootFollowerVelocity;
        }
        void followed(const RagdollCore::RootFollowerState& state) override
        {
            mEntry.mSoftRootCapsulePrevious = state.mPrevious;
            mEntry.mSoftRootFollower = state.mFollower;
            mEntry.mSoftRootFollowerVelocity = state.mVelocity;
        }
        void stepJump(float dt) override { mEntry.stepRootJump(dt); }
        void measureStop(RagdollCore::StopAbsorbInput& in, RagdollCore::StopAbsorbState& state) override
        {
            in.mTravel = mEntry.mKinematicRootActualVelocity;
            in.mCommanded = JPH::Vec3(
                mEntry.mTargetHorizontalVelocity.GetX(), mEntry.mTargetHorizontalVelocity.GetY(), 0.0f);
            // Not through a fall or get-up: the target there belongs to the
            // recovery. Bracing is not excluded: every stop braces for a
            // few frames and cleared the absorb.
            using Mode = RagdollCore::ActiveControllerMode;
            in.mRecovering = mEntry.rollOwnsBody() || (mEntry.mControllerOutput
                && (mEntry.mControllerOutput->mMode == Mode::Falling || mEntry.mControllerOutput->mMode == Mode::Fallen
                    || mEntry.mControllerOutput->mMode == Mode::GettingUp
                    || mEntry.mControllerOutput->mMode == Mode::BlendBack));
            // Nor a held NPC's (K2_CALM): its legs are the clip's and brake
            // nothing, so the target following the coast let the body run
            // 40 u past a wander's stop; the root stops it instead.
            in.mCalmLegs = mEntry.mCalm.mLegsOnClip;
            in.mActor = mActor;
            JPH::Quat pelvisRotation;
            mPhysics.GetBodyInterface().GetPositionAndRotation(
                mEntry.mRagdoll->getBodyId(0), in.mPelvis, pelvisRotation);
            in.mPelvisVelocity = mPhysics.GetBodyInterface().GetLinearVelocity(mEntry.mRagdoll->getBodyId(0));
            state.mPrevious = mEntry.mStopAbsorbPrevious;
            state.mAbsorb = mEntry.mStopAbsorb;
            state.mOpen = mEntry.mStopAbsorbOpen;
            state.mBraking = mEntry.mStopBraking;
            state.mTravelDirection = mEntry.mStopTravelDirection;
            state.mTravelSpeed = mEntry.mStopTravelSpeed;
            state.mCreepTime = mEntry.mStopCreepTime;
            state.mCameraAbsorb = mEntry.mCameraAbsorb;
            state.mCameraVelocity = mEntry.mCameraAbsorbVelocity;
            state.mCameraOffset = mEntry.mCameraTargetOffset;
            state.mCameraOffsetPrevious = mEntry.mCameraTargetOffsetPrevious;
        }
        void stopAbsorbed(const RagdollCore::StopAbsorbState& state) override
        {
            mEntry.mStopAbsorbPrevious = state.mPrevious;
            mEntry.mStopAbsorb = state.mAbsorb;
            mEntry.mStopAbsorbOpen = state.mOpen;
            mEntry.mStopBraking = state.mBraking;
            mEntry.mStopTravelDirection = state.mTravelDirection;
            mEntry.mStopTravelSpeed = state.mTravelSpeed;
            mEntry.mStopCreepTime = state.mCreepTime;
            mEntry.mCameraAbsorb = state.mCameraAbsorb;
            mEntry.mCameraAbsorbVelocity = state.mCameraVelocity;
            mEntry.mCameraTargetOffset = state.mCameraOffset;
            mEntry.mCameraTargetOffsetPrevious = state.mCameraOffsetPrevious;
        }
        JPH::Vec3 swingShift() override { return mSwingShift; }
        void softTargetDecided(JPH::RVec3Arg target) override
        {
            mEntry.mSoftRootPrevTarget = mEntry.mSoftRootLastTarget ? *mEntry.mSoftRootLastTarget : JPH::RVec3(target);
            mEntry.mSoftRootLastTarget = target;
        }
    };

        void PassiveRagdollEntry::traceBodyBlocked(JPH::RVec3Arg actor, float dt)
    {
        static const auto settings_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            std::array<float, 5> v{ 60.0f, 0.4f, 0.4f, 40.0f, 1.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_BODY_BLOCKED_LOG", v);
            return v;
        });
        const auto& s = settings_tuned.get();
        BodyBlockedTrace& t = mBodyBlocked;
        if (!(s[0] > 0.0f) || !(dt > 0.0f) || !mRagdoll || !mPelvisBodyIndex)
            return;
        t.mJumpSince += dt;
        const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        if (!pelvis)
        {
            t = BodyBlockedTrace{};
            return;
        }
        if (t.mPelvis)
        {
            JPH::Vec3 step(*pelvis - *t.mPelvis);
            step.SetZ(0.0f);
            t.mPelvisVelocity = t.mPelvisVelocity * 0.65f + step / dt * 0.35f;
        }
        t.mPelvis = *pelvis;
        JPH::Vec3 gap = mSoftRootLastTarget ? JPH::Vec3(*pelvis - *mSoftRootLastTarget) : JPH::Vec3::sZero();
        gap.SetZ(0.0f);
        const JPH::Vec3 capsuleStep(actor - mSoftRootPrevActor);
        const float capsuleJump = std::hypot(capsuleStep.GetX(), capsuleStep.GetY());
        // A target last set before the root was let go (a fall) is no
        // step to compare with: at a get-up it read as a 130-139 u target
        // jump with the pelvis on its target (R3 Movement trial, 11-25).
        if (!mRagdoll->isRootKinematic())
            t.mTarget.reset();
        float targetJump = 0.0f;
        if (mSoftRootLastTarget && t.mTarget)
        {
            const JPH::Vec3 targetStep(*mSoftRootLastTarget - *t.mTarget);
            targetJump = std::hypot(targetStep.GetX(), targetStep.GetY());
        }
        t.mTarget = mSoftRootLastTarget;
        const float asked = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        if ((capsuleJump > s[3] || targetJump > s[3]) && t.mJumpSince > 0.25f)
        {
            t.mJumpSince = 0.0f;
            Log(Debug::Info) << "RAGDOLL_CAPSULE_JUMP actor=" << getPtr().getCellRef().getRefId()
                             << " capsule=" << capsuleJump << " target=" << targetJump << " asked=" << asked
                             << " gap=" << gap.Length() << " legs_lead=" << mLegsLeading
                             << " body_leads=" << mBodyLeading << " mantle=" << mantling()
                             << " held=" << mRagdoll->isRootKinematic() << " leash=" << mLeashLastShare
                             << " leash_gap=" << mLeashLast.mGap << " followed=" << mLeashLastWhy
                             << " supported=" << mLeashLast.mSupported << " air=" << mLeashLast.mAirTime
                             << " drop=" << mLeashLast.mRealDrop;
        }
        RagdollCore::BodyBlockedSettings judged;
        judged.mSpeed = s[0];
        judged.mShare = s[1];
        judged.mSeconds = s[2];
        judged.mAgainstCapsule = s[4] > 0.5f;
        const RagdollCore::BodyBlockedJudgement j = RagdollCore::judgeBodyBlocked(
            mRawTargetHorizontalVelocity, mKinematicRootActualVelocity, t.mPelvisVelocity, judged, t.mState, dt);
        if (!j.mWrite)
            return;
        unsigned side = 0;
        for (const auto& contact : mObservedGroundContacts)
            if (contact.hasSupport() && std::abs(contact.mNormal.GetZ()) < 0.5f)
                ++side;
        const auto& telemetry = mRagdoll->getSoftRootTelemetry();
        Log(Debug::Info) << "RAGDOLL_BODY_BLOCKED actor=" << getPtr().getCellRef().getRefId() << " for=" << t.mState.mTime
                         << " asked=" << asked << " asked_along=" << j.mAskedAlong << " capsule=" << j.mCapsuleAlong
                         << " pelvis=" << j.mPelvisAlong << " gap=" << gap.Length()
                         << " gap_along=" << gap.Dot(j.mDirection) << " yield=" << mSoftRootKnockback.Length()
                         << " side_contacts=" << side << " capsule_blocked=" << (j.mCapsuleAlong < s[1] * asked)
                         << " legs_lead=" << mLegsLeading << " lead_level=" << mLegsLeadLevel
                         << " lead_capsule=" << mLegsLeadCapsule << " body_leads=" << mBodyLeading
                         << " strength=" << mSoftRootStrength << " horizontal=" << mRootHorizontalApplied
                         << " budget=" << mPgcHorizontalBudget << " saturated=" << telemetry.mSaturated
                         << " error=" << telemetry.mPositionError << " stride=" << mKinematicRootStrideApplied
                         << " held=" << mRagdoll->isRootKinematic();
    }

        void PassiveRagdollEntry::traceWalkLean(float dt)
    {
        static const auto settings_tuned = RagdollCore::tuned<RagdollCore::WalkLeanSettings>([] {
            RagdollCore::WalkLeanSettings s;
            std::array<float, 3> v{ s.mDegrees, s.mSeconds, s.mSpeed };
            RagdollCore::tuningList("OPENMW_RAGDOLL_WALK_LEAN_LOG", v);
            s.mDegrees = v[0];
            s.mSeconds = v[1];
            s.mSpeed = v[2];
            return s;
        });
        if (!mControllerInput || !mControllerOutput || !mRagdoll)
            return;
        const float tilt = RagdollCore::torsoTiltDegrees(mControllerInput->mTorsoUpDot);
        const float asked = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        // A strike's trunk motion is no walking lean (the trial's two slow
        // WALK_LEANs were thrusts, Research movement.md 7): only the guard.
        const MWBase::World* walkWorld = MWBase::Environment::get().getWorld();
        const bool swimOrFlyWalk = isPhysicalSwimming() || mSwimBlend > 0.05f
            || (!getPtr().isEmpty() && walkWorld != nullptr
                && (walkWorld->isSwimming(getPtr()) || walkWorld->isFlying(getPtr())));
        const bool walking = mRagdoll->isRootKinematic() && !mStaggerPosture.active() && !mHitStun.active()
            && !swimOrFlyWalk
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
            && mWheel.stage() == RagdollCore::WheelStage::Guard;
        if (!RagdollCore::judgeWalkLean(tilt, asked, walking, settings_tuned.get(), mWalkLean, dt))
            return;
        const JPH::Vec3& v = mControllerInput->mCenterOfMassVelocity;
        Log(Debug::Info) << "RAGDOLL_WALK_LEAN actor=" << getPtr().getCellRef().getRefId() << " tilt=" << tilt
                         << " peak=" << mWalkLean.mPeak << " for=" << mWalkLean.mTime
                         << " facing_up=" << mControllerInput->mTorsoFacingUpDot << " asked=" << asked
                         << " body_speed=" << std::hypot(v.GetX(), v.GetY()) << " horizontal=" << mRootHorizontalApplied
                         << " budget=" << mPgcHorizontalBudget << " strength=" << mSoftRootStrength
                         << " legs_lead=" << mLegsLeading << " lead_level=" << mLegsLeadLevel
                         << " trail=" << mRootTrail;
    }


        auto PassiveRagdollEntry::footGripStepSettings() -> RagdollCore::FootGripStepSettings
    {
        static const auto swingFrictionEnabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_FOOT_FRICTION");
            return !(text && std::atoi(text) == 0);
        });
        // Pinned grip (experiment): the planted foot meets the world
        // at 0.40 combined (Jolt's static 0.2 x the foot's 0.8,
        // geometric mean); the offline balance sim needed ~0.57 to
        // keep stance feet from slipping in catch steps (PGC,
        // 2026-09-29). OPENMW_RAGDOLL_PINNED_FOOT_FRICTION = scale
        // on a pinned foot's friction (default 1; 2 gives 0.57).
        // 2 by default since alpha 0.4 item 10 (skating feet): push
        // table (2 runs x 12 per row) standing 2000-4000 slide 89-96
        // -> 80-86 units, walking 268-294 -> 240-257, falls, drift and
        // recovery unchanged. 3 in play since 11-03 with FOOTFALL_FF
        // 0.75 (MOVE-01 W5, the numbers there).
        static const auto pinnedGrip_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_PINNED_FOOT_FRICTION", 2.0f); });
        // NPCs keep their own grip (11-03: at 3 the NPC duel to the
        // death ran out its 300 s 2 of 3 times, against 0 of 3 at 2 -
        // gripping feet fall less). OPENMW_RAGDOLL_PINNED_FOOT_FRICTION_NPC
        // (unset = the player's value).
        static const auto npcGrip_tuned = RagdollCore::tuned<float>([] {
            return weaponDriveSetting("OPENMW_RAGDOLL_PINNED_FOOT_FRICTION_NPC",
                weaponDriveSetting("OPENMW_RAGDOLL_PINNED_FOOT_FRICTION", 2.0f));
        });
        // Stagger grip (10-05): after a hit, a swinging foot already
        // on the ground grips like a planted one. At 0.05 it glided
        // (0.09 combined) when a staggering body put it down before
        // Footfall counted the landing. OPENMW_RAGDOLL_STAGGER_GRIP=1.
        static const auto staggerGrip_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_STAGGER_GRIP", 0.0f) > 0.0f; });
        RagdollCore::FootGripStepSettings settings;
        settings.mSwingFriction = swingFrictionEnabled_tuned.get();
        settings.mGrip.mPinned
            = getPtr() == MWMechanics::getPlayer() ? pinnedGrip_tuned.get() : npcGrip_tuned.get();
        settings.mGrip.mStaggerGrip = staggerGrip_tuned.get();
        // The slope stance grips harder (planted feet).
        settings.mGrip.mSlopeGrip = slopeStanceSettings().mGrip;
        settings.mStepHoldGrip = bal3FeetHold() ? mBal3.settings().mFeetHold : step01Settings().mGrip;
        return settings;
    }


    struct GripPort final : RagdollCore::FootGripPort
    {
        PassiveRagdollEntry& mEntry;
        const JPH::Quat mActorRotation;
        RagdollCore::RagdollTelemetry mNow;
        std::array<bool, 2> mDown{};
        std::array<bool, 2> mValid{};
        std::array<std::size_t, 2> mFoot{};

        GripPort(PassiveRagdollEntry& entry, JPH::QuatArg actorRotation)
            : mEntry(entry)
            , mActorRotation(actorRotation)
        {
        }

        bool feetKnown() override { return mEntry.mLeftFootBodyIndex && mEntry.mRightFootBodyIndex; }
        void measureClipFeet(std::optional<JPH::RVec3>& left, std::optional<JPH::RVec3>& right,
            RagdollCore::ClipFeetState& state) override
        {
            left = mEntry.mRagdoll->getWorldBodyPosition(mEntry.mMotorTargetPose, *mEntry.mLeftFootBodyIndex);
            right = mEntry.mRagdoll->getWorldBodyPosition(mEntry.mMotorTargetPose, *mEntry.mRightFootBodyIndex);
            state.mFoot = { mEntry.mKinematicTargetLeftFoot, mEntry.mKinematicTargetRightFoot };
            state.mVelocity = { mEntry.mKinematicTargetLeftVel, mEntry.mKinematicTargetRightVel };
            state.mSeeded = mEntry.mKinematicTargetFeetSeeded;
        }
        void clipFeetTracked(const RagdollCore::ClipFeetState& state) override
        {
            mEntry.mKinematicTargetLeftFoot = state.mFoot[0];
            mEntry.mKinematicTargetRightFoot = state.mFoot[1];
            mEntry.mKinematicTargetLeftVel = state.mVelocity[0];
            mEntry.mKinematicTargetRightVel = state.mVelocity[1];
            mEntry.mKinematicTargetFeetSeeded = state.mSeeded;
        }
        void measureSwing(std::array<std::optional<JPH::Vec3>, 2>& clip,
            std::array<RagdollCore::ClipFootSample, 2>& samples, JPH::Vec3& actorVelocity,
            JPH::Quat& actorRotation) override
        {
            const auto& transforms = mEntry.mMotorTargetPose.mBodyTransforms;
            const std::array<std::size_t, 2> foot{ *mEntry.mLeftFootBodyIndex, *mEntry.mRightFootBodyIndex };
            for (std::size_t side = 0; side < 2; ++side)
                if (foot[side] < transforms.size())
                    clip[side] = transforms[foot[side]].mTranslation;
            samples = { mEntry.mKinematicTargetLeftSample, mEntry.mKinematicTargetRightSample };
            actorVelocity = mEntry.mKinematicRootActualVelocity;
            actorRotation = mActorRotation;
        }
        void swingSampled(const std::array<RagdollCore::ClipFootSample, 2>& samples) override
        {
            mEntry.mKinematicTargetLeftSample = samples[0];
            mEntry.mKinematicTargetRightSample = samples[1];
        }
        void measureGrip(RagdollCore::FootGripInput& in) override
        {
            const auto& support = mEntry.mSupportEstimate;
            for (std::size_t side = 0; side < 2; ++side)
            {
                in.mPinned[side] = mEntry.footfallPinnedAt(side);
                in.mSwinging[side] = mEntry.footfallSwingingAt(side);
                in.mDown[side]
                    = support && (side == 0 ? support->mLeftFootSupported : support->mRightFootSupported);
            }
            in.mStaggering = mEntry.mScopedEpisode || mEntry.mHitStun.active() || mEntry.mSoftRootStrength < 0.98f;
            in.mStepHold = support && ((PassiveRagdollEntry::step01Settings().mFeetHold && mEntry.step01Staggering()) || mEntry.bal3FeetHold());
            in.mSlopeStance = mEntry.mSlopeStance;
        }
        void gripDecided(const std::array<float, 2>& scale) override
        {
            std::array<float, 2> applied = scale;
            const float askedSpeed = std::hypot(
                mEntry.mRawTargetHorizontalVelocity.GetX(), mEntry.mRawTargetHorizontalVelocity.GetY());
            const float bodySpeed = std::hypot(
                mEntry.mKinematicRootActualVelocity.GetX(), mEntry.mKinematicRootActualVelocity.GetY());
            const float glideSpeed = std::max(askedSpeed, bodySpeed);
            const bool groundedSprint = mEntry.mFootfallLibraryOutput.mGroundedFastSprint;
            constexpr float frictionStart = RagdollCore::sHipRelativeRunSpeed - 80.0f;
            if (mEntry.fullPhysicalEnabled() && mEntry.mLegs6Carry && (glideSpeed <= frictionStart || groundedSprint))
            {
                for (std::size_t side = 0; side < 2; ++side)
                    if (mEntry.footfallPinnedAt(side))
                        applied[side] = std::max(applied[side], 2.6f);
            }
            // Full pinned sole grip up to 80 u/s below sHipRelativeRunSpeed (1020 of
            // 1100), then eased to 0.55 at +130, so the grip is already falling when
            // stepHoldFoot lets go at sHipRelativeRunSpeed and the hip-relative glide
            // begins. Never measured against a start at 1100 (2026-12-16).
            if (!groundedSprint && glideSpeed > frictionStart && !mEntry.mBal3Reaction.running()
                && !mEntry.mStaggerPosture.active())
            {
                float frictionCap = 1.0f;
                if (glideSpeed <= RagdollCore::sHipRelativeRunSpeed + 130.0f)
                {
                    const float u = std::clamp((glideSpeed - frictionStart) / 210.0f, 0.0f, 1.0f);
                    frictionCap = 2.6f + (0.55f - 2.6f) * (u * u * (3.0f - 2.0f * u));
                }
                else
                {
                    const float glideShare
                        = std::clamp((glideSpeed - (RagdollCore::sHipRelativeRunSpeed + 130.0f)) / 900.0f, 0.0f, 1.0f);
                    const float remain = 1.0f - glideShare;
                    frictionCap = std::max(0.005f, 0.55f * remain * remain);
                }
                for (std::size_t side = 0; side < 2; ++side)
                    applied[side] = std::min(applied[side], frictionCap);
            }
            const float frostSlip = mEntry.elementalFootFrictionScale();
            mEntry.mRagdoll->setBodyFrictionScale(*mEntry.mLeftFootBodyIndex, applied[0] * frostSlip);
            mEntry.mRagdoll->setBodyFrictionScale(*mEntry.mRightFootBodyIndex, applied[1] * frostSlip);
            mEntry.mKinematicSwingFrictionApplied = true;
        }
        bool measureStepHold(std::array<RagdollCore::StepHoldFoot, 2>& feet,
            std::array<std::optional<JPH::RVec3>, 2>& plants, float& bodyMass) override
        {
            // STEP-01's hold while staggering; or BAL3_TUNE feet_hold (27 Nov): whenever Balance
            // V3 owns the steps, a planted foot is held where it landed (friction alone gave
            // under the root's tow: feet slid 8-25 u a stance, MOVEMENT-TARGET.html).
            const bool bal3 = mEntry.bal3FeetHold();
            const MWBase::World* holdWorld = MWBase::Environment::get().getWorld();
            const bool swimOrFlyHold = mEntry.isPhysicalSwimming() || mEntry.mSwimBlend > 0.05f
                || (!mEntry.getPtr().isEmpty() && holdWorld != nullptr
                    && (holdWorld->isSwimming(mEntry.getPtr()) || holdWorld->isFlying(mEntry.getPtr())));
            const float sprintHoldSpeed = std::max(
                std::hypot(mEntry.mRawTargetHorizontalVelocity.GetX(), mEntry.mRawTargetHorizontalVelocity.GetY()),
                std::hypot(mEntry.mKinematicRootActualVelocity.GetX(), mEntry.mKinematicRootActualVelocity.GetY()));
            // Release stepHoldFoot as soon as Footfall enters hip-relative high-speed
            // mode (mHighSpeedRelativeBlend > 0.05) where touchdown pins may advance
            // ahead of the landing spot, avoiding a 30-45 kN stance tug-of-war.
            const bool highSpeedSprintHold = !mEntry.mFootfallLibraryOutput.mGroundedFastSprint
                && (sprintHoldSpeed > RagdollCore::sHipRelativeRunSpeed
                    || mEntry.mFootfallLibraryOutput.mHighSpeedRelativeBlend > 0.05f)
                && !mEntry.mBal3Reaction.running() && !mEntry.mStaggerPosture.active() && !mEntry.mHitStun.active();
            const bool on = !swimOrFlyHold && !highSpeedSprintHold && mEntry.mRagdoll && mEntry.mLeftLeg && mEntry.mRightLeg
                && mEntry.mSupportEstimate
                && ((PassiveRagdollEntry::step01Settings().mFeetHold && mEntry.step01Staggering()) || bal3);
            if (!on || !mEntry.mRagdoll->captureTelemetry(mNow))
                return false;
            for (const auto& body : mNow.mBodies)
                bodyMass += body.mMass;
            for (std::size_t side = 0; side < 2; ++side)
            {
                mFoot[side] = side == 0 ? mEntry.mLeftLeg->mFoot : mEntry.mRightLeg->mFoot;
                mDown[side] = side == 0 ? mEntry.mSupportEstimate->mLeftFootSupported
                                        : mEntry.mSupportEstimate->mRightFootSupported;
                mValid[side] = mFoot[side] < mNow.mBodies.size();
                // feet_hold: a leg Footfall drives, while Footfall pins it. BAL3_TUNE clip_hold
                // (field 46): a walk-clip leg (a town NPC, a guard not fighting), while the clip's
                // own foot is planted - its ground speed under clip_hold u/s - so the hold follows
                // the animation's stance and lets go for its swing. The support flag alone stays on
                // through a walk clip's low swing (Seyda Neen smoke: walking, a "planted" foot was
                // still 4-12% of the time, a person's ~60%).
                bool planted = mEntry.footfallPinnedAt(side);
                // Footfall idle on both legs this step (no pin, no swing): the walk clip has the
                // legs (every powered body has a Footfall library; a town walker's never acts).
                const bool footfallIdle = !mEntry.footfallPinnedAt(0) && !mEntry.footfallPinnedAt(1)
                    && !mEntry.footfallSwingingAt(0) && !mEntry.footfallSwingingAt(1);
                if (!planted && footfallIdle)
                {
                    const float clipHold = mEntry.mBal3.settings().mClipHold;
                    const auto& sample
                        = side == 0 ? mEntry.mKinematicTargetLeftSample : mEntry.mKinematicTargetRightSample;
                    planted = clipHold > 0.0f && sample.mSeeded && sample.mGroundSpeed < clipHold;
                }
                feet[side].mHeld = mValid[side] && mDown[side] && !mEntry.footfallSwingingAt(side)
                    && (!bal3 || planted);
                if (!feet[side].mHeld)
                    continue;
                const auto& body = mNow.mBodies[mFoot[side]];
                feet[side].mAt = body.mCenterOfMass;
                feet[side].mVelocity = body.mMotion.mLinearVelocity;
                feet[side].mMass = body.mMass;
            }
            plants = mEntry.mStepHoldPlant;
            return true;
        }
        void stepHoldReleased() override { mEntry.mStepHoldPlant = {}; }
        void stepHeld(std::size_t side, const RagdollCore::StepHoldStep& step,
            const std::optional<JPH::RVec3>& plant, bool held) override
        {
            static const auto holdTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STEP01_TRACE") != nullptr; });
            const bool holdTrace = holdTrace_tuned.get();
            mEntry.mStepHoldPlant[side] = plant;
            if (!held)
            {
                if (holdTrace && step.mEnded)
                    Log(Debug::Info) << "RAGDOLL_STEP_HOLD end side=" << side << " down=" << mDown[side]
                                     << " swinging=" << (mValid[side] && mEntry.footfallSwingingAt(side));
                return;
            }
            if (holdTrace && step.mBegan)
                Log(Debug::Info) << "RAGDOLL_STEP_HOLD begin side=" << side
                                 << " pinned=" << mEntry.footfallPinnedAt(side);
            if (step.mSlipped)
            {
                ++mEntry.mStepHoldReplants;
                if (holdTrace)
                    Log(Debug::Info) << "RAGDOLL_STEP_HOLD slipped side=" << side;
            }
            mEntry.mRagdoll->applyExternalBodyWrench(mFoot[side], step.mForce, JPH::Vec3::sZero());
        }
    };


        void PassiveRagdollEntry::updateKinematicRoot(const RagdollCore::ActiveControllerProfile& profile, float duration,
        const JPH::PhysicsSystem& physics)
    {
        const bool routeMatches
            = profile.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot;
        // Leg-against-leg self contacts recorded by the contact listener
        // since the previous update (diagnostic, consumed every step).
        std::uint32_t legContacts = 0;
        float legDepth = 0.0f;
        {
            std::scoped_lock contactLock(mContactMutex);
            legContacts = mLegSelfContacts;
            legDepth = mLegSelfContactDepth;
            mLegSelfContacts = 0;
            mLegSelfContactDepth = 0.0f;
        }
        const JPH::Quat facingRotation = Misc::Convert::toJolt(poweredActorRotation(getPtr()));
        // Bounded root yaw: the body turns toward the actor's facing at
        // the profile rate (ragdollcore roottarget.hpp boundRootYaw).
        const float maximumYawRate = mRagdoll && mRagdoll->getSoftRoot().mEnabled
            ? mRagdoll->getSoftRoot().mBody.mMaximumYawRate * (JPH::JPH_PI / 180.0f)
            : profile.mKinematicRootMaximumYawRate;
        const JPH::Quat actorRotation = routeMatches
            ? RagdollCore::boundRootYaw(facingRotation, mKinematicRootFollowedRotation, maximumYawRate, duration)
            : facingRotation;
        const JPH::RVec3 actorPosition = Misc::Convert::toJolt<JPH::RVec3>(
            getPtr().getRefData().getPosition().asVec3());
        // K2_CAMERA_STEADY: this step's and the last step's (the root
        // target below is built from it).
        mSoftRootPrevActor = mSoftRootActorKnown ? mSoftRootLastActor : actorPosition;
        mSoftRootLastActor = actorPosition;
        mSoftRootActorKnown = true;
        // Smoothed actual actor velocity, without a stop carry's handoff
        // or the feet leash's pull (ragdollcore roottarget.hpp
        // trackActorVelocity).
        {
            RagdollCore::ActorVelocityState velocity{ mKinematicRootHasLastPosition,
                mKinematicRootLastActorPosition, mKinematicRootActualVelocity,
                mKinematicRootActualVerticalVelocity, mStopHandoffPending, mStopHandoffAge };
            RagdollCore::trackActorVelocity(velocity, actorPosition, mLeashPullPending, duration);
            mKinematicRootHasLastPosition = velocity.mHasLast;
            mKinematicRootLastActorPosition = velocity.mLast;
            mKinematicRootActualVelocity = velocity.mVelocity;
            mKinematicRootActualVerticalVelocity = velocity.mVertical;
            mStopHandoffPending = velocity.mHandoffPending;
            mStopHandoffAge = velocity.mHandoffAge;
        }
        mLeashPullPending = JPH::Vec3::sZero();
        // The catch-up's trail (rootstrength mCatchUp): the pelvis off the
        // root's last target while the root is held.
        mRootTrail = 0.0f;
        if (mRagdoll && mRagdoll->isRootKinematic() && mPelvisBodyIndex && mSoftRootLastTarget)
            if (const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex))
                mRootTrail = static_cast<float>(std::hypot(pelvis->GetX() - mSoftRootLastTarget->GetX(),
                    pelvis->GetY() - mSoftRootLastTarget->GetY()));
        if (mPowered)
        {
            traceBodyBlocked(actorPosition, duration);
            traceWalkLean(duration);
        }
        const auto measuredReleaseHorizontalVelocity = [&]() -> JPH::Vec3 {
            JPH::Vec3 horiz = mSituationKnown
                ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f)
                : JPH::Vec3(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
            const float hLen = horiz.Length();
            constexpr float maxReleaseHorizSpeed = 260.0f;
            if (hLen > maxReleaseHorizSpeed && hLen > 1e-4f)
                horiz *= maxReleaseHorizSpeed / hLen;
            return horiz;
        };
        // Hard-landing release: a landing above the profile's hard landing
        // speed hands the root to the passive ragdoll; the root is
        // re-taken once the body stands still (ragdollcore roottarget.hpp
        // stepLandingRelease has the rule and its measurements).
        {
            RagdollCore::LandingReleaseSettings settings;
            settings.mHardSpeed = profile.mKinematicRootHardLandingSpeed;
            const float baseRelease = smartLanding().mOn ? smartLanding().mRelease : settings.mHardSpeed;
            settings.mReleaseSpeed = std::max(baseRelease, vanillaKnockdownLandingSpeed());
            RagdollCore::LandingReleaseInput in;
            in.mActive = routeMatches && mPowered && !mLocomotionInterrupted;
            in.mActorZ = static_cast<float>(actorPosition.GetZ());
            in.mMantling = mantling() || isPhysicalSwimming();
            in.mCanRelease = mRagdoll && mRagdoll->isRootKinematic() && !mRollOwnsLanding;
            in.mStanding = mControllerOutput
                && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing;
            in.mComSpeed = mControllerInput ? mControllerInput->mCenterOfMassVelocity.Length() : 0.0f;
            RagdollCore::LandingReleaseState state{ mKinematicRootHasLastZ, mKinematicRootLastActorZ,
                mKinematicRootSmoothedFallSpeed, mKinematicRootFalling, mKinematicRootPeakFallSpeed,
                mKinematicRootLandingReleased, mKinematicRootReleaseCooldown };
            const RagdollCore::LandingRelease landing
                = RagdollCore::stepLandingRelease(in, settings, state, duration);
            mKinematicRootHasLastZ = state.mHasLastZ;
            mKinematicRootLastActorZ = state.mLastZ;
            mKinematicRootSmoothedFallSpeed = state.mSmoothedFall;
            mKinematicRootFalling = state.mFalling;
            mKinematicRootPeakFallSpeed = state.mPeak;
            mKinematicRootLandingReleased = state.mReleased;
            mKinematicRootReleaseCooldown = state.mCooldown;
            if (landing.mRelease)
            {
                JPH::Vec3 releaseVelocity = measuredReleaseHorizontalVelocity();
                releaseVelocity.SetZ(std::clamp(-landing.mPeak * 0.5f, -280.0f, 0.0f));
                mRagdoll->releaseRootKinematic(releaseVelocity);
            }
            if (landing.mLanded && !rollOwnsBody())
                mRollOwnsLanding = false;
        }
        // The root is kinematic while the physical controller is in a
        // driven mode. Getting-up and blend-back are included: their
        // authored clips carry the whole pelvis path, and with a released
        // root nothing raises the body - the get-up ends lying on the
        // ground, the settle topples, and walking never resumes (measured
        // in the duel opponent, 2026-09-17). Falling and fallen stay
        // released so a real fall is physical. Re-taking the root after
        // physics owned the body also needs a short settled-standing
        // confirmation, otherwise the body is snapped back mid-recovery
        // (the "levitating in ragdoll mode" lock after repeated hits).
        // The retake, the strength, the topple and who owns the body
        // this step, in their one order (ragdollcore rootstep.hpp).
        stepParalyze(duration);
        stepLifecycleWatch(duration);
        RootPort rootPort(*this);
        // Item 4: during a stumble catch the topple line is lowered (a
        // body on one knee leans further than one on its feet): only past
        // it does the catch end in the fall.
        RagdollCore::RootHoldSettings holdSettings = k2RootHoldSettings();
        if (stumbleCatching())
            holdSettings.mToppleUpDot = std::min(holdSettings.mToppleUpDot, mStumbleOut.mToppleUpDot);
        if ((mHillClimbBlend > 0.15f || (mSituationKnown && mSituation.mSlopeDegrees >= 26.0f))
            && !mHitStun.active() && !mStaggerPosture.active() && !mDying)
            holdSettings.mToppleUpDot = std::min(holdSettings.mToppleUpDot, 0.18f);
        const bool owns = RagdollCore::stepRootHold(rootPort, holdSettings, k2RootStrengthSettings(),
            routeMatches, mPowered, duration)
                              .mHeld;
        if (!owns)
        {
            if (mRagdoll && mRagdoll->isRootKinematic())
            {
                JPH::Vec3 releaseVelocity = measuredReleaseHorizontalVelocity();
                releaseVelocity.SetZ(std::clamp(mKinematicRootActualVerticalVelocity, -260.0f, 120.0f));
                // Never shove a newly-released ragdoll horizontally into a steep
                // heightfield slope (which previously punched bodies through thin
                // single-sided terrain triangles).
                if (mSituationKnown && mSituation.mSlopeDegrees >= 22.0f
                    && mSituation.mDownhill.LengthSq() > 1e-4f)
                {
                    const JPH::Vec3 uphill = -mSituation.mDownhill.Normalized();
                    const float intoHill = releaseVelocity.Dot(uphill);
                    if (intoHill > 0.0f)
                        releaseVelocity -= uphill * intoHill;
                    releaseVelocity.SetZ(std::max(releaseVelocity.GetZ(), -120.0f));
                }
                mRagdoll->releaseRootKinematic(releaseVelocity);
            }
            // Physics owns the body now: hand the vanilla animation speed
            // back and restart the stride adaptation on the next takeover.
            if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                animation->setLocomotionSpeedScale(1.0f);
            mKinematicRootStrideFactor = 1.0f;
            mKinematicRootStrideApplied = 1.0f;
            mKinematicRootPhysicsOwned = true;
            mKinematicRootLocalOffset.reset();
            mKinematicRootLocalRotation.reset();
            mKinematicRootAcquireOffset.reset();
            mKinematicRootAcquireRotation.reset();
            mKinematicRootAcquireBlend = 1.0f;
            mKinematicRootFollowedRotation.reset();
            mKinematicRootSupportDrop = 0.0f;
            mKinematicRootLocalRise.reset();
            mKinematicRootReactionOffset = JPH::Vec3::sZero();
            mKinematicRootReactionVelocity = JPH::Vec3::sZero();
            mSoftRootFollower.reset();
            mSoftRootCapsulePrevious.reset();
            // A body that physics owns stands, stumbles and gets up on
            // its feet: give both back their authored grip.
            if (mKinematicSwingFrictionApplied && mRagdoll && mLeftFootBodyIndex && mRightFootBodyIndex)
            {
                mRagdoll->setBodyFrictionScale(*mLeftFootBodyIndex, 1.0f);
                mRagdoll->setBodyFrictionScale(*mRightFootBodyIndex, 1.0f);
                mKinematicSwingFrictionApplied = false;
            }
            mKinematicTargetLeftSample = TargetFootSample{};
            mKinematicTargetRightSample = TargetFootSample{};
            mStrideStanceFloor = {};
            mClipFootFloor.reset();
            mClipFootLowest.reset();
            mLiftUnrouteNoneTimer = 0.0f;
            mKinematicRootLastClipOffset.reset();
            return;
        }
        mKinematicRootPhysicsOwned = false;
        mKinematicRootReacquireTimer = 0.0f;
        if (!mRagdoll || mRagdoll->getBodyCount() == 0
            || mCurrentPhysicsPose.mBodyTransforms.empty())
            return;
        // The root mirrors the live animation pelvis every tick. Using the
        // creation pose instead left the motors pulling the legs toward an
        // animation whose feet sat lower than the physical ones could
        // reach, so the feet floated and never loaded.
        const bool acquiringRoot = !mRagdoll->isRootKinematic();
        if (acquiringRoot && mPelvisBodyIndex && mMotorTargetCaptured
            && mCurrentPhysicsPose.mBodyTransforms.size() > *mPelvisBodyIndex)
        {
            const auto physicalPosition
                = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
            const auto physicalRotation
                = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mPelvisBodyIndex);
            if (physicalPosition && physicalRotation)
            {
                RagdollCore::RootPickupState pickup{ mKinematicRootAcquireOffset, mKinematicRootAcquireRotation,
                    mKinematicRootAcquireBlend };
                RagdollCore::startRootPickup(
                    pickup, actorPosition, actorRotation, *physicalPosition, *physicalRotation);
                mKinematicRootAcquireOffset = pickup.mOffset;
                mKinematicRootAcquireRotation = pickup.mRotation;
                mKinematicRootAcquireBlend = pickup.mBlend;
            }
        }
        if (!mMotorTargetPose.mBodyTransforms.empty()
            && mMotorTargetPose.mBodyTransforms[0].mRotation.IsNormalized())
        {
            const JPH::Vec3& animationOffset = mMotorTargetPose.mBodyTransforms[0].mTranslation;
            const JPH::Quat& animationRotation = mMotorTargetPose.mBodyTransforms[0].mRotation;
            // R3 Movement (11-25, ragdollcore roottarget.hpp
            // clipOffsetJumped): a clip whose pelvis jumps under a held
            // root (a get-up's first frame: 80-99 u) is picked up from
            // where the pelvis is, not placed at once.
            // OPENMW_RAGDOLL_PICKUP_ON_CLIP_JUMP = units (0 = off).
            static const auto clipJump_tuned = RagdollCore::tuned<float>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_PICKUP_ON_CLIP_JUMP", 25.0f); });
            if (!acquiringRoot && mPelvisBodyIndex
                && RagdollCore::clipOffsetJumped(mKinematicRootLastClipOffset, animationOffset, clipJump_tuned.get()))
            {
                const auto physicalPosition
                    = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
                const auto physicalRotation
                    = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mPelvisBodyIndex);
                if (physicalPosition && physicalRotation)
                {
                    RagdollCore::RootPickupState restart{ mKinematicRootAcquireOffset,
                        mKinematicRootAcquireRotation, mKinematicRootAcquireBlend };
                    RagdollCore::startRootPickup(
                        restart, actorPosition, actorRotation, *physicalPosition, *physicalRotation);
                    mKinematicRootAcquireOffset = restart.mOffset;
                    mKinematicRootAcquireRotation = restart.mRotation;
                    mKinematicRootAcquireBlend = restart.mBlend;
                    Log(Debug::Info) << "RAGDOLL_ROOT_PICKUP_RESTART actor=" << getPtr().getCellRef().getRefId()
                                     << " clip_jump=" << (animationOffset - *mKinematicRootLastClipOffset).Length();
                }
            }
            mKinematicRootLastClipOffset = animationOffset;
            // The pickup's smoothstep from where physics left the pelvis
            // to the clip's (ragdollcore roottarget.hpp blendRootPickup).
            RagdollCore::RootPickupState pickup{ mKinematicRootAcquireOffset, mKinematicRootAcquireRotation,
                mKinematicRootAcquireBlend };
            JPH::Vec3 offset;
            JPH::Quat rotation;
            RagdollCore::blendRootPickup(pickup, animationOffset, animationRotation, duration, offset, rotation);
            mKinematicRootAcquireOffset = pickup.mOffset;
            mKinematicRootAcquireRotation = pickup.mRotation;
            mKinematicRootAcquireBlend = pickup.mBlend;
            mKinematicRootLocalOffset = offset;
            mKinematicRootLocalRotation = rotation;
        }
        else if (!mKinematicRootLocalOffset || !mKinematicRootLocalRotation)
        {
            if (mCurrentPhysicsPose.mBodyTransforms.empty())
                return;
            mKinematicRootLocalOffset
                = mCurrentPhysicsPose.mBodyTransforms[0].mTranslation;
            mKinematicRootLocalRotation
                = mCurrentPhysicsPose.mBodyTransforms[0].mRotation;
        }
        if (!mRagdoll->isRootKinematic() && !mRagdoll->setRootKinematic(true))
            return;
        // The clip's feet, the swing foot's scuff friction, the pinned,
        // stagger and slope grips and the STEP-01 step hold, in their one
        // order (ragdollcore rootstep.hpp stepFootGrip).
        GripPort gripPort(*this, actorRotation);
        RagdollCore::stepFootGrip(gripPort, footGripStepSettings(), duration);
        // Stride matching: the walk clip's playback factor steered until
        // the clip's stance foot stops sliding (ragdollcore roottarget.hpp
        // matchStride has the rule and its measurements).
        {
            static const auto strideSettings_tuned = RagdollCore::tuned<RagdollCore::StrideMatchSettings>([] {
                RagdollCore::StrideMatchSettings value;
                const char* run = RagdollCore::tuningText("OPENMW_RAGDOLL_RUN_STRIDE_MATCH");
                value.mRunMatch = !(run && std::atoi(run) == 0);
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STRIDE_STANCE_LIFT"))
                    std::sscanf(text, "%f,%f", &value.mStanceLift, &value.mStanceRise);
                value.mRunCap = weaponDriveSetting("OPENMW_RAGDOLL_RUN_STRIDE_CAP", 1.35f);
                return value;
            });
            RagdollCore::StrideMatchInput in;
            in.mTravel = mKinematicRootActualVelocity;
            in.mSupportKnown = static_cast<bool>(mSupportEstimate);
            if (mSupportEstimate)
                in.mSupported = { mSupportEstimate->mLeftFootSupported, mSupportEstimate->mRightFootSupported };
            in.mClipFeetKnown = mKinematicTargetFeetSeeded;
            in.mActorZ = static_cast<float>(actorPosition.GetZ());
            in.mClipFootZ = { static_cast<float>(mKinematicTargetLeftFoot.GetZ()),
                static_cast<float>(mKinematicTargetRightFoot.GetZ()) };
            in.mClipFootVelocity = { mKinematicTargetLeftVel, mKinematicTargetRightVel };
            RagdollCore::StrideMatchState state{ mKinematicRootStrideFactor, mStrideStanceFloor };
            float applied = RagdollCore::matchStride(in, strideSettings_tuned.get(), state, duration);
            // BAL3_TUNE calm_stride (field 49, 28 Nov): a calm NPC is drawn as the game's own
            // animation (K2_CALM), so its walk plays at the game's own speed - the factor tuned to
            // the physical body under it (1.13-1.35 in Seyda Neen) made the drawn walk skate.
            if (mCalm.mLegsOnClip
                && (getPtr() == MWMechanics::getPlayer()
                    || (RagdollCore::balanceV3At(3) && mBal3.settings().mCalmStride > 0.5f)))
            {
                state.mFactor = 1.0f;
                applied = 1.0f;
            }
            mKinematicRootStrideFactor = state.mFactor;
            mStrideStanceFloor = state.mStanceFloor;
            // Publish the factor to gameplay's own animation speed scaling.
            // adjustSpeedMult would be overwritten by the character
            // controller every frame, so the scale lives on the Animation.
            if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
            {
                animation->setLocomotionSpeedScale(applied);
                mKinematicRootStrideApplied = applied;
            }
        }
        // Where the held root goes this step - the drops, the clip's pelvis
        // offset, the target, the weight and the feet it goes through, the
        // give, the follow, the jump and the stop - in their one order
        // (ragdollcore rootstep.hpp).
        // Root height: the live animation pelvis can leave the physical
        // feet floating, and correcting per tick pins whichever sole is
        // lowest, which stops that foot from ever lifting. Instead the
        // root drops to support once while the body is stationary and the
        // calibrated height is kept through the gait, so the legs follow
        // the animation's own foot lift.
        TargetPort targetPort(*this, actorPosition, actorRotation, physics, duration);
        JPH::RVec3 groundedTarget = RagdollCore::stepRootTarget(targetPort, rootTargetSettings(), duration).mTarget;
        // Balance V3 stage 4: the root no longer pulls the pelvis toward
        // the capsule (which now follows the body). Its horizontal target
        // leads the pelvis by the desired velocity, at most CAPSULE4's lead
        // ahead (ragdollcore capsulefollow leadRootTarget): a small push
        // toward the AI's request and a brake to stand still, never a pull
        // back. Its height and turn (gravity, crouch, tilt) stay as they are.
        stepCapsuleFollowRoot(groundedTarget, duration);
        const JPH::Quat targetRotation = (JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -targetPort.mHipTurn) * actorRotation
            * *mKinematicRootLocalRotation).Normalized();
        // The drop roll turns and places the root last (no follower or
        // filter reshapes it).
        JPH::Quat rootRotation = targetRotation;
        // Phase 3 physical swimming: Morrowind's own swim* clips and
        // Animation::setBodyPitchRadians(-rot[0]) already orient the prone
        // swimmer and pitch them up/down along the camera look angle inside
        // *mKinematicRootLocalRotation. Stacking a second -mSwimPitch here
        // pushed swimmers past 90 deg into an upside-down handstand (12-16-02.mp4).
        // Keep clean shoreline debounce and subtle idle-tread vertical bob only.
        {
            const bool rawSwimming = isPhysicalSwimming();
            if (rawSwimming != mSwimLatched)
            {
                mSwimShoreDebounce += duration;
                if (mSwimShoreDebounce >= (rawSwimming ? 0.10f : 0.16f))
                {
                    mSwimLatched = rawSwimming;
                    mSwimShoreDebounce = 0.0f;
                }
            }
            else
                mSwimShoreDebounce = 0.0f;
            const bool swimming = mSwimLatched;
            const float blendRate = swimming ? 5.0f : 10.0f;
            mSwimBlend = std::clamp(mSwimBlend + ((swimming ? 1.0f : 0.0f) - mSwimBlend) * std::min(1.0f, duration * blendRate), 0.0f, 1.0f);
            mSwimPitch = 0.0f;
            if (swimming && mSwimBlend > 0.05f)
            {
                const float horizSpeed = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
                const float vertSpeed = std::abs(mKinematicRootActualVerticalVelocity);
                if (horizSpeed < 22.0f && vertSpeed < 18.0f)
                {
                    const float idleShare = 1.0f - std::clamp(horizSpeed / 22.0f, 0.0f, 1.0f);
                    const float bob = std::sin(mSwimPhase * 1.4f) * (1.8f * idleShare) * mSwimBlend;
                    groundedTarget += JPH::RVec3(0.0, 0.0, static_cast<double>(bob));
                }
            }
        }
        if (rollOwnsBody())
        {
            dropRollRootTarget(groundedTarget, rootRotation);
            mSoftRootPrevTarget = mSoftRootLastTarget ? *mSoftRootLastTarget : groundedTarget;
            mSoftRootLastTarget = groundedTarget;
        }
        // High-speed Fortify Speed / Boots of Blinding Speed / console speed support:
        // raise soft-root teleport threshold and Jolt max linear velocity headroom
        // dynamically with commanded speed, and apply uniform-mass horizontal momentum
        // assist above 390 u/s (zero effect <= 390 u/s) so superhuman sprinters reach,
        // hold, turn, and brake cleanly without ripping legs or blasting feet backward.
        {
            const JPH::Vec3 desired(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const JPH::Vec3 comVel = mControllerInput
                ? JPH::Vec3(mControllerInput->mCenterOfMassVelocity.GetX(),
                      mControllerInput->mCenterOfMassVelocity.GetY(), 0.0f)
                : JPH::Vec3(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
            const float askedSpeed = desired.Length();
            const float bodySpeed = comVel.Length();
            const float peakSpeed = std::max(askedSpeed, bodySpeed);
            mRagdoll->setSoftRootMoveTeleportSpeed(std::max(2000.0f, peakSpeed * 2.5f));
            const float wantedLinearCap = peakSpeed > 2200.0f ? (peakSpeed * 1.5f + 500.0f) : 0.0f;
            mRagdoll->ensureMaxLinearVelocity(wantedLinearCap);
            // Fade world-space linear damping toward 0 during high-speed active
            // running (> 360 u/s) so viscous drag does not act like a headwind
            // blowing swinging legs and arms behind the torso; 1.0 restored on
            // slowdown or root release.
            const float dampingScale = 1.0f - std::clamp((peakSpeed - 360.0f) / 340.0f, 0.0f, 1.0f);
            mRagdoll->setLinearDampingScale(dampingScale);
            if (peakSpeed > 360.0f)
            {
                const float highSpeedField = std::clamp((peakSpeed - 360.0f) / 240.0f, 0.0f, 1.0f);
                mRagdoll->setSoftRootFieldShare(std::max(mRagdoll->getSoftRootFieldShare(), highSpeedField));
            }

            const MWBase::World* speedWorld = MWBase::Environment::get().getWorld();
            const bool flyingOrSwimming = isPhysicalSwimming() || mSwimBlend > 0.1f
                || (!getPtr().isEmpty() && speedWorld != nullptr
                    && (speedWorld->isSwimming(getPtr()) || speedWorld->isFlying(getPtr())));
            const bool modeAllows = mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
            const bool assistEligible = mPowered && modeAllows && !mSoftRootToppled && !mJumpAirborne
                && mSoftRootJumpWindow <= 0.0f && !rollOwnsBody() && !mantling() && !mWallRunActive
                && !mHitStun.active() && !mStaggerPosture.active() && !mBal3Reaction.running()
                && !flyingOrSwimming;
            const float superBlend = assistEligible
                ? std::clamp((peakSpeed - 390.0f) / 110.0f, 0.0f, 1.0f)
                    * (1.0f - std::clamp(mHillClimbBlend, 0.0f, 1.0f))
                : 0.0f;
            if (superBlend > 0.0f)
            {
                JPH::Vec3 effectiveDesired = desired;
                if (askedSpeed > 30.0f && mSurfaceQuery && mPelvisBodyIndex && mCurrentPhysicsPoseCaptured)
                {
                    if (const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex))
                    {
                        const JPH::Vec3 dir = desired / askedSpeed;
                        const float probeDist = std::clamp(peakSpeed * 0.055f, 32.0f, 140.0f);
                        if (const auto wall = mSurfaceQuery(*pelvis, dir, probeDist);
                            wall && wall->second.GetZ() < 0.65f)
                        {
                            JPH::Vec3 wallNormal(wall->second.GetX(), wall->second.GetY(), 0.0f);
                            if (wallNormal.LengthSq() > 1e-4f)
                            {
                                wallNormal = wallNormal.Normalized();
                                const float into = effectiveDesired.Dot(wallNormal);
                                if (into < 0.0f)
                                    effectiveDesired -= wallNormal * into;
                            }
                        }
                    }
                }
                JPH::Vec3 targetAccel = (effectiveDesired - comVel) * 6.5f;
                const float maxSuperAccel = std::max(1600.0f, peakSpeed * 5.0f);
                const float accelLen = targetAccel.Length();
                if (accelLen > maxSuperAccel && accelLen > 1e-4f)
                    targetAccel *= maxSuperAccel / accelLen;
                const float glideShare = std::clamp((peakSpeed - 650.0f) / 450.0f, 0.0f, 1.0f);
                const JPH::Vec3 extraAccel = (targetAccel - mLastStrideLeadAccel * (1.0f - glideShare)) * superBlend;
                const auto& masses = mRagdoll->getBodyMasses();
                if (extraAccel.LengthSq() > 1.0f)
                    for (std::size_t i = 0; i < masses.size(); ++i)
                        if (!isDetachedWeaponBody(i) && masses[i] > 0.0f)
                            mRagdoll->applyExternalBodyWrench(i, extraAccel * masses[i], JPH::Vec3::sZero());
            }
            mLastStrideLeadAccel = JPH::Vec3::sZero();
        }
        const bool moved = mRagdoll->moveRootKinematic(groundedTarget, rootRotation, duration);
#ifdef OPENMW_RAGDOLL_DEV_API
        static const auto traceKinematic_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_KINEMATIC_TRACE") != nullptr; });
        static const auto& traceKinematic = traceKinematic_tuned.get();
        static unsigned kinematicLogs = 0;
        if (traceKinematic && kinematicLogs < 1200)
        {
            ++kinematicLogs;
            if (kinematicLogs == 1 && mLeftLeg && mRightLeg)
            {
                // One-time geometry of both knee hinges: axis in the thigh
                // frame and in world, and the leg direction, so a tilted
                // or mirrored hinge shows up as a dot product.
                const auto describe = [&](const char* name, const RagdollLegChain& leg) {
                    const auto geometry = mRagdoll->getHingeLegGeometry(leg.mHip, leg.mKnee, leg.mFoot);
                    const auto thighWorld = physics.GetBodyInterface().GetRotation(mRagdoll->getBodyId(leg.mHip));
                    if (!geometry)
                    {
                        Log(Debug::Info) << "RAGDOLL_KNEE_AXES " << name << " geometry unavailable";
                        return;
                    }
                    const JPH::Vec3 legDirection = geometry->mUpperOffset.NormalizedOr(JPH::Vec3::sAxisZ());
                    const JPH::Vec3 shinDirection = geometry->mLowerOffset.NormalizedOr(JPH::Vec3::sAxisZ());
                    const JPH::Vec3 worldAxis = thighWorld * geometry->mHingeAxis;
                    Log(Debug::Info) << std::setprecision(4) << "RAGDOLL_KNEE_AXES " << name
                        << " axis_thigh=" << geometry->mHingeAxis.GetX() << ',' << geometry->mHingeAxis.GetY() << ',' << geometry->mHingeAxis.GetZ()
                        << " axis_world=" << worldAxis.GetX() << ',' << worldAxis.GetY() << ',' << worldAxis.GetZ()
                        << " leg_dir=" << legDirection.GetX() << ',' << legDirection.GetY() << ',' << legDirection.GetZ()
                        << " shin_dir=" << shinDirection.GetX() << ',' << shinDirection.GetY() << ',' << shinDirection.GetZ()
                        << " axis_dot_leg=" << geometry->mHingeAxis.Dot(legDirection)
                        << " limits=" << geometry->mMinimumAngle << ',' << geometry->mMaximumAngle;
                };
                describe("left", *mLeftLeg);
                describe("right", *mRightLeg);
            }
            const auto root = physics.GetBodyInterface().GetPosition(mRagdoll->getBodyId(0));
            const auto rootRotation = physics.GetBodyInterface().GetRotation(mRagdoll->getBodyId(0));
            const auto bodyZ = [&](const std::optional<std::size_t>& body) {
                return body ? physics.GetBodyInterface().GetPosition(mRagdoll->getBodyId(*body)).GetZ()
                            : 0.0f;
            };
            const auto bodyPos = [&](const std::optional<std::size_t>& body) {
                return body ? physics.GetBodyInterface().GetPosition(mRagdoll->getBodyId(*body))
                            : JPH::RVec3::sZero();
            };
            const auto targetRelY = [&](const std::optional<std::size_t>& body) {
                if (body)
                    if (const auto bodyPos = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *body))
                        if (const auto rootPos = mRagdoll->getWorldBodyPosition(mMotorTargetPose, 0))
                            return bodyPos->GetY() - rootPos->GetY();
                return 0.0;
            };
            // Per-joint drive state from the previous step: angular error
            // to the motor target, distance the limit clamp removed, peak
            // torque utilization. Answers whether a lagging leg is asked
            // to move, blocked by a limit, or out of torque.
            // Knee bend from body origins (degrees, 0 = straight), the
            // same measure for the animation target and the physical leg.
            const auto kneeBend = [&](const RagdollCore::RagdollPose& pose, const std::optional<RagdollLegChain>& leg) {
                if (!leg)
                    return 0.0f;
                const auto hip = mRagdoll->getWorldBodyPosition(pose, leg->mHip);
                const auto knee = mRagdoll->getWorldBodyPosition(pose, leg->mKnee);
                const auto foot = mRagdoll->getWorldBodyPosition(pose, leg->mFoot);
                if (!hip || !knee || !foot)
                    return 0.0f;
                const JPH::Vec3 thigh = JPH::Vec3(*knee - *hip).NormalizedOr(JPH::Vec3::sAxisZ());
                const JPH::Vec3 shin = JPH::Vec3(*foot - *knee).NormalizedOr(JPH::Vec3::sAxisZ());
                return std::acos(std::clamp(thigh.Dot(shin), -1.0f, 1.0f)) * 57.2958f;
            };
            const auto legJoint = [&](const std::optional<std::size_t>& body) {
                std::ostringstream out;
                RagdollCore::MotorTargetTelemetry t;
                if (body && mRagdoll->captureMotorTargetTelemetry(*body, t))
                {
                    out << t.mAngularError << '/' << t.mTargetClampDelta;
                    if (t.mCurrentHingeAngle && t.mTargetHingeAngle)
                        out << "/h" << *t.mCurrentHingeAngle << ':' << *t.mTargetHingeAngle;
                    JPH::Vec3 impulse;
                    float utilization = 0.0f;
                    if (mRagdoll->getMotorAngularImpulse(*body, duration, impulse, utilization))
                        out << "/u" << utilization;
                }
                else
                    out << "na";
                return out.str();
            };
            const auto targetTorsoUp = [&]() {
                if (mTorsoBodyIndex && mPelvisBodyIndex)
                {
                    const auto chest = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *mTorsoBodyIndex);
                    const auto pelvis = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *mPelvisBodyIndex);
                    if (chest && pelvis)
                    {
                        const JPH::Vec3 up(chest->GetX() - pelvis->GetX(), chest->GetY() - pelvis->GetY(),
                            chest->GetZ() - pelvis->GetZ());
                        if (!up.IsNearZero())
                            return up.Normalized().Dot(JPH::Vec3::sAxisZ());
                    }
                }
                return 0.0f;
            };
            const auto bodyVel = [&](const std::optional<std::size_t>& body) {
                return body ? physics.GetBodyInterface().GetLinearVelocity(mRagdoll->getBodyId(*body))
                            : JPH::Vec3::sZero();
            };
            float slipL = 0.0f;
            float slipR = 0.0f;
            for (const auto& contact : mObservedGroundContacts)
            {
                if (!contact.hasSupport() || !contact.mPointVelocity)
                    continue;
                if (mLeftFootBodyIndex && contact.mBodyIndex == *mLeftFootBodyIndex)
                    slipL = std::max(slipL, contact.mPointVelocity->Length());
                if (mRightFootBodyIndex && contact.mBodyIndex == *mRightFootBodyIndex)
                    slipR = std::max(slipR, contact.mPointVelocity->Length());
            }
            std::string animGroup;
            float animMult = 0.0f;
            if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
            {
                const std::string_view group
                    = animation->getActiveGroup(MWRender::BoneGroup_LowerBody);
                animGroup.assign(group);
                animation->getInfo(group, nullptr, &animMult, nullptr);
            }
            Log(Debug::Info) << std::dec << std::setprecision(6)
                << "RAGDOLL_KINEMATIC owns=1 moved=" << moved
                << " root=" << root.GetX() << ',' << root.GetY() << ',' << root.GetZ()
                << " speed=" << mKinematicRootActualVelocity.Length()
                << " stride_factor=" << mKinematicRootStrideFactor
                << " stride_applied=" << mKinematicRootStrideApplied
                << " anim_group=" << animGroup
                << " anim_mult=" << animMult
                << " anim_scale=" << (animGroup.empty() ? 1.0f
                    : MWBase::Environment::get().getWorld()->getAnimation(getPtr())
                        ->getLocomotionSpeedScale())
                << " slip_l=" << slipL
                << " slip_r=" << slipR
                << " lfv=" << bodyVel(mLeftFootBodyIndex).GetY()
                << " rfv=" << bodyVel(mRightFootBodyIndex).GetY()
                << " ltv=" << mKinematicTargetLeftVel.GetY()
                << " rtv=" << mKinematicTargetRightVel.GetY()
                << " legcontacts=" << legContacts << " legdepth=" << legDepth
                << " tlka=" << kneeBend(mMotorTargetPose, mLeftLeg) << " trka=" << kneeBend(mMotorTargetPose, mRightLeg)
                << " plka=" << kneeBend(mCurrentPhysicsPose, mLeftLeg) << " prka=" << kneeBend(mCurrentPhysicsPose, mRightLeg)
                << " lhip=" << legJoint(mLeftLeg ? std::optional(mLeftLeg->mHip) : std::nullopt)
                << " lknee=" << legJoint(mLeftLeg ? std::optional(mLeftLeg->mKnee) : std::nullopt)
                << " lankle=" << legJoint(mLeftLeg ? std::optional(mLeftLeg->mFoot) : std::nullopt)
                << " rhip=" << legJoint(mRightLeg ? std::optional(mRightLeg->mHip) : std::nullopt)
                << " rknee=" << legJoint(mRightLeg ? std::optional(mRightLeg->mKnee) : std::nullopt)
                << " rankle=" << legJoint(mRightLeg ? std::optional(mRightLeg->mFoot) : std::nullopt)
                << " lfz=" << bodyZ(mLeftFootBodyIndex) << " rfz=" << bodyZ(mRightFootBodyIndex)
                << " lfy=" << (mLeftFootBodyIndex ? bodyPos(mLeftFootBodyIndex).GetY() - root.GetY() : 0.0)
                << " rfy=" << (mRightFootBodyIndex ? bodyPos(mRightFootBodyIndex).GetY() - root.GetY() : 0.0)
                << " tlfy=" << targetRelY(mLeftFootBodyIndex) << " trfy=" << targetRelY(mRightFootBodyIndex)
                << " tly=" << mKinematicTargetLeftFoot.GetY()
                << " try=" << mKinematicTargetRightFoot.GetY()
                << " tlz=" << mKinematicTargetLeftFoot.GetZ()
                << " trz=" << mKinematicTargetRightFoot.GetZ()
                << " lhy=" << (mLeftLeg ? bodyPos(mLeftLeg->mHip).GetY() - root.GetY() : 0.0)
                << " rhy=" << (mRightLeg ? bodyPos(mRightLeg->mHip).GetY() - root.GetY() : 0.0)
                << " lky=" << (mLeftLeg ? bodyPos(mLeftLeg->mKnee).GetY() - root.GetY() : 0.0)
                << " rky=" << (mRightLeg ? bodyPos(mRightLeg->mKnee).GetY() - root.GetY() : 0.0)
                << " lhz=" << (mLeftLeg ? bodyPos(mLeftLeg->mHip).GetZ() - root.GetZ() : 0.0)
                << " rhz=" << (mRightLeg ? bodyPos(mRightLeg->mHip).GetZ() - root.GetZ() : 0.0)
                << " hdy=" << (mHeadBodyIndex ? bodyPos(mHeadBodyIndex).GetY() - root.GetY() : 0.0)
                << " hdz=" << (mHeadBodyIndex ? bodyPos(mHeadBodyIndex).GetZ() - root.GetZ() : 0.0)
                << " tlhy=" << targetRelY(mLeftLeg ? std::optional(mLeftLeg->mHip) : std::nullopt)
                << " trhy=" << targetRelY(mRightLeg ? std::optional(mRightLeg->mHip) : std::nullopt)
                << " tlky=" << targetRelY(mLeftLeg ? std::optional(mLeftLeg->mKnee) : std::nullopt)
                << " trky=" << targetRelY(mRightLeg ? std::optional(mRightLeg->mKnee) : std::nullopt)
                << " thdy=" << targetRelY(mHeadBodyIndex)
                << " tup=" << targetTorsoUp()
                << " tup2=" << std::clamp(
                       [&] {
                           if (mTorsoBodyIndex)
                               if (const auto rotation
                                   = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mTorsoBodyIndex))
                                   return (*rotation * mTorsoLocalUp).GetZ();
                           return 0.0f;
                       }(),
                       -1.0f, 1.0f)
                << " ps2y=" << (mTorsoBodyIndex ? bodyPos(mTorsoBodyIndex).GetY() - root.GetY() : 0.0)
                << " ts2y=" << targetRelY(mTorsoBodyIndex)
                << " lf_z=" << bodyZ(mLeftFootBodyIndex)
                << " rf_z=" << bodyZ(mRightFootBodyIndex)
                << " ls=" << (mSupportEstimate && mSupportEstimate->mLeftFootSupported)
                << " rs=" << (mSupportEstimate && mSupportEstimate->mRightFootSupported)
                // Touchdown-capture columns kept for trace readers; the
                // capture belonged to the removed contact-root route.
                << " tcap=-1 tage=0 tik=0"
                << " up=" << (mControllerInput ? mControllerInput->mPelvisUpDot : 0.0f)
                << " torso=" << (mControllerInput ? mControllerInput->mTorsoUpDot : 0.0f)
                << " mode=" << (mControllerOutput
                        ? static_cast<int>(mControllerOutput->mMode) : -1);
        }
#endif
    }

        void PassiveRagdollEntry::failPoweredControl(std::uint_least32_t failureLine)
    {
        if (mPoweredControlFailureLine == 0)
            mPoweredControlFailureLine = failureLine;
    }


    // holdIntervals > 0: an unchanged pose keeps its velocity for that many
    // of its own update intervals instead of a fixed 0.1 s. At matching
    // render and physics rates 0.1 s is six steps of commanding a target
    // that has already stopped: measured on a longsword tap, the hand ran
    // 20 units past the end of the release and then 14 units inside the
    // animation's return toward the chest, with no motor saturated.
        auto PassiveRagdollEntry::sampleAngularVelocity(
        AnimationVelocitySample& sample, JPH::QuatArg rotation, float duration, float holdIntervals) -> JPH::Vec3
    {
        if (!sample.mSeeded)
        {
            sample.mRotation = rotation;
            sample.mSeeded = true;
            sample.mAge = 0.0f;
            return JPH::Vec3::sZero();
        }
        sample.mAge += duration;
        const JPH::Quat delta = (rotation * sample.mRotation.Conjugated()).Normalized().EnsureWPositive();
        JPH::Vec3 axis;
        float angle = 0.0f;
        delta.GetAxisAngle(axis, angle);
        if (angle > 1e-4f)
        {
            sample.mAngularVelocity = axis * (angle / sample.mAge);
            sample.mRotation = rotation;
            sample.mInterval = sample.mAge;
            sample.mAge = 0.0f;
        }
        else if (sample.mAge > (holdIntervals > 0.0f
                     ? std::min(0.1f, holdIntervals * std::max(sample.mInterval, duration))
                     : 0.1f))
            sample.mAngularVelocity = JPH::Vec3::sZero();
        return sample.mAngularVelocity;
    }


        auto PassiveRagdollEntry::animationAngularVelocity(std::size_t body, float duration,
        const RagdollCore::RagdollPose* finalPose) -> std::optional<JPH::Vec3>
    {
        const auto rotation = mRagdoll->getWorldBodyRotation(finalPose ? *finalPose : mMotorTargetPose, body);
        if (!rotation || !std::isfinite(duration) || duration <= 0.0f)
            return std::nullopt;
        static const auto holdIntervals_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_FF_HOLD");
            const float value = text ? static_cast<float>(std::atof(text)) : -1.0f;
            return value >= 0.0f ? value : 1.25f;
        });
        static const auto& holdIntervals = holdIntervals_tuned.get();
        return sampleAngularVelocity(mAnimationVelocity[body], *rotation, duration, holdIntervals);
    }

}
