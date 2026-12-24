// PassiveRagdollEntry: strikes implementation.
#include "../ragdollentryincludes.hpp"

#include "../playerclickline.hpp"

#include <limits>

namespace MWPhysics
{
// PassiveRagdollEntry, part 10 of 12: the tip frame, clashes, grips, half-sword and jabs.
        auto PassiveRagdollEntry::tipFrame() const -> TipFrame
    {
        TipFrame frame;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        frame.mForward = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
        // The body's turn is rate limited (max_yaw_rate); the actor's
        // facing follows the mouse at once. Aiming in the actor's frame
        // swung the goal with every mouse flick while the body lagged,
        // and a claymore whipped round a full turn (user bookmarks
        // 2026-10-01, facing 560 deg/s against the body's 240).
        // OPENMW_RAGDOLL_TIP_BODY_FRAME=0 = the actor's facing.
        static const auto bodyFrame_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_TIP_BODY_FRAME", 1.0f) > 0.0f; });
        static const auto& bodyFrame = bodyFrame_tuned.get();
        if (bodyFrame && mKinematicRootFollowedRotation)
        {
            JPH::Vec3 forward = *mKinematicRootFollowedRotation * JPH::Vec3::sAxisY();
            forward.SetZ(0.0f);
            if (forward.LengthSq() > 0.25f)
                frame.mForward = forward.Normalized();
        }
        frame.mUp = JPH::Vec3::sAxisZ();
        frame.mRight = frame.mForward.Cross(frame.mUp);
        const osg::Vec3f position = getPtr().getRefData().getPosition().asVec3();
        frame.mPivot = JPH::RVec3(position.x(), position.y(), position.z() - tipPivotDrop());
        return frame;
    }

    // Arm reseat on draw (user 2026-09-28: "the wrist gets twisted, then it
    // won't come back even after wielding/unwielding multiple times",
    // claymore). The recording showed the support hand's forearm wound the
    // other way round: 30-110 degrees off its command for seconds, and after
    // a fresh draw 42 degrees off a correct command that the motor could not
    // unwind. Starting a draw puts both arms (upper arm, forearm, hand) at
    // the animation's arm pose about the physical chest, moving with it, and
    // carries the held weapon along with its hand. OPENMW_RAGDOLL_ARM_RESEAT=0
    // turns it off.
    // Put one arm (upper arm, forearm, hand) at a pose about the physical
    // collarbone, moving with it, and carry the held weapon rigidly along.
        void PassiveRagdollEntry::seatArmAtPose(const RagdollArmChain& arm, const RagdollCore::RagdollPose& pose)
    {
        const auto frame = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm.mFrame);
        const auto frameRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm.mFrame);
        const auto poseFrame = mRagdoll->getWorldBodyPosition(pose, arm.mFrame);
        const auto poseFrameRotation = mRagdoll->getWorldBodyRotation(pose, arm.mFrame);
        const auto oldHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm.mHand);
        const auto oldHandRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm.mHand);
        if (!frame || !frameRotation || !poseFrame || !poseFrameRotation || !oldHand || !oldHandRotation)
            return;
        const JPH::Quat toPhysical = (*frameRotation * poseFrameRotation->Conjugated()).Normalized();
        std::optional<JPH::RVec3> newHand;
        std::optional<JPH::Quat> newHandRotation;
        for (const std::size_t body : { arm.mShoulder, arm.mElbow, arm.mHand })
        {
            const auto position = mRagdoll->getWorldBodyPosition(pose, body);
            const auto rotation = mRagdoll->getWorldBodyRotation(pose, body);
            if (!position || !rotation)
                return;
            const JPH::RVec3 seated = *frame + JPH::RVec3(toPhysical * JPH::Vec3(*position - *poseFrame));
            const JPH::Quat seatedRotation = (toPhysical * *rotation).Normalized();
            if (!mRagdoll->setBodyWorldTransform(body, seated, seatedRotation, arm.mFrame))
                return;
            if (body == arm.mHand)
            {
                newHand = seated;
                newHandRotation = seatedRotation;
            }
        }
        if (mWeapon && mWeapon->mAttached && mWeapon->mHandBody == arm.mHand && newHand && newHandRotation)
        {
            const auto weapon = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mWeaponBody);
            const auto weaponRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mWeaponBody);
            if (weapon && weaponRotation)
            {
                const JPH::Quat delta = (*newHandRotation * oldHandRotation->Conjugated()).Normalized();
                mRagdoll->setBodyWorldTransform(mWeapon->mWeaponBody,
                    *newHand + JPH::RVec3(delta * JPH::Vec3(*weapon - *oldHand)), (delta * *weaponRotation).Normalized(),
                    arm.mFrame);
            }
        }
    }

        void PassiveRagdollEntry::reseatArmsOnDraw()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_ARM_RESEAT", 1.0f) > 0.0f; });
        static const auto& enabled = enabled_tuned.get();
        const MWWorld::Ptr actor = getPtr();
        if (actor.isEmpty() || !actor.getClass().isActor())
            return;
        const bool drawn = actor.getClass().getCreatureStats(actor).getDrawState() == MWMechanics::DrawState::Weapon;
        const bool starting = drawn && !mReseatDrawn;
        mReseatDrawn = drawn;
        if (!enabled || !starting || !mRagdoll || !mPowered || !mCurrentPhysicsPoseCaptured)
            return;
        const RagdollCore::RagdollPose& animation = mMotorTargetPose;
        for (const auto* arm : { mLeftArm ? &*mLeftArm : nullptr, mRightArm ? &*mRightArm : nullptr })
        {
            if (!arm)
                continue;
            const auto frame = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mFrame);
            const auto frameRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm->mFrame);
            const auto animationFrame = mRagdoll->getWorldBodyPosition(animation, arm->mFrame);
            const auto animationFrameRotation = mRagdoll->getWorldBodyRotation(animation, arm->mFrame);
            if (!frame || !frameRotation || !animationFrame || !animationFrameRotation)
                continue;
            const JPH::Quat toPhysical = (*frameRotation * animationFrameRotation->Conjugated()).Normalized();
            const auto oldHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
            const auto oldHandRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm->mHand);
            std::optional<JPH::RVec3> newHand;
            std::optional<JPH::Quat> newHandRotation;
            bool complete = true;
            for (const std::size_t body : { arm->mShoulder, arm->mElbow, arm->mHand })
            {
                const auto position = mRagdoll->getWorldBodyPosition(animation, body);
                const auto rotation = mRagdoll->getWorldBodyRotation(animation, body);
                if (!position || !rotation)
                {
                    complete = false;
                    break;
                }
                const JPH::RVec3 seated = *frame + JPH::RVec3(toPhysical * JPH::Vec3(*position - *animationFrame));
                const JPH::Quat seatedRotation = (toPhysical * *rotation).Normalized();
                if (!mRagdoll->setBodyWorldTransform(body, seated, seatedRotation, arm->mFrame))
                {
                    complete = false;
                    break;
                }
                if (body == arm->mHand)
                {
                    newHand = seated;
                    newHandRotation = seatedRotation;
                }
            }
            // The weapon is jointed to its hand: carry it rigidly along.
            if (complete && mWeapon && mWeapon->mAttached && mWeapon->mHandBody == arm->mHand && oldHand
                && oldHandRotation && newHand && newHandRotation)
            {
                const auto weapon = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mWeaponBody);
                const auto weaponRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mWeaponBody);
                if (weapon && weaponRotation)
                {
                    const JPH::Quat delta = (*newHandRotation * oldHandRotation->Conjugated()).Normalized();
                    mRagdoll->setBodyWorldTransform(mWeapon->mWeaponBody,
                        *newHand + JPH::RVec3(delta * JPH::Vec3(*weapon - *oldHand)),
                        (delta * *weaponRotation).Normalized(), arm->mFrame);
                }
            }
        }
        // Controller memory of the old wrist goes with it.
        mSwingHandRotation.reset();
        ++mArmReseatCount;
    }


    // Hand control (HSC in the switches; user 2026-10-02:
    // "the joint limitations just don't allow free movement ... a rewrite
    // is best"). While the button is held the mouse moves the weapon hand:
    // either freely around the chest centre (azimuth/elevation, the blade
    // from a rule), or along the authored chamber path
    // (OPENMW_RAGDOLL_HSC_PATH=1, stepChamberPath). The arm solve places
    // the arm; the weapon drive holds the commanded grip and blade
    // (applyPlayerWeaponDrive) - the wrist motor alone could not hold a
    // blade. The chest turns with the hand. It holds the guard too.
    // One-handed weapons (2 = two-handed too). OPENMW_RAGDOLL_HSC = 1 on.
    // NPCs on hand control (user 10-05: "implement the attack wheel for
    // them as well"): their AI's native attacks start the wheel's clicks
    // (thrust, slash or chop, each spread over its lines), the arm, drive
    // and safety net as the player's. OPENMW_RAGDOLL_HSC_NPC=1.
        auto PassiveRagdollEntry::halfSwordNpcs() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_NPC");
            return text && std::atoi(text) > 0;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // Who fights with a KINETIC body: NPCs, and (CREATURE-02 tier 1, user
    // 11-01) the armed bipedal creatures - skeletons, dremora, golden
    // saints and liches, 41 records on the human skeleton and animations
    // (biped and weapon flags). Vivec (biped, no inventory) and the
    // creatures on their own skeletons stay animated (tier 2, deferred).
    // OPENMW_RAGDOLL_CREATURE_BIPEDS = 0: NPCs only.
        auto PassiveRagdollEntry::kineticHumanoid(const MWWorld::ConstPtr& ptr) -> bool
    {
        if (ptr.isEmpty())
            return false;
        if (ptr.getClass().isNpc())
            return true;
        static const auto bipeds_tuned = RagdollCore::tuned<bool>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_CREATURE_BIPEDS", 1.0f) > 0.0f; });
        return bipeds_tuned.get() && ptr.getType() == ESM::REC_CREA && ptr.getClass().isBipedal(ptr)
            && ptr.getClass().hasInventoryStore(ptr);
    }

        auto PassiveRagdollEntry::halfSwordDaggers() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_DAGGER", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::halfSwordMode() -> int
    {
        static const auto value_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC");
            return text ? std::atoi(text) : 0;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::hscBlocks() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_BLOCK", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::pelvisFrameActive() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_PELVIS_FRAME", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

    // HUD-01 (user 10-30 bookmark: "can we make it so the reticle shows
    // the cooldown to attack again"): 1 = a new attack starts from the
    // guard now; after a cut it is 0 until the release hold ends, then
    // fills with the return to the guard.
    // The reticle's cooldown bar (HUD-01): 0 when a new attack cannot
    // start, 1 when it can. It showed the return to the guard (0 through
    // the cut and its hold, filling over the 0.4-0.6 s return), but with
    // weapon skill 50+ a press chains from any stage, so nothing waited on
    // it - and every block's end drew it too. Now it shows what a press
    // really waits for: a clash lockout or the bearings after a hit
    // (filling as it runs out), a reaction holding the weapon arm (empty),
    // and below skill 50 the cut and the return to the guard.
    // OPENMW_RAGDOLL_HUD_READY=0 = the return to the guard as before.
        auto PassiveRagdollEntry::hudReadyGates() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HUD_READY", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

    // A press waiting below skill 50 plays once the return to the guard is
    // this far along, the next wind-up blending in from there (user 10-31:
    // "current attack recovery time is too large"; RECOVER-01 longsword at
    // skill 20: 1.10 s between the cuts of two quick clicks, 0.53 s at 0.15).
    // OPENMW_RAGDOLL_HSC_WAIT_RETURN = share (1 = the whole return).
        auto PassiveRagdollEntry::hscWaitReturn() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] { return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_HSC_WAIT_RETURN", 0.15f), 0.05f, 1.0f); });
        static const auto& value = value_tuned.get();
        return value;
    }

    // GRIP-05 (user 10-31: "they give armour a real answer"): a long
    // blade's grips. Half-sword: the support hand on the blade `blade
    // share` of the way from the hand to the tip, every attack a thrust,
    // wound up and driven in `pace` times as long, the armour at the
    // struck slot counted `armour share`. OPENMW_RAGDOLL_GRIP_HALF = "on,
    // blade share, pace, armour share" (0 = off: the grip key does
    // nothing). The murder-stroke comes with its own switch.
        auto PassiveRagdollEntry::gripHalfSettings() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 0.0f, 0.55f, 0.8f, 0.5f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GRIP_HALF"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 0.2f, 0.85f) : 0.55f;
            value[2] = std::isfinite(value[2]) ? std::clamp(value[2], 0.4f, 1.5f) : 1.0f;
            value[3] = std::isfinite(value[3]) ? std::clamp(value[3], 0.0f, 1.0f) : 1.0f;
            return value;
        });
        return value_tuned.get();
    }

    // Murder-stroke (Mordschlag): the sword turned round, the weapon hand
    // on the blade `hand share` of the way from the hilt to the tip, the
    // support hand at `support share`, the hilt and pommel swung like a
    // hammer: blunt blows (no edge, a bruise), paid `blunt share` of the
    // weapon's own band. OPENMW_RAGDOLL_GRIP_MURDER = "on, hand share,
    // support share, blunt share" (0 = off: the key skips it).
        auto PassiveRagdollEntry::gripMurderSettings() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 0.0f, 0.65f, 0.85f, 0.8f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GRIP_MURDER"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 0.3f, 0.85f) : 0.65f;
            value[2] = std::isfinite(value[2]) ? std::clamp(value[2], value[1] + 0.05f, 0.95f) : 0.85f;
            value[3] = std::isfinite(value[3]) ? std::clamp(value[3], 0.1f, 1.5f) : 1.0f;
            return value;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::halfSwordGrip() const -> bool
    { return mGrip == Grip::HalfSword && gripHalfSettings()[0] > 0.0f; }

        auto PassiveRagdollEntry::murderStrokeGrip() const -> bool
    { return mGrip == Grip::MurderStroke && gripMurderSettings()[0] > 0.0f; }

    // The weapon-body-frame point of the normal grip's geometry `along`
    // model units from the weapon hand toward the tip (the weapon body's
    // frame is the hand's at the normal grip).
        auto PassiveRagdollEntry::weaponPointAlongBlade(float along) const -> JPH::Vec3
    {
        const JPH::Vec3 center = mMurder ? mMurder->mCenterFromHand : mWeapon->mCenterFromHand;
        const JPH::Vec3 blade = mMurder ? mMurder->mBladeAxis : mWeapon->mBladeAxis;
        return blade * along - center;
    }

    // Where the weapon hand holds the weapon, in the weapon body's frame
    // (-mCenterFromHand at the normal grip; up the blade when reversed).
        auto PassiveRagdollEntry::weaponHandPoint() const -> JPH::Vec3
    {
        return mMurder ? weaponPointAlongBlade(mMurder->mHold) : -mWeapon->mCenterFromHand;
    }

        auto PassiveRagdollEntry::normalTipDistance() const -> float
    {
        if (!mMurder)
            return mWeapon->tipDistanceFromHand();
        return mMurder->mCenterFromHand.Dot(mMurder->mBladeAxis) + 0.5f * mWeapon->mLength;
    }

    // The weapon leaves the hand (a release, a drop): its reversed hold
    // goes with it, the weapon's normal geometry back, no grip.
        void PassiveRagdollEntry::dropMurderGrip()
    {
        if (mReverseGrip)
            mReverseGrip->clear();
        if (mMurder && mWeapon)
        {
            mWeapon->mCenterFromHand = mMurder->mCenterFromHand;
            mWeapon->mEdgeAxis = mMurder->mEdgeAxis;
            mWeapon->mWoundProfile = mMurder->mWound;
        }
        mMurder.reset();
        mMurderTurn = JPH::Quat::sIdentity();
        mGrip = Grip::Normal;
    }

    // Puts the weapon in the hands reversed, or back, to match the grip.
    // Run with the physics step (the constraints change).
        void PassiveRagdollEntry::reconcileMurderGrip(JPH::PhysicsSystem& physics)
    {
        const bool want = murderStrokeGrip() && mWeapon && mWeapon->mAttached && mRagdoll;
        if (want == mMurder.has_value())
            return;
        if (!mWeapon || !mRagdoll || mWeapon->mHandBody >= mRagdoll->getBodyCount()
            || mWeapon->mWeaponBody >= mRagdoll->getBodyCount())
        {
            if (mReverseGrip)
                mReverseGrip->clear();
            mMurder.reset();
            return;
        }
        // The support hand regrips on the moved weapon (as after a draw).
        clearNativeSupportGrip("murder-stroke");
        mSupportGripTelemetry.mAcquireCount = 0;
        JPH::BodyInterface& bodies = physics.GetBodyInterface();
        const JPH::BodyID handId = mRagdoll->getBodyId(mWeapon->mHandBody);
        const JPH::BodyID weaponId = mRagdoll->getBodyId(mWeapon->mWeaponBody);
        const JPH::RVec3 handPosition = bodies.GetPosition(handId);
        const JPH::Quat handRotation = bodies.GetRotation(handId);
        const auto ok = [](bool value) { return value; };
        if (want)
        {
            const JPH::RVec3 weaponPosition = bodies.GetPosition(weaponId);
            const JPH::Quat weaponRotation = bodies.GetRotation(weaponId);
            MurderReversal reversal;
            reversal.mCenterFromHand = mWeapon->mCenterFromHand;
            reversal.mBladeAxis = mWeapon->mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY());
            reversal.mEdgeAxis = mWeapon->mEdgeAxis;
            reversal.mWound = mWeapon->mWoundProfile;
            reversal.mRelativePosition = handRotation.Conjugated() * JPH::Vec3(weaponPosition - handPosition);
            reversal.mRelativeRotation = (handRotation.Conjugated() * weaponRotation).Normalized();
            reversal.mHold = gripMurderSettings()[1] * mWeapon->tipDistanceFromHand();
            const float scale = mExperimentalUniformScale;
            const JPH::Vec3 blade = reversal.mBladeAxis;
            const JPH::Vec3 flat = (mWeapon->mFlatAxis - blade * mWeapon->mFlatAxis.Dot(blade))
                                       .NormalizedOr(blade.GetNormalizedPerpendicular());
            const JPH::Quat turn = JPH::Quat::sRotation(flat, osg::PIf);
            // The hold point to the hand, the blade turned half round it.
            const JPH::Vec3 position = turn * (reversal.mRelativePosition - blade * (reversal.mHold * scale));
            const JPH::Quat rotation = (turn * reversal.mRelativeRotation).Normalized();
            if (!ok(mRagdoll->releaseConstraint(mWeapon->mWeaponBody).value_or(false)))
                return;
            mRagdoll->setBodyWorldTransform(mWeapon->mWeaponBody, handPosition + JPH::RVec3(handRotation * position),
                (handRotation * rotation).Normalized(), mWeapon->mHandBody);
            RagdollCore::SupportGripRequest request;
            request.mFirstBody = handId;
            request.mSecondBody = weaponId;
            {
                const std::array ids{ handId, weaponId };
                JPH::BodyLockMultiRead lock(physics.GetBodyLockInterface(), ids.data(), static_cast<int>(ids.size()));
                const auto* hand = lock.GetBody(0);
                const auto* weapon = lock.GetBody(1);
                if (!hand || !weapon)
                {
                    mRagdoll->restoreConstraint(mWeapon->mWeaponBody);
                    return;
                }
                request.mFirstLocalAnchor = -hand->GetShape()->GetCenterOfMass();
                request.mSecondLocalAnchor = rotation.Conjugated() * -position - weapon->GetShape()->GetCenterOfMass();
            }
            request.mVelocitySolverSteps = sWeaponGripSolverSteps;
            request.mPositionSolverSteps = sWeaponGripSolverSteps;
            request.mConstraintPriority = 3;
            request.mHoldRelation = rotation.Conjugated();
            request.mHoldTorque = 1.0e9f;
            request.mHoldFrequency = 30.0f;
            request.mHoldDamping = 1.0f;
            if (!mReverseGrip)
                mReverseGrip = std::make_unique<RagdollCore::SupportGrip>(physics);
            const auto result = mReverseGrip->acquire(request, { 1.0e3f, 1.0e6f });
            if (result != RagdollCore::SupportGripAcquireResult::Acquired)
            {
                Log(Debug::Warning) << "RAGDOLL_GRIP murder-stroke hold refused: " << static_cast<int>(result);
                mRagdoll->setBodyWorldTransform(mWeapon->mWeaponBody,
                    handPosition + JPH::RVec3(handRotation * reversal.mRelativePosition),
                    (handRotation * reversal.mRelativeRotation).Normalized(), mWeapon->mHandBody);
                mRagdoll->restoreConstraint(mWeapon->mWeaponBody);
                mGrip = Grip::Normal;
                return;
            }
            // The hand-frame geometry the planners strike with: the hilt
            // end is the "tip" now, the same way along the blade axis from
            // the hand; the edge faces the other way.
            mWeapon->mCenterFromHand = turn * (reversal.mCenterFromHand - blade * reversal.mHold);
            mWeapon->mEdgeAxis = -reversal.mEdgeAxis;
            mWeapon->mWoundProfile.mClass = RagdollCore::WoundClass::Blunt;
            mMurder = reversal;
            mMurderTurn = turn;
            mHscStriker = currentStriker();
            Log(Debug::Info) << "RAGDOLL_GRIP actor=" << getPtr().getCellRef().getRefId()
                             << " murder-stroke hold=" << reversal.mHold << " strike_reach="
                             << mWeapon->tipDistanceFromHand();
        }
        else
        {
            if (mReverseGrip)
                mReverseGrip->clear();
            const MurderReversal reversal = *mMurder;
            mMurder.reset();
            mMurderTurn = JPH::Quat::sIdentity();
            mWeapon->mCenterFromHand = reversal.mCenterFromHand;
            mWeapon->mEdgeAxis = reversal.mEdgeAxis;
            mWeapon->mWoundProfile = reversal.mWound;
            mRagdoll->setBodyWorldTransform(mWeapon->mWeaponBody,
                handPosition + JPH::RVec3(handRotation * reversal.mRelativePosition),
                (handRotation * reversal.mRelativeRotation).Normalized(), mWeapon->mHandBody);
            mRagdoll->restoreConstraint(mWeapon->mWeaponBody);
            mHscStriker = currentStriker();
            Log(Debug::Info) << "RAGDOLL_GRIP actor=" << getPtr().getCellRef().getRefId() << " murder-stroke end";
        }
    }

    // A long blade, drawn and held, under hand control: the grips apply.
        auto PassiveRagdollEntry::longBladeHeld() const -> bool
    {
        if (!mWeapon || !mWeapon->mAttached || !mHscActive
            || getPtr().getClass().getCreatureStats(getPtr()).getDrawState() != MWMechanics::DrawState::Weapon)
            return false;
        const auto& inventory = getPtr().getClass().getInventoryStore(getPtr());
        const auto item = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (item == inventory.end() || item->getType() != ESM::Weapon::sRecordId
            || item->getCellRef().getRefId().serializeText() != mWeapon->mRecordId)
            return false;
        return item->getClass().getEquipmentSkill(*item) == ESM::Skill::LongBlade;
    }


        void PassiveRagdollEntry::triggerFistBob(int beat, bool power)
    {
        const auto& prof = RagdollCore::unarmedStanceProfile(unarmedStance());
        const auto& step = prof.mCombo[static_cast<std::size_t>(std::clamp(beat, 0, 3))];
        mFistBobTimer = power ? 0.34f : 0.24f;
        mFistBobLateral = power ? step.mBobLateral * 1.45f : step.mBobLateral;
        mFistForwardDip = power ? std::max(0.14f, step.mForwardDip * 1.8f) : std::max(0.06f, step.mForwardDip);
    }


        auto PassiveRagdollEntry::unarmedStance() const -> RagdollCore::UnarmedStance
    {
        if (mUnarmedStanceInit)
            return mUnarmedStance;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty())
            return RagdollCore::UnarmedStance::Boxing;
        const bool isBeast = beastParkourRace();
        if (ptr == MWMechanics::getPlayer())
        {
            mUnarmedStance = RagdollCore::defaultPlayerUnarmedStance(isBeast);
            mUnarmedStanceInit = true;
            return mUnarmedStance;
        }
        if (!ptr.getClass().isNpc())
        {
            mUnarmedStance = RagdollCore::UnarmedStance::Brawler;
            mUnarmedStanceInit = true;
            return mUnarmedStance;
        }
        const float h2h = ptr.getClass().getSkill(ptr, ESM::Skill::HandToHand);
        std::string cls;
        if (ptr.getType() == ESM::REC_NPC_)
        {
            cls = ptr.get<ESM::NPC>()->mBase->mClass.serializeText();
            for (char& c : cls)
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        const bool isMonk = cls.find("monk") != std::string::npos || cls.find("pilgrim") != std::string::npos
            || cls.find("acrobat") != std::string::npos;
        const float fight = ptr.getClass().getCreatureStats(ptr).getAiSetting(MWMechanics::AiSetting::Fight).getModified();
        const bool isCivilian = !isMonk
            && (cls.find("commoner") != std::string::npos || cls.find("pauper") != std::string::npos
                || cls.find("merchant") != std::string::npos || cls.find("trader") != std::string::npos
                || cls.find("noble") != std::string::npos || cls.find("publican") != std::string::npos
                || cls.find("bookseller") != std::string::npos || cls.find("clothier") != std::string::npos
                || cls.find("pawnbroker") != std::string::npos || cls.find("savant") != std::string::npos
                || cls.find("scribe") != std::string::npos || cls.find("alchemist") != std::string::npos
                || cls.find("enchanter") != std::string::npos || cls.find("apothecary") != std::string::npos
                || cls.find("farmer") != std::string::npos || cls.find("miner") != std::string::npos
                || cls.find("slave") != std::string::npos || cls.find("gondolier") != std::string::npos
                || cls.find("shipmaster") != std::string::npos || cls.find("caravaner") != std::string::npos
                || cls.find("healer") != std::string::npos || cls.find("priest") != std::string::npos
                || (fight < 35.0f && h2h < 25.0f));
        // Deterministic hash from refId + serial so each NPC has its own persistent style.
        std::uint64_t seed = mSerial * 0x9E3779B97F4A7C15ULL;
        const std::string refId = ptr.getCellRef().getRefId().serializeText();
        for (unsigned char ch : refId)
            seed = seed * 1315423911ULL ^ static_cast<std::uint64_t>(ch);
        mUnarmedStance = RagdollCore::assignNpcUnarmedStance(seed, h2h, isBeast, isMonk, isCivilian);
        mUnarmedStanceInit = true;
        return mUnarmedStance;
    }


    // The grip key (GRIP-05): normal -> half-sword -> murder-stroke ->
    // normal for long blades; bare-handed player uses one unified grounded
    // stance (no G-key stance cycling).
        auto PassiveRagdollEntry::cycleGrip() -> bool
    {
        const bool bareHandsDrawn = (!mWeapon || !mWeapon->mAttached)
            && getPtr().getClass().isActor()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon;
        if (bareHandsDrawn)
            return false;
        const bool half = gripHalfSettings()[0] > 0.0f, murder = gripMurderSettings()[0] > 0.0f;
        if ((!half && !murder) || !longBladeHeld())
            return false;
        const Grip from = mGrip;
        mGrip = mGrip == Grip::Normal ? (half ? Grip::HalfSword : Grip::MurderStroke)
            : mGrip == Grip::HalfSword && murder ? Grip::MurderStroke
                                                 : Grip::Normal;
        mGripRecord = mWeapon->mRecordId;
        // The support hand lets go and takes its new place, latching where
        // it is as after a draw: held to the strict re-grip checks, a
        // claymore's hand going to the blade was refused "too-fast" and
        // "too-far" for 2 s (GRIP-05).
        clearNativeSupportGrip("grip-change");
        mSupportGripTelemetry.mAcquireCount = 0;
        Log(Debug::Info) << "RAGDOLL_GRIP actor=" << getPtr().getCellRef().getRefId() << " weapon=" << mWeapon->mRecordId
                         << " from=" << static_cast<int>(from) << " to=" << static_cast<int>(mGrip)
                         << " two_handed=" << mWeapon->mTwoHanded;
        return true;
    }

    // Back to the normal grip when the long blade is gone (sheathed,
    // dropped, another weapon) or hand control let go of it.
        void PassiveRagdollEntry::checkGrip()
    {
        if (mGrip != Grip::Normal && (!longBladeHeld() || mGripRecord != mWeapon->mRecordId))
        {
            mGrip = Grip::Normal;
            Log(Debug::Info) << "RAGDOLL_GRIP actor=" << getPtr().getCellRef().getRefId() << " reset";
        }
    }


        auto PassiveRagdollEntry::bareFistPlannerActive() const noexcept -> bool
    {
        return mHscActive && mHscStriker && mHscStriker->mFist;
    }

        auto PassiveRagdollEntry::fistHandStriking(std::size_t side) const noexcept -> bool
    {
        return bareFistPlannerActive() && side < 2 && mFistOut.mHands[side].mStriking;
    }

        auto PassiveRagdollEntry::fistHandPeakCommitted(std::size_t side) const noexcept -> bool
    {
        return bareFistPlannerActive() && side < 2 && mFistOut.mHands[side].mPeakCommitted;
    }

        auto PassiveRagdollEntry::fistHandAttacking(std::size_t side) const noexcept -> bool
    {
        if (!bareFistPlannerActive() || side >= 2)
            return false;
        const auto stg = mFistOut.mHands[side].mStage;
        return stg == RagdollCore::FistHandStage::Wind
            || stg == RagdollCore::FistHandStage::Cut
            || stg == RagdollCore::FistHandStage::Hold;
    }

        auto PassiveRagdollEntry::fistHandActive(std::size_t side) const noexcept -> bool
    {
        return bareFistPlannerActive() && side < 2
            && mFistOut.mHands[side].mStage != RagdollCore::FistHandStage::Guard;
    }

        auto PassiveRagdollEntry::fistHandOpenForSweep(std::size_t side) const noexcept -> bool
    {
        if (!bareFistPlannerActive() || side >= 2 || mGuardActive)
            return false;
        const auto& h = mFistOut.mHands[side];
        return h.mStriking
            || h.mStage == RagdollCore::FistHandStage::Cut
            || h.mStage == RagdollCore::FistHandStage::Hold
            || (h.mStage == RagdollCore::FistHandStage::Recover && h.mStageProgress <= 0.22f);
    }

        auto PassiveRagdollEntry::anyFistAttacking() const noexcept -> bool
    {
        return bareFistPlannerActive() && mFistOut.mAnyAttacking;
    }

        auto PassiveRagdollEntry::anyFistActive() const noexcept -> bool
    {
        return bareFistPlannerActive() && mFistOut.mAnyActive;
    }

        auto PassiveRagdollEntry::leftJabExtension() const noexcept -> float
    {
        if (!bareFistPlannerActive())
            return 0.0f;
        const auto& lh = mFistOut.mHands[0];
        if (lh.mStage == RagdollCore::FistHandStage::Cut)
            return std::clamp(lh.mStageProgress, 0.0f, 1.0f);
        if (lh.mStage == RagdollCore::FistHandStage::Hold)
            return 1.0f;
        if (lh.mStage == RagdollCore::FistHandStage::Recover)
            return std::clamp(1.0f - lh.mStageProgress, 0.0f, 1.0f);
        return 0.0f;
    }

        auto PassiveRagdollEntry::attackReadiness() const -> float
    {
        if (!mHscActive)
            return 1.0f;
        if (hudReadyGates())
        {
            if (mReactionV2Step.mWeaponArmBusy && !mHscWasHeld)
                return 0.0f;
            if (mClashLockout > 0.0f)
                return std::clamp(1.0f - mClashLockout / std::max(0.05f, mClashLockoutPeak), 0.0f, 1.0f);
            if (mHscChainsFree)
                return 1.0f;
        }
        switch (mAttackStage)
        {
            case AttackStage::Cut:
                return 0.0f;
            case AttackStage::Recover:
                return std::clamp(mAttackRecover / std::max(0.05f, mHscReturnTime * hscWaitReturn()), 0.0f, 1.0f);
            default:
                return 1.0f;
        }
    }

        void PassiveRagdollEntry::setWristOpening(int side, float open)
    {
        const auto& arm = side == 1 ? mRightArm : mLeftArm;
        const auto& base = mReseatWrist[static_cast<std::size_t>(side)];
        if (!arm || !base || !mRagdoll)
            return;
        static const auto wide_tuned = RagdollCore::tuned<float>([] { return osg::DegreesToRadians(
            std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_HSC_RESEAT_WRIST", 150.0f), 30.0f, 175.0f)); });
        static const auto& wide = wide_tuned.get();
        const auto mix = [open](float a, float b) { return a + (b - a) * open; };
        mRagdoll->setSwingTwistJointLimits(arm->mHand,
            mix(base->mNormalHalfConeAngle, std::max(base->mNormalHalfConeAngle, wide)),
            mix(base->mPlaneHalfConeAngle, std::max(base->mPlaneHalfConeAngle, wide)),
            mix(base->mTwistMinimum, std::min(base->mTwistMinimum, -wide)),
            mix(base->mTwistMaximum, std::max(base->mTwistMaximum, wide)));
    }

        void PassiveRagdollEntry::stepReseat(float duration)
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_RESEAT", 1.0f) > 0.0f; });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || !mRagdoll)
            return;
        const bool twoHands = mWeapon && mWeapon->mTwoHanded && mSupportGrip && mSupportGrip->attached();
        const bool twoHandWeapon = mWeapon && mWeapon->mTwoHanded;
        // Never interrupt a cut, and during wind-up or post-swing/post-clash return
        // tolerate normal heavy/two-handed blade inertia lag so Claymores and Battle Axes
        // recover and re-chamber smoothly without false 0.9s HSC_RESEAT wrist-open stalls.
        const bool winding = mAttackStage == AttackStage::Wind;
        const bool recovering = mAttackStage == AttackStage::Recover;
        const float badHandLim = (winding || recovering) ? (twoHandWeapon ? 28.0f : 20.0f)
                                                         : (twoHandWeapon ? 20.0f : 12.0f);
        const float badWristLim = (winding || recovering) ? (twoHandWeapon ? 115.0f : 85.0f)
                                                          : (twoHandWeapon ? 80.0f : 45.0f);
        const bool bad = mAttackStage != AttackStage::Cut
            && (mChamberHandError > badHandLim || mChamberWristError > badWristLim);
        const bool good = mChamberHandError >= 0.0f && mChamberHandError < (twoHandWeapon ? 14.0f : 8.0f)
            && mChamberWristError >= 0.0f && mChamberWristError < (twoHandWeapon ? 45.0f : 25.0f);
        if (bad)
            mImplausibleTime += duration;
        else if (good)
            mImplausibleTime = 0.0f;
        else
            mImplausibleTime = std::max(0.0f, mImplausibleTime - 0.5f * duration);
        mReseatCooldown = std::max(0.0f, mReseatCooldown - duration);
        const float minImplausible = ((winding || recovering) && twoHandWeapon) ? 0.55f : 0.3f;
        if (mReseatTime <= 0.0f && mReseatEase <= 0.0f && mImplausibleTime > minImplausible && mReseatCooldown <= 0.0f)
        {
            for (int side = 0; side < 2; ++side)
            {
                const auto& arm = side == 1 ? mRightArm : mLeftArm;
                mReseatWrist[static_cast<std::size_t>(side)].reset();
                if (arm && (side == 1 || twoHands))
                    mReseatWrist[static_cast<std::size_t>(side)] = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
            }
            mReseatTime = 0.6f;
            const bool armBehindForReseat = mArmBehindTime[0] > 0.10f || mArmBehindTime[1] > 0.10f;
            mReseatTwisted
                = RagdollCore::reseatNeedsSupportRelease(twoHandWeapon, mChamberWristError, mChamberHandError)
                || (twoHandWeapon && armBehindForReseat);
            ++mReseatCount;
            Log(Debug::Info) << "RAGDOLL_HSC_RESEAT start actor=" << getPtr().getCellRef().getRefId()
                             << " count=" << mReseatCount
                             << " hand_error=" << mChamberHandError << " wrist_error=" << mChamberWristError
                             << " stage=" << static_cast<int>(mAttackStage)
                             << " twisted=" << mReseatTwisted;
        }
        if (mReseatTime > 0.0f)
        {
            mReseatTime -= duration;
            mReseatEase = 1.0f;
            const bool armBehindNow = mArmBehindTime[0] > 0.10f || mArmBehindTime[1] > 0.10f;
            if (mReseatTwisted && !armBehindNow
                && RagdollCore::reseatTwistCleared(0.6f - mReseatTime, mChamberWristError, mChamberHandError))
                mReseatTwisted = false;
        }
        else if (mReseatEase > 0.0f)
            mReseatEase = std::max(0.0f, mReseatEase - duration / 0.3f);
        else
            return;
        for (int side = 0; side < 2; ++side)
            setWristOpening(side, mReseatEase);
        if (mReseatEase <= 0.0f)
        {
            mReseatWrist = {};
            mReseatCooldown = 0.5f;
            mImplausibleTime = 0.0f;
        }
    }

    // Ends a re-seat at once (hand control let go): the limits restored.
        void PassiveRagdollEntry::endReseat()
    {
        if (mReseatEase <= 0.0f && mReseatTime <= 0.0f)
            return;
        for (int side = 0; side < 2; ++side)
            setWristOpening(side, 0.0f);
        mReseatWrist = {};
        mReseatTime = mReseatEase = mImplausibleTime = 0.0f;
    }

    // Attack lines (OPENMW_RAGDOLL_HSC_PATH=1). Design: "KINETIC: Weapon
    // Arm and Elbow Design" (2026-10-02). Build 30/31 had one path with
    // the chamber at the right shoulder, elbow out and up (user: still
    // wrong). The user picked chamber D: overhead, elbow high and forward,
    // blade hanging down the back (tennis racket drop, mace 360 backswing,
    // Meyer's Zornhut), then asked for side slashes and thrusts too.
    // Each attack is a loop: a wind-up route from the guard to its
    // chamber, then a cut route from the chamber through contact to the
    // follow-through (the chop comes over the head, not back down the
    // wind-up). The first drag from the guard picks the attack (up chop,
    // right forehand, left backhand, down thrust); dragging the other way
    // from the chamber cuts; reversing mid-cut retraces the cut. Every key
    // fixes the hand (chest-centre frame: x right, y forward, z up,
    // units), the blade, the elbow's bend direction and the chest's turn
    // together; between keys the hand and chest follow a Catmull-Rom curve
    // and the whole hand rotation is slerped. The edge faces the way the
    // blade moves toward the follow-through; a thrust and the guard name
    // their edge.
    // Hand control is the attack path (OPENMW_RAGDOLL_HSC_PATH is gone,
    // 2026-10-03: its free-hand mode was deleted).
        auto PassiveRagdollEntry::chamberPathMode() -> bool
    { return true; }

    // The fist's lines (user 10-11, FISTS-01 research): the same wheel,
    // punches instead of cuts, thrown with the right hand from a boxer's
    // guard at the chin. "Blade" = the knuckle line; the pole is the
    // elbow. Down = the straight (cross) to the head, up = the overhand,
    // right = the hook, left = the backfist, the low diagonals the
    // uppercut and the body shot, the high ones the long cross and the
    // overhand hook. Hand keys: x right, y forward, z up from the chest
    // centre (units; a forearm is about 25). The straights end past the
    // arm's reach on purpose: a punch is thrown through the target (the
    // solve clamps to the arm, the hand drive pulls the shoulder along;
    // FIST-01: ending at the surface, 2 of 3 clicks fell short).
        auto PassiveRagdollEntry::fistLines() -> const std::array<AttackLine, 8>&
    {
        static const auto lines_tuned = RagdollCore::tuned<std::array<AttackLine, 8>>([] {
            const ChamberKey guard{ 0.0f, { 6.0f, 14.0f, 13.0f }, { 0.1f, 0.55f, 0.83f }, { 0.35f, -0.2f, -0.9f }, 0.0f };
            const auto key = [](float u, JPH::Vec3 hand, JPH::Vec3 knuckles, JPH::Vec3 elbow, float twist) {
                return ChamberKey{ u, hand, knuckles.Normalized(), elbow.Normalized(), twist };
            };
            std::array<AttackLine, 8> unordered{ {
                { "cross", 0.0f, -1.0f, "thrust",
                    { guard, key(1.0f, { 9.0f, 6.0f, 12.0f }, { 0.0f, 0.6f, 0.8f }, { 0.5f, -0.4f, -0.75f }, 0.0f) },
                    { key(0.0f, { 9.0f, 6.0f, 12.0f }, { 0.0f, 0.6f, 0.8f }, { 0.5f, -0.4f, -0.75f }, 0.0f),
                        key(0.5f, { 5.0f, 28.0f, 14.0f }, { -0.1f, 0.95f, 0.3f }, { 0.6f, -0.1f, -0.75f }, -40.0f),
                        key(1.0f, { 0.0f, 56.0f, 15.0f }, { -0.05f, 1.0f, 0.05f }, { 0.7f, 0.0f, -0.7f }, -85.0f) } },
                { "overhand", 0.0f, 1.0f, "chop",
                    { guard, key(1.0f, { 16.0f, 2.0f, 24.0f }, { 0.2f, 0.2f, 0.95f }, { 0.8f, -0.3f, 0.5f }, -20.0f) },
                    { key(0.0f, { 16.0f, 2.0f, 24.0f }, { 0.2f, 0.2f, 0.95f }, { 0.8f, -0.3f, 0.5f }, -20.0f),
                        key(0.5f, { 10.0f, 26.0f, 24.0f }, { -0.1f, 0.9f, 0.4f }, { 0.8f, 0.1f, 0.6f }, -60.0f),
                        key(1.0f, { 2.0f, 50.0f, 12.0f }, { -0.1f, 0.9f, -0.4f }, { 0.75f, 0.2f, 0.6f }, -90.0f) } },
                { "hook", 1.0f, 0.0f, "slash",
                    { guard, key(1.0f, { 22.0f, 8.0f, 13.0f }, { 0.4f, 0.7f, 0.6f }, { 0.9f, -0.4f, -0.1f }, -10.0f) },
                    { key(0.0f, { 22.0f, 8.0f, 13.0f }, { 0.4f, 0.7f, 0.6f }, { 0.9f, -0.4f, -0.1f }, -10.0f),
                        key(0.45f, { 18.0f, 30.0f, 14.0f }, { -0.5f, 0.85f, 0.1f }, { 0.95f, 0.0f, 0.3f }, -80.0f),
                        key(1.0f, { -6.0f, 34.0f, 14.0f }, { -0.95f, 0.3f, 0.0f }, { 0.6f, 0.4f, 0.7f }, -90.0f) } },
                { "backfist", -1.0f, 0.0f, "slash",
                    { guard, key(1.0f, { -6.0f, 12.0f, 14.0f }, { -0.6f, 0.2f, 0.75f }, { 0.4f, -0.5f, -0.75f }, 30.0f) },
                    { key(0.0f, { -6.0f, 12.0f, 14.0f }, { -0.6f, 0.2f, 0.75f }, { 0.4f, -0.5f, -0.75f }, 30.0f),
                        key(0.5f, { 4.0f, 32.0f, 15.0f }, { 0.2f, 0.95f, 0.2f }, { 0.3f, -0.2f, -0.93f }, 60.0f),
                        key(1.0f, { 20.0f, 36.0f, 14.0f }, { 0.9f, 0.4f, 0.1f }, { 0.2f, -0.3f, -0.93f }, 80.0f) } },
                { "uppercut", 1.0f, -1.0f, "thrust",
                    { guard, key(1.0f, { 12.0f, 10.0f, -4.0f }, { 0.1f, 0.4f, 0.9f }, { 0.4f, -0.4f, -0.8f }, 70.0f) },
                    { key(0.0f, { 12.0f, 10.0f, -4.0f }, { 0.1f, 0.4f, 0.9f }, { 0.4f, -0.4f, -0.8f }, 70.0f),
                        key(0.5f, { 7.0f, 24.0f, 8.0f }, { 0.0f, 0.3f, 0.95f }, { 0.3f, -0.1f, -0.95f }, 80.0f),
                        key(1.0f, { 3.0f, 30.0f, 22.0f }, { -0.1f, 0.1f, 1.0f }, { 0.3f, 0.2f, -0.93f }, 85.0f) } },
                { "body", -1.0f, -1.0f, "thrust",
                    { guard, key(1.0f, { 10.0f, 6.0f, 4.0f }, { 0.0f, 0.7f, 0.7f }, { 0.5f, -0.5f, -0.7f }, 0.0f) },
                    { key(0.0f, { 10.0f, 6.0f, 4.0f }, { 0.0f, 0.7f, 0.7f }, { 0.5f, -0.5f, -0.7f }, 0.0f),
                        key(0.5f, { 6.0f, 26.0f, -2.0f }, { -0.1f, 0.95f, 0.1f }, { 0.6f, -0.1f, -0.8f }, -45.0f),
                        key(1.0f, { 2.0f, 52.0f, -8.0f }, { -0.05f, 1.0f, -0.1f }, { 0.7f, 0.0f, -0.7f }, -85.0f) } },
                { "long cross", 1.0f, 1.0f, "thrust",
                    { guard, key(1.0f, { 12.0f, 2.0f, 16.0f }, { 0.2f, 0.4f, 0.9f }, { 0.6f, -0.5f, -0.6f }, 0.0f) },
                    { key(0.0f, { 12.0f, 2.0f, 16.0f }, { 0.2f, 0.4f, 0.9f }, { 0.6f, -0.5f, -0.6f }, 0.0f),
                        key(0.5f, { 6.0f, 28.0f, 17.0f }, { -0.1f, 0.95f, 0.3f }, { 0.7f, -0.1f, -0.7f }, -45.0f),
                        key(1.0f, { 0.0f, 60.0f, 17.0f }, { -0.05f, 1.0f, 0.05f }, { 0.7f, 0.0f, -0.7f }, -85.0f) } },
                { "overhand hook", -1.0f, 1.0f, "chop",
                    { guard, key(1.0f, { 20.0f, 4.0f, 22.0f }, { 0.4f, 0.3f, 0.85f }, { 0.9f, -0.3f, 0.3f }, -20.0f) },
                    { key(0.0f, { 20.0f, 4.0f, 22.0f }, { 0.4f, 0.3f, 0.85f }, { 0.9f, -0.3f, 0.3f }, -20.0f),
                        key(0.5f, { 14.0f, 28.0f, 20.0f }, { -0.4f, 0.85f, 0.2f }, { 0.9f, 0.1f, 0.5f }, -70.0f),
                        key(1.0f, { -4.0f, 36.0f, 12.0f }, { -0.9f, 0.3f, -0.2f }, { 0.6f, 0.4f, 0.7f }, -90.0f) } },
            } };
            std::sort(unordered.begin(), unordered.end(),
                [](const AttackLine& a, const AttackLine& b) { return a.angle() < b.angle(); });
            return unordered;
        });
        static const auto& lines = lines_tuned.get();
        return lines;
    }

        auto PassiveRagdollEntry::attackLines() -> const std::array<AttackLine, 8>&
    {
        static const auto lines_tuned = RagdollCore::tuned<std::array<AttackLine, 8>>([] {
            const ChamberKey guard{ 0.0f, { 8.0f, 24.0f, -8.0f }, { 0.05f, 0.75f, 0.66f }, { 0.3f, 0.1f, -0.95f }, 0.0f,
                { -0.5f, 0.3f, -0.8f } };
            const JPH::Vec3 down(0.0f, 0.0f, -1.0f);
            std::array<AttackLine, 8> unordered{ {
                // Chop from chamber D: 121 deg of elbow, about 49 deg of
                // shoulder rotation (rig 74), wrist about 10 off square.
                { "chop", 0.0f, 1.0f, "chop",
                    { guard,
                        { 0.5f, { 13.0f, 12.0f, 14.0f }, { 0.15f, -0.1f, 0.99f }, { 0.6f, 0.4f, 0.2f }, 22.0f },
                        { 1.0f, { 11.0f, -5.0f, 23.0f }, { -0.1f, -0.45f, -0.89f }, { 0.5f, 0.45f, 0.75f }, 35.0f } },
                    { { 0.0f, { 11.0f, -5.0f, 23.0f }, { -0.1f, -0.45f, -0.89f }, { 0.5f, 0.45f, 0.75f }, 35.0f },
                        // Straight down (user 2026-10-03: "more vertical"; the
                        // Scheitelhau falls "straight down to the top of the
                        // opponent's head", Fiore's fendente "from the teeth
                        // down to the knees" into a low guard, point forward).
                        { 0.3f, { 9.0f, 8.0f, 28.0f }, { 0.0f, -0.3f, 0.95f }, { 0.4f, 0.6f, 0.6f }, 25.0f },
                        { 0.5f, { 6.0f, 24.0f, 14.0f }, { 0.0f, 0.75f, 0.66f }, { 0.4f, 0.4f, -0.8f }, 10.0f },
                        { 0.7f, { 4.0f, 32.0f, 2.0f }, { 0.0f, 0.95f, -0.3f }, { 0.3f, 0.1f, -0.95f }, 0.0f },
                        { 1.0f, { 3.0f, 22.0f, -14.0f }, { 0.05f, 0.6f, -0.8f }, { 0.25f, -0.1f, -0.96f }, -5.0f } } },
                // Forehand slash, right to left at chest height.
                { "forehand", 1.0f, 0.0f, "slash",
                    { guard,
                        { 0.5f, { 14.0f, 14.0f, 6.0f }, { 0.4f, -0.2f, 0.9f }, { 0.6f, 0.3f, -0.75f }, 20.0f },
                        { 1.0f, { 20.0f, 2.0f, 6.0f }, { 0.3f, -0.95f, 0.05f }, { 0.3f, 0.5f, -0.8f }, 35.0f } },
                    { { 0.0f, { 20.0f, 2.0f, 6.0f }, { 0.3f, -0.95f, 0.05f }, { 0.3f, 0.5f, -0.8f }, 35.0f },
                        // The tip swings out round the right side: from
                        // pointing back to forward-left is a 170 deg turn,
                        // and the short way crossed the body (user
                        // 2026-10-02: "it goes the wrong way").
                        { 0.18f, { 19.0f, 12.0f, 5.0f }, { 0.9f, 0.4f, 0.05f }, { 0.35f, 0.4f, -0.85f }, 22.0f },
                        { 0.35f, { 14.0f, 22.0f, 4.0f }, { -0.45f, 0.89f, 0.05f }, { 0.35f, 0.3f, -0.9f }, 10.0f },
                        { 0.65f, { -2.0f, 32.0f, 2.0f }, { -0.8f, 0.6f, 0.0f }, { 0.3f, 0.1f, -0.95f }, -15.0f },
                        // Down and away: level and back across the body,
                        // the blade struck the chest and left arm (LINES-01
                        // follow-through: blade turning 30-100 deg a step).
                        { 1.0f, { -14.0f, 20.0f, -8.0f }, { -0.75f, 0.15f, -0.65f }, { 0.1f, -0.1f, -0.99f }, -35.0f } } },
                // Backhand slash, left to right; a straighter arm (a bent
                // one at the left shoulder needs over 100 deg of inward
                // shoulder rotation).
                { "backhand", -1.0f, 0.0f, "slash",
                    { guard,
                        { 0.5f, { -2.0f, 20.0f, 0.0f }, { -0.3f, 0.3f, 0.9f }, { 0.4f, 0.3f, -0.85f }, -20.0f },
                        { 1.0f, { -12.0f, 18.0f, 6.0f }, { -0.55f, -0.75f, 0.35f }, { 0.3f, 0.2f, -0.93f }, -40.0f } },
                    { { 0.0f, { -12.0f, 18.0f, 6.0f }, { -0.55f, -0.75f, 0.35f }, { 0.3f, 0.2f, -0.93f }, -40.0f },
                        { 0.35f, { -4.0f, 26.0f, 4.0f }, { -0.6f, 0.8f, 0.1f }, { 0.35f, 0.2f, -0.9f }, -15.0f },
                        { 0.65f, { 8.0f, 32.0f, 2.0f }, { 0.75f, 0.65f, 0.0f }, { 0.4f, 0.0f, -0.9f }, 5.0f },
                        // In front of the turned chest: the stance turns it 14 deg
                        // before any key, and with the key's 25 more the shoulder
                        // cone left only a straight arm 4.7 units short (LINES-01).
                        { 1.0f, { 12.0f, 26.0f, -6.0f }, { 0.75f, 0.15f, -0.65f }, { 0.3f, -0.1f, -0.95f }, 10.0f } } },
                // Thrust: draw back by the hip, point on line, then drive
                // straight; the true edge down.
                { "thrust", 0.0f, -1.0f, "thrust",
                    // Drawn back in two steps, the hand not so far behind and
                    // the point lower, the elbow kept down: straight from the
                    // guard in one key the wrist went 53-66 deg past its limit
                    // on the way (FLOW-01 longsword, an extra speed peak in 3
                    // runs of 4).
                    // Deeper (user 10-05: "much more significant, right now
                    // the distance travelled is very short and is not much of
                    // an attack"): the hand drawn back to the hip with the
                    // right shoulder turned back, then driven out with the
                    // shoulder turned forward - 36 units of hand travel
                    // against 22 (build 55's keys: git play-2026-10-05-55).
                    { guard, { 0.5f, { 12.0f, 14.0f, -8.0f }, { 0.0f, 0.95f, 0.3f }, { 0.35f, -0.3f, -0.89f }, 10.0f, down },
                        { 1.0f, { 14.0f, 2.0f, -7.0f }, { 0.0f, 0.97f, 0.25f }, { 0.35f, -0.5f, -0.79f }, 25.0f, down } },
                    { { 0.0f, { 14.0f, 2.0f, -7.0f }, { 0.0f, 0.97f, 0.25f }, { 0.35f, -0.5f, -0.79f }, 25.0f, down },
                        { 0.35f, { 10.0f, 16.0f, -5.0f }, { 0.0f, 0.96f, 0.28f }, { 0.25f, -0.6f, -0.76f }, 10.0f, down },
                        { 1.0f, { 4.0f, 38.0f, 4.0f }, { -0.05f, 0.9f, 0.43f }, { 0.3f, 0.0f, -0.95f }, -30.0f, down } } },
                // The diagonals (user 2026-10-03: up-left, up-right,
                // down-left, down-right; the cut wheel). Oberhau from the
                // right: vom Tag on the right shoulder, down to low left,
                // ending point forward (Liechtenauer's Oberhau ends in a
                // Pflug-like stance).
                { "up-right", 0.7071f, 0.7071f, "chop",
                    { guard,
                        { 0.5f, { 14.0f, 12.0f, 10.0f }, { 0.3f, -0.1f, 0.95f }, { 0.6f, 0.4f, -0.6f }, 20.0f },
                        { 1.0f, { 16.0f, 2.0f, 18.0f }, { 0.2f, -0.7f, 0.68f }, { 0.45f, 0.75f, -0.45f }, 30.0f } },
                    { { 0.0f, { 16.0f, 2.0f, 18.0f }, { 0.2f, -0.7f, 0.68f }, { 0.45f, 0.75f, -0.45f }, 30.0f },
                        { 0.35f, { 10.0f, 22.0f, 14.0f }, { -0.4f, 0.7f, 0.6f }, { 0.4f, 0.4f, -0.8f }, 15.0f },
                        { 0.65f, { 0.0f, 32.0f, 0.0f }, { -0.6f, 0.75f, -0.3f }, { 0.3f, 0.1f, -0.95f }, 0.0f },
                        { 1.0f, { -10.0f, 22.0f, -12.0f }, { -0.6f, 0.3f, -0.75f }, { 0.15f, -0.1f, -0.98f }, -25.0f } } },
                // Oberhau from the left (backhand), high over the left
                // shoulder down to low right.
                { "up-left", -0.7071f, 0.7071f, "chop",
                    { guard,
                        { 0.5f, { 2.0f, 20.0f, 8.0f }, { -0.2f, 0.2f, 0.96f }, { 0.4f, 0.5f, -0.75f }, -15.0f },
                        { 1.0f, { -2.0f, 16.0f, 16.0f }, { -0.3f, -0.6f, 0.74f }, { 0.5f, 0.5f, -0.7f }, -30.0f } },
                    { { 0.0f, { -2.0f, 16.0f, 16.0f }, { -0.3f, -0.6f, 0.74f }, { 0.5f, 0.5f, -0.7f }, -30.0f },
                        { 0.35f, { 0.0f, 26.0f, 12.0f }, { 0.4f, 0.7f, 0.6f }, { 0.4f, 0.4f, -0.8f }, -15.0f },
                        { 0.65f, { 8.0f, 32.0f, 0.0f }, { 0.6f, 0.75f, -0.3f }, { 0.35f, 0.1f, -0.93f }, 5.0f },
                        { 1.0f, { 16.0f, 22.0f, -10.0f }, { 0.6f, 0.3f, -0.75f }, { 0.3f, -0.1f, -0.95f }, 20.0f } } },
                // Unterhau from the right: low by the right hip, rising
                // across to high left (Liechtenauer: from the hip to the
                // opposite shoulder, ending Ochs-like, point forward).
                { "down-right", 0.7071f, -0.7071f, "slash",
                    { guard,
                        { 0.5f, { 12.0f, 18.0f, -12.0f }, { 0.3f, 0.3f, -0.9f }, { 0.4f, 0.0f, -0.9f }, 15.0f },
                        // The arm long by the hip, as in the low side guards
                        // (Alber / Nebenhut, Fiore's coda lunga). Nearer in, the
                        // blade back and down left the wrist only a straight arm
                        // and the hand 9-11 units short (LINES-01 trials).
                        { 1.0f, { 16.0f, 10.0f, -24.0f }, { 0.2f, -0.8f, -0.55f }, { 0.3f, -0.6f, -0.75f }, 20.0f } },
                    { { 0.0f, { 16.0f, 10.0f, -24.0f }, { 0.2f, -0.8f, -0.55f }, { 0.3f, -0.6f, -0.75f }, 20.0f },
                        { 0.35f, { 10.0f, 22.0f, -8.0f }, { -0.3f, 0.8f, -0.5f }, { 0.35f, 0.1f, -0.93f }, 15.0f },
                        { 0.65f, { 2.0f, 30.0f, 8.0f }, { -0.6f, 0.7f, 0.4f }, { 0.35f, 0.1f, -0.93f }, 0.0f },
                        // Ochs-like, the elbow out (Meyer: Ochs with the elbows out).
                        { 1.0f, { -8.0f, 24.0f, 20.0f }, { -0.5f, 0.3f, 0.8f }, { 0.7f, 0.1f, 0.3f }, -20.0f } } },
                // Unterhau from the left: low left, rising to high right
                // (the chamber kept in front: across at the left hip needs
                // about 89 deg of inward shoulder rotation).
                { "down-left", -0.7071f, -0.7071f, "slash",
                    { guard,
                        // The point rolls over to the left and drops: straight
                        // from point-up to point-down (113 deg in one key) the
                        // wrist flipped and the chamber missed 14-16 units in
                        // 2 of 3 runs; split, 6 of 6 held within 0.8.
                        { 0.5f, { 3.0f, 22.0f, -8.0f }, { -0.75f, 0.5f, -0.4f }, { 0.5f, 0.2f, -0.85f }, -15.0f },
                        // Long and low in front, the blade hanging down (across to
                        // the left hip the wrist went 45-65 deg past its limit).
                        { 1.0f, { 2.0f, 20.0f, -22.0f }, { -0.45f, -0.2f, -0.87f }, { 0.7f, 0.0f, -0.7f }, -15.0f } },
                    { { 0.0f, { 2.0f, 20.0f, -22.0f }, { -0.45f, -0.2f, -0.87f }, { 0.7f, 0.0f, -0.7f }, -15.0f },
                        { 0.35f, { -2.0f, 24.0f, -6.0f }, { 0.3f, 0.8f, -0.5f }, { 0.4f, 0.2f, -0.9f }, -15.0f },
                        { 0.65f, { 6.0f, 30.0f, 8.0f }, { 0.6f, 0.7f, 0.4f }, { 0.35f, 0.1f, -0.93f }, 5.0f },
                        { 1.0f, { 18.0f, 26.0f, 22.0f }, { 0.5f, 0.3f, 0.8f }, { 0.9f, -0.3f, 0.3f }, 20.0f } } },
            } };
            // Ordered round the wheel by the wind-up drag's angle (right,
            // up-right, up, up-left, left, down-left, down, down-right), so
            // a drag between two lines blends its neighbours.
            std::array<AttackLine, 8> l = unordered;
            std::sort(l.begin(), l.end(), [](const AttackLine& a, const AttackLine& b) {
                const auto angle = [](const AttackLine& x) {
                    const float t = std::atan2(x.mDragUp, x.mDragRight);
                    return t < -1e-3f ? t + 2.0f * osg::PIf : t;
                };
                return angle(a) < angle(b);
            });
            // Tuning (tests): OPENMW_RAGDOLL_HSC_KEYS = entries separated by
            // ';', each "line,route,index,hx,hy,hz,bx,by,bz,px,py,pz,twist"
            // with route w (wind-up), c (cut) or k (the chamber: the last
            // wind-up key and the first cut key together).
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_KEYS"))
            {
                std::string all(text);
                std::size_t from = 0;
                while (from < all.size())
                {
                    const std::size_t to = std::min(all.find(';', from), all.size());
                    const std::string entry = all.substr(from, to - from);
                    from = to + 1;
                    char name[32] = {}, route = 0;
                    int index = 0;
                    float v[10];
                    if (std::sscanf(entry.c_str(), "%31[^,],%c,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", name, &route, &index,
                            &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9])
                        != 13)
                        continue;
                    for (auto& line : l)
                    {
                        if (std::string(line.mName) != name)
                            continue;
                        const auto set = [&](ChamberKey& k) {
                            k.mHand = JPH::Vec3(v[0], v[1], v[2]);
                            k.mBlade = JPH::Vec3(v[3], v[4], v[5]);
                            k.mPole = JPH::Vec3(v[6], v[7], v[8]);
                            k.mTwistDegrees = v[9];
                        };
                        if (route == 'k')
                        {
                            set(line.mWind.back());
                            set(line.mCut.front());
                        }
                        else
                        {
                            auto& keys = route == 'w' ? line.mWind : line.mCut;
                            if (index >= 0 && index < static_cast<int>(keys.size()))
                                set(keys[static_cast<std::size_t>(index)]);
                        }
                    }
                }
            }
            return l;
        });
        static const auto& lines = lines_tuned.get();
        return lines;
    }

    // The haft stays out of the body (user 10-30, spear and staff:
    // "holding it right now clips the bottom of the weapon through the
    // body"): the wheel's keys are a sword's, whose pommel ends at the
    // hand, so a staff or spear held by its middle ran its butt back
    // through the belly and thighs. Where the haft behind the hand passes
    // within `radius` of the body's upright axis (chest-centre frame, from
    // `top` down to `bottom`, `forward` units ahead of the centre), the
    // butt is turned out about the hand, away from the axis (to the right
    // when it runs straight through), until it clears.
    // OPENMW_RAGDOLL_HSC_HAFT_CLEAR = "on, radius, top, bottom, forward"
    // (on 0 = off; only weapons with more than 15 units behind the hand).
        auto PassiveRagdollEntry::haftClearSettings() -> const std::array<float, 5>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            std::array<float, 5> v{ 1.0f, 20.0f, 10.0f, -80.0f, 6.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_HAFT_CLEAR"))
                std::sscanf(text, "%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // K2_HAFT_GRIP (registry): "share, speed u/s, minimum u" - the support
    // hand slides along a long haft (ragdollcore wheeloutput haftGripTarget).
        auto PassiveRagdollEntry::k2HaftGripSettings() -> const RagdollCore::HaftGripSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::HaftGripSettings>([] {
            std::array<float, 3> v{ 0.0f, 60.0f, 8.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_HAFT_GRIP", v);
            RagdollCore::HaftGripSettings s;
            s.mShare = std::isfinite(v[0]) ? std::clamp(v[0], 0.0f, 1.0f) : 0.0f;
            s.mSpeed = std::isfinite(v[1]) ? std::clamp(v[1], 0.0f, 400.0f) : 60.0f;
            s.mMinimum = std::isfinite(v[2]) ? std::clamp(v[2], 4.0f, 40.0f) : 8.0f;
            return s;
        });
        return value_tuned.get();
    }

    // K2_POINT_AIM (registry): "cone deg, counts a radian, flick counts in 0.2 s" -
    // the player's held spear is carried point-forward and the
    // mouse moves the point (ragdollcore wheelplanner, WheelActor::mPointCone).
        auto PassiveRagdollEntry::k2PointAim() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 0.0f, 1800.0f, 500.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_POINT_AIM", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], 0.0f, 45.0f) : 0.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 100.0f, 10000.0f) : 1800.0f;
            value[2] = std::isfinite(value[2]) ? std::clamp(value[2], 50.0f, 100000.0f) : 500.0f;
            return value;
        });
        return value_tuned.get();
    }

    // K2_POINT_POSE (registry): "right, forward, up, twist deg, draw, reach,
    // grip" - the point guard's weapon hand (chest-centre frame), the
    // chest's turn, its thrust's draw back and reach, the rear hand's
    // distance behind the weapon hand.
        auto PassiveRagdollEntry::k2PointPose() -> const std::array<float, 7>&
    {
        // K2_POINT_POSE, settled (was a switch, "-9,18,-6,-35,6,20,21").
        static constexpr std::array<float, 7> valueSettled{ -9.0f, 18.0f, -6.0f, -35.0f, 6.0f, 20.0f, 21.0f };
        return valueSettled;
    }

    // The long hafts (K2_HAFT_LINES, _CHOP, _NPC, _GUARD, _THRUST, settled):
    // a spear's or wide staff's swings are on the haft's own lines,
    // authored by both hands (ragdollcore cutwheel haftLines), for the
    // player and NPCs alike; its guard is its own, the butt beside the
    // support hip (HSC_HAFT_CLEAR does not turn it); a spear's chop is
    // wound up behind the back and its dragged thrust is side-on.
    // K2_HAFT_PIVOT (registry): share (ragdollcore wheeloutput pivotBetweenHands).
        auto PassiveRagdollEntry::k2HaftPivot() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_HAFT_PIVOT");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.0f;
        });
        return value_tuned.get();
    }

    // K2_FOREARM_ROLL (registry): radians each way.
        auto PassiveRagdollEntry::k2ForearmRoll() -> float
    {
        // K2_FOREARM_ROLL, settled (was a switch, "1.3").
        static constexpr float valueSettled = 1.3f;
        return valueSettled;
    }

        void PassiveRagdollEntry::keepHaftOutOfBody(ChamberPose& pose)
    {
        mHaftClearTurn = 0.0f;
        const auto& s = haftClearSettings();
        if (s[0] <= 0.0f || !mWeapon || !mWeapon->mAttached || hscStriker().mFist)
            return;
        const float butt = mWeapon->mLength - std::max(mWeapon->tipDistanceFromHand(), 0.0f);
        if (mHaftLogged != mWeapon->mRecordId)
        {
            mHaftLogged = mWeapon->mRecordId;
            Log(Debug::Info) << "RAGDOLL_HAFT actor=" << getPtr().getCellRef().getRefId() << " weapon="
                             << mWeapon->mRecordId << " length=" << mWeapon->mLength
                             << " tip=" << mWeapon->tipDistanceFromHand() << " butt=" << butt;
        }
        if (!(butt > 15.0f) || !std::isfinite(butt))
            return;
        const JPH::Vec3 top(0.0f, s[4], s[2]), bottom(0.0f, s[4], s[3]);
        const float radius = s[1];
        const JPH::Vec3 bladeAxis = hscStriker().mBladeAxis;
        const JPH::Vec3 hand = pose.mHand;
        for (int pass = 0; pass < 3; ++pass)
        {
            const JPH::Vec3 blade = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 end = hand - blade * butt;
            // The closest points of the haft (hand -> butt) and the axis.
            const JPH::Vec3 d1 = end - hand, d2 = bottom - top, r = hand - top;
            const float a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r), c = d1.Dot(r), b = d1.Dot(d2);
            const float denominator = a * e - b * b;
            float sParam = denominator > 1e-4f ? std::clamp((b * f - c * e) / denominator, 0.0f, 1.0f) : 0.0f;
            float tParam = std::clamp((b * sParam + f) / e, 0.0f, 1.0f);
            sParam = std::clamp((b * tParam - c) / a, 0.0f, 1.0f);
            const JPH::Vec3 onHaft = hand + d1 * sParam, onAxis = top + d2 * tParam;
            JPH::Vec3 away = onHaft - onAxis;
            away.SetZ(0.0f);
            const float distance = away.Length();
            if (distance >= radius || sParam < 0.05f)
                return;
            away = distance > 1e-3f ? away / distance : JPH::Vec3::sAxisX();
            // Move the butt out so the crossing point clears, the turn
            // about the hand growing as the crossing nears the hand.
            const float push = (radius - distance + 1.0f) / std::max(sParam, 0.25f);
            const JPH::Vec3 newEnd = end + away * push;
            const JPH::Vec3 newBlade = (hand - newEnd).NormalizedOr(blade);
            if (!std::isfinite(newBlade.GetX()))
                return;
            const JPH::Quat turn = JPH::Quat::sFromTo(blade, newBlade);
            pose.mRotation = (turn * pose.mRotation).Normalized();
            mHaftClearTurn += std::acos(std::clamp(blade.Dot(newBlade), -1.0f, 1.0f));
        }
    }

        void PassiveRagdollEntry::beginHscKnock(JPH::Vec3Arg worldOffset, bool endStroke, bool chain)
    {
        if (!mHscActive || worldOffset.IsNearZero())
            return;
        // K2_ARM_STRAIN: a strained arm comes back from a knock as an unskilled one.
        const float control = mSwingStats.mControl * armStrength();
        const float skillLoss = RagdollCore::knockSkillLoss(control);
        mHscKnock = worldOffset;
        mHscKnockTime = 0.0f;
        mHscKnockRecovery = (0.35f + 0.35f * skillLoss) * (chain ? 0.5f : 1.0f);
        mHscKnockAbort = mHscKnockAbort || endStroke;
        mHscKnockChain = endStroke && chain;
        mHscKnockEnded = endStroke;
        mHscKnockHandStart.reset();
        mHscKnockMoved = 0.0f;
        ++mHscKnockCount;
        if (bareFistPlannerActive())
        {
            const JPH::Vec3 chestOff(worldOffset.Dot(mFistRight), worldOffset.Dot(mFistForward),
                worldOffset.Dot(mFistUp));
            mFistPlanner.knockBack(-1, chestOff, endStroke);
        }
        else
            mWheel.beginKnock(worldOffset, endStroke, chain, control);
    }

        auto PassiveRagdollEntry::hscStriker() const -> const HscStriker&
    {
        static const HscStriker none;
        return mHscStriker ? *mHscStriker : none;
    }

    // Bare fists on the wheel (on in the code since build 83;
    // OPENMW_RAGDOLL_HSC_FISTS=0 = the clip punches and the tip controller).
        auto PassiveRagdollEntry::halfSwordFists() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_FISTS", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::shortStriker() const -> bool
    { return hscStriker().mFist || hscStriker().mShortBlade; }

    // The skill of what the right hand strikes with: the weapon's own,
    // Hand-to-hand for bare fists (0 until 11-03, so fists never chained:
    // user "fix fists"), 0 for a lockpick or probe (no skill; getSkill
    // throws on it, which ended every frame early - TOOL-01).
        auto PassiveRagdollEntry::strikerSkill() const -> float
    {
        const auto& inventory = getPtr().getClass().getInventoryStore(getPtr());
        const auto item = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const ESM::RefId skillId
            = item == inventory.end() ? ESM::Skill::HandToHand : item->getClass().getEquipmentSkill(*item);
        return skillId.empty() ? 0.0f : getPtr().getClass().getSkill(getPtr(), skillId);
    }

    // A downed foe (HSC_DOWN_AIM): its chest under 45 units above the floor
    // the fighter stands on - lying or on its knees (a standing chest is
    // 90-100). Measured against the own chest instead, the stoop it causes
    // lifted the foe back over the line (DOWN-01).
    // OPENMW_RAGDOLL_HSC_DOWN_AIM = lowest aim at it, radians (1.3; 0 = off).
        auto PassiveRagdollEntry::downAimSetting() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] { return std::min(weaponDriveSetting("OPENMW_RAGDOLL_HSC_DOWN_AIM", 1.3f), 1.3f); });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::hscFoeDowned() const -> bool
    {
        return downAimSetting() > 0.0f && mHscFoe && std::isfinite(mHscFoe->GetZ())
            && mHscFoe->GetZ() - getPtr().getRefData().getPosition().pos[2] < 45.0f;
    }

        auto PassiveRagdollEntry::fistStaggerRelease() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_FIST_STAGGER_RELEASE", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        return value;
    }

    // A drawn bow, crossbow or thrown weapon is not a striker: its arms
    // play Morrowind's own draw, aim and shot, followed by the body. Its
    // body counted as a sword, so the wheel held an NPC archer's arm in a
    // guard and its bow clips never reached the arm (user 10-31: "an
    // enemy using a bow wasn't playing the correct animations"); the tip
    // controller, the AI guard and the AI strike took it the same way.
    // OPENMW_RAGDOLL_RANGED_CLIPS=0 = the old striker.
        auto PassiveRagdollEntry::rangedWeaponDrawn() const -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_RANGED_CLIPS", 1.0f) > 0.0f; });
        static const auto& value = value_tuned.get();
        if (!value)
            return false;
        if (mWeapon && mWeapon->mAttached && mWeapon->mRanged)
            return true;
        // Ranged weapons and thief tools (lockpicks, probes) do not attach a
        // solid melee mWeapon proxy; check the actor's equipped right-hand slot
        // directly so HSC/unarmed hand control never overrides bow, crossbow,
        // thrown, or lockpick/probe activate animations.
        const MWWorld::Ptr actor = getPtr();
        if (actor.isEmpty() || !actor.getClass().isActor() || !actor.getClass().hasInventoryStore(actor))
            return false;
        const auto& inventory = actor.getClass().getInventoryStore(actor);
        const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (slot == inventory.end())
            return false;
        const auto type = slot->getType();
        if (type == ESM::Lockpick::sRecordId || type == ESM::Probe::sRecordId)
            return true;
        if (type != ESM::Weapon::sRecordId)
            return false;
        const ESM::RefId wtype = slot->get<ESM::Weapon>()->mBase->mData.mType;
        return wtype == ESM::WeaponType::MarksmanBow
            || wtype == ESM::WeaponType::MarksmanCrossbow
            || wtype == ESM::WeaponType::MarksmanThrown;
    }

        auto PassiveRagdollEntry::currentStriker() const -> std::optional<HscStriker>
    {
        if (rangedWeaponDrawn())
            return std::nullopt;
        if (mWeapon && mWeapon->mAttached)
        {
            HscStriker striker;
            striker.mBladeAxis = mWeapon->mBladeAxis;
            striker.mEdgeAxis = mWeapon->mEdgeAxis;
            striker.mTip = std::max(mWeapon->tipDistanceFromHand(), 0.0f);
            // Paced at K2_PACE_FLOOR's weight (the wheel, the route, the hand drive).
            striker.mWeight = mWeapon->mPaceWeight > 0.0f ? mWeapon->mPaceWeight : mWeapon->mItemWeight;
            striker.mTwoHanded = mWeapon->mTwoHanded;
            striker.mWideSpearGrip = mWeapon->mWideSpearGrip;
            striker.mWideStaffGrip = mWeapon->mWideStaffGrip;
            striker.mHeavyAxeOrHammer = mWeapon->mHeavyAxeOrHammer;
            striker.mShortBlade = mWeapon->mShortBlade;
            striker.mShoulderRestStance = mWeapon->mShoulderRestStance;
            striker.mRecordId = mWeapon->mRecordId;
            return striker;
        }
        if (!halfSwordFists() || !mRightArm || !mRagdoll || !mMotorTargetCaptured)
            return std::nullopt;
        // Extract canonical finger/knuckle axis (bladeOut) and thumb-up axis (edgeOut)
        // from the clean neutral standing skeleton whenever available (in Morrowind's
        // neutral standing idle, both arms hang at the sides with palms inward and
        // thumbs pointing forward-inward; extracting from the live idlehandtohand
        // animation rotated the left hand ~90 deg wrong because vanilla's left guard
        // hand is posed differently from the right hand!).
        const auto& pose = mMotorTargetPose.mBodyTransforms;
        if (mRightArm->mHand >= pose.size() || mRightArm->mElbow >= pose.size())
            return std::nullopt;
        const auto extractHandAxes
            = [&](const RagdollArmChain& arm, bool isLeft, JPH::Vec3& bladeOut, JPH::Vec3& edgeOut) {
                  if (arm.mHand >= pose.size() || arm.mElbow >= pose.size())
                      return;
                  const auto standHandRot = mStandingBodyRotations.find(arm.mHand);
                  const auto standHandPos = mStandingBodyPositions.find(arm.mHand);
                  const auto standElbowPos = mStandingBodyPositions.find(arm.mElbow);
                  if (standHandRot != mStandingBodyRotations.end()
                      && standHandPos != mStandingBodyPositions.end()
                      && standElbowPos != mStandingBodyPositions.end())
                  {
                      const JPH::Quat q = standHandRot->second.Normalized();
                      const JPH::Vec3 along = standHandPos->second - standElbowPos->second;
                      bladeOut = (q.Conjugated() * along).NormalizedOr(JPH::Vec3::sAxisX());
                      // In standing neutral idle, both palms face inward toward the thighs
                      // angled ~23.5 deg back so thumbs point (+0.40 inward, +0.9165 forward).
                      // Verified against Morrowind Bip01 L/R Finger0/1/2: yields local -Z on
                      // left hand and local +Z on right hand (< 1 deg error).
                      const JPH::Vec3 thumbModel(isLeft ? 0.40f : -0.40f, 0.9165f, 0.0f);
                      JPH::Vec3 thumbLocal = q.Conjugated() * thumbModel;
                      thumbLocal -= bladeOut * thumbLocal.Dot(bladeOut);
                      edgeOut = thumbLocal.LengthSq() > 1e-4f
                          ? thumbLocal.Normalized()
                          : bladeOut.GetNormalizedPerpendicular();
                      return;
                  }
                  const JPH::Quat q = pose[arm.mHand].mRotation;
                  const JPH::Vec3 along = pose[arm.mHand].mTranslation - pose[arm.mElbow].mTranslation;
                  bladeOut = (q.Conjugated() * along).NormalizedOr(JPH::Vec3::sAxisX());
                  JPH::Vec3 upLocal = q.Conjugated() * JPH::Vec3::sAxisZ();
                  upLocal -= bladeOut * upLocal.Dot(bladeOut);
                  edgeOut = upLocal.LengthSq() > 1e-4f ? upLocal.Normalized() : bladeOut.GetNormalizedPerpendicular();
              };
        HscStriker striker;
        striker.mFist = true;
        extractHandAxes(*mRightArm, false, striker.mBladeAxis, striker.mEdgeAxis);
        if (mLeftArm)
            extractHandAxes(*mLeftArm, true, striker.mLeftBladeAxis, striker.mLeftEdgeAxis);
        else
        {
            striker.mLeftBladeAxis = striker.mBladeAxis;
            striker.mLeftEdgeAxis = striker.mEdgeAxis;
        }
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        striker.mTip = 7.0f * (unit ? 1.0f / std::max(unit->Length(), 1e-3f) : 1.0f);
        striker.mWeight = 8.0f;
        return striker;
    }

        auto PassiveRagdollEntry::stepHalfSwordControl(float duration, const RagdollCore::WeaponSwingProfile& profile,
        const RagdollCore::RagdollProfile& rigProfile) -> bool
    {
        const int mode = halfSwordMode();
        // The striker is fixed while the wheel holds the arm (a fist's
        // knuckle line from the animation pose would follow the punch).
        // Always release the cached striker when a ranged weapon or thief tool
        // is equipped, even when switching straight from bare fists (where
        // mWeapon remains null on both sides of the switch).
        if (rangedWeaponDrawn())
            mHscStriker.reset();
        else if (!mHscActive || !mHscStriker || mHscStriker->mFist != !(mWeapon && mWeapon->mAttached))
            mHscStriker = currentStriker();
        const bool strikerReady = mHscStriker.has_value();
        const bool fist = strikerReady && mHscStriker->mFist;
        const bool driven = mControllerOutput && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const bool eligible = mode > 0 && (isPlayer || (halfSwordNpcs() && kineticHumanoid(getPtr())))
            && mPowered && mRagdoll
            && mRightArm && mCurrentPhysicsPoseCaptured && driven && strikerReady
            // Mode 2 adds the shoulder-rest two-handers (claymore, warhammer,
            // battle axe: FLOW-01 jolts 0-1 against 3-12 under tip control);
            // the spear and staff stay with tip control (user 2026-10-03:
            // "spear and staff were pretty much solved"). Mode 3: all.
            && (mode >= 3 || !(hscStriker().mTwoHanded || hscStriker().mWideSpearGrip)
                || (mode == 2 && hscStriker().mShoulderRestStance))
            // Short blades on the wheel too (user 10-11: "use wheel for
            // both dagger and fists"; on in the code since build 83).
            // OPENMW_RAGDOLL_HSC_DAGGER=0 = the hand drive (build 57's).
            && (fist || !hscStriker().mShortBlade || halfSwordDaggers())
            // A staggering boxer drops the guard (the arms fly out to
            // balance, PGC-03 B4): with the fists held up at the chin a
            // walking body pushed from the front settled in 1.5-1.6 s
            // against 0.6-0.8 with the clip punches' free arms.
            // OPENMW_RAGDOLL_HSC_FIST_STAGGER_RELEASE=0 = keep the guard.
            && !(fist && !mHscWasHeld && fistStaggerRelease() && (mStaggerPosture.active() || mHitStun.active()))
            // Dying NPCs and fighters mid-somersault (including the face-down early
            // half of Rise) release active hand-control so weapons tuck safely across
            // the chest and never wrench behind the back on Rise.
            && !mDying && !getPtr().getClass().getCreatureStats(getPtr()).isDead()
            && !rollHoldsWeaponArms()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon;
        // The native attack a click starts does not take the arm (it
        // played its own swing past the target: FIX-08 guided 0 of 3); the
        // click is this controller's cut. A click pressed and released
        // between two physics steps is still a press.
        mClashLockoutPeak = mClashLockout > 0.0f ? std::max(mClashLockoutPeak, mClashLockout) : 0.0f;
        mClashLockout = std::max(0.0f, mClashLockout - duration);
        // V2: while a reaction has the weapon arm (a stagger, a flung
        // arm) no new attack starts; one already held goes on.
        // K2_AI_STAGGER_CUT: an NPC the AI sends through its stagger.
        mFightThroughGranted = std::max(0.0f, mFightThroughGranted - duration);
        {
            const bool wasSpent = mArmStrain.spent();
            const float recoveryFresh
                = mSwingStats.mFatigue < 0.35f ? (0.55f + 0.45f * std::clamp(mSwingStats.mFatigue / 0.35f, 0.0f, 1.0f)) : 1.0f;
            mArmStrain.step(duration * recoveryFresh, armStrainSettings());
            if (mArmStrain.spent())
                mWheel.openGuard(0.1f); // no block while the arm is spent
            else if (wasSpent)
                Log(Debug::Info) << "RAGDOLL_K2_ARM_STRAIN actor=" << getPtr().getCellRef().getRefId()
                                 << " recovered strain=" << mArmStrain.strain();
        }
        const bool armBusy = mReactionV2Step.mWeaponArmBusy && !mHscWasHeld && mFightThroughGranted <= 0.0f;
        const bool held = mClashLockout <= 0.0f && !armBusy
            && ((mNativeStrikeInput ? mNativeStrikeHeld : mSwingInput.mHeld) || mNativeStrikePressLatch
                || (fist && (mFistInputHeld[0] || mFistInputHeld[1] || mFistInputTap[0] || mFistInputTap[1])));
        // The guard key's block is the tip controller's, except on the
        // attack path, which blocks itself (no change of owner mid-attack).
        // ROLL_STRIKE: the attack button pressed or held during a roll is remembered
        // for a second, for the hand-back. Through the whole roll and its rise (the
        // counter window), not only while the roll holds the arms (a back roll's tap at
        // 0.6 s came after that and was lost), and the button itself (the player's
        // attack flag): a quick tap mid-roll never became `held` here (ROLL-STRIKE-01).
        mRollStrikeBuffer = std::max(0.0f, mRollStrikeBuffer - duration);
        if (!eligible && !fist && getPtr() == MWMechanics::getPlayer()
            && (rollHoldsWeaponArms() || mRollPhase != RollPhase::None || mRollCounterWindow > 0.0f)
            && (held || getPtr().getClass().getCreatureStats(getPtr()).getAttackingOrSpell()))
            mRollStrikeBuffer = 1.0f;
        if (!eligible || (mGuardActive && !held && !(chamberPathMode() && hscBlocks())))
        {
            mHscWasHeld = false;
            mWeaponClickTapLatch = false;
            mFistPlanner.reset();
            mFistSteer.reset();
            mFistOut = {};
            mJabSetupWindow = 0.0f;
            // Only drop stabilized chest height and switch-hitter stance when bare
            // hands are actually sheathed/unequipped, not across brief stagger pauses.
            if (!fist || getPtr().getClass().getCreatureStats(getPtr()).getDrawState() != MWMechanics::DrawState::Weapon)
            {
                mFistCentreOffset.reset();
                mFistSwitchStance.reset();
                mFistSwitchOut = {};
            }
            mFistWorldTarget = { std::nullopt, std::nullopt };
            mFistWorldRot = { std::nullopt, std::nullopt };
            mFistDriveActive = { false, false };
            mFistRecoverActive = { false, false };
            mFistInputHeld = { false, false };
            mFistInputTap = { false, false };
            mFistInputDragRight = { 0.0f, 0.0f };
            mFistInputDragUp = { 0.0f, 0.0f };
            mFistHudActive = false;
            mFistHudCharge = { -1.0f, -1.0f };
            if (mHscActive)
            {
                if (RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
                    Log(Debug::Info) << "RAGDOLL_HSC end powered=" << mPowered << " driven=" << driven
                                     << " attached=" << (mWeapon && mWeapon->mAttached)
                                     << " phase=" << static_cast<int>(mAnimationAttack.mPhase);
                mHscActive = false;
                mK2CutElbowSpeed = 0.0f;
                mHscFistStrike = false;
                mThrustDrive = mThrustDriveWant = 0.0f;
                mHscPreview.clear();
                mSwing.mSwinging = false;
                if (mRightArmTarget && !mRightArmTarget->mBrace)
                {
                    if (rollHoldsWeaponArms())
                        mRightArmTarget.reset();
                    else
                        mRightArmTarget->mReleasing = true;
                }
                if (mLeftArmTarget && !mLeftArmTarget->mBrace && (!mWeapon || !mWeapon->mAttached))
                {
                    if (rollHoldsWeaponArms())
                        mLeftArmTarget.reset();
                    else
                        mLeftArmTarget->mReleasing = true;
                }
                endReseat();
            }
            return false;
        }
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
        const auto leftShoulder = mLeftArm ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder)
                                           : std::nullopt;
        const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
        const auto geometry = mRagdoll->getHingeLegGeometry(mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand);
        const auto reachRange = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const float reachSpan = reachRange ? reachRange->second
            : geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 0.0f;
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!shoulder || !hand || !(reachSpan > 0.0f) || !unit)
            return false;
        const float armLength = reachSpan * unit->Length();
        // Use tipFrame() (rate-limited body yaw mKinematicRootFollowedRotation) for BOTH
        // weapons and bare fists so fast mouse turns NEVER swing fist targets 40-60 deg
        // ahead of the 240 deg/s turning shoulders! Active punches still converge onto the
        // live crosshair ray via aimFist().
        const TipFrame frame = tipFrame();
        const auto toBody = [&](JPH::Vec3Arg v) {
            return JPH::Vec3(v.Dot(frame.mRight), v.Dot(frame.mForward), v.Dot(frame.mUp));
        };
        const auto toWorld = [&](JPH::Vec3Arg v) {
            return frame.mRight * v.GetX() + frame.mForward * v.GetY() + frame.mUp * v.GetZ();
        };
        // The hand moves around the chest centre (between the shoulders, a
        // little lower), not its own shoulder: around the shoulder a guard
        // hand hangs nearly straight down, and turning that about the
        // vertical swung it round behind the hip (DRAG-01 trace: a drag
        // right took the hand from forward 14 to behind).
        JPH::RVec3 centre = (leftShoulder ? *shoulder + (*leftShoulder - *shoulder) * 0.5 : *shoulder)
            - JPH::RVec3(frame.mUp * 6.0f);
        // For player bare fists, anchor the chest frame cleanly to the smooth
        // ragdoll reference position in body-synced yaw:
        //   - Heavy XY damping + tight clamp removes stride sway & turn drift
        //   - Dead-band Z filter ignores tiny ±3.5 u stride bob while tracking
        //     real crouch / stand stance height transitions immediately!
        if (hscStriker().mFist && getPtr() == MWMechanics::getPlayer())
        {
            const JPH::RVec3 refPos = mRagdoll->getReferencePosition();
            const JPH::Vec3 rawOffset = toBody(JPH::Vec3(centre - refPos));
            const JPH::Vec3 clamped(
                std::clamp(rawOffset.GetX(), -1.5f, 1.5f),
                std::clamp(rawOffset.GetY(), -1.5f, 2.5f),
                rawOffset.GetZ());
            if (!mFistCentreOffset)
                mFistCentreOffset = clamped;
            else
            {
                const float aXY = std::min(1.0f, 1.5f * duration);
                const float dz = clamped.GetZ() - mFistCentreOffset->GetZ();
                // Smoothly ramp Z tracking rate from 2.6/s (absorbing tiny BAL3
                // step dips with zero jump) up to 10.0/s for real crouch/stoop
                // height changes so footsteps never kick the fists!
                const float zRamp = std::clamp((std::abs(dz) - 2.5f) / 6.0f, 0.0f, 1.0f);
                const float zSmooth = zRamp * zRamp * (3.0f - 2.0f * zRamp);
                const float aZ = std::min(1.0f, (2.6f + 7.4f * zSmooth) * duration);
                *mFistCentreOffset = JPH::Vec3(
                    mFistCentreOffset->GetX() + (clamped.GetX() - mFistCentreOffset->GetX()) * aXY,
                    mFistCentreOffset->GetY() + (clamped.GetY() - mFistCentreOffset->GetY()) * aXY,
                    mFistCentreOffset->GetZ() + dz * aZ);
            }
            centre = refPos + JPH::RVec3(toWorld(*mFistCentreOffset));
            mHscCentreOffset.reset();
        }
        else if (const auto pelvis = pelvisFrameActive() && mPelvisBodyIndex
                ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex)
                : std::nullopt;
            pelvis && chamberPathMode())
        {
            const JPH::Vec3 measured = toBody(JPH::Vec3(centre - *pelvis));
            // Learned only with the torso helper at rest: learned while it
            // unwound, the guard after a backhand sat 5 units off.
            const bool settled = mAttackStage == AttackStage::Guard && !held
                && std::abs(mHscAssistTwist) + std::abs(mHscAssistLean) + std::abs(mHscAssistRoll) < 0.03f;
            if (!mHscActive || !mHscCentreOffset)
                mHscCentreOffset = measured;
            else if (settled)
                *mHscCentreOffset += (measured - *mHscCentreOffset) * std::min(1.0f, 3.0f * mArmStepDuration);
            centre = *pelvis + JPH::RVec3(toWorld(*mHscCentreOffset));
        }
        else
            mHscCentreOffset.reset();
        // It holds the weapon arm whenever the weapon is out, not only
        // while the button is held: the hand stays where it was left and
        // eases back to the guard, so a drag never starts from another
        // controller's guard (the tip controller's upright blade swung
        // forward and down as every drag began - AIM-02 rest: up -0.17).
        if (!mHscActive)
        {
            // Take the hand from where it is.
            const JPH::Vec3 start = toBody(JPH::Vec3(*hand - centre));
            const JPH::Vec3 dir = start.NormalizedOr(JPH::Vec3::sAxisY());
            mHscAz = std::atan2(dir.GetX(), dir.GetY());
            mHscEl = std::asin(std::clamp(dir.GetZ(), -1.0f, 1.0f));
            mHscPrevious = dir;
            mHscReach = start.Length();
            const auto handRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mRightArm->mHand);
            mHscStartBlade = handRotation ? toBody(*handRotation * hscStriker().mBladeAxis).NormalizedOr(JPH::Vec3::sAxisZ())
                                          : JPH::Vec3::sAxisZ();
            mHscTravel = 0.0f;
            mHscSinceInit = 0.0f;
            mHscRate = 0.0f;
            mHscActive = true;
            mHscReleased = 1.0f;
            mSwing = {};
            // Taking the arm (a draw, the end of a block or a get-up), the
            // attack path starts from the hand, blade and elbow as they are
            // and eases to its guard (the release's return, 0.6 s), arm and
            // weapon together: it began at the guard pose, and the weapon
            // drive pulled the blade there in a few steps.
            const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mElbow);
            if (chamberPathMode() && handRotation && elbow)
            {
                const JPH::Quat bodyToWorld = JPH::Mat44(JPH::Vec4(frame.mRight, 0.0f),
                    JPH::Vec4(frame.mForward, 0.0f), JPH::Vec4(frame.mUp, 0.0f), JPH::Vec4(0.0f, 0.0f, 0.0f, 1.0f))
                                                  .GetQuaternion()
                                                  .Normalized();
                ChamberPose taken;
                taken.mHand = start;
                taken.mRotation = (bodyToWorld.Conjugated() * *handRotation).Normalized();
                taken.mPole = toBody(JPH::Vec3(*elbow - (*shoulder + (*hand - *shoulder) * 0.5)))
                                  .NormalizedOr(JPH::Vec3(0.3f, 0.1f, -0.95f));
                taken.mTwist = 0.0f;
                mAttackStage = AttackStage::Recover;
                mAttackRecover = 0.0f;
                mAttackRecoverFrom = taken;
                mAttackLastPose = taken;
                mChainFrom.reset();
                mAutoAttack = false;
                mWheel.take({ taken.mHand, taken.mPole, taken.mRotation, taken.mTwist });
                if (mRollStrikeBuffer > 0.0f && !fist && !mGuardActive
                    && (mRollPhase != RollPhase::None || mRollCounterWindow > 0.0f))
                {
                    mWheel.primeFromRoll();
                    Log(Debug::Info) << "RAGDOLL_ROLL_STRIKE actor=" << getPtr().getCellRef().getRefId()
                                     << " buffered=" << mRollStrikeBuffer << " held=" << held
                                     << " counter_window=" << mRollCounterWindow;
                }
                mRollStrikeBuffer = 0.0f;
            }
        }
        const bool pressed = held && !mHscWasHeld;
        mHscWasHeld = held;
        // CONNECT-01: every cut (dragged, snapped, clicked or chained) is
        // its own swing, and re-arms the contact episodes a resting or
        // earlier blade had spent. Seen a step after the stage turns.
        {
            const bool cutNow = mAttackStage == AttackStage::Cut;
            if (cutNow && !mHscWasCut && connectSettings().mOn && !pressed)
            {
                ++mSwingIdentity;
                mContactDamage.reset();
            }
            mHscWasCut = cutNow;
            mHscSinceCut = cutNow ? 0.0f : mHscSinceCut + duration;
            // Do not slam the outgoing cut window shut on an early follow-up
            // click while a heavy blade is still mid-follow-through at strike
            // speed (>260 u/s); wait until the blade slows down or winds back.
            const bool outgoingFast = mSwing.mVelocity.Length() > 260.0f;
            if (connectSettings().mWindCloses
                && ((pressed && !outgoingFast)
                    || (mAttackStage == AttackStage::Wind && (!outgoingFast || mAttackWind > 0.25f))))
                mHscSinceCut = 1e9f;
        }
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE") && mAttackStage != mHscTraceStage)
        {
            Log(Debug::Info) << "RAGDOLL_HSC stage " << static_cast<int>(mHscTraceStage) << "->"
                             << static_cast<int>(mAttackStage) << " step=" << mFixedSteps << " held=" << held
                             << " wind=" << mAttackWind << " cut=" << mAttackCut << " flow=" << mFlowU
                             << " tip_speed=" << mSwing.mVelocity.Length() << " swing=" << mSwingIdentity;
            mHscTraceStage = mAttackStage;
        }
        if (pressed)
        {
            mSwing = {};
            ++mSwingIdentity;
            mContactDamage.reset();
            mHscPressTravel = mHscTravel;
            mHscCut = -1.0f;
            mHscCutReach.reset();
        }
        // The attack path is the only mode (consolidation 2026-10-03: the
        // older free-hand mode was no longer reached in play).
        mK2CutElbowSpeed = 0.0f;
        if (hscStriker().mFist)
            return stepPhysicalFists(duration, profile, rigProfile, held, pressed, centre, frame, armLength);
        return stepK2Wheel(duration, profile, rigProfile, held, centre, frame, armLength);
    }


        auto PassiveRagdollEntry::currentWeaponArchetype() const -> RagdollCore::WeaponArchetype
    {
        RagdollCore::WeaponArchetypeTraits traits;
        if (mHscStriker && !mHscStriker->mFist)
        {
            traits.mTwoHanded = mHscStriker->mTwoHanded;
            traits.mHeavyAxeOrHammer = mHscStriker->mHeavyAxeOrHammer;
            traits.mSpear = mHscStriker->mWideSpearGrip || mHscStriker->mWideStaffGrip;
            traits.mShortBlade = mHscStriker->mShortBlade;
        }
        else if (mWeapon && mWeapon->mAttached)
        {
            traits.mTwoHanded = mWeapon->mTwoHanded;
            traits.mHeavyAxeOrHammer = mWeapon->mHeavyAxeOrHammer;
            traits.mSpear = mWeapon->mWideSpearGrip || mWeapon->mWideStaffGrip;
            traits.mShortBlade = mWeapon->mShortBlade;
        }
        if (mWeapon && mWeapon->mAttached)
            traits.mBlunt = mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt;
        traits.mHasShield = static_cast<bool>(mShield);
        return RagdollCore::classifyWeaponArchetype(traits);
    }


    // Phase 3 + Arcadey H2H: Footwork-coupled strike lunge velocity (horizontal u/s)
    // fed into Footfall and BAL3 during late wind-up and active cut so BOTH
    // heavy weapon cuts AND boxing punches step the lead foot cleanly into range!
        auto PassiveRagdollEntry::currentStrikeLungeVelocity() const -> JPH::Vec3
    {
        if (!mPowered || !mHscActive || !currentBodyLifecycle().mAllowsLocomotionLead)
            return JPH::Vec3::sZero();
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        JPH::Vec3 fwd(std::sin(yaw), std::cos(yaw), 0.0f);
        float distToFoe = 90.0f;
        bool hasFoe = false;
        if (mHscFoe && mSituationKnown)
        {
            const JPH::Vec3 toFoe(*mHscFoe - mSituationCom);
            const float flat = std::hypot(toFoe.GetX(), toFoe.GetY());
            if (flat > 1.0f)
            {
                distToFoe = flat;
                hasFoe = true;
                if (!isPlayer || (flat <= 115.0f && toFoe.Dot(fwd) > 0.35f * flat))
                    fwd = JPH::Vec3(toFoe.GetX() / flat, toFoe.GetY() / flat, 0.0f);
            }
        }
        const JPH::Vec3 right(fwd.GetY(), -fwd.GetX(), 0.0f);

        // Bare-hand Footfall-coupled boxing step-in!
        if (bareFistPlannerActive())
        {
            if (mFistOut.mLungeHand < 0 || (!mFistOut.mLungeInWind && !mFistOut.mLungeInCut))
                return JPH::Vec3::sZero();
            if (isPlayer)
            {
                // Player gets magnetic forward step-in unless actively backpedaling.
                const auto& mv = getPtr().getClass().getMovementSettings(getPtr());
                if (mv.mPosition[1] < -0.25f)
                    return JPH::Vec3::sZero();
                if (!hasFoe && mv.mPosition[1] <= 0.25f)
                    return JPH::Vec3::sZero();
            }
            RagdollCore::StrikeLungeInput lungeIn;
            lungeIn.mArchetype = RagdollCore::WeaponArchetype::Unarmed;
            lungeIn.mWheelAngle = 1.5707963f;
            lungeIn.mWindProgress = mFistOut.mLungeWindProgress;
            lungeIn.mCutProgress = mFistOut.mLungeCutProgress;
            lungeIn.mInWind = mFistOut.mLungeInWind;
            lungeIn.mInCut = mFistOut.mLungeInCut;
            lungeIn.mDistanceToFoe = hasFoe ? distToFoe : 68.0f;
            lungeIn.mWeaponReach = 46.0f;
            lungeIn.mForward = fwd;
            lungeIn.mRight = right;
            JPH::Vec3 lunge = RagdollCore::computeStrikeLungeVelocity(lungeIn);
            // Add subtle lateral slip-step into hooks for dynamic footwork feel.
            if (std::abs(mFistOut.mLungeSideBias) > 0.05f && lunge.LengthSq() > 1.0f)
                lunge += right * (mFistOut.mLungeSideBias * lunge.Length() * 0.28f);
            const float punchWeight = mFistOut.mLungeIsJab
                ? 0.55f
                : (0.85f + 0.35f * std::clamp(mFistOut.mLungePower, 0.0f, 1.0f));
            const float cfgScale = RagdollCore::activeKineticCombatConfig().mFistLungeScale;
            return lunge * (punchWeight * cfgScale * (isPlayer ? 0.72f : 0.92f));
        }

        if (!mWeapon || !mWeapon->mAttached)
            return JPH::Vec3::sZero();
        const RagdollCore::WheelStage stg = mWheel.stage();
        const bool inWind = stg == RagdollCore::WheelStage::Wind;
        const bool inCut = stg == RagdollCore::WheelStage::Cut;
        if (!inWind && !inCut)
            return JPH::Vec3::sZero();
        if (isPlayer)
        {
            // Player keeps manual WASD root control unless pressing forward into a cut.
            const auto& mv = getPtr().getClass().getMovementSettings(getPtr());
            if (mv.mPosition[1] <= 0.25f)
                return JPH::Vec3::sZero();
        }
        RagdollCore::StrikeLungeInput lungeIn;
        lungeIn.mArchetype = currentWeaponArchetype();
        lungeIn.mWheelAngle = inCut ? mWheel.cutAngle() : mWheel.angle();
        lungeIn.mWindProgress = mWheel.wind();
        lungeIn.mCutProgress = mWheel.cut();
        lungeIn.mInWind = inWind;
        lungeIn.mInCut = inCut;
        lungeIn.mDistanceToFoe = distToFoe;
        lungeIn.mWeaponReach = std::max(35.0f, mWeapon->tipDistanceFromHand() + 28.0f);
        lungeIn.mForward = fwd;
        lungeIn.mRight = right;
        JPH::Vec3 lunge = RagdollCore::computeStrikeLungeVelocity(lungeIn);
        if (isPlayer)
            lunge *= 0.45f; // gentle forward weight-shift assist on W + swing
        return lunge;
    }


    // One line per NPC click: whether it opens, its line, and the read
    // (first motion to mid-cut) the foe has to parry it.
        void PassiveRagdollEntry::logNpcStrike(const RagdollCore::WheelEvents& events)
    {
        Log(Debug::Info) << "RAGDOLL_STRIKE actor=\"" << getPtr().getCellRef().getRefId() << "\" role="
                         << (mStrikeClickOpener ? "opener" : "follow")
                         << " type=" << getPtr().getClass().getCreatureStats(getPtr()).getAttackType()
                         << " line=" << std::lround(osg::RadiansToDegrees(events.mClickAngle))
                         << " read=" << mWheel.clickRead() << " combo=" << mWheel.comboLeft()
                         << " feint_free=" << mWheel.openerSwing();
        // An unarmed click's punch (R3 Fists reads these).
        if (events.mPunch)
            Log(Debug::Info) << "RAGDOLL_STRIKE_PUNCH actor=\"" << getPtr().getCellRef().getRefId()
                             << "\" hand=" << (events.mPunchHand == RagdollCore::FistHand::Left ? "left" : "right")
                             << " kind=" << RagdollCore::fistLineName(events.mPunchKind)
                             << " power=" << events.mPunchPower;
    }

        float PassiveRagdollEntry::aiCombatSkill() const
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return 0.0f;
        // Creatures fight with their Combat specialization stat (Creature::getSkill
        // maps Combat skills such as LongBlade to mData.mCombat), even when they
        // lack an inventory store or carry a Stealth-spec weapon.
        if (!ptr.getClass().isNpc())
            return ptr.getClass().getSkill(ptr, ESM::Skill::LongBlade);
        return ptr.getClass().hasInventoryStore(ptr) ? strikerSkill() : 0.0f;
    }

        float PassiveRagdollEntry::aiThreatRank() const
    {
        if (!RagdollCore::aiThreatEnabled())
            return 0.0f;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor())
            return 0.0f;
        const float level = static_cast<float>(ptr.getClass().getCreatureStats(ptr).getLevel());
        return RagdollCore::threatRank(level, aiCombatSkill());
    }

        float PassiveRagdollEntry::aiThreatApex() const
    {
        if (!RagdollCore::aiThreatEnabled())
            return 0.0f;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor())
            return 0.0f;
        const float level = static_cast<float>(ptr.getClass().getCreatureStats(ptr).getLevel());
        return RagdollCore::threatApex(level, aiCombatSkill());
    }

        float PassiveRagdollEntry::aiWeakFactor() const
    {
        if (!RagdollCore::aiThreatEnabled())
            return 0.0f;
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor())
            return 0.0f;
        const float level = static_cast<float>(ptr.getClass().getCreatureStats(ptr).getLevel());
        return RagdollCore::weakFighterFactor(level, aiCombatSkill());
    }

        void PassiveRagdollEntry::beginAiStrikeTrack(int level, float rank, float gap)
    {
        if (mStrikeTrackActive)
            finishAiStrikeTrack(
                mStrikeTrackMadeCut
                    ? (mStrikeTrackGuardedOnce ? RagdollCore::StrikeOutcome::Guarded : RagdollCore::StrikeOutcome::Short)
                    : RagdollCore::StrikeOutcome::NotMade);
        mStrikeTrackActive = true;
        mStrikeTrackLevel = level;
        mStrikeTrackRank = std::isfinite(rank) ? std::clamp(rank, 0.0f, 1.0f) : 0.0f;
        mStrikeTrackGap = std::isfinite(gap) ? std::max(0.0f, gap) : 0.0f;
        mStrikeTrackAge = 0.0f;
        mStrikeTrackPostCut = 0.0f;
        mStrikeTrackClicked = false;
        mStrikeTrackMadeCut = false;
        mStrikeTrackGuardedOnce = false;
    }

        void PassiveRagdollEntry::finishAiStrikeTrack(RagdollCore::StrikeOutcome outcome)
    {
        if (!mStrikeTrackActive)
            return;
        mStrikeTrackActive = false;
        ++mStrikeResultAttacks;
        switch (outcome)
        {
            case RagdollCore::StrikeOutcome::Touched: ++mStrikeResultTouched; break;
            case RagdollCore::StrikeOutcome::Guarded: ++mStrikeResultGuarded; break;
            case RagdollCore::StrikeOutcome::Interrupted: ++mStrikeResultInterrupted; break;
            case RagdollCore::StrikeOutcome::Short: ++mStrikeResultShort; break;
            case RagdollCore::StrikeOutcome::NotMade:
            case RagdollCore::StrikeOutcome::None:
                ++mStrikeResultNotMade;
                break;
        }
        char nums[96];
        std::snprintf(nums, sizeof(nums), " level=%d rank=%.2f gap=%.1f result=%s", mStrikeTrackLevel, mStrikeTrackRank,
            mStrikeTrackGap, RagdollCore::strikeOutcomeName(outcome));
        Log(Debug::Info) << "RAGDOLL_STRIKE_RESULT actor=" << getPtr().getCellRef().getRefId() << nums;
    }

        void PassiveRagdollEntry::tickAiStrikeTrack(float dt)
    {
        if (mNpcLastStrikeGuarded)
        {
            mNpcLastGuardedAge += dt;
            if (mNpcLastGuardedAge >= 4.0f)
                mNpcLastStrikeGuarded = false;
        }
        if (!mStrikeTrackActive || !(dt > 0.0f))
            return;
        mStrikeTrackAge += dt;
        if (mControllerOutput)
        {
            using Mode = RagdollCore::ActiveControllerMode;
            const Mode mode = mControllerOutput->mMode;
            if (mode == Mode::Falling || mode == Mode::Fallen)
            {
                finishAiStrikeTrack(RagdollCore::StrikeOutcome::Interrupted);
                return;
            }
        }
        if (mHscActive)
        {
            if (mAttackStage == AttackStage::Wind)
                mStrikeTrackClicked = true;
            else if (mAttackStage == AttackStage::Cut)
            {
                mStrikeTrackClicked = true;
                mStrikeTrackMadeCut = true;
                mStrikeTrackPostCut = 0.0f;
            }
            if (mStrikeTrackMadeCut && (mAttackStage == AttackStage::Recover || mAttackStage == AttackStage::Guard))
            {
                mStrikeTrackPostCut += dt;
                if (mStrikeTrackPostCut >= 0.08f)
                {
                    finishAiStrikeTrack(mStrikeTrackGuardedOnce ? RagdollCore::StrikeOutcome::Guarded
                                                                : RagdollCore::StrikeOutcome::Short);
                    return;
                }
            }
            else if (!mStrikeTrackMadeCut && mStrikeTrackClicked && mAttackStage == AttackStage::Guard
                && mStrikeTrackAge > 0.08f)
            {
                const bool interrupted = mSinceInterrupt < 0.35f || mHitStun.active() || mStaggerPosture.active();
                finishAiStrikeTrack(
                    interrupted ? RagdollCore::StrikeOutcome::Interrupted : RagdollCore::StrikeOutcome::NotMade);
                return;
            }
            else if (!mStrikeTrackClicked && mStrikeTrackAge >= 0.45f)
            {
                finishAiStrikeTrack(RagdollCore::StrikeOutcome::NotMade);
                return;
            }
        }
        if (mStrikeTrackAge >= 2.2f)
        {
            finishAiStrikeTrack(
                mStrikeTrackMadeCut
                    ? (mStrikeTrackGuardedOnce ? RagdollCore::StrikeOutcome::Guarded : RagdollCore::StrikeOutcome::Short)
                    : RagdollCore::StrikeOutcome::NotMade);
        }
    }


    // Tests only (AIM-05, playerclickline.hpp): the player's click line; NaN = the game's own.
    static float sPlayerClickLineOverride = std::numeric_limits<float>::quiet_NaN();

    void setPlayerClickLineOverride(float angle)
    {
        sPlayerClickLineOverride = angle;
    }

    float playerClickLineOverride()
    {
        return sPlayerClickLineOverride;
    }

    // The click's line (the intent stage, still here until NPCs move):
    // Morrowind's attack type or the movement keys for the player, the
    // turn and the open line for an NPC, the weapon's own rules, the
    // diagonal toward a foe off to one side.
        auto PassiveRagdollEntry::wheelClickLine(JPH::RVec3Arg centre, const TipFrame& frame, bool nativeStarted, bool spearThrusts,
        bool spearSwings) -> float
    {
        const auto& movement = getPtr().getClass().getMovementSettings(getPtr());
        const float side = movement.mPosition[0], forward = movement.mPosition[1];
        float angle = osg::PIf * 0.5f;
        const std::string& nativeType = mAnimationAttack.mAttackType;
        const bool player = getPtr() == MWMechanics::getPlayer();
        if (player && std::isfinite(playerClickLineOverride()))
            return playerClickLineOverride();
        if (!player)
        {
            const bool opener = mStrikeOpener && mJabCount == mStrikeOpenerJabs;
            mStrikeOpener = false; // the combo's clicks follow
            mStrikeClickOpener = opener;
            const unsigned turn = opener ? 0u : mNpcLineTurn++;
            const float q = osg::PIf * 0.25f;
            const std::array<float, 4> slashes{ 0.0f, osg::PIf, 7.0f * q, 5.0f * q };
            const std::array<float, 3> chops{ osg::PIf * 0.5f, q, 3.0f * q };
            const std::array<float, 8> all{ 0.0f, osg::PIf * 0.5f, osg::PIf, q, osg::PIf * 1.5f, 3.0f * q, 7.0f * q,
                5.0f * q };
            const float* lines = all.data();
            int count = 8;
            if (nativeType == "thrust")
            {
                angle = osg::PIf * 1.5f;
                // Let versatile swords mix diagonal cuts & slashes around the foe's
                // guard on follow-ups instead of spamming center thrusts 88% of the time.
                if (!opener && !spearThrusts && !hscStriker().mShortBlade && (turn % 3 != 0))
                {
                    angle = all[turn % 8];
                    lines = all.data();
                    count = 8;
                }
                else
                {
                    count = 0;
                }
            }
            else if (nativeType == "slash")
            {
                angle = slashes[turn % 4];
                lines = slashes.data();
                count = 4;
            }
            else if (nativeType == "chop")
            {
                angle = chops[turn % 3];
                lines = chops.data();
                count = 3;
            }
            else
                angle = all[turn % 8];
            // The opener: the fighter's own line of those its attack type
            // allows. An NPC's native type is not published here, so the
            // type the AI fixed for the opener (aicombat, CreatureStats) picks
            // the lines: the cut the player sees is the type it is paid as
            // (trial attacks2: a "thrust" opener came down line 180).
            // Phase 3: Physics-owned learnable 3-step weapon strings per
            // weapon archetype, with readable wind-up per archetype!
            float authoredMinWind = mStrikeOpenerWind;
            const bool usingWeaponStrings = !hscStriker().mFist && mWeapon && mWeapon->mAttached;
            if (usingWeaponStrings)
            {
                const RagdollCore::WeaponArchetype arch = currentWeaponArchetype();
                RagdollCore::WeaponStringStep strStep;
                mNpcWeaponStrings.next(arch, mStrikeOpenerKey, opener, strStep);
                angle = strStep.mWheelAngle;
                authoredMinWind = std::max(authoredMinWind, strStep.mMinWindSeconds);
                if (spearThrusts)
                {
                    count = 0;
                    angle = osg::PIf * 1.5f;
                }
            }
            else if (opener)
            {
                const std::string_view aiType = getPtr().getClass().getCreatureStats(getPtr()).getAttackType();
                const unsigned key = mStrikeOpenerKey;
                if (aiType == "thrust")
                    angle = osg::PIf * 1.5f;
                else if (aiType == "slash")
                    angle = slashes[key % 4];
                else if (aiType == "chop")
                    angle = chops[key % 3];
                else if (count > 0)
                    angle = lines[key % static_cast<unsigned>(count)];
            }
            if (opener)
                mWheel.markNpcOpener(authoredMinWind);
            const float threatRank = aiThreatRank();
            const bool hasCustomPace = threatRank > 0.0f
                || std::abs(mPendingStrikePlan.mWindScale - 1.0f) > 1e-3f
                || std::abs(mPendingStrikePlan.mChamberHoldScale - 1.0f) > 1e-3f
                || std::abs(mPendingStrikePlan.mCutTimeScale - 1.0f) > 1e-3f
                || std::abs(mPendingStrikePlan.mReleaseHoldScale - 1.0f) > 1e-3f;
            if (hasCustomPace)
            {
                mWheel.setNpcStrikePace(mPendingStrikePlan.mWindScale, mPendingStrikePlan.mChamberHoldScale,
                    mPendingStrikePlan.mCutTimeScale, mPendingStrikePlan.mMinWindCap,
                    mPendingStrikePlan.mReleaseHoldScale);
                mNpcStrikeFullPower = threatRank > 0.0f && mPendingStrikePlan.mFullWindUp;
            }
            else
            {
                mWheel.setNpcStrikePace(1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
                mNpcStrikeFullPower = false;
            }
            // AI-02 item 4: a skilled fighter cuts the line its foe's guard
            // leaves open (OPENMW_RAGDOLL_AI_LINES).
            static const auto aiLines_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                std::array<float, 2> value{ -1.0f, -1.0f };
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_LINES");
                if (text && std::string_view(text) != "0")
                {
                    value = { 0.2f, 0.8f };
                    std::sscanf(text, "%f,%f", &value[0], &value[1]);
                }
                return value;
            });
            const auto& aiLines = aiLines_tuned.get();
            if (aiLines[0] >= 0.0f && count > 0 && mHscFoe && !opener)
            {
                RagdollCore::LineChoiceInput choice;
                choice.mLines = lines;
                choice.mCount = count;
                choice.mGuardZone = mHscFoeGuardZone;
                if (mHscFoeBlade)
                {
                    choice.mBladeKnown = true;
                    choice.mBladeX = mHscFoeBlade->GetX();
                    choice.mBladeZ = mHscFoeBlade->GetZ();
                }
                choice.mRecent[0] = mNpcRecentLines[0];
                choice.mRecent[1] = mNpcRecentLines[1];
                const float control = RagdollCore::controlRank(mSwingStats.mControl);
                choice.mBestChance = aiLines[0] + (aiLines[1] - aiLines[0]) * control;
                const std::uint64_t hash = (mSerial * 0x9E3779B97F4A7C15ull) ^ (turn * 0xBF58476D1CE4E5B9ull);
                choice.mDraw = static_cast<float>((hash >> 17) % 10000) / 10000.0f;
                choice.mTurnLine = angle;
                angle = RagdollCore::chooseAttackLine(choice);
            }
            // K2_THREAT: never swing into a raised guard twice; go round it
            // with another side or a thrust (close shoves run in updateNpcShoves).
            if (threatRank > 0.0f && mHscFoe && mStrikeAwayLine < 0.0f)
            {
                RagdollCore::ThreatGuardCounterInput counterIn;
                counterIn.mRank = threatRank;
                counterIn.mFoeGuarding = mHscFoeGuardZone >= 0;
                counterIn.mFoeGuardZone = mHscFoeGuardZone;
                counterIn.mLastStrikeGuarded = mNpcLastStrikeGuarded;
                counterIn.mLastGuardedAngle = mNpcLastGuardedAngle;
                counterIn.mPlannedAngle = angle;
                const JPH::Vec3 toFoe(*mHscFoe - centre);
                counterIn.mDistance = std::hypot(toFoe.GetX(), toFoe.GetY());
                counterIn.mFatigue = mSwingStats.mFatigue;
                counterIn.mSinceShove = 0.0f; // shoves fire between strikes, not mid-click
                counterIn.mSpearThrusts = spearThrusts;
                const std::uint64_t hash
                    = (mSerial * 0x9E3779B97F4A7C15ull) ^ ((mWheel.swing() + turn + 1u) * 0x94D049BB133111EBull);
                counterIn.mRoll = static_cast<float>((hash >> 17) % 10000) / 10000.0f;
                const auto counter = RagdollCore::threatCounterRaisedGuard(counterIn);
                if (counter.mAction == RagdollCore::ThreatGuardCounter::OtherSide
                    || counter.mAction == RagdollCore::ThreatGuardCounter::Thrust)
                    angle = counter.mAngle;
            }
            if (mStrikeAwayLine >= 0.0f)
                angle = mStrikeAwayLine;
            // Against a downed/paralyzed target on the floor, convert flat
            // horizontal and diagonal slashes into straight vertical chops
            // or downward thrusts so the blade reaches the prone body and
            // does not sweep laterally into flanking allies.
            if (hscFoeDowned())
            {
                const bool steepChop = std::abs(angle - osg::PIf * 0.5f) <= 0.25f;
                const bool downwardThrust = std::abs(angle - osg::PIf * 1.5f) <= 0.25f;
                if (!steepChop && !downwardThrust)
                {
                    if (hscStriker().mShortBlade || spearThrusts)
                        angle = osg::PIf * 1.5f;
                    else
                        angle = osg::PIf * 0.5f;
                }
            }
            if (usingWeaponStrings)
            {
                const float finalAngle = spearThrusts ? (osg::PIf * 1.5f) : angle;
                const std::string_view cutType = RagdollCore::weaponAttackTypeForAngle(finalAngle);
                getPtr().getClass().getCreatureStats(getPtr()).setAttackType(std::string(cutType));
                mAnimationAttack.mAttackType = std::string(cutType);
            }
            mNpcRecentLines[1] = mNpcRecentLines[0];
            mNpcRecentLines[0] = angle;
        }
        else if (nativeStarted && !nativeType.empty())
            angle = nativeType == "thrust" ? osg::PIf * 1.5f
                : nativeType == "slash"    ? (side < -0.3f ? osg::PIf : 0.0f)
                                           : osg::PIf * 0.5f;
        else if (mNativeThrust || (std::abs(forward) > 0.3f && std::abs(forward) >= std::abs(side)))
            angle = osg::PIf * 1.5f;
        else if (side > 0.3f)
            angle = 0.0f;
        else if (side < -0.3f)
            angle = osg::PIf;
        if (spearThrusts)
            angle = osg::PIf * 1.5f;
        if (mMurder)
            angle = osg::PIf * 0.5f;
        // A fist's, a dagger's and a swinging spear's standing click thrusts.
        if ((hscStriker().mFist || hscStriker().mShortBlade || spearSwings) && player
            && std::abs(angle - osg::PIf * 0.5f) < 1e-3f)
            angle = osg::PIf * 1.5f;
        // A chop at a foe off to one side comes down the diagonal toward it
        // (HSC_CLICK_SIDE 8, 18 deg).
        static const auto clickSides_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 8.0f, 18.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_CLICK_SIDE"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        const auto& clickSides = clickSides_tuned.get();
        if (std::min(clickSides[0], clickSides[1]) > 0.0f && !player && mHscFoe
            && std::abs(angle - osg::PIf * 0.5f) < 1e-3f)
        {
            const JPH::Vec3 toFoe(*mHscFoe - centre);
            float azimuth = std::atan2(toFoe.Dot(frame.mRight), toFoe.Dot(frame.mForward));
            if (!std::isfinite(azimuth))
                azimuth = 0.0f;
            if (azimuth < -osg::DegreesToRadians(clickSides[0]) && azimuth > -osg::DegreesToRadians(45.0f))
                angle = osg::PIf * 0.25f;
            else if (azimuth > osg::DegreesToRadians(clickSides[1]) && azimuth < osg::DegreesToRadians(45.0f))
                angle = osg::PIf * 0.75f;
        }
        return angle;
    }

}
