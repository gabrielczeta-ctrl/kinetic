// PassiveRagdollEntry: armdrive implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 9 of 12: leg feed-forward, the arms' and weapon's drive, fists and hand drive.
    // Leg feed-forward on the kinematic-root route. A position motor is a
    // damped spring toward a target that is assumed to stand still, so
    // behind a moving target it trails by about 2 * damping / frequency
    // of the target's speed: with the authored 8 Hz legs a swinging thigh
    // ran 12-13 degrees late and the foot 10-16 units behind its clip
    // (2026-09-18), landed short and scuffed. Feeding each joint the
    // clip's own relative angular velocity makes the damping act on the
    // tracking error instead of on the motion itself.
    //
    // The velocities are sampled in model space: the clip pose changes
    // once per render frame while the actor can turn on every fixed
    // step, and world-space sampling would book that turn as joint
    // motion and then divide a whole frame's pose change by one step.
        void PassiveRagdollEntry::applyLegFeedForward(float duration)
    {
        static const auto gain_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_FEEDFORWARD");
            const float value = text ? static_cast<float>(std::atof(text)) : 1.0f;
            return std::isfinite(value) ? std::clamp(value, -2.0f, 2.0f) : 1.0f;
        });
        static const auto& gain = gain_tuned.get();
        if (gain == 0.0f || !mPelvisBodyIndex || !std::isfinite(duration) || duration <= 0.0f)
            return;
        const auto& target = mMotorTargetPose.mBodyTransforms;
        const auto sample = [&](std::size_t body) -> std::optional<JPH::Vec3> {
            if (body >= target.size())
                return std::nullopt;
            return sampleAngularVelocity(mLegAnimationVelocity[body], target[body].mRotation, duration);
        };
        const auto pelvis = sample(*mPelvisBodyIndex);
        const auto leg = [&](const std::optional<RagdollLegChain>& chain) {
            if (!chain)
                return;
            const auto hip = sample(chain->mHip);
            const auto knee = sample(chain->mKnee);
            const auto foot = sample(chain->mFoot);
            if (!pelvis || !hip || !knee || !foot)
                return;
            const float horizSpeed = std::hypot(
                mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
            const float feedMaxSpeed = std::clamp(12.0f + (horizSpeed - 310.0f) * 0.048f, 12.0f, 34.0f);
            const auto feed = [&](std::size_t body, JPH::Vec3 relative) {
                // A clip transition can jump the pose in one frame; that
                // is not a speed any joint should be asked to match. Scale
                // the ceiling smoothly at boosted sprinting speeds (> 310 u/s)
                // so physical thighs and shins swing all the way forward ahead
                // of the center instead of lagging behind the fast pelvis.
                relative *= gain;
                const float speed = relative.Length();
                if (speed > feedMaxSpeed)
                    relative *= feedMaxSpeed / speed;
                if (const auto world = mRagdoll->getWorldVector(relative))
                    mRagdoll->setMotorTargetAngularVelocity(body, *world);
            };
            // Per joint (OPENMW_RAGDOLL_LEG_FEEDFORWARD_JOINTS="hip,knee,foot"
            // multipliers): one shared gain either shuffled (feet lifted 5
            // units against the clip's 15) or, raised, threw the swing foot
            // 40 units forward against 25 (play test 2026-09-24 M1-M3).
            static const auto joints_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> value{ 0.9f, 2.0f, 1.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_FEEDFORWARD_JOINTS"))
                    std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                return value;
            });
            static const auto& joints = joints_tuned.get();
            // Running gets its own multipliers on top: the planted foot slid
            // ~180 u/s at 231 u/s because the physical legs did not sweep
            // back fast enough (2026-09-24 M4).
            // OPENMW_RAGDOLL_LEG_FEEDFORWARD_RUN="hip,knee,foot" above 180 u/s.
            static const auto running_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> value{ 1.0f, 1.0f, 1.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_FEEDFORWARD_RUN"))
                    std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                return value;
            });
            static const auto& running = running_tuned.get();
            const bool run = mKinematicRootActualVelocity.Length() > 180.0f;
            // Stance vs swing hip gain: at push-off the physical foot was
            // dragged 25-34 units forward of the clip's (still planted)
            // foot, slid, and lifted late and low (2026-09-24 N2/N3). A
            // foot the clip holds low is in stance: its hip gets more of
            // the clip's extension; a swinging one less (more threw the
            // swing forward). OPENMW_RAGDOLL_LEG_HIP_PHASE="stance,swing".
            // Swing 0.8 -> 1.2 once the armed legs carried weight: the
            // armed swing foot landed 19-20 units behind the clip and the
            // planted foot slid 70 u/s (2026-09-25: -11.9, 61 u/s). 1.6
            // closed more (-10.7) but failed DUEL-A01 7 of 7 (leg joint
            // stretch in the fighting NPC).
            static const auto hipPhase_tuned = RagdollCore::tuned<std::pair<float, float>>([] {
                std::pair<float, float> value(1.8f, 1.2f);
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_HIP_PHASE"))
                    std::sscanf(text, "%f,%f", &value.first, &value.second);
                return value;
            });
            static const auto& hipPhase = hipPhase_tuned.get();
            float phaseGain = 1.0f;
            // Walking only: running with it slid the planted foot more.
            if (!run && chain->mFoot < target.size() && mLeftLeg && mRightLeg)
            {
                const auto& other = chain->mFoot == mLeftLeg->mFoot ? *mRightLeg : *mLeftLeg;
                if (other.mFoot < target.size())
                {
                    const float lift = target[chain->mFoot].mTranslation.GetZ() - target[other.mFoot].mTranslation.GetZ();
                    phaseGain = lift < 2.0f ? hipPhase.first : hipPhase.second;
                }
            }
            // A leg Footfall drives follows its own targets' speed.
            const std::size_t footSide = mLeftLeg && chain->mFoot == mLeftLeg->mFoot ? 0 : 1;
            if (footfallDrivesLeg(footSide))
            {
                // OPENMW_RAGDOLL_FOOTFALL_FF: feed-forward strength (1 = the
                // targets' own speed). 0.75 in play since 11-03 with the
                // pinned grip 3 (MOVE-01 W5: found offline on the matched
                // StrideSim, then the game's courses x2-3 against 0.5 / 2:
                // a loaded foot's contact slip running 53-58 -> 28-38 u/s
                // fists, 29-30 -> 5.2-5.8 claymore; walking 9.5-12 -> 8.6-10;
                // the turn, stop, reversal and stairs cases pass).
                static const auto footfallFeed_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_FOOTFALL_FF", 0.5f); });
                static const auto& footfallFeed = footfallFeed_tuned.get();
                const float highSpeedBoost = std::clamp((horizSpeed - 320.0f) / 300.0f, 0.0f, 1.0f);
                const float climbBoost = std::clamp(mHillClimbBlend, 0.0f, 1.0f);
                const float effFeed
                    = footfallFeed + std::max(0.28f * highSpeedBoost, 0.22f * climbBoost) * std::min(footfallFeed, 1.0f);
                const auto at = [&](std::size_t body) {
                    const auto& velocities = footfallAngularVelocity();
                    const auto found = velocities.find(body);
                    return found == velocities.end() ? JPH::Vec3::sZero() : found->second * effFeed;
                };
                feed(chain->mHip, at(chain->mHip) - at(*mPelvisBodyIndex));
                feed(chain->mKnee, at(chain->mKnee) - at(chain->mHip));
                feed(chain->mFoot, at(chain->mFoot) - at(chain->mKnee));
                return;
            }
            feed(chain->mHip, (*hip - *pelvis) * joints[0] * phaseGain * (run ? running[0] : 1.0f));
            feed(chain->mKnee, (*knee - *hip) * joints[1] * (run ? running[1] : 1.0f));
            feed(chain->mFoot, (*foot - *knee) * joints[2] * (run ? running[2] : 1.0f));
        };
        leg(mLeftLeg);
        leg(mRightLeg);

        // Locomotion arm feed-forward: when an arm is owned by the walk/run
        // animation (not combat, guard, brace, or hit reaction), feed the
        // clip's model-space joint angular velocity so the authored 70/16
        // shoulder and 40/10 elbow motors track the run swing instead of
        // braking it toward zero velocity.
        const bool ranged = rangedWeaponDrawn();
        const auto chestVel = ranged && mTorsoBodyIndex ? sample(*mTorsoBodyIndex) : std::nullopt;
        const float armHorizSpeed = std::hypot(
            mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
        const float armMaxSpeed = ranged ? 18.0f
                                         : std::clamp(6.2f + (armHorizSpeed - 340.0f) * 0.014f, 6.2f, 12.0f);
        const auto freeArm = [&](std::size_t side, const std::optional<RagdollArmChain>& chain) {
            if (!chain || mArmOwner[side] != ArmOwner::Animation)
                return;
            const auto frame = sample(chain->mFrame);
            const auto shoulder = sample(chain->mShoulder);
            const auto elbow = sample(chain->mElbow);
            const auto hand = ranged ? sample(chain->mHand) : std::nullopt;
            if (!frame || !shoulder || !elbow)
                return;
            const auto feedArm = [&](std::size_t body, JPH::Vec3 relative) {
                const float maximumSpeed = armMaxSpeed;
                relative *= ranged ? 0.92f : 0.42f;
                const float speed = relative.Length();
                if (speed > maximumSpeed)
                    relative *= maximumSpeed / speed;
                if (const auto world = mRagdoll->getWorldVector(relative))
                    mRagdoll->setMotorTargetAngularVelocity(body, *world);
            };
            if (ranged && chestVel)
                feedArm(chain->mFrame, *frame - *chestVel);
            feedArm(chain->mShoulder, *shoulder - *frame);
            feedArm(chain->mElbow, *elbow - *shoulder);
            if (ranged && hand)
                feedArm(chain->mHand, *hand - *elbow);
        };
        freeArm(0, mLeftArm);
        freeArm(1, mRightArm);
    }


    // Bare-fist cut-wheel punches: feed the solved IK drivePose's model-space
    // joint angular velocities into both arms' shoulder, elbow, and wrist
    // motors so fast jabs, crosses, hooks, and uppercuts snap cleanly through
    // full reach instead of getting braked to ~50% travel by zero-velocity
    // position motor damping.
        void PassiveRagdollEntry::applyFistArmFeedForward(float duration, const RagdollCore::RagdollPose& drivePose)
    {
        if (!std::isfinite(duration) || duration <= 0.0f)
            return;
        const auto& target = drivePose.mBodyTransforms;
        const auto sample = [&](std::size_t body) -> std::optional<JPH::Vec3> {
            if (body >= target.size())
                return std::nullopt;
            return sampleAngularVelocity(mAnimationVelocity[body], target[body].mRotation, duration, 1.0f);
        };
        const auto fistArm = [&](const std::optional<RagdollArmChain>& chain, bool active) {
            if (!chain)
                return;
            // Sample continuously while bare fists are drawn so the history
            // orientation is always 1 step fresh on the frame a punch begins.
            const auto frame = sample(chain->mFrame);
            const auto shoulder = sample(chain->mShoulder);
            const auto elbow = sample(chain->mElbow);
            const auto hand = sample(chain->mHand);
            if (!active || !frame || !shoulder || !elbow || !hand)
                return;
            const auto feed = [&](std::size_t body, JPH::Vec3 relative) {
                constexpr float maximumSpeed = 20.0f;
                const float speed = relative.Length();
                if (speed > maximumSpeed)
                    relative *= maximumSpeed / speed;
                if (const auto world = mRagdoll->getWorldVector(relative))
                    mRagdoll->setMotorTargetAngularVelocity(body, *world);
            };
            feed(chain->mShoulder, *shoulder - *frame);
            feed(chain->mElbow, *elbow - *shoulder);
            feed(chain->mHand, *hand - *elbow);
        };
        const bool leftPunching = fistHandActive(0) || (bareFistPlannerActive() && mFistPlanner.parryDeflectActive(0));
        const bool rightPunching = bareFistPlannerActive()
            ? (fistHandActive(1) || mFistPlanner.parryDeflectActive(1))
            : (mWheel.stage() == RagdollCore::WheelStage::Wind
                || mWheel.stage() == RagdollCore::WheelStage::Cut
                || mWheel.stage() == RagdollCore::WheelStage::Recover);
        fistArm(mLeftArm, leftPunching);
        fistArm(mRightArm, rightPunching);
    }


    // While an AI strike follows the attack animation, feed the animation's
    // joint angular velocities into the strike arms' position motors, so
    // their damping tracks the moving target instead of braking the arm
    // toward rest every step (driveToPoseUsingMotors zeroes the target
    // velocity). The clavicle keeps its authored drive.
        void PassiveRagdollEntry::applyStrikeArmFeedForward(float duration, const RagdollCore::RagdollPose* finalPose)
    {
        // The native armed player follows an aimed IK pose, including its
        // handover blends. Feeding the original clip's velocity into that
        // position motor asks it to move toward a different orientation.
        const auto* guided = mAnimationAttackMotors && mWeapon && mWeapon->mAttached
                && getPtr() == MWMechanics::getPlayer() ? finalPose : nullptr;
        const auto arm = [&](const std::optional<RagdollArmChain>& chain) {
            if (!chain)
                return;
            const auto frame = animationAngularVelocity(chain->mFrame, duration, guided);
            const auto shoulder = animationAngularVelocity(chain->mShoulder, duration, guided);
            const auto elbow = animationAngularVelocity(chain->mElbow, duration, guided);
            const auto hand = animationAngularVelocity(chain->mHand, duration, guided);
            if (!frame || !shoulder || !elbow || !hand)
                return;
            mRagdoll->setMotorTargetAngularVelocity(chain->mShoulder, *shoulder - *frame);
            mRagdoll->setMotorTargetAngularVelocity(chain->mElbow, *elbow - *shoulder);
            mRagdoll->setMotorTargetAngularVelocity(chain->mHand, *hand - *elbow);
        };
        arm(mSwingArmIsRight ? mRightArm : mLeftArm);
        // Not the support arm of a two-handed grip: its target is an IK
        // pose on the weapon, not the clip, and clip velocities fed into
        // it pushed against its own grip joint (spear thrust: 1.02 units
        // of stretch on the fastest step). Taps were no slower without.
        static const auto supportFeedForward_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SUPPORT_FEEDFORWARD");
            return text && std::atoi(text) != 0;
        });
        static const auto& supportFeedForward = supportFeedForward_tuned.get();
        if (mAiStrikeOffArmMotorsActive
            || (supportFeedForward && mAnimationAttackMotors && mWeaponSupportActive))
            arm(mSwingArmIsRight ? mLeftArm : mRightArm);
    }

        auto PassiveRagdollEntry::nativeAttackDrive() -> const NativeAttackDrive&
    {
        static const auto drive_tuned = RagdollCore::tuned<NativeAttackDrive>([] {
            NativeAttackDrive value;
#ifdef OPENMW_RAGDOLL_DEV_API
            // Dev A/B: "torque multiplier,frequency,damping,feed forward,frame".
            if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_ATTACK_DRIVE"))
            {
                float torque = 0, frequency = 0, damping = 0;
                int feedForward = 0, frame = 0;
                if (std::sscanf(spec, "%f,%f,%f,%d,%d", &torque, &frequency, &damping, &feedForward, &frame) == 5
                    && torque > 0 && frequency > 0 && damping > 0)
                    value = { torque, frequency, damping, feedForward != 0, frame != 0 };
            }
#endif
            return value;
        });
        static const auto& drive = drive_tuned.get();
        return drive;
    }

    // Off. Giving the support or guard arm's clavicle the swing budget
    // looked right while the weapon was still jammed (the clavicle sat
    // saturated), but once the arms worked it threw the trunk about: a
    // staff tap read 140-180 units/s of body speed and tipped the
    // controller into bracing, and taps were slower with it (warhammer
    // hand 352 against 508 units/s without). Kept as a dev switch.
        auto PassiveRagdollEntry::supportFrameStrengthened() -> bool
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SUPPORT_FRAME");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    // PLAY-04 weapon weight. Scale of the feed-forward torque that
    // carries the held weapon's weight through the swinging arm(s);
    // OPENMW_RAGDOLL_WEAPON_WEIGHT_COMP=0 disables it for A/B runs.
    // Fraction of the weapon arm's reach a two-handed drag may use, so
    // the support grip stays inside the other arm's reach.
    // OPENMW_RAGDOLL_TWO_HAND_REACH=1 restores the full reach for A/B.
    // Degrees above forward for a two-handed drag's guard wrist;
    // OPENMW_RAGDOLL_TWO_HAND_GUARD=-1 keeps the stance's own wrist angle.
        auto PassiveRagdollEntry::twoHandedGuardPitch() -> float
    {
        static const auto pitch_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_GUARD");
            const float value = text ? static_cast<float>(std::atof(text)) : 45.0f;
            return std::isfinite(value) ? std::min(value, 85.0f) : 45.0f;
        });
        static const auto& pitch = pitch_tuned.get();
        return pitch;
    }


        auto PassiveRagdollEntry::twoHandedReachFraction() -> float
    {
        static const auto fraction_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_REACH");
            const float value = text ? static_cast<float>(std::atof(text)) : 1.0f;
            return std::isfinite(value) ? std::clamp(value, 0.3f, 1.0f) : 1.0f;
        });
        static const auto& fraction = fraction_tuned.get();
        return fraction;
    }


        auto PassiveRagdollEntry::weaponWeightCompensation() -> float
    {
        static const auto scale_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_WEIGHT_COMP");
            const float value = text ? static_cast<float>(std::atof(text)) : 1.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 2.0f) : 1.0f;
        });
        static const auto& scale = scale_tuned.get();
        return scale;
    }


    // The 2026-09-22 manual trace showed heavy weapons held at the stance's
    // shoulder rest while dragging: the command pointed the blade forward,
    // the physical blade stayed 110-150 degrees back, and the carrying
    // wrist used 1-20% of its torque. Jolt sizes each motor spring for its
    // own body pair, so the weapon's weight is carried by position error
    // alone. Add that weight as a load torque about each joint of the
    // swinging arm (split between both arms for a two-handed grip), after
    // the pose drive and any other load route. A rejected torque (the
    // joint already carries one this step) leaves the pose drive intact.
        void PassiveRagdollEntry::applyWeaponWeightCompensation(float duration)
    {
        const float scale = weaponWeightCompensation();
        if (weaponDriveEligible())
            return;
        if (!(scale > 0.0f) || !mPowered || !mRagdoll || !mWeapon || !mWeapon->mAttached || !mRightArm
            || !mSwing.mSwinging || getPtr() != MWMechanics::getPlayer())
            return;
        RagdollCore::RagdollTelemetry telemetry;
        if (!mRagdoll->captureTelemetry(telemetry) || mWeapon->mWeaponBody >= telemetry.mBodies.size())
            return;
        const auto& weapon = telemetry.mBodies[mWeapon->mWeaponBody];
        if (!(weapon.mMass > 0.0f))
            return;
        const bool shared = mWeapon->mTwoHanded && mLeftArm && mWeaponSupportActive;
        const float share = shared ? 0.5f : 1.0f;
        const JPH::Vec3 support(0.0f, 0.0f,
            weapon.mMass * RagdollCore::UnitModel::GravityUnitsPerSecondSquared * share * scale);
        const auto pivot = [&](std::size_t child) -> std::optional<JPH::RVec3> {
            for (const auto& constraint : telemetry.mConstraints)
                if (constraint.mChildBodyIndex == child)
                    return constraint.mPosition;
            return std::nullopt;
        };
        const auto carry = [&](const RagdollArmChain& arm) {
            for (const std::size_t body : { arm.mHand, arm.mElbow, arm.mShoulder })
                if (const auto joint = pivot(body))
                {
                    const JPH::Vec3 load = JPH::Vec3(weapon.mCenterOfMass - *joint).Cross(support);
                    // M1 (inventory conflict 7): a joint the joint support
                    // already drove this step took no second load torque,
                    // so the weapon's weight was dropped there; it adds.
                    if (!mRagdoll->driveMotorWithLoadTorque(body, load, duration) && leasesOn())
                        mRagdoll->addMotorLoadTorque(body, load);
                }
        };
        carry(*mRightArm);
        if (shared)
            carry(*mLeftArm);
    }


    // PLAY-04 spec v0.2 weapon drive. The arm motors are springs sized for
    // their own body pair; a carried claymore divides their stiffness by
    // the carried inertia, and in the native gate suite the physical tip
    // trailed the commanded one by 40-150 units while the wrists sat
    // 26-60 degrees past their limits under the load. The weapon body is
    // now also pulled toward the pose the arm command implies (the
    // commanded weapon hand plus the grip offset) by a critically damped
    // wrench with gravity compensation, bounded so a wall, the floor or a
    // body still stops it. The root is kinematic while this runs: it is
    // the reaction body, and the ground carries what reaches it.
    // OPENMW_RAGDOLL_WEAPON_DRIVE: frequency in Hz (default 8), 0 = off;
    // _ACCEL maximum linear acceleration in g, _ALPHA maximum angular
    // acceleration in rad/s^2.
    // The low stance (aim item 2): its lowest aim (radians below level, at
    // most 1.3), the stance knee bend (degrees; the root also drops 0.3
    // units a degree) and the trunk's extra bend (radians) at the lowest
    // aim, and the aim below level where it begins.
    // OPENMW_RAGDOLL_HSC_LOW = "lowest aim, knee, bend, begins" (0 = off:
    // the aim stops 0.6 below level).
    // Feints (C3, build 59 bookmark 3: "for feints, player should have to
    // do the cutting motion then yank it back"): a cut dragged back into
    // its chamber costs `fatigue`; an NPC's block holds the line it was
    // raised against (no tracking the blade, so a feint draws it); an NPC
    // feints at `npc` chance at weapon skill 100 (by skill below),
    // pulling its cut back a third of the way and cutting on another line.
    // OPENMW_RAGDOLL_FEINT = "fatigue, npc chance" (0 = off).
    // Fists from the body (stage 5; punch biomechanics:
    // rear-leg drive and trunk turn carry about 75% of a measured punch,
    // the arm about 24%): a clip punch turns the hips and trunk into it -
    // the wind-up draws the punching shoulder back by a third of
    // `twist`, the release drives it `twist` past square - and shifts
    // the weight `forward` units onto the front foot.
    // OPENMW_RAGDOLL_FIST_POWER = "twist degrees, forward units" (0 = off).
        auto PassiveRagdollEntry::fistPowerSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FIST_POWER"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::feintSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FEINT"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::hscLowStance() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 0.0f, 60.0f, 0.5f, 0.25f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_LOW"))
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::weaponDriveSetting(const char* name, float fallback) -> float
    {
        const char* text = RagdollCore::tuningText(name);
        const float value = text ? static_cast<float>(std::atof(text)) : fallback;
        return std::isfinite(value) && value >= 0.0f ? value : fallback;
    }

        auto PassiveRagdollEntry::weaponDriveFrequency() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_DRIVE", 8.0f); });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::armOverlayFree(std::size_t side) const -> bool
    {
        // Balance V3 stage 2: the posture weight of the arm's holder this step
        // (armarbiter.hpp): an NPC's weapon hand between attacks is no longer free.
        if (RagdollCore::balanceV3At(2))
            return armUse(RagdollCore::ArmUse::PostureOverlay, side, false) > 0.0f;
        switch (mArmOwner[side])
        {
            case ArmOwner::HandControl:
            case ArmOwner::Tip:
            case ArmOwner::NativeClip:
            case ArmOwner::FreeDrag:
            case ArmOwner::Support:
            case ArmOwner::Guard:
            case ArmOwner::Brace:
                return false;
            default:
                return true;
        }
    }

        void PassiveRagdollEntry::claimBody(BodyChannel channel, BodyOwner owner)
    {
        mBodyOwner[channel] = owner;
        switch (channel)
        {
            case ChannelLegs:
                claimLease(RagdollCore::BodyChannel::LeftLeg, owner);
                claimLease(RagdollCore::BodyChannel::RightLeg, owner);
                break;
            case ChannelTrunk: claimLease(RagdollCore::BodyChannel::Trunk, owner); break;
            case ChannelHead: claimLease(RagdollCore::BodyChannel::Head, owner); break;
            case ChannelLeftArm: claimLease(RagdollCore::BodyChannel::LeftArm, owner); break;
            case ChannelRightArm: claimLease(RagdollCore::BodyChannel::RightArm, owner); break;
            default: break;
        }
    }

        auto PassiveRagdollEntry::armOwnerName(ArmOwner owner) -> const char*
    {
        switch (owner)
        {
            case ArmOwner::Animation: return "animation";
            case ArmOwner::Footfall: return "footfall";
            case ArmOwner::Balance: return "balance";
            case ArmOwner::Reaction: return "reaction";
            case ArmOwner::Handoff: return "handoff";
            case ArmOwner::HandControl: return "hand-control";
            case ArmOwner::Tip: return "tip";
            case ArmOwner::NativeClip: return "native-clip";
            case ArmOwner::FreeDrag: return "free-drag";
            case ArmOwner::Support: return "support";
            case ArmOwner::Guard: return "guard";
            case ArmOwner::Rest: return "rest";
            case ArmOwner::Brace: return "brace";
            default: return "none";
        }
    }

        void PassiveRagdollEntry::requestArmMotors(const RagdollCore::RagdollProfile& profile, const RagdollArmChain& arm,
        const RagdollCore::WeaponSwingProfile& swing, bool swinging, bool strengthen)
    {
        static const auto layer_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_MOTOR_LAYER", 1.0f) > 0.0f; });
        static const auto& layer = layer_tuned.get();
        const int side = mRightArm && &arm == &*mRightArm ? 1 : mLeftArm && &arm == &*mLeftArm ? 0 : -1;
        if (!layer || side < 0 || !mRagdoll)
        {
            if (mRagdoll)
            {
                setArmSwingMotors(*mRagdoll, profile, arm, swing, swinging, strengthen);
                if (!swinging && side >= 0)
                    restoreRestingShoulderLimits(profile, static_cast<std::size_t>(side));
            }
            return;
        }
        mArmMotorRequests[static_cast<std::size_t>(side)] = ArmMotorRequest{ &profile, swing, swinging, strengthen };
        mMotorLayerProfile = &profile;
    }

        void PassiveRagdollEntry::flushArmMotors()
    {
        for (std::size_t side = 0; side < 2; ++side)
        {
            auto& request = mArmMotorRequests[side];
            const auto& arm = side == 1 ? mRightArm : mLeftArm;
            if (request && arm && mRagdoll && request->mProfile)
            {
                setArmSwingMotors(*mRagdoll, *request->mProfile, *arm, request->mSwing, request->mSwinging,
                    request->mStrengthen);
                if (!request->mSwinging)
                    restoreRestingShoulderLimits(*request->mProfile, side);
            }
            request.reset();
        }
        // The head channel: while hand control holds the head, the neck
        // and head get more torque to keep the eyes on the target as the
        // chest turns under them (FLOW-01: the head turned 10-17 deg, p50,
        // with the chest's 26-29). OPENMW_RAGDOLL_HSC_HEAD_HOLD = torque
        // factor (default 1 = off: 3 and 6 left the head's turn unchanged, FLOW-01).
        static const auto headHold_tuned = RagdollCore::tuned<float>([] { return std::max(1.0f, weaponDriveSetting("OPENMW_RAGDOLL_HSC_HEAD_HOLD", 1.0f)); });
        static const auto& headHold = headHold_tuned.get();
        const bool hold = headHold > 1.0f && mHscActive && mBodyOwner[ChannelHead] == BodyOwner::HandControl;
        if (mRagdoll && mMotorLayerProfile && (hold || mHeadHoldRaised))
        {
            for (const auto& [index, keepOrientation] : mChestCarried)
            {
                if (!keepOrientation || index >= mMotorLayerProfile->mBodies.size()
                    || !mMotorLayerProfile->mBodies[index].mConstraint)
                    continue;
                const float base = mMotorLayerProfile->mBodies[index].mConstraint->mMotor.mMaximumTorque;
                mRagdoll->setMotorMaximumTorque(index, base * (hold ? headHold : 1.0f));
            }
            mHeadHoldRaised = hold;
        }
    }

        void PassiveRagdollEntry::beginArmClaims(float dt)
    {
        if (!RagdollCore::balanceV3At(1))
            return;
        // The owners each arm ended the last step with (the get-up hand-off's
        // Animation included), before they are cleared.
        const auto changes = mArmOwnerTrace.step(
            { static_cast<int>(mArmOwner[0]), static_cast<int>(mArmOwner[1]) }, dt);
        for (std::size_t side = 0; side < 2; ++side)
            if (changes[side])
                Log(Debug::Info) << "RAGDOLL_ARM_OWNER actor=" << getPtr().getCellRef().getRefId()
                                 << " serial=" << mCurrentContactPhysicsStep << " side=" << (side == 0 ? 'l' : 'r')
                                 << " owner=" << armOwnerName(static_cast<ArmOwner>(changes[side]->mOwner))
                                 << " prev=" << armOwnerName(static_cast<ArmOwner>(changes[side]->mPrevious))
                                 << " weapon=" << armWeaponInHand(side) << " shield=" << armShieldOn(side);
        if (!RagdollCore::balanceV3At(2))
            return;
        mArmOwnerLast = mArmOwner;
        mArmOwner = { ArmOwner::None, ArmOwner::None };
    }

        auto PassiveRagdollEntry::armClaimOf(ArmOwner owner) -> RagdollCore::ArmClaim
    {
        switch (owner)
        {
            case ArmOwner::Brace: return RagdollCore::ArmClaim::Brace;
            case ArmOwner::HandControl:
            case ArmOwner::Tip:
            case ArmOwner::NativeClip:
            case ArmOwner::FreeDrag: return RagdollCore::ArmClaim::Strike;
            case ArmOwner::Guard: return RagdollCore::ArmClaim::Guard;
            case ArmOwner::Support: return RagdollCore::ArmClaim::Support;
            case ArmOwner::Reaction: return RagdollCore::ArmClaim::Wound;
            case ArmOwner::Rest: return RagdollCore::ArmClaim::Rest;
            default: return RagdollCore::ArmClaim::Animation; // None, Animation, Footfall, Balance, Handoff
        }
    }

    // Stage 2: who holds the arm now - this step's claim, else (before any claim
    // this step reached it: the wound hand runs first, the slope and fall hands
    // before the guard) the owner it ended the last step with. One step old at
    // most, never the last claimant ever.
        auto PassiveRagdollEntry::armHolder(std::size_t side) const -> ArmOwner
    {
        return mArmOwner[side] != ArmOwner::None ? mArmOwner[side] : mArmOwnerLast[side];
    }

    // A weapon drawn in this hand (the right; Morrowind's left carries a shield).
        auto PassiveRagdollEntry::armWeaponInHand(std::size_t side) const -> bool
    {
        return side == 1 && mWeapon && mWeapon->mAttached
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon;
    }

        auto PassiveRagdollEntry::armShieldOn(std::size_t side) const -> bool
    { return side == 0 && shieldActive(); }

    // Stage 2: the weight `use` may add to this arm (armarbiter's table).
        auto PassiveRagdollEntry::armUse(RagdollCore::ArmUse use, std::size_t side, bool shield) const -> float
    {
        return RagdollCore::armUseWeight(use, armClaimOf(armHolder(side)), armWeaponInHand(side), shield);
    }

    // Stage 2: true when a claim of `owner` on this arm would be refused (a
    // higher-priority claim holds it this step). Lets a claimer that writes the
    // shared request before claiming stand aside first.
        auto PassiveRagdollEntry::armOutranked(std::size_t side, ArmOwner owner) const -> bool
    {
        return RagdollCore::balanceV3At(2) && mArmOwner[side] != ArmOwner::None
            && !RagdollCore::armClaimReplaces(armClaimOf(owner), armClaimOf(mArmOwner[side]));
    }

        void PassiveRagdollEntry::claimArm(const RagdollArmRequest& request, ArmOwner owner)
    {
        if (RagdollCore::balanceV3At(2))
        {
            const int side = mRightArmTarget && &*mRightArmTarget == &request ? 1
                : mLeftArmTarget && &*mLeftArmTarget == &request              ? 0
                                                                              : -1;
            if (side < 0 || armOutranked(static_cast<std::size_t>(side), owner))
                return;
            mBodyOwner[side == 1 ? ChannelRightArm : ChannelLeftArm] = mArmOwner[side] = owner;
            claimLease(side == 1 ? RagdollCore::BodyChannel::RightArm : RagdollCore::BodyChannel::LeftArm, owner);
            return;
        }
        if (mRightArmTarget && &*mRightArmTarget == &request)
        {
            mBodyOwner[ChannelRightArm] = mArmOwner[1] = owner;
            claimLease(RagdollCore::BodyChannel::RightArm, owner);
        }
        else if (mLeftArmTarget && &*mLeftArmTarget == &request)
        {
            mBodyOwner[ChannelLeftArm] = mArmOwner[0] = owner;
            claimLease(RagdollCore::BodyChannel::LeftArm, owner);
        }
    }


    // RXN-02 M1: the claims become leases. A channel has one claim lease
    // at a time, held a few steps past the last claim; the leases of
    // reactions, balance and protection sit above or beside it. A new
    // owner's claim releases the old one, which fades out over the
    // channel's hand-over time while the new one fades in (the composer
    // blends the old owner's last layer out); 0 = at once (the default,
    // today's hand-overs: the arms and trunk ease their own targets).
        auto PassiveRagdollEntry::leaseOwnerFor(ArmOwner owner) -> RagdollCore::BodyOwner
    {
        switch (owner)
        {
            case ArmOwner::HandControl:
            case ArmOwner::Tip:
            case ArmOwner::NativeClip:
            case ArmOwner::FreeDrag:
            case ArmOwner::Support:
            case ArmOwner::Handoff: return RagdollCore::BodyOwner::HandControl;
            case ArmOwner::Guard: return RagdollCore::BodyOwner::Guard;
            case ArmOwner::Rest: return RagdollCore::BodyOwner::Rest;
            case ArmOwner::Brace:
            case ArmOwner::Balance: return RagdollCore::BodyOwner::Balance;
            case ArmOwner::Footfall: return RagdollCore::BodyOwner::Locomotion;
            case ArmOwner::Reaction: return RagdollCore::BodyOwner::Reaction;
            default: return RagdollCore::BodyOwner::Animation;
        }
    }

    // Hand-over seconds per channel group (OPENMW_RAGDOLL_LEASE_FADE =
    // "legs,trunk,head,arms"; 0 = at once).
        auto PassiveRagdollEntry::leaseFade(RagdollCore::BodyChannel channel) -> float
    {
        static const auto fades_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 0.0f, 0.0f, 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEASE_FADE"))
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            for (float& f : v)
                f = std::isfinite(f) ? std::clamp(f, 0.0f, 1.0f) : 0.0f;
            return v;
        });
        static const auto& fades = fades_tuned.get();
        switch (channel)
        {
            case RagdollCore::BodyChannel::LeftLeg:
            case RagdollCore::BodyChannel::RightLeg: return fades[0];
            case RagdollCore::BodyChannel::Trunk: return fades[1];
            case RagdollCore::BodyChannel::Head: return fades[2];
            case RagdollCore::BodyChannel::LeftArm:
            case RagdollCore::BodyChannel::RightArm: return fades[3];
            default: return 0.0f;
        }
    }

        void PassiveRagdollEntry::claimLease(RagdollCore::BodyChannel channel, ArmOwner owner)
    {
        if (!leasesOn())
            return;
        const auto c = static_cast<std::size_t>(channel);
        const RagdollCore::BodyOwner leaseOwner = leaseOwnerFor(owner);
        RagdollCore::LeaseRequest request;
        request.mPose = true;
        if (mLeases.live(mClaimLeases[c]) && mClaimOwners[c] == leaseOwner)
        {
            mLeases.renew(mClaimLeases[c], 0.1f);
            return;
        }
        const float fade = leaseFade(channel);
        if (mLeases.live(mClaimLeases[c]))
        {
            if (fade > 0.0f)
                mLeases.release(mClaimLeases[c]);
            else
                mLeases.releaseNow(mClaimLeases[c]);
        }
        // A hand-over fades in only from another owner (the first claim
        // takes the channel from the animation at once, as before).
        const bool handOver = mClaimOwners[c].has_value() && fade > 0.0f;
        mClaimLeases[c] = mLeases.acquire(channel, leaseOwner, request,
            { 0.1f + (handOver ? fade : 0.0f), handOver ? fade : 0.0f, fade });
        mClaimOwners[c] = leaseOwner;
    }

        auto PassiveRagdollEntry::claimedOwner(RagdollCore::BodyChannel channel) const -> std::optional<RagdollCore::BodyOwner>
    {
        const auto c = static_cast<std::size_t>(channel);
        return mLeases.live(mClaimLeases[c]) ? mClaimOwners[c] : std::nullopt;
    }

        auto PassiveRagdollEntry::composerEnabled() -> bool
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_COMPOSER", 1.0f) > 0.0f; });
        static const auto& on = on_tuned.get();
        return on;
    }

        void PassiveRagdollEntry::composeBegin(const RagdollCore::RagdollPose& pose)
    {
        if (!leasesOn())
            return;
        if (mComposerChannels.size() != pose.mBodyTransforms.size())
        {
            mComposerChannels.assign(pose.mBodyTransforms.size(), std::nullopt);
            for (std::size_t body = 0; body < pose.mBodyTransforms.size() && body < mBodyRegions.size(); ++body)
                if (!isDetachedWeaponBody(body) && !(mWeapon && body == mWeapon->mWeaponBody))
                    mComposerChannels[body] = RagdollCore::bodyChannelForRegion(mBodyRegions[body]);
            mComposer.reset();
        }
        mComposer.begin(pose, mComposerChannels);
    }

        void PassiveRagdollEntry::composeEnd(RagdollCore::RagdollPose& pose)
    {
        if (!mComposer.active())
            return;
        if (!composerEnabled())
        {
            RagdollCore::RagdollPose scratch = pose;
            const auto result = mComposer.compose(scratch, mLeases);
            mComposerTotals.mWrites += result.mWrites;
            mComposerTotals.mInversions += result.mInversions;
            mComposerTotals.mMaxTranslation = std::max(mComposerTotals.mMaxTranslation, result.mMaxTranslation);
            mComposerTotals.mMaxAngle = std::max(mComposerTotals.mMaxAngle, result.mMaxAngle);
            return;
        }
        const auto result = mComposer.compose(pose, mLeases);
        for (const auto& inversion : result.mInverted)
            ++mComposerInversions[{ static_cast<int>(inversion.mChannel), static_cast<int>(inversion.mSequential),
                static_cast<int>(inversion.mComposed) }];
        ++mComposerSteps;
        mGateBlocked += result.mInversions;
        mComposerTotals.mWrites += result.mWrites;
        mComposerTotals.mInversions += result.mInversions;
        mComposerTotals.mFading += result.mFading;
        mComposerTotals.mMaxTranslation = std::max(mComposerTotals.mMaxTranslation, result.mMaxTranslation);
        mComposerTotals.mMaxAngle = std::max(mComposerTotals.mMaxAngle, result.mMaxAngle);
    }

        void PassiveRagdollEntry::gateBegin(const RagdollCore::RagdollPose& pose)
    {
        if (mComposer.active())
            mComposer.beforeWrite(pose);
    }

    // `owner` empty: the writer acts for whoever claims each channel.
    // Reaction writes are offsets (the reflex, the counterbalance).
        void PassiveRagdollEntry::gateEnd(RagdollCore::RagdollPose& pose, std::optional<RagdollCore::BodyOwner> owner)
    {
        if (!mComposer.active())
            return;
        const bool additive = owner == RagdollCore::BodyOwner::Reaction;
        mComposer.afterWrite(
            pose,
            [&](RagdollCore::BodyChannel channel) -> std::optional<RagdollCore::BodyOwner> {
                // A channel nobody claims belongs to the animation layer.
                const RagdollCore::BodyOwner writer
                    = owner ? *owner : claimedOwner(channel).value_or(RagdollCore::BodyOwner::Animation);
                mLeases.noteWrite(channel, writer);
                return writer;
            },
            additive);
    }

    // NPCs held like the player (user 10-07 on build 68: "their weapon
    // still bounces too much and detaches from their left hand, whats the
    // difference between NPCs and the player model?"): on the attack wheel
    // (HSC_NPC, build 57) an NPC had no weapon drive (it was the player's
    // and the tip controller's), no left-hand grip on a two-hander
    // (NPC_SUPPORT off since ARMS-01 on the tip controller) and no
    // two-handed reach fit - its weapon hung on the arm joints and its left
    // hand floated. OPENMW_RAGDOLL_NPC_PARITY=1 gives NPCs all three.
        auto PassiveRagdollEntry::npcParity() -> bool
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_PARITY");
            return text && std::atoi(text) != 0;
        });
        static const auto& on = on_tuned.get();
        return on;
    }

        auto PassiveRagdollEntry::heldLikePlayer() const -> bool
    {
        return getPtr() == MWMechanics::getPlayer() || (npcParity() && mHscActive);
    }

        auto PassiveRagdollEntry::weaponDriveEligible() const -> bool
    {
        return weaponDriveFrequency() > 0.0f && mPowered && mRagdoll && mWeapon && mWeapon->mAttached
            && mRightArm && mRagdoll->isRootKinematic() && heldLikePlayer() && !rollHoldsWeaponArms()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
            && ((mHscActive && mHscWorldRotation)
                || (mManualMotorPoseApplied && mManualMotorPoseTick == mCurrentContactPhysicsStep));
    }

        auto PassiveRagdollEntry::fistDriveEligible() const -> bool
    {
        return weaponDriveFrequency() > 0.0f && mPowered && mRagdoll && (!mWeapon || !mWeapon->mAttached)
            && mRagdoll->isRootKinematic() && heldLikePlayer() && !rollHoldsWeaponArms()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
            && ((mHscActive && hscStriker().mFist && mHscWorldRotation)
                || (mManualMotorPoseApplied && mManualMotorPoseTick == mCurrentContactPhysicsStep));
    }

    // One critically damped wrench toward a commanded body pose. `across`
    // and `along` are the body's inertia across and about `localAxis`.
    // Weapon momentum mode (roadmap step 4, opt-in): the blade's turn is
    // limited by what a wrist and grip can put into it - a torque over
    // the weapon's inertia about the hand - instead of one angular
    // acceleration for every weapon. A heavy blade then lags the mouse,
    // carries through past it and takes longer to stop; a dagger snaps.
    // OPENMW_RAGDOLL_WEAPON_MOMENTUM = torque as a multiple of the one
    // that gives an iron longsword today's 400 rad/s^2 (0 = off; 1 keeps
    // the longsword, slows the claymore and warhammer, frees the dagger
    // up to 2x).
        auto PassiveRagdollEntry::weaponMomentum() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_MOMENTUM", 0.0f); });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::driveBodyToward(const RagdollCore::RagdollTelemetry& telemetry, std::size_t index, JPH::RVec3Arg target,
        JPH::QuatArg targetRotation, BodyDriveHistory& history, JPH::Vec3Arg localAxis, float across, float along,
        float duration, float gripInertia) -> bool
    {
        if (index >= telemetry.mBodies.size())
            return false;
        const auto& body = telemetry.mBodies[index];
        const float mass = body.mMass;
        if (!(mass > 0.0f))
            return false;
        JPH::Vec3 targetVelocity = JPH::Vec3::sZero();
        JPH::Vec3 targetAngularVelocity = JPH::Vec3::sZero();
        if (history.mTarget && history.mRotation)
        {
            targetVelocity = JPH::Vec3(target - *history.mTarget) / duration;
            JPH::Quat delta = targetRotation * history.mRotation->Conjugated();
            if (delta.GetW() < 0.0f)
                delta = -delta;
            JPH::Vec3 axis;
            float angle = 0.0f;
            delta.Normalized().GetAxisAngle(axis, angle);
            if (angle > 1e-5f)
                targetAngularVelocity = axis * (angle / duration);
        }
        history.mTarget = target;
        history.mRotation = targetRotation;
        // A command that jumps (a new owner, a clip start) is not a velocity.
        static const auto maximumTargetSpeed_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_DRIVE_VMAX", 2500.0f); });
        static const auto& maximumTargetSpeed = maximumTargetSpeed_tuned.get();
        if (targetVelocity.Length() > maximumTargetSpeed)
            targetVelocity = targetVelocity.Normalized() * maximumTargetSpeed;
        if (targetAngularVelocity.Length() > 40.0f)
            targetAngularVelocity = targetAngularVelocity.Normalized() * 40.0f;
        // The weapon trails a fast route (FLOW-01: the hand 12-15 units
        // behind in fast cuts); feeding the route's acceleration forward
        // left it unchanged and doubled the speed peaks, a stiffer drive
        // closed it only with 3x the jolts (removed 10-12).

        // An active guard stiffens the weapon (mGuardStiffness, alpha 0.4
        // item 6): higher caps hold it in the line against a blow. Not a
        // faster spring: 8 Hz already spans most of a 60 Hz step, and
        // twice that made the held guard oscillate (GUARD-01 weapon spin
        // p50 6.1 rad/s against 2.3).
        // Hand control drives at half the frequency: at 8 Hz its
        // held blade buzzed 2.3 degrees a step (CHAMBER-01 holds; 4 Hz
        // 0.03-0.08, the chamber and the cut still reached).
        // OPENMW_RAGDOLL_HSC_DRIVE_HZ.
        static const auto hscHz_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_DRIVE_HZ", 4.0f); });
        static const auto& hscHz = hscHz_tuned.get();
        const bool hscWeapon = mHscActive && mWeapon && index == mWeapon->mWeaponBody;
        const bool rampedWeapon = mWeapon && index == mWeapon->mWeaponBody;
        // K2_LODGE: a weapon held in a body gives way to the pin.
        const float knock = rampedWeapon ? weaponKnockYield() * mLodgeDriveYield : 1.0f;
        const float yield = (hscWeapon ? mHscDriveYield * mHscDrivePhase * mImpactTwistYield : 1.0f) * knock;
        const float rampCap = (rampedWeapon ? std::max(0.05f, mWeaponDriveRamp * mWeaponDriveRamp * (3.0f - 2.0f * mWeaponDriveRamp)) : 1.0f) * knock;
        const float phaseCap = (hscWeapon ? mHscDrivePhase : 1.0f) * rampCap;
        const bool fistPunch = fistPunchDriven(index);
        const bool fistRecover = !fistPunch && fistRecoverDriven(index);
        const bool bareFistBody = !mWeapon || !mWeapon->mAttached;
        const bool fistIdleSteady = !fistPunch && !fistRecover && bareFistBody && bareFistPlannerActive();
        // When idle/moving in boxing guard, keep targetVelocity tightly bounded
        // relative to the fighter's locomotion velocity so stops, BAL3 steps,
        // and fast turns never kick the guard fists into oscillation.
        if (fistIdleSteady)
        {
            JPH::Vec3 relVel = targetVelocity - mSituationVelocity;
            const float relSpeed = relVel.Length();
            if (relSpeed > 85.0f)
                targetVelocity = mSituationVelocity + relVel * (85.0f / relSpeed);
        }
        const float stanceDriveScale
            = (fistPunch || fistRecover) ? RagdollCore::unarmedStanceProfile(unarmedStance()).mDriveScale : 1.0f;
        // Scale bare-fist assist gently with Hand-to-Hand skill (1.0x at Lv 30 -> 1.25x at Lv 100)
        // so 2x rapid master boxing flurries track cleanly all the way to full extension & snap-back.
        const float skillDriveBoost = (fistPunch || fistRecover)
            ? (1.0f + 0.25f * std::clamp(RagdollCore::fistSkillCadenceScale(strikerSkill()) - 1.0f, 0.0f, 1.2f))
            : 1.0f;
        // Grounded, critically/over-damped bare-fist hand assist:
        //   - Active punches & parry sweeps: ~9.5..12 Hz, <= 24..30 g (damping 1.12)
        //   - Post-punch retract (Recover): brisk 7.5..9.5 Hz, <= 15..19 g (damping 1.22)
        //   - Idle / moving boxing guard: calm 4.0 Hz, <= 6.5 g (overdamped 1.45)
        //     matching hscHz's proven oscillation-free band (zero 3-cycle ringing!).
        const float fistHz = std::min(15.0f, k2FistDrive()[0] * stanceDriveScale * skillDriveBoost);
        const float recoverHz = std::min(9.5f, 7.5f * stanceDriveScale * skillDriveBoost);
        const float omega = 2.0f * osg::PIf
            * (fistPunch        ? fistHz
                : fistRecover   ? recoverHz
                : fistIdleSteady ? 4.0f
                : mHscActive && hscHz > 0.0f ? hscHz * yield : weaponDriveFrequency());
        const float gravity = RagdollCore::UnitModel::GravityUnitsPerSecondSquared;
        static const auto baseAcceleration_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_DRIVE_ACCEL", 12.0f); });
        static const auto& baseAcceleration = baseAcceleration_tuned.get();
        static const auto baseAngularAcceleration_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_DRIVE_ALPHA", 400.0f); });
        static const auto& baseAngularAcceleration = baseAngularAcceleration_tuned.get();
        const float effectiveBaseAccel = bareFistBody ? std::min(baseAcceleration, 12.0f) : baseAcceleration;
        const float maximumAcceleration = (fistPunch        ? (k2FistDrive()[1] * skillDriveBoost)
                : fistRecover                               ? (15.0f * skillDriveBoost)
                : fistIdleSteady                            ? 6.5f
                                                            : effectiveBaseAccel)
            * mGuardStiffness * armWoundScale() * tiredSwingScale() * phaseCap;
        const float maximumAngularAcceleration
            = (fistIdleSteady ? 90.0f
                    : fistRecover ? 180.0f
                    : bareFistBody ? std::min(baseAngularAcceleration, 240.0f)
                                   : baseAngularAcceleration)
            * mGuardStiffness * armWoundScale() * tiredSwingScale() * phaseCap;
        // Stable PD gains (Tan et al.) + clamp spring error BEFORE adding
        // velocity damping so large displacements or strain-weakened caps
        // never scale damping down and cause 15 Hz blade/arm ringing.
        const float dampingRatio = bareFistBody ? (fistPunch ? 1.12f : fistRecover ? 1.22f : 1.45f) : 1.0f;
        const float rawK = omega * omega;
        const float rawD = 2.0f * dampingRatio * omega;
        const float pdDen = 1.0f + rawD * duration + rawK * duration * duration;
        const float driveK = rawK / pdDen;
        const float driveD = (rawD + rawK * duration) / pdDen;
        const float linearCap = maximumAcceleration * gravity;
        const JPH::Vec3 error(target - body.mPosition);
        JPH::Vec3 springAccel = error * driveK;
        if (springAccel.Length() > linearCap)
            springAccel = springAccel.Normalized() * linearCap;
        JPH::Vec3 acceleration = springAccel + (targetVelocity - body.mMotion.mLinearVelocity) * driveD;
        if (acceleration.Length() > linearCap)
            acceleration = acceleration.Normalized() * linearCap;
        const JPH::Vec3 force = acceleration * mass + JPH::Vec3(0.0f, 0.0f, mass * gravity);

        JPH::Quat rotationError = targetRotation * body.mRotation.Conjugated();
        if (rotationError.GetW() < 0.0f)
            rotationError = -rotationError;
        JPH::Vec3 axis;
        float angle = 0.0f;
        rotationError.Normalized().GetAxisAngle(axis, angle);
        const JPH::Vec3 angularError = angle > 1e-6f ? axis * angle : JPH::Vec3::sZero();
        float alphaCap = maximumAngularAcceleration;
        if (weaponMomentum() > 0.0f && gripInertia > 0.0f)
            alphaCap = std::min(2.0f * maximumAngularAcceleration,
                weaponMomentum() * maximumAngularAcceleration * sLongswordGripInertia / gripInertia);
        JPH::Vec3 springAlpha = angularError * driveK;
        if (springAlpha.Length() > alphaCap)
            springAlpha = springAlpha.Normalized() * alphaCap;
        JPH::Vec3 alpha = springAlpha + (targetAngularVelocity - body.mMotion.mAngularVelocity) * driveD;
        if (alpha.Length() > alphaCap)
            alpha = alpha.Normalized() * alphaCap;
        const JPH::Vec3 longAxis = (body.mRotation * localAxis).NormalizedOr(JPH::Vec3::sAxisZ());
        const JPH::Vec3 alphaAlong = longAxis * alpha.Dot(longAxis);
        const JPH::Vec3 torque = (alpha - alphaAlong) * across + alphaAlong * along;
        if (swingRigVersion() >= 2)
        {
            // The arm carrying the body must accelerate with it: each segment
            // gets the share of the planned acceleration a rigid rotation
            // about the shoulder gives it. Sized for the weapon alone, the
            // chain let the arm's own inertia lag, and long blades swung
            // 45-56 degrees past a stopped mouse (level stress, G8).
            const auto shoulderJoint = std::find_if(telemetry.mConstraints.begin(), telemetry.mConstraints.end(),
                [&](const RagdollCore::ConstraintTelemetry& joint) { return mRightArm && joint.mChildBodyIndex == mRightArm->mShoulder; });
            if (mRightArm && mWeapon && index == mWeapon->mWeaponBody && shoulderJoint != telemetry.mConstraints.end())
            {
                const JPH::RVec3 shoulder = shoulderJoint->mPosition;
                const float reach = static_cast<float>((body.mCenterOfMass - shoulder).Length());
                if (reach > 1.0f)
                    for (const std::size_t segment : { mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand })
                    {
                        if (segment >= telemetry.mBodies.size())
                            continue;
                        const auto& part = telemetry.mBodies[segment];
                        const float share = std::clamp(
                            static_cast<float>((part.mCenterOfMass - shoulder).Length()) / reach, 0.0f, 1.0f);
                        applyJointChainWrench(telemetry, segment, acceleration * (part.mMass * share), JPH::Vec3::sZero());
                    }
            }
            // K2_FIST_TRUE: the same for a fist - the hand's push alone left
            // the upper arm and forearm to be dragged out by it (the hand
            // 25-35 u behind its command through a straight, on a curve).
            // Only apply auxiliary elbow/shoulder chain acceleration during
            // active punches/parry sweeps (never during idle guard, where
            // it caused torso tipping and dual-spring oscillation).
            if (fistPunch && (fistsTrue() || (bareFistBody && heldLikePlayer())))
                for (const auto* arm : { &mLeftArm, &mRightArm })
                    if (*arm && index == (*arm)->mHand)
                    {
                        const std::array<std::pair<std::size_t, float>, 2> parts{ { { (*arm)->mElbow, 0.45f },
                            { (*arm)->mShoulder, 0.18f } } };
                        for (const auto& [segment, share] : parts)
                            if (segment < telemetry.mBodies.size())
                                applyJointChainWrench(telemetry, segment,
                                    acceleration * (telemetry.mBodies[segment].mMass * share), JPH::Vec3::sZero());
                    }
            return applyJointChainWrench(telemetry, index, force, torque);
        }
        // Active body: the push comes from the fighter's own arm, so the
        // torso takes the equal and opposite wrench. On the kinematic root
        // the reaction vanished into the pelvis; on a dynamic body an
        // external push shoved the whole fighter (weapon-drawn bob 5x).
        // Off by default: with it the weapon's push moved the torso under the
        // arm, and the PLAY-04 stress gates fell from 141 to 122 of 432
        // (tip jitter, range, wrist). OPENMW_RAGDOLL_DRIVE_REACTION=1 to test.
        static const auto driveReaction_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DRIVE_REACTION");
            return text ? std::atoi(text) : 0;
        });
        static const auto& driveReaction = driveReaction_tuned.get();
        if (driveReaction != 0 && mRagdoll->getSoftRoot().mEnabled && mTorsoBodyIndex
            && *mTorsoBodyIndex < telemetry.mBodies.size() && index < telemetry.mBodies.size())
        {
            const JPH::Vec3 lever(
                telemetry.mBodies[index].mCenterOfMass - telemetry.mBodies[*mTorsoBodyIndex].mCenterOfMass);
            mRagdoll->applyExternalBodyWrench(*mTorsoBodyIndex, -force, -(torque + lever.Cross(force)));
        }
        return mRagdoll->applyExternalBodyWrench(index, force, torque);
    }

    // Swing rig v2: the wrench a body needs, produced by the joints between
    // it and the torso instead of pushed on from outside. Each joint j
    // carries tau_j = (c - p_j) x F + T (c the body's centre of mass, p_j
    // the joint anchor) as an equal and opposite torque pair on its child
    // and parent, as a muscle would. In statics the chain then delivers F
    // and T at the body. The spine joints carry it too (the trunk braces
    // the swing): ending the chain at the torso let the reaction turn the
    // chest 34-47 degrees off its pose. The reaction ends in the kinematic
    // pelvis, and the ground. A rigidly attached body (the weapon on the
    // hand) is passed through to its first articulated joint.
        auto PassiveRagdollEntry::applyJointChainWrench(const RagdollCore::RagdollTelemetry& telemetry, std::size_t index,
        JPH::Vec3Arg force, JPH::Vec3Arg torque) -> bool
    {
        if (index >= telemetry.mBodies.size() || !mPelvisBodyIndex)
            return false;
        const JPH::RVec3 centre = telemetry.mBodies[index].mCenterOfMass;
        std::size_t child = index;
        bool applied = false;
        for (int depth = 0; depth < 10 && child != *mPelvisBodyIndex; ++depth)
        {
            const auto joint = std::find_if(telemetry.mConstraints.begin(), telemetry.mConstraints.end(),
                [&](const RagdollCore::ConstraintTelemetry& constraint) { return constraint.mChildBodyIndex == child; });
            if (joint == telemetry.mConstraints.end())
                return applied;
            const std::size_t parent = joint->mParentBodyIndex;
            // The weapon is locked to the hand: its joint transmits the
            // wrench rigidly, so no torque pair there.
            const bool locked = mWeapon && child == mWeapon->mWeaponBody;
            if (!locked)
            {
                const JPH::Vec3 tau = JPH::Vec3(centre - joint->mPosition).Cross(force) + torque;
                mRagdoll->applyExternalBodyWrench(child, JPH::Vec3::sZero(), tau);
                mRagdoll->applyExternalBodyWrench(parent, JPH::Vec3::sZero(), -tau);
                applied = true;
            }
            child = parent;
        }
        return applied;
    }

    // Posture under the tip controller (spec 9.1, G9): fast swings tilted
    // the torso 15-25 degrees through the arm motors. The trunk is held
    // toward its animation orientation by a bounded, critically damped
    // torque whose reaction, as for the weapon drive, is the kinematic
    // root. OPENMW_RAGDOLL_TORSO_HOLD: frequency in Hz (default 5), 0 off.
        void PassiveRagdollEntry::applyPlayerTorsoHold(const RagdollCore::RagdollTelemetry& telemetry)
    {
        // 3 Hz, not 5: at 5 Hz the explicit damping ran past its stability bound
        // at the 60 Hz step and the chest buzzed in pitch at 30 Hz whenever
        // something was drawn (spine2 pitch 12-30 Hz band 120 deg/s RMS,
        // lag-1 autocorrelation -0.82; 3 Hz: 2.6, +0.94). Tilt p90 is the
        // same (unarmed drawn 8.2 -> 7.6, warhammer 2.5 -> 2.7), 2026-09-25.
        static const auto hz_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_TORSO_HOLD", 3.0f); });
        static const auto& hz = hz_tuned.get();
        const bool bareFistTorsoHold = mHscActive && hscStriker().mFist && getPtr() == MWMechanics::getPlayer();
        if (!(hz > 0.0f) || !bareFistTorsoHold || !mTorsoBodyIndex
            || *mTorsoBodyIndex >= telemetry.mBodies.size()
            || !mPelvisBodyIndex || *mPelvisBodyIndex >= telemetry.mBodies.size())
            return;
        auto target = mRagdoll->getWorldBodyRotation(mMotorTargetPose, *mTorsoBodyIndex);
        if (!target)
            return;
        const auto& torso = telemetry.mBodies[*mTorsoBodyIndex];
        JPH::Quat error = target->Normalized() * torso.mRotation.Conjugated();
        if (error.GetW() < 0.0f)
            error = -error;
        JPH::Vec3 axis;
        float angle = 0.0f;
        error.Normalized().GetAxisAngle(axis, angle);
        const float omega = 2.0f * osg::PIf * hz;
        const JPH::Vec3 rootRate = telemetry.mBodies[*mPelvisBodyIndex].mMotion.mAngularVelocity;
        JPH::Vec3 alpha = (angle > 1e-6f ? axis * angle : JPH::Vec3::sZero()) * (omega * omega)
            + (rootRate - torso.mMotion.mAngularVelocity) * (2.0f * omega);
        if (alpha.Length() > 200.0f)
            alpha = alpha.Normalized() * 200.0f;
        // A trunk-sized inertia: mass times a 12-unit radius squared.
        const JPH::Vec3 torque = alpha * (torso.mMass * 144.0f);
        mRagdoll->applyExternalBodyWrench(*mTorsoBodyIndex, JPH::Vec3::sZero(), torque);
        // Swing rig v2: the same torque is a core muscle between pelvis and
        // chest. With the pelvis kinematic its half of the pair goes to the
        // ground either way; written out so the rig stays joint-torque only.
        // Without it the spine motors let the chest sit 12-22 degrees off
        // its heading (s3 replays).
        // Off by default: on the active body this reaction torque on the
        // light pelvis rang at the physics step with a weapon drawn (idle
        // pelvis spin 61 deg/s, sign flipping every tick).
        static const auto holdReaction_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HOLD_REACTION");
            return text ? std::atoi(text) : 0;
        });
        static const auto& holdReaction = holdReaction_tuned.get();
        if (swingRigVersion() >= 2 || (holdReaction != 0 && mRagdoll->getSoftRoot().mEnabled))
            mRagdoll->applyExternalBodyWrench(*mPelvisBodyIndex, JPH::Vec3::sZero(), -torque);
    }

    // KINETIC-2 phase 1, order step 4 (K2-WEAPON-phase1.md, "Hand drive
    // bench"): the weapon carried by the arm's own joints instead of the
    // spring that pulls the weapon body from outside. The grip goes to the
    // wheel's target by joint torques at the shoulder and elbow (their
    // motors let go), gravity on the arm and weapon cancelled joint by
    // joint, the elbow led toward the key's pole; the blade turned by the
    // wrist's own motor to the wheel's rotation (the nearer of its two
    // edges). Each torque a pair on the joint's two bodies: nothing from
    // outside. K2_HAND_DRIVE (settled, was a switch): 0 = the old
    // spring; above 0 = on, the arm joints' strength x that (1 = the
    // profile's, with the weapon's holding allowance). Only where the
    // wheel runs through the KINETIC-2 planner (K2_WEAPON) and a weapon
    // is held.
        auto PassiveRagdollEntry::k2HandDriveScale() -> float
    {
        // K2_HAND_DRIVE, settled (was a switch, "1").
        static constexpr float valueSettled = 1.0f;
        return valueSettled;
    }

    // K2_EDGE_BITE (settled, was a switch): edge lead share,
    // armour stick seconds (contactoutcome, wound).
        auto PassiveRagdollEntry::k2EdgeBite() -> const std::array<float, 2>&
    {
        // K2_EDGE_BITE, settled (was a switch, "0.6,0.1").
        static constexpr std::array<float, 2> valueSettled{ 0.6f, 0.1f };
        return valueSettled;
    }

    // OPENMW_RAGDOLL_K2_POINT_LEAD (registry, experiment): a thrusting
    // spear point's lead share and where its tip zone starts (wound).
        auto PassiveRagdollEntry::k2PointLead() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_POINT_LEAD", value);
            for (float& v : value)
                v = std::isfinite(v) ? std::clamp(v, 0.0f, 1.0f) : 0.0f;
            return value;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_K2_FIST_STEER (registry, experiment): FIST-06's
    // steered fists - on, the mouse counts to the full wind-up, and
    // mode 4's swing (counts against the draw within 0.1 s; 0 = a wound
    // fist is thrown by letting go only).
        auto PassiveRagdollEntry::k2FistSteer() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 5.0f, 220.0f, 75.0f, 1.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_FIST_STEER", value);
            // The fourth: 1 = letting go of a wound fist throws it too
            // (0: only the swing and the click punch, the weapons' rule).
            value[3] = std::isfinite(value[3]) && value[3] > 0.0f ? 1.0f : 0.0f;
            // The mode: 0 off, 1 the steered fists, 2 the feet pick the
            // punch, 3 the crosshair picks it, 4 a click the crosshair's
            // and a hold wound up by the mouse as the weapons (FIST-12),
            // 5 single-button spammable LMB combos + hold-drag power punches,
            // with RMB free for Guard / Palm Parry / Shove.
            value[0] = std::isfinite(value[0]) && value[0] > 0.0f
                ? (value[0] >= 5.0f ? 5.0f
                    : value[0] >= 4.0f ? 4.0f
                    : value[0] >= 3.0f ? 3.0f
                    : value[0] >= 2.0f ? 2.0f
                    : 1.0f)
                : 0.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 50.0f, 2000.0f) : 220.0f;
            value[2] = std::isfinite(value[2]) ? (value[2] > 0.0f ? std::clamp(value[2], 20.0f, 600.0f) : 0.0f) : 75.0f;
            return value;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_K2_FIST_DRIVE (registry, experiment): a punching
    // fist's drive - Hz and the acceleration cap in g; 0 = the hands'.
        auto PassiveRagdollEntry::k2FistDrive() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 9.5f, 24.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_FIST_DRIVE", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], 0.0f, 15.0f) : 9.5f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 4.0f, 45.0f) : 24.0f;
            return value;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_K2_FIST_STANCE (registry, experiment): the fists'
    // stance on the move - the shoulders' line from square to the view
    // (degrees, negative = the left shoulder forward), the turn's share,
    // the share of the clip's side tilt taken out.
        auto PassiveRagdollEntry::k2FistStance() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ -24.0f, 0.80f, 0.70f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_FIST_STANCE", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], -90.0f, 90.0f) : -24.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 0.0f, 1.0f) : 0.80f;
            value[2] = std::isfinite(value[2]) ? std::clamp(value[2], 0.0f, 1.0f) : 0.70f;
            return value;
        });
        return value_tuned.get();
    }

    // K2_FIST_CHARGE (settled, was a switch): a charged
    // fist's further draw (u), the trunk's coil (rad), and whether the
    // charge is the blow's strength.
        auto PassiveRagdollEntry::k2FistCharge() -> const std::array<float, 3>&
    {
        // Keep charged chambers compact beside the shoulder/cheek instead
        // of yanking the arm behind the back during hooks.
        static constexpr std::array<float, 3> valueSettled{ 10.0f, 0.50f, 1.0f };
        return valueSettled;
    }

    // Strength carried by this hand's punch (charge / combo finisher, 0..1).
        auto PassiveRagdollEntry::fistStrikeStrength(std::uint32_t bodyIdentity) const -> float
    {
        if (!mRagdoll)
            return 0.0f;
        const std::array<const std::optional<RagdollArmChain>*, 2> arms{ &mLeftArm, &mRightArm };
        for (std::size_t side = 0; side < 2; ++side)
            if (*arms[side]
                && mRagdoll->getBodyId((*arms[side])->mHand).GetIndexAndSequenceNumber() == bodyIdentity)
                return mFistPower[side];
        return 0.0f;
    }

    // OPENMW_RAGDOLL_K2_FIST_STEP (registry, experiment): the furthest a
    // punch's lunge carries the hips (u) and the chests' distance it
    // lunges to (u); the first 0 = off.
        auto PassiveRagdollEntry::k2FistStep() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 28.0f, 36.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_FIST_STEP", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], 0.0f, 80.0f) : 28.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 20.0f, 100.0f) : 36.0f;
            return value;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_NPC_FISTS (registry) = "jab, step" (R3 Fists 11-25):
    // an unarmed NPC throws FIST-02's jab-cross alternation and lunges
    // (K2_FIST_STEP) at a foe out of reach, as the player does. Unarmed
    // NPCs threw every punch with the right hand and never stepped in.
    // 0,0 = today (RagdollCore::NpcFistSettings).
        auto PassiveRagdollEntry::npcFists() -> const RagdollCore::NpcFistSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<RagdollCore::NpcFistSettings>([] {
            std::array<float, 2> value{ 1.0f, 1.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_NPC_FISTS", value);
            RagdollCore::NpcFistSettings result;
            result.mJab = std::isfinite(value[0]) && value[0] > 0.0f;
            result.mStep = std::isfinite(value[1]) && value[1] > 0.0f;
            return result;
        });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_FIST_STEP_STEADY (registry): 1 = no K2_FIST_STEP lunge
    // while staggering or stunned (RagdollCore::fistLungeGap); 0 = as before.
        auto PassiveRagdollEntry::fistStepSteady() -> bool
    {
        static const auto value_tuned
            = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_FIST_STEP_STEADY", 1.0f) > 0.0f; });
        return value_tuned.get();
    }

    // OPENMW_RAGDOLL_FIST_THROUGH (registry): the share of its chord a hook or
    // uppercut aims through its end (RagdollCore::fistLinePunchPose); 0 = today.
        auto PassiveRagdollEntry::fistThrough() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>(
            [] { return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_FIST_THROUGH", 0.35f), 0.0f, 1.0f); });
        return value_tuned.get();
    }

    // K2_FIST_TRUE (settled, was a switch): reach (of the
    // arm's length), the strike's hold and return (s), the strike's time
    // (x the short weapons'); reach 0 = off.
        auto PassiveRagdollEntry::k2FistTrue() -> const std::array<float, 4>&
    {
        // Full arm extension + weighted ~11-frame peak hold (0.18 s) before retraction.
        static constexpr std::array<float, 4> valueSettled{ 1.0f, 0.18f, 0.28f, 0.85f };
        return valueSettled;
    }

    // The player's bare fists under K2_FIST_TRUE.
        auto PassiveRagdollEntry::fistsTrue() const -> bool
    {
        return mHscActive && hscStriker().mFist && getPtr() == MWMechanics::getPlayer();
    }

    // K2_FIST_TRUE: a fist's commanded place, kept within the arm's reach
    // of its shoulder.
        auto PassiveRagdollEntry::fistWithinReach(JPH::RVec3Arg target, const std::optional<RagdollArmChain>& arm) const -> JPH::RVec3
    {
        if (!arm || !(mFistArmLength > 1.0f) || !mCurrentPhysicsPoseCaptured)
            return target;
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
        if (!shoulder)
            return target;
        const JPH::Vec3 out(target - *shoulder);
        const float limit = k2FistTrue()[0] * mFistArmLength;
        const float length = out.Length();
        return length > limit ? *shoulder + JPH::RVec3(out * (limit / length)) : JPH::RVec3(target);
    }


    // One update per hand per step. The target stays on the camera ray
    // through the late strike, then eases back to the authored recovery.
        auto PassiveRagdollEntry::aimFist(std::size_t side, JPH::RVec3Arg target, float cut, float duration) -> JPH::RVec3
    {
        const auto& arm = side == 0 ? mLeftArm : mRightArm;
        if (!fistsTrue() || !arm || !mSwingAimRayOrigin
            || mSwingAimRayDirection.LengthSq() < 1e-6f || mGuardActive
            || mFistHudCharge[side] >= 0.0f)
        {
            mFistAimBlend[side] = 0.0f;
            return target;
        }
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
        if (!shoulder)
            return target;
        float& weight = mFistAimBlend[side];
        if (cut >= 0.0f)
        {
            const float u = std::clamp(cut / 0.35f, 0.0f, 1.0f);
            weight = u * u * (3.0f - 2.0f * u);
        }
        else
            weight *= std::exp(-8.0f * std::max(duration, 0.0f));
        // Clamp extreme upward/downward camera ray pitches to safe anatomical
        // shoulder reach (-64 deg standing / -78 deg crouched .. +48 deg up)
        // so crouching lets fists drive straight down onto prone foes without
        // wrenching shoulders or toppling!
        const bool crouched = !getPtr().isEmpty() && getPtr().getClass().isActor()
            && getPtr().getClass().getCreatureStats(getPtr()).getStance(
                MWMechanics::CreatureStats::Stance_Sneak);
        JPH::Vec3 safeRay = mSwingAimRayDirection.Normalized();
        {
            const float flat = std::hypot(safeRay.GetX(), safeRay.GetY());
            const float el = std::atan2(safeRay.GetZ(), flat);
            const float minEl = crouched ? -1.36f : -1.12f;
            const float clampedEl = std::clamp(el, minEl, 0.84f);
            if (std::abs(clampedEl - el) > 1e-4f)
            {
                const JPH::Vec3 horiz = flat > 1e-4f
                    ? JPH::Vec3(safeRay.GetX() / flat, safeRay.GetY() / flat, 0.0f)
                    : mFistForward;
                safeRay = (horiz * std::cos(clampedEl) + JPH::Vec3(0.0f, 0.0f, std::sin(clampedEl))).Normalized();
            }
        }
        const float reachMax = k2FistTrue()[0] * mFistArmLength;
        JPH::Vec3 aimed = RagdollCore::aimFistTarget(JPH::Vec3(target - *shoulder),
            JPH::Vec3(*mSwingAimRayOrigin - *shoulder), safeRay, reachMax, weight);
        // When aiming downward toward a knocked-down/paralyzed foe in front,
        // smoothly converge the punch onto their torso/head so ground-and-pound
        // connects reliably instead of swinging horizontally above them.
        if (weight > 0.05f && mHscFoe && hscFoeDowned() && safeRay.GetZ() < -0.10f)
        {
            const JPH::Vec3 toFoe(*mHscFoe + JPH::RVec3(0.0, 0.0, crouched ? 3.0 : 6.0) - *shoulder);
            const float foeDist = toFoe.Length();
            if (foeDist > 4.0f && foeDist < reachMax + 48.0f)
            {
                const JPH::Vec3 foeDir = toFoe / foeDist;
                if (foeDir.Dot(safeRay) > (crouched ? 0.42f : 0.55f))
                {
                    const JPH::Vec3 foeAim = foeDir * std::min(foeDist, reachMax);
                    aimed = aimed + (foeAim - aimed) * ((crouched ? 0.78f : 0.65f) * weight);
                }
            }
        }
        return *shoulder + JPH::RVec3(aimed);
    }

        auto PassiveRagdollEntry::k2FistWound() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 0.14f, 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_FIST_WOUND", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], 0.0f, 0.5f) : 0.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 0.0f, 2.0f) : 0.0f;
            return value;
        });
        return value_tuned.get();
    }

    // True when `index` is either bare fist actively driving a punch (symmetric!).
        auto PassiveRagdollEntry::fistPunchDriven(std::size_t index) const -> bool
    {
        if (!(k2FistDrive()[0] > 0.0f) || !bareFistPlannerActive())
            return false;
        if (mLeftArm && index == mLeftArm->mHand)
            return mFistDriveActive[0];
        if (mRightArm && index == mRightArm->mHand)
            return mFistDriveActive[1];
        return false;
    }

        auto PassiveRagdollEntry::fistRecoverDriven(std::size_t index) const -> bool
    {
        if (!(k2FistDrive()[0] > 0.0f) || !bareFistPlannerActive())
            return false;
        if (mLeftArm && index == mLeftArm->mHand)
            return mFistRecoverActive[0];
        if (mRightArm && index == mRightArm->mHand)
            return mFistRecoverActive[1];
        return false;
    }

    // K2_LEFT_PUNCH (settled, was a switch): the left punch's
    // share of its line's trunk turn, and whether its line follows the view.
        auto PassiveRagdollEntry::k2LeftPunch() -> const std::array<float, 2>&
    {
        // Full-body left-hand torso rotation share + view-following punch aim.
        static constexpr std::array<float, 2> valueSettled{ 0.85f, 1.0f };
        return valueSettled;
    }

    // OPENMW_RAGDOLL_K2_WEAPON_PACE (registry, tunable): the weapon's
    // response, the player's and the NPCs'.
        auto PassiveRagdollEntry::k2WeaponResponse(bool player) -> float
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 1.0f, 1.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_WEAPON_PACE"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            for (float& v : value)
                v = std::isfinite(v) ? std::clamp(v, 0.5f, 3.0f) : 1.0f;
            return value;
        });
        return value_tuned.get()[player ? 0 : 1];
    }

    // K2_DRIVE_RESPONSE (registry): a one-handed weapon's hand drive takes
    // the weapon's response (K2_WEAPON_PACE) up to this, the wheel's timing
    // all of it; a two-hander's second hand steadies its own (capped so a
    // 1.5x faster wheel pace keeps the left support grip solidly attached).
        auto PassiveRagdollEntry::k2DriveResponse(bool player, bool oneHanded) -> float
    {
        const float response = k2WeaponResponse(player);
        if (!oneHanded)
            return std::min(response, 2.15f);
        static constexpr float capSettled = 1.45f;
        return std::min(response, capSettled);
    }

        auto PassiveRagdollEntry::applyK2HandDrive(float duration) -> bool
    {
        const float scale = k2HandDriveScale();
        if (paralyzeStiff() || !(scale > 0.0f) || duration <= 0.0f || !mHscActive || !mRightArm || !mWeapon
            || !mWeapon->mAttached || !mRagdoll)
        {
            mK2PreviousGrip.reset();
            mK2PreviousRotation.reset();
            return false;
        }
        RagdollCore::RagdollTelemetry telemetry;
        if (!mRagdoll->captureTelemetry(telemetry))
            return false;
        const RagdollArmChain& arm = *mRightArm;
        const std::size_t weaponBody = mWeapon->mWeaponBody;
        if (weaponBody >= telemetry.mBodies.size() || arm.mHand >= telemetry.mBodies.size())
            return false;
        applyPlayerTorsoHold(telemetry);

        RagdollCore::HandChain chain;
        const std::array<std::size_t, 3> children{ arm.mShoulder, arm.mElbow, arm.mHand };
        for (std::size_t j = 0; j < 3; ++j)
        {
            for (const RagdollCore::ConstraintTelemetry& constraint : telemetry.mConstraints)
                if (constraint.mChildBodyIndex == children[j])
                    chain.mJoint[j] = constraint.mPosition;
            if (mK2StrengthWeapon != weaponBody || !(mK2Strength[j] > 0.0f))
            {
                const auto motor = mRagdoll->getMotorDebug(children[j]);
                if (motor && motor->mMaximumTorque > 0.0f)
                    mK2Strength[j] = motor->mMaximumTorque;
            }
            chain.mStrength[j] = mK2Strength[j] * scale;
        }
        if (mK2StrengthWeapon != weaponBody)
            Log(Debug::Info) << "RAGDOLL_K2_HAND strength actor=" << getPtr().getCellRef().getRefId()
                             << " shoulder=" << mK2Strength[0] << " elbow=" << mK2Strength[1]
                             << " wrist=" << mK2Strength[2] << " scale=" << scale;
        mK2StrengthWeapon = weaponBody;
        if (!(chain.mStrength[0] > 0.0f && chain.mStrength[1] > 0.0f && chain.mStrength[2] > 0.0f))
            return false;
        const std::array<std::size_t, 4> bodies{ arm.mShoulder, arm.mElbow, arm.mHand, weaponBody };
        for (std::size_t b = 0; b < 4; ++b)
            chain.mBody[b] = { telemetry.mBodies[bodies[b]].mCenterOfMass, telemetry.mBodies[bodies[b]].mMass };
        // K2_HAND_EFFECTIVE_MASS (registry): the weapon's own inertia.
        // "grip, turn": the grip's mass, the blade's turn's inertia.
        // K2_HAND_EFFECTIVE_MASS, settled (was a switch, "1,1": both on).
        // One-handed only: on a two-hander (the iron spear) the wrist went
        // 25 deg past its limit with it (VARIANT-01 11-07).
        if (!mWeapon->mTwoHanded)
        {
            chain.mWeaponInertia = mWeapon->mCrossInertia;
            chain.mRigidTurn = true;
        }
        // K2_TWO_HAND_TURN (registry): "wide, close" - the share of a
        // two-hander's own inertia its turn is sized on, for a wide grip
        // (spear, staff) and for close two-handers. Battle axes and
        // warhammers carry 19-23 u of haft behind the right hand so their
        // centre sits only 10-13 u ahead (point-mass lever^2 = 106-159 vs
        // claymore's 936), starving rotation torque 6x unless mCrossInertia
        // is included.
        static constexpr std::array<float, 2> twoHandTurnSettled{ 1.0f, 0.95f };
        if (mWeapon->mTwoHanded)
        {
            const float turnShare = mWeapon->mHeavyAxeOrHammer ? 1.25f
                : twoHandTurnSettled[mWeapon->mShoulderRestStance ? 1 : 0];
            chain.mTurnInertia = mWeapon->mCrossInertia * turnShare;
        }
        const RagdollCore::BodyTelemetry& hand = telemetry.mBodies[arm.mHand];
        chain.mGrip = hand.mPosition;
        chain.mGripVelocity = hand.mMotion.mLinearVelocity
            + hand.mMotion.mAngularVelocity.Cross(JPH::Vec3(hand.mPosition - hand.mCenterOfMass));
        chain.mHandRotation = hand.mRotation;
        chain.mHandAngularVelocity = hand.mMotion.mAngularVelocity;

        RagdollCore::HandDriveGoal goal;
        goal.mGrip = mHscGrip;
        if (!mHscWorldRotation)
            return false;
        goal.mRotation = *mHscWorldRotation;
        goal.mBladeAxis = hscStriker().mBladeAxis;
        if (mRightArmTarget)
            goal.mPole = mRightArmTarget->mWorldBend.NormalizedOr(-JPH::Vec3::sAxisZ());
        // Phase 2: apply grinding BladeBind inward compression + continuous
        // defender body press, and yield guard posture downward/inward when
        // arm-strained while keeping wrist damping >= critical.
        if (mBladeBind.active())
        {
            JPH::Vec3 bindPushImpulse = JPH::Vec3::sZero();
            const JPH::Vec3 bindOffset = mBladeBind.step(duration, bindPushImpulse);
            goal.mGrip += JPH::RVec3(bindOffset);
            if (duration > 1e-5f && bindPushImpulse.LengthSq() > 1e-4f)
            {
                const JPH::Vec3 bindForce = bindPushImpulse / duration;
                if (mTorsoBodyIndex && *mTorsoBodyIndex < mRagdoll->getBodyCount())
                    mRagdoll->applyExternalBodyWrench(*mTorsoBodyIndex, bindForce * 0.60f, JPH::Vec3::sZero());
                if (mPelvisBodyIndex && *mPelvisBodyIndex < mRagdoll->getBodyCount())
                    mRagdoll->applyExternalBodyWrench(*mPelvisBodyIndex, bindForce * 0.40f, JPH::Vec3::sZero());
            }
        }
        if (mAttackStage != AttackStage::Wind && mAttackStage != AttackStage::Cut)
        {
            const JPH::Vec3 strainOffset = RagdollCore::guardStrainYieldOffset(
                armStrength(), reactionForward(), JPH::Vec3::sAxisZ());
            goal.mGrip += JPH::RVec3(strainOffset);
        }
        if (mK2PreviousGrip)
        {
            goal.mGripVelocity = JPH::Vec3(goal.mGrip - *mK2PreviousGrip) / duration;
            // A reversal or cut-line handoff step jump is not a physical velocity.
            if (mWeapon->mWideSpearGrip)
                if (const float v = goal.mGripVelocity.Length(); v > 1500.0f)
                    goal.mGripVelocity *= 1500.0f / v;
        }
        if (mK2PreviousRotation)
        {
            JPH::Quat delta = (goal.mRotation * mK2PreviousRotation->Conjugated()).Normalized();
            if (delta.GetW() < 0.0f)
                delta = -delta;
            JPH::Vec3 axis;
            float turn = 0.0f;
            delta.GetAxisAngle(axis, turn);
            if (turn > 1e-6f)
            {
                float speed = turn / duration;
                if (mWeapon->mWideSpearGrip)
                    speed = std::min(speed, 24.0f);
                goal.mAngularVelocity = axis * speed;
            }
        }
        mK2PreviousGrip = goal.mGrip;
        mK2PreviousRotation = goal.mRotation;

        const bool isPlayerDrive = getPtr() == MWMechanics::getPlayer();
        const float driveControl = isPlayerDrive ? std::max(mSwingStats.mControl, 0.72f) : mSwingStats.mControl;
        const float npcFullBoost = (!isPlayerDrive && mNpcStrikeFullPower && mAttackStage == AttackStage::Cut)
            ? (1.0f + 0.16f * aiThreatRank())
            : 1.0f;
        const float driveResp = k2DriveResponse(isPlayerDrive, !mWeapon->mTwoHanded)
            * (isPlayerDrive ? (mWeapon->mTwoHanded ? 1.32f : 1.14f) : npcFullBoost);
        RagdollCore::HandDriveGains gains = RagdollCore::handDriveGains(
            hscStriker().mWeight, driveControl, driveResp);
        // Long wide-grip polearms (spears, staves) are light in Morrowind item
        // weight (~10) but carry 3-4x a sword's rotational inertia; cap their
        // rotation spring frequency and assist torque for swings and hard
        // reversals so torso recoil doesn't topple the wielder, while leaving
        // unchained straight-line thrusts at full speed.
        const JPH::Vec3 bladeNow = (chain.mHandRotation * *goal.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 bladeWant = (goal.mRotation * *goal.mBladeAxis).NormalizedOr(bladeNow);
        const bool alignedThrust = bladeNow.Dot(bladeWant) > 0.94f;
        const float recentRunSpeed = std::max({ std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()),
            std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
            mStopTravelSpeed });
        const float runBlend = std::clamp((recentRunSpeed - 140.0f) / 80.0f, 0.0f, 1.0f);
        const bool hardAngularReversal = goal.mAngularVelocity.Dot(chain.mHandAngularVelocity) < -10.0f
            && chain.mHandAngularVelocity.Length() > 6.0f;
        const bool fastAngularWhip = goal.mAngularVelocity.Length() > 14.0f
            || chain.mHandAngularVelocity.Length() > 14.0f;
        const bool straightThrust = (mAttackStage == AttackStage::Cut || recentRunSpeed < 60.0f)
            && mPlayerAttackType == "thrust" && !mWheel.chaining() && !hardAngularReversal && !fastAngularWhip
            && alignedThrust;
        const bool limitHaftRotation = mWeapon->mWideSpearGrip && !straightThrust;
        if (mWeapon->mWideSpearGrip)
        {
            if (limitHaftRotation)
                gains.mRotationFrequency = std::min(gains.mRotationFrequency, 8.0f);
            gains.mClampTotalLinear = true;
            gains.mClampTotalAngular = true;
        }
        gains.mRotationTorque = false;
        gains.mDt = duration;
        // Low fatigue makes guard and post-swing recovery feel tangibly
        // heavier without slowing active cuts or causing spring wobble.
        if (mSwingStats.mFatigue < 0.35f && mAttackStage != AttackStage::Cut)
        {
            const float fresh = std::clamp(mSwingStats.mFatigue / 0.35f, 0.0f, 1.0f);
            gains.mStrength *= 0.75f + 0.25f * fresh;
            gains.mMaxAcceleration *= 0.75f + 0.25f * fresh;
            gains.mDamping = std::max(gains.mDamping, 1.12f);
            gains.mRotationDamping = std::max(gains.mRotationDamping, 1.12f);
        }
        // K2_ARM_STRAIN (Phase 2): yield the target pose above, keep wrist
        // damping >= 1.12x critical and preserve rotational crispness so a
        // strained sword never wobbles or rings at 15 Hz.
        if (const float strength = armStrength(); strength < 1.0f)
        {
            gains.mStrength *= 0.35f + 0.65f * strength;
            gains.mFrequency *= std::max(0.75f, std::sqrt(strength));
            gains.mRotationFrequency *= std::max(0.86f, std::sqrt(strength));
            gains.mMaxAcceleration *= std::max(0.65f, strength);
            gains.mMaxAngularAcceleration *= std::max(0.82f, strength);
            gains.mDamping = std::max(gains.mDamping, 1.12f);
            gains.mRotationDamping = std::max(gains.mRotationDamping, 1.12f);
        }
        // K2_HAND_ASSIST (settled): this share of the blade's turn as a
        // torque on the weapon from outside the body (the old spring's
        // way, rotation only), a budget to measure.
        static constexpr float assist = 1.0f;
        gains.mComputeRotation = true;
        const RagdollCore::HandDriveOutput out
            = RagdollCore::solveHandDrive(chain, goal, gains, RagdollCore::UnitModel::GravityUnitsPerSecondSquared);

        // K2_HAND_POSTURE (settled): the arm keeps the game's solved
        // posture on its own motors, and the drive only adds its gravity
        // support and grip push (no spring on the weapon).

        // The torque pairs; the wrist's shared by the hand and the weapon
        // fixed in it, by their inertia about the wrist.
        const auto aboutWrist = [&](std::size_t b) {
            const float r = static_cast<float>((chain.mBody[b].mCenterOfMass - chain.mJoint[2]).Length());
            return chain.mBody[b].mMass * (r * r + 1.0f);
        };
        const float weaponShare = aboutWrist(3) / std::max(1e-6f, aboutWrist(2) + aboutWrist(3));
        const std::array<std::pair<std::size_t, std::size_t>, 3> joints{ std::pair{ arm.mShoulder, arm.mFrame },
            std::pair{ arm.mElbow, arm.mShoulder }, std::pair{ arm.mHand, arm.mElbow } };
        for (std::size_t j = 0; j < 3; ++j)
        {
            if (j == 2)
            {
                mRagdoll->applyExternalBodyWrench(arm.mHand, JPH::Vec3::sZero(), out.mTorque[j] * (1.0f - weaponShare));
                mRagdoll->applyExternalBodyWrench(weaponBody, JPH::Vec3::sZero(), out.mTorque[j] * weaponShare);
            }
            else
                mRagdoll->applyExternalBodyWrench(joints[j].first, JPH::Vec3::sZero(), out.mTorque[j]);
            mRagdoll->applyExternalBodyWrench(joints[j].second, JPH::Vec3::sZero(), -out.mTorque[j]);
        }
        JPH::Vec3 assistTorque = out.mRotationTorque * assist;
        if (mWeapon->mWideSpearGrip)
        {
            const float maxHaftAssistTorque = (limitHaftRotation || runBlend > 0.0f)
                ? (1.2e6f - 0.42e6f * runBlend)
                : 2.5e6f;
            if (const float mag = assistTorque.Length(); mag > maxHaftAssistTorque)
                assistTorque *= maxHaftAssistTorque / mag;
        }
        mRagdoll->applyExternalBodyWrench(weaponBody, JPH::Vec3::sZero(), assistTorque);
        mK2TraceWristTorque = out.mTorque[2].Length();
        mK2TraceAssistTorque = assistTorque.Length();
        mK2TraceWristUtil = out.mUtilization[2];
        mWeaponDriveActive = true;
        if (chamberPathMode())
        {
            mChamberHandError = static_cast<float>((chain.mGrip - mHscGrip).Length());
            mChamberWristError = -1.0f;
            if (mHscWorldRotation)
            {
                const JPH::Quat nearestGoal = RagdollCore::nearestEdgeRotation(
                    *mHscWorldRotation, chain.mHandRotation, hscStriker().mBladeAxis);
                const JPH::Quat delta = (chain.mHandRotation * nearestGoal.Conjugated()).Normalized();
                mChamberWristError
                    = osg::RadiansToDegrees(2.0f * std::acos(std::clamp(std::abs(delta.GetW()), 0.0f, 1.0f)));
            }
            stepReseat(duration);
        }
        // Velocity-fed two-handed regrip assist under K2 HSC: while the
        // support arm is active and unattached (draw, stagger recovery, or
        // re-seating), pull the left hand onto the live weapon's support
        // socket with the weapon's own velocity fed forward so SupportGrip
        // captures cleanly within < 0.15 s instead of lagging > 1.0 u.
        if (mWeaponSupportActive && mLeftArm && !(mSupportGrip && mSupportGrip->attached())
            && mLeftArm->mHand < telemetry.mBodies.size())
        {
            const auto& wBody = telemetry.mBodies[weaponBody];
            const auto& supportHand = telemetry.mBodies[mLeftArm->mHand];
            std::optional<JPH::RVec3> anchor;
            if (mSupportGripFrame)
                anchor = wBody.mCenterOfMass
                    + JPH::RVec3(wBody.mRotation * mSupportGripFrame->mRequest.mSecondLocalAnchor);
            else if (mLeftArmTarget && mLeftArmTarget->mWeaponSupport)
                anchor = mLeftArmTarget->mWorldTarget;
            if (anchor)
                driveBodyToward(telemetry, mLeftArm->mHand, *anchor, supportHand.mRotation, mBodyDriveHistory[3],
                    JPH::Vec3::sAxisY(), supportHand.mMass * 16.0f, supportHand.mMass * 16.0f, duration);
            else
                mBodyDriveHistory[3] = {};
        }
        else
            mBodyDriveHistory[3] = {};
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            static unsigned rows = 0;
            if (rows < 3000 && (++rows % 10) == 0)
            {
                const JPH::Vec3 bladeNow = (chain.mHandRotation * *goal.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                const JPH::Vec3 bladeWant = (goal.mRotation * *goal.mBladeAxis).NormalizedOr(bladeNow);
                Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_HAND s=" << mChamberS
                                 << " hand_err=" << JPH::Vec3(goal.mGrip - chain.mGrip).Length() << " blade_err="
                                 << osg::RadiansToDegrees(std::acos(std::clamp(bladeNow.Dot(bladeWant), -1.0f, 1.0f)))
                                 << " util=" << out.mUtilization[0] << ',' << out.mUtilization[1] << ','
                                 << out.mUtilization[2]
                                 // Round 4 (the wobble after a beaten guard): whose arm,
                                 // its strain strength and its knock.
                                 << " actor=" << getPtr().getCellRef().getRefId()
                                 << std::setprecision(2) << " strength=" << armStrength()
                                 << " knock=" << mWeaponKnock;
            }
        }
        return true;
    }


        void PassiveRagdollEntry::applyPlayerWeaponDrive(float duration)
    {
        mWeaponDriveActive = false;
        if (paralyzeStiff())
        {
            mWeaponDriveRamp = 0.0f;
            return;
        }
        if (applyK2HandDrive(duration))
            return;
        const bool weapon = weaponDriveEligible() && duration > 0.0f;
        const bool fists = !weapon && fistDriveEligible() && duration > 0.0f;
        static const auto driveRamp_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WEAPON_DRIVE_RAMP", 1.0f) > 0.0f; });
        static const auto& driveRamp = driveRamp_tuned.get();
        if (!weapon)
        {
            mBodyDriveHistory[0] = {};
            const bool rollGravityComp = rollHoldsWeaponArms() && duration > 0.0f && mPowered && mRagdoll
                && mWeapon && mWeapon->mAttached;
            if (rollGravityComp)
            {
                // Cancel deadweight gravity while rolling so a heavy warhammer/claymore
                // rides effortlessly across the tucked chest without dragging the arms.
                mWeaponDriveRamp = 0.0f;
                RagdollCore::RagdollTelemetry fade;
                if (mRagdoll->captureTelemetry(fade) && mWeapon->mWeaponBody < fade.mBodies.size())
                {
                    const float mass = fade.mBodies[mWeapon->mWeaponBody].mMass;
                    mRagdoll->applyExternalBodyWrench(mWeapon->mWeaponBody,
                        JPH::Vec3(0.0f, 0.0f, mass * RagdollCore::UnitModel::GravityUnitsPerSecondSquared),
                        JPH::Vec3::sZero());
                }
            }
            else if (driveRamp && mWeaponDriveRamp > 0.0f && duration > 0.0f && mPowered && mRagdoll && mWeapon
                && mWeapon->mAttached)
            {
                mWeaponDriveRamp = std::max(0.0f, mWeaponDriveRamp - duration / 0.2f);
                RagdollCore::RagdollTelemetry fade;
                if (mRagdoll->captureTelemetry(fade) && mWeapon->mWeaponBody < fade.mBodies.size())
                {
                    const float mass = fade.mBodies[mWeapon->mWeaponBody].mMass;
                    const float k = mWeaponDriveRamp * mWeaponDriveRamp * (3.0f - 2.0f * mWeaponDriveRamp);
                    mRagdoll->applyExternalBodyWrench(mWeapon->mWeaponBody,
                        JPH::Vec3(0.0f, 0.0f, mass * RagdollCore::UnitModel::GravityUnitsPerSecondSquared * k),
                        JPH::Vec3::sZero());
                }
            }
            else
                mWeaponDriveRamp = 0.0f;
        }
        else
            mWeaponDriveRamp = driveRamp ? std::min(1.0f, mWeaponDriveRamp + duration / (mHscActive ? 0.3f : 0.5f)) : 1.0f;
        if (!fists)
            mBodyDriveHistory[1] = mBodyDriveHistory[2] = {};
        if (!weapon && !fists)
            return;
        RagdollCore::RagdollTelemetry telemetry;
        if (!mRagdoll->captureTelemetry(telemetry))
            return;
        applyPlayerTorsoHold(telemetry);
        if (weapon && mHscActive && chamberPathMode())
        {
            // How far the physical hand and its rotation are from what the
            // path asked (the applied pose is not in world terms: the solve
            // shifts it by the pelvis' difference from the body's).
            const auto actual = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
            const auto actualRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mRightArm->mHand);
            mChamberHandError = actual ? static_cast<float>((*actual - mHscGrip).Length()) : -1.0f;
            mChamberWristError = -1.0f;
            if (actualRotation && mHscWorldRotation)
            {
                const JPH::Quat nearestGoal = RagdollCore::nearestEdgeRotation(
                    *mHscWorldRotation, *actualRotation, hscStriker().mBladeAxis);
                const JPH::Quat delta = (*actualRotation * nearestGoal.Conjugated()).Normalized();
                mChamberWristError
                    = osg::RadiansToDegrees(2.0f * std::acos(std::clamp(std::abs(delta.GetW()), 0.0f, 1.0f)));
            }
            stepReseat(duration);
            // The no-lag diagnostic (OPENMW_RAGDOLL_HSC_PUPPET=1): the arm
            // is put exactly at the solved pose, about the physical
            // collarbone, the weapon carried rigidly in its hand, no drive.
            static const auto puppet_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_PUPPET", 0.0f) > 0.0f; });
            static const auto& puppet = puppet_tuned.get();
            if (puppet)
            {
                seatArmAtPose(*mRightArm, mManualMotorPose);
                mBodyDriveHistory[0] = {};
                return;
            }
        }
        if (weapon)
        {
            auto hand = mRagdoll->getWorldBodyPosition(mManualMotorPose, mRightArm->mHand);
            auto handRotation = mRagdoll->getWorldBodyRotation(mManualMotorPose, mRightArm->mHand);
            // Hand control: the weapon to the commanded grip and
            // blade (driven to the arm solve's hand instead, the blade
            // pointed the opposite way: DRAG-01 goal right, blade left).
            if (mHscActive && mHscWorldRotation)
            {
                hand = mHscGrip;
                handRotation = *mHscWorldRotation;
            }
            if (!hand || !handRotation || mWeapon->mWeaponBody >= telemetry.mBodies.size())
                return;
            const float mass = telemetry.mBodies[mWeapon->mWeaponBody].mMass;
            // Rod inertia about the centre of mass: across the blade from
            // the weapon length, about the long axis a hand-sized radius.
            JPH::Quat rotation = handRotation->Normalized();
            // Never ask the hand past its wrist limit against the forearm
            // as it physically is: the commanded forearm leads the real one
            // in a fast drag, and pulling the weapon to the commanded hand
            // bent the wrist 60-75 degrees past its limit.
            const auto wrist = mRagdoll->getSwingTwistJointGeometry(mRightArm->mHand);
            if (wrist && mRightArm->mHand < mManualMotorPose.mBodyTransforms.size()
                && mRightArm->mElbow < mCurrentPhysicsPose.mBodyTransforms.size())
            {
                const auto modelTarget = mRagdoll->getModelRotation(rotation);
                const JPH::Quat commanded = modelTarget ? modelTarget->Normalized()
                                                        : mManualMotorPose.mBodyTransforms[mRightArm->mHand].mRotation;
                const JPH::Quat toWorld = (rotation * commanded.Conjugated()).Normalized();
                if (const auto clamped = RagdollCore::clampSwingTwistJointOrientation(*wrist,
                        mCurrentPhysicsPose.mBodyTransforms[mRightArm->mElbow].mRotation, commanded))
                    rotation = (toWorld * *clamped).Normalized();
            }
            // The wrist yields instead of breaking (the tendon reflex,
            // autogenic inhibition: overstretched, the muscle lets go).
            // After a fast rising cut the drive held the blade while the
            // arm arrived in another elbow branch, and the measured wrist
            // sat 50-68 deg past its limit with a legal target, the arm
            // 18-26 units off (LINES-01). Past 10 deg the drive's
            // frequency falls, to 0.4 at 40 deg, and recovers at 2/s.
            // A softer drive throughout (2 Hz) kept the wrist but missed
            // the slow follow-throughs by 16. OPENMW_RAGDOLL_HSC_WRIST_YIELD=0 = off.
            static const auto wristYield_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_WRIST_YIELD", 1.0f) > 0.0f; });
            static const auto& wristYield = wristYield_tuned.get();
            if (mHscActive && wristYield)
            {
                float outside = wristOutsideDegrees(mRightArm, nullptr);
                // The support wrist too (roadmap item 5): a two-handed grip
                // turned past the left wrist's limit yields the same way.
                static const auto leftYield_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_LEFT_YIELD", 1.0f) > 0.0f; });
                static const auto& leftYield = leftYield_tuned.get();
                if (leftYield && mWeapon->mTwoHanded && mSupportGrip && mSupportGrip->attached())
                    outside = std::max(outside, wristOutsideDegrees(mLeftArm, nullptr));
                const float wanted
                    = outside > 10.0f ? std::clamp(1.0f - (outside - 10.0f) / 50.0f, 0.4f, 1.0f) : 1.0f;
                mHscDriveYield = std::min(wanted, mHscDriveYield + 2.0f * duration);
            }
            else
                mHscDriveYield = 1.0f;
            if (mHscActive && (mReseatEase > 0.0f || mArmRouting))
                mHscDriveYield = 1.0f;
            const float acrossInertia = mass * mWeapon->mLength * mWeapon->mLength / 12.0f;
            // The item's weight carries the momentum whatever the body's
            // physical mass (1 kg under swing rig 1): 0.08 kg per weight
            // unit, as rig 2 builds it (longsword 1.6, claymore 2.2).
            const float carriedMass = std::clamp(mWeapon->mItemWeight * 0.08f, 0.4f, 4.0f);
            const float gripInertia = (acrossInertia + mass * mWeapon->mCenterFromHand.LengthSq())
                * (carriedMass / std::max(mass, 1e-3f));
            if (mLoggedInertiaWeapon != mWeapon->mRecordId)
            {
                mLoggedInertiaWeapon = mWeapon->mRecordId;
                Log(Debug::Info) << "RAGDOLL_WEAPON_INERTIA record=" << mWeapon->mRecordId << " mass=" << mass
                                 << " weight=" << mWeapon->mItemWeight << " carried=" << carriedMass
                                 << " length=" << mWeapon->mLength
                                 << " center_from_hand=" << mWeapon->mCenterFromHand.Length()
                                 << " grip_inertia=" << gripInertia << " momentum_alpha="
                                 << (weaponMomentum() > 0.0f
                                            ? weaponMomentum() * 400.0f * sLongswordGripInertia / gripInertia
                                            : 0.0f);
            }
            JPH::RVec3 centreTarget = *hand + JPH::RVec3(rotation * mWeapon->mCenterFromHand);
            // GRIP-05 murder-stroke: the weapon is held turned half round
            // in the hand (mCenterFromHand is already the hand frame's).
            if (mMurder)
                rotation = (rotation * mMurderTurn).Normalized();
            if (mHscActive && mReseatEase > 0.0f)
            {
                // Re-seating: the grip to its goal with the weapon as it is
                // turned now; the turn is left to the rotation drive.
                const JPH::Quat now = telemetry.mBodies[mWeapon->mWeaponBody].mRotation;
                // (the hand's turn: the weapon's less its turn in the hand, GRIP-05)
                const JPH::RVec3 seated = *hand
                    + JPH::RVec3((now * mMurderTurn.Conjugated()).Normalized() * mWeapon->mCenterFromHand);
                centreTarget = centreTarget + (seated - centreTarget) * static_cast<double>(mReseatEase);
            }
            mWeaponDriveActive = driveBodyToward(telemetry, mWeapon->mWeaponBody,
                centreTarget, rotation, mBodyDriveHistory[0],
                mWeapon->mBladeAxis, acrossInertia, mass * 4.0f, duration, gripInertia);
            mBodyDriveHistory[3] = {};
            return;
        }
        for (int side = 0; side < 2; ++side)
        {
            const auto& arm = side == 0 ? mLeftArm : mRightArm;
            if (!arm || arm->mHand >= telemetry.mBodies.size()
                || std::find(mManualDisabledMotors.begin(), mManualDisabledMotors.end(), arm->mHand)
                    != mManualDisabledMotors.end())
                continue;
            auto hand = mRagdoll->getWorldBodyPosition(mManualMotorPose, arm->mHand);
            auto handRotation = mRagdoll->getWorldBodyRotation(mManualMotorPose, arm->mHand);
            // Symmetric two-hand bare-fist planner: BOTH left and right fists
            // are driven identically by their planned world targets & knuckle axes,
            // clamped to the physical wrist swing-twist limits (matching weapons)
            // so hand orientation torque never wrenches the forearm sideways!
            if (bareFistPlannerActive() && mFistWorldTarget[side])
            {
                hand = *mFistWorldTarget[side];
                JPH::Quat rot = mFistWorldRot[side]
                    ? mFistWorldRot[side]->Normalized()
                    : telemetry.mBodies[arm->mHand].mRotation;
                const auto wrist = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                if (wrist && arm->mHand < mManualMotorPose.mBodyTransforms.size()
                    && arm->mElbow < mCurrentPhysicsPose.mBodyTransforms.size())
                {
                    const auto modelTarget = mRagdoll->getModelRotation(rot);
                    const JPH::Quat commanded = modelTarget ? modelTarget->Normalized()
                                                            : mManualMotorPose.mBodyTransforms[arm->mHand].mRotation;
                    const JPH::Quat toWorld = (rot * commanded.Conjugated()).Normalized();
                    if (const auto clamped = RagdollCore::clampSwingTwistJointOrientation(*wrist,
                            mCurrentPhysicsPose.mBodyTransforms[arm->mElbow].mRotation, commanded))
                        rot = (toWorld * *clamped).Normalized();
                }
                handRotation = rot;
            }
            else if (!(mManualMotorPoseApplied && mManualMotorPoseTick == mCurrentContactPhysicsStep))
                continue;
            if (!hand || !handRotation)
                continue;
            const float mass = telemetry.mBodies[arm->mHand].mMass;
            mWeaponDriveActive |= driveBodyToward(telemetry, arm->mHand, *hand, handRotation->Normalized(),
                mBodyDriveHistory[side + 1], JPH::Vec3::sAxisY(), mass * 16.0f, mass * 16.0f, duration);
        }
    }

        auto PassiveRagdollEntry::swingWristFollowsForearm() -> bool
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_WRIST");
            return !(text && std::string_view(text) == "aim");
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }


    // PLAY-04 weapon roll. The roll of a held weapon about its own long
    // axis used to be integrated from history: a drag turned the edge into
    // every change of mouse direction, the first-person rest kept its own
    // previous roll, and a one-shot opposite-roll test read the current
    // arm. Circles wound the forearm (commanded weapon 84-165 degrees from
    // the first rest 1.4 s after release, native tangle witness), the rest
    // inherited it, and only a redraw read a fresh animation hand. The
    // roll is now a function of the blade direction: the edge lies in the
    // body's sagittal plane, as in a handshake grip. Turning it toward the
    // stroke (OPENMW_RAGDOLL_STROKE_ROLL degrees, default 0) follows the
    // mouse direction, which arrives in bursts: replayed 2026-09-23 drags
    // commanded >20 degree hand jumps on 12-21% of ticks at 45 and on 2%
    // at 0 (axe, claymore, warhammer).
        auto PassiveRagdollEntry::weaponStrokeRollLimit() -> float
    {
        static const auto limit_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STROKE_ROLL");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 90.0f) * osg::PIf / 180.0f : 0.0f;
        });
        static const auto& limit = limit_tuned.get();
        return limit;
    }

    // The edge direction the canonical roll gives a blade pointing along
    // `blade`, before its per-weapon sign. Continuous except for a blade
    // pointing sideways and back.
        auto PassiveRagdollEntry::canonicalWeaponEdge(JPH::Vec3Arg blade, JPH::Vec3Arg right, JPH::Vec3Arg up) -> JPH::Vec3
    {
        const JPH::Vec3 sagittal = right.Cross(blade);
        const float lateral = 1.0f - std::min(1.0f, sagittal.Length());
        JPH::Vec3 edge = sagittal + (up - blade * up.Dot(blade)) * (lateral * lateral);
        edge -= blade * edge.Dot(blade);
        return edge.NormalizedOr(JPH::Vec3::sZero());
    }

        void PassiveRagdollEntry::updateCanonicalEdgeSign(const RagdollCore::WeaponStrikeAxes& axes, JPH::Vec3Arg right, JPH::Vec3Arg up)
    {
        if (!mRightArm)
            return;
        const auto animation = mRagdoll->getWorldBodyRotation(mMotorTargetPose, mRightArm->mHand);
        if (!animation)
            return;
        const JPH::Vec3 blade = (*animation * axes.mLongAxis).NormalizedOr(JPH::Vec3::sZero());
        const JPH::Vec3 edge = *animation * axes.mEdgeAxis;
        const float agreement = edge.Dot(canonicalWeaponEdge(blade, right, up));
        if (std::abs(agreement) > 0.3f)
            mCanonicalEdgeSign = agreement >= 0.0f ? 1.0f : -1.0f;
    }

    // World hand rotation that points the long axis along `direction`
    // with the canonical roll, turned toward `stroke` (a world velocity).
        auto PassiveRagdollEntry::canonicalWeaponHandRotation(const RagdollCore::WeaponStrikeAxes& axes,
        JPH::Vec3Arg direction, JPH::Vec3Arg right, JPH::Vec3Arg up, JPH::Vec3Arg stroke) const -> std::optional<JPH::Quat>
    {
        const JPH::Vec3 blade = direction.NormalizedOr(JPH::Vec3::sZero());
        if (blade.IsNearZero())
            return std::nullopt;
        JPH::Vec3 edge = canonicalWeaponEdge(blade, right, up) * mCanonicalEdgeSign;
        const float limit = weaponStrokeRollLimit();
        JPH::Vec3 across = stroke - blade * stroke.Dot(blade);
        const float speed = across.Length();
        if (!edge.IsNearZero() && limit > 0.0f && speed > 1e-3f)
        {
            across /= speed;
            if (across.Dot(edge) < 0.0f)
                across = -across;
            // Slow strokes barely roll: a pause is not a new direction.
            const float weight = std::clamp(speed / 60.0f, 0.0f, 1.0f);
            const float angle = std::clamp(
                std::atan2(blade.Dot(edge.Cross(across)), edge.Dot(across)) * weight, -limit, limit);
            edge = JPH::Quat::sRotation(blade, angle) * edge;
        }
        return RagdollCore::alignedStrikeHandRotation(axes, blade, edge);
    }

    // Bound how fast a drag may turn the commanded weapon. Mouse input
    // reaches the physics step in bursts (13-18% of ticks empty, p90 about
    // 227 counts), and near the tip-control pivot a small hand move swings
    // the blade direction a long way: the staff replay asked for 29
    // degrees in a tick. OPENMW_RAGDOLL_WRIST_SLEW, degrees per second.
        auto PassiveRagdollEntry::swingHandSlewRate() -> float
    {
        static const auto rate_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WRIST_SLEW");
            const float value = text ? static_cast<float>(std::atof(text)) : 720.0f;
            return std::isfinite(value) && value > 0.0f ? value * osg::PIf / 180.0f : 0.0f;
        });
        static const auto& rate = rate_tuned.get();
        return rate;
    }

        auto PassiveRagdollEntry::slewSwingHandRotation(const std::optional<JPH::Quat>& wanted) const -> std::optional<JPH::Quat>
    {
        const float limit = swingHandSlewRate() * mSwingHandSlewDuration;
        if (!wanted || !mSwingHandRotation || !(limit > 0.0f))
            return wanted;
        const JPH::Quat previous = *mSwingHandRotation;
        const float dot = std::clamp(std::abs(previous.Dot(*wanted)), 0.0f, 1.0f);
        const float angle = 2.0f * std::acos(dot);
        if (angle <= limit)
            return wanted;
        const JPH::Quat target = previous.Dot(*wanted) < 0.0f ? -*wanted : *wanted;
        return previous.SLERP(target, limit / angle).Normalized();
    }


        auto PassiveRagdollEntry::nativeAttackSwingProfile(const RagdollCore::WeaponSwingProfile& swing) const -> RagdollCore::WeaponSwingProfile
    {
        auto attack = swing;
        const auto& drive = nativeAttackDrive();
        attack.mMotorTorqueScale *= drive.mTorqueScale;
        attack.mSpringFrequency = drive.mFrequency;
        attack.mSpringDamping = drive.mDamping;
        return attack;
    }


    // Vanilla picks the attack from the movement keys. The same rule read
    // from the body's own commanded velocity, limited to what the weapon
    // can do (a fist or a dagger has no chop).
        auto PassiveRagdollEntry::choosePlayerAttackType() const -> std::string_view
    {
        const MWWorld::Ptr actor = getPtr();
        const ESM::Weapon* weapon = nullptr;
        if (actor.getClass().hasInventoryStore(actor))
        {
            const auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot != inventory.end() && slot->getType() == ESM::Weapon::sRecordId)
                weapon = slot->get<ESM::Weapon>()->mBase;
        }
        const MWMechanics::WeaponAttackCandidates allowed = MWMechanics::weaponAttackCandidates(weapon);
        const float along = mRawTargetHorizontalVelocity.Dot(mSwingForward);
        const float across = mRawTargetHorizontalVelocity.Dot(mSwingRight);
        const float speed = std::hypot(along, across);
        std::string_view wanted = "chop";
        if (speed > 10.0f && std::abs(along) > std::abs(across) + 0.2f * speed)
            wanted = "thrust";
        else if (speed > 10.0f && std::abs(across) > std::abs(along) + 0.2f * speed)
            wanted = "slash";
        const auto can = [&](std::string_view type) {
            return type == "thrust" ? allowed.mThrust : type == "slash" ? allowed.mSlash : allowed.mChop;
        };
        if (can(wanted))
            return wanted;
        for (const std::string_view fallback : { "thrust", "slash", "chop" })
            if (can(fallback))
                return fallback;
        return wanted;
    }


    // The native attack's animation hand biased toward an aim point,
    // clamped to the arm's reach. Shared by the AI strike and the player's
    // own quick or charged attack so the blow lands where the attack is
    // pointed, not where the clip happens to swing.
        auto PassiveRagdollEntry::strikeAssistTarget(JPH::RVec3Arg aimPoint) const -> std::optional<JPH::RVec3>
    {
        if (!mRightArm || !mCurrentPhysicsPoseCaptured)
            return std::nullopt;
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
        const auto animHand = mRagdoll->getWorldBodyPosition(mMotorTargetPose, mRightArm->mHand);
        if (!shoulder || !animHand)
            return std::nullopt;
        const auto geometry
            = mRagdoll->getHingeLegGeometry(mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const auto worldUnit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!reach || !worldUnit || !(reach->second > 0.0f))
            return std::nullopt;
        const float reachWorld = reach->second * worldUnit->Length();
        const float distance = static_cast<float>((aimPoint - *shoulder).Length());
        if (distance <= 1e-3f)
            return std::nullopt;
        JPH::RVec3 assist = aimPoint;
        // An armed strike places the hand so the outer blade or head meets
        // the aim; punching the grip into the body is what made the butt
        // land the blows.
        if (mWeapon && mWeapon->mAttached && mWeapon->mWeaponBody < mRagdoll->getBodyCount())
        {
            if (getPtr() == MWMechanics::getPlayer())
            {
                // The player's wrist target points the long axis toward
                // the aim. Derive its hand target from that same desired
                // axis, not from the lagging blade: the measured-axis
                // threshold switched between grip-at-aim and tip-at-aim
                // while the arm was still travelling toward the target.
                const JPH::Vec3 toAim = JPH::Vec3(aimPoint - *shoulder).Normalized();
                const float handDistance = std::clamp(distance - mWeapon->tipDistanceFromHand(),
                    reach->first * worldUnit->Length(), 0.95f * reachWorld);
                assist = *shoulder + JPH::RVec3(toAim * handDistance);
            }
            else if (const auto rotation
                = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mWeaponBody))
            {
                const JPH::Vec3 bladeDirection = *rotation * mWeapon->mBladeAxis;
                const JPH::Vec3 toAim = JPH::Vec3(aimPoint - *shoulder).Normalized();
                if (bladeDirection.Dot(toAim) > 0.3f)
                    assist = aimPoint - JPH::RVec3(bladeDirection * mWeapon->tipDistanceFromHand());
            }
        }
        JPH::RVec3 toAssist = assist - *shoulder;
        const float assistDistance = static_cast<float>(toAssist.Length());
        const float clamped = 0.95f * reachWorld;
        if (assistDistance > clamped)
            toAssist *= clamped / assistDistance;
        assist = *shoulder + toAssist;
        const float reachError = static_cast<float>((assist - *animHand).Length());
        const float weight = std::clamp(reachError / (0.5f * reachWorld), 0.25f, 1.0f);
        JPH::RVec3 target = *animHand + (assist - *animHand) * weight;
        if (getPtr() == MWMechanics::getPlayer() && mWeapon && mWeapon->mAttached)
        {
            // The blend must obey the same anatomical reach as its aimed
            // endpoint. A close blade contact uses a nearer part of the
            // physical blade; it cannot fold the elbow through its limit
            // or move the grip behind the shoulder to put the far tip there.
            const JPH::Vec3 forward = JPH::Vec3(aimPoint - *shoulder).Normalized();
            JPH::Vec3 offset(target - *shoulder);
            offset -= forward * std::min(0.0f, offset.Dot(forward));
            const float length = offset.Length();
            const float bounded = std::clamp(length, reach->first * worldUnit->Length(), clamped);
            target = *shoulder + JPH::RVec3(offset.NormalizedOr(forward) * bounded);
        }
        return target;
    }


    // Which drags steer the weapon's tip rather than its grip:
    // OPENMW_RAGDOLL_TIP_CONTROL=0 off, 1 (default) two-handed grips,
    // 2 also one-handed long blades.
        auto PassiveRagdollEntry::tipControlMode() -> int
    {
        static const auto mode_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TIP_CONTROL");
            return text ? std::clamp(std::atoi(text), 0, 2) : 1;
        });
        static const auto& mode = mode_tuned.get();
        return mode;
    }


    // For a long weapon the mouse should steer where the blade or head
    // is, not where the hand is: a grip that moves a little near the body
    // swings the tip through a large arc. The pivot is between the
    // shoulders for two hands (the weapon shoulder for one); the tip
    // sphere is the hand gesture sphere scaled by (reach + length) / reach.
    // The weapon's pivot sits this far under the shoulders (units): the
    // grip lies on the pivot-to-tip line, so a shoulder-high pivot put a
    // raised blade's hands at the shoulders or above - a guard with the
    // warhammer over the head, the "wrong and unnatural" arm positions
    // (2026-09-26). The Mixamo great sword guard holds the hands at the
    // waist, 0.75 arm lengths under the shoulders, the blade up from
    // there. OPENMW_RAGDOLL_TIP_PIVOT_DROP.
        auto PassiveRagdollEntry::tipPivotDrop() -> float
    {
        static const auto drop_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_TIP_PIVOT_DROP", 0.0f); });
        static const auto& drop = drop_tuned.get();
        return drop;
    }

        auto PassiveRagdollEntry::tipControlFrame(JPH::RVec3Arg weaponShoulder) const -> std::optional<TipControlFrame>
    {
        const int mode = tipControlMode();
        if (!mode || !mWeapon || !mWeapon->mAttached || !mRightArm || !mLeftArm || !mCurrentPhysicsPoseCaptured
            || getPtr() != MWMechanics::getPlayer() || !(mSwingInput.mMaximumHandDistance > 0.0f)
            || mAiStrikeActive || mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle)
            return std::nullopt;
        const bool twoHanded = mWeapon->mTwoHanded && mSupportGripEnabled && !mWeapon->mWideSpearGrip;
        const bool longBlade = mode >= 2 && mWeapon->mUsesBladeSurface && mWeapon->tipDistanceFromHand() > 40.0f;
        if (!twoHanded && !longBlade)
            return std::nullopt;
        const auto leftShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
        if (!leftShoulder)
            return std::nullopt;
        TipControlFrame frame;
        frame.mPivot = (twoHanded ? weaponShoulder + (*leftShoulder - weaponShoulder) * 0.5 : weaponShoulder)
            - JPH::RVec3(0.0f, 0.0f, tipPivotDrop());
        const float length = std::max(mWeapon->tipDistanceFromHand(), 0.0f);
        frame.mScale = (mSwingInput.mMaximumHandDistance + length) / mSwingInput.mMaximumHandDistance;
        frame.mMinimumGrip = 0.3f * mSwingInput.mMaximumHandDistance;
        return frame;
    }


    // Two-handed drag workspace. A sphere around the weapon shoulder put
    // the support grip at 121-134% of the other arm's reach, and a fixed
    // shrink (TWO_HAND_REACH=0.62) fixed the grip but left about 18 units
    // of side travel. Centre the workspace between the shoulders so the
    // hands cross the body both ways, then pull the target back only by
    // what keeps the support grip inside the other arm's reach, using the
    // measured hand-to-hand offset for where that grip will be.
        void PassiveRagdollEntry::fitTwoHandedWorkspace(JPH::RVec3& target, JPH::RVec3Arg weaponShoulder, bool recentre,
        std::optional<JPH::Vec3> predictedGripOffset)
    {
        if (!mCurrentPhysicsPoseCaptured || !mRightArm || !mLeftArm)
            return;
        const auto leftShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
        const auto rightHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
        const auto leftHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
        const auto geometry = mRagdoll->getHingeLegGeometry(mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const auto worldUnit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!leftShoulder || !rightHand || !leftHand || !reach || !worldUnit)
            return;
        static const auto centre_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_CENTER");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.5f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.5f;
        });
        static const auto& centre = centre_tuned.get();
        static const auto margin_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_MARGIN");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.95f;
            return std::isfinite(value) ? std::clamp(value, 0.5f, 1.0f) : 0.95f;
        });
        static const auto& margin = margin_tuned.get();
        if (recentre)
            target += JPH::RVec3(JPH::Vec3(*leftShoulder - weaponShoulder) * centre);
        const JPH::Vec3 gripOffset = predictedGripOffset ? *predictedGripOffset : JPH::Vec3(*leftHand - *rightHand);
        const JPH::Vec3 support(target + JPH::RVec3(gripOffset) - *leftShoulder);
        const float limit = margin * reach->second * worldUnit->Length();
        const float distance = support.Length();
        if (distance > limit && distance > 1e-3f)
            target -= JPH::RVec3(support * ((distance - limit) / distance));
    }

        auto PassiveRagdollEntry::armStrainSettings() -> const RagdollCore::ArmStrainSettings&
    {
        static const auto settings_tuned = RagdollCore::tuned([] { return RagdollCore::armStrainSettings(); });
        return settings_tuned.get();
    }

        auto PassiveRagdollEntry::armStrength() const -> float
    { return mArmStrain.strength(armStrainSettings()); }

        void PassiveRagdollEntry::trackDuelMotion(float duration, JPH::BodyInterface& bodies)
    {
        mAiSinceParryWon += duration;
        mDuelSinceFast += duration;
        {
            std::optional<JPH::RVec3> tip;
            if (mCurrentPhysicsPoseCaptured && mWeapon && mWeapon->mAttached && mWeapon->mHandBody < mRagdoll->getBodyCount())
            {
                const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody);
                const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mHandBody);
                if (hand && turn)
                    tip = *hand
                        + JPH::RVec3(*turn * mWeapon->mBladeAxis * std::max(mWeapon->tipDistanceFromHand(), 0.0f));
            }
            if (tip && mDuelTipPoint && duration > 0.0f)
            {
                const JPH::Vec3 velocity(JPH::Vec3(*tip - *mDuelTipPoint) / duration);
                if (velocity.Length() < 3000.0f)
                    mDuelTipVelocity = velocity;
            }
            else
                mDuelTipVelocity = JPH::Vec3::sZero();
            mDuelTipPoint = tip;
        }
        mDuelSinceImpact += duration;
        std::optional<std::size_t> body;
        float length = 0.0f;
        if (mWeapon && mWeapon->mAttached && mWeapon->mWeaponBody < mRagdoll->getBodyCount())
        {
            body = mWeapon->mWeaponBody;
            length = mWeapon->mLength;
        }
        else if (mRightArm)
            body = mRightArm->mHand;
        if (!body || *body >= mRagdoll->getBodyCount())
        {
            mDuelTipSpeed = 0.0f;
            return;
        }
        const JPH::BodyID id = mRagdoll->getBodyId(*body);
        mDuelBladeVelocity = bodies.GetLinearVelocity(id);
        mDuelTipSpeed = mDuelBladeVelocity.Length() + bodies.GetAngularVelocity(id).Length() * 0.5f * length;
        if (mDuelTipSpeed > 300.0f)
            mDuelSinceFast = 0.0f;
    }

        auto PassiveRagdollEntry::loadPoseMap(const std::string& name) -> std::optional<PoseMap>
    {
        const std::filesystem::path ragdollDir = PhysicsSystem::resolveRagdollDirectory();
        if (ragdollDir.empty())
            return std::nullopt;
        const std::filesystem::path path = ragdollDir / ("posemap-" + name + ".cfg");
        std::ifstream file(path);
        if (!file)
            return std::nullopt;
        std::vector<PoseMapCell> cells;
        std::string line;
        while (std::getline(file, line))
        {
            PoseMapCell cell;
            float g[3], b[3], q[3];
            if (std::sscanf(line.c_str(), "cell %f %f grip=%f,%f,%f blade=%f,%f,%f pole=%f,%f,%f twist=%f", &cell.mAz,
                    &cell.mEl, &g[0], &g[1], &g[2], &b[0], &b[1], &b[2], &q[0], &q[1], &q[2], &cell.mTwist)
                != 12)
                continue;
            cell.mGrip = JPH::Vec3(g[0], g[1], g[2]);
            cell.mBlade = JPH::Vec3(b[0], b[1], b[2]).NormalizedOr(JPH::Vec3::sAxisZ());
            cell.mPole = JPH::Vec3(q[0], q[1], q[2]).NormalizedOr(-JPH::Vec3::sAxisZ());
            cells.push_back(cell);
        }
        PoseMap map;
        for (const auto& cell : cells)
        {
            if (std::find(map.mAz.begin(), map.mAz.end(), cell.mAz) == map.mAz.end())
                map.mAz.push_back(cell.mAz);
            if (std::find(map.mEl.begin(), map.mEl.end(), cell.mEl) == map.mEl.end())
                map.mEl.push_back(cell.mEl);
        }
        std::sort(map.mAz.begin(), map.mAz.end());
        std::sort(map.mEl.begin(), map.mEl.end());
        if (map.mAz.size() < 2 || map.mEl.size() < 2)
            return std::nullopt;
        map.mCells.assign(map.mAz.size() * map.mEl.size(), PoseMapCell{});
        std::vector<bool> filled(map.mCells.size(), false);
        for (const auto& cell : cells)
        {
            const std::size_t a = std::find(map.mAz.begin(), map.mAz.end(), cell.mAz) - map.mAz.begin();
            const std::size_t e = std::find(map.mEl.begin(), map.mEl.end(), cell.mEl) - map.mEl.begin();
            map.mCells[e * map.mAz.size() + a] = cell;
            filled[e * map.mAz.size() + a] = true;
        }
        if (std::find(filled.begin(), filled.end(), false) != filled.end())
        {
            Log(Debug::Warning) << "Pose map " << path << " has holes in its grid; not used";
            return std::nullopt;
        }
        Log(Debug::Info) << "Pose map " << name << ": " << map.mAz.size() << " x " << map.mEl.size() << " cells";
        return map;
    }

        auto PassiveRagdollEntry::poseMapEnabled() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_POSE_MAP");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // The map for the weapon in hand, or none (bare hands, daggers,
    // spears and staves keep the old solve for now).
        auto PassiveRagdollEntry::activePoseMap(bool bare) const -> const PoseMap*
    {
        if (!poseMapEnabled() || bare || !mWeapon || !mWeapon->mAttached || mWeapon->mWideSpearGrip)
            return nullptr;
        static const std::optional<PoseMap> twoHanded = loadPoseMap("twohanded");
        static const std::optional<PoseMap> oneHanded = loadPoseMap("onehanded");
        const auto& map = mWeapon->mTwoHanded ? twoHanded : oneHanded;
        return map ? &*map : nullptr;
    }


    // Parry knock (user bookmark 20, 2026-10-02: "hitting a weapon should
    // push the character's hand in the attack direction"). The parrying
    // blade's goal is thrown along the attacking blade's travel by
    // `units` and comes back over a recovery that grows as skill falls;
    // the tip controller used to pull the parry straight back to the
    // guard (kicks of 0.3 x the bounce).
    // OPENMW_RAGDOLL_PARRY_KNOCK = "units at the reference kick, recovery s
    // at no skill, reference kick" (0 = off; PARRY-01 kicks run 30-330).
        auto PassiveRagdollEntry::parryKnockSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 35.0f, 0.7f, 300.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PARRY_KNOCK"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::clashSlideSettings() -> const ClashSlideSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<ClashSlideSettings>([] {
            ClashSlideSettings v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CLASH_SLIDE"))
            {
                float on = 1.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f", &on, &v.mYield, &v.mDeflect, &v.mCap, &v.mGrip);
                v.mOn = on > 0.0f;
                v.mYield = std::clamp(v.mYield, 1.0f, 20.0f);
            }
            return v;
        });
        return value_tuned.get();
    }


        void PassiveRagdollEntry::beginFistImpact(std::size_t handBody, float freeze, JPH::Vec3Arg bounce, float hardness)
    {
        mDuelSinceImpact = 0.0f;
        if (!mRagdoll || handBody >= mRagdoll->getBodyCount())
            return;
        // Grounded knuckle impact: tiny crisp contact settle (<= 25 ms) and
        // tightly capped impulse (<= 32) so a 1 kg hand never whips backward
        // or ricochets during rapid combos.
        mFistImpactBody = handBody;
        mFistImpactFreeze = std::max(mFistImpactFreeze, std::clamp(freeze, 0.0f, 0.025f));
        JPH::Vec3 clampedBounce = bounce;
        const float bounceLen = clampedBounce.Length();
        if (bounceLen > 32.0f)
            clampedBounce *= 32.0f / bounceLen;
        if (clampedBounce.LengthSq() > mFistImpactBounce.LengthSq())
            mFistImpactBounce = clampedBounce;
        ++mImpactCount;
        if (getPtr() == MWMechanics::getPlayer())
            mCameraKick = std::max(mCameraKick, std::clamp(0.06f + 0.10f * hardness, 0.06f, 0.16f));
    }


        void PassiveRagdollEntry::beginWeaponImpact(float freeze, JPH::Vec3Arg bounce, float hardness,
        std::optional<JPH::RVec3> point)
    {
        mDuelSinceImpact = 0.0f;
        if (!mWeapon || !mWeapon->mAttached)
            return;
        if (bounce.LengthSq() > mImpactBounce.LengthSq())
        {
            mImpactBounce = bounce;
            mImpactPoint = point;
        }
        // Torque from where the blade is struck (C2, build 59 bookmark
        // 12: "hitting the tip of the spear should really cause heavy
        // torque"): the bounce goes in at the contact point, and the
        // weapon drive gives way for a moment by the lever - the contact's
        // distance from the hand over the weapon's reach - so the twist
        // shows. OPENMW_RAGDOLL_WEAPON_TORQUE = "drive given at the tip,
        // seconds" (0 = the bounce at the centre of mass, no give).
        if (point && weaponTorqueSettings()[0] > 0.0f && mWeapon->mHandBody < mRagdoll->getBodyCount())
            if (const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody))
            {
                const float reach = std::max(10.0f, mWeapon->tipDistanceFromHand());
                const float lever = std::clamp(static_cast<float>((*point - *hand).Length()) / reach, 0.0f, 1.0f);
                const float strength = std::clamp(bounce.Length() / 400.0f, 0.0f, 1.0f);
                mImpactTwistYield = std::min(mImpactTwistYield, 1.0f - weaponTorqueSettings()[0] * lever * strength);
            }
        mImpactHardness = std::max(mImpactHardness, hardness);
        mImpactFreeze = std::max(mImpactFreeze, freeze);
        ++mImpactCount;
        if (getPtr() == MWMechanics::getPlayer())
            mCameraKick = std::max(mCameraKick, std::clamp(hardness, 0.3f, 1.0f));
    }

    // Once per fixed step, before the drives: hold the weapon and hand
    // still while frozen, then release the bounce and start the recoil.
        auto PassiveRagdollEntry::weaponTorqueSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.25f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_TORQUE"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            v[0] = std::clamp(v[0], 0.0f, 0.95f);
            v[1] = std::max(0.02f, v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::stepWeaponImpact(float duration, JPH::BodyInterface& bodies)
    {
        mImpactTwistYield = std::min(1.0f, mImpactTwistYield + duration / weaponTorqueSettings()[1]);
        if (!mWeapon || !mWeapon->mAttached || !mRagdoll || mWeapon->mWeaponBody >= mRagdoll->getBodyCount())
        {
            mImpactFreeze = 0.0f;
            mImpactBounce = JPH::Vec3::sZero();
            // Bare-hand punch hit-stop & knuckle recoil: brief crisp freeze on
            // contact followed by physical recoil impulse back onto the fist.
            if (mRagdoll && mFistImpactBody && *mFistImpactBody < mRagdoll->getBodyCount())
            {
                const JPH::BodyID fist = mRagdoll->getBodyId(*mFistImpactBody);
                if (mFistImpactFreeze > 0.0f)
                {
                    if (!mFistImpactHeld)
                    {
                        mFistImpactHeld = true;
                        mFistImpactVel = bodies.GetLinearVelocity(fist);
                    }
                    mFistImpactFreeze -= duration;
                    bodies.SetLinearVelocity(fist, JPH::Vec3::sZero());
                    if (mFistImpactFreeze > 0.0f)
                        return;
                    mFistImpactFreeze = 0.0f;
                }
                const bool wasHeld = mFistImpactHeld;
                mFistImpactHeld = false;
                if (!mFistImpactBounce.IsNearZero())
                {
                    bodies.ActivateBody(fist);
                    bodies.AddImpulse(fist, mFistImpactBounce);
                }
                else if (wasHeld)
                    bodies.SetLinearVelocity(fist, mFistImpactVel * 0.45f);
                mFistImpactBounce = JPH::Vec3::sZero();
                mFistImpactBody.reset();
            }
            return;
        }
        const JPH::BodyID weapon = mRagdoll->getBodyId(mWeapon->mWeaponBody);
        const std::optional<JPH::BodyID> hand = mWeapon->mHandBody < mRagdoll->getBodyCount()
            ? std::optional(mRagdoll->getBodyId(mWeapon->mHandBody))
            : std::nullopt;
        if (mImpactFreeze > 0.0f)
        {
            if (!mImpactHeld)
            {
                mImpactHeld = true;
                mImpactMotion = { bodies.GetLinearVelocity(weapon), bodies.GetAngularVelocity(weapon),
                    hand ? bodies.GetLinearVelocity(*hand) : JPH::Vec3::sZero(),
                    hand ? bodies.GetAngularVelocity(*hand) : JPH::Vec3::sZero() };
            }
            mImpactFreeze -= duration;
            for (const auto& id : { std::optional(weapon), hand })
                if (id)
                {
                    bodies.SetLinearVelocity(*id, JPH::Vec3::sZero());
                    bodies.SetAngularVelocity(*id, JPH::Vec3::sZero());
                }
            if (mImpactFreeze > 0.0f)
                return;
            mImpactFreeze = 0.0f;
        }
        const bool wasHeld = mImpactHeld;
        mImpactHeld = false;
        if (mImpactBounce.IsNearZero())
        {
            // Through flesh: the blow goes on at 70% of its speed.
            if (wasHeld)
            {
                constexpr float carry = 0.7f;
                bodies.SetLinearVelocity(weapon, mImpactMotion[0] * carry);
                bodies.SetAngularVelocity(weapon, mImpactMotion[1] * carry);
                if (hand)
                {
                    bodies.SetLinearVelocity(*hand, mImpactMotion[2] * carry);
                    bodies.SetAngularVelocity(*hand, mImpactMotion[3] * carry);
                }
            }
            mImpactHardness = 0.0f;
            return;
        }
        JPH::Vec3 appliedBounce = mImpactBounce;
        if (mWeapon->mHeavyAxeOrHammer)
            appliedBounce *= 0.62f;
        else if (mWeapon->mTwoHanded)
            appliedBounce *= 0.78f;
        if (mImpactPoint && weaponTorqueSettings()[0] > 0.0f)
        {
            // Two hands resist off-axis tip torque much better than a single wrist:
            // pull the impulse application point halfway toward the weapon CoM so
            // heavy battleaxes/claymores deflect cleanly instead of helicopter-spinning.
            JPH::RVec3 point = *mImpactPoint;
            if (mWeapon->mTwoHanded)
            {
                const JPH::RVec3 com = bodies.GetCenterOfMassPosition(weapon);
                point = com + (point - com) * 0.45;
            }
            bodies.AddImpulse(weapon, appliedBounce, point);
        }
        else
            bodies.AddImpulse(weapon, appliedBounce);
        // Clamp post-clash angular spin so clashes produce crisp recoil without wild spinning/bouncing.
        {
            const float maxSpin = mWeapon->mTwoHanded ? 9.5f : 14.0f;
            const JPH::Vec3 w = bodies.GetAngularVelocity(weapon);
            const float wLen = w.Length();
            if (wLen > maxSpin)
                bodies.SetAngularVelocity(weapon, w * (maxSpin / wLen));
        }
        mImpactPoint.reset();
        if (hand)
            bodies.AddImpulse(*hand, appliedBounce * 0.25f);
        mImpactBounce = JPH::Vec3::sZero();
        mImpactHardness = 0.0f;
    }

    // Two-handed and spear grips: both hands on the haft.
        auto PassiveRagdollEntry::narrowGrip() const -> bool
    { return mWeapon && mWeapon->mAttached && (mWeapon->mTwoHanded || mWeapon->mWideSpearGrip); }

}
