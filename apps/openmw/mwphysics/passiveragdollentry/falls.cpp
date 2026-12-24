// PassiveRagdollEntry: falls implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 12 of 12: arm joint trace, fall catch and grab, the HUD daze, mantle, kick and settling.
        void PassiveRagdollEntry::traceArmJoints(const RagdollCore::RagdollProfile& profile)
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_JOINT_TRACE") != nullptr; });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || !mRagdoll || !mLeftArm || !mRightArm)
            return;
        const bool dragging = mHscActive && mSwingInput.mHeld;
        if (!dragging)
        {
            if (mArmJointSamples.empty())
                return;
            std::ostringstream row;
            const auto p90 = [](std::vector<float>& v) {
                if (v.empty())
                    return 0.0f;
                std::sort(v.begin(), v.end());
                return v[static_cast<std::size_t>(0.9f * (v.size() - 1))];
            };
            for (auto& [name, samples] : mArmJointSamples)
                row << ' ' << name << '=' << std::fixed << std::setprecision(0)
                    << osg::RadiansToDegrees(p90(samples.first)) << '/' << osg::RadiansToDegrees(p90(samples.second));
            Log(Debug::Info) << "RAGDOLL_ARM_JOINTS weapon=" << (mWeapon ? mWeapon->mRecordId : "") << " clip/lag p90 deg:"
                             << row.str();
            mArmJointSamples.clear();
            return;
        }
        const auto angle = [](const JPH::Quat& a, const JPH::Quat& b) {
            const float d = std::abs(a.Dot(b));
            return 2.0f * std::acos(std::clamp(d, 0.0f, 1.0f));
        };
        const auto sample = [&](const std::string& name, std::size_t body) {
            RagdollCore::MotorTargetTelemetry motor;
            if (body >= profile.mBodies.size() || !mRagdoll->captureMotorTargetTelemetry(body, motor))
                return;
            auto& samples = mArmJointSamples[name];
            if (motor.mRequestedOrientation && motor.mTargetOrientation && motor.mCurrentOrientation)
            {
                samples.first.push_back(angle(*motor.mRequestedOrientation, *motor.mTargetOrientation));
                samples.second.push_back(angle(*motor.mTargetOrientation, *motor.mCurrentOrientation));
            }
            else if (motor.mRequestedHingeAngle && motor.mTargetHingeAngle && motor.mCurrentHingeAngle)
            {
                samples.first.push_back(std::abs(*motor.mRequestedHingeAngle - *motor.mTargetHingeAngle));
                samples.second.push_back(std::abs(*motor.mTargetHingeAngle - *motor.mCurrentHingeAngle));
            }
        };
        for (const auto& [side, arm] : { std::pair<const char*, const RagdollArmChain*>{ "L", &*mLeftArm },
                 std::pair<const char*, const RagdollArmChain*>{ "R", &*mRightArm } })
        {
            sample(std::string(side) + "clav", arm->mFrame);
            sample(std::string(side) + "shoulder", arm->mShoulder);
            sample(std::string(side) + "elbow", arm->mElbow);
            sample(std::string(side) + "wrist", arm->mHand);
        }
        if (mTorsoBodyIndex)
            sample("chest", *mTorsoBodyIndex);
    }

        void PassiveRagdollEntry::updateWeaponArmRange(const RagdollCore::RagdollProfile& profile)
    {
        static const auto range_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            // Off by default: no measured effect (the weapon drive moves the
            // blade, not the wrist motor). "1.2,0.6,1.3,0.5,0.4" to try.
            std::array<float, 5> v{ 0.0f, 0.6f, 1.3f, 0.5f, 0.4f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_RANGE"))
                std::sscanf(text, "%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4]);
            return v;
        });
        static const auto& range = range_tuned.get();
        const bool wanted = range[0] > 0.0f && mHscActive && mWeapon && mWeapon->mAttached;
        // K2_FOREARM_ROLL (user 11-06, spear and staff: "a forearm roll
        // joint"): the elbow is a hinge and the wrist rolls 17 deg, so a
        // turned haft twisted the whole upper arm and the elbows crossed
        // (the 18:19 staff: forearms crossed in 9.5% of frames). While hand
        // control holds a weapon both wrists roll this far each way (a
        // forearm turns ~80 deg) on the wrist's torque below; the arm solve
        // clamps to the live limits, so it opens with them.
        const float forearmRoll = k2ForearmRoll();
        const bool rollWanted = forearmRoll > 0.0f && mHscActive && mWeapon && mWeapon->mAttached;
        // The wrist is too weak to turn a blade (RAGDOLL_ARM_JOINTS: wrist
        // never clipped but lagged its target 27-114 degrees, claymore
        // worst): while open it gets this many times its authored torque,
        // every step (the swing motors reset it). OPENMW_RAGDOLL_WRIST_TORQUE.
        static const auto wristTorque_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_WRIST_TORQUE", 12.0f); });
        static const auto& wristTorque = wristTorque_tuned.get();
        if ((wanted || rollWanted) && mRagdoll && wristTorque > 1.0f)
            for (const auto* arm : { &mLeftArm, &mRightArm })
                if (*arm && (*arm)->mHand < profile.mBodies.size() && profile.mBodies[(*arm)->mHand].mConstraint)
                    mRagdoll->setMotorMaximumTorque((*arm)->mHand,
                        profile.mBodies[(*arm)->mHand].mConstraint->mMotor.mMaximumTorque * wristTorque);
        // The shoulders open wide only while the hilt drives the drag (the
        // swing motors reset them every step; RAGDOLL_ARM_JOINTS: the swing
        // cone cut 6-37 degrees off drags, and the claymore wound up
        // behind only with it open - 0.72 against -0.02 - but open from the
        // drag's start the old first 30 degrees left the rest the wrong
        // way, AIM-02 0.21). OPENMW_RAGDOLL_ARM_SHOULDER = "cone, plane,
        // twist" radians (first 0 = off).
        static const auto shoulderWide_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 2.3f, 2.0f, 1.3f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_SHOULDER"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        static const auto& shoulderWide = shoulderWide_tuned.get();
        if (mRagdoll && shoulderWide[0] > 0.0f && mHscActive)
            for (const auto* arm : { &mLeftArm, &mRightArm })
                if (*arm)
                    mRagdoll->setSwingTwistJointLimits((*arm)->mShoulder, shoulderWide[0], shoulderWide[1],
                        -shoulderWide[2], shoulderWide[2]);
        // The weapon elbow folds as far as a human one under hand control
        // (the rig's 2.0 rad, 115 degrees, kept the hand 19 units from the
        // shoulder, and an elbow out to the side could not bring the hand
        // back in front: user 2026-10-02 "the elbow ... should be pointing
        // outside and up"). OPENMW_RAGDOLL_HSC_ELBOW = maximum, radians
        // (0 = the rig's).
        static const auto hscElbow_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_ELBOW", 2.5f); });
        static const auto& hscElbow = hscElbow_tuned.get();
        if (mRagdoll && mRightArm && hscElbow > 0.0f)
        {
            if (mHscActive && !mHscElbowOpen)
            {
                mHscElbowAuthored = mRagdoll->getHingeJointLimits(mRightArm->mElbow);
                if (mHscElbowAuthored
                    && mRagdoll->setHingeJointLimits(mRightArm->mElbow, mHscElbowAuthored->first,
                        std::max(mHscElbowAuthored->second, hscElbow)))
                    mHscElbowOpen = true;
            }
            else if (!mHscActive && mHscElbowOpen)
            {
                mHscElbowOpen = false;
                restoreRestingElbowLimits(profile, 1);
            }
        }
        if ((wanted == mWeaponArmRangeOpen && rollWanted == mForearmRollOpen) || !mRagdoll)
            return;
        mWeaponArmRangeOpen = wanted;
        mForearmRollOpen = rollWanted;
        Log(Debug::Info) << "RAGDOLL_ARM_RANGE actor=" << getPtr().getCellRef().getRefId() << " open=" << wanted
                         << " forearm_roll=" << (rollWanted ? forearmRoll : 0.0f);
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& arm = side == 0 ? mLeftArm : mRightArm;
            if (!arm)
                continue;
            if (!wanted && !rollWanted)
            {
                restoreRestingClavicleAndWristLimits(profile, side);
                continue;
            }
            for (const std::size_t body : { arm->mHand, arm->mFrame })
            {
                if (body >= profile.mBodies.size() || !profile.mBodies[body].mConstraint)
                    continue;
                const auto& authored = *profile.mBodies[body].mConstraint;
                const bool wrist = body == arm->mHand;
                const float twist = std::max(wanted ? range[2] : 0.0f, rollWanted ? forearmRoll : 0.0f);
                if ((wanted || rollWanted) && wrist)
                    mRagdoll->setSwingTwistJointLimits(body,
                        wanted ? std::max(authored.mNormalHalfConeAngle, range[0]) : authored.mNormalHalfConeAngle,
                        wanted ? std::max(authored.mPlaneHalfConeAngle, range[1]) : authored.mPlaneHalfConeAngle,
                        std::min(authored.mTwistMinAngle, -twist), std::max(authored.mTwistMaxAngle, twist));
                else if (wanted)
                    mRagdoll->setSwingTwistJointLimits(body, std::max(authored.mNormalHalfConeAngle, range[3]),
                        std::max(authored.mPlaneHalfConeAngle, range[4]), authored.mTwistMinAngle,
                        authored.mTwistMaxAngle);
                else
                    restoreRestingClavicleAndWristLimits(profile, side);
            }
        }
    }


    // A reaching arm gets a shoulder that can actually take it there. The
    // authored cone is sized for a corpse and cannot put a hand in front
    // of the chest or flat on the floor; widening it for everyone was
    // measured to topple a swinging actor and break the walker's stop,
    // because looser shoulders change the whole body's angular momentum.
    // So it is opened per arm, only while that arm has a target.
        void PassiveRagdollEntry::openReachingShoulders(const RagdollCore::RagdollProfile& profile)
    {
        const auto apply = [&](std::size_t side, const std::optional<RagdollArmRequest>& request,
                               const std::optional<RagdollArmChain>& arm, bool& open) {
            if (!arm || arm->mShoulder >= profile.mBodies.size()
                || !profile.mBodies[arm->mShoulder].mConstraint)
                return;
            const bool wanted = request.has_value();
            if (wanted == open)
                return;
            open = wanted;
            restoreRestingShoulderLimits(profile, side);
        };
        apply(0, mLeftArmTarget, mLeftArm, mLeftShoulderOpen);
        apply(1, mRightArmTarget, mRightArm, mRightShoulderOpen);
    }

    // Rolls, get-ups, and stumble-catches flex the thigh 90-111 deg from standing
    // rest (exceeding humanoid-v1.yaml's 0.65/0.90 rad = 37/52 deg walking cone).
    // Widen hip cones (2.1/2.1 rad) AND knee/elbow hinges (2.6 rad = 150 deg) ONLY
    // while a roll, get-up, or stumble-catch owns the body. On exit, ease any joint
    // currently outside authored limits smoothly back over 0.30 s (using deathRangeOpened /
    // deathRangeEased) so the Jolt solver never snaps a deeply bent limb shut in one frame.
        void PassiveRagdollEntry::openDeepFlexionThighs(const RagdollCore::RagdollProfile& profile, float dt)
    {
        if (!mRagdoll)
            return;
        const bool gettingUp = mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp;
        const bool wanted = rollOwnsBody() || gettingUp || mStumbleCatch.active();

        auto collectBodies = [&]() {
            std::vector<std::size_t> bodies;
            for (const auto& leg : { mLeftLeg, mRightLeg })
                if (leg)
                {
                    bodies.push_back(leg->mHip);
                    bodies.push_back(leg->mKnee);
                }
            if (mLeftArm)
                bodies.push_back(mLeftArm->mElbow);
            if (mRightArm && !mHscElbowOpen)
                bodies.push_back(mRightArm->mElbow);
            return bodies;
        };

        if (wanted)
        {
            if (!mDeepFlexionThighsOpen || !mDeepFlexionCloseLimits.empty())
            {
                mDeepFlexionThighsOpen = true;
                mDeepFlexionCloseLimits.clear();
                mDeepFlexionCloseTime = 0.0f;
                for (const std::size_t body : collectBodies())
                {
                    if (body >= profile.mBodies.size() || !profile.mBodies[body].mConstraint)
                        continue;
                    const auto& authored = *profile.mBodies[body].mConstraint;
                    if (authored.mType == RagdollCore::ConstraintType::SwingTwist)
                        mRagdoll->setSwingTwistJointLimits(body,
                            std::max(authored.mNormalHalfConeAngle, 2.10f),
                            std::max(authored.mPlaneHalfConeAngle, 2.10f),
                            std::min(authored.mTwistMinAngle, -0.85f),
                            std::max(authored.mTwistMaxAngle, 0.85f));
                    else if (authored.mType == RagdollCore::ConstraintType::Hinge)
                    {
                        const float minA = authored.mHingeMinAngle < -0.5f
                            ? std::min(authored.mHingeMinAngle, -2.60f)
                            : authored.mHingeMinAngle;
                        const float maxA = authored.mHingeMaxAngle > 0.5f
                            ? std::max(authored.mHingeMaxAngle, 2.60f)
                            : authored.mHingeMaxAngle;
                        mRagdoll->setHingeJointLimits(body, minA, maxA);
                    }
                }
            }
            return;
        }

        if (mDeepFlexionThighsOpen)
        {
            mDeepFlexionThighsOpen = false;
            mDeepFlexionCloseLimits.clear();
            mDeepFlexionCloseTime = 0.0f;
            for (const std::size_t body : collectBodies())
            {
                if (body >= profile.mBodies.size() || !profile.mBodies[body].mConstraint)
                    continue;
                const auto& authored = *profile.mBodies[body].mConstraint;
                const auto live = mRagdoll->getJointRange(body);
                if (live)
                {
                    RagdollCore::JointRange authoredRange = live->first;
                    if (authored.mType == RagdollCore::ConstraintType::SwingTwist)
                    {
                        authoredRange.mNormalHalfCone = authored.mNormalHalfConeAngle;
                        authoredRange.mPlaneHalfCone = authored.mPlaneHalfConeAngle;
                        authoredRange.mTwistMin = authored.mTwistMinAngle;
                        authoredRange.mTwistMax = authored.mTwistMaxAngle;
                    }
                    else if (authored.mType == RagdollCore::ConstraintType::Hinge)
                    {
                        authoredRange.mHingeMin = authored.mHingeMinAngle;
                        authoredRange.mHingeMax = authored.mHingeMaxAngle;
                    }
                    if (RagdollCore::jointExcess(authoredRange, live->second) > 0.03f)
                    {
                        const RagdollCore::JointRange opened
                            = RagdollCore::deathRangeOpened(authoredRange, live->second);
                        if (mRagdoll->setJointRange(body, opened))
                        {
                            mDeepFlexionCloseLimits.push_back({ body, authoredRange, opened });
                            continue;
                        }
                    }
                }
                if (authored.mType == RagdollCore::ConstraintType::SwingTwist)
                    mRagdoll->setSwingTwistJointLimits(body,
                        authored.mNormalHalfConeAngle, authored.mPlaneHalfConeAngle,
                        authored.mTwistMinAngle, authored.mTwistMaxAngle);
                else if (authored.mType == RagdollCore::ConstraintType::Hinge)
                    mRagdoll->setHingeJointLimits(body, authored.mHingeMinAngle, authored.mHingeMaxAngle);
            }
        }

        if (!mDeepFlexionCloseLimits.empty())
        {
            constexpr float closeSeconds = 0.30f;
            mDeepFlexionCloseTime += std::max(0.0f, dt);
            const float progress = std::clamp(mDeepFlexionCloseTime / closeSeconds, 0.0f, 1.0f);
            for (const RagdollCore::DeathLimit& lim : mDeepFlexionCloseLimits)
                mRagdoll->setJointRange(lim.mBody, RagdollCore::deathRangeEased(lim.mAuthored, lim.mOpened, progress));
            if (progress >= 1.0f)
                mDeepFlexionCloseLimits.clear();
        }
    }


    // Plant both hands while the body is on the ground and trying to
    // rise. The target is under the shoulder and a little outside it,
    // which is where a hand goes to press a body up, and it is aimed just
    // above the measured ground so the palm rests on the surface instead
    // of starting inside it.
    // Fall protection (user bookmark 9, 2026-10-02: "when characters fall
    // is there a way to make them try to stop the fall? losing balance and
    // going full ragdoll isn't the most natural"). Library
    // ragdollcore/fallprotect from the PGC line (hybrid 0bef73f7a8; offline
    // FALL-01 head landing 237 -> 162 u/s): while the root is released and
    // the body falls, the motors stay on with a protective pose instead of
    // switching off - the arms reach for the head's landing point with the
    // shoulder opened as for a swing, chin tucked on backward falls, spine
    // curled, knees and hips crumpling, soft springs that yield after the
    // first contact - and hand over limp once the body has settled.
    // On by default since FALL-01 (10-02, head speed at 12 u, limp ->
    // protected: side sweep 135 -> 135, back chest 391 -> 375, back sweep
    // 206-262 -> 210, forward throw 378 -> 378, forward sweep 267 -> 203;
    // side falls and forward throws stay limp by the game's policy).
    // OPENMW_RAGDOLL_FALL_PROTECT = 0 = motors off as before.
        auto PassiveRagdollEntry::fallProtectEnabled() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_PROTECT");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::fallCatch2() -> const FallCatch2&
    {
        static const auto value_tuned = RagdollCore::tuned<FallCatch2>([] {
            FallCatch2 value;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_CATCH2"))
                std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f", &value.mProbeAim, &value.mArmYield, &value.mToneSpeed,
                    &value.mVariation, &value.mContactTuck, &value.mProbeLength, &value.mProtectAll);
            return value;
        });
        return value_tuned.get();
    }


        void PassiveRagdollEntry::restoreFallShoulder(const RagdollCore::RagdollProfile& profile, std::size_t side)
    {
        mFallShoulderOpen[side] = false;
        restoreRestingShoulderLimits(profile, side);
    }


        void PassiveRagdollEntry::stopFallProtect(const RagdollCore::RagdollProfile& profile)
    {
        if (!mFallProtectRunning)
            return;
        mFallProtectRunning = false;
        mFallProtect.reset();
        if (!mRagdoll)
            return;
        for (std::size_t i = 0; i < profile.mBodies.size() && i < mRagdoll->getBodyCount(); ++i)
            if (profile.mBodies[i].mConstraint && i < mBodyRegions.size()
                && mBodyRegions[i] != RagdollCore::AnatomicalRegion::Unknown)
            {
                const auto& motor = profile.mBodies[i].mConstraint->mMotor;
                mRagdoll->setMotorSpring(i, motor.mFrequency, motor.mDamping);
            }
        for (std::size_t side = 0; side < 2; ++side)
            if (mFallShoulderOpen[side])
                restoreFallShoulder(profile, side);
        // M1 (inventory conflict 5): the springs are the profile's again,
        // so the writers that only write on a change must see neutral
        // caches, or the joints stay at the reset (a stiff ankle, a run
        // swing's damping and the weapon hold's x4 torque were lost after
        // every protective fall until their scale next changed).
        if (leasesOn())
        {
            mScopedAnkle = { false, false };
        }
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace)
            Log(Debug::Info) << "RAGDOLL_FALL_PROTECT_END actor=" << getPtr().getCellRef().getRefId();
    }


    // Drives the protective pose for this step; false = not falling (the
    // caller does what it did before: motors off or the get-up).
        auto PassiveRagdollEntry::stepFallProtect(float dt, const RagdollCore::RagdollProfile& profile, bool releasedStun) -> bool
    {
        using RagdollCore::ActiveControllerMode;
        const bool falling = mControllerOutput && mControllerOutput->mMode == ActiveControllerMode::Falling;
        const bool fallen = mControllerOutput && mControllerOutput->mMode == ActiveControllerMode::Fallen;
        // FALL_PROTECT=3: also from the moment a hit releases the root and
        // the stun switches the motors off (PGC emulation: protection that
        // starts 0.2-0.4 s into the fall lands harder than limp; FALL-01
        // back/side sweeps only reached Falling 0.37-0.55 s after the blow).
        static const auto fromRelease_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_PROTECT");
            return text && std::atoi(text) == 3;
        });
        static const auto& fromRelease = fromRelease_tuned.get();
        const auto lifecycle = currentBodyLifecycle();
        const bool wanted = fallProtectEnabled() && lifecycle.mAllowsFallProtect && mRagdoll
            && !mRagdoll->isRootKinematic() && mMotorTargetCaptured && mPelvisBodyIndex && mLeftArm && mRightArm
            && mLeftLeg && mRightLeg
            && (falling || (fromRelease && (releasedStun || mSoftRootToppled))
                || (fallen && mFallProtectRunning && mFallProtect.phase() != RagdollCore::FallPhase::Settled));
        if (!wanted)
        {
            stopFallProtect(profile);
            return false;
        }
        RagdollCore::RagdollTelemetry now;
        if (!mRagdoll->captureTelemetry(now) || now.mBodies.size() < profile.mBodies.size())
        {
            stopFallProtect(profile);
            return false;
        }
        const auto find = [&](std::string_view name) -> std::optional<std::size_t> {
            for (std::size_t i = 0; i < profile.mBodies.size(); ++i)
                if (profile.mBodies[i].mName == name)
                    return i;
            return std::nullopt;
        };
        std::vector<std::size_t> spine;
        for (const std::string_view name : { "spine", "spine1", "spine2" })
            if (const auto index = find(name))
                spine.push_back(*index);
        const auto head = find("head");
        const auto neck = find("neck");
        if (spine.empty() || !head)
        {
            stopFallProtect(profile);
            return false;
        }
        const std::size_t pelvis = *mPelvisBodyIndex;
        const std::array<const RagdollArmChain*, 2> arms{ &*mLeftArm, &*mRightArm };
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        if (!mFallProtectRunning)
        {
            mFallProtectRunning = true;
            mFallProtect.reset();
            ++mFallProtectCount;
            const float foot = static_cast<float>(std::min(now.mBodies[legs[0]->mFoot].mCenterOfMass.GetZ(),
                now.mBodies[legs[1]->mFoot].mCenterOfMass.GetZ()));
            // Knocked down within 0.5 s of a leg or pelvis blow: a sweep,
            // the body folds and only the arms reach (PGC 09bea2df57).
            mFallLegSwept = mLegHit && mFixedSteps - mLastLegHitStep <= 30;
            mFallBasePose = motorBasePose();
            mFallProtectFloor = mSupportEstimate && mSupportEstimate->hasGroundContact()
                ? static_cast<float>(mSupportEstimate->mGroundCenter.GetZ())
                : foot - 4.0f;
        }
        // Refresh floor height directly under the falling pelvis every step
        // so dropping off a ledge, cliff, or staircase does not false-trigger
        // mid-air impact against the top ledge's launch height.
        if (mSurfaceQuery)
        {
            constexpr float maxProbe = 600.0f;
            const JPH::RVec3 pelvisAt = now.mBodies[pelvis].mPosition;
            if (const auto below = mSurfaceQuery(pelvisAt, JPH::Vec3(0.0f, 0.0f, -1.0f), maxProbe))
                mFallProtectFloor = static_cast<float>(below->first.GetZ());
            else
                mFallProtectFloor = static_cast<float>(pelvisAt.GetZ()) - maxProbe;
        }

        RagdollCore::FallProtectInput input;
        input.mDt = dt;
        JPH::Vec3 velocity = JPH::Vec3::sZero();
        float mass = 0.0f;
        for (std::size_t i = 0; i < profile.mBodies.size(); ++i)
        {
            velocity += now.mBodies[i].mMotion.mLinearVelocity * now.mBodies[i].mMass;
            mass += now.mBodies[i].mMass;
        }
        if (mass > 0.0f)
            velocity /= mass;
        // The body frame from the skeleton (PGC: the clip stance chest is
        // rotated against the creation pose): up pelvis -> head, right
        // along the clavicles, forward = up x right.
        JPH::Vec3 up = JPH::Vec3(now.mBodies[*head].mPosition - now.mBodies[pelvis].mPosition);
        JPH::Vec3 right = JPH::Vec3(now.mBodies[arms[1]->mFrame].mPosition - now.mBodies[arms[0]->mFrame].mPosition);
        up = up.NormalizedOr(JPH::Vec3::sAxisZ());
        JPH::Vec3 forward = up.Cross(right.NormalizedOr(JPH::Vec3::sAxisX())).NormalizedOr(JPH::Vec3::sAxisY());
        input.mComVelocity = { velocity.GetX(), velocity.GetY(), velocity.GetZ() };
        input.mTorsoUp = { up.GetX(), up.GetY(), up.GetZ() };
        input.mBodyForward = { forward.GetX(), forward.GetY(), forward.GetZ() };
        const JPH::RVec3 headAt = now.mBodies[*head].mPosition;
        const JPH::Vec3 headVelocity = now.mBodies[*head].mMotion.mLinearVelocity;
        const JPH::RVec3 shoulders = (now.mBodies[arms[0]->mShoulder].mPosition
            + now.mBodies[arms[1]->mShoulder].mPosition) * 0.5;
        input.mHasHead = true;
        input.mHead = { float(headAt.GetX()), float(headAt.GetY()), float(headAt.GetZ()) };
        input.mHeadVelocity = { headVelocity.GetX(), headVelocity.GetY(), headVelocity.GetZ() };
        input.mShoulders = { float(shoulders.GetX()), float(shoulders.GetY()), float(shoulders.GetZ()) };
        input.mFloorHeight = mFallProtectFloor;
        input.mLegSwept = mFallLegSwept;
        if (mFallLegSwept)
            input.mBlowDirection = { mLegBlowDirection.GetX(), mLegBlowDirection.GetY(), mLegBlowDirection.GetZ() };
        const FallCatch2& catch2 = fallCatch2();
        input.mSeed = static_cast<std::uint32_t>(std::hash<std::string>()(getPtr().getCellRef().getRefId().toDebugString()))
            ^ static_cast<std::uint32_t>(mFallProtectCount * 2654435761u);
        for (std::size_t side = 0; side < 2; ++side)
        {
            RagdollCore::FallArmInput& arm = input.mArms[side];
            const JPH::RVec3 shoulder = now.mBodies[arms[side]->mShoulder].mPosition;
            arm.mShoulder = { float(shoulder.GetX()), float(shoulder.GetY()), float(shoulder.GetZ()) };
            // Along last step's aim (none on the fall's first step).
            const RagdollCore::FallVec3 aim = mFallProtectCommand.mArmDirections[side];
            const JPH::Vec3 along(aim.mX, aim.mY, aim.mZ);
            if (catch2.mProbeAim > 0.0f && mSurfaceQuery && mFallProtect.phase() != RagdollCore::FallPhase::Reacting
                && along.Length() > 0.5f)
                if (const auto hit = mSurfaceQuery(shoulder, along.Normalized(), catch2.mProbeLength))
                {
                    arm.mHasProbe = true;
                    arm.mProbeHit = { float(hit->first.GetX()), float(hit->first.GetY()), float(hit->first.GetZ()) };
                }
            // The hand or forearm on the floor or at its probe's surface.
            for (const std::size_t index : { arms[side]->mHand, arms[side]->mElbow })
            {
                const JPH::RVec3 at = now.mBodies[index].mCenterOfMass;
                const bool floor = static_cast<float>(at.GetZ()) - mFallProtectFloor < 4.0f;
                const bool surface = arm.mHasProbe
                    && JPH::Vec3(at - JPH::RVec3(arm.mProbeHit.mX, arm.mProbeHit.mY, arm.mProbeHit.mZ)).Length() < 7.0f;
                arm.mTouching = arm.mTouching || floor || surface;
            }
        }
        // The contact radii through ragdollcore fallprotectpose: anything
        // but the feet near the floor is the first contact (a knee down
        // is no catch yet; OPENMW_RAGDOLL_FALL_PROTECT=2 counts the legs).
        bool k2NonFoot = false, k2Body = false;
        {
            static const auto legs_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_PROTECT");
                return text && std::atoi(text) == 2;
            });
            for (std::size_t i = 0; i < profile.mBodies.size() && i < mBodyRegions.size(); ++i)
                if (const auto radius = RagdollCore::fallContactRadius(mBodyRegions[i], legs_tuned.get());
                    radius && static_cast<float>(now.mBodies[i].mCenterOfMass.GetZ()) - mFallProtectFloor < *radius)
                {
                    k2NonFoot = true;
                    k2Body = k2Body || RagdollCore::fallBodyContact(mBodyRegions[i]);
                }
            input.mNonFootContact = k2NonFoot;
            input.mBodyContact = k2Body;
        }
        const MWWorld::Ptr ptr = getPtr();
        if (!ptr.isEmpty() && ptr.getClass().isActor())
        {
            const float agility = ptr.getClass().getCreatureStats(ptr).getAttribute(ESM::Attribute::Agility).getModified();
            const float acrobatics = ptr.getClass().isNpc() ? ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics) : agility;
            input.mSettings = RagdollCore::fallProtectSettings(agility, acrobatics);
        }
        // The game's policy (FALL-01 10-02): side falls and forward throws
        // lost to limp, so they stay limp (PGC 268582d950).
        input.mSettings.mProtectSide = catch2.mProtectAll;
        input.mSettings.mProtectForwardPushed = catch2.mProtectAll;
        input.mSettings.mProbeAim = catch2.mProbeAim;
        input.mSettings.mArmYield = catch2.mArmYield;
        input.mSettings.mToneSpeed = catch2.mToneSpeed;
        input.mSettings.mVariation = catch2.mVariation;
        input.mSettings.mContactTuck = catch2.mContactTuck;
        // Whether the motors this drive set last step survived to this one
        // (something later in the step may switch them off).
        static const auto motorTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_TRACE") != nullptr; });
        static const auto& motorTrace = motorTrace_tuned.get();
        int armMotorOn = -1, spineMotorOn = -1;
        if (motorTrace)
        {
            RagdollCore::MotorTargetTelemetry motor;
            armMotorOn = mRagdoll->captureMotorTargetTelemetry(arms[0]->mShoulder, motor) ? 1 : 0;
            spineMotorOn = mRagdoll->captureMotorTargetTelemetry(spine.back(), motor) ? 1 : 0;
        }
        const RagdollCore::FallProtectCommand command = mFallProtect.update(input);
        mFallProtectCommand = command;
        if (command.mLimp)
        {
            static const auto limpTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_TRACE") != nullptr; });
            static const auto& limpTrace = limpTrace_tuned.get();
            if (limpTrace)
                Log(Debug::Info) << "RAGDOLL_FALL_PROTECT_LIMP kind=" << static_cast<int>(command.mKind)
                                 << " t=" << command.mTime << " swept=" << mFallLegSwept;
            // Limp as before, the protection's clock kept until it settles.
            for (std::size_t i = 0; i < profile.mBodies.size() && i < mBodyRegions.size(); ++i)
                if (profile.mBodies[i].mConstraint && mBodyRegions[i] != RagdollCore::AnatomicalRegion::Unknown)
                {
                    const auto& motor = profile.mBodies[i].mConstraint->mMotor;
                    mRagdoll->setMotorSpring(i, motor.mFrequency, motor.mDamping);
                }
            for (std::size_t side = 0; side < 2; ++side)
                if (mFallShoulderOpen[side])
                    restoreFallShoulder(profile, side);
            // Exactly the old fall (its short brace included: FALL-01's
            // limp side sweep braced 19 frames and landed softest).
            return false;
        }

        // The protective pose on the animation's pose, in its own frame.
        RagdollCore::RagdollPose pose = mFallBasePose;
        auto& target = pose.mBodyTransforms;
        if (target.size() < profile.mBodies.size())
        {
            stopFallProtect(profile);
            return false;
        }
        RagdollCore::FallPoseChains chains;
        chains.mSpine = spine;
        chains.mHead = *head;
        chains.mNeck = neck;
        for (std::size_t side = 0; side < 2; ++side)
        {
            chains.mArms[side] = { arms[side]->mFrame, arms[side]->mShoulder, arms[side]->mElbow, arms[side]->mHand };
            chains.mLegs[side] = { legs[side]->mHip, legs[side]->mKnee, legs[side]->mFoot };
        }
        const auto armPartOf = [&](std::size_t i) {
            for (const auto* arm : arms)
                if (i == arm->mShoulder || i == arm->mElbow || i == arm->mHand)
                    return true;
            return false;
        };
        RagdollCore::applyFallProtectPose(target, command, chains, now.mBodies[spine.back()].mRotation);
        for (std::size_t side = 0; side < 2; ++side)
        {
            const bool open = command.mArmWeight[side] > 0.0f;
            if (open != mFallShoulderOpen[side])
            {
                if (open)
                {
                    mRagdoll->setSwingTwistJointLimits(arms[side]->mShoulder, 1.75f, 1.55f, -1.05f, 1.05f);
                    mFallShoulderOpen[side] = true;
                }
                else
                    restoreFallShoulder(profile, side);
            }
        }
        // Springs: arms, legs and the rest by the command's stiffness.
        for (std::size_t i = 0; i < profile.mBodies.size() && i < mBodyRegions.size(); ++i)
        {
            if (!profile.mBodies[i].mConstraint || mBodyRegions[i] == RagdollCore::AnatomicalRegion::Unknown)
                continue;
            const auto& motor = profile.mBodies[i].mConstraint->mMotor;
            const bool leg = i == legs[0]->mHip || i == legs[0]->mKnee || i == legs[0]->mFoot
                || i == legs[1]->mHip || i == legs[1]->mKnee || i == legs[1]->mFoot;
            const bool leftArm = i == arms[0]->mShoulder || i == arms[0]->mElbow || i == arms[0]->mHand;
            const float scale = RagdollCore::fallSpringScale(command, armPartOf(i), leftArm, leg);
            // Jolt reads a zero frequency as a rigid spring: keep a floor.
            mRagdoll->setMotorSpring(i, std::max(0.5f, motor.mFrequency * scale), motor.mDamping);
        }
        mRagdoll->beginActuationStep(false);
        std::vector<std::size_t> detached;
        for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
            if (isDetachedWeaponBody(i))
                detached.push_back(i);
        if (!mRagdoll->driveToPoseUsingMotors(pose, detached))
        {
            mRagdoll->disableMotors();
            stopFallProtect(profile);
            return false;
        }
        static const auto trace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_FALL_TRACE") != nullptr; });
        static const auto& trace = trace_tuned.get();
        if (trace)
            Log(Debug::Info) << "RAGDOLL_FALL_PROTECT actor=" << ptr.getCellRef().getRefId()
                             << " phase=" << static_cast<int>(command.mPhase)
                             << " kind=" << static_cast<int>(command.mKind) << " t=" << command.mTime
                             << " arms=" << command.mArmWeight[0] << ',' << command.mArmWeight[1]
                             << " stiff=" << command.mArmStiffness << ',' << command.mUpperStiffness << ','
                             << command.mLegStiffness << " contact=" << input.mNonFootContact
                             << " swept=" << mFallLegSwept << " arm_motor=" << armMotorOn
                             << " spine_motor=" << spineMotorOn << " falling=" << falling
                             << " head_z=" << (headAt.GetZ() - mFallProtectFloor);
        return true;
    }


    // The chest's level forward and the right shoulder, physical.
        auto PassiveRagdollEntry::chestFrontAndShoulder() const -> std::optional<std::pair<JPH::Vec3, JPH::RVec3>>
    {
        if (!mRagdoll || !mTorsoBodyIndex || !mCurrentPhysicsPoseCaptured || !mRightArm)
            return std::nullopt;
        const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex);
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
        if (!rotation || !shoulder)
            return std::nullopt;
        JPH::Vec3 forward = *rotation * mTorsoLocalForward;
        forward.SetZ(0.0f);
        if (forward.IsNearZero())
            return std::nullopt;
        return std::make_pair(forward.Normalized(), *shoulder);
    }


    // The weapon arm out from behind the back (user bookmark 2026-10-31
    // hub session: "make sure the arm never gets stuck behind the back,
    // sometimes it gets stuck and the npc will try to hit with the sword
    // sticking out the left ribs"; the log: 18 episodes of the
    // longsword hand 8-31 units behind the chest, most while bracing
    // after a topple or a broken guard). Two ways in: the guard is built
    // in the root's frame, and a chest twisted off it put the guard
    // behind the chest (hand 40 units ahead of the facing, 19 behind
    // the chest); or a knock threw the hand back through the wide
    // hand-control shoulder and the guard pulled it forward through the
    // ribs. For NPCs, in the guard and the return to it: the guard is
    // kept `front` units ahead of the chest, and a hand caught behind
    // it for `seconds` is first led out to the side of its shoulder,
    // then back to the guard once it is ahead of the chest again; no
    // attack starts meanwhile (hscArmTrapped). Logs RAGDOLL_ARM_ROUTE.
    // OPENMW_RAGDOLL_ARM_ROUTE = "seconds, front" (seconds 0 = off).
        auto PassiveRagdollEntry::armRouteSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.15f, 6.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_ROUTE"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::hscArmTrapped() const -> bool
    { return mArmRouting; }

        void PassiveRagdollEntry::routeArmFromBehind(RagdollArmRequest& request, float duration)
    {
        const auto& settings = armRouteSettings();
        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const bool twoHanded = mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded;
        const bool resting = mAttackStage == AttackStage::Guard || mAttackStage == AttackStage::Recover;
        const auto chest = chestFrontAndShoulder();
        const auto hand = mRagdoll && mRightArm
            ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand)
            : std::nullopt;
        if (settings[0] <= 0.0f || !chest || !hand || !mTorsoBodyIndex)
        {
            mArmRouting = false;
            mArmRouteBehind = 0.0f;
            return;
        }
        const auto torso = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mTorsoBodyIndex);
        if (!torso)
            return;
        const JPH::Vec3 forward = chest->first;
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        const float handDepth = JPH::Vec3(*hand - *torso).Dot(forward);
        if (resting)
        {
            // The guard ahead of the chest, whatever frame built it.
            const float minTargetDepth = isPlayer ? 2.0f : settings[1];
            const float targetDepth = JPH::Vec3(request.mWorldTarget - *torso).Dot(forward);
            if (targetDepth < minTargetDepth)
            {
                const JPH::RVec3 shift(forward * (minTargetDepth - targetDepth));
                request.mWorldTarget += shift;
                mHscGrip += shift;
            }
        }
        const float behindThreshold = isPlayer ? (resting ? -6.0f : -10.0f) : -4.0f;
        const bool behindNow = handDepth < behindThreshold && (resting || (isPlayer && twoHanded));
        if (behindNow)
            mArmRouteBehind += duration;
        else if (mArmRouteBehind > 0.0f)
            mArmRouteBehind = 0.0f;
        else
            mArmRouteBehind = std::min(0.0f, mArmRouteBehind + duration);
        const float triggerTime = (isPlayer && !resting) ? std::max(settings[0], 0.25f) : settings[0];
        const bool wasRouting = mArmRouting;
        if (!mArmRouting && mArmRouteBehind >= triggerTime)
            mArmRouting = true;
        else if (mArmRouting && (handDepth >= 4.0f || (!resting && !(isPlayer && twoHanded))))
            mArmRouting = false;
        else if (mArmRouting && mArmRouteTime > 2.5f)
        {
            // Pinned (against a wall, under a body): let it fight on and
            // try again later.
            mArmRouting = false;
            mArmRouteBehind = -2.0f;
        }
        mArmRouteTime = mArmRouting ? mArmRouteTime + duration : 0.0f;
        if (mArmRouting != wasRouting)
            Log(Debug::Info) << "RAGDOLL_ARM_ROUTE actor=" << getPtr().getCellRef().getRefId()
                             << " on=" << mArmRouting << " hand_depth=" << handDepth
                             << " stage=" << static_cast<int>(mAttackStage) << " mode="
                             << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1);
        if (!mArmRouting)
            return;
        // Out to the side of the shoulder and a little ahead and below
        // it: from behind the back the shoulder swings the arm round the
        // outside rather than through the ribs.
        const JPH::RVec3 side = chest->second + JPH::RVec3(right * 26.0f + forward * 10.0f - JPH::Vec3::sAxisZ() * 12.0f);
        mHscGrip += side - request.mWorldTarget;
        request.mWorldTarget = side;
        request.mWorldBend = (right * 0.85f - JPH::Vec3::sAxisZ() * 0.55f).NormalizedOr(-JPH::Vec3::sAxisZ());
    }


        void PassiveRagdollEntry::watchArmsBehind(float dt)
    {
        if (!mPowered || !mRagdoll || !mTorsoBodyIndex || !mCurrentPhysicsPoseCaptured || !mLeftArm
            || !mRightArm)
            return;
        const auto torso = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mTorsoBodyIndex);
        const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex);
        if (!torso || !rotation)
            return;
        JPH::Vec3 forward = *rotation * mTorsoLocalForward;
        forward.SetZ(0.0f);
        if (forward.IsNearZero())
            return;
        forward = forward.Normalized();
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& arm = side == 0 ? *mLeftArm : *mRightArm;
            const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm.mHand);
            if (!hand)
                continue;
            const float depth = JPH::Vec3(*hand - *torso).Dot(forward);
            if (depth >= -8.0f)
            {
                // How long the episode lasted (RAGDOLL_ARM_BEHIND_END).
                if (mArmBehindTime[side] >= 0.3f)
                    Log(Debug::Info) << "RAGDOLL_ARM_BEHIND_END actor=" << getPtr().getCellRef().getRefId()
                                     << " side=" << (side == 0 ? "left" : "right")
                                     << " weapon=" << (mWeapon && mWeapon->mAttached ? 1 : 0)
                                     << " seconds=" << mArmBehindTime[side];
                mArmBehindTime[side] = 0.0f;
                continue;
            }
            const bool start = mArmBehindTime[side] < 0.3f && mArmBehindTime[side] + dt >= 0.3f;
            mArmBehindTime[side] += dt;
            if (!start)
                continue;
            ++mArmBehindCount;
            const auto& request = side == 0 ? mLeftArmTarget : mRightArmTarget;
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const float facingDepth = JPH::Vec3(*hand - *torso).Dot(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
            Log(Debug::Info) << "RAGDOLL_ARM_BEHIND actor=" << getPtr().getCellRef().getRefId()
                             << " side=" << (side == 0 ? "left" : "right") << " depth=" << depth
                             << " facing_depth=" << facingDepth
                             << " weapon=" << (mWeapon && mWeapon->mAttached ? 1 : 0)
                             << " two_handed=" << (mWeapon && mWeapon->mTwoHanded ? 1 : 0)
                             << " support=" << mWeaponSupportActive
                             << " request=" << (request ? 1 : 0)
                             << " brace=" << (request && request->mBrace)
                             << " grip_request=" << (request && request->mWeaponSupport)
                             << " mode=" << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                             << " guard=" << mGuardActive << " attack=" << mAiStrikeActive
                             << " reaction_owned=" << 0;
        }
    }


        void PassiveRagdollEntry::updateBraceArms(const RagdollCore::ActiveControllerProfile& profile)
    {
        // The decision through ragdollcore fallprotectpose. Not while still
        // Fallen: the press-up ran at full arm strength before the get-up
        // clip started, threw the lying body up at 170-300 u/s and flipped
        // it, back into Falling - the get-up retry loop (2026-09-24 N10,
        // R5). OPENMW_RAGDOLL_FALLEN_BRACE=1 restores it.
        static const auto fallenBrace_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FALLEN_BRACE");
            return text && std::atoi(text) != 0;
        });
        static const auto& fallenBrace = fallenBrace_tuned.get();
        RagdollCore::BraceInput in;
        in.mEnabled = profile.mBracingArms && mPowered && mCurrentPhysicsPoseCaptured && mPelvisBodyIndex;
        if (mControllerOutput)
        {
            in.mMode = mControllerOutput->mMode;
            in.mTimeInMode = mControllerOutput->mTimeInMode;
        }
        in.mRootKinematic = !mRagdoll || mRagdoll->isRootKinematic();
        in.mGroundContact = mSupportEstimate && mSupportEstimate->hasGroundContact();
        in.mFallenBrace = fallenBrace;
        in.mRecoveryRequested = mRecoveryRequested;
        if (mControllerInput)
            in.mCenterOfMassVelocity = mControllerInput->mCenterOfMassVelocity;
        const RagdollCore::BraceDecision decision = RagdollCore::decideBraceArms(in);
        const bool wanted = decision.mWanted;
        const bool protectiveFall = decision.mProtectiveFall;
        const JPH::Vec3 fallDirection = decision.mFallDirection;
        const auto pelvisWorld
            = wanted ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex) : std::nullopt;
        const auto brace = [&](std::optional<RagdollArmRequest>& request,
                               const std::optional<RagdollArmChain>& arm) {
            if (!wanted || !arm || !pelvisWorld)
            {
                if (request && request->mBrace)
                    request->mReleasing = true;
                return;
            }
            if (request && !request->mBrace)
                return;
            const auto shoulderWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
            const auto elbowWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
            const auto handWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
            if (!shoulderWorld || !elbowWorld || !handWorld)
                return;
            const auto geometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            std::optional<RagdollCore::BraceHandTarget> braceTarget;
            if (protectiveFall && !fallDirection.IsNearZero())
            {
                const JPH::RVec3 point = *shoulderWorld + fallDirection * 8.0f;
                if (mSurfaceQuery)
                    if (const auto wall = mSurfaceQuery(*shoulderWorld, fallDirection, 18.0f))
                        if (RagdollCore::isVerticalBraceSurface(wall->second))
                            braceTarget = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld,
                                *shoulderWorld, *elbowWorld, *handWorld, wall->first, wall->second,
                                geometry, profile);
                if (!braceTarget && mSupportEstimate && mSupportEstimate->hasGroundContact())
                {
                    const JPH::RVec3 ground(point.GetX(), point.GetY(), mSupportEstimate->mGroundCenter.GetZ());
                    braceTarget = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld,
                        *shoulderWorld, *elbowWorld, *handWorld, ground, JPH::Vec3::sAxisZ(), geometry, profile);
                }
            }
            else
                braceTarget = RagdollCore::calculateBraceHandTarget(*pelvisWorld,
                    *shoulderWorld, *elbowWorld, *handWorld, mSupportEstimate->mGroundCenter.GetZ(), geometry, profile);
            if (!braceTarget)
            {
                if (request)
                    request->mReleasing = true;
                return;
            }
            if (!request)
                request.emplace();
            request->mBrace = true;
            request->mWeaponSupport = false;
            request->mHandRotation.reset();
            request->mReleasing = false;
            claimArm(*request, ArmOwner::Brace);
            request->mWorldTarget = braceTarget->mWorldTarget;
            // The elbow flares away from the trunk, as it does in a press
            // up. Pointing it inward folds the arm under the chest.
            request->mWorldBend = braceTarget->mWorldBend;
            request->mRequestedWeight = profile.mBraceWeight;
            request->mBlendRate = profile.mBraceBlendRate;
        };
        brace(mLeftArmTarget, mLeftArm);
        brace(mRightArmTarget, mRightArm);
    }

        auto PassiveRagdollEntry::supportReachSettings() -> const SupportReach&
    {
        static const auto value_tuned = RagdollCore::tuned<SupportReach>([] {
            SupportReach v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SUPPORT_REACH"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f", &v.mStanceShare, &v.mCrawl, &v.mWall, &v.mMargin) >= 1
                    && v.mStanceShare > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // PGC-03 D13, a grab for the ledge just left: for the first `window`
    // seconds of a fall off an edge a free hand reaches for the top of
    // the edge the feet stood on (as far as the arm goes - a grab, not
    // a hang). OPENMW_RAGDOLL_FALL_GRAB = "window s" (unset = off).
        auto PassiveRagdollEntry::fallGrabWindow() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_FALL_GRAB", 0.0f); });
        static const auto& value = value_tuned.get();
        return value;
    }

        void PassiveRagdollEntry::updateFallGrab(const RagdollCore::ActiveControllerProfile& profile)
    {
        const float window = fallGrabWindow();
        if (!(window > 0.0f) || !mSituationKnown || !mPowered || !mCurrentPhysicsPoseCaptured || !mPelvisBodyIndex
            || !mLeftLeg || !mRightLeg)
            return;
        if (!mSituation.mAirborne && mSituation.mSupported)
        {
            const auto left = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
            const auto right = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
            if (left && right && mSituation.mGroundUnderBody)
            {
                const JPH::RVec3 mid = (*left + *right) * 0.5;
                mLastStandPoint = JPH::RVec3(mid.GetX(), mid.GetY(), mSituation.mGroundHeight);
            }
        }
        const auto mode = mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Standing;
        const bool upright = mode == RagdollCore::ActiveControllerMode::Standing
            || mode == RagdollCore::ActiveControllerMode::Bracing || mode == RagdollCore::ActiveControllerMode::Stumbling;
        // Not into a drop roll: its hands go ahead to the landing, and not
        // during an intentional jump (bunny-hopping with high Acrobatics
        // reaches 250+ u/s descent while still a jump, not a ledge slip).
        // A real drop (a landing of 250+ u/s, ~50 u): in play it fired on
        // one-frame airborne moments stepping down (air 0.017 s, 10-12).
        const bool intentionalJump = mJumpCommanded > 0.0f || (mJumpAirborne && !mLedgeDropCombat);
        // A real ledge drop, never a 1-3 frame bounce while sprinting downhill
        // (at 350-570 u/s down a 25-30 deg hill, vertical speed is already -200..-285 u/s
        // on a 0.017 s hop only 8 u off the slope, which previously pulsed FallGrab
        // on/off and made the arms shake violently).
        const float lowestFootClearance = std::min(
            mSituation.mFeet[0].mGround ? mSituation.mFeet[0].mClearance : 1000.0f,
            mSituation.mFeet[1].mGround ? mSituation.mFeet[1].mClearance : 1000.0f);
        const float askedHorizSpeed
            = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        const float grabMinClearance = 24.0f + std::clamp((askedHorizSpeed - 180.0f) * 0.08f, 0.0f, 26.0f);
        const float grabMinAirTime = askedHorizSpeed > 220.0f ? 0.16f : 0.09f;
        const bool stairStepSkip = mStairTreads > 0.0f && lowestFootClearance < 44.0f;
        const bool realEdgeDrop = !stairStepSkip && mSituation.mAirTime >= grabMinAirTime
            && lowestFootClearance >= grabMinClearance && mSituation.mSlopeDegrees < 34.0f;
        const bool falling = mSituation.mAirborne && !intentionalJump && realEdgeDrop && mSituation.mAirTime < window
            && mSituationVelocity.GetZ() < -90.0f && mSituation.mTouchdownSpeed >= 265.0f
            && mLastStandPoint && upright && mRollPhase == RollPhase::None;
        const auto release = [&] {
            if (!mFallGrabbing)
                return;
            mFallGrabbing = false;
            for (auto* request : { &mLeftArmTarget, &mRightArmTarget })
                if (*request && (*request)->mBrace)
                    (*request)->mReleasing = true;
        };
        if (!falling)
            return release();
        const auto pelvisWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!pelvisWorld || !unit)
            return release();
        bool any = false;
        const auto grab = [&](std::size_t side, std::optional<RagdollArmRequest>& request,
                              const std::optional<RagdollArmChain>& arm) {
            // Balance V3 stage 2: busy by the one table (armarbiter) for the arm's
            // holder this step, not this list of four.
            if (RagdollCore::balanceV3At(2))
            {
                if (!arm || armUse(RagdollCore::ArmUse::FallGrab, side, false) <= 0.0f)
                    return;
            }
            else if (!arm || mArmOwner[side] == ArmOwner::HandControl || mArmOwner[side] == ArmOwner::Guard
                || mArmOwner[side] == ArmOwner::Tip || mArmOwner[side] == ArmOwner::Support)
                return;
            const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
            const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
            const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
            const auto geometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
            if (!shoulder || !elbow || !hand || !range)
                return;
            const JPH::Vec3 toEdge(*mLastStandPoint - *shoulder);
            if (toEdge.Length() < 1e-3f)
                return;
            const float armLength = range->second * unit->Length();
            const JPH::RVec3 point = toEdge.Length() > 0.85f * armLength
                ? *shoulder + JPH::RVec3(toEdge.Normalized() * (0.85f * armLength))
                : *mLastStandPoint;
            const auto target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                point, JPH::Vec3::sAxisZ(), geometry, profile);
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
            request->mBlendRate = profile.mBraceBlendRate * 2.0f;
            any = true;
        };
        grab(0, mLeftArmTarget, mLeftArm);
        grab(1, mRightArmTarget, mRightArm);
        if (any && !mFallGrabbing)
        {
            ++mFallGrabs;
            Log(Debug::Info) << "RAGDOLL_FALL_GRAB actor=" << getPtr().getCellRef().getRefId()
                             << " air=" << mSituation.mAirTime;
        }
        mFallGrabbing = any;
    }

    // HUD-01 balance (user 10-29: "we need to add some sort of balance
    // visual"): how near the weight is to tipping, 0 (steady) to 1 (at
    // the edge), and which way in the actor's frame (x right, y forward).
    // The capture point (where a step would have to go to stop) from the
    // body's motion without its own walking - a walking body's capture
    // point leads its feet by its speed, which is not a loss of balance.
    // Comfortable within half the stance plus 10 u of the feet's middle,
    // tipping 35 u beyond that.
    // The capture point's offset from the feet's middle (world, flat) and
    // the feet's span.
        auto PassiveRagdollEntry::balanceOffset() const -> std::optional<std::pair<JPH::Vec3, float>>
    {
        if (!mSituationKnown || !mRagdoll || !mLeftLeg || !mRightLeg || !mCurrentPhysicsPoseCaptured)
            return std::nullopt;
        const auto left = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
        const auto right = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
        if (!left || !right)
            return std::nullopt;
        const JPH::RVec3 mid = (*left + *right) * 0.5;
        const float span = std::hypot(static_cast<float>(left->GetX() - right->GetX()),
            static_cast<float>(left->GetY() - right->GetY()));
        const float height = std::max(30.0f, static_cast<float>(mSituationCom.GetZ() - mid.GetZ()));
        const float omega = std::sqrt(627.2f / height);
        JPH::Vec3 own(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
        if (std::isfinite(mTargetHorizontalVelocity.GetX()) && std::isfinite(mTargetHorizontalVelocity.GetY()))
            own -= JPH::Vec3(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY(), 0.0f);
        return std::pair{ JPH::Vec3(static_cast<float>(mSituationCom.GetX() - mid.GetX()) + own.GetX() / omega,
                              static_cast<float>(mSituationCom.GetY() - mid.GetY()) + own.GetY() / omega, 0.0f),
            span };
    }

    // HUD-02 weight cue (user B21, 11-03: "the direction towards which
    // the weight is being shifted over, like the overall body vector, and
    // be under the crosshair"): the same capture point offset, always
    // (walking unscaled), in the actor's frame: { right u, forward u, the
    // tipping edge u (half the stance + 45, where hudBalance reads 1) };
    // all 0 in a jump or a real drop (the situation's airborne alone hid
    // it between a walk's strides, 41 frames in 8 s).
        auto PassiveRagdollEntry::hudWeightShift() const -> std::array<float, 3>
    {
        const auto balance = balanceOffset();
        if (!balance || inRealDrop())
            return { 0.0f, 0.0f, 0.0f };
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 rightward = forward.Cross(JPH::Vec3::sAxisZ());
        return { balance->first.Dot(rightward), balance->first.Dot(forward), 0.5f * balance->second + 45.0f };
    }

    // K2_BALANCE_SIGIL: the stance as the balance sigil draws it
    // (RagdollCore::balanceSigil); unknown in a jump or a real drop.
        auto PassiveRagdollEntry::hudBalanceSigil() const -> RagdollCore::BalanceSigil
    {
        const auto balance = balanceOffset();
        if (!balance || inRealDrop())
            return {};
        const auto left = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mFoot);
        const auto right = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mFoot);
        if (!left || !right)
            return {};
        return RagdollCore::balanceSigil(*left, *right, mSituationCom, balance->first, reactionForward(),
            mSupportEstimate && mSupportEstimate->mLeftFootSupported,
            mSupportEstimate && mSupportEstimate->mRightFootSupported);
    }

    // The sigil's dazed sense: 1 while a blow's stun holds the body, 0.6
    // through a stagger, else 0.
        auto PassiveRagdollEntry::hudDaze() const -> float
    { return mHitStun.active() ? 1.0f : (mStaggerPosture.active() ? 0.6f : 0.0f); }

        auto PassiveRagdollEntry::hudBalance() const -> std::array<float, 3>
    {
        const auto balance = balanceOffset();
        if (!balance)
            return { 0.0f, 0.0f, 0.0f };
        const JPH::Vec3 off = balance->first;
        const float span = balance->second;
        const float distance = off.Length();
        float tip = std::clamp((distance - (0.5f * span + 10.0f)) / 35.0f, 0.0f, 1.0f);
        // Walking on its own (no hit, no stagger), a stride carries the
        // weight past the feet all the time (a cave walk read 0.82 and
        // showed a wedge 20% of the time): a third of it then.
        const bool troubled = mStaggerPosture.active() || mHitStun.active() || mSoftRootStrength < 0.98f
            || mScopedEpisode;
        if (mQueuedInputSpeed >= 15.0f && !troubled)
            tip *= 0.33f;
        if (!(tip > 0.0f) || distance < 1e-3f)
            return { 0.0f, 0.0f, 0.0f };
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 rightward = forward.Cross(JPH::Vec3::sAxisZ());
        const JPH::Vec3 way = off / distance;
        return { way.Dot(rightward), way.Dot(forward), tip };
    }

    // SHOVE-03: the shove's and the shield bash's path (passiveragdollentry.hpp).
        auto PassiveRagdollEntry::shovePathSettings() -> const ShovePathSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<ShovePathSettings>([] {
            ShovePathSettings v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHOVE_PATH"))
            {
                float on = 1.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f", &on, &v.mBash[0], &v.mBash[1], &v.mBash[2], &v.mShove[0],
                    &v.mShove[1], &v.mShove[2]);
                v.mOn = on > 0.0f;
                for (auto* times : { &v.mBash, &v.mShove })
                    for (float& time : *times)
                        time = std::isfinite(time) ? std::clamp(time, 0.02f, 1.0f) : 0.15f;
            }
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::shovePathTimes() const -> RagdollCore::ShovePathInput
    {
        const auto& s = shovePathSettings();
        // The shield is on the left arm (armShieldOn).
        RagdollCore::ShovePathInput path = RagdollCore::shovePathInput(
            mShoveBash ? RagdollCore::ShoveKind::ShieldBash : RagdollCore::ShoveKind::Shove, 0);
        const auto& times = mShoveBash ? s.mBash : s.mShove;
        path.mWindUp = times[0];
        path.mStrike = times[1];
        path.mRecover = times[2];
        return path;
    }

        auto PassiveRagdollEntry::shovePathWindingUp() const -> bool
    {
        return shovePathRuns() && mShoveTime < shovePathTimes().mWindUp;
    }

        auto PassiveRagdollEntry::beginShovePath() -> float
    {
        mShoveBash = shieldActive();
        mShoveTime = 0.0f;
        mShoveLunge = 0.0f;
        mShoveStep = 0;
        mShoveStepSide = 0;
        mShoveStart = {};
        return RagdollCore::shovePathDuration(shovePathTimes());
    }

        void PassiveRagdollEntry::endShovePath()
    {
        mShoveTime = -1.0f;
        mShoveBash = false;
        mShoveLunge = 0.0f;
        mShoveStep = 0;
        mShoveStart = {};
    }

        auto PassiveRagdollEntry::shovePathForward() const -> JPH::Vec3
    {
        if (mShoveAt)
        {
            const JPH::Vec3 toward(-mShoveAt->second.GetX(), -mShoveAt->second.GetY(), 0.0f);
            if (toward.LengthSq() > 1e-6f)
                return toward.Normalized();
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        return JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
    }

        auto PassiveRagdollEntry::shoveHipsAndDrive() const -> std::pair<float, JPH::Vec3>
    {
        if (!shovePathRuns() || getPtr().isEmpty())
            return { 0.0f, JPH::Vec3::sZero() };
        const RagdollCore::ShovePathSample sample = RagdollCore::shovePath(shovePathTimes(), mShoveTime);
        // A positive hip turn turns the body to its right, the left (shield)
        // shoulder forward: the coil draws that shoulder back.
        return { mShoveBash ? -sample.mCoil : 0.0f, shovePathForward() * (sample.mDrive * mShoveArmLength) };
    }

        auto PassiveRagdollEntry::shovePathHandTarget(std::size_t side, const RagdollArmChain& arm,
        JPH::RVec3Arg shoulder, JPH::RVec3Arg hand, JPH::RVec3Arg aim, float& weight)
        -> std::optional<RagdollCore::BraceHandTarget>
    {
        if (!shovePathRuns() || side > 1 || !mRagdoll)
            return std::nullopt;
        RagdollCore::ShovePathInput path = shovePathTimes();
        if (!path.mArms[side].mDrives)
            return std::nullopt;
        const auto geometry = mRagdoll->getHingeLegGeometry(arm.mShoulder, arm.mElbow, arm.mHand);
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!geometry || !unit || !(unit->Length() > 0.0f))
            return std::nullopt;
        const auto range = RagdollCore::hingeChainReachRange(*geometry);
        const float length
            = (range ? range->second : geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length())
            * unit->Length();
        if (!(length > 1.0f))
            return std::nullopt;
        // The path's frame: forward along the line to the target, side to
        // the right of it, up; from this arm's shoulder.
        const JPH::Vec3 forward = shovePathForward();
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        const auto fromShoulder = [&](JPH::RVec3Arg at) {
            const JPH::Vec3 v(at - shoulder);
            return RagdollCore::ShovePoint{ v.Dot(forward), v.Dot(right), v.GetZ() };
        };
        const auto toWorld = [&](const RagdollCore::ShovePoint& p) {
            return forward * p.mForward + right * p.mSide + JPH::Vec3::sAxisZ() * p.mUp;
        };
        if (!mShoveStart[side])
            mShoveStart[side] = fromShoulder(hand);
        mShoveArmLength = length;
        path.mArms[side].mLength = length;
        path.mArms[side].mStart = *mShoveStart[side];
        path.mArms[side].mAim = fromShoulder(aim);
        const RagdollCore::ShovePathSample sample = RagdollCore::shovePath(path, mShoveTime);
        // Full through the wind-up and the strike; let go of through the
        // recover, so the guard takes the arm back without a snap.
        weight = 0.3f + 0.7f * sample.mWeight;
        return RagdollCore::BraceHandTarget{ shoulder + JPH::RVec3(toWorld(sample.mArms[side].mHand)),
            toWorld(sample.mArms[side].mElbow).NormalizedOr(-JPH::Vec3::sAxisZ()) };
    }

    // SHOVE-03, the drive step for one physics step. From a stand (both feet
    // down, the body under 100 u/s) Footfall's clock is held through the
    // wind-up so no step of its own takes the feet, and a little before the
    // strike one foot is started as a swing landing a short way ahead along
    // the line to the target; the clock stays held until it lands, the
    // planted leg holding the pelvis with the path's lean (back, then
    // forward). A body already walking or running keeps its own steps.
        auto PassiveRagdollEntry::stepShoveFootwork(const RagdollCore::FootfallInput& input) -> bool
    {
        if (!shovePathRuns() || mShoveStep >= 3)
            return false;
        if (!mFootfallLibrary || !input.mEligible || !mLeftLeg || !mRightLeg || !mRagdoll
            || !mCurrentPhysicsPoseCaptured || getPtr().isEmpty())
            return false;
        const RagdollCore::ShovePathInput path = shovePathTimes();
        const RagdollCore::ShovePathSample sample = RagdollCore::shovePath(path, mShoveTime);
        const auto& feet = mFootfallLibrary->feet();
        if (mShoveStep == 1)
            mShoveStep = feet[mShoveStepSide].mSwinging ? 2 : 0; // Footfall lifted it, or did not
        if (mShoveStep == 2 && !feet[mShoveStepSide].mSwinging)
            mShoveStep = 3; // landed: the feet are Footfall's again
        // Past the strike with no step in the air: none is taken.
        if (mShoveStep == 0 && sample.mPhase != RagdollCore::ShovePhase::WindUp && !sample.mStep)
            mShoveStep = 3;
        if (mShoveStep >= 3)
            return false;
        const JPH::Vec3 forward = shovePathForward();
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        if (mShoveStep == 0)
        {
            const float speed = mSituationKnown
                ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Length()
                : 0.0f;
            if (feet[0].mSwinging || feet[1].mSwinging || speed > 100.0f)
                return false;
            if (sample.mStep)
            {
                const auto leftHip = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftLeg->mHip);
                const auto rightHip = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightLeg->mHip);
                const auto geometry
                    = mRagdoll->getHingeLegGeometry(mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot);
                if (!leftHip || !rightHip || !geometry)
                    return false;
                const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                const float scale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
                const float reach = (geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length()) * scale;
                // How far each foot stands ahead of the hips' middle.
                const auto aheadOf = [&](std::size_t foot) {
                    return 0.5f * (JPH::Vec3(feet[foot].mPin - *leftHip).Dot(forward)
                        + JPH::Vec3(feet[foot].mPin - *rightHip).Dot(forward));
                };
                const std::array<float, 2> ahead{ aheadOf(0), aheadOf(1) };
                const std::size_t side = RagdollCore::shoveDriveFoot(path.mKind, 0, ahead[0], ahead[1], reach);
                // Never a stride past 0.6 of the leg ahead of the hips; a
                // foot already out there stays.
                const float length = std::min(sample.mStepLength * reach, 0.6f * reach - ahead[side]);
                if (length < 0.08f * reach)
                {
                    mShoveStep = 3;
                    return false;
                }
                JPH::RVec3 landing = feet[side].mPin + JPH::RVec3(forward * length);
                const auto ground = input.mGround(landing, input.mActorZ);
                landing.SetZ(ground ? *ground : feet[side].mPin.GetZ());
                command.mSwingNow = side;
                command.mSwingTime = std::max(0.12f, sample.mStepTime);
                command.mLanding[side] = landing;
                mShoveStepSide = side;
                mShoveStep = 1;
                Log(Debug::Info) << "RAGDOLL_SHOVE_STEP actor=" << getPtr().getCellRef().getRefId()
                                 << " bash=" << mShoveBash << " foot=" << (side == 1 ? "right" : "left")
                                 << " length=" << length << " at=" << mShoveTime;
            }
        }
        command.mStanceHoldsPelvis = true;
        // The rotation that tips the pelvis' up toward a direction is about up x that direction.
        command.mPelvisLean = JPH::Vec3::sAxisZ().Cross(forward * sample.mLean);
        commandFootfall(command);
        return true;
    }

    // The shoving hand nearest the chest it goes to (u; none: no shove).
        auto PassiveRagdollEntry::shoveHandGap() const -> std::optional<float>
    {
        if (!mShoveAt || !mRagdoll || !mCurrentPhysicsPoseCaptured || !mLeftArm || !mRightArm)
            return std::nullopt;
        std::optional<float> gap;
        for (const auto* arm : { &*mLeftArm, &*mRightArm })
            if (const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand))
            {
                const float d = static_cast<float>((*hand - mShoveAt->first).Length());
                gap = gap ? std::min(*gap, d) : d;
            }
        return gap;
    }

        void PassiveRagdollEntry::updateSupportReach(const RagdollCore::ActiveControllerProfile& profile)
    {
        const auto& sr = supportReachSettings();
        const bool standing = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
        // Not through a drop roll (its capture point lies far ahead the
        // whole time; the roll plants its own hands).
        const bool on = sr.mOn && standing && mSituationKnown && mPowered && mCurrentPhysicsPoseCaptured
            && mPelvisBodyIndex && mSurfaceQuery && !mSituation.mAirborne && mRollPhase == RollPhase::None;
        const bool hillScramble = on && mHillClimbBlend > 0.18f && mSituation.mSlopeDegrees >= 28.0f;
        if (!hillScramble)
            mHillHandPlanted = { false, false };
        mCrawling = (on && mSituation.mCapsuleSliding && mSituation.mSlopeDegrees >= sr.mCrawl) || hillScramble;
        const float runSpeed = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
        const bool uprightRunning
            = runSpeed > 140.0f && (!mControllerInput || mControllerInput->mTorsoUpDot > 0.88f)
            && !mSituation.mCapsuleSliding && !hillScramble;
        const bool needsSlopeHand = mSituation.mCapsuleSliding || mSituation.mSlopeDegrees >= 49.5f
            || (mControllerInput && mControllerInput->mTorsoUpDot < 0.88f);
        const bool slopeHand = on && !uprightRunning && needsSlopeHand
            && mSlopeStance >= sr.mStanceShare && !mSlopeDownhill.IsNearZero();
        // About to go over an edge (D12): teetering hard, a hand goes
        // down to the ground beside the near foot, back from the edge.
        const bool edgeHand = on && !uprightRunning && mTeeter >= 0.5f && !mTeeterToward.IsNearZero();
        const bool shoving = standing && mShoveArms > 0.0f && mShoveAt && mPowered && mCurrentPhysicsPoseCaptured
            && mPelvisBodyIndex;
        const bool livePalm = standing && mLivePalmTime > 0.0f && mLivePalmAt && mPowered
            && mCurrentPhysicsPoseCaptured && mPelvisBodyIndex;
        // Tipping: the capture point outside the feet, the way it lies.
        // Skip while sprinting upright so uneven terrain / rock edges do not
        // stick an arm out sideways mid-run.
        JPH::Vec3 tip = JPH::Vec3::sZero();
        if (on && !uprightRunning && mSituation.mSupported && mSituation.mCaptureMargin < -sr.mMargin)
            tip = JPH::Vec3(mSituation.mCapturePoint.mX - static_cast<float>(mSituationCom.GetX()),
                mSituation.mCapturePoint.mY - static_cast<float>(mSituationCom.GetY()), 0.0f)
                      .NormalizedOr(JPH::Vec3::sZero());
        const auto pelvisWorld = on || shoving || livePalm
            ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex) : std::nullopt;
        const auto reach = [&](std::size_t side, std::optional<RagdollArmRequest>& request,
                               const std::optional<RagdollArmChain>& arm, bool want) {
            const auto release = [&] {
                if (mSupportReaching[side] && request && request->mBrace)
                    request->mReleasing = true;
                mSupportReaching[side] = false;
            };
            // A held arm (the wheel, a guard, a protective fall's brace)
            // keeps its job.
            // (K2_SHOVE_ARMS: a shove takes the arm guarding beside the
            // weapon - the double click's first click raised that guard.)
            // Balance V3 stage 2: the holder this step by the one table (armarbiter),
            // keeping the shove's take of a guarding arm.
            // Never hijack an arm carrying a drawn melee weapon or active shield
            // into passive ground/slope/crawl bracing (only deliberate shoves or
            // live-palm touch spells may intentionally thrust an armed hand).
            const bool armedHand = !shoving && !livePalm && (armWeaponInHand(side) || armShieldOn(side));
            const bool busy = armedHand
                || (RagdollCore::balanceV3At(2)
                        ? (armUse(RagdollCore::ArmUse::SupportReach, side, false) <= 0.0f
                              && !(armHolder(side) == ArmOwner::Guard && shoving))
                            || (request && request->mBrace && !mSupportReaching[side])
                        : mArmOwner[side] == ArmOwner::HandControl
                            || (mArmOwner[side] == ArmOwner::Guard && !shoving)
                            || mArmOwner[side] == ArmOwner::Tip || mArmOwner[side] == ArmOwner::Support
                            || (request && request->mBrace && !mSupportReaching[side]));
            if (shoving && busy && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
                Log(Debug::Info) << "RAGDOLL_K2_SHOVE_ARMS busy actor=" << getPtr().getCellRef().getRefId()
                                 << " side=" << side << " owner=" << armOwnerName(mArmOwner[side]);
            if (!want || busy || !arm || !pelvisWorld)
            {
                release();
                return;
            }
            const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
            const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
            const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
            if (!shoulder || !elbow || !hand)
                return release();
            const auto geometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            std::optional<RagdollCore::BraceHandTarget> target;
            bool wall = false, person = false, ledge = false, shove = false;
            float shoveWeight = 1.0f;
            // A shove (SHOVE-01): the hand on the shoved chest, a hand's
            // width to its own side. With a shield equipped, double-RMB is
            // a Shield Bash: drive the shield arm straight into chest centre.
            if (shoving && !(mShield && side == 1))
            {
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 right = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f).Cross(JPH::Vec3::sAxisZ());
                const float lateral = (mShield && side == 0) ? 0.0f : (side == 1 ? 9.0f : -9.0f);
                const JPH::RVec3 chest = mShoveAt->first + JPH::RVec3(right * lateral);
                // SHOVE-03: the hand on the shove's or the bash's path
                // (wind-up, strike, recover); with OPENMW_RAGDOLL_SHOVE_PATH
                // off, the brace's reach straight to the chest as before.
                target = shovePathRuns()
                    ? shovePathHandTarget(side, *arm, *shoulder, *hand, chest, shoveWeight)
                    : RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                    chest, mShoveAt->second, geometry, profile);
                // Past a brace's comfortable reach (the usual shove: arms
                // out straight), the hand goes toward the chest as far as
                // the arm goes.
                const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
                const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                const JPH::Vec3 toChest(chest - *shoulder);
                if (!target && range && unit && toChest.Length() > 1e-3f)
                    target = RagdollCore::BraceHandTarget{
                        *shoulder + JPH::RVec3(toChest.Normalized() * std::min(toChest.Length(), 0.9f * range->second * unit->Length())),
                        // The elbow bends out to its own side, as a brace's.
                        JPH::Vec3(static_cast<float>(shoulder->GetX() - pelvisWorld->GetX()),
                            static_cast<float>(shoulder->GetY() - pelvisWorld->GetY()), 0.0f)
                            .NormalizedOr(right * (side == 1 ? 1.0f : -1.0f)) };
                shove = target.has_value();
            }
            else if (livePalm && side == 1)
            {
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 right = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f).Cross(JPH::Vec3::sAxisZ());
                const JPH::RVec3 palmGoal = mLivePalmAt->first;
                const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
                const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                const JPH::Vec3 toGoal(palmGoal - *shoulder);
                if (range && unit && toGoal.Length() > 1e-3f)
                {
                    target = RagdollCore::BraceHandTarget{
                        *shoulder + JPH::RVec3(toGoal.Normalized()
                            * std::min(toGoal.Length(), 0.94f * range->second * unit->Length())),
                        (right * 0.6f - JPH::Vec3::sAxisZ() * 0.8f).Normalized() };
                    shove = true;
                }
            }
            // A ledge or table top the body tips toward, between hip and
            // shoulder height (D13): a hand pushes down on its top (first:
            // a hip-high ledge's face is a wall within reach too).
            if (!target && !tip.IsNearZero())
                for (const float ahead : { 20.0f, 35.0f, 50.0f })
                {
                    const JPH::RVec3 over = *shoulder + JPH::RVec3(tip * ahead);
                    const auto top = mSurfaceQuery(over, -JPH::Vec3::sAxisZ(), 70.0f);
                    if (!top || top->second.GetZ() < 0.8f || top->first.GetZ() < pelvisWorld->GetZ() - 5.0
                        || top->first.GetZ() > shoulder->GetZ() - 10.0)
                        continue;
                    target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                        top->first, top->second, geometry, profile);
                    ledge = target.has_value();
                    if (ledge)
                        break;
                }
            // A wall the body tips toward.
            if (!target && !tip.IsNearZero())
                if (const auto hit = mSurfaceQuery(*shoulder, tip, sr.mWall))
                    if (RagdollCore::isVerticalBraceSurface(hit->second))
                    {
                        target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                            hit->first, hit->second, geometry, profile);
                        wall = target.has_value();
                    }
            // A person the body tips toward (D13): a hand on their chest.
            // Never hijack arms into person-bracing while fighting with drawn
            // weapons or fists (close-quarters H2H must stay on combat drives).
            const bool combatDrawn
                = mHscActive
                || getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon;
            if (!target && !tip.IsNearZero() && mPersonNear && !combatDrawn)
            {
                const JPH::Vec3 to(mPersonNear->first - *shoulder);
                if (to.Length() < sr.mWall + 20.0f && to.NormalizedOr(JPH::Vec3::sZero()).Dot(tip) > 0.5f)
                {
                    target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                        mPersonNear->first, mPersonNear->second, geometry, profile);
                    person = target.has_value();
                }
            }
            // Alternating hand-over-hand steep-hill scramble / climb: synced
            // contralateral to Footfall's leg cycle (Left hand reaches with Right leg,
            // Right hand reaches with Left leg), planting on rock holds ahead and
            // pulling the body up the mountain.
            if (!target && hillScramble)
            {
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
                const JPH::Vec3 climbDir = mHillClimbDir.LengthSq() > 1e-4f ? mHillClimbDir : facing;
                const JPH::Vec3 climbRight = climbDir.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
                const float latSign = side == 1 ? 1.0f : -1.0f;
                const float latOffset = 15.0f * latSign;
                const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
                const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                const float armLen = (range && unit) ? (range->second * unit->Length()) : 62.0f;

                const float gaitClk = (mFootfallLibrary && mFootfallLibrary->walking())
                    ? mFootfallLibraryOutput.mGaitClock
                    : mHillClimbPhase;
                const float handPhase = std::fmod(gaitClk + (side == 0 ? 0.5f : 0.0f), 1.0f);
                const JPH::RVec3 probeFrom
                    = *shoulder + JPH::RVec3(climbDir * 30.0f + climbRight * latOffset + JPH::Vec3(0.0f, 0.0f, 38.0f));
                const auto aheadGround = mSurfaceQuery(probeFrom, -JPH::Vec3::sAxisZ(), 155.0f);
                const JPH::RVec3 fallbackAhead
                    = *shoulder + JPH::RVec3(climbDir * 28.0f + climbRight * latOffset - JPH::Vec3(0.0f, 0.0f, 18.0f));
                const JPH::RVec3 nextHold = aheadGround ? aheadGround->first : fallbackAhead;
                const JPH::Vec3 nextNormal = aheadGround ? aheadGround->second : JPH::Vec3::sAxisZ();

                JPH::RVec3 desiredPoint = nextHold;
                JPH::Vec3 desiredNormal = nextNormal;
                if (handPhase >= 0.45f)
                {
                    const JPH::Vec3 fromShoulder = JPH::Vec3(mHillHandHold[side] - *shoulder);
                    const bool staleHold = !mHillHandPlanted[side]
                        || fromShoulder.Length() > 0.90f * armLen
                        || fromShoulder.Dot(climbDir) < -12.0f;
                    if (staleHold)
                    {
                        mHillHandHold[side] = nextHold;
                        mHillHandNormal[side] = nextNormal;
                        mHillHandPlanted[side] = true;
                    }
                    desiredPoint = mHillHandHold[side];
                    desiredNormal = mHillHandNormal[side];
                }
                else
                {
                    if (mHillHandHold[side] == JPH::RVec3::sZero()
                        || JPH::Vec3(mHillHandHold[side] - *shoulder).Length() > 1.35f * armLen)
                    {
                        mHillHandHold[side]
                            = *shoulder + JPH::RVec3(-climbDir * 6.0f + climbRight * latOffset - JPH::Vec3(0.0f, 0.0f, 26.0f));
                        mHillHandNormal[side] = nextNormal;
                    }
                    mHillHandPlanted[side] = false;
                    const float u = std::clamp(handPhase / 0.45f, 0.0f, 1.0f);
                    const float ease = u * u * (3.0f - 2.0f * u);
                    const float liftArc = 14.0f * std::sin(3.14159265f * u);
                    desiredPoint = mHillHandHold[side] + (nextHold - mHillHandHold[side]) * static_cast<double>(ease)
                        + JPH::RVec3(nextNormal * liftArc);
                    desiredNormal = nextNormal;
                }

                target = RagdollCore::calculateSurfaceBraceHandTarget(
                    *pelvisWorld, *shoulder, *elbow, *hand, desiredPoint, desiredNormal, geometry, profile);
                if (!target)
                {
                    const JPH::Vec3 toGoal(desiredPoint - *shoulder);
                    if (toGoal.Length() > 1e-3f)
                    {
                        const float clampedDist = std::min(toGoal.Length(), 0.88f * armLen);
                        const JPH::Vec3 elbowPole
                            = (climbRight * (0.65f * latSign) - climbDir * 0.45f + JPH::Vec3::sAxisZ() * 0.30f)
                                  .NormalizedOr(climbRight * latSign);
                        target = RagdollCore::BraceHandTarget{
                            *shoulder + JPH::RVec3(toGoal.Normalized() * clampedDist), elbowPole };
                    }
                }
            }
            // The slope: the ground beside, a little uphill (at an edge:
            // a little back from it).
            if (!target && (slopeHand || mCrawling || edgeHand))
            {
                const float yaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
                const JPH::Vec3 right = facing.Cross(JPH::Vec3::sAxisZ());
                const JPH::Vec3 away = (slopeHand || mCrawling) ? -mSlopeDownhill : -mTeeterToward;
                const JPH::RVec3 from = *shoulder + JPH::RVec3(away * 12.0f + right * (side == 1 ? 14.0f : -14.0f));
                if (const auto ground = mSurfaceQuery(from, -JPH::Vec3::sAxisZ(), 160.0f))
                {
                    target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow, *hand,
                        ground->first, ground->second, geometry, profile);
                    // At an edge on flat ground the floor is out of a
                    // standing arm's reach: the hand reaches toward it
                    // as far as the arm goes.
                    const auto range = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
                    const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                    if (!target && edgeHand && range && unit)
                    {
                        const float arm = range->second * unit->Length();
                        const JPH::Vec3 toGround(ground->first - *shoulder);
                        if (toGround.Length() > 1e-3f)
                            target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow,
                                *hand, *shoulder + JPH::RVec3(toGround.Normalized() * (0.8f * arm)),
                                ground->second, geometry, profile);
                    }
                }
            }
            if (!target)
                return release();
            if (!request)
                request.emplace();
            if (!mSupportReaching[side] && !shove)
            {
                ++(person ? mPersonCatches : wall || ledge ? mWallCatches : mSupportReaches);
                Log(Debug::Info) << "RAGDOLL_SUPPORT_REACH actor=" << getPtr().getCellRef().getRefId()
                                 << " side=" << side << " wall=" << wall << " ledge=" << ledge << " person=" << person << " edge=" << edgeHand
                                 << " crawl=" << mCrawling
                                 << " slope=" << mSituation.mSlopeDegrees << invertedSlopeSourceTag();
            }
            mSupportReaching[side] = true;
            request->mBrace = true;
            request->mWeaponSupport = false;
            request->mHandRotation.reset();
            request->mReleasing = false;
            claimArm(*request, ArmOwner::Brace);
            request->mWorldTarget = target->mWorldTarget;
            request->mWorldBend = target->mWorldBend;
            // A shove is a quick, full thrust of the arms, not a careful
            // reach.
            request->mRequestedWeight = shove ? shoveWeight
                : hillScramble                ? std::max(profile.mBraceWeight, 0.92f * mHillClimbBlend)
                                              : profile.mBraceWeight;
            request->mBlendRate = profile.mBraceBlendRate * (shove ? 3.0f : (hillScramble ? 2.2f : 1.0f));
        };
        // One hand on a steep slope (the free one, the left first when
        // both are free); both while crawling or catching a wall.
        const bool rightFree = RagdollCore::balanceV3At(2)
            ? armUse(RagdollCore::ArmUse::SupportReach, 1, false) > 0.0f
            : !(mArmOwner[1] == ArmOwner::HandControl || mArmOwner[1] == ArmOwner::Guard
                || mArmOwner[1] == ArmOwner::Tip || mArmOwner[1] == ArmOwner::Support);
        const bool any = slopeHand || mCrawling || edgeHand || !tip.IsNearZero();
        reach(0, mLeftArmTarget, mLeftArm, any || shoving);
        reach(1, mRightArmTarget, mRightArm,
            shoving || (any && (mCrawling || !tip.IsNearZero() || !mSupportReaching[0] || !rightFree)));
    }

        auto PassiveRagdollEntry::mantleSettings() -> const MantleSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<MantleSettings>([] {
            MantleSettings v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_MANTLE"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f", &v.mLow, &v.mHigh, &v.mReach, &v.mPull, &v.mStand) >= 1
                    && v.mLow > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // PGC-03 E15, crawling down a drop (the mantle in reverse): sneaking
    // toward a drop of `low`-`high` units, the body crouches at the edge
    // with both hands on it (reach), is lowered over and down while the
    // hands hold the edge (lower), and stands at the bottom - instead of
    // stepping off. Walking or running off still drops. The player only.
    // OPENMW_RAGDOLL_CRAWL_DOWN = "low u, high u, reach s, lower s, stand s"
    // (unset = off).
        auto PassiveRagdollEntry::crawlDownSettings() -> const MantleSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<MantleSettings>([] {
            MantleSettings v;
            v.mLow = 50.0f;
            v.mHigh = 260.0f;
            v.mReach = 0.4f;
            v.mPull = 1.0f;
            v.mStand = 0.3f;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CRAWL_DOWN"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f", &v.mLow, &v.mHigh, &v.mReach, &v.mPull, &v.mStand) >= 1
                    && v.mLow > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::mantling() const -> bool
    { return mMantlePhase != MantlePhase::None; }

        void PassiveRagdollEntry::updateMantle(float dt, const RagdollCore::ActiveControllerProfile& profile)
    {
        const auto& ms = mantleSettings();
        const auto& cd = crawlDownSettings();
        // The player only for now (an NPC pushing into a crate or a
        // table would climb it).
        if (!(ms.mOn || cd.mOn) || !mPowered || !mSurfaceQuery || !mSituationKnown || !mPelvisBodyIndex
            || getPtr() != MWMechanics::getPlayer())
        {
            mMantlePhase = MantlePhase::None;
            return;
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        if (mMantlePhase == MantlePhase::None)
        {
            // Walking into the ledge's face is bracing (hands on it).
            const bool standing = mControllerOutput
                && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                    || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
            const float asked = mRawTargetHorizontalVelocity.Dot(facing);
            // Crawling down: sneaking toward a drop within reach ahead.
            const bool sneaking = getPtr().getClass().getCreatureStats(getPtr()).getStance(
                MWMechanics::CreatureStats::Stance_Sneak);
            if (cd.mOn && sneaking && standing && !mSituation.mAirborne && asked > 10.0f
                && mSituation.mGroundUnderBody)
            {
                const double ground = mSituation.mGroundHeight;
                std::optional<JPH::RVec3> top;
                std::optional<double> bottom;
                for (float d = 10.0f; d <= 45.0f; d += 5.0f)
                {
                    const JPH::RVec3 at(mSituationCom.GetX() + facing.GetX() * d,
                        mSituationCom.GetY() + facing.GetY() * d, ground + 30.0);
                    const auto hit = mSurfaceQuery(at, -JPH::Vec3::sAxisZ(), cd.mHigh + 60.0f);
                    if (!hit)
                    {
                        top.reset(); // deeper than a crawl: walking on drops as before
                        break;
                    }
                    const double z = hit->first.GetZ();
                    if (z < ground - cd.mLow)
                    {
                        bottom = z;
                        break;
                    }
                    if (std::abs(z - ground) < 10.0)
                        top = hit->first;
                }
                // The bottom where the capsule ends up (35 u past the edge),
                // not at the first probe past it: a bank there left it
                // ~65 u in the air, a ditch's far side inside the ground.
                if (top && bottom)
                {
                    const JPH::RVec3 past = *top + JPH::RVec3(facing * 35.0f);
                    const auto land = mSurfaceQuery(JPH::RVec3(past.GetX(), past.GetY(), ground + 30.0),
                        -JPH::Vec3::sAxisZ(), cd.mHigh + 60.0f);
                    if (land && land->second.GetZ() >= 0.7f && ground - land->first.GetZ() >= cd.mLow * 0.5)
                        bottom = land->first.GetZ();
                    else
                        bottom.reset();
                }
                if (top && bottom && ground - *bottom <= cd.mHigh)
                {
                    mMantlePhase = MantlePhase::Reach;
                    mMantleDown = true;
                    mMantleReachTime = cd.mReach;
                    mMantlePullTime = cd.mPull;
                    mMantleStandTime = cd.mStand;
                    mMantleTime = 0.0f;
                    mMantleEdge = *top;
                    mMantleTop = static_cast<float>(*bottom);
                    mMantleDirection = facing;
                    const auto& p = getPtr().getRefData().getPosition().pos;
                    mMantleStart = JPH::RVec3(p[0], p[1], p[2]);
                    ++mCrawlDowns;
                    Log(Debug::Info) << "RAGDOLL_CRAWL_DOWN begin actor=" << getPtr().getCellRef().getRefId()
                                     << " drop=" << (ground - *bottom);
                    return;
                }
            }
            if (!ms.mOn)
                return;
            // Pushing into something: asked forward, hardly moving.
            const float moving = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
            mMantlePush = standing && !mSituation.mAirborne && asked > 30.0f && moving < 40.0f
                ? mMantlePush + dt : 0.0f;
            if (mMantlePush < 0.2f || !mSituation.mGroundUnderBody)
                return;
            const double ground = mSituation.mGroundHeight;
            const JPH::RVec3 knee(mSituationCom.GetX(), mSituationCom.GetY(), ground + 20.0);
            const auto wall = mSurfaceQuery(knee, facing, 45.0f);
            if (!wall || std::abs(wall->second.GetZ()) > 0.4f)
                return;
            const JPH::RVec3 above = wall->first + JPH::RVec3(facing * 12.0f)
                + JPH::RVec3(0.0, 0.0, ground + ms.mHigh + 30.0 - wall->first.GetZ());
            const auto top = mSurfaceQuery(above, -JPH::Vec3::sAxisZ(), ms.mHigh + 40.0f);
            if (!top || top->second.GetZ() < 0.7f)
                return;
            const float height = static_cast<float>(top->first.GetZ() - ground);
            if (height < ms.mLow || height > ms.mHigh)
                return;
            // Room to stand on it: nothing within 100 units above.
            if (mSurfaceQuery(top->first + JPH::RVec3(0, 0, 4), JPH::Vec3::sAxisZ(), 100.0f))
                return;
            mMantlePhase = MantlePhase::Reach;
            mMantleDown = false;
            mMantleReachTime = ms.mReach;
            mMantlePullTime = ms.mPull;
            mMantleStandTime = ms.mStand;
            mMantleTime = 0.0f;
            mMantleEdge = top->first;
            mMantleTop = static_cast<float>(top->first.GetZ());
            mMantleDirection = facing;
            const auto& p = getPtr().getRefData().getPosition().pos;
            mMantleStart = JPH::RVec3(p[0], p[1], p[2]);
            ++mMantles;
            Log(Debug::Info) << "RAGDOLL_MANTLE begin actor=" << getPtr().getCellRef().getRefId()
                             << " height=" << height;
            return;
        }
        // A fall, a hit or a stagger ends it where the body is (kept, the
        // capsule rode on onto the ledge while the body lay below).
        {
            const auto mode = mControllerOutput ? mControllerOutput->mMode : RagdollCore::ActiveControllerMode::Standing;
            const bool upright = mode == RagdollCore::ActiveControllerMode::Standing
                || mode == RagdollCore::ActiveControllerMode::Bracing
                || mode == RagdollCore::ActiveControllerMode::Stumbling;
            if (!upright || mHitStun.active() || mStaggerPosture.active())
            {
                mMantlePhase = MantlePhase::None;
                mMantlePush = 0.0f;
                Log(Debug::Info) << (mMantleDown ? "RAGDOLL_CRAWL_DOWN abort actor=" : "RAGDOLL_MANTLE abort actor=")
                                 << getPtr().getCellRef().getRefId() << " hit=" << mHitStun.active()
                                 << " stagger=" << mStaggerPosture.active();
                for (auto* request : { &mLeftArmTarget, &mRightArmTarget })
                    if (*request && (*request)->mBrace)
                        (*request)->mReleasing = true;
                return;
            }
        }
        mMantleTime += dt;
        const float total = mMantleTime;
        if (mMantlePhase == MantlePhase::Reach && total >= mMantleReachTime)
            mMantlePhase = MantlePhase::Pull;
        if (mMantlePhase == MantlePhase::Pull && total >= mMantleReachTime + mMantlePullTime)
            mMantlePhase = MantlePhase::Stand;
        if (mMantlePhase == MantlePhase::Stand && total >= mMantleReachTime + mMantlePullTime + mMantleStandTime)
        {
            mMantlePhase = MantlePhase::None;
            mMantlePush = 0.0f;
            Log(Debug::Info) << (mMantleDown ? "RAGDOLL_CRAWL_DOWN end actor=" : "RAGDOLL_MANTLE end actor=")
                             << getPtr().getCellRef().getRefId();
            for (auto* request : { &mLeftArmTarget, &mRightArmTarget })
                if (*request && (*request)->mBrace)
                    (*request)->mReleasing = true;
            return;
        }
        // The hands on the top, either side of the line of travel (going
        // down, until the body is most of the way down).
        const float lowered = std::clamp((total - mMantleReachTime) / std::max(mMantlePullTime, 1e-3f), 0.0f, 1.0f);
        if (mMantlePhase != MantlePhase::Stand && !(mMantleDown && lowered > 0.75f))
        {
            const auto pelvisWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
            const JPH::Vec3 right = mMantleDirection.Cross(JPH::Vec3::sAxisZ());
            const auto hand = [&](std::optional<RagdollArmRequest>& request, const std::optional<RagdollArmChain>& arm,
                                  float side) {
                if (!arm || !pelvisWorld)
                    return;
                const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
                const auto elbow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mElbow);
                const auto handAt = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
                if (!shoulder || !elbow || !handAt)
                    return;
                const JPH::RVec3 point = mMantleEdge + JPH::RVec3(right * (side * 12.0f));
                const auto target = RagdollCore::calculateSurfaceBraceHandTarget(*pelvisWorld, *shoulder, *elbow,
                    *handAt, point, JPH::Vec3::sAxisZ(),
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
                request->mBlendRate = profile.mBraceBlendRate * 2.0f;
            };
            hand(mLeftArmTarget, mLeftArm, -1.0f);
            hand(mRightArmTarget, mRightArm, 1.0f);
        }
        // While pulled up the body rides the capsule (no weight through
        // the feet) and the legs tuck.
        if (mMantlePhase == MantlePhase::Pull)
            mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.1f);
    }

    // Where the capsule is during the pull: up first, then over the top.
        auto PassiveRagdollEntry::mantleCapsule() const -> std::optional<JPH::RVec3>
    {
        if (mMantlePhase != MantlePhase::Pull && mMantlePhase != MantlePhase::Stand)
            return std::nullopt;
        const float u = std::clamp((mMantleTime - mMantleReachTime) / std::max(mMantlePullTime, 1e-3f), 0.0f, 1.0f);
        const auto smooth = [](float t) { return t * t * (3.0f - 2.0f * t); };
        if (mMantleDown)
        {
            // Over the edge first (the capsule clear of it), then down.
            const JPH::RVec3 past = JPH::RVec3(mMantleEdge.GetX(), mMantleEdge.GetY(), mMantleStart.GetZ())
                + JPH::RVec3(mMantleDirection * 35.0f);
            const float over = mMantlePhase == MantlePhase::Stand ? 1.0f : smooth(std::clamp(u / 0.45f, 0.0f, 1.0f));
            const float down
                = mMantlePhase == MantlePhase::Stand ? 1.0f : smooth(std::clamp((u - 0.45f) / 0.55f, 0.0f, 1.0f));
            JPH::RVec3 at = mMantleStart + (past - mMantleStart) * static_cast<double>(over);
            at.SetZ(mMantleStart.GetZ() + (mMantleTop + 1.0 - mMantleStart.GetZ()) * static_cast<double>(down));
            return at;
        }
        const float up = std::clamp(u / 0.6f, 0.0f, 1.0f);
        const float over = std::clamp((u - 0.4f) / 0.6f, 0.0f, 1.0f);
        const JPH::RVec3 onTop(mMantleEdge.GetX(), mMantleEdge.GetY(), mMantleTop + 1.0f);
        const JPH::RVec3 landed = onTop + JPH::RVec3(mMantleDirection * 30.0f);
        const double z = mMantleStart.GetZ() + (mMantleTop + 1.0 - mMantleStart.GetZ()) * (up * up * (3.0f - 2.0f * up));
        JPH::RVec3 at = mMantleStart + (landed - mMantleStart) * static_cast<double>(over * over * (3.0f - 2.0f * over));
        at.SetZ(std::max(z, at.GetZ()));
        if (mMantlePhase == MantlePhase::Stand)
            at = landed;
        return at;
    }

        auto PassiveRagdollEntry::wallRunning() const -> bool
    { return mWallRunActive; }

        auto PassiveRagdollEntry::wallRunCapsule() const -> std::optional<JPH::RVec3>
    {
        return mWallRunActive ? std::optional<JPH::RVec3>(mWallRunPos) : std::nullopt;
    }

        void PassiveRagdollEntry::updateWallRun(float dt)
    {
        if (mWallRunCooldown > 0.0f)
            mWallRunCooldown = std::max(0.0f, mWallRunCooldown - dt);
        if (!mPowered || !mRagdoll || !mSurfaceQuery || getPtr().isEmpty() || getPtr() != MWMechanics::getPlayer())
            return;
        const float mastery = parkourWallMastery();
        if (!(mastery > 0.0f))
        {
            mWallRunActive = false;
            return;
        }
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool grounded = world->isOnGround(getPtr());
        const bool invalidState = grounded || world->isSwimming(getPtr()) || world->isFlying(getPtr())
            || mantling() || rollOwnsBody() || mSoftRootToppled;
        if (mWallRunActive)
        {
            mWallRunTime += dt;
            // Check if the player triggered a wall-kick jump mid-run.
            if (mJumpLaunch.has_value())
            {
                const JPH::Vec3 kickVel = mWallRunNormal * (240.0f + 80.0f * mastery)
                    + mWallRunTangent * (mWallRunSpeed * 0.65f)
                    + JPH::Vec3(0.0f, 0.0f, 340.0f + 90.0f * mastery);
                mRagdoll->addLinearVelocity(kickVel);
                mWallRunActive = false;
                mWallRunCooldown = 0.28f;
                mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.35f);
                mJumpAirborne = true;
                Log(Debug::Info) << "RAGDOLL_WALL_RUN end actor=player reason=kick t=" << mWallRunTime;
                return;
            }
            const JPH::RVec3 probeFrom = mWallRunPos + JPH::RVec3(0.0, 0.0, 48.0);
            const auto hit = mSurfaceQuery(probeFrom, -mWallRunNormal, 42.0f);
            const bool wallHeld = hit && RagdollCore::isVerticalBraceSurface(hit->second);
            if (invalidState || !wallHeld || mWallRunTime >= mWallRunMaxTime)
            {
                mWallRunActive = false;
                mWallRunCooldown = 0.45f;
                Log(Debug::Info) << "RAGDOLL_WALL_RUN end actor=player reason="
                                 << (invalidState ? "grounded" : !wallHeld ? "wall_end" : "timeout")
                                 << " t=" << mWallRunTime;
                return;
            }
            mWallRunNormal = JPH::Vec3(hit->second.GetX(), hit->second.GetY(), 0.0f).NormalizedOr(mWallRunNormal);
            const float u = std::clamp(mWallRunTime / std::max(mWallRunMaxTime, 0.1f), 0.0f, 1.0f);
            const float vz = (1.0f - u) * (75.0f + 35.0f * mastery) - u * 45.0f;
            const JPH::RVec3 wallOffset = hit->first + JPH::RVec3(mWallRunNormal * 26.0f);
            mWallRunPos.SetX(wallOffset.GetX() + static_cast<double>(mWallRunTangent.GetX() * mWallRunSpeed * dt));
            mWallRunPos.SetY(wallOffset.GetY() + static_cast<double>(mWallRunTangent.GetY() * mWallRunSpeed * dt));
            mWallRunPos.SetZ(mWallRunPos.GetZ() + static_cast<double>(vz * dt));
            mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.15f);
            mJumpAirborne = true;
            return;
        }
        if (invalidState || !mJumpAirborne || mWallRunCooldown > 0.0f)
            return;
        const JPH::Vec3 velH(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
        const float speedH = velH.Length();
        if (speedH < 165.0f)
            return;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
        const auto& pos = getPtr().getRefData().getPosition().pos;
        const JPH::RVec3 chest(pos[0], pos[1], pos[2] + 48.0);
        for (const int side : { -1, 1 })
        {
            const JPH::Vec3 probeDir = right * static_cast<float>(side);
            const auto hit = mSurfaceQuery(chest, probeDir, 38.0f);
            if (!hit || !RagdollCore::isVerticalBraceSurface(hit->second))
                continue;
            const JPH::Vec3 n = JPH::Vec3(hit->second.GetX(), hit->second.GetY(), 0.0f).NormalizedOr(-probeDir);
            const float intoWall = std::abs(velH.Dot(n));
            if (intoWall > 0.55f * speedH)
                continue;
            JPH::Vec3 tangent = velH - n * velH.Dot(n);
            const float tSpeed = tangent.Length();
            if (tSpeed < 135.0f)
                continue;
            tangent /= tSpeed;
            mWallRunActive = true;
            mWallRunSide = side;
            mWallRunTime = 0.0f;
            mWallRunMaxTime = 1.05f + 0.55f * mastery;
            mWallRunSpeed = std::max(tSpeed, 270.0f + 50.0f * mastery);
            mWallRunNormal = n;
            mWallRunTangent = tangent;
            mWallRunPos = JPH::RVec3(pos[0], pos[1], pos[2]);
            mSoftRootJumpWindow = std::max(mSoftRootJumpWindow, 0.2f);
            Log(Debug::Info) << "RAGDOLL_WALL_RUN begin actor=player side=" << side
                             << " speed=" << mWallRunSpeed << " mastery=" << mastery
                             << " max_t=" << mWallRunMaxTime;
            return;
        }
    }


        auto PassiveRagdollEntry::projectRecoveryReference() -> std::optional<float>
    {
        if (!RagdollCore::tuningText("OPENMW_RAGDOLL_PROJECT_RECOVERY_REFERENCE") || !mMotorTargetCaptured
            || !mPelvisBodyIndex || !mLeftLeg || !mRightLeg) return std::nullopt;
        const auto leg = [&](const RagdollLegChain& chain) {
            RagdollCore::LegJointLimits result{ chain.mHip, chain.mKnee, chain.mFoot,
                mRagdoll->getHingeLegGeometry(chain.mHip, chain.mKnee, chain.mFoot) };
            result.mHipGeometry = mRagdoll->getSwingTwistJointGeometry(chain.mHip);
            result.mAnkleGeometry = mRagdoll->getSwingTwistJointGeometry(chain.mFoot);
            return result;
        };
        mRecoveryReferencePose = RagdollCore::projectLegPosture(mMotorTargetPose.mBodyTransforms,
            *mPelvisBodyIndex, leg(*mLeftLeg), leg(*mRightLeg));
        if (!mRecoveryReferencePose) return std::nullopt;
        // Collision-shape bounds remain available when a foot unloads,
        // and include the torso/hands/knees even before they make contact.
        // This only bounds clearance over a horizontal floor; it does not
        // make the projected pose a supported or self-collision-free path.
        const auto floorHeight = mRagdoll->getPoseFloorHeight(*mRecoveryReferencePose, *mPelvisBodyIndex);
        if (!floorHeight || *floorHeight <= 0) return std::nullopt;
        const float height = *floorHeight;
        static unsigned samples = 0;
        if (samples++ < 600)
            Log(Debug::Info) << "RAGDOLL_RECOVERY_REFERENCE height=" << height
                << " standing_height=" << mPelvisHeightOutput.mTargetHeight.value_or(-1)
                << " mode=" << controllerModeName(mControllerOutput->mMode);
        return height;
    }

    // JUMP_POSE (user B17, 11-03: "we just need better jump animations";
    // the even tuck folded both shins back under straight thighs, a
    // kneeling doll in the air): the tuck folds at the hips instead -
    // each foot goes toward a point `fwd` of the leg in front of its hip
    // and `drop` of it below (knees up and forward, as ACRO-01's roll
    // tuck). A jump that travels forward (60 u/s or more, within 60 deg
    // of the facing) leaps: the leg whose foot was ahead goes `lead` of
    // the leg further along the travel, the other stays long behind,
    // `trail` of the leg back and nearly straight. Both fade with the
    // tuck (the fall, the landing reach), so the feet come under the body
    // to land. OPENMW_RAGDOLL_JUMP_POSE = "fwd, drop, lead, trail"
    // (unset = off: the old tuck).
        auto PassiveRagdollEntry::jumpPoseSettings() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 0.0f, 0.0f, 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_JUMP_POSE"))
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            return v;
        });
        return value_tuned.get();
    }

    // PGC-03 C8, the legs reach for the ground: in the last `window`
    // seconds before the situation's predicted touchdown the jump tuck
    // lets go (it otherwise only fades with the fall speed, so a low jump
    // landed on tucked legs) and the feet reach ahead along the travel
    // by up to `forward` leg lengths, to land in front of the body.
    // OPENMW_RAGDOLL_LANDING_REACH = "window s, forward" (unset = off).
        auto PassiveRagdollEntry::landingReachSettings() -> const std::array<float, 2>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> v{ 0.0f, 0.15f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LANDING_REACH"))
                std::sscanf(text, "%f,%f", &v[0], &v[1]);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // A jump or a real drop, not a step off a bump. The situation reads
    // airborne whenever no foot touches and the lowest is 6 u up or the
    // capsule left the ground: on rough ground (the dungeon, user 10-29:
    // "very hard to stay in a combat stance ... sudden slow downs") that
    // was true for moments all the time - the player's landing reach fired
    // 607 times in 7.7 min at touchdown speeds of 112-121 u/s, letting the
    // stance go, and the capsule followed the body after 0.1 s of it (the
    // slowdowns). A real drop: a jump, or 0.15 s up with a touchdown of
    // 200 u/s or more (a 32 u fall; a 40 u ledge lands at 224).
    // 260 u/s since 10-30 (a 54 u fall): the 10-30 play still reached for
    // landings 114 times in 10.7 min, 92 of them no jump - running flights
    // and bumps touching down at 200-225 u/s (median 223), the user's "legs
    // go crazy" and "steps ... suddenly overshoot". The air time stays
    // 0.15 s: at 0.25 s running off LEDGE-01's 120 u ledge fell 3 of 6
    // (0.15 s: 0 of 3, build 88 0 of 4).
    // OPENMW_RAGDOLL_REAL_DROP = "air s, touchdown u/s" (0,0 = the old
    // reading).
        auto PassiveRagdollEntry::inRealDrop() const -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.15f, 260.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REAL_DROP"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        const auto& rd = value_tuned.get();
        if (!mSituationKnown || !mSituation.mAirborne)
            return false;
        if (!getPtr().isEmpty())
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            if (world && (world->isFlying(getPtr()) || world->isSwimming(getPtr())))
                return false;
        }
        if (isPhysicalSwimming() || mSwimBlend > 0.05f)
            return false;
        if (hasSlowFall() && -mSituationVelocity.GetZ() < 280.0f)
            return false;
        // Downhill sprinting has large negative Vz parallel to the slope even 8-15 u
        // off the ground; require actual foot clearance (>= 22 u) when not jumping so
        // LandingReach / JumpArms never pulse on uneven downhill runs.
        const float lowestFootClearance = std::min(
            mSituation.mFeet[0].mGround ? mSituation.mFeet[0].mClearance : 1000.0f,
            mSituation.mFeet[1].mGround ? mSituation.mFeet[1].mClearance : 1000.0f);
        const float askedHorizSpeed
            = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
        const float minDropClearance = 22.0f + std::clamp((askedHorizSpeed - 260.0f) * 0.08f, 0.0f, 26.0f);
        return mJumpAirborne
            || (mSituation.mAirTime >= rd[0] && mSituation.mTouchdownSpeed >= rd[1]
                && lowestFootClearance >= minDropClearance);
    }

        auto PassiveRagdollEntry::landingReachNow() const -> float
    {
        const auto& lr = landingReachSettings();
        if (!(lr[0] > 0.0f) || !inRealDrop() || mSituation.mTimeToTouchdown < 0.0f
            || mSituation.mTimeToTouchdown >= lr[0] || mSituation.mTouchdownSpeed < 180.0f)
            return 0.0f;
        return 1.0f - mSituation.mTimeToTouchdown / lr[0];
    }

        void PassiveRagdollEntry::applyLandingReach(RagdollCore::RagdollPose& drive)
    {
        const float w = landingReachNow();
        if (w > 0.0f && !mLandingReaching)
        {
            ++mLandingReaches;
            Log(Debug::Info) << "RAGDOLL_LANDING_REACH actor=" << getPtr().getCellRef().getRefId()
                             << " touchdown_in=" << mSituation.mTimeToTouchdown
                             << " speed=" << mSituation.mTouchdownSpeed;
        }
        mLandingReaching = w > 0.0f;
        if (!(w > 0.0f) || !mRagdoll || !mLeftLeg || !mRightLeg || getPtr().isEmpty())
            return;
        const JPH::Vec3 flat(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
        const float speed = flat.Length();
        if (speed < 20.0f)
            return; // straight down: the legs are already under the body
        const auto forward = mRagdoll->getModelVector(flat / speed);
        if (!forward || forward->IsNearZero())
            return;
        const float share = std::min(1.0f, speed / 300.0f) * landingReachSettings()[1] * w;
        for (const RagdollLegChain* leg : { &*mLeftLeg, &*mRightLeg })
        {
            if (std::max({ leg->mHip, leg->mKnee, leg->mFoot }) >= drive.mBodyTransforms.size())
                continue;
            const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
            if (!geometry)
                continue;
            const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg->mHip;
            input.mKneeBodyIndex = leg->mKnee;
            input.mFootBodyIndex = leg->mFoot;
            input.mTargetFootPosition = drive.mBodyTransforms[leg->mFoot].mTranslation
                + forward->Normalized() * (share * reach);
            input.mPreferredBendDirection = forward->Normalized();
            input.mHingeGeometry = geometry;
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
        }
    }

        void PassiveRagdollEntry::applyJumpTuck(RagdollCore::RagdollPose& drive, float dt)
    {
        static const auto tuck_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_JUMP_TUCK", 0.3f); });
        static const auto& tuck = tuck_tuned.get();
        // Crawling down the feet stay down (the capsule over the drop
        // reads airborne, and the jump window is open).
        const bool rolling = mRollTuck > 0.0f;
        if (!rolling)
            mRollTrackApplied = false;
        const bool airborne = rolling
            || (!(mantling() && mMantleDown)
                && ((mJumpAirborne && mSoftRootJumpWindow > 0.0f) || (mMantlePhase == MantlePhase::Pull && !mMantleDown)));
        static const auto entryTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_LUNGE_TRACE") != nullptr; });
        static const auto& entryTrace = entryTrace_tuned.get();
        if (entryTrace && (mSoftRootJumpWindow > 0.0f || mJumpAirborne))
            Log(Debug::Info) << "RAGDOLL_TUCK_ENTRY airborne=" << mJumpAirborne << " window=" << mSoftRootJumpWindow;
        const float prevJumpAirTime = mJumpAirTime;
        mJumpAirTime = airborne ? mJumpAirTime + dt : 0.0f;
        if (!airborne)
        {
            if (mJumpTakeoffCaptured && !rolling && prevJumpAirTime >= 0.28f && mJumpPeakAirSpeed > 260.0f)
            {
                const float hSpd = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
                const char* landName = (mJumpPeakAirSpeed > 410.0f || hSpd < 160.0f) ? "landhard" : "leapland";
                if (const auto* track = motionTrackLibrary().find(landName))
                {
                    mLandTrack = track;
                    mLandTrackElapsed = 0.0f;
                    mLandTrackDuration = std::clamp(track->mDuration * 0.60f, 0.32f, 0.55f);
                }
            }
            mJumpPeakAirSpeed = 0.0f;
            mJumpTrack = nullptr;
            mJumpTrackTime = 0.0f;
            mJumpTrackIsFlip = false;
            mJumpSinceLastLand += std::max(0.0f, dt);
            if (mJumpTakeoffCaptured)
            {
                if (mJumpLeadLeg >= 0)
                    mLastJumpLeadLeg = mJumpLeadLeg;
                mJumpSinceLastLand = 0.0f;
                mJumpTakeoffCaptured = false;
                mJumpSingleLegTakeoff = false;
            }
            mJumpLeadLeg = -1;
            mLedgeDropCombat = false;
        }
        else if (!rolling)
        {
            mJumpPeakAirSpeed = std::max(mJumpPeakAirSpeed, std::abs(mKinematicRootActualVerticalVelocity));
        }
        if (!(tuck > 0.0f) || !airborne || !mRagdoll || !mLeftLeg || !mRightLeg || getPtr().isEmpty())
            return;
        // Gate pre-landing leg reach primarily on actual predicted time-to-touchdown
        // (landingReachNow) with a fallback only on steep high-speed descents, so
        // jumps stay in an alive athletic bound through their arc instead of
        // straightening into dangling mannequin legs right after apex.
        const auto smooth01 = [](float x) {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        };
        const float airIn = smooth01(mJumpAirTime / 0.10f);
        const float fastDescent = std::clamp((-mKinematicRootActualVerticalVelocity - 380.0f) / 320.0f, 0.0f, 0.65f);
        const float reachNow = landingReachNow();
        const float braceBlend = rolling ? 0.0f : std::clamp(std::max(fastDescent, reachNow), 0.0f, 1.0f);
        // COMBAT_GROUNDING: a fighting NPC's ledge drop (not a commanded
        // jump) takes the pose by how long it has been falling - none at
        // the ledge time, full at twice it.
        const float dropScale = mLedgeDropCombat && !(mJumpCommanded > 0.0f)
            ? RagdollCore::ledgeDropPoseScale(
                  combatGroundingSettings().mLedgeTime + mJumpAirTime, combatGroundingSettings())
            : 1.0f;
        const float leapWeight = rolling ? mRollTuck : airIn * (1.0f - braceBlend) * dropScale;
        const float braceWeight = rolling ? 0.0f : airIn * braceBlend * dropScale;
        const float weight = rolling ? mRollTuck : std::max(leapWeight, braceWeight);
        const auto& acro = acroRollSettings();
        const bool acroTuck = rolling && mRollSkill >= 0.0f && acro.mTuckMode > 0.0f;
        const float share = rolling ? std::max(tuck, 0.55f) : tuck;
        const float tuckDrop = acro.mTuckLow + (acro.mTuckHigh - acro.mTuckLow) * std::max(0.0f, mRollSkill);
        static const auto tuckTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_LUNGE_TRACE") != nullptr; });
        static const auto& tuckTrace = tuckTrace_tuned.get();
        if (tuckTrace)
            Log(Debug::Info) << "RAGDOLL_TUCK air=" << mJumpAirTime << " vz=" << mKinematicRootActualVerticalVelocity
                             << " weight=" << weight << " brace=" << braceWeight;
        if (!(weight > 0.01f))
            return;
        // Real Kimodo RP-v1.2 MotionTrack playback during rolls: progress-indexed
        // by measured pelvis roll angle (phaseForProgress(theta / 2pi)) with
        // armed-hand channel masking and world-latched floor hand contacts.
        if (rolling && rollOwnsBody())
        {
            const auto& lib = motionTrackLibrary();
            const float entryYaw = mRollTrackApplied ? mRollEntryYaw : getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 headingFwd(std::sin(entryYaw), std::cos(entryYaw), 0.0f);
            const std::string_view preferred = RagdollCore::selectCombatRollTrackName(
                mRollStyle, mRollUkemi, mRollTravel, headingFwd);
            const RagdollCore::MotionTrack* track = lib.find(preferred);
            if (!track)
            {
                switch (mRollStyle)
                {
                    case RagdollCore::RollStyle::ForwardCombat:
                        track = lib.find("rollcombat");
                        break;
                    case RagdollCore::RollStyle::ForwardRun:
                        track = lib.find("rollrunfast");
                        if (!track) track = lib.find("rollfwd");
                        break;
                    case RagdollCore::RollStyle::ForwardDrop:
                        track = lib.find("rolldrop2");
                        if (!track) track = lib.find("rollfwd");
                        break;
                    case RagdollCore::RollStyle::Left:
                        track = lib.find("rollleftcombat");
                        if (!track) track = lib.find("rollleft");
                        break;
                    case RagdollCore::RollStyle::Right:
                        track = lib.find("rollrightcombat");
                        if (!track) track = lib.find("rollright");
                        break;
                    case RagdollCore::RollStyle::Backward:
                        track = lib.find("rollback");
                        break;
                }
            }
            if (!track)
                track = lib.find("rollcombat");
            if (const RagdollCore::MotionTrackRig* rig = track ? ensureMotionTrackRig() : nullptr)
            {
                if (!mRollTrackApplied)
                {
                    mRollTrackPlayer.start(track);
                    mRollEntryYaw = entryYaw;
                }
                constexpr float twoPi = 6.283185307f;
                const float measured = std::clamp(mRollTheta / twoPi, 0.0f, 1.0f);
                const auto step = mRollTrackPlayer.step({ dt, measured, true, mRollTrackRateScale });
                RagdollCore::MotionTrackSample sample = track->sample(step.mS);
                if (mRollLowSide)
                    RagdollCore::tuckRollLegsSample(sample,
                        mRollPhase == RollPhase::Rise ? 0.0f : 1.0f - smooth01((mRollTheta - 4.2f) / 0.8f));
                // Free hands follow the roll track at 1.0 and plant on the ground;
                // armed/shield hands stay tucked cleanly across the front of the chest
                // throughout Absorb, Roll, and face-down early Rise (never floor-planted
                // and never wrenched behind the back by unarmed rollback clips), then
                // yield cleanly back to WheelPlanner once upright on Rise.
                const bool tuckedPhase = rollHoldsWeaponArms();
                const bool twoHandedRoll = armWeaponInHand(1) && mWeapon
                    && (mWeapon->mTwoHanded || halfSwordGrip() || mMurder.has_value());
                const bool tuckRight = tuckedPhase && armWeaponInHand(1);
                const bool tuckLeft = tuckedPhase && (armShieldOn(0) || twoHandedRoll);
                if (tuckLeft || tuckRight)
                    RagdollCore::tuckRollArmedSample(sample, tuckLeft, tuckRight, twoHandedRoll, armShieldOn(0));
                const auto armRollWeight = [&](std::size_t side) {
                    if (rollArmBusy(side))
                        return 0.0f;
                    if (armHoldsRollProtectedItem(side))
                        return tuckedPhase ? 0.90f : 0.0f;
                    return 1.0f;
                };
                const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                    1.0f,
                    1.0f,
                    armRollWeight(0),
                    armRollWeight(1),
                    1.0f,
                };
                if (RagdollCore::applyMotionTrackToPose(drive, *rig, sample, mask, weight))
                {
                    mRollTrackApplied = true;
                    float legReachWorld = 60.0f;
                    if (const auto lg = mRagdoll->getHingeLegGeometry(mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot))
                    {
                        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                        const float sc = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
                        legReachWorld = (lg->mUpperOffset.Length() + lg->mLowerOffset.Length()) * sc;
                    }
                    applyTrackHandContacts(drive, sample, headingFwd, legReachWorld, weight);
                    return;
                }
            }
        }
        // Airborne-sliced Kimodo jump & flip playback for ALL jumps (skipping grounded
        // wind-up/recovery frames in each clip so the body immediately enters an athletic
        // airborne pose at takeoff, scales cleanly to ballistic airtime, and fades out
        // before landingReachNow() so jumps and flips always land upright on both feet).
        if (!rolling && !mantling() && !mWallRunActive && !kicking() && !(mAerialWeight > 0.05f) && !mDying)
        {
            if (!mJumpTrack && mJumpAirTime <= 0.12f && mKinematicRootActualVerticalVelocity > 120.0f)
            {
                const float vz = mKinematicRootActualVerticalVelocity;
                const float estAirTime = 2.0f * vz / 686.7f;
                float acrobatics = 30.0f;
                if (const MWWorld::Ptr actorPtr = getPtr(); !actorPtr.isEmpty() && actorPtr.getClass().isActor())
                    acrobatics = actorPtr.getClass().isNpc()
                        ? actorPtr.getClass().getSkill(actorPtr, ESM::Skill::Acrobatics)
                        : actorPtr.getClass().getCreatureStats(actorPtr).getAttribute(ESM::Attribute::Agility).getModified();
                const float jYaw = getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 jFwd(std::sin(jYaw), std::cos(jYaw), 0.0f);
                const JPH::Vec3 jRight(std::cos(jYaw), -std::sin(jYaw), 0.0f);
                const JPH::Vec3 jVel(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
                const float horizSpd = jVel.Length();
                const float fwdSpd = jVel.Dot(jFwd);
                const float sideSpd = jVel.Dot(jRight);
                const bool armed = armWeaponInHand(0) || armWeaponInHand(1) || armShieldOn(0);
                const char* jumpName = "highjump";
                bool isFlip = false;
                const float backflipFrom
                    = getPtr() == MWMechanics::getPlayer() ? 65.0f : RagdollCore::sNpcRollAcrobatics;
                if (!armed && acrobatics >= backflipFrom && estAirTime >= 0.75f && fwdSpd < -60.0f)
                {
                    jumpName = "backflip";
                    isFlip = true;
                }
                else if (!armed && acrobatics >= RagdollCore::sNpcRollAcrobatics && estAirTime >= 0.75f
                    && std::abs(sideSpd) > 100.0f && std::abs(fwdSpd) < 120.0f)
                {
                    jumpName = "sideflip";
                    isFlip = true;
                }
                else if (horizSpd > 110.0f)
                    jumpName = "highjumprun";
                if (const auto* track = motionTrackLibrary().find(jumpName))
                {
                    mJumpTrack = track;
                    mJumpTrackTime = 0.0f;
                    mJumpTrackIsFlip = isFlip;
                    mJumpTrackSpan = isFlip
                        ? std::clamp(estAirTime * 0.78f, 0.50f, 1.05f)
                        : std::clamp(estAirTime * 0.88f, 0.45f, 1.25f);
                    mJumpTakeoffCaptured = true;
                }
            }
            if (mJumpTrack)
            {
                mJumpTrackTime += std::max(0.0f, dt);
                // Measured airborne phase windows [s0, s1] in each Kimodo track
                // (omits grounded pre-jump crouch and post-landing stand frames).
                float s0 = 0.270f, s1 = 0.465f; // highjump
                if (mJumpTrack->mName == "highjumprun")
                {
                    s0 = 0.505f;
                    s1 = 0.705f;
                }
                else if (mJumpTrack->mName == "backflip")
                {
                    s0 = 0.285f;
                    s1 = 0.520f;
                }
                else if (mJumpTrack->mName == "sideflip")
                {
                    s0 = 0.345f;
                    s1 = 0.575f;
                }
                const float u = std::clamp(mJumpTrackTime / std::max(0.30f, mJumpTrackSpan), 0.0f, 1.0f);
                const float s = s0 + (s1 - s0) * u;
                const float trackFadeIn = smooth01(mJumpTrackTime / 0.07f);
                const float preTouchdownFade = 1.0f - reachNow;
                const float endFade = 1.0f - smooth01((u - 0.88f) / 0.12f);
                const float jw = trackFadeIn * preTouchdownFade * endFade * dropScale;
                if (jw > 0.02f)
                {
                    if (const auto* rig = ensureMotionTrackRig())
                    {
                        const bool isFirstPersonPlayer = getPtr() == MWMechanics::getPlayer()
                            && MWBase::Environment::get().getWorld()->isFirstPerson();
                        const float freeArmW = isFirstPersonPlayer ? 0.0f : 1.0f;
                        const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                            0.92f,
                            0.92f,
                            (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : freeArmW,
                            (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : freeArmW,
                            0.88f,
                        };
                        if (RagdollCore::applyMotionTrackToPose(drive, *rig, mJumpTrack->sample(s), mask, jw)
                            && jw > 0.25f)
                            return;
                    }
                }
            }
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        auto forward = mRagdoll->getModelVector(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
        auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (rolling && mRollModelUp && mRollModelForward)
        {
            up = mRollModelUp;
            forward = mRollModelForward;
        }
        if (!forward || !up || forward->IsNearZero() || up->IsNearZero())
            return;
        const JPH::Vec3 fwdDir = forward->Normalized();
        const JPH::Vec3 upDir = up->Normalized();
        const JPH::Vec3 rightDir = fwdDir.Cross(upDir).NormalizedOr(JPH::Vec3::sAxisX());
        const auto& pose = jumpPoseSettings();
        const bool hipFold = !rolling && pose[1] > 0.0f;
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };

        JPH::Vec3 moveDir = fwdDir;
        if (hipFold)
        {
            const JPH::Vec3 flatSit(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
            const JPH::Vec3 flatKin(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f);
            const JPH::Vec3 flatBest = flatKin.LengthSq() > flatSit.LengthSq() ? flatKin : flatSit;
            const float speed = flatBest.Length();
            if (speed >= 35.0f)
            {
                if (const auto way = mRagdoll->getModelVector(flatBest / speed); way && !way->IsNearZero())
                    moveDir = way->Normalized();
            }

            // Latch actual physical foot placement & Footfall stance/swing roles on frame 1:
            // - Moving jump: push off the single planted/rear stance leg (extending down & back)
            //   while driving the swinging/front lead knee up & forward into a split-stride bound.
            // - Standing jump: push off both legs while preserving any bladed stance offset.
            if (!mJumpTakeoffCaptured)
            {
                const auto& srcPose = mCurrentPhysicsPoseCaptured ? mCurrentPhysicsPose : drive;
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const RagdollLegChain* leg = legs[side];
                    if (std::max({ leg->mHip, leg->mKnee, leg->mFoot }) < srcPose.mBodyTransforms.size())
                    {
                        const auto geom = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
                        const float r = geom ? std::max(1.0f, geom->mUpperOffset.Length() + geom->mLowerOffset.Length()) : 70.0f;
                        mJumpStartFootFromHip[side]
                            = (srcPose.mBodyTransforms[leg->mFoot].mTranslation - srcPose.mBodyTransforms[leg->mHip].mTranslation)
                            / r;
                        mJumpStanceFwd[side] = std::clamp(mJumpStartFootFromHip[side].Dot(fwdDir), -0.22f, 0.22f);
                    }
                }
                const bool leftSwing = mLastGroundedSwinging[0];
                const bool rightSwing = mLastGroundedSwinging[1];
                const bool leftPin = mLastGroundedPinned[0];
                const bool rightPin = mLastGroundedPinned[1];
                mJumpSingleLegTakeoff = speed >= 45.0f || (leftSwing != rightSwing);
                if (mJumpSingleLegTakeoff)
                {
                    if (mJumpSinceLastLand < 0.35f && mLastJumpLeadLeg >= 0)
                        mJumpLeadLeg = 1 - mLastJumpLeadLeg;
                    else if (leftSwing != rightSwing)
                        mJumpLeadLeg = rightSwing ? 1 : 0;
                    else if (leftPin != rightPin)
                        mJumpLeadLeg = leftPin ? 1 : 0;
                    else
                        mJumpLeadLeg = mJumpStartFootFromHip[1].Dot(moveDir) >= mJumpStartFootFromHip[0].Dot(moveDir)
                            ? 1
                            : 0;
                }
                else
                {
                    mJumpLeadLeg = mJumpStanceFwd[1] >= mJumpStanceFwd[0] ? 1 : 0;
                }
                mJumpTakeoffCaptured = true;
            }
        }

        // Push-off extension holds through the first ~0.12 s, then folds into flight tuck.
        const float pushPhase = 1.0f - smooth01((mJumpAirTime - 0.025f) / 0.125f);
        const float standPushPhase = 1.0f - smooth01((mJumpAirTime - 0.015f) / 0.085f);
        const float longFlight = smooth01((mJumpAirTime - 0.35f) / 0.55f);

        for (std::size_t side = 0; side < legs.size(); ++side)
        {
            const RagdollLegChain* leg = legs[side];
            if (std::max({ leg->mHip, leg->mKnee, leg->mFoot }) >= drive.mBodyTransforms.size())
                continue;
            const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
            if (!geometry)
                continue;
            const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
            const float latSign = side == 0 ? -1.0f : 1.0f;
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg->mHip;
            input.mKneeBodyIndex = leg->mKnee;
            input.mFootBodyIndex = leg->mFoot;
            const JPH::Vec3 foot = drive.mBodyTransforms[leg->mFoot].mTranslation;
            if (hipFold)
            {
                const JPH::Vec3 hip = drive.mBodyTransforms[leg->mHip].mTranslation;
                const bool isLead = static_cast<int>(side) == (mJumpLeadLeg >= 0 ? mJumpLeadLeg : 1);
                const JPH::Vec3 startPt = hip + mJumpStartFootFromHip[side] * reach;

                JPH::Vec3 flightPt;
                JPH::Vec3 landPt;
                if (mJumpSingleLegTakeoff)
                {
                    if (isLead)
                    {
                        // Swinging/front lead leg drives knee up & forward into hurdle bound,
                        // then reaches forward & down first to catch the next stride on landing.
                        const JPH::Vec3 leadDrive = hip + moveDir * ((pose[0] + 0.10f) * reach)
                            - upDir * ((pose[1] - 0.02f) * reach) + rightDir * (latSign * 0.08f * reach);
                        flightPt = startPt + (leadDrive - startPt) * smooth01(mJumpAirTime / 0.11f);
                        landPt = hip + moveDir * (0.26f * reach) - upDir * (0.76f * reach)
                            + rightDir * (latSign * 0.08f * reach);
                    }
                    else
                    {
                        // Planted push-off leg extends down & back against the ground at takeoff,
                        // then folds its heel up behind the hip in flight before coming under CoM.
                        const JPH::Vec3 pushExt = hip - moveDir * (0.26f * reach) - upDir * (0.90f * reach)
                            + rightDir * (latSign * 0.08f * reach);
                        const float trailBack = std::max(0.10f, 0.24f - 0.12f * longFlight);
                        const JPH::Vec3 trailTuck = hip - moveDir * (trailBack * reach) - upDir * (0.58f * reach)
                            + rightDir * (latSign * 0.09f * reach);
                        const JPH::Vec3 pushed = startPt + (pushExt - startPt) * smooth01(mJumpAirTime / 0.055f);
                        flightPt = trailTuck + (pushed - trailTuck) * pushPhase;
                        landPt = hip - moveDir * (0.06f * reach) - upDir * (0.71f * reach)
                            + rightDir * (latSign * 0.09f * reach);
                    }
                }
                else
                {
                    // Stationary / slow two-leg jump: push off both feet while preserving
                    // any bladed combat stance stagger, then tuck both knees up toward chest.
                    const float stanceOff = mJumpStanceFwd[side];
                    const JPH::Vec3 pushBoth = hip + fwdDir * (stanceOff * reach) - upDir * (0.88f * reach)
                        + rightDir * (latSign * 0.09f * reach);
                    const JPH::Vec3 tuckBoth = hip + fwdDir * ((0.30f + 0.75f * stanceOff) * reach)
                        - upDir * (0.52f * reach) + rightDir * (latSign * 0.09f * reach);
                    const JPH::Vec3 pushed = startPt + (pushBoth - startPt) * smooth01(mJumpAirTime / 0.05f);
                    flightPt = tuckBoth + (pushed - tuckBoth) * standPushPhase;
                    landPt = hip + fwdDir * ((0.14f + 0.60f * stanceOff) * reach) - upDir * (0.74f * reach)
                        + rightDir * (latSign * 0.09f * reach);
                }

                const JPH::Vec3 blended = flightPt * (1.0f - braceBlend) + landPt * braceBlend;
                input.mTargetFootPosition = foot + (blended - foot) * std::min(1.0f, (airIn + 0.35f) * dropScale);
            }
            else if (rolling)
            {
                // Kimodo theta-varying roll posture: dive -> tight back tuck ->
                // asymmetric single-foot grounded combat lunge rise (replaces static ball curl).
                const RagdollCore::RollPoseSample rSample = RagdollCore::sampleRollPoseProfile(mRollStyle, mRollTheta);
                const JPH::Vec3 hip = drive.mBodyTransforms[leg->mHip].mTranslation;
                const bool isLead = (side == 1) == (mRollSide > 0.0f);
                const float kneeRad = isLead ? rSample.mLeadKneeRad : rSample.mTrailKneeRad;
                const float hipRad = isLead ? rSample.mLeadHipRad : rSample.mTrailHipRad;
                const float L1 = geometry->mUpperOffset.Length();
                const float L2 = geometry->mLowerOffset.Length();
                const float backSign = (mRollStyle == RagdollCore::RollStyle::Backward) ? -1.0f : 1.0f;
                const JPH::Vec3 rollDir = fwdDir * backSign;
                const JPH::Vec3 thighDir = (rollDir * std::sin(hipRad) - upDir * std::cos(hipRad)).Normalized();
                const JPH::Vec3 kneeBendRef = (rollDir - thighDir * rollDir.Dot(thighDir)).NormalizedOr(rollDir);
                const JPH::Vec3 shinDir
                    = (thighDir * std::cos(kneeRad) - kneeBendRef * std::sin(kneeRad)).Normalized();
                const JPH::Vec3 rollFoot = hip + thighDir * L1 + shinDir * L2 + rightDir * (latSign * 0.08f * reach);
                input.mTargetFootPosition = foot + (rollFoot - foot) * weight;
            }
            else
                input.mTargetFootPosition = acroTuck
                    ? foot + (drive.mBodyTransforms[leg->mHip].mTranslation
                                 + fwdDir * (acro.mTuckForward * reach)
                                 - upDir * (tuckDrop * reach) - foot)
                        * weight
                    : foot + upDir * (share * reach * weight)
                        + fwdDir * (0.1f * reach * weight);
            const float moveFwd = std::max(0.0f, moveDir.Dot(fwdDir));
            input.mPreferredBendDirection
                = (fwdDir * 0.85f + moveDir * (0.20f * moveFwd) + rightDir * (latSign * 0.07f)).NormalizedOr(fwdDir);
            input.mHingeGeometry = geometry;
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
        }
    }

    // Contralateral runner/jumper arm shaping on free 3rd-person and
    // 1st-person arms during jumps so Morrowind's 90-degree airplane-arm
    // jump clip never T-poses or extends an elbow across the 1st-person view.
        void PassiveRagdollEntry::applyJumpArms(RagdollCore::RagdollPose& drive)
    {
        static const auto tuck_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_JUMP_TUCK", 0.3f); });
        if (!(tuck_tuned.get() > 0.0f) || !(jumpPoseSettings()[1] > 0.0f) || !mRagdoll || getPtr().isEmpty()
            || !mCurrentPhysicsPoseCaptured || rollOwnsBody() || mWallRunActive || mFlail > 0.05f)
            return;
        const bool airborne = !(mantling() && mMantleDown) && mJumpAirborne && mSoftRootJumpWindow > 0.0f;
        if (!airborne || mJumpAirTime <= 0.0f)
        {
            // Calm down wide vanilla run-clip arm swing by ~32% during fast
            // grounded running (and more at 200+ Speed) so arms pump compactly
            // without whipping behind the torso or shaking.
            const float runSpeed = std::max(
                std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
                std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY()));
            if (runSpeed > 155.0f && mHillClimbBlend < 0.10f && mSwimBlend < 0.05f && !isHandToHandDrawn())
            {
                const auto& st = getPtr().getClass().getCreatureStats(getPtr());
                if (st.getDrawState() == MWMechanics::DrawState::Nothing)
                {
                    const float calmShare = std::clamp(0.28f + 0.14f * ((runSpeed - 155.0f) / 350.0f), 0.28f, 0.42f);
                    const auto calmArm = [&](int side, const std::optional<RagdollArmChain>& armOpt,
                                             const std::optional<RagdollArmRequest>& req) {
                        if (!armOpt || req.has_value() || mArmOwner[side] != ArmOwner::Animation)
                            return;
                        const auto& arm = *armOpt;
                        if (std::max({ arm.mFrame, arm.mShoulder, arm.mElbow, arm.mHand }) >= drive.mBodyTransforms.size())
                            return;
                        const auto standFrame = mStandingBodyRotations.find(arm.mFrame);
                        const auto standShoulder = mStandingBodyRotations.find(arm.mShoulder);
                        if (standFrame == mStandingBodyRotations.end() || standShoulder == mStandingBodyRotations.end())
                            return;
                        const JPH::Quat relStand = (standFrame->second.Conjugated() * standShoulder->second).Normalized();
                        const JPH::Quat frameRot = drive.mBodyTransforms[arm.mFrame].mRotation;
                        const JPH::Quat curShoulder = drive.mBodyTransforms[arm.mShoulder].mRotation;
                        const JPH::Quat standTarget = (frameRot * relStand).Normalized();
                        JPH::Quat blended = curShoulder.SLERP(standTarget, calmShare).Normalized();
                        const JPH::Quat delta = (blended * curShoulder.Conjugated()).Normalized();
                        const JPH::Vec3 shoulderPos = drive.mBodyTransforms[arm.mShoulder].mTranslation;
                        drive.mBodyTransforms[arm.mShoulder].mRotation = blended;
                        for (const std::size_t child : { arm.mElbow, arm.mHand })
                        {
                            drive.mBodyTransforms[child].mTranslation
                                = shoulderPos + delta * (drive.mBodyTransforms[child].mTranslation - shoulderPos);
                            drive.mBodyTransforms[child].mRotation
                                = (delta * drive.mBodyTransforms[child].mRotation).Normalized();
                        }
                    };
                    calmArm(0, mLeftArm, mLeftArmTarget);
                    calmArm(1, mRightArm, mRightArmTarget);
                }
            }
            return;
        }
        const bool isFirstPersonPlayer
            = getPtr() == MWMechanics::getPlayer() && MWBase::Environment::get().getWorld()->isFirstPerson();
        if (mJumpTrack && !isFirstPersonPlayer)
            return;
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        if (stats.getDrawState() == MWMechanics::DrawState::Spell)
            return;

        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const auto forward = mRagdoll->getModelVector(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!forward || !up || forward->IsNearZero() || up->IsNearZero())
            return;
        const JPH::Vec3 fwdDir = forward->Normalized();
        const JPH::Vec3 upDir = up->Normalized();
        const JPH::Vec3 rightDir = fwdDir.Cross(upDir).NormalizedOr(JPH::Vec3::sAxisX());

        const auto smooth01 = [](float x) {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        };
        const float dropScale = mLedgeDropCombat && !(mJumpCommanded > 0.0f)
            ? RagdollCore::ledgeDropPoseScale(
                  combatGroundingSettings().mLedgeTime + mJumpAirTime, combatGroundingSettings())
            : 1.0f;
        const float airIn = smooth01(mJumpAirTime / 0.11f) * dropScale;
        if (!(airIn > 0.01f))
            return;
        const float fastDescent = std::clamp((-mKinematicRootActualVerticalVelocity - 380.0f) / 320.0f, 0.0f, 0.65f);
        const float landBlend = std::clamp(std::max(fastDescent, landingReachNow()), 0.0f, 1.0f);

        const auto armClaimed = [&](int side, const std::optional<RagdollArmRequest>& req) {
            return req.has_value()
                || (mArmOwner[side] != ArmOwner::Animation && mArmOwner[side] != ArmOwner::None);
        };
        const bool weaponDrawn = stats.getDrawState() == MWMechanics::DrawState::Weapon;
        const bool rightBusy = (weaponDrawn && mWeapon && mWeapon->mAttached)
            || armClaimed(1, mRightArmTarget);
        const bool leftBusy = (weaponDrawn && mShield.has_value())
            || (weaponDrawn && mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded && mWeaponSupportActive)
            || mGuardActive || armClaimed(0, mLeftArmTarget);

        const int leadLeg = mJumpLeadLeg >= 0 ? mJumpLeadLeg : 1;
        const auto shapeArm = [&](const std::optional<RagdollArmChain>& armOpt, bool isLeft, bool busy) {
            if (busy || !armOpt)
                return;
            const RagdollArmChain& arm = *armOpt;
            if (std::max({ arm.mFrame, arm.mShoulder, arm.mElbow, arm.mHand }) >= drive.mBodyTransforms.size()
                || std::max({ arm.mFrame, arm.mShoulder, arm.mElbow, arm.mHand })
                    >= mCurrentPhysicsPose.mBodyTransforms.size())
                return;
            const auto geometry = mRagdoll->getHingeLegGeometry(arm.mShoulder, arm.mElbow, arm.mHand);
            if (!geometry)
                return;
            const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
            const float latSign = isLeft ? -1.0f : 1.0f;
            const JPH::Vec3 shoulder = drive.mBodyTransforms[arm.mShoulder].mTranslation;

            JPH::Vec3 targetHand;
            JPH::Vec3 preferredBend;
            float bendWeight = 0.0f;
            if (isFirstPersonPlayer)
            {
                // Keep free 1st-person arms tucked low and compact beside the
                // ribs/hips below the camera so vanilla's 90-deg airplane jump
                // clip never extends an elbow or forearm across the viewport.
                const JPH::Vec3 fpFlight = shoulder + fwdDir * (0.14f * reach) - upDir * (0.48f * reach)
                    + rightDir * (latSign * 0.22f * reach);
                const JPH::Vec3 fpLand = shoulder + fwdDir * (0.12f * reach) - upDir * (0.54f * reach)
                    + rightDir * (latSign * 0.24f * reach);
                targetHand = fpFlight * (1.0f - landBlend) + fpLand * landBlend;
                preferredBend = (-fwdDir * 0.50f - upDir * 0.82f + rightDir * (latSign * 0.28f)).Normalized();
                bendWeight = 6.0f;
            }
            else
            {
                JPH::Vec3 flightHand;
                if (mJumpSingleLegTakeoff)
                {
                    // Opposite arm to the lead knee pumps forward & up; same-side arm
                    // tucks compactly back beside the ribs (elbows in, never T-posed).
                    const bool counterForward = (isLeft ? 0 : 1) != leadLeg;
                    flightHand = counterForward
                        ? shoulder + fwdDir * (0.34f * reach) - upDir * (0.12f * reach)
                            + rightDir * (latSign * 0.14f * reach)
                        : shoulder - fwdDir * (0.10f * reach) - upDir * (0.34f * reach)
                            + rightDir * (latSign * 0.18f * reach);
                }
                else
                {
                    flightHand = shoulder + fwdDir * (0.28f * reach) - upDir * (0.16f * reach)
                        + rightDir * (latSign * 0.16f * reach);
                }
                const JPH::Vec3 landHand = shoulder + fwdDir * (0.24f * reach) - upDir * (0.28f * reach)
                    + rightDir * (latSign * 0.20f * reach);
                targetHand = flightHand * (1.0f - landBlend) + landHand * landBlend;
                preferredBend = (-fwdDir * 0.60f - upDir * 0.65f + rightDir * (latSign * 0.45f)).Normalized();
            }

            RagdollCore::ArmTargetInput armIn;
            armIn.mShoulderBodyIndex = arm.mShoulder;
            armIn.mElbowBodyIndex = arm.mElbow;
            armIn.mHandBodyIndex = arm.mHand;
            armIn.mTargetHandPosition = targetHand;
            armIn.mPreferredBendDirection = preferredBend;
            armIn.mBendPreferenceWeight = bendWeight;
            armIn.mWeight = (isFirstPersonPlayer ? 0.96f : 0.90f) * airIn;
            armIn.mHingeGeometry = geometry;
            armIn.mShoulderGeometry = mRagdoll->getSwingTwistJointGeometry(arm.mShoulder);
            RagdollCore::applyArmTargetPose(std::span<RagdollCore::Transform>(drive.mBodyTransforms),
                drive.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm.mFrame, armIn);
        };
        shapeArm(mLeftArm, true, leftBusy);
        shapeArm(mRightArm, false, rightBusy);
    }

    // Phase 3 physical swimming clock: Morrowind's swim* animation clips
    // already author horizontal prone kicks & arm strokes in the pitched
    // body frame; keep only the buoyant tread clock active here so world-Z
    // IK never fights the pitched swim skeleton or pulls arms behind the back.
        void PassiveRagdollEntry::applySwimPose(RagdollCore::RagdollPose& /*drive*/, float dt)
    {
        if (mSwimBlend <= 0.02f || !mRagdoll || getPtr().isEmpty())
            return;
        const float horizSpeed = std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY());
        const float moveFrac = std::clamp((horizSpeed - 12.0f) / 140.0f, 0.0f, 1.0f);
        mSwimPhase += dt * (2.6f + 4.0f * moveFrac);
        if (mSwimPhase > 2.0f * osg::PIf * 100.0f)
            mSwimPhase = std::fmod(mSwimPhase, 2.0f * osg::PIf);
    }

        auto PassiveRagdollEntry::kickSettings() -> const KickSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<KickSettings>([] {
            KickSettings v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_KICK"))
            {
                float on = 1.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &on, &v.mReach, &v.mCone,
                    &v.mChamber, &v.mStrike, &v.mRecover, &v.mSpeed, &v.mMass, &v.mCooldown, &v.mFatigue,
                    &v.mStiffness, &v.mDrive, &v.mSteadyCarry, &v.mPlantSpeed, &v.mPlantWait);
                v.mOn = on > 0.0f;
                v.mChamber = std::max(0.02f, v.mChamber);
                v.mStrike = std::max(0.02f, v.mStrike);
                v.mRecover = std::max(0.02f, v.mRecover);
                v.mSteadyCarry = std::max(0.0f, v.mSteadyCarry);
                v.mPlantSpeed = std::max(10.0f, v.mPlantSpeed);
                v.mPlantWait = std::max(0.0f, v.mPlantWait);
            }
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::kicking() const -> bool
    { return mKickTime >= 0.0f; }

    // The blow counts from the end of the chamber (the knee coming up is not
    // the kick) to just past the strike; never before the leg is up.
        auto PassiveRagdollEntry::kickStriking() const -> bool
    {
        const RagdollCore::KickPathInput k = kickPathTimes();
        return mKickSwung && mKickTime >= k.mChamber * 0.8f && mKickTime <= k.mChamber + k.mStrike + 0.10f;
    }

        auto PassiveRagdollEntry::kickLeg() const -> const RagdollLegChain*
    {
        const auto& leg = mKickRight ? mRightLeg : mLeftLeg;
        return leg ? &*leg : nullptr;
    }

    // Back to Footfall's springs (as applyFootfallLibrarySprings sets them).
        void PassiveRagdollEntry::restoreKickSprings()
    {
        if (!mKickSprings || !mRagdoll || !mRuntimeProfile)
            return;
        mKickSprings = false;
        const RagdollLegChain* leg = kickLeg();
        if (!leg)
            return;
        const auto& springs = mFootfallLibrarySprings[mKickRight ? 1 : 0];
        for (const std::size_t body : { leg->mHip, leg->mKnee })
            if (body < mRuntimeProfile->mBodies.size() && mRuntimeProfile->mBodies[body].mConstraint)
            {
                const auto& motor = mRuntimeProfile->mBodies[body].mConstraint->mMotor;
                const float give = body == leg->mKnee ? springs.mKneeGive : 1.0f;
                mRagdoll->setMotorSpring(
                    body, motor.mFrequency * springs.mStiffness * give, motor.mDamping * springs.mDamping);
            }
    }

        void PassiveRagdollEntry::endKick()
    {
        restoreKickSprings();
        mKickTime = -1.0f;
        mKickAim.reset();
        mKickTarget = nullptr;
        mKickSwung = false;
        mKickSwingAsked = false;
        mKickWait = 0.0f;
        mKickStart.reset();
        mKickFootPoint.reset();
        mKickFlying = false;
    }

        auto PassiveRagdollEntry::kickPathTimes() const -> RagdollCore::KickPathInput
    {
        // AERIAL-01: a flying kick runs on its own, shorter times.
        if (mKickFlying)
            return RagdollCore::aerialKickPathInput(aerialKickInput());
        const auto& k = kickSettings();
        RagdollCore::KickPathInput path;
        path.mChamber = k.mChamber;
        path.mStrike = k.mStrike;
        path.mRecover = k.mRecover;
        return path;
    }

    // KICK-02, the kick's hold on the feet for one physics step. Until the
    // leg is up: Footfall's clock is held so the feet come down and stay,
    // and once both are down and the body is slower than `plant` the kicking
    // foot is started as one swing of the whole kick's length, landing a
    // fifth of the leg ahead of its hip. From then: the clock stays held (no
    // gait or settle step under the kick), and the standing leg holds the
    // pelvis with the path's lean - back and over the standing foot in the
    // chamber, forward into the strike.
        auto PassiveRagdollEntry::stepKickFootwork(const RagdollCore::FootfallInput& input) -> bool
    {
        // AERIAL-01: a flying kick has no feet to plant.
        if (!kicking() || mKickFlying || !mFootfallLibrary || !input.mEligible || !mLeftLeg || !mRightLeg || !mRagdoll
            || !mCurrentPhysicsPoseCaptured || getPtr().isEmpty())
            return false;
        const RagdollLegChain* leg = kickLeg();
        if (!leg)
            return false;
        mKickFootworkAge = 0.0f;
        const auto& k = kickSettings();
        const std::size_t side = mKickRight ? 1 : 0;
        const auto& feet = mFootfallLibrary->feet();
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
        RagdollCore::FootfallCommand command;
        command.mHoldClock = true;
        if (!mKickSwung && mKickSwingAsked && feet[side].mSwinging)
            mKickSwung = true; // Footfall lifted it: the kick's clock runs
        if (!mKickSwung)
        {
            mKickSwingAsked = false;
            const float speed = mSituationKnown
                ? JPH::Vec3(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f).Length()
                : 0.0f;
            const auto hip = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, leg->mHip);
            const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
            const std::size_t stanceSide = 1u - side;
            // The front leg has a shorter run-up; only take a brief switch step when genuinely out of reach.
            if (!mKickSteppedIn && mKickGap > 66.0f
                && JPH::Vec3(feet[side].mPin - feet[stanceSide].mPin).Dot(facing) > 5.0f)
                mKickStepIn = std::clamp(std::max(mKickStepIn, mKickGap - 66.0f), 6.0f, 36.0f);
            if (mKickGap > 0.0f)
                mKickStepIn = std::min(mKickStepIn, std::max(0.0f, mKickGap - 56.0f));
            // Up to a foe out of the leg's reach: the standing foot steps first (a step-up kick).
            if (!mKickSteppedIn && mKickStepIn > 6.0f && !feet[0].mSwinging && !feet[1].mSwinging && speed <= k.mPlantSpeed)
            {
                mKickSteppedIn = true;
                mKickWait = 0.0f;
                mFootwork = {};
                mFootworkStepPending = false;
                mFootworkFollow.reset();
                mFootwork.mOn = true;
                mFootwork.mDirection = facing;
                mFootwork.mLength = mKickStepIn;
                mFootwork.mTime = 0.18f;
                mFootworkElapsed = 0.0f;
                mKickFrom = mSituationCom;
                mRagdoll->addLinearVelocity(facing * (0.55f * mKickStepIn / 0.18f));
                JPH::RVec3 landing = feet[stanceSide].mPin + JPH::RVec3(facing * (mKickStepIn + 4.0f));
                const auto ground = input.mGround(landing, input.mActorZ);
                landing.SetZ(ground ? *ground : feet[stanceSide].mPin.GetZ());
                command.mSwingNow = stanceSide;
                command.mSwingTime = 0.14f;
                command.mLanding[stanceSide] = landing;
                commandFootfall(command);
                return true;
            }
            // A body still moving after half the wait kicks on the move.
            // After a step-in it kicks once the hips have come along.
            const bool slow = mKickSteppedIn
                ? JPH::Vec3(mSituationCom - mKickFrom).Dot(facing) >= 0.55f * mKickStepIn || mKickWait > 0.22f
                : speed <= k.mPlantSpeed || mKickWait > 0.5f * k.mPlantWait;
            if (!feet[stanceSide].mSwinging && slow && hip && geometry)
            {
                if (feet[side].mSwinging)
                {
                    // Kicking leg is already airborne mid-stride while stance leg is planted:
                    // transition straight into the kick without waiting for a full stop.
                    mKickSwung = true;
                }
                else
                {
                    const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
                    const float scale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
                    const float reach = (geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length()) * scale;
                    JPH::RVec3 landing = *hip + JPH::RVec3(facing * (0.2f * reach));
                    const auto ground = input.mGround(landing, input.mActorZ);
                    landing.SetZ(ground ? *ground : feet[side].mPin.GetZ());
                    command.mSwingNow = side;
                    command.mSwingTime = RagdollCore::kickPathDuration(kickPathTimes());
                    command.mLanding[side] = landing;
                    mKickSwingAsked = true;
                }
            }
            if (!mKickSwung)
            {
                commandFootfall(command);
                return true;
            }
        }
        const RagdollCore::KickPathInput path = kickPathTimes();
        const RagdollCore::KickPathSample sample = RagdollCore::kickPath(path, mKickTime);
        // Toward the standing foot: the left when the right leg kicks.
        const JPH::Vec3 standing = JPH::Vec3(facing.GetY(), -facing.GetX(), 0.0f) * (mKickRight ? -1.0f : 1.0f);
        command.mStanceHoldsPelvis = true;
        // The rotation that tips the pelvis' up toward a direction is about up x that direction.
        command.mPelvisLean = JPH::Vec3::sAxisZ().Cross(
            facing * sample.mLean + standing * (path.mShape.mOverStanceLean * sample.mOverStance));
        commandFootfall(command);
        return true;
    }

    // The leg's pose for the kick's time (PhysicsSystem::stepKicks keeps
    // the time and ends it): the foot on RagdollCore::kickPath, over the
    // pose Footfall wrote for its swing, from the foot's place when the leg
    // took over, at the aim, to where Footfall lands the swing.
        void PassiveRagdollEntry::applyKickLeg(RagdollCore::RagdollPose& drive)
    {
        mKickFootPoint.reset();
        if (!kicking() || !mKickSwung)
            return;
        if (mKickFlying)
        {
            applyFlyingKick(drive); // AERIAL-01
            return;
        }
        const auto& k = kickSettings();
        const RagdollLegChain* leg = kickLeg();
        if (!leg || !mRagdoll || getPtr().isEmpty()
            || std::max({ leg->mHip, leg->mKnee, leg->mFoot }) >= drive.mBodyTransforms.size())
            return;
        const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const auto forward = mRagdoll->getModelVector(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!geometry || !forward || !up || forward->IsNearZero() || up->IsNearZero())
            return;
        const JPH::Vec3 fwd = forward->Normalized();
        const JPH::Vec3 upward = up->Normalized();
        const JPH::Vec3 right = fwd.Cross(upward).NormalizedOr(JPH::Vec3::sAxisX());
        const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
        const JPH::Vec3 hip = drive.mBodyTransforms[leg->mHip].mTranslation;
        const JPH::Vec3 footNow = drive.mBodyTransforms[leg->mFoot].mTranslation;
        const auto fromHip = [&](JPH::Vec3Arg at) {
            const JPH::Vec3 v = at - hip;
            return RagdollCore::KickPoint{ v.Dot(fwd), v.Dot(right), v.Dot(upward) };
        };
        if (!mKickStart)
            mKickStart = fromHip(footNow);
        RagdollCore::KickPathInput path = kickPathTimes();
        path.mLegLength = reach;
        path.mStart = *mKickStart;
        // Out at the aim (the target's middle), or straight ahead below hip
        // height with nobody there.
        path.mAim = { 0.95f * reach, 0.0f, -0.3f * reach };
        if (mKickAim)
            if (const auto aim = mRagdoll->getModelPosition(*mKickAim))
                path.mAim = fromHip(*aim);
        // Down where Footfall lands the swing (or has landed it); without
        // Footfall, where the foot stood.
        path.mLanding = *mKickStart;
        if (mFootfallLibrary && footfallLibraryDrives())
        {
            const auto& foot = mFootfallLibrary->feet()[mKickRight ? 1 : 0];
            if (const auto landing = mRagdoll->getModelPosition(foot.mSwinging ? foot.mTarget : foot.mPin))
                path.mLanding = fromHip(*landing);
        }
        const RagdollCore::KickPathSample sample = RagdollCore::kickPath(path, mKickTime);
        // Overlay Kimodo kickfront (authored for right leg; mirrored across X for left kicks)
        // onto trunk + free arms for crisp counter-lean & guard balance while keeping exact
        // aim-tracked two-bone IK on the kicking leg and weapon/shield hands clear.
        if (sample.mWeight > 0.02f)
            if (const auto* track = motionTrackLibrary().find("kickfront"))
                if (const auto* rig = ensureMotionTrackRig())
                {
                    const float totalDur = std::max(0.15f, RagdollCore::kickPathDuration(path));
                    const float s = std::clamp(mKickTime / totalDur, 0.0f, 1.0f);
                    const RagdollCore::MotionTrackSample trackSample
                        = mKickRight ? track->sample(s) : RagdollCore::mirrorMotionTrackSampleX(track->sample(s));
                    const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                        0.0f,
                        0.0f,
                        (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 0.75f,
                        (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 0.75f,
                        0.65f,
                    };
                    RagdollCore::applyMotionTrackToPose(drive, *rig, trackSample, mask, 0.65f * sample.mWeight);
                }
        // What the leg's muscles pull the foot to: the path's point, and in
        // the strike its end - the foot is thrown at the aim, the pose follows.
        mKickFootPoint
            = sample.mPhase == RagdollCore::KickPhase::Strike ? RagdollCore::kickPathStrikePoint(path) : sample.mFoot;
        const JPH::Vec3 target
            = hip + fwd * sample.mFoot.mForward + right * sample.mFoot.mSide + upward * sample.mFoot.mUp;
        RagdollCore::TwoBoneLegTargetInput input;
        input.mHipBodyIndex = leg->mHip;
        input.mKneeBodyIndex = leg->mKnee;
        input.mFootBodyIndex = leg->mFoot;
        input.mTargetFootPosition = footNow + (target - footNow) * sample.mWeight;
        input.mPreferredBendDirection = (fwd * sample.mKneeForward + upward * sample.mKneeUp).NormalizedOr(fwd);
        input.mHingeGeometry = geometry;
        if (sample.mWeight > 0.0f)
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
        // A snappier leg while it kicks.
        if (k.mStiffness != 1.0f && mRuntimeProfile && mKickTime < k.mChamber + k.mStrike)
        {
            const auto& springs = mFootfallLibrarySprings[mKickRight ? 1 : 0];
            for (const std::size_t body : { leg->mHip, leg->mKnee })
                if (body < mRuntimeProfile->mBodies.size() && mRuntimeProfile->mBodies[body].mConstraint)
                {
                    const auto& motor = mRuntimeProfile->mBodies[body].mConstraint->mMotor;
                    mRagdoll->setMotorSpring(body, motor.mFrequency * springs.mStiffness * k.mStiffness,
                        motor.mDamping * springs.mDamping);
                }
            mKickSprings = true;
        }
        else
            restoreKickSprings();
    }

    // AERIAL-01 (passiveragdollentry.hpp): OPENMW_RAGDOLL_AERIAL = "on,
    // amount, clear s, fade s, flying kick, kick hold". On in the code; on 0
    // = no aerial shaping and no flying kick (the jump pose alone, the kick
    // key refused in the air: everything as before this change). Kick hold
    // (12-13, on): a flying kick that has not landed keeps its leg out until
    // it meets the target or the landing takes the legs; 0 = the leg is drawn
    // back 0.26 s after it left, hit or not (in game at a run the foot then
    // reached the foe 0.17 s after the strike had closed and counted nothing).
        auto PassiveRagdollEntry::aerialSettings() -> const AerialSettings&
    {
        static const auto value_tuned = RagdollCore::tuned<AerialSettings>([] {
            AerialSettings v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AERIAL"))
            {
                float on = 1.0f, kick = 1.0f, hold = 1.0f;
                std::sscanf(text, "%f,%f,%f,%f,%f,%f", &on, &v.mAmount, &v.mClear, &v.mFade, &kick, &hold);
                v.mOn = on > 0.0f;
                v.mFlyingKick = kick > 0.0f;
                v.mKickHold = hold > 0.0f;
                v.mAmount = std::isfinite(v.mAmount) ? std::clamp(v.mAmount, 0.0f, 2.0f) : 1.0f;
                v.mClear = std::isfinite(v.mClear) ? std::clamp(v.mClear, 0.0f, 2.0f) : 0.25f;
                v.mFade = std::isfinite(v.mFade) ? std::clamp(v.mFade, 0.01f, 2.0f) : 0.15f;
            }
            return v;
        });
        return value_tuned.get();
    }

        auto PassiveRagdollEntry::aerialFade() const -> RagdollCore::AerialFade
    {
        const auto& a = aerialSettings();
        RagdollCore::AerialFade fade;
        // Never inside the landing reach's own window: there the feet are
        // the landing's.
        fade.mClear = std::max(a.mClear, landingReachSettings()[0]);
        fade.mSpan = a.mFade;
        return fade;
    }

        auto PassiveRagdollEntry::aerialJumpNow() const -> bool
    {
        using Mode = RagdollCore::ActiveControllerMode;
        if (!aerialSettings().mOn || !mPowered || mDying || !mRagdoll || !mLeftLeg || !mRightLeg || getPtr().isEmpty()
            || !mSituationKnown || !mSituation.mAirborne)
            return false;
        // The jump tuck's reading of a jump (applyJumpTuck), less the roll,
        // the mantle and the wall run.
        if (!mJumpAirborne || !(mSoftRootJumpWindow > 0.0f) || mantling() || mWallRunActive || rollOwnsBody()
            || mRollTuck > 0.0f)
            return false;
        // The root held and the controller on its feet: not a fall.
        if (!mRagdoll->isRootKinematic() || mSoftRootToppled || !mControllerOutput
            || (mControllerOutput->mMode != Mode::Standing && mControllerOutput->mMode != Mode::Bracing))
            return false;
        if (isPhysicalSwimming() || mSwimBlend > 0.05f)
            return false;
        const MWWorld::Ptr ptr = getPtr();
        if (!ptr.getClass().isActor())
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        return !stats.getKnockedDown() && !stats.isDead() && !stats.isParalyzed();
    }

    // One physics step of the aerial strike: which strike is under way (the
    // weapon's wheel, or the fist further along), its hold on the body, its
    // place and direction as the body follows them, and this step's shape.
        void PassiveRagdollEntry::stepAerialStrike(float dt)
    {
        mAerialKickPitch = 0.0f;
        const auto& a = aerialSettings();
        if (!a.mOn)
        {
            mAerialPresence = mAerialWeight = 0.0f;
            return;
        }
        if (!mJumpAirborne)
            mAerialFlown = mAerialSpent = false;
        const bool jump = aerialJumpNow();
        if (jump && mSituation.mAirTime >= 0.1f)
            mAerialFlown = true;
        else if (mJumpAirborne && mAerialFlown && mSituationKnown && !mSituation.mAirborne)
            mAerialSpent = true;
        const bool flight = jump && !mAerialSpent;

        using Stage = RagdollCore::AerialStage;
        Stage stage = Stage::None;
        float wind = 0.0f, cut = 0.0f, amount = 1.0f;
        RagdollCore::AerialCut direction;
        const char* kind = "weapon";
        const float rise = mSituationKnown ? mSituationVelocity.GetZ() : 0.0f;
        if (flight && mHscActive && !mGuardActive && !kicking() && !mHitStun.active() && !mStaggerPosture.active()
            && !(mFlail > 0.05f))
        {
            if (bareFistPlannerActive())
            {
                kind = "fist";
                using FistStage = RagdollCore::FistHandStage;
                int hand = -1, rank = 0;
                for (int side = 0; side < 2; ++side)
                {
                    const FistStage s = mFistOut.mHands[static_cast<std::size_t>(side)].mStage;
                    const int r = (s == FistStage::Cut || s == FistStage::Hold) ? 2 : s == FistStage::Wind ? 1 : 0;
                    if (r > rank)
                    {
                        rank = r;
                        hand = side;
                    }
                }
                if (hand >= 0)
                {
                    const auto& h = mFistOut.mHands[static_cast<std::size_t>(hand)];
                    stage = rank == 2 ? Stage::Cut : Stage::Wind;
                    wind = h.mStageProgress;
                    cut = h.mStage == FistStage::Hold ? 1.0f : h.mStageProgress;
                    // The right hand's lines (the left's are their mirror):
                    // the fist's travel across the body from the strike's
                    // keys (a cross a little, a hook all the way); a chop
                    // (the overhand) comes down.
                    const auto& lines = RagdollCore::fistLines();
                    const RagdollCore::AttackLine& line
                        = h.mIsJab ? RagdollCore::fistJabLine() : lines[std::min(h.mLineIndex, lines.size() - 1)];
                    if (!line.mCut.empty())
                        direction.mSide
                            = std::clamp((line.mCut.back().mHand.GetX() - line.mCut.front().mHand.GetX()) / 20.0f, -1.0f,
                                  1.0f)
                            * (hand == 0 ? -1.0f : 1.0f);
                    if (line.mAttackType == "chop")
                        direction.mPlunge = RagdollCore::aerialCutFromDrag(0.0f, 1.0f, rise).mPlunge;
                    amount = h.mIsJab ? 0.5f : 0.75f + 0.25f * std::clamp(h.mPower, 0.0f, 1.0f);
                }
            }
            else if (mAttackStage == AttackStage::Wind || mAttackStage == AttackStage::Cut)
            {
                stage = mAttackStage == AttackStage::Cut ? Stage::Cut : Stage::Wind;
                wind = mAttackWind;
                cut = mAttackCut;
                // The wheel's drag angle (0 right, pi/2 up): the cut travels
                // the other way.
                const float angle = stage == Stage::Cut ? mAttackCutAngle : mAttackAngle;
                direction = RagdollCore::aerialCutFromDrag(std::cos(angle), std::sin(angle), rise);
                // A thrust is straight whatever line it was dragged on (a
                // spear's every line).
                if (mPlayerAttackType == "thrust")
                {
                    direction.mSide *= 0.3f;
                    direction.mPlunge = 0.0f;
                }
            }
        }
        const bool fresh = !(mAerialPresence > 0.0f);
        if (fresh)
            mAerialLogged = false;
        mAerialPresence = RagdollCore::stepAerialPresence(mAerialPresence, stage != Stage::None, dt);
        RagdollCore::stepAerialRoute(mAerialRoute, stage, wind, cut, direction, fresh, dt);
        if (stage != Stage::None)
            mAerialAmount = fresh ? amount : mAerialAmount + std::clamp(amount - mAerialAmount, -4.0f * dt, 4.0f * dt);

        RagdollCore::AerialStrikeInput in;
        in.mAirborne = flight;
        in.mAirTime = mSituationKnown ? mSituation.mAirTime : 0.0f;
        in.mTimeToTouchdown = mSituationKnown ? mSituation.mTimeToTouchdown : 0.0f;
        in.mPresence = mAerialPresence;
        in.mWind = mAerialRoute.mWind;
        in.mCut = mAerialRoute.mCut;
        in.mDirection = mAerialRoute.mDirection;
        in.mSkill = mAerialPresence > 0.0f ? acroSkill() : 0.0f;
        in.mAmount = a.mAmount * mAerialAmount;
        in.mFade = aerialFade();
        // The leg's length 1: the feet in shares of each leg (applyAerialStrikeLegs).
        mAerialSample = RagdollCore::aerialStrike(in);
        // On the ground nothing is left at once; in the air a hold lost in
        // one step (a foot on something, a blow) eases out.
        const float rate = dt / 0.08f;
        mAerialWeight = mJumpAirborne
            ? std::clamp(mAerialWeight + std::clamp(mAerialSample.mWeight - mAerialWeight, -rate, rate), 0.0f, 1.0f)
            : 0.0f;
        if (!mAerialLogged && stage == Stage::Cut && mAerialWeight > 0.5f)
        {
            mAerialLogged = true;
            ++mAerialStrikes;
            Log(Debug::Info) << "RAGDOLL_AERIAL_STRIKE actor=" << getPtr().getCellRef().getRefId() << " kind=" << kind
                             << " side=" << mAerialRoute.mDirection.mSide << " plunge=" << mAerialRoute.mDirection.mPlunge
                             << " skill=" << in.mSkill << " amount=" << in.mAmount << " weight=" << mAerialWeight
                             << " air=" << in.mAirTime << " touchdown_in=" << in.mTimeToTouchdown;
        }
        // A flying kick's lean back (the legs are applyFlyingKick's).
        if (kicking() && mKickFlying && mKickSwung)
            mAerialKickPitch = RagdollCore::aerialKick(aerialKickInput(), mKickTime).mPitch;
    }

    // The aerial strike's legs, over the jump tuck's: each foot toward the
    // shape's point from its own hip, by the shape's weight.
        void PassiveRagdollEntry::applyAerialStrikeLegs(RagdollCore::RagdollPose& drive)
    {
        const float weight = mAerialWeight;
        if (!(weight > 1e-3f) || !mRagdoll || !mLeftLeg || !mRightLeg || getPtr().isEmpty())
            return;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const auto forward = mRagdoll->getModelVector(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!forward || !up || forward->IsNearZero() || up->IsNearZero())
            return;
        const JPH::Vec3 fwd = forward->Normalized();
        const JPH::Vec3 upward = up->Normalized();
        const JPH::Vec3 right = fwd.Cross(upward).NormalizedOr(JPH::Vec3::sAxisX());
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        for (std::size_t side = 0; side < legs.size(); ++side)
        {
            const RagdollLegChain* leg = legs[side];
            if (std::max({ leg->mHip, leg->mKnee, leg->mFoot }) >= drive.mBodyTransforms.size())
                continue;
            const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
            if (!geometry)
                continue;
            const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
            const RagdollCore::AerialLeg& shape = mAerialSample.mLegs[side];
            const JPH::Vec3 hip = drive.mBodyTransforms[leg->mHip].mTranslation;
            const JPH::Vec3 foot = drive.mBodyTransforms[leg->mFoot].mTranslation;
            const JPH::Vec3 target = hip
                + (fwd * shape.mFoot.mForward + right * shape.mFoot.mSide + upward * shape.mFoot.mUp) * reach;
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg->mHip;
            input.mKneeBodyIndex = leg->mKnee;
            input.mFootBodyIndex = leg->mFoot;
            input.mTargetFootPosition = foot + (target - foot) * weight;
            input.mPreferredBendDirection = (fwd * shape.mKneeForward + upward * shape.mKneeUp).NormalizedOr(fwd);
            input.mHingeGeometry = geometry;
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
        }
    }

        auto PassiveRagdollEntry::aerialKickInput() const -> RagdollCore::AerialKickInput
    {
        RagdollCore::AerialKickInput in;
        in.mSkill = acroSkill();
        in.mAirborne = aerialJumpNow() && !mAerialSpent;
        in.mTimeToTouchdown = mSituationKnown ? mSituation.mTimeToTouchdown : 0.0f;
        in.mFade = aerialFade();
        return in;
    }

        auto PassiveRagdollEntry::flyingKickReady() const -> bool
    {
        const auto& a = aerialSettings();
        return a.mOn && a.mFlyingKick && RagdollCore::aerialKickHasTime(aerialKickInput());
    }

    // A flying kick keeps the legs while the jump lasts and the touchdown is
    // further off than the fade's clear time. A foot on something reads as
    // not airborne (the foe's body too), and so does a jump the world has
    // ended because the kicker's capsule met the foe's (12-13: in game that
    // came a step before the foot touched, and the kick ended unlanded): the
    // pose has let go by then, and the kick lasts only as long as its strike
    // could still land (RagdollCore::stepAerialKickTime runs the clock on).
        auto PassiveRagdollEntry::flyingKickHolds() const -> bool
    {
        if (!mPowered || rollOwnsBody())
            return false;
        const RagdollCore::AerialKickInput in = aerialKickInput();
        if (mJumpAirborne && in.mAirborne)
            return RagdollCore::aerialTouchdownWeight(in.mTimeToTouchdown, in.mFade) > 0.0f;
        return kickStriking() && !mKickLanded;
    }

    // The flying kick's legs for the kick's time (PhysicsSystem::stepKicks
    // keeps it): the kicking foot on RagdollCore::aerialKick's path from
    // where it was, at the aim (the target's middle, else along the travel
    // a little below the hip), the other leg tucked under the body.
        void PassiveRagdollEntry::applyFlyingKick(RagdollCore::RagdollPose& drive)
    {
        const RagdollLegChain* leg = kickLeg();
        const auto& otherLeg = mKickRight ? mLeftLeg : mRightLeg;
        if (!leg || !mRagdoll || getPtr().isEmpty()
            || std::max({ leg->mHip, leg->mKnee, leg->mFoot }) >= drive.mBodyTransforms.size())
            return;
        const auto geometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const auto forward = mRagdoll->getModelVector(JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f));
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!geometry || !forward || !up || forward->IsNearZero() || up->IsNearZero())
            return;
        const JPH::Vec3 fwd = forward->Normalized();
        const JPH::Vec3 upward = up->Normalized();
        const JPH::Vec3 right = fwd.Cross(upward).NormalizedOr(JPH::Vec3::sAxisX());
        const float reach = geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length();
        const JPH::Vec3 hip = drive.mBodyTransforms[leg->mHip].mTranslation;
        const JPH::Vec3 footNow = drive.mBodyTransforms[leg->mFoot].mTranslation;
        const auto fromHip = [&](JPH::Vec3Arg at) {
            const JPH::Vec3 v = at - hip;
            return RagdollCore::KickPoint{ v.Dot(fwd), v.Dot(right), v.Dot(upward) };
        };
        if (!mKickStart)
            mKickStart = fromHip(footNow);
        RagdollCore::AerialKickInput in = aerialKickInput();
        in.mLegLength = reach;
        in.mStart = *mKickStart;
        // Along the travel (when it goes within 60 degrees of the facing),
        // a little below the hip.
        JPH::Vec3 along = fwd;
        if (mSituationKnown)
        {
            const JPH::Vec3 flat(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
            const float speed = flat.Length();
            if (speed >= 60.0f)
                if (const auto way = mRagdoll->getModelVector(flat / speed);
                    way && !way->IsNearZero() && way->Normalized().Dot(fwd) > 0.5f)
                    along = way->Normalized();
        }
        in.mAim = { along.Dot(fwd) * 0.95f * reach, along.Dot(right) * 0.95f * reach, -0.22f * reach };
        if (mKickAim)
            if (const auto aim = mRagdoll->getModelPosition(*mKickAim))
                in.mAim = fromHip(*aim);
        const RagdollCore::AerialKickSample sample = RagdollCore::aerialKick(in, mKickTime);
        if (sample.mKickWeight > 0.05f)
            if (const auto* track = motionTrackLibrary().find("kickflying"))
                if (const auto* rig = ensureMotionTrackRig())
                {
                    const float totalDur = std::max(0.25f, in.mChamber + in.mStrike + in.mRecover);
                    const float s = std::clamp(mKickTime / totalDur, 0.0f, 1.0f);
                    const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                        0.0f,
                        0.0f,
                        (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 0.85f,
                        (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 0.85f,
                        0.75f,
                    };
                    RagdollCore::applyMotionTrackToPose(drive, *rig, track->sample(s), mask, 0.70f * sample.mKickWeight);
                }
        // What the leg's muscles pull the foot to (PhysicsSystem's
        // driveKickFoot), while the leg is the kick's.
        if (sample.mKickWeight > 0.5f)
            mKickFootPoint = sample.mPhase == RagdollCore::KickPhase::Strike
                ? RagdollCore::kickPathStrikePoint(RagdollCore::aerialKickPathInput(in))
                : sample.mKick.mFoot;
        if (sample.mKickWeight > 0.0f)
        {
            const JPH::Vec3 target = hip + fwd * sample.mKick.mFoot.mForward + right * sample.mKick.mFoot.mSide
                + upward * sample.mKick.mFoot.mUp;
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg->mHip;
            input.mKneeBodyIndex = leg->mKnee;
            input.mFootBodyIndex = leg->mFoot;
            input.mTargetFootPosition = footNow + (target - footNow) * sample.mKickWeight;
            input.mPreferredBendDirection
                = (fwd * sample.mKick.mKneeForward + upward * sample.mKick.mKneeUp).NormalizedOr(fwd);
            input.mHingeGeometry = geometry;
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
        }
        if (sample.mTuckWeight > 0.0f && otherLeg
            && std::max({ otherLeg->mHip, otherLeg->mKnee, otherLeg->mFoot }) < drive.mBodyTransforms.size())
            if (const auto otherGeometry = mRagdoll->getHingeLegGeometry(otherLeg->mHip, otherLeg->mKnee, otherLeg->mFoot))
            {
                // The tuck's point is in this leg's own length; outward is
                // away from the kicking leg.
                const float scale = (otherGeometry->mUpperOffset.Length() + otherGeometry->mLowerOffset.Length()) / reach;
                const float outward = mKickRight ? -1.0f : 1.0f;
                const JPH::Vec3 otherHip = drive.mBodyTransforms[otherLeg->mHip].mTranslation;
                const JPH::Vec3 otherFoot = drive.mBodyTransforms[otherLeg->mFoot].mTranslation;
                const JPH::Vec3 target = otherHip
                    + (fwd * sample.mTuck.mFoot.mForward + right * (outward * sample.mTuck.mFoot.mSide)
                          + upward * sample.mTuck.mFoot.mUp)
                        * scale;
                RagdollCore::TwoBoneLegTargetInput input;
                input.mHipBodyIndex = otherLeg->mHip;
                input.mKneeBodyIndex = otherLeg->mKnee;
                input.mFootBodyIndex = otherLeg->mFoot;
                input.mTargetFootPosition = otherFoot + (target - otherFoot) * sample.mTuckWeight;
                input.mPreferredBendDirection
                    = (fwd * sample.mTuck.mKneeForward + upward * sample.mTuck.mKneeUp).NormalizedOr(fwd);
                input.mHingeGeometry = otherGeometry;
                RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), input);
            }
        // The leg's springs stay the jump's (the ground kick raises
        // Footfall's and puts them back; in the air they are not Footfall's
        // to restore): the foot's drive does the kicking.
    }

        void PassiveRagdollEntry::applyGetUpLunge(RagdollCore::RagdollPose& drive, float dt)
    {
        static const auto share_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GETUP_LUNGE", 0.55f); });
        static const auto& share = share_tuned.get();
        if (!(share > 0.0f) || !mControllerOutput
            || mControllerOutput->mMode != RagdollCore::ActiveControllerMode::GettingUp || !mRagdoll
            || !mPelvisBodyIndex || !mLeftLeg || !mRightLeg || !mCurrentPhysicsPoseCaptured || getPtr().isEmpty())
        {
            if (mActiveGetUpTrack != nullptr)
            {
                mActiveGetUpTrack = nullptr;
                mGetUpTrackPlayer.reset();
                mGetUpTrackElapsed = 0.0f;
            }
            if (!rollOwnsBody())
                clearTrackLatchedContacts();
            return;
        }
        const RagdollLegChain& rightLeg = *mRightLeg;
        const RagdollLegChain& leftLeg = *mLeftLeg;
        if (std::max({ rightLeg.mHip, rightLeg.mKnee, rightLeg.mFoot }) >= drive.mBodyTransforms.size())
            return;
        const auto rightGeom = mRagdoll->getHingeLegGeometry(rightLeg.mHip, rightLeg.mKnee, rightLeg.mFoot);
        const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        if (!rightGeom || !pelvis)
            return;
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        const float scale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
        const float reach = (rightGeom->mUpperOffset.Length() + rightGeom->mLowerOffset.Length()) * scale;
        const float height = static_cast<float>(pelvis->GetZ()) - getPtr().getRefData().getPosition().pos[2];
        // Kimodo `progress_at` for get-ups is height / standingPelvisHeight (~1.16 * legReach).
        float standingPelvisHeight = 1.16f * reach;
        if (*mPelvisBodyIndex < mReplayCreationSkeleton.mBones.size())
        {
            const float bindPelZ = mReplayCreationSkeleton.mBones[*mPelvisBodyIndex].mModelTransform.mTranslation.GetZ() * scale;
            if (bindPelZ > 0.5f * reach)
                standingPelvisHeight = bindPelZ;
        }
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forwardWorld(std::sin(yaw), std::cos(yaw), 0.0f);
        static const auto lungeTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_LUNGE_TRACE") != nullptr; });
        static const auto& lungeTrace = lungeTrace_tuned.get();
        // Classify fallen torso orientation once at get-up start so the track does not
        // flip mid-rise (Prone / Supine / LeftSide / RightSide).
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
        const bool supine = orient == RagdollCore::FallenOrientation::Supine;
        const bool leftSide = orient == RagdollCore::FallenOrientation::LeftSide;
        const bool rightSide = orient == RagdollCore::FallenOrientation::RightSide;
        // Real Kimodo RP-v1.2 MotionTrack get-up playback:
        // - Driven by MotionTrackPlayer so flat-height push-up keys advance smoothly on clock.
        // - Fades in over 0.15 s from get-up start (plays full hand-plant/push-up!), holds 1.0,
        //   and fades out smoothly over the final 15% of phase into standing.
        {
            if (!mActiveGetUpTrack)
            {
                const auto& lib = motionTrackLibrary();
                const bool armed = armWeaponInHand(1) || armShieldOn(0);
                bool tired = false;
                float agility = 40.0f;
                float acrobatics = 30.0f;
                if (const MWWorld::Ptr actorPtr = getPtr(); !actorPtr.isEmpty() && actorPtr.getClass().isActor())
                {
                    const auto& stats = actorPtr.getClass().getCreatureStats(actorPtr);
                    const float hpMax = std::max(1.0f, stats.getHealth().getModified());
                    const float fatMax = std::max(1.0f, stats.getFatigue().getModified());
                    tired = (stats.getHealth().getCurrent() / hpMax < 0.35f)
                        || (stats.getFatigue().getCurrent() / fatMax < 0.15f);
                    agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
                    acrobatics = actorPtr.getClass().isNpc()
                        ? actorPtr.getClass().getSkill(actorPtr, ESM::Skill::Acrobatics)
                        : agility;
                }
                if (supine)
                {
                    if (acrobatics >= 75.0f && agility >= 70.0f && !tired && !armed)
                        mActiveGetUpTrack = lib.find("kipup");
                    if (!mActiveGetUpTrack)
                        mActiveGetUpTrack = lib.find("getupback");
                }
                else if (tired && !armed)
                    mActiveGetUpTrack = lib.find("getuptired");
                else if (leftSide || rightSide)
                    mActiveGetUpTrack = lib.find("getupside");
                else if (armed)
                {
                    mActiveGetUpTrack = lib.find("getupcombat");
                    if (!mActiveGetUpTrack)
                        mActiveGetUpTrack = lib.find("getuparmed");
                }
                else
                    mActiveGetUpTrack = lib.find("getupfast");
                if (!mActiveGetUpTrack)
                    mActiveGetUpTrack = lib.find(supine ? "getupback" : "getupfront");
                if (mActiveGetUpTrack)
                {
                    mGetUpTrackPlayer.start(mActiveGetUpTrack);
                    mGetUpTrackElapsed = 0.0f;
                }
            }
            if (const RagdollCore::MotionTrackRig* rig = mActiveGetUpTrack ? ensureMotionTrackRig() : nullptr)
            {
                mGetUpTrackElapsed += std::max(0.0f, dt);
                const float heightShare = std::clamp(height / std::max(1.0f, standingPelvisHeight), 0.0f, 1.0f);
                const auto step = mGetUpTrackPlayer.step({ dt, heightShare, true, 1.0f });
                const auto smooth01 = [](float x) {
                    const float u = std::clamp(x, 0.0f, 1.0f);
                    return u * u * (3.0f - 2.0f * u);
                };
                const float fadeIn = smooth01(mGetUpTrackElapsed / 0.15f);
                const float fadeOut = 1.0f - smooth01((step.mS - 0.85f) / 0.15f);
                const float trackWeight = fadeIn * fadeOut;
                if (lungeTrace && (++mLungeTraceStep % 15) == 0)
                    Log(Debug::Info) << "RAGDOLL_LUNGE track=" << mActiveGetUpTrack->mName
                                     << " orient=" << RagdollCore::fallenOrientationName(orient)
                                     << " height=" << height << "/" << standingPelvisHeight
                                     << " s=" << step.mS << " weight=" << trackWeight
                                     << " applied=" << mGetUpLungeSteps;
                if (trackWeight > 0.01f)
                {
                    const RagdollCore::MotionTrackSample sample = mActiveGetUpTrack->sample(step.mS);
                    const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
                        1.0f,
                        1.0f,
                        (armWeaponInHand(0) || armShieldOn(0)) ? 0.0f : 1.0f,
                        (armWeaponInHand(1) || armShieldOn(1)) ? 0.0f : 1.0f,
                        1.0f,
                    };
                    if (RagdollCore::applyMotionTrackToPose(drive, *rig, sample, mask, trackWeight))
                    {
                        ++mGetUpLungeSteps;
                        applyTrackHandContacts(drive, sample, forwardWorld, reach, trackWeight);
                        return;
                    }
                }
                else
                    return;
            }
        }
        // Fallback procedural lunge when no MotionTrack is available.
        const float rise = std::clamp((height - 0.15f * reach) / (0.75f * reach), 0.0f, 1.0f);
        const float weight = std::sin(3.14159265f * rise);
        if (lungeTrace && (++mLungeTraceStep % 15) == 0)
            Log(Debug::Info) << "RAGDOLL_LUNGE height=" << height << " reach=" << reach << " weight=" << weight
                             << " applied=" << mGetUpLungeSteps;
        if (!(weight > 0.01f))
            return;
        const auto forward = mRagdoll->getModelVector(forwardWorld);
        if (!forward || forward->IsNearZero())
            return;
        const JPH::Vec3 modelForward = forward->Normalized();
        const auto upVec = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        const JPH::Vec3 modelUp = (upVec && !upVec->IsNearZero()) ? upVec->Normalized() : JPH::Vec3::sAxisZ();
        const float modelReach = reach / scale;
        // Lead leg: plant forward into a combat lunge with knee driven forward
        // (for LeftSide, swing right/top leg forward; for RightSide, swing left/top leg forward).
        const RagdollLegChain& leadLeg = rightSide ? leftLeg : rightLeg;
        const RagdollLegChain& trailLeg = rightSide ? rightLeg : leftLeg;
        const auto leadGeom = mRagdoll->getHingeLegGeometry(leadLeg.mHip, leadLeg.mKnee, leadLeg.mFoot);
        if (leadGeom && std::max({ leadLeg.mHip, leadLeg.mKnee, leadLeg.mFoot }) < drive.mBodyTransforms.size())
        {
            RagdollCore::TwoBoneLegTargetInput leadInput;
            leadInput.mHipBodyIndex = leadLeg.mHip;
            leadInput.mKneeBodyIndex = leadLeg.mKnee;
            leadInput.mFootBodyIndex = leadLeg.mFoot;
            const float lungeFwd = supine ? (0.48f * share) : share;
            const float lungeLift = supine ? (0.14f * modelReach * weight * (1.0f - rise)) : 0.0f;
            leadInput.mTargetFootPosition = drive.mBodyTransforms[leadLeg.mFoot].mTranslation
                + modelForward * (lungeFwd * modelReach * weight) + modelUp * lungeLift;
            leadInput.mPreferredBendDirection = modelForward;
            leadInput.mHingeGeometry = leadGeom;
            if (RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), leadInput))
                ++mGetUpLungeSteps;
        }

        // Trail leg: tuck underneath the hips (kneeling push-off on prone/side,
        // or tucked under-leg sweep on supine) before extending to standing.
        if (std::max({ trailLeg.mHip, trailLeg.mKnee, trailLeg.mFoot }) < drive.mBodyTransforms.size())
        {
            if (const auto trailGeom = mRagdoll->getHingeLegGeometry(trailLeg.mHip, trailLeg.mKnee, trailLeg.mFoot))
            {
                RagdollCore::TwoBoneLegTargetInput trailInput;
                trailInput.mHipBodyIndex = trailLeg.mHip;
                trailInput.mKneeBodyIndex = trailLeg.mKnee;
                trailInput.mFootBodyIndex = trailLeg.mFoot;
                const float earlyTuck = weight * (1.0f - 0.45f * rise);
                const float trailAlong = supine ? (0.10f * share) : (-0.28f * share);
                trailInput.mTargetFootPosition = drive.mBodyTransforms[trailLeg.mFoot].mTranslation
                    + modelForward * (trailAlong * modelReach * weight)
                    + modelUp * (0.20f * modelReach * earlyTuck);
                trailInput.mPreferredBendDirection = modelForward;
                trailInput.mHingeGeometry = trailGeom;
                RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), trailInput);
            }
        }

        // Orientation-aware ground-support hand push-off during early rise (4%..48% of leg reach):
        // - Prone: plant free hand forward-beside chest to push torso up with pelvis.
        // - Supine: post free hand BEHIND/beside hip to prop trunk upright into sit-up.
        // - Side: prop bottom-side free hand outward beside shoulder to press onto knee.
        const float handRise = std::clamp((height - 0.04f * reach) / (0.44f * reach), 0.0f, 1.0f);
        const float handWeight = std::sin(3.14159265f * handRise) * (1.0f - 0.45f * handRise);
        const bool useRightArm = rightSide && mRightArm && !armWeaponInHand(1) && !armShieldOn(1);
        const std::optional<RagdollArmChain>& braceArm = useRightArm ? mRightArm : mLeftArm;
        const float armSideSign = useRightArm ? 1.0f : -1.0f;
        if (handWeight > 0.02f && braceArm
            && std::max({ braceArm->mShoulder, braceArm->mElbow, braceArm->mHand }) < drive.mBodyTransforms.size())
        {
            const auto armGeom = mRagdoll->getHingeLegGeometry(braceArm->mShoulder, braceArm->mElbow, braceArm->mHand);
            const auto shoulderWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, braceArm->mShoulder);
            if (armGeom && shoulderWorld)
            {
                const JPH::Vec3 rightWorld(std::cos(yaw), -std::sin(yaw), 0.0f);
                const double floorZ = static_cast<double>(getPtr().getRefData().getPosition().pos[2]) + 5.0;
                const float handFwdOff = supine ? -16.0f : (leftSide || rightSide ? 6.0f : 14.0f);
                const float handSideOff = (supine ? 14.0f : (leftSide || rightSide ? 16.0f : 10.0f)) * armSideSign;
                const JPH::RVec3 plantWorld(
                    shoulderWorld->GetX() + static_cast<double>(forwardWorld.GetX() * handFwdOff + rightWorld.GetX() * handSideOff),
                    shoulderWorld->GetY() + static_cast<double>(forwardWorld.GetY() * handFwdOff + rightWorld.GetY() * handSideOff),
                    floorZ);
                if (const auto plantModel = mRagdoll->getModelPosition(plantWorld))
                {
                    const auto rightModelVec = mRagdoll->getModelVector(rightWorld);
                    const JPH::Vec3 modelRight = (rightModelVec && !rightModelVec->IsNearZero())
                        ? rightModelVec->Normalized()
                        : JPH::Vec3::sAxisX();
                    const JPH::Vec3 baseHand = drive.mBodyTransforms[braceArm->mHand].mTranslation;
                    RagdollCore::TwoBoneLegTargetInput armInput;
                    armInput.mHipBodyIndex = braceArm->mShoulder;
                    armInput.mKneeBodyIndex = braceArm->mElbow;
                    armInput.mFootBodyIndex = braceArm->mHand;
                    armInput.mTargetFootPosition = baseHand + (*plantModel - baseHand) * handWeight;
                    armInput.mPreferredBendDirection
                        = (-modelForward + modelRight * (0.55f * armSideSign) + modelUp * 0.25f)
                              .NormalizedOr(-modelForward);
                    armInput.mHingeGeometry = armGeom;
                    RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), armInput);
                }
            }
        }
    }

    namespace
    {
        // OPENMW_RAGDOLL_COMBAT_TRACK_LEAD = "lead, trunk torque, more, counterweight" of the heaviest strike: how far the body is ahead of
        // the weapon, as a share of the cut; the trunk's extra motor torque; how much larger than the clip the trunk
        // moves away from its guard; how far the hips go back for the trunk going forward (units per sine of the lean).
        // 0,0,0,0 = the clip as it is, in step with the hands.
        const std::array<float, 4>& strikeBodyLead()
        {
            static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
                std::array<float, 4> v{ 0.5f, 2.5f, 0.8f, 18.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_COMBAT_TRACK_LEAD"))
                    std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
                return v;
            });
            return value_tuned.get();
        }
    }

        auto PassiveRagdollEntry::resolveCombatMotionTrackOverlay() const -> CombatOverlayChoice
    {
        CombatOverlayChoice choice;
        static const auto overlayScale_tuned = RagdollCore::tuned<float>([] {
            return std::clamp(weaponDriveSetting("OPENMW_RAGDOLL_COMBAT_TRACK_OVERLAY", 1.0f), 0.0f, 1.5f);
        });
        const float scale = overlayScale_tuned.get();
        if (!(scale > 1e-3f) || !mPowered || !mRagdoll || mSoftRootToppled || mDying || mJumpAirborne
            || mRollPhase != RollPhase::None || !mControllerOutput
            || !RagdollCore::isDrivenControllerMode(mControllerOutput->mMode))
            return choice;

        const auto smooth01 = [](float x) {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        };
        const auto pingPongPhase = [&](float dur) {
            const float d = std::max(0.25f, dur);
            const float cyc = std::fmod(mStanceTrackClock, 2.0f * d) / d;
            return cyc <= 1.0f ? cyc : (2.0f - cyc);
        };

        const bool isPlayer = getPtr() == MWMechanics::getPlayer();
        const bool firstPerson = isPlayer && MWBase::Environment::get().getWorld()->isFirstPerson();
        const bool twoHanded = mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded;
        const bool bareFists = mHscActive && hscStriker().mFist;
        const bool leftArmFree = !twoHanded && !armWeaponInHand(0) && !armShieldOn(0);
        const bool rightArmFree = !mHscActive && !armWeaponInHand(1) && !armShieldOn(1);
        const auto& lib = motionTrackLibrary();

        // The battle stance's weight (6. below), also the floor of a strike's: a strike's clip starts and
        // ends in the same guard, so the two hand over at a weight both have. With each going to 0 on its
        // own the trunk jumped by the stance's whole weight at both ends of every swing (mWeaponStanceBlend
        // is already back at 1 when a recovery ends).
        const bool armedMelee = mHscActive && !bareFists && !rangedWeaponDrawn();
        const float horizSpeed = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
        const RagdollCore::MotionTrack* const stanceTrack
            = armedMelee && mWeaponStanceBlend > 0.01f
            ? lib.find(twoHanded ? "stance2hguard" : "stance1hshield")
            : nullptr;
        const float stanceBlend = stanceTrack
            ? smooth01(mWeaponStanceBlend) * mStanceFade.share(65.0f, 85.0f)
            : 0.0f;
        const float stanceTrunk = std::clamp((firstPerson ? 0.15f : 0.42f) * stanceBlend * scale, 0.0f, 0.70f);
        const float stanceLeftArm
            = leftArmFree ? std::clamp((firstPerson ? 0.15f : 0.46f) * stanceBlend * scale, 0.0f, 0.70f) : 0.0f;
        const auto takeStance = [&] {
            choice.mTrack = stanceTrack;
            choice.mS = pingPongPhase(stanceTrack->mDuration);
            choice.mTrunkWeight = stanceTrunk;
            choice.mStanceShare = stanceTrunk;
            choice.mFreeLeftArmWeight = stanceLeftArm;
            choice.mIsStance = true;
        };
        // A kick has its own clip; the stance only fades out under it (mWeaponStanceBlend falls in 0.08 s).
        if (kicking())
        {
            if (stanceBlend > 0.01f)
                takeStance();
            return choice;
        }

        // 1. Active melee strike (phase-locked to WheelPlanner Wind / Cut / Recover).
        //    RightArm and 2H/shield LeftArm stay strictly at 0 (owned by WheelPlanner / SupportGrip / ShieldGuard).
        //    No line yet: the weapon is being drawn, not swung.
        if (armedMelee && !mHscActiveLineName.empty()
            && (mAttackStage == AttackStage::Wind || mAttackStage == AttackStage::Cut
                || mAttackStage == AttackStage::Recover))
        {
            bool isRisingCounter = false;
            RagdollCore::StrikeTrackSelection sel;
            if (mHscStrikeFromRoll)
            {
                sel = RagdollCore::selectRisingStrikeMotionTrack(lib, twoHanded, mHscActiveLineName, true);
                isRisingCounter = sel.mTrack != nullptr;
            }
            if (!sel.mTrack)
                sel = RagdollCore::selectStrikeMotionTrack(lib, twoHanded, mHscActiveLineName, true);
            if (sel.mTrack)
            {
                RagdollCore::MotionStrikeStage stage = RagdollCore::MotionStrikeStage::Guard;
                float prog = 0.0f;
                float env = 1.0f;
                if (mAttackStage == AttackStage::Wind)
                {
                    stage = RagdollCore::MotionStrikeStage::Wind;
                    prog = std::clamp(mAttackWind, 0.0f, 1.0f);
                    // A click's whole wind-up is 4 steps: over 0.15 of it the weight came in one step.
                    env = smooth01(prog / (isRisingCounter ? 0.35f : 0.6f));
                }
                else if (mAttackStage == AttackStage::Cut)
                {
                    stage = RagdollCore::MotionStrikeStage::Cut;
                    prog = std::clamp(mAttackCut, 0.0f, 1.0f);
                    env = 1.0f;
                }
                else
                {
                    stage = RagdollCore::MotionStrikeStage::Recover;
                    prog = std::clamp(mHscRecoverElapsed / std::max(0.12f, mHscReturnTime), 0.0f, 1.0f);
                    env = 1.0f - smooth01((prog - 0.65f) / 0.35f);
                }
                // `risecut*` starts folded low (coming from RollPhase::Rise / duckslip),
                // so do not floor it with upright stance weight until Recover brings it home.
                const float floorTrunk = (isRisingCounter && mAttackStage != AttackStage::Recover) ? 0.0f : stanceTrunk;
                const float floorLeftArm
                    = (isRisingCounter && mAttackStage != AttackStage::Recover) ? 0.0f : stanceLeftArm;
                if (env > 0.01f || floorTrunk > 0.01f)
                {
                    choice.mTrack = sel.mTrack;
                    // The body goes before the weapon. A trunk needs about 0.1 s to get moving, and a click's whole
                    // cut is that long: in step with the hands it bent after the hammer had landed (filmed 12-16).
                    float bodyProg = prog;
                    if (const float lead = isRisingCounter ? 0.0f : strikeBodyLead()[0] * strikeHeaviness(); lead > 0.0f)
                    {
                        const float late = 0.30f * lead; // how far into the recovery the body is when the cut ends
                        if (stage == RagdollCore::MotionStrikeStage::Wind)
                        {
                            // Through the wind-up early, and already dropping when the weapon starts down.
                            const float u = prog * (1.0f + lead);
                            if (u > 1.0f)
                                stage = RagdollCore::MotionStrikeStage::Cut;
                            bodyProg = u > 1.0f ? u - 1.0f : u;
                        }
                        else if (stage == RagdollCore::MotionStrikeStage::Cut)
                        {
                            const float u = prog + lead;
                            if (u > 1.0f)
                                stage = RagdollCore::MotionStrikeStage::Recover;
                            bodyProg = u > 1.0f ? (u - 1.0f) / lead * late : u;
                        }
                        else
                            bodyProg = late + prog * (1.0f - late);
                    }
                    choice.mS = sel.mTrack->strikePhase(stage, bodyProg);
                    choice.mMirrorX = sel.mMirrorX;
                    float strikeTrunkWeight = (firstPerson ? 0.22f : strikeCommitment().first) * env * scale;
                    if (mWeapon && mWeapon->mAttached && mWeapon->mWideSpearGrip)
                    {
                        const float recentRun = std::max({ horizSpeed,
                            std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
                            mStopTravelSpeed });
                        const float runFade = std::clamp((recentRun - 140.0f) / 80.0f, 0.0f, 1.0f);
                        strikeTrunkWeight *= 1.0f - 0.78f * runFade;
                    }
                    choice.mStrikeShare = std::clamp(strikeTrunkWeight, 0.0f, 0.90f);
                    choice.mStanceShare = floorTrunk;
                    choice.mTrunkWeight = std::max(choice.mStrikeShare, floorTrunk);
                    choice.mFreeLeftArmWeight = std::max(floorLeftArm,
                        leftArmFree ? std::clamp((firstPerson ? 0.22f : 0.60f) * env * scale, 0.0f, 0.85f) : 0.0f);
                    choice.mIsStrike = true;
                    return choice;
                }
            }
        }

        // 1b. Stationary combat duck-slip weave under high horizontal swings.
        if (mDuckSlipTimer > 0.0f && mDuckSlipDuration > 1e-3f)
        {
            if (const auto* track = lib.find("duckslip"))
            {
                const float u = 1.0f - std::clamp(mDuckSlipTimer / mDuckSlipDuration, 0.0f, 1.0f);
                const float env = smooth01(u / 0.16f) * (1.0f - smooth01((u - 0.72f) / 0.28f));
                if (env > 0.01f || stanceTrunk > 0.01f)
                {
                    choice.mTrack = track;
                    choice.mS = u;
                    choice.mStanceShare = stanceTrunk;
                    choice.mTrunkWeight
                        = std::max(stanceTrunk, std::clamp((firstPerson ? 0.22f : 0.62f) * env * scale, 0.0f, 0.85f));
                    choice.mFreeLeftArmWeight = std::max(stanceLeftArm,
                        leftArmFree ? std::clamp((firstPerson ? 0.20f : 0.55f) * env * scale, 0.0f, 0.80f) : 0.0f);
                    choice.mFreeRightArmWeight
                        = rightArmFree ? std::clamp((firstPerson ? 0.20f : 0.55f) * env * scale, 0.0f, 0.80f) : 0.0f;
                    return choice;
                }
            }
        }

        // 2. Reactive shield block impact brace (trunk absorbs shock; shield & weapon hands stay owned).
        //    Start from wind_peak (contact moment) so impact brace reacts immediately instead of replaying pre-contact wind-up.
        //    SHIELD_CLIPS: the blow's own clip first (held high, mid or low; braced mid, high, left
        //    or right; beaten), from the blow on: these clips are cut at the blow.
        if (mShieldBraceTrack && mShieldBraceTimer > 0.0f && mShieldBraceLength > 1e-3f)
        {
            const float u = 1.0f - std::clamp(mShieldBraceTimer / mShieldBraceLength, 0.0f, 1.0f);
            const float env = smooth01(u / 0.10f) * (1.0f - smooth01((u - 0.65f) / 0.35f));
            if (env > 0.01f)
            {
                choice.mTrack = mShieldBraceTrack;
                // The clip is longer than the reaction: its first part, where the blow is taken.
                choice.mS = std::clamp(u * mShieldBraceLength / std::max(0.2f, mShieldBraceTrack->mDuration), 0.0f, 1.0f);
                choice.mTrunkWeight
                    = std::clamp((firstPerson ? 0.24f : mShieldBraceWeight) * env * scale, 0.0f, 0.85f);
                return choice;
            }
        }
        if (mShieldBlockTrackTimer > 0.0f)
        {
            if (const auto* track = lib.find("shieldblockhit"))
            {
                const float u = 1.0f - std::clamp(mShieldBlockTrackTimer / 0.42f, 0.0f, 1.0f);
                const float env = smooth01(u / 0.15f) * (1.0f - smooth01((u - 0.70f) / 0.30f));
                if (env > 0.01f)
                {
                    const float startS = track->mWindPeakS.value_or(0.0f);
                    choice.mTrack = track;
                    choice.mS = startS + (1.0f - startS) * u;
                    choice.mTrunkWeight = std::clamp((firstPerson ? 0.24f : 0.55f) * env * scale, 0.0f, 0.85f);
                    return choice;
                }
            }
        }

        // 3. Reactive blade-clash / parry recoil (start at wind_peak contact moment).
        if (mParryRecoilTrackTimer > 0.0f)
        {
            if (const auto* track = lib.find("parryrecoil"))
            {
                const float u = 1.0f - std::clamp(mParryRecoilTrackTimer / 0.38f, 0.0f, 1.0f);
                const float env = smooth01(u / 0.15f) * (1.0f - smooth01((u - 0.70f) / 0.30f));
                if (env > 0.01f)
                {
                    const float startS = track->mWindPeakS.value_or(0.0f);
                    choice.mTrack = track;
                    choice.mS = startS + (1.0f - startS) * u;
                    choice.mTrunkWeight = std::clamp((firstPerson ? 0.22f : 0.52f) * env * scale, 0.0f, 0.85f);
                    choice.mFreeLeftArmWeight
                        = leftArmFree ? std::clamp((firstPerson ? 0.20f : 0.55f) * env * scale, 0.0f, 0.85f) : 0.0f;
                    return choice;
                }
            }
        }

        // 4. Spell cast torso & free-arm follow-through (start near cut_end release moment).
        if (mCastTrackTimer > 0.0f)
        {
            if (const auto* track = lib.find("casttarget"))
            {
                const float u = 1.0f - std::clamp(mCastTrackTimer / 0.55f, 0.0f, 1.0f);
                const float env = smooth01(u / 0.15f) * (1.0f - smooth01((u - 0.72f) / 0.28f));
                if (env > 0.01f)
                {
                    const float startS = track->mCutEndS
                        ? std::max(track->mWindPeakS.value_or(0.0f), *track->mCutEndS - 0.08f)
                        : track->mWindPeakS.value_or(0.0f);
                    choice.mTrack = track;
                    choice.mS = startS + (1.0f - startS) * u;
                    choice.mTrunkWeight = std::clamp((firstPerson ? 0.20f : 0.52f) * env * scale, 0.0f, 0.85f);
                    choice.mFreeLeftArmWeight
                        = (!mHscActive && leftArmFree) ? std::clamp(0.55f * env * scale, 0.0f, 0.80f) : 0.0f;
                    choice.mFreeRightArmWeight
                        = rightArmFree ? std::clamp(0.55f * env * scale, 0.0f, 0.80f) : 0.0f;
                    return choice;
                }
            }
        }

        // 5. Stealth crouch-down transition and stationary crouched idle poise.
        if (!mStaggerPosture.active() && !mHitStun.active() && mWasCrouchedForTrack)
        {
            if (mCrouchDownTrackTimer > 0.0f)
            {
                if (const auto* track = lib.find("crouchdown"))
                {
                    const float u = 1.0f - std::clamp(mCrouchDownTrackTimer / 0.48f, 0.0f, 1.0f);
                    const float env = smooth01(u / 0.15f) * (1.0f - smooth01((u - 0.72f) / 0.28f));
                    if (env > 0.01f)
                    {
                        choice.mTrack = track;
                        choice.mS = u;
                        choice.mTrunkWeight = std::clamp((firstPerson ? 0.14f : 0.48f) * env * scale, 0.0f, 0.75f);
                        choice.mFreeLeftArmWeight
                            = (!mHscActive && leftArmFree) ? std::clamp(0.38f * env * scale, 0.0f, 0.65f) : 0.0f;
                        choice.mFreeRightArmWeight
                            = rightArmFree ? std::clamp(0.38f * env * scale, 0.0f, 0.65f) : 0.0f;
                        return choice;
                    }
                }
            }
            if (horizSpeed < 30.0f)
            {
                if (const auto* track = lib.find("crouchidle"))
                {
                    const float fade = smooth01((30.0f - horizSpeed) / 15.0f);
                    if (fade > 0.01f)
                    {
                        choice.mTrack = track;
                        choice.mS = pingPongPhase(track->mDuration);
                        choice.mTrunkWeight = std::clamp((firstPerson ? 0.12f : 0.42f) * fade * scale, 0.0f, 0.70f);
                        choice.mFreeLeftArmWeight
                            = (!mHscActive && leftArmFree) ? std::clamp(0.32f * fade * scale, 0.0f, 0.55f) : 0.0f;
                        choice.mFreeRightArmWeight
                            = rightArmFree ? std::clamp(0.32f * fade * scale, 0.0f, 0.55f) : 0.0f;
                        return choice;
                    }
                }
            }
        }

        // 6. Armed idle battle guard stance (1H+shield or 2H guard), fading cleanly into movement.
        //    Also while the weapon is being drawn (no line yet), so it comes in with mWeaponStanceBlend.
        if (stanceBlend > 0.01f && (mAttackStage == AttackStage::Guard || mHscActiveLineName.empty()))
            takeStance();

        return choice;
    }

        void PassiveRagdollEntry::applyCombatMotionTrackOverlay(
        RagdollCore::RagdollPose& pose, const CombatOverlayChoice& choice)
    {
        if (!choice.mTrack || !(choice.mTrunkWeight > 1e-3f || choice.mFreeLeftArmWeight > 1e-3f
                                || choice.mFreeRightArmWeight > 1e-3f))
            return;
        const auto* rig = ensureMotionTrackRig();
        if (!rig)
            return;
        RagdollCore::MotionTrackSample sample = choice.mTrack->sample(choice.mS);
        if (choice.mMirrorX)
            sample = RagdollCore::mirrorMotionTrackSampleX(sample);
        if (choice.mIsStrike)
        {
            // Fold the strike clip's pelvis hip-hinge pitch & roll (relative to guard,
            // zero yaw) into the spine direction so overhead wind-up lean-back and
            // downward follow-through bow transfer cleanly even with an upright pelvis.
            RagdollCore::MotionTrackSample guard = choice.mTrack->sample(1.0f);
            if (choice.mMirrorX)
                guard = RagdollCore::mirrorMotionTrackSampleX(guard);
            const JPH::Quat dqRoot = (sample.mRootOrientation * guard.mRootOrientation.Conjugated()).Normalized();
            const JPH::Vec3 upNow = (dqRoot * JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisZ());
            const float tiltAng = std::acos(std::clamp(upNow.GetZ(), -1.0f, 1.0f));
            if (tiltAng > 1e-3f && upNow.GetZ() > 0.35f)
            {
                const float clampedAng = std::min(tiltAng, osg::DegreesToRadians(16.0f));
                const JPH::Vec3 axis = JPH::Vec3::sAxisZ().Cross(upNow).NormalizedOr(JPH::Vec3::sAxisX());
                const JPH::Quat rootTilt = JPH::Quat::sRotation(axis, clampedAng);
                auto& sp = sample.mBalls[static_cast<std::size_t>(RagdollCore::MotionBallJoint::Spine)];
                sp.mDirection = (rootTilt * sp.mDirection).NormalizedOr(sp.mDirection);
            }
            // A heavy blow is larger than the clip: further from the guard along the clip's own way (the actor held
            // no weight; filmed, its whole fold is 18 degrees).
            if (const float more = strikeBodyLead()[2] * strikeHeaviness() * mStrikeFooting;
                more > 0.0f && !mHscStrikeFromRoll) // a rising cut starts folded already
            {
                constexpr std::size_t spine = static_cast<std::size_t>(RagdollCore::MotionBallJoint::Spine);
                auto& sp = sample.mBalls[spine];
                const auto& home = guard.mBalls[spine];
                JPH::Vec3 axis;
                float angle = 0.0f;
                JPH::Quat::sFromTo(home.mDirection, sp.mDirection).GetAxisAngle(axis, angle);
                if (angle > 1e-3f && angle < 1.5f)
                    sp.mDirection = (JPH::Quat::sRotation(axis, std::min(angle * (1.0f + more), std::max(angle, 0.80f)))
                        * home.mDirection)
                                        .NormalizedOr(sp.mDirection);
                sp.mTwist = home.mTwist + (sp.mTwist - home.mTwist) * (1.0f + 0.5f * more);
            }
        }
        const std::array<float, RagdollCore::sMotionLimbChannelCount> mask{
            0.0f,
            0.0f,
            choice.mFreeLeftArmWeight,
            choice.mFreeRightArmWeight,
            choice.mTrunkWeight,
        };
        RagdollCore::applyMotionTrackToPose(pose, *rig, sample, mask, 1.0f, /*preserveHeadGaze=*/true);
    }

    // A shortsword (8) gives the least, a claymore (27) all of it; two hands never less than half.
        auto PassiveRagdollEntry::strikeHeaviness() const -> float
    {
        const auto& own = hscStriker();
        return own.mFist ? 0.0f : std::clamp((own.mWeight - 8.0f) / 19.0f, own.mTwoHanded ? 0.5f : 0.0f, 1.0f);
    }

        auto PassiveRagdollEntry::strikeCommitment() const -> std::pair<float, float>
    {
        // OPENMW_RAGDOLL_COMBAT_TRACK_STRIKE = "trunk light, trunk heavy, hips light, hips heavy" (0,0,0,0 = the arms alone).
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 0.45f, 0.85f, 0.40f, 1.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_COMBAT_TRACK_STRIKE"))
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            return v;
        });
        const auto& v = value_tuned.get();
        const float heavy = strikeHeaviness();
        // Off balance (mStrikeSettled 0) no weapon gets more than the 0.48 and 0.45 that nobody ever fell with.
        const auto held = [this](float full, float loose) {
            return full > loose ? loose + (full - loose) * mStrikeSettled : full;
        };
        return { held(v[0] + (v[1] - v[0]) * heavy, 0.48f), held(v[2] + (v[3] - v[2]) * heavy, 0.45f) };
    }

        void PassiveRagdollEntry::stepCombatOverlayHips(float duration)
    {
        // OPENMW_RAGDOLL_COMBAT_TRACK_HIPS = the stance's share of the clip's own pelvis movement (0 = off; a strike's
        // is strikeCommitment's).
        static const auto stanceHips_tuned = RagdollCore::tuned<float>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_COMBAT_TRACK_HIPS", 1.5f); });
        const float stanceHips = stanceHips_tuned.get();
        float most = 9.0f, rate = 14.0f;
        // A trunk thrown past the toes with a hammer ahead of it took the fighter off their feet (duel footwork,
        // 12-16): the larger part of the swing needs room between the balance point and the edge of the feet.
        {
            // Planted feet get all of it, a walk through the swing (130 u/s, the feet crossing) none.
            const float walking = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
            // A dodge, a stagger or a catch step takes the feet away from under a trunk still thrown forward: nimble
            // duelists lost their balance within a second of a cut, jumping back out of it (ROLL-02, 12-16).
            const bool busy = mDodgeTime > 0.0f || rollOwnsBody() || mStaggerPosture.active() || mHitStun.active()
                || stumbleCatching() || mSoftRootStumbleTime > 0.0f
                || (mControllerOutput && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
            const float settled = !busy && mSituationKnown && mSituation.mSupported && !mSituation.mAirborne
                ? std::clamp((mSituation.mCaptureMargin + 1.0f) / 7.0f, 0.0f, 1.0f)
                : 0.0f;
            const float footing = settled * std::clamp(1.0f - (walking - 50.0f) / 70.0f, 0.0f, 1.0f);
            const auto follow = [duration](float& value, float wanted) {
                value += (wanted - value) * std::clamp(duration * (wanted < value ? 25.0f : 3.5f), 0.0f, 1.0f);
            };
            follow(mStrikeSettled, settled);
            follow(mStrikeFooting, footing);
        }
        CombatOverlayHips want;
        const CombatOverlayChoice choice = resolveCombatMotionTrackOverlay();
        if (choice.mTrack && (choice.mIsStance || choice.mIsStrike) && !kicking() && mLeftLeg)
        {
            const auto leg = mRagdoll->getHingeLegGeometry(mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot);
            const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
            const float reach = leg && unit ? (leg->mUpperOffset.Length() + leg->mLowerOffset.Length()) * unit->Length() : 0.0f;
            RagdollCore::MotionTrackSample now = choice.mTrack->sample(choice.mS);
            RagdollCore::MotionTrackSample guard = choice.mTrack->sample(1.0f); // every combat clip ends in its guard
            if (choice.mMirrorX)
            {
                now = RagdollCore::mirrorMotionTrackSampleX(now);
                guard = RagdollCore::mirrorMotionTrackSampleX(guard);
            }
            // As much as the overlay itself has come in (0.42 and strikeCommitment().first: full third-person weights).
            const float speed = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
            float shiftShare = std::clamp(choice.mTrunkWeight / 0.42f, 0.0f, 1.0f) * stanceHips;
            float dropShare = shiftShare;
            if (choice.mIsStrike)
            {
                const auto [trunk, strikeHips] = strikeCommitment();
                if (const float extra = strikeBodyLead()[1] * strikeHeaviness(); extra > 0.0f && !rollOwnsBody())
                    setRollTrunkStrength(
                        1.0f + extra * mStrikeFooting * std::clamp(choice.mStrikeShare / std::max(trunk, 0.1f), 0.0f, 1.0f));
                const float baseShare = std::clamp(choice.mTrunkWeight / std::max(trunk, 0.1f), 0.0f, 1.0f) * strikeHips;
                // Fade horizontal pelvis shift while stepping so moving feet stay stable,
                // but keep knee-sit hip drop active through combat walking speeds (fading only into sprints).
                shiftShare = baseShare * std::clamp(1.0f - (speed - 60.0f) / 90.0f, 0.0f, 1.0f);
                dropShare = baseShare * std::clamp(1.0f - (speed - 180.0f) / 80.0f, 0.0f, 1.0f)
                    * (0.45f + 0.55f * mStrikeFooting);
                most = 9.0f + 5.0f * std::clamp(strikeHips, 0.0f, 1.0f);
                rate = 24.0f; // a click's cut is over in 0.1 s
            }
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 moved = (now.mTravel - guard.mTravel) * (reach * shiftShare);
            want.mShift = JPH::Vec3(std::cos(yaw), -std::sin(yaw), 0.0f) * moved.GetX()
                + JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f) * moved.GetY();
            // The hips go back as the trunk goes over, as anyone's do: the weight stays over the feet.
            if (const float back = strikeBodyLead()[3] * strikeHeaviness();
                choice.mIsStrike && back > 0.0f && mCombatCommandedTorsoUp)
            {
                const JPH::Vec3 over(mCombatCommandedTorsoUp->GetX(), mCombatCommandedTorsoUp->GetY(), 0.0f);
                if (const float lean = over.Length(); lean > 0.17f) // 10 degrees: the guard's own
                    want.mShift -= over * (back * (lean - 0.17f) / lean);
            }
            if (const float length = want.mShift.Length(); length > most)
                want.mShift *= most / length; // the feet stay where they are
            want.mDrop = std::clamp((guard.mPelvisZ - now.mPelvisZ) * reach * dropShare, 0.0f, 14.0f);
            if (choice.mIsStance)
            {
                const JPH::Vec3 facing = (now.mRootOrientation * guard.mRootOrientation.Conjugated()) * JPH::Vec3::sAxisY();
                want.mTurn = shiftShare * std::clamp(std::atan2(facing.GetX(), facing.GetY()), -0.3f, 0.3f);
            }
        }
        // Eased: a swing can begin anywhere in the stance's sway.
        const float k = std::clamp(duration * rate, 0.0f, 1.0f);
        mCombatHips.mShift += (want.mShift - mCombatHips.mShift) * k;
        mCombatHips.mDrop += (want.mDrop - mCombatHips.mDrop) * k;
        mCombatHips.mTurn += (want.mTurn - mCombatHips.mTurn) * k;
    }

        auto PassiveRagdollEntry::armSolveBase(const RagdollCore::RagdollPose& base) -> const RagdollCore::RagdollPose&
    {
        const bool playerShieldSteer = mShield && mGuardActive && getPtr() == MWMechanics::getPlayer();
        if (!mHscActive && !playerShieldSteer && resolveCombatMotionTrackOverlay().mTrack == nullptr)
            return base;
        mArmSolveBase = base;
        applySwingBodyPose(mArmSolveBase);
        return mArmSolveBase;
    }

        void PassiveRagdollEntry::applySwingBodyPose(RagdollCore::RagdollPose& pose)
    {
        const CombatOverlayChoice combatOverlay = resolveCombatMotionTrackOverlay();
        const bool recordStep = &pose != &mArmSolveBase;
        if (recordStep)
        {
            mRecordedStanceWeight = combatOverlay.mStanceShare;
            mRecordedStanceTurnDeg = 0.0f;
        }
        const bool hasCombatOverlay = combatOverlay.mTrack != nullptr;
        const bool halfSword = mHscActive;
        const bool shieldSteerTurn = mShield && mGuardActive && getPtr() == MWMechanics::getPlayer();
        const auto shieldSteer = shieldSteerTurn
            ? RagdollCore::computeShieldSteerPose(mShieldSmoothX, mShieldSmoothY)
            : RagdollCore::ShieldSteerPose{};
        // A clip punch's turn (FIST_POWER), the hips leading.
        const bool fistTurn = !halfSword && (!mWeapon || !mWeapon->mAttached) && std::abs(mFistTwist) > 1e-3f;
        float bodyTwist = (halfSword ? mHscTwist : fistTurn ? mFistTwist : 0.0f)
            + (shieldSteerTurn ? shieldSteer.mSpineTwist : 0.0f);
        float leadTwist = (halfSword ? mHscTwistLead : fistTurn ? 1.3f * mFistTwist : bodyTwist)
            + (shieldSteerTurn ? 0.65f * shieldSteer.mSpineTwist : 0.0f);
        float bodyLean = halfSword ? mHscLean : 0.0f;
        // Positive = the sword (right) shoulder up.
        float bodyRoll = (halfSword ? mHscRoll : 0.0f) + (shieldSteerTurn ? shieldSteer.mSpineRoll : 0.0f);
        // The trunk's hand-over (the body arbiter): when hand control
        // lets go of a turned chest (a sheathe, a fall, a change of weapon),
        // the turn eases out over about 0.2 s instead of vanishing in one
        // step. OPENMW_RAGDOLL_TRUNK_HANDOFF=0 = off.
        static const auto trunkHandoff_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_TRUNK_HANDOFF", 1.0f) > 0.0f; });
        static const auto& trunkHandoff = trunkHandoff_tuned.get();
        // AERIAL-01: a strike's coil and opening in a jump and a flying
        // kick's lean back (stepAerialStrike), on top of the weapon's own
        // turn - or alone, with the hands down. Zero outside a jump.
        const float aerialTwist = mAerialWeight * mAerialSample.mTwist;
        const float aerialLead = mAerialWeight * mAerialSample.mTwistLead;
        // The shapes' pitch is forward-positive, the lean here bends back.
        const float aerialLean = -(mAerialWeight * mAerialSample.mPitch + mAerialKickPitch);
        const bool aerialTrunk = std::abs(aerialTwist) + std::abs(aerialLead) + std::abs(aerialLean) > 1e-4f;
        const bool owned = halfSword || fistTurn || shieldSteerTurn;
        bool applyProceduralSpine = true;
        if (owned)
        {
            // A take-over eases in the same way (HANDOFF-01: the staff's
            // draw jumped the hand 2.3 against a run p99 of 1.7 when the
            // tip controller's turn came in at once).
            const BodyOwner owner = (halfSword || shieldSteerTurn) ? BodyOwner::HandControl : BodyOwner::Tip;
            if (mBodyOwner[ChannelTrunk] != owner && mBodyOwner[ChannelTrunk] != BodyOwner::Handoff)
                mTrunkTakeover = 0.0f;
            if (trunkHandoff && mTrunkTakeover < 0.2f)
            {
                mTrunkTakeover += mArmStepDuration;
                const float u = std::clamp(mTrunkTakeover / 0.2f, 0.0f, 1.0f), k = u * u * (3.0f - 2.0f * u);
                bodyTwist *= k;
                leadTwist *= k;
                bodyLean *= k;
                bodyRoll *= k;
            }
            claimBody(ChannelTrunk, owner);
            claimBody(ChannelHead, owner);
            mTrunkLast = { bodyTwist, leadTwist, bodyLean, bodyRoll };
        }
        else
        {
            const float magnitude = std::abs(mTrunkLast[0]) + std::abs(mTrunkLast[1]) + std::abs(mTrunkLast[2])
                + std::abs(mTrunkLast[3]);
            if (!trunkHandoff || magnitude < 1e-3f || !mPowered)
            {
                mTrunkLast = {};
                if (mBodyOwner[ChannelTrunk] == BodyOwner::HandControl || mBodyOwner[ChannelTrunk] == BodyOwner::Tip
                    || mBodyOwner[ChannelTrunk] == BodyOwner::Handoff)
                {
                    claimBody(ChannelTrunk, BodyOwner::Animation);
                    claimBody(ChannelHead, BodyOwner::Animation);
                }
                // AERIAL-01: nothing of the weapon's is left on the trunk;
                // the jump's own shape or a combat MotionTrack overlay still goes in below.
                if (!aerialTrunk)
                    applyProceduralSpine = false;
            }
            else
            {
                const float decay = std::exp(-mArmStepDuration / 0.07f);
                for (float& value : mTrunkLast)
                    value *= decay;
                bodyTwist = mTrunkLast[0];
                leadTwist = mTrunkLast[1];
                bodyLean = mTrunkLast[2];
                bodyRoll = mTrunkLast[3];
                claimBody(ChannelTrunk, BodyOwner::Handoff);
                claimBody(ChannelHead, BodyOwner::Handoff);
            }
        }
        bodyTwist += aerialTwist;
        leadTwist += aerialLead;
        bodyLean += aerialLean;
        if (combatOverlay.mIsStrike && combatOverlay.mStrikeShare > 1e-3f)
        {
            // Harmonize WheelPlanner chest twist with Kimodo's TrunkHead strike twist
            // so the two layers complement each other instead of double-rotating.
            const float keep = 1.0f - 0.35f * std::clamp(combatOverlay.mStrikeShare / 0.48f, 0.0f, 1.0f);
            bodyTwist *= keep;
            leadTwist *= keep;
        }
        if (applyProceduralSpine && mRagdoll && !mSpineBodyIndices.empty())
        {
            const TipFrame frame = tipFrame();
            const auto up = mRagdoll->getModelVector(frame.mUp);
            const auto right = mRagdoll->getModelVector(frame.mRight);
            const auto forward = mRagdoll->getModelVector(frame.mForward);
            if (up && right && forward)
            {
                // K2_FIST_STANCE: bare fists adopt the active unarmed stance's
                // shoulder angle, forward lean, and combo bob-and-weave cadence.
                {
                    const bool isPlayer = getPtr() == MWMechanics::getPlayer();
                    const bool bareFists = halfSword && hscStriker().mFist;
                    const auto& stanceProf = RagdollCore::unarmedStanceProfile(unarmedStance());
                    const bool stance = bareFists && (isPlayer || mHscActive)
                        && (k2FistStance()[1] > 0.0f || k2FistStance()[2] > 0.0f) && mLeftArm && mRightArm
                        && mLeftArm->mShoulder < pose.mBodyTransforms.size()
                        && mRightArm->mShoulder < pose.mBodyTransforms.size();
                    mFistStanceBlend = stance ? std::min(1.0f, mFistStanceBlend + mArmStepDuration / 0.25f) : 0.0f;
                    if (!stance)
                        mFistStanceTrim = 0.0f;
                    if (mFistBobTimer > 0.0f)
                        mFistBobTimer = std::max(0.0f, mFistBobTimer - mArmStepDuration);
                    if (stance)
                    {
                        // Dynamic switch-hitter stance for the player: smoothly pivots between
                        // -16 deg (Orthodox) and +16 deg (Southpaw) in idle guard, and fades to
                        // 0 deg during active punches/coils so BOTH left and right shoulders get
                        // full symmetric hip-to-shoulder drive without fighting a fixed bias!
                        const float stanceYawDeg = isPlayer
                            ? mFistSwitchOut.mStanceYawDegrees
                            : (mFistOut.mAnyAttacking ? 0.0f : stanceProf.mStanceYawDeg);
                        const float stanceYawRad = osg::DegreesToRadians(stanceYawDeg);
                        const float actorShare = isPlayer ? 1.0f : 0.65f;
                        const JPH::Vec3 line = pose.mBodyTransforms[mRightArm->mShoulder].mTranslation
                            - pose.mBodyTransforms[mLeftArm->mShoulder].mTranslation;
                        const float across = line.Dot(right->Normalized()), along = line.Dot(forward->Normalized());
                        const float flat = std::hypot(across, along);
                        if (flat > 1e-3f && std::isfinite(flat))
                        {
                            mFistStanceTrim = 0.0f;
                            const float horizSpeed
                                = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
                            const float moveFade = isPlayer
                                ? 1.0f
                                : (1.0f - 0.55f * std::clamp(horizSpeed / 160.0f, 0.0f, 1.0f));
                            const float yawCancel = isPlayer ? 0.95f : k2FistStance()[1];
                            const float rollCancel = isPlayer ? 0.95f : k2FistStance()[2];
                            const float blend = mFistStanceBlend * mFistStanceBlend * (3.0f - 2.0f * mFistStanceBlend);
                            const float turn = std::clamp(std::atan2(along, across) - stanceYawRad, -0.55f, 0.55f)
                                * yawCancel * blend * actorShare * moveFade;
                            bodyTwist += turn;
                            leadTwist += turn;
                            const float tilt = std::clamp(std::atan2(line.Dot(up->Normalized()), flat), -0.25f, 0.25f);
                            bodyRoll -= tilt * rollCancel * blend * actorShare * moveFade;
                            // Subtle athletic stance poise (clamped so walking never folds forward)
                            bodyLean += std::clamp(isPlayer ? 0.015f : stanceProf.mStanceLean, -0.04f, 0.06f)
                                * blend * actorShare * moveFade;
                            // Subtle combo rhythm without bowing the spine forward
                            if (mFistBobTimer > 0.0f)
                            {
                                const float bob = std::sin(osg::PIf * std::clamp(mFistBobTimer / 0.24f, 0.0f, 1.0f));
                                bodyRoll += std::clamp(mFistBobLateral, -0.04f, 0.04f) * bob * actorShare;
                                bodyLean += std::clamp(mFistForwardDip, -0.02f, 0.03f) * bob * actorShare * moveFade;
                            }
                        }
                    }
                    // Armed melee bladed battle stance: angle the lead/shield shoulder
                    // slightly forward and coil the weapon hip back while in ready guard
                    // (matching the left-foot-forward bladed foot shape), fading cleanly
                    // to 0 the instant a wind-up/cut, kick, or sprint starts so swings stay pure.
                    const bool armedGuard = halfSword && !bareFists && !rangedWeaponDrawn() && !kicking()
                        && mAttackStage != AttackStage::Wind && mAttackStage != AttackStage::Cut;
                    if (armedGuard)
                        mWeaponStanceBlend = std::min(1.0f, mWeaponStanceBlend + mArmStepDuration / 0.22f);
                    else
                        mWeaponStanceBlend = std::max(0.0f, mWeaponStanceBlend - mArmStepDuration / 0.08f);
                    if (mWeaponStanceBlend > 0.01f)
                    {
                        const float moveFade = mStanceFade.turnShare(85.0f, 100.0f);
                        const float blend = mWeaponStanceBlend * mWeaponStanceBlend * (3.0f - 2.0f * mWeaponStanceBlend) * moveFade;
                        const float stanceShare
                            = 1.0f - 0.70f * std::clamp(combatOverlay.mStanceShare / 0.42f, 0.0f, 1.0f);
                        const float targetYawRad = (isPlayer ? 0.22f : (shieldActive() ? 0.30f : 0.26f)) * stanceShare;
                        const float addedTurnRad = targetYawRad * blend;
                        bodyTwist += addedTurnRad;
                        leadTwist += addedTurnRad * 0.65f;
                        if (recordStep)
                            mRecordedStanceTurnDeg = osg::RadiansToDegrees(addedTurnRad);
                    }
                }
                const float recentRunSpeed = std::max({ std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()),
                    std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
                    mStopTravelSpeed });
                const bool runningWideHaft = halfSword && mWeapon && mWeapon->mAttached && mWeapon->mWideSpearGrip
                    && recentRunSpeed > 140.0f;
                if (runningWideHaft)
                {
                    const float runBlend = std::clamp((recentRunSpeed - 140.0f) / 80.0f, 0.0f, 1.0f);
                    const float maxTilt = 0.50f - 0.42f * runBlend;
                    const float tilt = std::hypot(bodyLean, bodyRoll);
                    if (tilt > maxTilt && tilt > 1e-6f)
                    {
                        const float s = maxTilt / tilt;
                        bodyLean *= s;
                        bodyRoll *= s;
                    }
                }
                const auto turned = [&](float twist) {
                    return (JPH::Quat::sRotation(up->Normalized(), -twist)
                        * JPH::Quat::sRotation(right->Normalized(), bodyLean)
                        * JPH::Quat::sRotation(forward->Normalized(), -bodyRoll))
                        .Normalized();
                };
                const std::size_t count = mSpineBodyIndices.size();
                bool spineValid = true;
                for (std::size_t index : mSpineBodyIndices)
                    if (index >= pose.mBodyTransforms.size())
                        spineValid = false;
                if (spineValid)
                {
                    // The hips lead (the lowest spine body takes the turn a moment
                    // ahead), the chest a little, the arm not at all: each body's
                    // share of the lead falls up the spine.
                    const auto twistAt = [&](std::size_t k) {
                        const float share = 1.0f - static_cast<float>(k) / static_cast<float>(count);
                        return bodyTwist + (leadTwist - bodyTwist) * share;
                    };
                    const JPH::Quat full = turned(twistAt(count - 1));
                    const JPH::Vec3 pivot = pose.mBodyTransforms[mSpineBodyIndices.front()].mTranslation;
                    for (std::size_t k = 0; k < count; ++k)
                    {
                        const JPH::Quat q = JPH::Quat::sIdentity().SLERP(
                            turned(twistAt(k)), static_cast<float>(k + 1) / static_cast<float>(count));
                        auto& transform = pose.mBodyTransforms[mSpineBodyIndices[k]];
                        transform.mTranslation = pivot + q * (transform.mTranslation - pivot);
                        transform.mRotation = (q * transform.mRotation).Normalized();
                    }
                    for (const auto& [index, keepOrientation] : mChestCarried)
                    {
                        if (index >= pose.mBodyTransforms.size())
                            continue;
                        auto& transform = pose.mBodyTransforms[index];
                        transform.mTranslation = pivot + full * (transform.mTranslation - pivot);
                        if (!keepOrientation)
                            transform.mRotation = (full * transform.mRotation).Normalized();
                    }
                }
            }
        }
        if (hasCombatOverlay)
            applyCombatMotionTrackOverlay(pose, combatOverlay);
        const bool suppressStrikeTorsoTilt = halfSword && mWeapon && mWeapon->mAttached && mWeapon->mWideSpearGrip
            && std::max({ std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY()),
                   std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
                   mStopTravelSpeed })
                > 180.0f;
        if (((combatOverlay.mIsStrike && !suppressStrikeTorsoTilt)
                || (mDuckSlipTimer > 0.0f && mDuckSlipDuration > 1e-3f))
            && mRagdoll && mTorsoBodyIndex && *mTorsoBodyIndex < pose.mBodyTransforms.size())
        {
            if (const auto rotation = mRagdoll->getWorldBodyRotation(pose, *mTorsoBodyIndex))
                mCombatCommandedTorsoUp = (*rotation * mTorsoLocalUp).NormalizedOr(JPH::Vec3::sAxisZ());
        }
        else
            mCombatCommandedTorsoUp.reset();
    }

        void PassiveRagdollEntry::applyArmTargets(RagdollCore::RagdollPose& pose, const RagdollCore::RagdollPose& base)
    {
        if (!mCurrentPhysicsPoseCaptured)
            return;
        const auto place = [&](std::optional<RagdollArmRequest>& request,
                               const std::optional<RagdollArmChain>& arm) {
            // An arm nobody asks for is the animation's (the body arbiter):
            // its record follows the measured hand, so the next owner eases
            // in from where the hand is. Before, the record kept the last
            // owner through a sheathe, and the tip controller took the
            // staff back at the draw without easing (HANDOFF-01 1.6 against
            // a run p99 of 1.3-1.5).
            // An NPC's arm goes back to the animation too (no hand-over
            // record): kept, its first wheel attack or two-handed grip
            // left the arm 'busy' for good, and no slope hand, catch or
            // fall grab took it again.
            if (!request && arm && getPtr() != MWMechanics::getPlayer())
            {
                const int side = &request == &mRightArmTarget ? 1 : 0;
                mArmOwner[side] = ArmOwner::Animation;
                claimBody(side == 1 ? ChannelRightArm : ChannelLeftArm, BodyOwner::Animation);
                return;
            }
            if (!request && arm && getPtr() == MWMechanics::getPlayer())
            {
                const int side = &request == &mRightArmTarget ? 1 : 0;
                mArmOwner[side] = ArmOwner::Animation;
                claimBody(side == 1 ? ChannelRightArm : ChannelLeftArm, BodyOwner::Animation);
                auto& handoff = mArmHandoff[side];
                handoff.mOwner = ArmOwner::Animation;
                handoff.mTarget = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
                const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm->mHand);
                handoff.mRotation = rotation ? mRagdoll->getModelRotation(*rotation) : std::nullopt;
                handoff.mElapsed = handoff.mDuration;
                return;
            }
            if (!request || !arm)
                return;
            request->mApplied = false;
            // An AI strike normally solves IK toward the live animation's
            // hand, which is the path that lands duel blows. The
            // joint-follow experiment (OPENMW_RAGDOLL_STRIKE_JOINT_FOLLOW)
            // leaves the striking arm on the animation drive pose instead.
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_JOINT_FOLLOW") && mAiStrikeActive && !request->mBrace
                && &request == (mSwingArmIsRight ? &mRightArmTarget : &mLeftArmTarget))
                return;
            // A new owner's target eases in from where the old one left
            // the hand (0.2 s, the guard key 0.1 s for a quick block), so
            // a change of owner (draw, guard key, release to rest) does not
            // snap the arm. Hand control eases its own way (it also drives
            // the weapon, which must ease with it), and a brace is a fall:
            // it takes the arm at once. OPENMW_RAGDOLL_ARM_HANDOFF=0 = off.
            static const auto armHandoff_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_ARM_HANDOFF", 1.0f) > 0.0f; });
            static const auto& armHandoff = armHandoff_tuned.get();
            const int side = &request == &mRightArmTarget ? 1 : 0;
            auto& handoff = mArmHandoff[side];
            // Balance V3 stage 2: an arm whose request no claim reached this step (a
            // release fading out) has owner None after the per-step clear; it is no
            // change of owner for the hand-over, which keeps the one it eases.
            const ArmOwner owner = RagdollCore::balanceV3At(2) && mArmOwner[side] == ArmOwner::None
                ? handoff.mOwner
                : mArmOwner[side];
            if (armHandoff && getPtr() == MWMechanics::getPlayer())
            {
                if (owner != handoff.mOwner)
                {
                    // From the animation (an arm nobody held) only a drawn
                    // weapon's holders ease in: a punch eased in 0.2 s and the
                    // quick fists fell short (FIX-08, sentinel 10-04).
                    const bool fromAnimation = handoff.mOwner == ArmOwner::Animation;
                    const bool holder = owner == ArmOwner::Tip || owner == ArmOwner::Guard || owner == ArmOwner::Rest
                        || owner == ArmOwner::Support;
                    const bool eased = owner != ArmOwner::Brace && owner != ArmOwner::HandControl
                        && handoff.mOwner != ArmOwner::None && handoff.mTarget
                        && (!fromAnimation || (holder && [&] {
                               // A weapon in the hand (at the draw it is not yet
                               // attached; fists have none).
                               const auto& inventory = getPtr().getClass().getInventoryStore(getPtr());
                               const auto item = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                               return item != inventory.end() && item->getType() == ESM::Weapon::sRecordId;
                           }()));
                    handoff.mFrom = eased ? handoff.mTarget : std::nullopt;
                    handoff.mFromRotation = eased ? handoff.mRotation : std::nullopt;
                    handoff.mElapsed = 0.0f;
                    // From the animation (a draw) the target can be far:
                    // 0.35 s (in 0.2 the staff's hand jumped 1.85 against a
                    // run p99 of 1.77 in some runs: HANDOFF-01).
                    handoff.mDuration = owner == ArmOwner::Guard ? 0.1f : fromAnimation ? 0.35f : 0.2f;
                    handoff.mOwner = owner;
                }
                if (handoff.mFrom && handoff.mElapsed < handoff.mDuration)
                {
                    handoff.mElapsed += mArmStepDuration;
                    const float u = std::clamp(handoff.mElapsed / handoff.mDuration, 0.0f, 1.0f);
                    const float w = u * u * (3.0f - 2.0f * u);
                    request->mWorldTarget = *handoff.mFrom + (request->mWorldTarget - *handoff.mFrom) * w;
                    if (handoff.mFromRotation && request->mHandRotation)
                    {
                        const JPH::Quat to = handoff.mFromRotation->Dot(*request->mHandRotation) < 0.0f
                            ? -*request->mHandRotation
                            : *request->mHandRotation;
                        request->mHandRotation = handoff.mFromRotation->SLERP(to, w).Normalized();
                    }
                }
                handoff.mTarget = request->mWorldTarget;
                handoff.mRotation = request->mHandRotation;
            }
            auto targetModel = mRagdoll->getModelPosition(request->mWorldTarget);
            auto bendModel = mRagdoll->getModelVector(request->mWorldBend);
            if (!targetModel || !bendModel)
            {
                request.reset();
                return;
            }
            std::optional<JPH::Quat> drivenSupportRotation;
            if (request->mWeaponSupport && request->mWeaponLocalOffset && mWeapon && mWeapon->mAttached
                && mWeapon->mHandBody < pose.mBodyTransforms.size())
            {
                // The weapon hand's drive pose is final here (it is placed
                // first): the weapon is driven to ride it rigidly.
                const auto& hand = pose.mBodyTransforms[mWeapon->mHandBody];
                const JPH::Vec3 weaponCenter = hand.mTranslation + hand.mRotation * mWeapon->mCenterFromHand;
                // A bounded lead. The grip point on the measured weapon is
                // where the hand already is, so it is always reachable; the
                // same point on the driven weapon can be 9 units beyond what
                // the arm can do in the middle of a fast attack (the WPN-05
                // matrix rejects that as anatomically unreachable). Aim from
                // the measured point toward the driven one by at most this
                // much: the arm still pulls the weapon to its pose instead of
                // braking it, and is never sent where it cannot go. Four
                // units still failed 7 of the 10 tap/drag cases; 1.5 passes
                // all ten, keeps the stances, and costs the claymore tap
                // 540 -> 381 units/s at the hand (baseline 240).
                static const auto maximumLead_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SUPPORT_LEAD");
                    const float value = text ? static_cast<float>(std::atof(text)) : -1.0f;
                    return value >= 0.0f ? value : 1.5f;
                });
                static const auto& maximumLead = maximumLead_tuned.get();
                const JPH::Vec3 measuredPoint = *targetModel;
                JPH::Vec3 lead = weaponCenter + hand.mRotation * *request->mWeaponLocalOffset - measuredPoint;
                if (lead.Length() > maximumLead)
                    lead *= maximumLead / lead.Length();
                targetModel = measuredPoint + lead;
                const JPH::Vec3 bend = hand.mRotation * request->mWeaponLocalBend;
                if (!bend.IsNearZero())
                    bendModel = bend;
                drivenSupportRotation = (hand.mRotation * request->mWeaponLocalRotation).Normalized();
            }
            RagdollCore::ArmTargetInput input;
            bool selectToolRoll = false;
            input.mShoulderBodyIndex = arm->mShoulder;
            input.mElbowBodyIndex = arm->mElbow;
            input.mHandBodyIndex = arm->mHand;
            input.mTargetHandPosition = *targetModel;
            if (request->mHandRotation)
            {
                input.mHandRotation = drivenSupportRotation ? drivenSupportRotation : request->mHandRotation;
                input.mHandGeometry = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                input.mHandAimOffset = request->mHandAimOffset;
            }
            if (mFirstPersonWeaponRest && &arm == &mRightArm && mWeapon && mWeapon->mAttached)
            {
                if (const auto tip = mRagdoll->getModelVector(
                        JPH::Vec3::sAxisZ() * mWeapon->tipDistanceFromHand()))
                    input.mHandAimOffset = mWeapon->mBladeAxis * tip->Length();
            }
            // A striking arm presents the weapon's authored shape to the
            // stroke: the long axis (tip, blade or hammer head) points
            // along the strike direction and the edge or face rolls into
            // the arc's tangent. A dragged weapon previously had no wrist
            // target at all, so the blade rolled freely and the flat, haft
            // or pommel could lead the contact.
            const bool nativeStrike = mAnimationAttackOwned
                && mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle;
            // PLAY-04 wrist: pointing the long axis from the shoulder at
            // the crosshair made every drag a spear aimed at the floor.
            // The 2026-09-22 manual trace measured commanded blades below
            // horizontal for most held ticks and wrist targets jumping
            // 60-120 degrees per step while the shoulder-roll search
            // chased the tip. A swing instead carries the blade on the
            // forearm at the stance's own wrist angle: always inside the
            // wrist limits, continuous, and swept by the arm like a lever.
            // A thrust still points at its target.
            // The wrist mode holds through the release return as well. It
            // used to switch at release to the aimed-strike wrist below,
            // with the roll the drag had accumulated.
            // Hand control asks for its own hand rotation: carried on
            // the forearm instead, the solve never shaped the arm for the
            // blade, the weapon drive then fought the arm and the hand
            // never rose past the shoulder.
            const bool forearmWrist = !mHscActive && swingWristFollowsForearm() && mSwing.mSwinging && mWeapon
                && mWeapon->mAttached && &arm == &mRightArm && getPtr() == MWMechanics::getPlayer()
                && (mSwingInput.mHeld || nativeStrike || !mAnimationAttackOwned)
                && mPlayerAttackType != "thrust";
            if (forearmWrist)
            {
                input.mHandRotation.reset();
                input.mHandAimOffset = JPH::Vec3::sZero();
                input.mHandGeometry = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                request->mHandRotation.reset();
                request->mHandAimOffset = JPH::Vec3::sZero();
                selectToolRoll = false;
                // A two-handed stance rests the blade back over the
                // shoulder; carried on the forearm that angle pointed the
                // dragged blade 117-122 degrees from forward. Present a
                // forward guard instead, with the roll kept continuous.
                const float guardPitch = twoHandedGuardPitch();
                if (!nativeStrike && (mTipDirection
                        || (mWeapon->mShoulderRestStance && mSupportGripEnabled && guardPitch >= 0.0f)))
                {
                    const float pitch = guardPitch * osg::PIf / 180.0f;
                    const JPH::Vec3 guard = mTipDirection ? *mTipDirection
                        : (mSwingBasisForward * std::cos(pitch) + mSwingBasisUp * std::sin(pitch)).Normalized();
                    const JPH::Vec3 tangent = mSwingBasisRight * mSwing.mVelocity.GetX()
                        + mSwingBasisForward * mSwing.mVelocity.GetY() + mSwingBasisUp * mSwing.mVelocity.GetZ();
                    const auto shape = RagdollCore::weaponShapeProfile(mWeapon->mRecordId);
                    const RagdollCore::WeaponStrikeAxes axes{
                        mWeapon->mBladeAxis, shape ? shape->mEdgeAxis : mWeapon->mEdgeAxis
                    };
                    updateCanonicalEdgeSign(axes, mSwingBasisRight, JPH::Vec3::sAxisZ());
                    const auto rotation = slewSwingHandRotation(canonicalWeaponHandRotation(
                        axes, guard, mSwingBasisRight, JPH::Vec3::sAxisZ(), tangent));
                    if (rotation)
                    {
                        mSwingHandRotation = *rotation;
                        input.mHandRotation = mRagdoll->getModelRotation(*rotation);
                        if (const auto tip = mRagdoll->getModelVector(guard * mWeapon->tipDistanceFromHand()))
                            input.mHandAimOffset = axes.mLongAxis * tip->Length();
                    }
                }
                else
                    mSwingHandRotation.reset();
            }
            else if (!mHscActive && mSwing.mSwinging && mWeapon && mWeapon->mAttached
                && &arm == &mRightArm && getPtr() == MWMechanics::getPlayer()
                && (mSwingInput.mHeld || mSwingHandRotation || (nativeStrike && mSwingAimValid)))
            {
                const JPH::Vec3 strikeDirection = mSwingAimValid ? mSwingAimDirection : mSwingBasisForward;
                const JPH::Vec3 tangent = mSwingBasisRight * mSwing.mVelocity.GetX()
                    + mSwingBasisForward * mSwing.mVelocity.GetY() + mSwingBasisUp * mSwing.mVelocity.GetZ();
                // Once the gesture acquires wrist aim, retain it through
                // pauses, reversals and withdrawal. Dropping it whenever
                // speed crossed the old threshold alternated between the
                // aimed and authored wrist, even with a continuous goal.
                // The continuous solver retains roll at zero tangent.
                const auto shape = RagdollCore::weaponShapeProfile(mWeapon->mRecordId);
                if (shape || nativeStrike || mSwingInput.mHeld || mSwingHandRotation
                    || mPlayerAttackType == "thrust" || tangent.LengthSq() > 1.0f)
                {
                    const RagdollCore::WeaponStrikeAxes axes{
                        mWeapon->mBladeAxis, shape ? shape->mEdgeAxis : mWeapon->mEdgeAxis
                    };
                    // The canonical roll, as for tip control: the old
                    // continuous roll followed the bursty mouse direction
                    // and a one-shot opposite-roll test (spear replay: 7
                    // command jumps past 90 degrees).
                    updateCanonicalEdgeSign(axes, mSwingBasisRight, JPH::Vec3::sAxisZ());
                    const auto rotation = slewSwingHandRotation(canonicalWeaponHandRotation(
                        axes, strikeDirection, mSwingBasisRight, JPH::Vec3::sAxisZ(), tangent));
                    if (rotation)
                    {
                        mSwingHandRotation = *rotation;
                        // The aim is in world space; the IK pose and its
                        // wrist error are in the unscaled model frame.
                        input.mHandRotation = mRagdoll->getModelRotation(*rotation);
                        input.mHandGeometry = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                        if (const auto tip = mRagdoll->getModelVector(
                                strikeDirection.Normalized() * mWeapon->tipDistanceFromHand()))
                            input.mHandAimOffset = axes.mLongAxis * tip->Length();
                    }
                }
            }
            // The free (left) arm's guard, rest and off-hand holds: the solve
            // starts from the measured arm each step and nothing tied the
            // elbow to where it was, so its target wandered +-3 units a step
            // and the fist shook (IDLE-01 fists: the forearm target flipped
            // direction on 62% of steps, the hand on 33%; the weapon arm,
            // which keeps continuity, 7%). The weapon arm's continuity and
            // elbow speed now hold it too. OPENMW_RAGDOLL_FREE_ARM_CONTINUITY=0 = off.
            static const auto freeArmContinuity_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FREE_ARM_CONTINUITY");
                return !(text && std::atoi(text) == 0);
            });
            // Not while it lets go (a jab takes the arm at the clip's speed).
            const bool freeArmContinuity = freeArmContinuity_tuned.get() && &arm == &mLeftArm && !request->mBrace
                && !request->mWeaponSupport && !request->mReleasing;
            if (freeArmContinuity)
            {
                input.mPreviousElbowPosition = request->mSolvedElbowPosition;
                input.mPreviousElbowRotation = request->mSolvedElbowRotation;
                input.mRollContinuityWeight = sArmRollContinuityWeight;
                input.mTwistContinuityWeight = sArmTwistContinuityWeight;
                input.mMaximumElbowStep = 250.0f * mArmStepDuration;
                // With continuity and only the tie-break pole, the free
                // elbow stayed wherever a step had put it: tucked across
                // the chest beside a one-handed weapon (user 11-03 bookmark
                // 2, "the elbow is pointing too much inside"; that session's
                // commands held it a median 6-9 units inside the left
                // shoulder with a dagger or longsword, the clip 8 outside).
                // The pole now pulls it back out as on the released weapon
                // arm. OPENMW_RAGDOLL_FREE_ARM_BEND = weight (1; 0 = the
                // tie-break only).
                static const auto freeArmBend_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_FREE_ARM_BEND", sArmReleasedBendWeight); });
                if (freeArmBend_tuned.get() > 0.0f)
                    input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, freeArmBend_tuned.get());
            }
            if (!request->mBrace && mSwing.mSwinging && RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_WORKSPACE"))
                input.mPreservedPositionAxis = mRagdoll->getModelVector(mSwingBasisForward);
            input.mPreferredBendDirection
                = bendModel->IsNearZero() ? JPH::Vec3::sAxisZ() : bendModel->Normalized();
            input.mWeight = request->mWeight;
            const bool continuousWeaponBlend = &arm == &mRightArm && !request->mBrace
                && mWeapon && mWeapon->mAttached && getPtr() == MWMechanics::getPlayer();
            // Downward elbow-pole bias on both NPCs and the player outside active
            // cuts so sprinting, jumping, idle, and empty off-hand arms keep
            // natural tucked elbows instead of 90-degree scarecrow/airplane flares
            // (shielded left arms use a gentler weight so tower shields stay upright).
            if (!request->mBrace)
            {
                const bool isPlayerActor = getPtr() == MWMechanics::getPlayer();
                if (&arm == &mRightArm && !mSwing.mSwinging && mAttackStage != AttackStage::Cut
                    && (!isPlayerActor || !mSwingInput.mHeld))
                {
                    input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, isPlayerActor ? 16.0f : 24.0f);
                    if (!isPlayerActor && mWeapon && mWeapon->mAttached)
                        input.mTipReferenceLever = 20.0f;
                }
                else if (&arm == &mLeftArm)
                {
                    if (!request->mWeaponSupport)
                    {
                        const bool activeShieldSteer = mShield.has_value() && mGuardActive;
                        const float leftWeight = activeShieldSteer ? 22.0f : (mShield.has_value() ? 18.0f : 14.0f);
                        input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, leftWeight);
                        if (activeShieldSteer)
                            input.mMaximumElbowStep = std::max(input.mMaximumElbowStep, 280.0f * mArmStepDuration);
                    }
                    else if (mHscActive && (mWheel.stage() == RagdollCore::WheelStage::Guard
                                 || mWheel.stage() == RagdollCore::WheelStage::Recover))
                    {
                        input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, 12.0f);
                    }
                }
            }
            if (continuousWeaponBlend)
                input.mRotationBlendHistory = request->mRotationBlendHistory;
            if (continuousWeaponBlend && swingWristFollowsForearm())
            {
                input.mPreviousElbowPosition = request->mSolvedElbowPosition;
                input.mPreviousElbowRotation = request->mSolvedElbowRotation;
                input.mRollContinuityWeight = sArmRollContinuityWeight;
                input.mTwistContinuityWeight = sArmTwistContinuityWeight;
                // A held drag lets the physical arm choose its roll; a native
                // attack keeps its own commanded roll so the clip's arc
                // is not dragged along by the lagging arm.
                input.mAnchorTwistToMeasured = sArmTwistFollowsMeasured && mSwingInput.mHeld;
                // Continuity kept a wound elbow for as long as the request
                // lived. Out of a held drag the preferred pole pulls it
                // back, at a rate the continuity price still bounds.
                if (!mSwingInput.mHeld)
                    input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, sArmReleasedBendWeight);
                // A one-handed weapon resting in the tip guard settles on
                // the preferred pole. After a draw the tip sweeps in from
                // behind the left hip and the roll ended with the elbow
                // tucked across the chest, forearm pointing out and up
                // (longsword: 9 of 12 guards entered from the draw, 3 of 3
                // from the front settled out; all three "weird elbow"
                // OPENMW_RAGDOLL_ARM_TIP_LEVER (units; 0 = the real lever).
                static const auto tipLever_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TIP_LEVER");
                    return text ? static_cast<float>(std::atof(text)) : 20.0f;
                });
                static const auto& tipLever = tipLever_tuned.get();
                input.mTipReferenceLever = tipLever;
                // The elbow may not jump sides between steps (play test
                // 2026-09-24: solved elbow jumped 6-30 units a step at
                // the edge of reach, spinning heavy weapons).
                // OPENMW_RAGDOLL_ARM_ELBOW_SPEED units/s (0 = off).
                static const auto elbowSpeed_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_ELBOW_SPEED");
                    return text ? static_cast<float>(std::atof(text)) : 250.0f;
                });
                static const auto& elbowSpeed = elbowSpeed_tuned.get();
                input.mMaximumElbowStep = elbowSpeed * mArmStepDuration;
                const bool fistPunchArm = mHscActive && hscStriker().mFist && !request->mBrace
                    && (&arm == &mRightArm || &arm == &mLeftArm);
                if (mHscActive && &arm == &mRightArm && mK2CutElbowSpeed > elbowSpeed)
                    input.mMaximumElbowStep = mK2CutElbowSpeed * mArmStepDuration;
                if (fistPunchArm)
                    input.mMaximumElbowStep = std::max(input.mMaximumElbowStep, 650.0f * mArmStepDuration);
                // The chamber path gives the elbow with every point (a
                // key pole, splined), so the arm needs no memory of where
                // its elbow was: continuity to the measured forearm kept
                // whichever side a session had left the elbow on (user
                // bookmark 2026-10-03 "its still doing it", build 31: the
                // replayed session held the chamber elbow 10-12 units
                // inside the shoulder; CHAMBER-01, entered from a fresh
                // guard, 9.5 outside). The elbow still moves at most
                // ARM_ELBOW_SPEED a step. OPENMW_RAGDOLL_HSC_PATH_CONTINUITY
                // = roll continuity weight on this path (negative = build
                // 31: the measured-forearm anchor and 0.25).
                static const auto pathContinuity_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_PATH_CONTINUITY");
                    const float value = text ? static_cast<float>(std::atof(text)) : 0.02f;
                    return std::isfinite(value) ? value : 0.02f;
                });
                static const auto& pathContinuity = pathContinuity_tuned.get();
                if ((mHscActive && (&arm == &mRightArm || fistPunchArm) && !request->mBrace && chamberPathMode())
                    && pathContinuity >= 0.0f)
                {
                    input.mAnchorTwistToMeasured = false;
                    input.mRollContinuityWeight = pathContinuity;
                }
            }
            // The elbow is a Hinge exactly as the knee is, so the native
            // limits are available and worth honouring: without them the
            // solver invents a joint angle the constraint spends every
            // step undoing.
            // Hand control asks for an elbow direction and means it (user
            // 2026-10-02: "the elbow is rotated inward, pointing down and
            // inside; it should be pointing outside and up"): the pole was
            // a 1e-4 tie-break, nothing while a drag was held, and the
            // elbow went wherever continuity left it. OPENMW_RAGDOLL_HSC_BEND_WEIGHT.
            static const auto hscBendWeight_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_BEND_WEIGHT", 40.0f); });
            static const auto& hscBendWeight = hscBendWeight_tuned.get();
            const bool hscControlledArm = mHscActive && !request->mBrace
                && (&arm == &mRightArm || (hscStriker().mFist && &arm == &mLeftArm));
            if (hscControlledArm)
                input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, hscBendWeight);
            // On the attack lines the key's elbow decides (design "elbow
            // rule"): a replayed build 31 session held the elbow inside
            // the shoulder at weight 40 and 400; 4000 carried it out but
            // let the hand drift without bound. A strong preference with
            // the hand's drift capped: OPENMW_RAGDOLL_HSC_PATH_BEND (weight)
            // and OPENMW_RAGDOLL_HSC_PATH_REACH (units).
            static const auto pathBend_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_PATH_BEND", 400.0f); });
            static const auto& pathBend = pathBend_tuned.get();
            static const auto pathReach_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_PATH_REACH", 12.0f); });
            static const auto& pathReach = pathReach_tuned.get();
            if (hscControlledArm && chamberPathMode())
            {
                // 300 within 45 deg of the key's elbow, 400 more beyond
                // (LINES-01: at 40 within, the chop's elbow sat 17-27 deg
                // off at its holds; at 300, 3-14). OPENMW_RAGDOLL_HSC_PATH_BEND_BASE.
                static const auto pathBase_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_PATH_BEND_BASE", 300.0f); });
                static const auto& pathBase = pathBase_tuned.get();
                input.mBendPreferenceWeight = std::max(input.mBendPreferenceWeight, pathBase);
                input.mBendCrossingWeight = pathBend;
                input.mReachTolerance = pathReach;
                // LINES-01: after the slashes' straight-armed follow-throughs
                // the step limit kept the arm straight at the guard (4.7 off).
                input.mStraightElbowRelease = 3.0f;
                // The key's elbow alone decides (goal 2026-10-03): with the
                // solve refined from the measured arm and priced for its
                // own history, a fast rising cut that dragged the body into
                // the other elbow branch was adopted by the command (hand
                // 17-26 units off, the wrist 50-68 deg past its limit, about
                // half the runs). Off by default: without the refine from the measured arm the
                // low lines lost their reachable poses (LINES-01 down-right follow 10-17
                // units, chamber-hold2 31-36). OPENMW_RAGDOLL_HSC_EXACT_POLE=1 = on.
                static const auto exactPole_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_EXACT_POLE", 0.0f) > 0.0f; });
                static const auto& exactPole = exactPole_tuned.get();
                input.mExactPole = exactPole;
            }
            input.mHingeGeometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            input.mShoulderGeometry = mRagdoll->getSwingTwistJointGeometry(arm->mShoulder);
            if (selectToolRoll && RagdollCore::preferOppositeArmToolRoll(pose.mBodyTransforms,
                    base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, input))
            {
                // Select the equivalent blade plane using real joint reach
                // once, then continuousStrikeHandRotation preserves it for
                // the rest of this gesture, including mouse reversals.
                const auto halfTurn = JPH::Quat::sRotation(input.mHandAimOffset.Normalized(), osg::PIf);
                input.mHandRotation = (*input.mHandRotation * halfTurn).Normalized();
                if (mSwing.mSwinging && mSwingHandRotation)
                    mSwingHandRotation = (*mSwingHandRotation * halfTurn).Normalized();
            }
            // Retain the last aimed wrist in the request itself so the
            // existing release weight blends it back with the hand. The
            // old temporary override disappeared at native playback end.
            if (!input.mHandAimOffset.IsNearZero())
            {
                request->mHandRotation = input.mHandRotation;
                request->mHandAimOffset = input.mHandAimOffset;
            }
            static const auto armSequence_tuned = RagdollCore::tuned<bool>(
                [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_SEQUENCE") != nullptr; });
            static const auto armTrace_tuned = RagdollCore::tuned<bool>(
                [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TRACE") != nullptr; });
            static const auto armToolCapture_tuned = RagdollCore::tuned<bool>(
                [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TOOL_CAPTURE") != nullptr; });
            static unsigned poseTraceSamples = 0;
            static unsigned sequenceSamples = 0;
            const bool traceSequence = armSequence_tuned.get() && !request->mBrace
                && sequenceSamples < 32;
            const auto incomingPose = traceSequence ? std::optional(pose) : std::nullopt;
            const bool tracePose = armTrace_tuned.get() && !request->mBrace
                && poseTraceSamples < 120;
            const auto incomingShoulder = (pose.mBodyTransforms[arm->mFrame].mRotation.Conjugated()
                * pose.mBodyTransforms[arm->mShoulder].mRotation).Normalized();
            std::optional<JPH::Quat> fullShoulder;
            if (tracePose)
            {
                auto fullPose = pose;
                auto fullInput = input;
                fullInput.mWeight = 1.0f;
                const auto full = RagdollCore::applyArmTargetPose(fullPose.mBodyTransforms,
                    base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, fullInput);
                if (full && full->mApplied)
                    fullShoulder = (fullPose.mBodyTransforms[arm->mFrame].mRotation.Conjugated()
                        * fullPose.mBodyTransforms[arm->mShoulder].mRotation).Normalized();
            }
            request->mReachWithoutShoulder = -1.0f;
            if (armTrace_tuned.get())
            {
                // Read-only diagnostic: separate elbow/radial limits
                // from the shoulder restriction without applying this pose.
                auto probe = pose;
                auto probeInput = input;
                probeInput.mShoulderGeometry.reset();
                const auto result = RagdollCore::applyArmTargetPose(probe.mBodyTransforms,
                    base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, probeInput);
                if (result)
                    request->mReachWithoutShoulder = result->mReachError;
            }
            const auto toolIncoming = armToolCapture_tuned.get() && &arm == &mRightArm
                ? std::optional(pose) : std::nullopt;
            const auto result = RagdollCore::applyArmTargetPose(pose.mBodyTransforms,
                base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, input);
            if (!result)
            {
                request.reset();
                return;
            }
            request->mReachError = result->mReachError;
            request->mApplied = result->mApplied;
            if (continuousWeaponBlend && result->mApplied)
                request->mRotationBlendHistory = result->mRotationBlendHistory;
            if (freeArmContinuity)
            {
                request->mSolvedElbowPosition = result->mElbowPosition;
                request->mSolvedElbowRotation = result->mElbowRotation;
            }
            if (continuousWeaponBlend)
            {
                static const auto flipTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_FLIP_TRACE") != nullptr; });
                static const auto& flipTrace = flipTrace_tuned.get();
                if (flipTrace && request->mSolvedElbowPosition && result->mElbowPosition)
                {
                    const float jump = (*result->mElbowPosition - *request->mSolvedElbowPosition).Length();
                    if (jump > 6.0f)
                        Log(Debug::Info) << "ARM_FLIP jump=" << jump << " reach_error=" << result->mReachError
                                         << " held=" << mSwingInput.mHeld
                                         << " target_dist=" << JPH::Vec3(*targetModel - *mRagdoll->getModelPosition(
                                                *mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder))).Length();
                }
                request->mSolvedElbowPosition = result->mElbowPosition;
                request->mSolvedElbowRotation = result->mElbowRotation;
            }
            if (armToolCapture_tuned.get() && continuousWeaponBlend && result->mApplied)
            {
                static unsigned limitRows = 0;
                const auto& transforms = pose.mBodyTransforms;
                const auto error = [](JPH::QuatArg original, const std::optional<JPH::Quat>& legal) {
                    return legal ? 2.0f * std::acos(std::clamp(std::abs(original.Dot(*legal)), 0.0f, 1.0f)) : -1.0f;
                };
                const auto shoulder = input.mShoulderGeometry
                    ? RagdollCore::clampSwingTwistJointOrientation(*input.mShoulderGeometry,
                        transforms[arm->mFrame].mRotation, transforms[arm->mShoulder].mRotation) : std::nullopt;
                const auto wrist = input.mHandGeometry
                    ? RagdollCore::clampSwingTwistJointOrientation(*input.mHandGeometry,
                        transforms[arm->mElbow].mRotation, transforms[arm->mHand].mRotation) : std::nullopt;
                const float shoulderError = error(transforms[arm->mShoulder].mRotation, shoulder);
                const float wristError = error(transforms[arm->mHand].mRotation, wrist);
                if (limitRows < 128 && (shoulderError > 0.017f || wristError > 0.017f))
                {
                    ++limitRows;
                    Log(Debug::Info) << "ARM_COMMAND_LIMIT step=" << mCurrentContactPhysicsStep
                        << " phase=" << static_cast<int>(mAnimationAttack.mPhase)
                        << " held=" << mSwingInput.mHeld << " weight=" << input.mWeight
                        << " shoulder_error=" << shoulderError << " wrist_error=" << wristError;
                }
            }
            if (armToolCapture_tuned.get() && &arm == &mRightArm
                && getPtr() == MWMechanics::getPlayer() && input.mHandRotation && result->mApplied)
            {
                static std::optional<JPH::Quat> previousWanted, previousSolved;
                static std::optional<JPH::Quat> previousFull;
                static float previousBlendDot = 1.0f;
                static std::uint64_t previousIdentity = 0, previousStep = 0;
                static unsigned jumpRows = 0;
                const auto solved = pose.mBodyTransforms[arm->mHand].mRotation;
                const auto angle = [](JPH::QuatArg first, JPH::QuatArg second) {
                    return 2.0f * std::acos(std::clamp(std::abs(first.Dot(second)), 0.0f, 1.0f));
                };
                const float wantedAngle = previousWanted ? angle(*previousWanted, *input.mHandRotation) : 0;
                const float solvedAngle = previousSolved ? angle(*previousSolved, solved) : 0;
                auto fullPose = *toolIncoming;
                auto fullInput = input;
                fullInput.mWeight = 1.0f;
                const auto full = RagdollCore::applyArmTargetPose(fullPose.mBodyTransforms,
                    base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, fullInput);
                const auto wantedFull = fullPose.mBodyTransforms[arm->mHand].mRotation;
                const auto incoming = toolIncoming->mBodyTransforms[arm->mHand].mRotation;
                if (jumpRows < 64 && (wantedAngle > osg::PI_2 || solvedAngle > osg::PI_2
                        || previousIdentity != mSwingIdentity))
                {
                    ++jumpRows;
                    const auto quaternion = [](JPH::QuatArg q) {
                        std::ostringstream text;
                        text << std::setprecision(9) << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW();
                        return text.str();
                    };
                    Log(Debug::Info) << "ARM_TOOL_JUMP step=" << mCurrentContactPhysicsStep
                        << " previous_step=" << previousStep << " identity=" << mSwingIdentity
                        << " previous_identity=" << previousIdentity
                        << " phase=" << static_cast<unsigned>(mAnimationAttack.mPhase)
                        << " held=" << mSwingInput.mHeld << " swinging=" << mSwing.mSwinging
                        << " wanted_angle=" << wantedAngle << " solved_angle=" << solvedAngle
                        << " weight=" << input.mWeight << " reach=" << result->mReachError
                        << " wanted=" << quaternion(*input.mHandRotation)
                        << " solved=" << quaternion(solved);
                    if (toolIncoming)
                    {
                        if (full && full->mApplied)
                        {
                            Log(Debug::Info) << "ARM_TOOL_BLEND step=" << mCurrentContactPhysicsStep
                                << " weight=" << input.mWeight << " incoming=" << quaternion(incoming)
                                << " full=" << quaternion(wantedFull) << " dot=" << incoming.Dot(wantedFull)
                                << " previous_dot=" << previousBlendDot
                                << " full_angle=" << (previousFull ? angle(*previousFull, wantedFull) : 0.0f)
                                << " full_reach=" << full->mReachError;
                        }
                    }
                }
                previousWanted = *input.mHandRotation;
                previousSolved = solved;
                previousFull = wantedFull;
                previousBlendDot = incoming.Dot(wantedFull);
                previousIdentity = mSwingIdentity;
                previousStep = mCurrentContactPhysicsStep;
            }
            static bool capturedToolFixture = false;
            const bool traceTool = !capturedToolFixture && RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TOOL_CAPTURE")
                && input.mHandRotation && input.mHandGeometry && !input.mHandAimOffset.IsNearZero()
                && result->mReachError > 8.0f;
            if (traceTool)
            {
                auto probe = base;
                auto probeInput = input;
                probeInput.mHandAimOffset = JPH::Vec3::sZero();
                const auto positionOnly = RagdollCore::applyArmTargetPose(probe.mBodyTransforms,
                    base.mBodyTransforms, mCurrentPhysicsPose.mBodyTransforms, arm->mFrame, probeInput);
                Log(Debug::Info) << "ARM_TOOL_REACH oriented=" << result->mReachError
                    << " positionOnly=" << (positionOnly ? positionOnly->mReachError : -1.0f);
            }
            if (input.mPreservedPositionAxis && result->mApplied && result->mReachError > 0.1f && !request->mBrace
                && mSwing.mSwinging && mSwingInput.mHeld && mSwingRestOffset)
            {
                const auto frameDelta = (mCurrentPhysicsPose.mBodyTransforms[arm->mFrame].mRotation
                    * base.mBodyTransforms[arm->mFrame].mRotation.Conjugated()).Normalized();
                const auto solvedOffset = mRagdoll->getWorldVector(frameDelta
                    * (result->mHandPosition - base.mBodyTransforms[arm->mShoulder].mTranslation));
                if (solvedOffset)
                    RagdollCore::constrainWeaponSwingToReach(mSwing,
                        JPH::Vec3(solvedOffset->Dot(mSwingBasisRight), solvedOffset->Dot(mSwingBasisForward),
                            solvedOffset->Dot(mSwingBasisUp)) - *mSwingRestOffset);
            }
            if (tracePose && fullShoulder)
            {
                const auto quaternion = [](JPH::QuatArg q) {
                    std::ostringstream out;
                    out << std::setprecision(9) << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW();
                    return out.str();
                };
                const auto written = (pose.mBodyTransforms[arm->mFrame].mRotation.Conjugated()
                    * pose.mBodyTransforms[arm->mShoulder].mRotation).Normalized();
                Log(Debug::Info) << "ARM_POSE sample=" << poseTraceSamples++ << " weight=" << input.mWeight
                    << " incoming=" << quaternion(incomingShoulder) << " full=" << quaternion(*fullShoulder)
                    << " written=" << quaternion(written) << " error=" << result->mReachError;
            }
            // One reproducible native solve per process, opt-in and bounded.
            // Capture reference, measurement and actual live joint limits
            // for an isolated arm solve initialized from that reference.
            static bool capturedArmFixture = false;
            if ((traceTool || traceSequence || (!capturedArmFixture && RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TRACE")
                     && result->mReachError > 8.0f)) && input.mHingeGeometry && input.mShoulderGeometry)
            {
                capturedArmFixture = true;
                capturedToolFixture = capturedToolFixture || traceTool;
                const auto vector = [](auto value) {
                    std::ostringstream out;
                    out << std::setprecision(9) << value.GetX() << ',' << value.GetY() << ',' << value.GetZ();
                    return out.str();
                };
                const auto quaternion = [&](JPH::Quat value) {
                    std::ostringstream out;
                    out << vector(value) << ',' << std::setprecision(9) << value.GetW();
                    return out.str();
                };
                if (traceSequence)
                    Log(Debug::Info) << "ARM_FIXTURE sequence " << sequenceSamples++ << ' ' << input.mWeight;
                for (const auto body : { arm->mFrame, arm->mShoulder, arm->mElbow, arm->mHand })
                {
                    const auto emit = [&](const char* name, const RagdollCore::Transform& transform) {
                        Log(Debug::Info) << "ARM_FIXTURE " << name << ' ' << body << ' '
                            << vector(transform.mTranslation) << ' ' << quaternion(transform.mRotation);
                    };
                    emit("base", base.mBodyTransforms[body]);
                    emit("measured", mCurrentPhysicsPose.mBodyTransforms[body]);
                    if (incomingPose)
                        emit("incoming", incomingPose->mBodyTransforms[body]);
                }
                const auto& hinge = *input.mHingeGeometry;
                const auto& joint = *input.mShoulderGeometry;
                Log(Debug::Info) << "ARM_FIXTURE input " << vector(input.mTargetHandPosition) << ' '
                    << vector(input.mPreferredBendDirection);
                Log(Debug::Info) << "ARM_FIXTURE hinge " << vector(hinge.mUpperOffset) << ' '
                    << vector(hinge.mLowerOffset) << ' ' << quaternion(hinge.mLowerRotation) << ' '
                    << vector(hinge.mHingeAxis) << ' ' << hinge.mMinimumAngle << ' ' << hinge.mMaximumAngle;
                Log(Debug::Info) << "ARM_FIXTURE shoulder " << quaternion(joint.mParentFrame) << ' '
                    << quaternion(joint.mChildFrame) << ' ' << joint.mNormalHalfConeAngle << ' '
                    << joint.mPlaneHalfConeAngle << ' ' << joint.mTwistMinimum << ' '
                    << joint.mTwistMaximum << ' ' << joint.mPyramid;
                if (traceTool)
                {
                    const auto& wrist = *input.mHandGeometry;
                    Log(Debug::Info) << "ARM_FIXTURE wrist " << quaternion(wrist.mParentFrame) << ' '
                        << quaternion(wrist.mChildFrame) << ' ' << wrist.mNormalHalfConeAngle << ' '
                        << wrist.mPlaneHalfConeAngle << ' ' << wrist.mTwistMinimum << ' '
                        << wrist.mTwistMaximum << ' ' << wrist.mPyramid;
                    Log(Debug::Info) << "ARM_FIXTURE tool " << quaternion(*input.mHandRotation) << ' '
                        << vector(input.mHandAimOffset);
                }
            }
        };
        // The weapon arm first: a support hand is aimed at the pose the
        // weapon hand was just given.
        place(mRightArmTarget, mRightArm);
        place(mLeftArmTarget, mLeftArm);
        traceWristLimits(pose);
    }


    // How far a wrist sits outside its own joint limits, degrees (-1 =
    // unknown): in the measured pose, or in the commanded one.
        auto PassiveRagdollEntry::wristOutsideDegrees(const std::optional<RagdollArmChain>& arm, const RagdollCore::RagdollPose* command) const -> float
    {
        if (!arm || !mRagdoll)
            return -1.0f;
        const auto geometry = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
        const auto& measured = command ? command->mBodyTransforms : mCurrentPhysicsPose.mBodyTransforms;
        if (!geometry || arm->mHand >= measured.size() || arm->mElbow >= measured.size())
            return -1.0f;
        const auto legal = RagdollCore::clampSwingTwistJointOrientation(
            *geometry, measured[arm->mElbow].mRotation, measured[arm->mHand].mRotation);
        if (!legal)
            return -1.0f;
        return 2.0f * std::acos(std::clamp(std::abs(legal->Dot(measured[arm->mHand].mRotation)), 0.0f, 1.0f))
            * 180.0f / osg::PIf;
    }

    // Dev diagnostic (OPENMW_RAGDOLL_WRIST_LIMIT_TRACE): how far each
    // measured wrist sits outside its own joint limits, in degrees.
        void PassiveRagdollEntry::traceWristLimits(const RagdollCore::RagdollPose& pose) const
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_WRIST_LIMIT_TRACE") != nullptr; });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled || getPtr() != MWMechanics::getPlayer())
            return;
        const auto outside = [&](const std::optional<RagdollArmChain>& arm, bool command) {
            return wristOutsideDegrees(arm, command ? &pose : nullptr);
        };
        Log(Debug::Info) << "WRIST_LIMIT step=" << mCurrentContactPhysicsStep << " right=" << outside(mRightArm, false)
                         << " left=" << outside(mLeftArm, false) << " command_right=" << outside(mRightArm, true)
                         << " command_left=" << outside(mLeftArm, true);
    }


        void PassiveRagdollEntry::applyWeaponFixtureYaw(RagdollCore::RagdollPose& pose) const
    {
        if (!mWeaponFixtureYaw || !mWeapon || !mRightArm || pose.mBodyTransforms.size() != mRagdoll->getBodyCount())
            return;
        const auto& arm = *mRightArm;
        if (arm.mShoulder >= pose.mBodyTransforms.size() || arm.mElbow >= pose.mBodyTransforms.size()
            || arm.mHand >= pose.mBodyTransforms.size() || mWeapon->mWeaponBody >= pose.mBodyTransforms.size())
            return;
        const JPH::Quat rotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), *mWeaponFixtureYaw);
        const JPH::Vec3 pivot = pose.mBodyTransforms[arm.mShoulder].mTranslation;
        for (const std::size_t body : { arm.mShoulder, arm.mElbow, arm.mHand, mWeapon->mWeaponBody })
        {
            auto& target = pose.mBodyTransforms[body];
            target.mTranslation = pivot + rotation * (target.mTranslation - pivot);
            target.mRotation = (rotation * target.mRotation).Normalized();
        }
    }

}
