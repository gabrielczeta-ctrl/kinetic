// PassiveRagdollEntry: balance implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 2 of 12: balance measurement, intent, behaviours and play metrics.
        auto PassiveRagdollEntry::balanceMeasurementEnabled() -> bool
    {
        return balanceTelemetryEnabled() || balanceAuthorityEnabled();
    }


        void PassiveRagdollEntry::clearPendingBalanceIntent(std::string_view reason)
    {
        mPendingBalanceIntent = {};
        mPendingBalanceIntent.mAvailability = reason;
    }


        void PassiveRagdollEntry::observeBalanceQueuedIntent(const osg::Vec3f& velocity,
        std::uint64_t nextPhysicsStep, unsigned renderFrame)
    {
        if (!balanceMeasurementEnabled())
            return;
        // Vec3::valid() rejects NaNs but may permit infinities. Keep this
        // observation check independent of the existing controller path.
        if (!std::isfinite(velocity.x()) || !std::isfinite(velocity.y()) || !std::isfinite(velocity.z()))
        {
            clearPendingBalanceIntent("invalid-queued-velocity");
            return;
        }
        // This is before stun/dead-zone changes.
        // Never wrap and reuse an identity, even in an implausibly long run.
        if (mBalanceIntentCaptureSerial == std::numeric_limits<std::uint64_t>::max())
        {
            clearPendingBalanceIntent("capture-serial-exhausted");
            return;
        }
        auto& intent = mPendingBalanceIntent;
        intent = {};
        intent.mAvailability = "actor-queue-before-processing";
        intent.mCaptureSerial = ++mBalanceIntentCaptureSerial;
        intent.mCaptureActorSerial = mSerial;
        intent.mCaptureLifecycleEpoch = mBalanceLifecycleEpoch;
        intent.mCaptureRenderFrame = renderFrame;
        intent.mFirstPossiblePhysicsStep = nextPhysicsStep;
        intent.mQueuedWorldVelocity = JPH::Vec3(velocity.x(), velocity.y(), velocity.z());
    }


        void PassiveRagdollEntry::prepareBalanceIntent()
    {
        mBalanceIntentBeforeUpdate = {};
        if (!balanceMeasurementEnabled())
            return;
        if (!mPowered)
        {
            mBalanceIntentBeforeUpdate.mAvailability = "passive-no-locomotion-capture";
            return;
        }
        const auto& pending = mPendingBalanceIntent;
        if (!pending.mCaptureSerial || !pending.mQueuedWorldVelocity)
        {
            mBalanceIntentBeforeUpdate.mAvailability = pending.mAvailability;
            return;
        }
        if (pending.mCaptureActorSerial != mSerial
            || pending.mCaptureLifecycleEpoch != mBalanceLifecycleEpoch
            || !pending.mFirstPossiblePhysicsStep
            || *pending.mFirstPossiblePhysicsStep > mCurrentContactPhysicsStep)
        {
            mBalanceIntentBeforeUpdate.mAvailability = "capture-identity-mismatch";
            return;
        }
        mBalanceIntentBeforeUpdate = pending;
        auto& intent = mBalanceIntentBeforeUpdate;
        intent.mConsumedPhysicsStep = mCurrentContactPhysicsStep;
        const auto finite = [](JPH::Vec3Arg value) {
            return std::isfinite(value.GetX()) && std::isfinite(value.GetY()) && std::isfinite(value.GetZ());
        };
        // These are command-state observations at Update entry. They may
        // differ across fixed steps which reuse one render queue capture.
        if (finite(mRawTargetHorizontalVelocity))
            intent.mProcessedRawHorizontalVelocity = mRawTargetHorizontalVelocity;
        if (std::isfinite(mTargetHorizontalVelocity.GetX()) && std::isfinite(mTargetHorizontalVelocity.GetY()))
            intent.mFilteredCommandVelocity = mTargetHorizontalVelocity;
        intent.mLocomotionInterrupted = mLocomotionInterrupted;
    }


        void PassiveRagdollEntry::traceBalanceIntent(const PassiveRagdollBalanceState& snapshot)
    {
        const auto& intent = snapshot.mIntent;
        std::ostringstream row;
        row << std::dec << std::setprecision(9)
            << "RAGDOLL_BALANCE_INTENT schema=1 actor_serial=" << snapshot.mActorSerial
            << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
            << " availability=" << intent.mAvailability;
        const auto optional = [&](std::string_view name, const auto& value) {
            row << ' ' << name << "_known=" << value.has_value();
            if (value)
                row << ' ' << name << '=' << *value;
        };
        const auto vector = [&](std::string_view name, const auto& value) {
            row << ' ' << name << "_known=" << value.has_value();
            if (value)
                row << ' ' << name << '=' << value->GetX() << ',' << value->GetY() << ',' << value->GetZ();
        };
        optional("capture_serial", intent.mCaptureSerial);
        optional("capture_actor_serial", intent.mCaptureActorSerial);
        optional("capture_epoch", intent.mCaptureLifecycleEpoch);
        optional("capture_render_frame", intent.mCaptureRenderFrame);
        optional("first_possible_step", intent.mFirstPossiblePhysicsStep);
        optional("consumed_step", intent.mConsumedPhysicsStep);
        vector("queued_world_velocity", intent.mQueuedWorldVelocity);
        vector("processed_raw_horizontal_velocity", intent.mProcessedRawHorizontalVelocity);
        vector("filtered_command_velocity", intent.mFilteredCommandVelocity);
        optional("locomotion_interrupted", intent.mLocomotionInterrupted);
        Log(Debug::Info) << row.str();
    }

        void PassiveRagdollEntry::observeBalanceAnimationInput(bool evaluatedAnimation, bool sampledRecovery, std::uint64_t nextStep)
    {
        if (!balanceMeasurementEnabled())
            return;
        ++mBalanceAnimationSampleSerial;
        mBalanceAnimationSampleNextStep = nextStep;
        mBalanceAnimationAngles = {};
        mBalanceAnimationAvailability = evaluatedAnimation ? "evaluated-animation-binding"
            : sampledRecovery ? "sampled-recovery-not-live-animation" : "physical-binding-fallback";
        if (!evaluatedAnimation)
            return;
        const std::array legs{ mLeftLeg, mRightLeg };
        for (std::size_t side = 0; side < legs.size(); ++side)
            if (legs[side])
                mBalanceAnimationAngles[side] = mRagdoll->getPoseHingeAngle(mMotorTargetPose, legs[side]->mKnee);
    }


        auto PassiveRagdollEntry::driveBalanceObservedPose(const RagdollCore::RagdollPose& pose, std::string_view source,
        std::span<const std::size_t> disabled) -> bool
    {
        const bool applied = mRagdoll->driveToPoseUsingMotors(pose, disabled);
        // OPENMW_RAGDOLL_ARMABS_TRACE (log only): the pose the motors were
        // last given, for RAGDOLL_ARMABS.
        static const auto armAbs_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARMABS_TRACE") != nullptr; });
        if (armAbs_tuned.get())
        {
            mArmAbsDrivePose = pose;
            mArmAbsDriveSource = std::string(source);
            mArmAbsDisabled = disabled.size();
        }
        // MOVE-01 S1: what the leg motors are given, for the actors the
        // footfall trace covers (OPENMW_RAGDOLL_FOOTFALL_TRACE): the
        // target foot height against the physical one, masked motors,
        // spring and torque cap of hip and knee.
        if (footfallTraced())
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& leg = side == 0 ? mLeftLeg : mRightLeg;
                if (!leg)
                    continue;
                const auto target = mRagdoll->getWorldBodyPosition(pose, leg->mFoot);
                const auto physical = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, leg->mFoot);
                std::ostringstream line;
                line << std::fixed << std::setprecision(1) << "RAGDOLL_LEG_DRIVE side=" << side << " source=" << source
                     << " applied=" << applied << " targetZ=" << (target ? target->GetZ() : 0.0)
                     << " footZ=" << (physical ? physical->GetZ() : 0.0);
                // The floor straight under the physical foot (the ground ray's).
                if (physical && mSurfaceQuery)
                    if (const auto under = mSurfaceQuery(
                            JPH::RVec3(physical->GetX(), physical->GetY(), physical->GetZ() + 30.0),
                            -JPH::Vec3::sAxisZ(), 80.0f))
                        line << " floorZ=" << under->first.GetZ();
                if (mSupportEstimate)
                    line << " support="
                         << (side == 0 ? mSupportEstimate->mLeftFootSupported : mSupportEstimate->mRightFootSupported);
                if (mPelvisBodyIndex)
                {
                    const auto pelvisTarget = mRagdoll->getWorldBodyPosition(pose, *mPelvisBodyIndex);
                    const auto pelvis = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
                    line << " pelvisTargetZ=" << (pelvisTarget ? pelvisTarget->GetZ() : 0.0)
                         << " pelvisZ=" << (pelvis ? pelvis->GetZ() : 0.0);
                }
                if (mRagdoll->getSoftRoot().mEnabled)
                    line << " sr=" << std::setprecision(2) << mRagdoll->getSoftRootStrength() << std::setprecision(0)
                         << " srZ=" << mRagdoll->getSoftRootTelemetry().mForce.GetZ() << std::setprecision(1)
                         << " kin=" << mRagdoll->isRootKinematic();
                line << " mode=" << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                     << " pinned=" << footfallPinnedAt(side) << " swing=" << footfallSwingingAt(side);
                for (const std::size_t body : { leg->mHip, leg->mKnee })
                {
                    RagdollCore::MotorTargetTelemetry motor;
                    mRagdoll->captureMotorTargetTelemetry(body, motor);
                    const bool masked = std::find(disabled.begin(), disabled.end(), body) != disabled.end();
                    line << (body == leg->mHip ? " hip=" : " knee=") << masked << ","
                         << (motor.mDrive ? motor.mDrive->mSwingOrHingeSpring.mFrequencyOrStiffness : -1.0f) << ","
                         << (motor.mDrive ? motor.mDrive->mMaximumTorque.GetX() : -1.0f) << ","
                         << (motor.mDrive ? motor.mDrive->mSwingOrHingeSpring.mDamping : -1.0f);
                    // The hip's tracking error and the knee's angle and
                    // target (degrees; W1 parity: StrideSim's RAGDOLL_LOAD
                    // prints the same).
                    if (body == leg->mHip && motor.mCurrentOrientation && motor.mTargetOrientation)
                        line << " hipE=" << osg::RadiansToDegrees(2.0f * std::acos(std::clamp(
                            std::abs(motor.mCurrentOrientation->Dot(*motor.mTargetOrientation)), 0.0f, 1.0f)));
                    if (body == leg->mKnee && motor.mCurrentHingeAngle && motor.mTargetHingeAngle)
                        line << " kneeA=" << osg::RadiansToDegrees(*motor.mCurrentHingeAngle) << ","
                             << osg::RadiansToDegrees(*motor.mTargetHingeAngle);
                }
                Log(Debug::Info) << line.str() << " actor=" << getPtr().getCellRef().getRefId();
            }
#ifdef OPENMW_RAGDOLL_DEV_API
        // OPENMW_RAGDOLL_ARM_TRACE: the player's left arm motors every 15
        // drives, with the drive source and the masked bodies.
        static const auto armTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TRACE") != nullptr; });
        static const auto& armTrace = armTrace_tuned.get();
        if (armTrace && mLeftArm && getPtr() == MWMechanics::getPlayer() && ++mArmTraceTick % 15 == 0)
            for (const std::size_t body : { mLeftArm->mShoulder, mLeftArm->mElbow,
                     mRightArm ? mRightArm->mShoulder : mLeftArm->mShoulder,
                     mRightArm ? mRightArm->mElbow : mLeftArm->mElbow,
                     mLeftLeg ? mLeftLeg->mHip : mLeftArm->mShoulder, mLeftLeg ? mLeftLeg->mKnee : mLeftArm->mElbow })
            {
                RagdollCore::MotorTargetTelemetry motor;
                mRagdoll->captureMotorTargetTelemetry(body, motor);
                const bool masked = std::find(disabled.begin(), disabled.end(), body) != disabled.end();
                Log(Debug::Info) << "RAGDOLL_ARM source=" << source << " mode="
                                 << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1)
                                 << " body=" << body << " applied=" << applied << " masked=" << masked
                                 << " disabled=" << disabled.size()
                                 << " state=" << (motor.mDrive ? motor.mDrive->mSwingOrHingeState : -1)
                                 << " hz=" << (motor.mDrive ? motor.mDrive->mSwingOrHingeSpring.mFrequencyOrStiffness : -1)
                                 << " maxT=" << (motor.mDrive ? motor.mDrive->mMaximumTorque.GetX() : -1)
                                 << " brace=" << (mLeftArmTarget && mLeftArmTarget->mBrace)
                                 << " request=" << mLeftArmTarget.has_value();
            }
#endif
        // The player's commanded pose is also the weapon drive's target
        // (applyPlayerWeaponDrive), not only a recorder observation.
        if (getPtr() == MWMechanics::getPlayer())
        {
            mManualMotorPose = pose;
            mManualMotorPoseTick = mCurrentContactPhysicsStep;
            mManualMotorPoseApplied = applied;
            mManualDisabledMotors.assign(disabled.begin(), disabled.end());
        }
        if (!balanceMeasurementEnabled())
            return applied;
        mBalanceComposedStep.reset();
        mBalanceComposedAngles = {};
        mBalanceComposedFeet = {};
        mBalanceComposedSource = applied ? source : "pose-submission-rejected";
        if (!applied)
            return false;
        ++mBalanceComposedPoseSerial;
        mBalanceComposedStep = mCurrentContactPhysicsStep;
        const std::array legs{ mLeftLeg, mRightLeg };
        const std::array feet{ mLeftFootBodyIndex, mRightFootBodyIndex };
        for (std::size_t side = 0; side < legs.size(); ++side)
        {
            if (legs[side])
                mBalanceComposedAngles[side] = mRagdoll->getPoseHingeAngle(pose, legs[side]->mKnee);
            if (feet[side])
                mBalanceComposedFeet[side] = mRagdoll->getWorldBodyPosition(pose, *feet[side]);
        }
        return true;
    }


    // Called under mContactMutex while Jolt already owns both body locks.
        void PassiveRagdollEntry::observeBalanceContact(std::size_t bodyIndex, const JPH::Body& selfBody,
        const JPH::Body& surfaceBody, const JPH::ContactManifold& manifold,
        bool firstBody, float friction)
    {
        if (!balanceMeasurementEnabled())
            return;
        const auto slot = mLeftFootBodyIndex && bodyIndex == *mLeftFootBodyIndex ? 0
            : mRightFootBodyIndex && bodyIndex == *mRightFootBodyIndex ? 1 : -1;
        if (slot < 0)
            return;
        if (!RagdollCore::replaceBalanceContactObservations(mBalanceContactObservations, bodyIndex,
                firstBody ? selfBody : surfaceBody, firstBody ? surfaceBody : selfBody,
                manifold, firstBody, friction))
            mBalanceFootGeometryComplete[slot] = false;
    }


    // Immediately before Update, after every control/activation operation.
    // No callback does not prove no support for a sleeping foot. Do not
    // wake it for telemetry; retain that availability gap instead.
        void PassiveRagdollEntry::prepareBalanceStep(const JPH::PhysicsSystem& physics)
    {
        prepareBalanceIntent();
        mBalanceFootActiveBeforeUpdate = {};
        if (!balanceMeasurementEnabled() || !mRagdoll)
            return;
        mBalanceKneesBeforeUpdate = {};
        mBalanceReferenceFeetBeforeUpdate = {};
        const std::array legs{ mLeftLeg, mRightLeg };
        for (std::size_t side = 0; side < legs.size(); ++side)
        {
            auto& knee = mBalanceKneesBeforeUpdate[side];
            if (!legs[side])
            {
                knee.mMotorAvailability = "missing-leg";
                continue;
            }
            knee.mBodyIndex = legs[side]->mKnee;
            knee.mAnimationAvailability = mBalanceAnimationAvailability;
            knee.mEvaluatedAnimationAngle = mBalanceAnimationAngles[side];
            if (mBalanceAnimationSampleNextStep)
            {
                knee.mAnimationSampleSerial = mBalanceAnimationSampleSerial;
                knee.mAnimationSampleNextPhysicsStep = mBalanceAnimationSampleNextStep;
            }
            if (mBalanceComposedStep == mCurrentContactPhysicsStep)
            {
                knee.mComposedAngle = mBalanceComposedAngles[side];
                knee.mComposedPoseSerial = mBalanceComposedPoseSerial;
                knee.mComposedPhysicsStep = mBalanceComposedStep;
                knee.mComposedSource = mBalanceComposedSource;
                knee.mComposedAvailability = knee.mComposedAngle ? "accepted-pose-submission" : "pose-hinge-unavailable";
            }
            RagdollCore::MotorTargetTelemetry motor;
            const bool positionTarget = mRagdoll->captureMotorTargetTelemetry(*knee.mBodyIndex, motor);
            knee.mMotorObservationPhysicsStep = mCurrentContactPhysicsStep;
            if (motor.mDrive)
                knee.mMotorState = motor.mDrive->mSwingOrHingeState;
            if (positionTarget && motor.mConstraintType == RagdollCore::ConstraintType::Hinge)
            {
                knee.mRequestedMotorAngle = motor.mRequestedHingeAngle;
                knee.mFinalMotorAngle = motor.mTargetHingeAngle;
                if (motor.mRequestedHingeAngle)
                    knee.mRequestedToFinalDelta = motor.mTargetClampDelta;
                // This is the target at Update entry. Experimental solver
                // bridges may replace velocity/load commands internally;
                // do not claim it is an in-solver command observation.
                knee.mMotorAvailability = motor.mRequestedHingeAngle
                    ? "recorded-request-and-target-before-update" : "target-before-update-request-unrecorded";
            }
            else
                knee.mMotorAvailability = "no-position-target-before-update";
        }
        const std::array feet{ mLeftFootBodyIndex, mRightFootBodyIndex };
        for (std::size_t side = 0; side < feet.size(); ++side)
        {
            if (!feet[side] || *feet[side] >= mRagdoll->getBodyCount())
                continue;
            if (mMotorTargetCaptured)
                mBalanceReferenceFeetBeforeUpdate[side] = mRagdoll->getWorldBodyPosition(mMotorTargetPose, *feet[side]);
            JPH::BodyLockRead lock(physics.GetBodyLockInterface(), mRagdoll->getBodyId(*feet[side]));
            mBalanceFootActiveBeforeUpdate[side] = lock.Succeeded() && lock.GetBody().IsActive();
        }
    }


        auto PassiveRagdollEntry::balanceSegmentEndName(RagdollCore::BalanceSupportSegmentEnd end) -> const char*
    {
        switch (end)
        {
            case RagdollCore::BalanceSupportSegmentEnd::Open: return "open";
            case RagdollCore::BalanceSupportSegmentEnd::Unsupported: return "unsupported";
            case RagdollCore::BalanceSupportSegmentEnd::UnknownSupport: return "unknown-support";
            case RagdollCore::BalanceSupportSegmentEnd::MissingPhysicsSteps: return "missing-steps";
            case RagdollCore::BalanceSupportSegmentEnd::LifecycleInvalidated: return "lifecycle-invalidated";
        }
        return "unknown-enum";
    }


        void PassiveRagdollEntry::resetBalanceEpisodes(std::string_view reason)
    {
        if (!balanceMeasurementEnabled())
            return;
        const auto previous = mBalanceEpisodes.getGeneration();
        const auto lastStep = mBalanceEpisodes.getLastPhysicsStep();
        const auto reset = mBalanceEpisodes.reset({ mSerial, mBalanceLifecycleEpoch });
        if (!reset.mChanged)
            return;
        for (std::size_t side = 0; side < 2; ++side)
            if (reset.mClosedSegments[side])
                mPendingInvalidatedBalanceSegments[side] = reset.mClosedSegments[side];
        if (!balanceTelemetryEnabled())
            return;
        // Reset is a lifecycle event, not an invented physics sample. This
        // row also preserves closure on erase when no later cache exists.
        std::ostringstream row;
        row << std::dec << "RAGDOLL_BALANCE_EPISODE_RESET schema=1 actor_serial=" << mSerial
            << " epoch=" << mBalanceLifecycleEpoch << " previous_epoch_known=" << previous.has_value();
        if (previous)
            row << " previous_epoch=" << previous->mLifecycleEpoch;
        row << " last_step_known=" << lastStep.has_value();
        if (lastStep)
            row << " last_step=" << *lastStep;
        row << " reason=" << std::quoted(std::string(reason));
        Log(Debug::Info) << row.str();
    }


        void PassiveRagdollEntry::traceBalanceEpisodes(const PassiveRagdollBalanceState& snapshot)
    {
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& foot = snapshot.mFootEpisodes[side];
            std::ostringstream row;
            row << std::dec << std::setprecision(17)
                << "RAGDOLL_BALANCE_EPISODE schema=1 actor_serial=" << snapshot.mActorSerial
                << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
                << " foot=" << (side == 0 ? "left" : "right")
                << " status=" << snapshot.mEpisodeConsumeStatus
                << " missing_steps=" << snapshot.mEpisodeMissingSteps
                << " total_missing_steps=" << snapshot.mEpisodeTotalMissingSteps
                << " support=" << balanceAvailability(foot.mAvailability)
                << " unknown_steps=" << foot.mObservedUnknownSteps
                << " unknown_duration=" << foot.mObservedUnknownDuration;
            const auto segment = [&](std::string_view name, const auto& value) {
                row << ' ' << name << "_known=" << value.has_value();
                if (!value)
                    return;
                row << ' ' << name << "_actor=" << value->mGeneration.mActorSerial
                    << ' ' << name << "_epoch=" << value->mGeneration.mLifecycleEpoch
                    << ' ' << name << "_first=" << value->mFirstPhysicsStep
                    << ' ' << name << "_last=" << value->mLastPhysicsStep
                    << ' ' << name << "_onset=" << value->mOnsetObserved
                    << ' ' << name << "_end=" << balanceSegmentEndName(value->mEnd)
                    << ' ' << name << "_support_steps=" << value->mSupportedSteps
                    << ' ' << name << "_support_duration=" << value->mObservedSupportDuration
                    << ' ' << name << "_slip_steps=" << value->mMeasuredSlipSteps
                    << ' ' << name << "_slip_duration=" << value->mObservedSlipDuration
                    << ' ' << name << "_travel_known=" << value->mObservedMaximumTangentTravel.has_value();
                if (value->mObservedMaximumTangentTravel)
                    row << ' ' << name << "_travel=" << *value->mObservedMaximumTangentTravel;
                row << ' ' << name << "_slip_complete=" << value->mSlipComplete
                    << ' ' << name << "_episode_complete=" << value->hasCompleteSupportEpisode()
                    << ' ' << name << "_episode_travel_complete=" << value->hasCompleteEpisodeTravel();
            };
            segment("current", foot.mCurrentSegment);
            segment("closed", snapshot.mClosedSupportSegments[side]);
            segment("invalidated", snapshot.mInvalidatedSupportSegments[side]);
            Log(Debug::Info) << row.str();
        }
    }


        void PassiveRagdollEntry::traceBalanceSnapshot(const PassiveRagdollBalanceState& snapshot)
    {
        std::ostringstream row;
        row << std::dec << std::setprecision(17);
        const auto optional = [&](std::string_view name, const auto& value) {
            row << ' ' << name << "_known=" << value.has_value();
            if (value)
                row << ' ' << name << '=' << *value;
        };
        const auto vector = [&](std::string_view name, const auto& value) {
            row << ' ' << name << '=' << value.GetX() << ',' << value.GetY() << ',' << value.GetZ();
        };
        row << "RAGDOLL_BALANCE schema=2 actor_serial=" << snapshot.mActorSerial
            << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
            << " actor=" << std::quoted(snapshot.mActorRecord)
            << " invalidation=" << std::quoted(snapshot.mLastInvalidation)
            << " dt=" << snapshot.mDuration << " update_error=" << snapshot.mUpdateError
            << " powered=" << snapshot.mPowered << " root_kinematic=" << snapshot.mRootKinematic
            << " authority_enabled=" << snapshot.mAuthorityEnabled << " route=" << snapshot.mRoute
            << " authority=" << snapshot.mAuthority
            << " authority_applied=" << snapshot.mAuthorityApplied
            << " authority_demand=" << snapshot.mAuthorityDemand
            << " authority_baseline=" << snapshot.mAuthorityBaseline
            << " authority_baseline_available=" << snapshot.mAuthorityBaselineAvailable
            << " authority_disturbance=" << snapshot.mAuthorityDisturbance
            << " authority_support_loss=" << snapshot.mAuthoritySupportLoss
            << " authority_unsupported_time=" << snapshot.mAuthorityUnsupportedTime
            << " authority_consumed_impulse=" << snapshot.mAuthorityConsumedImpulse
            << " authority_receipt_count=" << snapshot.mAuthorityConsumedReceiptCount
            << " authority_first_receipt=" << snapshot.mAuthorityFirstConsumedReceipt
            << " authority_last_receipt=" << snapshot.mAuthorityLastConsumedReceipt
            << " authority_missing_steps=" << snapshot.mAuthorityMissingPhysicsSteps
            << " authority_status=" << snapshot.mAuthorityStatus
            << " authority_correction=" << snapshot.mAuthorityCorrection
            << " authority_leg_mask=" << snapshot.mAuthorityCorrectedLegMask
            << " mode_before_observation=" << snapshot.mModeBeforeObservation
            << " test_step_multiplier=" << snapshot.mTestStepMultiplier
            << " weapon=" << std::quoted(snapshot.mWeaponRecord)
            << " weapon_attached=" << snapshot.mWeaponAttached
            << " mass_known=" << snapshot.mMass.has_value()
            << " mass_body_count=" << snapshot.mMassBodies.size()
            << " support_normal_minimum_dot=" << snapshot.mSupportNormalMinimumDot
            << " support=" << balanceAvailability(snapshot.mCenterOfMassSupport.mAvailability)
            << " capture_applicability=" << snapshot.mCapturePointApplicability
            << " capture_point_known=" << snapshot.mCapturePoint.has_value()
            << " plane_height_tolerance=" << snapshot.mPlaneHeightTolerance
            << " plane_normal_tolerance=" << snapshot.mPlaneNormalTolerance;
        optional("replay_seed", snapshot.mReplaySeed);
        optional("excluded_detached_weapon", snapshot.mExcludedDetachedWeapon);
        optional("com_support_distance", snapshot.mCenterOfMassSupport.mHorizontalDistance);
        optional("support_min_height", snapshot.mCenterOfMassSupport.mMinimumContactHeight);
        optional("support_max_height", snapshot.mCenterOfMassSupport.mMaximumContactHeight);
        optional("support_plane_height", snapshot.mSupportPlaneHeight);
        optional("capture_support_distance", snapshot.mCapturePointSupport.mHorizontalDistance);
        if (snapshot.mMass)
        {
            row << " total_mass=" << snapshot.mMass->mTotalMass;
            vector("com", snapshot.mMass->mCenterOfMass);
            vector("com_velocity", snapshot.mMass->mCenterOfMassVelocity);
        }
        if (snapshot.mCapturePoint)
            vector("capture_point", *snapshot.mCapturePoint);
        vector("root_reaction_offset", snapshot.mRootReactionOffset);
        vector("root_reaction_velocity", snapshot.mRootReactionVelocity);
        vector("gravity", snapshot.mGravity);
        // Idle columns of the removed animation-assisted pelvis assist.
        row << " external_pelvis_assist=0";
        vector("external_pelvis_force", JPH::Vec3::sZero());
        vector("external_pelvis_torque", JPH::Vec3::sZero());
        for (std::size_t side = 0; side < 2; ++side)
        {
            const std::string name = side == 0 ? "left" : "right";
            const auto& slip = snapshot.mFootSlip[side];
            row << ' ' << name << "_active_before=" << snapshot.mFootActiveBeforeUpdate[side]
                << ' ' << name << "_geometry_complete=" << snapshot.mFootGeometryComplete[side]
                << ' ' << name << "_contacts_complete=" << snapshot.mFootContactsComplete[side]
                << ' ' << name << "_reason=" << snapshot.mFootAvailabilityReason[side]
                << ' ' << name << "_support=" << balanceAvailability(slip.mAvailability);
            optional(name + "_foot_body", snapshot.mFootBodyIndices[side]);
            optional(name + "_normal_impulse", snapshot.mFootNormalImpulse[side]);
            optional(name + "_load_fraction", snapshot.mFootLoadFraction[side]);
            optional(name + "_maximum_tangent_speed", slip.mMaximumTangentSpeed);
            optional(name + "_maximum_tangent_distance_step", slip.mMaximumTangentDistanceThisStep);
            optional(name + "_reference_foot_error", snapshot.mReferenceFootError[side]);
        }
        row << " episode_schema=1 knee_schema=1 intent_schema=1 contact_count=" << snapshot.mContacts.size();
        Log(Debug::Info) << row.str();

        // The log stream has a bounded line buffer. Keep each bilateral
        // stage record independent instead of corrupting a long main row.
        for (std::size_t side = 0; side < 2; ++side)
        {
            row.str({});
            row.clear();
            const std::string name = side == 0 ? "left" : "right";
            const auto& knee = snapshot.mKnees[side];
            row << "RAGDOLL_BALANCE_KNEE schema=1 actor_serial=" << snapshot.mActorSerial
                << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
                << " foot=" << name
                << ' ' << name << "_knee_motor=" << knee.mMotorAvailability
                << ' ' << name << "_knee_clip=" << knee.mClipAvailability
                << ' ' << name << "_knee_composed=" << knee.mComposedAvailability;
            optional(name + "_composed_foot_error", snapshot.mComposedFootError[side]);
            row << ' ' << name << "_composed_foot_availability=" << snapshot.mComposedFootAvailability[side]
                << ' ' << name << "_animation_availability=" << knee.mAnimationAvailability
                << ' ' << name << "_composed_source=" << knee.mComposedSource;
            if (snapshot.mComposedFootReference[side])
                vector(name + "_composed_foot_reference", *snapshot.mComposedFootReference[side]);
            if (snapshot.mActualFootOrigin[side])
                vector(name + "_actual_foot_origin", *snapshot.mActualFootOrigin[side]);
            if (snapshot.mComposedFootErrorVector[side])
                vector(name + "_composed_foot_error_vector", *snapshot.mComposedFootErrorVector[side]);
            optional(name + "_knee_animation", knee.mEvaluatedAnimationAngle);
            optional(name + "_animation_sample_serial", knee.mAnimationSampleSerial);
            optional(name + "_animation_sample_next_step", knee.mAnimationSampleNextPhysicsStep);
            optional(name + "_knee_composed_angle", knee.mComposedAngle);
            optional(name + "_composed_serial", knee.mComposedPoseSerial);
            optional(name + "_composed_step", knee.mComposedPhysicsStep);
            optional(name + "_motor_observation_step", knee.mMotorObservationPhysicsStep);
            optional(name + "_motor_state", knee.mMotorState);
            optional(name + "_knee_final_to_actual", knee.mFinalToActualDelta);
            optional(name + "_knee_actual", knee.mActualAngle);
            optional(name + "_knee_requested", knee.mRequestedMotorAngle);
            optional(name + "_knee_final", knee.mFinalMotorAngle);
            optional(name + "_knee_minimum", knee.mMinimumAngle);
            optional(name + "_knee_maximum", knee.mMaximumAngle);
            optional(name + "_knee_adjustment", knee.mRequestedToFinalDelta);
            Log(Debug::Info) << row.str();
        }

        for (const auto& body : snapshot.mMassBodies)
        {
            row.str({});
            row.clear();
            row << "RAGDOLL_BALANCE_MASS schema=2 actor_serial=" << snapshot.mActorSerial
                << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
                << " body=" << body.mBodyIndex << " body_id=" << body.mBodyId.GetIndexAndSequenceNumber()
                << " mass=" << body.mMass << " active=" << body.mActive
                << " declared_kinematic_root=" << body.mDeclaredKinematicRoot;
            vector("com", body.mCenterOfMass);
            vector("velocity", body.mVelocity);
            Log(Debug::Info) << row.str();
        }
        for (std::size_t index = 0; index < snapshot.mContacts.size(); ++index)
        {
            row.str({});
            row.clear();
            const auto& point = snapshot.mContacts[index];
            const auto& source = snapshot.mContactSources[index];
            row << "RAGDOLL_BALANCE_CONTACT schema=2 actor_serial=" << snapshot.mActorSerial
                << " step=" << snapshot.mPhysicsStep << " epoch=" << snapshot.mLifecycleEpoch
                << " point=" << index << " body=" << point.mContact.mBodyIndex;
            row << " self_body_id=" << source.mSelfBodyId.GetIndexAndSequenceNumber()
                << " surface_body_id=" << source.mSurfaceBodyId.GetIndexAndSequenceNumber()
                << " subshape1=" << source.mSubShape1 << " subshape2=" << source.mSubShape2
                << " manifold_point=" << source.mPointIndex << " first_body=" << source.mFirstBody;
            optional("surface_static", source.mSurfaceStatic);
            row << " surface_point_known=" << source.mSurfacePoint.has_value();
            if (source.mSurfacePoint)
                vector("surface_point", *source.mSurfacePoint);
            vector("position", point.mContact.mPosition);
            vector("normal", point.mContact.mNormal);
            optional("normal_impulse", point.mContact.mNormalImpulse);
            optional("friction_impulse", point.mContact.mFrictionImpulseMagnitude);
            row << " foot_velocity_known=" << point.mContact.mPointVelocity.has_value()
                << " surface_velocity_known=" << point.mSurfacePointVelocity.has_value();
            if (point.mContact.mPointVelocity)
                vector("foot_velocity", *point.mContact.mPointVelocity);
            if (point.mSurfacePointVelocity)
                vector("surface_velocity", *point.mSurfacePointVelocity);
            Log(Debug::Info) << row.str();
        }
    }

        void PassiveRagdollEntry::invalidateBalanceSnapshot(std::string_view reason)
    {
        mBalanceSnapshot.reset();
        clearPendingBalanceIntent("lifecycle-invalidated");
        mBalanceIntentBeforeUpdate = {};
        ++mBalanceLifecycleEpoch;
        mBalanceLastInvalidation = reason;
        resetBalanceEpisodes(reason);
        mBalanceAuthority.reset({ mSerial, mBalanceLifecycleEpoch });
        mBalanceAuthorityStep = {};
        mBalanceFootAnchors = {};
        mBalanceAuthorityCorrection = balanceAuthorityEnabled() ? "lifecycle-invalidated" : "disabled";
        mBalanceAppliedAuthority = 0;
        mBalanceCorrectedLegMask = 0;
        mBalanceAnimationSampleNextStep.reset();
        mBalanceAnimationAngles = {};
        mBalanceAnimationAvailability = "lifecycle-invalidated";
        mBalanceComposedStep.reset();
        mBalanceComposedAngles = {};
        mBalanceComposedFeet = {};
        mBalanceKneesBeforeUpdate = {};
        mBalanceReferenceFeetBeforeUpdate = {};
    }


        auto PassiveRagdollEntry::balanceAvailability(RagdollCore::BalanceSupportAvailability value) -> const char*
    {
        switch (value)
        {
            case RagdollCore::BalanceSupportAvailability::Supported: return "supported";
            case RagdollCore::BalanceSupportAvailability::Unsupported: return "unsupported";
            case RagdollCore::BalanceSupportAvailability::Unknown: return "unknown";
        }
        return "unknown";
    }


        void PassiveRagdollEntry::captureBalanceStep(const JPH::PhysicsSystem& physics,
        const RagdollCore::ActiveControllerProfile& profile, JPH::EPhysicsUpdateError updateError)
    {
        if (!balanceMeasurementEnabled() || !mRagdoll)
            return;
        if (mBalanceSnapshot && mBalanceSnapshot->mActorSerial == mSerial
            && mBalanceSnapshot->mPhysicsStep >= mCurrentContactPhysicsStep)
            return;
        PassiveRagdollBalanceState snapshot;
        snapshot.mActorSerial = mSerial;
        snapshot.mPhysicsStep = mCurrentContactPhysicsStep;
        snapshot.mLifecycleEpoch = mBalanceLifecycleEpoch;
        snapshot.mLastInvalidation = mBalanceLastInvalidation;
        snapshot.mIntent = mBalanceIntentBeforeUpdate;
        if (snapshot.mIntent.mConsumedPhysicsStep
            && (snapshot.mIntent.mConsumedPhysicsStep != snapshot.mPhysicsStep
                || snapshot.mIntent.mCaptureActorSerial != snapshot.mActorSerial
                || snapshot.mIntent.mCaptureLifecycleEpoch != snapshot.mLifecycleEpoch))
        {
            snapshot.mIntent = {};
            snapshot.mIntent.mAvailability = "snapshot-identity-mismatch";
        }
        snapshot.mActorRecord = getPtr().getCellRef().getRefId().serializeText();
        snapshot.mDuration = mContactStepDuration;
        snapshot.mUpdateError = static_cast<int>(updateError);
        snapshot.mPowered = mPowered;
        snapshot.mRootKinematic = mRagdoll->isRootKinematic();
        snapshot.mAuthorityEnabled = balanceAuthorityEnabled();
        snapshot.mAuthority = mBalanceAuthorityStep.mAuthority;
        snapshot.mAuthorityApplied = mBalanceAppliedAuthority;
        snapshot.mAuthorityDemand = mBalanceAuthorityStep.mDemand;
        snapshot.mAuthorityBaseline = mBalanceAuthorityStep.mBaseline;
        snapshot.mAuthorityDisturbance = mBalanceAuthorityStep.mDisturbance;
        snapshot.mAuthoritySupportLoss = mBalanceAuthorityStep.mSupportLoss;
        snapshot.mAuthorityUnsupportedTime = mBalanceAuthorityStep.mUnsupportedTime;
        snapshot.mAuthorityConsumedImpulse = mBalanceAuthorityStep.mConsumedImpulse;
        snapshot.mAuthorityConsumedReceiptCount = mBalanceAuthorityStep.mConsumedReceiptCount;
        snapshot.mAuthorityFirstConsumedReceipt = mBalanceAuthorityStep.mFirstConsumedReceipt;
        snapshot.mAuthorityLastConsumedReceipt = mBalanceAuthorityStep.mLastConsumedReceipt;
        snapshot.mAuthorityMissingPhysicsSteps = mBalanceAuthorityStep.mMissingPhysicsSteps;
        snapshot.mAuthorityBaselineAvailable = mBalanceAuthorityStep.mBaselineAvailable;
        snapshot.mAuthorityStatus = balanceAuthorityEnabled()
            ? std::string(balanceAuthorityStatusName(mBalanceAuthorityStep.mStatus)) : "disabled";
        snapshot.mAuthorityCorrection = mBalanceAuthorityCorrection;
        snapshot.mAuthorityCorrectedLegMask = mBalanceCorrectedLegMask;
        snapshot.mSupportNormalMinimumDot = profile.mSupportNormalMinimumDot;
        if (mControllerOutput)
            snapshot.mModeBeforeObservation = controllerModeName(mControllerOutput->mMode);
        switch (profile.mLocomotionRoute)
        {
            case RagdollCore::LocomotionRoute::Legacy: snapshot.mRoute = "legacy"; break;
            case RagdollCore::LocomotionRoute::Reference: snapshot.mRoute = "reference"; break;
            case RagdollCore::LocomotionRoute::KinematicRoot: snapshot.mRoute = "kinematic-root"; break;
        }
#ifdef OPENMW_RAGDOLL_DEV_API
        snapshot.mTestStepMultiplier = OMW::TestStepScheduler::requested();
        if (snapshot.mTestStepMultiplier && OMW::TestStepScheduler::active.load())
            snapshot.mReplaySeed = OMW::TestStepScheduler::replaySeed.load();
#endif
        snapshot.mRootReactionOffset = mKinematicRootReactionOffset;
        snapshot.mRootReactionVelocity = mKinematicRootReactionVelocity;
        snapshot.mGravity = physics.GetGravity();
        if (mWeapon)
        {
            snapshot.mWeaponRecord = mWeapon->mRecordId;
            snapshot.mWeaponAttached = mWeapon->mAttached;
            if (!mWeapon->mAttached)
                snapshot.mExcludedDetachedWeapon = mWeapon->mWeaponBody;
        }
        RagdollCore::RagdollTelemetry telemetry;
        const bool telemetryKnown = mRagdoll->captureTelemetry(telemetry);
        if (telemetryKnown)
        {
            std::vector<RagdollCore::BodyTelemetry> assembly;
            std::optional<std::size_t> declaredRoot;
            for (std::size_t body = 0; body < telemetry.mBodies.size(); ++body)
            {
                if (snapshot.mExcludedDetachedWeapon && body == *snapshot.mExcludedDetachedWeapon)
                    continue;
                const auto& sample = telemetry.mBodies[body];
                const bool root = snapshot.mRootKinematic && body == 0;
                if (root)
                    declaredRoot = assembly.size();
                snapshot.mMassBodyIndices.push_back(body);
                snapshot.mMassBodies.push_back({ body, mRagdoll->getBodyId(body), sample.mMass,
                    sample.mActive, root, sample.mCenterOfMass, sample.mMotion.mLinearVelocity });
                assembly.push_back(sample);
            }
            if (!snapshot.mRootKinematic || declaredRoot)
                snapshot.mMass = RagdollCore::measureBalanceMass(assembly, declaredRoot);
        }
        snapshot.mFootActiveBeforeUpdate = mBalanceFootActiveBeforeUpdate;
        snapshot.mFootGeometryComplete = mBalanceFootGeometryComplete;
        const std::array feet{ mLeftFootBodyIndex, mRightFootBodyIndex };
        snapshot.mFootBodyIndices = feet;
        for (std::size_t side = 0; side < feet.size(); ++side)
            if (feet[side] && *feet[side] < mRagdoll->getBodyCount())
            {
                snapshot.mFootBodyIds[side] = mRagdoll->getBodyId(*feet[side]);
                if (mBalanceComposedStep == mCurrentContactPhysicsStep)
                {
                    snapshot.mComposedFootReference[side] = mBalanceComposedFeet[side];
                    snapshot.mComposedFootAvailability[side] = mBalanceComposedFeet[side]
                        ? "postsolve-body-origin-unavailable" : "composed-reference-unavailable";
                }
                if (telemetryKnown && *feet[side] < telemetry.mBodies.size())
                {
                    const auto actual = telemetry.mBodies[*feet[side]].mPosition;
                    snapshot.mActualFootOrigin[side] = actual;
                    if (mBalanceReferenceFeetBeforeUpdate[side])
                        snapshot.mReferenceFootError[side] = static_cast<float>(
                            (*mBalanceReferenceFeetBeforeUpdate[side] - actual).Length());
                    if (snapshot.mComposedFootReference[side])
                    {
                        // Signed vector is actual minus requested origin,
                        // so a positive Z residual identifies excess lift.
                        const JPH::Vec3 error(actual - *snapshot.mComposedFootReference[side]);
                        snapshot.mComposedFootErrorVector[side] = error;
                        snapshot.mComposedFootError[side] = error.Length();
                        snapshot.mComposedFootAvailability[side] = "frozen-reference-to-postsolve-origin";
                    }
                }
            }
        auto contacts = RagdollCore::resolveBalanceContacts(mBalanceContactObservations, physics);
        snapshot.mContacts = std::move(contacts.mContacts);
        for (const auto& observation : mBalanceContactObservations)
        {
            const auto& ground = observation.mGround;
            PassiveRagdollBalanceContactSource source;
            source.mSelfBodyId = ground.mFirstBody ? ground.mPair.GetBody1ID() : ground.mPair.GetBody2ID();
            source.mSurfaceBodyId = ground.mFirstBody ? ground.mPair.GetBody2ID() : ground.mPair.GetBody1ID();
            source.mSubShape1 = ground.mPair.GetSubShapeID1().GetValue();
            source.mSubShape2 = ground.mPair.GetSubShapeID2().GetValue();
            source.mPointIndex = ground.mPointIndex;
            source.mFirstBody = ground.mFirstBody;
            JPH::BodyLockRead lock(physics.GetBodyLockInterface(), source.mSurfaceBodyId);
            if (lock.Succeeded() && lock.GetBody().IsInBroadPhase())
            {
                const auto& surface = lock.GetBody();
                source.mSurfaceStatic = surface.IsStatic();
                const auto point = surface.GetCenterOfMassPosition()
                    + JPH::RVec3(surface.GetRotation() * observation.mSurfaceLocalPoint);
                if (std::isfinite(point.GetX()) && std::isfinite(point.GetY()) && std::isfinite(point.GetZ()))
                    source.mSurfacePoint = point;
            }
            snapshot.mContactSources.push_back(source);
        }
        for (const auto body : contacts.mIncompleteBodyIndices)
            for (std::size_t side = 0; side < feet.size(); ++side)
                if (feet[side] && body == *feet[side])
                    snapshot.mFootGeometryComplete[side] = false;
        for (std::size_t side = 0; side < feet.size(); ++side)
        {
            auto& reason = snapshot.mFootAvailabilityReason[side];
            reason = !snapshot.mFootBodyIds[side] ? "missing-foot"
                : updateError != JPH::EPhysicsUpdateError::None ? "physics-update-error"
                : !snapshot.mFootActiveBeforeUpdate[side] ? "foot-inactive-before-update"
                : !snapshot.mFootGeometryComplete[side] ? "incomplete-contact-geometry" : "complete";
            snapshot.mFootContactsComplete[side] = reason == "complete";
            if (!feet[side])
                continue;
            auto& slip = snapshot.mFootSlip[side];
            slip = RagdollCore::measureBalanceFootSlip(snapshot.mContacts, *feet[side],
                profile.mSupportNormalMinimumDot, snapshot.mFootContactsComplete[side], snapshot.mDuration);
            if (!snapshot.mFootContactsComplete[side])
                continue;
            if (slip.mAvailability == RagdollCore::BalanceSupportAvailability::Unknown)
            {
                reason = "qualified-contact-data-unavailable";
                continue;
            }
            double load = 0;
            for (const auto& point : snapshot.mContacts)
                if (point.mContact.mBodyIndex == *feet[side]
                    && point.mContact.mNormal.Normalized().GetZ() >= profile.mSupportNormalMinimumDot
                    && point.mContact.mNormalImpulse && *point.mContact.mNormalImpulse > 0)
                    load += *point.mContact.mNormalImpulse;
            if (std::isfinite(load))
                snapshot.mFootNormalImpulse[side] = load;
            if (slip.mAvailability == RagdollCore::BalanceSupportAvailability::Supported
                && !slip.mMaximumTangentSpeed)
                reason = "relative-point-velocity-unavailable";
        }
        if (snapshot.mFootNormalImpulse[0] && snapshot.mFootNormalImpulse[1])
        {
            const double total = *snapshot.mFootNormalImpulse[0] + *snapshot.mFootNormalImpulse[1];
            if (std::isfinite(total) && total > 0)
                for (std::size_t side = 0; side < feet.size(); ++side)
                    snapshot.mFootLoadFraction[side] = *snapshot.mFootNormalImpulse[side] / total;
        }
        if (snapshot.mMass && feet[0] && feet[1])
            snapshot.mCenterOfMassSupport = RagdollCore::measureBalanceSupport(
                snapshot.mMass->mCenterOfMass, snapshot.mContacts, { *feet[0], *feet[1] }, profile,
                snapshot.mFootContactsComplete[0] && snapshot.mFootContactsComplete[1]);

        // Capture-point applicability is a separate, conservative gate.
        // Use the opposing STATIC material points, not penetration midpoints
        // or foot origins, to identify a stationary horizontal plane.
        if (snapshot.mCenterOfMassSupport.mAvailability == RagdollCore::BalanceSupportAvailability::Unsupported)
            snapshot.mCapturePointApplicability = "unsupported";
        else if (snapshot.mCenterOfMassSupport.mAvailability == RagdollCore::BalanceSupportAvailability::Supported)
        {
            std::optional<double> minimumHeight;
            double maximumHeight = std::numeric_limits<double>::lowest();
            snapshot.mCapturePointApplicability = "valid-stationary-horizontal-plane";
            for (std::size_t i = 0; i < snapshot.mContacts.size(); ++i)
            {
                const auto& point = snapshot.mContacts[i].mContact;
                if (!point.mNormalImpulse || *point.mNormalImpulse <= 0
                    || point.mNormal.Normalized().GetZ() < profile.mSupportNormalMinimumDot)
                    continue;
                if (!point.mNormal.Normalized().IsClose(JPH::Vec3::sAxisZ(),
                        snapshot.mPlaneNormalTolerance * snapshot.mPlaneNormalTolerance))
                {
                    snapshot.mCapturePointApplicability = "support-not-horizontal";
                    break;
                }
                const auto& source = snapshot.mContactSources[i];
                if (!source.mSurfaceStatic || !*source.mSurfaceStatic)
                {
                    snapshot.mCapturePointApplicability = "support-not-known-static";
                    break;
                }
                if (!source.mSurfacePoint)
                {
                    snapshot.mCapturePointApplicability = "invalid-support-height";
                    break;
                }
                const double height = source.mSurfacePoint->GetZ();
                minimumHeight = minimumHeight ? std::min(*minimumHeight, height) : height;
                maximumHeight = std::max(maximumHeight, height);
            }
            const auto gravity = physics.GetGravity();
            if (snapshot.mCapturePointApplicability == "valid-stationary-horizontal-plane")
            {
                if (!minimumHeight || maximumHeight - *minimumHeight > snapshot.mPlaneHeightTolerance)
                    snapshot.mCapturePointApplicability = "support-not-coplanar";
                else if (gravity.GetX() != 0 || gravity.GetY() != 0 || gravity.GetZ() >= 0)
                    snapshot.mCapturePointApplicability = "gravity-not-vertical-downward";
                else
                {
                    snapshot.mSupportPlaneHeight = *minimumHeight;
                    snapshot.mCapturePoint = RagdollCore::calculateBalanceCapturePoint(
                        *snapshot.mMass, *minimumHeight, -gravity.GetZ());
                    if (!snapshot.mCapturePoint)
                        snapshot.mCapturePointApplicability = "invalid-com-height-or-gravity";
                    else
                        snapshot.mCapturePointSupport = RagdollCore::measureBalanceSupport(*snapshot.mCapturePoint,
                            snapshot.mContacts, { *feet[0], *feet[1] }, profile, true);
                }
            }
        }
        snapshot.mKnees = mBalanceKneesBeforeUpdate;
        for (auto& knee : snapshot.mKnees)
        {
            if (!knee.mBodyIndex || !telemetryKnown)
                continue;
            for (const auto& joint : telemetry.mConstraints)
                if (joint.mChildBodyIndex == *knee.mBodyIndex)
                {
                    knee.mActualAngle = joint.mHingeAngle;
                    knee.mMinimumAngle = joint.mHingeMinimum;
                    knee.mMaximumAngle = joint.mHingeMaximum;
                    if (knee.mActualAngle && knee.mFinalMotorAngle)
                        knee.mFinalToActualDelta = std::abs(*knee.mActualAngle - *knee.mFinalMotorAngle);
                }
        }
        const RagdollCore::BalanceEpisodeGeneration episodeGeneration{ mSerial, mBalanceLifecycleEpoch };
        if (!mBalanceEpisodes.getGeneration() || *mBalanceEpisodes.getGeneration() != episodeGeneration)
            resetBalanceEpisodes("capture-bind");
        const auto episode = mBalanceEpisodes.consume(
            episodeGeneration, snapshot.mPhysicsStep, snapshot.mDuration, snapshot.mFootSlip);
        switch (episode.mStatus)
        {
            case RagdollCore::BalanceEpisodeConsumeStatus::Consumed:
                snapshot.mEpisodeConsumeStatus = "consumed"; break;
            case RagdollCore::BalanceEpisodeConsumeStatus::UnboundGeneration:
                snapshot.mEpisodeConsumeStatus = "unbound-generation"; break;
            case RagdollCore::BalanceEpisodeConsumeStatus::WrongGeneration:
                snapshot.mEpisodeConsumeStatus = "wrong-generation"; break;
            case RagdollCore::BalanceEpisodeConsumeStatus::DuplicatePhysicsStep:
                snapshot.mEpisodeConsumeStatus = "duplicate-step"; break;
            case RagdollCore::BalanceEpisodeConsumeStatus::OlderPhysicsStep:
                snapshot.mEpisodeConsumeStatus = "older-step"; break;
            case RagdollCore::BalanceEpisodeConsumeStatus::InvalidDuration:
                snapshot.mEpisodeConsumeStatus = "invalid-duration"; break;
        }
        snapshot.mEpisodeMissingSteps = episode.mMissingPhysicsSteps;
        snapshot.mEpisodeTotalMissingSteps = mBalanceEpisodes.getMissingPhysicsStepCount();
        snapshot.mFootEpisodes = mBalanceEpisodes.getFeet();
        snapshot.mClosedSupportSegments = episode.mClosedSegments;
        snapshot.mInvalidatedSupportSegments = mPendingInvalidatedBalanceSegments;

        mBalanceSnapshot = std::move(snapshot);
        mPendingInvalidatedBalanceSegments = {};
        if (balanceTelemetryEnabled())
        {
            traceBalanceSnapshot(*mBalanceSnapshot);
            traceBalanceIntent(*mBalanceSnapshot);
            traceBalanceEpisodes(*mBalanceSnapshot);
        }
    }


        auto PassiveRagdollEntry::balanceAuthorityStatusName(RagdollCore::BalanceAuthorityConsumeStatus status) -> std::string_view
    {
        switch (status)
        {
            case RagdollCore::BalanceAuthorityConsumeStatus::Consumed: return "consumed";
            case RagdollCore::BalanceAuthorityConsumeStatus::UnboundGeneration: return "unbound-generation";
            case RagdollCore::BalanceAuthorityConsumeStatus::WrongGeneration: return "wrong-generation";
            case RagdollCore::BalanceAuthorityConsumeStatus::InvalidDuration: return "invalid-duration";
            case RagdollCore::BalanceAuthorityConsumeStatus::DuplicatePhysicsStep: return "duplicate-step";
            case RagdollCore::BalanceAuthorityConsumeStatus::OlderPhysicsStep: return "older-step";
        }
        return "unknown";
    }


        void PassiveRagdollEntry::stepBalanceAuthority(std::uint64_t physicsStep, float duration)
    {
        const RagdollCore::BalanceAuthorityGeneration generation{ mSerial, mBalanceLifecycleEpoch };
        if (!mBalanceAuthority.getGeneration() || *mBalanceAuthority.getGeneration() != generation)
            mBalanceAuthority.reset(generation);
        mBalanceAuthorityStep = {};
        mBalanceAuthorityCorrection = balanceAuthorityEnabled() ? "no-feasible-target" : "disabled";
        mBalanceAppliedAuthority = 0;
        mBalanceCorrectedLegMask = 0;
        if (!balanceAuthorityEnabled())
        {
            mBalanceAuthority.suspend();
            mBalanceFootAnchors = {};
            return;
        }
        const bool standingOwner = mPowered && mRagdoll && mRagdoll->isRootKinematic()
            && mControllerOutput
            && mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
            && mRuntimeProfile
            && mRuntimeProfile->mActiveController.mLocomotionRoute
                == RagdollCore::LocomotionRoute::KinematicRoot;
        if (!standingOwner)
        {
            mBalanceAuthority.suspend();
            mBalanceFootAnchors = {};
            mBalanceAuthorityCorrection = "ownership-ineligible";
            return;
        }

        RagdollCore::BalanceAuthorityInput input;
        input.mGeneration = generation;
        input.mPhysicsStep = physicsStep;
        input.mDuration = duration;
        if (mBalanceSnapshot && mBalanceSnapshot->mActorSerial == mSerial
            && mBalanceSnapshot->mLifecycleEpoch == mBalanceLifecycleEpoch
            && mBalanceSnapshot->mPhysicsStep != std::numeric_limits<std::uint64_t>::max()
            && mBalanceSnapshot->mPhysicsStep + 1 == physicsStep)
        {
            input.mSupport = mBalanceSnapshot->mCenterOfMassSupport.mAvailability;
            const auto& intent = mBalanceSnapshot->mIntent;
            if (intent.mFilteredCommandVelocity && intent.mConsumedPhysicsStep
                && *intent.mConsumedPhysicsStep == mBalanceSnapshot->mPhysicsStep)
            {
                const auto velocity = *intent.mFilteredCommandVelocity;
                input.mWalking = velocity.GetX() * velocity.GetX() + velocity.GetY() * velocity.GetY() > 1e-6f;
            }
        }
        mBalanceAuthorityStep = mBalanceAuthority.consume(input, mBalanceAuthorityProfile);
    }


        void PassiveRagdollEntry::observeBalanceDisturbance(
        std::uint64_t occurrencePhysicsStep, float magnitude, JPH::BodyID affectedBody)
    {
        if (!balanceAuthorityEnabled() || !std::isfinite(magnitude) || magnitude < 0.0f
            || mBalanceNextReceiptSerial == 0
            || mBalanceNextReceiptSerial == std::numeric_limits<std::uint64_t>::max())
            return;
        const RagdollCore::BalanceAuthorityGeneration generation{ mSerial, mBalanceLifecycleEpoch };
        if (!mBalanceAuthority.getGeneration() || *mBalanceAuthority.getGeneration() != generation)
            mBalanceAuthority.reset(generation);
        const std::uint64_t serial = mBalanceNextReceiptSerial++;
        const RagdollCore::BalanceDisturbanceReceipt receipt{ generation, serial, serial,
            occurrencePhysicsStep, occurrencePhysicsStep,
            RagdollCore::BalanceDisturbancePhase::BeforeUpdate, magnitude,
            affectedBody.GetIndexAndSequenceNumber() };
        (void)mBalanceAuthority.receive(receipt);
    }

        auto PassiveRagdollEntry::swingFootworkActive() const -> bool
    {
        return (swingHipsSettings()[4] > 0.0f && mSwingWeight > 0.05f) || mHscLungeShift > 2.0f;
    }

        auto PassiveRagdollEntry::swingHipsSettings() -> const std::array<float, 5>&
    {
        static const auto hips_tuned = RagdollCore::tuned<std::array<float, 5>>([] {
            std::array<float, 5> value{ 0.35f, 6.0f, 0.12f, 0.35f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_HIPS"))
                std::sscanf(text, "%f,%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3], &value[4]);
            return value;
        });
        static const auto& hips = hips_tuned.get();
        return hips;
    }

        auto PassiveRagdollEntry::swingHipsAndWeight(float duration) -> std::pair<float, JPH::Vec3>
    {
        const auto& hips = swingHipsSettings();
        const bool standing = mControllerOutput && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        // On the KINETIC-2 wheel the planner gives the hips their turn
        // (K2_HIP_TURN), already smooth and taken out of the spine's: it is
        // followed closely (30/s), so the chest's sum stays the keys'.
        // Square the pelvis forward during a standing kick so bladed 2H
        // guards (e.g. warhammer) do not twist the kicking leg sideways.
        const bool wheelHips = mHscActive;
        stepFootwork(duration);
        stepCombatOverlayHips(duration);
        float wantTurn = standing && wheelHips ? mWheel.trunk().mHipTurn
            : standing ? hips[0] * mFistTwist : 0.0f;
        if (standing)
            wantTurn += mCombatHips.mTurn + mFootworkTurnShown;
        if (standing && kicking() && !mKickFlying)
        {
            const float kickSquare = mKickSwung
                ? std::clamp(RagdollCore::kickPath(kickPathTimes(), mKickTime).mWeight, 0.0f, 1.0f)
                : 0.75f;
            wantTurn *= (1.0f - kickSquare);
            // The turn itself is mostly the clip's: the two-handed idle holds the pelvis ~30 deg to the
            // right, which the wheel's turn above does not have. It is taken out for the kick and comes
            // back with the kick's weight (the leg swings in the pelvis' plane: turned, the foot stopped
            // 20 u short of a foe right in front, every time with a warhammer).
            if (mKinematicRootLocalRotation)
            {
                const JPH::Vec3 facing = *mKinematicRootLocalRotation * JPH::Vec3::sAxisY();
                if (std::hypot(facing.GetX(), facing.GetY()) > 0.5f)
                    wantTurn -= kickSquare * std::clamp(std::atan2(facing.GetX(), facing.GetY()), -1.0f, 1.0f);
            }
        }
        mSwingHipTurn += (wantTurn - mSwingHipTurn) * std::clamp(duration * (wheelHips ? 30.0f : 8.0f), 0.0f, 1.0f);
        const float rate = -1.0f / std::max(hips[3], 1e-3f);
        mSwingWeight = std::clamp(mSwingWeight + rate * duration, 0.0f, 1.0f);
        const JPH::Vec3 travel(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY(), 0.0f);
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f);
        // Smoothstep: no jerk at either end of the shift.
        const float w = mSwingWeight * mSwingWeight * (3.0f - 2.0f * mSwingWeight);
        // The limp (alpha 0.4 item 7): standing on a wounded leg alone,
        // the body sinks (woundSettings()[2] units at a full wound); the
        // weaker leg motors alone did not show under the soft root.
        float dip = 0.0f;
        if (standing && footfallEnabled())
            for (std::size_t side = 0; side < 2; ++side)
                if (footfallPinnedAt(side) && !footfallPinnedAt(1 - side))
                    dip = woundSettings()[2] * limbWound(side == 0, false);
        // A leg giving out (RXN-02 M5): the body drops toward that knee.
        if (legGiveOutSettings()[0] > 0.0f)
            dip = std::max(dip, legGiveOutSettings()[1]
                    * std::max(mReactionV2Step.mLegGiveOut[0], mReactionV2Step.mLegGiveOut[1]));
        mLimpDip += (dip - mLimpDip) * std::clamp(duration * 12.0f, 0.0f, 1.0f);
        // A clip punch's weight onto the front foot (FIST_POWER).
        const bool hscBareFists = mHscActive && hscStriker().mFist;
        const float fistForward
            = !hscBareFists && standing && travel.Length() < 30.0f && mFistDriving ? fistPowerSettings()[1] : 0.0f;
        mFistShift += (fistForward - mFistShift) * std::clamp(duration * (fistForward > 0.0f ? 12.0f : 5.0f), 0.0f, 1.0f);
        // The wheel's step-in for short weapons; bare fists now use clean
        // Footfall-coupled lead-foot step-ins (currentStrikeLungeVelocity)
        // instead of shifting the pelvis past planted feet.
        const bool playerDownedLunge
            = !hscBareFists && getPtr() == MWMechanics::getPlayer() && mHscActive && hscFoeDowned();
        const float lungeCap = hscLungeUnits() + (playerDownedLunge ? 4.0f : 0.0f);
        const float lunge = !hscBareFists && standing && mHscActive && travel.Length() < 60.0f
            ? std::clamp(mHscLungeGap, 0.0f, lungeCap)
            : 0.0f;
        const float lungeWindMin = playerDownedLunge ? 0.25f : 0.5f;
        const bool lunging = lunge > 0.0f
            && (mAttackStage == AttackStage::Cut || (mAttackStage == AttackStage::Wind && mAttackWind > lungeWindMin));
        const float lungeWanted = lunging ? lunge : 0.0f;
        mHscLungeShift += (lungeWanted - mHscLungeShift)
            * std::clamp(duration * (lungeWanted > mHscLungeShift ? 10.0f : 5.0f), 0.0f, 1.0f);
        // The thrust's lunge (THRUST-02): weapons only (bare fists use fistLunge above).
        const float thrustShift = !hscBareFists && standing && mHscActive && travel.Length() < 60.0f
            ? mThrustDrive * thrustLungeSettings()[0]
            : 0.0f;
        // K2_THRUST_PLANT: the legs' standing rules read the body without it.
        const JPH::Vec3 clipShift = standing ? mCombatHips.mShift : JPH::Vec3::sZero();
        const JPH::Vec3 planted = forward * thrustShift + clipShift;
        mPlantedShiftVelocity = duration > 0.0f ? (planted - mPlantedShift) / duration : JPH::Vec3::sZero();
        mPlantedShift = planted;
        // SHOVE-03: a shove's or a shield bash's coil and pelvis drive (its
        // path is smooth already, so not eased again; nothing outside one).
        const auto [shoveTurn, shoveDrive]
            = standing ? shoveHipsAndDrive() : std::pair<float, JPH::Vec3>(0.0f, JPH::Vec3::sZero());
        return { mSwingHipTurn + shoveTurn,
            forward * (hips[1] * w + mFistShift + mHscLungeShift + thrustShift) + clipShift + shoveDrive
                - JPH::Vec3(0.0f, 0.0f, mLimpDip) };
    }

    // THRUST-02 (user 10-31: "can we make it so the thrust is more evident?
    // ... thrusting with the claymore the sword doesnt travel that much"):
    // a thrust is driven by the body, not the arm alone (the longsword's
    // keys moved the hand 36 units; a two-hander's support hand holds the
    // weapon hand back). Through a thrust's late wind-up the weight goes
    // back and the trunk leans back a little (`draw back` of the drive);
    // through its cut the weight goes forward `units`, the trunk bends
    // forward `bend` rad and the weapon hand is asked `reach` units further
    // along the blade (the trunk carries the shoulder there; not fists or
    // daggers, which have SHORT_REACH). The drive eases in at 10/s and out
    // at 3/s; the player's thrusts only (NPC duels were tuned without it).
    // OPENMW_RAGDOLL_HSC_THRUST_LUNGE = "units, bend rad, reach
    // units, draw back share" (0 = off).
        auto PassiveRagdollEntry::thrustLungeSettings() -> const std::array<float, 4>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> v{ 10.0f, 0.22f, 6.0f, 0.35f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_THRUST_LUNGE"))
            {
                v = { 0.0f, 0.0f, 0.0f, 0.0f };
                std::sscanf(text, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
            }
            for (float& x : v)
                x = std::isfinite(x) ? std::max(0.0f, x) : 0.0f;
            v[0] = std::min(v[0], 25.0f);
            v[1] = std::min(v[1], 0.5f);
            v[2] = std::min(v[2], 20.0f);
            v[3] = std::min(v[3], 1.0f);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // OPENMW_RAGDOLL_HSC_LUNGE = "dagger, fists, other weapons" units the
    // weight goes forward into a wheel attack (0 = off).
        auto PassiveRagdollEntry::runBobSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 1.0f, 0.0f, 250.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RUN_BOB"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            v[0] = std::clamp(v[0], 0.0f, 1.0f);
            v[1] = std::clamp(v[1], 0.0f, 20.0f);
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::hscLungeUnits() const -> float
    {
        static const auto lunge_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.0f, 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_LUNGE"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            for (float& u : v)
                u = std::isfinite(u) ? std::clamp(u, 0.0f, 40.0f) : 0.0f;
            return v;
        });
        static const auto& lunge = lunge_tuned.get();
        if (!mWeapon || !mWeapon->mAttached)
            return lunge[1];
        return mWeapon->mShortBlade ? lunge[0] : lunge[2];
    }

        void PassiveRagdollEntry::applyLegTravelYaw(RagdollCore::RagdollPose& drivePose, float duration)
    {
        static const auto gain_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_TRAVEL_YAW");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        static const auto& gain = gain_tuned.get();
        if (gain <= 0.0f || !mLeftLeg || !mRightLeg || !mPelvisBodyIndex
            || *mPelvisBodyIndex >= drivePose.mBodyTransforms.size())
            return;
        float wanted = 0.0f;
        const JPH::Vec3 travel(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY(), 0.0f);
        if (travel.Length() > 20.0f)
        {
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f);
            const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
            const float angle = std::atan2(travel.Dot(right), travel.Dot(forward));
            // OPENMW_RAGDOLL_LEG_TRAVEL_WINDOW degrees (default 80).
            static const auto window_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_LEG_TRAVEL_WINDOW");
                return osg::DegreesToRadians(text ? static_cast<float>(std::atof(text)) : 80.0f);
            });
            static const auto& window = window_tuned.get();
            if (std::abs(angle) < window)
                wanted = std::clamp(angle, osg::DegreesToRadians(-45.0f), osg::DegreesToRadians(45.0f)) * gain;
        }
        mLegTravelYaw += (wanted - mLegTravelYaw) * std::clamp(duration * 6.0f, 0.0f, 1.0f);
        if (std::abs(mLegTravelYaw) < 1e-3f)
            return;
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!up || up->IsNearZero())
            return;
        // Positive angle = travel to the right = turn clockwise from above.
        const JPH::Quat turn = JPH::Quat::sRotation(up->Normalized(), -mLegTravelYaw);
        const JPH::Vec3 pivot = drivePose.mBodyTransforms[*mPelvisBodyIndex].mTranslation;
        for (const auto* leg : { &*mLeftLeg, &*mRightLeg })
            for (const auto body : { leg->mHip, leg->mKnee, leg->mFoot })
            {
                if (body >= drivePose.mBodyTransforms.size())
                    continue;
                auto& transform = drivePose.mBodyTransforms[body];
                transform.mTranslation = pivot + turn * (transform.mTranslation - pivot);
                transform.mRotation = (turn * transform.mRotation).Normalized();
            }
    }


    // Running back-kick: Morrowind's run clip kicks the trailing foot ~42
    // units behind the pelvis; since the stride matches the running speed
    // the physical legs reproduce it and it read as arcadey (play test
    // 2026-09-24 N1 "the legs are going back too far when running"). A
    // trailing foot target beyond 25 units behind the pelvis keeps only
    // this fraction of the excess. OPENMW_RAGDOLL_RUN_BACK_KICK (1 = off).
        void PassiveRagdollEntry::applyRunBackKick(RagdollCore::RagdollPose& drivePose)
    {
        static const auto keep_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_RUN_BACK_KICK", 0.5f); });
        static const auto& keep = keep_tuned.get();
        if (keep >= 1.0f || !mLeftLeg || !mRightLeg || !mPelvisBodyIndex
            || mKinematicRootActualVelocity.Length() < 180.0f
            || *mPelvisBodyIndex >= drivePose.mBodyTransforms.size())
            return;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 fwdW(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 rightW(std::cos(yaw), -std::sin(yaw), 0.0f);
        const auto forwardWorld = mRagdoll->getModelVector(fwdW);
        if (!forwardWorld || forwardWorld->IsNearZero())
            return;
        const JPH::Vec3 forward = forwardWorld->Normalized();
        const JPH::Vec3 pelvis = drivePose.mBodyTransforms[*mPelvisBodyIndex].mTranslation;
        constexpr float start = 25.0f;
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const RagdollLegChain* leg = legs[side];
            if (leg->mFoot >= drivePose.mBodyTransforms.size() || leg->mKnee >= drivePose.mBodyTransforms.size()
                || leg->mHip >= drivePose.mBodyTransforms.size())
                continue;
            const JPH::Vec3 foot = drivePose.mBodyTransforms[leg->mFoot].mTranslation;
            const float along = (foot - pelvis).Dot(forward);
            if (along >= -start)
                continue;
            const float pull = (-start - along) * (1.0f - std::max(0.0f, keep));
            const float outwardSign = (side == 0) ? -1.0f : 1.0f;
            const auto kneeModel = mRagdoll->getModelVector((fwdW + rightW * (outwardSign * 0.06f)).Normalized());
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg->mHip;
            input.mKneeBodyIndex = leg->mKnee;
            input.mFootBodyIndex = leg->mFoot;
            input.mTargetFootPosition = foot + forward * pull;
            input.mPreferredBendDirection = (kneeModel && !kneeModel->IsNearZero()) ? kneeModel->Normalized() : forward;
            input.mHingeGeometry = mRagdoll->getHingeLegGeometry(leg->mHip, leg->mKnee, leg->mFoot);
            RagdollCore::applyTwoBoneLegTarget(
                std::span<RagdollCore::Transform>(drivePose.mBodyTransforms), input);
        }
    }

        void PassiveRagdollEntry::applyFootGrounding(RagdollCore::RagdollPose& drivePose, float duration)
    {
        static const auto gain_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOT_GROUNDING");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        static const auto& gain = gain_tuned.get();
        if (gain <= 0.0f || !mSurfaceQuery || !mLeftLeg || !mRightLeg || !mRagdoll->isRootKinematic()
            || !mControllerOutput || !RagdollCore::isDrivenControllerMode(mControllerOutput->mMode))
        {
            mFootGroundOffset = { 0.0f, 0.0f };
            return;
        }
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!up || up->IsNearZero())
            return;
        const JPH::Vec3 modelUp = up->Normalized();
        const osg::Vec3f base = getPtr().getRefData().getPosition().asVec3();
        const auto groundAt = [&](double x, double y, double z) -> std::optional<double> {
            const auto hit = mSurfaceQuery(JPH::RVec3(x, y, z + 24.0), -JPH::Vec3::sAxisZ(), 60.0f);
            if (!hit || hit->second.GetZ() < 0.7f)
                return std::nullopt;
            return hit->first.GetZ();
        };
        const auto floor = groundAt(base.x(), base.y(), base.z());
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        const float blend = std::clamp(duration * 15.0f, 0.0f, 1.0f);
        // COMBAT_GROUNDING (root.inl mGroundReachTime): a fighting NPC's
        // capsule on the ground with no foot grounded past the air catch's
        // delay (0.12 s): both feet reach down by up to `reach`, over 0.2 s,
        // instead of hanging under a body held at capsule height.
        {
            const auto& grounding = combatGroundingSettings();
            const float wantedReach = grounding.mOn && grounding.mReach > 0.0f
                ? -grounding.mReach * std::clamp((mGroundReachTime - 0.12f) / 0.2f, 0.0f, 1.0f)
                : 0.0f;
            mGroundReachOffset += (wantedReach - mGroundReachOffset) * blend;
        }
        // The clip's feet before either leg is adjusted below: the right
        // leg's stance test used to read the left foot after its IK.
        const std::array<std::optional<JPH::RVec3>, 2> clipFeet{
            mRagdoll->getWorldBodyPosition(drivePose, mLeftLeg->mFoot),
            mRagdoll->getWorldBodyPosition(drivePose, mRightLeg->mFoot) };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const RagdollLegChain& leg = *legs[side];
            float wanted = 0.0f;
            if (floor)
            {
                if (const auto target = mRagdoll->getWorldBodyPosition(drivePose, leg.mFoot))
                    if (const auto ground = groundAt(target->GetX(), target->GetY(), base.z()))
                        wanted = std::clamp(static_cast<float>(*ground - *floor), -24.0f, 24.0f) * gain;
            }
            mFootGroundOffset[side] += (wanted - mFootGroundOffset[side]) * blend;
            static const auto stanceGain_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STANCE_GROUND");
                return text ? static_cast<float>(std::atof(text)) : 1.0f;
            });
            static const auto& stanceGain = stanceGain_tuned.get();
            float stanceWanted = 0.0f;
            if (floor && stanceGain > 0.0f)
            {
                const auto& target = clipFeet[side];
                const auto& other = clipFeet[1 - side];
                if (target && other)
                {
                    const float height = static_cast<float>(target->GetZ() - *floor);
                    const float speed = mKinematicRootActualVelocity.Length();
                    if (speed < 10.0f)
                    {
                        // Standing: both clip feet planted; learn their height.
                        const float lowest = static_cast<float>(std::min(target->GetZ(), other->GetZ()) - *floor);
                        mFootRestHeight = mFootRestHeight ? *mFootRestHeight + (lowest - *mFootRestHeight) * blend * 0.2f
                                                          : lowest;
                    }
                    else if (mFootRestHeight && target->GetZ() <= other->GetZ())
                        stanceWanted = -std::clamp((height - *mFootRestHeight) * stanceGain, 0.0f, 12.0f);
                }
            }
            mStanceGroundOffset[side] += (stanceWanted - mStanceGroundOffset[side]) * blend;
            if (side == 0)
            {
                static const auto tuckHeight_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_JUMP_TUCK");
                    return text ? static_cast<float>(std::atof(text)) : 16.0f;
                });
                static const auto& tuckHeight = tuckHeight_tuned.get();
                // When JUMP_POSE is active, applyJumpTuck (falls.inl) drives
                // foot-placement-aware single/two-leg jump shaping directly; do
                // not pull both clip feet symmetrically upward underneath it.
                const bool legacyTuckOnly = !(jumpPoseSettings()[1] > 0.0f);
                MWBase::World* world = MWBase::Environment::get().getWorld();
                const bool airborne = legacyTuckOnly && !world->isOnGround(getPtr())
                    && !world->isSwimming(getPtr()) && !world->isFlying(getPtr());
                const float wantedTuck = airborne && mKinematicRootActualVelocity.GetZ() > -150.0f ? tuckHeight : 0.0f;
                mJumpTuck += (wantedTuck - mJumpTuck) * std::clamp(duration * (wantedTuck > mJumpTuck ? 12.0f : 8.0f), 0.0f, 1.0f);
            }
            const float offset = mFootGroundOffset[side] + mStanceGroundOffset[side]
                + mJumpTuck * (side == 0 ? 1.0f : 0.75f) + mGroundReachOffset;
            if (std::abs(offset) < 1.0f || leg.mFoot >= drivePose.mBodyTransforms.size()
                || leg.mKnee >= drivePose.mBodyTransforms.size() || leg.mHip >= drivePose.mBodyTransforms.size())
                continue;
            const JPH::Vec3 foot = drivePose.mBodyTransforms[leg.mFoot].mTranslation;
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 fwdW(std::sin(yaw), std::cos(yaw), 0.0f);
            const JPH::Vec3 rightW(std::cos(yaw), -std::sin(yaw), 0.0f);
            const float outwardSign = (side == 0) ? -1.0f : 1.0f;
            const auto kneeModel = mRagdoll->getModelVector((fwdW + rightW * (outwardSign * 0.06f)).Normalized());
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg.mHip;
            input.mKneeBodyIndex = leg.mKnee;
            input.mFootBodyIndex = leg.mFoot;
            input.mTargetFootPosition = foot + modelUp * offset;
            input.mPreferredBendDirection
                = (kneeModel && !kneeModel->IsNearZero()) ? kneeModel->Normalized() : JPH::Vec3::sAxisY();
            input.mHingeGeometry = mRagdoll->getHingeLegGeometry(leg.mHip, leg.mKnee, leg.mFoot);
            RagdollCore::applyTwoBoneLegTarget(
                std::span<RagdollCore::Transform>(drivePose.mBodyTransforms), input);
        }
    }


    // Swing clearance: a swinging foot that hangs lower than the clip
    // asks (measured: ~5 units of lift per step against 15, the right
    // foot scuffing the floor mid-swing, play test 2026-09-24 M1-M3)
    // gets its motor target raised by the deficit through leg IK, so the
    // knee folds more. The clip's swing is recognised by its foot being
    // above the other foot. OPENMW_RAGDOLL_SWING_CLEARANCE = gain (0 off).
        void PassiveRagdollEntry::applySwingClearance(RagdollCore::RagdollPose& drivePose)
    {
        static const auto gain_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_CLEARANCE");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        static const auto& gain = gain_tuned.get();
        if (gain <= 0.0f || !mLeftLeg || !mRightLeg || !mCurrentPhysicsPoseCaptured || !mRagdoll->isRootKinematic()
            || !mControllerOutput || !RagdollCore::isDrivenControllerMode(mControllerOutput->mMode))
            return;
        const auto up = mRagdoll->getModelVector(JPH::Vec3::sAxisZ());
        if (!up || up->IsNearZero())
            return;
        const JPH::Vec3 modelUp = up->Normalized();
        const std::array<const RagdollLegChain*, 2> legs{ &*mLeftLeg, &*mRightLeg };
        for (std::size_t side = 0; side < 2; ++side)
        {
            const RagdollLegChain& leg = *legs[side];
            const RagdollLegChain& other = *legs[1 - side];
            const auto target = mRagdoll->getWorldBodyPosition(drivePose, leg.mFoot);
            const auto targetOther = mRagdoll->getWorldBodyPosition(drivePose, other.mFoot);
            const auto physical = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, leg.mFoot);
            const auto physicalOther = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, other.mFoot);
            if (!target || !targetOther || !physical || !physicalOther)
                continue;
            const float targetLift = static_cast<float>(target->GetZ() - targetOther->GetZ());
            if (targetLift < 3.0f)
                continue;
            const float physicalLift = static_cast<float>(physical->GetZ() - physicalOther->GetZ());
            const float deficit = targetLift - physicalLift;
            // Off by default: measured on the physical foot alone (not
            // against the moved target) it changed nothing - the reported
            // gain was the target chasing the foot (design review
            // 2026-09-24). Kept as a knob.
            // Sideways: a swinging foot drifted 4 units (p5 11-13) in
            // toward the other leg after planting wide, the "feet swing
            // side to side" (2026-09-24 P1). Its target is moved against
            // the error (model X is the actor's left, hence the sign):
            // side error range forward 20/18 -> 18/12, backward 10/15 ->
            // 6/11, sheathed 13/10 -> 8/8. Faded out on strafes, where
            // the side error is the travel lag and the correction made
            // it worse. OPENMW_RAGDOLL_SWING_LATERAL = gain (0 off).
            static const auto lateralGain_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_LATERAL");
                return text ? static_cast<float>(std::atof(text)) : 0.0f;
            });
            static const auto& lateralGain = lateralGain_tuned.get();
            float lateral = 0.0f;
            if (lateralGain != 0.0f)
            {
                const JPH::Vec3 error((*physical - *target).GetX(), (*physical - *target).GetY(), 0.0f);
                const auto model = mRagdoll->getModelVector(error);
                const auto travel = mRagdoll->getModelVector(
                    JPH::Vec3(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY(), 0.0f));
                float along = 1.0f;
                if (travel && travel->Length() > 20.0f)
                    along = std::abs(travel->GetY()) / travel->Length();
                if (model)
                    lateral = std::clamp(lateralGain * model->GetX() * along * along, -8.0f, 8.0f);
            }
            if (deficit <= 1.0f && std::abs(lateral) < 0.5f)
                continue;
            const float raise = deficit > 1.0f ? std::min(8.0f, gain * deficit) : 0.0f;
            if (leg.mFoot >= drivePose.mBodyTransforms.size() || leg.mKnee >= drivePose.mBodyTransforms.size()
                || leg.mHip >= drivePose.mBodyTransforms.size())
                continue;
            const JPH::Vec3 foot = drivePose.mBodyTransforms[leg.mFoot].mTranslation;
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 fwdW(std::sin(yaw), std::cos(yaw), 0.0f);
            const JPH::Vec3 rightW(std::cos(yaw), -std::sin(yaw), 0.0f);
            const float outwardSign = (side == 0) ? -1.0f : 1.0f;
            const auto kneeModel = mRagdoll->getModelVector((fwdW + rightW * (outwardSign * 0.06f)).Normalized());
            RagdollCore::TwoBoneLegTargetInput input;
            input.mHipBodyIndex = leg.mHip;
            input.mKneeBodyIndex = leg.mKnee;
            input.mFootBodyIndex = leg.mFoot;
            input.mTargetFootPosition = foot + modelUp * raise + JPH::Vec3::sAxisX() * lateral;
            input.mPreferredBendDirection
                = (kneeModel && !kneeModel->IsNearZero()) ? kneeModel->Normalized() : JPH::Vec3::sAxisY();
            input.mHingeGeometry = mRagdoll->getHingeLegGeometry(leg.mHip, leg.mKnee, leg.mFoot);
            RagdollCore::applyTwoBoneLegTarget(
                std::span<RagdollCore::Transform>(drivePose.mBodyTransforms), input);
        }
    }

        auto PassiveRagdollEntry::footfallEnabled() -> bool
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOTFALL");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    // OPENMW_RAGDOLL_FOOTFALL_GAITS names the table ("0" = none); by
    // default footfall-gaits.cfg next to OPENMW_RAGDOLL_SETTINGS.
        auto PassiveRagdollEntry::footfallGaitTable() -> const std::optional<RagdollCore::FootfallGaitTable>&
    {
        static const auto table_tuned = RagdollCore::tuned<std::optional<RagdollCore::FootfallGaitTable>>([]() -> std::optional<RagdollCore::FootfallGaitTable> {
            std::filesystem::path path;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOTFALL_GAITS"))
            {
                if (std::string(text) == "0")
                    return std::nullopt;
                path = text;
            }
            else if (const char* settings = RagdollCore::tuningText("OPENMW_RAGDOLL_SETTINGS");
                     settings && *settings && std::string_view(settings) != "0")
                path = std::filesystem::path(settings).parent_path() / "footfall-gaits.cfg";
            else if (const std::filesystem::path ragdollDir = PhysicsSystem::defaultRagdollDir(); !ragdollDir.empty())
            {
                std::error_code ec;
                const auto candidate = ragdollDir / "footfall-gaits.cfg";
                if (std::filesystem::is_regular_file(candidate, ec))
                    path = candidate;
            }
            // Without a settings file, the game's own data file (MOVE-01 W1:
            // only the launcher named it, so the scripted tests walked
            // without the reference gaits the player walks with).
            // OPENMW_RAGDOLL_DATA_FILES=1.
            else if (const char* data = RagdollCore::tuningText("OPENMW_RAGDOLL_DATA_FILES");
                     data && std::atoi(data) != 0 && gRagdollDataFiles && footfallEnabled()
                     && gRagdollDataFiles->exists(VFS::Path::NormalizedView("ragdoll/footfall-gaits.cfg")))
            {
                Files::IStreamPtr stream = gRagdollDataFiles->get(VFS::Path::NormalizedView("ragdoll/footfall-gaits.cfg"));
                std::stringstream text;
                text << stream->rdbuf();
                auto parsed = RagdollCore::FootfallGaitTable::parse(text.str());
                Log(Debug::Info) << "Footfall reference gaits: the data files (ragdoll/footfall-gaits.cfg)"
                                 << (parsed ? "" : " - not parsed");
                return parsed;
            }
            if (path.empty() || !footfallEnabled())
                return std::nullopt;
            auto loaded = RagdollCore::FootfallGaitTable::load(path);
            if (loaded)
                Log(Debug::Info) << "Footfall reference gaits: " << path.string();
            else
                Log(Debug::Warning) << "Footfall reference gaits not loaded: " << path.string();
            return loaded;
        });
        static const auto& table = table_tuned.get();
        return table;
    }

    // OPENMW_RAGDOLL_MOTION_TRACKS names the track library ("0" = built-in defaults only);
    // by default loads motion-tracks.cfg next to OPENMW_RAGDOLL_SETTINGS or from VFS
    // ragdoll/motion-tracks.cfg, falling back to MotionTrackLibrary::builtInDefaults().
        auto PassiveRagdollEntry::motionTrackLibrary() -> const RagdollCore::MotionTrackLibrary&
    {
        static const auto lib_tuned = RagdollCore::tuned<RagdollCore::MotionTrackLibrary>([]() -> RagdollCore::MotionTrackLibrary {
            std::filesystem::path path;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_MOTION_TRACKS"))
            {
                if (std::string(text) == "0")
                    return RagdollCore::MotionTrackLibrary::builtInDefaults();
                path = text;
            }
            else if (const std::filesystem::path ragdollDir = PhysicsSystem::resolveRagdollDirectory(); !ragdollDir.empty())
            {
                std::error_code ec;
                const auto candidate = ragdollDir / "motion-tracks.cfg";
                if (std::filesystem::is_regular_file(candidate, ec))
                    path = candidate;
            }
            if (!path.empty())
            {
                if (auto loaded = RagdollCore::MotionTrackLibrary::load(path))
                {
                    Log(Debug::Info) << "MotionTrack library: " << path.string()
                                     << " (" << loaded->size() << " tracks)";
                    return std::move(*loaded);
                }
                Log(Debug::Warning) << "MotionTrack library not loaded: " << path.string();
            }
            if (gRagdollDataFiles && gRagdollDataFiles->exists(VFS::Path::NormalizedView("ragdoll/motion-tracks.cfg")))
            {
                Files::IStreamPtr stream = gRagdollDataFiles->get(VFS::Path::NormalizedView("ragdoll/motion-tracks.cfg"));
                std::stringstream text;
                text << stream->rdbuf();
                if (auto parsed = RagdollCore::MotionTrackLibrary::parse(text.str()))
                {
                    Log(Debug::Info) << "MotionTrack library: data files (ragdoll/motion-tracks.cfg, "
                                     << parsed->size() << " tracks)";
                    return std::move(*parsed);
                }
            }
            Log(Debug::Info) << "MotionTrack library: built-in defaults";
            return RagdollCore::MotionTrackLibrary::builtInDefaults();
        });
        return lib_tuned.get();
    }

        auto PassiveRagdollEntry::ensureMotionTrackRig() -> const RagdollCore::MotionTrackRig*
    {
        if (mMotionTrackRig)
            return &*mMotionTrackRig;
        if (!mRagdoll || !mPelvisBodyIndex || mReplayCreationSkeleton.mBones.empty())
            return nullptr;
        RagdollCore::RagdollPose bindPose;
        bindPose.mBodyTransforms.resize(mReplayCreationSkeleton.mBones.size());
        for (std::size_t i = 0; i < mReplayCreationSkeleton.mBones.size(); ++i)
        {
            bindPose.mBodyTransforms[i] = mReplayCreationSkeleton.mBones[i].mModelTransform;
            if (mFramesFromStanding)
            {
                if (const auto pos = mStandingBodyPositions.find(i); pos != mStandingBodyPositions.end())
                    bindPose.mBodyTransforms[i].mTranslation = pos->second;
                if (const auto rot = mStandingBodyRotations.find(i); rot != mStandingBodyRotations.end())
                    bindPose.mBodyTransforms[i].mRotation = rot->second;
            }
        }

        RagdollCore::MotionTrackRig rig;
        rig.mPelvis = *mPelvisBodyIndex;
        for (std::size_t i = 0; i < mBodyRegions.size() && i < bindPose.mBodyTransforms.size(); ++i)
        {
            const auto r = mBodyRegions[i];
            if (r == RagdollCore::AnatomicalRegion::Abdomen || r == RagdollCore::AnatomicalRegion::Chest)
                rig.mSpine.push_back(i);
            else if (r == RagdollCore::AnatomicalRegion::Neck && !rig.mNeck)
                rig.mNeck = i;
            else if (r == RagdollCore::AnatomicalRegion::Head && !rig.mHead)
                rig.mHead = i;
        }
        if (rig.mSpine.empty() && mTorsoBodyIndex)
            rig.mSpine.push_back(*mTorsoBodyIndex);
        if (mLeftArm)
        {
            if (!mTorsoBodyIndex || mLeftArm->mFrame != *mTorsoBodyIndex)
                rig.mLeftClavicle = mLeftArm->mFrame;
            rig.mLeftArm = RagdollCore::MotionTrackRig::LimbChain{
                mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand,
                mRagdoll->getHingeLegGeometry(mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand)
            };
        }
        if (mRightArm)
        {
            if (!mTorsoBodyIndex || mRightArm->mFrame != *mTorsoBodyIndex)
                rig.mRightClavicle = mRightArm->mFrame;
            rig.mRightArm = RagdollCore::MotionTrackRig::LimbChain{
                mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand,
                mRagdoll->getHingeLegGeometry(mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand)
            };
        }
        if (mLeftLeg)
            rig.mLeftLeg = RagdollCore::MotionTrackRig::LimbChain{
                mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot,
                mRagdoll->getHingeLegGeometry(mLeftLeg->mHip, mLeftLeg->mKnee, mLeftLeg->mFoot)
            };
        if (mRightLeg)
            rig.mRightLeg = RagdollCore::MotionTrackRig::LimbChain{
                mRightLeg->mHip, mRightLeg->mKnee, mRightLeg->mFoot,
                mRagdoll->getHingeLegGeometry(mRightLeg->mHip, mRightLeg->mKnee, mRightLeg->mFoot)
            };
        RagdollCore::calibrateMotionTrackRig(rig, bindPose);
        mMotionTrackRig = std::move(rig);
        return &*mMotionTrackRig;
    }

        void PassiveRagdollEntry::clearTrackLatchedContacts()
    {
        for (auto& c : mTrackLatchedContacts)
            c.reset();
    }

        void PassiveRagdollEntry::applyTrackHandContacts(RagdollCore::RagdollPose& drive,
            const RagdollCore::MotionTrackSample& sample, JPH::Vec3Arg headingForwardWorld, float legReachWorld,
            float blendWeight)
    {
        if (!mRagdoll || !mPelvisBodyIndex || !mCurrentPhysicsPoseCaptured || !(blendWeight > 0.02f))
            return;
        const auto pelvisWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mPelvisBodyIndex);
        if (!pelvisWorld)
            return;
        const JPH::Vec3 fwd = JPH::Vec3(headingForwardWorld.GetX(), headingForwardWorld.GetY(), 0.0f)
                                  .NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 right = fwd.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
        const JPH::Vec3 up = JPH::Vec3::sAxisZ();
        const auto modelFwdVec = mRagdoll->getModelVector(fwd);
        const auto modelRightVec = mRagdoll->getModelVector(right);
        const auto modelUpVec = mRagdoll->getModelVector(up);
        const JPH::Vec3 modelFwd = (modelFwdVec && !modelFwdVec->IsNearZero()) ? modelFwdVec->Normalized() : JPH::Vec3::sAxisY();
        const JPH::Vec3 modelRight = (modelRightVec && !modelRightVec->IsNearZero()) ? modelRightVec->Normalized() : JPH::Vec3::sAxisX();
        const JPH::Vec3 modelUp = (modelUpVec && !modelUpVec->IsNearZero()) ? modelUpVec->Normalized() : JPH::Vec3::sAxisZ();

        const std::array<std::pair<RagdollCore::MotionEffector, std::size_t>, 2> handSpecs{
            std::pair{ RagdollCore::MotionEffector::LeftHand, 0u },
            std::pair{ RagdollCore::MotionEffector::RightHand, 1u },
        };
        for (const auto& [eff, side] : handSpecs)
        {
            const std::size_t effIdx = static_cast<std::size_t>(eff);
            const auto active = sample.activeContact(eff);
            const std::optional<RagdollArmChain>& arm = side == 0 ? mLeftArm : mRightArm;
            const bool busy = armHoldsRollProtectedItem(side) || rollArmBusy(side);
            if (!active || active->mWeight <= 0.02f || !arm || busy
                || std::max({ arm->mShoulder, arm->mElbow, arm->mHand }) >= drive.mBodyTransforms.size())
            {
                mTrackLatchedContacts[effIdx].reset();
                continue;
            }
            // Latch the world contact point when the contact window opens so pelvis
            // translation during the window does not drag the planted hand along.
            if (!mTrackLatchedContacts[effIdx])
            {
                const JPH::Vec3 off = active->mPelvisOffset * legReachWorld;
                JPH::RVec3 worldPt = *pelvisWorld
                    + JPH::RVec3(right * off.GetX() + fwd * off.GetY() + up * off.GetZ());
                if (mSurfaceQuery)
                {
                    if (const auto floor = mSurfaceQuery(worldPt + JPH::RVec3(0.0, 0.0, 35.0), -up, 90.0f))
                        worldPt.SetZ(floor->first.GetZ() + 4.0);
                }
                mTrackLatchedContacts[effIdx] = worldPt;
            }
            const auto armGeom = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            const auto shoulderWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
            if (!armGeom || !shoulderWorld)
                continue;
            // Release latched hand if pelvis/torso moved beyond arm reach (1.05x)
            // so the planted hand never drags or wrenches the shoulder.
            const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
            const float worldScale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
            const float armReach = (armGeom->mUpperOffset.Length() + armGeom->mLowerOffset.Length()) * worldScale;
            const float targetDist = static_cast<float>((*mTrackLatchedContacts[effIdx] - *shoulderWorld).Length());
            if (armReach > 1.0f && targetDist > armReach * 1.05f)
            {
                mTrackLatchedContacts[effIdx].reset();
                continue;
            }
            const auto plantModel = mRagdoll->getModelPosition(*mTrackLatchedContacts[effIdx]);
            if (!plantModel)
                continue;
            const float w = std::clamp(active->mWeight * blendWeight, 0.0f, 1.0f);
            const JPH::Vec3 curHand = drive.mBodyTransforms[arm->mHand].mTranslation;
            const float sideSign = side == 0 ? -1.0f : 1.0f;
            RagdollCore::TwoBoneLegTargetInput ik;
            ik.mHipBodyIndex = arm->mShoulder;
            ik.mKneeBodyIndex = arm->mElbow;
            ik.mFootBodyIndex = arm->mHand;
            ik.mTargetFootPosition = curHand + (*plantModel - curHand) * w;
            ik.mPreferredBendDirection
                = (-modelFwd + modelRight * (0.55f * sideSign) + modelUp * 0.25f).NormalizedOr(-modelFwd);
            ik.mHingeGeometry = armGeom;
            RagdollCore::applyTwoBoneLegTarget(std::span<RagdollCore::Transform>(drive.mBodyTransforms), ik);
        }
    }

    // The library Footfall drives the legs (the in-engine copy and the
    // FOOTFALL_SHADOW comparison modes were retired 11-01: they had not
    // run since 09-28, and two fixes written into them never ran).
        auto PassiveRagdollEntry::footfallLibraryDrives() const -> bool
    { return mFootfallLibrary.has_value(); }

        void PassiveRagdollEntry::stepPlayMetrics(float duration)
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PLAY_METRICS");
            return !(text && std::atoi(text) == 0);
        });
        if (!enabled_tuned.get() || !mPowered || !footfallEnabled() || duration <= 0.0f)
            return;
        const JPH::Vec3 request(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
        // Guard-movement fix, cause 3 metrics (logging only): every body's
        // time asked to move (15 u/s or more) and the share of it with the
        // legs leading (the debounced lead, mLegsLeadCapsule), so a
        // fighting guard that walks more than it runs is measured too. The
        // line names the actor and comes once per `window` s of moving or
        // running, whichever first (OPENMW_RAGDOLL_PLAY_METRICS = window s
        // when 5 or more; 1 or unset = 60).
        static const auto window_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PLAY_METRICS");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return value >= 5.0f ? value : 60.0f;
        });
        const float window = window_tuned.get();
        const bool ledNow = balanceV6Footwork() ? mLegs6Carry : mLegsLeadCapsule;
        if (request.Length() >= 15.0f)
        {
            mPlayMoveTime += duration;
            if (ledNow)
                mPlayMoveLegsLead += duration;
            // Why not (the gate's first reason, or "stride": the gate open
            // but the stride's own cruise / speed tests off).
            const char* why = ledNow       ? "led"
                : mLeadShutReason          ? mLeadShutReason
                : mLegsLeading             ? "debounce"
                                           : "stride";
            mPlayLeadShut[why] += duration;
        }
        if (request.Length() < 200.0f)
        {
            mPlayFlight = 0.0f;
            if (mPlayMoveTime >= window)
                logPlayMetrics();
            return;
        }
        if (ledNow)
            mPlayRunLegsLead += duration;
        mPlayRunTime += duration;
        if (!footfallPinnedAt(0) && !footfallPinnedAt(1))
        {
            mPlayRunAir += duration;
            mPlayFlight += duration;
        }
        else
        {
            if (mPlayFlight >= 0.25f)
                ++mPlayLongFlights;
            mPlayFlight = 0.0f;
        }
        if (mPlayRunTime >= window || mPlayMoveTime >= window)
            logPlayMetrics();
    }

        void PassiveRagdollEntry::logPlayMetrics()
    {
        const float run = std::max(mPlayRunTime, 1e-6f);
        const float move = std::max(mPlayMoveTime, 1e-6f);
        std::string shut;
        for (const auto& [why, seconds] : mPlayLeadShut)
        {
            char cell[64];
            std::snprintf(cell, sizeof(cell), "%s%s:%.2f", shut.empty() ? "" : ",", why.c_str(), seconds / move);
            shut += cell;
        }
        mPlayLeadShut.clear();
        Log(Debug::Info) << "RAGDOLL_PLAY_METRICS run_s=" << mPlayRunTime << " air=" << mPlayRunAir / run
                         << " long_flights=" << mPlayLongFlights
                         << " landing_reaches=" << mLandingReaches - mPlayReachesLogged
                         << " actor=" << getPtr().getCellRef().getRefId() << " combat=" << fightingNpcNow()
                         << " move_s=" << mPlayMoveTime << " legs_lead=" << mPlayMoveLegsLead / move
                         << " legs_lead_run=" << mPlayRunLegsLead / run
                         << " lead_shut=" << (shut.empty() ? "-" : shut);
        mPlayReachesLogged = mLandingReaches;
        mPlayRunTime = mPlayRunAir = 0.0f;
        mPlayMoveTime = mPlayMoveLegsLead = mPlayRunLegsLead = 0.0f;
        mPlayLongFlights = 0;
    }

        auto PassiveRagdollEntry::footfallPinnedAt(std::size_t side) const -> bool
    {
        return footfallLibraryDrives() && mFootfallLibraryOutput.mPinned[side];
    }

        auto PassiveRagdollEntry::footfallSwingingAt(std::size_t side) const -> bool
    {
        return footfallLibraryDrives() && mFootfallLibraryOutput.mSwinging[side];
    }

    // Stance legs hold the pelvis outside bracing (PGC proposal 10-02, sim
    // pushes 15-27k: falls 49 -> 31 of 144 always on, slide +3..11 u;
    // catch-only 49 -> 40, no slide change). OPENMW_RAGDOLL_STANCE_HOLDS
    // = 0 off, 1 always, 2 while a catch runs or 1 s after a hit.
        auto PassiveRagdollEntry::stanceHoldsWanted() const -> bool
    {
        static const auto mode_tuned = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STANCE_HOLDS");
            return text ? std::atoi(text) : 0;
        });
        static const auto& mode = mode_tuned.get();
        if (mode == 1)
            return true;
        if (mode == 2)
            return mCatchRecovering || mHitStun.active() || mSoftRootStrength < 0.98f
                || (mLegHit && mFixedSteps - mLastLegHitStep <= 60);
        return false;
    }

        auto PassiveRagdollEntry::smartLanding() -> const SmartLanding&
    {
        static const auto value_tuned = RagdollCore::tuned<SmartLanding>([] {
            SmartLanding v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SMART_LANDING"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f", &v.mRelease, &v.mPerSpeed, &v.mMaximum, &v.mSeconds,
                            &v.mStumbleMargin)
                        >= 1
                    && v.mRelease > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::dropRollSettings() -> const DropRoll&
    {
        static const auto value_tuned = RagdollCore::tuned<DropRoll>([] {
            DropRoll v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DROP_ROLL"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f", &v.mFrom, &v.mForward,
                            &v.mBackBase, &v.mBackPerAcro, &v.mStrength, &v.mSupport, &v.mLeadDeg, &v.mRadius,
                            &v.mTimeout, &v.mPlayerOnly, &v.mShoulder, &v.mHeadTurn, &v.mTwist,
                            &v.mRunFrom, &v.mRunSpeed)
                        >= 1
                    && v.mFrom > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::acroRollSettings() -> const AcroRoll&
    {
        static const auto value_tuned = RagdollCore::tuned<AcroRoll>([] {
            AcroRoll v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ACRO_ROLL"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &v.mOutcome, &v.mRateLow,
                            &v.mRateHigh, &v.mTuckLow, &v.mTuckHigh, &v.mTuckForward, &v.mGetUpLow, &v.mGetUpHigh,
                            &v.mLieLow, &v.mLieHigh, &v.mKeepLow, &v.mKeepHigh, &v.mPosture, &v.mTuckMode)
                        >= 1
                    && std::string_view(text) != "0";
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

    // Acrobatics x fatigue term / 125, 0..1 (0 for creatures).
        auto PassiveRagdollEntry::acroSkill() const -> float
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return 0.0f;
        const float acrobatics = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        const float term = ptr.getClass().getCreatureStats(ptr).getFatigueTerm();
        return std::clamp(acrobatics * term / 125.0f, 0.0f, 1.0f);
    }

    // Parkour Framework: Khajiit & Argonian beast races unlock agile
    // movement mastery earlier (Acrobatics 75+ / Agility 70+); other races
    // unlock full master curl-rolls & wall-running at 100+ Acrobatics/Agility.
        auto PassiveRagdollEntry::beastParkourRace() const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || ptr.getType() != ESM::REC_NPC_)
            return false;
        std::string race = ptr.get<ESM::NPC>()->mBase->mRace.serializeText();
        for (char& c : race)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return race.find("khajiit") != std::string::npos || race.find("argonian") != std::string::npos;
    }

        auto PassiveRagdollEntry::parkourRollMastery() const -> float
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return 0.0f;
        const float acro = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        const float unlock = beastParkourRace() ? 75.0f : 100.0f;
        if (acro < unlock)
            return 0.0f;
        return std::clamp(0.5f + (acro - unlock) / 50.0f, 0.5f, 1.0f);
    }

        auto PassiveRagdollEntry::parkourWallMastery() const -> float
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isNpc())
            return 0.0f;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        const float agi = stats.getAttribute(ESM::Attribute::Agility).getModified();
        const float acro = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        const float best = std::max(agi, acro);
        const float unlock = beastParkourRace() ? 70.0f : 100.0f;
        if (best < unlock)
            return 0.0f;
        return std::clamp(0.5f + (best - unlock) / 50.0f, 0.5f, 1.0f);
    }

    // Morrowind's landing (CharacterController, getFallDamage): the fall
    // knocks the actor down when its damage exceeds Acrobatics x fatigue
    // term. Height from the touchdown speed (v^2 / 2g).
        auto PassiveRagdollEntry::vanillaFallDamageAtSpeed(float touchdownSpeed) const -> float
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor() || !(touchdownSpeed > 0.0f))
            return 0.0f;
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        const float height
            = touchdownSpeed * touchdownSpeed / (2.0f * RagdollCore::UnitModel::GravityUnitsPerSecondSquared);
        const float minimum = gmst.find("fFallDamageDistanceMin")->mValue.getFloat();
        if (height < minimum)
            return 0.0f;
        const float acrobatics = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        const float jump = stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Jump).getMagnitude();
        const float rawExcess = height - minimum - 1.5f * acrobatics - jump;
        const float distBase = gmst.find("fFallDistanceBase")->mValue.getFloat();
        if (rawExcess <= 0.0f && distBase <= 0.0f)
            return 0.0f;
        const float excess = std::max(0.0f, rawExcess);
        const float acroMult = std::max(0.0f, gmst.find("fFallAcroBase")->mValue.getFloat()
                + gmst.find("fFallAcroMult")->mValue.getFloat() * (100.0f - acrobatics));
        return (distBase + gmst.find("fFallDistanceMult")->mValue.getFloat() * excess) * acroMult;
    }

        auto PassiveRagdollEntry::vanillaLandingKnocksDown(float touchdownSpeed) const -> bool
    {
        const MWWorld::Ptr ptr = getPtr();
        if (ptr.isEmpty() || !ptr.getClass().isActor())
            return false;
        const float damage = vanillaFallDamageAtSpeed(touchdownSpeed);
        if (!(damage > 0.0f))
            return false;
        const float acrobatics = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        return damage > acrobatics * stats.getFatigueTerm();
    }

        auto PassiveRagdollEntry::vanillaKnockdownLandingSpeed() const -> float
    {
        float lo = 650.0f;
        float hi = 3600.0f;
        if (!vanillaLandingKnocksDown(hi))
            return hi;
        for (int i = 0; i < 12; ++i)
        {
            const float mid = 0.5f * (lo + hi);
            if (vanillaLandingKnocksDown(mid))
                hi = mid;
            else
                lo = mid;
        }
        return hi;
    }

        auto PassiveRagdollEntry::dropRollTrace() -> bool
    {
        static const auto value_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DROP_ROLL_TRACE");
            return text && std::atoi(text) != 0;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::slopeStanceSettings() -> const SlopeStance&
    {
        static const auto value_tuned = RagdollCore::tuned<SlopeStance>([] {
            SlopeStance v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SLOPE_STANCE"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f,%f", &v.mStart, &v.mFull, &v.mCrouch, &v.mLean, &v.mArms,
                            &v.mGrip)
                        >= 2
                    && v.mFull > v.mStart;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::edgeTeeterSettings() -> const EdgeTeeter&
    {
        static const auto value_tuned = RagdollCore::tuned<EdgeTeeter>([] {
            EdgeTeeter v;
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_EDGE_TEETER"))
                v.mOn = std::sscanf(text, "%f,%f,%f,%f,%f", &v.mDistance, &v.mHips, &v.mLean, &v.mWindmill, &v.mHz) >= 1
                    && v.mDistance > 0.0f;
            return v;
        });
        static const auto& value = value_tuned.get();
        return value;
    }

        auto PassiveRagdollEntry::armAbsTraceOn() -> bool
    {
        static const auto on = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARMABS_TRACE") != nullptr; });
        return on.get();
    }

    // OPENMW_RAGDOLL_ARM_SELF_NOCOLLIDE (test only, default 0): 1 = an arm
    // body (upper arm, forearm, hand, shield) collides with none of its
    // actor's other bodies; 2 = nor with the actor's own capsule.
        auto PassiveRagdollEntry::armSelfNoCollideTest() -> int
    {
        static const auto value = RagdollCore::tuned<int>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_SELF_NOCOLLIDE");
            return text ? std::atoi(text) : 0;
        });
        return value.get();
    }

    // The body index when the body is an arm's upper arm, forearm or
    // hand, or the shield.
        auto PassiveRagdollEntry::armBodyIndex(const JPH::BodyID& id) const -> std::optional<std::size_t>
    {
        for (const auto* arm : { &mLeftArm, &mRightArm })
            if (*arm)
                for (const std::size_t b : { (*arm)->mShoulder, (*arm)->mElbow, (*arm)->mHand })
                    if (b < mRagdoll->getBodyCount() && mRagdoll->getBodyId(b) == id)
                        return b;
        if (mShield && mShield->mShieldBody < mRagdoll->getBodyCount()
            && mRagdoll->getBodyId(mShield->mShieldBody) == id)
            return mShield->mShieldBody;
        return std::nullopt;
    }

        void PassiveRagdollEntry::noteArmAbsContact(const JPH::Body& selfBody, const JPH::Body& withBody,
        const JPH::ContactManifold& manifold, bool firstBody)
    {
        const auto arm = armBodyIndex(selfBody.GetID());
        if (!arm)
            return;
        const int self = static_cast<int>(*arm);
        int other = -1;
        for (std::size_t i = 0; i < mRagdoll->getBodyCount(); ++i)
            if (mRagdoll->getBodyId(i) == withBody.GetID())
                other = static_cast<int>(i);
        // The manifold normal points from body 1 to body 2: out of the
        // arm body is the reverse when the arm body is body 1.
        const JPH::Vec3 normal = firstBody ? -manifold.mWorldSpaceNormal : manifold.mWorldSpaceNormal;
        std::scoped_lock lock(mContactMutex);
        for (auto& c : mArmAbsContacts)
            if (c.mBody == self && c.mOtherId == withBody.GetID().GetIndexAndSequenceNumber())
            {
                ++c.mCount;
                if (manifold.mPenetrationDepth >= c.mDepth)
                {
                    c.mDepth = manifold.mPenetrationDepth;
                    c.mNormal = normal;
                }
                return;
            }
        if (mArmAbsContacts.size() >= 16)
            return;
        ArmAbsContact c;
        c.mBody = self;
        c.mOtherBody = other;
        c.mOtherId = withBody.GetID().GetIndexAndSequenceNumber();
        c.mLayer = static_cast<int>(withBody.GetObjectLayer());
        c.mCount = 1;
        c.mDepth = manifold.mPenetrationDepth;
        c.mNormal = normal;
        if (other >= 0)
            c.mWith = "self";
        else if (PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData()))
        {
            if (holder->getPtr() == getPtr())
                c.mWith = "own";
            else
            {
                std::ostringstream id;
                id << holder->getPtr().getCellRef().getRefId();
                c.mWith = id.str();
            }
        }
        else
            c.mWith = withBody.IsStatic() ? "static" : "other";
        mArmAbsContacts.push_back(std::move(c));
    }

        void PassiveRagdollEntry::updateBalanceBehaviours(float dt)
    {
        const bool standing = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Standing
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Bracing);
        // Slope stance.
        {
            const auto& st = slopeStanceSettings();
            float wanted = 0.0f;
            if (st.mOn && mSituationKnown && standing && !mSituation.mAirborne)
            {
                // Always read the gentler of the two foot slopes unless the capsule
                // is sliding: on a real hillside both feet share the slope, whereas a
                // street or bridge curb lip under one foot while pausing/dueling must
                // never trigger a 40-deg slope-stance lean and shut off LEGS_LEAD.
                const float effSlope = gentlerFootSlope();
                wanted = std::clamp((effSlope - st.mStart) / (st.mFull - st.mStart), 0.0f, 1.0f);
                if (mSituation.mCapsuleSliding)
                    wanted = 1.0f;
                if (wanted > 0.0f)
                    mSlopeDownhill = mSituation.mDownhill;
            }
            mSlopeStance += std::clamp(wanted - mSlopeStance, -dt / 0.5f, dt / 0.2f);
        }
        // Steep uphill mountain scramble / climb: smoothly drop into a crouched,
        // forward-pitched, hand-over-hand quadrupedal climb when charging up steep
        // natural hillsides (>= 26 deg, full at >= 37.5 deg; skipped on flat-tread stairs).
        {
            float wantedClimb = 0.0f;
            const JPH::Vec3 uphill = -mSituation.mDownhill;
            const JPH::Vec3 reqHoriz(
                mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const float reqSpeed = reqHoriz.Length();
            const float uphillAlign
                = (reqSpeed > 25.0f && uphill.LengthSq() > 1e-4f) ? (reqHoriz / reqSpeed).Dot(uphill.Normalized()) : 0.0f;
            const float terrainSlope = mSituationKnown ? mSituation.mSlopeDegrees : 0.0f;
            const float lowestFootClearance = mSituationKnown
                ? std::min(mSituation.mFeet[0].mGround ? mSituation.mFeet[0].mClearance : 1000.0f,
                      mSituation.mFeet[1].mGround ? mSituation.mFeet[1].mClearance : 1000.0f)
                : 1000.0f;
            const bool groundedOrSlopeHop = !mSituation.mAirborne
                || (terrainSlope >= 24.0f && mSituation.mAirTime < 0.38f && lowestFootClearance < 30.0f);
            const bool onFlatStairTreads = mStairTreads > 0.0f && gentlerFootSlope() < 14.0f;
            const auto& cstats = getPtr().getClass().getCreatureStats(getPtr());
            const bool handsFreeForScramble
                = cstats.getDrawState() == MWMechanics::DrawState::Nothing && !mHscActive && !shieldActive();
            const bool climbEligible = mSituationKnown && standing && groundedOrSlopeHop && !onFlatStairTreads
                && !mJumpAirborne && mRollPhase == RollPhase::None && !mantling() && !mWallRunActive
                && !mHitStun.active() && !mStaggerPosture.active() && !isPhysicalSwimming();
            const auto sstep = [](float x) {
                x = std::clamp(x, 0.0f, 1.0f);
                return x * x * (3.0f - 2.0f * x);
            };
            // Morrowind stone staircases (Balmora, Vivec, forts) use smooth 40-49.5 deg
            // collision ramps; only trigger all-fours mountain scrambling on genuinely
            // steep cliffs (> 50.5 deg) or when the capsule is actually sliding downhill.
            const float minScrambleSlope = mHillClimbBlend > 0.15f ? 46.5f : 50.5f;
            if (climbEligible && handsFreeForScramble && terrainSlope >= minScrambleSlope && uphillAlign > 0.42f
                && reqSpeed > 70.0f)
            {
                const float slopeFactor = sstep((terrainSlope - minScrambleSlope) / 8.0f);
                const float alignFactor = sstep((uphillAlign - 0.42f) / 0.28f);
                const float speedFactor = sstep((reqSpeed - 70.0f) / 90.0f);
                wantedClimb = slopeFactor * alignFactor * speedFactor;
                if (wantedClimb > 0.01f)
                    mHillClimbDir = ((reqHoriz / reqSpeed) * 0.65f + uphill.Normalized() * 0.35f)
                                        .NormalizedOr(uphill.Normalized());
            }
            // Unclimbable steep cliff (> 46 deg where the capsule slides down):
            // when hands are free, stay actively powered on all fours bracing/scrambling
            // against the rock face while sliding controllably instead of going limp!
            if (climbEligible && handsFreeForScramble && terrainSlope >= 46.0f && mSituation.mCapsuleSliding
                && uphill.LengthSq() > 1e-4f)
            {
                const float slideBrace = 0.65f + 0.35f * sstep((terrainSlope - 40.0f) / 12.0f);
                if (slideBrace > wantedClimb)
                {
                    wantedClimb = slideBrace;
                    const JPH::Vec3 steerDir = reqSpeed > 25.0f
                        ? ((reqHoriz / reqSpeed) * 0.35f + uphill.Normalized() * 0.65f)
                        : uphill.Normalized();
                    mHillClimbDir = steerDir.NormalizedOr(uphill.Normalized());
                }
            }
            const float climbRate = wantedClimb > mHillClimbBlend ? (dt / 0.14f) : (dt / 0.38f);
            mHillClimbBlend += std::clamp(wantedClimb - mHillClimbBlend, -climbRate, climbRate);
            const float climbCycle
                = (mFootfallLibraryOutput.mGaitCycle > 0.18f && mFootfallLibraryOutput.mGaitCycle < 1.5f)
                ? mFootfallLibraryOutput.mGaitCycle
                : 0.48f;
            if (mHillClimbBlend > 0.01f)
                mHillClimbPhase = std::fmod(mHillClimbPhase + dt / climbCycle, 1.0f);
        }
        // Edge teeter.
        {
            const auto& te = edgeTeeterSettings();
            float wanted = 0.0f;
            if (te.mOn && mSituationKnown && standing && !mSituation.mAirborne && mSituation.mEdgeAhead
                && mSituation.mEdgeDistance <= te.mDistance)
            {
                const JPH::Vec3 toward = mSituation.mTravel;
                const float drift = mSituationVelocity.Dot(toward);
                const float asked = mRawTargetHorizontalVelocity.Dot(toward);
                if (asked < 20.0f && (drift > 5.0f || mSituation.mEdgeDistance < 25.0f))
                {
                    wanted = 1.0f - std::clamp((mSituation.mEdgeDistance - 20.0f) / std::max(te.mDistance - 20.0f, 1.0f), 0.0f, 1.0f) * 0.6f;
                    mTeeterToward = toward;
                    // Momentum that would carry the centre of mass past
                    // the edge: a step back.
                    const JPH::Vec3 cp(mSituation.mCapturePoint.mX - static_cast<float>(mSituationCom.GetX()),
                        mSituation.mCapturePoint.mY - static_cast<float>(mSituationCom.GetY()), 0.0f);
                    if (!mTeeterStepped && cp.Dot(toward) > mSituation.mEdgeDistance - 15.0f)
                    {
                        mTeeterStepped = true;
                        beginStaggerReaction(RagdollCore::ReactionTier::Flinch, -toward * 60.0f, "teeter");
                    }
                }
            }
            if (wanted > 0.0f && mTeeter <= 0.0f)
                ++mTeeterEpisodes;
            if (wanted <= 0.0f && mTeeter <= 0.01f)
                mTeeterStepped = false;
            mTeeter += std::clamp(wanted - mTeeter, -dt / 0.6f, dt / 0.15f);
            mTeeterPhase += dt * te.mHz * 6.2831853f;
        }
    }

    // The balance behaviours' posture over the reflex: the stagger, the
    // slope stance and the teeter (rotation vectors in the body frame).
    // Reaction extras (STEPPING audit 11-01, item 22; our own
    // numbers): a wounded body looks at the wound and a free
    // hand goes to it for `wound` s; lying hurt (health under `writhe` of
    // its base) it writhes - knees drawn up in turn, the trunk curling -
    // where the lying body is still powered; a long fall (airborne past
    // `flail` s in a real drop) flails - the free arms circle and the legs
    // pedal. OPENMW_RAGDOLL_REACTION_EXTRAS = "wound s, writhe health share,
    // flail s" (each 0 = off).
        auto PassiveRagdollEntry::reactionExtrasSettings() -> const std::array<float, 3>&
    {
        static const auto value_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.0f, 0.0f, 0.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_REACTION_EXTRAS", v);
            return v;
        });
        return value_tuned.get();
    }

        void PassiveRagdollEntry::noteWound(const RagdollCore::Blow& blow)
    {
        const auto& s = reactionExtrasSettings();
        if (!(s[0] > 0.0f) || !mRagdoll || !(blow.mDamage > 0.0f) || blow.mBodyIndex >= mRagdoll->getBodyCount()
            || !mCurrentPhysicsPoseCaptured)
            return;
        const auto at = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, blow.mBodyIndex);
        const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, blow.mBodyIndex);
        if (!at || !turn)
            return;
        mWoundBody = blow.mBodyIndex;
        mWoundLocal = turn->Conjugated() * JPH::Vec3(blow.mPoint - *at);
        mWoundLeft = s[0];
    }

        void PassiveRagdollEntry::stepReactionExtras(float dt)
    {
        const auto& s = reactionExtrasSettings();
        mExtrasClock += dt;
        using Mode = RagdollCore::ActiveControllerMode;
        const auto mode = mControllerOutput ? mControllerOutput->mMode : Mode::Standing;
        // Writhing: lying hurt, alive.
        bool hurt = false;
        if (s[1] > 0.0f && !getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
            const auto& health = stats.getHealth();
            hurt = !stats.isDead() && health.getModified() > 0.0f
                && health.getCurrent() / health.getModified() < s[1];
        }
        const float writheWanted = hurt && mode == Mode::Fallen ? 1.0f : 0.0f;
        mWrithe += (writheWanted - mWrithe) * std::min(1.0f, dt * 2.0f);
        // BM5 (103.5 s): continuous exhausted & wounded standing posture layers.
        float hurtWanted = 0.0f, tiredWanted = 0.0f;
        if (!mDying && !getPtr().isEmpty() && getPtr().getClass().isActor())
        {
            const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
            if (!stats.isDead() && (mode == Mode::Standing || mode == Mode::Bracing))
            {
                const auto& hp = stats.getHealth();
                const auto& fat = stats.getFatigue();
                const float hpRatio = hp.getModified() > 0.0f
                    ? std::clamp(hp.getCurrent() / hp.getModified(), 0.0f, 1.0f)
                    : 1.0f;
                const float fatRatio = fat.getModified() > 0.0f
                    ? std::clamp(fat.getCurrent() / fat.getModified(), 0.0f, 1.0f)
                    : 1.0f;
                hurtWanted = std::clamp((0.55f - hpRatio) / 0.45f, 0.0f, 1.0f);
                // Winded / rocked posture only engages when genuinely low on stamina
                // (< 25% fatigue), keeping standing silhouettes clean and upright.
                tiredWanted = std::clamp((0.25f - fatRatio) / 0.25f, 0.0f, 1.0f);
                if (mArmStrain.spent())
                    tiredWanted = std::max(tiredWanted, 0.45f);
            }
        }
        mWearyHurt += (hurtWanted - mWearyHurt) * std::min(1.0f, dt * 2.5f);
        mWearyTired += (tiredWanted - mWearyTired) * std::min(1.0f, dt * 2.5f);
        // Smoothly filter the active combat/sprint fade so weary posture
        // never hard-snaps on/off in one frame when swings or speeds toggle.
        const bool midStrikeNow = mSwing.mSwinging
            || mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::WindUp
            || mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Release
            || (mHscActive && (mAttackStage == AttackStage::Wind || mAttackStage == AttackStage::Cut));
        const float sprintFadeTarget = std::clamp(1.0f - (mQueuedInputSpeed - 150.0f) / 110.0f, 0.30f, 1.0f);
        const float activeScaleTarget = (midStrikeNow ? 0.25f : 1.0f) * sprintFadeTarget;
        mWearyActiveScale += (activeScaleTarget - mWearyActiveScale) * std::min(1.0f, dt * 4.0f);
        // Flailing: a long real drop (never while levitating or during a jump
        // whose predicted touchdown is safe in vanilla Morrowind).
        const bool flying = !getPtr().isEmpty() && MWBase::Environment::get().getWorld()->isFlying(getPtr());
        const bool safeJump = mJumpAirborne && !vanillaLandingKnocksDown(mSituation.mTouchdownSpeed);
        const bool falling = !flying && !safeJump && s[2] > 0.0f && mSituationKnown && mSituation.mAirborne
            && mSituation.mAirTime > s[2] && inRealDrop() && !rollOwnsBody();
        mFlail += ((falling ? 1.0f : 0.0f) - mFlail) * std::min(1.0f, dt * 4.0f);
        // The wound: where it is now, and a free hand to it.
        // Drop wound inspection immediately when charging forward or swinging
        // so NPCs never lunge at the player while still staring down at their chest.
        const bool chargingOrAttacking = mQueuedInputSpeed > 50.0f
            || mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
            || mSwing.mSwinging;
        mWoundLeft = std::max(0.0f, mWoundLeft - dt * (chargingOrAttacking ? 6.0f : 1.0f));
        const bool woundOn = !chargingOrAttacking && mWoundLeft > 0.0f && mWoundBody && mRagdoll
            && mCurrentPhysicsPoseCaptured;
        const float woundLookTarget = woundOn ? std::min(1.0f, mWoundLeft / 0.3f) : 0.0f;
        mWoundLookBlend += (woundLookTarget - mWoundLookBlend) * std::min(1.0f, dt * (woundOn ? 5.0f : 7.0f));
        if (woundOn)
            if (const auto at = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mWoundBody))
                if (const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mWoundBody))
                    mWoundWorld = *at + JPH::RVec3(*turn * mWoundLocal);
        const std::array<std::optional<RagdollArmRequest>*, 2> requests{ &mLeftArmTarget, &mRightArmTarget };
        if (woundOn && !mWoundHand && mode == Mode::Standing)
        {
            // The arm on the wound's side, else the other, if free.
            const float yaw = getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
            const float side = mSituationKnown ? JPH::Vec3(mWoundWorld - mSituationCom).Dot(right) : 0.0f;
            const std::size_t near = side > 0.0f ? 1 : 0;
            for (const std::size_t arm : { near, 1 - near })
                if (woundHandFree(arm) && (arm == 0 ? bool(mLeftArm) : bool(mRightArm)))
                {
                    mWoundHand = arm;
                    break;
                }
        }
        if (mWoundHand)
        {
            auto& slot = *requests[*mWoundHand];
            if (!woundOn || !woundHandFree(*mWoundHand) || mode != Mode::Standing)
            {
                if (slot && !slot->mBrace && !slot->mWeaponSupport)
                    slot->mReleasing = true;
                mWoundHand.reset();
            }
            else
            {
                if (!slot)
                    slot.emplace();
                auto& request = *slot;
                request.mBrace = false;
                request.mWeaponSupport = false;
                request.mReleasing = false;
                request.mRequestedWeight = 0.8f;
                request.mBlendRate = 5.0f;
                // Over the wound, a hand's thickness out from the body.
                const JPH::Vec3 out = mSituationKnown
                    ? JPH::Vec3(mWoundWorld - mSituationCom).NormalizedOr(JPH::Vec3::sAxisY())
                    : JPH::Vec3::sAxisY();
                request.mWorldTarget = mWoundWorld + JPH::RVec3(out * 4.0f);
                request.mWorldBend = JPH::Vec3(0.0f, 0.0f, -1.0f);
                claimArm(request, ArmOwner::Reaction);
            }
        }
    }

    // The wound hand's free arm. Balance V3 stage 2: the wound-hand weight of the
    // arm's holder (armarbiter; it runs before this step's claims, so the holder is
    // the owner the arm ended the last step with): a weapon hand does not leave its
    // weapon for the wound. Before (and stage < 2): the posture's free list.
        auto PassiveRagdollEntry::woundHandFree(std::size_t side) const -> bool
    {
        if (RagdollCore::balanceV3At(2))
            return armUse(RagdollCore::ArmUse::WoundHand, side, false) > 0.0f;
        return armOverlayFree(side);
    }

        void PassiveRagdollEntry::reactionExtrasOverlay(RagdollCore::ReflexPose& reflex, const std::array<float, 2>& armFree) const
    {
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        // Smoothly blended head glance toward a fresh wound (no instant 1-frame snap
        // when chargingOrAttacking toggles).
        if (mWoundLookBlend > 0.01f && mWoundBody && mSituationKnown)
        {
            const float w = mWoundLookBlend;
            const JPH::Vec3 to = JPH::Vec3(mWoundWorld - mSituationCom);
            const float yaw = std::clamp(std::atan2(to.Dot(right), std::max(1.0f, to.Dot(forward))), -0.55f, 0.55f);
            const float down = to.GetZ() < 30.0f ? 0.28f : 0.12f;
            reflex.mHead += JPH::Vec3(-down * w, 0.0f, -yaw * w);
        }
        if (mWrithe > 0.01f)
        {
            const float t = mExtrasClock;
            for (std::size_t side = 0; side < 2; ++side)
                reflex.mKneeBend[side]
                    += mWrithe * (0.5f + 0.5f * std::sin(2.6f * t + (side == 0 ? 0.0f : 2.4f)));
            reflex.mTrunk += JPH::Vec3(
                0.35f * mWrithe * (0.6f + 0.4f * std::sin(1.3f * t)), 0.15f * mWrithe * std::sin(0.9f * t), 0.0f);
            reflex.mHead += JPH::Vec3(-0.2f * mWrithe, 0.0f, 0.3f * mWrithe * std::sin(0.7f * t));
        }
        if (mFlail > 0.01f)
        {
            const float t = mExtrasClock * 9.0f;
            for (std::size_t side = 0; side < 2; ++side)
            {
                const float phase = t + (side == 0 ? 0.0f : 3.14159f);
                reflex.mArm[side] += JPH::Vec3(1.4f * mFlail * std::sin(phase),
                                         (side == 0 ? 1.0f : -1.0f) * 0.9f * mFlail * (0.6f + 0.4f * std::cos(phase)),
                                         0.0f)
                    * armFree[side];
                reflex.mKneeBend[side]
                    += mFlail * (0.6f + 0.6f * std::sin(0.8f * t + (side == 0 ? 0.0f : 3.14159f)));
            }
            reflex.mHead += JPH::Vec3(0.25f * mFlail, 0.0f, 0.0f);
        }
        // Steady, smoothly blended exhausted & wounded upper-body posture
        // (no sinusoidal breathing jitter and no calf-lifting reflex.mKneeBend
        // that pulls feet off Footfall's floor pins into repeated BAL3 staggers).
        if ((mWearyHurt > 0.02f || mWearyTired > 0.02f) && !rollOwnsBody() && mFlail <= 0.01f && mWrithe <= 0.01f)
        {
            const float activeScale = mWearyActiveScale;
            const float hurtW = mWearyHurt * activeScale;
            const float tiredW = mWearyTired * activeScale;
            const float weary = std::max(hurtW * 0.85f, tiredW);

            const float fwdHunch = 0.045f * hurtW + 0.025f * tiredW;
            const float leftHurt = 0.65f * limbWound(true, false) + 0.35f * limbWound(true, true)
                + std::clamp(mRegionDamage[static_cast<std::size_t>(RagdollCore::AnatomicalRegion::LeftClavicle)] / 35.0f, 0.0f, 0.5f);
            const float rightHurt = 0.65f * limbWound(false, false) + 0.35f * limbWound(false, true)
                + std::clamp(mRegionDamage[static_cast<std::size_t>(RagdollCore::AnatomicalRegion::RightClavicle)] / 35.0f, 0.0f, 0.5f);
            const float sideFavor = std::clamp(rightHurt - leftHurt, -1.0f, 1.0f) * 0.05f * std::max(0.35f, hurtW);

            reflex.mTrunk += JPH::Vec3(-fwdHunch, sideFavor, 0.0f);
            reflex.mHead += JPH::Vec3(-(0.05f * hurtW + 0.045f * tiredW), 0.0f, -0.4f * sideFavor);
            const float armSag = 0.06f * hurtW + 0.08f * tiredW;
            reflex.mArm[0] += JPH::Vec3(-armSag, -0.03f * weary, 0.0f) * armFree[0];
            reflex.mArm[1] += JPH::Vec3(-armSag, 0.03f * weary, 0.0f) * armFree[1];
        }
    }

        void PassiveRagdollEntry::balancePostureOverlay(RagdollCore::ReflexPose& reflex) const
    {
        // An arm something holds (a brace or support reach on the ground,
        // a weapon, a guard) keeps its target: the arms-out and windmill
        // rotated the whole chain after the IK and lifted a hand placed on
        // the ground at a ledge.
        // RXN2_ARMS_TIER: an arm carrying a shield (mShield, strapped to the left
        // forearm from Slot_CarriedLeft) keeps its target too: lifted 63 deg out
        // it laid the shield flat like a tray (play 25 Nov, a guard and Eydis).
        const bool shieldHeld = mShield.has_value() && armsByTier();
        // Balance V3 stage 2: each arm's posture weight from the one table
        // (armarbiter) for its holder this step, the weapon in its hand and the
        // shield on it (the same shield gate): an NPC's axe arm between attacks
        // (owner animation) is no longer swung by the stagger posture.
        const std::array<float, 2> armFree = RagdollCore::balanceV3At(2)
            ? std::array<float, 2>{ armUse(RagdollCore::ArmUse::PostureOverlay, 0, shieldHeld),
                  armUse(RagdollCore::ArmUse::PostureOverlay, 1, false) }
            : std::array<float, 2>{ armOverlayFree(0) && !shieldHeld ? 1.0f : 0.0f,
                  armOverlayFree(1) ? 1.0f : 0.0f };
        const JPH::Vec3 forward = reactionForward();
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        const auto leanToward = [&](JPH::Vec3Arg worldDirection, float radians) {
            const JPH::Vec3 local(worldDirection.Dot(right), worldDirection.Dot(forward), 0.0f);
            return JPH::Vec3(-local.GetY(), local.GetX(), 0.0f) * radians;
        };
        if (const float w = mStaggerPosture.posture(); w > 0.0f)
        {
            const auto& st = staggerSettings();
            reflex.mTrunk += leanToward(mStaggerPosture.direction(), st.mLean * w);
            reflex.mHead += JPH::Vec3(-st.mHead * w, 0.0f, 0.0f);
            // B1/B1b (RXN2_ARMS_TIER): each arm's share by the steps issued so
            // far (one: the arm away from the fall; two or more: both) and side.
            const std::array<float, 2> shares = armsByTier()
                ? RagdollCore::staggerArmShares(
                    std::max(1, mStaggerPosture.stepsTaken()), mStaggerPosture.direction(), forward)
                : std::array<float, 2>{ 1.0f, 1.0f };
            // RXN2_HOLD_CAPSULE arms by dv: mStaggerPosture.armScale() (1 = full).
            const float arms = st.mArms * mStaggerPosture.armScale();
            reflex.mArm[0] += JPH::Vec3(0.0f, arms * w * armFree[0] * shares[0], 0.0f);
            reflex.mArm[1] += JPH::Vec3(0.0f, -arms * w * armFree[1] * shares[1], 0.0f);
            // Counterbalance (off by default): swung back against a
            // forward lean (forward against a backward one), and the arm
            // away from a sideways lean out further.
            if (const float k = st.mArmsCounter * w; k > 0.0f)
            {
                const JPH::Vec3 d = mStaggerPosture.direction();
                const float ahead = d.Dot(forward), aside = d.Dot(right);
                reflex.mArm[0] += JPH::Vec3(-k * ahead, k * std::max(0.0f, aside), 0.0f) * armFree[0];
                reflex.mArm[1] += JPH::Vec3(-k * ahead, -k * std::max(0.0f, -aside), 0.0f) * armFree[1];
            }
        }
        if (const float w = mSlopeStance; w > 0.0f && !mSlopeDownhill.IsNearZero())
        {
            const auto& sl = slopeStanceSettings();
            const JPH::Vec3 uphillDir = (-mSlopeDownhill).NormalizedOr(forward);
            const JPH::Vec3 reqHoriz(
                mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY(), 0.0f);
            const float reqSpeed = reqHoriz.Length();
            const float uphillRunAlign
                = reqSpeed > 80.0f ? std::clamp((reqHoriz / reqSpeed).Dot(uphillDir), 0.0f, 1.0f) : 0.0f;
            const float uphillRunBoost
                = uphillRunAlign * std::clamp((reqSpeed - 120.0f) / 140.0f, 0.0f, 1.0f) * (1.0f - mHillClimbBlend);
            const float uprightStairScale = (!mSituation.mCapsuleSliding && mHillClimbBlend < 0.15f) ? 0.62f : 1.0f;
            reflex.mTrunk += leanToward(uphillDir,
                (sl.mLean * uprightStairScale + 0.06f * uphillRunBoost) * w * (1.0f - 0.55f * mHillClimbBlend));
            // Do not add post-IK reflex.mKneeBend on uphill slopes: it bends
            // only the calf backward after Footfall IK, lifting both feet off
            // the slope into folded-back mid-air shins.
            reflex.mArm[0] += JPH::Vec3(0.0f, sl.mArms * w * armFree[0], 0.0f);
            reflex.mArm[1] += JPH::Vec3(0.0f, -sl.mArms * w * armFree[1], 0.0f);
        }
        if (const float w = mTeeter; w > 0.0f)
        {
            const auto& te = edgeTeeterSettings();
            reflex.mTrunk += leanToward(-mTeeterToward, te.mLean * w);
            // The windmill: the arms circle forward, out of phase.
            for (std::size_t side = 0; side < 2; ++side)
            {
                const float phase = mTeeterPhase + (side == 0 ? 0.0f : 3.14159f);
                reflex.mArm[side] += JPH::Vec3(te.mWindmill * w * (0.6f + 0.4f * std::sin(phase)),
                    (side == 0 ? 1.0f : -1.0f) * 0.5f * te.mWindmill * w * (0.6f + 0.4f * std::cos(phase)), 0.0f)
                    * armFree[side];
            }
        }
        // The drop roll: the trunk curls into the travel, chin in and the
        // head turned away from the rolling shoulder, the knees bent;
        // armed, the free arms reach ahead for the ground, rolling they
        // hug in (a planted hand keeps its brace).
        if (const float w = mRollPosture; w > 0.0f && !mRollTravel.IsNearZero()
            && (!mRollTrackApplied || mRollPhase == RollPhase::Armed))
        {
            // ACRO-01: deep shoulder-roll ball tuck — curl trunk tightly
            // forward, tuck chin hard into the chest and turn the head away
            // from the rolling shoulder so the body rolls over shoulder ->
            // opposite hip instead of faceplanting.
            const float q = std::max(0.0f, mRollSkill);
            const float masterCurl = parkourRollMastery();
            const bool acro = mRollSkill >= 0.0f && acroRollSettings().mPosture > 0.0f;
            reflex.mTrunk += leanToward(mRollTravel, (acro ? 0.95f + 0.3f * q + 0.30f * masterCurl : 0.9f) * w);
            reflex.mHead += JPH::Vec3(-(acro ? 0.95f + 0.2f * q + 0.20f * masterCurl : 0.9f) * w, 0.0f,
                dropRollSettings().mHeadTurn * (acro ? 0.85f + 0.35f * q : 1.0f) * mRollSide * w);
            reflex.mKneeBend[0] += (2.0f + 0.30f * masterCurl) * w;
            reflex.mKneeBend[1] += (2.0f + 0.30f * masterCurl) * w;
            if (mRollPhase == RollPhase::Armed)
            {
                reflex.mArm[0] += JPH::Vec3(0.85f * w, 0.25f * w, 0.0f) * armFree[0];
                reflex.mArm[1] += JPH::Vec3(0.85f * w, -0.25f * w, 0.0f) * armFree[1];
            }
            else
            {
                reflex.mArm[0] += JPH::Vec3(1.15f * w, -0.55f * w, 0.0f) * armFree[0];
                reflex.mArm[1] += JPH::Vec3(1.15f * w, 0.55f * w, 0.0f) * armFree[1];
            }
        }
        // Athletic warrior stance pitch: fighting NPCs and the armed melee player
        // lean poised forward over bent knees while standing/shuffling (independent
        // of Stage 6 carry), fading out cleanly at sprint speed so it doesn't
        // compound into excessive forward walk-lean.
        if (!rollOwnsBody() && !mStaggerPosture.active() && !getPtr().isEmpty() && getPtr().getClass().isActor()
            && !rangedWeaponDrawn())
        {
            const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
            const bool isPlayer = getPtr() == MWMechanics::getPlayer();
            const bool sneaking = stats.getStance(MWMechanics::CreatureStats::Stance_Sneak);
            const bool armedMelee = stats.getDrawState() == MWMechanics::DrawState::Weapon && !sneaking;
            const bool npcBattle = balanceV6Fighting()
                || (armedMelee && !isPlayer && stats.getAiSequence().isInCombat());
            const bool playerBattle = armedMelee && isPlayer;
            if (npcBattle || playerBattle)
            {
                const float moveSpeed = std::max(
                    std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY()),
                    std::hypot(mKinematicRootActualVelocity.GetX(), mKinematicRootActualVelocity.GetY()));
                const float stanceBlend = std::clamp(1.0f - (moveSpeed - 80.0f) / 100.0f, 0.0f, 1.0f);
                if (stanceBlend > 0.01f)
                    reflex.mTrunk += leanToward(forward, fightStance()[npcBattle ? 0 : 1] * stanceBlend);
            }
        }
        // Full physical locomotion: subtle athletic lean into acceleration
        // and sprint without stacking excessive pitch/bank onto run clips
        // or fighting an active BAL3 balance recovery.
        if (fullPhysicalEnabled() && mLegs6Carry && !rollOwnsBody() && !mStaggerPosture.active()
            && !mBal3Reaction.running() && mControllerInput)
        {
            const JPH::Vec3 accel(mRawTargetHorizontalVelocity.GetX() - mControllerInput->mCenterOfMassVelocity.GetX(),
                mRawTargetHorizontalVelocity.GetY() - mControllerInput->mCenterOfMassVelocity.GetY(), 0.0f);
            const float mag = accel.Length();
            if (mag > 35.0f)
            {
                const float totalTilt = std::min(0.06f, (mag - 35.0f) * 0.00030f);
                const JPH::Vec3 accelDir = accel / mag;
                const float alongFwd = accelDir.Dot(forward);
                const JPH::Vec3 latVec = accelDir - forward * alongFwd;
                const float latTilt = std::min(0.025f, totalTilt * latVec.Length());
                reflex.mTrunk += leanToward(forward, totalTilt * alongFwd);
                if (latVec.LengthSq() > 1e-4f)
                    reflex.mTrunk += leanToward(latVec.Normalized(), latTilt);
            }
            const float runSpeed = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            if (runSpeed > 200.0f)
            {
                const JPH::Vec3 runDir(mRawTargetHorizontalVelocity.GetX() / runSpeed,
                    mRawTargetHorizontalVelocity.GetY() / runSpeed, 0.0f);
                const float sprintLean = std::clamp((runSpeed - 200.0f) / 180.0f, 0.0f, 1.0f) * 0.025f;
                reflex.mTrunk += leanToward(runDir, sprintLean);
            }
        }
        // Wall-run athletic bank tilt away from the wall surface.
        if (mWallRunActive && !mWallRunNormal.IsNearZero())
        {
            reflex.mTrunk += leanToward(mWallRunNormal, 0.30f);
            reflex.mKneeBend[0] += 0.35f;
            reflex.mKneeBend[1] += 0.35f;
        }
        // Quadrupedal steep-hill scramble / climb: pitch spine forward roughly
        // parallel to the mountainside with contralateral shoulder pull, athletic
        // knee bend, and raised head gaze up the slope.
        if (mHillClimbBlend > 0.02f && !rollOwnsBody() && !mWallRunActive)
        {
            const float w = mHillClimbBlend;
            const float phase = (mFootfallLibrary && mFootfallLibrary->walking())
                ? mFootfallLibraryOutput.mGaitClock
                : mHillClimbPhase;
            const float sideRoll = 0.075f * std::sin(6.2831853f * phase) * w;
            const JPH::Vec3 climbFwd = mHillClimbDir.LengthSq() > 1e-4f ? mHillClimbDir : forward;
            const JPH::Vec3 climbRight = climbFwd.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(right);
            reflex.mTrunk += leanToward(climbFwd, 0.24f * w) + leanToward(climbRight, sideRoll);
            reflex.mHead += JPH::Vec3(0.22f * w, 0.0f, -0.05f * std::sin(6.2831853f * phase) * w);
        }
        // Athletic airborne upper-body pitch & landing gaze (3rd-person free
        // arm IK is solved directly in applyJumpArms so Morrowind's 90-degree
        // airplane-arm jump clip is cleanly replaced).
        if (!rollOwnsBody() && !mWallRunActive && mJumpAirborne && mSoftRootJumpWindow > 0.0f && mFlail <= 0.01f)
        {
            const float airIn = std::min(1.0f, mJumpAirTime / 0.14f);
            const float vz = mControllerInput ? mControllerInput->mCenterOfMassVelocity.GetZ()
                                              : mKinematicRootActualVerticalVelocity;
            const float fastDescent = std::clamp((-vz - 380.0f) / 320.0f, 0.0f, 0.65f);
            const float brace = std::clamp(std::max(fastDescent, landingReachNow()), 0.0f, 1.0f);
            const float leap = 1.0f - brace;
            const JPH::Vec3 flatVel(mSituationVelocity.GetX(), mSituationVelocity.GetY(), 0.0f);
            const float hSpeed = flatVel.Length();
            const JPH::Vec3 moveDir = hSpeed > 40.0f ? (flatVel / hSpeed) : forward;
            // Forward athletic trunk lean (stronger as we prepare for touchdown)
            reflex.mTrunk += leanToward(moveDir, (0.16f * leap + 0.24f * brace) * airIn);
            // Look down slightly toward the landing spot right before touchdown
            reflex.mHead += JPH::Vec3(-0.20f * brace * airIn, 0.0f, 0.0f);
        }
        reactionExtrasOverlay(reflex, armFree);
    }

        auto PassiveRagdollEntry::landingCrouchNow() const -> float
    {
        const auto& l = smartLanding();
        if (!l.mOn || !(mLandingCrouchPeak > 0.0f) || mLandingCrouchAge >= l.mSeconds)
            return 0.0f;
        // Down in the first fifth, then up again.
        const float u = mLandingCrouchAge / std::max(l.mSeconds, 1e-3f);
        return mLandingCrouchPeak * (u < 0.2f ? u / 0.2f : 1.0f - (u - 0.2f) / 0.8f);
    }

        void PassiveRagdollEntry::stepLandingCrouch(float dt)
    {
        mLandingCrouchAge += dt;
        mLandingCrouch = landingCrouchNow();
    }

}
