// PassiveRagdollEntry: armsupport implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 11 of 12: symmetric physical fists, the swing wheel, the support grip and the first-person weapon.
        void PassiveRagdollEntry::logFistMet(
        std::size_t side, std::uint64_t serial, RagdollCore::FistMetKind kind, const MWWorld::Ptr& victim)
    {
        if (side >= 2 || serial == 0 || mFistMetLoggedSerial[side] == serial)
            return;
        mFistMetLoggedSerial[side] = serial;
        const MWWorld::Ptr self = getPtr();
        if (!victim.isEmpty())
            Log(Debug::Info) << "RAGDOLL_FIST_MET " << RagdollCore::fistMetKindName(kind)
                             << " attacker=" << (self.isEmpty() ? std::string("?") : self.getCellRef().getRefId().serializeText())
                             << " victim=" << victim.getCellRef().getRefId()
                             << " hand=" << (side == 0 ? "left" : "right")
                             << " serial=" << serial;
        else
            Log(Debug::Info) << "RAGDOLL_FIST_MET " << RagdollCore::fistMetKindName(kind)
                             << " attacker=" << (self.isEmpty() ? std::string("?") : self.getCellRef().getRefId().serializeText())
                             << " hand=" << (side == 0 ? "left" : "right")
                             << " serial=" << serial;
    }

        auto PassiveRagdollEntry::stepPhysicalFists(float duration, const RagdollCore::WeaponSwingProfile& profile,
        const RagdollCore::RagdollProfile& rigProfile, bool held, bool pressed, JPH::RVec3Arg centre,
        const TipFrame& frame, float armLength) -> bool
    {
        const bool player = getPtr() == MWMechanics::getPlayer();
        const HscStriker& own = hscStriker();
        mFistCentre = centre;
        mFistRight = frame.mRight;
        mFistForward = frame.mForward;
        mFistUp = frame.mUp;
        mFistArmLength = armLength;

        const auto toBody = [&](JPH::Vec3Arg v) {
            return JPH::Vec3(v.Dot(frame.mRight), v.Dot(frame.mForward), v.Dot(frame.mUp));
        };
        const auto toWorld = [&](JPH::Vec3Arg v) {
            return frame.mRight * v.GetX() + frame.mForward * v.GetY() + frame.mUp * v.GetZ();
        };

        float dragRight = mSwingInput.mAimRight * 256.0f, dragUp = mSwingInput.mAimUp * 256.0f;
        mSwingInput.mAimRight = mSwingInput.mAimUp = 0.0f;
        const std::array<float, 2> fistDragR{
            mFistInputDragRight[0] * 256.0f, mFistInputDragRight[1] * 256.0f
        };
        const std::array<float, 2> fistDragU{
            mFistInputDragUp[0] * 256.0f, mFistInputDragUp[1] * 256.0f
        };
        mFistInputDragRight = { 0.0f, 0.0f };
        mFistInputDragUp = { 0.0f, 0.0f };
        mNativeStrikePressLatch = false;
        mWeaponClickTapLatch = false;
        mRiposteGranted = std::max(0.0f, mRiposteGranted - duration);
        mJabSetupWindow = std::max(0.0f, mJabSetupWindow - duration);
        const bool attackIdle = mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle;
        const bool nativeStarted = mHscAttackIdle && !attackIdle;
        mHscAttackIdle = attackIdle;

        const auto& cfg = RagdollCore::activeKineticCombatConfig();
        const float h2hSkill = strikerSkill();
        const auto& stats = getPtr().getClass().getCreatureStats(getPtr());
        const auto& fatigue = stats.getFatigue();
        const float fatigueRatio = fatigue.getModified() > 0.0f
            ? std::clamp(fatigue.getCurrent() / fatigue.getModified(), 0.0f, 1.0f)
            : 1.0f;
        const RagdollCore::UnarmedStance stance = unarmedStance();

        // Measure both shoulders and arm lengths symmetrically in chest-centre frame.
        // For the player, keep shoulder anchor offsets steady in the stabilized
        // chest frame so walking shoulder-sway does not bounce 1P guard fists!
        std::array<JPH::Vec3, 2> shoulders{ JPH::Vec3(-11.0f, 0.0f, 7.5f), JPH::Vec3(11.0f, 0.0f, 7.5f) };
        std::array<float, 2> armLengths{ armLength, armLength };
        if (mLeftArm)
        {
            if (!player)
                if (const auto ls = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder))
                    shoulders[0] = toBody(JPH::Vec3(*ls - centre));
            const auto leftGeom
                = mRagdoll->getHingeLegGeometry(mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand);
            const auto leftRange = leftGeom ? RagdollCore::hingeChainReachRange(*leftGeom) : std::nullopt;
            const float leftSpan = leftRange ? leftRange->second
                : leftGeom ? leftGeom->mUpperOffset.Length() + leftGeom->mLowerOffset.Length() : 0.0f;
            if (const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX()); unit && leftSpan > 0.0f)
                armLengths[0] = leftSpan * unit->Length();
        }
        if (!player && mRightArm)
            if (const auto rs = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder))
                shoulders[1] = toBody(JPH::Vec3(*rs - centre));

        const bool shoveNow = mShoveArms > 0.0f;
        const bool armTrapped = hscArmTrapped();
        const bool crouched = stats.getStance(MWMechanics::CreatureStats::Stance_Sneak);
        const bool guardNow = mGuardActive && !shoveNow && !armTrapped && !mShield;

        RagdollCore::FistPlannerInput planIn;
        planIn.mDt = duration;
        planIn.mPlayer = player;
        planIn.mGuardActive = guardNow;
        planIn.mTimedParryWindow = guardNow && mCurrentContactPhysicsStep >= mGuardStartPhysicsStep
            && (mCurrentContactPhysicsStep - mGuardStartPhysicsStep) <= 18;
        planIn.mShoveActive = shoveNow;
        planIn.mBlocked = armTrapped;
        planIn.mCrouched = crouched;
        planIn.mStance = stance;
        planIn.mSkill = h2hSkill;
        planIn.mControl = mSwingStats.mControl;
        planIn.mFatigue = fatigueRatio;
        planIn.mThroughShare = fistThrough();
        planIn.mSpeedScale = cfg.mFistComboSpeedScale;
        planIn.mWoundMinCut = k2FistWound()[0];
        planIn.mShoulder = shoulders;
        planIn.mArmLength = armLengths;
        planIn.mJabPrimed = mJabSetupWindow > 0.0f;
        planIn.mStanceSign = player ? mFistSwitchStance.stanceSign() : -1.0f;

        // Player full weapon-parity Aim Wheel (LMB tap = 1-2 combos;
        // LMB hold + 360-deg drag = wind-up, flick across = throw, gentle release = cancel!).
        mFistHudActive = player;
        mFistHudCharge = { -1.0f, -1.0f };
        mFistHudDrag = player;
        mFistHudDraw.reset();
        mFistHeldNow = false;
        float playerMoveSide = 0.0f;
        std::optional<RagdollCore::FistSteerOutput> playerSteered;

        if (player)
        {
            RagdollCore::FistSteerInput steer;
            steer.mDt = duration;
            const bool dualButtons = !mShield;
            const bool leftTap = mFistInputTap[0];
            const bool rightTap = mFistInputTap[1];
            const bool legacyTap = mFistTapLatch || (nativeStarted && !held);
            mFistInputTap = { false, false };
            mFistTapLatch = false;

            steer.mDualHandButtons = dualButtons;
            if (dualButtons)
            {
                // Dual-hand boxing: LMB drives Left Hand (tap = left jab,
                // hold + drag + flick = left-hand Aim Wheel), RMB drives Right Hand!
                steer.mLeft.mHeld = mFistInputHeld[0] && !leftTap;
                steer.mLeft.mTap = leftTap || (legacyTap && !rightTap);
                steer.mRight.mHeld = mFistInputHeld[1] && !rightTap;
                steer.mRight.mTap = rightTap;
                if (steer.mLeft.mHeld && !steer.mRight.mHeld)
                {
                    dragRight += fistDragR[0];
                    dragUp += fistDragU[0];
                }
                else if (steer.mRight.mHeld && !steer.mLeft.mHeld)
                {
                    dragRight += fistDragR[1];
                    dragUp += fistDragU[1];
                }
                else
                {
                    dragRight += fistDragR[0] + fistDragR[1];
                    dragUp += fistDragU[0] + fistDragU[1];
                }
            }
            else
            {
                // Bare-hand + shield equipped: RMB keeps Shield Guard/Parry/Bash
                // and LMB runs single-button alternating punches + Aim Wheel.
                const bool tapped = legacyTap || leftTap || rightTap;
                const bool liveHeld
                    = held && !tapped && (mNativeStrikeInput ? mNativeStrikeHeld : mSwingInput.mHeld);
                steer.mRight.mHeld = liveHeld;
                steer.mRight.mTap = tapped;
            }
            steer.mLeft.mBusy = mFistPlanner.busy(0);
            steer.mRight.mBusy = mFistPlanner.busy(1);
            steer.mLeft.mBlocksOpposite = mFistPlanner.blocksOpposite(0);
            steer.mRight.mBlocksOpposite = mFistPlanner.blocksOpposite(1);
            steer.mBlocked = guardNow || shoveNow || armTrapped;
            steer.mCrouched = crouched;
            steer.mDragRight = dragRight;
            steer.mDragUp = dragUp;
            const auto& movement = getPtr().getClass().getMovementSettings(getPtr());
            const JPH::Vec3 moving = toBody(mSituationVelocity);
            steer.mMoveSide = std::abs(movement.mPosition[0]) > 0.3f ? movement.mPosition[0]
                : std::clamp(moving.GetX() / 200.0f, -1.0f, 1.0f);
            playerMoveSide = steer.mMoveSide;
            steer.mMoveForward = std::abs(movement.mPosition[1]) > 0.3f ? movement.mPosition[1]
                : std::clamp(moving.GetY() / 200.0f, -1.0f, 1.0f);
            steer.mRight.mHoldLead = 0.0f;

            // Crosshair aim zone on target (head = +1, chest = 0, body/low = -1).
            const float pitch = getPtr().getRefData().getPosition().rot[0];
            steer.mAimZone = pitch > 0.25f ? -1 : pitch < -0.17f ? 1 : 0;
            if (mHscFoe && mSwingAimRayOrigin && mSwingAimRayDirection.LengthSq() > 1e-6f)
            {
                const JPH::Vec3 ray = mSwingAimRayDirection.Normalized();
                const JPH::Vec3 toFoe(*mHscFoe - *mSwingAimRayOrigin);
                const float flatRay = std::hypot(ray.GetX(), ray.GetY());
                const float flatFoe = std::hypot(toFoe.GetX(), toFoe.GetY());
                if (flatRay > 0.2f && flatFoe > 1.0f && flatFoe < 160.0f)
                {
                    const float over = ray.GetZ() / flatRay * flatFoe - toFoe.GetZ();
                    steer.mAimZone = over > 14.0f ? 1 : over < -14.0f ? -1 : 0;
                }
            }

            RagdollCore::FistSteerSettings steerSettings;
            steerSettings.mStance = stance;
            steerSettings.mSingleTap = cfg.mFistTapSeconds;
            steerSettings.mSingleCharge = cfg.mFistChargeSeconds;
            steerSettings.mComboMinGap = mFistPlanner.lastComboGap();
            steerSettings.mChargeDraw = k2FistCharge()[0];
            steerSettings.mChargeCoil = k2FistCharge()[1];
            steerSettings.mCancelUndraggedHold = true;
            const RagdollCore::FistSteerOutput steered = mFistSteer.step(steer, steerSettings);
            playerSteered = steered;

            mFistHudCharge = steered.mCharge;
            mFistHudKind = steered.mKind;
            mFistHeldNow = steered.mLeft.has_value() || steered.mRight.has_value() || steered.mWheelActive;
            if (steered.mWheelActive)
            {
                mFistHudDraw = std::array<float, 2>{ steered.mWheelX, steered.mWheelY };
                mStanceX = steered.mWheelX * 1800.0f;
                mStanceY = steered.mWheelY * 1800.0f;
                mAttackAngle = steered.mWheelAngle;
            }
            else
            {
                mStanceX = 0.0f;
                mStanceY = 0.0f;
            }
            planIn.mLeftHold = steered.mLeft;
            planIn.mRightHold = steered.mRight;
            planIn.mLeftPunch = steered.mLeftPunch;
            planIn.mRightPunch = steered.mRightPunch;
        }
        else
        {
            // NPC learnable multi-hand unarmed combo strings!
            planIn.mNpcStrikePulse = (pressed || nativeStarted) && !guardNow && !shoveNow;
            planIn.mNpcFighterKey = mStrikeOpenerKey != 0 ? mStrikeOpenerKey
                                                          : static_cast<std::uint32_t>(mSerial * 2654435761u);
            planIn.mNpcOpenerMinWind = std::max(mStrikeOpenerWind,
                stance == RagdollCore::UnarmedStance::Untrained ? 0.34f : 0.22f);
            planIn.mNpcComboChance = stance == RagdollCore::UnarmedStance::Untrained ? 0.28f : 0.72f;
        }

        // Unified PalmParry reach for BOTH player AND skilled unarmed NPCs!
        if (palmParrySettings().mOn && guardNow && mLeftArm && mRightArm)
        {
            RagdollCore::PalmParryStats pStats;
            pStats.mHandToHand = h2hSkill;
            pStats.mAgility = stats.getAttribute(ESM::Attribute::Agility).getModified();
            pStats.mLuck = stats.getAttribute(ESM::Attribute::Luck).getModified();
            pStats.mFatigue = fatigueRatio;
            mPalmSkill = std::clamp(RagdollCore::palmParrySkill(pStats)
                    + RagdollCore::unarmedStanceProfile(stance).mPalmParryBonus,
                0.0f, 1.0f);

            const bool allowPalmLaunch = planIn.mTimedParryWindow
                || mPalmParry.phase() == RagdollCore::PalmPhase::Reach
                || (!player && mPalmSkill >= 0.42f);

            RagdollCore::PalmParryInput palmIn;
            palmIn.mDt = duration;
            palmIn.mGuard = true;
            palmIn.mZone = static_cast<RagdollCore::WheelGuardZone>(static_cast<int>(guardZone()));
            palmIn.mShoulder = shoulders;
            palmIn.mArmLength = armLengths;
            palmIn.mSkill = mPalmSkill;
            if (mGuardStrike && allowPalmLaunch)
            {
                RagdollCore::PalmThreat threat;
                threat.mStrike = toBody(JPH::Vec3(*mGuardStrike - centre));
                threat.mVelocity = toBody(mGuardStrikeVelocity);
                threat.mHand = toBody(JPH::Vec3(mGuardStrikeHand - centre));
                threat.mStage = mGuardStrikeStage;
                threat.mAttacking = mGuardStrikeAi;
                palmIn.mThreat = threat;
            }
            const RagdollCore::PalmParryOutput palmOut = mPalmParry.step(palmIn, palmParrySettings());
            if (palmOut.mPhase == RagdollCore::PalmPhase::Reach && palmOut.mHand[0] && palmOut.mHand[1])
            {
                planIn.mPalmOverride = true;
                planIn.mPalmHand = palmOut.mHand;
                planIn.mPalmPole = palmOut.mPole;
            }
            if (palmOut.mLaunched)
                Log(Debug::Info) << "RAGDOLL_PALM_PARRY launch actor=" << getPtr().getCellRef().getRefId()
                                 << " hand=" << (palmOut.mPalm == 0 ? "left" : "right")
                                 << " skill=" << mPalmSkill;
        }
        else if (mPalmParry.phase() != RagdollCore::PalmPhase::Down)
        {
            mPalmParry.step({}, {});
        }

        // Step the symmetric two-hand planner!
        mFistOut = mFistPlanner.step(planIn);
        if (mFistOut.mConsumedJabPrime)
            mJabSetupWindow = 0.0f;
        if (mFistOut.mBobTriggered)
            triggerFistBob(mFistOut.mBobBeat, mFistOut.mBobPower);

        if (!player)
        {
            const bool fistInCut = mFistOut.mHands[0].mStage == RagdollCore::FistHandStage::Cut
                || mFistOut.mHands[1].mStage == RagdollCore::FistHandStage::Cut;
            stepNpcFlurryTimers(duration, fistInCut);
        }
        // Step dynamic switch-hitter stance (orthodox <-> southpaw):
        //   - Coiling a right/left Aim Wheel punch loads that side as rear power hand
        //   - Throwing a punch shifts weight forward so the opposite hand is pre-loaded
        //   - Sustained idle strafing leads with that shoulder
        //   - Idle stance yaw fades cleanly to 0 during punches so neither arm is choked!
        if (player)
        {
            const auto lStg = mFistOut.mHands[0].mStage;
            const auto rStg = mFistOut.mHands[1].mStage;
            RagdollCore::SwitchHitterInput shIn;
            shIn.mDt = duration;
            shIn.mCoilingLeft = playerSteered && playerSteered->mLeft.has_value();
            shIn.mCoilingRight = playerSteered && playerSteered->mRight.has_value();
            shIn.mPunchingLeft = lStg == RagdollCore::FistHandStage::Cut
                || lStg == RagdollCore::FistHandStage::Hold;
            shIn.mPunchingRight = rStg == RagdollCore::FistHandStage::Cut
                || rStg == RagdollCore::FistHandStage::Hold;
            shIn.mActiveAttack = mFistOut.mAnyAttacking || mFistPlanner.parryDeflectActive(0)
                || mFistPlanner.parryDeflectActive(1)
                || (playerSteered && playerSteered->mWheelActive && playerSteered->mWheelDraw >= 0.14f);
            shIn.mMoveSide = playerMoveSide;
            shIn.mBaseYawDegrees = 16.0f;
            mFistSwitchOut = mFistSwitchStance.step(shIn);
        }

        const auto& prof = RagdollCore::unarmedStanceProfile(stance);
        const JPH::Quat bodyToWorld = JPH::Mat44(JPH::Vec4(frame.mRight, 0.0f), JPH::Vec4(frame.mForward, 0.0f),
            JPH::Vec4(frame.mUp, 0.0f), JPH::Vec4(0.0f, 0.0f, 0.0f, 1.0f))
                                          .GetQuaternion()
                                          .Normalized();

        // Drive BOTH arms symmetrically!
        for (std::size_t side = 0; side < 2; ++side)
        {
            const auto& arm = (side == 0) ? mLeftArm : mRightArm;
            auto& request = (side == 0) ? mLeftArmTarget : mRightArmTarget;
            const RagdollCore::FistHandOutput& h = mFistOut.mHands[side];
            mFistWorldTarget[side].reset();
            mFistWorldRot[side].reset();
            mFistDriveActive[side] = false;
            mFistRecoverActive[side] = false;

            if (!arm)
                continue;

            if (h.mJustStartedCut)
            {
                beginAttackStep();
                if (!player)
                    noteNpcFlurryCutStarted();
                if (mFistSwingSerial[side] > 0 && mFistMetLoggedSerial[side] != mFistSwingSerial[side])
                    logFistMet(side, mFistSwingSerial[side], RagdollCore::FistMetKind::None);
                ++mFistSwingSerial[side];
                ++mSwingIdentity;
                if (side == 0)
                    ++mJabCount;
                mFistPower[side] = std::clamp(h.mPower + (h.mIsFinisher ? 0.30f : 0.0f), 0.0f, 1.0f);
                mCommitSwishSize = h.mSwishSize;
                mCommitFatigue = h.mFatigueShare;
                ++mCommitSwishRequests;
                mContactDamage.reset();
            }

            // Respect higher-priority fall-brace arm owner!
            if (armOutranked(static_cast<unsigned>(side), ArmOwner::HandControl))
                continue;

            const bool parrySweep = mFistPlanner.parryDeflectActive(side);
            // Smooth, bounded camera-pitch framing for player bare fists in Guard/Recover/Wind
            // so looking up/down keeps fists comfortably framed without wrenching the torso.
            JPH::Vec3 localHand = h.mHand;
            JPH::Vec3 localPole = h.mPole;
            const float rawLookPitch = player ? getPtr().getRefData().getPosition().rot[0] : 0.0f;
            if (player && h.mStage != RagdollCore::FistHandStage::Cut
                && h.mStage != RagdollCore::FistHandStage::Hold && !parrySweep)
            {
                const float maxDownPitch = crouched ? 0.98f : 0.65f;
                const float lookPitch = std::clamp(rawLookPitch, -0.55f, maxDownPitch);
                const float windFade = h.mStage == RagdollCore::FistHandStage::Wind
                    ? (1.0f - std::clamp(h.mStageProgress / 0.70f, 0.0f, 1.0f))
                    : 1.0f;
                const float pitchW = (guardNow ? 0.20f : crouched ? 0.44f : 0.34f) * windFade;
                if (pitchW > 1e-3f)
                {
                    const JPH::Quat pitchTurn = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -lookPitch * pitchW);
                    localHand = pitchTurn * localHand
                        + JPH::Vec3(0.0f, 0.0f, -lookPitch * (guardNow ? 2.5f : crouched ? 6.0f : 4.2f) * windFade);
                    localPole = (pitchTurn * localPole).NormalizedOr(localPole);
                }
            }
            else if (player && (h.mStage == RagdollCore::FistHandStage::Cut
                                   || h.mStage == RagdollCore::FistHandStage::Hold)
                && rawLookPitch > (crouched ? 0.12f : 0.25f))
            {
                // Tilt active punch trajectory & elbow pole smoothly downward when aiming down
                // (deeper when crouched so ground-and-pound punches drive straight onto the floor!).
                const float downStart = crouched ? 0.08f : 0.15f;
                const float downCap = crouched ? 1.22f : 0.95f;
                const float downPitch = std::clamp(rawLookPitch - downStart, 0.0f, downCap);
                const float cutBlend = h.mStage == RagdollCore::FistHandStage::Hold
                    ? 1.0f
                    : std::clamp(h.mStageProgress / 0.35f, 0.0f, 1.0f);
                const float tiltShare = crouched ? 0.90f : 0.78f;
                const float zDropScale = crouched ? 11.5f : 8.0f;
                const JPH::Quat downTurn
                    = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -downPitch * tiltShare * cutBlend);
                localHand = downTurn * localHand
                    + JPH::Vec3(0.0f, 0.0f, -downPitch * zDropScale * cutBlend);
                localPole = (downTurn * localPole).NormalizedOr(localPole);
            }

            JPH::RVec3 targetWorld = centre + JPH::RVec3(toWorld(localHand));
            JPH::Vec3 poleWorld = toWorld(localPole).NormalizedOr(-JPH::Vec3::sAxisZ());

            const bool inActiveDrive = h.mStage == RagdollCore::FistHandStage::Wind
                || h.mStage == RagdollCore::FistHandStage::Cut
                || h.mStage == RagdollCore::FistHandStage::Hold
                || parrySweep;
            const bool inRecoverDrive = !inActiveDrive && h.mStage == RagdollCore::FistHandStage::Recover;

            // Symmetrical target convergence on BOTH hands!
            if (player)
            {
                targetWorld = fistWithinReach(targetWorld, arm);
                const float cutU = h.mStage == RagdollCore::FistHandStage::Cut ? h.mStageProgress
                    : h.mStage == RagdollCore::FistHandStage::Hold            ? 1.0f
                                                                              : -1.0f;
                targetWorld = aimFist(side, targetWorld, cutU, duration);
            }
            else if (mHscFoe && (h.mStage == RagdollCore::FistHandStage::Cut || h.mStage == RagdollCore::FistHandStage::Hold))
            {
                // NPC fists converge cleanly onto their combat foe (head/chin for
                // straights/hooks/uppercuts, solar plexus for body shots), clamped to reach!
                if (const auto sh = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder))
                {
                    const float zBias = h.mKind == RagdollCore::PunchKind::Body ? -4.0f
                        : h.mKind == RagdollCore::PunchKind::Uppercut            ? 10.0f
                                                                                 : 12.0f;
                    const JPH::RVec3 aimAt = *mHscFoe + JPH::RVec3(0.0, 0.0, static_cast<double>(zBias));
                    const JPH::Vec3 toTarget(aimAt - *sh);
                    if (toTarget.LengthSq() > 1.0f)
                    {
                        const float reach = 0.96f * armLengths[side];
                        const JPH::RVec3 foePoint = *sh + JPH::RVec3(toTarget.Normalized() * reach);
                        const float w = h.mStage == RagdollCore::FistHandStage::Hold
                            ? 0.85f
                            : std::clamp(h.mStageProgress / 0.45f, 0.0f, 1.0f) * 0.85f;
                        targetWorld = targetWorld + (foePoint - targetWorld) * static_cast<double>(w);
                    }
                }
                targetWorld = fistWithinReach(targetWorld, arm);
            }
            else
            {
                targetWorld = fistWithinReach(targetWorld, arm);
            }

            // SHOVE-03: a shove's hands follow its path (drawn in to the
            // chest, then both out together; RagdollCore::shovePath), not
            // the planner's straight thrust. OPENMW_RAGDOLL_SHOVE_PATH off:
            // the thrust as before.
            if (shoveNow && mShoveAt && shovePathRuns())
            {
                const auto shoulderNow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
                const auto handNow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
                if (shoulderNow && handNow)
                {
                    const float lateral = (mShield && side == 0) ? 0.0f : (side == 1 ? 9.0f : -9.0f);
                    float pathWeight = 1.0f;
                    if (const auto onPath = shovePathHandTarget(side, *arm, *shoulderNow, *handNow,
                            mShoveAt->first + JPH::RVec3(frame.mRight * lateral), pathWeight))
                    {
                        targetWorld = onPath->mWorldTarget;
                        poleWorld = onPath->mWorldBend;
                    }
                }
            }

            if (!request)
                request.emplace();
            request->mBrace = false;
            request->mWeaponSupport = false;
            request->mReleasing = false;
            request->mRequestedWeight = 1.0f;
            request->mBlendRate = inActiveDrive ? 26.0f : inRecoverDrive ? 22.0f : 14.0f;
            claimArm(*request, ArmOwner::HandControl);
            request->mWorldTarget = targetWorld;
            request->mWorldBend = poleWorld;

            // Symmetric knuckle rotation & boxing wrist pronation on BOTH hands!
            const JPH::Vec3 worldKnuckle = toWorld(h.mKnuckleDir).NormalizedOr(frame.mForward);
            {
                // Vertical fist (thumb up) in guard -> corkscrew pronation on straights
                // & hooks, palm-up supination on uppercuts, outward cant on parry sweeps!
                float rollDeg = 0.0f;
                const float inwardSign = (side == 0) ? 1.0f : -1.0f;
                if (parrySweep)
                {
                    rollDeg = -inwardSign * 42.0f;
                }
                else if (h.mStage == RagdollCore::FistHandStage::Cut
                    || h.mStage == RagdollCore::FistHandStage::Hold)
                {
                    const float cutU = (h.mStage == RagdollCore::FistHandStage::Hold) ? 1.0f : h.mStageProgress;
                    const float ease = cutU * cutU * (3.0f - 2.0f * cutU);
                    if (h.mKind == RagdollCore::PunchKind::Hook)
                        rollDeg = inwardSign * 80.0f * ease;
                    else if (h.mKind == RagdollCore::PunchKind::Uppercut)
                        rollDeg = -inwardSign * 72.0f * ease;
                    else
                        rollDeg = inwardSign * 62.0f * ease; // classic corkscrew snap on jab/cross/body!
                }
                const JPH::Quat rollQ = JPH::Quat::sRotation(worldKnuckle, osg::DegreesToRadians(rollDeg));
                const JPH::Vec3 thumbUp = (rollQ * frame.mUp).NormalizedOr(frame.mUp);
                const RagdollCore::WeaponStrikeAxes axes{
                    side == 0 ? own.mLeftBladeAxis : own.mBladeAxis,
                    side == 0 ? own.mLeftEdgeAxis : own.mEdgeAxis
                };
                const JPH::Quat knuckleRot
                    = RagdollCore::alignedStrikeHandRotation(axes, worldKnuckle, thumbUp)
                          .value_or(JPH::Quat::sIdentity());
                request->mHandRotation = mRagdoll->getModelRotation(knuckleRot);
                request->mHandAimOffset = JPH::Vec3::sZero();
                mFistWorldRot[side] = knuckleRot;
                if (side == 1)
                {
                    mHscGrip = targetWorld;
                    mHscWorldRotation = knuckleRot;
                    mHscBlade = worldKnuckle;
                }
            }

            mFistWorldTarget[side] = targetWorld;
            mFistDriveActive[side] = inActiveDrive;
            mFistRecoverActive[side] = inRecoverDrive;

            if (side == 1)
                routeArmFromBehind(*request, duration);

            // Three-tier bare-fist arm motors:
            //   - Active punch / parry sweep: 30 Hz, damping 1.12, torque 24x
            //   - Post-punch retract (Recover): brisk 22 Hz, damping 1.20, torque 14x
            //     so fists whip straight back to guard without coasting!
            //   - Calm idle / moving guard: overdamped 13.5 Hz, damping 1.35, torque 6x
            //     to prevent dual-spring ringing during movement & turning.
            {
                auto punchProfile = profile;
                punchProfile.mSpringFrequency = inActiveDrive ? (30.0f * prof.mDriveScale)
                    : inRecoverDrive                          ? (22.0f * prof.mDriveScale)
                                                              : 13.5f;
                punchProfile.mSpringDamping = inActiveDrive ? 1.12f : inRecoverDrive ? 1.20f : 1.35f;
                punchProfile.mMotorTorqueScale = std::max(
                    punchProfile.mMotorTorqueScale, inActiveDrive ? 24.0f : inRecoverDrive ? 14.0f : 6.0f);
                requestArmMotors(rigProfile, *arm, punchProfile, true, inActiveDrive || inRecoverDrive);
            }
        }

        mSwingMotorsActive = true;
        mHscPreview.clear();
        mHscMark.reset();
        // Full weapon-parity Aim Wheel 3D trajectory preview & hit/graze/miss diamond mark!
        if (player && !guardNow && !shoveNow)
        {
            const auto& lines = RagdollCore::fistLines();
            const RagdollCore::AttackLine* previewLine = nullptr;
            RagdollCore::FistHand previewHand = RagdollCore::FistHand::Right;
            RagdollCore::PunchKind previewKind = RagdollCore::PunchKind::Straight;
            bool showPreview = false;

            if (playerSteered && playerSteered->mWheelActive && playerSteered->mWheelDraw >= 0.14f)
            {
                previewHand = playerSteered->mWheelHand;
                previewKind = playerSteered->mWheelKind;
                previewLine = &lines[std::min(playerSteered->mWheelLine, lines.size() - 1)];
                showPreview = true;
            }
            else
            {
                for (std::size_t s = 0; s < 2; ++s)
                {
                    const auto& hs = mFistOut.mHands[s];
                    if (hs.mStage == RagdollCore::FistHandStage::Cut || hs.mStage == RagdollCore::FistHandStage::Hold)
                    {
                        previewHand = (s == 0) ? RagdollCore::FistHand::Left : RagdollCore::FistHand::Right;
                        previewKind = hs.mKind;
                        previewLine = hs.mIsJab ? &RagdollCore::fistJabLine()
                                                : &lines[std::min(hs.mLineIndex, lines.size() - 1)];
                        showPreview = true;
                        break;
                    }
                }
            }

            if (showPreview && previewLine)
            {
                const std::size_t pSide = (previewHand == RagdollCore::FistHand::Left) ? 0u : 1u;
                const auto& pArm = (pSide == 0) ? mLeftArm : mRightArm;
                const float through = RagdollCore::fistThroughShare(previewKind, fistThrough());
                const RagdollCore::PunchTiming sampleTiming{ 0.01f, 1.0f, 0.01f, 0.0f, 0.0f };
                constexpr int kSamples = 12;
                mHscPreview.reserve(kSamples);

                const auto shoulderPos
                    = pArm ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, pArm->mShoulder) : std::nullopt;
                const float reachMax = k2FistTrue()[0] * armLengths[pSide];
                const bool canRayAim = fistsTrue() && shoulderPos && mSwingAimRayOrigin
                    && mSwingAimRayDirection.LengthSq() > 1e-6f;

                float bestGap = 1.0e9f;
                JPH::RVec3 bestPoint = centre;
                bool hitFound = false;
                JPH::RVec3 firstHitPoint = centre;
                constexpr float foeRadius = 18.5f;

                for (int i = 0; i < kSamples; ++i)
                {
                    const float u = static_cast<float>(i) / static_cast<float>(kSamples - 1);
                    const RagdollCore::FistPunchPose sp = RagdollCore::fistLinePunchPose(
                        *previewLine, previewHand, sampleTiming, 0.01f + u, nullptr, through);
                    JPH::RVec3 wp = centre + JPH::RVec3(toWorld(sp.mHand));
                    if (pArm)
                        wp = fistWithinReach(wp, pArm);
                    if (canRayAim)
                    {
                        const float aimU = std::clamp(u / 0.35f, 0.0f, 1.0f);
                        const float w = aimU * aimU * (3.0f - 2.0f * aimU);
                        const JPH::Vec3 aimed = RagdollCore::aimFistTarget(JPH::Vec3(wp - *shoulderPos),
                            JPH::Vec3(*mSwingAimRayOrigin - *shoulderPos), mSwingAimRayDirection, reachMax, w);
                        wp = *shoulderPos + JPH::RVec3(aimed);
                    }
                    // Extend point slightly forward to the knuckle face (+8 u).
                    const JPH::Vec3 fwdDir = canRayAim ? mSwingAimRayDirection.Normalized() : frame.mForward;
                    const JPH::RVec3 knucklePt = wp + JPH::RVec3(fwdDir * 8.0f);
                    mHscPreview.push_back(knucklePt);

                    if (mHscFoe && u >= 0.25f)
                    {
                        // Test knuckle arc against the opponent's torso/head vertical segment.
                        const JPH::RVec3 foeLo = *mHscFoe + JPH::RVec3(0.0, 0.0, -10.0);
                        const JPH::RVec3 foeHi = *mHscFoe + JPH::RVec3(0.0, 0.0, 26.0);
                        const double zClamped = std::clamp(knucklePt.GetZ(), foeLo.GetZ(), foeHi.GetZ());
                        const JPH::RVec3 segPt(mHscFoe->GetX(), mHscFoe->GetY(), zClamped);
                        const float gap = static_cast<float>((knucklePt - segPt).Length()) - foeRadius;
                        if (gap <= 0.0f && !hitFound)
                        {
                            hitFound = true;
                            firstHitPoint = knucklePt;
                        }
                        if (gap < bestGap)
                        {
                            bestGap = gap;
                            bestPoint = knucklePt;
                        }
                    }
                }

                if (mHscFoe && bestGap < 1.0e8f)
                {
                    mHscMark = hitFound ? firstHitPoint : bestPoint;
                    mHscMarkHit = hitFound;
                    mHscMarkGap = bestGap;
                }
            }
        }

        // Anatomical trunk rotation + safe knee-bend stoop when aiming down or
        // punching a downed enemy (drops knees/hips up to 85% low stance with a
        // gentle <=16 deg trunk bow so torso stays far above the topple cutoff!).
        float npcTrunkScale = 1.0f;
        if (!player)
            npcTrunkScale = std::clamp(0.45f + (h2hSkill / 100.0f) * 0.35f, 0.45f, 0.80f);
        mHscTwist = mFistOut.mTrunkTwistRadians * npcTrunkScale;
        mHscTwistLead = mFistOut.mTrunkTwistRadians * npcTrunkScale;
        {
            const float lookPitch = player ? getPtr().getRefData().getPosition().rot[0] : 0.0f;
            const bool foeDown = hscFoeDowned();
            float lowWant = 0.0f;
            if (player && !guardNow)
            {
                const float pitchT = std::clamp((lookPitch - (crouched ? 0.18f : 0.30f)) / 0.65f, 0.0f, 1.0f);
                lowWant = pitchT * pitchT * (3.0f - 2.0f * pitchT);
                if (foeDown && lookPitch > 0.10f)
                    lowWant = std::max(lowWant, crouched ? 0.95f : 0.75f);
            }
            else if (!player && foeDown && mFistOut.mAnyAttacking)
            {
                lowWant = 0.80f;
            }
            const float maxLow = crouched ? 0.95f : 0.85f;
            lowWant = std::clamp(lowWant, 0.0f, maxLow);
            mHscLowWant = lowWant;
            const float lowRate = (lowWant > mHscLow ? 5.0f : 3.0f) * duration;
            mHscLow = std::clamp(mHscLow + std::clamp(lowWant - mHscLow, -lowRate, lowRate), 0.0f, maxLow);
        }
        // Grounded forward crouch lean when sneaking (fade base bow out while
        // sneak-walking so walk_stealth's hunch does not stack past 40 deg;
        // stationary crouched ground-and-pound still bows cleanly up to ~26 deg!).
        const float moveSpeed = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
        const float crouchMoveFade = 1.0f - std::clamp((moveSpeed - 25.0f) / 60.0f, 0.0f, 1.0f);
        mHscLean = crouched ? -(0.18f * crouchMoveFade + 0.27f * mHscLow) : (-mHscLow * 0.28f);
        mHscRoll = 0.0f;
        mThrustDrive = mThrustDriveWant = 0.0f;
        mHscAssistTwist = mHscAssistLean = mHscAssistRoll = 0.0f;

        // Publish compatible stage & strike state mirrors for telemetry/HUD/AI.
        const auto lStage = mFistOut.mHands[0].mStage;
        const auto rStage = mFistOut.mHands[1].mStage;
        const bool anyCut = lStage == RagdollCore::FistHandStage::Cut || rStage == RagdollCore::FistHandStage::Cut
            || lStage == RagdollCore::FistHandStage::Hold || rStage == RagdollCore::FistHandStage::Hold;
        const bool anyWind = lStage == RagdollCore::FistHandStage::Wind || rStage == RagdollCore::FistHandStage::Wind
            || (playerSteered && playerSteered->mWheelActive);
        const bool anyRec = lStage == RagdollCore::FistHandStage::Recover || rStage == RagdollCore::FistHandStage::Recover;
        mAttackStage = anyCut ? AttackStage::Cut
            : anyWind         ? AttackStage::Wind
            : anyRec          ? AttackStage::Recover
                              : AttackStage::Guard;
        mSwing.mSwinging = mFistOut.mAnyAttacking;
        mSwing.mHeld = held;
        mSwingArmIsRight = (rStage == RagdollCore::FistHandStage::Cut || rStage == RagdollCore::FistHandStage::Hold
            || rStage == RagdollCore::FistHandStage::Wind);
        mHscFistStrike = mFistOut.mHands[0].mStriking || mFistOut.mHands[1].mStriking;
        if (mHscFistStrike && player)
            mPlayerStrikeActive = true;
        mPlayerAttackType = "thrust";
        return true;
    }


        auto PassiveRagdollEntry::stepK2Wheel(float duration, const RagdollCore::WeaponSwingProfile& profile,
        const RagdollCore::RagdollProfile& rigProfile, bool held, JPH::RVec3Arg centre, const TipFrame& frame,
        float armLength) -> bool
    {
        const bool player = getPtr() == MWMechanics::getPlayer();
        mFistCentre = centre;
        mFistRight = frame.mRight;
        mFistForward = frame.mForward;
        mFistUp = frame.mUp;
        const auto toBody = [&](JPH::Vec3Arg v) {
            return JPH::Vec3(v.Dot(frame.mRight), v.Dot(frame.mForward), v.Dot(frame.mUp));
        };
        const auto toWorld = [&](JPH::Vec3Arg v) {
            return frame.mRight * v.GetX() + frame.mForward * v.GetY() + frame.mUp * v.GetZ();
        };
        const JPH::Quat bodyToWorld = JPH::Mat44(JPH::Vec4(frame.mRight, 0.0f), JPH::Vec4(frame.mForward, 0.0f),
            JPH::Vec4(frame.mUp, 0.0f), JPH::Vec4(0.0f, 0.0f, 0.0f, 1.0f))
                                          .GetQuaternion()
                                          .Normalized();
        const float dragRight = mSwingInput.mAimRight * 256.0f, dragUp = mSwingInput.mAimUp * 256.0f;
        mSwingInput.mAimRight = mSwingInput.mAimUp = 0.0f;
        const auto handNow = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
        const auto handTurn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mRightArm->mHand);
        if (handNow)
        {
            const JPH::Vec3 body = toBody(JPH::Vec3(*handNow - centre));
            if (mMeasuredHandBody && duration > 0.0f)
                mMeasuredHandVelocity += ((body - *mMeasuredHandBody) / duration - mMeasuredHandVelocity)
                    * std::min(1.0f, duration / 0.05f);
            mMeasuredHandBody = body;
        }
        mNativeStrikePressLatch = false;
        const bool weaponClickTap = mWeaponClickTapLatch;
        mWeaponClickTapLatch = false;
        mRiposteGranted = std::max(0.0f, mRiposteGranted - duration);
        const bool attackIdle = mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle;
        const bool nativeStarted = mHscAttackIdle && !attackIdle;
        mHscAttackIdle = attackIdle;

        // What swings.
        static const auto spearThrustSetting_tuned = RagdollCore::tuned<int>(
            [] { return static_cast<int>(weaponDriveSetting("OPENMW_RAGDOLL_HSC_SPEAR_THRUST", 2.0f)); });
        const int spearThrustSetting = spearThrustSetting_tuned.get();
        const HscStriker& own = hscStriker();
        const bool spear = own.mWideSpearGrip;
        const bool staff = spear && mWeapon && mWeapon->mAttached
            && mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt;
        RagdollCore::WheelStriker striker;
        // K2_SPEAR_SWEEP (settled, was a switch): the player's spear's own sweep.
        // K2_SPEAR_SWEEP, K2_SPEAR_THRUST, K2_HAFT_NPC, K2_HAFT_LINES,
        // K2_HAFT_CHOP, K2_HAFT_THRUST and K2_HAFT_GUARD, settled: the
        // player's spear sweeps and thrusts on its own lines; every long
        // haft (a spear, a staff held wide) swings on the haft's lines and
        // guards with it, and a spear's chop and thrust are its own.
        const bool spearSweep = spear && player;
        const bool spearThrust = spear && !staff && player;
        const bool haftSwings = !own.mFist && !halfSwordGrip() && (spear || own.mWideStaffGrip);
        const bool oneHandAxeOrBlunt = !own.mFist && !own.mTwoHanded && mWeapon && mWeapon->mAttached
            && (mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Axe
                || mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt);
        const bool heavyAxeSwings
            = !own.mFist && !halfSwordGrip() && (own.mHeavyAxeOrHammer || oneHandAxeOrBlunt);
        const bool greatswordSwings
            = !own.mFist && !halfSwordGrip() && own.mTwoHanded && !haftSwings && !heavyAxeSwings;
        striker.mLines = own.mFist ? &RagdollCore::fistLines()
            : haftSwings ? &RagdollCore::haftLines(spear, spear, true)
            : heavyAxeSwings ? &RagdollCore::heavyAxeLines()
            : greatswordSwings ? &RagdollCore::greatswordLines()
            : spearSweep ? &RagdollCore::spearLines()
                         : &RagdollCore::weaponLines();
        striker.mPointThrust = spearThrust;
        striker.mPointGuard = spear && !staff && player && k2PointAim()[0] > 0.0f && !halfSwordGrip();
        const auto shape = RagdollCore::weaponShapeProfile(own.mRecordId);
        striker.mAxes = { own.mBladeAxis, shape ? shape->mEdgeAxis : own.mEdgeAxis };
        striker.mBladeAxis = own.mBladeAxis;
        striker.mTip = own.mTip;
        const bool axeWound = mWeapon && mWeapon->mAttached
            && mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Axe;
        striker.mStrikeStart = shape ? shape->mStrikeStart
            : own.mHeavyAxeOrHammer  ? 0.58f
            : axeWound               ? 0.55f
                                     : 0.0f;
        striker.mWeight = own.mWeight;
        striker.mTwoHanded = own.mTwoHanded;
        striker.mWideSpearGrip = spear || own.mWideStaffGrip;
        const bool supportWanted = !own.mFist && mWeapon && mWeapon->mAttached && mLeftArm
            && (own.mTwoHanded || halfSwordGrip() || mMurder.has_value());
        if (supportWanted)
        {
            if (mSupportGrip && mSupportGrip->attached() && mSupportGripFrame)
            {
                striker.mSupportFromHand = mWeapon->mCenterFromHand
                    + mMurderTurn * (mSupportGripFrame->mOffset * mSupportGripFrame->mScale);
            }
            else if (halfSwordGrip() || mMurder.has_value())
            {
                const JPH::Vec3 hsOffset = weaponPointAlongBlade(
                    (mMurder ? gripMurderSettings()[2] : gripHalfSettings()[1]) * normalTipDistance());
                striker.mSupportFromHand
                    = mWeapon->mCenterFromHand + mMurderTurn * (hsOffset * mExperimentalUniformScale);
            }
            else if (mSupportReadyRelation && mSupportReadyRelation->mRecordId == mWeapon->mRecordId)
            {
                striker.mSupportFromHand = mWeapon->mCenterFromHand
                    + mMurderTurn * (mSupportReadyRelation->mOffset * mExperimentalUniformScale);
            }
            else if (mSupportGripReadySample && mWeapon->mWeaponBody < mMotorTargetPose.mBodyTransforms.size()
                && mLeftArm->mHand < mMotorTargetPose.mBodyTransforms.size())
            {
                const auto& ref = mMotorTargetPose.mBodyTransforms[mWeapon->mWeaponBody];
                const auto& lHand = mMotorTargetPose.mBodyTransforms[mLeftArm->mHand];
                const JPH::Vec3 readyOffset = ref.mRotation.Conjugated() * (lHand.mTranslation - ref.mTranslation);
                striker.mSupportFromHand
                    = mWeapon->mCenterFromHand + mMurderTurn * (readyOffset * mExperimentalUniformScale);
            }
            else
            {
                const float fallbackSpacing
                    = (own.mWideSpearGrip || own.mWideStaffGrip) ? 22.0f : (own.mHeavyAxeOrHammer ? 17.5f : 14.5f);
                striker.mSupportFromHand = -own.mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY()) * fallbackSpacing;
            }
        }
        striker.mShort = shortStriker();
        striker.mSpearThrusts
            = (spear && !staff && (spearThrustSetting == 1 || (spearThrustSetting >= 2 && !player))) || halfSwordGrip();
        striker.mSpearSwings = spear && !staff && spearThrustSetting >= 2 && player;

        RagdollCore::WheelActor actor;
        actor.mPlayer = player;
        {
            const auto& pointAim = k2PointAim();
            const auto& pointPose = k2PointPose();
            actor.mPointCone = osg::DegreesToRadians(pointAim[0]);
            actor.mPointCounts = pointAim[1];
            actor.mPointFlick = pointAim[2];
            actor.mPointHand = JPH::Vec3(pointPose[0], pointPose[1], pointPose[2]);
            actor.mPointTwist = osg::DegreesToRadians(std::clamp(pointPose[3], -60.0f, 60.0f));
            actor.mPointDraw = std::clamp(pointPose[4], 0.0f, 20.0f);
            actor.mPointReach = std::clamp(pointPose[5], 0.0f, 40.0f);
            actor.mPointGrip = std::clamp(pointPose[6], 0.0f, 60.0f);
        }
        static const auto assumedSkill_tuned
            = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_SKILL", -1.0f); });
        const float rawSkill = assumedSkill_tuned.get() >= 0.0f ? assumedSkill_tuned.get() : mSwingStats.mSkill;
        // Honor true Morrowind weapon skill and fatigue for recovery &
        // chaining while keeping actual swing speed crisp and responsive.
        actor.mSkill = rawSkill;
        actor.mControl = player ? std::max(mSwingStats.mControl, 0.65f) : mSwingStats.mControl;
        actor.mFatigue = mSwingStats.mFatigue;
        actor.mResponse = k2WeaponResponse(player)
            * (player ? (striker.mTwoHanded ? 1.32f : 1.16f) : 1.0f)
            * (staff ? 1.14f : 1.0f);
        actor.mSerial = mSerial;
        // K2_SIDE_TURN, settled (was a switch, "1").
        static constexpr float sideTurnSettled = 1.0f;
        actor.mSideTurn = sideTurnSettled;
        // K2_HIP_TURN, settled (was a switch, "0.5").
        static constexpr float hipShareSettled = 0.5f;
        actor.mHipShare = hipShareSettled;
        // K2_CUT_LEAD, settled (was a switch, "0.1").
        static constexpr float cutLeadSettled = 0.1f;
        actor.mCutLead = cutLeadSettled;
        // K2_CUT_HIP_CAP, settled (was a switch, "0.6").
        static constexpr float cutHipCapSettled = 0.6f;
        actor.mCutHipCap = cutHipCapSettled;
        // "share, elbow units/s" (the switch registry).
        // K2_CUT_REACH, settled (was a switch, "0.8,1000").
        static constexpr std::array<float, 2> cutReachSettled{ 0.8f, 1000.0f };
        actor.mCutReach = cutReachSettled[0];
        // K2_GUARD_THREAT, settled (was a switch, "1").
        static constexpr bool guardThreatSettled = true;
        actor.mThreatZone = guardThreatSettled;
        actor.mParrySteer = player ? parrySteerSetting() : 0.0f;
        // K2_HELD_RECOVER, settled (was a switch, "1").
        static constexpr bool heldRecoverSettled = true;
        actor.mHeldRecover = heldRecoverSettled;
        // K2_ARM_LEASH "free,full,floor,wind-ups": the player's swing route waits for the arm.
        static const auto armLeash_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 0.0f, 0.0f, 0.25f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_ARM_LEASH"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            return value;
        });
        // K2_CLICK_LEASH "free,full,floor,lead": the same for a click's swing.
        static const auto clickLeash_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 0.0f, 0.0f, 0.25f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_CLICK_LEASH"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            return value;
        });
        // K2_SWING_FLOW "place, straight, lead": a cut's hand-over to the next, and its route's lead.
        static const auto swingFlow_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 0.0f, 0.0f, 0.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_SWING_FLOW"))
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            return value;
        });
        // K2_SWING_WIDE: the hand's path through a swing, wider.
        static const auto swingWide_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_SWING_WIDE");
            const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
            return std::isfinite(value) ? std::clamp(value, 0.0f, 3.0f) : 0.0f;
        });
        if (player)
        {
            const auto& armLeash = armLeash_tuned.get();
            actor.mArmLeashFree = armLeash[0];
            actor.mArmLeashFull = armLeash[1];
            actor.mArmLeashFloor = armLeash[2];
            actor.mArmLeashWind = std::isfinite(armLeash[3]) ? std::clamp(static_cast<int>(armLeash[3]), 0, 2) : 0;
            const auto& clickLeash = clickLeash_tuned.get();
            actor.mClickLeashFree = clickLeash[0];
            actor.mClickLeashFull = clickLeash[1];
            actor.mClickLeashFloor = clickLeash[2];
            actor.mClickLeashLead = std::isfinite(clickLeash[3]) ? std::clamp(clickLeash[3], 0.0f, 170.0f) : 0.0f;
            const auto& swingFlow = swingFlow_tuned.get();
            actor.mArmLeashLead = std::isfinite(swingFlow[2]) ? std::clamp(swingFlow[2], 0.0f, 170.0f) : 0.0f;
            actor.mRunOnPlace = std::isfinite(swingFlow[0]) ? std::clamp(swingFlow[0], 0.0f, 1.0f) : 0.0f;
            actor.mChainStraight = swingFlow[1] > 0.5f;
            actor.mSwingWide = swingWide_tuned.get();
        }
        // K2_TWO_HAND_REACH, settled (was a switch, "0.8").
        static constexpr float twoHandReachSettled = 0.8f;
        actor.mTwoHandReach = twoHandReachSettled;
        // K2_NPC_COMBO, settled (was a switch, "0.6,0.4").
        // Weak fighters (level <= 5 or low skill) throw single blows; middle
        // fighters mostly throw singles with occasional 2-hit chains; strong
        // fighters throw crisp 2-hit bursts; apex masters (30..50) chain 2-3 hits.
        static constexpr std::array<float, 2> npcComboSettled{ 0.6f, 0.4f };
        const float rankCombo = player ? 0.0f : aiThreatRank();
        const float weakCombo = player ? 0.0f : aiWeakFactor();
        const float apexCombo = player ? 0.0f : aiThreatApex();
        if (RagdollCore::aiThreatEnabled() && !player)
        {
            actor.mComboSecond
                = std::clamp((0.25f + 0.30f * rankCombo + 0.30f * apexCombo) * (1.0f - weakCombo), 0.0f, 0.85f);
            actor.mComboThird
                = std::clamp((0.20f * rankCombo + 0.45f * apexCombo) * (1.0f - weakCombo), 0.0f, 0.65f);
        }
        else
        {
            actor.mComboSecond = npcComboSettled[0];
            actor.mComboThird = npcComboSettled[1];
        }
        if (!player)
            actor.mComboMaxFollowUps = mNpcFlurryCooldown > 0.0f ? 0 : std::max(0, 3 - mNpcFlurryBlows);
        // The release's wheel experiments (registry): K2_FLICK_CHAIN,
        // K2_MOMENTUM_WIND, K2_DAGGER_THRUST, K2_FISTS.
        // K2_FLICK_CHAIN "1", K2_MOMENTUM_WIND "0.6", K2_DAGGER_THRUST "1"
        // and K2_FISTS "1", settled (were switches).
        actor.mFlickChain = true;
        actor.mMomentumWind = 0.6f;
        actor.mDaggerThrust = true;
        // K2_THRUST_KEEP (settled, was a switch): radians.
        // K2_THRUST_KEEP, settled (was a switch, "1.05").
        static constexpr float thrustKeepSettled = 1.05f;
        actor.mThrustKeep = thrustKeepSettled;
        // K2_SPEAR_THRUST_PACE (settled, was a switch): wind-up, cut, return s.
        // K2_SPEAR_THRUST_PACE, settled (was a switch, "0.1,0.14,0.3").
        static constexpr std::array<float, 3> spearThrustSettled{ 0.1f, 0.14f, 0.3f };
        actor.mSpearThrustWind = spearThrustSettled[0];
        actor.mSpearThrustCut = spearThrustSettled[1];
        actor.mSpearThrustReturn = spearThrustSettled[2];
        // K2_AIM_PREVIEW (settled, was a switch): foe radius.
        // K2_AIM_PREVIEW, settled (was a switch, "16").
        static constexpr float aimPreviewSettled = 16.0f;
        actor.mPreviewFoeRadius = aimPreviewSettled;
        // K2_WINDUP_RADIUS (settled, was a switch): the player's stance circle.
        // K2_WINDUP_RADIUS, settled (was a switch, "450").
        static constexpr float windupRadiusSettled = 450.0f;
        actor.mStanceRadius = player ? windupRadiusSettled : 0.0f;
        // K2_REVERSE_CUT (registry, tunable): "speed,share,degrees", live via tuned().
        static const auto reverseCut_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 700.0f, 0.28f, 42.0f };
            RagdollCore::tuningList("OPENMW_RAGDOLL_K2_REVERSE_CUT", value);
            value[0] = std::isfinite(value[0]) ? std::clamp(value[0], 0.0f, 10000.0f) : 700.0f;
            value[1] = std::isfinite(value[1]) ? std::clamp(value[1], 0.0f, 1.0f) : 0.28f;
            value[2] = std::isfinite(value[2]) ? std::clamp(value[2], 0.0f, 89.0f) : 42.0f;
            return value;
        });
        if (player)
        {
            const auto& reverseCut = reverseCut_tuned.get();
            actor.mReverseCutSpeed = reverseCut[0];
            actor.mReverseCutShare = reverseCut[1];
            actor.mReverseCutDegrees = reverseCut[2];
        }
        actor.mClickCommitCut = player ? 0.78f : 0.0f;
        actor.mExplicitClickTap = player;

        static const auto zones_tuned = RagdollCore::tuned<bool>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_GUARD_ZONES", 0.0f) > 0.0f; });
        static const auto riposteWindow_tuned = RagdollCore::tuned<float>([] {
            std::array<float, 4> value{ 0.0f, 0.0f, 0.0f, 1.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_RIPOSTE"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            return value[0];
        });
        RagdollCore::WheelInput input;
        input.mDt = duration;
        input.mHeld = held;
        input.mDragRight = dragRight;
        input.mDragUp = dragUp;
        input.mBlocking = hscBlocks() && mGuardActive && !mShield;
        // (SHOVE-03: on the shove's path the weapon hand thrusts with the
        // strike, not through the wind-up.)
        input.mShove = mShoveArms > 0.0f && !shovePathWindingUp();
        if (input.mShove && mMeasuredHandBody && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
            Log(Debug::Info) << "RAGDOLL_K2_SHOVE_ARMS wheel actor=" << getPtr().getCellRef().getRefId() << " left="
                             << mShoveArms << " hand_fwd=" << mMeasuredHandBody->GetY() << " target_fwd="
                             << (mRightArmTarget ? toBody(JPH::Vec3(mRightArmTarget->mWorldTarget - centre)).GetY() : -1.0f)
                             << " left_owner=" << armOwnerName(mArmOwner[0]) << " left_brace="
                             << (mLeftArmTarget ? mLeftArmTarget->mBrace : false) << " at=" << mShoveAt.has_value();
        input.mCrouched = getPtr().getClass().getCreatureStats(getPtr()).getStance(
            MWMechanics::CreatureStats::Stance_Sneak);
        if (zones_tuned.get())
            input.mGuardZone = static_cast<RagdollCore::WheelGuardZone>(static_cast<int>(guardZone()));
        if (mGuardThreat)
            input.mThreat = toBody(JPH::Vec3(*mGuardThreat - centre));
        if (mGuardStrike)
        {
            input.mThreatStrike = toBody(JPH::Vec3(*mGuardStrike - centre));
            input.mThreatVelocity = toBody(mGuardStrikeVelocity);
            if (input.mBlocking && mMeasuredHandBody && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
            {
                static unsigned steerRows = 0;
                if ((++steerRows % 6) == 1)
                    Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_PARRY_STEER strike="
                                     << input.mThreatStrike->GetX() << "," << input.mThreatStrike->GetY() << ","
                                     << input.mThreatStrike->GetZ() << " velocity=" << input.mThreatVelocity.GetX()
                                     << "," << input.mThreatVelocity.GetY() << "," << input.mThreatVelocity.GetZ()
                                     << " hand=" << mMeasuredHandBody->GetX() << "," << mMeasuredHandBody->GetY() << ","
                                     << mMeasuredHandBody->GetZ();
            }
        }
        // An NPC's block and the blade it answers (HSC_TRACE; K2_GUARD_THREAT).
        if (!player && input.mBlocking && input.mThreat && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            static unsigned guardRows = 0;
            if ((++guardRows % 6) == 1)
                Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_GUARD actor=\""
                                 << getPtr().getCellRef().getRefId() << "\" threat=" << input.mThreat->GetX() << ","
                                 << input.mThreat->GetY() << "," << input.mThreat->GetZ();
        }
        input.mNativeStarted = nativeStarted;
        const bool tapArmBusy = mReactionV2Step.mWeaponArmBusy && !mHscWasHeld && mFightThroughGranted <= 0.0f;
        input.mClickTap = player && weaponClickTap && mClashLockout <= 0.0f && !tapArmBusy;
        input.mArmTrapped = hscArmTrapped();
        input.mHandVelocity = mMeasuredHandVelocity;
        input.mArmLength = armLength;
        if (const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder))
            input.mShoulder = toBody(JPH::Vec3(*shoulder - centre));
        float supportArmLength = armLength;
        if (mLeftArm)
        {
            if (const auto leftShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder))
                input.mSupportShoulder = toBody(JPH::Vec3(*leftShoulder - centre));
            const auto leftGeom
                = mRagdoll->getHingeLegGeometry(mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand);
            const auto leftRange = leftGeom ? RagdollCore::hingeChainReachRange(*leftGeom) : std::nullopt;
            const float leftSpan = leftRange ? leftRange->second
                : leftGeom ? leftGeom->mUpperOffset.Length() + leftGeom->mLowerOffset.Length() : 0.0f;
            if (const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX()); unit && leftSpan > 0.0f)
                supportArmLength = leftSpan * unit->Length();
        }
        input.mSupportArmLength = supportArmLength;
        input.mSinceParryWon = mRollCounterWindow > 0.0f ? std::min(mAiSinceParryWon, 0.05f) : mAiSinceParryWon;
        input.mNpcRiposteReady = !player
            && ((riposteWindow_tuned.get() > 0.0f && mAiSinceParryWon < riposteWindow_tuned.get()
                    && mRiposteGranted > 0.0f)
                || mRollCounterWindow > 0.0f);
        input.mChestFromWorld = bodyToWorld.Conjugated();
        input.mHand = mMeasuredHandBody;
        if (handNow && handTurn)
        {
            const JPH::RVec3 physicalTip = *handNow + JPH::RVec3(*handTurn * own.mBladeAxis * own.mTip);
            const float gap = static_cast<float>((physicalTip - mHscTip).Length());
            if (std::isfinite(gap))
                input.mTipGap = gap;
            input.mPoint = toBody(JPH::Vec3(physicalTip - centre));
        }
        input.mSwingSpeed = mSwing.mVelocity.Length();
        input.mBodyVelocity = mSituationVelocity; // K2_MOMENTUM_WIND

        static const auto aimPoint_tuned = RagdollCore::tuned<bool>(
            [] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_AIM_POINT", 0.0f) > 0.0f; });
        RagdollCore::WheelAimInput aim;
        aim.mLookPitch = getPtr().getRefData().getPosition().rot[0];
        aim.mPlayer = player;
        aim.mFirstPerson = player && MWBase::Environment::get().getWorld()->isFirstPerson();
        if (aimPoint_tuned.get() && player && mSwingAimRayOrigin)
        {
            aim.mRayOrigin = toBody(JPH::Vec3(*mSwingAimRayOrigin - centre));
            aim.mRayDirection = toBody(mSwingAimRayDirection);
        }
        if (mHscFoe)
            aim.mFoe = toBody(JPH::Vec3(*mHscFoe - centre));
        aim.mFoeDowned = hscFoeDowned();
        aim.mCrouched = input.mCrouched;
        aim.mArmLength = armLength;
        if (striker.mPointThrust)
            aim.mPointReach = 0.9f * armLength + striker.mTip + 20.0f;

        mFistHudActive = false;
        mFistHudCharge = { -1.0f, -1.0f };
        mFistHudDrag = false;
        mFistHudDraw.reset();
        mFistAimBlend = { 0.0f, 0.0f };
        if (mPalmParry.phase() != RagdollCore::PalmPhase::Down)
            mPalmParry.step({}, {});

        RagdollCore::WheelHooks hooks;
        hooks.mClickLine = [&] {
            return wheelClickLine(centre, frame, nativeStarted, striker.mSpearThrusts, striker.mSpearSwings);
        };

        RagdollCore::WheelEvents events;
        RagdollCore::ChamberPose pose = mWheel.step(input, striker, actor, hooks, &aim, events);
        if (player && events.mClick && !held)
        {
            mSwing = {};
            ++mSwingIdentity;
            mContactDamage.reset();
            mHscPressTravel = mHscTravel;
            mHscCut = -1.0f;
            mHscCutReach.reset();
            if (connectSettings().mWindCloses)
                mHscSinceCut = 1e9f;
        }
        // Short 1H weapons (maces, clubs, war axes, short blades; tip < 44 u)
        // need fuller shoulder/arm extension through the cut so they cross the
        // ~65 u capsule-to-capsule gap where 1st-person perspective shows contact.
        if (!own.mFist && !own.mTwoHanded && own.mTip > 1.0f && own.mTip < 44.0f
            && mWheel.stage() == RagdollCore::WheelStage::Cut)
        {
            const float cutBell = std::sin(std::clamp(mWheel.cut(), 0.0f, 1.0f) * osg::PIf);
            const float extraReach = std::clamp((45.0f - own.mTip) * 0.95f, 4.5f, 15.0f) * cutBell;
            if (player && mWheel.aim().mElevation < -0.25f)
                pose.mHand += mWheel.aim().mDirection * extraReach;
            else
                pose.mHand += JPH::Vec3(0.0f, extraReach, 0.0f);
        }
        // Keep 1st-person 1H axe/mace chambers visibly framed inside the right
        // viewport instead of pulling off-screen to the right/rear.
        if (player && oneHandAxeOrBlunt && aim.mFirstPerson && mWheel.stage() == RagdollCore::WheelStage::Wind)
        {
            const float w = std::clamp(mWheel.wind(), 0.0f, 1.0f);
            pose.mHand.SetX(std::min(pose.mHand.GetX(), 15.5f));
            pose.mHand.SetY(std::max(pose.mHand.GetY(), 11.5f - 1.5f * w));
        }
        // The point guard and its thrust (HSC_TRACE; K2_POINT_AIM): the
        // point's offset, the commanded and the physical hand and point
        // (chest-centre frame), the grip's distance from the shoulder.
        if (player && (mWheel.pointing() || mWheel.pointThrusting())
            && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            static unsigned pointRows = 0;
            if ((++pointRows % 3) == 1)
            {
                const JPH::Vec3 point
                    = pose.mHand + (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()) * striker.mTip;
                JPH::Vec3 realPoint = JPH::Vec3::sNaN(), realHand = JPH::Vec3::sNaN();
                if (handNow && handTurn)
                {
                    realHand = toBody(JPH::Vec3(*handNow - centre));
                    realPoint = toBody(JPH::Vec3(*handNow + JPH::RVec3(*handTurn * own.mBladeAxis * own.mTip) - centre));
                }
                Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_POINT_AIM "
                                 << (mWheel.pointing() ? "guard" : "thrust") << " u=" << std::setprecision(2)
                                 << mWheel.shownU() << " at=" << mWheel.pointX() << "," << mWheel.pointY()
                                 << " trim=" << mWheel.pointTrimX() << "," << mWheel.pointTrimY()
                                 << std::setprecision(1) << " hand=" << pose.mHand.GetX() << "," << pose.mHand.GetY() << ","
                                 << pose.mHand.GetZ() << " real_hand=" << realHand.GetX() << "," << realHand.GetY()
                                 << "," << realHand.GetZ() << " point=" << point.GetX() << "," << point.GetY() << ","
                                 << point.GetZ() << " real_point=" << realPoint.GetX() << "," << realPoint.GetY()
                                 << "," << realPoint.GetZ() << " aim=" << mWheel.aim().mAzimuth << ","
                                 << mWheel.aim().mElevation << " arm=" << armLength << " shoulder="
                                 << (input.mShoulder ? (pose.mHand - *input.mShoulder).Length() : -1.0f);
            }
        }
        // Where the blade is on the player's screen through an attack, every
        // step (HSC_TRACE; play 12-17 "all attacks pass through the crosshair"):
        // the hand and the tip, commanded and physical, as degrees right of
        // and above the crosshair ray, and the depth along it.
        if (player && mWheel.stage() != RagdollCore::WheelStage::Guard && aim.mRayOrigin && aim.mRayDirection
            && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            const JPH::Vec3 ray = aim.mRayDirection->NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 right = ray.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
            const JPH::Vec3 up = right.Cross(ray);
            const auto sight = [&](JPH::Vec3Arg point) {
                const JPH::Vec3 rel = point - *aim.mRayOrigin;
                const float depth = rel.Dot(ray);
                return std::array<float, 3>{ osg::RadiansToDegrees(std::atan2(rel.Dot(right), depth)),
                    osg::RadiansToDegrees(std::atan2(rel.Dot(up), depth)), depth };
            };
            const auto ch = sight(pose.mHand);
            const auto ct = sight(
                pose.mHand + (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()) * striker.mTip);
            std::array<float, 3> ph{ -999.0f, -999.0f, -999.0f }, pt = ph;
            if (handNow && handTurn)
            {
                ph = sight(toBody(JPH::Vec3(*handNow - centre)));
                pt = sight(toBody(JPH::Vec3(*handNow + JPH::RVec3(*handTurn * own.mBladeAxis * own.mTip) - centre)));
            }
            Log(Debug::Info) << std::fixed << std::setprecision(2) << "RAGDOLL_K2_SIGHT stage="
                             << static_cast<int>(mWheel.stage()) << " u=" << mWheel.shownU() << " angle="
                             << mWheel.cutAngle() << " first=" << aim.mFirstPerson << " plane="
                             << RagdollCore::planeWeight(mWheel.aim(), mWheel.cutAngle(), true, mWheel.shownU(),
                                    mWheel.stage() == RagdollCore::WheelStage::Cut,
                                    mWheel.stage() == RagdollCore::WheelStage::Wind)
                             << std::setprecision(1) << " cmd_hand=" << ch[0] << "," << ch[1] << "," << ch[2]
                             << " cmd_tip=" << ct[0] << "," << ct[1] << "," << ct[2] << " phys_hand=" << ph[0] << ","
                             << ph[1] << "," << ph[2] << " phys_tip=" << pt[0] << "," << pt[1] << "," << pt[2];
        }
        // K2_CUT_REACH: the elbow may open faster through a one-handed cut
        // (ARM_ELBOW_SPEED's 250 units/s let the arm's target open ~10 deg
        // a step, so a 5-step cut struck on a bent arm).
        mK2CutElbowSpeed = mWheel.stage() == RagdollCore::WheelStage::Cut && actor.mCutReach > 0.0f
                && !striker.mTwoHanded && !striker.mShort && !striker.mSpearThrusts
            ? cutReachSettled[1]
            : 0.0f;
        // The player's arm through an attack, every step (HSC_TRACE; K2_CUT_REACH):
        // the commanded grip's and the physical hand's distance from the
        // shoulder, and the physical elbow's angle (180 = straight).
        if (player && mWheel.stage() != RagdollCore::WheelStage::Guard && input.mShoulder
            && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            const auto s = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
            const auto e = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mElbow);
            const auto h = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
            if (s && e && h)
            {
                const JPH::Vec3 upper(*s - *e), fore(*h - *e);
                const float elbow = osg::RadiansToDegrees(std::acos(std::clamp(
                    upper.NormalizedOr(JPH::Vec3::sAxisX()).Dot(fore.NormalizedOr(JPH::Vec3::sAxisX())), -1.0f, 1.0f)));
                // Each wrist past its joint's limit (degrees; B1 11-04: the
                // weapon wrist twisted past its limit, K2-WEAPON-phase1.md).
                std::array<float, 2> wristExcess{ -1.0f, -1.0f };
                for (int side = 0; side < 2; ++side)
                {
                    const auto& arm = side == 0 ? mLeftArm : mRightArm;
                    const auto& bodies = mCurrentPhysicsPose.mBodyTransforms;
                    if (!arm || arm->mHand >= bodies.size() || arm->mElbow >= bodies.size())
                        continue;
                    const auto geometry = mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                    if (!geometry)
                        continue;
                    const JPH::Quat child = bodies[arm->mHand].mRotation;
                    if (const auto clamped = RagdollCore::clampSwingTwistJointOrientation(
                            *geometry, bodies[arm->mElbow].mRotation, child))
                        wristExcess[side] = osg::RadiansToDegrees(
                            2.0f * std::acos(std::clamp(std::abs(clamped->Dot(child)), 0.0f, 1.0f)));
                }
                Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_REACH stage="
                                 << static_cast<int>(mWheel.stage()) << " u="
                                 << std::setprecision(2) << mWheel.shownU() << std::setprecision(1)
                                 << " angle=" << mWheel.cutAngle() << " cmd=" << (pose.mHand - *input.mShoulder).Length()
                                 << " phys=" << JPH::Vec3(*h - *s).Length() << " elbow=" << elbow
                                 << " arm=" << armLength << " two=" << striker.mTwoHanded
                                 << " wrist_l=" << wristExcess[0] << " wrist_r=" << wristExcess[1]
                                 << std::setprecision(0) << " wrist_torque=" << mK2TraceWristTorque
                                 << " assist_torque=" << mK2TraceAssistTorque << std::setprecision(2)
                                 << " wrist_util=" << mK2TraceWristUtil
                                 // The blade's up component, commanded (the pose's
                                 // hand rotation) and physical (AIM-02).
                                 << " blade_up_cmd=" << (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()).GetZ()
                                 << " blade_up_phys=" << [&] {
                                        const auto turn = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mRightArm->mHand);
                                        return turn ? (*turn * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()).GetZ() : -9.0f;
                                    }();
            }
        }

        if (events.mPunch && events.mPunchHand == RagdollCore::FistHand::Right)
            mRightPunchFatigue = RagdollCore::punchTiming(events.mPunchKind, events.mPunchPower, mSwingStats.mControl).mFatigue;
        if (events.mPunch)
            Log(Debug::Info) << "RAGDOLL_FIST_PUNCH actor=" << getPtr().getCellRef().getRefId()
                             << " hand=" << (events.mPunchHand == RagdollCore::FistHand::Left ? "left" : "right")
                             << " kind=" << RagdollCore::fistLineName(events.mPunchKind)
                             << " power=" << events.mPunchPower;
        if (events.mCutStarted || events.mPunch)
            beginAttackStep();
        if (events.mCutStarted)
        {
            if (!player)
                noteNpcFlurryCutStarted();
            mRollCounterWindow = 0.0f;
            if (own.mFist)
                ++mFistSwingSerial[1];
            mCommitSwishSize = events.mSwishSize;
            mCommitFatigue = events.mFatigueShare * mRightPunchFatigue;
            mRightPunchFatigue = 1.0f;
            ++mCommitSwishRequests;
            if (events.mFlowGain > 0.0f || events.mRiposte)
                Log(Debug::Info) << "RAGDOLL_HSC_COMBO actor=" << getPtr().getCellRef().getRefId()
                                 << " flow=" << events.mFlowGain << " fatigue=" << events.mFatigueShare
                                 << " riposte=" << events.mRiposte << " k2=1";
        }
        if (events.mFeintFatigue > 0.0f)
        {
            auto& stats = getPtr().getClass().getCreatureStats(getPtr());
            MWMechanics::DynamicStat<float> fatigue = stats.getFatigue();
            fatigue.setCurrent(std::max(0.0f, fatigue.getCurrent() - events.mFeintFatigue));
            stats.setFatigue(fatigue);
            ++mFeintCount;
        }
        if (events.mNpcFeint)
            ++mFeintCount;
        // An NPC's click and the combo drawn for it (HSC_TRACE), and the
        // combo chaining its next cut (K2_NPC_COMBO).
        if (!player && events.mClick && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
            Log(Debug::Info) << "RAGDOLL_K2_NPC_CLICK actor=\"" << getPtr().getCellRef().getRefId()
                             << "\" angle=" << events.mClickAngle << " combo=" << mWheel.comboLeft()
                             << " skill=" << actor.mSkill;
        // R3 Attacks (STRIKE_OPENER): one line per NPC click, opener or follow-up, and its read.
        if (!player && events.mClick)
        {
            mAiStrikePending = false;
            if (!mStrikeTrackActive)
            {
                const int level = getPtr().getClass().getCreatureStats(getPtr()).getLevel();
                float gap = 0.0f;
                if (mHscFoe)
                    gap = std::hypot(mHscFoe->GetX() - centre.GetX(), mHscFoe->GetY() - centre.GetY());
                beginAiStrikeTrack(level, aiThreatRank(), gap);
            }
            mStrikeTrackClicked = true;
            logNpcStrike(events);
        }
        if (!player && events.mChained)
            Log(Debug::Info) << "RAGDOLL_K2_COMBO actor=\"" << getPtr().getCellRef().getRefId() << "\" swing="
                             << mWheel.cutAngle();

        // Published where the rest of this file reads the wheel.
        using Stage = RagdollCore::WheelStage;
        const Stage stage = mWheel.stage();
        if (!player)
            stepNpcFlurryTimers(duration, stage == Stage::Cut);
        const AttackStage prevAttackStage = mAttackStage;
        mAttackStage = stage == Stage::Wind ? AttackStage::Wind
            : stage == Stage::Cut           ? AttackStage::Cut
            : stage == Stage::Recover       ? AttackStage::Recover
                                            : AttackStage::Guard;
        if (events.mCutStarted || (mAttackStage == AttackStage::Cut && prevAttackStage != AttackStage::Cut))
            ++mHscCutSerial;
        const auto toOld = [](const RagdollCore::ChamberPose& p) {
            ChamberPose result;
            result.mHand = p.mHand;
            result.mPole = p.mPole;
            result.mRotation = p.mRotation;
            result.mTwist = p.mTwist;
            return result;
        };
        mFistStepping = false;
        mAttackAngle = mWheel.angle();
        mAttackCutAngle = mWheel.cutAngle();
        mAttackWind = mWheel.wind();
        mAttackCut = mWheel.cut();
        mFlowU = mWheel.flow().mU;
        mFlowV = mWheel.flow().mV;
        mAutoAttack = mWheel.autoAttack();
        mChainFrom = mWheel.chainFrom() ? std::optional<ChamberPose>(toOld(*mWheel.chainFrom())) : std::nullopt;
        mAttackLastPose = toOld(pose);
        mStanceX = mWheel.stanceX();
        mStanceY = mWheel.stanceY();
        mSnapCut = mWheel.snapCut();
        mPlayerRiposte = mWheel.playerRiposte();
        mChainFlowGain = mWheel.chainFlowGain();
        mHscReleased = mWheel.sinceRelease();
        mHscReturnTime = mWheel.returnTime();
        mAttackLine = mWheel.line();
        if (stage == Stage::Wind || stage == Stage::Cut)
        {
            const bool freshStrike
                = prevAttackStage == AttackStage::Guard || prevAttackStage == AttackStage::Recover;
            if (freshStrike)
                mHscStrikeFromRoll
                    = mRollCounterWindow > 0.0f || (mRollPhase == RollPhase::Rise && !mRollFromGetUp)
                    || mDuckSlipTimer > 0.0f;
            if (striker.mLines && mWheel.line() >= 0
                && static_cast<std::size_t>(mWheel.line()) < striker.mLines->size())
                mHscActiveLineName = std::string((*striker.mLines)[static_cast<std::size_t>(mWheel.line())].mName);
            mHscRecoverElapsed = 0.0f;
        }
        else if (stage == Stage::Recover)
            mHscRecoverElapsed += duration;
        else
        {
            mHscRecoverElapsed = 0.0f;
            mHscActiveLineName.clear();
            mHscStrikeFromRoll = false;
        }
        const bool routed = stage == Stage::Wind || stage == Stage::Cut;
        mChamberS = routed ? mWheel.flow().mU : 0.0f;
        mHscDrivePhase = mWheel.drivePhase();
        mCutPlaneMiss = mWheel.cutPlaneMiss();
        mHscChainsFree = actor.mSkill >= 50.0f;
        mThrustDriveWant = mWheel.thrustDriveWant();
        if (routed)
        {
            mHscLowWant = mWheel.aim().mLowWant;
            mHscFoeAssist = mWheel.aim().mFoeAssist;
            mHscAimElevation = mWheel.aim().mElevation;
            mHscLungeGap = mWheel.aim().mLungeGap;
            mHscSteerX = mWheel.steerX();
            mHscSteerY = mWheel.steerY();
        }
        mHscPreview.clear();
        for (const JPH::Vec3& point : mWheel.preview())
            mHscPreview.push_back(centre + JPH::RVec3(toWorld(point)));
        mHscMark.reset();
        if (const auto& mark = mWheel.mark())
        {
            mHscMark = centre + JPH::RVec3(toWorld(mark->mPoint));
            mHscMarkHit = mark->mHit;
            mHscMarkGap = mark->mGap;
        }

        if (mFistHudActive)
        {
            mHscPreview.clear();
            mHscMark.reset();
        }

        // Running carry pose under HSC: when sprinting in Guard (not holding
        // attack/block), pull the weapon closer to the right hip/side with
        // a natural diagonal carry angle and gentle gait bob instead of
        // locking both arms 24 u straight out in front of the chest (which
        // hunched the torso ~20 deg forward on claymore runs).
        {
            const bool firstPersonView = player && MWBase::Environment::get().getWorld()->isFirstPerson();
            const float reqRunSpeed
                = std::hypot(mRawTargetHorizontalVelocity.GetX(), mRawTargetHorizontalVelocity.GetY());
            const bool carryAllowed = player && !own.mFist && mWeapon && mWeapon->mAttached
                && stage == Stage::Guard && !mGuardActive && !mWheel.pointing() && !held;
            const float carryWanted = carryAllowed ? std::clamp((reqRunSpeed - 165.0f) / 85.0f, 0.0f, 1.0f) : 0.0f;
            const float carryRate = carryWanted > mHscRunCarryBlend ? (duration / 0.24f) : (duration / 0.10f);
            mHscRunCarryBlend += std::clamp(carryWanted - mHscRunCarryBlend, -carryRate, carryRate);
            if (mHscRunCarryBlend > 0.005f)
            {
                const float c = mHscRunCarryBlend * mHscRunCarryBlend * (3.0f - 2.0f * mHscRunCarryBlend);
                const float phase = mFootfallLibraryOutput.mGaitClock * 2.0f * osg::PIf;
                const float bobZ = std::sin(phase * 2.0f) * 1.4f * c;
                const float swayX = std::sin(phase) * 1.2f * c;
                if (firstPersonView)
                {
                    // In 1st person, pull the grip modestly closer to the body
                    // to remove forward torso hunch while keeping the blade visible.
                    pose.mHand += JPH::Vec3(1.5f * c + swayX * 0.5f, -5.5f * c, -1.5f * c + bobZ * 0.5f);
                }
                else if (own.mTwoHanded && !own.mWideSpearGrip)
                {
                    // Claymore / greatsword / battleaxe: athletic hip-side carry,
                    // blade angled diagonally up-and-right out of the chest line.
                    pose.mHand += JPH::Vec3(5.0f * c + swayX, -10.5f * c, -3.5f * c + bobZ);
                    const JPH::Quat yawRight = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -0.45f * c);
                    const JPH::Quat cantOut = JPH::Quat::sRotation(JPH::Vec3::sAxisY(), 0.25f * c);
                    pose.mRotation = (cantOut * yawRight * pose.mRotation).Normalized();
                }
                else if (own.mWideSpearGrip)
                {
                    pose.mHand += JPH::Vec3(2.5f * c + swayX * 0.6f, -6.0f * c, -2.5f * c + bobZ * 0.7f);
                }
                else
                {
                    // One-handed melee: relaxed low-right athletic carry.
                    pose.mHand += JPH::Vec3(4.0f * c + swayX, -8.5f * c, -4.5f * c + bobZ);
                    const JPH::Quat yawRight = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -0.35f * c);
                    const JPH::Quat dropTip = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -0.28f * c);
                    pose.mRotation = (yawRight * dropTip * pose.mRotation).Normalized();
                }
            }
        }

        // Smooth camera-pitch follow in Guard, Recover, and early Wind
        // (applied to `pose` before `armPose` copies it so both the IK arm
        // target and solveHandDrive's mHscGrip/mHscWorldRotation agree
        // without fighting, and fading smoothly into the aimed wind-up
        // plane with zero downward snap on upward swings).
        if (player && !own.mFist && stage != Stage::Cut && !mWheel.pointing())
        {
            const float windFade = stage == Stage::Wind
                ? 1.0f - std::clamp(mWheel.wind() / 0.65f, 0.0f, 1.0f)
                : 1.0f;
            if (windFade > 1e-3f)
            {
                const float lookPitch = std::clamp(aim.mLookPitch, -1.15f, 0.95f);
                const float pitchWeight = (mGuardActive ? 0.35f : 0.60f) * windFade;
                const JPH::Quat pitchTurn = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -lookPitch * pitchWeight);
                pose.mHand = pitchTurn * pose.mHand
                    + JPH::Vec3(0.0f, 0.0f, -lookPitch * (mGuardActive ? 7.0f : 13.0f) * windFade);
                pose.mRotation = (pitchTurn * pose.mRotation).Normalized();
                pose.mPole = (pitchTurn * pose.mPole).NormalizedOr(pose.mPole);
                if (striker.mSupportFromHand)
                    RagdollCore::fitTwoHandedWheelPose(pose, input.mShoulder, input.mArmLength,
                        input.mSupportShoulder, input.mSupportArmLength, striker.mSupportFromHand);
            }
        }
        // Keep resting/recovering one-handed weapons and the right forearm clear
        // of an equipped shield without altering active attack wind-ups or cuts
        // (left-to-right backhand chambers cross cleanly while the shield opens).
        const bool shieldClearStage = (stage == Stage::Guard || stage == Stage::Recover);
        if (shieldActive() && mWeapon && mWeapon->mAttached && !own.mTwoHanded && !own.mFist
            && shieldClearStage && (!aim.mFirstPerson || mGuardActive))
        {
            RagdollCore::ShieldClearanceInput clearIn;
            clearIn.mCutting = false;
            clearIn.mShieldGuarding = mGuardActive;
            clearIn.mRightShoulder = input.mShoulder;
            clearIn.mRightArmLength = armLength;
            if (mShield)
            {
                const float maxExt = std::max({ mShield->mHalfExtents.GetX(), mShield->mHalfExtents.GetY(),
                    mShield->mHalfExtents.GetZ() });
                if (maxExt > 4.0f)
                {
                    clearIn.mShieldHalfWidth = std::clamp(maxExt * 0.56f, 8.0f, 16.0f);
                    clearIn.mShieldHalfHeight = std::clamp(maxExt * 0.85f, 12.0f, 26.0f);
                }
                if (mShield->mShieldBody < mRagdoll->getBodyCount())
                {
                    if (const auto shieldWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mShield->mShieldBody))
                    {
                        const JPH::Vec3 rel(*shieldWorld - centre);
                        clearIn.mShieldCenter = JPH::Vec3(
                            rel.Dot(frame.mRight), rel.Dot(frame.mForward), rel.Dot(frame.mUp));
                    }
                }
            }
            RagdollCore::clearWeaponFromShield(pose, own.mBladeAxis, clearIn);
        }
        // The arm request (the old drive).
        RagdollCore::ChamberPose armPose = pose;
        if (player && MWBase::Environment::get().getWorld()->isFirstPerson())
        {
            static const auto fpClear_tuned = RagdollCore::tuned<bool>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_FP_CLEAR", 0.0f) > 0.0f; });
            if (fpClear_tuned.get() && !mWheel.pointing())
            {
                RagdollCore::clearFirstPersonView(armPose, stage, mWheel.wind());
                if (own.mWideSpearGrip && striker.mSupportFromHand)
                    RagdollCore::fitTwoHandedWheelPose(armPose, input.mShoulder, input.mArmLength,
                        input.mSupportShoulder, input.mSupportArmLength, striker.mSupportFromHand);
            }
        }
        mHaftClearTurn = 0.0f;
        if (mWeapon && mWeapon->mAttached && !own.mFist && haftClearSettings()[0] > 0.0f
            && !haftSwings && !own.mHeavyAxeOrHammer
            && !(aim.mFirstPerson && (stage == Stage::Wind || stage == Stage::Cut)))
            mHaftClearTurn = RagdollCore::keepHaftOutOfBody(
                armPose, own.mBladeAxis, mWeapon->mLength - std::max(mWeapon->tipDistanceFromHand(), 0.0f));
        // K2_HAFT_PIVOT: a two-handed haft turns about the point between
        // the hands, the guard's turn the reference.
        mHaftPivotShift = 0.0f;
        if (own.mWideSpearGrip && !halfSwordGrip() && k2HaftPivot() > 0.0f && mSupportGrip
            && mSupportGrip->attached() && mSupportGripFrame && mWeapon && mWeapon->mAttached)
            if (const auto guard = RagdollCore::guardPose(*striker.mLines, striker.mAxes))
            {
                // The support grip along the blade (weapon body frame).
                const float support
                    = (mSupportGripFrame->mOffset - weaponHandPoint()).Dot(mWeapon->mBladeAxis.NormalizedOr(
                          JPH::Vec3::sAxisY()))
                    * mSupportGripFrame->mScale;
                mHaftPivotShift = RagdollCore::pivotBetweenHands(
                    armPose, guard->mRotation, own.mBladeAxis, support, k2HaftPivot())
                                      .Length();
            }
        auto& request = mRightArmTarget;
        if (!request)
            request.emplace();
        request->mBrace = false;
        request->mWeaponSupport = false;
        request->mReleasing = false;
        request->mRequestedWeight = 1.0f;
        request->mBlendRate = 12.0f;
        claimArm(*request, ArmOwner::HandControl);
        request->mWorldTarget = centre + JPH::RVec3(toWorld(armPose.mHand));
        // Smoothly blend right-hand guard posture for the active unarmed stance
        // across Recover -> Guard so there is zero snap/pop at the end of a punch.
        if (own.mFist && (stage == Stage::Guard || stage == Stage::Recover)
            && !mGuardActive && !mFistHeldNow && mRightArm)
        {
            if (const auto rShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder))
            {
                const auto& prof = RagdollCore::unarmedStanceProfile(unarmedStance());
                const JPH::RVec3 stanceGoal = *rShoulder
                    + frame.mForward * (prof.mRightGuard[0] * armLength)
                    - frame.mRight * (prof.mRightGuard[1] * armLength)
                    + frame.mUp * (prof.mRightGuard[2] * armLength);
                const float blend = stage == Stage::Guard ? 1.0f : 0.45f;
                request->mWorldTarget
                    = request->mWorldTarget + (stanceGoal - request->mWorldTarget) * static_cast<double>(blend);
            }
        }
        mFistArmLength = armLength;
        const bool fistTrue = player && own.mFist;
        if (fistTrue)
            request->mWorldTarget = fistWithinReach(request->mWorldTarget, mRightArm);
        if (fistTrue)
            request->mWorldTarget = aimFist(1, request->mWorldTarget,
                stage == Stage::Cut ? mWheel.cut() : -1.0f, duration);
        JPH::Quat armWorld = (bodyToWorld * armPose.mRotation).Normalized();
        const JPH::Quat world = (bodyToWorld * pose.mRotation).Normalized();
        // A steady NPC guard, held in the actor's frame out of an attack.
        JPH::Vec3 steadyShift = JPH::Vec3::sZero();
        {
            static const auto steadySeconds_tuned = RagdollCore::tuned<float>(
                [] { return weaponDriveSetting("OPENMW_RAGDOLL_NPC_STEADY", 0.0f); });
            // Not a raised block (K2_GUARD_THREAT): held steady, an NPC's
            // block crept up ~1 u a step - its arm's target stayed by the
            // hand - and chops landed before it got there (CLASH-02 11-05).
            // Nor a shove's thrust (K2_SHOVE_ARMS: it crept out 9 u in 0.25 s).
            const bool blockRaised = (actor.mThreatZone && input.mBlocking) || input.mShove;
            const bool resting = (stage == Stage::Guard || stage == Stage::Recover) && !blockRaised;
            const auto& place = getPtr().getRefData().getPosition();
            steadyShift = mWheelHold.step(!player && resting && steadySeconds_tuned.get() > 0.0f, duration,
                JPH::RVec3(place.pos[0], place.pos[1], place.pos[2]), place.rot[2], request->mWorldTarget, armWorld);
        }
        JPH::Vec3 poleWorld = toWorld(armPose.mPole);
        // Tuck weapon-arm elbows strongly downward & slightly back during
        // guard/recover so upper arms hang naturally beside the ribcage and
        // bonemold pauldrons don't flare outward like airplane wings.
        if (stage == Stage::Guard || stage == Stage::Recover)
            poleWorld = (poleWorld * (player ? 0.45f : 0.20f) - frame.mForward * 0.35f
                - JPH::Vec3::sAxisZ() * (player ? 1.65f : 1.95f))
                            .NormalizedOr(-JPH::Vec3::sAxisZ());
        request->mWorldBend = poleWorld;
        const auto model = mRagdoll->getModelRotation(armWorld);
        request->mHandRotation = model;
        const JPH::Vec3 blade = (world * own.mBladeAxis).NormalizedOr(frame.mForward);
        if (const auto tipVector = mRagdoll->getModelVector(blade * own.mTip); tipVector && model)
            request->mHandAimOffset = striker.mAxes.mLongAxis * tipVector->Length();
        else
            request->mHandAimOffset = JPH::Vec3::sZero();
        mHscGrip = centre + JPH::RVec3(toWorld(pose.mHand)) + JPH::RVec3(steadyShift);
        if (fistTrue)
            // The motor drive and arm solve must agree on the corrected target.
            mHscGrip = request->mWorldTarget;
        mHscWorldRotation = steadyShift.IsNearZero() ? world : armWorld;
        mHscBlade = blade;
        routeArmFromBehind(*request, duration);
        if (mReseatEase > 0.0f || mArmRouting)
        {
            auto strong = profile;
            strong.mMotorTorqueScale = std::max(1.0f, strong.mMotorTorqueScale) * 2.0f;
            requestArmMotors(rigProfile, *mRightArm, strong, true, true);
        }
        else if (own.mFist && (stage == Stage::Wind || stage == Stage::Cut))
        {
            auto punchProfile = profile;
            punchProfile.mSpringFrequency = 32.0f;
            punchProfile.mSpringDamping = 1.08f;
            punchProfile.mMotorTorqueScale = std::max(punchProfile.mMotorTorqueScale, 24.0f);
            requestArmMotors(rigProfile, *mRightArm, punchProfile, true, true);
        }
        else
            requestArmMotors(rigProfile, *mRightArm, profile, true);
        mSwingMotorsActive = true;

        // The trunk.
        const RagdollCore::WheelTrunk& trunk = mWheel.trunk();
        mHscTwist = trunk.mTwist;
        mHscTwistLead = trunk.mTwistLead;
        mHscLean = trunk.mLean;
        mHscRoll = trunk.mRoll;
        mThrustDrive = trunk.mThrustDrive;
        mHscLow = trunk.mLow;
        mHscAssistTwist = trunk.mAssistTwist;
        mHscAssistLean = trunk.mAssistLean;
        mHscAssistRoll = trunk.mAssistRoll;
        // RAGDOLL_K2_TRUNK (HSC_TRACE, the player's, out of the guard): the
        // commanded chest turn against the physical shoulder line's, both
        // from the actor's frame (degrees; positive = toward the right).
        if (player && mWheel.stage() != Stage::Guard && mLeftArm
            && RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_TRACE"))
        {
            static unsigned rows = 0;
            const auto l = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
            const auto r = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
            if (l && r && rows < 20000)
            {
                ++rows;
                const JPH::Vec3 line(*r - *l);
                float turned = std::atan2(-line.GetY(), line.GetX())
                    - std::atan2(frame.mForward.GetX(), frame.mForward.GetY());
                while (turned > osg::PI)
                    turned -= 2.0f * osg::PI;
                while (turned < -osg::PI)
                    turned += 2.0f * osg::PI;
                Log(Debug::Info) << std::fixed << std::setprecision(1) << "RAGDOLL_K2_TRUNK stage="
                                 << static_cast<int>(mWheel.stage()) << " angle="
                                 << osg::RadiansToDegrees(mWheel.angle()) << " cmd="
                                 << osg::RadiansToDegrees(trunk.mTwist) << " lead="
                                 << osg::RadiansToDegrees(trunk.mTwistLead) << " hip="
                                 << osg::RadiansToDegrees(trunk.mHipTurn) << " phys="
                                 << osg::RadiansToDegrees(turned);
            }
        }

        // Contacts: priced by the commanded tip's speed.
        const JPH::RVec3 tip = mHscGrip + JPH::RVec3(blade * own.mTip);
        const bool swinging = mWheel.swinging(held);
        if (duration > 0.0f && mSwing.mSwinging && swinging)
        {
            const JPH::Vec3 velocity((tip - mHscTip) / duration);
            mSwing.mVelocity += (velocity - mSwing.mVelocity) * std::min(1.0f, duration / 0.04f);
        }
        else
            mSwing.mVelocity = JPH::Vec3::sZero();
        mHscTip = tip;
        mTipDesiredTip = tip;
        mSwing.mSwinging = swinging;
        mSwing.mHeld = held;
        mSwingArmIsRight = true;
        mHscFistStrike = false;
        mPlayerAttackType = mWheel.line() >= 0
            ? std::string((*striker.mLines)[static_cast<std::size_t>(mWheel.line())].mAttackType)
            : std::string("slash");
        return true;
    }


        auto PassiveRagdollEntry::k2StanceSteady() -> float
    {
        static const auto value_tuned = RagdollCore::tuned<float>([] {
            return RagdollCore::tuningFloat("OPENMW_RAGDOLL_K2_STANCE_STEADY",
                RagdollCore::StanceFade::sDefaultSeconds, 0.0f, 5.0f);
        });
        return value_tuned.get();
    }


        void PassiveRagdollEntry::stepWeaponSwing(float duration, const RagdollCore::WeaponSwingProfile& profile,
        const RagdollCore::RagdollProfile& rigProfile)
    {
        mArmStepDuration = duration;
        reseatArmsOnDraw();
        // The clip punch's turn eases out whenever no punch drives it
        // (FIST_POWER; the punch section below only runs in an attack).
        mFistTwist -= std::clamp(mFistTwist, -2.0f * duration, 2.0f * duration);
        mFistDriving = false;
        mSinceInterrupt += duration;
        mCoverTime = std::max(0.0f, mCoverTime - duration);
        mSinceGetUp = std::min(1e6f, mSinceGetUp + duration);
        mSinceLastDodgeTap = std::min(1e6f, mSinceLastDodgeTap + duration);
        mSmallHopTime = std::max(0.0f, mSmallHopTime - duration);
        mRollCounterWindow = std::max(0.0f, mRollCounterWindow - duration);
        mNpcCombatRollCooldown = std::max(0.0f, mNpcCombatRollCooldown - duration);
        mStanceTrackClock = std::fmod(mStanceTrackClock + duration, 60.0f);
        {
            const float horizSpeed = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
            const bool stanceAllowed = !mStaggerPosture.active() && !mHitStun.active();
            mStanceFade.step(horizSpeed, stanceAllowed, duration, k2StanceSteady());
        }
        mRecordedStanceWeight = 0.0f;
        mRecordedStanceTurnDeg = 0.0f;
        mShieldBlockTrackTimer = std::max(0.0f, mShieldBlockTrackTimer - duration);
        mShieldBraceTimer = std::max(0.0f, mShieldBraceTimer - duration);
        if (mShieldBraceTimer <= 0.0f)
            mShieldBraceTrack = nullptr;
        mParryRecoilTrackTimer = std::max(0.0f, mParryRecoilTrackTimer - duration);
        mCastTrackTimer = std::max(0.0f, mCastTrackTimer - duration);
        mCrouchDownTrackTimer = std::max(0.0f, mCrouchDownTrackTimer - duration);
        mDuckSlipTimer = std::max(0.0f, mDuckSlipTimer - duration);
        {
            const MWWorld::Ptr p = getPtr();
            const bool crouchedNow = !p.isEmpty() && p.getClass().isActor()
                && p.getClass().getCreatureStats(p).getStance(MWMechanics::CreatureStats::Stance_Sneak);
            if (crouchedNow && !mWasCrouchedForTrack)
                mCrouchDownTrackTimer = 0.48f;
            mWasCrouchedForTrack = crouchedNow;
        }
        if (getPtr() == MWMechanics::getPlayer())
            stepPlayerWalkCarry(duration);
        // Every powered body's metrics, not only the player's (guard-movement
        // fix, cause 3: the per-actor legs_lead share; logging only).
        stepPlayMetrics(duration);
        // Recomputed every step: only an active swing can be a strike.
        mPlayerStrikeActive = false;
        if (stepHalfSwordControl(duration, profile, rigProfile))
            return;
        using AttackPhase = MWMechanics::RagdollAttackPhase;
        // A native attack that has ended must hand its right arm back to
        // the holding pose; the aimed request only exists while the blow
        // is being pointed somewhere.
        if (mAnimationAttack.mPhase == AttackPhase::Idle && !mSwingInput.mHeld && mRightArmTarget
            && !hasPhysicalFollowThrough()
            && !mRightArmTarget->mBrace && !mRightArmTarget->mReleasing)
            mRightArmTarget->mReleasing = true;
        const bool animationAttackMode = mControllerOutput
            && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        if (mAnimationAttack.mPhase != AttackPhase::Idle
            && (!mPowered || !mRightArm
                || !mWeapon || !mWeapon->mAttached
                || mAnimationAttack.mWeaponRecordId.empty()
                || !animationAttackMode
                || getPtr().getClass().getCreatureStats(getPtr()).getDrawState() != MWMechanics::DrawState::Weapon))
            mAnimationAttack.mPhase = AttackPhase::Idle;
        if (mAnimationAttack.mPhase != AttackPhase::Idle)
        {
            // Native animation owns the complete wind-up, release and
            // return. Mouse motion aims the camera; it cannot start a
            // competing free-hand gesture or price wind-up contacts.
            mSwing.mSwinging = mAnimationAttack.mPhase == AttackPhase::Release
                || mAnimationAttack.mPhase == AttackPhase::FollowThrough;
            mSwing.mHeld = false;
            mSwingArmIsRight = true;
            // Bare fists: the clip's punching hand is the one its pose
            // reaches out with (vanilla's jab is the left). It strikes
            // and takes the aim; the other stays on the clip.
            const bool bareClip = (!mWeapon || !mWeapon->mAttached) && mLeftArm;
            if (bareClip)
            {
                const auto reachOf = [&](const RagdollArmChain& a) {
                    const auto hand = mRagdoll->getWorldBodyPosition(mMotorTargetPose, a.mHand);
                    const auto shoulder = mRagdoll->getWorldBodyPosition(mMotorTargetPose, a.mShoulder);
                    return hand && shoulder ? JPH::Vec3(*hand - *shoulder).Length() : 0.0f;
                };
                // The hand whose clip reach grew most since the wind-up
                // began (at the release start the jab has not left yet).
                const float right = reachOf(*mRightArm), left = reachOf(*mLeftArm);
                if (mAnimationAttack.mPhase == AttackPhase::WindUp && !mClipPunchSideLatched)
                {
                    mClipPunchBase = { left, right };
                    mClipPunchSideLatched = true;
                }
                if (mAnimationAttack.mPhase != AttackPhase::WindUp)
                    mClipPunchSideLatched = false;
                if (mSwing.mSwinging)
                {
                    mClipPunchGain[0] = std::max(mClipPunchGain[0], left - mClipPunchBase[0]);
                    mClipPunchGain[1] = std::max(mClipPunchGain[1], right - mClipPunchBase[1]);
                    mClipPunchRight = mClipPunchGain[1] >= mClipPunchGain[0];
                }
                else
                    mClipPunchGain = { 0.0f, 0.0f };
                mSwingArmIsRight = mClipPunchRight;
            }
            {
                const float twist = osg::DegreesToRadians(fistPowerSettings()[0]);
                float wanted = 0.0f;
                mFistDriving = false;
                if (bareClip && twist > 0.0f)
                {
                    const float side = mClipPunchRight ? 1.0f : -1.0f;
                    if (mAnimationAttack.mPhase == AttackPhase::WindUp)
                        wanted = 0.15f * twist * side;
                    else if (mAnimationAttack.mPhase != AttackPhase::Idle)
                    {
                        wanted = -twist * side;
                        mFistDriving = true;
                    }
                }
                const float rate = (wanted != 0.0f ? 7.0f : 2.0f) * mArmStepDuration;
                mFistTwist += std::clamp(wanted - mFistTwist, -rate, rate);
                if (!std::isfinite(mFistTwist))
                    mFistTwist = 0.0f;
            }
            mPlayerStrikeActive = mSwing.mSwinging && (!mWeapon || !mWeapon->mAttached);
            mPlayerAttackType = mAnimationAttack.mAttackType;
            // While the blow is aimed at something, bias the animation
            // hand toward it so a quick or charged attack lands on the
            // crosshair instead of on the clip's fixed arc. Wind-up keeps
            // the authored motion; only the release steers.
            mSwingAimValid = false;
            auto& aimRequest = mSwingArmIsRight ? mRightArmTarget : mLeftArmTarget;
            const auto& aimArm = mSwingArmIsRight ? mRightArm : mLeftArm;
            if (mSwing.mSwinging && mPlayerStrikeAimPoint && mCurrentPhysicsPoseCaptured && aimArm)
            {
                if (const auto target = strikeAssistTarget(*mPlayerStrikeAimPoint))
                {
                    if (!aimRequest)
                        aimRequest.emplace();
                    aimRequest->mBrace = false;
                    aimRequest->mWeaponSupport = false;
                    aimRequest->mReleasing = false;
                    aimRequest->mRequestedWeight = 1.0f;
                    aimRequest->mBlendRate = profile.mBlendRate;
                    claimArm(*aimRequest, ArmOwner::NativeClip);
                    aimRequest->mWorldTarget = *target;
                    const auto shoulder
                        = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, aimArm->mShoulder);
                    const JPH::Vec3 toAim
                        = shoulder ? JPH::Vec3(*mPlayerStrikeAimPoint - *shoulder) : JPH::Vec3::sZero();
                    if (shoulder && toAim.LengthSq() > 1e-6f)
                    {
                        mSwingAimDirection = toAim.Normalized();
                        mSwingAimValid = true;
                    }
                }
            }
            if (!mSwingAimValid && aimRequest && !aimRequest->mBrace)
                // Wind-up acquires the authored pose through the same
                // release blend as other owners. Dropping a live guard
                // here changed the spear wrist by 130-153 degrees in one
                // step before the guided release reacquired it.
                aimRequest->mReleasing = true;
            requestArmMotors(rigProfile, *mRightArm, nativeAttackSwingProfile(profile), true,
                nativeAttackDrive().mStrengthenFrame && mRagdoll->isRootKinematic());
            mAnimationAttackMotors = true;
            mAnimationAttackBraking = sAttackBrakingSeconds;
            return;
        }
        if (mAnimationAttackMotors)
        {
            // The clip ends with the blade still travelling at a couple of
            // thousand units a second. Handing the arm back to its holding
            // budget on that very step let the momentum carry a longsword
            // through 170 degrees and the hand round behind the chest for
            // half a second. The attack drive stays on, now chasing a
            // target that has stopped, until the arm has been braked; a
            // new held swing takes the arm over at once.
            if (mAnimationAttackBraking == sAttackBrakingSeconds)
                mSwing = {};
            mAnimationAttackBraking -= duration;
            const bool eligible = mPowered && mRightArm && animationAttackMode
                && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
                && (mAnimationAttack.mWeaponRecordId.empty() || (mWeapon && mWeapon->mAttached));
            if (mAnimationAttackBraking <= 0.0f || !eligible || (mSwingInputActive && mSwingInput.mHeld))
            {
                if (mRightArm)
                    requestArmMotors(rigProfile, *mRightArm, profile, false);
                if ((!mWeapon || !mWeapon->mAttached) && mLeftArm)
                    requestArmMotors(rigProfile, *mLeftArm, profile, false);
                mAnimationAttackMotors = false;
                mClipPunchSideLatched = false;
                mAnimationAttackBraking = 0.0f;
                mAnimationPlaybackComplete = false;
                mSwing = {};
                if (mRightArmTarget && !mRightArmTarget->mBrace)
                    mRightArmTarget->mReleasing = true;
            }
            else if (hasPhysicalFollowThrough())
            {
                // The physical follow-through still owns the stopped aim
                // target. Fading it at animation end made these braking
                // motors chase the authored pose while the blade arrived.
                // Expiry/cancellation above ends ownership; a held gesture
                // takes over there without a release-triggered attack.
                return;
            }
        }
        if (!mSwingInputActive || !mCurrentPhysicsPoseCaptured)
            return;
        const bool recovering = mControllerOutput
            && (mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
        // Hand-to-hand uses vanilla Morrowind animations and hits — never
        // drive bare-handed swings through KINETIC free-hand or punch IK.
        if (!mWeapon || !mWeapon->mAttached)
        {
            mPunchCycle = {};
            if (mSwingMotorsActive)
            {
                if (const auto& arm = mSwingArmIsRight ? mRightArm : mLeftArm)
                    requestArmMotors(rigProfile, *arm, profile, false);
                mSwingMotorsActive = false;
            }
            mSwing = {};
            return;
        }
        const bool punching = false;
        if (mNativeStrikeInput)
        {
            mSwingInput.mHeld = mNativeStrikeHeld || mClickExtensionRemaining > 0;
            mClickExtensionRemaining = std::max(0.0f, mClickExtensionRemaining - duration);
        }
        if (punching)
        {
            bool returned = false;
            const auto& previousArm = mSwingArmIsRight ? mRightArm : mLeftArm;
            if (previousArm && mSwingRestOffset && mSwingInput.mMaximumHandDistance > 0)
            {
                const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, previousArm->mHand);
                const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, previousArm->mShoulder);
                const auto rest = mSwingBasisRight * mSwingRestOffset->GetX()
                    + mSwingBasisForward * mSwingRestOffset->GetY() + mSwingBasisUp * mSwingRestOffset->GetZ();
                const float reach = mSwingInput.mMaximumHandDistance;
                returned = mSwing.mOffset.Length() < 0.1f * reach && mSwingExtension < 0.05f
                    && hand && shoulder && JPH::Vec3(*hand - *shoulder - rest).Length() < 0.2f * reach;
            }
            const auto punch = RagdollCore::stepPunchCycle(mPunchCycle, mNativeStrikeHeld, returned, duration);
            if (punch.mStarted)
            {
                if (previousArm && mSwingMotorsActive)
                    requestArmMotors(rigProfile, *previousArm, profile, false);
                auto& previousRequest = mSwingArmIsRight ? mRightArmTarget : mLeftArmTarget;
                if (previousRequest && !previousRequest->mBrace)
                    previousRequest->mReleasing = true;
                mSwingArmIsRight = mNextPunchRight;
                mNextPunchRight = !mNextPunchRight;
                mSwing = {};
                mSwingRestOffset.reset();
                mSwingExtension = 0;
                mSwingMotorsActive = false;
                mPlayerAttackType.clear();
            }
            mSwingInput.mHeld = punch.mExtending;
        }
        else
            mPunchCycle = {};
        const auto& arm = mSwingArmIsRight ? mRightArm : mLeftArm;
        if (!arm)
            return;
        auto& request = mSwingArmIsRight ? mRightArmTarget : mLeftArmTarget;
        if (recovering)
        {
            mSwing = {};
            mSwingInput = {};
            mSwingRestOffset.reset();
            mClickExtensionRemaining = 0;
        }
        mSwingInput.mDuration = duration;
        mSwingHandSlewDuration = duration;
        const auto geometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const float reachSpan = reach ? reach->second
            : geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 0.0f;
        const auto worldUnit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        // Avoid the straight-elbow singularity while bounding accumulated
        // mouse input with this rig's actual, uniformly scaled arm length.
        mSwingInput.mMaximumHandDistance
            = reachSpan > 0.0f && worldUnit ? 0.98f * reachSpan * worldUnit->Length() : 0.0f;
        // PLAY-04 two-hand reach. With the weapon hand at 94% of its reach
        // the second grip was 121-134% of the support arm's reach in the
        // native wrist suite (claymore, warhammer, spear): the support hand
        // stopped 16-20 units short and, locked to the handle, pivoted the
        // blade back over the shoulder. Neither weight compensation, a
        // longer support lead nor a stronger support arm moved it; removing
        // the grip did. Keep the weapon hand where both grips are reachable.
        const bool twoHandReach = mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded && mSupportGripEnabled
            && heldLikePlayer();
        if (twoHandReach)
            mSwingInput.mMaximumHandDistance *= twoHandedReachFraction();
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
        if (!shoulder)
            return;
        static const auto reachDriveEnabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PLAYER_REACH_DRIVE");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& reachDriveEnabled = reachDriveEnabled_tuned.get();
        const bool playerReach = reachDriveEnabled && !mAiStrikeActive && !recovering
            && getPtr() == MWMechanics::getPlayer() && mSwingInput.mMaximumHandDistance > 0.0f;
        if (playerReach)
        {
            // The player's stroke keeps one frame for the whole gesture.
            // The incoming basis is the camera's at press (yaw and pitch),
            // so mouse movement reads as screen-space motion. Rewriting it
            // from the live aim point mid-stroke reinterpreted the
            // accumulated offset and is what made a heavy weapon jump
            // between directions under the mouse.
            // A press during the previous gesture's return starts a new
            // gesture from where the weapon is now. Chained onto the
            // returning one, it kept that gesture's frame and rest point,
            // and drags made within two seconds of each other never
            // re-anchored (PLAY-04 tangle witness).
            if (mSwingInput.mHeld && !mSwing.mHeld && mSwing.mSwinging)
            {
                mSwing = {};
                mSwingRestOffset.reset();
            }
            if (!mSwing.mSwinging && mSwingInput.mHeld)
            {
                mSwingBasisRight = mSwingRight;
                mSwingBasisForward = mSwingForward;
                mSwingBasisUp = mSwingUp;
            }
            mSwingAimValid = false;
            const bool pressed = !mSwing.mHeld && mSwingInput.mHeld;
            if (mSwingInput.mHeld && (pressed || mPlayerAttackType.empty()))
            {
                mPlayerAttackType = mNativeStrikeInput
                    ? (mNativeThrust ? "thrust" : "slash")
                    : std::string(choosePlayerAttackType());
                getPtr().getClass().getCreatureStats(getPtr()).setAttackType(mPlayerAttackType);
            }
            // Aim axis: from the shoulder to the chosen point, or to a
            // point on the body's own centre line just past the arm's
            // reach, so an unaimed punch still closes on the middle
            // instead of running parallel to it a shoulder's width out.
            JPH::RVec3 aim;
            if (mPlayerStrikeAimPoint)
                aim = *mPlayerStrikeAimPoint;
            else
            {
                const JPH::RVec3 actorPosition = Misc::Convert::toJolt<JPH::RVec3>(
                    getPtr().getRefData().getPosition().asVec3());
                aim = JPH::RVec3(actorPosition.GetX(), actorPosition.GetY(), shoulder->GetZ())
                    + mSwingForward * (mSwingInput.mMaximumHandDistance + 12.0f);
            }
            const JPH::Vec3 axis = JPH::Vec3(aim - *shoulder).NormalizedOr(mSwingBasisForward);
            // The live aim orients the weapon (and centres a thrust); it
            // does not move the stroke frame, which stays frozen for the
            // gesture above. Past 60 degrees off the stroke it is ignored
            // rather than allowed to twist the weapon backwards.
            mSwingAimDirection = axis;
            mSwingAimValid = axis.Dot(mSwingBasisForward) > 0.5f;
            float wantedExtension = !mSwingInput.mHeld ? 0.0f
                : mPlayerAttackType == "thrust"              ? 0.96f
                : mPlayerAttackType == "slash"               ? 0.88f
                                                             : 0.84f;
            if (mSwingInput.mHeld && mNativeStrikeInput && mNativeThrust
                && mPlayerStrikeAimPoint && mWeapon && mWeapon->mAttached
                && RagdollCore::bladeSurfaceProfile(mWeapon->mRecordId).has_value())
            {
                // Place the blade tip at the aim point. At close range a
                // full arm extension asks the wrist to pass through the
                // opponent and leaves no legal elbow room for the grip.
                const float handDistance = static_cast<float>((aim - *shoulder).Length())
                    - mWeapon->tipDistanceFromHand();
                wantedExtension = std::clamp(handDistance / mSwingInput.mMaximumHandDistance, 0.30f, 0.96f);
            }
            // The reach cap above already shortened the maximum; keep the
            // drag's minimum extension inside it too.
            if (twoHandReach)
                wantedExtension = std::min(wantedExtension, 0.9f);
            // Out fast, back slower: the speed the hand really moves at is
            // still bounded by the swing profile's own limit.
            const float rate = (wantedExtension > mSwingExtension ? 14.0f : 5.0f) * duration;
            mSwingExtension += std::clamp(wantedExtension - mSwingExtension, -rate, rate);
        }
        else
        {
            // AI and scripted drives re-aim their strike every step; only
            // the player's stroke is a frozen gesture frame.
            mSwingBasisRight = mSwingRight;
            mSwingBasisForward = mSwingForward;
            mSwingBasisUp = mSwingUp;
            mSwingAimValid = false;
            mSwingExtension = 0.0f;
            mPlayerAttackType.clear();
        }
        mSwingInput.mMinimumHandDistance = mSwingExtension > 0.05f
            ? std::min(mSwingExtension, 0.97f) * mSwingInput.mMaximumHandDistance
            : 0.0f;
        // Dev A/B: cap how far the mouse may bank ahead of the hand while
        // a player drag is held. Off by default; a heavy weapon that keeps
        // travelling after the mouse stops is what this bounds.
        static const auto playerSwingLead_tuned = RagdollCore::tuned<float>([] {
#ifdef OPENMW_RAGDOLL_DEV_API
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_LEAD"))
            {
                const float value = static_cast<float>(std::atof(text));
                if (std::isfinite(value) && value >= 0.0f)
                    return value;
            }
#endif
            return 0.0f;
        });
        static const auto& playerSwingLead = playerSwingLead_tuned.get();
        mSwingInput.mMaximumInputLead = playerReach ? playerSwingLead : 0.0f;
        if (!mSwing.mSwinging && mSwingInput.mHeld)
        {
            const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand);
            if (!hand)
                return;
            JPH::Vec3 offset(*hand - *shoulder);
            // A tip-controlled gesture starts at the weapon's current tip,
            // expressed around the chest pivot and scaled into the hand's
            // gesture sphere, so pressing does not move the weapon.
            if (const auto tip = tipControlFrame(*shoulder))
            {
                const auto rotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, arm->mHand);
                if (rotation)
                    offset = JPH::Vec3(*hand + JPH::RVec3(*rotation * mWeapon->mBladeAxis
                        * mWeapon->tipDistanceFromHand()) - tip->mPivot) / tip->mScale;
            }
            mSwingRestOffset = JPH::Vec3(
                offset.Dot(mSwingBasisRight), offset.Dot(mSwingBasisForward), offset.Dot(mSwingBasisUp));
        }
        // The first mouse stroke starts at the physical hand. Pulling it
        // to a fixed guard simultaneously introduced unrelated depth motion.
        auto swingProfile = profile;
        if (mWeapon && std::isfinite(mWeapon->mItemSpeed) && mWeapon->mItemSpeed > 0.0f)
        {
            // Apply the original record's attack-speed multiplier to the
            // finite physical gesture. Faster records move and recover
            // faster through the same controller; no family table or new
            // damage rule is introduced.
            swingProfile.mMaximumSpeed *= mWeapon->mItemSpeed;
            swingProfile.mReturnRate *= mWeapon->mItemSpeed;
            swingProfile.mBlendRate *= mWeapon->mItemSpeed;
        }
        if (playerReach)
        {
            // PLAY-04 spec v0.2 8.1: the commanded point accelerates and
            // brakes with the weapon's weight (record weight; fists 0):
            // dagger about 6100 units/s^2, claymore 2000. Without it a
            // flick asked the claymore tip for 1500 units/s in one step
            // and it trailed the command by 150 units.
            // OPENMW_RAGDOLL_SWING_ACCEL: the budget at weight 0, 0 = off.
            static const auto baseAcceleration_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_SWING_ACCEL", 8000.0f); });
            static const auto& baseAcceleration = baseAcceleration_tuned.get();
            float weight = 0.0f;
            const MWWorld::Ptr actor = getPtr();
            if (mWeapon && mWeapon->mAttached && actor.getClass().hasInventoryStore(actor))
            {
                const auto& inventory = actor.getClass().getInventoryStore(actor);
                const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (slot != inventory.end() && slot->getType() == ESM::Weapon::sRecordId)
                    weight = slot->get<ESM::Weapon>()->mBase->mData.mWeight;
            }
            swingProfile.mMaximumAcceleration = baseAcceleration / (1.0f + std::max(0.0f, weight) / 10.0f);
        }
        if (mSwingRestOffset)
        {
            swingProfile.mRestOffset = *mSwingRestOffset;
            swingProfile.mWeight = 1.0f;
        }
        // A thrust is aimed: draw the commanded hand onto the aim axis
        // while the attack is held. The mouse adds to this, so the player
        // can still steer the point of a stab around what the axis found.
        if (playerReach && mSwingInput.mHeld && mPlayerAttackType == "thrust" && mSwingRestOffset
            && profile.mAimToTravel > 0.0f)
        {
            constexpr float centringRate = 9.0f;
            const JPH::Vec3 commanded = *mSwingRestOffset + mSwing.mDesiredOffset;
            const float pull = std::min(1.0f, centringRate * duration) / profile.mAimToTravel;
            // Reach toward the chosen crosshair point from this shoulder.
            // Zeroing X/Z instead made the two fists travel on parallel
            // shoulder-width lines, even though aim selection found the
            // opponent between them.
            const JPH::Vec3 aimed = (mSwingAimValid ? mSwingAimDirection : mSwingBasisForward)
                * (mSwingExtension * mSwingInput.mMaximumHandDistance);
            mSwingInput.mAimRight += (aimed.Dot(mSwingBasisRight) - commanded.GetX()) * pull;
            mSwingInput.mAimUp += (aimed.Dot(mSwingBasisUp) - commanded.GetZ()) * pull;
        }
        const auto swing = RagdollCore::stepWeaponSwing(mSwing, mSwingInput, swingProfile);
        if (swing.mStarted)
            ++mSwingIdentity;
        mSwingInput.mAimRight = 0.0f;
        mSwingInput.mAimUp = 0.0f;
        if (!swing.mSwinging)
        {
            mSwingRestOffset.reset();
            if (mSwingMotorsActive)
            {
                requestArmMotors(rigProfile, *arm, profile, false);
                if (request && !request->mBrace)
                    request->mReleasing = true;
                mSwingMotorsActive = false;
            }
            return;
        }
        // The player's fist is a physical strike only while the fists are
        // drawn; out of stance the same swing just moves the free hand. A
        // physical weapon keeps its own contact path.
        if (!mAiStrikeActive && (!mWeapon || !mWeapon->mAttached)
            && getPtr() == MWMechanics::getPlayer()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState()
                == MWMechanics::DrawState::Weapon)
            mPlayerStrikeActive = true;
        // The joint-follow experiment leaves the striking arms on the
        // animation drive pose instead of solving IK toward the live
        // animation's hand, which is the path that lands duel blows.
        requestArmMotors(rigProfile, *arm, profile, true,
            RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_JOINT_FOLLOW")
                && (mAiStrikeActive || mPlayerStrikeActive) && mRagdoll->isRootKinematic());
        mSwingMotorsActive = true;
        if (!request)
            request.emplace();
        request->mBrace = false;
        request->mWeaponSupport = false;
        request->mHandRotation.reset();
        request->mReleasing = false;
        claimArm(*request, ArmOwner::FreeDrag);
        request->mWorldTarget = *shoulder + mSwingBasisRight * swing.mHandOffset.GetX()
            + mSwingBasisForward * swing.mHandOffset.GetY() + mSwingBasisUp * swing.mHandOffset.GetZ();
        mTipDirection.reset();
        // Through the return too: the offset is in the tip space it was
        // accumulated in. Read as a hand offset at release, it moved the
        // grip to a different point the moment the button came up.
        if (const auto tip = tipControlFrame(*shoulder))
        {
            // The gesture point is the tip: scale it out around the chest
            // pivot, put the grip on the pivot-to-tip line one weapon
            // length back, and let the wrist point the blade down that
            // line. Hands move a little near the body, the tip draws the arc.
            const JPH::Vec3 gesture = mSwingBasisRight * swing.mHandOffset.GetX()
                + mSwingBasisForward * swing.mHandOffset.GetY() + mSwingBasisUp * swing.mHandOffset.GetZ();
            const JPH::Vec3 fromPivot = gesture * tip->mScale;
            const float length = fromPivot.Length();
            if (length > 1e-3f)
            {
                const JPH::Vec3 direction = fromPivot / length;
                // The support hand sits a hand-spacing further back along
                // the handle; keep it in front of the chest, not inside it.
                float spacing = 0.0f;
                if (mWeapon->mTwoHanded && mSupportGripEnabled && mLeftArm)
                {
                    const auto rightHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
                    const auto leftHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
                    if (rightHand && leftHand)
                        spacing = static_cast<float>((*leftHand - *rightHand).Length());
                }
                const float grip = std::max(length - mWeapon->tipDistanceFromHand(), tip->mMinimumGrip + spacing);
                request->mWorldTarget = tip->mPivot + JPH::RVec3(direction * grip);
                mTipDirection = direction;
            }
            // Tip control turns the weapon, so the support grip follows the
            // commanded blade line, not the hands' current offset.
            if (mWeapon->mTwoHanded && mSupportGripEnabled && mTipDirection)
            {
                const auto rightHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
                const auto leftHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
                const float spacing = rightHand && leftHand ? static_cast<float>((*leftHand - *rightHand).Length()) : 0.0f;
                fitTwoHandedWorkspace(request->mWorldTarget, *shoulder, false, -*mTipDirection * spacing);
            }
        }
        else if (mWeapon && mWeapon->mAttached && mWeapon->mTwoHanded && mSupportGripEnabled && mLeftArm
            && heldLikePlayer())
            fitTwoHandedWorkspace(request->mWorldTarget, *shoulder);
        // Anatomical elbow preference stays continuous through input reversal.
        request->mWorldBend
            = (mSwingBasisRight * (mSwingArmIsRight ? 0.35f : -0.35f) - mSwingBasisUp).Normalized();
        request->mRequestedWeight = swing.mWeight;
        request->mBlendRate = profile.mBlendRate;
    }


    // Keep the held proxy clear of the forearms and support hand that form
    // the authored grasp. Exact mesh hulls eliminate the old staff/pelvis
    // false overlap without changing the rest of the owner's dynamics.
    // Preserve every other self/world/opponent pair and restore these exact
    // pair states when the physical grip releases.
        auto PassiveRagdollEntry::updateGraspCollisionFilters(bool support, bool restoreAll) -> bool
    {
        if (!mWeapon || !mRagdoll)
            return true;
        bool succeeded = true;
        bool diagnostic = false;
#ifdef OPENMW_RAGDOLL_DEV_API
        diagnostic = RagdollCore::tuningText("OPENMW_RAGDOLL_GRASP_COLLISION_FILTER") != nullptr;
#endif
        // WPN-06: a held weapon does not collide with its own wielder at
        // all. The original stances carry the hilt, guard and pommel
        // through the volume of the chest and the far upper arm; with those
        // pairs live the claymore sat in permanent contact with the left
        // upper arm, all three spine bodies and the pelvis, the wrist
        // motor saturated pushing the guard into the chest, and the blade
        // stayed level a hundred degrees from the upright ready stance.
        // Which weapons jammed depended only on the shape of their hilt.
        // Every pair is restored exactly when the grip releases, so a
        // dropped weapon still lands on its owner.
        static const auto wholeBody_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_SELF_COLLISION");
            return !(text && std::atoi(text) != 0);
        });
        static const auto& wholeBody = wholeBody_tuned.get();
        const bool attached = !restoreAll && mWeapon->mAttached;
        const bool held = (diagnostic || mSupportGripEnabled) && attached;
        std::vector<std::optional<std::size_t>> bodies{
            mRightArm ? std::optional(mRightArm->mElbow) : std::nullopt,
            mLeftArm ? std::optional(mLeftArm->mElbow) : std::nullopt,
            mLeftArm ? std::optional(mLeftArm->mHand) : std::nullopt,
        };
        if (wholeBody)
            for (std::size_t body = 0; body < mRagdoll->getBodyCount(); ++body)
                if (body != mWeapon->mWeaponBody
                    && std::find(bodies.begin(), bodies.end(), std::optional(body)) == bodies.end())
                    bodies.emplace_back(body);
        mGraspCollisionPrevious.resize(bodies.size());
        for (std::size_t slot = 0; slot < bodies.size(); ++slot)
        {
            if (!bodies[slot])
                continue;
            auto& previous = mGraspCollisionPrevious[slot];
            const bool wanted = wholeBody ? attached : held && (slot == 0 || support);
            if (wanted && !previous)
            {
                const auto enabled = mRagdoll->isBodyPairCollisionEnabled(*bodies[slot], mWeapon->mWeaponBody);
                if (wholeBody && enabled && !*enabled)
                    previous = false; // already filtered, e.g. the jointed hand
                else if (enabled && mRagdoll->setBodyPairCollisionEnabled(*bodies[slot], mWeapon->mWeaponBody, false))
                {
                    previous = *enabled;
#ifdef OPENMW_RAGDOLL_DEV_API
                    if (RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_TRACE"))
                        Log(Debug::Info) << "RAGDOLL_GRASP_COLLISION actor=" << mSerial
                            << " body=" << *bodies[slot] << " weapon=" << mWeapon->mWeaponBody
                            << " enabled=0 previous=" << *enabled;
#endif
                }
                else
                    succeeded = false;
            }
            else if (!wanted && previous)
            {
                if (mRagdoll->setBodyPairCollisionEnabled(*bodies[slot], mWeapon->mWeaponBody, *previous))
                {
#ifdef OPENMW_RAGDOLL_DEV_API
                    if (RagdollCore::tuningText("OPENMW_RAGDOLL_TWO_HAND_TRACE"))
                        Log(Debug::Info) << "RAGDOLL_GRASP_COLLISION actor=" << mSerial
                            << " body=" << *bodies[slot] << " weapon=" << mWeapon->mWeaponBody
                            << " enabled=" << *previous << " restored=1";
#endif
                    previous.reset();
                }
                else
                    succeeded = false;
            }
        }
        return succeeded;
    }


    // The support hand has the weapon grip's break budget to itself. It
    // used to get what the weapon hand left over, and a plain tap while
    // strafing (5039 against 4996 left) tore the second hand off a
    // claymore; losing the support hand to a swing is not a disarm.
        auto PassiveRagdollEntry::supportGripImpulseBudget() const -> float
    {
        return mWeapon ? mWeapon->mLinearBreakImpulse : 0.0f;
    }


        void PassiveRagdollEntry::clearNativeSupportGrip(std::string_view reason)
    {
        if (mSupportGrip && mSupportGrip->clear())
        {
            ++mSupportGripTelemetry.mReleaseCount;
            // The second hand let go of the weapon (user 20 Dec: "swinging the spear around
            // quickly messes the grip up"; until now a release left no line).
            Log(Debug::Info) << "RAGDOLL_SUPPORT_GRIP release actor=" << getPtr().getCellRef().getRefId()
                             << " reason=" << reason << " count=" << mSupportGripTelemetry.mReleaseCount
                             << " stage=" << static_cast<int>(mWheel.stage())
                             << " weapon=" << (mWeapon ? mWeapon->mRecordId : std::string());
        }
        mSupportGripFrame.reset();
        mSupportGripPreStep.reset();
        mSupportGripTelemetry.mState = "inactive";
        mSupportGripTelemetry.mReason = reason;
        mSupportGripTelemetry.mAttached = false;
        mSupportGripTelemetry.mConstraintActive = false;
        mSupportGripTelemetry.mAuthoredGripReached = false;
        mSupportGripTelemetry.mStableSeconds = 0;
        mSupportGripTelemetry.mCaptureImpulse = 0;
        mSupportGripTelemetry.mAuthoredRemaining = 0;
        mSupportGripBroken = false;
        mSupportGripSawNotReady = false;
        mSupportGripApproachSeconds = 0.0f;
    }


        void PassiveRagdollEntry::clearWeaponSupportControl(const RagdollCore::WeaponSwingProfile& swing,
        const RagdollCore::RagdollProfile& profile)
    {
        if (!updateGraspCollisionFilters(false))
            failPoweredControl(__LINE__);
        if (mWeaponSupportActive && mLeftArm)
        {
            requestArmMotors(profile, *mLeftArm, swing, false);
            mLeftShoulderOpen = false;
        }
        if (mLeftArmTarget && mLeftArmTarget->mWeaponSupport && !mLeftArmTarget->mBrace)
            mLeftArmTarget.reset();
        mWeaponSupportActive = false;
    }


        auto PassiveRagdollEntry::sampleSupportGripGeometry(JPH::PhysicsSystem& physics) const -> std::optional<SupportGripGeometry>
    {
        if (!mSupportGripFrame)
            return std::nullopt;
        const auto& frame = *mSupportGripFrame;
        const auto& request = frame.mRequest;
        const std::array ids{ request.mFirstBody, request.mSecondBody };
        JPH::BodyLockMultiRead lock(physics.GetBodyLockInterface(), ids.data(), static_cast<int>(ids.size()));
        const auto* hand = lock.GetBody(0);
        const auto* weapon = lock.GetBody(1);
        if (!hand || !weapon || !hand->IsDynamic() || !weapon->IsDynamic()
            || !hand->IsInBroadPhase() || !weapon->IsInBroadPhase()
            || hand->GetShape() != frame.mHandShape.GetPtr()
            || weapon->GetShape() != frame.mWeaponShape.GetPtr()
            || request.mFirstLocalAnchor != -hand->GetShape()->GetCenterOfMass()
            || request.mSecondLocalAnchor != frame.mOffset * frame.mScale - weapon->GetShape()->GetCenterOfMass())
            return std::nullopt;
        SupportGripGeometry result;
        auto& value = result.mObservation;
        value.mFirstBody = request.mFirstBody;
        value.mSecondBody = request.mSecondBody;
        value.mFirstWorldAnchor = hand->GetCenterOfMassTransform() * request.mFirstLocalAnchor;
        value.mSecondWorldAnchor = weapon->GetCenterOfMassTransform() * request.mSecondLocalAnchor;
        value.mAnchorSeparation = JPH::Vec3(value.mSecondWorldAnchor - value.mFirstWorldAnchor).Length();
        value.mRelativeAnchorSpeed = (weapon->GetPointVelocity(value.mSecondWorldAnchor)
            - hand->GetPointVelocity(value.mFirstWorldAnchor)).Length();
        result.mHandCenter = hand->GetCenterOfMassPosition();
        result.mWeaponCenter = weapon->GetCenterOfMassPosition();
        const float inverseMass = hand->GetMotionProperties()->GetInverseMass()
            + weapon->GetMotionProperties()->GetInverseMass();
        if (!std::isfinite(inverseMass) || inverseMass <= 0
            || !std::isfinite(value.mAnchorSeparation) || !std::isfinite(value.mRelativeAnchorSpeed))
            return std::nullopt;
        result.mReducedMass = 1.0f / inverseMass;
        return result;
    }


        auto PassiveRagdollEntry::captureSupportGripFrame(JPH::PhysicsSystem& physics, float scale,
        JPH::Vec3Arg offset, JPH::Vec3Arg finalOffset,
        JPH::QuatArg rotation, JPH::Vec3Arg bend, bool candidateReady) -> bool
    {
        if (!mLeftArm || !mWeapon || !std::isfinite(scale) || scale <= 0
            || !Misc::Convert::toOsg(offset).valid() || !Misc::Convert::toOsg(bend).valid()
            || !std::isfinite(rotation.LengthSq()) || rotation.LengthSq() <= 0)
            return false;
        SupportGripFrame frame;
        frame.mScale = scale;
        frame.mOffset = offset;
        frame.mFinalOffset = finalOffset;
        frame.mRotation = rotation;
        frame.mBend = bend;
        frame.mCandidateReady = candidateReady;
        mSupportGripTelemetry.mAuthoredGripReached = candidateReady;
        auto& request = frame.mRequest;
        request.mFirstBody = mRagdoll->getBodyId(mLeftArm->mHand);
        request.mSecondBody = mRagdoll->getBodyId(mWeapon->mWeaponBody);
        request.mVelocitySolverSteps = sWeaponGripSolverSteps;
        request.mPositionSolverSteps = sWeaponGripSolverSteps;
        request.mConstraintPriority = 2;
        // GRIP-02 (10-09): the support hand also holds its turn on the
        // weapon (the animation's hand-on-weapon relation), so the weapon
        // cannot roll on the line between the two hands mid-cut and the
        // fist stays round the handle. The cut plan rolls a two-hander
        // past what the support wrist can twist: up to 1e7 the drive won
        // and the hand sat 140-160 degrees off mid-cut; at 1e8 it holds
        // within ~25 and the claymore and warhammer cut as fast (CONNECT-01).
        // OPENMW_RAGDOLL_GRIP_HOLD=0 = point only;
        // OPENMW_RAGDOLL_GRIP_HOLD_SPRING=torque,frequency,damping.
        static const auto gripHold_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GRIP_HOLD", 1.0f) > 0.0f; });
        static const auto& gripHold = gripHold_tuned.get();
        static const auto holdSpring_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> value{ 1.0e8f, 20.0f, 1.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GRIP_HOLD_SPRING"))
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            return value;
        });
        static const auto& holdSpring = holdSpring_tuned.get();
        if (gripHold && holdSpring[0] > 0.0f)
        {
            request.mHoldRelation = rotation.Normalized();
            request.mHoldTorque = holdSpring[0];
            request.mHoldFrequency = holdSpring[1];
            request.mHoldDamping = holdSpring[2];
        }
        const std::array ids{ request.mFirstBody, request.mSecondBody };
        JPH::BodyLockMultiRead lock(physics.GetBodyLockInterface(), ids.data(), static_cast<int>(ids.size()));
        const auto* hand = lock.GetBody(0);
        const auto* weapon = lock.GetBody(1);
        if (!hand || !weapon || !hand->IsDynamic() || !weapon->IsDynamic())
            return false;
        frame.mHandShape = hand->GetShape();
        frame.mWeaponShape = weapon->GetShape();
        request.mFirstLocalAnchor = -hand->GetShape()->GetCenterOfMass();
        if (!candidateReady)
        {
            const JPH::RVec3 handOrigin
                = hand->GetCenterOfMassTransform() * request.mFirstLocalAnchor;
            const JPH::Vec3 weaponAnchor
                = JPH::Vec3(weapon->GetInverseCenterOfMassTransform() * handOrigin);
            frame.mOffset = (weaponAnchor + weapon->GetShape()->GetCenterOfMass()) / scale;
        }
        request.mSecondLocalAnchor
            = frame.mOffset * scale - weapon->GetShape()->GetCenterOfMass();
        mSupportGripTelemetry.mAuthoredRemaining
            = (frame.mFinalOffset - frame.mOffset).Length() * scale;
        mSupportGripTelemetry.mFirstLocalAnchor = Misc::Convert::toOsg(request.mFirstLocalAnchor);
        mSupportGripTelemetry.mSecondLocalAnchor = Misc::Convert::toOsg(request.mSecondLocalAnchor);
        mSupportGripFrame = std::move(frame);
        return true;
    }


        void PassiveRagdollEntry::stepSupportGripAcquisition(JPH::PhysicsSystem& physics, float duration, std::uint64_t physicsStep,
        const RagdollCore::WeaponSwingProfile& swing, bool ready, bool hscGrip)
    {
        auto& telemetry = mSupportGripTelemetry;
        const auto geometry = sampleSupportGripGeometry(physics);
        if (!geometry)
        {
            clearNativeSupportGrip("body-or-shape-changed");
            mSupportGripBroken = true;
            mSupportGripSawNotReady = !mSupportGripReadySample;
            telemetry.mState = "blocked";
            return;
        }
        mSupportGripPreStep = *geometry;
        const auto& value = geometry->mObservation;
        telemetry.mObservationPhysicsStep = physicsStep;
        telemetry.mSolvedObservation = false;
        telemetry.mAnchorSeparation = value.mAnchorSeparation;
        telemetry.mRelativeAnchorSpeed = value.mRelativeAnchorSpeed;
        telemetry.mFirstWorldAnchor = Misc::Convert::toOsg(value.mFirstWorldAnchor);
        telemetry.mSecondWorldAnchor = Misc::Convert::toOsg(value.mSecondWorldAnchor);
        telemetry.mPreStepFirstWorldAnchor = telemetry.mFirstWorldAnchor;
        telemetry.mPreStepSecondWorldAnchor = telemetry.mSecondWorldAnchor;
        telemetry.mPreStepFirstCenter = Misc::Convert::toOsg(geometry->mHandCenter);
        telemetry.mPreStepSecondCenter = Misc::Convert::toOsg(geometry->mWeaponCenter);
        telemetry.mCaptureDistance = sSupportGripCaptureDistance;
        // The unconstrained IK hand can cross the authored socket once while
        // settling. Permit that bounded approach speed; the existing impulse
        // budget still rejects an unsafe capture, and the full blend interval
        // below still has to remain inside the one-unit capture radius.
        telemetry.mMaximumRelativeSpeed = 2.0f * sSupportGripCaptureDistance * swing.mBlendRate;
        telemetry.mAvailableImpulse = supportGripImpulseBudget();
        if (mSupportGrip && mSupportGrip->attached())
        {
            telemetry.mState = "attached";
            telemetry.mReason = "linked";
            return;
        }
        if (!mBuiltReady && mSupportGripDrawSettledSeconds < 0.8f)
        {
            // Hold off latching the 2H left-hand support constraint until the
            // ready rig settles so the left hand doesn't attach and immediately
            // yank back during weapon draw. If combat defers the full ready
            // rebuild past 0.8 s of ready samples, permit latching anyway so
            // the off-hand never fights unconstrained.
            telemetry.mState = "waiting-ready";
            telemetry.mReason = "draw-settling";
            return;
        }
        telemetry.mState = "acquiring";
        const auto refuse = [&](std::string_view reason) {
            telemetry.mReason = reason;
            telemetry.mStableSeconds = 0;
            ++telemetry.mRefusalCount;
        };
        if (!ready)
            return refuse("not-ready");
        if (!std::isfinite(duration) || duration <= 0 || !std::isfinite(swing.mBlendRate) || swing.mBlendRate <= 0)
            return refuse("invalid-capture-timing");
        telemetry.mCaptureImpulse = geometry->mReducedMass
            * (value.mRelativeAnchorSpeed + value.mAnchorSeparation / duration);
        if (value.mAnchorSeparation > sSupportGripCaptureDistance)
        {
            // The latched anchor is where the hand was when the frame was
            // captured. A hand that has since left it never comes back to
            // that stale point by itself: a grip broken once stayed
            // "too-far" for the rest of the session, 16 to 60 units off
            // the weapon. Drop the frame so the next step latches the
            // hand's present relation and walks it to the authored grip.
            refuse("too-far");
            mSupportGripFrame.reset();
            mSupportGripPreStep.reset();
            return;
        }
        const bool capturingCurrentRelation
            = !mSupportGripFrame->mCandidateReady && (telemetry.mAcquireCount == 0 || hscGrip);
        if (!capturingCurrentRelation && value.mRelativeAnchorSpeed > telemetry.mMaximumRelativeSpeed)
            return refuse("too-fast");
        if (telemetry.mCaptureImpulse > telemetry.mAvailableImpulse)
            return refuse("impulse-budget");
        if (!capturingCurrentRelation)
        {
            telemetry.mStableSeconds += duration;
            if (telemetry.mStableSeconds < 1.0f / swing.mBlendRate)
            {
                telemetry.mReason = "stabilizing";
                return;
            }
        }
        if (!mSupportGrip)
            mSupportGrip = std::make_unique<RagdollCore::SupportGrip>(physics);
        const float budgetSpeed = std::max(0.0f, telemetry.mAvailableImpulse / geometry->mReducedMass
            - value.mAnchorSeparation / duration);
        const RagdollCore::SupportGripAcquisitionLimits limits{
            sSupportGripCaptureDistance,
            capturingCurrentRelation ? budgetSpeed : std::min(telemetry.mMaximumRelativeSpeed, budgetSpeed) };
        const auto result = mSupportGrip->acquire(mSupportGripFrame->mRequest, limits);
        if (result == RagdollCore::SupportGripAcquireResult::Acquired)
        {
            ++telemetry.mAcquireCount;
            telemetry.mAttached = true;
            telemetry.mState = "attached";
            telemetry.mReason = "captured";
        }
        else
            refuse("capture-rejected");
    }


        auto PassiveRagdollEntry::advanceSupportGripAnchor(JPH::PhysicsSystem& physics, float duration,
        const RagdollCore::WeaponSwingProfile& swing) -> bool
    {
        if (!mSupportGrip || !mSupportGrip->attached() || !mSupportGripFrame)
            return false;
        auto& frame = *mSupportGripFrame;
        const auto geometry = sampleSupportGripGeometry(physics);
        const auto handPosition
            = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody);
        const auto weaponPosition
            = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mWeaponBody);
        const auto weaponRotation
            = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mWeaponBody);
        if (!geometry || !handPosition || !weaponPosition || !weaponRotation)
            return false;
        const JPH::RVec3 primaryGrip
            = *weaponPosition + *weaponRotation * (weaponHandPoint() * frame.mScale);
        const float primaryError = JPH::Vec3(primaryGrip - *handPosition).Length();
        // Retain a quarter of the strict one-unit grip bound for the next
        // solver step while allowing the physical hand to make progress.
        const float controlTolerance = 0.75f * sSupportGripCaptureDistance;
        // Both grips bound the walk. Bounded by the weapon hand alone, the
        // anchor kept advancing toward a point the support arm could not
        // reach in a dragged pose, and the support joint itself opened by
        // 0.15 units a step to 1.1 (spear, wide grip). The support joint
        // trails a walking anchor by about half a unit in ordinary use, so
        // it stops the walk past the tolerance instead of scaling it: a
        // proportional bound made a 37-unit walk miss its two seconds.
        const bool strained = geometry->mObservation.mAnchorSeparation > controlTolerance;
        // Under the tip controller the weapon drive holds the weapon hand's
        // grip slightly open, and the walk back to the authored grip never
        // ran: a spear's support hand stayed where a drag had slid it and
        // held the shaft low for the rest of the case (G4, G5).
        // In the guard the walk back runs even while strained: backpedalling
        // kept a staff's grip strained and its support hand stayed at the hip
        // where a sweep had slid it, the tip near the floor (G4 99 units).
        const bool hscDriven = mHscActive && mHscWorldRotation.has_value();
        const bool guardWalk = hscDriven
            && (mWheel.stage() == RagdollCore::WheelStage::Guard
                || mWheel.stage() == RagdollCore::WheelStage::Recover);
        const float maximumStep = 2.0f * sSupportGripCaptureDistance * swing.mBlendRate * duration;
        const float availableStep = strained && !guardWalk ? 0.0f
            : hscDriven ? maximumStep
                        : std::max(0.0f, controlTolerance - primaryError);
        // Only in a dragged swing or an active HSC wind-up/cut, where the
        // strain is geometric. In a native clip attack it is a transient of
        // force, and moving the anchor under it added to the separation it
        // was reacting to (spear thrust 1.13).
        const bool activeSlide = (mSwingMotorsActive && mSwingArmIsRight && !mAnimationAttackMotors)
            || (hscDriven
                && (mWheel.stage() == RagdollCore::WheelStage::Wind
                    || mWheel.stage() == RagdollCore::WheelStage::Cut));
        if (strained && activeSlide)
        {
            // A hand slides along a shaft it can no longer reach. A
            // dragged swing can carry a wide grip's far point past the
            // support arm's length; a fixed point there can only stretch
            // (spear, 1.1 units with the anchor already at rest). Slide
            // the anchor back toward the weapon hand at the walking speed,
            // never closer than a hand's width, and let the walk below
            // take it out again when the joint has closed.
            const JPH::Vec3 toPrimary = weaponHandPoint() - frame.mOffset;
            const float minimumSpacing = 8.0f / frame.mScale;
            if (toPrimary.Length() > minimumSpacing + maximumStep / frame.mScale)
            {
                frame.mOffset += toPrimary.Normalized() * (maximumStep / frame.mScale);
                frame.mCandidateReady = false;
            }
        }
        else if (frame.mCandidateReady)
        {
            mSupportGripTelemetry.mAuthoredGripReached = true;
            return true;
        }
        const JPH::Vec3 remaining = frame.mFinalOffset - frame.mOffset;
        mSupportGripTelemetry.mAuthoredRemaining = remaining.Length() * frame.mScale;
        const float localStep = std::min(availableStep, maximumStep) / frame.mScale;
        // GRIP-04 (10-31, user: "sometimes the left hand doesnt attach to
        // the weapon handle correctly"): the walk counted as arrived within
        // the hand's bounding radius (~9 units) and then stopped for good.
        // A grip latched from afar (every re-grip after a draw or a lost
        // grip) stayed a hand's width along the handle from its place for
        // the rest of the session: 8.7-9.0 units on the claymore,
        // warhammer and battle axe in GRIP-01; a grip latched near it sat
        // on it. It now walks on to the capture distance.
        // OPENMW_RAGDOLL_GRIP_SEAT=0 = the hand radius.
        static const auto gripSeat_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GRIP_SEAT", 1.0f) > 0.0f; });
        static const auto& gripSeat = gripSeat_tuned.get();
        const auto handBounds = frame.mHandShape->GetLocalBounds();
        const float handRadius = gripSeat ? 0.0f : 0.5f * (handBounds.mMax - handBounds.mMin).Length();
        if (!strained)
            frame.mCandidateReady = remaining.Length() * frame.mScale
                <= std::max(sSupportGripCaptureDistance, handRadius);
        // Once reached it stays reported: a later slide is a response to
        // load, not a grip that never formed.
        mSupportGripTelemetry.mAuthoredGripReached
            = mSupportGripTelemetry.mAuthoredGripReached || frame.mCandidateReady;
        if (!frame.mCandidateReady && !remaining.IsNearZero() && localStep > 0)
            frame.mOffset += remaining.Normalized() * localStep;
        mSupportGripTelemetry.mAuthoredRemaining
            = (frame.mFinalOffset - frame.mOffset).Length() * frame.mScale;
        frame.mRequest.mSecondLocalAnchor
            = frame.mOffset * frame.mScale - frame.mWeaponShape->GetCenterOfMass();
        mSupportGripTelemetry.mSecondLocalAnchor
            = Misc::Convert::toOsg(frame.mRequest.mSecondLocalAnchor);
        return mSupportGrip->setSecondLocalAnchor(frame.mRequest.mSecondLocalAnchor);
    }


        void PassiveRagdollEntry::observeSupportGripAfterStep(std::uint64_t physicsStep, const RagdollCore::WeaponSwingProfile& swing,
        const RagdollCore::RagdollProfile& profile)
    {
        if (!mSupportGrip || !mSupportGrip->attached() || !mWeapon)
            return;
        auto& telemetry = mSupportGripTelemetry;
        telemetry.mAvailableImpulse = supportGripImpulseBudget();
        const auto result = mSupportGrip->releaseIfOverloaded(telemetry.mAvailableImpulse);
        if (!result)
        {
            clearNativeSupportGrip("invalid-solved-observation");
            mSupportGripBroken = true;
            mSupportGripSawNotReady = !mSupportGripReadySample;
            telemetry.mState = "blocked";
            clearWeaponSupportControl(swing, profile);
            return;
        }
        const auto& value = result->mObservation;
        telemetry.mObservationPhysicsStep = physicsStep;
        telemetry.mLastImpulsePhysicsStep = physicsStep;
        telemetry.mSolvedObservation = true;
        telemetry.mAnchorSeparation = value.mAnchorSeparation;
        telemetry.mRelativeAnchorSpeed = value.mRelativeAnchorSpeed;
        telemetry.mFirstWorldAnchor = Misc::Convert::toOsg(value.mFirstWorldAnchor);
        telemetry.mSecondWorldAnchor = Misc::Convert::toOsg(value.mSecondWorldAnchor);
        telemetry.mConstraintActive = value.mConstraintActive && !result->mReleased;
        telemetry.mLinearImpulse = value.mImpulseOnSecond.Length();
        telemetry.mImpulseOnSecond = Misc::Convert::toOsg(value.mImpulseOnSecond);
        if (mSupportGripPreStep)
        {
            const auto& before = *mSupportGripPreStep;
            telemetry.mFirstAngularImpulse = Misc::Convert::toOsg(
                JPH::Vec3(before.mObservation.mFirstWorldAnchor - before.mHandCenter).Cross(-value.mImpulseOnSecond));
            telemetry.mSecondAngularImpulse = Misc::Convert::toOsg(
                JPH::Vec3(before.mObservation.mSecondWorldAnchor - before.mWeaponCenter).Cross(value.mImpulseOnSecond));
        }
        if (result->mReleased)
        {
            ++telemetry.mReleaseCount;
            ++telemetry.mBreakCount;
            telemetry.mAttached = false;
            telemetry.mState = "broken";
            telemetry.mReason = "combined-impulse-budget";
            telemetry.mStableSeconds = 0;
            mSupportGripBroken = true;
            mSupportGripSawNotReady = !mSupportGripReadySample;
            clearWeaponSupportControl(swing, profile);
        }
    }


        void PassiveRagdollEntry::updateWeaponSupport(JPH::PhysicsSystem& physics, float duration, std::uint64_t physicsStep,
        const RagdollCore::WeaponSwingProfile& swing,
        const RagdollCore::RagdollProfile& profile)
    {
        const bool supportMode = mControllerOutput
            && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        // NPCs too with OPENMW_RAGDOLL_NPC_SUPPORT=1 (ARMS-01: an NPC's
        // support hand left the warhammer and hung behind the back).
        static const auto npcSupport_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_SUPPORT");
            return (text && std::atoi(text) != 0) || npcParity();
        });
        static const auto& npcSupport = npcSupport_tuned.get();
        // A re-seat with two hands on the hilt lets the left go: the grip loop
        // held a claymore flipped half a turn in both hands (running back-left
        // in its backhand wind-up: 160-179 deg off for 1.5 s, the wrists open
        // and the drive full did not undo it, REPLAY-08 0525 #2). It
        // re-grips as after a draw. Only when the arms fight over the hilt
        // (mReseatTwisted): let go for a hand a little off its place, the
        // grip test counted a lost grip (GRIP-01 claymore, 14 units and 32
        // deg in a return). OPENMW_RAGDOLL_HSC_RESEAT_RELEASE=0 = off.
        static const auto reseatRelease_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_RESEAT_RELEASE", 1.0f) > 0.0f; });
        static const auto& reseatRelease = reseatRelease_tuned.get();
        const bool reseatLetGo = reseatRelease && mHscActive && mReseatTime > 0.0f && mReseatTwisted;
        checkGrip();
        reconcileMurderGrip(physics);
        // A half-sword or murder-stroke grip (GRIP-05) puts the support
        // hand on any long blade, one-handed ones too.
        const bool halfSword = halfSwordGrip() || mMurder.has_value();
        const bool wanted = (npcSupport || getPtr() == MWMechanics::getPlayer()) && mPowered
            && mWeapon && mWeapon->mAttached && (mWeapon->mTwoHanded || halfSword) && mLeftArm
            && mCurrentPhysicsPoseCaptured && mMotorTargetCaptured && supportMode
            && (getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
                // A sheathe keeps the grip while the weapon drive fades
                // (released in one step, the claymore's hand jumped 1.55
                // against a run p99 of 1.5: HANDOFF-01).
                || (mWeaponDriveRamp > 0.0f && mSupportGrip && mSupportGrip->attached()));
        const auto clearSupport = [&] {
            clearNativeSupportGrip(mSupportGripScaleInvalidated ? "scale-invalidated" : "ineligible");
            // A sheathe ends the hold: the next draw grips like the first one
            // (capture the hand's relation, then walk it to the authored
            // grip). Held to the strict re-grip checks, the support hand
            // never regripped after a redraw in 17 of 25 two-handed stress
            // cases on the approved build, the rest after 1.3-4 s (spec 7.2:
            // 0.5 s; the user's "left hand detaches after drawing").
            mSupportGripTelemetry.mAcquireCount = 0;
            mSupportGripDrawSettledSeconds = 0.0f;
            mSupportBehindTrap = {};
            clearWeaponSupportControl(swing, profile);
        };
        if (mSupportGripResetPending)
        {
            clearNativeSupportGrip("animation-binding-changed");
            mSupportGripResetPending = false;
        }
        bool matchingWeapon = true;
        if (mSupportGripEnabled && mWeapon)
        {
            const auto& inventory = getPtr().getClass().getInventoryStore(getPtr());
            const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            matchingWeapon = equipped != inventory.end()
                && equipped->getCellRef().getRefId().serializeText() == mWeapon->mRecordId;
        }
        const bool nativeEligible = !mSupportGripEnabled
            || (matchingWeapon && !mSupportGripScaleInvalidated && !mPoweredControlFailureLine
                && profile.mActiveController.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot
                && mRagdoll->isRootKinematic() && !getPtr().getClass().getCreatureStats(getPtr()).isDead());
        if (!wanted || !nativeEligible)
        {
            clearSupport();
            return;
        }
        const auto& authored = mMotorTargetPose.mBodyTransforms;
        const auto& measured = mCurrentPhysicsPose.mBodyTransforms;
        if (mWeapon->mWeaponBody >= authored.size() || mWeapon->mWeaponBody >= measured.size()
            || mLeftArm->mHand >= authored.size() || mLeftArm->mElbow >= authored.size()
            || mLeftArm->mShoulder >= authored.size())
        {
            clearSupport();
            return;
        }
        const auto weaponPosition = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mWeaponBody);
        const auto weaponRotation = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mWeaponBody);
        const auto worldUnit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!weaponPosition || !weaponRotation || !worldUnit)
        {
            clearSupport();
            return;
        }
        // The filter-only control follows the current authored relation.
        // The opt-in point grip instead latches the ready relation below:
        // both its passive anchor and bounded IK target stay fixed there.
        const auto& reference = authored[mWeapon->mWeaponBody];
        const auto& hand = authored[mLeftArm->mHand];
        JPH::Vec3 offset = reference.mRotation.Conjugated()
            * (hand.mTranslation - reference.mTranslation);
        JPH::Quat rotation = reference.mRotation.Conjugated() * hand.mRotation;
        JPH::Vec3 bend = reference.mRotation.Conjugated()
            * (authored[mLeftArm->mElbow].mTranslation
                - (authored[mLeftArm->mShoulder].mTranslation + hand.mTranslation) * 0.5f);
        // Under hand control the grip need not wait for the draw clip's
        // ready pose (0.35 s of the 0.48 s re-grip, GRIP-01): hand control
        // already holds the weapon, and the grip relation is the one last
        // seen ready on this weapon.
        static const auto hscGripEarly_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_GRIP", 1.0f) > 0.0f; });
        static const auto& hscGripEarly = hscGripEarly_tuned.get();
        const bool earlyGrip = hscGripEarly && mHscActive && mHscWorldRotation && !mSupportGripReadySample
            && mSupportReadyRelation && mSupportReadyRelation->mRecordId == mWeapon->mRecordId
            && mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle;
        if (mSupportGripReadySample)
            mSupportReadyRelation = SupportReadyRelation{ mWeapon->mRecordId, offset, rotation, bend };
        else if (earlyGrip)
        {
            offset = mSupportReadyRelation->mOffset;
            rotation = mSupportReadyRelation->mRotation;
            bend = mSupportReadyRelation->mBend;
        }
        bool gripReady = mSupportGripReadySample || earlyGrip;
        // GRIP-05 half-sword: the support hand takes the blade `blade share`
        // of the way from the weapon hand to the tip (weapon-body frame:
        // the weapon hand sits at -mCenterFromHand), turned as the weapon
        // hand is; no ready pose to wait for (one-handers have none).
        if (halfSword)
        {
            // The murder-stroke's support hand: further up the reversed
            // blade, toward the tip (the weapon body's frame is the normal
            // grip's hand frame, so the normal geometry places it).
            offset = weaponPointAlongBlade(
                (mMurder ? gripMurderSettings()[2] : gripHalfSettings()[1]) * normalTipDistance());
            if ((!mWeapon->mTwoHanded || mMurder) && mRightArm)
                rotation = reference.mRotation.Conjugated() * authored[mRightArm->mHand].mRotation;
            if (mMurder)
                rotation = (mMurderTurn.Conjugated() * rotation).Normalized();
            gripReady = mHscActive && mHscWorldRotation;
        }
        // The animation's own hand-on-weapon relation, before the passive
        // grip below replaces it with the latched physical anchor.
        const JPH::Vec3 authoredOffset = offset;
        const JPH::Quat authoredRotation = rotation;
        const JPH::Vec3 authoredBend = bend;
        // Whether the passive grip supplied the hand's relation this step.
        // Without it (broken, waiting for a ready pose, re-latching) the
        // arm is still driven to the authored grip below. It used to be
        // released instead, so every interval without the constraint was
        // an interval with a limp support arm swinging beside the weapon.
        bool latched = false;
        // Two-handed grip under hand control (roadmap 2026-10-04, item 5):
        // the support hand pivots on the handle - the grip joint is a point,
        // and the wrist now goes with it instead of holding the authored
        // hand angle against it; the left arm aims at the grip on the
        // weapon hand control has planned (the weapon drive's goal), not on
        // the weapon as measured, so both arms move toward one weapon
        // instead of the left one chasing where the right one has been;
        // and a lost grip re-latches in about 0.2 s (0.08 s rearm, 0.12 s
        // approach) instead of 0.9. OPENMW_RAGDOLL_HSC_GRIP=0 = build 37's.
        static const auto hscGripSetting_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_HSC_GRIP", 1.0f) > 0.0f; });
        static const auto& hscGripSetting = hscGripSetting_tuned.get();
        const bool hscGrip = hscGripSetting && mHscActive && mHscWorldRotation;
        // The content records do not define a second-hand socket, but the
        // original two-handed ready animation defines a point on the grip.
        // A powered arm can be shorter than that rendered animation chain.
        // Project that point onto the authored grip segment. The passive
        // grip first captures the measured hand relation, then advances
        // its weapon-side anchor toward this reachable point under the
        // existing impulse budget.
        const auto reachableOffset = [&](JPH::Vec3 target) -> std::optional<JPH::Vec3> {
            const auto shoulderPosition
                = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
            const auto elbowPosition
                = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mElbow);
            const auto handPosition
                = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
            if (!shoulderPosition || !elbowPosition || !handPosition)
                return std::nullopt;
            const float measuredReach = JPH::Vec3(*elbowPosition - *shoulderPosition).Length()
                + JPH::Vec3(*handPosition - *elbowPosition).Length();
            const float reachLimit = std::max(0.0f, measuredReach - sSupportGripCaptureDistance);
            const float scale = mExperimentalUniformScale;
            const JPH::Vec3 primaryOffset = weaponHandPoint();
            // Reach is judged on the weapon where the stance puts
            // it, from the shoulder where it physically is (model
            // space, scaled to world units). Judged on the measured
            // weapon, a staff that had not yet been raised to its
            // diagonal stance had its far grip point out of reach,
            // the point was pulled in beside the weapon hand, and
            // two hands a palm apart then held the staff upright
            // at the hip with no leverage to ever raise it.
            const auto& physicalShoulder = measured[mLeftArm->mShoulder];
            const JPH::Vec3 primaryGrip = reference.mTranslation + reference.mRotation * primaryOffset;
            const JPH::Vec3 authoredGrip = reference.mTranslation + reference.mRotation * target;
            const JPH::Vec3 fromShoulder = (primaryGrip - physicalShoulder.mTranslation) * scale;
            const JPH::Vec3 authoredSegment = (authoredGrip - primaryGrip) * scale;
            float authoredWeight = 1.0f;
            const float authoredDistance
                = (authoredGrip - physicalShoulder.mTranslation).Length() * scale;
            if (authoredDistance > reachLimit && !authoredSegment.IsNearZero())
            {
                const float a = authoredSegment.LengthSq();
                const float b = 2.0f * fromShoulder.Dot(authoredSegment);
                const float c = fromShoulder.LengthSq() - reachLimit * reachLimit;
                const float discriminant = b * b - 4.0f * a * c;
                if (std::isfinite(discriminant) && discriminant >= 0)
                {
                    const float root = (-b + std::sqrt(discriminant)) / (2.0f * a);
                    authoredWeight = std::clamp(root, 0.0f, 1.0f);
                    target = primaryOffset + (target - primaryOffset) * authoredWeight;
                }
                else
                {
                    authoredWeight = 0.0f;
                    target = primaryOffset;
                }
            }
            mSupportGripTelemetry.mAuthoredWeight = authoredWeight;
            mSupportGripTelemetry.mAuthoredDistance = authoredDistance;
            mSupportGripTelemetry.mReachLimit = reachLimit;
            return target;
        };
        // GRIP-04 (10-31): the reachable point was judged once, when the
        // frame was latched, and kept. Latched in a passing pose - the draw
        // clip still carrying the weapon up from the hip, a body leaning out
        // of a snap cut - the arm read as short and the point sat 4-7 units
        // along the handle from the animation's grip for the rest of the
        // session (GRIP-01 redraw: claymore 6.5, warhammer 7.7, battle axe
        // 6.9). In the ready stance it is judged again each step and the
        // anchor walks to a point more than a unit nearer the animation's.
        // OPENMW_RAGDOLL_GRIP_SEAT=0 = judged once.
        static const auto gripRejudge_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GRIP_SEAT", 1.0f) > 0.0f; });
        static const auto& gripRejudge = gripRejudge_tuned.get();
        // Keep the Jolt point tether attached throughout 1st-person swings
        // and thrusts (stepK2Wheel already fits the planned pose inside both
        // shoulders' reach). Release only as an emergency valve if an external
        // blow/snag stretches the physical support socket well past reach AND
        // pulls the joint open past 1.25x capture tolerance.
        const bool firstPersonSupport = getPtr() == MWMechanics::getPlayer()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
        bool fpSwingOutOfReach = false;
        if (hscGrip && firstPersonSupport && mSupportGrip && mSupportGrip->attached() && mSupportGripFrame
            && (mWheel.stage() == RagdollCore::WheelStage::Wind
                || mWheel.stage() == RagdollCore::WheelStage::Cut))
        {
            const auto shoulderWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
            const auto elbowWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mElbow);
            const auto handWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
            const auto geom = sampleSupportGripGeometry(physics);
            if (shoulderWorld && elbowWorld && handWorld && geom)
            {
                const float leftReach = JPH::Vec3(*elbowWorld - *shoulderWorld).Length()
                    + JPH::Vec3(*handWorld - *elbowWorld).Length();
                const JPH::RVec3 physicalSupport
                    = *weaponPosition + *weaponRotation * (mSupportGripFrame->mOffset * mSupportGripFrame->mScale);
                fpSwingOutOfReach = JPH::Vec3(physicalSupport - *shoulderWorld).Length() > 1.15f * leftReach
                    && geom->mObservation.mAnchorSeparation > 1.25f * sSupportGripCaptureDistance;
            }
        }
        if (!mBuiltReady && gripReady)
            mSupportGripDrawSettledSeconds += duration;
        else if (mBuiltReady)
            mSupportGripDrawSettledSeconds = 0.0f;
        const bool fpSwingFree = fpSwingOutOfReach;
        // Detect and break two-handed behind-the-back barbell locks (especially
        // wide-grip spears and staves): when the shaft or support hand ends up
        // behind the torso, release the closed Jolt point constraint, block
        // re-latching behind the back, and route the left arm around the outside
        // of the left shoulder back to the front of the chest.
        std::optional<JPH::Vec3> chestForward;
        const auto torsoPos = mTorsoBodyIndex
            ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mTorsoBodyIndex)
            : std::nullopt;
        const auto torsoRot = mTorsoBodyIndex
            ? mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex)
            : std::nullopt;
        if (torsoPos && torsoRot)
        {
            JPH::Vec3 fwd = *torsoRot * mTorsoLocalForward;
            fwd.SetZ(0.0f);
            if (!fwd.IsNearZero())
                chestForward = fwd.Normalized();
        }
        const auto leftShoulderWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
        const auto leftHandWorld = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mHand);
        const auto rightHandWorld = mRightArm
            ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand)
            : std::nullopt;
        RagdollCore::SupportBehindTrapDecision behindTrap;
        if (armRouteSettings()[0] > 0.0f && chestForward && torsoPos && leftHandWorld)
        {
            const float probeScale = mSupportGripFrame ? mSupportGripFrame->mScale
                : mSupportGripEnabled                  ? mExperimentalUniformScale
                                                       : worldUnit->Length();
            const JPH::Vec3 probeOffset = mSupportGripFrame ? mSupportGripFrame->mOffset : authoredOffset;
            const JPH::RVec3 probeSupportPoint = *weaponPosition + *weaponRotation * (probeOffset * probeScale);
            RagdollCore::SupportBehindTrapInput trapIn;
            trapIn.mTwoHandWeapon = mWeapon && mWeapon->mTwoHanded;
            trapIn.mWideGrip = mWeapon && mWeapon->mWideSpearGrip;
            trapIn.mResting = mAttackStage == AttackStage::Guard || mAttackStage == AttackStage::Recover;
            trapIn.mRightArmRouting = mArmRouting;
            trapIn.mReseatActive = mHscActive && mReseatTime > 0.0f;
            trapIn.mSupportAttached = mSupportGrip && mSupportGrip->attached();
            trapIn.mLeftHandDepth = JPH::Vec3(*leftHandWorld - *torsoPos).Dot(*chestForward);
            trapIn.mRightHandDepth = rightHandWorld
                ? JPH::Vec3(*rightHandWorld - *torsoPos).Dot(*chestForward)
                : 0.0f;
            trapIn.mSupportPointDepth = JPH::Vec3(probeSupportPoint - *torsoPos).Dot(*chestForward);
            const bool wasLeftRouting = mSupportBehindTrap.mLeftRouting;
            behindTrap = RagdollCore::stepSupportBehindTrap(trapIn, mSupportBehindTrap, duration);
            if (mSupportBehindTrap.mLeftRouting != wasLeftRouting)
                Log(Debug::Info) << "RAGDOLL_ARM_ROUTE actor=" << getPtr().getCellRef().getRefId()
                                 << " side=left on=" << mSupportBehindTrap.mLeftRouting
                                 << " hand_depth=" << trapIn.mLeftHandDepth
                                 << " point_depth=" << trapIn.mSupportPointDepth
                                 << " stage=" << static_cast<int>(mAttackStage) << " mode="
                                 << (mControllerOutput ? static_cast<int>(mControllerOutput->mMode) : -1);
        }
        else
            mSupportBehindTrap = {};
        const bool releaseSupportConstraint = fpSwingFree || reseatLetGo || behindTrap.mReleaseGrip;
        if (releaseSupportConstraint && mSupportGrip && mSupportGrip->attached())
            clearNativeSupportGrip(behindTrap.mReleaseGrip ? "arm-behind"
                                   : reseatLetGo           ? "reseat-twisted"
                                                           : "fp-swing-plane");
        else if (behindTrap.mBlockAcquire && mSupportGripFrame && !(mSupportGrip && mSupportGrip->attached()))
            clearNativeSupportGrip("arm-behind-wait");
        if (mSupportGripEnabled && !releaseSupportConstraint && !behindTrap.mBlockAcquire)
          [&] {
            if (mSupportGripBroken)
            {
                mSupportGripBrokenSeconds += duration;
                if (!gripReady)
                    mSupportGripSawNotReady = true;
                else if (mSupportGripSawNotReady)
                    clearNativeSupportGrip("ready-cycle-rearmed");
                else if (mSupportGripBrokenSeconds >= (hscGrip ? 0.08f : 0.5f))
                    clearNativeSupportGrip("timed-rearm");
                if (mSupportGripBroken)
                    return;
            }
            mSupportGripBrokenSeconds = 0.0f;
            if (!mSupportGrip || !mSupportGrip->attached())
            {
                if (!gripReady)
                {
                    mSupportGripTelemetry.mState = "waiting";
                    mSupportGripTelemetry.mReason = "authored-ready-pose";
                    return;
                }
                if (!mSupportGripFrame)
                {
                    const auto reachable = reachableOffset(offset);
                    if (!reachable)
                        return;
                    offset = *reachable;
                    const float scale = mExperimentalUniformScale;

                    const auto& physicalWeapon = measured[mWeapon->mWeaponBody];
                    const auto& physicalHand = measured[mLeftArm->mHand];
                    const JPH::Vec3 candidateOffset = physicalWeapon.mRotation.Conjugated()
                        * (physicalHand.mTranslation - physicalWeapon.mTranslation);
                    const bool candidateReady = (offset - candidateOffset).IsNearZero();
                    // The arm is already being driven to the physical handle.
                    // Let it carry the hand onto the shaft/hilt before
                    // latching so we never weld the point constraint in
                    // midair perpendicular to the handle, while still
                    // capturing along-shaft offsets on wide polearms.
                    const JPH::Vec3 delta = candidateOffset - offset;
                    const float approach = delta.Length() * scale;
                    const JPH::Vec3 bladeAxis = mWeapon->mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY());
                    const float perpFromGripLine
                        = (delta - bladeAxis * delta.Dot(bladeAxis)).Length() * scale;
                    const bool holdOffHandle
                        = perpFromGripLine > 4.5f && mSupportGripApproachSeconds < (hscGrip ? 0.45f : 0.65f);
                    const float hscApproachTimeout
                        = (mWeapon && mWeapon->mWideSpearGrip && approach > 10.0f) ? 0.32f : 0.16f;
                    const bool holdApproach
                        = approach > 8.0f && mSupportGripApproachSeconds < (hscGrip ? hscApproachTimeout : 0.4f);
                    if (holdOffHandle || holdApproach)
                    {
                        mSupportGripApproachSeconds += duration;
                        mSupportGripTelemetry.mState = "approaching";
                        mSupportGripTelemetry.mReason = holdOffHandle ? "off-handle" : "authored-grip";
                        return;
                    }
                    if (!captureSupportGripFrame(
                            physics, scale, candidateOffset, offset, rotation, bend, candidateReady))
                        return;
                }
            }
            stepSupportGripAcquisition(physics, duration, physicsStep, swing, gripReady, hscGrip);
            if (!mSupportGripFrame)
                return;
            // K2_HAFT_GRIP's slide owns a spear's or staff's support point:
            // the rejudge below snapped every slid unit back to the
            // authored grip, each step, and re-seated the anchor each time
            // (11-07: the slide never moved past 1 u; the steel spear's
            // chop ran at 39% of its kind's turn, 100% with the slide off).
            const bool haftSlides = hscGrip && !halfSword && hscStriker().mWideSpearGrip
                && k2HaftGripSettings().mShare > 0.0f;
            if (gripRejudge && !haftSlides && mSupportGripReadySample && mSupportGrip && mSupportGrip->attached())
            {
                auto& frame = *mSupportGripFrame;
                const auto reachable = reachableOffset(authoredOffset);
                // Only toward the animation's grip: judged both ways, a body
                // leaning out of a cut read short for a step and sent the
                // point 6 units (claymore) to 22 (staff) up the handle.
                if (reachable
                    && ((*reachable - authoredOffset).Length() + sSupportGripCaptureDistance / frame.mScale
                        < (frame.mFinalOffset - authoredOffset).Length()))
                {
                    frame.mFinalOffset = *reachable;
                    frame.mCandidateReady = false;
                }
            }
            // K2_HAFT_GRIP (ragdollcore wheeloutput haftGripTarget): on a
            // long haft under hand control the support point slides along
            // it toward the support shoulder; the anchor's walk below
            // carries it there.
            if (hscGrip && !halfSword && hscStriker().mWideSpearGrip && mSupportGrip && mSupportGrip->attached())
            {
                const RagdollCore::HaftGripSettings& slide = k2HaftGripSettings();
                const auto& physicalWeapon = measured[mWeapon->mWeaponBody];
                const auto& shoulder = measured[mLeftArm->mShoulder];
                if (slide.mShare > 0.0f)
                {
                    auto& frame = *mSupportGripFrame;
                    const JPH::Vec3 primary = weaponHandPoint();
                    const JPH::Vec3 shoulderLocal = physicalWeapon.mRotation.Conjugated()
                        * (shoulder.mTranslation - physicalWeapon.mTranslation);
                    const float reach = (measured[mLeftArm->mElbow].mTranslation - shoulder.mTranslation).Length()
                        + (measured[mLeftArm->mHand].mTranslation - measured[mLeftArm->mElbow].mTranslation).Length();
                    const JPH::Vec3 along = authoredOffset - primary;
                    const float authoredSpacing = along.Length();
                    if (authoredSpacing > 1e-3f)
                    {
                        const JPH::Vec3 axis = along / authoredSpacing;
                        const float butt = mWeapon->mLength / std::max(frame.mScale, 1e-3f)
                            - std::max(mWeapon->tipDistanceFromHand(), 0.0f) / std::max(frame.mScale, 1e-3f)
                            - 3.0f;
                        float target = RagdollCore::haftGripTarget(
                            slide, primary, authoredOffset, shoulderLocal, reach, butt);
                        // Never slide the spear/staff support anchor behind the torso plane:
                        // after a clash or quick turn, nearest-to-shoulder on the shaft can sit
                        // behind the back and drag the left hand into a two-handed barbell lock.
                        if (chestForward && torsoPos)
                        {
                            const JPH::RVec3 candidateWorld
                                = *weaponPosition + *weaponRotation * ((primary + axis * target) * frame.mScale);
                            if (JPH::Vec3(candidateWorld - *torsoPos).Dot(*chestForward) < 0.0f)
                                target = std::min(target, authoredSpacing);
                        }
                        const float current = (frame.mFinalOffset - primary).Dot(axis);
                        const float next = RagdollCore::haftGripStep(
                            current, target, slide.mSpeed / std::max(frame.mScale, 1e-3f), duration);
                        const JPH::Vec3 wanted = primary + axis * next;
                        if ((wanted - frame.mFinalOffset).Length() * frame.mScale > 0.05f)
                        {
                            frame.mFinalOffset = wanted;
                            frame.mCandidateReady = false;
                        }
                    }
                }
            }
            if (mSupportGrip && mSupportGrip->attached()
                && !advanceSupportGripAnchor(physics, duration, swing))
            {
                clearNativeSupportGrip("anchor-advance-failed");
                return;
            }
            offset = mSupportGripFrame->mOffset;
            rotation = mSupportGripFrame->mRotation;
            bend = mSupportGripFrame->mBend;
            latched = true;
          }();
        if (!latched)
        {
            offset = reachableOffset(authoredOffset).value_or(authoredOffset);
            rotation = authoredRotation;
            bend = authoredBend;
        }
        const bool supportAttached = mSupportGrip && mSupportGrip->attached();
        if (!mLeftArmTarget)
            mLeftArmTarget.emplace();
        auto& request = *mLeftArmTarget;
        request.mBrace = false;
        request.mWeaponSupport = true;
        request.mReleasing = false;
        const float supportScale = latched ? mSupportGripFrame->mScale
            : mSupportGripEnabled                 ? mExperimentalUniformScale
                                                  : worldUnit->Length();
        claimArm(request, ArmOwner::Support);
        const JPH::RVec3 physicalSupportTarget = *weaponPosition + *weaponRotation * (offset * supportScale);
        request.mWorldTarget = physicalSupportTarget;
        request.mHandRotation = (measured[mWeapon->mWeaponBody].mRotation * rotation).Normalized();
        request.mWorldBend = (*weaponRotation * bend).NormalizedOr(-JPH::Vec3::sAxisZ());
        if (hscGrip)
        {
            // The planned weapon: hand control drives the weapon body to
            // its grip plus the centre offset, turned to its hand rotation.
            const JPH::Quat plannedHand = *mHscWorldRotation;
            const JPH::RVec3 plannedCentre = mHscGrip + JPH::RVec3(plannedHand * mWeapon->mCenterFromHand);
            // The weapon body's own turn (half round in the hand for the
            // murder-stroke, GRIP-05): the support offset is in its frame.
            const JPH::Quat planned = (plannedHand * mMurderTurn).Normalized();
            const JPH::RVec3 plannedSupportTarget = plannedCentre + JPH::RVec3(planned * (offset * supportScale));
            if (!supportAttached)
            {
                // While blocked behind the torso (and left hand is already ahead),
                // keep the left hand poised in front of the chest at the planned
                // support point instead of chasing the shaft behind the back.
                if (behindTrap.mBlockAcquire && !behindTrap.mRouteLeftArm)
                    request.mWorldTarget = plannedSupportTarget;
                // While unattached (draw, stagger recovery, or 5-step
                // capture stabilization), keep the left hand locked onto
                // the REAL physical handle rather than chasing a planned
                // pose 15-30 u ahead in midair: zero lead while stabilizing
                // a captured frame so mAnchorSeparation stays < 1.0 u, and
                // at most 1.5 u lead during initial approach.
                else if (latched)
                    request.mWorldTarget = physicalSupportTarget;
                else
                {
                    JPH::Vec3 lead(plannedSupportTarget - physicalSupportTarget);
                    const float leadLen = lead.Length();
                    if (leadLen > 1.5f)
                        lead *= 1.5f / leadLen;
                    request.mWorldTarget = physicalSupportTarget + JPH::RVec3(lead);
                }
            }
            else
            {
                // Attached: pull toward the planned swing alongside the
                // right arm, bounded to 12 u from the physical handle so
                // heavy-blade lag never flips the left elbow's IK branch.
                JPH::Vec3 lead(plannedSupportTarget - physicalSupportTarget);
                const float leadLen = lead.Length();
                if (leadLen > 12.0f)
                    lead *= 12.0f / leadLen;
                request.mWorldTarget = physicalSupportTarget + JPH::RVec3(lead);
            }
            JPH::Vec3 supportBend = ((supportAttached ? planned : *weaponRotation) * bend)
                                        .NormalizedOr(-JPH::Vec3::sAxisZ());
            if (firstPersonSupport)
            {
                supportBend = (supportBend * 0.40f - JPH::Vec3::sAxisZ() * 1.25f).NormalizedOr(-JPH::Vec3::sAxisZ());
            }
            else if (mWheel.stage() == RagdollCore::WheelStage::Guard
                || mWheel.stage() == RagdollCore::WheelStage::Recover)
            {
                supportBend = (supportBend * 0.55f - JPH::Vec3::sAxisZ() * 0.95f).NormalizedOr(-JPH::Vec3::sAxisZ());
            }
            request.mWorldBend = supportBend;
            // GRIP-02 (10-09): the grip joint is a point at the wrist, so
            // "the wrist holds what the joint gives it" held nothing: the
            // support hand turned 50-180 degrees off the handle in the
            // guard, cuts and walking (the fist beside the grip). The hand
            // now turns to the latched hand-on-weapon relation on the
            // weapon as it is (on the planned one it flipped 150-180
            // degrees mid-cut, where the blade lags and rolls off the
            // plan) - turning about its own pivot cannot pull on the
            // joint. OPENMW_RAGDOLL_GRIP_HOLD=0 = the pivoting hand.
            static const auto gripHold_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GRIP_HOLD", 1.0f) > 0.0f; });
            static const auto& gripHold = gripHold_tuned.get();
            if (supportAttached && gripHold)
                request.mHandRotation = (measured[mWeapon->mWeaponBody].mRotation * rotation).Normalized();
            else if (supportAttached)
            {
                // Pivoting: the wrist holds what the grip joint gives it.
                if (const auto supportHand = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mLeftArm->mHand))
                    request.mHandRotation = mRagdoll->getModelRotation(*supportHand);
            }
        }
        static const auto followDrivenWeapon_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SUPPORT_TARGET");
            return !(text && std::string_view(text) == "physical");
        });
        static const auto& followDrivenWeapon = followDrivenWeapon_tuned.get();
        // Not in a dragged swing: there the weapon hand is steered by the
        // mouse with no authored wrist, so the driven weapon's orientation
        // means nothing, and a support arm sent to it across a wide grip
        // fought the weapon arm hard enough to stretch a spear's grip
        // joints past a unit. In a drag it follows the measured weapon.
        const bool draggedSwing = mSwingMotorsActive && mSwingArmIsRight && !mAnimationAttackMotors;
        if (followDrivenWeapon && !draggedSwing && !hscGrip)
        {
            // Unlatched, the authored relation: on the animation's weapon
            // pose this is the animation's own support hand, so both arms
            // chase one consistent pose.
            // Once latched, the point is the latched anchor itself: it has
            // walked to the reachable grip point, which can sit a few units
            // from the authored one, and an arm aimed at the authored point
            // pulled against its own grip joint through every fast attack
            // (spear tap, 1.0 units of stretch).
            request.mWeaponLocalOffset = latched ? offset : authoredOffset;
            request.mWeaponLocalRotation = authoredRotation;
            request.mWeaponLocalBend = authoredBend;
        }
        else
            request.mWeaponLocalOffset.reset();
        request.mRequestedWeight = 1.0f;
        request.mBlendRate = swing.mBlendRate;
        // Both hands swing a two-handed weapon: the support arm gets the
        // same attack budget as the weapon arm while the clip runs.
        const bool attacking = mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
            || mAnimationAttackMotors;
        auto supportSwing = attacking ? nativeAttackSwingProfile(swing) : swing;
        if (behindTrap.mRouteLeftArm && leftShoulderWorld && chestForward)
        {
            // Sweep the trapped left support arm cleanly around the outside of
            // the left shoulder back in front of the chest, instead of pulling
            // straight forward into the ribcage or back onto a behind-back shaft.
            const JPH::Vec3 chestRight = chestForward->Cross(JPH::Vec3::sAxisZ());
            request.mWorldTarget = *leftShoulderWorld
                + JPH::RVec3(-chestRight * 24.0f + *chestForward * 12.0f - JPH::Vec3::sAxisZ() * 10.0f);
            request.mWorldBend = (-chestRight * 0.85f - JPH::Vec3::sAxisZ() * 0.55f)
                                     .NormalizedOr(-JPH::Vec3::sAxisZ());
            supportSwing.mSpringFrequency = std::max(supportSwing.mSpringFrequency, 22.0f);
            supportSwing.mSpringDamping = std::max(supportSwing.mSpringDamping, 1.08f);
            supportSwing.mMotorTorqueScale = std::max(supportSwing.mMotorTorqueScale, 5.5f);
        }
        else if (reseatLetGo)
        {
            // While a twisted wrist unwinds, the Jolt closed-loop constraint is
            // released so both arms cannot lock against each other, but the left
            // arm keeps tracking the physical handle cleanly when it is ahead of
            // the chest so it re-seats quickly without drooping off the shaft.
            if (!behindTrap.mBlockAcquire)
                request.mWorldTarget = physicalSupportTarget;
            if (mWeapon && mWeapon->mWideSpearGrip)
            {
                supportSwing.mSpringFrequency = 14.0f;
                supportSwing.mSpringDamping = 1.10f;
                supportSwing.mMotorTorqueScale = 2.0f;
            }
            else
            {
                supportSwing.mSpringFrequency = 10.0f;
                supportSwing.mSpringDamping = 1.15f;
                supportSwing.mMotorTorqueScale = 1.2f;
            }
        }
        else if (hscGrip)
        {
            // Under HSC the weapon body is driven directly; give the support
            // arm crisp, critically damped tracking so unlatched re-grips
            // close onto the hilt rapidly and 2H cuts don't leave the
            // off-hand lagging behind the weapon.
            supportSwing.mSpringFrequency = std::max(supportSwing.mSpringFrequency, latched ? 15.0f : 20.0f);
            supportSwing.mSpringDamping = std::max(supportSwing.mSpringDamping, 1.05f);
            supportSwing.mMotorTorqueScale = std::max(supportSwing.mMotorTorqueScale, latched ? 2.5f : 4.5f);
        }
        if (draggedSwing)
        {
            // In a dragged swing the mouse leads with the weapon hand and
            // the support hand goes along. With a real wide grip (a spear's
            // hands are 40 units apart now, no longer bunched together) two
            // arms at the full swing budget fought through that lever and
            // stretched both grip joints past a unit.
            static const auto dragSupportTorque_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DRAG_SUPPORT_TORQUE");
                const float value = text ? static_cast<float>(std::atof(text)) : 0.0f;
                return value > 0.0f ? value : 0.1f;
            });
            static const auto& dragSupportTorque = dragSupportTorque_tuned.get();
            supportSwing.mMotorTorqueScale = std::max(1.0f, supportSwing.mMotorTorqueScale * dragSupportTorque);
        }
        requestArmMotors(profile, *mLeftArm, supportSwing, true,
            mRagdoll->isRootKinematic() && supportFrameStrengthened());
        mWeaponSupportActive = true;
#ifdef OPENMW_RAGDOLL_DEV_API
        // GRIP-02 (10-09, user: "the left hand does not attach properly to
        // the weapon handle"): where the support palm sits against the
        // handle line (the main grip along the blade axis), 4x a second.
        // t = along the handle from the main grip, perp = off the line,
        // world units. OPENMW_RAGDOLL_GRIP_LINE_TRACE=1.
        static const auto gripLineTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_GRIP_LINE_TRACE") != nullptr; });
        static const auto& gripLineTrace = gripLineTrace_tuned.get();
        mGripLineTraceSeconds += duration;
        if (gripLineTrace && mGripLineTraceSeconds >= 0.25f)
        {
            mGripLineTraceSeconds = 0.0f;
            const float scale = mExperimentalUniformScale;
            const JPH::Vec3 axis = mWeapon->mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY());
            // The handle runs through the weapon body's centre (the box
            // is the weapon's bounds) along the blade axis; t from the
            // main grip's foot on that line.
            const JPH::Vec3 primary = axis * (-mWeapon->mCenterFromHand).Dot(axis);
            const float mainPerp = (-mWeapon->mCenterFromHand - primary).Length() * scale;
            const auto line = [&](JPH::Vec3Arg point) {
                const JPH::Vec3 d = point - primary;
                const float t = d.Dot(axis);
                return std::pair{ t * scale, (d - axis * t).Length() * scale };
            };
            std::optional<JPH::Vec3> palm, wrist;
            const std::array ids{ mRagdoll->getBodyId(mLeftArm->mHand),
                mRagdoll->getBodyId(mWeapon->mWeaponBody) };
            {
                JPH::BodyLockMultiRead lock(physics.GetBodyLockInterface(), ids.data(), static_cast<int>(ids.size()));
                const auto* hand = lock.GetBody(0);
                const auto* weapon = lock.GetBody(1);
                if (hand && weapon && scale > 0.0f)
                {
                    const auto toWeapon = [&](JPH::RVec3Arg world) {
                        return (JPH::Vec3(weapon->GetInverseCenterOfMassTransform() * world)
                                   + weapon->GetShape()->GetCenterOfMass())
                            / scale;
                    };
                    palm = toWeapon(hand->GetCenterOfMassPosition());
                    wrist = toWeapon(hand->GetCenterOfMassTransform() * -hand->GetShape()->GetCenterOfMass());
                }
            }
            // How far the hand has turned from the animation's hand on
            // the weapon (the joint holds position only), degrees.
            const JPH::Quat relation = (measured[mWeapon->mWeaponBody].mRotation.Conjugated()
                * measured[mLeftArm->mHand].mRotation).Normalized();
            const float turned = 2.0f
                * std::acos(std::clamp(std::abs((relation * authoredRotation.Conjugated()).GetW()), 0.0f, 1.0f));
            if (palm && wrist)
            {
                const auto p = line(*palm);
                const auto w = line(*wrist);
                const auto a = line(authoredOffset);
                const auto l = line(offset);
                Log(Debug::Info) << "RAGDOLL_GRIP_LINE actor=" << getPtr().getCellRef().getRefId()
                                 << " weapon=" << mWeapon->mRecordId << " latched=" << latched
                                 << " attached=" << (mSupportGrip && mSupportGrip->attached())
                                 << " state=" << mSupportGripTelemetry.mState << " hsc=" << hscGrip
                                 << " palm_t=" << p.first << " palm_perp=" << p.second << " wrist_t=" << w.first
                                 << " wrist_perp=" << w.second << " authored_t=" << a.first
                                 << " authored_perp=" << a.second << " anchor_t=" << l.first
                                 << " anchor_perp=" << l.second << " main_perp=" << mainPerp << " turned=" << osg::RadiansToDegrees(turned) << " attack=" << static_cast<int>(mAttackStage)
                                 << " sep=" << mSupportGripTelemetry.mAnchorSeparation
                                 << " remaining=" << mSupportGripTelemetry.mAuthoredRemaining
                                 << " seated=" << (mSupportGripFrame && mSupportGripFrame->mCandidateReady)
                                 << " final_t=" << (mSupportGripFrame ? line(mSupportGripFrame->mFinalOffset).first : 0.0f)
                                 << " swing=" << (mSwingMotorsActive && mSwingArmIsRight && !mAnimationAttackMotors);
            }
        }
#endif
        if (!updateGraspCollisionFilters(true))
            failPoweredControl(__LINE__);
    }

        void PassiveRagdollEntry::updateFirstPersonWeaponRest(const RagdollCore::WeaponSwingProfile& swing)
    {
        // Put the physical guard in the existing swing workspace. The
        // authored idle leaves the hand below the eye and can point the
        // blade behind it; translating that pose forward keeps that fault.
        // Let an attack's target finish its existing release blend before
        // the rest pose acquires the hand. Our own resting request is
        // refreshed below, so its routine idle release is not an attack.
        const bool releasingAttack = !mFirstPersonWeaponRest && mRightArmTarget && mRightArmTarget->mReleasing;
        // PLAY-04 spec v0.2 6.1: one guard for every weapon and both
        // views; the third-person idle clip left each weapon at its own
        // authored angle (claymore blade level, 20 degrees off forward).
        static const auto allViews_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_GUARD_ALL_VIEWS", 1.0f) > 0.0f; });
        static const auto& allViews = allViews_tuned.get();
        // Hand control owns its guard: out of the swing state this rest
        // took the hand 5.6 units and the wrist 23 deg off the attack
        // lines' guard, 11 units off a held follow-through (LINES-01).
        const bool wanted = getPtr() == MWMechanics::getPlayer() && !mHscActive
            && (allViews || MWBase::Environment::get().getWorld()->isFirstPerson())
            && mPowered && mWeapon && mWeapon->mAttached && !rangedWeaponDrawn() && mRightArm && mHeadBodyIndex
            // The weapon body stays on the hand while sheathed; the rest
            // guard held the empty right arm up and forward (2026-09-24
            // play test: "right arm stays stuck and extended").
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
            && mCurrentPhysicsPoseCaptured && mControllerOutput
            && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode)
            && mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle
            && !mSwing.mSwinging && !mAiStrikeActive && !mAnimationAttackMotors && !releasingAttack
            && (!mRightArmTarget || !mRightArmTarget->mBrace);
        if (!wanted)
        {
            if (mFirstPersonWeaponRest && mRightArmTarget && !mRightArmTarget->mBrace
                && mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle && !mSwing.mSwinging)
                mRightArmTarget->mReleasing = true;
            mFirstPersonWeaponRest = false;
            return;
        }
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
        const auto head = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *mHeadBodyIndex);
        const auto geometry = mRagdoll->getHingeLegGeometry(
            mRightArm->mShoulder, mRightArm->mElbow, mRightArm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!shoulder || !head || !reach || !unit)
            return;
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0);
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        JPH::Vec3 offset = (right * swing.mRestOffset.GetX() + forward * swing.mRestOffset.GetY()
            + JPH::Vec3::sAxisZ() * swing.mRestOffset.GetZ()) * unit->Length();
        const float maximumReach = 0.95f * reach->second * unit->Length();
        if (offset.Length() > maximumReach)
            offset *= maximumReach / offset.Length();
        const auto target = *shoulder + offset;
        // Blade forward and up (spec 6.1, 45 degrees). The old first-
        // person rest aimed it at the line of sight instead.
        static const auto elevation_tuned = RagdollCore::tuned<float>([] { return osg::DegreesToRadians(weaponDriveSetting("OPENMW_RAGDOLL_GUARD_ELEVATION", 45.0f)); });
        static const auto& elevation = elevation_tuned.get();
        const JPH::Vec3 direction = forward * std::cos(elevation) + JPH::Vec3::sAxisZ() * std::sin(elevation);
        const auto shape = RagdollCore::weaponShapeProfile(mWeapon->mRecordId);
        const RagdollCore::WeaponStrikeAxes axes{
            mWeapon->mBladeAxis, shape ? shape->mEdgeAxis : mWeapon->mEdgeAxis
        };
        // The same roll every time the rest is acquired, whatever the arm
        // was doing before (draw, drag, click): see canonicalWeaponEdge.
        updateCanonicalEdgeSign(axes, right, JPH::Vec3::sAxisZ());
        const auto world
            = canonicalWeaponHandRotation(axes, direction, right, JPH::Vec3::sAxisZ(), JPH::Vec3::sZero());
        const auto rotation = world ? mRagdoll->getModelRotation(*world) : std::nullopt;
        if (!rotation)
            return;
        // Balance V3 stage 2: any other claim this step outranks the rest pose;
        // it runs last and wrote over their request before.
        if (armOutranked(1, ArmOwner::Rest))
            return;
        if (!mRightArmTarget)
            mRightArmTarget.emplace();
        auto& request = *mRightArmTarget;
        request.mBrace = request.mWeaponSupport = request.mReleasing = false;
        claimArm(request, ArmOwner::Rest);
        request.mWorldTarget = target;
        request.mWorldBend = (right * 0.35f - JPH::Vec3::sAxisZ()).Normalized();
        request.mHandRotation = *rotation;
        request.mRequestedWeight = 1.0f;
        request.mBlendRate = swing.mBlendRate;
        mFirstPersonWeaponRest = true;
    }



    // Moving with a drawn weapon, the arms follow the clip's arm swing
    // and the weapon is carried low; the guard comes up when the player
    // stands, holds the attack button, presses the guard key or attacks.
    // The guard targets are fixed to the shoulder: both hands 17-20 units
    // ahead of it at its height, where the walk clip swings them 17-22
    // units below it. In the user's recording of 9c27d4e7ae ("why is he
    // lifting the arms forward? looks like a zombie") both hands were
    // ahead (>12) and no lower than 8 under the shoulder in 89-92% of
    // moving tip-guard ticks (dagger, longsword; claymore 71%, fists 88%)
    // against 0% of the clip's, and 1-9% sheathed.
    // Not in first person, where the guard hands are the view's weapon
    // rest. Drag mode (button held) is unchanged.
    // OPENMW_RAGDOLL_WALK_GUARD: 0 = carry (default), 1 = the guard stays
    // up while moving, 2 = the weapon carries (TIP_WALK_CARRY) and the
    // free hand holds a low ready guard instead of following the clip
    // (the user rated the armed duel 9/10 with the guard up).
        auto PassiveRagdollEntry::walkGuardMode() -> int
    {
        static const auto mode_tuned = RagdollCore::tuned<int>([] { return static_cast<int>(weaponDriveSetting("OPENMW_RAGDOLL_WALK_GUARD", 0.0f)); });
        static const auto& mode = mode_tuned.get();
        return mode;
    }


        auto PassiveRagdollEntry::playerWalkCarry() const -> bool
    {
        const bool held = mNativeStrikeInput ? mNativeStrikeHeld : mSwingInput.mHeld;
        return walkGuardMode() != 1 && mWalkCarryMoving && getPtr() == MWMechanics::getPlayer() && !held
            && !mGuardActive
            && !MWBase::Environment::get().getWorld()->isFirstPerson();
    }


    // Moving, with hysteresis: strafe taps in a duel would otherwise
    // toggle the guard and the free arm's shoulder widening
    // (openReachingShoulders), which was measured to topple actors.
    // Engages after the requested horizontal speed has been above the
    // first value for the second (seconds), releases after it has been
    // below the third for the fourth.
    // OPENMW_RAGDOLL_WALK_CARRY_HYSTERESIS="20,0.15,5,0.2" (u/s, s, u/s, s).
        void PassiveRagdollEntry::stepPlayerWalkCarry(float duration)
    {
        static const auto hysteresis_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value = { 20.0f, 0.15f, 5.0f, 0.2f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WALK_CARRY_HYSTERESIS"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            return value;
        });
        static const auto& hysteresis = hysteresis_tuned.get();
        const float speed = std::hypot(mTargetHorizontalVelocity.GetX(), mTargetHorizontalVelocity.GetY());
        const bool toward = mWalkCarryMoving ? !(speed >= hysteresis[2]) : speed > hysteresis[0];
        mWalkCarryTimer = toward ? mWalkCarryTimer + duration : 0.0f;
        if (toward && mWalkCarryTimer >= (mWalkCarryMoving ? hysteresis[3] : hysteresis[1]))
        {
            mWalkCarryMoving = !mWalkCarryMoving;
            mWalkCarryTimer = 0.0f;
        }
        // The free hand's ready guard (WALK_GUARD=2) eases like the tip rest.
        static const auto carryRate_tuned = RagdollCore::tuned<float>([] { return weaponDriveSetting("OPENMW_RAGDOLL_TIP_WALK_CARRY_RATE", 4.0f); });
        static const auto& carryRate = carryRate_tuned.get();
        const float wanted = walkGuardMode() == 2 && playerWalkCarry() ? 1.0f : 0.0f;
        const float step = carryRate * duration;
        mWalkGuardBlend = carryRate > 0.0f && std::abs(wanted - mWalkGuardBlend) > step
            ? mWalkGuardBlend + std::copysign(step, wanted - mWalkGuardBlend)
            : wanted;
    }

    // A light (torch) carried in the left hand (TORCH-01): Morrowind's
    // torch clip holds that arm up and out, so no guard takes it (drawn,
    // the free-hand guard pulled the torch against the chest, user 10-31).
    // OPENMW_RAGDOLL_TORCH_GUARD=1 = the guard takes it as before.
        auto PassiveRagdollEntry::carriesTorch() const -> bool
    {
        static const auto guard_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TORCH_GUARD");
            return text && std::atoi(text) != 0;
        });
        if (guard_tuned.get() || getPtr().isEmpty() || !getPtr().getClass().hasInventoryStore(getPtr()))
            return false;
        MWWorld::InventoryStore& inventory = getPtr().getClass().getInventoryStore(getPtr());
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return left != inventory.end() && left->getType() == ESM::Light::sRecordId;
    }


        void PassiveRagdollEntry::updateNpcOffHand(const RagdollCore::RagdollProfile& profile)
    {
        static const auto settings_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            std::array<float, 3> v{ 0.4f, -0.3f, 0.6f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_OFFHAND"))
                std::sscanf(text, "%f,%f,%f", &v[0], &v[1], &v[2]);
            return v;
        });
        static const auto& settings = settings_tuned.get();
        if (getPtr() == MWMechanics::getPlayer() || !mLeftArm || !mRagdoll)
            return;
        const bool driven = mControllerOutput && RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        const bool hasShield = shieldActive();
        const bool shieldGuard = hasShield && mGuardActive;
        const bool shieldReady = hasShield && !shieldGuard;
        const bool wanted = (settings[2] > 0.0f || hasShield)
            && mPowered && driven && mCurrentPhysicsPoseCaptured
            && ((mWeapon && mWeapon->mAttached) || hasShield)
            && !rangedWeaponDrawn() && !mWeaponSupportActive
            && !carriesTorch()
            && getPtr().getClass().getCreatureStats(getPtr()).getDrawState() == MWMechanics::DrawState::Weapon
            && (!mLeftArmTarget || mNpcOffHandHeld || hasShield);
        if (!wanted)
        {
            if (mNpcOffHandHeld && mLeftArmTarget && !mLeftArmTarget->mBrace && !mLeftArmTarget->mWeaponSupport)
                mLeftArmTarget->mReleasing = true;
            mNpcOffHandHeld = false;
            return;
        }
        if ((shieldGuard || shieldReady) && armOutranked(0, ArmOwner::Guard))
            return;
        const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mLeftArm->mShoulder);
        const auto geometry = mRagdoll->getHingeLegGeometry(mLeftArm->mShoulder, mLeftArm->mElbow, mLeftArm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!shoulder || !reach || !unit)
            return;
        const float length = reach->second * unit->Length();
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        auto& request = mLeftArmTarget;
        if (!request)
            request.emplace();
        request->mBrace = false;
        request->mWeaponSupport = false;
        request->mHandRotation.reset();
        request->mReleasing = false;
        if (shieldGuard || shieldReady)
        {
            claimArm(*request, shieldGuard ? ArmOwner::Guard : ArmOwner::Rest);
            request->mRequestedWeight = shieldGuard ? 1.0f : 0.85f;
            // Weight the shield arm's raise speed by the equipped shield's
            // real mass so heavy tower shields move with deliberate weight
            // instead of snapping at 0 kg speed.
            float shieldWeight = 10.0f;
            if (getPtr().getClass().hasInventoryStore(getPtr()))
            {
                auto& inv = getPtr().getClass().getInventoryStore(getPtr());
                const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (leftSlot != inv.end())
                    shieldWeight = leftSlot->getClass().getWeight(*leftSlot);
            }
            request->mBlendRate = shieldGuard
                ? std::clamp(7.0f - shieldWeight * 0.24f, 2.6f, 5.8f)
                : std::clamp(5.2f - shieldWeight * 0.18f, 2.2f, 4.4f);
            float fwd = shieldGuard ? 0.54f : 0.42f;
            float up = shieldGuard ? -0.10f : -0.22f;
            float inward = shieldGuard ? 0.14f : 0.02f;
            if (shieldGuard)
            {
                switch (guardZone())
                {
                    case GuardZone::High: up = 0.02f; inward = 0.12f; break;
                    case GuardZone::Low: up = -0.24f; inward = 0.14f; break;
                    case GuardZone::Left: inward = -0.12f; up = -0.10f; break;
                    case GuardZone::Right: inward = 0.22f; up = -0.10f; break;
                    case GuardZone::Middle: break;
                }
            }
            // Actively open the shield arm outward to the left whenever the right
            // weapon hand swings or crosses near chest midline so the sword arm
            // never clips through the wearer's own shield.
            std::optional<JPH::RVec3> rightHandPos;
            if (mRightArmTarget && !mRightArmTarget->mReleasing)
                rightHandPos = mRightArmTarget->mWorldTarget;
            else if (mRightArm)
                rightHandPos = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mHand);
            if (rightHandPos && mRightArm)
            {
                const auto rShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
                const JPH::RVec3 chestMid = rShoulder ? (*shoulder + (*rShoulder - *shoulder) * 0.5)
                                                      : (*shoulder + right * 11.0f);
                const float rightHandX = JPH::Vec3(*rightHandPos - chestMid).Dot(right);
                const float crossShare = std::clamp((10.0f - rightHandX) / 18.0f, 0.0f, 1.0f);
                const bool swingingNow = !shieldGuard
                    && (mSwing.mSwinging || mWheel.stage() == RagdollCore::WheelStage::Wind
                        || mWheel.stage() == RagdollCore::WheelStage::Cut
                        || mWheel.stage() == RagdollCore::WheelStage::Recover);
                const float openShare = shieldGuard ? (0.55f * crossShare)
                                                    : std::max(crossShare, swingingNow ? 0.45f : 0.0f);
                if (openShare > 0.01f)
                {
                    inward += (-0.22f - inward) * openShare;
                    fwd += (0.34f - fwd) * (0.65f * openShare);
                    up += (-0.24f - up) * (0.50f * openShare);
                    request->mBlendRate = std::max(request->mBlendRate, 7.5f);
                }
            }
            JPH::RVec3 targetPos = *shoulder + forward * (fwd * length) + right * (inward * length)
                + JPH::Vec3::sAxisZ() * (up * length);
            if (shieldGuard && mGuardThreat)
            {
                const JPH::Vec3 toThreat(*mGuardThreat - *shoulder);
                if (toThreat.Length() > 1e-3f)
                {
                    const JPH::RVec3 threatGoal = *shoulder + toThreat.Normalized() * (0.54f * length);
                    targetPos = targetPos + (threatGoal - targetPos) * 0.16f;
                }
            }
            // Enforce minimum lateral hand-to-hand clearance so the shield hand
            // never converges onto the right weapon hand across the chest.
            if (rightHandPos)
            {
                const float lateralSep = JPH::Vec3(*rightHandPos - targetPos).Dot(right);
                const float minSep = shieldGuard ? 14.0f : 18.0f;
                if (lateralSep < minSep)
                    targetPos -= right * std::min(minSep - lateralSep, 16.0f);
            }
            // Never fling a heavy shield hand weirdly overhead.
            const double maxShieldZ = shoulder->GetZ() + static_cast<double>(0.04f * length);
            if (targetPos.GetZ() > maxShieldZ)
                targetPos.SetZ(maxShieldZ);
            request->mWorldTarget = targetPos;
            request->mWorldBend = (-forward * 0.25f - right * 0.14f - JPH::Vec3::sAxisZ() * 1.9f).Normalized();
        }
        else
        {
            request->mRequestedWeight = settings[2];
            request->mBlendRate = 3.0f;
            request->mWorldTarget = *shoulder + forward * (settings[0] * length) + right * (0.08f * length)
                + JPH::Vec3::sAxisZ() * (settings[1] * length);
            request->mWorldBend = (-forward * 0.28f - right * 0.08f - JPH::Vec3::sAxisZ() * 1.8f).Normalized();
        }
        mNpcOffHandHeld = true;
    }


        void PassiveRagdollEntry::updatePlayerGuard(const RagdollCore::WeaponSwingProfile& swing,
        const RagdollCore::RagdollProfile& profile)
    {
        if (getPtr() != MWMechanics::getPlayer() || !mCurrentPhysicsPoseCaptured) return;
        // Bracing and stumbling still drive the body. Only "standing" used
        // to keep the guard, and an energetic attack moves the centre of
        // mass fast enough to read as bracing for a few steps: each one
        // dropped the free arm's motors and target, and the arm swung
        // loose beside a one-handed weapon until the mode settled again.
        const bool recovering = mControllerOutput
            && !RagdollCore::isDrivenControllerMode(mControllerOutput->mMode);
        const auto drawState = getPtr().getClass().getCreatureStats(getPtr()).getDrawState();
        const bool spellGuard = drawState == MWMechanics::DrawState::Spell && mGuardActive;
        const bool enabled = mPowered && !recovering && !rangedWeaponDrawn()
            && (drawState == MWMechanics::DrawState::Weapon || spellGuard);
        const float yaw = getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0);
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        if (!(enabled && shieldActive() && mGuardActive))
            stepShieldSteer(mArmStepDuration, 10.0f, false);
        // When the symmetric physical bare-fist planner owns both arms, it
        // drives idle guard, forearm shell, palm deflect, and punches cleanly.
        if (bareFistPlannerActive())
            return;
        for (unsigned side = 0; side < 2; ++side)
        {
            const bool isRight = side == 1;
            if (!isRight && mWeaponSupportActive)
            {
                mPlayerGuardMotors[side] = false;
                continue;
            }
            const auto& arm = isRight ? mRightArm : mLeftArm;
            auto& request = isRight ? mRightArmTarget : mLeftArmTarget;
            if (!arm) continue;
            // A bare-fist punch clip throws either fist (the vanilla jab
            // is the left one): both arms leave the guard and follow it.
            const bool clipAttack = mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
                || mAnimationAttackMotors;
            const bool fistClip = clipAttack && (!mWeapon || !mWeapon->mAttached);
            const bool attacking = (mSwing.mSwinging && mSwingArmIsRight == isRight)
                || ((isRight || fistClip) && clipAttack);
            // The equipped hand retains its weapon hold; the free hand
            // guards. Bare fists both guard between alternating punches.
            // Walking releases the free hand to the clip's arm swing, or
            // with OPENMW_RAGDOLL_WALK_GUARD=2 lowers it (below). Bare fists
            // keep the guard: "if I have fists wielded why is the left arm
            // swinging like a normal walk?" (play test 2026-09-27).
            const bool bareFists = !mWeapon || !mWeapon->mAttached;
            const bool shieldRaising = !isRight && shieldActive() && mGuardActive;
            // Bare fists keep their boxing guard up while walking or fighting
            // when physical HSC fists are enabled (both 1st and 3rd person).
            const bool hscBareFists = bareFists && halfSwordFists();
            const bool wanted = enabled && !(isRight && mWeapon && mWeapon->mAttached && !spellGuard)
                && !(!isRight && !bareFists && !spellGuard && !mWeapon->mTwoHanded && carriesTorch())
                && (hscBareFists || shieldRaising || spellGuard
                    || (!bareFists && !(walkGuardMode() != 2 && playerWalkCarry())))
                && !mantling() && !mFallGrabbing && !rollHoldsWeaponArms();
            if (!wanted)
            {
                if (mPlayerGuardMotors[side])
                {
                    if (!attacking)
                        requestArmMotors(profile, *arm, swing, false);
                    if (request && !request->mBrace)
                        request->mReleasing = true;
                }
                mPlayerGuardMotors[side] = false;
                continue;
            }
            mPlayerGuardMotors[side] = true;
            // K2_SHOVE_ARMS: a shove has the arm (this guard took it back
            // every step: a sword's free hand went out 1 u past the lunge).
            if (mShoveArms > 0.0f && mShoveAt)
                continue;
            if (fistClip && request && !request->mBrace)
                request->mReleasing = true;
            if (attacking) continue;
            // Balance V3 stage 2: a brace or a strike claimed this arm this step
            // (fall brace > strike > guard); the guard runs after them and wrote
            // over their request before.
            if (armOutranked(side, ArmOwner::Guard)) continue;
            const auto shoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mShoulder);
            const auto geometry = mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
            const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
            const auto unit = mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
            // Some rigs' elbow limits give no reach range (the test
            // player's: its guard never started and the free arm hung on
            // the clip); the bones' own span stands in for it.
            const float span = reach ? reach->second
                : geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 0.0f;
            if (!shoulder || !(span > 0.0f) || !unit) continue;
            const float length = span * unit->Length();
            if (!request) request.emplace();
            request->mBrace = false;
            request->mWeaponSupport = false;
            request->mHandRotation.reset();
            request->mReleasing = false;
            request->mRequestedWeight = 1;
            request->mBlendRate = swing.mBlendRate;
            // Lower the free-hand rest with a one-handed weapon in first
            // person. Keep the eye/weapon aiming origin, fists and third-
            // person guards unchanged. A two-handed support arm bypasses this.
            const bool firstPerson = MWBase::Environment::get().getWorld()->isFirstPerson()
                && mWeapon && mWeapon->mAttached;
            // GRIP-02 (10-09, user: "in one handed weapons the left hand is
            // always too close to the face so it blocks the camera"): the
            // old rest (0.60 ahead, 0.04 under the shoulder, 0.12 inward)
            // held the free hand a median 21 units from the eye, in the
            // middle 35 degrees of the view 39% of the time (play
            // 10-09). Now low by the belt and out to its own side, below
            // a level view. OPENMW_RAGDOLL_FP_GUARD = "ahead, up, inward"
            // in arm lengths ("0.60,-0.04,0.12" = before).
            static const auto firstPersonGuard_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> value{ 0.35f, -0.55f, -0.08f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FP_GUARD"))
                    std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                return value;
            });
            static const auto& firstPersonGuard = firstPersonGuard_tuned.get();
            // The walking ready guard (OPENMW_RAGDOLL_WALK_GUARD=2): the
            // hand 0.45 of the arm ahead and 0.25 under the shoulder, near
            // the clip's swing (17-22 units below), not the zombie reach.
            const float low = mWalkGuardBlend;
            const float guardForward = (1.0f - low) * 0.60f + low * 0.45f;
            const float guardUp = (1.0f - low) * 0.10f + low * -0.25f;
            claimArm(*request, ArmOwner::Guard);
            float activeShieldWeight = 10.0f;
            if (shieldRaising)
            {
                // Active RMB shield steering & roll: continuous 360-degree
                // wrap-around orbit around the torso + forearm roll so the
                // player can angle the shield across their left flank, right
                // flank, low, or into a sloped roof overhead.
                if (getPtr().getClass().hasInventoryStore(getPtr()))
                {
                    auto& inv = getPtr().getClass().getInventoryStore(getPtr());
                    const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    if (leftSlot != inv.end())
                        activeShieldWeight = leftSlot->getClass().getWeight(*leftSlot);
                }
                stepShieldSteer(mArmStepDuration, activeShieldWeight, true);
                request->mBlendRate = std::clamp(13.5f - activeShieldWeight * 0.24f, 5.0f, 11.5f);
                const auto steer = RagdollCore::computeShieldSteerPose(mShieldSmoothX, mShieldSmoothY);
                JPH::RVec3 targetPos = *shoulder + forward * (steer.mHandForward * length)
                    + right * (steer.mHandRight * length) + JPH::Vec3::sAxisZ() * (steer.mHandUp * length);
                const float manualShare = std::clamp(std::hypot(mShieldSmoothX, mShieldSmoothY), 0.0f, 1.0f);
                if (mGuardThreat && manualShare < 0.85f)
                {
                    const JPH::Vec3 toThreat(*mGuardThreat - *shoulder);
                    if (toThreat.Length() > 1e-3f)
                    {
                        const JPH::RVec3 threatGoal = *shoulder + toThreat.Normalized() * (0.58f * length);
                        targetPos = targetPos
                            + (threatGoal - targetPos) * static_cast<double>(0.18f * (1.0f - manualShare));
                    }
                }
                const double maxShieldZ = shoulder->GetZ() + static_cast<double>(0.12f * length);
                if (targetPos.GetZ() > maxShieldZ)
                    targetPos.SetZ(maxShieldZ);
                request->mWorldTarget = targetPos;
                request->mWorldBend
                    = (right * steer.mPoleRight + forward * steer.mPoleForward + JPH::Vec3::sAxisZ() * steer.mPoleUp)
                          .NormalizedOr(-JPH::Vec3::sAxisZ());
            }
            else if (!isRight && mShield && firstPerson)
            {
                // Unraised shield in 1st person: low-ready to keep view clear
                // while staying quick to raise on RMB.
                request->mWorldTarget = *shoulder + forward * (0.42f * length) + right * (0.02f * length)
                    + JPH::Vec3::sAxisZ() * (-0.35f * length);
                request->mWorldBend = (-right * 0.25f - JPH::Vec3::sAxisZ() * 1.15f).Normalized();
            }
            else if (spellGuard)
            {
                // MAGIC-DESIGN.md Rule 9: Spell-stance RMB raises both forearms
                // into a tight protective forearm shell in front of the chest/brow
                // (never dropping to waist walk-guard or low-ready 1P rest).
                const float sideSign = isRight ? 1.0f : -1.0f;
                const bool fpSpell = MWBase::Environment::get().getWorld()->isFirstPerson();
                const float shellFwd = fpSpell ? 0.50f : 0.56f;
                const float shellUp = fpSpell ? 0.08f : 0.14f;
                const float shellIn = fpSpell ? 0.10f : 0.14f;
                request->mWorldTarget = *shoulder + forward * (shellFwd * length)
                    + right * (-sideSign * shellIn * length) + JPH::Vec3::sAxisZ() * (shellUp * length);
                request->mWorldBend
                    = (-forward * 0.15f + right * (sideSign * 0.30f) - JPH::Vec3::sAxisZ() * 1.15f).Normalized();
            }
            else
            {
                // Keep the free hand slightly outside the torso in 3rd person
                // instead of crossing inward over the groin/waist, and open an
                // unraised 3rd-person shield wider when the right weapon hand crosses.
                float inward = firstPerson ? firstPersonGuard[2] : -0.04f;
                float outFwd = firstPerson ? firstPersonGuard[0] : guardForward;
                float outUp = firstPerson ? firstPersonGuard[1] : guardUp;
                if (!isRight && mShield && !firstPerson)
                {
                    outFwd = 0.40f;
                    outUp = -0.24f;
                    inward = -0.04f;
                    if (mRightArmTarget && !mRightArmTarget->mReleasing && mRightArm)
                    {
                        const auto rShoulder = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mRightArm->mShoulder);
                        const JPH::RVec3 chestMid = rShoulder ? (*shoulder + (*rShoulder - *shoulder) * 0.5)
                                                              : (*shoulder + right * 11.0f);
                        const float rightHandX = JPH::Vec3(mRightArmTarget->mWorldTarget - chestMid).Dot(right);
                        const float openShare = std::clamp((10.0f - rightHandX) / 18.0f, 0.0f, 1.0f);
                        inward += (-0.22f - inward) * openShare;
                        outFwd += (0.32f - outFwd) * (0.65f * openShare);
                    }
                }
                request->mWorldTarget = *shoulder + forward * (outFwd * length)
                    + right * ((isRight ? -inward : inward) * length)
                    + JPH::Vec3::sAxisZ() * (outUp * length);
                request->mWorldBend = (-forward * 0.25f + right * (isRight ? 0.15f : -0.15f) - JPH::Vec3::sAxisZ() * 1.6f).Normalized();
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            // GRIP-03: where the free hand's guard is and is held, about
            // the shoulder (forward, right, up), 4x a second.
            static const auto guardTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_GRIP_LINE_TRACE") != nullptr; });
            static const auto& guardTrace = guardTrace_tuned.get();
            if (guardTrace && ++mGuardTraceSteps[side] >= 15)
            {
                mGuardTraceSteps[side] = 0;
                if (const auto hand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, arm->mHand))
                {
                    const JPH::Vec3 t(request->mWorldTarget - *shoulder);
                    const JPH::Vec3 h(*hand - *shoulder);
                    Log(Debug::Info) << "RAGDOLL_FP_GUARD side=" << side << " first_person=" << firstPerson
                                     << " length=" << length << " target=" << t.Dot(forward) << ","
                                     << t.Dot(right) << "," << t.GetZ() << " hand=" << h.Dot(forward) << ","
                                     << h.Dot(right) << "," << h.GetZ();
                }
            }
#endif
            // Stance-specific bare-hand idle guard (Boxing, Brawler, Monk, Beast Claws, Untrained).
            static const auto boxerGuard_tuned = RagdollCore::tuned<bool>([] { return weaponDriveSetting("OPENMW_RAGDOLL_FIST_GUARD", 0.0f) > 0.0f; });
            static const auto& boxerGuard = boxerGuard_tuned.get();
            if (boxerGuard && bareFists && !spellGuard && low < 0.5f)
            {
                const auto& prof = RagdollCore::unarmedStanceProfile(unarmedStance());
                const auto& g = isRight ? prof.mRightGuard : prof.mLeftGuard;
                request->mWorldTarget = *shoulder + forward * (g[0] * length)
                    + right * ((isRight ? -g[1] : g[1]) * length) + JPH::Vec3::sAxisZ() * (g[2] * length);
                request->mWorldBend
                    = (right * (isRight ? prof.mElbowFlare : -prof.mElbowFlare) - JPH::Vec3::sAxisZ() * prof.mElbowDown)
                          .Normalized();
            }
            if (shieldRaising)
            {
                auto shieldProfile = swing;
                shieldProfile.mSpringFrequency
                    = std::max(shieldProfile.mSpringFrequency, std::clamp(21.0f - activeShieldWeight * 0.32f, 12.0f, 19.5f));
                shieldProfile.mSpringDamping = std::max(shieldProfile.mSpringDamping, 1.08f);
                shieldProfile.mMotorTorqueScale = std::max(shieldProfile.mMotorTorqueScale, 6.5f);
                requestArmMotors(profile, *arm, shieldProfile, true, true);
            }
            else
                requestArmMotors(profile, *arm, swing, true,
                    mRagdoll->isRootKinematic() && supportFrameStrengthened());
        }
    }



    // Advance both arm blends. Once per fixed step, never per pose, so a
    // frame that takes the reference route and one that takes the standing
    // route ramp at the same rate.
        void PassiveRagdollEntry::stepArmTargets(float duration, const RagdollCore::RagdollProfile& profile)
    {
        const auto advance = [&](std::optional<RagdollArmRequest>& request) {
            if (!request)
                return;
            const float wanted = request->mReleasing ? 0.0f : std::clamp(request->mRequestedWeight, 0.0f, 1.0f);
            const float rate = std::max(request->mBlendRate, 0.0f) * duration;
            const float delta = wanted - request->mWeight;
            request->mWeight = std::abs(delta) <= rate || rate <= 0.0f
                ? wanted
                : request->mWeight + std::copysign(rate, delta);
            if (request->mReleasing && request->mWeight <= 0.0f)
                request.reset();
        };
        advance(mLeftArmTarget);
        advance(mRightArmTarget);
        openReachingShoulders(profile);
        openDeepFlexionThighs(profile, duration);
        updateWeaponArmRange(profile);
        traceArmJoints(profile);
    }

}
