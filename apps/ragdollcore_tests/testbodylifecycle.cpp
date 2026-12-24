#include <ragdollcore/bodylifecycle.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    TEST(BodyLifecycleTest, DyingBodyBlocksSteppingFallProtectAndStrikes)
    {
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mDying = true;
        in.mWeaponAttached = true;
        in.mBal3ReactionRunning = true;
        in.mSoftRootToppled = true;
        in.mControllerMode = ActiveControllerMode::Standing;

        const BodyLifecyclePermissions p = evaluateBodyLifecycle(in);
        EXPECT_EQ(p.mState, BodyLifecycleState::DyingCrumple);
        EXPECT_EQ(bodyLifecycleStateName(p.mState), "dying_crumple");
        EXPECT_FALSE(p.mAllowsBal3Steps);
        EXPECT_FALSE(p.mAllowsFallProtect);
        EXPECT_FALSE(p.mAllowsStumbleCatch);
        EXPECT_FALSE(p.mAllowsNewStrike);
        EXPECT_FALSE(p.mWeaponContactArmed);
        EXPECT_LT(p.mMotorComplianceCap, 0.25f);
    }

    TEST(BodyLifecycleTest, LivingReactionKeepsWeaponContactArmedWhileBlockingLockedStrikes)
    {
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mWeaponAttached = true;
        in.mBal3ReactionRunning = true;
        in.mBearingsActive = true;
        in.mControllerMode = ActiveControllerMode::Standing;

        const BodyLifecyclePermissions locked = evaluateBodyLifecycle(in);
        EXPECT_EQ(locked.mState, BodyLifecycleState::BalanceReacting);
        EXPECT_TRUE(locked.mAllowsBal3Steps);
        EXPECT_TRUE(locked.mWeaponContactArmed);
        EXPECT_FALSE(locked.mAllowsNewStrike);

        in.mBearingsActive = false;
        in.mWeaponArmBusy = true;
        in.mFightThroughGranted = true;
        const BodyLifecyclePermissions fightThrough = evaluateBodyLifecycle(in);
        EXPECT_TRUE(fightThrough.mAllowsNewStrike);
    }

    TEST(BodyLifecycleTest, KneelExposedMarksExecutionVulnerabilityAndBlocksAttacks)
    {
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mKneelExposed = true;
        in.mWeaponAttached = true;
        in.mControllerMode = ActiveControllerMode::Standing;

        const BodyLifecyclePermissions p = evaluateBodyLifecycle(in);
        EXPECT_EQ(p.mState, BodyLifecycleState::KneelExposed);
        EXPECT_TRUE(p.mVulnerableToExecution);
        EXPECT_FALSE(p.mAllowsNewStrike);
        EXPECT_FALSE(p.mAllowsBal3Steps);
        EXPECT_TRUE(p.mCapsuleFollowsBody);
    }

    TEST(BodyLifecycleTest, FallingBraceAllowsFallProtectOnlyWhenAlive)
    {
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mSoftRootToppled = true;
        in.mControllerMode = ActiveControllerMode::Falling;

        const BodyLifecyclePermissions aliveFall = evaluateBodyLifecycle(in);
        EXPECT_EQ(aliveFall.mState, BodyLifecycleState::FallingBrace);
        EXPECT_TRUE(aliveFall.mAllowsFallProtect);
        EXPECT_FALSE(aliveFall.mAllowsBal3Steps);

        in.mActorDead = true;
        const BodyLifecyclePermissions deadFall = evaluateBodyLifecycle(in);
        EXPECT_EQ(deadFall.mState, BodyLifecycleState::DyingCrumple);
        EXPECT_FALSE(deadFall.mAllowsFallProtect);
    }

    TEST(BodyLifecycleTest, ExclusiveStatesParalyzedRollingMantlingOverrideFallAndStand)
    {
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mSoftRootToppled = true;
        in.mControllerMode = ActiveControllerMode::Fallen;
        in.mStumbleCatchActive = true;
        in.mWeaponAttached = true;

        in.mParalyzedStiff = true;
        const BodyLifecyclePermissions para = evaluateBodyLifecycle(in);
        EXPECT_EQ(para.mState, BodyLifecycleState::ParalyzedStiff);
        EXPECT_EQ(bodyLifecycleStateName(para.mState), "paralyzed_stiff");
        EXPECT_TRUE(para.mIsDownOrFalling);
        EXPECT_FALSE(para.mAllowsFallProtect);
        EXPECT_FALSE(para.mAllowsUprightPush);
        EXPECT_FALSE(para.mAllowsBal3Steps);
        EXPECT_FALSE(para.mWeaponContactArmed);

        in.mParalyzedStiff = false;
        in.mRolling = true;
        const BodyLifecyclePermissions roll = evaluateBodyLifecycle(in);
        EXPECT_EQ(roll.mState, BodyLifecycleState::Rolling);
        EXPECT_EQ(bodyLifecycleStateName(roll.mState), "rolling");
        EXPECT_TRUE(roll.mCapsuleFollowsBody);
        EXPECT_FALSE(roll.mAllowsFallProtect);
        EXPECT_FALSE(roll.mAllowsUprightPush);
        EXPECT_FALSE(roll.mAllowsDodgeOrRoll);

        in.mRolling = false;
        in.mMantling = true;
        const BodyLifecyclePermissions mantle = evaluateBodyLifecycle(in);
        EXPECT_EQ(mantle.mState, BodyLifecycleState::Mantling);
        EXPECT_EQ(bodyLifecycleStateName(mantle.mState), "mantling");
        EXPECT_FALSE(mantle.mCapsuleFollowsBody);
        EXPECT_FALSE(mantle.mAllowsFallProtect);
        EXPECT_FALSE(mantle.mAllowsUprightPush);

        // Death always preempts rolling / paralysis.
        in.mParalyzedStiff = true;
        in.mRolling = true;
        in.mDying = true;
        EXPECT_EQ(classifyBodyLifecycle(in), BodyLifecycleState::DyingCrumple);
    }

    TEST(BodyLifecycleTest, StaggerPosturePromotesToBalanceReactingAndEasesOut)
    {
        StaggerPosture posture;
        EXPECT_FALSE(posture.active());
        EXPECT_FLOAT_EQ(posture.posture(), 0.0f);

        posture.start(JPH::Vec3(3.0f, 4.0f, 5.0f), 0.75f, 1.0f);
        EXPECT_TRUE(posture.active());
        EXPECT_NEAR(posture.direction().GetX(), 0.6f, 1e-4f);
        EXPECT_NEAR(posture.direction().GetY(), 0.8f, 1e-4f);
        EXPECT_FLOAT_EQ(posture.direction().GetZ(), 0.0f);
        EXPECT_FLOAT_EQ(posture.armScale(), 0.75f);

        // Rise to full posture over 0.08 s.
        EXPECT_FALSE(posture.tick(0.08f));
        EXPECT_NEAR(posture.posture(), 1.0f, 1e-4f);
        posture.noteStep();
        EXPECT_EQ(posture.stepsTaken(), 1);

        BodyLifecycleInput in;
        in.mPowered = true;
        in.mStaggerPostureActive = posture.active();
        const BodyLifecyclePermissions react = evaluateBodyLifecycle(in);
        EXPECT_EQ(react.mState, BodyLifecycleState::BalanceReacting);
        EXPECT_TRUE(react.mIsStandingControlled);
        EXPECT_TRUE(react.mIsUprightStanding);
        EXPECT_TRUE(react.mIsReacting);
        EXPECT_FALSE(react.mAllowsRigRebuild);

        // stop() ends active flag while keeping posture weight to ease out over 0.40 s.
        posture.stop();
        EXPECT_FALSE(posture.active());
        EXPECT_NEAR(posture.posture(), 1.0f, 1e-4f);
        EXPECT_FALSE(posture.tick(0.20f));
        EXPECT_NEAR(posture.posture(), 0.5f, 1e-4f);
        EXPECT_FALSE(posture.tick(0.25f));
        EXPECT_FLOAT_EQ(posture.posture(), 0.0f);

        // Timeout ends active posture cleanly.
        posture.start(JPH::Vec3::sAxisY(), 1.0f, 0.30f);
        EXPECT_FALSE(posture.tick(0.20f));
        EXPECT_TRUE(posture.tick(0.15f));
        EXPECT_FALSE(posture.active());
        posture.reset();
        EXPECT_FLOAT_EQ(posture.posture(), 0.0f);
    }

    TEST(BodyLifecycleTest, TrackerSignalsAuthoritativeTransitionsAndTimers)
    {
        BodyLifecycleTracker tracker;
        BodyLifecycleInput in;
        in.mPowered = true;
        in.mControllerMode = ActiveControllerMode::Standing;

        // First update initializes without reporting a transition.
        const auto init = tracker.update(in, true, 0.016f);
        EXPECT_FALSE(init.mChanged);
        EXPECT_EQ(tracker.state(), BodyLifecycleState::CombatStanding);
        EXPECT_EQ(tracker.transitionCount(), 0u);
        EXPECT_NEAR(tracker.timeInState(), 0.016f, 1e-5f);

        // Standing -> FallingBrace reports exitedStanding & enteredFallOrDown.
        in.mSoftRootToppled = true;
        const auto fell = tracker.update(in, true, 0.016f);
        EXPECT_TRUE(fell.mChanged);
        EXPECT_EQ(fell.mFrom, BodyLifecycleState::CombatStanding);
        EXPECT_EQ(fell.mTo, BodyLifecycleState::FallingBrace);
        EXPECT_TRUE(fell.mEnteredFallOrDown);
        EXPECT_TRUE(fell.mExitedStanding);
        EXPECT_FALSE(fell.mEnteredDeath);
        EXPECT_EQ(tracker.transitionCount(), 1u);
        EXPECT_FLOAT_EQ(tracker.timeInState(), 0.0f);

        // FallingBrace -> Fallen stays inside fall/down family (not a fresh fall entry).
        in.mControllerMode = ActiveControllerMode::Fallen;
        const auto landed = tracker.update(in, true, 0.016f);
        EXPECT_TRUE(landed.mChanged);
        EXPECT_FALSE(landed.mEnteredFallOrDown);
        EXPECT_FALSE(landed.mExitedStanding);

        // Fallen -> GettingUp reports mEnteredGettingUp.
        in.mControllerMode = ActiveControllerMode::GettingUp;
        const auto rise = tracker.update(in, true, 0.016f);
        EXPECT_TRUE(rise.mChanged);
        EXPECT_TRUE(rise.mEnteredGettingUp);
        EXPECT_TRUE(tracker.current().mAllowsUprightPush);

        // GettingUp -> DyingCrumple reports mEnteredDeath.
        in.mDying = true;
        const auto die = tracker.update(in, true, 0.016f);
        EXPECT_TRUE(die.mChanged);
        EXPECT_TRUE(die.mEnteredDeath);
        EXPECT_FALSE(tracker.current().mAllowsUprightPush);
    }
}
