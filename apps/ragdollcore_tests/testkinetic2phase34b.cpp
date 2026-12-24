// KINETIC-2 phases 3 and 4, the second moves: the drop roll, the fall
// protection's pose and bracing, the root's target, the physical death and
// the rebuild rule. Each is the old integration's rule moved as it was; the
// game's shadow runs (K2_* = 2) pin the equality.
#include <ragdollcore/droproll.hpp>
#include <ragdollcore/fallprotectpose.hpp>
#include <ragdollcore/lifecycle.hpp>
#include <ragdollcore/roottarget.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <tuple>
#include <vector>

namespace
{
    using namespace RagdollCore;

    constexpr float sDt = 1.0f / 60.0f;

    // Rolling over the x axis: up turns toward +y as theta grows.
    JPH::Vec3 upAt(float theta)
    {
        return JPH::Vec3(0.0f, std::sin(theta), std::cos(theta));
    }

    TEST(K2DropRoll, ThetaIsTheAngleAboutTheAxisFromUp)
    {
        const JPH::Vec3 axis = JPH::Vec3::sAxisX();
        EXPECT_NEAR(dropRollTheta(axis, upAt(0.0f)), 0.0f, 1e-5f);
        EXPECT_NEAR(dropRollTheta(axis, upAt(1.0f)), -1.0f, 1e-5f); // axis x Z = -y
    }

    TEST(K2DropRoll, AbsorbTurnsToRollThenTheRollStandsUp)
    {
        // axis -x: e = (-x) x z = +y, so theta grows as up turns toward +y.
        const JPH::Vec3 axis = -JPH::Vec3::sAxisX();
        DropRollState state;
        state.mPhase = RootRollPhase::Absorb;
        DropRollInput in;
        in.mDt = sDt;
        in.mAxis = axis;
        in.mAlong = 200.0f;
        in.mImpact = 700.0f;
        in.mFootSupported = true;
        const DropRollSettings settings;
        float theta = 0.0f;
        bool rolled = false, rose = false;
        const char* end = nullptr;
        for (int i = 0; i < 200 && !end; ++i)
        {
            state.mPhaseTime += sDt;
            state.mTotal += sDt;
            // The body follows the target with a lag.
            theta += (state.mTarget - theta) * 0.5f + 0.02f;
            in.mPelvisUp = upAt(theta);
            in.mTorsoUp = rose ? JPH::Vec3::sAxisZ() : upAt(theta);
            const DropRollStep step = stepDropRoll(state, in, settings);
            rolled = rolled || step.mToRoll;
            rose = rose || step.mToRise;
            end = step.mEnd;
            if (end)
                EXPECT_FALSE(step.mFall);
        }
        EXPECT_TRUE(rolled);
        EXPECT_TRUE(rose);
        ASSERT_NE(end, nullptr);
        EXPECT_STREQ(end, "stand");
        EXPECT_TRUE(state.mHandsReleased);
    }

    TEST(K2DropRoll, AStallEndsTheRollInAFall)
    {
        DropRollState state;
        state.mPhase = RootRollPhase::Roll;
        DropRollInput in;
        in.mDt = sDt;
        in.mAxis = -JPH::Vec3::sAxisX();
        in.mPelvisUp = upAt(1.0f);
        in.mTorsoUp = upAt(1.0f);
        const char* end = nullptr;
        bool fall = false;
        for (int i = 0; i < 30 && !end; ++i)
        {
            state.mPhaseTime += sDt;
            state.mTotal += sDt;
            const auto step = stepDropRoll(state, in, {});
            end = step.mEnd;
            fall = step.mFall;
        }
        ASSERT_NE(end, nullptr);
        EXPECT_STREQ(end, "stalled");
        EXPECT_TRUE(fall);
    }

    TEST(K2DropRoll, TheRootPitchesAboutTheAxisAndSinksOnTheAbsorb)
    {
        DropRollRootInput in;
        in.mPhase = RootRollPhase::Absorb;
        in.mPhaseTime = 0.12f;
        in.mImpact = 1000.0f;
        in.mTarget = 0.5f;
        in.mAxis = JPH::Vec3::sAxisX();
        JPH::RVec3 position(0, 0, 70);
        JPH::Quat rotation = JPH::Quat::sIdentity();
        dropRollRootPose(in, position, rotation);
        EXPECT_NEAR(position.GetZ(), 40.0, 1e-4);
        EXPECT_TRUE(rotation.IsClose(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f)));
        in.mPhase = RootRollPhase::Roll;
        in.mPelvisZ = JPH::Real(12);
        position = JPH::RVec3(0, 0, 70);
        dropRollRootPose(in, position, rotation);
        EXPECT_NEAR(position.GetZ(), 12.0, 1e-6);
    }

    TEST(K2DropRoll, SlowerWeightyRollCompletesCleanlyWithoutStalling)
    {
        const JPH::Vec3 axis = -JPH::Vec3::sAxisX();
        DropRollState state;
        state.mPhase = RootRollPhase::Absorb;
        DropRollInput in;
        in.mDt = sDt;
        in.mAxis = axis;
        in.mAlong = 180.0f;
        in.mImpact = 180.0f;
        in.mRateCap = 5.4f;
        in.mFootSupported = true;
        DropRollSettings settings;
        settings.mRadius = 30.0f;
        settings.mTimeout = 2.2f;
        float theta = 0.0f;
        const char* end = nullptr;
        for (int i = 0; i < 220 && !end; ++i)
        {
            state.mPhaseTime += sDt;
            state.mTotal += sDt;
            theta += (state.mTarget - theta) * 0.45f;
            in.mPelvisUp = upAt(theta);
            in.mTorsoUp = state.mPhase == RootRollPhase::Rise ? JPH::Vec3::sAxisZ() : upAt(theta);
            const DropRollStep step = stepDropRoll(state, in, settings);
            end = step.mEnd;
            if (end)
                EXPECT_FALSE(step.mFall);
        }
        ASSERT_NE(end, nullptr);
        EXPECT_STREQ(end, "stand");
        EXPECT_GT(state.mTotal, 0.95f);
        EXPECT_LT(state.mTotal, 2.2f);
    }

    TEST(K2DropRoll, AgilityAndAcrobaticsAccelerateCombatRollsForSpeedDemons)
    {
        RollAgilityInput novice;
        novice.mAgility = 30.0f;
        novice.mAcrobatics = 25.0f;
        novice.mSpeed = 35.0f;
        novice.mEncumbranceRatio = 0.70f;
        const auto tNovice = evaluateRollAgilityTuning(novice);

        RollAgilityInput mid;
        mid.mAgility = 55.0f;
        mid.mAcrobatics = 55.0f;
        mid.mSpeed = 55.0f;
        mid.mEncumbranceRatio = 0.35f;
        const auto tMid = evaluateRollAgilityTuning(mid);

        RollAgilityInput assassin80;
        assassin80.mAgility = 82.0f;
        assassin80.mAcrobatics = 82.0f;
        assassin80.mSpeed = 80.0f;
        assassin80.mEncumbranceRatio = 0.25f;
        const auto tAssassin = evaluateRollAgilityTuning(assassin80);

        RollAgilityInput khajiitDemon = assassin80;
        khajiitDemon.mAgility = 92.0f;
        khajiitDemon.mAcrobatics = 92.0f;
        khajiitDemon.mSpeed = 95.0f;
        khajiitDemon.mBeastRace = true;
        const auto tDemon = evaluateRollAgilityTuning(khajiitDemon);

        // Monotonic scaling across novice -> mid -> 80+ assassin -> Khajiit/Argonian speed demon
        EXPECT_LT(tMid.mRiseTime, tNovice.mRiseTime);
        EXPECT_LT(tAssassin.mRiseTime, tMid.mRiseTime);
        EXPECT_LE(tDemon.mRiseTime, tAssassin.mRiseTime);
        EXPECT_LT(tDemon.mRiseTime, 0.22f);

        EXPECT_LT(tDemon.mAbsorbTime, 0.065f);
        EXPECT_GT(tMid.mRateCap, tNovice.mRateCap);
        EXPECT_GT(tAssassin.mRateCap, tMid.mRateCap);
        EXPECT_GT(tDemon.mRateCap, 12.5f);
        EXPECT_GT(tDemon.mMaxGroundSpeed, 420.0f);
        EXPECT_GT(tDemon.mSpeedDemon, 0.85f);

        // Beast races (Khajiit/Argonian) enter speed-demon tier earlier at 75/75 than non-beast races
        RollAgilityInput human75{ 75.0f, 75.0f, 75.0f, 1.0f, 0.25f, false, false };
        RollAgilityInput argonian75 = human75;
        argonian75.mBeastRace = true;
        EXPECT_GT(evaluateRollAgilityTuning(argonian75).mSpeedDemon, evaluateRollAgilityTuning(human75).mSpeedDemon);

        // Simulate full Kimodo ForwardCombat roll for Novice vs Khajiit Speed Demon
        const auto simulateRoll = [](const RollAgilityTuning& t) {
            const JPH::Vec3 axis = -JPH::Vec3::sAxisX();
            DropRollState state;
            state.mPhase = RootRollPhase::Absorb;
            DropRollInput in;
            in.mDt = sDt;
            in.mAxis = axis;
            in.mAlong = t.mMinGroundSpeed;
            in.mImpact = t.mMinGroundSpeed;
            in.mRateCap = t.mRateCap;
            in.mFootSupported = true;
            DropRollSettings cfg;
            cfg.mUseKimodoProfile = true;
            cfg.mStyle = RollStyle::ForwardCombat;
            cfg.mRiseTime = t.mRiseTime;
            cfg.mAbsorbTime = t.mAbsorbTime;
            cfg.mMinRateScale = t.mMinRateScale;
            float theta = 0.0f;
            const char* end = nullptr;
            for (int i = 0; i < 200 && !end; ++i)
            {
                state.mPhaseTime += sDt;
                state.mTotal += sDt;
                theta += (state.mTarget - theta) * 0.55f;
                in.mPelvisUp = upAt(theta);
                in.mTorsoUp = state.mPhase == RootRollPhase::Rise ? JPH::Vec3::sAxisZ() : upAt(theta);
                const auto step = stepDropRoll(state, in, cfg);
                end = step.mEnd;
                if (end)
                    EXPECT_FALSE(step.mFall);
            }
            EXPECT_STREQ(end, "stand");
            return state.mTotal;
        };

        const float noviceTime = simulateRoll(tNovice);
        const float demonTime = simulateRoll(tDemon);
        EXPECT_GT(noviceTime, 1.05f);
        EXPECT_LT(demonTime, 0.78f);
        EXPECT_LT(demonTime, noviceTime * 0.65f);
    }

    TEST(K2DropRoll, TheRiseIsTheRollsUntilTheBodyStands)
    {
        DropRollState state;
        state.mPhase = RootRollPhase::Rise;
        state.mTheta = state.mTarget = state.mThetaRawLast = 6.2f;
        state.mTuck = 1.0f;
        DropRollInput in;
        in.mDt = sDt;
        in.mAxis = -JPH::Vec3::sAxisX();
        in.mPelvisUp = upAt(6.2f);
        in.mTorsoUp = JPH::Vec3::sAxisZ(); // upright in the squat already, as in every combat roll
        in.mFootSupported = true;
        DropRollSettings settings;
        settings.mRiseTime = 0.5f;
        DropRollRootInput root;
        root.mPhase = RootRollPhase::Rise;
        root.mTarget = 6.2831853f;
        root.mRiseZ = 22.0f;
        root.mRiseTime = settings.mRiseTime;
        const char* end = nullptr;
        double height = 0.0, fastest = 0.0, last = 22.0;
        for (int i = 0; i < 60 && !end; ++i)
        {
            state.mPhaseTime += sDt;
            state.mTotal += sDt;
            const DropRollStep step = stepDropRoll(state, in, settings);
            end = step.mEnd;
            EXPECT_FALSE(step.mFall);
            root.mPhaseTime = state.mPhaseTime;
            JPH::RVec3 position(0, 0, 66);
            JPH::Quat rotation = JPH::Quat::sIdentity();
            dropRollRootPose(root, position, rotation);
            height = position.GetZ();
            fastest = std::max(fastest, (height - last) / sDt);
            last = height;
            if (state.mPhaseTime < 0.25f)
                EXPECT_FLOAT_EQ(state.mTuck, 1.0f); // the clip still has the legs
        }
        ASSERT_NE(end, nullptr);
        EXPECT_STREQ(end, "stand");
        EXPECT_GE(state.mPhaseTime, 0.5f - 1e-3f);
        EXPECT_NEAR(height, 66.0, 0.5); // the standing root has nothing left to pull up
        EXPECT_LT(fastest, 140.0);
        EXPECT_LT(state.mTuck, 0.15f);
    }

    TEST(K2Upright, StrikeTorsoTargetUpAssistsSpineWithoutTiltingPelvis)
    {
        const float maxRad = 35.0f * 3.14159265f / 180.0f;
        const JPH::Vec3 tilted60 = JPH::Vec3(0.0f, std::sin(1.0472f), std::cos(1.0472f)).Normalized();

        // Blend 0 stays vertical; blend 1 clamps 60 deg down to 35 deg; blend 0.5 halves it smoothly.
        EXPECT_NEAR(blendClampedTorsoTargetUp(tilted60, 0.0f, maxRad).GetZ(), 1.0f, 1e-5f);
        const JPH::Vec3 full = blendClampedTorsoTargetUp(tilted60, 1.0f, maxRad);
        EXPECT_NEAR(std::acos(std::clamp(full.GetZ(), -1.0f, 1.0f)), maxRad, 1e-3f);
        const JPH::Vec3 half = blendClampedTorsoTargetUp(tilted60, 0.5f, maxRad);
        EXPECT_NEAR(std::acos(std::clamp(half.GetZ(), -1.0f, 1.0f)), 0.5f * maxRad, 1e-3f);

        // With mTorsoTargetUp pitched 30 deg forward (+Y), spine torque pushes the upright torso
        // forward (negative X torque) to assist the bow, while pelvis torque stays zero on upright pelvis.
        ActiveControllerProfile profile;
        UprightControllerInput in;
        in.mTargetPelvisHeight = 66.0f;
        in.mPelvisHeight = 66.0f;
        in.mTotalMass = 70.0f;
        in.mTargetUp = JPH::Vec3::sAxisZ();
        in.mPelvisUp = JPH::Vec3::sAxisZ();
        in.mTorsoUp = JPH::Vec3::sAxisZ();
        in.mTorsoTargetUp = blendClampedTorsoTargetUp(JPH::Vec3(0.0f, 0.5f, 0.8660254f), 1.0f, maxRad);
        const auto out = calculateUprightControl(in, profile);
        ASSERT_TRUE(out.has_value());
        EXPECT_NEAR(out->mPelvisTorque.Length(), 0.0f, 1e-3f);
        EXPECT_LT(out->mSpineTorque.GetX(), -1.0f);
    }

    TEST(K2FallProtect, TheSpineCurlCarriesTheHeadForward)
    {
        // Pelvis 0, spine 1-2 up the z axis, head 3, neck 4, arms 5-12, legs 13-18.
        std::vector<Transform> pose(19);
        pose[1].mTranslation = JPH::Vec3(0, 0, 10);
        pose[2].mTranslation = JPH::Vec3(0, 0, 20);
        pose[4].mTranslation = JPH::Vec3(0, 0, 28);
        pose[3].mTranslation = JPH::Vec3(0, 0, 32);
        pose[5].mTranslation = JPH::Vec3(-5, 0, 24); // left clavicle
        pose[9].mTranslation = JPH::Vec3(5, 0, 24); // right clavicle
        FallPoseChains chains;
        chains.mSpine = { 1, 2 };
        chains.mHead = 3;
        chains.mNeck = 4;
        chains.mArms[0] = { 5, 6, 7, 8 };
        chains.mArms[1] = { 9, 10, 11, 12 };
        chains.mLegs[0] = { 13, 14, 15 };
        chains.mLegs[1] = { 16, 17, 18 };
        FallProtectCommand command;
        command.mSpineCurl = 0.5f;
        applyFallProtectPose(pose, command, chains, JPH::Quat::sIdentity());
        // Forward is +y (z x across, across = +x): the head comes forward.
        EXPECT_GT(pose[3].mTranslation.GetY(), 5.0f);
        EXPECT_LT(pose[3].mTranslation.GetZ(), 32.0f);
        EXPECT_TRUE(pose[0].mTranslation.IsNearZero());
    }

    TEST(K2FallProtect, ContactRadiiAndBracing)
    {
        EXPECT_FALSE(fallContactRadius(AnatomicalRegion::LeftFoot, true));
        EXPECT_FALSE(fallContactRadius(AnatomicalRegion::LeftThigh, false));
        EXPECT_EQ(fallContactRadius(AnatomicalRegion::LeftThigh, true), 6.0f);
        EXPECT_EQ(fallContactRadius(AnatomicalRegion::Head, false), 9.0f);
        EXPECT_FALSE(fallBodyContact(AnatomicalRegion::RightForearm));
        BraceInput in;
        in.mEnabled = true;
        in.mMode = ActiveControllerMode::Falling;
        in.mTimeInMode = 0.1f;
        in.mCenterOfMassVelocity = JPH::Vec3(0, -50, -200);
        auto d = decideBraceArms(in);
        EXPECT_TRUE(d.mWanted);
        EXPECT_TRUE(d.mProtectiveFall);
        EXPECT_TRUE(d.mFallDirection.IsClose(JPH::Vec3(0, -1, 0)));
        in.mTimeInMode = 0.3f;
        EXPECT_FALSE(decideBraceArms(in).mWanted);
        in.mMode = ActiveControllerMode::Fallen;
        in.mGroundContact = true;
        in.mRecoveryRequested = true;
        EXPECT_FALSE(decideBraceArms(in).mWanted);
        in.mFallenBrace = true;
        d = decideBraceArms(in);
        EXPECT_TRUE(d.mWanted);
        EXPECT_FALSE(d.mProtectiveFall);
    }

    TEST(K2RootTarget, TheRunBobFlattensAndSinksAStraightRun)
    {
        RunBobState state;
        const RunBobSettings settings{ 0.3f, 5.0f, 250.0f };
        const JPH::Vec3 run(0, 260, 0);
        float z = 0.0f;
        for (int i = 0; i < 120; ++i)
            z = applyRunBob(state, 60.0f + (i % 2 ? 4.0f : -4.0f), run, true, settings, sDt);
        EXPECT_GT(state.mShare, 0.99f);
        EXPECT_NEAR(z, 60.0f + 4.0f * 0.3f - 5.0f, 0.6f);
        // Walking: the clip as it is.
        RunBobState walk;
        EXPECT_FLOAT_EQ(applyRunBob(walk, 64.0f, JPH::Vec3(0, 127, 0), true, settings, sDt), 64.0f);
    }

    TEST(K2RootTarget, TheTargetTakesItsDropsAndRecoil)
    {
        RootTargetInput in;
        in.mActor = JPH::RVec3(100, 200, 10);
        in.mOffset = JPH::Vec3(0, 2, 66);
        in.mDrop = 6.0f;
        in.mTeeter = 0.5f;
        in.mTeeterToward = JPH::Vec3(1, 0, 0);
        in.mTeeterHips = 10.0f;
        in.mRecoil = JPH::Vec3(0, 3, 0);
        const JPH::RVec3 at = rootTargetPosition(in);
        EXPECT_NEAR(at.GetX(), 95.0, 1e-4);
        EXPECT_NEAR(at.GetY(), 205.0, 1e-4);
        EXPECT_NEAR(at.GetZ(), 10.0 + 66.0 - 6.0 - 2.0, 1e-4);
    }

    TEST(K2RootTarget, TheFollowerCarriesMomentumThroughAStop)
    {
        RootFollowerState state;
        JPH::RVec3 capsule(0, 0, 0);
        for (int i = 0; i < 60; ++i)
        {
            capsule += JPH::RVec3(0, 230.0 * sDt, 0);
            followRootTarget(state, capsule, 1500.0f, sDt);
        }
        // The capsule stops dead; the follower brakes at most 1500 u/s^2.
        const JPH::RVec3 stop = capsule;
        const JPH::RVec3 first = followRootTarget(state, stop, 1500.0f, sDt);
        EXPECT_GT(state.mVelocity.GetY(), 200.0f);
        EXPECT_GT(first.GetY(), stop.GetY() - 30.0);
        // Off: the capsule itself.
        RootFollowerState off;
        EXPECT_TRUE(followRootTarget(off, JPH::RVec3(5, 5, 5), 0.0f, sDt).IsClose(JPH::RVec3(5, 5, 5)));
        // The yield.
        EXPECT_TRUE(rootYieldVelocity(JPH::RVec3(10, 0, 50), JPH::RVec3(0, 0, 0), 4.0f, 2.0f, 250.0f)
                        .IsClose(JPH::Vec3(12, 0, 0)));
        EXPECT_TRUE(rootYieldVelocity(JPH::RVec3(3, 0, 0), JPH::RVec3(0, 0, 0), 4.0f, 2.0f, 250.0f).IsNearZero());
    }

    TEST(K2RootTarget, TheGaitCapHoldsTheCapsuleToWhatTheLegsCarry)
    {
        // A 680 u/s charge, diagonal, falling a little: held to 340 along the
        // same heading, the vertical part kept.
        const JPH::Vec3 charge(480.83f, 480.83f, -20.0f);
        const JPH::Vec3 capped = capGaitSpeed(charge, 340.0f);
        EXPECT_NEAR(std::hypot(capped.GetX(), capped.GetY()), 340.0f, 0.05f);
        EXPECT_NEAR(capped.GetX(), capped.GetY(), 1e-3f);
        EXPECT_FLOAT_EQ(capped.GetZ(), -20.0f);
        // Under the cap, and off: unchanged.
        EXPECT_TRUE(capGaitSpeed(JPH::Vec3(0, 230, 0), 340.0f).IsClose(JPH::Vec3(0, 230, 0)));
        EXPECT_TRUE(capGaitSpeed(charge, 0.0f).IsClose(charge));
    }

    TEST(K2RootTarget, TheFieldShareRisesFromARunToASprint)
    {
        const RootFieldSettings field{ 250.0f, 400.0f };
        EXPECT_FLOAT_EQ(rootFieldShare(field, 230.0f), 0.0f);
        EXPECT_NEAR(rootFieldShare(field, 325.0f), 0.5f, 1e-4f);
        EXPECT_FLOAT_EQ(rootFieldShare(field, 680.0f), 1.0f);
        EXPECT_FLOAT_EQ(rootFieldShare(RootFieldSettings{}, 680.0f), 0.0f);
        EXPECT_FLOAT_EQ(rootFieldShare(RootFieldSettings{ 300.0f, 0.0f }, 300.0f), 1.0f);
    }

    TEST(K2Lifecycle, APhysicalDeathGoesLimpWhenItLiesOrAtItsLimit)
    {
        PhysicalDeathSettings settings{ true, 1.4f, 6000.0f };
        PhysicalDeathState state;
        EXPECT_FALSE(beginPhysicalDeath(state, settings, true, ActiveControllerMode::Falling));
        ASSERT_TRUE(beginPhysicalDeath(state, settings, true, ActiveControllerMode::Standing));
        EXPECT_FALSE(beginPhysicalDeath(state, settings, true, ActiveControllerMode::Standing));
        int steps = 0;
        while (!stepPhysicalDeath(state, settings, false, true, sDt) && steps < 200)
            ++steps;
        EXPECT_NEAR(state.mTime, 1.4f, 2 * sDt);
        PhysicalDeathState lying;
        beginPhysicalDeath(lying, settings, true, ActiveControllerMode::Bracing);
        EXPECT_TRUE(stepPhysicalDeath(lying, settings, true, true, sDt));
        EXPECT_FALSE(stepPhysicalDeath(lying, settings, true, true, sDt));
        PhysicalDeathState off;
        EXPECT_FALSE(beginPhysicalDeath(off, {}, true, ActiveControllerMode::Standing));
    }

    TEST(K2Lifecycle, ARigRebuildWaitsForAQuietMoment)
    {
        RebuildInput in;
        in.mRigChanged = true;
        in.mStanding = true;
        in.mRootKinematic = true;
        EXPECT_TRUE(rebuildForRig(in));
        in.mBusy = true;
        EXPECT_FALSE(rebuildForRig(in));
        in.mBusy = false;
        in.mStanding = false;
        EXPECT_FALSE(rebuildForRig(in));
        EXPECT_TRUE(rebuildKeepsHeight(true, true));
        EXPECT_FALSE(rebuildKeepsHeight(true, false));
    }

    // K2_REGRIP (11-16 bookmark: "the spear ... only attached to the right
    // hand"): a broken grip on a weapon still equipped is rebuilt; a dropped
    // or unequipped weapon is not.
    TEST(K2Lifecycle, ABrokenGripOnAnEquippedWeaponIsGrippedAgain)
    {
        RegripInput grip;
        grip.mReleased = true;
        grip.mBroke = true;
        grip.mStillEquipped = true;
        grip.mSinceRelease = 0.5f;
        EXPECT_TRUE(regripAfterRelease(grip, 0.5f));
        EXPECT_FALSE(regripAfterRelease(grip, 0.0f)); // off
        grip.mSinceRelease = 0.4f;
        EXPECT_FALSE(regripAfterRelease(grip, 0.5f)); // too soon
        grip.mSinceRelease = 2.0f;
        grip.mBroke = false;
        EXPECT_FALSE(regripAfterRelease(grip, 0.5f)); // dropped, unequipped, death
        grip.mBroke = true;
        grip.mStillEquipped = false;
        EXPECT_FALSE(regripAfterRelease(grip, 0.5f)); // another weapon or none
        grip.mStillEquipped = true;
        grip.mReleased = false;
        EXPECT_FALSE(regripAfterRelease(grip, 0.5f)); // still held
        // The re-grip waits for the same quiet moment as an equipment change.
        RebuildInput in;
        in.mRegrip = true;
        in.mStanding = true;
        in.mRootKinematic = true;
        EXPECT_TRUE(rebuildForRig(in));
        in.mBusy = true;
        EXPECT_FALSE(rebuildForRig(in));
    }

    // K2_REBUILD_QUIET (item 7, 11-24): a rig rebuild waits while the body
    // staggers, is off balance or was just let go by a calm hold; a real
    // equipment change waits at most the cap, a quality rebuild as long as
    // it must.
    TEST(K2Lifecycle, ARebuildWaitsForAQuietBody)
    {
        const RebuildQuietSettings settings;
        RebuildInput in;
        in.mUnready = true;
        in.mStanding = true;
        in.mRootKinematic = true;
        EXPECT_TRUE(rebuildForRig(in, settings));
        in.mStaggering = true;
        EXPECT_STREQ(rebuildDeferral(in, settings), "stagger");
        EXPECT_FALSE(rebuildForRig(in, settings));
        in.mWaited = 10.0f;
        EXPECT_FALSE(rebuildForRig(in, settings)); // a quality rebuild has no cap
        in.mStaggering = false;
        in.mOffBalance = true;
        EXPECT_STREQ(rebuildDeferral(in, settings), "balance");
        in.mOffBalance = false;
        in.mSinceCalmLetGo = 0.5f;
        EXPECT_STREQ(rebuildDeferral(in, settings), "calm");
        in.mSinceCalmLetGo = 1.2f;
        EXPECT_TRUE(rebuildForRig(in, settings));

        RebuildInput rig;
        rig.mRigChanged = true;
        rig.mStanding = true;
        rig.mRootKinematic = true;
        rig.mOffBalance = true;
        rig.mWaited = 1.0f;
        EXPECT_FALSE(rebuildForRig(rig, settings));
        rig.mWaited = 1.5f;
        EXPECT_TRUE(rebuildForRig(rig, settings));
        rig.mBusy = true; // the old gate still holds past the cap
        EXPECT_FALSE(rebuildForRig(rig, settings));

        RebuildQuietSettings off;
        off.mOn = false;
        in.mStaggering = true;
        EXPECT_TRUE(rebuildForRig(in, off));
    }

    // Paralyze as a stiff fall (item 3): stiff from the step the effect is on
    // a powered body until it ends; never for a dying or unpowered body, or
    // with the setting off.
    TEST(K2Lifecycle, AParalyzedBodyFallsStiffAndIsLetGoWhenItEnds)
    {
        const ParalyzeStiffSettings settings;
        ParalyzeStiffState state;
        ParalyzeStiffInput in;
        in.mPowered = true;
        EXPECT_FALSE(stepParalyzeStiff(in, settings, state, sDt).mStiff);
        in.mParalyzed = true;
        const auto began = stepParalyzeStiff(in, settings, state, sDt);
        EXPECT_TRUE(began.mBegan);
        EXPECT_TRUE(began.mStiff);
        const auto held = stepParalyzeStiff(in, settings, state, sDt);
        EXPECT_FALSE(held.mBegan);
        EXPECT_TRUE(held.mStiff);
        in.mParalyzed = false;
        const auto ended = stepParalyzeStiff(in, settings, state, sDt);
        EXPECT_TRUE(ended.mEnded);
        EXPECT_FALSE(ended.mStiff);
        EXPECT_FALSE(stepParalyzeStiff(in, settings, state, sDt).mEnded);

        // Killed while stiff: the death takes the body.
        in.mParalyzed = true;
        stepParalyzeStiff(in, settings, state, sDt);
        in.mDying = true;
        EXPECT_TRUE(stepParalyzeStiff(in, settings, state, sDt).mEnded);
        EXPECT_FALSE(stepParalyzeStiff(in, settings, state, sDt).mStiff);

        ParalyzeStiffSettings off;
        off.mOn = false;
        ParalyzeStiffState offState;
        ParalyzeStiffInput still;
        still.mPowered = true;
        still.mParalyzed = true;
        EXPECT_FALSE(stepParalyzeStiff(still, off, offState, sDt).mStiff);

        // The push: along the motion, else backward.
        const JPH::Vec3 facing(0.0f, 1.0f, 0.0f);
        const JPH::Vec3 back = paralyzePush(facing, JPH::Vec3::sZero(), 40.0f);
        EXPECT_NEAR(back.GetY(), -40.0f, 1e-3f);
        const JPH::Vec3 run = paralyzePush(facing, JPH::Vec3(100.0f, 0.0f, -50.0f), 40.0f);
        EXPECT_NEAR(run.GetX(), 40.0f, 1e-3f);
        EXPECT_NEAR(run.GetZ(), 0.0f, 1e-6f);
    }

    // The 11-24 day play's stuck hand (3:34.9-3:56.4): a weapon swap under
    // back-to-back staggers. The engine's order per step - the rig rebuild
    // (wanted by the old gate, deferred by the quiet gate, capped from the
    // first deferral), then the ready rebuild - replayed: it ends with the
    // two rebuilds a quiet swap gets, the first within 1.5 s.
    TEST(K2Lifecycle, ASwapUnderStaggersGetsTheRebuildsOfAQuietSwap)
    {
        const RebuildQuietSettings quiet;
        constexpr float readyAfter = 0.8f;
        const auto run = [&](bool fix, bool staggers) {
            RebuildWaitState wait;
            bool rigMatches = false, builtReady = false;
            float drawnFor = 0.0f;
            int rebuilds = 0;
            float firstAt = -1.0f;
            for (int step = 0; step < 6 * 60; ++step)
            {
                const float t = step * sDt;
                drawnFor += sDt;
                // Staggers 0.35-1.0, 1.25-1.9, 2.2-2.9 s; a hit stun (the old
                // gate) before the first and in each gap between them.
                const bool stagger = staggers
                    && ((t >= 0.35f && t < 1.0f) || (t >= 1.25f && t < 1.9f) || (t >= 2.2f && t < 2.9f));
                const bool stun = staggers && (t < 0.35f || (t >= 1.0f && t < 1.25f) || (t >= 1.9f && t < 2.2f));
                const bool readyNow = drawnFor >= readyAfter;
                RebuildInput in;
                in.mRigChanged = !rigMatches;
                in.mUnready = rigMatches && readyNow && !builtReady;
                in.mBusy = stun;
                in.mStanding = true;
                in.mRootKinematic = true;
                in.mStaggering = stagger;
                in.mWaited = wait.mWaited;
                const bool wanted = rebuildForRig(in);
                const char* deferred = wanted ? rebuildDeferral(in, quiet) : nullptr;
                const bool pending = in.mRigChanged || in.mUnready;
                if (!fix && !wanted)
                    wait = RebuildWaitState{}; // the old reset
                stepRebuildWait(wait, pending, deferred != nullptr, sDt);
                if (wanted && !deferred)
                {
                    builtReady = rebuiltReady(readyNow, false, in.mRigChanged, wait.mDeferred, fix);
                    rigMatches = true;
                    wait = RebuildWaitState{}; // a fresh entry
                    ++rebuilds;
                    if (firstAt < 0.0f)
                        firstAt = t;
                }
            }
            return std::make_tuple(rebuilds, firstAt, builtReady);
        };
        // A quiet swap: rebuilt at once, then again once ready.
        const auto [quietRebuilds, quietFirst, quietReady] = run(true, false);
        EXPECT_EQ(quietRebuilds, 2);
        EXPECT_LT(quietFirst, 0.05f);
        EXPECT_TRUE(quietReady);
        // Under staggers: the same two, the first by 1.5 s after it was
        // first deferred (0.35 s), the hand ending built ready.
        const auto [rebuilds, firstAt, ready] = run(true, true);
        EXPECT_EQ(rebuilds, 2);
        EXPECT_LE(firstAt, 0.35f + 1.5f + 0.05f);
        EXPECT_TRUE(ready);
        // The old rules: one late rebuild counted as ready, no ready rebuild.
        const auto [oldRebuilds, oldFirst, oldReady] = run(false, true);
        EXPECT_EQ(oldRebuilds, 1);
        EXPECT_GT(oldFirst, 2.5f);
        (void)oldReady;
    }

    TEST(K2Lifecycle, ReadyRebuildAndTwoHandedReseatThresholdsProtectOffhandGrip)
    {
        // Both player and NPCs under hand control trigger a ready rebuild once
        // the weapon has been drawn long enough and the rig was built unready.
        EXPECT_TRUE(needsReadyRebuild(true, true, false, true));
        EXPECT_FALSE(needsReadyRebuild(false, true, false, true));
        EXPECT_FALSE(needsReadyRebuild(true, false, false, true));
        EXPECT_FALSE(needsReadyRebuild(true, true, true, true));
        EXPECT_FALSE(needsReadyRebuild(true, true, false, false));

        // A two-handed weapon keeps the 2H twist/hand-error thresholds (135 deg,
        // 34 u) even when the support constraint is not yet attached, instead of
        // false-triggering on 1H thresholds (90 deg, 20 u).
        EXPECT_FALSE(reseatNeedsSupportRelease(true, 122.0f, 18.8f));
        EXPECT_FALSE(reseatNeedsSupportRelease(true, 77.2f, 32.5f));
        EXPECT_TRUE(reseatNeedsSupportRelease(true, 161.6f, 4.9f));
        EXPECT_TRUE(reseatNeedsSupportRelease(true, 40.0f, 36.0f));
        EXPECT_TRUE(reseatNeedsSupportRelease(false, 122.0f, 18.8f));
        EXPECT_TRUE(reseatNeedsSupportRelease(false, 40.0f, 28.6f));

        // Once the wrist unwinds after the initial 0.12 s release window,
        // reseatTwistCleared lets the support grip re-latch early.
        EXPECT_FALSE(reseatTwistCleared(0.05f, 15.0f, 5.0f));
        EXPECT_FALSE(reseatTwistCleared(0.20f, 60.0f, 5.0f));
        EXPECT_FALSE(reseatTwistCleared(0.20f, 20.0f, 22.0f));
        EXPECT_TRUE(reseatTwistCleared(0.15f, 25.0f, 10.0f));
    }

    // Wide-grip spears and staves trapped behind the back form a closed two-handed
    // barbell loop around the shoulders. Verify stepSupportBehindTrap breaks the
    // grip quickly, routes the left arm around the outside until ahead of the chest,
    // blocks re-latching behind the torso, and never fires during normal front poses.
    TEST(K2Lifecycle, TwoHandedBehindBackTrapReleasesAndRoutesCleanly)
    {
        SupportBehindTrapState state;
        SupportBehindTrapInput in;
        in.mTwoHandWeapon = true;
        in.mWideGrip = true;
        in.mResting = true;
        in.mSupportAttached = true;
        in.mLeftHandDepth = 11.0f;
        in.mRightHandDepth = 24.0f;
        in.mSupportPointDepth = 11.0f;

        // Normal front guard / swings never trigger release or routing.
        for (int i = 0; i < 60; ++i)
        {
            const auto d = stepSupportBehindTrap(in, state, sDt);
            EXPECT_FALSE(d.mReleaseGrip);
            EXPECT_FALSE(d.mBlockAcquire);
            EXPECT_FALSE(d.mRouteLeftArm);
        }

        // Barbell trap behind back (spear/staff across shoulder blades):
        // breaks grip within <= 0.10 s when left hand is deep behind (-14 u),
        // activates left-arm outside routing, and blocks re-acquisition.
        in.mLeftHandDepth = -14.0f;
        in.mRightHandDepth = -10.0f;
        in.mSupportPointDepth = -14.0f;
        bool released = false;
        int releaseStep = -1;
        for (int i = 0; i < 15; ++i)
        {
            const auto d = stepSupportBehindTrap(in, state, sDt);
            if (d.mReleaseGrip && !released)
            {
                released = true;
                releaseStep = i;
                EXPECT_TRUE(d.mRouteLeftArm);
                EXPECT_TRUE(d.mBlockAcquire);
                in.mSupportAttached = false;
            }
        }
        EXPECT_TRUE(released);
        EXPECT_LE(releaseStep, 5);

        // While left hand swings out around the shoulder (-4 -> +2), keep routing
        // until clearly in front of the chest (>= 4 u).
        in.mLeftHandDepth = 1.0f;
        in.mRightHandDepth = 8.0f;
        in.mSupportPointDepth = -4.0f;
        auto mid = stepSupportBehindTrap(in, state, sDt);
        EXPECT_TRUE(mid.mRouteLeftArm);
        EXPECT_TRUE(mid.mBlockAcquire);

        // Once left hand passes +4 u, routing stops, but acquisition stays blocked
        // while the physical shaft grip point is still behind the torso (< -2 u).
        in.mLeftHandDepth = 6.0f;
        in.mSupportPointDepth = -4.0f;
        auto waitShaft = stepSupportBehindTrap(in, state, sDt);
        EXPECT_FALSE(waitShaft.mRouteLeftArm);
        EXPECT_FALSE(waitShaft.mReleaseGrip);
        EXPECT_TRUE(waitShaft.mBlockAcquire);

        // Once the right arm brings the shaft forward (+10 u), re-latching opens.
        in.mSupportPointDepth = 10.0f;
        auto ready = stepSupportBehindTrap(in, state, sDt);
        EXPECT_FALSE(ready.mRouteLeftArm);
        EXPECT_FALSE(ready.mReleaseGrip);
        EXPECT_FALSE(ready.mBlockAcquire);

        // Post-knockdown / get-up detached state with shaft behind back blocks
        // acquisition immediately on step 1 so mSupportGrip cannot weld behind back.
        SupportBehindTrapState postFallState;
        SupportBehindTrapInput postFall;
        postFall.mTwoHandWeapon = true;
        postFall.mWideGrip = true;
        postFall.mResting = true;
        postFall.mSupportAttached = false;
        postFall.mLeftHandDepth = 5.0f;
        postFall.mRightHandDepth = 2.0f;
        postFall.mSupportPointDepth = -10.0f;
        const auto pf = stepSupportBehindTrap(postFall, postFallState, sDt);
        EXPECT_TRUE(pf.mBlockAcquire);
        EXPECT_FALSE(pf.mRouteLeftArm);

        // Panicked attack input (!mResting) while both hands are trapped behind back
        // still breaks the closed loop quickly (<= 0.15 s).
        SupportBehindTrapState activeState;
        SupportBehindTrapInput activeIn;
        activeIn.mTwoHandWeapon = true;
        activeIn.mWideGrip = true;
        activeIn.mResting = false;
        activeIn.mSupportAttached = true;
        activeIn.mLeftHandDepth = -12.0f;
        activeIn.mRightHandDepth = -9.0f;
        activeIn.mSupportPointDepth = -12.0f;
        bool activeReleased = false;
        for (int i = 0; i < 12; ++i)
            activeReleased = activeReleased || stepSupportBehindTrap(activeIn, activeState, sDt).mReleaseGrip;
        EXPECT_TRUE(activeReleased);

        // Right arm routing or HSC reseat while behind torso releases immediately.
        SupportBehindTrapState immediateState;
        SupportBehindTrapInput routeIn;
        routeIn.mTwoHandWeapon = true;
        routeIn.mSupportAttached = true;
        routeIn.mRightArmRouting = true;
        routeIn.mLeftHandDepth = 2.0f;
        EXPECT_TRUE(stepSupportBehindTrap(routeIn, immediateState, sDt).mReleaseGrip);

        SupportBehindTrapState reseatState;
        SupportBehindTrapInput reseatIn;
        reseatIn.mTwoHandWeapon = true;
        reseatIn.mSupportAttached = true;
        reseatIn.mReseatActive = true;
        reseatIn.mLeftHandDepth = -8.0f;
        EXPECT_TRUE(stepSupportBehindTrap(reseatIn, reseatState, sDt).mReleaseGrip);

        // Wall-pin timeout (> 2.5 s) clears left routing and enters cooldown cleanly.
        SupportBehindTrapState pinState;
        SupportBehindTrapInput pinIn;
        pinIn.mTwoHandWeapon = true;
        pinIn.mWideGrip = true;
        pinIn.mResting = true;
        pinIn.mSupportAttached = false;
        pinIn.mLeftHandDepth = -12.0f;
        pinIn.mSupportPointDepth = -12.0f;
        for (int i = 0; i < 165; ++i)
            (void)stepSupportBehindTrap(pinIn, pinState, sDt);
        EXPECT_FALSE(pinState.mLeftRouting);
        EXPECT_LT(pinState.mLeftBehindTime, 0.0f);
        // Does not immediately re-enter routing on the very next frame while cooling down.
        EXPECT_FALSE(stepSupportBehindTrap(pinIn, pinState, sDt).mRouteLeftArm);

        // One-handed weapons are never affected.
        SupportBehindTrapState oneHandState;
        SupportBehindTrapInput oneHandIn = pinIn;
        oneHandIn.mTwoHandWeapon = false;
        const auto oh = stepSupportBehindTrap(oneHandIn, oneHandState, sDt);
        EXPECT_FALSE(oh.mReleaseGrip);
        EXPECT_FALSE(oh.mBlockAcquire);
        EXPECT_FALSE(oh.mRouteLeftArm);
    }

    // K2_REBUILD_KEEPS_MOTION (round-2 play, "the guard planks"): a body
    // rebuilt mid-run gets the old body's velocity back, capped; off = none.
    TEST(K2Lifecycle, ABodyRebuiltWhileRunningKeepsItsMotion)
    {
        const JPH::Vec3 running(420.0f, 0.0f, -5.0f);
        const JPH::Vec3 atRest(20.0f, 0.0f, 0.0f);
        const JPH::Vec3 change = rebuildVelocityChange(running, atRest, 1000.0f);
        EXPECT_NEAR((atRest + change - running).Length(), 0.0f, 1e-3f);
        const JPH::Vec3 capped = rebuildVelocityChange(running, atRest, 100.0f);
        EXPECT_NEAR(capped.Length(), 100.0f, 1e-3f);
        EXPECT_GT(capped.GetX(), 0.0f);
        EXPECT_TRUE(rebuildVelocityChange(running, atRest, 0.0f).IsNearZero());
        const float nan = std::numeric_limits<float>::quiet_NaN();
        EXPECT_TRUE(rebuildVelocityChange(JPH::Vec3(nan, 0.0f, 0.0f), atRest, 1000.0f).IsNearZero());
    }

    // The 11-24 rigid fall (01:08:15): a powered body on no root, still
    // driven Standing, tipped over stiff with no fall decided. Tipped past
    // the line for 0.2 s it falls; on a held root (the topple rule's), in a
    // fall already decided, or getting up it does not.
    TEST(K2Lifecycle, AStiffBodyTippingOnNoRootFalls)
    {
        const UnheldToppleSettings settings;
        UnheldToppleInput in;
        in.mPowered = true;
        in.mRootKinematic = false;
        in.mMode = ActiveControllerMode::Standing;
        in.mKnown = true;
        in.mTorsoUpDot = 0.3f;
        float tipped = 0.0f;
        int decidedAt = -1;
        for (int step = 0; step < 30 && decidedAt < 0; ++step)
            if (stepUnheldTopple(in, settings, tipped, sDt))
                decidedAt = step;
        EXPECT_GE(decidedAt, 10);
        EXPECT_LE(decidedAt, 12);

        const auto never = [&](UnheldToppleInput changed) {
            float t = 0.0f;
            for (int step = 0; step < 120; ++step)
                if (stepUnheldTopple(changed, settings, t, sDt))
                    return false;
            return true;
        };
        UnheldToppleInput held = in;
        held.mRootKinematic = true;
        EXPECT_TRUE(never(held));
        UnheldToppleInput upright = in;
        upright.mTorsoUpDot = 0.8f;
        EXPECT_TRUE(never(upright));
        UnheldToppleInput falling = in;
        falling.mMode = ActiveControllerMode::Falling;
        EXPECT_TRUE(never(falling));
        UnheldToppleInput decided = in;
        decided.mSinceFallDecided = 0.5f;
        EXPECT_TRUE(never(decided));
        UnheldToppleInput rising = in;
        rising.mRecoveryOwns = true;
        EXPECT_TRUE(never(rising));
        UnheldToppleInput jumping = in;
        jumping.mAirborne = true;
        EXPECT_TRUE(never(jumping));
        // A tilt that comes and goes (a one-step release) starts over.
        {
            float t = 0.0f;
            bool fell = false;
            for (int step = 0; step < 120; ++step)
            {
                UnheldToppleInput flicker = in;
                flicker.mTorsoUpDot = (step % 8) < 6 ? 0.3f : 0.9f;
                fell = stepUnheldTopple(flicker, settings, t, sDt) || fell;
            }
            EXPECT_FALSE(fell);
        }
        UnheldToppleInput unknownMode = in;
        unknownMode.mMode.reset();
        EXPECT_TRUE(never(unknownMode));
        UnheldToppleSettings off;
        off.mSeconds = 0.0f;
        float t = 0.0f;
        bool any = false;
        for (int step = 0; step < 120; ++step)
            any = stepUnheldTopple(in, off, t, sDt) || any;
        EXPECT_FALSE(any);
    }
}
