#include <ragdollcore/wheelaim.hpp>
#include <ragdollcore/wheelplanner.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace
{
    using namespace RagdollCore;

    constexpr float sPi = std::numbers::pi_v<float>;
    constexpr float sDegree = sPi / 180.0f;
    constexpr float sChop = 0.5f * sPi;
    constexpr float sThrust = 1.5f * sPi;
    constexpr float sTip = 40.0f;

    TEST(WheelAimTest, WithNothingAimedTheLookPitch)
    {
        WheelAimInput input;
        input.mLookPitch = 0.3f; // looking down
        WheelAim aim = solveWheelAim(input, sChop, sTip);
        EXPECT_FLOAT_EQ(aim.mElevation, -0.3f);
        EXPECT_FLOAT_EQ(aim.mAzimuth, 0.0f);
        EXPECT_FLOAT_EQ(aim.mDistance, 0.0f);
        EXPECT_FLOAT_EQ(aim.mFoeAssist, 0.0f);
        EXPECT_FLOAT_EQ(aim.mFloor, 0.9f);
        EXPECT_FLOAT_EQ(aim.mThrustness, 0.0f);
        EXPECT_FLOAT_EQ(solveWheelAim(input, sThrust, sTip).mThrustness, 1.0f);
        input.mLookPitch = 2.0f;
        EXPECT_FLOAT_EQ(solveWheelAim(input, sChop, sTip).mElevation, -0.6f);
    }

    TEST(WheelAimTest, TheCrosshairPoint)
    {
        // The camera behind and above the chest, the ray at a point ahead.
        WheelAimInput input;
        input.mRayOrigin = JPH::Vec3(0.0f, -60.0f, 30.0f);
        const JPH::Vec3 point(10.0f, 50.0f, -5.0f);
        input.mRayDirection = (point - *input.mRayOrigin).Normalized();
        // The axis it is taken at: no foe, the sweet spot (35 + 0.55 x tip)
        // straight along the flat ray.
        const WheelAim aim = solveWheelAim(input, sChop, sTip);
        EXPECT_GT(aim.mDistance, 0.0f);
        EXPECT_GT(aim.mAzimuth, 0.0f); // to the right
        EXPECT_LT(aim.mElevation, 0.0f); // below the chest
        EXPECT_NEAR(aim.mDirection.Length(), 1.0f, 1e-5f);
        // NPCs have no crosshair.
        input.mPlayer = false;
        EXPECT_FLOAT_EQ(solveWheelAim(input, sChop, sTip).mDistance, 0.0f);
    }

    TEST(WheelAimTest, TheFoeAssistTakesTheAimNearIt)
    {
        // Player has strictly zero auto-aim assist, even with a foe right in front,
        // while keeping lunge step-in distance valid.
        WheelAimInput playerInput;
        playerInput.mPlayer = true;
        playerInput.mFoe = JPH::Vec3(50.0f * std::sin(15.0f * sDegree), 50.0f * std::cos(15.0f * sDegree), 10.0f);
        WheelAim playerAim = solveWheelAim(playerInput, sChop, sTip);
        EXPECT_FLOAT_EQ(playerAim.mFoeAssist, 0.0f);
        EXPECT_FLOAT_EQ(playerAim.mAzimuth, 0.0f);
        EXPECT_FLOAT_EQ(playerAim.mElevation, 0.0f);
        EXPECT_NEAR(playerAim.mLungeGap, 50.0f - (55.0f + 0.6f * sTip + 12.0f), 1e-4f);

        // NPCs retain foe-assist within 45 deg full / 70 deg fade.
        WheelAimInput input;
        input.mPlayer = false;
        input.mFoe = JPH::Vec3(50.0f * std::sin(20.0f * sDegree), 50.0f * std::cos(20.0f * sDegree), 0.0f);
        WheelAim aim = solveWheelAim(input, sChop, sTip);
        EXPECT_FLOAT_EQ(aim.mFoeAssist, 1.0f);
        EXPECT_NEAR(aim.mAzimuth, 20.0f * sDegree, 1e-5f);
        // 57.5 deg off: halfway through the 45..70 deg fade.
        input.mFoe = JPH::Vec3(50.0f * std::sin(57.5f * sDegree), 50.0f * std::cos(57.5f * sDegree), 0.0f);
        aim = solveWheelAim(input, sChop, sTip);
        EXPECT_NEAR(aim.mFoeAssist, 0.5f, 1e-4f);
        EXPECT_NEAR(aim.mAzimuth, 28.75f * sDegree, 1e-4f);
        // Out of reach (armLength + tip + 30 = 125): no assist, but the lunge gap.
        input.mFoe = JPH::Vec3(0.0f, 140.0f, 0.0f);
        aim = solveWheelAim(input, sChop, sTip);
        EXPECT_FLOAT_EQ(aim.mFoeAssist, 0.0f);
        EXPECT_NEAR(aim.mLungeGap, 140.0f - (55.0f + 0.6f * sTip + 12.0f), 1e-4f);
    }

    TEST(WheelAimTest, PlayerHasZeroAutoAimRegardlessOfNearbyFoes)
    {
        // Whether in 1st person or 3rd person, nearby foes never pull or clamp
        // the player's azimuth, elevation, or aim distance.
        WheelAimInput base;
        base.mPlayer = true;
        base.mFirstPerson = true;
        base.mRayOrigin = JPH::Vec3(0.0f, 4.0f, 22.0f);
        base.mRayDirection = JPH::Vec3(std::sin(12.0f * sDegree), std::cos(12.0f * sDegree), 0.35f).Normalized();
        const WheelAim clean = solveWheelAim(base, sChop, sTip);

        WheelAimInput withFoe = base;
        withFoe.mFoe = JPH::Vec3(-25.0f, 55.0f, -18.0f);
        const WheelAim assisted = solveWheelAim(withFoe, sChop, sTip);
        EXPECT_FLOAT_EQ(assisted.mFoeAssist, 0.0f);
        EXPECT_FLOAT_EQ(assisted.mAzimuth, clean.mAzimuth);
        EXPECT_FLOAT_EQ(assisted.mElevation, clean.mElevation);

        // Downed foes still open the manual downward floor to 1.3 rad so the
        // player can aim directly at fallen bodies on the ground.
        WheelAimInput downed = base;
        downed.mFoeDowned = true;
        downed.mRayDirection = JPH::Vec3(0.0f, std::cos(65.0f * sDegree), -std::sin(65.0f * sDegree));
        const WheelAim downAim = solveWheelAim(downed, sChop, sTip);
        EXPECT_FLOAT_EQ(downAim.mFloor, 1.3f);
        EXPECT_NEAR(downAim.mElevation, -65.0f * sDegree, 1e-4f);
    }

    TEST(WheelAimTest, AChopsPlaneIsUpright)
    {
        WheelAimInput input;
        const WheelAim aim = solveWheelAim(input, sChop, sTip);
        EXPECT_TRUE(aim.mPlaneNormal.IsClose(JPH::Vec3::sAxisX(), 1e-5f));
        // A forehand (angle 0, stroke right to left): a level plane.
        const WheelAim slash = solveWheelAim(input, 0.0f, sTip);
        EXPECT_NEAR(std::abs(slash.mPlaneNormal.GetZ()), 1.0f, 1e-5f);
    }

    TEST(WheelAimTest, ThePlanesWeight)
    {
        WheelAimInput input;
        const WheelAim aim = solveWheelAim(input, sChop, sTip);
        // A drag's cut: in through its first 0.4, out from 0.65 over 0.25.
        EXPECT_NEAR(planeWeight(aim, sChop, false, 1.5f, true, false), 1.0f, 1e-5f);
        EXPECT_NEAR(planeWeight(aim, sChop, false, 1.95f, true, false), 0.0f, 1e-5f);
        // The plane's end waits for a blade that is behind (a share of the cut).
        EXPECT_NEAR(planeWeight(aim, sChop, false, 1.95f, true, false, 0.2f), 1.0f, 1e-5f);
        EXPECT_NEAR(planeWeight(aim, sChop, false, 1.5f, true, false, 0.2f), 1.0f, 1e-5f);
        // Its wind-up's second half goes in.
        EXPECT_NEAR(planeWeight(aim, sChop, false, 0.25f, false, true), 0.0f, 1e-5f);
        EXPECT_NEAR(planeWeight(aim, sChop, false, 1.0f, false, true), 1.0f, 1e-5f);
        // A player click follows the crosshair plane even without a locked foe;
        // an NPC click with no foe keeps its keyed line.
        EXPECT_NEAR(planeWeight(aim, sChop, true, 1.5f, true, false), 1.0f, 1e-5f);
        WheelAimInput npcInput;
        npcInput.mPlayer = false;
        const WheelAim npcAim = solveWheelAim(npcInput, sChop, sTip);
        EXPECT_NEAR(planeWeight(npcAim, sChop, true, 1.5f, true, false), 0.0f, 1e-5f);
        // A thrust stays out of it.
        const WheelAim thrust = solveWheelAim(input, sThrust, sTip);
        EXPECT_NEAR(planeWeight(thrust, sThrust, false, 1.5f, true, false), 0.0f, 1e-5f);
        // A low chamber (a rising cut) stays out in its wind-up.
        const float rising = 1.25f * sPi;
        const WheelAim low = solveWheelAim(input, rising, sTip);
        EXPECT_NEAR(planeWeight(low, rising, false, 1.0f, false, true), 0.0f, 1e-5f);
    }

    TEST(WheelAimTest, InThePlaneTheHandIsOnIt)
    {
        WheelAimInput input;
        const WheelAim aim = solveWheelAim(input, sChop, sTip);
        ChamberPose pose;
        pose.mHand = JPH::Vec3(10.0f, 20.0f, 5.0f);
        pose.mRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.3f); // the blade forward and up
        putInPlane(pose, aim, 1.0f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_NEAR(pose.mHand.GetX(), 0.0f, 1e-5f);
        EXPECT_NEAR((pose.mRotation * JPH::Vec3::sAxisY()).GetX(), 0.0f, 1e-5f);
        // Half the weight, half the way.
        pose.mHand = JPH::Vec3(10.0f, 20.0f, 5.0f);
        putInPlane(pose, aim, 0.5f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_NEAR(pose.mHand.GetX(), 5.0f, 1e-5f);
    }

    TEST(WheelAimTest, TheHandReachesForTheAimPoint)
    {
        WheelAim aim;
        aim.mPlaneNormal = JPH::Vec3::sAxisX();
        aim.mDirection = JPH::Vec3::sAxisY();
        aim.mDistance = 90.0f;
        ChamberPose pose;
        pose.mHand = JPH::Vec3(0.0f, 20.0f, 0.0f);
        // The blade along the aim: the tip at 60, 30 short: reached out 30.
        putInPlane(pose, aim, 1.0f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_NEAR(pose.mHand.GetY(), 50.0f, 1e-4f);
        // At most 35.
        pose.mHand = JPH::Vec3(0.0f, 0.0f, 0.0f);
        aim.mDistance = 200.0f;
        putInPlane(pose, aim, 1.0f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_NEAR(pose.mHand.GetY(), 35.0f, 1e-4f);
    }

    TEST(WheelAimTest, ThrustsTurnToTheAimAndTheBodyDrivesThem)
    {
        WheelAimInput input;
        input.mRayOrigin = JPH::Vec3::sZero();
        input.mRayDirection = JPH::Vec3(std::sin(10.0f * sDegree), std::cos(10.0f * sDegree), 0.0f);
        const WheelAim aim = solveWheelAim(input, sThrust, sTip);
        ChamberPose pose;
        pose.mHand = JPH::Vec3(0.0f, 30.0f, 0.0f);
        turnThrust(pose, aim, 1.0f);
        EXPECT_NEAR(std::atan2(pose.mHand.GetX(), pose.mHand.GetY()), 10.0f * sDegree, 1e-4f);
        EXPECT_FLOAT_EQ(thrustDrive(aim, true, 1.5f, true), 1.0f);
        EXPECT_NEAR(thrustDrive(aim, true, 1.0f, false), -0.35f, 1e-6f);
        EXPECT_FLOAT_EQ(thrustDrive(aim, false, 1.5f, true), 0.0f); // the player's only
        pose = {};
        reachThrust(pose, 1.0f, JPH::Vec3::sAxisY(), false);
        EXPECT_NEAR(pose.mHand.GetY(), 6.0f, 1e-5f);
        pose = {};
        reachThrust(pose, 1.0f, JPH::Vec3::sAxisY(), true); // fists and daggers: SHORT_REACH instead
        EXPECT_FLOAT_EQ(pose.mHand.GetY(), 0.0f);
    }

    TEST(WheelAimTest, ALongHaftsThrustPointsAtTheAim)
    {
        WheelAimInput input;
        input.mFoe = JPH::Vec3(0.0f, 50.0f, 0.0f);
        const WheelAim aim = solveWheelAim(input, sThrust, sTip);
        const auto offLine = [&](const ChamberPose& p) {
            const JPH::Vec3 tip = p.mHand + p.mRotation * JPH::Vec3::sAxisY() * 67.0f;
            return (tip - aim.mDirection * tip.Dot(aim.mDirection)).Length();
        };
        ChamberPose pose;
        pose.mHand = JPH::Vec3(-12.0f, 40.0f, -7.0f); // the hand low on the left, the blade straight ahead
        const float before = offLine(pose);
        EXPECT_GT(before, 10.0f);
        ChamberPose half = pose;
        pointThrust(half, aim, 0.5f, JPH::Vec3::sAxisY(), 67.0f);
        pointThrust(pose, aim, 1.0f, JPH::Vec3::sAxisY(), 67.0f);
        EXPECT_NEAR(offLine(pose), 0.0f, 0.5f);
        EXPECT_GT(offLine(half), 0.3f * before);
        EXPECT_LT(offLine(half), 0.7f * before);
        EXPECT_EQ(pose.mHand, JPH::Vec3(-12.0f, 40.0f, -7.0f)); // about the hand
        // With no foe a pointed thrust's aim point lies at the point's reach.
        WheelAimInput ray;
        ray.mRayOrigin = JPH::Vec3(0.0f, 5.0f, 20.0f);
        ray.mRayDirection = JPH::Vec3::sAxisY();
        const float near = solveWheelAim(ray, sThrust, 67.0f).mElevation;
        ray.mPointReach = 140.0f;
        const WheelAim reached = solveWheelAim(ray, sThrust, 67.0f);
        EXPECT_GT(near, 14.0f * sDegree);
        EXPECT_NEAR(reached.mElevation, std::atan2(20.0f, 140.0f), 0.01f);
        EXPECT_NEAR(solveWheelAim(ray, sChop, 67.0f).mElevation, near, 1e-5f); // thrusts only
        // At most 45 degrees; a blade not ahead is left alone.
        ChamberPose far;
        far.mHand = JPH::Vec3(-160.0f, 30.0f, 0.0f);
        pointThrust(far, aim, 1.0f, JPH::Vec3::sAxisY(), 67.0f);
        EXPECT_NEAR(std::acos((far.mRotation * JPH::Vec3::sAxisY()).Dot(JPH::Vec3::sAxisY())), 45.0f * sDegree, 1e-3f);
        ChamberPose back;
        back.mRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 3.0f);
        const JPH::Quat kept = back.mRotation;
        pointThrust(back, aim, 1.0f, JPH::Vec3::sAxisY(), 67.0f);
        EXPECT_EQ(back.mRotation, kept);
    }

    TEST(WheelAimTest, SteeringMovesTheAimAndALowAimTakesTheLowStance)
    {
        WheelAimInput input;
        WheelAim aim = solveWheelAim(input, sChop, sTip);
        steerWheelAim(aim, sChop, 0.3f, -0.85f, false);
        EXPECT_FLOAT_EQ(aim.mAzimuth, 0.3f);
        EXPECT_FLOAT_EQ(aim.mElevation, -0.85f);
        EXPECT_GT(aim.mLowWant, 0.9f);
        steerWheelAim(aim, sChop, 2.0f, 0.0f, false);
        EXPECT_FLOAT_EQ(aim.mAzimuth, 0.8f);
    }

    // The planner with an aim: a dragged chop cuts down its upright plane,
    // and a committed click shows its trajectory.
    struct AimedRig
    {
        WheelPlanner mPlanner;
        WheelStriker mStriker;
        WheelActor mActor;
        WheelHooks mHooks;
        WheelAimInput mAim;

        AimedRig()
        {
            mStriker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
            mHooks.mClickLine = [] { return sChop; };
        }

        void step(bool held, float dragUp = 0.0f)
        {
            WheelInput input;
            input.mHeld = held;
            input.mDragUp = dragUp;
            WheelEvents events;
            mPlanner.step(input, mStriker, mActor, mHooks, &mAim, events);
        }
    };

    TEST(WheelAimTest, ADraggedChopCutsDownItsPlane)
    {
        AimedRig rig;
        rig.step(true);
        for (int i = 0; i < 12; ++i)
            rig.step(true, 100.0f);
        for (int i = 0; i < 4 && rig.mPlanner.stage() != WheelStage::Cut; ++i)
            rig.step(true, -100.0f);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Cut);
        float worst = 0.0f;
        for (int i = 0; i < 20 && rig.mPlanner.stage() == WheelStage::Cut; ++i)
        {
            rig.step(true, -150.0f);
            if (rig.mPlanner.shownU() > 1.2f && rig.mPlanner.shownU() < 1.6f)
                worst = std::max(worst, std::abs(rig.mPlanner.lastPose()->mHand.GetX()));
        }
        EXPECT_LT(worst, 0.5f);
    }

    // A click's wind-up shows no path either (user 11-08); its cut does.
    TEST(WheelAimTest, ACommittedClickShowsItsTrajectoryInTheCut)
    {
        AimedRig rig;
        rig.mAim.mFoe = JPH::Vec3(0.0f, 60.0f, 0.0f);
        rig.step(true);
        rig.step(true);
        rig.step(false);
        rig.step(false);
        ASSERT_EQ(rig.mPlanner.stage(), WheelStage::Wind);
        EXPECT_TRUE(rig.mPlanner.preview().empty());
        for (int i = 0; i < 120 && rig.mPlanner.preview().empty(); ++i)
            rig.step(false);
        EXPECT_EQ(rig.mPlanner.preview().size(), 16u);
        rig.mActor.mPlayer = false;
        rig.step(false);
        EXPECT_TRUE(rig.mPlanner.preview().empty());
    }

    TEST(WheelAimTest, NpcAimsDownAtParalyzedFoeAndUpOnStairs)
    {
        // Downed/paralyzed target lying 85 u ahead (capsule standoff) and 80 u
        // below the NPC's chest, struck with a short weapon (tip 30 u).
        WheelAimInput down;
        down.mPlayer = false;
        down.mArmLength = 55.0f;
        down.mFoeDowned = true;
        down.mFoe = JPH::Vec3(15.0f, 85.0f, -80.0f);
        const WheelAim downAim = solveWheelAim(down, sChop, 30.0f);
        EXPECT_FLOAT_EQ(downAim.mFoeAssist, 1.0f);
        EXPECT_GT(downAim.mDistance, 100.0f);
        EXPECT_LT(downAim.mElevation, -0.7f);
        // putInPlane pitches an overhead chop arc down into the prone target.
        ChamberPose chopPose;
        chopPose.mHand = JPH::Vec3(0.0f, 35.0f, 5.0f);
        chopPose.mRotation = JPH::Quat::sIdentity();
        putInPlane(chopPose, downAim, 1.0f, JPH::Vec3::sAxisY(), 30.0f);
        EXPECT_LT(chopPose.mHand.GetZ(), -10.0f);
        EXPECT_LT((chopPose.mRotation * JPH::Vec3::sAxisY()).GetZ(), -0.45f);

        // Elevated target standing up on stairs (65 u ahead, 55 u above chest).
        WheelAimInput up;
        up.mPlayer = false;
        up.mArmLength = 55.0f;
        up.mFoeDowned = false;
        up.mFoe = JPH::Vec3(0.0f, 65.0f, 55.0f);
        const WheelAim upAim = solveWheelAim(up, sChop, 40.0f);
        EXPECT_FLOAT_EQ(upAim.mFoeAssist, 1.0f);
        EXPECT_NEAR(upAim.mElevation, std::atan2(55.0f, 65.0f), 1e-4f);
        ChamberPose upChop;
        upChop.mHand = JPH::Vec3(0.0f, 35.0f, 5.0f);
        upChop.mRotation = JPH::Quat::sIdentity();
        putInPlane(upChop, upAim, 1.0f, JPH::Vec3::sAxisY(), 40.0f);
        EXPECT_GT(upChop.mHand.GetZ(), 20.0f);
        EXPECT_GT((upChop.mRotation * JPH::Vec3::sAxisY()).GetZ(), 0.4f);
    }

    TEST(WheelAimTest, PlayerCanSwingUpInFirstAndThirdPerson)
    {
        const float pitchUp = 55.0f * sDegree;
        const JPH::Vec3 skyRay(0.0f, std::cos(pitchUp), std::sin(pitchUp));

        // 1st-person skyward ray with no locked ragdoll foe (e.g. Cliff Racer or sky).
        WheelAimInput fp;
        fp.mLookPitch = -pitchUp;
        fp.mRayOrigin = JPH::Vec3(0.0f, 4.0f, 22.0f);
        fp.mRayDirection = skyRay;
        WheelAim fpSlashAim = solveWheelAim(fp, 0.0f, sTip);
        steerWheelAim(fpSlashAim, 0.0f, 0.0f, 0.0f, true);
        EXPECT_GT(fpSlashAim.mElevation, 50.0f * sDegree);
        EXPECT_GT(fpSlashAim.mHighWant, 0.35f);

        // Horizontal forehand slash aimed +55 deg up preserves arm reach and lifts overhead.
        ChamberPose slashMid;
        slashMid.mHand = JPH::Vec3(0.0f, 32.0f, 2.0f);
        slashMid.mRotation = JPH::Quat::sIdentity();
        putInPlane(slashMid, fpSlashAim, 1.0f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_GT(slashMid.mHand.GetZ(), 24.0f);
        EXPECT_GT(slashMid.mHand.Length(), 31.5f);
        const JPH::Vec3 upTip = slashMid.mHand + (slashMid.mRotation * JPH::Vec3::sAxisY()) * sTip;
        EXPECT_GT(upTip.GetZ(), 55.0f);

        // 3rd-person ground-clipped orbital camera below the chest (origin.z = -65)
        // looking +55 deg up into the sky must not flatten elevation toward 0.
        WheelAimInput tpClipped;
        tpClipped.mLookPitch = -pitchUp;
        tpClipped.mRayOrigin = JPH::Vec3(0.0f, 10.0f, -65.0f);
        tpClipped.mRayDirection = skyRay;
        const WheelAim tpAim = solveWheelAim(tpClipped, sChop, sTip);
        EXPECT_GE(tpAim.mElevation, pitchUp - 1e-3f);

        // Looking steep up at a flyer while a ground foe stands ahead must not
        // yank upward elevation down onto the ground foe.
        WheelAimInput flyerOverGroundFoe = fp;
        flyerOverGroundFoe.mFoe = JPH::Vec3(0.0f, 60.0f, -15.0f);
        const WheelAim overAim = solveWheelAim(flyerOverGroundFoe, sChop, sTip);
        EXPECT_GT(overAim.mElevation, 48.0f * sDegree);
    }

    TEST(WheelAimTest, DownwardClickPreservesReachAndBriskLowStoop)
    {
        const float pitchDown = 50.0f * sDegree;
        WheelAimInput down;
        down.mLookPitch = pitchDown;
        down.mRayOrigin = JPH::Vec3(0.0f, 4.0f, 22.0f);
        down.mRayDirection = JPH::Vec3(0.0f, std::cos(pitchDown), -std::sin(pitchDown));

        WheelAim aim = solveWheelAim(down, 0.0f, sTip);
        steerWheelAim(aim, 0.0f, 0.0f, 0.0f, true);
        EXPECT_LT(aim.mElevation, -35.0f * sDegree);
        EXPECT_GT(aim.mLowWant, 0.4f);

        ChamberPose lowSlash;
        lowSlash.mHand = JPH::Vec3(0.0f, 32.0f, 2.0f);
        lowSlash.mRotation = JPH::Quat::sIdentity();
        putInPlane(lowSlash, aim, 1.0f, JPH::Vec3::sAxisY(), sTip);
        EXPECT_LT(lowSlash.mHand.GetZ(), -18.0f);
        EXPECT_GT(lowSlash.mHand.Length(), 31.5f);
    }

    TEST(WheelAimTest, FirstPersonSwingsAndThrustsSliceDirectlyThroughCrosshair)
    {
        const JPH::Vec3 eye(0.0f, 4.0f, 22.0f);
        const struct Case
        {
            float yaw;
            float pitch;
        } views[] = {
            { 0.0f, 0.0f },
            { 15.0f * sDegree, 45.0f * sDegree },
            { -15.0f * sDegree, -45.0f * sDegree },
        };
        const float cutAngles[] = {
            0.0f, 0.25f * sPi, sChop, 0.75f * sPi, sPi, 1.25f * sPi, 1.75f * sPi
        };
        const struct LineSet
        {
            const WheelLines* lines;
            float tip;
            bool twoHanded;
            bool pointThrust;
        } lineSets[] = {
            { &weaponLines(), sTip, false, false },
            { &greatswordLines(), 85.0f, true, false },
            { &heavyAxeLines(), 44.0f, true, false },
            { &haftLines(true, true, true), 68.0f, true, true },
        };

        for (const auto& set : lineSets)
        {
            for (const auto& view : views)
            {
                const float cy = std::cos(view.yaw), sy = std::sin(view.yaw);
                const float cp = std::cos(view.pitch), sp = std::sin(view.pitch);
                const JPH::Vec3 ray(sy * cp, cy * cp, sp);

                for (float cutAngle : cutAngles)
                {
                    WheelPlanner planner;
                    WheelStriker striker;
                    striker.mLines = set.lines;
                    striker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
                    striker.mTip = set.tip;
                    striker.mTwoHanded = set.twoHanded;
                    striker.mPointThrust = set.pointThrust;
                    WheelActor actor;
                    actor.mPlayer = true;
                    actor.mCutReach = 0.8f;
                    WheelHooks hooks;
                    hooks.mClickLine = [cutAngle] { return cutAngle; };

                    WheelAimInput aimIn;
                    aimIn.mPlayer = true;
                    aimIn.mFirstPerson = true;
                    aimIn.mLookPitch = -view.pitch;
                    aimIn.mRayOrigin = eye;
                    aimIn.mRayDirection = ray;
                    aimIn.mFoe = JPH::Vec3(-28.0f, 55.0f, -12.0f); // ignored by player

                    auto stepOnce = [&](bool held, float dt = 1.0f / 60.0f) {
                        WheelInput in;
                        in.mDt = dt;
                        in.mHeld = held;
                        in.mShoulder = JPH::Vec3(18.0f, 0.0f, 14.0f);
                        in.mArmLength = 55.0f;
                        WheelEvents ev;
                        return planner.step(in, striker, actor, hooks, &aimIn, ev);
                    };

                    stepOnce(true);
                    stepOnce(true);
                    stepOnce(false);
                    float worstPlaneErr = 0.0f;
                    int samples = 0;
                    for (int i = 0; i < 600; ++i)
                    {
                        const ChamberPose pose = stepOnce(false, 1.0f / 240.0f);
                        if (planner.stage() == WheelStage::Cut && planner.shownU() > 1.35f && planner.shownU() < 1.82f)
                        {
                            const JPH::Vec3 blade
                                = (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                            const JPH::Vec3 sweet = pose.mHand + blade * (0.75f * set.tip);
                            const float err = std::abs((sweet - eye).Dot(planner.aim().mPlaneNormal));
                            worstPlaneErr = std::max(worstPlaneErr, err);
                            ++samples;
                        }
                    }
                    EXPECT_GE(samples, 5);
                    EXPECT_LT(worstPlaneErr, 0.25f);
                }

                // 1st-person thrust points its tip directly onto the eye crosshair ray.
                WheelPlanner thrustPlanner;
                WheelStriker striker;
                striker.mLines = set.lines;
                striker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
                striker.mTip = set.tip;
                striker.mTwoHanded = set.twoHanded;
                striker.mPointThrust = set.pointThrust;
                WheelActor actor;
                actor.mPlayer = true;
                WheelHooks hooks;
                hooks.mClickLine = [] { return sThrust; };

                WheelAimInput aimIn;
                aimIn.mPlayer = true;
                aimIn.mFirstPerson = true;
                aimIn.mLookPitch = -view.pitch;
                aimIn.mRayOrigin = eye;
                aimIn.mRayDirection = ray;

                auto stepThrust = [&](bool held, float dragRight = 0.0f, float dragUp = 0.0f) {
                    WheelInput in;
                    in.mHeld = held;
                    in.mDragRight = dragRight;
                    in.mDragUp = dragUp;
                    WheelEvents ev;
                    return thrustPlanner.step(in, striker, actor, hooks, &aimIn, ev);
                };

                stepThrust(true);
                stepThrust(true);
                stepThrust(false);
                float bestRayMiss = 999.0f;
                for (int i = 0; i < 180; ++i)
                {
                    const ChamberPose pose = stepThrust(false);
                    if (thrustPlanner.stage() == WheelStage::Cut && thrustPlanner.shownU() > 1.55f)
                    {
                        const JPH::Vec3 blade = (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                        const JPH::Vec3 tipRel = pose.mHand + blade * set.tip - eye;
                        const float miss = (tipRel - ray * tipRel.Dot(ray)).Length();
                        bestRayMiss = std::min(bestRayMiss, miss);
                    }
                }
                EXPECT_LT(bestRayMiss, 0.25f);
            }
        }
    }

    TEST(WheelAimTest, TwoHandedFirstPersonSwingsAndThrustsStayInsideBothArmsAndHitCrosshair)
    {
        // Real Morrowind biped dimensions in chest-centre frame:
        // shoulders at (+-11.5, 0, 6), arm reach ~36 u, eye at (0, 6, 22).
        const JPH::Vec3 rightShoulder(11.5f, 0.0f, 6.0f);
        const JPH::Vec3 leftShoulder(-11.5f, 0.0f, 6.0f);
        constexpr float armLength = 36.0f;
        constexpr float maxAllowedReach = 0.94f * armLength + 0.05f;
        const JPH::Vec3 eye(0.0f, 6.0f, 22.0f);

        const struct GripCase
        {
            const WheelLines* lines;
            float tip;
            JPH::Vec3 supportFromHand;
            bool pointThrust;
        } grips[] = {
            // Claymore on dedicated greatsword lines: pommel grip 15 u behind primary hand
            { &greatswordLines(), 85.0f, JPH::Vec3(0.0f, -15.0f, 0.0f), false },
            // Claymore on legacy weapon lines: pommel grip 15 u behind primary hand
            { &weaponLines(), 85.0f, JPH::Vec3(0.0f, -15.0f, 0.0f), false },
            // Heavy battleaxe / warhammer: haft grip 18 u behind primary hand
            { &heavyAxeLines(), 46.0f, JPH::Vec3(0.0f, -18.0f, 0.0f), false },
            // Wide spear / staff: rear hand 22 u behind primary hand
            { &haftLines(true, true, true), 68.0f, JPH::Vec3(0.0f, -22.0f, 0.0f), true },
            // Half-sword long blade: support hand 22 u ahead on the blade
            { &weaponLines(), 58.0f, JPH::Vec3(0.0f, 22.0f, 0.0f), false },
        };

        const struct ViewCase
        {
            float yaw;
            float pitch;
        } views[] = {
            { 0.0f, 0.0f },
            { 15.0f * sDegree, 42.0f * sDegree },
            { -15.0f * sDegree, -42.0f * sDegree },
        };

        const float cutAngles[] = {
            0.0f, 0.25f * sPi, sChop, 0.75f * sPi, sPi, 1.25f * sPi, 1.75f * sPi
        };

        for (const auto& grip : grips)
        {
            for (const auto& view : views)
            {
                const float cy = std::cos(view.yaw), sy = std::sin(view.yaw);
                const float cp = std::cos(view.pitch), sp = std::sin(view.pitch);
                const JPH::Vec3 ray(sy * cp, cy * cp, sp);

                for (float cutAngle : cutAngles)
                {
                    WheelPlanner planner;
                    WheelStriker striker;
                    striker.mLines = grip.lines;
                    striker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
                    striker.mTip = grip.tip;
                    striker.mTwoHanded = true;
                    striker.mSupportFromHand = grip.supportFromHand;
                    striker.mPointThrust = grip.pointThrust;
                    WheelActor actor;
                    actor.mPlayer = true;
                    actor.mCutReach = 0.8f;
                    actor.mTwoHandReach = 0.8f;
                    WheelHooks hooks;
                    hooks.mClickLine = [cutAngle] { return cutAngle; };

                    WheelAimInput aimIn;
                    aimIn.mPlayer = true;
                    aimIn.mFirstPerson = true;
                    aimIn.mLookPitch = -view.pitch;
                    aimIn.mRayOrigin = eye;
                    aimIn.mRayDirection = ray;

                    auto stepOnce = [&](bool held, float dt = 1.0f / 60.0f) {
                        WheelInput in;
                        in.mDt = dt;
                        in.mHeld = held;
                        in.mShoulder = rightShoulder;
                        in.mSupportShoulder = leftShoulder;
                        in.mArmLength = armLength;
                        in.mSupportArmLength = armLength;
                        WheelEvents ev;
                        return planner.step(in, striker, actor, hooks, &aimIn, ev);
                    };

                    stepOnce(true);
                    stepOnce(true);
                    stepOnce(false);

                    float worstRightReach = 0.0f;
                    float worstLeftReach = 0.0f;
                    float worstPlaneErr = 0.0f;
                    int cutSamples = 0;
                    for (int i = 0; i < 600; ++i)
                    {
                        const ChamberPose pose = stepOnce(false, 1.0f / 240.0f);
                        const JPH::Vec3 supportHand = pose.mHand + pose.mRotation * grip.supportFromHand;
                        worstRightReach = std::max(worstRightReach, (pose.mHand - rightShoulder).Length());
                        worstLeftReach = std::max(worstLeftReach, (supportHand - leftShoulder).Length());

                        if (planner.stage() == WheelStage::Cut && planner.shownU() > 1.35f && planner.shownU() < 1.82f)
                        {
                            const JPH::Vec3 blade
                                = (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                            const JPH::Vec3 sweet = pose.mHand + blade * (0.75f * grip.tip);
                            const float err = std::abs((sweet - eye).Dot(planner.aim().mPlaneNormal));
                            worstPlaneErr = std::max(worstPlaneErr, err);
                            ++cutSamples;
                        }
                    }
                    EXPECT_LE(worstRightReach, maxAllowedReach) << "angle=" << cutAngle << " pitch=" << view.pitch;
                    EXPECT_LE(worstLeftReach, maxAllowedReach) << "angle=" << cutAngle << " pitch=" << view.pitch;
                    EXPECT_GE(cutSamples, 5);
                    EXPECT_LT(worstPlaneErr, 0.25f) << "angle=" << cutAngle << " pitch=" << view.pitch;
                }

                // Thrust check: both hands remain inside anatomical reach AND tip pierces crosshair ray.
                WheelPlanner thrustPlanner;
                WheelStriker striker;
                striker.mLines = grip.lines;
                striker.mAxes = { JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX() };
                striker.mTip = grip.tip;
                striker.mTwoHanded = true;
                striker.mSupportFromHand = grip.supportFromHand;
                striker.mPointThrust = grip.pointThrust;
                WheelActor actor;
                actor.mPlayer = true;
                WheelHooks hooks;
                hooks.mClickLine = [] { return sThrust; };

                WheelAimInput aimIn;
                aimIn.mPlayer = true;
                aimIn.mFirstPerson = true;
                aimIn.mLookPitch = -view.pitch;
                aimIn.mRayOrigin = eye;
                aimIn.mRayDirection = ray;

                auto stepThrust = [&](bool held) {
                    WheelInput in;
                    in.mHeld = held;
                    in.mShoulder = rightShoulder;
                    in.mSupportShoulder = leftShoulder;
                    in.mArmLength = armLength;
                    in.mSupportArmLength = armLength;
                    WheelEvents ev;
                    return thrustPlanner.step(in, striker, actor, hooks, &aimIn, ev);
                };

                stepThrust(true);
                stepThrust(true);
                stepThrust(false);
                float worstRightReach = 0.0f;
                float worstLeftReach = 0.0f;
                float bestRayMiss = 999.0f;
                for (int i = 0; i < 180; ++i)
                {
                    const ChamberPose pose = stepThrust(false);
                    const JPH::Vec3 supportHand = pose.mHand + pose.mRotation * grip.supportFromHand;
                    worstRightReach = std::max(worstRightReach, (pose.mHand - rightShoulder).Length());
                    worstLeftReach = std::max(worstLeftReach, (supportHand - leftShoulder).Length());
                    if (thrustPlanner.stage() == WheelStage::Cut && thrustPlanner.shownU() > 1.55f)
                    {
                        const JPH::Vec3 blade = (pose.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                        const JPH::Vec3 tipRel = pose.mHand + blade * grip.tip - eye;
                        const float miss = (tipRel - ray * tipRel.Dot(ray)).Length();
                        bestRayMiss = std::min(bestRayMiss, miss);
                    }
                }
                EXPECT_LE(worstRightReach, maxAllowedReach);
                EXPECT_LE(worstLeftReach, maxAllowedReach);
                EXPECT_LT(bestRayMiss, 0.25f);
            }
        }
    }

    TEST(WheelAimTest, NpcDownwardThrustOverProneTargetTriggersLowStoopAndReachesDown)
    {
        WheelAimInput npc;
        npc.mPlayer = false;
        npc.mFoeDowned = true;
        npc.mFoe = JPH::Vec3(0.0f, 0.5f, -75.0f); // directly underfoot
        WheelAim aim = solveWheelAim(npc, sThrust, sTip);
        steerWheelAim(aim, sThrust, 0.0f, 0.0f, true);
        EXPECT_GT(aim.mFoeAssist, 0.95f);
        EXPECT_LT(aim.mElevation, -1.1f);
        EXPECT_GT(aim.mLowWant, 0.9f);

        // Also at 45 u ahead and 75 u below chest: downward thrust extends toward prone torso.
        npc.mFoe = JPH::Vec3(12.0f, 45.0f, -75.0f);
        aim = solveWheelAim(npc, sThrust, sTip);
        steerWheelAim(aim, sThrust, 0.0f, 0.0f, true);
        EXPECT_GT(aim.mFoeAssist, 0.95f);
        EXPECT_GT(aim.mLowWant, 0.8f);
        ChamberPose thrustPose;
        thrustPose.mHand = JPH::Vec3(0.0f, 25.0f, 0.0f);
        thrustPose.mRotation = JPH::Quat::sIdentity();
        turnThrust(thrustPose, aim, 1.0f);
        const float zBefore = thrustPose.mHand.GetZ();
        reachShort(thrustPose, aim, 1.85f, 35.0f);
        EXPECT_LT(thrustPose.mHand.GetZ(), zBefore - 5.0f);
    }

    TEST(WheelAimTest, CrouchedPlayerUnlocksSteepDownwardAimFloorForGroundTargets)
    {
        WheelAimInput standing;
        standing.mPlayer = true;
        standing.mFirstPerson = true;
        standing.mRayOrigin = JPH::Vec3(0.0f, 6.0f, 16.0f);
        standing.mRayDirection = JPH::Vec3(0.0f, 0.28f, -0.96f).Normalized(); // ~-74 deg down

        const WheelAim standAim = solveWheelAim(standing, sChop, sTip);
        EXPECT_NEAR(standAim.mFloor, 0.9f, 1e-3f);
        EXPECT_NEAR(standAim.mElevation, -0.9f, 1e-3f);

        WheelAimInput crouched = standing;
        crouched.mCrouched = true;
        const WheelAim crouchAim = solveWheelAim(crouched, sChop, sTip);
        EXPECT_GE(crouchAim.mFloor, 1.29f);
        EXPECT_LT(crouchAim.mElevation, -1.20f);

        crouched.mFoeDowned = true;
        const WheelAim crouchDowned = solveWheelAim(crouched, sChop, sTip);
        EXPECT_GE(crouchDowned.mFloor, 1.37f);
    }

    TEST(WheelAimTest, ClearWeaponFromShieldKeepsRightHandAndBladeOutOfOwnShield)
    {
        ShieldClearanceInput in;
        in.mShieldCenter = JPH::Vec3(-8.0f, 22.0f, -4.0f);
        in.mShieldHalfWidth = 13.0f;
        in.mShieldHalfHeight = 20.0f;
        in.mShieldDepth = 9.0f;
        in.mRightShoulder = JPH::Vec3(11.5f, 0.0f, 6.0f);
        in.mRightArmLength = 52.0f;

        // Recover/guard pose crossing deep into the shield pocket: pushed right of the shield.
        ChamberPose recover;
        recover.mHand = JPH::Vec3(-12.0f, 22.0f, -2.0f);
        recover.mRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 1.35f); // blade pointing left-back
        in.mCutting = false;
        clearWeaponFromShield(recover, JPH::Vec3::sAxisY(), in);
        EXPECT_GE(recover.mHand.GetX(), in.mShieldCenter.GetX() + in.mShieldHalfWidth + 2.9f);
        const JPH::Vec3 recoveredBlade = recover.mRotation * JPH::Vec3::sAxisY();
        EXPECT_GE(recoveredBlade.GetY(), 0.50f);

        // Active right-to-left slash: swept in front of the shield face without plunging into it.
        ChamberPose slash;
        slash.mHand = JPH::Vec3(-10.0f, 24.0f, 0.0f);
        slash.mRotation = JPH::Quat::sIdentity();
        in.mCutting = true;
        clearWeaponFromShield(slash, JPH::Vec3::sAxisY(), in);
        EXPECT_GE(slash.mHand.GetX(), -2.01f);
        EXPECT_GE(slash.mHand.GetY(), in.mShieldCenter.GetY() + in.mShieldDepth + 3.9f);
        EXPECT_LE((slash.mHand - *in.mRightShoulder).Length(), 0.94f * in.mRightArmLength + 0.05f);
    }

    TEST(WheelAimTest, SteepDownwardFirstPersonLowersHandAnchorWhileKeepingDirection)
    {
        const float pitchDown = 65.0f * sDegree;
        WheelAimInput fp;
        fp.mPlayer = true;
        fp.mFirstPerson = true;
        fp.mFoeDowned = true;
        fp.mLookPitch = pitchDown;
        fp.mRayOrigin = JPH::Vec3(0.0f, 6.0f, 22.0f);
        fp.mRayDirection = JPH::Vec3(0.0f, std::cos(pitchDown), -std::sin(pitchDown));
        fp.mFoe = JPH::Vec3(0.0f, 48.0f, -88.0f);

        const WheelAim aim = solveWheelAim(fp, sChop, 24.0f);
        EXPECT_NEAR(aim.mDirection.GetY(), std::cos(pitchDown), 1e-4f);
        EXPECT_NEAR(aim.mDirection.GetZ(), -std::sin(pitchDown), 1e-4f);

        ChamberPose chop;
        chop.mHand = JPH::Vec3(0.0f, 28.0f, 2.0f);
        chop.mRotation = JPH::Quat::sIdentity();
        putInPlane(chop, aim, 1.0f, JPH::Vec3::sAxisY(), 24.0f);
        EXPECT_LT(chop.mHand.GetZ(), -35.0f);

        // Horizontal slash at -65 deg also stays low and reaches downward along aim direction.
        const WheelAim slashAim = solveWheelAim(fp, 0.0f, 24.0f);
        ChamberPose slash;
        slash.mHand = JPH::Vec3(12.0f, 24.0f, 2.0f);
        slash.mRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.7f);
        putInPlane(slash, slashAim, 1.0f, JPH::Vec3::sAxisY(), 24.0f);
        EXPECT_LT(slash.mHand.GetZ(), -40.0f);
        EXPECT_GT(slash.mHand.GetY(), 15.0f);
    }
}
