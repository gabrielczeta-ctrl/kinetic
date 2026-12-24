#include <ragdollcore/roothold.hpp>
#include <ragdollcore/rootstep.hpp>
#include <ragdollcore/rootstrength.hpp>
#include <ragdollcore/uprightholder.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <array>
#include <optional>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    constexpr float sDt = 1.0f / 60.0f;

    // A body as the hold rules read it; records what stepRootHold asks for.
    struct RecordingPort final : RootStepPort
    {
        std::vector<std::string> mCalls;
        RootHoldInput mBody;
        RootHoldState mHold;
        RootStrengthState mStrengthState;
        RootStrengthInput mStrengthInput;
        RootHitRecovery mHit;
        bool mSoft = true;
        bool mInterrupted = false;
        float mRecovered = -1.0f;
        std::optional<RootStrength> mStrength;
        bool mRecoveryOwnsSeen = false;

        void measureHold(RootHoldInput& in, RootHoldState& state) override
        {
            mCalls.emplace_back("measureHold");
            in = mBody;
            state = mHold;
        }
        void retakeDecided(const RootRetake&, const RootHoldState& state) override
        {
            mCalls.emplace_back("retakeDecided");
            mHold = state;
        }
        bool interrupted() override
        {
            mCalls.emplace_back("interrupted");
            return mInterrupted;
        }
        bool softRoot() override
        {
            mCalls.emplace_back("softRoot");
            return mSoft;
        }
        void measureHitRecovery(RootHitRecovery& in) override
        {
            mCalls.emplace_back("measureHitRecovery");
            in = mHit;
        }
        void hitRecovered(float strength) override
        {
            mCalls.emplace_back("hitRecovered");
            mRecovered = strength;
        }
        void measureStrength(const RootRetake& retake, float, RootStrengthInput& in, RootStrengthState& state) override
        {
            mCalls.emplace_back("measureStrength");
            mRecoveryOwnsSeen = retake.mRecoveryOwns;
            in = mStrengthInput;
            // As the engine does: the strength reads what the hit recovery left.
            in.mHitStrength = mRecovered;
            state = mStrengthState;
        }
        void strengthDecided(const RootStrength& strength, const RootStrengthState& state, const RootRetake&, float) override
        {
            mCalls.emplace_back("strengthDecided");
            mStrength = strength;
            mStrengthState = state;
        }
        void toppleDecided(const ToppleEvents&, const RootHoldState& state) override
        {
            mCalls.emplace_back("toppleDecided");
            mHold = state;
        }
    };

    RootHoldInput body(ActiveControllerMode mode, float up = 1.0f, float speed = 0.0f)
    {
        RootHoldInput in;
        in.mMode = mode;
        in.mKnown = true;
        in.mTorsoUpDot = up;
        in.mCenterOfMassSpeed = speed;
        in.mRootKinematic = true;
        return in;
    }

    TEST(RootStepTest, aSoftRootRunsEveryStageInOrder)
    {
        RecordingPort port;
        port.mBody = body(ActiveControllerMode::Standing);

        const RootStepResult result = stepRootHold(port, {}, {}, true, true, sDt);

        const std::vector<std::string> expected{ "measureHold", "retakeDecided", "interrupted", "softRoot",
            "measureHitRecovery", "hitRecovered", "measureStrength", "strengthDecided", "measureHold", "toppleDecided",
            "measureHold" };
        EXPECT_EQ(port.mCalls, expected);
        EXPECT_TRUE(result.mSoftRoot);
        EXPECT_TRUE(result.mStrength.has_value());
        EXPECT_TRUE(result.mRetake.mDriven);
        EXPECT_TRUE(result.mHeld);
    }

    TEST(RootStepTest, aRootThatIsNotSoftSkipsTheStrengthAndTheTopple)
    {
        RecordingPort port;
        port.mSoft = false;
        port.mBody = body(ActiveControllerMode::Standing);

        const RootStepResult result = stepRootHold(port, {}, {}, true, true, sDt);

        const std::vector<std::string> expected{ "measureHold", "retakeDecided", "interrupted", "softRoot",
            "measureHold" };
        EXPECT_EQ(port.mCalls, expected);
        EXPECT_FALSE(result.mStrength.has_value());
        EXPECT_TRUE(result.mHeld);
    }

    TEST(RootStepTest, theStrengthReadsWhatTheHitRecoveryLeft)
    {
        RecordingPort port;
        port.mBody = body(ActiveControllerMode::Standing);
        port.mHit.mStrength = 0.5f;
        port.mHit.mPerSecond = 6.0f;
        port.mHit.mWeaponControl = 1.0f;

        stepRootHold(port, {}, {}, true, true, sDt);

        // Recovered before the strength was measured.
        EXPECT_NEAR(port.mRecovered, 0.5f + 6.0f * sDt, 1e-5f);
        ASSERT_TRUE(port.mStrength.has_value());
        EXPECT_NEAR(port.mStrength->mHeld, port.mRecovered, 1e-5f);
    }

    TEST(RootStepTest, aBodyThatTopplesIsNotHeldOnTheSameStep)
    {
        RecordingPort port;
        // Tipped past the line, and long enough already.
        port.mBody = body(ActiveControllerMode::Standing, 0.2f);
        port.mHold.mToppleTime = 0.15f;
        port.mHold.mToppleLastUp = 0.3f;

        const RootStepResult result = stepRootHold(port, {}, {}, true, true, sDt);

        EXPECT_TRUE(result.mTopple.mToppled);
        EXPECT_TRUE(port.mHold.mToppled);
        // The final verdict read the state the topple stored.
        EXPECT_FALSE(result.mHeld);
    }

    TEST(RootStepTest, aGetUpOwnsTheRootAndTellsTheStrength)
    {
        RecordingPort port;
        port.mBody = body(ActiveControllerMode::GettingUp, 0.1f);
        port.mHold.mPhysicsOwned = true;
        port.mHold.mLandingReleased = true;

        const RootStepResult result = stepRootHold(port, {}, {}, true, true, sDt);

        EXPECT_TRUE(result.mRetake.mRecoveryOwns);
        EXPECT_TRUE(port.mRecoveryOwnsSeen);
        EXPECT_FALSE(result.mTopple.mToppled);
        EXPECT_TRUE(result.mHeld);
    }

    TEST(RootStepTest, anInterruptedOrUnpoweredBodyIsNotHeld)
    {
        RecordingPort port;
        port.mBody = body(ActiveControllerMode::Standing);

        port.mInterrupted = true;
        EXPECT_FALSE(stepRootHold(port, {}, {}, true, true, sDt).mHeld);
        port.mInterrupted = false;
        EXPECT_FALSE(stepRootHold(port, {}, {}, true, false, sDt).mHeld);
        EXPECT_FALSE(stepRootHold(port, {}, {}, false, true, sDt).mHeld);
        EXPECT_TRUE(stepRootHold(port, {}, {}, true, true, sDt).mHeld);
    }

    TEST(RootStepTest, aFallingBodyIsLetGo)
    {
        RecordingPort port;
        port.mBody = body(ActiveControllerMode::Falling, 0.9f);

        const RootStepResult result = stepRootHold(port, {}, {}, true, true, sDt);

        EXPECT_FALSE(result.mRetake.mDriven);
        EXPECT_FALSE(result.mHeld);
    }

    // ---- stepRootTarget -------------------------------------------------------

    // A held root as the target rules read it; records what stepRootTarget asks for.
    struct RecordingTargetPort final : RootTargetPort
    {
        std::vector<std::string> mCalls;
        bool mSoft = true;
        RootGroundInput mGround;
        float mDrop = 0.0f;
        RootRecoilState mRecoil;
        RootOffsetInput mOffset;
        std::optional<float> mRise;
        JPH::RVec3 mActor = JPH::RVec3::sZero();
        float mOwnDrop = 0.0f;
        JumpCrouchState mCrouch;
        FootRouteInput mFeet;
        FootRouteState mRoute;
        JPH::RVec3 mPelvis = JPH::RVec3::sZero();
        RootFollowerState mFollower;
        StopAbsorbState mStop;
        JPH::Vec3 mShift = JPH::Vec3::sZero();
        JPH::RVec3 mPlanned = JPH::RVec3::sZero();
        JPH::RVec3 mDecided = JPH::RVec3::sZero();
        std::array<bool, 2> mRouted{};
        bool mUnrouted = false;

        void measureGround(RootGroundInput& in, float& drop) override
        {
            mCalls.emplace_back("measureGround");
            in = mGround;
            drop = mDrop;
        }
        void supportDropDecided(float drop) override
        {
            mCalls.emplace_back("supportDropDecided");
            mDrop = drop;
        }
        void measureRecoil(RootRecoilState& state) override
        {
            mCalls.emplace_back("measureRecoil");
            state = mRecoil;
        }
        void recoilDecided(const RootRecoilState& state) override
        {
            mCalls.emplace_back("recoilDecided");
            mRecoil = state;
        }
        void measureOffset(RootOffsetInput& in, std::optional<float>& rise, RunBobState&) override
        {
            mCalls.emplace_back("measureOffset");
            in = mOffset;
            rise = mRise;
        }
        void offsetDecided(JPH::Vec3Arg, const std::optional<float>& rise, const RunBobState&) override
        {
            mCalls.emplace_back("offsetDecided");
            mRise = rise;
        }
        void measureTarget(RootTargetInput& in) override
        {
            mCalls.emplace_back("measureTarget");
            in.mActor = mActor;
            in.mDrop = in.mDrop + mOwnDrop;
        }
        void measureJumpCrouch(JumpCrouchState& state) override
        {
            mCalls.emplace_back("measureJumpCrouch");
            state = mCrouch;
        }
        void jumpCrouchDecided(const JumpCrouchState& state) override
        {
            mCalls.emplace_back("jumpCrouchDecided");
            mCrouch = state;
        }
        void targetPlanned(JPH::Vec3Arg, JPH::RVec3Arg target) override
        {
            mCalls.emplace_back("targetPlanned");
            mPlanned = target;
        }
        bool softRoot() override
        {
            mCalls.emplace_back("softRoot");
            return mSoft;
        }
        void feetUnrouted() override
        {
            mCalls.emplace_back("feetUnrouted");
            mUnrouted = true;
        }
        void measureSupport(RootSupportInput&, RootSupportState&) override { mCalls.emplace_back("measureSupport"); }
        void supportDecided(float, const RootSupportState&) override { mCalls.emplace_back("supportDecided"); }
        void measureFeet(FootRouteInput& in, FootRouteState& state) override
        {
            mCalls.emplace_back("measureFeet");
            in = mFeet;
            state = mRoute;
        }
        void feetRouted(const std::array<bool, 2>& routed, const FootRouteState& state) override
        {
            mCalls.emplace_back("feetRouted");
            mRouted = routed;
            mRoute = state;
        }
        JPH::RVec3 measurePelvis() override
        {
            mCalls.emplace_back("measurePelvis");
            return mPelvis;
        }
        void yieldDecided(JPH::Vec3Arg) override { mCalls.emplace_back("yieldDecided"); }
        void measureFollower(RootFollowerState& state) override
        {
            mCalls.emplace_back("measureFollower");
            state = mFollower;
        }
        void followed(const RootFollowerState& state) override
        {
            mCalls.emplace_back("followed");
            mFollower = state;
        }
        void stepJump(float) override { mCalls.emplace_back("stepJump"); }
        void measureStop(StopAbsorbInput& in, StopAbsorbState& state) override
        {
            mCalls.emplace_back("measureStop");
            in.mPelvis = mPelvis;
            state = mStop;
        }
        void stopAbsorbed(const StopAbsorbState& state) override
        {
            mCalls.emplace_back("stopAbsorbed");
            mStop = state;
        }
        JPH::Vec3 swingShift() override
        {
            mCalls.emplace_back("swingShift");
            return mShift;
        }
        void softTargetDecided(JPH::RVec3Arg target) override
        {
            mCalls.emplace_back("softTargetDecided");
            mDecided = target;
        }
    };

    TEST(RootTargetStepTest, aSoftRootRunsEveryStageInOrder)
    {
        RecordingTargetPort port;

        const RootTargetResult result = stepRootTarget(port, {}, sDt);

        const std::vector<std::string> expected{ "measureGround", "supportDropDecided", "measureRecoil",
            "recoilDecided", "measureOffset", "offsetDecided", "measureTarget", "measureJumpCrouch",
            "jumpCrouchDecided", "targetPlanned", "softRoot", "measureSupport", "supportDecided", "measureFeet",
            "feetRouted", "measurePelvis", "yieldDecided", "measureFollower", "followed", "stepJump", "measureStop",
            "stopAbsorbed", "swingShift", "softTargetDecided" };
        EXPECT_EQ(port.mCalls, expected);
        EXPECT_TRUE(result.mSoftRoot);
    }

    TEST(RootTargetStepTest, aRootThatIsNotSoftStopsAtThePlannedTarget)
    {
        RecordingTargetPort port;
        port.mSoft = false;
        port.mActor = JPH::RVec3(1.0, 2.0, 3.0);
        port.mShift = JPH::Vec3(5.0f, 0.0f, 0.0f);

        const RootTargetResult result = stepRootTarget(port, {}, sDt);

        ASSERT_GE(port.mCalls.size(), 2u);
        EXPECT_EQ(port.mCalls[port.mCalls.size() - 2], "softRoot");
        EXPECT_EQ(port.mCalls.back(), "feetUnrouted");
        EXPECT_TRUE(port.mUnrouted);
        EXPECT_FALSE(result.mSoftRoot);
        EXPECT_NEAR(result.mTarget.GetX(), 1.0, 1e-6);
        EXPECT_NEAR(result.mTarget.GetZ(), 3.0, 1e-6);
    }

    TEST(RootTargetStepTest, theTargetIsTheActorPlusTheOffsetLessTheDropsAndTheCrouchPlusTheShift)
    {
        RecordingTargetPort port;
        port.mGround.mSupported = true;
        port.mActor = JPH::RVec3(10.0, 20.0, 30.0);
        port.mOffset.mOffset = JPH::Vec3(0.0f, 3.0f, 40.0f);
        port.mOwnDrop = 2.0f;
        port.mCrouch.mCrouch = 3.0f;
        port.mCrouch.mReleasePending = true; // the crouch is held until the jump is released
        port.mShift = JPH::Vec3(1.0f, 0.0f, 0.0f);

        const RootTargetResult result = stepRootTarget(port, {}, sDt);

        EXPECT_NEAR(result.mPlanned.GetX(), 10.0, 1e-5);
        EXPECT_NEAR(result.mPlanned.GetY(), 23.0, 1e-5);
        EXPECT_NEAR(result.mPlanned.GetZ(), 65.0, 1e-5);
        EXPECT_NEAR(port.mPlanned.GetZ(), 65.0, 1e-5);
        EXPECT_NEAR(result.mTarget.GetX(), 11.0, 1e-5);
        EXPECT_NEAR(result.mTarget.GetY(), 23.0, 1e-5);
        EXPECT_NEAR(result.mTarget.GetZ(), 65.0, 1e-5);
        EXPECT_NEAR(port.mDecided.GetX(), 11.0, 1e-5);
    }

    TEST(RootTargetStepTest, theGiveIsMeasuredAgainstTheTargetBeforeItFollows)
    {
        RecordingTargetPort port;
        port.mActor = JPH::RVec3(0.0, 0.0, 70.0);
        // The follower lags 50 u behind; the pelvis is pushed 10 u off the target.
        port.mFollower.mPrevious = JPH::RVec3(0.0, 0.0, 70.0);
        port.mFollower.mFollower = JPH::RVec3(-50.0, 0.0, 70.0);
        port.mPelvis = JPH::RVec3(10.0, 0.0, 70.0);
        RootTargetSettings settings;
        settings.mYieldDeadZone = 2.0f;
        settings.mYieldGain = 4.0f;
        settings.mYieldMaximumSpeed = 100.0f;
        settings.mInertia = 100.0f;
        settings.mStop.mAbsorb = 0.0f;

        const RootTargetResult result = stepRootTarget(port, settings, sDt);

        EXPECT_LT(result.mTarget.GetX(), -40.0);
        // (10 - 2) x 4; against the lagging follower it would be the cap, 100.
        EXPECT_NEAR(result.mYield.GetX(), 32.0f, 1e-4f);
    }

    TEST(RootTargetStepTest, theRulesKeepTheirStateThroughThePort)
    {
        RecordingTargetPort port;
        port.mGround.mStill = true;
        port.mGround.mOnGround = true;
        port.mRecoil.mVelocity = JPH::Vec3(60.0f, 0.0f, 0.0f);
        port.mOffset.mOffset = JPH::Vec3(0.0f, 0.0f, 40.0f);

        stepRootTarget(port, {}, sDt);
        port.mOffset.mOffset = JPH::Vec3(0.0f, 0.0f, 70.0f); // the clip snaps up 30 u in a step
        const RootTargetResult result = stepRootTarget(port, {}, sDt);

        EXPECT_NEAR(port.mDrop, 2.0f * 40.0f * sDt, 1e-5f);
        EXPECT_GT(port.mRecoil.mOffset.GetX(), 0.0f);
        ASSERT_TRUE(port.mRise.has_value());
        EXPECT_NEAR(*port.mRise, 40.0f + 90.0f * sDt, 1e-4f);
        EXPECT_NEAR(result.mOffset.GetZ(), 40.0f + 90.0f * sDt, 1e-4f);
    }

    TEST(RootTargetRulesTest, theSettleDropLowersAStillUnsupportedBodyOnTheGroundAndComesBack)
    {
        const SupportDropSettings settings;
        float drop = 0.0f;
        for (int i = 0; i < 60; ++i)
            drop = stepSupportDrop(drop, false, true, true, settings, sDt);
        EXPECT_NEAR(drop, 10.0f, 1e-4f);

        EXPECT_EQ(stepSupportDrop(0.0f, false, true, false, settings, sDt), 0.0f); // in the air
        EXPECT_EQ(stepSupportDrop(0.0f, false, false, true, settings, sDt), 0.0f); // travel asked

        for (int i = 0; i < 15; ++i)
            drop = stepSupportDrop(drop, true, true, true, settings, sDt);
        EXPECT_NEAR(drop, 5.0f, 1e-3f);
        SupportDropSettings never;
        never.mRecover = 0.0f;
        EXPECT_EQ(stepSupportDrop(5.0f, true, true, true, never, sDt), 5.0f);
    }

    TEST(RootTargetRulesTest, theRecoilIsBoundedAndComesBack)
    {
        const RootRecoilSettings settings;
        RootRecoilState state;
        state.mVelocity = JPH::Vec3(0.0f, 2000.0f, 0.0f);
        float furthest = 0.0f;
        for (int i = 0; i < 240; ++i)
        {
            stepRootRecoil(state, settings, sDt);
            furthest = std::max(furthest, state.mOffset.Length());
        }
        EXPECT_NEAR(furthest, 12.0f, 1e-3f);
        EXPECT_LT(state.mOffset.Length(), 0.1f);
        EXPECT_LT(state.mVelocity.Length(), 1.0f);
    }

    TEST(RootTargetRulesTest, theRiseCapHoldsASnapAndNotADrop)
    {
        std::optional<float> last;
        EXPECT_EQ(capRootRise(last, 40.0f, 90.0f, sDt), 40.0f); // the first step is not capped
        EXPECT_NEAR(capRootRise(last, 70.0f, 90.0f, sDt), 41.5f, 1e-4f);
        EXPECT_EQ(capRootRise(last, 10.0f, 90.0f, sDt), 10.0f);
        std::optional<float> off;
        EXPECT_EQ(capRootRise(off, 40.0f, 0.0f, sDt), 40.0f);
        EXPECT_EQ(capRootRise(off, 70.0f, 0.0f, sDt), 70.0f);
        EXPECT_FALSE(off.has_value());
    }

    TEST(RootTargetRulesTest, theJumpCrouchSinksReleasesAndEasesOff)
    {
        JumpCrouchState state;
        state.mAnticipation = 0.09f;
        int steps = 0;
        while (!state.mReleasePending && steps < 100)
        {
            stepJumpCrouch(state, sDt);
            ++steps;
        }
        EXPECT_EQ(steps, 6); // 0.09 s at 60 Hz
        EXPECT_NEAR(state.mCrouch, 6.0f * 90.0f * sDt, 1e-4f);

        // Held while the release is pending; eased off once it has been taken.
        const float held = state.mCrouch;
        stepJumpCrouch(state, sDt);
        EXPECT_EQ(state.mCrouch, held);
        state.mReleasePending = false;
        for (int i = 0; i < 60; ++i)
            stepJumpCrouch(state, sDt);
        EXPECT_EQ(state.mCrouch, 0.0f);

        JumpCrouchState deep;
        deep.mAnticipation = 1.0f;
        for (int i = 0; i < 30; ++i)
            stepJumpCrouch(deep, sDt);
        EXPECT_EQ(deep.mCrouch, 14.0f);
    }

    TEST(RootTargetRulesTest, aStandingBodyTakesItsWeightOffTheFootFootfallSwings)
    {
        FootRouteSettings settings;
        FootRouteState state;
        FootRouteInput in;
        in.mTouching = { true, true };
        in.mFootfall = true;
        in.mSwinging = { false, true };

        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, false }));
        settings.mFootfallMoving = false;
        in.mRequestSpeed = 100.0f; // walking, by the standing rule alone: both keep it
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
        in.mRequestSpeed = 0.0f;
        in.mTouching = { false, true }; // the swinging foot is the only one down: it keeps it
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ false, true }));
        in.mTouching = { true, true };
        settings.mFootfallStanding = false;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
    }

    TEST(RootTargetRulesTest, aMovingBodyTakesItsWeightOffTheFootFootfallSwings)
    {
        FootRouteSettings settings;
        FootRouteState state;
        FootRouteInput in;
        in.mTouching = { true, true };
        in.mFootfall = true;
        in.mSwinging = { false, true };
        in.mRequestSpeed = 300.0f;

        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, false }));
        in.mTouching = { false, true }; // the swinging foot is the only one down: still none through it
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ false, false }));
        in.mTouching = { true, true };
        in.mSwinging = { true, true }; // a run's flight with both feet brushing the floor
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ false, false }));
        in.mSwinging = { false, false };
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
        in.mSwinging = { false, true };
        in.mFootfall = false; // Footfall does not drive the legs: its swing flags mean nothing
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
        in.mFootfall = true;
        settings.mFootfallMoving = false;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
    }

    TEST(RootTargetRulesTest, theClipsSwingFootTakesNoWeightWhileTheOtherIsDown)
    {
        FootRouteSettings settings;
        settings.mFootfallStanding = false;
        settings.mSwingLift = 4.0f;
        FootRouteState state;
        FootRouteInput in;
        in.mTouching = { true, true };
        in.mClipFeetKnown = true;

        in.mClipLeftOverRight = 5.0f;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ false, true }));
        in.mClipLeftOverRight = -5.0f;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, false }));
        in.mClipLeftOverRight = 2.0f;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
        in.mClipFeetKnown = false;
        in.mClipLeftOverRight = 5.0f;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
    }

    TEST(RootTargetRulesTest, aLiftedSoleFootGoesUnroutedOnlyForTheHold)
    {
        FootRouteSettings settings;
        settings.mFootfallStanding = false;
        settings.mLift = 4.0f;
        FootRouteState state;
        FootRouteInput in;
        in.mTouching = { true, false };
        in.mClipFeetKnown = true;
        in.mClipFootHeight = { 6.0f, 0.0f }; // the clip has lifted the only foot that touches

        for (int i = 0; i < 4; ++i)
            EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ false, false })) << i;
        // Past 0.08 s it takes the weight back, and keeps it.
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, false }));
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, false }));

        // The other foot touching unlifted takes it at once.
        FootRouteState fresh;
        in.mTouching = { true, true };
        EXPECT_EQ(routeRootFeet(in, settings, fresh, sDt), (std::array<bool, 2>{ false, true }));
        EXPECT_EQ(fresh.mNoneTimer, 0.0f);

        // Riding a jump the rule is off and its state starts over.
        in.mJumpWindow = true;
        EXPECT_EQ(routeRootFeet(in, settings, state, sDt), (std::array<bool, 2>{ true, true }));
        EXPECT_FALSE(state.mFloor.has_value());
        EXPECT_EQ(state.mNoneTimer, 0.0f);
    }

    TEST(RootTargetRulesTest, aStopAbsorbsThePelvisCoastAndBleedsOffOnceMovingAgain)
    {
        const StopAbsorbSettings settings;
        StopAbsorbState state;
        StopAbsorbInput in;
        const JPH::Vec3 run(0.0f, 200.0f, 0.0f);

        // Running: commanded travel opens a stop.
        in.mTravel = run;
        in.mCommanded = run;
        for (int i = 0; i < 10; ++i)
        {
            in.mTarget += JPH::RVec3(run * sDt);
            const JPH::RVec3 target = absorbStop(in, settings, state, sDt);
            EXPECT_NEAR(target.GetY(), in.mTarget.GetY(), 1e-6);
        }
        EXPECT_TRUE(state.mOpen);
        EXPECT_FALSE(state.mBraking);
        EXPECT_NEAR(state.mTravelDirection.GetY(), 1.0f, 1e-5f);

        // The capsule stops; the pelvis coasts 5 u past the target, still moving forward.
        in.mTravel = JPH::Vec3::sZero();
        in.mCommanded = JPH::Vec3::sZero();
        in.mPelvis = in.mTarget + JPH::RVec3(0.0, 5.0, 0.0);
        in.mPelvisVelocity = JPH::Vec3(0.0f, 30.0f, 0.0f);
        JPH::RVec3 target = absorbStop(in, settings, state, sDt);
        EXPECT_TRUE(state.mBraking);
        EXPECT_TRUE(state.mOpen);
        EXPECT_NEAR(target.GetY() - in.mTarget.GetY(), 5.0, 1e-4);
        // The camera does not take the 5 u in one step.
        EXPECT_LT(state.mCameraOffset.GetY(), -4.0f);
        EXPECT_GT(state.mCameraOffset.GetY(), -5.0f);

        // No further than the setting, and the stop closes when the pelvis stops moving forward.
        in.mPelvis = in.mTarget + JPH::RVec3(0.0, 30.0, 0.0);
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_NEAR(state.mAbsorb.GetY(), 12.0f, 1e-4f);
        in.mPelvisVelocity = JPH::Vec3(0.0f, -1.0f, 0.0f);
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_FALSE(state.mOpen);
        EXPECT_NEAR(state.mAbsorb.GetY(), 12.0f, 1e-4f); // held while standing
        for (int i = 0; i < 120; ++i)
            static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_NEAR(state.mCameraOffset.GetY(), 0.0f, 1e-2f);

        // Moving again it bleeds off at 30 u/s.
        in.mTravel = run;
        in.mCommanded = run;
        in.mTarget += JPH::RVec3(run * sDt);
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_NEAR(state.mAbsorb.GetY(), 12.0f - 30.0f * sDt, 1e-4f);

        // A teleport is no stop.
        in.mTarget += JPH::RVec3(0.0, 500.0, 0.0);
        target = absorbStop(in, settings, state, sDt);
        EXPECT_EQ(state.mAbsorb.Length(), 0.0f);
        EXPECT_FALSE(state.mOpen);
        EXPECT_NEAR(target.GetY(), in.mTarget.GetY(), 1e-6);
    }

    TEST(RootTargetRulesTest, aShovedCapsuleOrARecoveryOpensNoStop)
    {
        const StopAbsorbSettings settings;
        StopAbsorbState state;
        StopAbsorbInput in;
        in.mTravel = JPH::Vec3(0.0f, 200.0f, 0.0f); // moving, but nothing asked it to
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_FALSE(state.mOpen);

        in.mCommanded = in.mTravel;
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_TRUE(state.mOpen);
        in.mRecovering = true;
        static_cast<void>(absorbStop(in, settings, state, sDt));
        EXPECT_FALSE(state.mOpen);

        // Off: nothing is kept.
        StopAbsorbSettings off;
        off.mAbsorb = 0.0f;
        StopAbsorbState untouched;
        in.mRecovering = false;
        in.mTarget = JPH::RVec3(3.0, 0.0, 0.0);
        EXPECT_NEAR(absorbStop(in, off, untouched, sDt).GetX(), 3.0, 1e-9);
        EXPECT_FALSE(untouched.mPrevious.has_value());
    }
    // ---- The feet's grip ----------------------------------------------------------

    TEST(FootGripRulesTest, theClipFeetVelocityIsAHorizontalHalfBlendOfTheDelta)
    {
        ClipFeetState state;
        trackClipFeet(state, JPH::RVec3(0.0, 0.0, 5.0), JPH::RVec3(10.0, 0.0, 5.0), sDt);
        EXPECT_TRUE(state.mSeeded);
        EXPECT_EQ(state.mVelocity[0].Length(), 0.0f); // the first sample only seeds
        trackClipFeet(state, JPH::RVec3(0.0, 2.0, 9.0), JPH::RVec3(10.0, 0.0, 5.0), sDt);
        EXPECT_NEAR(state.mVelocity[0].GetY(), 0.5f * 2.0f / sDt, 1e-3f); // 60 u/s
        EXPECT_EQ(state.mVelocity[0].GetZ(), 0.0f); // the lift is not travel
        trackClipFeet(state, JPH::RVec3(0.0, 2.0, 9.0), JPH::RVec3(10.0, 0.0, 5.0), sDt);
        EXPECT_NEAR(state.mVelocity[0].GetY(), 30.0f, 1e-3f);
        EXPECT_NEAR(state.mFoot[0].GetZ(), 9.0, 1e-6);
    }

    TEST(FootGripRulesTest, aClipFootTravellingOverTheGroundLosesItsGrip)
    {
        const SwingFrictionSettings settings;
        ClipFootSample sample;
        const JPH::Quat facing = JPH::Quat::sIdentity();
        // Seeding keeps the full grip.
        EXPECT_EQ(swingFootFriction(sample, JPH::Vec3::sZero(), JPH::Vec3::sZero(), facing, settings, sDt), 1.0f);
        // Standing still: planted.
        EXPECT_EQ(swingFootFriction(sample, JPH::Vec3::sZero(), JPH::Vec3::sZero(), facing, settings, sDt), 1.0f);
        // Walking at 100 u/s with the foot still in the clip: half way to swinging.
        EXPECT_NEAR(swingFootFriction(sample, JPH::Vec3::sZero(), JPH::Vec3(0.0f, 100.0f, 0.0f), facing, settings, sDt),
            1.0f + (0.05f - 1.0f) * 0.5f, 1e-5f);
        // The planted foot moves back in the clip at the walk's speed: still.
        ClipFootSample planted;
        swingFootFriction(planted, JPH::Vec3::sZero(), JPH::Vec3::sZero(), facing, settings, sDt);
        EXPECT_EQ(swingFootFriction(planted, JPH::Vec3(0.0f, -100.0f * sDt, 0.0f), JPH::Vec3(0.0f, 100.0f, 0.0f),
                      facing, settings, sDt),
            1.0f);
        // The clip holds the pose between render frames: the velocity is
        // held, then dropped after 0.1 s.
        ClipFootSample swing;
        swingFootFriction(swing, JPH::Vec3::sZero(), JPH::Vec3::sZero(), facing, settings, sDt);
        EXPECT_NEAR(swingFootFriction(swing, JPH::Vec3(0.0f, 300.0f * sDt, 0.0f), JPH::Vec3::sZero(), facing,
                        settings, sDt),
            0.05f, 1e-5f);
        EXPECT_NEAR(swingFootFriction(swing, JPH::Vec3(0.0f, 300.0f * sDt, 0.0f), JPH::Vec3::sZero(), facing,
                        settings, sDt),
            0.05f, 1e-5f);
        for (int i = 0; i < 6; ++i)
            swingFootFriction(swing, JPH::Vec3(0.0f, 300.0f * sDt, 0.0f), JPH::Vec3::sZero(), facing, settings, sDt);
        EXPECT_EQ(swing.mVelocity.Length(), 0.0f);
        EXPECT_EQ(swing.mGroundSpeed, 0.0f);
    }

    TEST(FootGripRulesTest, pinnedSwingingAndClipFeetGripAsTheyStood)
    {
        FootGripSettings settings;
        FootGripInput in;
        in.mClip = { 0.3f, 0.7f };
        // The clip's friction when nothing else holds.
        EXPECT_EQ(footGripScales(in, settings)[0], 0.3f);
        EXPECT_EQ(footGripScales(in, settings)[1], 0.7f);
        // Pinned: the pinned grip, harder on a slope stance, capped at 4.
        in.mPinned = { true, false };
        EXPECT_EQ(footGripScales(in, settings)[0], 2.0f);
        settings.mSlopeGrip = 2.0f;
        in.mSlopeStance = 0.5f;
        EXPECT_NEAR(footGripScales(in, settings)[0], 3.0f, 1e-6f);
        settings.mPinned = 3.0f;
        EXPECT_EQ(footGripScales(in, settings)[0], 4.0f);
        // Swinging: 0.05, the pinned grip down while staggering with the
        // stagger grip on.
        in.mPinned = { false, false };
        in.mSwinging = { true, true };
        in.mDown = { true, false };
        in.mStaggering = true;
        EXPECT_EQ(footGripScales(in, settings)[0], 0.05f);
        settings.mStaggerGrip = true;
        EXPECT_EQ(footGripScales(in, settings)[0], 3.0f);
        EXPECT_EQ(footGripScales(in, settings)[1], 0.05f); // in the air
        // The step hold: a clip foot that is down grips at least pinned.
        in.mSwinging = { false, false };
        in.mStepHold = true;
        EXPECT_EQ(footGripScales(in, settings)[0], 3.0f);
        EXPECT_EQ(footGripScales(in, settings)[1], 0.7f);
    }

    TEST(FootGripRulesTest, theStepHoldPullsTheFootBackToItsPlantAndReplantsPastEightUnits)
    {
        std::optional<JPH::RVec3> plant;
        StepHoldFoot foot;
        foot.mHeld = true;
        foot.mMass = 2.0f;
        foot.mAt = JPH::RVec3(1.0, 2.0, 3.0);
        StepHoldStep step = stepHoldFoot(plant, foot, 60.0f, 0.9f);
        EXPECT_TRUE(step.mBegan);
        EXPECT_EQ(step.mForce.Length(), 0.0f);
        // 2 u off the plant: a 50 Hz Stable-PD hold at 1/60 s, under the cap.
        foot.mAt = JPH::RVec3(3.0, 2.0, 9.0);
        step = stepHoldFoot(plant, foot, 100.0f, 0.9f);
        const float omega = 2.0f * 3.14159265f * 50.0f;
        const float dt = 1.0f / 60.0f;
        const float den = 1.0f + 2.0f * omega * dt + omega * omega * dt * dt;
        const float k = omega * omega / den;
        const float d = (2.0f * omega + omega * omega * dt) / den;
        EXPECT_NEAR(step.mForce.GetX(), -2.0f * k * 2.0f, 0.5f);
        EXPECT_EQ(step.mForce.GetZ(), 0.0f);
        // A light body caps it at grip x half its weight.
        step = stepHoldFoot(plant, foot, 10.0f, 0.9f);
        EXPECT_NEAR(step.mForce.Length(), 0.9f * 0.5f * 10.0f * 627.2f, 0.1f);
        // Moving away is damped without overshooting zero velocity in one tick.
        foot.mAt = JPH::RVec3(1.0, 2.0, 3.0);
        foot.mVelocity = JPH::Vec3(10.0f, 0.0f, 50.0f);
        step = stepHoldFoot(plant, foot, 60.0f, 0.9f);
        EXPECT_NEAR(step.mForce.GetX(), -10.0f * d * 2.0f, 0.1f);
        EXPECT_GT(10.0f + (step.mForce.GetX() / foot.mMass) * dt, 0.0f);
        // Slid 9 u: the plant moves there.
        foot.mVelocity = JPH::Vec3::sZero();
        foot.mAt = JPH::RVec3(10.0, 2.0, 3.0);
        step = stepHoldFoot(plant, foot, 60.0f, 0.9f);
        EXPECT_TRUE(step.mSlipped);
        EXPECT_EQ(step.mForce.Length(), 0.0f);
        EXPECT_NEAR(plant->GetX(), 10.0, 1e-9);
        // Lifted: let go.
        foot.mHeld = false;
        step = stepHoldFoot(plant, foot, 60.0f, 0.9f);
        EXPECT_TRUE(step.mEnded);
        EXPECT_FALSE(plant.has_value());
        EXPECT_FALSE(stepHoldFoot(plant, foot, 60.0f, 0.9f).mEnded);
    }

    TEST(FootGripRulesTest, theStepHoldConvergesAt60HzWithoutBuzzing)
    {
        std::optional<JPH::RVec3> plant = JPH::RVec3(0.0, 0.0, 0.0);
        StepHoldFoot foot;
        foot.mHeld = true;
        foot.mMass = 1.65f;
        foot.mAt = JPH::RVec3(4.0, 0.0, 0.0);
        foot.mVelocity = JPH::Vec3::sZero();
        constexpr float dt = 1.0f / 60.0f;
        int signFlips = 0;
        float prevV = 0.0f;
        for (int i = 0; i < 30; ++i)
        {
            const StepHoldStep step = stepHoldFoot(plant, foot, 75.0f, 2.0f, dt);
            EXPECT_FALSE(step.mSlipped);
            foot.mVelocity += (step.mForce / foot.mMass) * dt;
            foot.mAt += JPH::RVec3(foot.mVelocity * dt);
            if (prevV != 0.0f && foot.mVelocity.GetX() * prevV < 0.0f)
                ++signFlips;
            prevV = foot.mVelocity.GetX();
        }
        EXPECT_EQ(signFlips, 0);
        EXPECT_LT(std::abs(foot.mAt.GetX()), 0.05);
        EXPECT_LT(std::abs(foot.mVelocity.GetX()), 0.5f);
    }

    struct GripPort final : FootGripPort
    {
        std::vector<std::string> mCalls;
        bool mKnown = true;
        bool mHold = true;
        ClipFeetState mFeet;
        std::array<ClipFootSample, 2> mSamples;
        std::array<std::optional<JPH::RVec3>, 2> mPlants;
        std::array<float, 2> mScale{ -1.0f, -1.0f };
        std::array<float, 2> mClipSeen{ -1.0f, -1.0f };

        bool feetKnown() override
        {
            mCalls.emplace_back("feetKnown");
            return mKnown;
        }
        void measureClipFeet(
            std::optional<JPH::RVec3>& left, std::optional<JPH::RVec3>& right, ClipFeetState& state) override
        {
            mCalls.emplace_back("measureClipFeet");
            left = JPH::RVec3(0.0, 1.0, 0.0);
            right = JPH::RVec3(0.0, -1.0, 0.0);
            state = mFeet;
        }
        void clipFeetTracked(const ClipFeetState& state) override
        {
            mCalls.emplace_back("clipFeetTracked");
            mFeet = state;
        }
        void measureSwing(std::array<std::optional<JPH::Vec3>, 2>& clip, std::array<ClipFootSample, 2>& samples,
            JPH::Vec3& actorVelocity, JPH::Quat&) override
        {
            mCalls.emplace_back("measureSwing");
            clip[0] = JPH::Vec3::sZero(); // the right foot is missing from the pose
            samples = mSamples;
            actorVelocity = JPH::Vec3(0.0f, 200.0f, 0.0f);
        }
        void swingSampled(const std::array<ClipFootSample, 2>& samples) override
        {
            mCalls.emplace_back("swingSampled");
            mSamples = samples;
        }
        void measureGrip(FootGripInput& in) override
        {
            mCalls.emplace_back("measureGrip");
            mClipSeen = in.mClip;
            in.mPinned = { false, true };
        }
        void gripDecided(const std::array<float, 2>& scale) override
        {
            mCalls.emplace_back("gripDecided");
            mScale = scale;
        }
        bool measureStepHold(std::array<StepHoldFoot, 2>& feet, std::array<std::optional<JPH::RVec3>, 2>& plants,
            float& bodyMass) override
        {
            mCalls.emplace_back("measureStepHold");
            feet[0].mHeld = true;
            plants = mPlants;
            bodyMass = 60.0f;
            return mHold;
        }
        void stepHoldReleased() override
        {
            mCalls.emplace_back("stepHoldReleased");
            mPlants = {};
        }
        void stepHeld(std::size_t side, const StepHoldStep&, const std::optional<JPH::RVec3>& plant, bool) override
        {
            mCalls.emplace_back("stepHeld" + std::to_string(side));
            mPlants[side] = plant;
        }
    };

    TEST(FootGripStepTest, runsTrackSwingGripAndHoldInOrder)
    {
        GripPort port;
        const FootGripStepSettings settings;
        FootGripResult result = stepFootGrip(port, settings, sDt);
        const std::vector<std::string> order{ "feetKnown", "measureClipFeet", "clipFeetTracked", "measureSwing",
            "swingSampled", "measureGrip", "gripDecided", "measureStepHold", "stepHeld0", "stepHeld1" };
        EXPECT_EQ(port.mCalls, order);
        EXPECT_TRUE(result.mGripped);
        EXPECT_TRUE(port.mFeet.mSeeded);
        EXPECT_TRUE(port.mSamples[0].mSeeded);
        EXPECT_FALSE(port.mSamples[1].mSeeded); // no pose foot: the sample is kept
        EXPECT_EQ(port.mClipSeen[0], 1.0f);
        EXPECT_EQ(port.mScale[1], 2.0f); // pinned
        EXPECT_TRUE(port.mPlants[0].has_value());
        EXPECT_FALSE(port.mPlants[1].has_value());

        // The second step: the left foot's sample now reads 200 u/s of travel.
        port.mCalls.clear();
        result = stepFootGrip(port, settings, sDt);
        EXPECT_NEAR(port.mClipSeen[0], 0.05f, 1e-5f);
        EXPECT_NEAR(result.mScale[0], 0.05f, 1e-5f);

        // The hold off: its plants are let go.
        port.mHold = false;
        port.mCalls.clear();
        stepFootGrip(port, settings, sDt);
        EXPECT_EQ(port.mCalls.back(), "stepHoldReleased");
        EXPECT_FALSE(port.mPlants[0].has_value());
    }

    TEST(FootGripStepTest, noFeetNoStepAndTheSwitchOffOnlyTracks)
    {
        GripPort port;
        FootGripStepSettings settings;
        EXPECT_FALSE(stepFootGrip(port, settings, 0.0f).mRan);
        port.mKnown = false;
        port.mCalls.clear();
        EXPECT_FALSE(stepFootGrip(port, settings, sDt).mRan);
        EXPECT_EQ(port.mCalls, std::vector<std::string>{ "feetKnown" });
        port.mKnown = true;
        port.mCalls.clear();
        settings.mSwingFriction = false;
        const FootGripResult result = stepFootGrip(port, settings, sDt);
        EXPECT_TRUE(result.mRan);
        EXPECT_FALSE(result.mGripped);
        const std::vector<std::string> order{ "feetKnown", "measureClipFeet", "clipFeetTracked" };
        EXPECT_EQ(port.mCalls, order);
    }

    // ---- Stride matching -------------------------------------------------------------

    StrideMatchInput walkingOnTheClipsStanceFoot(float slide)
    {
        StrideMatchInput in;
        in.mTravel = JPH::Vec3(0.0f, 100.0f, 0.0f);
        in.mSupportKnown = true;
        in.mSupported = { true, false };
        in.mClipFeetKnown = true;
        in.mActorZ = 10.0f;
        in.mClipFootZ = { 10.0f, 30.0f }; // the right foot is lifted in the clip
        in.mClipFootVelocity = { JPH::Vec3(0.0f, slide, 0.0f), JPH::Vec3(0.0f, 50.0f, 0.0f) };
        return in;
    }

    TEST(StrideMatchRulesTest, aSkatingStanceFootSpeedsTheClipUpAndABackwardOneSlowsIt)
    {
        const StrideMatchSettings settings;
        StrideMatchState state;
        // The first step seeds the floors; the right foot's own floor is its
        // lift, so it reads as stance too.
        float applied = matchStride(walkingOnTheClipsStanceFoot(30.0f), settings, state, sDt);
        EXPECT_NEAR(state.mFactor, 1.0f + 0.02f * 40.0f * sDt, 1e-6f); // (30 + 50) / 2
        EXPECT_EQ(applied, state.mFactor);
        // The right foot lifts 20 u over its floor: only the left counts.
        StrideMatchInput in = walkingOnTheClipsStanceFoot(30.0f);
        state = StrideMatchState{};
        state.mStanceFloor = { 0.0f, 0.0f };
        applied = matchStride(in, settings, state, sDt);
        EXPECT_NEAR(state.mFactor, 1.0f + 0.02f * 30.0f * sDt, 1e-6f);
        // A foot moving back slows it.
        state.mFactor = 1.0f;
        static_cast<void>(matchStride(walkingOnTheClipsStanceFoot(-30.0f), settings, state, sDt));
        EXPECT_NEAR(state.mFactor, 1.0f - 0.02f * 30.0f * sDt, 1e-6f);
        // Faster than planted (80 u/s here) is a swing, not a sample.
        state.mFactor = 1.0f;
        static_cast<void>(matchStride(walkingOnTheClipsStanceFoot(90.0f), settings, state, sDt));
        EXPECT_EQ(state.mFactor, 1.0f);
    }

    TEST(StrideMatchRulesTest, theStanceFloorFollowsDownAtOnceAndUpSlowly)
    {
        const StrideMatchSettings settings;
        StrideMatchState state;
        StrideMatchInput in = walkingOnTheClipsStanceFoot(0.0f);
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_NEAR(*state.mStanceFloor[0], 0.0f, 1e-6f);
        in.mClipFootZ[0] = 16.0f; // 6 u up: the floor rises dt / 0.7 of it
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_NEAR(*state.mStanceFloor[0], 6.0f * (sDt / 0.7f), 1e-5f);
        in.mClipFootZ[0] = 5.0f; // down: at once
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_NEAR(*state.mStanceFloor[0], -5.0f, 1e-5f);
        // No clip feet yet: the floors start over and nothing is a sample.
        in.mClipFeetKnown = false;
        state.mFactor = 1.0f;
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_FALSE(state.mStanceFloor[0].has_value());
        EXPECT_EQ(state.mFactor, 1.0f);
        // Units 0: the physical contact gate.
        StrideMatchSettings contact = settings;
        contact.mStanceLift = 0.0f;
        in = walkingOnTheClipsStanceFoot(30.0f);
        state = StrideMatchState{};
        static_cast<void>(matchStride(in, contact, state, sDt));
        EXPECT_NEAR(state.mFactor, 1.0f + 0.02f * 30.0f * sDt, 1e-6f);
    }

    TEST(StrideMatchRulesTest, aRunIsCappedOrRetiredAndTheAnimationGetsAClampedFactor)
    {
        StrideMatchSettings settings;
        StrideMatchState state;
        StrideMatchInput in = walkingOnTheClipsStanceFoot(10.0f);
        in.mTravel = JPH::Vec3(0.0f, 231.0f, 0.0f);
        state.mFactor = 1.5f;
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_EQ(state.mFactor, 1.35f);
        // Retired: back toward 1 at 6/s.
        settings.mRunMatch = false;
        state.mFactor = 1.5f;
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_NEAR(state.mFactor, 1.5f - 0.5f * 6.0f * sDt, 1e-6f);
        // No foot down: held.
        settings.mRunMatch = true;
        in.mSupported = { false, false };
        state.mFactor = 1.1f;
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_EQ(state.mFactor, 1.1f);
        // The factor stays in 0.6-2; the animation gets it within 0.3-3.
        in = walkingOnTheClipsStanceFoot(-70.0f);
        state.mFactor = 0.6f;
        static_cast<void>(matchStride(in, settings, state, sDt));
        EXPECT_EQ(state.mFactor, 0.6f);
        state.mFactor = 0.1f;
        in.mSupportKnown = false;
        EXPECT_EQ(matchStride(in, settings, state, sDt), 0.3f);
    }

    // ---- The landing release and the pickup -------------------------------------------

    TEST(LandingReleaseRulesTest, aHardFallReleasesTheRootOnLandingAndARetakeWaitsForAStill)
    {
        LandingReleaseSettings settings;
        settings.mHardSpeed = 400.0f;
        settings.mReleaseSpeed = 500.0f;
        LandingReleaseState state;
        LandingReleaseInput in;
        in.mActive = true;
        in.mCanRelease = true;
        float z = 1000.0f;
        in.mActorZ = z;
        EXPECT_FALSE(stepLandingRelease(in, settings, state, sDt).mLanded);
        // Falling at 900 u/s: the smoothed speed passes 400 and peaks.
        for (int i = 0; i < 30; ++i)
        {
            z -= 900.0f * sDt;
            in.mActorZ = z;
            static_cast<void>(stepLandingRelease(in, settings, state, sDt));
        }
        EXPECT_TRUE(state.mFalling);
        EXPECT_GT(state.mPeak, 500.0f);
        const float peak = state.mPeak;
        // Landed: the smoothed speed decays under 160.
        LandingRelease landing;
        int steps = 0;
        while (!landing.mLanded && steps++ < 60)
            landing = stepLandingRelease(in, settings, state, sDt);
        EXPECT_EQ(steps, 16); // the smoothed fall decays under 160
        EXPECT_TRUE(landing.mRelease);
        EXPECT_EQ(landing.mPeak, peak);
        EXPECT_TRUE(state.mReleased);
        EXPECT_FALSE(state.mFalling);
        EXPECT_EQ(state.mSmoothedFall, 0.0f);
        // The retake: standing, slow, 0.75 s after.
        in.mStanding = true;
        in.mComSpeed = 10.0f;
        for (int i = 0; i < 45; ++i)
            static_cast<void>(stepLandingRelease(in, settings, state, sDt));
        EXPECT_TRUE(state.mReleased); // 45 steps is exactly 0.75 s
        static_cast<void>(stepLandingRelease(in, settings, state, sDt));
        EXPECT_FALSE(state.mReleased);
    }

    TEST(LandingReleaseRulesTest, aMantleASoftFallOrAnInactiveRootReleasesNothing)
    {
        LandingReleaseSettings settings;
        settings.mHardSpeed = 400.0f;
        settings.mReleaseSpeed = 500.0f;
        const auto fall = [&](bool mantling, bool canRelease, float speed) {
            LandingReleaseState state;
            LandingReleaseInput in;
            in.mActive = true;
            in.mMantling = mantling;
            in.mCanRelease = canRelease;
            LandingRelease result;
            for (int i = 0; i < 30; ++i)
            {
                in.mActorZ -= speed * sDt;
                static_cast<void>(stepLandingRelease(in, settings, state, sDt));
            }
            for (int i = 0; i < 30 && !result.mLanded; ++i)
                result = stepLandingRelease(in, settings, state, sDt);
            return result;
        };
        EXPECT_FALSE(fall(true, true, 900.0f).mLanded);
        const LandingRelease rolled = fall(false, false, 900.0f);
        EXPECT_TRUE(rolled.mLanded);
        EXPECT_FALSE(rolled.mRelease);
        const LandingRelease soft = fall(false, true, 480.0f); // peaks under 500
        EXPECT_TRUE(soft.mLanded);
        EXPECT_FALSE(soft.mRelease);

        LandingReleaseState state;
        state.mFalling = true;
        state.mPeak = 600.0f;
        state.mHasLastZ = true;
        state.mSmoothedFall = 300.0f;
        state.mReleased = true;
        static_cast<void>(stepLandingRelease(LandingReleaseInput{}, settings, state, sDt));
        EXPECT_FALSE(state.mFalling);
        EXPECT_EQ(state.mPeak, 0.0f);
        EXPECT_FALSE(state.mHasLastZ);
        EXPECT_EQ(state.mSmoothedFall, 0.0f);
        EXPECT_TRUE(state.mReleased); // kept
    }

    TEST(RootPickupRulesTest, thePickupSmoothstepsFromThePhysicalPelvisToTheClipsIn075Seconds)
    {
        RootPickupState state;
        JPH::Vec3 offset;
        JPH::Quat rotation;
        // No pickup: the clip's pelvis.
        blendRootPickup(state, JPH::Vec3(0.0f, 0.0f, 90.0f), JPH::Quat::sIdentity(), sDt, offset, rotation);
        EXPECT_EQ(offset.GetZ(), 90.0f);
        const JPH::Quat facing = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.5f * JPH::JPH_PI);
        startRootPickup(state, JPH::RVec3(100.0, 0.0, 0.0), facing, JPH::RVec3(100.0, 10.0, 30.0), facing);
        ASSERT_TRUE(state.mOffset.has_value());
        EXPECT_NEAR(state.mOffset->GetX(), 10.0f, 1e-4f); // actor frame
        EXPECT_NEAR(state.mOffset->GetZ(), 30.0f, 1e-4f);
        EXPECT_NEAR(state.mRotation->GetW(), 1.0f, 1e-6f);
        EXPECT_EQ(state.mBlend, 0.0f);
        blendRootPickup(state, JPH::Vec3(0.0f, 0.0f, 90.0f), JPH::Quat::sIdentity(), sDt, offset, rotation);
        const float t = sDt / 0.75f;
        const float s = t * t * (3.0f - 2.0f * t);
        EXPECT_NEAR(offset.GetZ(), 30.0f + 60.0f * s, 1e-4f);
        for (int i = 0; i < 44; ++i)
            blendRootPickup(state, JPH::Vec3(0.0f, 0.0f, 90.0f), JPH::Quat::sIdentity(), sDt, offset, rotation);
        EXPECT_NEAR(offset.GetZ(), 90.0f, 1e-3f);
        EXPECT_FALSE(state.mOffset.has_value()); // done
        EXPECT_EQ(state.mBlend, 1.0f);
    }

    // ---- The actor as the held root reads it ----------------------------------------

    TEST(RootActorRulesTest, theRootYawTurnsAtItsRateAndCatchesUp)
    {
        const JPH::Quat facing = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 1.0f);
        const float rate = 3.0f; // rad/s
        // Nothing followed yet, no rate or no time: the facing.
        EXPECT_TRUE(boundRootYaw(facing, std::nullopt, rate, sDt).IsClose(facing));
        EXPECT_TRUE(boundRootYaw(facing, JPH::Quat::sIdentity(), 0.0f, sDt).IsClose(facing));
        EXPECT_TRUE(boundRootYaw(facing, JPH::Quat::sIdentity(), rate, 0.0f).IsClose(facing));
        // A 1 rad spin: 0.05 rad this step.
        JPH::Vec3 axis;
        float angle = 0.0f;
        boundRootYaw(facing, JPH::Quat::sIdentity(), rate, sDt).GetAxisAngle(axis, angle);
        EXPECT_NEAR(angle, rate * sDt, 1e-4f);
        EXPECT_NEAR(axis.GetZ(), 1.0f, 1e-4f);
        // Within the step's turn: the facing.
        const JPH::Quat near = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.96f);
        EXPECT_TRUE(boundRootYaw(facing, near, rate, sDt).IsClose(facing));
    }

    TEST(RootActorRulesTest, theActorVelocityIsSmoothedWithoutTheHandoffOrTheLeash)
    {
        ActorVelocityState state;
        trackActorVelocity(state, JPH::RVec3(0.0, 0.0, 0.0), JPH::Vec3::sZero(), sDt);
        EXPECT_TRUE(state.mHasLast);
        EXPECT_EQ(state.mVelocity.Length(), 0.0f); // the first step only seeds
        // 100 u/s forward, 60 u/s down.
        trackActorVelocity(state, JPH::RVec3(0.0, 100.0 * sDt, -60.0 * sDt), JPH::Vec3::sZero(), sDt);
        EXPECT_NEAR(state.mVelocity.GetY(), 35.0f, 1e-3f);
        EXPECT_EQ(state.mVelocity.GetZ(), 0.0f);
        EXPECT_NEAR(state.mVertical, -21.0f, 1e-3f);
        // The leash's pull is not travel.
        ActorVelocityState leash = state;
        trackActorVelocity(leash, JPH::RVec3(0.0, 200.0 * sDt, 0.0), JPH::Vec3(0.0f, 100.0f * sDt, 50.0f), sDt);
        EXPECT_NEAR(leash.mVelocity.GetY(), 35.0f * 0.65f, 1e-3f); // all of it was the pull
        // A handoff of 30 u arrives in one delta: dropped.
        state.mHandoffPending = JPH::Vec3(0.0f, 30.0f, 0.0f);
        trackActorVelocity(state, JPH::RVec3(0.0, 200.0 * sDt + 30.0, 0.0), JPH::Vec3::sZero(), sDt);
        EXPECT_NEAR(state.mVelocity.GetY(), 35.0f * 0.65f + 100.0f * 0.35f, 1e-3f);
        EXPECT_TRUE(state.mHandoffPending.IsNearZero());
        // One that never comes lapses after 0.2 s.
        state.mHandoffPending = JPH::Vec3(0.0f, -30.0f, 0.0f);
        for (int i = 0; i < 11; ++i)
            trackActorVelocity(state, JPH::RVec3(0.0, 200.0 * sDt + 30.0, 0.0), JPH::Vec3::sZero(), sDt);
        EXPECT_FALSE(state.mHandoffPending.IsNearZero());
        trackActorVelocity(state, JPH::RVec3(0.0, 200.0 * sDt + 30.0, 0.0), JPH::Vec3::sZero(), sDt);
        trackActorVelocity(state, JPH::RVec3(0.0, 200.0 * sDt + 30.0, 0.0), JPH::Vec3::sZero(), sDt);
        EXPECT_TRUE(state.mHandoffPending.IsNearZero());
        // No time: nothing smoothed, the position kept.
        ActorVelocityState still;
        still.mHasLast = true;
        trackActorVelocity(still, JPH::RVec3(5.0, 0.0, 0.0), JPH::Vec3::sZero(), 0.0f);
        EXPECT_EQ(still.mVelocity.Length(), 0.0f);
        EXPECT_NEAR(still.mLast.GetX(), 5.0, 1e-9);
    }

    // ---- The capsule following the body --------------------------------------------

    TEST(CapsuleFollowRulesTest, theGateTurnsOnAfterASteadyOnAndOffAfterASteadyOff)
    {
        GateDebounceState state;
        // A gate flipping every step never turns on.
        for (int i = 0; i < 60; ++i)
            EXPECT_FALSE(debounceGate(state, i % 2 == 0, 0.1f, 0.15f, sDt));
        // Steady on: on at the 6th step (0.1 s at 60 Hz).
        state = GateDebounceState{};
        int steps = 0;
        while (!debounceGate(state, true, 0.1f, 0.15f, sDt))
            ++steps;
        EXPECT_EQ(steps, 5);
        // A short drop does not turn it off; a steady 0.15 s does.
        for (int i = 0; i < 8; ++i)
            EXPECT_TRUE(debounceGate(state, false, 0.1f, 0.15f, sDt));
        EXPECT_TRUE(debounceGate(state, true, 0.1f, 0.15f, sDt));
        steps = 0;
        while (debounceGate(state, false, 0.1f, 0.15f, sDt))
            ++steps;
        EXPECT_EQ(steps, 8);
        // Delays 0: the raw gate.
        GateDebounceState raw;
        EXPECT_TRUE(debounceGate(raw, true, 0.0f, 0.0f, sDt));
        EXPECT_FALSE(debounceGate(raw, false, 0.0f, 0.0f, sDt));
    }

    TEST(CapsuleFollowRulesTest, aFollowStepIsCappedAtTheBodysSpeedPlusTheExtra)
    {
        // Following a body at 250 u/s: its 4.2 u step is untouched.
        const JPH::Vec3 walk(0.0f, 250.0f * sDt, 0.0f);
        EXPECT_TRUE(capFollowStep(walk, 250.0f, 300.0f, sDt).IsClose(walk));
        // A 30 u gap behind a still body closes at 300 u/s: 5 u a step.
        const JPH::Vec3 gap(30.0f, 0.0f, 0.0f);
        EXPECT_NEAR(capFollowStep(gap, 0.0f, 300.0f, sDt).GetX(), 5.0f, 1e-4f);
        EXPECT_NEAR(capFollowStep(gap, 120.0f, 300.0f, sDt).GetX(), 7.0f, 1e-4f);
        // Off: the placement as it was.
        EXPECT_EQ(capFollowStep(gap, 0.0f, 0.0f, sDt).GetX(), 30.0f);
        EXPECT_EQ(capFollowStep(JPH::Vec3::sZero(), 0.0f, 300.0f, sDt).Length(), 0.0f);
    }

    // R3 Movement (11-25): the legs lead's share on the hips' horizontal pull
    // is eased, so the 18:30 fight's flicker (median 55 ms on) no longer cuts
    // the pull to 0 and back within a few steps.
    RootStrength strengthStep(RootStrengthSettings settings, RootStrengthState& state, bool leading)
    {
        settings.mBudget = false;
        RootStrengthInput input;
        input.mLegsLeading = leading;
        return updateRootStrength(input, settings, state, sDt);
    }

    TEST(R3MovementLegsLead, AFlickerMovesTheHipsPullByPartOfTheShareNotAllOfIt)
    {
        RootStrengthSettings settings;
        settings.mLegsLeadShare = 0.0f;
        RootStrengthState state;
        float lowest = 1.0f;
        for (int i = 0; i < 10; ++i)
            strengthStep(settings, state, false);
        for (int i = 0; i < 3; ++i) // 50 ms on
            lowest = std::min(lowest, strengthStep(settings, state, true).mHorizontal);
        for (int i = 0; i < 3; ++i)
            lowest = std::min(lowest, strengthStep(settings, state, false).mHorizontal);
        EXPECT_NEAR(lowest, 0.5f, 0.01f);
        EXPECT_NEAR(strengthStep(settings, state, false).mHorizontal, 1.0f, 1e-4f);
    }

    TEST(R3MovementLegsLead, AHeldLeadReachesItsShareWithinTheEase)
    {
        RootStrengthSettings settings;
        settings.mLegsLeadShare = 0.2f;
        RootStrengthState state;
        RootStrength r;
        for (int i = 0; i < 6; ++i)
            r = strengthStep(settings, state, true);
        EXPECT_NEAR(r.mHorizontal, 0.2f, 1e-4f);
        EXPECT_NEAR(r.mLegsLead, 1.0f, 1e-4f);
    }

    TEST(R3MovementLegsLead, NoEaseSwitchesAsBefore)
    {
        RootStrengthSettings settings;
        settings.mLegsLeadShare = 0.0f;
        settings.mLegsLeadEase = 0.0f;
        RootStrengthState state;
        EXPECT_EQ(strengthStep(settings, state, true).mHorizontal, 0.0f);
        EXPECT_EQ(strengthStep(settings, state, false).mHorizontal, 1.0f);
    }

    // R3 Movement (11-25): the leash holds through a run's flight, so the gap
    // never builds up to be drawn back at once on the next supported step.
    TEST(R3MovementLeash, HoldsThroughARunsFlightButLetsGoOfARealDrop)
    {
        CapsuleLeashSettings settings;
        settings.mMaxStep = 0.0f; // the shares whole; the cap below
        CapsuleLeashInput in;
        in.mAsked = 470.0f;
        in.mGap = 90.0f;
        in.mAirborne = true;
        in.mAirTime = 0.12f;
        EXPECT_NEAR(capsuleLeashShare(in, settings), 0.5f, 1e-5f);
        in.mRealDrop = true;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        in.mRealDrop = false;
        in.mAirTime = 0.4f;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        settings.mFlight = 0.0f;
        in.mAirTime = 0.12f;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        in.mAirborne = false;
        in.mSupported = true;
        EXPECT_NEAR(capsuleLeashShare(in, settings), 0.5f, 1e-5f);
        in.mAsked = 200.0f;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        // Walking, the capsule waits past 90 u (a body caught on something).
        in.mGap = 180.0f;
        EXPECT_NEAR(capsuleLeashShare(in, settings), 0.5f, 1e-5f);
        in.mAirborne = true;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        in.mAirborne = false;
        settings.mWalkLeash = 0.0f;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
        in.mAsked = 470.0f;
        in.mGap = 40.0f;
        EXPECT_EQ(capsuleLeashShare(in, settings), 0.0f);
    }

    // R3 Movement (11-25): the leash draws at most 15 u back a step.
    TEST(R3MovementLeash, ALongFlightsGapComesBackOverStepsNotAtOnce)
    {
        CapsuleLeashSettings settings;
        CapsuleLeashInput in;
        in.mAsked = 468.0f;
        in.mSupported = true;
        in.mGap = 144.0f;
        EXPECT_NEAR(capsuleLeashShare(in, settings) * in.mGap, 15.0f, 1e-3f);
        in.mGap = 50.0f;
        EXPECT_NEAR(capsuleLeashShare(in, settings) * in.mGap, 5.0f, 1e-3f);
        settings.mMaxStep = 0.0f;
        in.mGap = 144.0f;
        EXPECT_NEAR(capsuleLeashShare(in, settings) * in.mGap, 99.0f, 1e-3f);
    }

    // R3 Movement (11-25): RAGDOLL_BODY_BLOCKED against the capsule's travel.
    int bodyBlockedLines(const BodyBlockedSettings& settings, float seconds,
        const std::function<void(float, JPH::Vec3&, JPH::Vec3&, JPH::Vec3&)>& motion)
    {
        BodyBlockedState state;
        int lines = 0;
        for (float t = 0.0f; t < seconds; t += sDt)
        {
            JPH::Vec3 asked, capsule, pelvis;
            motion(t, asked, capsule, pelvis);
            lines += judgeBodyBlocked(asked, capsule, pelvis, settings, state, sDt).mWrite ? 1 : 0;
        }
        return lines;
    }

    TEST(R3MovementBodyBlocked, AnNpcStartFollowedByItsBodyIsNoLineButWasOne)
    {
        // Asked 200 at once; the capsule ramps at 350 u/s^2 and the pelvis
        // follows it 0.1 s late.
        const auto start = [](float t, JPH::Vec3& asked, JPH::Vec3& capsule, JPH::Vec3& pelvis) {
            asked = JPH::Vec3(0.0f, 200.0f, 0.0f);
            capsule = JPH::Vec3(0.0f, std::min(200.0f, 350.0f * t), 0.0f);
            pelvis = JPH::Vec3(0.0f, std::min(200.0f, 350.0f * std::max(0.0f, t - 0.1f)), 0.0f);
        };
        EXPECT_EQ(bodyBlockedLines(BodyBlockedSettings{}, 2.0f, start), 0);
        EXPECT_EQ(bodyBlockedLines(BodyBlockedSettings{ 60.0f, 0.4f, 0.25f, false }, 2.0f, start), 1);
    }

    TEST(R3MovementBodyBlocked, ABodyThatDoesNotFollowItsCapsuleIsALineASecond)
    {
        const auto stuck = [](float, JPH::Vec3& asked, JPH::Vec3& capsule, JPH::Vec3& pelvis) {
            asked = JPH::Vec3(0.0f, 230.0f, 0.0f);
            capsule = asked;
            pelvis = JPH::Vec3(0.0f, 50.0f, 0.0f);
        };
        EXPECT_EQ(bodyBlockedLines(BodyBlockedSettings{}, 2.6f, stuck), 3);
        // A capsule held by a wall is not a blocked body.
        const auto wall = [](float, JPH::Vec3& asked, JPH::Vec3& capsule, JPH::Vec3& pelvis) {
            asked = JPH::Vec3(0.0f, 470.0f, 0.0f);
            capsule = JPH::Vec3::sZero();
            pelvis = JPH::Vec3::sZero();
        };
        EXPECT_EQ(bodyBlockedLines(BodyBlockedSettings{}, 2.0f, wall), 0);
        EXPECT_EQ(bodyBlockedLines(BodyBlockedSettings{ 0.0f, 0.4f, 0.4f, true }, 2.0f, stuck), 0);
    }

    // R3 Movement (11-25): a get-up clip's first frame under a held root.
    TEST(R3MovementPickup, AClipJumpUnderAHeldRootIsPickedUpNotPlaced)
    {
        const JPH::Vec3 lying(0.0f, 0.0f, 12.0f);
        const JPH::Vec3 getUp(80.0f, 0.0f, 14.0f);
        EXPECT_TRUE(clipOffsetJumped(lying, getUp, 25.0f));
        EXPECT_FALSE(clipOffsetJumped(lying, lying + JPH::Vec3(4.0f, 0.0f, 0.0f), 25.0f));
        EXPECT_FALSE(clipOffsetJumped(std::nullopt, getUp, 25.0f));
        EXPECT_FALSE(clipOffsetJumped(lying, getUp, 0.0f));
        // Restarted, the target leaves the pelvis at rest and reaches the clip
        // in the pickup's time, never faster than 1.5 x its mean speed.
        RootPickupState pickup;
        startRootPickup(pickup, JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::RVec3(lying), JPH::Quat::sIdentity());
        JPH::Vec3 offset, last = lying;
        JPH::Quat rotation;
        float fastest = 0.0f;
        for (int i = 0; i < 60; ++i)
        {
            blendRootPickup(pickup, getUp, JPH::Quat::sIdentity(), sDt, offset, rotation);
            fastest = std::max(fastest, (offset - last).Length() / sDt);
            last = offset;
        }
        EXPECT_LT((offset - getUp).Length(), 0.01f);
        EXPECT_LT(fastest, 1.55f * 80.0f / sRootPickupSeconds);
    }

    // R3 Movement (11-25): the moving budget rises only while the pelvis trails.
    TEST(R3MovementCatchUp, TheBudgetRisesOnlyWhileThePelvisTrails)
    {
        RootStrengthSettings settings;
        RootStrengthState state;
        RootStrengthInput input;
        input.mRequestSpeed = 300.0f;
        input.mBodySpeed = 300.0f;
        input.mTrail = 2.0f; // a steady run
        EXPECT_NEAR(updateRootStrength(input, settings, state, sDt).mHorizontal, 0.3f, 1e-5f);
        input.mTrail = 30.0f;
        const RootStrength half = updateRootStrength(input, settings, state, sDt);
        EXPECT_NEAR(half.mHorizontal, 0.45f, 1e-4f);
        EXPECT_NEAR(half.mCatchUp, 0.5f, 1e-4f);
        input.mTrail = 80.0f;
        EXPECT_NEAR(updateRootStrength(input, settings, state, sDt).mHorizontal, 0.6f, 1e-5f);
        // Braking starts from its own share.
        input.mBodySpeed = 400.0f;
        input.mTrail = 30.0f;
        EXPECT_NEAR(updateRootStrength(input, settings, state, sDt).mHorizontal, 0.525f, 1e-4f);
        // Off.
        settings.mCatchUp[2] = 0.0f;
        EXPECT_NEAR(updateRootStrength(input, settings, state, sDt).mHorizontal, 0.45f, 1e-5f);
        EXPECT_NEAR(rootCatchUpShare(0.3f, 1e9f, { 15.0f, 45.0f, 0.6f }), 0.6f, 1e-6f);
    }
    // R3 Movement (11-25): RAGDOLL_WALK_LEAN, a body leaning while it walks.
    TEST(R3MovementWalkLean, ASustainedLeanWhileWalkingIsALineAFlickerOrAStaggerIsNot)
    {
        const WalkLeanSettings settings;
        WalkLeanState state;
        int lines = 0;
        for (int i = 0; i < 12; ++i) // 0.2 s at 20 degrees: too short
            lines += judgeWalkLean(20.0f, 150.0f, true, settings, state, sDt) ? 1 : 0;
        lines += judgeWalkLean(5.0f, 150.0f, true, settings, state, sDt) ? 1 : 0;
        EXPECT_EQ(lines, 0);
        for (int i = 0; i < 60; ++i) // a staggering body is not walking
            lines += judgeWalkLean(20.0f, 150.0f, false, settings, state, sDt) ? 1 : 0;
        EXPECT_EQ(lines, 0);
        for (int i = 0; i < 25; ++i)
            lines += judgeWalkLean(15.0f + static_cast<float>(i) * 0.2f, 150.0f, true, settings, state, sDt) ? 1 : 0;
        EXPECT_EQ(lines, 1);
        EXPECT_GT(state.mPeak, 18.0f);
        state = WalkLeanState{};
        for (int i = 0; i < 60; ++i) // standing still
            lines += judgeWalkLean(20.0f, 0.0f, true, settings, state, sDt) ? 1 : 0;
        EXPECT_EQ(lines, 1);
    }
    // R3 Movement (11-25): a paralyzed body in a recovery mode (a fresh
    // build's blend) keeps its decided fall: no retake, no rehold.
    TEST(R3MovementParalyze, AStiffBodyIsNotReheldWhateverItsMode)
    {
        RootHoldSettings settings;
        RootHoldState state;
        state.mToppled = true;
        state.mPhysicsOwned = true;
        RootHoldInput input;
        input.mMode = ActiveControllerMode::BlendBack;
        input.mKnown = true;
        input.mTorsoUpDot = 0.9999f;
        input.mParalyzed = true;
        for (int i = 0; i < 300; ++i)
        {
            const RootRetake retake = judgeRootRetake(input, settings, state, sDt);
            judgeTopple(input, retake.mRecoveryOwns, settings, state, sDt);
            EXPECT_FALSE(rootHeld(retake, state, true, true, false));
        }
        input.mMode = ActiveControllerMode::Standing;
        for (int i = 0; i < 300; ++i)
        {
            const RootRetake retake = judgeRootRetake(input, settings, state, sDt);
            judgeTopple(input, retake.mRecoveryOwns, settings, state, sDt);
            EXPECT_FALSE(rootHeld(retake, state, true, true, false));
        }
        // Without the paralysis the blend takes the root at once, as before.
        input.mParalyzed = false;
        input.mMode = ActiveControllerMode::BlendBack;
        const RootRetake retake = judgeRootRetake(input, settings, state, sDt);
        judgeTopple(input, retake.mRecoveryOwns, settings, state, sDt);
        EXPECT_TRUE(rootHeld(retake, state, true, true, false));
    }

    TEST(K2RootHold, aBendTheClipAsksForIsNoTopple)
    {
        // Cocking a crossbow: asked to 75 degrees and being there is no topple; 64 degrees past it is a real lean.
        EXPECT_GT(toppleUpDotPastBend(0.25f, 0.26f), 0.99f);
        EXPECT_LT(toppleUpDotPastBend(-0.75f, 0.26f), 0.5f);
        // Upright or a small lean asked for: the measured angle, as before.
        EXPECT_FLOAT_EQ(toppleUpDotPastBend(0.25f, 1.0f), 0.25f);
        EXPECT_FLOAT_EQ(toppleUpDotPastBend(0.25f, 0.9f), 0.25f);
    }

    TEST(K2FirmRise, HillAllowanceAndToppleClocksDuringRecovery)
    {
        // Lying body in GettingUp / BlendBack / Fallen loses hill pelvis allowance,
        // unless its torso really is up; a climber who was never down keeps it.
        EXPECT_FALSE(allowHillPelvisAllowance(ActiveControllerMode::GettingUp, 0.15f, 0.65f, true));
        EXPECT_FALSE(allowHillPelvisAllowance(ActiveControllerMode::BlendBack, 0.15f, 0.65f, true));
        EXPECT_FALSE(allowHillPelvisAllowance(ActiveControllerMode::Fallen, 0.15f, 0.65f, true));
        EXPECT_TRUE(allowHillPelvisAllowance(ActiveControllerMode::BlendBack, 0.75f, 0.65f, true));
        EXPECT_TRUE(allowHillPelvisAllowance(ActiveControllerMode::Standing, 0.15f, 0.65f, true));
        EXPECT_TRUE(allowHillPelvisAllowance(ActiveControllerMode::Bracing, 0.15f, 0.65f, true));
        // Switch 0 restores the old rule.
        EXPECT_TRUE(allowHillPelvisAllowance(ActiveControllerMode::BlendBack, 0.15f, 0.65f, false));

        // Topple clocks stay zero while recovery owns the body, so frame 1 of Standing
        // cannot fire an instant topple (old rule with mRecoveryClearsToppleClocks=false did).
        auto runRecoveryThenStand = [](bool clearClocks) {
            RootHoldSettings settings;
            settings.mToppleUpDot = 0.18f;
            settings.mRecoveryClearsToppleClocks = clearClocks;
            RootHoldState state;
            RootHoldInput input;
            input.mKnown = true;
            input.mRootKinematic = true;
            input.mTorsoUpDot = 0.10f;
            input.mMode = ActiveControllerMode::GettingUp;
            for (int i = 0; i < 90; ++i)
            {
                const RootRetake retake = judgeRootRetake(input, settings, state, sDt);
                judgeTopple(input, retake.mRecoveryOwns, settings, state, sDt);
            }
            if (clearClocks)
            {
                EXPECT_FLOAT_EQ(state.mToppleTime, 0.0f);
                EXPECT_FLOAT_EQ(state.mTippedFor, 0.0f);
            }
            input.mMode = ActiveControllerMode::Standing;
            const RootRetake retake = judgeRootRetake(input, settings, state, sDt);
            return judgeTopple(input, retake.mRecoveryOwns, settings, state, sDt).mToppled;
        };
        EXPECT_FALSE(runRecoveryThenStand(true));
        EXPECT_TRUE(runRecoveryThenStand(false));
    }

    TEST(K2FirmRise, ABodySunkInTheGroundIsFreedAfterOneFailedRise)
    {
        for (const bool sunk : { true, false })
        {
            FirmRiseSettings settings;
            FirmRiseState state;
            FirmRiseInput in;
            in.mActorPosition = JPH::RVec3(10.0, 20.0, 30.0);
            in.mMode = ActiveControllerMode::Standing;
            in.mBothFeetSupported = in.mSlopeKnown = true;
            for (int i = 0; i < 60; ++i)
                stepFirmRise(in, settings, state, 1.0f / 60.0f);
            in.mBothFeetSupported = false;
            in.mSunkInGround = sunk;
            bool rescued = false;
            for (const auto mode : { ActiveControllerMode::Fallen, ActiveControllerMode::GettingUp,
                     ActiveControllerMode::BlendBack, ActiveControllerMode::Fallen })
            {
                in.mMode = mode;
                for (int i = 0; i < 10; ++i)
                    rescued = stepFirmRise(in, settings, state, 1.0f / 60.0f).mTriggerRescue || rescued;
            }
            EXPECT_EQ(rescued, sunk);
        }
    }

    TEST(K2FirmRise, BoundedRescueAfterThreeRefallsWithoutNewBlow)
    {
        FirmRiseSettings settings;
        FirmRiseState state;
        FirmRiseInput in;
        in.mMode = ActiveControllerMode::Standing;
        in.mBothFeetSupported = true;
        in.mSlopeKnown = true;
        in.mSlopeDegrees = 10.0f;
        in.mActorPosition = JPH::RVec3(100.0, 200.0, 300.0);

        // Half a second standing firmly records the spot.
        for (int i = 0; i < 31; ++i)
            stepFirmRise(in, settings, state, sDt);
        ASSERT_TRUE(state.mLastFirmPosition.has_value());
        EXPECT_NEAR(static_cast<double>(state.mLastFirmPosition->GetX()), 100.0, 1e-4);

        // Steep slope or moving surface must not overwrite the firm spot.
        in.mActorPosition = JPH::RVec3(999.0, 999.0, 999.0);
        in.mSlopeDegrees = 25.0f;
        for (int i = 0; i < 40; ++i)
            stepFirmRise(in, settings, state, sDt);
        in.mSlopeDegrees = 5.0f;
        in.mOnMovingSurface = true;
        for (int i = 0; i < 40; ++i)
            stepFirmRise(in, settings, state, sDt);
        EXPECT_NEAR(static_cast<double>(state.mLastFirmPosition->GetX()), 100.0, 1e-4);

        // Move onto the awning (unfirm).
        in.mOnMovingSurface = false;
        in.mBothFeetSupported = false;
        in.mSlopeDegrees = 171.7f;

        auto failGetUp = [&](bool viaStanding) {
            FirmRiseResult out;
            in.mMode = ActiveControllerMode::GettingUp;
            out = stepFirmRise(in, settings, state, sDt);
            in.mMode = ActiveControllerMode::BlendBack;
            out = stepFirmRise(in, settings, state, sDt);
            if (viaStanding)
            {
                in.mMode = ActiveControllerMode::Standing;
                for (int i = 0; i < 15; ++i) // 0.25 s < 1.5 s
                    out = stepFirmRise(in, settings, state, sDt);
                in.mMode = ActiveControllerMode::Falling;
            }
            else
                in.mMode = ActiveControllerMode::Fallen;
            return stepFirmRise(in, settings, state, sDt);
        };

        // Two failed get-ups, then a new blow resets the chain.
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(true).mTriggerRescue);
        in.mNewBlow = true;
        stepFirmRise(in, settings, state, sDt);
        in.mNewBlow = false;
        EXPECT_FALSE(failGetUp(false).mTriggerRescue); // count is 1, not 3

        // Staying upright > 1.5 s after a get-up also resets the chain.
        in.mMode = ActiveControllerMode::GettingUp;
        stepFirmRise(in, settings, state, sDt);
        in.mMode = ActiveControllerMode::Standing;
        for (int i = 0; i < 100; ++i) // > 1.5 s
            stepFirmRise(in, settings, state, sDt);
        EXPECT_EQ(state.mFailedGetUps, 0u);

        // Three failed get-ups in a row with no new blow trigger rescue to (100, 200, 300).
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(true).mTriggerRescue);
        const FirmRiseResult rescued = failGetUp(false);
        EXPECT_TRUE(rescued.mTriggerRescue);
        EXPECT_EQ(rescued.mFailedGetUps, 3u);
        EXPECT_NEAR(static_cast<double>(rescued.mRescuePosition.GetX()), 100.0, 1e-4);

        // Exempt (jumping/flying/swimming) or disabled switch never rescues.
        in.mExempt = true;
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        in.mExempt = false;
        settings.mEnabled = false;
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
        EXPECT_FALSE(failGetUp(false).mTriggerRescue);
    }
}
