#include <ragdollcore/jumpcharge.hpp>
#include <ragdollcore/tuning.hpp>

#include <gtest/gtest.h>

#include <optional>
#include <string>

namespace
{
    using namespace RagdollCore;

    struct TuningGuard
    {
        std::string mName;
        explicit TuningGuard(std::string name, std::optional<std::string> value)
            : mName(std::move(name))
        {
            setTuningOverride(mName, std::move(value));
            refreshTuning();
        }
        ~TuningGuard()
        {
            setTuningOverride(mName, std::nullopt);
            refreshTuning();
        }
    };

    JumpChargeInput baseInput(float dt = 1.0f / 144.0f)
    {
        JumpChargeInput in;
        in.mDt = dt;
        in.mCanJump = true;
        in.mGrounded = true;
        in.mInAirState = false;
        in.mLowJumpHeight = 289.0f;
        in.mFullJumpHeight = 740.0f;
        return in;
    }

    TEST(JumpChargeTest, PlainJumpTapLaunchesImmediatelyAtFullHeight)
    {
        JumpChargeController ctrl;
        const JumpChargeSettings s;

        auto in = baseInput();
        in.mJumpRequested = true;
        in.mSmallHopModifier = false;
        in.mJumpKeyHeld = true;
        in.mJumpKeyPressedEdge = true;

        const auto out = ctrl.step(in, s);
        EXPECT_FALSE(out.mSuppressJump);
        EXPECT_FALSE(out.mLaunchJump);
        EXPECT_FLOAT_EQ(out.mEffectiveJumpHeight, 740.0f);
        EXPECT_FLOAT_EQ(out.mCoil, 0.0f);
        EXPECT_EQ(ctrl.phase(), JumpChargeController::Phase::Idle);
    }

    TEST(JumpChargeTest, CtrlJumpLaunchesSmallHopImmediatelyAndPersistsAcrossNonPhysicsFrames)
    {
        JumpChargeController ctrl;
        const JumpChargeSettings s;

        // Frame 0: player holds Ctrl and taps Jump (E).
        auto in = baseInput();
        in.mJumpRequested = true;
        in.mSmallHopModifier = true;
        in.mJumpKeyHeld = true;
        in.mJumpKeyPressedEdge = true;

        auto out = ctrl.step(in, s);
        EXPECT_FALSE(out.mSuppressJump);
        EXPECT_TRUE(out.mLaunchJump);
        EXPECT_TRUE(out.mJustCommittedLaunch);
        EXPECT_FLOAT_EQ(out.mEffectiveJumpHeight, 289.0f);
        EXPECT_FLOAT_EQ(out.mCoil, 0.0f);
        EXPECT_EQ(ctrl.phase(), JumpChargeController::Phase::Launching);

        // Next >60 fps non-physics render frames: even if Ctrl & E are released before
        // the physics tick consumes mPosition[2], the committed low-hop height persists.
        in.mSmallHopModifier = false;
        in.mJumpKeyHeld = false;
        in.mJumpKeyPressedEdge = false;
        for (int i = 0; i < 3; ++i)
        {
            out = ctrl.step(in, s);
            EXPECT_FALSE(out.mSuppressJump);
            EXPECT_TRUE(out.mLaunchJump);
            EXPECT_FALSE(out.mJustCommittedLaunch);
            EXPECT_FLOAT_EQ(out.mEffectiveJumpHeight, 289.0f);
        }

        // Physics tick consumes the jump -> jumpRequested becomes false -> returns to Idle.
        in.mJumpRequested = false;
        out = ctrl.step(in, s);
        EXPECT_FALSE(out.mLaunchJump);
        EXPECT_FALSE(out.mSuppressJump);
        EXPECT_EQ(ctrl.phase(), JumpChargeController::Phase::Idle);
    }

    TEST(JumpChargeTest, CtrlJumpAtLowAcrobaticsCapsToFullJumpHeight)
    {
        JumpChargeController ctrl;
        const JumpChargeSettings s;

        auto in = baseInput();
        in.mLowJumpHeight = 289.0f;
        in.mFullJumpHeight = 289.0f;
        in.mJumpRequested = true;
        in.mSmallHopModifier = true;

        const auto out = ctrl.step(in, s);
        EXPECT_TRUE(out.mLaunchJump);
        EXPECT_TRUE(out.mJustCommittedLaunch);
        EXPECT_FLOAT_EQ(out.mEffectiveJumpHeight, 289.0f);
    }

    TEST(JumpChargeTest, AirborneOrDisabledCannotLaunchSmallHop)
    {
        JumpChargeController ctrl;
        const JumpChargeSettings s;

        auto airIn = baseInput();
        airIn.mGrounded = false;
        airIn.mJumpRequested = true;
        airIn.mSmallHopModifier = true;
        const auto airOut = ctrl.step(airIn, s);
        EXPECT_FALSE(airOut.mLaunchJump);
        EXPECT_FALSE(airOut.mSuppressJump);
        EXPECT_EQ(ctrl.phase(), JumpChargeController::Phase::Idle);

        auto blockedIn = baseInput();
        blockedIn.mCanJump = false;
        blockedIn.mJumpRequested = true;
        blockedIn.mSmallHopModifier = true;
        const auto blockedOut = ctrl.step(blockedIn, s);
        EXPECT_FALSE(blockedOut.mLaunchJump);
        EXPECT_FALSE(blockedOut.mSuppressJump);
        EXPECT_EQ(ctrl.phase(), JumpChargeController::Phase::Idle);
    }

    TEST(JumpChargeTest, SwitchDisablesSmallHopOverride)
    {
        TuningGuard guard("OPENMW_RAGDOLL_K2_JUMP_CHARGE", std::string("0"));
        const auto s = jumpChargeSettings();
        EXPECT_FALSE(s.mEnabled);

        JumpChargeController ctrl;
        auto in = baseInput();
        in.mJumpRequested = true;
        in.mSmallHopModifier = true;
        const auto out = ctrl.step(in, s);
        EXPECT_FALSE(out.mSuppressJump);
        EXPECT_FALSE(out.mLaunchJump);
        EXPECT_FLOAT_EQ(out.mEffectiveJumpHeight, 740.0f);
    }
}
