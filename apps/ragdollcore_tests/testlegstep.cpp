#include <ragdollcore/legstep.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    // Records what stepLegs asks for, in the order it asks.
    struct RecordingPort final : LegStepPort
    {
        std::vector<std::string> mCalls;
        std::optional<StepSource> mAhead;
        bool mCatches = true;
        bool mAim = true;
        bool mBrace = true;
        bool mSpring = true;
        bool mLead = true;
        bool mHealth = true;
        StrideHealthInput mHealthInput;
        const FootfallInput* mBraceFootfall = nullptr;
        const FootfallOutput* mOutput = nullptr;
        std::optional<bool> mPinnedSeenAhead;
        std::optional<StepSource> mOwner;
        int mOwnerCalls = 0;
        std::optional<bool> mHeldSeen;
        std::optional<bool> mFailingSeen;
        std::optional<bool> mBracedSpring;

        std::optional<StepSource> stepAhead(const FootfallInput&) override
        {
            mCalls.emplace_back("stepAhead");
            if (mOutput)
                mPinnedSeenAhead = mOutput->mPinned[0];
            return mAhead;
        }
        bool measureCatches(const FootfallInput&, StrideCatchInput&, StrideCatchState&) override
        {
            mCalls.emplace_back("measureCatches");
            return mCatches;
        }
        void catchesDecided(const FootfallInput&, const StrideCatchResult&, const StrideCatchState&) override
        {
            mCalls.emplace_back("catchesDecided");
        }
        void stepOwner(std::optional<StepSource> source) override
        {
            mCalls.emplace_back("stepOwner");
            mOwner = source;
            ++mOwnerCalls;
        }
        bool measureAim(const FootfallInput&, StrideAimInput&) override
        {
            mCalls.emplace_back("measureAim");
            return mAim;
        }
        bool measureBrace(const FootfallInput& input, StrideBraceInput& in, StrideBraceState&, float& totalMass) override
        {
            mCalls.emplace_back("measureBrace");
            in.mFootfall = mBraceFootfall ? mBraceFootfall : &input;
            in.mDt = 1.0f / 60.0f;
            totalMass = 75.0f;
            return mBrace;
        }
        void braceDecided(const FootfallInput&, const StrideBraceResult&, const StrideBraceState&) override
        {
            mCalls.emplace_back("braceDecided");
        }
        bool fullSettle() override
        {
            mCalls.emplace_back("fullSettle");
            return false;
        }
        bool stanceHolds() override
        {
            mCalls.emplace_back("stanceHolds");
            return false;
        }
        void footfallStepped(const FootfallOutput&, bool held) override
        {
            mCalls.emplace_back("footfallStepped");
            mHeldSeen = held;
        }
        void applyBraceStance(const StanceForceOutput&, const StrideBraceInput&,
            const std::array<FootfallController::Foot, 2>&) override
        {
            mCalls.emplace_back("applyBraceStance");
        }
        bool measureSwingSpring(bool braced, StrideSpringInput&, std::array<JPH::Vec3, 2>&) override
        {
            mCalls.emplace_back("measureSwingSpring");
            mBracedSpring = braced;
            return mSpring;
        }
        void applySwingSpring(
            const std::array<std::optional<SwingSpringOutput>, 2>&, const std::array<JPH::Vec3, 2>&) override
        {
            mCalls.emplace_back("applySwingSpring");
        }
        bool measureLead(const FootfallInput&, StrideLeadInput&, StrideLeadState&) override
        {
            mCalls.emplace_back("measureLead");
            return mLead;
        }
        void leadDecided(const StrideLeadResult&, const StrideLeadInput&, const StrideLeadState&) override
        {
            mCalls.emplace_back("leadDecided");
        }
        void legsHeld() override { mCalls.emplace_back("legsHeld"); }
        bool measureHealth(const FootfallInput&, StrideHealthInput& in, StrideHealthState&) override
        {
            mCalls.emplace_back("measureHealth");
            in = mHealthInput;
            return mHealth;
        }
        void healthDecided(bool failing, const StrideHealthState&) override
        {
            mCalls.emplace_back("healthDecided");
            mFailingSeen = failing;
        }

        bool called(const std::string& name) const
        {
            return std::find(mCalls.begin(), mCalls.end(), name) != mCalls.end();
        }
    };

    struct LegStepTest : testing::Test
    {
        RecordingPort mPort;
        FootfallController mFootfall;
        LegStepSettings mSettings;
        // Not eligible: Footfall resets and leaves the pose alone, so the
        // tests read the order of the stages and nothing of the gait.
        FootfallInput mInput;
        RagdollPose mPose;
        FootfallOutput mOutput;

        LegStepResult step(LegStepMode mode)
        {
            return stepLegs(mPort, mFootfall, mSettings, mode, mInput, mPose, mOutput);
        }
    };

    TEST_F(LegStepTest, walkingRunsEveryStageInOrder)
    {
        const LegStepResult result = step(LegStepMode::Walking);

        const std::vector<std::string> expected{ "stepAhead", "measureCatches", "catchesDecided", "stepOwner",
            "measureAim", "fullSettle", "stanceHolds", "footfallStepped", "measureSwingSpring", "applySwingSpring",
            "measureLead", "leadDecided", "measureHealth", "healthDecided" };
        EXPECT_EQ(mPort.mCalls, expected);
        EXPECT_TRUE(result.mStepped);
        EXPECT_FALSE(result.mFell);
        EXPECT_FALSE(result.mSource.has_value());
        EXPECT_EQ(mPort.mOwnerCalls, 1);
        EXPECT_FALSE(mPort.mOwner.has_value());
        EXPECT_EQ(mPort.mHeldSeen, false);
        EXPECT_EQ(mPort.mBracedSpring, false);
    }

    TEST_F(LegStepTest, aStepTakenAheadSkipsTheCatchesAndOwnsTheStep)
    {
        mPort.mAhead = StepSource::Dodge;

        const LegStepResult result = step(LegStepMode::Walking);

        EXPECT_FALSE(mPort.called("measureCatches"));
        EXPECT_FALSE(mPort.called("catchesDecided"));
        EXPECT_EQ(mPort.mOwnerCalls, 1);
        ASSERT_TRUE(mPort.mOwner.has_value());
        EXPECT_EQ(*mPort.mOwner, StepSource::Dodge);
        ASSERT_TRUE(result.mSource.has_value());
        EXPECT_EQ(*result.mSource, StepSource::Dodge);
        // The rest of the step still runs.
        EXPECT_TRUE(mPort.called("measureAim"));
        EXPECT_TRUE(mPort.called("footfallStepped"));
        EXPECT_TRUE(mPort.called("measureHealth"));
    }

    TEST_F(LegStepTest, aStageThatCannotBeMeasuredDoesNotDecide)
    {
        mPort.mCatches = false;
        mPort.mSpring = false;
        mPort.mLead = false;
        mPort.mHealth = false;

        step(LegStepMode::Walking);

        EXPECT_FALSE(mPort.called("catchesDecided"));
        EXPECT_FALSE(mPort.called("applySwingSpring"));
        EXPECT_FALSE(mPort.called("leadDecided"));
        EXPECT_FALSE(mPort.called("healthDecided"));
        // The owner is still noted (nobody), and Footfall still steps.
        EXPECT_EQ(mPort.mOwnerCalls, 1);
        EXPECT_TRUE(mPort.called("footfallStepped"));
    }

    TEST_F(LegStepTest, heldLegsStepAndLeadButTakeNoDecisions)
    {
        const LegStepResult result = step(LegStepMode::Held);

        const std::vector<std::string> expected{ "fullSettle", "stanceHolds", "footfallStepped", "measureLead",
            "leadDecided", "legsHeld" };
        EXPECT_EQ(mPort.mCalls, expected);
        EXPECT_TRUE(result.mStepped);
        EXPECT_EQ(mPort.mHeldSeen, true);
        EXPECT_EQ(mPort.mOwnerCalls, 0);
    }

    TEST_F(LegStepTest, aBraceThatCannotBeReadDoesNothing)
    {
        mPort.mBrace = false;

        const LegStepResult result = step(LegStepMode::Braced);

        EXPECT_EQ(mPort.mCalls, std::vector<std::string>{ "measureBrace" });
        EXPECT_FALSE(result.mStepped);
        EXPECT_FALSE(result.mFell);
    }

    TEST_F(LegStepTest, bracedLegsRunTheBraceAndNoneOfTheWalkingStages)
    {
        mInput.mGround = [](const JPH::RVec3&, double) -> std::optional<double> { return 0.0; };

        const LegStepResult result = step(LegStepMode::Braced);

        ASSERT_GE(mPort.mCalls.size(), 2u);
        EXPECT_EQ(mPort.mCalls[0], "measureBrace");
        EXPECT_EQ(mPort.mCalls[1], "braceDecided");
        for (const char* walking : { "stepAhead", "measureCatches", "stepOwner", "measureAim", "stanceHolds",
                 "measureLead", "measureHealth", "legsHeld" })
            EXPECT_FALSE(mPort.called(walking)) << walking;
        if (result.mFell)
        {
            // A fall: Footfall does not step and nothing pushes.
            EXPECT_FALSE(result.mStepped);
            EXPECT_EQ(mPort.mCalls.size(), 2u);
        }
        else
        {
            EXPECT_TRUE(result.mStepped);
            EXPECT_EQ(mPort.mCalls[2], "fullSettle");
            EXPECT_EQ(mPort.mCalls[3], "footfallStepped");
            EXPECT_EQ(mPort.mCalls.back(), "applySwingSpring");
            EXPECT_EQ(mPort.mBracedSpring, true);
            EXPECT_EQ(mPort.mHeldSeen, false);
        }
    }

    TEST_F(LegStepTest, theLastStepsOutputIsReadableUntilFootfallSteps)
    {
        mOutput.mPinned = { true, true };
        mPort.mOutput = &mOutput;

        step(LegStepMode::Walking);

        // Stage 1 saw the last step's pins; Footfall then wrote this step's.
        EXPECT_EQ(mPort.mPinnedSeenAhead, true);
        EXPECT_FALSE(mOutput.mPinned[0]);
    }

    TEST_F(LegStepTest, failingLegsAreReported)
    {
        mSettings.mHealth = { 0.1f, 1.0f };
        mPort.mHealthInput.mDt = 1.0f;
        mPort.mHealthInput.mSwingStarted = { true, false };

        const LegStepResult result = step(LegStepMode::Walking);

        EXPECT_TRUE(result.mLegsFailing);
        EXPECT_EQ(mPort.mFailingSeen, true);
    }
}
