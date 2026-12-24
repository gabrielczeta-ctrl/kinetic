#include <ragdollcore/staggerplan.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <cstdio>
#include <cstdint>

namespace
{
    using namespace RagdollCore;

    StaggerSettings on()
    {
        StaggerSettings s;
        s.mEnabled = true;
        return s;
    }

    StaggerStart start(ReactionTier tier, float dv, JPH::Vec3 direction = JPH::Vec3::sAxisY())
    {
        StaggerStart st;
        st.mTier = tier;
        st.mDv = dv;
        st.mDirection = direction;
        return st;
    }

    TEST(RagdollCoreStaggerPlan, tiersAskForTheirSteps)
    {
        const auto s = on();
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Absorb, 200), s), 0);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Flinch, 10), s), 0);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Flinch, 40), s), 1);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Stagger, 50), s), 2);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Stagger, 120), s), 4);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Stagger, 200), s), 5);
        auto tired = start(ReactionTier::Stagger, 50);
        tired.mFatigue = 0.1f;
        EXPECT_EQ(StaggerPlan::stepsFor(tired, s), 3);
        auto skilled = start(ReactionTier::Stagger, 50);
        skilled.mSkill = 0.9f;
        EXPECT_EQ(StaggerPlan::stepsFor(skilled, s), 1);
        StaggerSettings off;
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Stagger, 200), off), 0);
    }

    // Round 4, RXN2_GUARD_TIER held: a held block's hard flinch is not
    // chained; it plans one step.
    TEST(RagdollCoreStaggerPlan, aHeldBlockPlansAtMostOneStep)
    {
        auto s = on();
        s.mChain = true;
        auto hard = start(ReactionTier::Flinch, 90);
        EXPECT_TRUE(StaggerPlan::hardFlinch(hard, s));
        StaggerPlan chained;
        ASSERT_TRUE(chained.begin(hard, s));
        EXPECT_GT(chained.stepsLeft(), 1);
        hard.mHeldBlock = true;
        EXPECT_FALSE(StaggerPlan::hardFlinch(hard, s));
        StaggerPlan held;
        ASSERT_TRUE(held.begin(hard, s));
        EXPECT_EQ(held.stepsLeft(), 1);
        EXPECT_FALSE(held.chained());
    }

    TEST(RagdollCoreStaggerPlan, stepsAlternateAlongThePushAndUnderRecover)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 120), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 5, 0) } };
        const JPH::RVec3 com(0, 0, 90), capture(0, 80, 0);
        auto first = plan.step(1.0f / 60.0f, feet, com, capture, 150.0f);
        ASSERT_TRUE(first.has_value());
        EXPECT_EQ(first->mFoot, 0u); // the left foot is behind along +Y: it steps past
        EXPECT_GT(first->mLanding.GetY(), 20.0);
        EXPECT_LT(first->mLanding.GetY(), 80.0); // short of the capture point
        // While it swings no step; after it lands the other foot goes.
        feet[0].mSwinging = true;
        EXPECT_FALSE(plan.step(1.0f / 60.0f, feet, com, capture, 150.0f).has_value());
        feet[0].mSwinging = false;
        std::optional<StaggerStep> second;
        for (int i = 0; i < 10 && !second; ++i)
            second = plan.step(1.0f / 60.0f, feet, com, capture, 150.0f);
        ASSERT_TRUE(second.has_value());
        EXPECT_EQ(second->mFoot, 1u);
        EXPECT_EQ(plan.stepsLeft(), 2);
    }

    TEST(RagdollCoreStaggerPlan, stepNeedIsOffByDefaultAndParses)
    {
        StaggerSettings s = on();
        EXPECT_TRUE(staggerStepNeeded(0.0f, 0.0f, s));
        parseStaggerStepNeed(nullptr, s);
        parseStaggerStepNeed("0", s);
        EXPECT_EQ(s.mNeedMargin, 0.0f);
        parseStaggerStepNeed("20,60", s);
        EXPECT_EQ(s.mNeedMargin, 20.0f);
        EXPECT_EQ(s.mNeedSpeed, 60.0f);
        EXPECT_FALSE(staggerStepNeeded(10.0f, 40.0f, s)); // near the feet and slow
        EXPECT_TRUE(staggerStepNeeded(30.0f, 40.0f, s)); // capture point off the feet
        EXPECT_TRUE(staggerStepNeeded(10.0f, 90.0f, s)); // moving fast
    }

    TEST(RagdollCoreStaggerPlan, stepNeedKeepsTheFirstStepAndEndsBalancedAfter)
    {
        StaggerSettings s = on();
        parseStaggerStepNeed("20,60", s);
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 120), s));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        // The first step goes although the capture point is near and the body slow.
        ASSERT_TRUE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 10, 0), 30.0f).has_value());
        // It lands; no second step, and the plan ends as balanced.
        for (int i = 0; i < 20; ++i)
            EXPECT_FALSE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 10, 0), 30.0f).has_value());
        EXPECT_FALSE(plan.active());
        ASSERT_NE(plan.endReason(), nullptr);
        EXPECT_STREQ(plan.endReason(), "balanced");
        EXPECT_EQ(plan.gaveUp(), nullptr);
        // Still carried (fast): the second step goes.
        StaggerPlan carried;
        ASSERT_TRUE(carried.begin(start(ReactionTier::Stagger, 120), s));
        ASSERT_TRUE(carried.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 10, 0), 30.0f).has_value());
        std::optional<StaggerStep> second;
        for (int i = 0; i < 10 && !second; ++i)
            second = carried.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 10, 0), 90.0f);
        EXPECT_TRUE(second.has_value());
    }

    TEST(RagdollCoreStaggerPlan, aStoppedBodyEndsThePlan)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 50), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        ASSERT_TRUE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 30, 0), 80.0f).has_value());
        for (int i = 0; i < 30; ++i)
            plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 0, 0), 2.0f);
        EXPECT_FALSE(plan.active());
        EXPECT_GT(plan.posture(), 0.0f); // easing out
    }

    TEST(RagdollCoreStaggerPlan, aStepThatNeverLandsDoesNotHoldThePlan)
    {
        // One step (a flinch): its foot keeps swinging (it never lands, the
        // body dragged along) - the plan lets go after 0.5 + 0.45 s.
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Flinch, 40), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        ASSERT_TRUE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 40, 0), 130.0f).has_value());
        feet[0].mSwinging = true;
        int frames = 0;
        while (plan.active() && frames < 600)
        {
            plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 40, 0), 130.0f);
            ++frames;
        }
        EXPECT_FALSE(plan.active());
        EXPECT_LE(frames, 60); // within ~1 s, not the 3 s maximum
    }

    TEST(RagdollCoreStaggerPlan, aSidewaysPushStepsTheLeadingFootOut)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 90, JPH::Vec3::sAxisX()), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        const auto first = plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(60, 0, 0), 120.0f);
        ASSERT_TRUE(first.has_value());
        EXPECT_EQ(first->mFoot, 1u); // the right foot leads toward +X
        EXPECT_GT(first->mLanding.GetX(), 15.0);
    }

    TEST(RagdollCoreStaggerPlan, aPushFromTheFrontMidStrideDoesNotCrossTheLegs)
    {
        // Walking along +Y, feet a stride apart fore-and-aft, pushed back
        // (-Y): not a sideways push, so no step lands across the midline.
        auto st = start(ReactionTier::Stagger, 120, -JPH::Vec3::sAxisY());
        st.mFacing = JPH::Vec3::sAxisY();
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(st, on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-5, 15, 0) }, StaggerFoot{ JPH::RVec3(5, -15, 0) } };
        const JPH::RVec3 com(0, 0, 90), capture(0, -60, 0);
        for (int n = 0; n < 2; ++n)
        {
            std::optional<StaggerStep> next;
            for (int i = 0; i < 10 && !next; ++i)
                next = plan.step(1.0f / 60.0f, feet, com, capture, 120.0f);
            ASSERT_TRUE(next.has_value());
            // The left foot (x < 0) stays left, the right right.
            EXPECT_EQ(next->mLanding.GetX() < 0.0, next->mFoot == 0u);
            feet[next->mFoot].mPosition = next->mLanding;
        }
    }

    TEST(RagdollCoreStaggerPlan, anExtendedPlanTimesOutOnTheStepsLeft)
    {
        // Three steps taken, then a light blow adds one: the plan lets go
        // within 0.5 + 0.45 s of that blow even if the step never lands.
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 120), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        for (int taken = 0; taken < 3;)
        {
            if (plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 80, 0), 150.0f))
                ++taken;
        }
        ASSERT_TRUE(plan.begin(start(ReactionTier::Flinch, 40), on()));
        feet[0].mSwinging = true;
        int frames = 0;
        while (plan.active() && frames < 600)
        {
            plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 80, 0), 150.0f);
            ++frames;
        }
        EXPECT_LE(frames, 60);
    }

    // STEP-01 S3: chained steps follow the capture point, not a count.
    StaggerSettings chained()
    {
        StaggerSettings s = on();
        s.mChain = true;
        s.mStepBudget = 6;
        s.mChainLead = 0.0f; // the reach and give-up rules alone (the lead: chainedStepsLeadTheTravel)
        return s;
    }

    // Steps once, lets the foot land, returns the step (or none).
    std::optional<StaggerStep> stepAndLand(StaggerPlan& plan, std::array<StaggerFoot, 2>& feet, JPH::RVec3 com,
        JPH::RVec3 capture)
    {
        for (int i = 0; i < 30; ++i)
            if (const auto s = plan.step(1.0f / 60.0f, feet, com, capture, 150.0f))
            {
                feet[s->mFoot].mPosition = JPH::RVec3(s->mLanding.GetX(), s->mLanding.GetY(), 0.0);
                return s;
            }
        return std::nullopt;
    }

    TEST(RagdollCoreStaggerPlan, chainedStepsGoOnWhileTheCaptureIsOutside)
    {
        // A flinch counts one step; chained, the plan keeps stepping while
        // the capture point stays ahead of the feet.
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 40), chained()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        int steps = 0;
        for (float y = 0.0f; steps < 4; y += 40.0f)
        {
            const auto s = stepAndLand(plan, feet, JPH::RVec3(0, y, 90), JPH::RVec3(0, y + 100, 0));
            ASSERT_TRUE(s.has_value()) << "step " << steps;
            ++steps;
        }
        EXPECT_TRUE(plan.active());
        EXPECT_TRUE(plan.captureOutside());
    }

    TEST(RagdollCoreStaggerPlan, chainedStepsReachForTheCapturePoint)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 120), chained()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        // 50 u ahead: past the counted plan's 38 u cap, inside the reach.
        const auto s = stepAndLand(plan, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 50, 0));
        ASSERT_TRUE(s.has_value());
        EXPECT_NEAR(s->mLanding.GetY(), 45.0, 1.0); // 0.9 of the way
        // Sideways capture: the step goes sideways though the blow was +Y.
        StaggerPlan side;
        ASSERT_TRUE(side.begin(start(ReactionTier::Stagger, 120), chained()));
        std::array<StaggerFoot, 2> feet2{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        const auto t = stepAndLand(side, feet2, JPH::RVec3(0, 0, 90), JPH::RVec3(60, 0, 0));
        ASSERT_TRUE(t.has_value());
        EXPECT_GT(t->mLanding.GetX(), 40.0);
        EXPECT_LE(std::abs(t->mLanding.GetY()), on().mStanceHalfWidth + 0.5); // its own side, the stance's width
    }

    TEST(RagdollCoreStaggerPlan, chainedPlanEndsWhenCaughtOrOutOfSteps)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 120), chained()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        ASSERT_TRUE(stepAndLand(plan, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 30, 0)).has_value());
        // The capture point now between the feet: no more steps, the plan ends.
        const JPH::RVec3 between = (feet[0].mPosition + feet[1].mPosition) * 0.5;
        for (int i = 0; i < 30; ++i)
            EXPECT_FALSE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(between.GetX(), between.GetY(), 90), between, 150.0f));
        EXPECT_FALSE(plan.active());
        // A budget of 2 stops after two steps whatever the capture point.
        StaggerSettings two = chained();
        two.mStepBudget = 2;
        StaggerPlan short2;
        ASSERT_TRUE(short2.begin(start(ReactionTier::Stagger, 120), two));
        std::array<StaggerFoot, 2> feet2{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        EXPECT_TRUE(stepAndLand(short2, feet2, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 200, 0)).has_value());
        EXPECT_TRUE(stepAndLand(short2, feet2, JPH::RVec3(0, 40, 90), JPH::RVec3(0, 240, 0)).has_value());
        EXPECT_FALSE(stepAndLand(short2, feet2, JPH::RVec3(0, 80, 90), JPH::RVec3(0, 280, 0)).has_value());
    }

    // STEP-01 S4: the budget by agility, and the give-up.
    StaggerSettings givingUp()
    {
        StaggerSettings s = chained();
        s.mGiveUp = true;
        return s;
    }

    TEST(RagdollCoreStaggerPlan, budgetFollowsAgilityTirednessAndHurt)
    {
        const StaggerSettings s = givingUp();
        StaggerStart st = start(ReactionTier::Stagger, 120);
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 6); // no agility given: the settings' budget
        st.mAgility = 0.0f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 2);
        st.mAgility = 50.0f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 4);
        st.mAgility = 150.0f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 6); // capped by mStepBudget
        st.mAgility = 50.0f;
        st.mFatigue = 0.2f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 3);
        st.mHealth = 0.3f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 2);
        st.mAgility = 0.0f;
        EXPECT_EQ(StaggerPlan::budgetFor(st, s), 1); // never none
        EXPECT_EQ(StaggerPlan::budgetFor(st, chained()), 6); // give-up off: the settings' budget
    }

    TEST(RagdollCoreStaggerPlan, stepsSpentWithTheWeightStillGoingGiveUp)
    {
        StaggerStart st = start(ReactionTier::Stagger, 120);
        st.mAgility = 0.0f; // two steps
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(st, givingUp()));
        EXPECT_EQ(plan.stepsLeft(), 2);
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        EXPECT_TRUE(stepAndLand(plan, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 200, 0)).has_value());
        EXPECT_TRUE(stepAndLand(plan, feet, JPH::RVec3(0, 40, 90), JPH::RVec3(0, 240, 0)).has_value());
        // The weight past the feet (0.39 of its height) and still going.
        EXPECT_FALSE(stepAndLand(plan, feet, JPH::RVec3(0, 130, 90), JPH::RVec3(0, 260, 0)).has_value());
        EXPECT_FALSE(plan.active());
        ASSERT_NE(plan.gaveUp(), nullptr);
        EXPECT_STREQ(plan.gaveUp(), "spent");

        // The same steps spent upright, the weight between the feet, the body
        // only moving on (walking): the plan ends, no fall.
        StaggerPlan walking;
        ASSERT_TRUE(walking.begin(st, givingUp()));
        std::array<StaggerFoot, 2> feet3{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        EXPECT_TRUE(stepAndLand(walking, feet3, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 200, 0)).has_value());
        EXPECT_TRUE(stepAndLand(walking, feet3, JPH::RVec3(0, 40, 90), JPH::RVec3(0, 240, 0)).has_value());
        const JPH::RVec3 mid = (feet3[0].mPosition + feet3[1].mPosition) * 0.5;
        for (int i = 0; i < 30; ++i)
            walking.step(1.0f / 60.0f, feet3, JPH::RVec3(mid.GetX(), mid.GetY(), 90), JPH::RVec3(0, 260, 0), 150.0f);
        EXPECT_FALSE(walking.active());
        EXPECT_EQ(walking.gaveUp(), nullptr);

        // The same steps with the weight caught by the last one: no give-up.
        StaggerPlan caught;
        ASSERT_TRUE(caught.begin(st, givingUp()));
        std::array<StaggerFoot, 2> feet2{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        EXPECT_TRUE(stepAndLand(caught, feet2, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 60, 0)).has_value());
        EXPECT_TRUE(stepAndLand(caught, feet2, JPH::RVec3(0, 30, 90), JPH::RVec3(0, 70, 0)).has_value());
        const JPH::RVec3 between = (feet2[0].mPosition + feet2[1].mPosition) * 0.5;
        for (int i = 0; i < 30; ++i)
            caught.step(1.0f / 60.0f, feet2, JPH::RVec3(between.GetX(), between.GetY(), 90), between, 150.0f);
        EXPECT_FALSE(caught.active());
        EXPECT_EQ(caught.gaveUp(), nullptr);
    }

    TEST(RagdollCoreStaggerPlan, aFlinchNeitherChainsNorGivesUp)
    {
        StaggerStart st = start(ReactionTier::Flinch, 40);
        st.mAgility = 50.0f;
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(st, givingUp()));
        EXPECT_EQ(plan.stepsLeft(), 1);
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        // Leaning far out: a flinch only steps.
        EXPECT_TRUE(plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 70, 90), JPH::RVec3(0, 120, 0), 150.0f).has_value());
        EXPECT_EQ(plan.gaveUp(), nullptr);
    }

    TEST(RagdollCoreStaggerPlan, aBlowDuringAChainedStaggerAddsAFewSteps)
    {
        StaggerStart st = start(ReactionTier::Stagger, 120);
        st.mAgility = 100.0f; // budget 6
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(st, givingUp()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        for (int i = 0; i < 5; ++i)
            ASSERT_TRUE(stepAndLand(plan, feet, JPH::RVec3(0, 20.0 * i, 90), JPH::RVec3(0, 20.0 * i + 200, 0)).has_value());
        EXPECT_EQ(plan.stepsLeft(), 1);
        ASSERT_TRUE(plan.begin(st, givingUp()));
        EXPECT_EQ(plan.stepsLeft(), 3); // 1 left + 2, not a new budget of 6
    }

    TEST(RagdollCoreStaggerPlan, leaningPastTheAbortRatioGivesUp)
    {
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        // 0.6 x 90 = 54: 30 u out is a stagger, 70 u out is lost.
        StaggerPlan near;
        ASSERT_TRUE(near.begin(start(ReactionTier::Stagger, 120), givingUp()));
        EXPECT_TRUE(near.step(1.0f / 60.0f, feet, JPH::RVec3(0, 30, 90), JPH::RVec3(0, 80, 0), 150.0f).has_value());
        EXPECT_EQ(near.gaveUp(), nullptr);
        StaggerPlan far;
        ASSERT_TRUE(far.begin(start(ReactionTier::Stagger, 120), givingUp()));
        EXPECT_FALSE(far.step(1.0f / 60.0f, feet, JPH::RVec3(0, 70, 90), JPH::RVec3(0, 120, 0), 150.0f).has_value());
        EXPECT_FALSE(far.active());
        ASSERT_NE(far.gaveUp(), nullptr);
        EXPECT_STREQ(far.gaveUp(), "lean");
        // Held (the actor asks to move): the same lean only steps.
        StaggerPlan moving;
        ASSERT_TRUE(moving.begin(start(ReactionTier::Stagger, 120), givingUp()));
        moving.holdGiveUp(true);
        EXPECT_TRUE(moving.step(1.0f / 60.0f, feet, JPH::RVec3(0, 70, 90), JPH::RVec3(0, 120, 0), 150.0f).has_value());
        EXPECT_EQ(moving.gaveUp(), nullptr);
        // Give-up off: the same lean only steps.
        StaggerPlan off;
        ASSERT_TRUE(off.begin(start(ReactionTier::Stagger, 120), chained()));
        EXPECT_TRUE(off.step(1.0f / 60.0f, feet, JPH::RVec3(0, 70, 90), JPH::RVec3(0, 120, 0), 150.0f).has_value());
        EXPECT_EQ(off.gaveUp(), nullptr);
    }

    // A guard charging at 176 u/s took a light blow from the front (play
    // 11-24, "a guard leaning forward"): the plan's one step went along the
    // blow, behind a body that went on, and the gait's clock was held for it.
    // (Without the lead; with it, see aTravellingBodysStepLandsUnderItsWeight.)
    TEST(RagdollCoreStaggerPlan, aFlinchStepsAlongTheBlowBehindARunningBody)
    {
        StaggerSettings everyFlinchSteps = on();
        everyFlinchSteps.mFlinchRunSpeed = 0.0f;
        everyFlinchSteps.mLead = 0.0f;
        StaggerStart blow = start(ReactionTier::Flinch, 43.0f, -JPH::Vec3::sAxisY());
        blow.mTravelSpeed = 176.0f; // running along +Y
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(blow, everyFlinchSteps));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        const JPH::RVec3 com(0, 0, 90);
        const JPH::RVec3 capture(0, 53, 0); // ahead by the body's own speed
        const auto step = plan.step(1.0f / 60.0f, feet, com, capture, 176.0f);
        ASSERT_TRUE(step.has_value());
        EXPECT_LT(step->mLanding.GetY(), com.GetY());
    }

    TEST(RagdollCoreStaggerPlan, aFlinchOnARunningBodyLeavesItsStepToTheGait)
    {
        const StaggerSettings s = on();
        StaggerStart blow = start(ReactionTier::Flinch, 43.0f, -JPH::Vec3::sAxisY());

        blow.mTravelSpeed = 176.0f;
        EXPECT_TRUE(StaggerPlan::gaitCarries(blow, s));
        EXPECT_EQ(StaggerPlan::stepsFor(blow, s), 0);
        StaggerPlan plan;
        EXPECT_FALSE(plan.begin(blow, s));
        EXPECT_FALSE(plan.active());

        // A parried guard at 143 u/s (video 11-24 2:33) is carried too.
        blow.mTravelSpeed = 143.0f;
        EXPECT_TRUE(StaggerPlan::gaitCarries(blow, s));
        // Walking, standing, or travel not known: the flinch keeps its step.
        blow.mTravelSpeed = 90.0f;
        EXPECT_FALSE(StaggerPlan::gaitCarries(blow, s));
        EXPECT_EQ(StaggerPlan::stepsFor(blow, s), 1);
        blow.mTravelSpeed = 0.0f;
        EXPECT_EQ(StaggerPlan::stepsFor(blow, s), 1);

        // A flinch too light for a step is not "carried": nothing was due.
        StaggerStart light = start(ReactionTier::Flinch, 10.0f);
        light.mTravelSpeed = 176.0f;
        EXPECT_FALSE(StaggerPlan::gaitCarries(light, s));
        EXPECT_EQ(StaggerPlan::stepsFor(light, s), 0);

        // A stagger still staggers at a run.
        StaggerStart hard = start(ReactionTier::Stagger, 80.0f);
        hard.mTravelSpeed = 176.0f;
        EXPECT_FALSE(StaggerPlan::gaitCarries(hard, s));
        EXPECT_EQ(StaggerPlan::stepsFor(hard, s), 3);

        // Off: every flinch steps.
        StaggerSettings off = on();
        off.mFlinchRunSpeed = 0.0f;
        blow.mTravelSpeed = 176.0f;
        EXPECT_EQ(StaggerPlan::stepsFor(blow, off), 1);
    }

    // One flinch step of a body moving at `velocity` (after the blow) with
    // its own travel `travel`; the centre of mass goes on at that velocity
    // during the swing. Returns the landing relative to the centre of mass
    // when the foot lands (horizontal).
    JPH::Vec3 footUnderBody(const StaggerSettings& s, JPH::Vec3 blowDirection, JPH::Vec3 velocity, float travel)
    {
        StaggerStart blow = start(ReactionTier::Flinch, 43.0f, blowDirection);
        blow.mTravelSpeed = travel;
        blow.mFacing = JPH::Vec3::sAxisY();
        StaggerPlan plan;
        EXPECT_TRUE(plan.begin(blow, s));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, -10, 0) }, StaggerFoot{ JPH::RVec3(8, 10, 0) } };
        const JPH::RVec3 com(0, 0, 90);
        const JPH::RVec3 capture = com + JPH::RVec3(velocity * 0.3f); // h = 90, g ~ 1000 u/s^2
        const float speed = velocity.Length();
        const auto step = plan.step(1.0f / 60.0f, feet, com, JPH::RVec3(capture.GetX(), capture.GetY(), 0.0), speed);
        EXPECT_TRUE(step.has_value());
        if (!step)
            return JPH::Vec3::sZero();
        const JPH::RVec3 comAtLanding = com + JPH::RVec3(velocity * step->mSwingTime);
        return JPH::Vec3(static_cast<float>(step->mLanding.GetX() - comAtLanding.GetX()),
            static_cast<float>(step->mLanding.GetY() - comAtLanding.GetY()), 0.0f);
    }

    // Item 6 (11-24 night): a flinch step on a travelling body landed 7-17 u
    // along the blow from where the centre of mass was, and the body went on
    // past it: its feet ended 20-45 u behind and it planked over them. The
    // step now leads by the body's own travel over the swing.
    TEST(RagdollCoreStaggerPlan, aTravellingBodysStepLandsUnderItsWeight)
    {
        StaggerSettings s = on();
        s.mFlinchRunSpeed = 0.0f; // every flinch steps: the run cases too
        StaggerSettings old = s;
        old.mLead = 0.0f;
        old.mStanceHalfWidth = 0.0f; // the was-baseline of item 6 (round 2 changed the stance)
        old.mFootClearance = 0.0f;
        const JPH::Vec3 back = -JPH::Vec3::sAxisY(), ahead = JPH::Vec3::sAxisY(), side = JPH::Vec3::sAxisX();
        struct Case
        {
            const char* mName;
            JPH::Vec3 mBlow, mVelocity;
            float mTravel;
        };
        const Case cases[] = {
            { "walk, frontal", back, JPH::Vec3(0, 47, 0), 47.0f }, // 90 u/s less the blow's 43
            { "run, frontal", back, JPH::Vec3(0, 133, 0), 133.0f }, // 176 less 43
            { "walk, from behind", ahead, JPH::Vec3(0, 133, 0), 90.0f },
            { "run, from behind", ahead, JPH::Vec3(0, 219, 0), 176.0f },
            { "walk, from the side", side, JPH::Vec3(43, 90, 0), 90.0f },
            { "run, from the side", side, JPH::Vec3(43, 176, 0), 176.0f },
        };
        for (const Case& c : cases)
        {
            SCOPED_TRACE(c.mName);
            const JPH::Vec3 now = footUnderBody(s, c.mBlow, c.mVelocity, c.mTravel);
            const JPH::Vec3 before = footUnderBody(old, c.mBlow, c.mVelocity, c.mTravel);
            // Along the travel (+Y) the foot ends within 10 u of the weight
            // (a little behind at most); it used to end 15-60 u behind.
            EXPECT_GT(now.GetY(), -10.0f);
            EXPECT_LT(now.GetY(), 10.0f);
            EXPECT_LT(before.GetY(), -15.0f);
            // Across, the push's own step and the foot's side stay (< 20 u).
            EXPECT_LT(std::abs(now.GetX()), 20.0f);
        }
    }

    // A standing body (no travel of its own, or under mLeadTravel) steps as
    // before, whatever the blow did to its speed.
    TEST(RagdollCoreStaggerPlan, aStandingBodysStepIsNotLed)
    {
        StaggerSettings s = on();
        StaggerSettings old = s;
        old.mLead = 0.0f;
        for (const float travel : { 0.0f, 20.0f })
        {
            const JPH::Vec3 now = footUnderBody(s, JPH::Vec3::sAxisY(), JPH::Vec3(10, 60, 0), travel);
            const JPH::Vec3 before = footUnderBody(old, JPH::Vec3::sAxisY(), JPH::Vec3(10, 60, 0), travel);
            EXPECT_FLOAT_EQ(now.GetX(), before.GetX());
            EXPECT_FLOAT_EQ(now.GetY(), before.GetY());
        }
        // Chained plans: item 6's travel lead does not apply (their own lead,
        // mChainLead, is tested apart).
        StaggerSettings chain = s;
        chain.mChain = true;
        chain.mChainLead = 0.0f;
        StaggerSettings chainOld = chain;
        chainOld.mLead = 0.0f;
        StaggerStart blow = start(ReactionTier::Stagger, 80.0f, -JPH::Vec3::sAxisY());
        blow.mTravelSpeed = 90.0f;
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        StaggerPlan a, b;
        ASSERT_TRUE(a.begin(blow, chain));
        ASSERT_TRUE(b.begin(blow, chainOld));
        const auto sa = a.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 30, 0), 100.0f);
        const auto sb = b.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 30, 0), 100.0f);
        ASSERT_TRUE(sa && sb);
        EXPECT_EQ(sa->mLanding, sb->mLanding);
        EXPECT_FLOAT_EQ(a.lastLead(), 0.0f);
    }

    // Never the same twice (user 11-24 quality bar), but reproducible.
    TEST(RagdollCoreStaggerPlan, theSeedVariesTheStepsDeterministically)
    {
        StaggerSettings s = on();
        s.mVariation = 0.15f;
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        const auto first = [&](std::uint32_t seed, const StaggerSettings& settings) {
            StaggerStart blow = start(ReactionTier::Stagger, 80.0f);
            blow.mSeed = seed;
            StaggerPlan plan;
            EXPECT_TRUE(plan.begin(blow, settings));
            return plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 40, 0), 100.0f);
        };
        float shortest = 1000.0f, longest = 0.0f, quickest = 10.0f, slowest = 0.0f;
        for (std::uint32_t seed = 1; seed <= 30; ++seed)
        {
            const auto a = first(seed, s), b = first(seed, s);
            ASSERT_TRUE(a && b);
            EXPECT_EQ(a->mLanding, b->mLanding);
            EXPECT_FLOAT_EQ(a->mSwingTime, b->mSwingTime);
            shortest = std::min(shortest, static_cast<float>(a->mLanding.GetY()));
            longest = std::max(longest, static_cast<float>(a->mLanding.GetY()));
            quickest = std::min(quickest, a->mSwingTime);
            slowest = std::max(slowest, a->mSwingTime);
            EXPECT_GE(a->mSwingTime, s.mSwingTime * 0.85f - 1e-4f);
            EXPECT_LE(a->mSwingTime, s.mSwingTime * 1.15f + 1e-4f);
        }
        EXPECT_GT(longest - shortest, 2.0f);
        EXPECT_GT(slowest - quickest, 0.02f);
        // Off (the default): every seed steps the same.
        const StaggerSettings off = on();
        const auto x = first(3, off), y = first(4, off);
        ASSERT_TRUE(x && y);
        EXPECT_EQ(x->mLanding, y->mLanding);
        EXPECT_FLOAT_EQ(x->mSwingTime, off.mSwingTime);
    }

    // A rung that takes over (the stumble catch) stops the plan; its posture
    // eases out instead of dropping in one step.
    TEST(RagdollCoreStaggerPlan, stopKeepsThePostureToEaseOut)
    {
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Stagger, 80.0f), on()));
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-8, 0, 0) }, StaggerFoot{ JPH::RVec3(8, 0, 0) } };
        for (int i = 0; i < 10; ++i)
            plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, 40, 0), 100.0f);
        const float before = plan.posture();
        ASSERT_GT(before, 0.9f);
        plan.stop();
        EXPECT_FALSE(plan.active());
        EXPECT_FLOAT_EQ(plan.posture(), before);
        plan.easeOut(0.1f);
        EXPECT_NEAR(plan.posture(), before - 0.25f, 1e-4f);
        for (int i = 0; i < 30; ++i)
            plan.easeOut(1.0f / 60.0f);
        EXPECT_FLOAT_EQ(plan.posture(), 0.0f);
    }

    // ---- Round 2 (user's play 11-24 morning: feet together, plans ending
    // off balance) ----

    // A: two steps never end together; the foot's side comes from the body.
    TEST(RagdollCoreStaggerPlan, stepsKeepAStanceAndClearTheOtherFoot)
    {
        StaggerSettings s = on();
        StaggerStart blow = start(ReactionTier::Stagger, 90.0f, -JPH::Vec3::sAxisY()); // pushed back
        blow.mFacing = JPH::Vec3::sAxisY();
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(blow, s));
        // Feet together under the body (the 1:02.8 end: 10.8 u apart).
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-3, 0, 0) }, StaggerFoot{ JPH::RVec3(3, 0, 0) } };
        const JPH::RVec3 com(0, 0, 90), capture(0, -40, 0);
        const auto first = stepAndLand(plan, feet, com, capture);
        ASSERT_TRUE(first.has_value());
        const auto second = stepAndLand(plan, feet, com, capture);
        ASSERT_TRUE(second.has_value());
        EXPECT_NE(first->mFoot, second->mFoot);
        const float apart = static_cast<float>((feet[0].mPosition - feet[1].mPosition).Length());
        EXPECT_GE(apart, s.mFootClearance - 1e-3f);
        // Each on its own side of the body: the left foot left (x < 0).
        EXPECT_LT(feet[0].mPosition.GetX(), 0.0);
        EXPECT_GT(feet[1].mPosition.GetX(), 0.0);
        // Was (0): 7 u to the side, and the second foot landed within 14 u.
        StaggerSettings was = s;
        was.mStanceHalfWidth = 0.0f;
        was.mFootClearance = 0.0f;
        StaggerPlan old;
        ASSERT_TRUE(old.begin(blow, was));
        std::array<StaggerFoot, 2> oldFeet{ StaggerFoot{ JPH::RVec3(-3, 0, 0) }, StaggerFoot{ JPH::RVec3(3, 0, 0) } };
        stepAndLand(old, oldFeet, com, capture);
        stepAndLand(old, oldFeet, com, capture);
        EXPECT_LT(static_cast<float>((oldFeet[0].mPosition - oldFeet[1].mPosition).Length()), 15.0f);
    }

    // A: a foot that has crossed over still lands on its own side, and a
    // sideways crossing step never lands on the other foot.
    TEST(RagdollCoreStaggerPlan, aCrossedFootStillLandsOnItsOwnSide)
    {
        StaggerSettings s = on();
        StaggerStart blow = start(ReactionTier::Stagger, 50.0f, -JPH::Vec3::sAxisY());
        blow.mFacing = JPH::Vec3::sAxisY();
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(blow, s));
        // The left foot is behind (it steps first) and has crossed to the right.
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(6, 8, 0) }, StaggerFoot{ JPH::RVec3(10, -6, 0) } };
        const auto step = plan.step(1.0f / 60.0f, feet, JPH::RVec3(0, 0, 90), JPH::RVec3(0, -40, 0), 80.0f);
        ASSERT_TRUE(step.has_value());
        ASSERT_EQ(step->mFoot, 0u);
        EXPECT_LT(step->mLanding.GetX(), 0.0);
        // Sideways: the crossing step keeps clear of the leading foot.
        StaggerStart side = start(ReactionTier::Stagger, 120.0f, JPH::Vec3::sAxisX());
        side.mFacing = JPH::Vec3::sAxisY();
        StaggerPlan sideways;
        ASSERT_TRUE(sideways.begin(side, s));
        std::array<StaggerFoot, 2> sf{ StaggerFoot{ JPH::RVec3(-9, 0, 0) }, StaggerFoot{ JPH::RVec3(9, 0, 0) } };
        const JPH::RVec3 com(0, 0, 90), capture(50, 0, 0);
        for (int n = 0; n < 3; ++n)
        {
            const auto st = stepAndLand(sideways, sf, com, capture);
            if (!st)
                break;
            EXPECT_GE(static_cast<float>((sf[0].mPosition - sf[1].mPosition).Length()), s.mFootClearance - 1e-3f);
        }
    }

    // B: a chained step leads by the travel over its swing.
    TEST(RagdollCoreStaggerPlan, chainedStepsLeadTheTravel)
    {
        StaggerSettings s = chained();
        s.mChainLead = 1.0f;
        StaggerSettings was = s;
        was.mChainLead = 0.0f;
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-9, 0, 0) }, StaggerFoot{ JPH::RVec3(9, 0, 0) } };
        const JPH::RVec3 com(0, 0, 90), capture(0, 40, 0);
        StaggerPlan a, b;
        ASSERT_TRUE(a.begin(start(ReactionTier::Stagger, 120.0f), s));
        ASSERT_TRUE(b.begin(start(ReactionTier::Stagger, 120.0f), was));
        const auto led = a.step(1.0f / 60.0f, feet, com, capture, 120.0f);
        const auto plain = b.step(1.0f / 60.0f, feet, com, capture, 120.0f);
        ASSERT_TRUE(led && plain);
        EXPECT_NEAR(a.lastLead(), 120.0f * s.mSwingTime, 1e-3f);
        EXPECT_NEAR(led->mLanding.GetY() - plain->mLanding.GetY(), 120.0f * s.mSwingTime, 1.0);
    }

    // C: spent with the weight still going: recovery steps even while the
    // actor asks to move, then the balance is given up.
    TEST(RagdollCoreStaggerPlan, aSpentPlanStepsAgainThenGivesUpWhileMoving)
    {
        StaggerSettings s = givingUp();
        s.mMovingGiveUp = true; // off by default since the 12:19 play
        StaggerStart blow = start(ReactionTier::Stagger, 120.0f);
        blow.mAgility = 0.0f; // budget 2
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(blow, s));
        plan.holdGiveUp(true); // a fighting NPC always asks to move
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(-9, 0, 0) }, StaggerFoot{ JPH::RVec3(9, 0, 0) } };
        // The weight 40 u out at a height of 90 (lean 0.44) and the capture
        // point 60 u out - within reach - wherever the feet go.
        const auto comFor = [&] { return JPH::RVec3(0, std::max(feet[0].mPosition.GetY(), feet[1].mPosition.GetY()) + 40, 90); };
        const auto capFor = [&] { return JPH::RVec3(0, std::max(feet[0].mPosition.GetY(), feet[1].mPosition.GetY()) + 60, 0); };
        int steps = 0;
        for (int i = 0; i < 400 && plan.active(); ++i)
        {
            auto st = plan.step(1.0f / 60.0f, feet, comFor(), capFor(), 120.0f);
            if (st)
            {
                ++steps;
                for (int k = 0; k < 4; ++k)
                {
                    feet[st->mFoot].mSwinging = true;
                    plan.step(1.0f / 60.0f, feet, comFor(), capFor(), 120.0f);
                }
                feet[st->mFoot].mSwinging = false;
                // Lands short, so the weight stays out.
                feet[st->mFoot].mPosition = JPH::RVec3(st->mLanding.GetX(), st->mLanding.GetY() - 30.0, 0);
            }
        }
        EXPECT_EQ(steps, 2 + s.mRecoverySteps);
        EXPECT_EQ(plan.recoveryStepsTaken(), s.mRecoverySteps);
        ASSERT_NE(plan.gaveUp(), nullptr);
        EXPECT_STREQ(plan.gaveUp(), "spent");
        // Was (0, 0): no recovery step, and held - no give-up.
        StaggerSettings was = s;
        was.mRecoverySteps = 0;
        was.mMovingGiveUp = false;
        StaggerPlan old;
        ASSERT_TRUE(old.begin(blow, was));
        old.holdGiveUp(true);
        feet = { StaggerFoot{ JPH::RVec3(-9, 0, 0) }, StaggerFoot{ JPH::RVec3(9, 0, 0) } };
        for (int i = 0; i < 400 && old.active(); ++i)
            if (auto st = old.step(1.0f / 60.0f, feet, comFor(), capFor(), 120.0f))
                feet[st->mFoot].mPosition = JPH::RVec3(st->mLanding.GetX(), st->mLanding.GetY() - 30.0, 0);
        EXPECT_EQ(old.gaveUp(), nullptr);
        // Out of reach (capture 150 u out): no recovery step, a give-up.
        StaggerPlan far;
        ASSERT_TRUE(far.begin(blow, s));
        far.holdGiveUp(true);
        feet = { StaggerFoot{ JPH::RVec3(-9, 0, 0) }, StaggerFoot{ JPH::RVec3(9, 0, 0) } };
        for (int i = 0; i < 400 && far.active(); ++i)
            if (auto st = far.step(1.0f / 60.0f, feet, comFor(), JPH::RVec3(0, 150, 0), 120.0f))
                feet[st->mFoot].mPosition = JPH::RVec3(st->mLanding.GetX(), 0, 0);
        EXPECT_EQ(far.recoveryStepsTaken(), 0);
        EXPECT_NE(far.gaveUp(), nullptr);
    }

    // D: a hard flinch steps like a stagger.
    TEST(RagdollCoreStaggerPlan, aHardFlinchStepsLikeAStagger)
    {
        const StaggerSettings s = on();
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Flinch, 40.0f), s), 1);
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Flinch, 90.0f), s),
            StaggerPlan::stepsFor(start(ReactionTier::Stagger, 90.0f), s));
        StaggerStart running = start(ReactionTier::Flinch, 90.0f);
        running.mTravelSpeed = 200.0f;
        EXPECT_FALSE(StaggerPlan::gaitCarries(running, s));
        StaggerSettings was = s;
        was.mHardFlinchDv = 0.0f;
        EXPECT_EQ(StaggerPlan::stepsFor(start(ReactionTier::Flinch, 90.0f), was), 1);
    }

    // The 1:02.8 case (play 11-24 09:27:32): an Imperial Guard, stagger dv
    // 90, agility 66 (4 steps), fighting (asking to move). The plan ended
    // with the feet 10.8 u apart, one 10 u up on the other, and the capture
    // point 63 u outside them. Replayed on a capture-point body (a linear
    // inverted pendulum, time constant 0.354 s as the log's speed and
    // capture offset give): it must end with the feet apart and the capture
    // point inside them.
    struct ReplayResult
    {
        float mApart = 0.0f;
        float mCaptureOff = 1000.0f;
        const char* mGaveUp = nullptr;
        int mSteps = 0;
    };
    ReplayResult replay1028(const StaggerSettings& s)
    {
        const float omega = 1.0f / 0.354f;
        const JPH::Vec3 push = JPH::Vec3(21.2f, -18.7f, 0.0f).Normalized();
        const JPH::Vec3 facing = -push; // hit from the front
        const JPH::Vec3 right(facing.GetY(), -facing.GetX(), 0.0f);
        StaggerStart blow = start(ReactionTier::Stagger, 89.8f, push);
        blow.mFacing = facing;
        blow.mAgility = 66.0f;
        blow.mFatigue = 0.96f;
        StaggerPlan plan;
        EXPECT_TRUE(plan.begin(blow, s));
        plan.holdGiveUp(true);
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(right * -9.0f) }, StaggerFoot{ JPH::RVec3(right * 9.0f) } };
        JPH::Vec3 com = JPH::Vec3::sZero(), v = push * 89.8f;
        std::optional<StaggerStep> swing;
        float swingLeft = 0.0f;
        const float dt = 1.0f / 60.0f;
        ReplayResult r;
        for (int i = 0; i < 300; ++i)
        {
            const JPH::Vec3 cap = com + v / omega;
            // The centre of pressure: the capture point, kept to the support.
            JPH::Vec3 cop;
            if (swing)
                cop = JPH::Vec3(feet[1 - swing->mFoot].mPosition);
            else
            {
                const JPH::Vec3 a(feet[0].mPosition), b(feet[1].mPosition), ab = b - a;
                const float t = ab.LengthSq() > 1e-6f ? std::clamp((cap - a).Dot(ab) / ab.LengthSq(), 0.0f, 1.0f) : 0.0f;
                cop = a + ab * t;
            }
            cop.SetZ(0.0f);
            v += (com - cop) * (omega * omega * dt);
            com += v * dt;
            if (swing && (swingLeft -= dt) <= 0.0f)
            {
                feet[swing->mFoot].mPosition = JPH::RVec3(swing->mLanding.GetX(), swing->mLanding.GetY(), 0.0);
                feet[swing->mFoot].mSwinging = false;
                swing.reset();
            }
            if (!plan.active())
                break;
            const JPH::Vec3 capNow = com + v / omega;
            const auto st = plan.step(dt, feet, JPH::RVec3(com.GetX(), com.GetY(), 90.0f),
                JPH::RVec3(capNow.GetX(), capNow.GetY(), 0.0f), std::hypot(v.GetX(), v.GetY()));
            if (st)
            {
                ++r.mSteps;
                swing = st;
                swingLeft = st->mSwingTime;
                feet[st->mFoot].mSwinging = true;
            }
        }
        const JPH::Vec3 a(feet[0].mPosition), b(feet[1].mPosition), ab = b - a;
        const JPH::Vec3 cap = com + v / omega;
        const float t = ab.LengthSq() > 1e-6f ? std::clamp((cap - a).Dot(ab) / ab.LengthSq(), 0.0f, 1.0f) : 0.0f;
        r.mApart = ab.Length();
        r.mCaptureOff = (cap - (a + ab * t)).Length();
        r.mGaveUp = plan.gaveUp();
        return r;
    }

    TEST(RagdollCoreStaggerPlan, theGuardAt1028EndsWithFeetApartAndCaught)
    {
        StaggerSettings s = givingUp();
        s.mChainLead = 1.0f;
        s.mChainRecover = 0.9f;
        s.mMaximumReach = 55.0f;
        const ReplayResult now = replay1028(s);
        std::printf("STAGGER_REPLAY_1028 now: steps=%d apart=%.1f capture_off=%.1f gave_up=%s\n", now.mSteps, now.mApart,
            now.mCaptureOff, now.mGaveUp ? now.mGaveUp : "-");
        EXPECT_GE(now.mApart, s.mFootClearance - 1e-3f);
        EXPECT_LE(now.mCaptureOff, s.mCaptureMargin + 2.0f);
        EXPECT_EQ(now.mGaveUp, nullptr);
        // Today's rules (every round 2 switch at 0) for the record.
        StaggerSettings was = s;
        was.mStanceHalfWidth = 0.0f;
        was.mFootClearance = 0.0f;
        was.mChainLead = 0.0f;
        was.mRecoverySteps = 0;
        was.mMovingGiveUp = false;
        const ReplayResult before = replay1028(was);
        std::printf("STAGGER_REPLAY_1028 was: steps=%d apart=%.1f capture_off=%.1f gave_up=%s\n", before.mSteps,
            before.mApart, before.mCaptureOff, before.mGaveUp ? before.mGaveUp : "-");
    }

    // E: the 0:09.6 guard of the 12:19 play (log 12:19:12.584): running,
    // asked ~195 u/s, the plan spent at speed 224 with the capture point
    // 114 u past the feet - it gave up ("spent") and fell. Judged against its
    // own travel, the push has died: caught, no give-up, back to the gait.
    struct RunnerEnd
    {
        bool mActive = true;
        bool mOutside = true;
        const char* mGaveUp = nullptr;
        int mSteps = 0;
    };
    RunnerEnd runner0096(const StaggerSettings& s, JPH::Vec3 extra, bool judge, JPH::Vec3 carried = JPH::Vec3::sZero())
    {
        const JPH::Vec3 left(-10233.1f, -71580.6f, 163.2f), right(-10247.5f, -71587.4f, 171.0f);
        const JPH::Vec3 com = JPH::Vec3(-10208.3f, -71604.7f, 230.6f) + carried;
        const JPH::Vec3 run = JPH::Vec3(64.5f, -46.3f, 0.0f).Normalized(); // the log's capture point direction
        const JPH::Vec3 v = run * 224.0f + extra;
        const JPH::Vec3 cap = com + v * 0.354f; // the log's time constant (79.4 u at 224 u/s)
        StaggerStart blow = start(ReactionTier::Stagger, 90.0f, run);
        blow.mFacing = run;
        blow.mAgility = 0.0f; // spent after two steps
        StaggerPlan plan;
        EXPECT_TRUE(plan.begin(blow, s));
        plan.holdGiveUp(true);
        RunnerEnd r;
        std::array<StaggerFoot, 2> feet{ StaggerFoot{ JPH::RVec3(left) }, StaggerFoot{ JPH::RVec3(right) } };
        for (int i = 0; i < 300 && plan.active(); ++i)
        {
            if (judge)
                plan.ownTravel(run * 195.0f);
            const auto st = plan.step(1.0f / 60.0f, feet, JPH::RVec3(com), JPH::RVec3(cap.GetX(), cap.GetY(), 0.0f), v.Length());
            if (st)
            {
                ++r.mSteps;
                // The foot swings and comes back down where it was (the body
                // keeps the same relation to its feet: the worst case).
                for (int k = 0; k < 15; ++k)
                {
                    feet[st->mFoot].mSwinging = true;
                    plan.step(1.0f / 60.0f, feet, JPH::RVec3(com), JPH::RVec3(cap.GetX(), cap.GetY(), 0.0f), v.Length());
                }
                feet[st->mFoot].mSwinging = false;
            }
        }
        r.mActive = plan.active();
        r.mOutside = plan.captureOutside();
        r.mGaveUp = plan.gaveUp();
        return r;
    }

    TEST(RagdollCoreStaggerPlan, aRunningGuardWhosePushDiedIsCaught)
    {
        StaggerSettings s = givingUp();
        s.mMovingGiveUp = true; // the 12:19 play's settings
        // Judged on the whole velocity (as played): it gives up and falls.
        const RunnerEnd played = runner0096(s, JPH::Vec3::sZero(), false);
        EXPECT_FALSE(played.mActive);
        ASSERT_NE(played.mGaveUp, nullptr);
        EXPECT_STREQ(played.mGaveUp, "spent");
        // Against its own travel: caught after a step, no give-up.
        const RunnerEnd judged = runner0096(s, JPH::Vec3::sZero(), true);
        EXPECT_FALSE(judged.mActive);
        EXPECT_FALSE(judged.mOutside);
        EXPECT_EQ(judged.mGaveUp, nullptr);
        EXPECT_LE(judged.mSteps, 1);
        // Off (0): as played.
        StaggerSettings off = s;
        off.mJudgeOwnTravel = false;
        EXPECT_NE(runner0096(off, JPH::Vec3::sZero(), true).mGaveUp, nullptr);
    }

    // E: a running body really knocked off its line still steps, and gives
    // up (moving give-up on) when the disturbance alone is out of reach.
    TEST(RagdollCoreStaggerPlan, aRunnerKnockedOffItsLineStillStepsAndMayGiveUp)
    {
        StaggerSettings s = givingUp();
        s.mMovingGiveUp = true;
        const JPH::Vec3 run = JPH::Vec3(64.5f, -46.3f, 0.0f).Normalized();
        const JPH::Vec3 sideways(-run.GetY(), run.GetX(), 0.0f);
        // Knocked sideways at 250 u/s and already carried 30 u off its line.
        const RunnerEnd knocked = runner0096(s, sideways * 250.0f, true, sideways * 30.0f);
        EXPECT_GE(knocked.mSteps, 2);
        EXPECT_TRUE(knocked.mOutside);
        EXPECT_NE(knocked.mGaveUp, nullptr);
    }
}

namespace
{
    using namespace RagdollCore;

    // Round 4 B4: the debt adds each blow's share; past the line it raises
    // one tier and pays the line off.
    TEST(RagdollCorePoiseDebt, aLineRaisesOneTierAndIsPaidOff)
    {
        PoiseDebtSettings s;
        s.mLine = 1.0f;
        auto r = mergePoiseDebt(0.0f, 0.6f, false, true, false, s);
        EXPECT_EQ(r.mAction, PoiseDebtAction::None);
        EXPECT_NEAR(r.mDebt, 0.6f, 1e-5f);
        r = mergePoiseDebt(r.mDebt, 0.6f, false, true, false, s);
        EXPECT_EQ(r.mAction, PoiseDebtAction::Stagger);
        EXPECT_NEAR(r.mDebt, 0.2f, 1e-5f);
        EXPECT_EQ(mergePoiseDebt(0.5f, 0.6f, true, true, false, s).mAction, PoiseDebtAction::AddStep);
        EXPECT_EQ(mergePoiseDebt(0.5f, 0.6f, true, false, true, s).mAction, PoiseDebtAction::Down);
        // At the limit with steps still to take: the debt waits.
        r = mergePoiseDebt(0.5f, 0.6f, true, false, false, s);
        EXPECT_EQ(r.mAction, PoiseDebtAction::None);
        EXPECT_NEAR(r.mDebt, 1.1f, 1e-5f);
        s.mLine = 0.0f; // off
        EXPECT_EQ(mergePoiseDebt(5.0f, 5.0f, true, false, true, s).mAction, PoiseDebtAction::None);
        EXPECT_EQ(mergePoiseDebt(0.0f, NAN, true, true, false, PoiseDebtSettings{ 1.0f, 0.5f }).mDebt, 0.0f);
    }

    TEST(RagdollCorePoiseDebt, decaysOnlyOnceSettled)
    {
        PoiseDebtSettings s{ 1.0f, 0.5f };
        EXPECT_EQ(decayPoiseDebt(0.8f, 1.0f, false, s), 0.8f);
        EXPECT_NEAR(decayPoiseDebt(0.8f, 1.0f, true, s), 0.3f, 1e-5f);
        EXPECT_EQ(decayPoiseDebt(0.2f, 1.0f, true, s), 0.0f);
    }

    // No restart: a merged blow keeps the steps, the way and the clock; raise()
    // turns a flinch's step into a chained stagger, adds a step, or gives up.
    TEST(RagdollCorePoiseDebt, aMergedBlowDoesNotRestartThePlan)
    {
        StaggerSettings s;
        s.mEnabled = true;
        s.mChain = true;
        s.mNoRestart = true;
        StaggerPlan plan;
        ASSERT_TRUE(plan.begin(start(ReactionTier::Flinch, 30.0f), s));
        EXPECT_EQ(plan.stepsLeft(), 1);
        EXPECT_FALSE(plan.chained());
        const JPH::Vec3 way = plan.direction();
        EXPECT_TRUE(plan.begin(start(ReactionTier::Stagger, 80.0f, JPH::Vec3(1, 0, 0)), s));
        EXPECT_EQ(plan.stepsLeft(), 1);
        EXPECT_TRUE(plan.direction().IsClose(way));
        EXPECT_FALSE(plan.chained());
        ASSERT_TRUE(plan.raise(PoiseDebtAction::Stagger, start(ReactionTier::Stagger, 80.0f), s));
        EXPECT_TRUE(plan.chained());
        EXPECT_GE(plan.stepsLeft(), 2);
        const int left = plan.stepsLeft();
        ASSERT_TRUE(plan.raise(PoiseDebtAction::AddStep, start(ReactionTier::Stagger, 80.0f), s));
        EXPECT_EQ(plan.stepsLeft(), left + 1);
        ASSERT_TRUE(plan.raise(PoiseDebtAction::Down, start(ReactionTier::Stagger, 80.0f), s));
        EXPECT_EQ(plan.stepsLeft(), 0);
        const std::array<StaggerFoot, 2> feet{};
        plan.step(1.0f / 60.0f, feet, JPH::RVec3::sZero(), JPH::RVec3::sZero(), 0.0f);
        EXPECT_FALSE(plan.active());
        ASSERT_NE(plan.gaveUp(), nullptr);
        EXPECT_STREQ(plan.gaveUp(), "debt");
    }

    // RXN2_HOLD_CAPSULE (guard-movement fix, cause 2; 11-25 review: a plan
    // every ~3 s per guard, full 1.1 rad arm spreads).
    TEST(StaggerHoldTest, ParsesAndUnsetIsOff)
    {
        EXPECT_FALSE(parseStaggerHold(nullptr).mOn);
        EXPECT_FALSE(parseStaggerHold("0,1.5,35,1").mOn);
        const StaggerHoldSettings on = parseStaggerHold("1,1.5,35,1");
        EXPECT_TRUE(on.mOn);
        EXPECT_FLOAT_EQ(on.mGap, 1.5f);
        EXPECT_FLOAT_EQ(on.mFlinchDv, 35.0f);
        EXPECT_TRUE(on.mArmsByDv);
        const StaggerHoldSettings bare = parseStaggerHold("1");
        EXPECT_TRUE(bare.mOn);
        EXPECT_EQ(bare.mGap, 0.0f);
        EXPECT_EQ(bare.mFlinchDv, 0.0f);
        EXPECT_FALSE(bare.mArmsByDv);
    }

    TEST(StaggerHoldTest, ABlowInsideTheGapGoesToTheDebt)
    {
        const StaggerHoldSettings hold = parseStaggerHold("1,1.5,35,1");
        const PoiseDebtSettings poise{ 1.0f, 0.5f };
        float debt = 0.0f;
        // Outside the gap: a plan as before, the debt untouched.
        EXPECT_EQ(staggerGapAction(2.0f, debt, 0.5f, hold, poise), StaggerGapAction::Start);
        EXPECT_EQ(debt, 0.0f);
        // Inside: absorbed until the debt passes its line, then a stagger.
        EXPECT_EQ(staggerGapAction(0.5f, debt, 0.6f, hold, poise), StaggerGapAction::Absorb);
        EXPECT_FLOAT_EQ(debt, 0.6f);
        EXPECT_EQ(staggerGapAction(0.8f, debt, 0.6f, hold, poise), StaggerGapAction::StartRaised);
        EXPECT_NEAR(debt, 0.2f, 1e-5f);
        // No debt line (POISE_DEBT off): inside the gap it is only absorbed.
        float none = 0.0f;
        EXPECT_EQ(staggerGapAction(0.1f, none, 5.0f, hold, PoiseDebtSettings{}), StaggerGapAction::Absorb);
        // The switch off: always as before.
        float off = 0.0f;
        EXPECT_EQ(staggerGapAction(0.1f, off, 5.0f, StaggerHoldSettings{}, poise), StaggerGapAction::Start);
        EXPECT_EQ(off, 0.0f);
    }

    TEST(StaggerHoldTest, TheArmSpreadRampsWithTheBlow)
    {
        EXPECT_FLOAT_EQ(staggerArmScale(35.0f, 35.0f, 70.0f), 0.0f);
        EXPECT_FLOAT_EQ(staggerArmScale(52.5f, 35.0f, 70.0f), 0.5f);
        EXPECT_FLOAT_EQ(staggerArmScale(70.0f, 35.0f, 70.0f), 1.0f);
        EXPECT_FLOAT_EQ(staggerArmScale(200.0f, 35.0f, 70.0f), 1.0f);
        EXPECT_FLOAT_EQ(staggerArmScale(10.0f, 35.0f, 70.0f), 0.0f);
        EXPECT_FLOAT_EQ(staggerArmScale(50.0f, 70.0f, 70.0f), 1.0f); // empty range: as before
    }
}
