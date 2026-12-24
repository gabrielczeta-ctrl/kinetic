#include <ragdollcore/capsulefollow.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    CapsuleFollowInput standing()
    {
        CapsuleFollowInput in;
        in.mCapsule = JPH::RVec3(0.0, 0.0, 0.0);
        in.mCom = JPH::RVec3(0.0, 4.0, 50.0);
        in.mFeet = { JPH::RVec3(-10.0, 0.0, 2.0), JPH::RVec3(10.0, 0.0, 2.0) };
        in.mContact = { true, true };
        in.mDt = 1.0f / 60.0f;
        in.mMoving = true;
        return in;
    }

    TEST(RagdollCoreCapsuleFollow, atRestTheCapsuleWaitsThenClosesOnlyTheExcess)
    {
        auto in = standing();
        in.mMoving = false;
        CapsuleFollowSettings s;
        s.mComWeight = 1.0f;
        s.mRestDeadband = 4.0f;
        // The centre of mass 4 u ahead: no move.
        EXPECT_NEAR(followCapsule(in, s).mPlaced.GetY(), 0.0, 1e-6);
        // 10 u ahead: to 4 u behind it.
        in.mCom = JPH::RVec3(0.0, 10.0, 50.0);
        EXPECT_NEAR(followCapsule(in, s).mPlaced.GetY(), 5.0, 1e-4); // the 300 u/s cap: 5 u a step
        s.mFollowCap = 0.0f;
        EXPECT_NEAR(followCapsule(in, s).mPlaced.GetY(), 6.0, 1e-4);
    }

    TEST(RagdollCoreCapsuleFollow, bothFeetDownTheCapsuleGoesMostOfTheWayFromTheirMiddleToTheCentreOfMass)
    {
        CapsuleFollowSettings s;
        s.mComWeight = 0.75f;
        const auto r = followCapsule(standing(), s);
        EXPECT_TRUE(r.mSupported);
        EXPECT_NEAR(r.mSupport.GetX(), 0.0, 1e-6);
        EXPECT_NEAR(r.mTarget.GetX(), 0.0, 1e-6);
        EXPECT_NEAR(r.mTarget.GetY(), 3.0, 1e-5);
        EXPECT_NEAR(r.mPlaced.GetY(), 3.0, 1e-5);
        EXPECT_NEAR(r.mGap, 1.0f, 1e-5f);
        EXPECT_FALSE(r.mCapped);
        // The capsule keeps its own height (the movement solver's ground).
        EXPECT_EQ(r.mPlaced.GetZ(), 0.0);
    }

    TEST(RagdollCoreCapsuleFollow, aBodyStandingAsItsClipStandsLeavesTheCapsule)
    {
        // The clip stands the same point 3 u ahead of the capsule, as the body does.
        auto in = standing();
        in.mClipOffset = JPH::Vec3(0.0f, 3.0f, 0.0f);
        CapsuleFollowSettings s;
        s.mComWeight = 0.75f;
        const auto r = followCapsule(in, s);
        EXPECT_NEAR(r.mPlaced.GetX(), 0.0, 1e-5);
        EXPECT_NEAR(r.mPlaced.GetY(), 0.0, 1e-5);
    }

    TEST(RagdollCoreCapsuleFollow, oneFootDownItIsTheSupport)
    {
        auto in = standing();
        in.mContact = { false, true };
        CapsuleFollowSettings s;
        s.mComWeight = 0.0f;
        s.mFollowCap = 0.0f;
        const auto r = followCapsule(in, s);
        EXPECT_NEAR(r.mPlaced.GetX(), 10.0, 1e-5);
    }

    TEST(RagdollCoreCapsuleFollow, noFootDownTheCapsuleGoesUnderTheCentreOfMass)
    {
        auto in = standing();
        in.mContact = { false, false };
        CapsuleFollowSettings s;
        s.mComWeight = 0.0f;
        const auto r = followCapsule(in, s);
        EXPECT_FALSE(r.mSupported);
        EXPECT_NEAR(r.mPlaced.GetY(), 4.0, 1e-5);
        EXPECT_NEAR(r.mGap, 0.0f, 1e-5f);
    }

    TEST(RagdollCoreCapsuleFollow, aBodyLeaningOutStaysWithinReachOfItsFeet)
    {
        auto in = standing();
        in.mCom = JPH::RVec3(0.0, 80.0, 40.0);
        in.mCapsule = JPH::RVec3(0.0, 20.0, 0.0);
        CapsuleFollowSettings s;
        s.mComWeight = 1.0f;
        s.mSupportReach = 30.0f;
        s.mFollowCap = 0.0f;
        const auto r = followCapsule(in, s);
        EXPECT_NEAR(r.mPlaced.GetY(), 30.0, 1e-4);
    }

    TEST(RagdollCoreCapsuleFollow, aFarTargetIsReachedAtTheBodysSpeedPlusTheCap)
    {
        auto in = standing();
        in.mCapsule = JPH::RVec3(0.0, -60.0, 0.0);
        in.mBodySpeed = 120.0f;
        in.mDt = 0.1f;
        CapsuleFollowSettings s;
        s.mFollowCap = 300.0f;
        const auto r = followCapsule(in, s);
        EXPECT_TRUE(r.mCapped);
        EXPECT_NEAR(r.mPlaced.GetY(), -60.0 + 42.0, 1e-4);
    }

    TEST(RagdollCoreCapsuleFollow, smoothingClosesOnlyAShareOfTheGap)
    {
        auto in = standing();
        in.mCom = JPH::RVec3(0.0, 0.0, 50.0);
        in.mCapsule = JPH::RVec3(0.0, -10.0, 0.0);
        CapsuleFollowSettings s;
        s.mSmoothing = 4.0f * in.mDt;
        const auto r = followCapsule(in, s);
        EXPECT_NEAR(r.mPlaced.GetY(), -7.5, 1e-4);
    }

    TEST(RagdollCoreCapsuleFollow, aNonFiniteInputLeavesTheCapsule)
    {
        auto in = standing();
        in.mCom = JPH::RVec3(std::nan(""), 0.0, 0.0);
        const auto r = followCapsule(in, CapsuleFollowSettings{});
        EXPECT_EQ(r.mPlaced.GetY(), 0.0);
    }

    TEST(RagdollCoreCapsuleFollow, theRootLeadsThePelvisByTheDesiredVelocity)
    {
        const JPH::RVec3 pelvis(0.0, 0.0, 40.0);
        // Moving at the asked 120 u/s: one step ahead by 2 u.
        const JPH::RVec3 a = leadRootTarget(pelvis, pelvis, JPH::Vec3(0.0f, 120.0f, 0.0f), 8.0f, 1.0f / 60.0f);
        EXPECT_NEAR(a.GetY(), 2.0, 1e-5);
        EXPECT_EQ(a.GetZ(), 40.0);
        // A body that does not keep up: at most the lead ahead of it.
        JPH::RVec3 lead = pelvis;
        for (int i = 0; i < 60; ++i)
            lead = leadRootTarget(lead, pelvis, JPH::Vec3(0.0f, 120.0f, 0.0f), 8.0f, 1.0f / 60.0f);
        EXPECT_NEAR(lead.GetY(), 8.0, 1e-4);
    }

    TEST(RagdollCoreCapsuleFollow, standingStillTheLeadStaysAndIsDraggedByAPushedBody)
    {
        const JPH::RVec3 start(0.0, 0.0, 40.0);
        const JPH::RVec3 held = leadRootTarget(start, JPH::RVec3(3.0, 0.0, 40.0), JPH::Vec3::sZero(), 8.0f, 0.02f);
        EXPECT_NEAR(held.GetX(), 0.0, 1e-6);
        // Pushed 20 u: the lead is drawn after the body, never back to the start.
        const JPH::RVec3 dragged = leadRootTarget(start, JPH::RVec3(20.0, 0.0, 40.0), JPH::Vec3::sZero(), 8.0f, 0.02f);
        EXPECT_NEAR(dragged.GetX(), 12.0, 1e-4);
    }

    // Stage 7: the player's copy - a shorter leash, a faster catch-up, a
    // smaller deadband, a longer root lead; the NPCs' defaults unchanged.
    TEST(RagdollCoreCapsuleFollow, thePlayersSettings)
    {
        const CapsuleFollowSettings d;
        const CapsuleFollowSettings p = capsuleFollowPlayerDefaults();
        EXPECT_FLOAT_EQ(p.mComWeight, d.mComWeight);
        EXPECT_FLOAT_EQ(p.mSupportReach, 45.0f);
        EXPECT_FLOAT_EQ(p.mFollowCap, 650.0f);
        EXPECT_FLOAT_EQ(p.mRootLead, 16.0f);
        EXPECT_FLOAT_EQ(p.mRestDeadband, 2.0f);
        EXPECT_FLOAT_EQ(d.mSupportReach, 60.0f);
        EXPECT_FLOAT_EQ(d.mFollowCap, 300.0f);
        // A body leaning out 60 u keeps the player's capsule within 45 u of its feet.
        CapsuleFollowInput in = standing();
        in.mCom = JPH::RVec3(0.0, 80.0, 50.0);
        in.mDt = 1.0f;
        const CapsuleFollowResult r = followCapsule(in, p);
        EXPECT_NEAR(r.mTarget.GetY(), 45.0, 1e-3);
    }

    TEST(RagdollCoreCapsuleFollow, noLeadPutsTheRootOnThePelvis)
    {
        const JPH::RVec3 pelvis(5.0, 5.0, 40.0);
        const JPH::RVec3 t = leadRootTarget(JPH::RVec3::sZero(), pelvis, JPH::Vec3(100.0f, 0.0f, 0.0f), 0.0f, 0.02f);
        EXPECT_NEAR(t.GetX(), 5.0, 1e-5);
        EXPECT_NEAR(t.GetY(), 5.0, 1e-5);
    }

    TEST(RagdollCoreCapsuleFollow, velocityFeedForwardEliminatesHighSpeedSmoothingLag)
    {
        CapsuleFollowSettings s = capsuleFollowPlayerDefaults();
        s.mSmoothing = 0.095f;
        const float dt = 1.0f / 60.0f;
        for (const float speed : { 450.0f, 600.0f, 1100.0f, 3000.0f, 10000.0f })
        {
            JPH::RVec3 capsule(0.0, 0.0, 0.0);
            JPH::RVec3 com(0.0, 0.0, 50.0);
            float maxGap = 0.0f;
            for (int step = 0; step < 60; ++step)
            {
                com += JPH::RVec3(0.0, speed * dt, 0.0);
                CapsuleFollowInput in;
                in.mCapsule = capsule;
                in.mCom = com;
                in.mFeet = { com + JPH::RVec3(-10.0, 0.0, -48.0), com + JPH::RVec3(10.0, 0.0, -48.0) };
                in.mContact = { true, true };
                in.mBodyVelocity = JPH::Vec3(0.0f, speed, 0.0f);
                in.mBodySpeed = speed;
                in.mMoving = true;
                in.mDt = dt;
                const CapsuleFollowResult r = followCapsule(in, s);
                capsule = r.mPlaced;
                maxGap = std::max(maxGap, r.mGap);
            }
            EXPECT_LT(maxGap, 1.0f) << "speed=" << speed;
        }
    }
}
