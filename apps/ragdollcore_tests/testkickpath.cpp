#include <ragdollcore/kickpath.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    // A 64 u leg standing a little bent, a foe's middle 70 u ahead at hip
    // height (past the leg's reach), the landing 12 u ahead of the hip.
    KickPathInput teep()
    {
        KickPathInput in;
        in.mChamber = 0.3f;
        in.mStrike = 0.16f;
        in.mRecover = 0.45f;
        in.mLegLength = 64.0f;
        in.mStart = { -4.0f, 1.0f, -61.0f };
        in.mAim = { 70.0f, -3.0f, 4.0f };
        in.mLanding = { 12.0f, 1.0f, -61.0f };
        return in;
    }

    float distance(const KickPoint& a, const KickPoint& b)
    {
        return std::sqrt((a.mForward - b.mForward) * (a.mForward - b.mForward)
            + (a.mSide - b.mSide) * (a.mSide - b.mSide) + (a.mUp - b.mUp) * (a.mUp - b.mUp));
    }

    float length(const KickPoint& p)
    {
        return distance(p, {});
    }

    // The knee's height over the hip for a leg of two equal bones bent the
    // sample's way.
    float kneeUp(const KickPathSample& s, float leg)
    {
        const float half = 0.5f * length(s.mFoot);
        const float out = std::sqrt(std::max(0.0f, 0.25f * leg * leg - half * half));
        return 0.5f * s.mFoot.mUp + s.mKneeUp * out;
    }

    TEST(RagdollCoreKickPath, theFootNeverAsksForMoreThanTheLeg)
    {
        KickPathInput in = teep();
        const float total = kickPathDuration(in);
        EXPECT_FLOAT_EQ(total, 0.91f);
        for (float t = -0.1f; t <= total + 0.1f; t += 1.0f / 240.0f)
        {
            const KickPathSample s = kickPath(in, t);
            EXPECT_LE(length(s.mFoot), in.mLegLength + 1e-3f) << "t=" << t;
            EXPECT_NEAR(std::hypot(s.mKneeForward, s.mKneeUp), 1.0f, 1e-4f) << "t=" << t;
            EXPECT_GE(s.mWeight, 0.0f);
            EXPECT_LE(s.mWeight, 1.0f);
        }
        // The strike stops short of a locked knee. An aim past the reach
        // keeps its line out and comes up (a far target is kicked higher,
        // not short); one further out than the leg is long comes in, level.
        const float span = in.mShape.mReach * in.mLegLength;
        const KickPoint strike = kickPathStrikePoint(in);
        EXPECT_NEAR(length(strike), span, 1e-3f);
        if (std::hypot(in.mAim.mForward, in.mAim.mSide) < span)
        {
            EXPECT_FLOAT_EQ(strike.mForward, in.mAim.mForward);
            EXPECT_FLOAT_EQ(strike.mSide, in.mAim.mSide);
            EXPECT_GT(strike.mUp, in.mAim.mUp);
            EXPECT_LE(strike.mUp, 0.0f);
        }
        KickPathInput far = in;
        far.mAim = { 0.9f * span, 0.0f, -0.6f * span };
        EXPECT_FLOAT_EQ(kickPathStrikePoint(far).mForward, 0.9f * span);
        EXPECT_NEAR(length(kickPathStrikePoint(far)), span, 1e-3f);
        far.mAim = { 2.0f * span, 0.0f, -0.5f * span };
        EXPECT_NEAR(kickPathStrikePoint(far).mForward, span, 1e-3f);
        EXPECT_FLOAT_EQ(kickPathStrikePoint(far).mUp, 0.0f);
        // An aim inside the reach is struck where it is.
        in.mAim = { 40.0f, 0.0f, -5.0f };
        EXPECT_FLOAT_EQ(kickPathStrikePoint(in).mForward, 40.0f);
        // Points given out of reach (a start under a stretched leg, a far
        // landing) are drawn in, never passed on.
        in.mStart = { 0.0f, 0.0f, -80.0f };
        in.mLanding = { 60.0f, 0.0f, -70.0f };
        for (float t = 0.0f; t <= total + 0.1f; t += 1.0f / 240.0f)
            EXPECT_LE(length(kickPath(in, t).mFoot), in.mLegLength + 1e-3f) << "t=" << t;
        // Nonsense in, something finite out.
        in.mLegLength = std::nanf("");
        in.mAim.mForward = std::nanf("");
        in.mChamber = std::nanf("");
        const KickPathSample odd = kickPath(in, std::nanf(""));
        EXPECT_TRUE(std::isfinite(odd.mFoot.mForward) && std::isfinite(odd.mFoot.mUp) && std::isfinite(odd.mLean));
    }

    TEST(RagdollCoreKickPath, theChamberLoadsTheStandingFootThenRaisesTheKnee)
    {
        const KickPathInput in = teep();
        const KickPathSample start = kickPath(in, 0.0f);
        EXPECT_EQ(start.mPhase, KickPhase::Chamber);
        EXPECT_FLOAT_EQ(start.mFoot.mForward, in.mStart.mForward);
        EXPECT_FLOAT_EQ(start.mFoot.mUp, in.mStart.mUp);
        EXPECT_FLOAT_EQ(start.mWeight, 1.0f);
        EXPECT_FLOAT_EQ(start.mOverStance, 0.0f);
        EXPECT_FLOAT_EQ(start.mLean, 0.0f);
        // The weight goes over first: the foot is still down while it moves.
        const KickPathSample loading = kickPath(in, in.mShape.mLoad * in.mChamber);
        EXPECT_NEAR(loading.mFoot.mUp, in.mStart.mUp, 1e-3f);
        EXPECT_GT(loading.mOverStance, 0.5f);
        // Then the knee comes up, to hip height at the chamber's end, and the
        // foot only rises on the way.
        const KickPathSample chambered = kickPath(in, in.mChamber - 1e-4f);
        EXPECT_GT(kneeUp(chambered, in.mLegLength), kneeUp(start, in.mLegLength) + 0.35f * in.mLegLength);
        EXPECT_GT(kneeUp(chambered, in.mLegLength), -0.08f * in.mLegLength);
        EXPECT_GT(chambered.mKneeUp, 0.3f);
        EXPECT_NEAR(chambered.mOverStance, 1.0f, 1e-3f);
        // The pelvis sits back, a little.
        EXPECT_LT(chambered.mLean, 0.0f);
        EXPECT_GE(chambered.mLean, -0.09f);
        float before = start.mFoot.mUp;
        for (float t = 0.0f; t < in.mChamber; t += 1.0f / 240.0f)
        {
            const KickPathSample s = kickPath(in, t);
            EXPECT_GE(s.mFoot.mUp, before - 1e-4f) << "t=" << t;
            before = s.mFoot.mUp;
        }
    }

    TEST(RagdollCoreKickPath, theStrikeClosesOnTheAimAndNeverBacksOff)
    {
        const KickPathInput in = teep();
        const KickPoint strike = kickPathStrikePoint(in);
        const float from = in.mChamber, to = in.mChamber + in.mStrike;
        float gap = distance(kickPath(in, from).mFoot, strike);
        EXPECT_GT(gap, 0.4f * in.mLegLength);
        float lean = kickPath(in, from).mLean;
        for (float t = from; t < to; t += 1.0f / 480.0f)
        {
            const KickPathSample s = kickPath(in, t);
            EXPECT_EQ(s.mPhase, KickPhase::Strike);
            const float now = distance(s.mFoot, strike);
            EXPECT_LE(now, gap + 1e-4f) << "t=" << t;
            EXPECT_GE(s.mLean, lean - 1e-5f) << "t=" << t;
            EXPECT_FLOAT_EQ(s.mWeight, 1.0f);
            gap = now;
            lean = s.mLean;
        }
        // It is there by the arrive share and presses for the rest, the pelvis
        // forward into it by a few degrees.
        const KickPathSample there = kickPath(in, from + in.mShape.mArrive * in.mStrike);
        EXPECT_NEAR(distance(there.mFoot, strike), 0.0f, 1e-2f);
        EXPECT_GT(there.mLean, 0.0f);
        EXPECT_LE(there.mLean, 0.1f);
        // The leg held out ahead: the knee bends upward.
        EXPECT_GT(there.mKneeUp, 0.9f);
    }

    TEST(RagdollCoreKickPath, theRecoverEndsOnTheLandingWithTheLegHandedBack)
    {
        const KickPathInput in = teep();
        const float total = kickPathDuration(in);
        const KickPathSample late = kickPath(in, total - 1e-4f);
        EXPECT_EQ(late.mPhase, KickPhase::Recover);
        EXPECT_NEAR(late.mFoot.mForward, in.mLanding.mForward, 1e-2f);
        EXPECT_NEAR(late.mFoot.mSide, in.mLanding.mSide, 1e-2f);
        EXPECT_NEAR(late.mFoot.mUp, in.mLanding.mUp, 1e-2f);
        EXPECT_NEAR(late.mWeight, 0.0f, 1e-3f);
        EXPECT_NEAR(late.mLean, 0.0f, 1e-4f);
        EXPECT_NEAR(late.mOverStance, 0.0f, 1e-3f);
        // The landing is on the ground, under or ahead of the hip.
        EXPECT_GE(late.mFoot.mForward, 0.0f);
        EXPECT_LE(late.mFoot.mUp, -0.9f * in.mLegLength);
        const KickPathSample done = kickPath(in, total + 1.0f);
        EXPECT_EQ(done.mPhase, KickPhase::Done);
        EXPECT_FLOAT_EQ(done.mFoot.mForward, in.mLanding.mForward);
        EXPECT_FLOAT_EQ(done.mWeight, 0.0f);
        // Drawn back first: the foot is under the knee again, off the ground,
        // before it is set down; the leg is the kick's until then.
        const KickPathSample drawn
            = kickPath(in, in.mChamber + in.mStrike + in.mShape.mReturn * in.mRecover);
        EXPECT_LT(drawn.mFoot.mForward, 0.3f * in.mLegLength);
        EXPECT_GT(drawn.mFoot.mUp, in.mLanding.mUp + 0.2f * in.mLegLength);
        EXPECT_FLOAT_EQ(drawn.mWeight, 1.0f);
    }

    TEST(RagdollCoreKickPath, thePathHasNoJumpsAtTheJoinsOrAnywhere)
    {
        const KickPathInput in = teep();
        const float total = kickPathDuration(in);
        const float dt = 1.0f / 600.0f;
        // The foot's fastest leg of the path is the strike: about a leg's
        // length in the arrive time, x1.5 at a smoothstep's middle.
        const float fastest = 1.6f * in.mLegLength / (in.mShape.mArrive * in.mStrike);
        KickPathSample before = kickPath(in, 0.0f);
        for (float t = dt; t <= total + 0.05f; t += dt)
        {
            const KickPathSample s = kickPath(in, t);
            EXPECT_LE(distance(s.mFoot, before.mFoot), fastest * dt * 1.05f) << "t=" << t;
            EXPECT_LE(std::abs(s.mLean - before.mLean), 0.02f) << "t=" << t;
            EXPECT_LE(std::abs(s.mOverStance - before.mOverStance), 0.05f) << "t=" << t;
            EXPECT_LE(std::abs(s.mWeight - before.mWeight), 0.05f) << "t=" << t;
            EXPECT_LE(std::hypot(s.mKneeForward - before.mKneeForward, s.mKneeUp - before.mKneeUp), 0.1f)
                << "t=" << t;
            before = s;
        }
        // Exactly at the joins: either side is the same point.
        for (const float join : { in.mChamber, in.mChamber + in.mStrike, total })
        {
            const KickPathSample a = kickPath(in, join - 1e-5f);
            const KickPathSample b = kickPath(in, join + 1e-5f);
            EXPECT_LE(distance(a.mFoot, b.mFoot), 0.05f) << "join=" << join;
            EXPECT_NEAR(a.mLean, b.mLean, 1e-3f) << "join=" << join;
            EXPECT_NEAR(a.mOverStance, b.mOverStance, 1e-3f) << "join=" << join;
            EXPECT_NEAR(a.mWeight, b.mWeight, 1e-3f) << "join=" << join;
        }
    }

    TEST(RagdollCoreKickPath, aKickFindsOnlyAnUnsteadyVictimOffBalance)
    {
        KickVictimBalance victim;
        EXPECT_FALSE(kickFindsOffBalance(victim));
        // A guard's shuffle step does not count, a stride at a run does.
        victim.mStepping = true;
        victim.mSpeed = 60.0f;
        EXPECT_FALSE(kickFindsOffBalance(victim));
        victim.mSpeed = sKickStrideSpeed;
        EXPECT_TRUE(kickFindsOffBalance(victim));
        // Running with both feet down for the moment: steady.
        victim.mStepping = false;
        EXPECT_FALSE(kickFindsOffBalance(victim));
        victim = {};
        victim.mStaggered = true;
        EXPECT_TRUE(kickFindsOffBalance(victim));
        victim = {};
        victim.mAirborne = true;
        EXPECT_TRUE(kickFindsOffBalance(victim));
        victim = {};
        victim.mOneLegged = true;
        EXPECT_TRUE(kickFindsOffBalance(victim));
        victim = {};
        victim.mFatigue = 0.5f;
        EXPECT_FALSE(kickFindsOffBalance(victim));
        victim.mFatigue = 0.1f;
        EXPECT_TRUE(kickFindsOffBalance(victim));
        victim.mFatigue = std::nanf("");
        EXPECT_FALSE(kickFindsOffBalance(victim));
    }
}
