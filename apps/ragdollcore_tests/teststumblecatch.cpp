#include <ragdollcore/stumblecatch.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <string>
#include <utility>

namespace
{
    using namespace RagdollCore;

    StumbleCatchSettings on()
    {
        StumbleCatchSettings s;
        s.mEnabled = true;
        s.mStartDips = true; // the dips are tested here; off by default (soft losses below)
        s.mHandAlone = true; // the lone hand is tested here; off by default (aHandComesWithTheKnee)
        s.mKneeUnderHips = false; // the behind-foot rule is tested here; see theKneeIsTheLegUnderTheHips
        s.mNoCatchHigh = 0.0f; // no speed band here; see noCatchInTheMissBand
        return s;
    }

    // A body off balance along `direction`, moving that way at `speed`.
    StumbleCatchInput leaning(float lean, JPH::Vec3 direction = JPH::Vec3::sAxisY(), float speed = 0.0f)
    {
        StumbleCatchInput in;
        in.mLean = lean;
        in.mFallDirection = direction;
        in.mVelocity = direction * speed;
        in.mCenterOfMass = JPH::Vec3(0, 0, 90);
        return in;
    }
    // A hard loss of balance: fast along the fall, the whole way down.
    StumbleCatchInput hard(float lean, JPH::Vec3 direction = JPH::Vec3::sAxisY())
    {
        return leaning(lean, direction, 130.0f);
    }

    struct CatchRun
    {
        std::string mOutcome;
        float mTime = 0.0f;
        float mDeepest = 0.0f;
        bool mSawHold = false, mSawPush = false;
    };
    // Steps a catch to its end; the support touches from `touchAt` seconds
    // (< 0: never).
    CatchRun run(StumbleCatch& katch, float touchAt, float limit = 6.0f)
    {
        CatchRun r;
        const float dt = 1.0f / 60.0f;
        for (float t = 0.0f; t < limit; t += dt)
        {
            const auto out = katch.step(dt, touchAt >= 0.0f && t >= touchAt);
            r.mTime = t + dt;
            r.mDeepest = std::max(r.mDeepest, out.mDepth);
            r.mSawHold = r.mSawHold || out.mPhase == StumblePhase::Hold;
            r.mSawPush = r.mSawPush || out.mPhase == StumblePhase::PushUp;
            if (out.mEnded)
            {
                r.mOutcome = out.mOutcome ? out.mOutcome : "?";
                break;
            }
        }
        return r;
    }

    // R3 trial 12: a lone hand could not reach the ground; by default it
    // comes with the knee.
    TEST(RagdollCoreStumbleCatch, aHandComesWithTheKnee)
    {
        StumbleCatchSettings s;
        s.mEnabled = true;
        EXPECT_FALSE(s.mHandAlone);
        const auto c = judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisX(), 130.0f), s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::KneeAndHand);
        EXPECT_TRUE(c->hand() && c->knee());
    }

    // catch-misses.md: no catch starts in the band where knees do not land.
    TEST(RagdollCoreStumbleCatch, noCatchInTheMissBand)
    {
        EXPECT_FLOAT_EQ(StumbleCatchSettings{}.mNoCatchLow, 60.0f);
        EXPECT_FLOAT_EQ(StumbleCatchSettings{}.mNoCatchHigh, 105.0f);
        auto s = on();
        s.mNoCatchLow = 60.0f;
        s.mNoCatchHigh = 105.0f;
        EXPECT_TRUE(judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), 30.0f), s).has_value());
        EXPECT_FALSE(judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), 80.0f), s).has_value());
        EXPECT_TRUE(judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), 130.0f), s).has_value());
        auto gaveUp = leaning(0.55f, JPH::Vec3::sAxisY(), 80.0f);
        gaveUp.mStaggerGaveUp = true; // a lost balance still catches
        EXPECT_TRUE(judgeStumbleCatch(gaveUp, s).has_value());
        s.mNoCatchHigh = 0.0f;
        EXPECT_TRUE(judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), 80.0f), s).has_value());
    }

    // R3: at speed the knee goes down on the leg under the hips.
    TEST(RagdollCoreStumbleCatch, theKneeIsTheLegUnderTheHips)
    {
        StumbleCatchSettings s;
        s.mEnabled = true;
        s.mNoCatchHigh = 0.0f; // 90 u/s is in the default band
        EXPECT_TRUE(s.mKneeUnderHips);
        // Running along +y at 90 u/s: the left foot planted under the hips,
        // the right one trailing 35 u behind.
        auto in = leaning(0.55f, JPH::Vec3::sAxisY(), 90.0f);
        in.mCenterOfMass = JPH::Vec3(0, 0, 90);
        in.mLeftFoot = JPH::Vec3(-8, 5, 0);
        in.mRightFoot = JPH::Vec3(8, -35, 0);
        auto c = judgeStumbleCatch(in, s);
        ASSERT_TRUE(c.has_value());
        ASSERT_TRUE(c->knee());
        EXPECT_EQ(c->mKneeSide, 0); // the left, under the hips - not the trailing right
        s.mKneeUnderHips = false;
        c = judgeStumbleCatch(in, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mKneeSide, 1); // the old rule: the foot behind
    }

    TEST(RagdollCoreStumbleCatch, offByDefault)
    {
        EXPECT_FALSE(StumbleCatchSettings{}.mEnabled);
        EXPECT_FALSE(judgeStumbleCatch(leaning(0.7f), StumbleCatchSettings{}).has_value());
    }

    TEST(RagdollCoreStumbleCatch, catchesBetweenTheStepAndTheFall)
    {
        const auto s = on();
        // A lean steps can hold: no catch.
        EXPECT_FALSE(judgeStumbleCatch(leaning(0.2f), s).has_value());
        // Past the catch lean with no step to take it: a catch.
        const auto c = judgeStumbleCatch(leaning(0.6f), s);
        ASSERT_TRUE(c.has_value());
        EXPECT_STREQ(c->mCause, "lean");
        // ... but a step in the air or still planned takes it.
        auto stepping = leaning(0.6f);
        stepping.mStepCanCatch = true;
        EXPECT_FALSE(judgeStumbleCatch(stepping, s).has_value());
        // Too far gone: the fall goes on.
        EXPECT_FALSE(judgeStumbleCatch(leaning(1.2f), s).has_value());
        auto toppled = leaning(0.6f);
        toppled.mTorsoUpDot = 0.45f;
        EXPECT_FALSE(judgeStumbleCatch(toppled, s).has_value());
        // Exhausted, or not on its feet: no catch.
        auto spent = leaning(0.6f);
        spent.mFatigue = 0.0f;
        EXPECT_FALSE(judgeStumbleCatch(spent, s).has_value());
        auto down = leaning(0.6f);
        down.mOnGround = false;
        EXPECT_FALSE(judgeStumbleCatch(down, s).has_value());
        // The capture point far out with the weight over the feet (a body
        // walking on fast, trial 2): no catch; with the weight out: one.
        auto walking = leaning(0.1f);
        walking.mCaptureOutside = 55.0f;
        EXPECT_FALSE(judgeStumbleCatch(walking, s).has_value());
        walking.mLean = 0.25f;
        const auto captured = judgeStumbleCatch(walking, s);
        ASSERT_TRUE(captured.has_value());
        EXPECT_STREQ(captured->mCause, "capture");
        // No blow behind it (an attack's own lunge): no catch; a stagger's
        // give-up is one.
        auto lunge = leaning(0.6f);
        lunge.mAfterHit = false;
        EXPECT_FALSE(judgeStumbleCatch(lunge, s).has_value());
        lunge.mStaggerGaveUp = true;
        EXPECT_TRUE(judgeStumbleCatch(lunge, s).has_value());
    }

    // Video 11-24 2:33: a guard tipped 60-70 degrees and was hauled back in
    // under half a second. Past ~41 degrees it now catches instead.
    TEST(RagdollCoreStumbleCatch, aTorsoTippedPastTheCatchLineCatches)
    {
        const auto s = on();
        auto tipped = leaning(0.1f);
        tipped.mTorsoUpDot = 0.7f;
        const auto c = judgeStumbleCatch(tipped, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_STREQ(c->mCause, "tilt");
        tipped.mTorsoUpDot = 0.8f;
        EXPECT_FALSE(judgeStumbleCatch(tipped, s).has_value());
        // Near the topple line it reads as severe: knee and hand, all the way.
        tipped.mTorsoUpDot = 0.52f;
        const auto severe = judgeStumbleCatch(tipped, s);
        ASSERT_TRUE(severe.has_value());
        EXPECT_EQ(severe->mSupport, StumbleSupport::KneeAndHand);
        EXPECT_TRUE(severe->mNeedsContact);
    }

    TEST(RagdollCoreStumbleCatch, aStaggerThatGaveUpCatchesInsteadOfFalling)
    {
        const auto s = on();
        auto gaveUp = leaning(0.62f);
        gaveUp.mStaggerGaveUp = true;
        gaveUp.mStepCanCatch = true; // irrelevant once given up
        const auto c = judgeStumbleCatch(gaveUp, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_STREQ(c->mCause, "gave_up");
        EXPECT_FLOAT_EQ(c->mDepthScale, 1.0f); // a lost balance goes all the way down
        // ... unless it is too far gone.
        gaveUp.mLean = 1.3f;
        EXPECT_FALSE(judgeStumbleCatch(gaveUp, s).has_value());
    }

    TEST(RagdollCoreStumbleCatch, theSupportFollowsTheFallsDirection)
    {
        const auto s = on();
        const JPH::Vec3 forward = JPH::Vec3::sAxisY(), right = JPH::Vec3::sAxisX();
        // Forward: the knee of the foot behind (a lunge).
        auto in = leaning(0.55f, forward);
        in.mLeftFoot = JPH::Vec3(-8, 10, 0);
        in.mRightFoot = JPH::Vec3(8, -10, 0);
        auto c = judgeStumbleCatch(in, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Knee);
        EXPECT_EQ(c->mKneeSide, 1); // the right foot is behind
        EXPECT_GT(c->mKneePoint.GetX(), 0.0f); // on its own (right) side
        // Sideways to the right: the right hand, out to the right.
        c = judgeStumbleCatch(leaning(0.55f, right), s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Hand);
        EXPECT_EQ(c->mHandSide, 1);
        EXPECT_GT(c->mHandPoint.GetX(), 30.0f);
        c = judgeStumbleCatch(leaning(0.55f, -right), s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mHandSide, 0);
        EXPECT_LT(c->mHandPoint.GetX(), -30.0f);
        // Backward: a hand behind, the free (left) one.
        auto backward = leaning(0.55f, -forward);
        backward.mWeaponDrawn = true;
        c = judgeStumbleCatch(backward, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Hand);
        EXPECT_EQ(c->mHandSide, 0);
        EXPECT_LT(c->mHandPoint.GetY(), -15.0f);
        EXPECT_LT(c->mHandPoint.GetX(), 0.0f);
        // Far off balance: both.
        c = judgeStumbleCatch(leaning(0.8f, forward), s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::KneeAndHand);
        // The facing turns it: facing +X, a fall along +X is forward.
        auto turned = leaning(0.55f, right);
        turned.mFacing = right;
        c = judgeStumbleCatch(turned, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Knee);
    }

    TEST(RagdollCoreStumbleCatch, aSkilledFighterKeepsTheWeaponHandUp)
    {
        const auto s = on();
        auto in = leaning(0.55f, JPH::Vec3::sAxisX()); // falling to the weapon's (right) side
        in.mWeaponDrawn = true;
        in.mWeaponControl = 0.8f;
        auto c = judgeStumbleCatch(in, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Knee);
        EXPECT_EQ(c->mKneeSide, 1);
        in.mWeaponControl = 0.3f; // a clumsy one puts it down
        c = judgeStumbleCatch(in, s);
        ASSERT_TRUE(c.has_value());
        EXPECT_EQ(c->mSupport, StumbleSupport::Hand);
    }

    TEST(RagdollCoreStumbleCatch, timingByFatigueAgilityAndControl)
    {
        const auto s = on();
        auto fresh = hard(0.55f);
        fresh.mAgility = 80.0f;
        fresh.mWeaponControl = 0.8f;
        auto tired = fresh;
        tired.mFatigue = 0.2f;
        auto clumsy = fresh;
        clumsy.mAgility = 20.0f;
        clumsy.mWeaponControl = 0.1f;
        const auto f = judgeStumbleCatch(fresh, s), t = judgeStumbleCatch(tired, s), c = judgeStumbleCatch(clumsy, s);
        ASSERT_TRUE(f && t && c);
        EXPECT_GT(t->mHold, f->mHold + 0.3f); // a tired body stays down longer
        EXPECT_GT(t->mPushUp, f->mPushUp);
        EXPECT_GT(c->mPushUp, f->mPushUp + 0.15f); // a slow one rises slower
        EXPECT_GT(c->mHold, f->mHold); // weapon control is back up sooner
        // The whole catch of a fresh, agile fighter is about a second.
        EXPECT_LT(f->mDown + f->mHold + f->mPushUp, 1.2f);
        EXPECT_GT(f->mDown + f->mHold + f->mPushUp, 0.6f);
        // A tired, clumsy, hurt one stays down well over two seconds.
        auto worst = clumsy;
        worst.mFatigue = 0.1f;
        worst.mHealth = 0.2f;
        const auto w = judgeStumbleCatch(worst, s);
        ASSERT_TRUE(w);
        EXPECT_GT(w->mDown + w->mHold + w->mPushUp, 2.0f);
    }

    // A soft loss of balance dips; a hard one goes fully down and must land.
    TEST(RagdollCoreStumbleCatch, depthFollowsHowHardTheBalanceWent)
    {
        const auto s = on();
        const auto soft = judgeStumbleCatch(leaning(0.47f), s);
        const auto fast = judgeStumbleCatch(hard(0.47f), s);
        const auto far = judgeStumbleCatch(leaning(0.75f), s);
        ASSERT_TRUE(soft && fast && far);
        EXPECT_LT(soft->mDepthScale, s.mContactDepth);
        EXPECT_FALSE(soft->mNeedsContact);
        EXPECT_FLOAT_EQ(fast->mDepthScale, 1.0f);
        EXPECT_TRUE(fast->mNeedsContact);
        EXPECT_FLOAT_EQ(far->mDepthScale, 1.0f); // a catch that must touch goes all the way (trial 4)
        // By default a soft loss starts no catch (trial 4: the dips were bobs).
        StumbleCatchSettings plain = s;
        plain.mStartDips = false;
        EXPECT_FALSE(judgeStumbleCatch(leaning(0.47f), plain).has_value());
        EXPECT_TRUE(judgeStumbleCatch(hard(0.47f), plain).has_value());
        EXPECT_FALSE(StumbleCatchSettings{}.mStartDips);
        // A dip ends on its clock with no contact: outcome dip, not fell.
        StumbleCatch dip;
        dip.begin(*soft, s);
        const CatchRun r = run(dip, -1.0f);
        EXPECT_EQ(r.mOutcome, "dip");
        EXPECT_LT(r.mDeepest, s.mContactDepth);
        EXPECT_LT(r.mTime, soft->mDown + soft->mHold + soft->mPushUp + 0.1f);
    }

    TEST(RagdollCoreStumbleCatch, downEndsOnContactAndAMissRisesAgain)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        ASSERT_TRUE(c->mNeedsContact);
        // The knee lands at 0.25 s: hold, push up, up.
        StumbleCatch landed;
        landed.begin(*c, s);
        CatchRun r = run(landed, 0.25f);
        EXPECT_EQ(r.mOutcome, "up");
        EXPECT_TRUE(r.mSawHold && r.mSawPush);
        EXPECT_NEAR(r.mTime, 0.25f + c->mHold + c->mPushUp, 0.1f);
        // Never lands: the drop overshoots, then it rises again - a missed
        // catch never decides a fall (trial 2, 11-24: three missed hands
        // became three falls of bodies 35 deg from upright).
        StumbleCatch missed;
        missed.begin(*c, s);
        r = run(missed, -1.0f);
        EXPECT_EQ(r.mOutcome, "missed");
        EXPECT_FALSE(r.mSawHold);
        EXPECT_TRUE(r.mSawPush);
        EXPECT_GT(r.mDeepest, 1.0f);
        EXPECT_NEAR(r.mTime,
            std::min(c->mDown + s.mDepthWait, std::max(c->mDown * s.mDownTimeout, s.mMinimumDownTimeout)) + c->mPushUp,
            0.05f);
    }

    // Trial 6 (11-24 04:44) read again: the pelvis lagged the drop 0.25 s,
    // the overshoot grew to 1.4 x meanwhile and the root then drove the
    // pelvis to 12 u against the probed 44 u knee drop. The drop goes past
    // its depth only while the pelvis keeps up, and with the ground probed
    // only a little; a lagging pelvis is waited for.
    TEST(RagdollCoreStumbleCatch, theDropWaitsForALaggingPelvis)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        ASSERT_TRUE(c->knee());
        const float dt = 1.0f / 60.0f;
        // The pelvis has not moved: the drop stays at its depth, no miss
        // before the hard timeout.
        StumbleCatch lagging;
        lagging.begin(*c, s, 44.0f);
        StumbleCatchOutput out;
        float t = 0.0f;
        for (; t < 0.7f; t += dt)
        {
            out = lagging.step(dt, false, 0.0f);
            EXPECT_LE(out.mDrop, 44.0f * c->mDepthScale + 1e-3f);
        }
        EXPECT_EQ(out.mPhase, StumblePhase::Down);
        // It follows late (trial 6's curve): the knee lands, hold, up.
        float pelvis = 0.0f;
        for (; t < 6.0f && !out.mEnded; t += dt)
        {
            pelvis = std::min(out.mDrop, pelvis + 150.0f * dt);
            out = lagging.step(dt, pelvis >= 0.95f * 44.0f * c->mDepthScale, pelvis);
            EXPECT_LE(out.mDrop, 44.0f * s.mProbedOvershoot + 1e-3f);
        }
        ASSERT_TRUE(out.mEnded);
        EXPECT_STREQ(out.mOutcome, "up");
        // Probed and following, nothing touches: at most a little past the
        // ground, then it waits mDepthWait at depth and rises (missed).
        StumbleCatch nothing;
        nothing.begin(*c, s, 44.0f);
        float deepest = 0.0f;
        out = {};
        for (t = 0.0f; t < 6.0f && !out.mEnded; t += dt)
        {
            out = nothing.step(dt, false, out.mDrop);
            deepest = std::max(deepest, out.mDrop);
        }
        ASSERT_TRUE(out.mEnded);
        EXPECT_STREQ(out.mOutcome, "missed");
        EXPECT_LE(deepest, 44.0f * c->mDepthScale * s.mProbedOvershoot + 1e-3f);
        // A pelvis that never follows: missed at the hard timeout.
        StumbleCatch stuck;
        stuck.begin(*c, s, 44.0f);
        out = {};
        for (t = 0.0f; t < 6.0f && out.mPhase != StumblePhase::PushUp; t += dt)
            out = stuck.step(dt, false, 0.0f);
        EXPECT_NEAR(t, std::max(c->mDown * s.mDownTimeout, s.mMinimumDownTimeout), 2.0f * dt);
    }

    // The drop aims at the probed ground (stairs, slopes), within bounds.
    TEST(RagdollCoreStumbleCatch, theDropAimsAtTheGround)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        StumbleCatch katch;
        katch.begin(*c, s, 20.0f); // a step up ahead: less far
        EXPECT_FLOAT_EQ(katch.dropFull(), 20.0f);
        katch.begin(*c, s, 50.0f); // a step down
        EXPECT_FLOAT_EQ(katch.dropFull(), 50.0f);
        katch.begin(*c, s, 500.0f); // a ledge: bounded
        EXPECT_FLOAT_EQ(katch.dropFull(), 1.8f * s.mKneeDrop);
        // A hand goes a little deeper (it reaches mostly by bending).
        const auto h = judgeStumbleCatch(hard(0.55f, JPH::Vec3::sAxisX()), s);
        ASSERT_TRUE(h.has_value());
        ASSERT_FALSE(h->knee());
        StumbleCatch hand;
        hand.begin(*h, s, 50.0f);
        EXPECT_FLOAT_EQ(hand.dropFull(), 2.0f * s.mHandDrop);
        hand.begin(*h, s, 500.0f);
        EXPECT_FLOAT_EQ(hand.dropFull(), 2.0f * s.mHandDrop);
        katch.begin(*c, s);
        EXPECT_FLOAT_EQ(katch.dropFull(), s.mKneeDrop);
        StumbleCatchOutput out;
        for (int i = 0; i < 60 && out.mPhase != StumblePhase::Hold; ++i)
            out = katch.step(1.0f / 60.0f, i > 12);
        ASSERT_EQ(out.mPhase, StumblePhase::Hold);
        EXPECT_LE(out.mDrop, s.mKneeDrop + 1e-3f);
        EXPECT_GT(out.mDrop, 0.6f * s.mKneeDrop);
    }

    // Lead's review: the knee and hand go where the body will be; tested at
    // a stand, a walk-run and a sprint.
    TEST(RagdollCoreStumbleCatch, theSupportsLeadATravellingBody)
    {
        const auto s = on();
        for (const float speed : { 0.0f, 120.0f, 250.0f })
        {
            SCOPED_TRACE(speed);
            const auto c = judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), speed), s);
            ASSERT_TRUE(c.has_value());
            // The centre of mass when the support gets down (going on at its
            // speed through the drop).
            const float comThen = std::min(speed * c->mDown, s.mMaxLead); // capped (trial 7)
            // The knee lands at most a little ahead of it, never behind.
            EXPECT_GE(c->mKneePoint.GetY() - comThen, 0.0f);
            EXPECT_LT(c->mKneePoint.GetY() - comThen, 12.0f);
            EXPECT_NEAR(c->mLead.GetY(), comThen, 1e-3f);
            StumbleCatch katch;
            katch.begin(*c, s);
            EXPECT_TRUE(katch.step(1.0f / 60.0f, false).mBodyLeads);
        }
        // Off: the supports stay at the start.
        auto still = s;
        still.mLead = 0.0f;
        const auto c = judgeStumbleCatch(leaning(0.55f, JPH::Vec3::sAxisY(), 250.0f), still);
        ASSERT_TRUE(c.has_value());
        EXPECT_FLOAT_EQ(c->mLead.Length(), 0.0f);
    }

    // The supporting arm bears load: stiff at the touch, the elbow gives.
    TEST(RagdollCoreStumbleCatch, theSupportingArmTakesTheLoad)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f, JPH::Vec3::sAxisX()), s);
        ASSERT_TRUE(c.has_value());
        ASSERT_TRUE(c->hand());
        StumbleCatch katch;
        katch.begin(*c, s);
        const float dt = 1.0f / 60.0f;
        StumbleCatchOutput out = katch.step(dt, false);
        EXPECT_FLOAT_EQ(out.mArmStiffness, 1.0f);
        EXPECT_FLOAT_EQ(out.mElbowBend, 0.0f);
        out = katch.step(dt, true); // touch
        EXPECT_NEAR(out.mArmStiffness, s.mArmImpact, 1e-4f);
        float bend = 0.0f;
        for (int i = 0; i < 12; ++i) // 0.2 s: past the absorb window
        {
            out = katch.step(dt, true);
            EXPECT_GE(out.mElbowBend, bend - 1e-5f);
            bend = out.mElbowBend;
        }
        EXPECT_NEAR(out.mArmStiffness, 1.0f, 1e-4f);
        EXPECT_NEAR(out.mElbowBend, s.mElbowGive, 1e-3f);
        EXPECT_TRUE(out.mHandReach);
        // Straight again during the push up's first part.
        while (out.mPhase != StumblePhase::PushUp && !out.mEnded)
            out = katch.step(dt, true);
        for (int i = 0; i < 60 && out.mHandReach; ++i)
            out = katch.step(dt, true);
        EXPECT_LT(out.mElbowBend, 0.05f);
    }

    TEST(RagdollCoreStumbleCatch, aLightBlowHoldsItDownAHeavyOneFells)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        StumbleCatch plain, struck, broken;
        plain.begin(*c, s);
        struck.begin(*c, s);
        broken.begin(*c, s);
        for (int i = 0; i < 5; ++i) // touch, into the hold
        {
            plain.step(1.0f / 60.0f, true);
            struck.step(1.0f / 60.0f, true);
            broken.step(1.0f / 60.0f, true);
        }
        EXPECT_FALSE(struck.blow(0.5f * s.mBreakDv));
        EXPECT_TRUE(broken.blow(s.mBreakDv));
        const CatchRun p = run(plain, 0.0f), t = run(struck, 0.0f), b = run(broken, 0.0f);
        EXPECT_EQ(p.mOutcome, "up");
        EXPECT_EQ(t.mOutcome, "up");
        EXPECT_NEAR(t.mTime - p.mTime, 0.5f * s.mBlowHold, 0.04f);
        EXPECT_EQ(b.mOutcome, "fell");
        EXPECT_LT(b.mTime, 0.05f);
    }

    TEST(RagdollCoreStumbleCatch, phasesGoDownHoldAndPushUp)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        StumbleCatch katch;
        EXPECT_FALSE(katch.active());
        katch.begin(*c, s);
        const float dt = 1.0f / 60.0f;
        float t = 0.0f;
        bool ended = false, kneeDuringHold = false, pushMonotone = true;
        float lastDepthInPush = 2.0f;
        while (t < 5.0f && !ended)
        {
            const auto out = katch.step(dt, t + 2.0f * dt >= c->mDown);
            t += dt;
            if (out.mPhase == StumblePhase::Hold)
            {
                kneeDuringHold = kneeDuringHold || out.mKneeDown;
                EXPECT_NEAR(out.mDrop, s.mKneeDrop, 2.5f); // landing a frame late overshoots a little
                EXPECT_LT(out.mToppleUpDot, s.mToppleUpDot); // the topple line is lowered: never more falls
            }
            if (out.mPhase == StumblePhase::PushUp)
            {
                pushMonotone = pushMonotone && out.mDepth <= lastDepthInPush + 1e-5f;
                lastDepthInPush = out.mDepth;
                EXPECT_FALSE(out.mKneeDown);
            }
            ended = out.mEnded;
        }
        EXPECT_TRUE(ended && kneeDuringHold && pushMonotone);
        EXPECT_FALSE(katch.active());
        // Ended: the root's line is back.
        EXPECT_FLOAT_EQ(katch.step(dt, false).mToppleUpDot, s.mToppleUpDot);
    }

    // Quality bar (user 11-24): never righted faster than a person could
    // right themselves. The root's hold yields with the drop and comes back
    // only along the push up.
    TEST(RagdollCoreStumbleCatch, theRootYieldsAndComesBackOnlyWithThePushUp)
    {
        const auto s = on();
        const auto c = judgeStumbleCatch(hard(0.55f), s);
        ASSERT_TRUE(c.has_value());
        StumbleCatch katch;
        katch.begin(*c, s);
        const float dt = 1.0f / 60.0f;
        float weakest = 1.0f, last = 1.0f, fastestRise = 0.0f;
        for (int i = 0; i < 600; ++i)
        {
            const auto out = katch.step(dt, (i + 2) * dt >= c->mDown);
            if (out.mEnded)
                break;
            weakest = std::min(weakest, out.mRootStrength);
            if (out.mPhase != StumblePhase::PushUp)
                EXPECT_LE(out.mRootStrength, last + 1e-5f); // no recovery before the push up
            fastestRise = std::max(fastestRise, (out.mRootStrength - last) / dt);
            last = out.mRootStrength;
            // The head stays up, the trunk leans into the fall with the depth.
            EXPECT_GE(out.mHeadUp, 0.0f);
            EXPECT_NEAR(out.mTrunkLean, s.mTrunkLean * out.mDepth, 1e-4f);
        }
        EXPECT_NEAR(weakest, s.mRootYield, 1e-3f);
        // The rise is the push up's smoothstep: at most 1.5 x (1 - yield) / push-up time.
        EXPECT_LE(fastestRise, 1.5f * (1.0f - s.mRootYield) / c->mPushUp + 0.05f);
    }

    // Never the same twice, but reproducible.
    TEST(RagdollCoreStumbleCatch, theSeedVariesTheCatchDeterministically)
    {
        const auto s = on();
        auto in = leaning(0.55f, -JPH::Vec3::sAxisY()); // straight back, no weapon: either hand
        float shortest = 10.0f, longest = 0.0f;
        int left = 0, right = 0;
        for (std::uint32_t seed = 1; seed <= 40; ++seed)
        {
            in.mSeed = seed;
            const auto a = judgeStumbleCatch(in, s), b = judgeStumbleCatch(in, s);
            ASSERT_TRUE(a && b);
            EXPECT_FLOAT_EQ(a->mHold, b->mHold);
            EXPECT_EQ(a->mHandSide, b->mHandSide);
            const float total = a->mDown + a->mHold + a->mPushUp;
            shortest = std::min(shortest, total);
            longest = std::max(longest, total);
            (a->mHandSide == 0 ? left : right)++;
            EXPECT_GT(a->mReach, 1.0f - s.mVariation - 1e-4f);
            EXPECT_LT(a->mReach, 1.0f + s.mVariation + 1e-4f);
        }
        EXPECT_GT(longest - shortest, 0.1f);
        EXPECT_GT(left, 5);
        EXPECT_GT(right, 5);
        // No variation: every seed the same.
        auto still = s;
        still.mVariation = 0.0f;
        in.mSeed = 3;
        const auto x = judgeStumbleCatch(in, still);
        in.mSeed = 4;
        const auto y = judgeStumbleCatch(in, still);
        ASSERT_TRUE(x && y);
        EXPECT_FLOAT_EQ(x->mHold, y->mHold);
    }

    TEST(RagdollCoreStumbleCatch, leanMeasure)
    {
        // 45 u outside the feet's segment at a height of 90: 0.5.
        EXPECT_NEAR(stumbleLean(JPH::Vec3(0, 45, 90), JPH::Vec3(-8, 0, 0), JPH::Vec3(8, 0, 0)), 0.5f, 1e-5f);
        EXPECT_NEAR(stumbleLean(JPH::Vec3(0, 0, 90), JPH::Vec3(-8, 0, 0), JPH::Vec3(8, 0, 0)), 0.0f, 1e-5f);
        EXPECT_FLOAT_EQ(stumbleLean(JPH::Vec3(0, 0, 0), JPH::Vec3(-8, 0, 0), JPH::Vec3(8, 0, 0)), 0.0f);
        EXPECT_NEAR(stumbleOutside(JPH::Vec3(20, 0, 0), JPH::Vec3(-8, 0, 0), JPH::Vec3(8, 0, 0)), 12.0f, 1e-5f);
    }
}

#include <ragdollcore/rootstrength.hpp>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    // The ratio of the capped root's strength to the uncapped one's while
    // the torso goes from `from` degrees toward `to` at `rate` deg/s, then
    // stays; the smallest seen and the last.
    std::pair<float, float> rightingRatio(float from, float to, float rate, bool recovering = false)
    {
        RootStrengthSettings off;
        RootStrengthSettings on = off;
        on.mRighting = { 80.0f, 20.0f, 0.3f };
        RootStrengthState a, b;
        const float dt = 1.0f / 60.0f;
        float tilt = from, smallest = 1.0f, last = 1.0f;
        for (int i = 0; i < 90; ++i)
        {
            RootStrengthInput in;
            in.mRecoveryOwns = recovering;
            in.mTilt.mKnown = true;
            in.mTilt.mHit = true;
            in.mTilt.mTorsoUpDot = std::cos(tilt * 3.14159265f / 180.0f);
            const auto ra = updateRootStrength(in, off, a, dt);
            const auto rb = updateRootStrength(in, on, b, dt);
            if (ra.mStrength > 1e-4f)
            {
                last = rb.mStrength / ra.mStrength;
                smallest = std::min(smallest, last);
            }
            tilt = std::max(to, tilt - rate * dt);
        }
        return { smallest, last };
    }

    // Quality bar (user 11-24): a body tipped 60+ degrees was hauled back
    // upright in under half a second (video 2:33). Righted faster than a
    // person could, the root yields.
    TEST(RagdollCoreRighting, aFastRightingYieldsTheRoot)
    {
        const auto [fastSmallest, fastLast] = rightingRatio(65.0f, 25.0f, 200.0f);
        EXPECT_LT(fastSmallest, 0.5f); // 80 / 200 = 0.4
        EXPECT_GE(fastSmallest, 0.3f - 1e-3f); // the floor
        EXPECT_GT(fastLast, 0.95f); // still at 25 degrees: back within the second
        // At a person's pace, or near upright, or getting up: no yield.
        EXPECT_GT(rightingRatio(65.0f, 25.0f, 40.0f).first, 0.999f);
        EXPECT_GT(rightingRatio(18.0f, 2.0f, 200.0f).first, 0.999f);
        EXPECT_GT(rightingRatio(65.0f, 25.0f, 200.0f, true).first, 0.999f);
        // Off by default.
        EXPECT_FLOAT_EQ(RootStrengthSettings{}.mRighting[0], 0.0f);
    }
}
