#include <ragdollcore/aerialstrike.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    float distance(const KickPoint& a, const KickPoint& b)
    {
        return std::sqrt((a.mForward - b.mForward) * (a.mForward - b.mForward)
            + (a.mSide - b.mSide) * (a.mSide - b.mSide) + (a.mUp - b.mUp) * (a.mUp - b.mUp));
    }

    float length(const KickPoint& p)
    {
        return distance(p, {});
    }

    // High in a jump, a 64 u leg, a master acrobat, a strike under way.
    AerialStrikeInput strike(float side, float plunge, float wind, float cut)
    {
        AerialStrikeInput in;
        in.mAirborne = true;
        in.mAirTime = 0.3f;
        in.mTimeToTouchdown = 0.6f;
        in.mPresence = 1.0f;
        in.mWind = wind;
        in.mCut = cut;
        in.mDirection = { side, plunge };
        in.mSkill = 1.0f;
        in.mLegLength = 64.0f;
        return in;
    }

    TEST(RagdollCoreAerialStrike, nothingOnTheGroundAndNothingAtTheTouchdown)
    {
        AerialStrikeInput in = strike(-1.0f, 0.0f, 1.0f, 0.5f);
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 1.0f);
        // On the ground.
        in.mAirborne = false;
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 0.0f);
        in.mAirborne = true;
        // No strike.
        in.mPresence = 0.0f;
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 0.0f);
        in.mPresence = 1.0f;
        // The take-off: in over the first tenth of a second.
        in.mAirTime = 0.0f;
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 0.0f);
        in.mAirTime = 0.05f;
        EXPECT_GT(aerialStrike(in).mWeight, 0.0f);
        EXPECT_LT(aerialStrike(in).mWeight, 1.0f);
        in.mAirTime = 0.3f;
        // Toward the touchdown: whole at 0.4 s, fading by 0.3 s, gone from
        // 0.25 s (the landing reach's window), never rising on the way.
        float last = 1.0f;
        for (float t = 1.0f; t >= -1e-4f; t -= 1.0f / 240.0f)
        {
            in.mTimeToTouchdown = std::max(0.0f, t);
            const float w = aerialStrike(in).mWeight;
            EXPECT_LE(w, last + 1e-6f) << "t=" << t;
            if (t >= 0.4f)
                EXPECT_FLOAT_EQ(w, 1.0f) << "t=" << t;
            if (t <= 0.25f)
                EXPECT_FLOAT_EQ(w, 0.0f) << "t=" << t;
            last = w;
        }
        in.mTimeToTouchdown = 0.3f;
        EXPECT_GT(aerialStrike(in).mWeight, 0.0f);
        EXPECT_LT(aerialStrike(in).mWeight, 0.5f);
        // No touchdown in sight (no ground found under a long fall): whole.
        in.mTimeToTouchdown = -1.0f;
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 1.0f);
        // A wider window clears earlier.
        in.mTimeToTouchdown = 0.45f;
        in.mFade.mClear = 0.5f;
        EXPECT_FLOAT_EQ(aerialStrike(in).mWeight, 0.0f);
    }

    TEST(RagdollCoreAerialStrike, theLegsStayWithinReach)
    {
        for (const float skill : { 0.0f, 0.5f, 1.0f })
            for (const float side : { -1.0f, -0.7f, 0.0f, 0.4f, 1.0f })
                for (const float plunge : { 0.0f, 0.5f, 1.0f })
                    for (float u = 0.0f; u <= 2.0f + 1e-4f; u += 0.05f)
                    {
                        AerialStrikeInput in = strike(side, plunge, std::min(u, 1.0f), std::max(0.0f, u - 1.0f));
                        in.mSkill = skill;
                        const AerialStrikeSample s = aerialStrike(in);
                        for (const AerialLeg& leg : s.mLegs)
                        {
                            EXPECT_LE(length(leg.mFoot), 0.97f * in.mLegLength + 1e-3f)
                                << "side=" << side << " plunge=" << plunge << " u=" << u;
                            // Never folded onto the hip either, and below it.
                            EXPECT_GE(length(leg.mFoot), 0.4f * in.mLegLength);
                            EXPECT_LT(leg.mFoot.mUp, 0.0f);
                            EXPECT_NEAR(std::hypot(leg.mKneeForward, leg.mKneeUp), 1.0f, 1e-4f);
                            // The knee bends to the front.
                            EXPECT_GT(leg.mKneeForward, 0.0f);
                        }
                    }
    }

    TEST(RagdollCoreAerialStrike, theWindUpCoilsAwayAndTheCutOpensIntoIt)
    {
        for (const float side : { -1.0f, 1.0f })
        {
            const AerialStrikeSample rest = aerialStrike(strike(side, 0.0f, 0.0f, 0.0f));
            const AerialStrikeSample wound = aerialStrike(strike(side, 0.0f, 1.0f, 0.0f));
            const AerialStrikeSample done = aerialStrike(strike(side, 0.0f, 1.0f, 1.0f));
            EXPECT_FLOAT_EQ(rest.mTwist, 0.0f);
            // Away from the cut's travel, then into it.
            EXPECT_LT(wound.mTwist * side, -0.15f);
            EXPECT_GT(done.mTwist * side, 0.2f);
            EXPECT_LT(wound.mPitch, 0.0f);
            EXPECT_GT(done.mPitch, 0.0f);
            // The knees tuck harder in the wind-up: both feet higher.
            for (std::size_t i = 0; i < 2; ++i)
                EXPECT_GT(wound.mLegs[i].mFoot.mUp, rest.mLegs[i].mFoot.mUp + 0.1f * 64.0f);
            // The cut throws the legs against it: both feet move the other
            // way across the body, the trailing leg (on the side the cut
            // comes from) long and out, the driving knee still up.
            const std::size_t trailing = side > 0.0f ? 0 : 1, driving = 1 - trailing;
            for (std::size_t i = 0; i < 2; ++i)
                EXPECT_LT((done.mLegs[i].mFoot.mSide - wound.mLegs[i].mFoot.mSide) * side, -0.15f * 64.0f);
            EXPECT_GT(length(done.mLegs[trailing].mFoot), 0.85f * 64.0f);
            EXPECT_LT(done.mLegs[trailing].mFoot.mForward, 0.0f);
            EXPECT_LT(length(done.mLegs[driving].mFoot), 0.65f * 64.0f);
            EXPECT_GT(done.mLegs[driving].mFoot.mForward, 0.0f);
            // The hips lead the chest into the cut.
            const AerialStrikeSample early = aerialStrike(strike(side, 0.0f, 1.0f, 0.25f));
            EXPECT_GT(early.mTwistLead * side, early.mTwist * side + 0.05f);
            EXPECT_FLOAT_EQ(done.mTwistLead, done.mTwist);
        }
        // Mirrored cuts are mirrored bodies.
        const AerialStrikeSample left = aerialStrike(strike(-1.0f, 0.0f, 1.0f, 0.6f));
        const AerialStrikeSample right = aerialStrike(strike(1.0f, 0.0f, 1.0f, 0.6f));
        EXPECT_FLOAT_EQ(left.mTwist, -right.mTwist);
        EXPECT_FLOAT_EQ(left.mPitch, right.mPitch);
        for (std::size_t i = 0; i < 2; ++i)
        {
            EXPECT_FLOAT_EQ(left.mLegs[i].mFoot.mSide, -right.mLegs[1 - i].mFoot.mSide);
            EXPECT_FLOAT_EQ(left.mLegs[i].mFoot.mForward, right.mLegs[1 - i].mFoot.mForward);
            EXPECT_FLOAT_EQ(left.mLegs[i].mFoot.mUp, right.mLegs[1 - i].mFoot.mUp);
        }
        // A straight blow turns nothing and opens both legs alike.
        const AerialStrikeSample thrust = aerialStrike(strike(0.0f, 0.0f, 1.0f, 1.0f));
        EXPECT_FLOAT_EQ(thrust.mTwist, 0.0f);
        EXPECT_FLOAT_EQ(thrust.mLegs[0].mFoot.mForward, thrust.mLegs[1].mFoot.mForward);
        EXPECT_FLOAT_EQ(thrust.mLegs[0].mFoot.mSide, -thrust.mLegs[1].mFoot.mSide);
        EXPECT_LT(thrust.mLegs[0].mFoot.mForward, 0.0f);
    }

    TEST(RagdollCoreAerialStrike, thePlungeArchesThenFoldsOverTrailingLegs)
    {
        const AerialStrikeSample wound = aerialStrike(strike(0.0f, 1.0f, 1.0f, 0.0f));
        const AerialStrikeSample done = aerialStrike(strike(0.0f, 1.0f, 1.0f, 1.0f));
        const AerialStrikeSample flatWound = aerialStrike(strike(0.0f, 0.0f, 1.0f, 0.0f));
        const AerialStrikeSample flatDone = aerialStrike(strike(0.0f, 0.0f, 1.0f, 1.0f));
        // Arched back further than a cut across, folded forward further.
        EXPECT_LT(wound.mPitch, flatWound.mPitch - 0.15f);
        EXPECT_GT(done.mPitch, flatDone.mPitch + 0.2f);
        EXPECT_LT(wound.mPitch, -0.2f);
        EXPECT_GT(done.mPitch, 0.3f);
        for (std::size_t i = 0; i < 2; ++i)
        {
            // The heels behind the hips in the arch (a cut across tucks the
            // knees in front), the legs long behind the fold.
            EXPECT_LT(wound.mLegs[i].mFoot.mForward, -0.2f * 64.0f);
            EXPECT_GT(flatWound.mLegs[i].mFoot.mForward, 0.2f * 64.0f);
            EXPECT_GT(distance(wound.mLegs[i].mFoot, flatWound.mLegs[i].mFoot), 0.3f * 64.0f);
            EXPECT_LT(done.mLegs[i].mFoot.mForward, -0.2f * 64.0f);
            EXPECT_GT(length(done.mLegs[i].mFoot), 0.85f * 64.0f);
        }
        // A plunge from one side still turns, by half.
        const AerialStrikeSample diagonal = aerialStrike(strike(1.0f, 1.0f, 1.0f, 1.0f));
        const AerialStrikeSample across = aerialStrike(strike(1.0f, 0.0f, 1.0f, 1.0f));
        EXPECT_NEAR(diagonal.mTwist, 0.5f * across.mTwist, 1e-5f);
    }

    TEST(RagdollCoreAerialStrike, theShapeIsOneMotionFromTheWindUpThroughTheCut)
    {
        for (const float side : { -1.0f, 0.0f, 0.7f })
            for (const float plunge : { 0.0f, 1.0f })
            {
                // The cut begins where the wind-up ended, wherever that was.
                for (const float wind : { 0.4f, 1.0f })
                {
                    const AerialStrikeSample a = aerialStrike(strike(side, plunge, wind, 0.0f));
                    const AerialStrikeSample b = aerialStrike(strike(side, plunge, wind, 1e-4f));
                    EXPECT_NEAR(a.mTwist, b.mTwist, 1e-4f);
                    EXPECT_NEAR(a.mTwistLead, b.mTwistLead, 1e-4f);
                    EXPECT_NEAR(a.mPitch, b.mPitch, 1e-4f);
                    for (std::size_t i = 0; i < 2; ++i)
                        EXPECT_LT(distance(a.mLegs[i].mFoot, b.mLegs[i].mFoot), 1e-2f);
                }
                // No jump anywhere along it: at 60 steps a second through a
                // 0.35 s wind-up and a 0.25 s cut, no foot target moves more
                // than an eighth of the leg in a step and the trunk no more
                // than 9 degrees (the hips' snap into the cut is the most).
                AerialStrikeSample last = aerialStrike(strike(side, plunge, 0.0f, 0.0f));
                for (int step = 1; step <= 36; ++step)
                {
                    const float t = static_cast<float>(step) / 60.0f;
                    const AerialStrikeSample s = aerialStrike(
                        strike(side, plunge, std::min(1.0f, t / 0.35f), std::max(0.0f, (t - 0.35f) / 0.25f)));
                    for (std::size_t i = 0; i < 2; ++i)
                        EXPECT_LT(distance(s.mLegs[i].mFoot, last.mLegs[i].mFoot), 0.125f * 64.0f)
                            << "side=" << side << " plunge=" << plunge << " step=" << step;
                    EXPECT_LT(std::abs(s.mTwist - last.mTwist), 0.16f);
                    EXPECT_LT(std::abs(s.mTwistLead - last.mTwistLead), 0.16f);
                    EXPECT_LT(std::abs(s.mPitch - last.mPitch), 0.16f);
                    last = s;
                }
            }
        // The cut's side and its plunge are shares: between two cuts the
        // body is between their shapes.
        const AerialStrikeSample a = aerialStrike(strike(0.5f, 0.5f, 1.0f, 0.5f));
        const AerialStrikeSample b = aerialStrike(strike(0.51f, 0.51f, 1.0f, 0.5f));
        for (std::size_t i = 0; i < 2; ++i)
            EXPECT_LT(distance(a.mLegs[i].mFoot, b.mLegs[i].mFoot), 0.01f * 64.0f);
    }

    TEST(RagdollCoreAerialStrike, theSkillScalesTheShapeButNeverToNothing)
    {
        AerialStrikeInput in = strike(1.0f, 0.0f, 1.0f, 1.0f);
        const AerialStrikeSample master = aerialStrike(in);
        in.mSkill = 0.0f;
        const AerialStrikeSample novice = aerialStrike(in);
        in.mSkill = 0.5f;
        const AerialStrikeSample journeyman = aerialStrike(in);
        EXPECT_FLOAT_EQ(aerialSkillShare(0.0f), 0.5f);
        EXPECT_FLOAT_EQ(aerialSkillShare(1.0f), 1.0f);
        EXPECT_FLOAT_EQ(aerialSkillShare(7.0f), 1.0f);
        EXPECT_FLOAT_EQ(aerialSkillShare(-3.0f), 0.5f);
        EXPECT_NEAR(novice.mTwist, 0.5f * master.mTwist, 1e-5f);
        EXPECT_GT(novice.mTwist, 0.1f);
        EXPECT_GT(journeyman.mTwist, novice.mTwist);
        EXPECT_LT(journeyman.mTwist, master.mTwist);
        EXPECT_GT(novice.mPitch, 0.0f);
        // The weight is the same: the skill is in the shape, not its hold.
        EXPECT_FLOAT_EQ(novice.mWeight, master.mWeight);
        // The novice's legs move too, less: the trailing foot's way from
        // where no strike puts it.
        in.mSkill = 1.0f;
        in.mAmount = 0.0f;
        const AerialStrikeSample none = aerialStrike(in);
        EXPECT_FLOAT_EQ(none.mTwist, 0.0f);
        const float far = distance(master.mLegs[0].mFoot, none.mLegs[0].mFoot);
        const float near = distance(novice.mLegs[0].mFoot, none.mLegs[0].mFoot);
        EXPECT_GT(near, 0.1f * 64.0f);
        EXPECT_NEAR(near, 0.5f * far, 1e-2f);
        // A light strike (a jab) asks for less of it, as a low skill does.
        in.mAmount = 0.5f;
        EXPECT_NEAR(aerialStrike(in).mTwist, 0.5f * master.mTwist, 1e-5f);
    }

    TEST(RagdollCoreAerialStrike, theCutIsReadFromTheWheelsDrag)
    {
        // The wind-up drags one way and the cut travels the other: the
        // forehand (dragged right) cuts to the left.
        EXPECT_FLOAT_EQ(aerialCutFromDrag(1.0f, 0.0f, 0.0f).mSide, -1.0f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(-1.0f, 0.0f, -400.0f).mSide, 1.0f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(-1.0f, 0.0f, -400.0f).mPlunge, 0.0f);
        // The chop (dragged up) comes down: a plunge by the fall.
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 1.0f, 200.0f).mPlunge, 0.0f); // rising
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 1.0f, -60.0f).mPlunge, 0.0f);
        EXPECT_GT(aerialCutFromDrag(0.0f, 1.0f, -160.0f).mPlunge, 0.3f);
        EXPECT_LT(aerialCutFromDrag(0.0f, 1.0f, -160.0f).mPlunge, 0.7f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 1.0f, -260.0f).mPlunge, 1.0f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 1.0f, -900.0f).mSide, 0.0f);
        // A diagonal chop is part of each.
        const AerialCut diagonal = aerialCutFromDrag(0.7071f, 0.7071f, -400.0f);
        EXPECT_NEAR(diagonal.mSide, -0.7071f, 1e-3f);
        EXPECT_NEAR(diagonal.mPlunge, 0.7071f, 1e-3f);
        // The thrust (dragged down) and a rising cut are no plunge.
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, -1.0f, -400.0f).mPlunge, 0.0f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, -1.0f, -400.0f).mSide, 0.0f);
        // No drag: nothing.
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 0.0f, -400.0f).mSide, 0.0f);
        EXPECT_FLOAT_EQ(aerialCutFromDrag(0.0f, 0.0f, -400.0f).mPlunge, 0.0f);
    }

    TEST(RagdollCoreAerialStrike, theHoldComesInWithTheStrikeAndEasesOutAfterIt)
    {
        float presence = 0.0f;
        for (int step = 0; step < 6; ++step)
        {
            const float before = presence;
            presence = stepAerialPresence(presence, true, 1.0f / 60.0f);
            EXPECT_GT(presence, before);
        }
        EXPECT_FLOAT_EQ(presence, 1.0f); // in within a tenth of a second
        presence = stepAerialPresence(presence, false, 1.0f / 60.0f);
        EXPECT_LT(presence, 1.0f);
        EXPECT_GT(presence, 0.9f);
        for (int step = 0; step < 15; ++step)
            presence = stepAerialPresence(presence, false, 1.0f / 60.0f);
        EXPECT_FLOAT_EQ(presence, 0.0f); // out within 0.27 s
        EXPECT_FLOAT_EQ(stepAerialPresence(std::nanf(""), false, 1.0f / 60.0f), 0.0f);
    }

    TEST(RagdollCoreAerialStrike, aChainedStrikeDoesNotJumpTheBody)
    {
        const float dt = 1.0f / 60.0f;
        const AerialCut left{ -1.0f, 0.0f }, right{ 1.0f, 0.0f };
        const auto shape = [](const AerialRoute& route) {
            AerialStrikeInput in = strike(0.0f, 0.0f, route.mWind, route.mCut);
            in.mDirection = route.mDirection;
            return aerialStrike(in);
        };
        // A fresh strike starts at its own place.
        AerialRoute route;
        route.mCut = 0.8f; // left by an earlier strike
        stepAerialRoute(route, AerialStage::Wind, 0.3f, 0.0f, left, true, dt);
        EXPECT_FLOAT_EQ(route.mWind, 0.3f);
        EXPECT_FLOAT_EQ(route.mCut, 0.0f);
        EXPECT_FLOAT_EQ(route.mDirection.mSide, -1.0f);
        // Through the wind-up and the cut.
        for (int step = 0; step < 20; ++step)
            stepAerialRoute(route, AerialStage::Wind, 1.0f, 0.0f, left, false, dt);
        EXPECT_FLOAT_EQ(route.mWind, 1.0f);
        for (int step = 0; step < 15; ++step)
            stepAerialRoute(route, AerialStage::Cut, 1.0f, std::min(1.0f, static_cast<float>(step + 1) / 12.0f), left,
                false, dt);
        EXPECT_FLOAT_EQ(route.mCut, 1.0f);
        EXPECT_FLOAT_EQ(route.mWind, 1.0f); // the wind-up stays through the cut
        // With no strike the route stays (the hold fades the shape out).
        stepAerialRoute(route, AerialStage::None, 0.0f, 0.0f, {}, false, dt);
        EXPECT_FLOAT_EQ(route.mCut, 1.0f);
        EXPECT_FLOAT_EQ(route.mDirection.mSide, -1.0f);
        // The planner's own places jump from the finished cut to the next
        // wind-up, from the other side ...
        const AerialStrikeSample finished = shape(route);
        const AerialStrikeSample next = aerialStrike(strike(1.0f, 0.0f, 0.05f, 0.0f));
        EXPECT_GT(distance(finished.mLegs[1].mFoot, next.mLegs[1].mFoot), 0.5f * 64.0f);
        // ... and the body follows over a quarter of a second or so, no
        // foot target moving a quarter of the leg in a step.
        AerialStrikeSample last = finished;
        for (int step = 0; step < 30; ++step)
        {
            stepAerialRoute(route, AerialStage::Wind, std::min(1.0f, static_cast<float>(step + 1) / 20.0f), 0.0f, right,
                false, dt);
            const AerialStrikeSample s = shape(route);
            for (std::size_t i = 0; i < 2; ++i)
                EXPECT_LT(distance(s.mLegs[i].mFoot, last.mLegs[i].mFoot), 0.25f * 64.0f) << "step=" << step;
            EXPECT_LT(std::abs(s.mTwist - last.mTwist), 0.16f) << "step=" << step;
            last = s;
        }
        EXPECT_FLOAT_EQ(route.mCut, 0.0f);
        EXPECT_FLOAT_EQ(route.mWind, 1.0f);
        EXPECT_FLOAT_EQ(route.mDirection.mSide, 1.0f);
        // A cut snapped from the guard opens from the coil.
        AerialRoute snap;
        stepAerialRoute(snap, AerialStage::Cut, 0.0f, 0.1f, right, true, dt);
        EXPECT_FLOAT_EQ(snap.mWind, 1.0f);
        EXPECT_FLOAT_EQ(snap.mCut, 0.1f);
        // Nothing left of a strike and none now: the route is empty.
        stepAerialRoute(snap, AerialStage::None, 0.0f, 0.0f, {}, true, dt);
        EXPECT_FLOAT_EQ(snap.mWind, 0.0f);
        EXPECT_FLOAT_EQ(snap.mCut, 0.0f);
    }

    // A flying kick high in a jump at a foe's middle 80 u ahead and a little
    // below the hip, from a tucked leg.
    AerialKickInput flyingKick()
    {
        AerialKickInput in;
        in.mLegLength = 64.0f;
        in.mStart = { 17.0f, 4.0f, -36.0f };
        in.mAim = { 80.0f, -2.0f, -12.0f };
        in.mSkill = 1.0f;
        in.mTimeToTouchdown = 0.7f;
        return in;
    }

    TEST(RagdollCoreAerialStrike, theFlyingKickDrivesOneLegOutOverATuckedOne)
    {
        const AerialKickInput in = flyingKick();
        const float total = aerialKickDuration(in);
        EXPECT_FLOAT_EQ(total, 0.52f);
        // From where the foot is.
        const AerialKickSample first = aerialKick(in, 0.0f);
        EXPECT_EQ(first.mPhase, KickPhase::Chamber);
        EXPECT_LT(distance(first.mKick.mFoot, in.mStart), 1e-3f);
        EXPECT_FLOAT_EQ(first.mKickWeight, 1.0f);
        EXPECT_FLOAT_EQ(first.mTuckWeight, 0.0f);
        EXPECT_FLOAT_EQ(first.mPitch, 0.0f);
        // No weight shift in the air: the knee is on its way up at once.
        EXPECT_GT(aerialKick(in, 0.04f).mKick.mFoot.mUp, in.mStart.mUp + 1e-3f);
        // The strike: the leg out along the line to the aim, short of a
        // locked knee, the other heel under the seat, the trunk back.
        const AerialKickSample out = aerialKick(in, in.mChamber + in.mStrike - 1e-3f);
        EXPECT_EQ(out.mPhase, KickPhase::Strike);
        const KickPoint strike = kickPathStrikePoint(aerialKickPathInput(in));
        EXPECT_LT(distance(out.mKick.mFoot, strike), 0.5f);
        EXPECT_NEAR(length(strike), 0.97f * in.mLegLength, 1e-2f);
        EXPECT_GT(strike.mForward, 0.9f * in.mLegLength);
        EXPECT_FLOAT_EQ(out.mKickWeight, 1.0f);
        EXPECT_FLOAT_EQ(out.mTuckWeight, 1.0f);
        EXPECT_LT(length(out.mTuck.mFoot), 0.55f * in.mLegLength);
        EXPECT_LT(out.mTuck.mFoot.mForward, 0.0f);
        EXPECT_LT(out.mPitch, -0.2f);
        EXPECT_GT(out.mPitch, -0.3f);
        // Every step of it: within the leg, the weights in range, the lean
        // back only, no foot target jumping.
        AerialKickSample last = first;
        for (float t = 1.0f / 240.0f; t <= total + 0.1f; t += 1.0f / 240.0f)
        {
            const AerialKickSample s = aerialKick(in, t);
            EXPECT_LE(length(s.mKick.mFoot), in.mLegLength + 1e-3f) << "t=" << t;
            EXPECT_LE(length(s.mTuck.mFoot), in.mLegLength + 1e-3f);
            EXPECT_GE(s.mKickWeight, 0.0f);
            EXPECT_LE(s.mKickWeight, 1.0f);
            EXPECT_GE(s.mTuckWeight, 0.0f);
            EXPECT_LE(s.mTuckWeight, 1.0f);
            EXPECT_LE(s.mPitch, 0.0f);
            EXPECT_LT(distance(s.mKick.mFoot, last.mKick.mFoot), 0.12f * in.mLegLength) << "t=" << t;
            EXPECT_LT(std::abs(s.mPitch - last.mPitch), 0.03f) << "t=" << t;
            last = s;
        }
        // The legs are the jump's again before the kick's time is up, the
        // foot drawn back under the hip.
        const AerialKickSample late = aerialKick(in, total - 1e-3f);
        EXPECT_EQ(late.mPhase, KickPhase::Recover);
        EXPECT_LT(late.mKickWeight, 1e-3f);
        EXPECT_LT(late.mTuckWeight, 1e-3f);
        EXPECT_FLOAT_EQ(late.mPitch, 0.0f);
        EXPECT_LT(length(late.mKick.mFoot), 0.8f * in.mLegLength);
        EXPECT_LT(late.mKick.mFoot.mUp, -0.6f * in.mLegLength);
        const AerialKickSample done = aerialKick(in, total + 0.05f);
        EXPECT_EQ(done.mPhase, KickPhase::Done);
        EXPECT_FLOAT_EQ(done.mKickWeight, 0.0f);
        EXPECT_FLOAT_EQ(done.mTuckWeight, 0.0f);
    }

    TEST(RagdollCoreAerialStrike, aFlyingKickThatHasNotLandedKeepsItsLegOut)
    {
        AerialKickInput in;
        in.mLegLength = 70.0f;
        in.mStart = { 5.0f, 0.0f, -60.0f };
        in.mAim = { 60.0f, 0.0f, -15.0f };
        in.mTimeToTouchdown = 1.0f;
        const float out = in.mChamber + in.mStrike, dt = 1.0f / 60.0f;
        // In the air and not landed: the clock stops at the strike's end, and
        // the foot stays where it struck.
        float time = 0.0f;
        for (int i = 0; i < 60; ++i)
            time = stepAerialKickTime(in, time, dt, false, true);
        EXPECT_FLOAT_EQ(time, out);
        const AerialKickSample held = aerialKick(in, time);
        EXPECT_GT(held.mKick.mFoot.mForward, 0.8f * in.mAim.mForward);
        EXPECT_GT(held.mKickWeight, 0.9f);
        // Landed: it runs on into the recover.
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, out, dt, true, true), out + dt);
        // On the ground again (a foot on something), or the hold off: the same.
        in.mAirborne = false;
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, out, dt, false, true), out + dt);
        in.mAirborne = true;
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, out, dt, false, false), out + dt);
        // Past the strike already (a kick released by a hit): never pulled back.
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, out + 0.1f, dt, false, true), out + 0.1f + dt);
        // Bad numbers ask for nothing.
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, std::nanf(""), dt, false, true), dt);
        EXPECT_FLOAT_EQ(stepAerialKickTime(in, 0.1f, std::nanf(""), false, true), 0.1f);
    }

    TEST(RagdollCoreAerialStrike, theFlyingKickHandsTheLegsBackBeforeTheTouchdown)
    {
        AerialKickInput in = flyingKick();
        const float out = in.mChamber + in.mStrike - 1e-3f; // the leg at full stretch
        // Whatever the kick's time, nothing of it is left from 0.25 s
        // before the touchdown, or on the ground.
        for (const float touchdown : { 0.25f, 0.1f, 0.0f })
        {
            in.mTimeToTouchdown = touchdown;
            const AerialKickSample s = aerialKick(in, out);
            EXPECT_FLOAT_EQ(s.mKickWeight, 0.0f);
            EXPECT_FLOAT_EQ(s.mTuckWeight, 0.0f);
            EXPECT_FLOAT_EQ(s.mPitch, 0.0f);
        }
        in.mTimeToTouchdown = 0.32f;
        EXPECT_GT(aerialKick(in, out).mKickWeight, 0.0f);
        EXPECT_LT(aerialKick(in, out).mKickWeight, 1.0f);
        in.mTimeToTouchdown = 0.7f;
        in.mAirborne = false;
        EXPECT_FLOAT_EQ(aerialKick(in, out).mKickWeight, 0.0f);
        EXPECT_FALSE(aerialKickHasTime(in));
        in.mAirborne = true;
        // A kick is thrown only with the chamber and the strike's time to
        // spare above that: 0.25 + 0.12 + 0.14 s.
        in.mTimeToTouchdown = 0.52f;
        EXPECT_TRUE(aerialKickHasTime(in));
        in.mTimeToTouchdown = 0.5f;
        EXPECT_FALSE(aerialKickHasTime(in));
        in.mTimeToTouchdown = -1.0f; // no touchdown in sight
        EXPECT_TRUE(aerialKickHasTime(in));
        EXPECT_FLOAT_EQ(aerialKick(in, out).mKickWeight, 1.0f);
        // A novice leans back and tucks less, but kicks as far.
        in.mTimeToTouchdown = 0.7f;
        const AerialKickSample master = aerialKick(in, out);
        in.mSkill = 0.0f;
        const AerialKickSample novice = aerialKick(in, out);
        EXPECT_NEAR(novice.mPitch, 0.5f * master.mPitch, 1e-5f);
        EXPECT_LT(novice.mPitch, -0.1f);
        EXPECT_GT(length(novice.mTuck.mFoot), length(master.mTuck.mFoot) + 0.05f * in.mLegLength);
        EXPECT_LT(distance(novice.mKick.mFoot, master.mKick.mFoot), 1e-4f);
    }
}
