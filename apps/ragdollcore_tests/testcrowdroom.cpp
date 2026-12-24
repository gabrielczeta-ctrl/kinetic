#include <ragdollcore/crowdroom.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    using namespace RagdollCore;

    TEST(CrowdRoomTest, OpenGroundKeepsTheWholeApproachOffset)
    {
        EXPECT_FLOAT_EQ(crowdApproachOut(160.0f, 160.0f), 160.0f);
        EXPECT_FLOAT_EQ(crowdApproachOut(90.0f, 400.0f), 90.0f);
    }

    TEST(CrowdRoomTest, ABridgeSendsEveryoneToTheTargetItself)
    {
        // A bridge's walkable half-width: far less than the least offset.
        EXPECT_EQ(crowdApproachOut(160.0f, 30.0f), 0.0f);
        EXPECT_EQ(crowdApproachOut(160.0f, 0.0f), 0.0f);
        // Just under the least once the margin is kept.
        const CrowdRoomSettings settings;
        EXPECT_EQ(crowdApproachOut(160.0f, settings.mApproachLeast + settings.mEdgeMargin - 1.0f), 0.0f);
    }

    TEST(CrowdRoomTest, ALedgeNearTheTargetShortensTheOffsetAndKeepsTheMargin)
    {
        const CrowdRoomSettings settings;
        EXPECT_FLOAT_EQ(crowdApproachOut(160.0f, 110.0f), 110.0f - settings.mEdgeMargin);
        // Never past the measured ground, never more than wanted.
        for (float clear = 0.0f; clear <= 300.0f; clear += 7.0f)
        {
            const float out = crowdApproachOut(160.0f, clear);
            EXPECT_LE(out, clear);
            EXPECT_LE(out, 160.0f);
            EXPECT_TRUE(out == 0.0f || out >= settings.mApproachLeast);
        }
    }

    TEST(CrowdRoomTest, UnknownGroundMeansNoApproachOffset)
    {
        EXPECT_EQ(crowdApproachOut(160.0f, -1.0f), 0.0f);
        EXPECT_EQ(crowdApproachOut(160.0f, std::numeric_limits<float>::quiet_NaN()), 0.0f);
        EXPECT_EQ(crowdApproachOut(0.0f, 500.0f), 0.0f);
    }

    TEST(CrowdRoomTest, AStepFadesOutTowardTheEdge)
    {
        const CrowdRoomSettings settings;
        EXPECT_EQ(crowdStepShare(0.0f), 0.0f);
        EXPECT_EQ(crowdStepShare(settings.mStepNone), 0.0f);
        EXPECT_FLOAT_EQ(crowdStepShare(settings.mStepFull), 1.0f);
        EXPECT_FLOAT_EQ(crowdStepShare(1000.0f), 1.0f);
        EXPECT_FLOAT_EQ(crowdStepShare(0.5f * (settings.mStepNone + settings.mStepFull)), 0.5f);
        EXPECT_EQ(crowdStepShare(std::numeric_limits<float>::quiet_NaN()), 0.0f);
        float last = 0.0f;
        for (float clear = 0.0f; clear <= 80.0f; clear += 2.0f)
        {
            const float share = crowdStepShare(clear);
            EXPECT_GE(share, last);
            last = share;
        }
    }

    // CROWD up stairs (user 11-24): open flat ground stays a duel.
    TEST(DuelPathTest, OpenGroundStaysADuel)
    {
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 300.0f;
        view.mPath = 310.0f;
        bool changed = true;
        EXPECT_FALSE(stepDuelPath(state, view, 0.1f, changed));
        EXPECT_FALSE(changed);
        EXPECT_EQ(state.mReason, DuelPathReason::None);
    }

    TEST(DuelPathTest, StairsThatTurnBackFollowThePath)
    {
        // The target 200 u away straight, 600 u round by the stairs.
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 200.0f;
        view.mPath = 600.0f;
        bool changed = false;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
        EXPECT_TRUE(changed);
        EXPECT_EQ(state.mReason, DuelPathReason::Detour);
        EXPECT_STREQ(duelPathReasonName(state.mReason), "detour");
    }

    TEST(DuelPathTest, AnApproachPointOffToTheSideIsNoDetour)
    {
        // The path heads for the crowd's point 160 u off the target's side:
        // as long as the straight line to that point, it is straight.
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 300.0f;
        view.mPath = 345.0f;
        view.mPathStraight = 340.0f;
        bool changed = false;
        EXPECT_FALSE(stepDuelPath(state, view, 0.1f, changed));
        view.mPath = 700.0f; // round by the stairs to that point
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
    }

    TEST(DuelPathTest, AHeightDifferenceFollowsThePathButNotUpClose)
    {
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 250.0f;
        view.mPath = 320.0f;
        view.mRise = 120.0f;
        bool changed = false;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
        EXPECT_EQ(state.mReason, DuelPathReason::Height);
        // Within striking distance the step up is not the problem.
        DuelPathState near;
        view.mStraight = 80.0f;
        view.mPath = 90.0f;
        EXPECT_FALSE(stepDuelPath(near, view, 0.1f, changed));
        // Below the target too.
        DuelPathState below;
        view.mStraight = 250.0f;
        view.mPath = 320.0f;
        view.mRise = -120.0f;
        EXPECT_TRUE(stepDuelPath(below, view, 0.1f, changed));
    }

    TEST(DuelPathTest, ABlockedForwardStepFollowsThePath)
    {
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 200.0f;
        view.mPath = 260.0f;
        view.mForwardRoom = 10.0f;
        bool changed = false;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
        EXPECT_EQ(state.mReason, DuelPathReason::Blocked);
    }

    TEST(DuelPathTest, HeightAndBlockedNeverEnterOrStayWithoutAPath)
    {
        // Wall-strut / unreachable rock: mPath is negative, so neither Height nor
        // Blocked may enter path-following (otherwise nothing moves the enemy).
        DuelPathView view;
        view.mStraight = 220.0f;
        view.mPath = -1.0f;
        view.mRise = 130.0f;
        view.mForwardRoom = 8.0f;
        bool changed = false;
        DuelPathState state;
        EXPECT_FALSE(stepDuelPath(state, view, 0.1f, changed));
        EXPECT_FALSE(changed);

        // Blocked alone without a path also stays in duel steering.
        view.mRise = 0.0f;
        EXPECT_FALSE(stepDuelPath(state, view, 0.1f, changed));

        // If a fighter WAS following on Height or Blocked (even with commit hold)
        // and the path disappears, it leaves path-following immediately.
        const DuelPathSettings committed = parseDuelPathNear("260,0.85,1.5,64,0.0");
        view.mPath = 300.0f;
        view.mRise = 130.0f;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed, committed));
        EXPECT_EQ(state.mReason, DuelPathReason::Height);

        view.mPath = -1.0f;
        EXPECT_FALSE(stepDuelPath(state, view, 0.05f, changed, committed));
        EXPECT_TRUE(changed);

        // Same for Blocked losing its path mid-commit.
        DuelPathState blockedState;
        view.mRise = 0.0f;
        view.mForwardRoom = 10.0f;
        view.mPath = 280.0f;
        EXPECT_TRUE(stepDuelPath(blockedState, view, 0.1f, changed, committed));
        EXPECT_EQ(blockedState.mReason, DuelPathReason::Blocked);
        view.mPath = -1.0f;
        EXPECT_FALSE(stepDuelPath(blockedState, view, 0.05f, changed, committed));
        EXPECT_TRUE(changed);
    }

    TEST(DuelPathTest, ForwardRoomStopsEdgeWalkoffWithoutBlockingFlatMelee)
    {
        // Flat open ground reaching target: full forward step allowed.
        EXPECT_FLOAT_EQ(crowdForwardShare(96.0f, 80.0f, 0.0f), 1.0f);
        // Flat ground right up to a target standing near a wall: allowed while walkable reaches target.
        EXPECT_FLOAT_EQ(crowdForwardShare(22.0f, 20.0f, 0.0f), 1.0f);
        // Player below a ledge (rise = -140 u) and fighter near rim (forwardRoom = 18 u): stops dead.
        EXPECT_FLOAT_EQ(crowdForwardShare(18.0f, 30.0f, -140.0f), 0.0f);
        // Player on an unreachable rock above (rise = +120 u) and rim/wall at 20 u: stops dead.
        EXPECT_FLOAT_EQ(crowdForwardShare(20.0f, 60.0f, 120.0f), 0.0f);
        // Chaser at a drop (forwardRoom = 24 u): stops at edge margin, never walks off.
        EXPECT_FLOAT_EQ(crowdForwardShare(24.0f, 90.0f, -60.0f), 0.0f);
        // Approaching drop (forwardRoom = 40 u): smoothly throttled before the rim.
        EXPECT_FLOAT_EQ(crowdForwardShare(40.0f, 90.0f, -60.0f), 0.5f);
    }

    TEST(DuelPathTest, AnAllyInLineQueuesOnlyWithNoRoomToStepRound)
    {
        DuelPathView view;
        view.mStraight = 150.0f;
        view.mAllyInLine = true;
        view.mSideRoom = 64.0f;
        bool changed = false;
        DuelPathState open;
        EXPECT_FALSE(stepDuelPath(open, view, 0.1f, changed)); // room: strafe round it, as before
        view.mSideRoom = 8.0f;
        DuelPathState narrow;
        EXPECT_TRUE(stepDuelPath(narrow, view, 0.1f, changed));
        EXPECT_EQ(narrow.mReason, DuelPathReason::Queued);
    }

    TEST(DuelPathTest, TheDuelResumesOnlyAfterTheWayStaysClear)
    {
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 200.0f;
        view.mPath = 600.0f;
        bool changed = false;
        stepDuelPath(state, view, 0.1f, changed);
        // At the top of the stairs: the path is straight again.
        view.mPath = 205.0f;
        const DuelPathSettings settings;
        float t = 0.0f;
        while (t + 0.1f < settings.mClearHold - 1e-3f)
        {
            EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
            EXPECT_FALSE(changed);
            t += 0.1f;
        }
        EXPECT_FALSE(stepDuelPath(state, view, 0.2f, changed));
        EXPECT_TRUE(changed);
        EXPECT_EQ(state.mReason, DuelPathReason::Detour); // the reason it followed for, for the log
    }

    TEST(DuelPathTest, AFollowerKeepsFollowingInsideTheLooserBand)
    {
        // Once following, a path 1.25x the straight line (under the entry
        // ratio, over the exit one) keeps it on the path: no flicker.
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 200.0f;
        view.mPath = 600.0f;
        bool changed = false;
        stepDuelPath(state, view, 0.1f, changed);
        view.mPath = 1.25f * 200.0f + 48.0f;
        for (int i = 0; i < 20; ++i)
            EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed));
        DuelPathState fresh;
        EXPECT_FALSE(stepDuelPath(fresh, view, 0.1f, changed));
        // The height band the same.
        DuelPathState high;
        view.mPath = 250.0f;
        view.mRise = 100.0f;
        stepDuelPath(high, view, 0.1f, changed);
        view.mRise = 60.0f;
        EXPECT_TRUE(stepDuelPath(high, view, 1.0f, changed));
        DuelPathState fresh2;
        EXPECT_FALSE(stepDuelPath(fresh2, view, 0.1f, changed));
    }

    TEST(DuelPathTest, AQueuedFighterHoldsItsSpacingAndStepsUpWithRoom)
    {
        EXPECT_EQ(crowdQueueForward(60.0f), 0.0f);
        EXPECT_EQ(crowdQueueForward(110.0f), 0.0f);
        EXPECT_FLOAT_EQ(crowdQueueForward(130.0f), 0.5f);
        EXPECT_FLOAT_EQ(crowdQueueForward(150.0f), 1.0f);
        EXPECT_FLOAT_EQ(crowdQueueForward(-1.0f), 1.0f); // nobody ahead
        EXPECT_FLOAT_EQ(crowdQueueForward(std::numeric_limits<float>::quiet_NaN()), 1.0f);
    }

    // CROWD variety (user 11-24): a new engagement, a new seed and temper.
    TEST(CrowdVarietyTest, SeedsAreDeterministicAndDifferEachEngagement)
    {
        EXPECT_EQ(crowdEngagementSeed(0x1234, 7), crowdEngagementSeed(0x1234, 7));
        EXPECT_NE(crowdEngagementSeed(0x1234, 7), crowdEngagementSeed(0x1234, 8));
        EXPECT_NE(crowdEngagementSeed(0x1234, 7), crowdEngagementSeed(0x1238, 7));
        for (std::uint32_t e = 0; e < 2000; ++e)
            EXPECT_GT(crowdEngagementSeed(e * 16u, e), 1u); // never the unseeded marker
    }

    TEST(CrowdVarietyTest, TemperStaysInItsRangesAndVaries)
    {
        const CrowdTemperSettings settings;
        int right = 0;
        float gapLow = 10.0f, gapHigh = 0.0f, settleLow = 10.0f, settleHigh = 0.0f;
        for (std::uint32_t e = 0; e < 1000; ++e)
        {
            const CrowdTemper t = crowdTemper(crowdEngagementSeed(0xabcdef, e));
            EXPECT_TRUE(t.mSide == 1.0f || t.mSide == -1.0f);
            EXPECT_GE(t.mGapScale, settings.mGapLeast);
            EXPECT_LE(t.mGapScale, settings.mGapMost);
            EXPECT_GE(t.mSettle, settings.mSettleLeast);
            EXPECT_LE(t.mSettle, settings.mSettleMost);
            right += t.mSide > 0.0f;
            gapLow = std::min(gapLow, t.mGapScale);
            gapHigh = std::max(gapHigh, t.mGapScale);
            settleLow = std::min(settleLow, t.mSettle);
            settleHigh = std::max(settleHigh, t.mSettle);
        }
        // The same guard is not always the same: both sides, the whole ranges.
        EXPECT_GT(right, 400);
        EXPECT_LT(right, 600);
        EXPECT_LT(gapLow, 0.9f);
        EXPECT_GT(gapHigh, 1.15f);
        EXPECT_LT(settleLow, 0.8f);
        EXPECT_GT(settleHigh, 1.3f);
        // Deterministic given the seed.
        const CrowdTemper a = crowdTemper(42u), b = crowdTemper(42u);
        EXPECT_EQ(a.mSide, b.mSide);
        EXPECT_EQ(a.mGapScale, b.mGapScale);
        EXPECT_EQ(a.mTie, b.mTie);
    }

    TEST(CrowdVarietyTest, TwoOnOneLinePartOppositeWaysAndTheOrderVaries)
    {
        EXPECT_EQ(crowdTieSide(3, 9, 0.0f), 1.0f);
        EXPECT_EQ(crowdTieSide(9, 3, 0.0f), -1.0f);
        EXPECT_EQ(crowdTieSide(5, 5, -1.0f), -1.0f);
        // The same two fighters: across engagements each goes left sometimes.
        int firstRight = 0;
        for (std::uint32_t e = 0; e < 200; ++e)
        {
            const auto a = crowdTemper(crowdEngagementSeed(0x1000, e)).mTie;
            const auto b = crowdTemper(crowdEngagementSeed(0x2000, e)).mTie;
            EXPECT_EQ(crowdTieSide(a, b, 1.0f), -crowdTieSide(b, a, -1.0f));
            firstRight += crowdTieSide(a, b, 1.0f) > 0.0f;
        }
        EXPECT_GT(firstRight, 60);
        EXPECT_LT(firstRight, 140);
    }

    // DUEL_PATH_NEAR (11-25 video review): guards 88-170 u from the player
    // followed 455-830 u detours and flipped duel/path every second.
    DuelPathSettings nearSettings()
    {
        return parseDuelPathNear("200,1.5,1.0");
    }

    TEST(DuelPathNearTest, ParsesTheFieldsAndUnsetIsAsBefore)
    {
        const DuelPathSettings off = parseDuelPathNear(nullptr);
        EXPECT_EQ(off.mDetourNear, 0.0f);
        EXPECT_EQ(off.mCommit, 0.0f);
        EXPECT_EQ(off.mDetourCooldown, 0.0f);
        const DuelPathSettings on = nearSettings();
        EXPECT_FLOAT_EQ(on.mDetourNear, 200.0f);
        EXPECT_FLOAT_EQ(on.mCommit, 1.5f);
        EXPECT_FLOAT_EQ(on.mDetourCooldown, 1.0f);
        EXPECT_FLOAT_EQ(parseDuelPathNear("150").mDetourNear, 150.0f);
        EXPECT_EQ(parseDuelPathNear("150").mCommit, 0.0f);
        EXPECT_EQ(parseDuelPathNear("junk").mDetourNear, 0.0f);
    }

    TEST(DuelPathNearTest, ACloseDetourWithRoomIsIgnored)
    {
        DuelPathView view;
        view.mStraight = 140.0f;
        view.mPath = 640.0f;
        view.mForwardRoom = 64.0f;
        bool changed = false;
        DuelPathState state;
        EXPECT_FALSE(stepDuelPath(state, view, 0.1f, changed, nearSettings()));
        EXPECT_FALSE(changed);
    }

    TEST(DuelPathNearTest, ACloseDetourWithoutRoomIsHonoured)
    {
        DuelPathView view;
        view.mStraight = 140.0f;
        view.mPath = 640.0f;
        view.mForwardRoom = 10.0f;
        bool changed = false;
        DuelPathState state;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed, nearSettings()));
        EXPECT_EQ(state.mReason, DuelPathReason::Detour);
    }

    TEST(DuelPathNearTest, AFarDetourIsAsBefore)
    {
        DuelPathView view;
        view.mStraight = 300.0f;
        view.mPath = 900.0f;
        view.mForwardRoom = 64.0f;
        bool changed = false;
        DuelPathState off, on;
        EXPECT_TRUE(stepDuelPath(off, view, 0.1f, changed));
        EXPECT_TRUE(stepDuelPath(on, view, 0.1f, changed, nearSettings()));
        EXPECT_EQ(on.mReason, off.mReason);
    }

    // A view that is a detour for 0.4 s then clear for 0.8 s, repeated for
    // 10 s, far enough that DetourNear does not apply: count the flips.
    int flipsOverAlternatingDetours(const DuelPathSettings& settings, float* shortestDuel)
    {
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 300.0f;
        view.mForwardRoom = 64.0f;
        int flips = 0;
        float duelSince = 0.0f;
        *shortestDuel = 1.0e9f;
        const float dt = 1.0f / 60.0f;
        for (int frame = 0; frame < 600; ++frame)
        {
            const float t = frame * dt;
            view.mPath = std::fmod(t, 1.2f) < 0.4f ? 900.0f : 305.0f;
            bool changed = false;
            const bool following = stepDuelPath(state, view, dt, changed, settings);
            if (changed)
            {
                ++flips;
                if (following && duelSince > 0.0f)
                    *shortestDuel = std::min(*shortestDuel, t - duelSince);
                if (!following)
                    duelSince = t;
            }
        }
        return flips;
    }

    TEST(DuelPathNearTest, CommitAndCooldownLimitHowOftenItFlips)
    {
        float shortestOff = 0.0f, shortestOn = 0.0f;
        const int off = flipsOverAlternatingDetours(DuelPathSettings{}, &shortestOff);
        const int on = flipsOverAlternatingDetours(nearSettings(), &shortestOn);
        // Following lasts at least commit (1.5 s) + nothing shorter, duelling at
        // least the cooldown (1.0 s): no more than 2 flips per 2.5 s.
        EXPECT_LE(on, static_cast<int>(10.0f / 2.5f) * 2 + 1);
        EXPECT_LT(on, off);
        EXPECT_GE(shortestOn, 1.0f - 1.0f / 60.0f);
    }

    TEST(DuelPathNearTest, CommitGivesWayWhenTheDuelIsClearlyBetter)
    {
        DuelPathSettings settings = nearSettings();
        DuelPathState state;
        DuelPathView view;
        view.mStraight = 300.0f;
        view.mPath = 900.0f;
        view.mForwardRoom = 64.0f;
        bool changed = false;
        EXPECT_TRUE(stepDuelPath(state, view, 0.1f, changed, settings));
        // Now right next to the target with room: the duel resumes after the
        // usual clear hold, inside the commit time.
        view.mStraight = 60.0f;
        view.mPath = 62.0f;
        float t = 0.0f;
        while (stepDuelPath(state, view, 0.05f, changed, settings) && t < 2.0f)
            t += 0.05f;
        EXPECT_LT(t, settings.mCommit);
    }

    TEST(DuelPathNearTest, SwitchedOffIsIdenticalToToday)
    {
        // Same scripted sequence, default settings vs parse(nullptr).
        float a = 0.0f, b = 0.0f;
        EXPECT_EQ(flipsOverAlternatingDetours(DuelPathSettings{}, &a),
            flipsOverAlternatingDetours(parseDuelPathNear(nullptr), &b));
        EXPECT_EQ(a, b);
    }

    TEST(DuelPathNearTest, TheNearBandStopsHeightFlipsAtTheNearLine)
    {
        const DuelPathSettings banded = parseDuelPathNear("200,1.5,1.0,64");
        EXPECT_FLOAT_EQ(banded.mNearBand, 64.0f);
        EXPECT_EQ(parseDuelPathNear("200,1.5,1.0").mNearBand, 0.0f);
        DuelPathView view;
        view.mPath = 220.0f;
        view.mRise = 100.0f;
        view.mStraight = 120.0f; // past 96, inside 96 + 64
        bool changed = false;
        DuelPathState off, on;
        EXPECT_TRUE(stepDuelPath(off, view, 0.1f, changed)); // as before: height
        EXPECT_FALSE(stepDuelPath(on, view, 0.1f, changed, banded)); // the band: still a duel
        view.mStraight = 200.0f;
        EXPECT_TRUE(stepDuelPath(on, view, 0.1f, changed, banded));
        EXPECT_EQ(on.mReason, DuelPathReason::Height);
        // Following, it holds the path down to the near line as before.
        view.mStraight = 120.0f;
        EXPECT_TRUE(stepDuelPath(on, view, 0.6f, changed, banded));
    }

    TEST(DuelPathNearTest, AMomentaryRiseDoesNotLeaveTheDuel)
    {
        const DuelPathSettings held = parseDuelPathNear("200,1.5,1.0,64,0.5");
        EXPECT_FLOAT_EQ(held.mEnterHold, 0.5f);
        EXPECT_EQ(parseDuelPathNear("200,1.5,1.0,64").mEnterHold, 0.0f);
        DuelPathView view;
        view.mStraight = 180.0f;
        view.mPath = 220.0f;
        view.mRise = 80.0f;
        bool changed = false;
        DuelPathState state;
        // A kerb: the rise for 0.3 s, then gone.
        for (int i = 0; i < 6; ++i)
            EXPECT_FALSE(stepDuelPath(state, view, 0.05f, changed, held));
        view.mRise = 5.0f;
        EXPECT_FALSE(stepDuelPath(state, view, 0.05f, changed, held));
        view.mRise = 80.0f;
        EXPECT_FALSE(stepDuelPath(state, view, 0.05f, changed, held)); // the hold starts again
        // Stairs: the rise holds, and the path is taken after 0.5 s.
        bool following = false;
        for (int i = 0; i < 12 && !following; ++i)
            following = stepDuelPath(state, view, 0.05f, changed, held);
        EXPECT_TRUE(following);
        EXPECT_EQ(state.mReason, DuelPathReason::Height);
        // Without the hold: at once, as before.
        DuelPathState now;
        EXPECT_TRUE(stepDuelPath(now, view, 0.05f, changed, parseDuelPathNear("200,1.5,1.0,64")));
    }

    TEST(DuelPathNearTest, ObstacleAt140BlockedAfter90WithPath170DoesNotFreeze)
    {
        // Play-default DUEL_PATH_NEAR (near=260, commit=0.85, cooldown=1.5, band=64 -> 160 u line, hold=0.5).
        const DuelPathSettings play = parseDuelPathNear("260,0.85,1.5,64,0.5");

        // Target 140 u away, straight walkable line blocked after 90 u, good path of 170 u round it.
        DuelPathView view;
        view.mStraight = 140.0f;
        view.mPath = 170.0f;
        view.mPathStraight = 140.0f;
        view.mRise = 0.0f;
        view.mForwardRoom = 90.0f; // real walkable distance, not capped to 20
        view.mDirectBlocked = true; // path-choice signal separated from edge room

        // Edge protection receives the real walkable distance (90 u), so forward step is NOT zeroed
        // while mEnterHold ticks; an actual cliff/obstacle rim (18 u) still gives 0.
        EXPECT_FLOAT_EQ(crowdForwardShare(view.mForwardRoom, view.mStraight, view.mRise), 1.0f);
        EXPECT_FLOAT_EQ(crowdForwardShare(18.0f, view.mStraight, view.mRise), 0.0f);

        // Even inside the 160 u Height near-band (140 < 96 + 64), Blocked takes the 170 u path
        // once mEnterHold (0.5 s) elapses instead of deadlocking.
        DuelPathState state;
        bool changed = false;
        bool following = false;
        for (int i = 0; i < 12 && !following; ++i)
            following = stepDuelPath(state, view, 0.05f, changed, play);
        EXPECT_TRUE(following);
        EXPECT_EQ(state.mReason, DuelPathReason::Blocked);
    }

    TEST(DuelPathNearTest, CloseRangeBridgeAndStairsNeverDeadlockWithEdgeProtection)
    {
        const DuelPathSettings play = parseDuelPathNear("260,0.85,1.5,64,0.5");
        auto advancePath = [&](DuelPathState& state, const DuelPathView& view) {
            bool changed = false;
            bool following = false;
            for (int i = 0; i < 12 && !following; ++i)
                following = stepDuelPath(state, view, 0.05f, changed, play);
            return following;
        };

        // 1) Close range (< 96 u) across an obstacle/railing: edge protection stops forward walkoff (0),
        //    and Blocked takes the path around instead of freezing under the 96 u / 160 u gate.
        {
            DuelPathView view;
            view.mStraight = 70.0f;
            view.mPath = 120.0f;
            view.mPathStraight = 70.0f;
            view.mForwardRoom = 18.0f;
            view.mDirectBlocked = true;
            EXPECT_FLOAT_EQ(crowdForwardShare(view.mForwardRoom, view.mStraight, view.mRise), 0.0f);
            DuelPathState state;
            EXPECT_TRUE(advancePath(state, view));
            EXPECT_EQ(state.mReason, DuelPathReason::Blocked);
        }

        // 2) Close range (< 96 u) on flat open ground right up to the target: stays in duel, full step.
        {
            DuelPathView view;
            view.mStraight = 20.0f;
            view.mPath = 20.0f;
            view.mPathStraight = 20.0f;
            view.mForwardRoom = 22.0f;
            view.mDirectBlocked = false;
            EXPECT_FLOAT_EQ(crowdForwardShare(view.mForwardRoom, view.mStraight, view.mRise), 1.0f);
            DuelPathState state;
            EXPECT_FALSE(advancePath(state, view));
        }

        // 3) Close range (< 96 u) above a drop: edge protection stops walkoff; follows ramp when
        //    a path exists, holds at rim without walking off when unreachable (mPath < 0).
        {
            DuelPathView view;
            view.mStraight = 60.0f;
            view.mRise = -120.0f;
            view.mForwardRoom = 18.0f;
            view.mDirectBlocked = true;
            EXPECT_FLOAT_EQ(crowdForwardShare(view.mForwardRoom, view.mStraight, view.mRise), 0.0f);
            view.mPath = -1.0f;
            DuelPathState noPath;
            EXPECT_FALSE(advancePath(noPath, view));
            view.mPath = 110.0f;
            DuelPathState hasRamp;
            EXPECT_TRUE(advancePath(hasRamp, view));
            EXPECT_EQ(hasRamp.mReason, DuelPathReason::Blocked);
        }

        // 4) Ally on a bridge: narrow bridge queues; front fighter angled toward a bridge drop
        //    stops at the rim (0) and follows the bridge path instead of freezing.
        {
            DuelPathView queuedView;
            queuedView.mStraight = 140.0f;
            queuedView.mPath = 145.0f;
            queuedView.mForwardRoom = 96.0f;
            queuedView.mAllyInLine = true;
            queuedView.mSideRoom = 15.0f;
            DuelPathState queuedState;
            bool changed = false;
            EXPECT_TRUE(stepDuelPath(queuedState, queuedView, 0.05f, changed, play));
            EXPECT_EQ(queuedState.mReason, DuelPathReason::Queued);

            DuelPathView rimView;
            rimView.mStraight = 85.0f;
            rimView.mPath = 90.0f;
            rimView.mPathStraight = 85.0f;
            rimView.mForwardRoom = 18.0f;
            rimView.mDirectBlocked = true;
            EXPECT_FLOAT_EQ(crowdForwardShare(rimView.mForwardRoom, rimView.mStraight, rimView.mRise), 0.0f);
            DuelPathState rimState;
            EXPECT_TRUE(advancePath(rimState, rimView));
            EXPECT_EQ(rimState.mReason, DuelPathReason::Blocked);
        }

        // 5) Stairs: straight open stairs allow full forward motion; switchback stairs blocked at
        //    45 u keep moving during enter-hold and then take the stair path; landing drop protects
        //    the edge and takes the stairs down.
        {
            EXPECT_FLOAT_EQ(crowdForwardShare(96.0f, 140.0f, 85.0f), 1.0f);

            DuelPathView turnStairs;
            turnStairs.mStraight = 130.0f;
            turnStairs.mRise = 95.0f;
            turnStairs.mForwardRoom = 45.0f;
            turnStairs.mDirectBlocked = true;
            turnStairs.mPath = 210.0f;
            turnStairs.mPathStraight = 130.0f;
            EXPECT_GT(crowdForwardShare(turnStairs.mForwardRoom, turnStairs.mStraight, turnStairs.mRise), 0.5f);
            DuelPathState turnState;
            EXPECT_TRUE(advancePath(turnState, turnStairs));
            EXPECT_EQ(turnState.mReason, DuelPathReason::Blocked);

            DuelPathView landingDrop;
            landingDrop.mStraight = 80.0f;
            landingDrop.mRise = -90.0f;
            landingDrop.mForwardRoom = 18.0f;
            landingDrop.mDirectBlocked = true;
            landingDrop.mPath = 130.0f;
            landingDrop.mPathStraight = 80.0f;
            EXPECT_FLOAT_EQ(crowdForwardShare(landingDrop.mForwardRoom, landingDrop.mStraight, landingDrop.mRise), 0.0f);
            DuelPathState landingState;
            EXPECT_TRUE(advancePath(landingState, landingDrop));
            EXPECT_EQ(landingState.mReason, DuelPathReason::Blocked);
        }
    }

    TEST(CrowdRoomTest, CloseDetourNeverStepsTowardBlockedSide)
    {
        const CrowdRoomSettings s;

        // Waypoint behind with sideways part 0.4, neither side has clearance:
        // original 0.4 must NOT survive into a step toward the rail.
        {
            const CloseDetourStep step = resolveCloseDetourStep(0.4f, -0.92f, 0.0f, 0.0f, true, s);
            EXPECT_FLOAT_EQ(step.mSide, 0.0f);
            EXPECT_GE(step.mForward, -0.75f);
        }
        {
            const CloseDetourStep step = resolveCloseDetourStep(-0.4f, -0.92f, s.mStepNone, s.mStepNone, false, s);
            EXPECT_FLOAT_EQ(step.mSide, 0.0f);
        }

        // Right blocked (0 clearance), left below the 0.25 flip threshold:
        // must not fall back to the original +0.4 toward the blocked right side.
        {
            const float tinyLeft = s.mStepNone + 0.15f * (s.mStepFull - s.mStepNone);
            const CloseDetourStep step = resolveCloseDetourStep(0.4f, -0.92f, 0.0f, tinyLeft, true, s);
            EXPECT_FLOAT_EQ(step.mSide, 0.0f);
        }

        // Right blocked, left open: flips to a clean left sidestep.
        {
            const CloseDetourStep step = resolveCloseDetourStep(0.4f, -0.92f, 0.0f, s.mStepFull, true, s);
            EXPECT_FLOAT_EQ(step.mSide, -0.80f);
            EXPECT_FLOAT_EQ(step.mForward, -0.35f);
        }

        // Waypoint straight behind (side == 0): both blocked => 0; one open => picks open side.
        {
            const CloseDetourStep blocked = resolveCloseDetourStep(0.0f, -1.0f, 0.0f, 0.0f, true, s);
            EXPECT_FLOAT_EQ(blocked.mSide, 0.0f);
            const CloseDetourStep flipLeft = resolveCloseDetourStep(0.0f, -1.0f, 0.0f, s.mStepFull, true, s);
            EXPECT_FLOAT_EQ(flipLeft.mSide, -0.80f);
            const CloseDetourStep flipRight = resolveCloseDetourStep(0.0f, -1.0f, s.mStepFull, 0.0f, false, s);
            EXPECT_FLOAT_EQ(flipRight.mSide, 0.80f);
        }

        // Non-behind waypoint with sideways part: blocked side is zeroed, open side kept.
        {
            const CloseDetourStep blockedRight = resolveCloseDetourStep(0.6f, 0.4f, 0.0f, s.mStepFull, true, s);
            EXPECT_FLOAT_EQ(blockedRight.mSide, 0.0f);
            EXPECT_FLOAT_EQ(blockedRight.mForward, 0.4f);

            const CloseDetourStep openRight = resolveCloseDetourStep(0.6f, 0.4f, s.mStepFull, 0.0f, true, s);
            EXPECT_FLOAT_EQ(openRight.mSide, 0.6f);
            EXPECT_FLOAT_EQ(openRight.mForward, 0.4f);
        }

        // Invariant across inputs: no clearance on a side => never step toward that side.
        for (float rawSide : { -1.0f, -0.6f, -0.4f, -0.1f, 0.0f, 0.1f, 0.4f, 0.6f, 1.0f })
        {
            for (float rawFwd : { -1.0f, -0.7f, -0.46f, -0.44f, 0.0f, 0.5f, 1.0f })
            {
                for (float rightRoom : { 0.0f, s.mStepNone, 30.0f, s.mStepFull })
                {
                    for (float leftRoom : { 0.0f, s.mStepNone, 30.0f, s.mStepFull })
                    {
                        for (bool preferRight : { false, true })
                        {
                            const CloseDetourStep out
                                = resolveCloseDetourStep(rawSide, rawFwd, rightRoom, leftRoom, preferRight, s);
                            if (rightRoom <= s.mStepNone)
                                EXPECT_LE(out.mSide, 0.0f);
                            if (leftRoom <= s.mStepNone)
                                EXPECT_GE(out.mSide, 0.0f);
                            EXPECT_GE(out.mSide, -1.0f);
                            EXPECT_LE(out.mSide, 1.0f);
                            EXPECT_GE(out.mForward, -0.75f);
                            EXPECT_LE(out.mForward, 1.0f);
                        }
                    }
                }
            }
        }
    }
}
