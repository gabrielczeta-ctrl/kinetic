#include "getuppolicy.hpp"

#include <ragdollcore/scenario.hpp>
#include <ragdollcore/stridesim.hpp>
#include <ragdollcore/tuning.hpp>
#include <ragdollcore/unitmodel.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    // Median swing clearance from Footfall's per-step trace: the highest the
    // foot rose above the straight line from its pin to its target, per swing
    // (tools/body/walk_traces.py's measure).
    // goal: the swing goal Footfall solved the leg for instead of the foot.
    float medianClearance(const std::vector<std::string>& lines, bool goal = false)
    {
        std::vector<float> swings;
        std::array<float, 2> best{ -1e9f, -1e9f };
        std::array<bool, 2> open{ false, false };
        for (const std::string& line : lines)
        {
            if (line.rfind("RAGDOLL_FOOTFALL side=", 0) != 0)
                continue;
            int side = 0, swinging = 0;
            float phase = 0, fx = 0, fy = 0, fz = 0, px = 0, py = 0, pz = 0, tx = 0, ty = 0, tz = 0, gx = 0, gy = 0,
                  gz = 0;
            if (std::sscanf(line.c_str(),
                    "RAGDOLL_FOOTFALL side=%d swing=%d phase=%f foot=%f,%f,%f pin=%f,%f,%f target=%f,%f,%f "
                    "goal=%f,%f,%f",
                    &side, &swinging, &phase, &fx, &fy, &fz, &px, &py, &pz, &tx, &ty, &tz, &gx, &gy, &gz)
                != 15 || side < 0 || side > 1)
                continue;
            if (goal)
                fz = gz;
            if (swinging)
            {
                const float t = std::clamp(phase, 0.0f, 1.0f);
                best[side] = std::max(best[side], fz - (pz + (tz - pz) * t));
                open[side] = true;
            }
            else if (open[side])
            {
                swings.push_back(best[side]);
                best[side] = -1e9f;
                open[side] = false;
            }
        }
        if (swings.empty())
            return -1.0f;
        std::sort(swings.begin(), swings.end());
        return swings[swings.size() / 2];
    }

    TEST(RagdollCoreStrideSim, aSoftRootBodyStandsOnItsFeet)
    {
        StrideSim::Settings settings;
        settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
        settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
        StrideSim sim(settings);
        ASSERT_TRUE(sim.valid()) << sim.error();
        for (int i = 0; i < 120; ++i)
            sim.step();
        const float pelvis = static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ());
        EXPECT_GT(pelvis, 0.9f * sim.standingPelvisHeight());
        EXPECT_NE(sim.footfall(), nullptr);
    }

    // Feasibility probe for the get-up trainer (run by name): how high the
    // joint motors alone lift a lying body toward the standing pose.
    TEST(RagdollCoreStrideSim, DISABLED_motorsAloneTowardStanding)
    {
        for (const float assist : { 0.0f, 0.3f, 0.6f, 1.0f })
            for (int start = 0; start < 2; ++start)
            {
                StrideSim::Settings settings;
                settings.mLyingRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), start == 0 ? -1.5708f : 1.5708f);
                settings.mLimpAssist = true;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid());
                sim.setLimpTarget(sim.basePose(), 1.0f);
                float best = 0.0f;
                for (int i = 0; i < 300; ++i)
                {
                    const JPH::RVec3 at = sim.bodyPosition(sim.pelvis());
                    sim.setAssist(JPH::RVec3(at.GetX(), at.GetY(), sim.standingPelvisHeight()), JPH::Quat::sIdentity(),
                        assist);
                    sim.step();
                    best = std::max(best, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                }
                std::printf("assist %.1f start %d: pelvis best %.1f end %.1f head %.1f (standing pelvis %.1f)\n",
                    assist, start, best, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()),
                    static_cast<float>(sim.bodyPosition(sim.head()).GetZ()), sim.standingPelvisHeight());
            }
    }

    // MOVE-01 S3 offline (run by name): the walk and the run with the step
    // planner aiming Footfall's landings, against Footfall alone.
    TEST(RagdollCoreStrideSim, DISABLED_plannerAgainstFootfallAlone)
    {
        // Variants: Footfall alone; the planner aiming landings; the planner
        // with event timing (Footfall's PHASE_LOCK: lifts follow touchdowns,
        // CONTACT_LAND: a swing lands on contact).
        // 3 and 4: Footfall alone and the planner with event timing, both
        // with the standing joint support on the leg motors; 5 the planner
        // with the support but Footfall's clock; 6 as 4 with a 50-unit reach.
        for (const int variant : { 0, 1, 2, 3, 4, 5, 6 })
            for (const float speed : { 127.0f, 230.0f })
            {
                const bool planner = variant == 1 || variant == 2 || variant >= 4;
                std::vector<std::string> lines;
                std::vector<std::size_t> liftSteps;
                StrideSim::Settings settings;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                StrideSim* simPointer = nullptr;
                settings.mTrace = [&](const std::string& line) {
                    lines.push_back(line);
                    if (line.find("RAGDOLL_FOOTFALL_LIFT") != std::string::npos && simPointer)
                        liftSteps.push_back(simPointer->steps());
                };
                settings.mPlanner = planner;
                if (variant == 2 || variant == 4 || variant == 6)
                {
                    settings.mFootfall.mPhaseLock = 1.0f;
                    settings.mFootfall.mContactLand = { 0.5f, 0.2f, 0.0f };
                }
                settings.mJointSupport = variant >= 3;
                settings.mPlannerLimits.mMaximumReach = variant == 6 ? 50.0f : 70.0f;
                settings.mPlannerLimits.mMinimumWidth = 4.0f;
                settings.mPlannerLimits.mStanceWidth = 12.0f;
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid());
                simPointer = &sim;
                for (int i = 0; i < 120; ++i)
                    sim.step();
                sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
                liftSteps.clear();
                float lowest = 1e9f;
                std::vector<float> lags;
                for (int i = 0; i < 480; ++i)
                {
                    sim.step();
                    lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                    const JPH::RVec3 gap = sim.bodyPosition(sim.pelvis()) - sim.capsulePosition();
                    if (i >= 60)
                        lags.push_back(static_cast<float>(std::hypot(gap.GetX(), gap.GetY())));
                }
                std::sort(lags.begin(), lags.end());
                std::vector<float> misses;
                int clock = 0, lifts = 0;
                for (const std::string& line : lines)
                {
                    if (const auto at = line.find("RAGDOLL_FOOTFALL_LAND"); at != std::string::npos)
                        misses.push_back(std::stof(line.substr(line.find("miss=") + 5)));
                    if (line.find("RAGDOLL_FOOTFALL_LIFT") != std::string::npos)
                    {
                        ++lifts;
                        clock += line.find("crossed=1 overrun=0") != std::string::npos ? 1 : 0;
                    }
                }
                std::sort(misses.begin(), misses.end());
                // Step time variation: the time between lifts after the first second.
                std::vector<float> gaps;
                for (std::size_t i = 1; i < liftSteps.size(); ++i)
                    if (liftSteps[i - 1] > 180)
                        gaps.push_back(static_cast<float>(liftSteps[i] - liftSteps[i - 1]) / 60.0f);
                float mean = 0.0f, variance = 0.0f;
                for (float g : gaps)
                    mean += g / std::max<std::size_t>(gaps.size(), 1);
                for (float g : gaps)
                    variance += (g - mean) * (g - mean) / std::max<std::size_t>(gaps.size(), 1);
                std::printf("variant=%d speed=%.0f landings=%zu miss p50=%.1f lifts=%d on clock=%d step cv=%.2f "
                            "lowest pelvis=%.1f%s lag p50=%.1f p95=%.1f recoveries=%zu giveups=%zu\n",
                    variant, speed, misses.size(), misses.empty() ? -1.0f : misses[misses.size() / 2], lifts, clock,
                    mean > 0.0f ? std::sqrt(variance) / mean : -1.0f, lowest,
                    lowest < 0.5f * sim.standingPelvisHeight() ? " FELL" : "", lags[lags.size() / 2],
                    lags[lags.size() * 95 / 100], sim.recoveryPlans(), sim.giveUps());
            }
    }

    // MOVE-01 S3 offline tuning (run by name): the planner's weights at a
    // walk on the supported body with event timing; steps, their length,
    // the lowest pelvis.
    TEST(RagdollCoreStrideSim, DISABLED_plannerWalkWeights)
    {
        struct Weights
        {
            float mOffset, mTime, mLag;
        };
        // The last field: CONTACT_LAND's travel share (0 = by phase alone).
        struct Run
        {
            Weights mWeights;
            float mTravelShare;
        };
        for (const Run run : { Run{ { 20.0f, 400.0f, 0.02f }, 0.0f }, Run{ { 5.0f, 400.0f, 0.02f }, 0.0f },
                 Run{ { 1.0f, 400.0f, 0.02f }, 0.0f }, Run{ { 5.0f, 50.0f, 0.02f }, 0.0f },
                 Run{ { 5.0f, 2000.0f, 0.02f }, 0.0f }, Run{ { 1.0f, 2000.0f, 0.0f }, 0.0f },
                 Run{ { 0.2f, 2000.0f, 0.0f }, 0.0f }, Run{ { 20.0f, 400.0f, 0.02f }, 0.6f },
                 Run{ { 20.0f, 400.0f, 0.02f }, 0.8f }, Run{ { 20.0f, 400.0f, 0.02f }, 0.9f } })
        {
            const Weights& w = run.mWeights;
            int lifts = 0;
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mTrace = [&](const std::string& line) {
                lifts += line.find("RAGDOLL_FOOTFALL_LIFT") != std::string::npos ? 1 : 0;
            };
            settings.mPlanner = true;
            settings.mJointSupport = true;
            settings.mFootfall.mPhaseLock = 1.0f;
            settings.mFootfall.mContactLand = { 0.5f, 0.2f, run.mTravelShare };
            settings.mPlannerLimits.mMaximumReach = 70.0f;
            settings.mPlannerLimits.mMinimumWidth = 4.0f;
            settings.mPlannerLimits.mOffsetWeight = w.mOffset;
            settings.mPlannerLimits.mTimeWeight = w.mTime;
            settings.mPlannerLimits.mLagWeight = w.mLag;
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid());
            for (int i = 0; i < 120; ++i)
                sim.step();
            sim.setRequestVelocity(JPH::Vec3(0.0f, 127.0f, 0.0f));
            lifts = 0;
            float lowest = 1e9f;
            for (int i = 0; i < 480; ++i)
            {
                sim.step();
                lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
            }
            std::printf("offset=%.1f time=%.0f lag=%.2f travel=%.1f: lifts=%d step=%.0f u lowest pelvis=%.1f "
                        "catches=%zu\n",
                w.mOffset, w.mTime, w.mLag, run.mTravelShare, lifts, lifts > 0 ? 127.0f * 8.0f / lifts : 0.0f, lowest,
                sim.recoveryPlans());
        }
    }

    // MOVE-01 S3 offline (run by name): strafes, backpedal and a stop, Footfall
    // alone against the planner with event timing, both on the supported body.
    TEST(RagdollCoreStrideSim, DISABLED_plannerMoves)
    {
        struct Move
        {
            const char* mName;
            JPH::Vec3 mVelocity;
            float mSeconds;
        };
        const Move moves[] = { { "walk", JPH::Vec3(0, 127, 0), 5.0f }, { "strafe right", JPH::Vec3(120, 0, 0), 5.0f },
            { "strafe left", JPH::Vec3(-120, 0, 0), 5.0f },
            { "backpedal", JPH::Vec3(0, -100, 0), 5.0f }, { "diagonal", JPH::Vec3(85, 85, 0), 5.0f } };
        // 0: Footfall alone; 1-3: the planner aiming until half way, a tenth
        // of the swing, the lift step only.
        // 4: the planner alone (Footfall's clock); 5: event timing alone.
        for (const int variant : { 0, 1, 2, 3, 4, 5 })
            for (const Move& move : moves)
            {
                const bool planner = variant > 0 && variant < 5;
                int lifts = 0;
                std::vector<std::string> lines;
                StrideSim::Settings settings;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                settings.mTrace = [&](const std::string& line) {
                    lifts += line.find("RAGDOLL_FOOTFALL_LIFT") != std::string::npos ? 1 : 0;
                    lines.push_back(line);
                };
                settings.mJointSupport = true;
                settings.mPlanner = planner;
                settings.mPlanUntil = variant == 2 ? 0.1f : variant == 3 ? 0.0f : 0.5f;
                if ((planner && variant != 4) || variant == 5)
                {
                    settings.mFootfall.mPhaseLock = 1.0f;
                    settings.mFootfall.mContactLand = { 0.5f, 0.2f, 0.8f };
                }
                settings.mPlannerLimits.mMaximumReach = 70.0f;
                settings.mPlannerLimits.mMinimumWidth = 4.0f;
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid());
                sim.setFacing(0.0f); // facing +y throughout: true strafes and backpedals
                for (int i = 0; i < 120; ++i)
                    sim.step();
                sim.setRequestVelocity(move.mVelocity);
                lifts = 0;
                float lowest = 1e9f, lag = 0.0f;
                int crossed = 0, frames = 0;
                const int steps = static_cast<int>(move.mSeconds * 60.0f);
                for (int i = 0; i < steps + 120; ++i)
                {
                    if (i == steps)
                        sim.setRequestVelocity(JPH::Vec3::sZero()); // then stop for 2 s
                    sim.step();
                    lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                    const JPH::RVec3 gap = sim.bodyPosition(sim.pelvis()) - sim.capsulePosition();
                    lag = std::max(lag, static_cast<float>(std::hypot(gap.GetX(), gap.GetY())));
                    // Crossed: the left foot right of the right one across the pelvis.
                    const JPH::Vec3 side = sim.bodyRotation(sim.pelvis()) * JPH::Vec3::sAxisX();
                    const JPH::Vec3 apart(sim.bodyPosition(sim.feet()[0]) - sim.bodyPosition(sim.feet()[1]));
                    ++frames;
                    crossed += apart.GetX() * side.GetX() + apart.GetY() * side.GetY() > 0.0f ? 1 : 0;
                }
                std::printf("variant=%d %-12s lifts=%d clearance p50=%.1f (goal %.1f) lowest pelvis=%.1f%s worst "
                            "lag=%.1f crossed=%.0f%%\n",
                    variant, move.mName, lifts, medianClearance(lines), medianClearance(lines, true), lowest,
                    lowest < 0.5f * sim.standingPelvisHeight() ? " FELL" : "", lag, 100.0f * crossed / std::max(frames, 1));
            }
    }

    // MOVE-01 S1 (run by name): the walk over the prison ship's hold floor
    // (its collision: a slab 0.6 u thick of 481 x 600 u triangles) against a
    // box floor, with Jolt's metre tolerances and with the game's, from three
    // starts across the hold. Per run: planted-foot frames with the foot's
    // centre under 4 u above the top and without a ground contact, the
    // pelvis's sag and the swing clearance.
    TEST(RagdollCoreStrideSim, DISABLED_holdSlab)
    {
        for (const bool game : { false, true })
            for (const auto floor : { StrideSim::Settings::Floor::Box, StrideSim::Settings::Floor::HoldSlab })
                for (const float startX : { 61.0f, 0.0f, -45.0f })
                {
                    std::vector<std::string> lines;
                    StrideSim::Settings settings;
                    settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                    settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                    settings.mTrace = [&](const std::string& line) { lines.push_back(line); };
                    settings.mJointSupport = true;
                    settings.mGameContacts = game;
                    settings.mFloor = floor;
                    settings.mSlabStart = { startX, -135.0f };
                    StrideSim sim(settings);
                    ASSERT_TRUE(sim.valid());
                    sim.setFacing(0.0f);
                    for (int i = 0; i < 120; ++i)
                        sim.step();
                    sim.setRequestVelocity(JPH::Vec3(0, 127, 0));
                    lines.clear();
                    int planted = 0, deep = 0, unsupported = 0;
                    std::vector<float> footHeights, sags;
                    float lowestFoot = 1e9f;
                    for (int i = 0; i < 9 * 60; ++i)
                    {
                        sim.step();
                        sags.push_back(sim.standingPelvisHeight() - static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                        if (!sim.footfall())
                            continue;
                        for (std::size_t side = 0; side < 2; ++side)
                        {
                            if (sim.footfall()->feet()[side].mSwinging)
                                continue;
                            const std::size_t foot = sim.feet()[side];
                            const float z = static_cast<float>(sim.bodyPosition(foot).GetZ());
                            ++planted;
                            footHeights.push_back(z);
                            lowestFoot = std::min(lowestFoot, z);
                            deep += z < 4.0f ? 1 : 0;
                            const auto& contacts = sim.groundContacts();
                            unsupported += std::none_of(contacts.begin(), contacts.end(),
                                               [&](const GroundContact& c) { return c.mBodyIndex == foot; })
                                ? 1
                                : 0;
                        }
                    }
                    std::sort(footHeights.begin(), footHeights.end());
                    std::sort(sags.begin(), sags.end());
                    const auto at = [](const std::vector<float>& v, float q) {
                        return v.empty() ? 0.0f : v[static_cast<std::size_t>(q * (v.size() - 1))];
                    };
                    std::printf("%s %-5s x=%4.0f planted=%d foot p05=%.1f p50=%.1f lowest=%.1f deep=%.0f%% "
                                "unsupported=%.0f%% sag p50=%.1f p95=%.1f clearance=%.1f end y=%.0f\n",
                        game ? "game  " : "metres", floor == StrideSim::Settings::Floor::Box ? "box" : "slab", startX,
                        planted, at(footHeights, 0.05f), at(footHeights, 0.5f), lowestFoot,
                        100.0f * deep / std::max(planted, 1), 100.0f * unsupported / std::max(planted, 1),
                        at(sags, 0.5f), at(sags, 0.95f), medianClearance(lines),
                        static_cast<float>(sim.bodyPosition(sim.pelvis()).GetY()));
                }
    }

    // MOVE-01 S4 offline (run by name): the capsule leading against the legs
    // leading (the stance force), on the supported body: a start from rest,
    // 4 s of walking, a reversal, a stop.
    TEST(RagdollCoreStrideSim, DISABLED_legsLead)
    {
        struct Variant
        {
            const char* mName;
            bool mLegsLead;
            float mFriction;
            float mDamping;
            bool mIntent;
            bool mSupport = false;
            // The stance push (mLegsLeadPush), the planner with event timing,
            // the root's horizontal share.
            bool mPush = false;
            bool mPlanner = false;
            float mRootShare = 0.1f;
            // The reference on a leash (mLegsLeadLeash).
            float mLeash = 0.0f;
            bool mJointSupport = true;
            bool mAim = false; // mLegsLeadAimSwing
            bool mTransfer = false;
        };
        for (const Variant variant : { Variant{ "capsule leads", false, 0.0f, 0.0f, false },
                 Variant{ "legs 0.35 / 6", true, 0.35f, 6.0f, false }, Variant{ "legs 0.5 / 10", true, 0.5f, 10.0f, false },
                 Variant{ "intent 0.35/6", true, 0.35f, 6.0f, true }, Variant{ "intent 0.5/10", true, 0.5f, 10.0f, true },
                 Variant{ "intent 0.7/14", true, 0.7f, 14.0f, true },
                 Variant{ "via support", true, 0.0f, 0.0f, true, true },
                 Variant{ "push+planner", true, 0.0f, 0.0f, true, true, true, true },
                 Variant{ "leash 20 r.1", true, 0.0f, 0.0f, true, false, false, false, 0.1f, 20.0f },
                 Variant{ "leash 20 r0", true, 0.0f, 0.0f, true, false, false, false, 0.0f, 20.0f },
                 Variant{ "leash 40 r.1", true, 0.0f, 0.0f, true, false, false, false, 0.1f, 40.0f },
                 Variant{ "leash 20 push", true, 0.0f, 0.0f, true, true, true, false, 0.1f, 20.0f },
                 Variant{ "leash 20 plan", true, 0.0f, 0.0f, true, false, false, true, 0.1f, 20.0f },
                 Variant{ "leash 20 p+p", true, 0.0f, 0.0f, true, true, true, true, 0.1f, 20.0f },
                 Variant{ "r0 push", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 20.0f },
                 Variant{ "r0 p+p", true, 0.0f, 0.0f, true, true, true, true, 0.0f, 20.0f },
                 Variant{ "r0 no support", true, 0.0f, 0.0f, true, false, false, false, 0.0f, 20.0f, false },
                 Variant{ "r0 l60 no sup", true, 0.0f, 0.0f, true, false, false, false, 0.0f, 60.0f, false },
                 Variant{ "r0 aim l10", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 10.0f, true, true },
                 Variant{ "r0 aim l20", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 20.0f, true, true },
                 Variant{ "r0 aim l30", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 30.0f, true, true },
                 Variant{ "r0 aim l45", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 45.0f, true, true },
                 Variant{ "r.05 aim l20", true, 0.0f, 0.0f, true, true, true, false, 0.05f, 20.0f, true, true },
                 Variant{ "r0 transfer", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 20.0f, true, true, true },
                 Variant{ "r0 transf l40", true, 0.0f, 0.0f, true, true, true, false, 0.0f, 40.0f, true, true, true },
                 Variant{ "r.05 transfer", true, 0.0f, 0.0f, true, true, true, false, 0.05f, 20.0f, true, true, true } })
            for (const float speed : { 127.0f, 230.0f })
            {
                std::vector<std::string> lines;
                StrideSim::Settings settings;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                settings.mTrace = [&](const std::string& line) { lines.push_back(line); };
                settings.mJointSupport = variant.mJointSupport;
                settings.mLegsLead = variant.mLegsLead;
                settings.mLegsLeadStepForIntent = variant.mIntent;
                settings.mLegsLeadThroughSupport = variant.mSupport;
                settings.mStanceForce.mFrictionShare = variant.mFriction;
                settings.mStanceForce.mDamping = variant.mDamping;
                settings.mLegsLeadPush = variant.mPush;
                settings.mLegsLeadRootShare = variant.mRootShare;
                settings.mLegsLeadLeash = variant.mLeash;
                settings.mLegsLeadAimSwing = variant.mAim;
                settings.mTransfer = variant.mTransfer;
                settings.mPlanner = variant.mPlanner;
                if (variant.mPlanner)
                {
                    settings.mFootfall.mPhaseLock = 1.0f;
                    settings.mFootfall.mContactLand = { 0.5f, 0.2f, 0.8f };
                    settings.mPlannerLimits.mMaximumReach = 70.0f;
                    settings.mPlannerLimits.mMinimumWidth = 4.0f;
                }
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid());
                sim.setFacing(0.0f);
                for (int i = 0; i < 120; ++i)
                    sim.step();
                const auto along = [&](float sign) {
                    return sign * static_cast<float>(sim.bodyVelocity(sim.pelvis()).GetY());
                };
                float reach80 = -1.0f, lowest = 1e9f, reversal = -1.0f;
                std::vector<float> cruise;
                // The root's horizontal force against the weight while cruising.
                float assist = 0.0f;
                sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
                for (int i = 0; i < 240; ++i)
                {
                    sim.step();
                    lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                    if (reach80 < 0.0f && along(1.0f) >= 0.8f * speed)
                        reach80 = (i + 1) / 60.0f;
                    if (i >= 120)
                    {
                        cruise.push_back(along(1.0f));
                        const JPH::Vec3 root = sim.rootForce();
                        assist += std::hypot(root.GetX(), root.GetY())
                            / (settings.mTotalMass * UnitModel::GravityUnitsPerSecondSquared) / 120.0f;
                    }
                }
                sim.setRequestVelocity(JPH::Vec3(0.0f, -speed, 0.0f));
                for (int i = 0; i < 120; ++i)
                {
                    sim.step();
                    lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                    if (reversal < 0.0f && along(-1.0f) >= 0.5f * speed)
                        reversal = (i + 1) / 60.0f;
                }
                sim.setRequestVelocity(JPH::Vec3::sZero());
                const double stopAt = sim.bodyPosition(sim.pelvis()).GetY();
                double furthest = stopAt;
                for (int i = 0; i < 120; ++i)
                {
                    sim.step();
                    lowest = std::min(lowest, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
                    furthest = std::min(furthest, sim.bodyPosition(sim.pelvis()).GetY());
                }
                float mean = 0.0f;
                for (float v : cruise)
                    mean += v / std::max<std::size_t>(cruise.size(), 1);
                int lifts = 0;
                for (const std::string& line : lines)
                    lifts += line.find("RAGDOLL_FOOTFALL_LIFT") != std::string::npos ? 1 : 0;
                std::printf("%-14s speed=%.0f to 80%%=%.2fs cruise=%.0f assist=%.3f reversal to half=%.2fs stop "
                            "travel=%.1f lowest pelvis=%.1f%s lifts=%d (unloaded %zu, timed out %zu) clearance=%.1f\n",
                    variant.mName, speed, reach80, mean, assist, reversal, static_cast<float>(stopAt - furthest),
                    lowest, lowest < 0.5f * sim.standingPelvisHeight() ? " FELL" : "", lifts, sim.transferLifts(),
                    sim.transferTimeouts(), medianClearance(lines));
            }
    }

    // MOVE-01 S4 offline (run by name): one legs-leading walk (the reference
    // on a 20 u leash, the stance push through the joint support) with the
    // root's horizontal hold at 0 (RAGDOLL_TRACE_ROOT_SHARE sets it), traced
    // every tenth of a second: the pelvis, the feet, the capsule along the
    // travel, each foot's swing state and target, the root's force.
    TEST(RagdollCoreStrideSim, DISABLED_legsLeadTrace)
    {
        StrideSim::Settings settings;
        settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
        settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
        settings.mLegsLead = true;
        settings.mLegsLeadStepForIntent = true;
        settings.mLegsLeadRootShare = 0.0f;
        settings.mLegsLeadLeash = 20.0f;
        settings.mJointSupport = true;
        settings.mLegsLeadThroughSupport = true;
        settings.mLegsLeadPush = true;
        settings.mLegsLeadAimSwing = std::getenv("RAGDOLL_TRACE_AIM") != nullptr;
        settings.mTransfer = std::getenv("RAGDOLL_TRACE_TRANSFER") != nullptr;
        if (const char* share = std::getenv("RAGDOLL_TRACE_ROOT_SHARE"))
            settings.mLegsLeadRootShare = std::stof(share);
        StrideSim sim(settings);
        ASSERT_TRUE(sim.valid());
        sim.setFacing(0.0f);
        for (int i = 0; i < 120; ++i)
            sim.step();
        sim.setRequestVelocity(JPH::Vec3(0.0f, 127.0f, 0.0f));
        for (int i = 0; i < 180; ++i)
        {
            sim.step();
            if (i % 6 != 5)
                continue;
            const auto& feet = sim.footfall()->feet();
            std::printf("t=%.2f pelvis y=%.1f z=%.1f vy=%.0f capsule=%.1f | L y=%.1f z=%.1f %s tgt=%.1f | R y=%.1f "
                        "z=%.1f %s tgt=%.1f | root=%.0f,%.0f\n",
                (i + 1) / 60.0f, sim.bodyPosition(sim.pelvis()).GetY(), sim.bodyPosition(sim.pelvis()).GetZ(),
                sim.bodyVelocity(sim.pelvis()).GetY(), sim.capsulePosition().GetY(),
                sim.bodyPosition(sim.feet()[0]).GetY(), sim.bodyPosition(sim.feet()[0]).GetZ(),
                feet[0].mSwinging ? "swing" : "plant", feet[0].mTarget.GetY(), sim.bodyPosition(sim.feet()[1]).GetY(),
                sim.bodyPosition(sim.feet()[1]).GetZ(), feet[1].mSwinging ? "swing" : "plant", feet[1].mTarget.GetY(),
                sim.rootForce().GetY(), sim.rootForce().GetZ());
        }
    }

    // The trained get-up network (run by name; RAGDOLL_GETUP_NET = its file):
    // from the four lying starts at fixed caps on the root's help, how many
    // stand, how high the pelvis gets, how much help it takes.
    TEST(RagdollCoreStrideSim, DISABLED_getUpNetworkByAssist)
    {
        const char* path = std::getenv("RAGDOLL_GETUP_NET");
        ASSERT_NE(path, nullptr) << "set RAGDOLL_GETUP_NET";
        std::ifstream file(path, std::ios::binary);
        std::uint32_t sizes[4] = {};
        file.read(reinterpret_cast<char*>(sizes), sizeof(sizes));
        ASSERT_TRUE(file);
        GetUpPolicy::Net net;
        net.mIn = static_cast<int>(sizes[0]);
        net.mOut = static_cast<int>(sizes[3]);
        std::vector<float> weights(net.size());
        file.read(reinterpret_cast<char*>(weights.data()), weights.size() * sizeof(float));
        ASSERT_TRUE(file);
        GetUpPolicy::gDataDir = RAGDOLLCORE_TEST_DATA_DIR;
        for (const float cap : { 0.3f, 0.25f, 0.2f, 0.17f, 0.15f, 0.1f, 0.0f })
        {
            int stood = 0;
            float pelvis = 0.0f, assist = 0.0f;
            for (int start = 0; start < 4; ++start)
            {
                const auto episode = GetUpPolicy::runEpisode(net, weights.data(), start, cap);
                stood += episode.mStood ? 1 : 0;
                pelvis += episode.mBestPelvis / 4.0f;
                assist += episode.mMeanAssist / 4.0f;
            }
            std::printf("cap %.2f: stood %d/4, best pelvis %.2f of standing, mean help %.2f\n", cap, stood, pelvis,
                assist);
        }
    }

    TEST(RagdollCoreStrideSim, aLimpBodyLaidDownStaysDown)
    {
        StrideSim::Settings settings;
        settings.mLyingRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -0.5f * 3.14159265f);
        StrideSim sim(settings);
        ASSERT_TRUE(sim.valid()) << sim.error();
        sim.setLimpTarget(sim.basePose(), 0.15f);
        for (int i = 0; i < 120; ++i)
            sim.step();
        EXPECT_LT(static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()), 0.5f * sim.standingPelvisHeight());
        EXPECT_LT(static_cast<float>(sim.bodyPosition(sim.head()).GetZ()), 0.5f * sim.standingPelvisHeight());
    }

    // R3 Movement (11-25, run by name): a run from a stand, a turn and a stop
    // at the walk, the run and a guard's charge, the capsule ramped as the
    // game ramps it. Per run: the time the pelvis takes to 80% of the asked
    // speed, the gap to the capsule (peak in the start, median once running),
    // how often the play log's RAGDOLL_BODY_BLOCKED (pelvis under 0.4 of the
    // asked speed for 0.25 s, once a second) would have been written, and
    // whether it fell. The 18:30 fight log had 112 of those in 2 minutes.
    TEST(RagdollCoreStrideSim, DISABLED_runStartTurnStop)
    {
        const char* shares = std::getenv("R3_SHARES");
        std::vector<float> moving{ 0.3f };
        if (shares)
        {
            moving.clear();
            for (const char* at = shares; *at;)
            {
                char* end = nullptr;
                moving.push_back(std::strtof(at, &end));
                if (end == at)
                    break;
                at = *end == ',' ? end + 1 : end;
            }
        }
        for (const float share : moving)
            for (const float acceleration : { 350.0f, 1400.0f })
                for (const float speed : { 127.0f, 230.0f, 350.0f, 470.0f })
                {
                    StrideSim::Settings settings;
                    settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                    settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                    settings.mCapsuleAcceleration = acceleration;
                    settings.mMovingStrength = share;
                    if (const char* catchUp = std::getenv("R3_CATCH_UP"))
                        std::sscanf(catchUp, "%f,%f,%f", &settings.mCatchUp[0], &settings.mCatchUp[1],
                            &settings.mCatchUp[2]);
                    StrideSim sim(settings);
                    ASSERT_TRUE(sim.valid());
                    for (int i = 0; i < 120; ++i)
                        sim.step();
                    float t80 = -1.0f, startPeak = 0.0f, turnPeak = 0.0f, stopPeak = 0.0f, lowest = 1e9f;
                    std::vector<float> running;
                    int records = 0;
                    float blockedFor = 0.0f, since = 1e9f;
                    JPH::RVec3 last = sim.bodyPosition(sim.pelvis());
                    JPH::Vec3 smoothed = JPH::Vec3::sZero();
                    JPH::Vec3 asked(0.0f, speed, 0.0f);
                    sim.setRequestVelocity(asked);
                    // 0-3 s run, 3-5 s turned 90 degrees, 5-6.5 s stopped.
                    for (int i = 0; i < 390; ++i)
                    {
                        if (i == 180)
                            sim.setRequestVelocity(asked = JPH::Vec3(speed, 0.0f, 0.0f));
                        if (i == 300)
                            sim.setRequestVelocity(asked = JPH::Vec3::sZero());
                        sim.step();
                        const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                        JPH::Vec3 step(pelvis - last);
                        step.SetZ(0.0f);
                        last = pelvis;
                        smoothed = smoothed * 0.65f + step * 60.0f * 0.35f;
                        lowest = std::min(lowest, static_cast<float>(pelvis.GetZ()));
                        JPH::Vec3 gap(pelvis - sim.capsulePosition());
                        gap.SetZ(0.0f);
                        const float t = static_cast<float>(i) / 60.0f;
                        if (i < 180)
                        {
                            if (t80 < 0.0f && smoothed.GetY() > 0.8f * speed)
                                t80 = t;
                            if (i < 90)
                                startPeak = std::max(startPeak, gap.Length());
                            else
                                running.push_back(gap.Length());
                        }
                        else if (i < 300)
                            turnPeak = std::max(turnPeak, gap.Length());
                        else
                            stopPeak = std::max(stopPeak, gap.Length());
                        // The play log's record, as root.inl writes it.
                        const JPH::Vec3 wish = asked;
                        since += 1.0f / 60.0f;
                        const float along = wish.Length() > 1.0f ? smoothed.Dot(wish.Normalized()) : 0.0f;
                        const bool blocked = wish.Length() > 60.0f && along < 0.4f * wish.Length();
                        blockedFor = blocked ? blockedFor + 1.0f / 60.0f : 0.0f;
                        if (blocked && blockedFor >= 0.25f && since >= 1.0f)
                        {
                            since = 0.0f;
                            ++records;
                        }
                    }
                    std::sort(running.begin(), running.end());
                    std::printf("share=%.2f accel=%.0f speed=%.0f: t80=%.2f s start gap peak=%.1f running gap "
                                "p50=%.1f turn peak=%.1f stop peak=%.1f records=%d lowest pelvis=%.1f%s\n",
                        share, acceleration, speed, t80, startPeak, running.empty() ? 0.0f : running[running.size() / 2],
                        turnPeak, stopPeak, records, lowest, lowest < 0.5f * sim.standingPelvisHeight() ? " FELL" : "");
                }
    }

    TEST(RagdollCoreStrideSim, HighSpeedRunningStaysUprightWithForwardFootReach)
    {
        for (const float speed : { 450.0f, 600.0f, 1100.0f, 3000.0f, 6000.0f })
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mCapsuleAcceleration = std::max(1400.0f, speed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            // The game's swing spring and planted-foot hold (OPENMW_RAGDOLL_PGC,
            // on in play): below 700 u/s the swing aims at a world-space
            // landing spot, and the leg motors alone lag it (the feet stayed
            // 7-11 u behind the pelvis at 450-600 u/s without the spring).
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();

            sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
            const int runSteps = speed >= 4000.0f ? 66 : 110;
            float lowestPelvis = 1e9f;
            float bestLeftAhead = -1e9f;
            float bestRightAhead = -1e9f;
            int leftStarts = 0;
            int rightStarts = 0;
            for (int i = 0; i < runSteps; ++i)
            {
                sim.step();
                const auto& out = sim.footfallOutput();
                if (out.mSwingStarted[0])
                    ++leftStarts;
                if (out.mSwingStarted[1])
                    ++rightStarts;
                const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                const auto footBodies = sim.feet();
                const JPH::RVec3 leftFoot = sim.bodyPosition(footBodies[0]);
                const JPH::RVec3 rightFoot = sim.bodyPosition(footBodies[1]);
                lowestPelvis = std::min(lowestPelvis, static_cast<float>(pelvis.GetZ()));
                if (i >= 24)
                {
                    const float lA = static_cast<float>(leftFoot.GetY() - pelvis.GetY());
                    const float rA = static_cast<float>(rightFoot.GetY() - pelvis.GetY());
                    bestLeftAhead = std::max(bestLeftAhead, lA);
                    bestRightAhead = std::max(bestRightAhead, rA);
                }
            }
            EXPECT_GT(lowestPelvis, 0.65f * sim.standingPelvisHeight()) << "speed=" << speed;
            EXPECT_GE(leftStarts, 2) << "speed=" << speed;
            EXPECT_GE(rightStarts, 2) << "speed=" << speed;
            EXPECT_GT(bestLeftAhead, 15.0f) << "speed=" << speed;
            EXPECT_GT(bestRightAhead, 15.0f) << "speed=" << speed;
        }
    }

    // Regression: running from Speed 90 through Speed 100, 120, and 200 with the
    // production PGC swing spring and planted-foot hold active must keep both legs
    // swinging cleanly ahead of the hips instead of pinning behind the pelvis above 360 u/s.
    TEST(RagdollCoreStrideSim, Speed90Through200WithSwingSpringAndStepHoldKeepForwardReach)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        for (const float speed : { 337.2f, 355.0f, 377.4f, 397.3f, 437.0f, 532.4f, 595.9f, 1100.0f })
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, speed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();

            sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
            float lowestPelvis = 1e9f;
            float bestLeftAhead = -1e9f;
            float bestRightAhead = -1e9f;
            int leftStarts = 0;
            int rightStarts = 0;
            for (int i = 0; i < 120; ++i)
            {
                sim.step();
                const auto& out = sim.footfallOutput();
                if (out.mSwingStarted[0])
                    ++leftStarts;
                if (out.mSwingStarted[1])
                    ++rightStarts;
                const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                const auto footBodies = sim.feet();
                const JPH::RVec3 leftFoot = sim.bodyPosition(footBodies[0]);
                const JPH::RVec3 rightFoot = sim.bodyPosition(footBodies[1]);
                lowestPelvis = std::min(lowestPelvis, static_cast<float>(pelvis.GetZ()));
                if (i >= 30)
                {
                    bestLeftAhead = std::max(bestLeftAhead, static_cast<float>(leftFoot.GetY() - pelvis.GetY()));
                    bestRightAhead = std::max(bestRightAhead, static_cast<float>(rightFoot.GetY() - pelvis.GetY()));
                }
            }
            EXPECT_GT(lowestPelvis, 0.65f * sim.standingPelvisHeight()) << "speed=" << speed;
            EXPECT_GE(leftStarts, 2) << "speed=" << speed;
            EXPECT_GE(rightStarts, 2) << "speed=" << speed;
            EXPECT_GT(bestLeftAhead, 18.0f) << "speed=" << speed;
            EXPECT_GT(bestRightAhead, 18.0f) << "speed=" << speed;
        }
    }

    // Regression: between Speed 70 and Speed 100 (302..355 u/s) the run cadence was
    // fixed at the table's single run row, so the planted foot had to cover more
    // ground than the leg reaches. Every lift was then forced early by the
    // behind-the-hip release instead of the gait clock, and the left/right rhythm
    // went uneven (0.41 s / 0.33 s at Speed 100). The cadence must rise with speed so
    // lifts stay on the clock and the two half-steps stay even.
    TEST(RagdollCoreStrideSim, Speed70Through100KeepEvenClockDrivenRunRhythm)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        float previousCycle = 1e9f;
        for (const float speed : { 302.0f, 320.0f, 337.2f, 355.0f, 372.0f })
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, speed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            int clockLifts = 0;
            int forcedLifts = 0;
            bool counting = false;
            settings.mTrace = [&](const std::string& line) {
                if (!counting || line.rfind("RAGDOLL_FOOTFALL_LIFT", 0) != 0)
                    return;
                if (line.find(" due=1") != std::string::npos || line.find(" crossed=1") != std::string::npos)
                    ++clockLifts;
                else
                    ++forcedLifts;
            };
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();

            sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
            int lastStart = -1;
            int lastSide = -1;
            float leftToRight = 0.0f;
            float rightToLeft = 0.0f;
            int leftToRightCount = 0;
            int rightToLeftCount = 0;
            float cycle = 0.0f;
            float peakFoot = -1e9f;
            float lowestPelvis = 1e9f;
            for (int i = 0; i < 390; ++i)
            {
                counting = i >= 90;
                sim.step();
                if (!counting)
                    continue;
                const auto& out = sim.footfallOutput();
                cycle = out.mGaitCycle;
                const auto footBodies = sim.feet();
                for (std::size_t side = 0; side < 2; ++side)
                {
                    peakFoot = std::max(peakFoot, static_cast<float>(sim.bodyPosition(footBodies[side]).GetZ()));
                    if (!out.mSwingStarted[side])
                        continue;
                    if (lastStart >= 0 && lastSide != static_cast<int>(side))
                    {
                        if (lastSide == 0)
                        {
                            leftToRight += static_cast<float>(i - lastStart);
                            ++leftToRightCount;
                        }
                        else
                        {
                            rightToLeft += static_cast<float>(i - lastStart);
                            ++rightToLeftCount;
                        }
                    }
                    lastStart = i;
                    lastSide = static_cast<int>(side);
                }
                lowestPelvis = std::min(lowestPelvis, static_cast<float>(sim.bodyPosition(sim.pelvis()).GetZ()));
            }
            ASSERT_GE(leftToRightCount, 4) << "speed=" << speed;
            ASSERT_GE(rightToLeftCount, 4) << "speed=" << speed;
            const float meanLeftToRight = leftToRight / static_cast<float>(leftToRightCount);
            const float meanRightToLeft = rightToLeft / static_cast<float>(rightToLeftCount);
            // Even half-steps: the two intervals differ by under 2 simulation steps (1/30 s).
            EXPECT_LT(std::abs(meanLeftToRight - meanRightToLeft), 2.0f)
                << "speed=" << speed << " left_to_right=" << meanLeftToRight << " right_to_left=" << meanRightToLeft;
            // Lifts follow the gait clock; the behind-the-hip release is the exception.
            EXPECT_LE(forcedLifts * 3, clockLifts + forcedLifts)
                << "speed=" << speed << " clock=" << clockLifts << " forced=" << forcedLifts;
            // Cadence never slows as speed rises, and the run stays a readable run:
            // at most ~3.6 steps/s by 372 u/s, feet still lift, pelvis stays up.
            EXPECT_LE(cycle, previousCycle + 1e-3f) << "speed=" << speed;
            EXPECT_GT(cycle, 0.55f) << "speed=" << speed;
            EXPECT_GT(peakFoot, 24.0f) << "speed=" << speed;
            EXPECT_GT(lowestPelvis, 0.85f * sim.standingPelvisHeight()) << "speed=" << speed;
            previousCycle = cycle;
        }
    }

    // Speed 200 (532.4 u/s) must produce long athletic alternating strides in real Jolt
    // physics (wide front reach + extended rear push-off, Olympic sprint cadence ~3.5-5 steps/s,
    // controlled dual-airborne flight fraction, and upright pelvis) instead of frantic micro-chops.
    TEST(RagdollCoreStrideSim, Speed200ProducesLongAthleticAlternatingStrides)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        constexpr float speed = 532.44f;
        StrideSim::Settings settings;
        settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
        settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
        settings.mProfile = gameProfile;
        settings.mCapsuleAcceleration = speed * 4.5f;
        settings.mGameFootGrip = true;
        settings.mGameContacts = true;
        settings.mGameRootSupport = true;
        settings.mSwingFeedForward = true;
        settings.mGameSwingSpringFrequency = 6.0f;
        settings.mGameStepHold = true;
        settings.mFootfall.mRunSwingDamping = 0.75f;
        settings.mFootfall.mRunSwingStiffness = 1.35f;
        settings.mFootfall.mFootLevel = 1.0f;
        StrideSim sim(settings);
        ASSERT_TRUE(sim.valid()) << sim.error();
        for (int i = 0; i < 60; ++i)
            sim.step();

        sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
        float lowestPelvis = 1e9f;
        float bestLeftAhead = -1e9f;
        float bestRightAhead = -1e9f;
        float bestLeftBehind = -1e9f;
        float bestRightBehind = -1e9f;
        int leftStarts = 0;
        int rightStarts = 0;
        int dualSwingFrames = 0;
        int measuredFrames = 0;
        for (int i = 0; i < 150; ++i)
        {
            sim.step();
            const auto& out = sim.footfallOutput();
            const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
            const auto footBodies = sim.feet();
            const JPH::RVec3 leftFoot = sim.bodyPosition(footBodies[0]);
            const JPH::RVec3 rightFoot = sim.bodyPosition(footBodies[1]);
            lowestPelvis = std::min(lowestPelvis, static_cast<float>(pelvis.GetZ()));
            if (i >= 30)
            {
                ++measuredFrames;
                if (out.mSwingStarted[0])
                    ++leftStarts;
                if (out.mSwingStarted[1])
                    ++rightStarts;
                if (out.mSwinging[0] && out.mSwinging[1])
                    ++dualSwingFrames;
                const float lAlong = static_cast<float>(leftFoot.GetY() - pelvis.GetY());
                const float rAlong = static_cast<float>(rightFoot.GetY() - pelvis.GetY());
                bestLeftAhead = std::max(bestLeftAhead, lAlong);
                bestRightAhead = std::max(bestRightAhead, rAlong);
                bestLeftBehind = std::max(bestLeftBehind, -lAlong);
                bestRightBehind = std::max(bestRightBehind, -rAlong);
            }
        }
        const float dualSwingShare = static_cast<float>(dualSwingFrames) / std::max(1, measuredFrames);
        std::printf("SPEED200_STRIDES: L=%.1f..+%.1f R=%.1f..+%.1f starts=%d,%d dual_air=%.2f low_pelvis=%.1f\n",
            -bestLeftBehind, bestLeftAhead, -bestRightBehind, bestRightAhead, leftStarts, rightStarts,
            dualSwingShare, lowestPelvis);
        EXPECT_GT(lowestPelvis, 0.72f * sim.standingPelvisHeight());
        EXPECT_GE(leftStarts, 3);
        EXPECT_GE(rightStarts, 3);
        EXPECT_LE(leftStarts + rightStarts, 11);
        // Kimodo run lead at 532 u/s is ~22-24 u ahead of pelvis with ~50 u rear push-off
        // (75+ u total athletic stride); keep > 24 u ahead on both legs without relying on
        // the > 640 u/s runSwingSpring ramp firing on transient pelvis bounces.
        EXPECT_GT(bestLeftAhead, 24.0f);
        EXPECT_GT(bestRightAhead, 24.0f);
        // The run rows' sprint (Kimodo, 6 m/s): a stance share of 0.21, so both
        // feet are off the floor for some 0.6 of the cycle, and the foot leaves
        // the floor near the hip (10-17 u behind it at its furthest). The
        // 360 u/s reshaping this test was written for (stance share 0.385,
        // 22 u behind) skimmed the floor at this speed: peak lift 8-14 u, the
        // hips at 0.91-0.95 of standing.
        EXPECT_GT(bestLeftBehind, 8.0f);
        EXPECT_GT(bestRightBehind, 8.0f);
        EXPECT_LT(dualSwingShare, 0.72f);
    }

    // The run by speed on the game's own running root (run bob, walk support,
    // swing spring, planted-foot hold). Without the bob and the support the body
    // hovers and every number looks clean. Regression (2026-12-14, Speed 130 and
    // up "breaks"): the reference swing path ended at 460 u/s and the foot hold
    // at 480, and the planted foot slid at 0.26-0.40 of the body's speed from
    // there (0.08-0.12 below). As a sweep:
    //     RUN_SWEEP_SPEEDS="450 460" RUN_SWEEP_BOUND=<0..1> RUN_SWEEP_TABLE=<cfg>
    //         ragdollcore-tests --gtest_filter=*plantedFeetHoldAtEveryRunSpeed
    TEST(RagdollCoreStrideSim, plantedFeetHoldAtEveryRunSpeed)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        const char* table = std::getenv("RUN_SWEEP_TABLE");
        const char* bound = std::getenv("RUN_SWEEP_BOUND");
        // Speed 100, 120, 130, 140, 160 and 200 with Athletics 100.
        std::vector<float> speeds{ 397.3f, 437.0f, 456.9f, 476.8f, 516.0f, 595.9f };
        if (const char* text = std::getenv("RUN_SWEEP_SPEEDS"))
        {
            speeds.clear();
            std::istringstream in(text);
            for (float value = 0.0f; in >> value;)
                speeds.push_back(value);
        }
        for (const float speed : speeds)
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = table ? table : std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, speed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            if (const char* bf = std::getenv("RUN_SWEEP_BASE_FREQ"))
                settings.mGameSwingSpringFrequency = static_cast<float>(std::atof(bf));
            if (const char* sp = std::getenv("RUN_SWEEP_SPRING"))
            {
                float freq = 6.0f, cap = 3.0f;
                if (std::sscanf(sp, "%f,%f", &freq, &cap) == 2)
                    settings.mGameSwingSpringOverride = SwingSpringSettings{ freq, 1.0f, cap };
            }
            settings.mGameStepHold = true;
            settings.mWalkSupport = 0.6f;
            settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            if (bound)
                settings.mFootfall.mBound = static_cast<float>(std::atof(bound));
            int clockLifts = 0;
            int forcedLifts = 0;
            bool counting = false;
            int traceBudget = std::getenv("RUN_SWEEP_TRACE") ? 30 : 0;
            settings.mTrace = [&](const std::string& line) {
                if (counting && traceBudget > 0 && line.rfind("RAGDOLL_FOOTFALL side=0 ", 0) == 0)
                {
                    std::printf("  %s\n", line.c_str());
                    --traceBudget;
                }
                if (!counting || line.rfind("RAGDOLL_FOOTFALL_LIFT", 0) != 0)
                    return;
                if (line.find(" due=1") != std::string::npos || line.find(" crossed=1") != std::string::npos)
                    ++clockLifts;
                else
                    ++forcedLifts;
            };
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();
            sim.setRequestVelocity(JPH::Vec3(0.0f, speed, 0.0f));
            const float standing = sim.standingPelvisHeight();
            float cycle = 0.0f, duty = 0.0f, pelvisLow = 1e9f, pelvisSum = 0.0f, tilt = 0.0f;
            const JPH::Vec3 pelvisLocalUp = sim.bodyRotation(sim.pelvis()).Conjugated() * JPH::Vec3::sAxisZ();
            float pitchMin = 1e9f, pitchMax = -1e9f, prevPitch = 0.0f, maxPitchRate = 0.0f;
            float stridePitchMin = 1e9f, stridePitchMax = -1e9f;
            std::vector<float> stridePitchP2P;
            bool hasPrevPitch = false;
            std::array<float, 2> ahead{ -1e9f, -1e9f }, behind{ -1e9f, -1e9f }, lastStart{ -1.0f, -1.0f };
            std::array<float, 2> swingPeak{ 0.0f, 0.0f };
            std::array<bool, 2> wasSwinging{ false, false };
            std::array<double, 2> previousY{ 0.0, 0.0 };
            float slide = 0.0f, plantedHeight = 0.0f, peakSum = 0.0f, missSum = 0.0f;
            int planted = 0, peaks = 0, frames = 0, starts = 0, misses = 0;
            std::array<float, 2> half{ 0.0f, 0.0f };
            std::array<int, 2> halfCount{ 0, 0 };
            for (int i = 0; i < 690; ++i)
            {
                counting = i >= 150;
                sim.step();
                const auto& out = sim.footfallOutput();
                const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                const auto footBodies = sim.feet();
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const JPH::RVec3 foot = sim.bodyPosition(footBodies[side]);
                    if (counting)
                    {
                        ahead[side] = std::max(ahead[side], static_cast<float>(foot.GetY() - pelvis.GetY()));
                        behind[side] = std::max(behind[side], static_cast<float>(pelvis.GetY() - foot.GetY()));
                        if (!out.mSwinging[side] && !wasSwinging[side])
                        {
                            slide += static_cast<float>(std::abs(foot.GetY() - previousY[side])) * 60.0f;
                            plantedHeight += static_cast<float>(foot.GetZ());
                            ++planted;
                        }
                        if (out.mSwinging[side])
                            swingPeak[side] = std::max(swingPeak[side], static_cast<float>(foot.GetZ()));
                        if (wasSwinging[side] && !out.mSwinging[side])
                        {
                            peakSum += swingPeak[side];
                            ++peaks;
                            swingPeak[side] = 0.0f;
                            missSum += static_cast<float>(foot.GetY() - pelvis.GetY());
                            ++misses;
                        }
                        if (out.mSwingStarted[side])
                        {
                            ++starts;
                            if (lastStart[1 - side] >= 0.0f)
                            {
                                half[side] += static_cast<float>(i) - lastStart[1 - side];
                                ++halfCount[side];
                            }
                            lastStart[side] = static_cast<float>(i);
                            lastStart[1 - side] = -1.0f;
                        }
                    }
                    wasSwinging[side] = out.mSwinging[side];
                    previousY[side] = foot.GetY();
                }
                if (!counting)
                    continue;
                cycle = out.mGaitCycle;
                duty = out.mGaitDuty;
                ++frames;
                pelvisLow = std::min(pelvisLow, static_cast<float>(pelvis.GetZ()));
                pelvisSum += static_cast<float>(pelvis.GetZ());
                const JPH::Vec3 up = JPH::Vec3(sim.bodyPosition(sim.head()) - pelvis).Normalized();
                tilt += std::acos(std::clamp(up.GetZ(), -1.0f, 1.0f)) * 57.2958f;
                const JPH::Vec3 pelUp = sim.bodyRotation(sim.pelvis()) * pelvisLocalUp;
                const float pitchDeg = std::atan2(pelUp.GetY(), pelUp.GetZ()) * 57.2958f;
                pitchMin = std::min(pitchMin, pitchDeg);
                pitchMax = std::max(pitchMax, pitchDeg);
                stridePitchMin = std::min(stridePitchMin, pitchDeg);
                stridePitchMax = std::max(stridePitchMax, pitchDeg);
                if (out.mSwingStarted[0] && stridePitchMax > stridePitchMin)
                {
                    stridePitchP2P.push_back(stridePitchMax - stridePitchMin);
                    stridePitchMin = pitchDeg;
                    stridePitchMax = pitchDeg;
                }
                if (hasPrevPitch)
                    maxPitchRate = std::max(maxPitchRate, std::abs(pitchDeg - prevPitch) * 60.0f);
                prevPitch = pitchDeg;
                hasPrevPitch = true;
            }
            float pitchMed = pitchMax > pitchMin ? pitchMax - pitchMin : 0.0f;
            if (!stridePitchP2P.empty())
            {
                std::sort(stridePitchP2P.begin(), stridePitchP2P.end());
                pitchMed = stridePitchP2P[stridePitchP2P.size() / 2];
            }
            std::printf("RUN speed=%6.1f cycle=%.3f duty=%.3f steps_s=%.2f clock=%d forced=%d slide=%.2f planted_z=%.1f "
                        "land_ahead=%5.1f ahead=%.0f,%.0f behind=%.0f,%.0f lift=%.1f half=%.1f,%.1f hip=%.3f low=%.3f "
                        "tilt=%.1f pitch_med=%.1f pitch_max=%.1f pitch_rate=%.0f\n",
                speed, cycle, duty, starts / (frames / 60.0f), clockLifts, forcedLifts,
                planted ? slide / planted / speed : -1.0f, planted ? plantedHeight / planted : -1.0f,
                misses ? missSum / misses : 0.0f, ahead[0], ahead[1], behind[0], behind[1], peaks ? peakSum / peaks : 0.0f,
                halfCount[0] ? half[0] / halfCount[0] : 0.0f, halfCount[1] ? half[1] / halfCount[1] : 0.0f,
                pelvisSum / frames / standing, pelvisLow / standing, tilt / frames,
                pitchMed, pitchMax > pitchMin ? pitchMax - pitchMin : 0.0f, maxPitchRate);
            if (std::getenv("RUN_SWEEP_SPEEDS"))
                continue;
            ASSERT_GT(planted, 0) << "speed=" << speed;
            EXPECT_LT(slide / planted / speed, 0.18f) << "speed=" << speed;
            EXPECT_LE(forcedLifts, 2) << "speed=" << speed;
            EXPECT_GT(pelvisLow, 0.8f * standing) << "speed=" << speed;
        }
    }

    // High-speed turning & sharp cuts: verifies that continuous mouse-steered
    // curves (90 deg/s, 150 deg/s) and sudden 90-degree cuts at boosted and
    // superhuman speeds (400..1200 u/s) keep legs uncrossed, hips upright, and
    // strides clean without rear drag or frantic forced lifts.
    TEST(RagdollCoreStrideSim, highSpeedTurningKeepsCleanLegs)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        struct Case
        {
            const char* mName;
            float mSpeed;
            float mYawRateRad; // continuous mouse turn rate; 0 = sharp cut test
            float mCutDeg;
        };
        const std::vector<Case> cases{
            { "curve90_400", 400.0f, 1.57f, 0.0f },
            { "curve120_550", 550.0f, 2.09f, 0.0f },
            { "curve120_750", 750.0f, 2.09f, 0.0f },
            { "curve150_950", 950.0f, 2.62f, 0.0f },
            { "curve120_1200", 1200.0f, 2.09f, 0.0f },
            { "cut90_550", 550.0f, 0.0f, 90.0f },
            { "cut90_850", 850.0f, 0.0f, 90.0f },
        };
        const bool sweepOnly = std::getenv("TURN_SWEEP") != nullptr;
        for (const Case& c : cases)
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, c.mSpeed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mWalkSupport = 0.6f;
            settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            int clockLifts = 0;
            int forcedLifts = 0;
            bool counting = false;
            settings.mTrace = [&](const std::string& line) {
                if (!counting || line.rfind("RAGDOLL_FOOTFALL_LIFT", 0) != 0)
                    return;
                if (line.find(" due=1") != std::string::npos || line.find(" crossed=1") != std::string::npos)
                    ++clockLifts;
                else
                    ++forcedLifts;
            };
            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();
            const float standing = sim.standingPelvisHeight();
            float yaw = 0.0f;
            float pelvisLow = 1e9f, tiltSum = 0.0f, tiltMax = 0.0f;
            float minSep = 1e9f, maxOutLat = 0.0f, maxBehind = 0.0f, maxAhead = -1e9f;
            std::array<float, 2> sideMaxLat{ 0.0f, 0.0f }, sideAhead{ -1e9f, -1e9f }, sideBehind{ 0.0f, 0.0f };
            float peakLiftSum = 0.0f, plantedZSum = 0.0f;
            int crossFrames = 0, deepCrossFrames = 0, frames = 0, peaks = 0, planted = 0;
            std::array<float, 2> swingPeak{ 0.0f, 0.0f };
            std::array<bool, 2> wasSwinging{ false, false };

            for (int i = 0; i < 510; ++i)
            {
                if (i >= 150)
                {
                    if (c.mYawRateRad != 0.0f)
                        yaw += c.mYawRateRad / 60.0f;
                    else if (i == 180 || i == 300 || i == 420)
                        yaw += c.mCutDeg * 3.14159265f / 180.0f;
                }
                const JPH::Vec3 fwd(std::sin(yaw), std::cos(yaw), 0.0f);
                const JPH::Vec3 leftDir(-fwd.GetY(), fwd.GetX(), 0.0f);
                sim.setFacing(yaw);
                sim.setRequestVelocity(fwd * c.mSpeed);
                counting = i >= 150;
                sim.step();
                const auto& out = sim.footfallOutput();
                const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                const auto footBodies = sim.feet();
                const JPH::RVec3 fL = sim.bodyPosition(footBodies[0]);
                const JPH::RVec3 fR = sim.bodyPosition(footBodies[1]);
                if (counting)
                {
                    ++frames;
                    pelvisLow = std::min(pelvisLow, static_cast<float>(pelvis.GetZ()));
                    const JPH::Vec3 up = JPH::Vec3(sim.bodyPosition(sim.head()) - pelvis).Normalized();
                    const float deg = std::acos(std::clamp(up.GetZ(), -1.0f, 1.0f)) * 57.2958f;
                    tiltSum += deg;
                    tiltMax = std::max(tiltMax, deg);
                    // Lateral separation along current heading's left vector:
                    // positive = left foot stays left of right foot; negative = crossed/scissored!
                    const float sep = JPH::Vec3(fL - fR).Dot(leftDir);
                    minSep = std::min(minSep, sep);
                    if (sep < 0.0f)
                        ++crossFrames;
                    if (sep < -6.0f)
                    {
                        ++deepCrossFrames;
                        if (std::getenv("TURN_SWEEP_TRACE"))
                            std::printf("  CROSS %s i=%d sep=%.1f sw=%d,%d L=(%.0f,%.0f) R=(%.0f,%.0f)\n", c.mName, i, sep,
                                out.mSwinging[0] ? 1 : 0, out.mSwinging[1] ? 1 : 0,
                                JPH::Vec3(fL - pelvis).Dot(fwd), JPH::Vec3(fL - pelvis).Dot(leftDir),
                                JPH::Vec3(fR - pelvis).Dot(fwd), JPH::Vec3(fR - pelvis).Dot(leftDir));
                    }
                    for (std::size_t side = 0; side < 2; ++side)
                    {
                        const JPH::RVec3 foot = side == 0 ? fL : fR;
                        const JPH::Vec3 rel = JPH::Vec3(foot - pelvis);
                        const float along = rel.Dot(fwd);
                        const float lat = std::abs(rel.Dot(leftDir));
                        maxAhead = std::max(maxAhead, along);
                        maxBehind = std::max(maxBehind, -along);
                        maxOutLat = std::max(maxOutLat, lat);
                        sideAhead[side] = std::max(sideAhead[side], along);
                        sideBehind[side] = std::max(sideBehind[side], -along);
                        sideMaxLat[side] = std::max(sideMaxLat[side], lat);
                        if (!out.mSwinging[side] && !wasSwinging[side])
                        {
                            plantedZSum += static_cast<float>(foot.GetZ());
                            ++planted;
                        }
                        if (out.mSwinging[side])
                            swingPeak[side] = std::max(swingPeak[side], static_cast<float>(foot.GetZ()));
                        if (wasSwinging[side] && !out.mSwinging[side])
                        {
                            peakLiftSum += swingPeak[side];
                            ++peaks;
                            swingPeak[side] = 0.0f;
                        }
                    }
                }
                for (std::size_t side = 0; side < 2; ++side)
                    wasSwinging[side] = out.mSwinging[side];
            }
            std::printf("TURN %-14s speed=%6.1f clock=%2d forced=%2d cross=%3d deep=%3d minSep=%5.1f maxLat=%4.1f "
                        "in(a=%.0f,b=%.0f,l=%.1f) out(a=%.0f,b=%.0f,l=%.1f) lift=%4.1f plantZ=%4.1f low=%.3f tilt=%4.1f/%4.1f\n",
                c.mName, c.mSpeed, clockLifts, forcedLifts, crossFrames, deepCrossFrames, minSep, maxOutLat,
                sideAhead[0], sideBehind[0], sideMaxLat[0], sideAhead[1], sideBehind[1], sideMaxLat[1],
                peaks ? peakLiftSum / peaks : 0.0f, planted ? plantedZSum / planted : -1.0f,
                pelvisLow / standing, tiltSum / std::max(1, frames), tiltMax);
            if (sweepOnly)
                continue;
            EXPECT_GT(pelvisLow, 0.78f * standing) << c.mName;
            // Continuous mouse-steered curves must keep zero deep crossovers and
            // compact lateral tracks; sudden 90-degree cuts allow brief momentum
            // splay while the capsule redirects without tangling the legs.
            const bool isCut = c.mYawRateRad == 0.0f;
            EXPECT_LT(deepCrossFrames, isCut ? 12 : 3) << c.mName;
            EXPECT_LT(maxOutLat, isCut ? 56.0f : 36.0f) << c.mName;
            EXPECT_LT(tiltMax, 38.0f) << c.mName;
        }
    }

    // Off-axis running benchmark & regression (all 7 off-axis directions:
    // +-45 diagonal, +-90 strafe, +-135 back-diagonal, 180 backpedal).
    // Supports RUN_SWEEP_TABLE=<cfg> for clean A/B gait-table comparisons.
    TEST(RagdollCoreStrideSim, offAxisRunningKeepsCleanLegs)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
        }
        const char* table = std::getenv("RUN_SWEEP_TABLE");
        const bool sweepOnly = table != nullptr;
        const std::vector<int> angles{ -135, -90, -45, 45, 90, 135, 180 };
        const std::vector<float> speeds{ 320.0f, 450.0f };
        constexpr float pi = 3.14159265f;
        for (const int deg : angles)
        {
            for (const float speed : speeds)
            {
                StrideSim::Settings settings;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                settings.mGaitTablePath = table ? table : std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                settings.mProfile = gameProfile;
                settings.mCapsuleAcceleration = std::max(1400.0f, speed * 4.5f);
                settings.mGameFootGrip = true;
                settings.mGameContacts = true;
                settings.mGameRootSupport = true;
                settings.mSwingFeedForward = true;
                settings.mGameSwingSpringFrequency = 6.0f;
                settings.mGameStepHold = true;
                settings.mWalkSupport = 0.6f;
                settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
                settings.mFootfall.mRunSwingDamping = 0.75f;
                settings.mFootfall.mRunSwingStiffness = 1.35f;
                settings.mFootfall.mFootLevel = 1.0f;
                settings.mFootfall.mSideGait = 1.0f;
                int clockLifts = 0;
                int forcedLifts = 0;
                bool counting = false;
                settings.mTrace = [&](const std::string& line) {
                    if (!counting || line.rfind("RAGDOLL_FOOTFALL_LIFT", 0) != 0)
                        return;
                    if (line.find(" due=1") != std::string::npos || line.find(" crossed=1") != std::string::npos)
                        ++clockLifts;
                    else
                        ++forcedLifts;
                };
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid()) << sim.error();
                for (int i = 0; i < 60; ++i)
                    sim.step();
                const float rad = static_cast<float>(deg) * pi / 180.0f;
                // OpenMW yaw = 0 faces +Y; left = -X; travelAngle = atan2(cmd.left, cmd.fwd)
                // => cmd = fwd * cos(rad) + left * sin(rad) = (-sin(rad), cos(rad), 0)
                const JPH::Vec3 dir(-std::sin(rad), std::cos(rad), 0.0f);
                const JPH::Vec3 leftDir(-1.0f, 0.0f, 0.0f);
                sim.setFacing(0.0f);
                sim.setRequestVelocity(dir * speed);
                const float standing = sim.standingPelvisHeight();
                float pelvisLow = 1e9f, tiltSum = 0.0f, tiltMax = 0.0f;
                float slide = 0.0f, plantedZSum = 0.0f, liftSum = 0.0f;
                int planted = 0, peaks = 0, frames = 0, crossFrames = 0;
                std::array<float, 2> swingPeak{ 0.0f, 0.0f };
                std::array<bool, 2> wasSwinging{ false, false };
                std::array<JPH::RVec3, 2> prevFoot{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
                const JPH::Vec3 fwdDir(0.0f, 1.0f, 0.0f);
                for (int i = 0; i < 420; ++i)
                {
                    counting = i >= 120;
                    sim.step();
                    const auto& out = sim.footfallOutput();
                    const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                    const auto footBodies = sim.feet();
                    const JPH::RVec3 fL = sim.bodyPosition(footBodies[0]);
                    const JPH::RVec3 fR = sim.bodyPosition(footBodies[1]);
                    if (counting)
                    {
                        ++frames;
                        pelvisLow = std::min(pelvisLow, static_cast<float>(pelvis.GetZ()));
                        const JPH::Vec3 up = JPH::Vec3(sim.bodyPosition(sim.head()) - pelvis).Normalized();
                        const float tDeg = std::acos(std::clamp(up.GetZ(), -1.0f, 1.0f)) * 57.2958f;
                        tiltSum += tDeg;
                        tiltMax = std::max(tiltMax, tDeg);
                        const JPH::Vec3 fDiff(fL - fR);
                        if (fDiff.Dot(leftDir) < -2.0f && std::abs(fDiff.Dot(fwdDir)) < 9.0f)
                            ++crossFrames;
                        for (std::size_t side = 0; side < 2; ++side)
                        {
                            const JPH::RVec3 foot = side == 0 ? fL : fR;
                            if (!out.mSwinging[side] && !wasSwinging[side])
                            {
                                const JPH::Vec3 df(foot - prevFoot[side]);
                                slide += std::hypot(df.GetX(), df.GetY()) * 60.0f;
                                plantedZSum += static_cast<float>(foot.GetZ());
                                ++planted;
                            }
                            if (out.mSwinging[side])
                                swingPeak[side] = std::max(swingPeak[side], static_cast<float>(foot.GetZ()));
                            if (wasSwinging[side] && !out.mSwinging[side])
                            {
                                liftSum += swingPeak[side];
                                ++peaks;
                                swingPeak[side] = 0.0f;
                            }
                        }
                    }
                    prevFoot = { fL, fR };
                    wasSwinging = { out.mSwinging[0], out.mSwinging[1] };
                }
                std::printf("OFFAXIS ang=%4d spd=%5.1f clock=%2d forced=%2d slide=%.2f plantZ=%4.1f lift=%4.1f "
                            "cross=%3d low=%.3f tilt=%4.1f/%4.1f\n",
                    deg, speed, clockLifts, forcedLifts, planted ? slide / planted / speed : -1.0f,
                    planted ? plantedZSum / planted : -1.0f, peaks ? liftSum / peaks : 0.0f,
                    crossFrames, pelvisLow / standing, tiltSum / std::max(1, frames), tiltMax);
                if (sweepOnly)
                    continue;
                EXPECT_LE(forcedLifts, 2) << "ang=" << deg << " spd=" << speed;
                EXPECT_GT(pelvisLow, 0.72f * standing) << "ang=" << deg << " spd=" << speed;
                EXPECT_LT(tiltMax, 42.0f) << "ang=" << deg << " spd=" << speed;
            }
        }
    }

    // Walking sideways and diagonally (film of 22 Dec, 11:08: both feet 40-60 u behind the hips and
    // the hips 20 u low): the feet stay under the body and the body stays up, at walking speeds.
    TEST(RagdollCoreStrideSim, offAxisWalkingKeepsFeetUnderTheHips)
    {
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            const auto drive = [&](float frequency, float damping) {
                body.mConstraint->mMotor.mFrequency = frequency;
                body.mConstraint->mMotor.mDamping = damping;
            };
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
                drive(16.0f, 6.0f);
            else if (body.mName == "left_calf" || body.mName == "right_calf")
                drive(12.0f, 4.0f);
            else if (body.mName == "left_foot" || body.mName == "right_foot")
                drive(8.0f, 2.0f);
        }
        constexpr float pi = 3.14159265f;
        for (const int deg : { -135, -90, -60, -45, 0, 45, 60, 90, 135, 180 })
        {
            for (const float speed : { 100.0f, 138.0f, 180.0f })
            {
                StrideSim::Settings settings;
                settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
                settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
                settings.mProfile = gameProfile;
                settings.mCapsuleAcceleration = 1400.0f;
                settings.mGameFootGrip = true;
                settings.mGameContacts = true;
                settings.mGameRootSupport = true;
                settings.mSwingFeedForward = true;
                settings.mGameSwingSpringFrequency = 6.0f;
                settings.mGameStepHold = true;
                settings.mWalkSupport = 0.6f;
                settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
                settings.mFootfall.mFootLevel = 1.0f;
                settings.mFootfall.mSideGait = 1.0f;
                settings.mFootfall.mSideWalk = FootfallSettings::fromEnvironment().mSideWalk;
                StrideSim sim(settings);
                ASSERT_TRUE(sim.valid()) << sim.error();
                for (int i = 0; i < 60; ++i)
                    sim.step();
                const float rad = static_cast<float>(deg) * pi / 180.0f;
                const JPH::Vec3 dir(-std::sin(rad), std::cos(rad), 0.0f);
                sim.setFacing(0.0f);
                sim.setRequestVelocity(dir * speed);
                const float standing = sim.standingPelvisHeight();
                float low = 1e9f, sum = 0.0f, behind = 0.0f, ahead = 0.0f;
                int frames = 0;
                std::array<int, 2> steps{ 0, 0 };
                std::array<bool, 2> was{ false, false };
                for (int i = 0; i < 360; ++i)
                {
                    sim.step();
                    const auto& out = sim.footfallOutput();
                    if (i >= 90)
                    {
                        const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                        const auto feet = sim.feet();
                        low = std::min(low, static_cast<float>(pelvis.GetZ()));
                        ++frames;
                        for (std::size_t side = 0; side < 2; ++side)
                        {
                            const float along = JPH::Vec3(sim.bodyPosition(feet[side]) - pelvis).Dot(dir);
                            sum += 0.5f * along;
                            behind = std::min(behind, along);
                            ahead = std::max(ahead, along);
                            if (out.mSwinging[side] && !was[side])
                                ++steps[side];
                        }
                    }
                    was = { out.mSwinging[0], out.mSwinging[1] };
                }
                const float mean = sum / std::max(1, frames);
                std::printf("OFFWALK ang=%4d spd=%5.1f steps=%2d/%2d mean=%5.1f behind=%5.1f ahead=%4.1f low=%.3f\n", deg,
                    speed, steps[0], steps[1], mean, behind, ahead, low / standing);
                // Straight back at a jog dips to 0.75 with the old gait too (no sideways part).
                EXPECT_GT(low, (deg == 180 ? 0.72f : 0.80f) * standing) << "ang=" << deg << " spd=" << speed;
                EXPECT_GT(mean, -16.0f) << "ang=" << deg << " spd=" << speed;
            }
        }
    }

    // High-speed sprint benchmark (745, 980, 1109 u/s): verifies grounded
    // non-skating stances, sprinter cadence (2.9-3.5 steps/leg/s), 45-60% dual
    // flight, clean touchdown/liftoff reach (+30..42 ahead, -40..-48 behind),
    // pelvis flight bounce (4-8 u), and steady forward trunk lean (12-22 deg).
    TEST(RagdollCoreStrideSim, highSpeedSprintKeepsGroundedAthleticStrides)
    {
        // The sprinter's gait over its limit in the game too (_SPRINT_TOP, 1,010 u/s there).
        struct SprintTop
        {
            SprintTop()
            {
                setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", std::string("1350"));
                refreshTuning();
            }
            ~SprintTop()
            {
                setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", std::nullopt);
                refreshTuning();
            }
        } sprintTop;
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
            else if (body.mName == "spine" || body.mName == "spine1" || body.mName == "spine2")
            {
                body.mConstraint->mMotor.mFrequency = 28.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
                body.mConstraint->mMotor.mMaximumTorque *= 3.0f;
            }
            else if (body.mName == "neck" || body.mName == "head")
            {
                body.mConstraint->mMotor.mFrequency = 80.0f;
                body.mConstraint->mMotor.mDamping = 8.0f;
                body.mConstraint->mMotor.mMaximumTorque *= 4.0f;
            }
        }
        struct Case
        {
            float mSpeed;
            float mMaxSlide;
        };
        const std::vector<Case> cases{
            { 745.0f, 120.0f },
            { 980.0f, 200.0f },
            { 1109.0f, 250.0f },
        };
        float prevStepsPerLeg = 0.0f;
        for (const Case& c : cases)
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, c.mSpeed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mWalkSupport = 0.6f;
            settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
            settings.mFootfall = FootfallSettings::fromEnvironment();
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            settings.mFootfall.mCrouch = { 3.0f, 4.5f, 1.8f };
            settings.mFootfall.mCushion = { 2.5f, 0.16f, 0.22f };

            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();
            sim.setRequestVelocity(JPH::Vec3(0.0f, c.mSpeed, 0.0f));
            const float standing = sim.standingPelvisHeight();

            int frames = 0;
            int dualAirFrames = 0;
            std::array<int, 2> swingStarts{ 0, 0 };
            std::array<int, 2> stanceTicks{ 0, 0 };
            std::array<int, 2> stanceRuns{ 0, 0 };
            std::array<int, 2> curStance{ 0, 0 };
            std::array<bool, 2> wasSwinging{ false, false };
            std::array<double, 2> prevFootY{ 0.0, 0.0 };
            std::array<float, 2> prevRelY{ 0.0f, 0.0f };
            float maxThighDeg = 0.0f;
            float slideSum = 0.0f;
            int slideSamples = 0;
            float landAheadSum = 0.0f;
            int landCount = 0;
            float leaveBehindSum = 0.0f;
            int leaveCount = 0;
            float maxAhead = -1e9f;
            float maxBehind = -1e9f;
            float maxLift = 0.0f;
            float pelvisLow = 1e9f;
            float stridePelvisLow = 1e9f;
            float stridePelvisHigh = -1e9f;
            std::vector<float> strideBounces;
            float tiltSum = 0.0f;
            float tiltMin = 1e9f;
            float tiltMax = -1e9f;
            float pelvisVelSum = 0.0f;

            for (int i = 0; i < 570; ++i)
            {
                const bool counting = i >= 150;
                sim.step();
                const auto& out = sim.footfallOutput();
                const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                const auto footBodies = sim.feet();
                if (counting)
                {
                    ++frames;
                    pelvisVelSum += sim.bodyVelocity(sim.pelvis()).GetY();
                    if (out.mSwinging[0] && out.mSwinging[1])
                        ++dualAirFrames;
                    const float pz = static_cast<float>(pelvis.GetZ());
                    pelvisLow = std::min(pelvisLow, pz);
                    stridePelvisLow = std::min(stridePelvisLow, pz);
                    stridePelvisHigh = std::max(stridePelvisHigh, pz);
                    const JPH::Vec3 up = JPH::Vec3(sim.bodyPosition(sim.head()) - pelvis).Normalized();
                    const float tilt = std::atan2(up.GetY(), up.GetZ()) * 57.2958f;
                    tiltSum += tilt;
                    tiltMin = std::min(tiltMin, tilt);
                    tiltMax = std::max(tiltMax, tilt);
                    if (out.mSwingStarted[0] && stridePelvisHigh > stridePelvisLow)
                    {
                        strideBounces.push_back(stridePelvisHigh - stridePelvisLow);
                        stridePelvisLow = pz;
                        stridePelvisHigh = pz;
                    }
                }
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const JPH::RVec3 foot = sim.bodyPosition(footBodies[side]);
                    const float relY = static_cast<float>(foot.GetY() - pelvis.GetY());
                    if (counting)
                    {
                        maxAhead = std::max(maxAhead, relY);
                        maxBehind = std::max(maxBehind, -relY);
                        if (out.mSwinging[side])
                        {
                            maxLift = std::max(maxLift, static_cast<float>(foot.GetZ()));
                            maxThighDeg = std::max(maxThighDeg, out.mThighForwardRad[side] * 57.2958f);
                        }
                        if (out.mSwingStarted[side])
                        {
                            ++swingStarts[side];
                            leaveBehindSum += -relY;
                            ++leaveCount;
                            if (curStance[side] > 0)
                            {
                                stanceTicks[side] += curStance[side];
                                ++stanceRuns[side];
                                curStance[side] = 0;
                            }
                        }
                        if (wasSwinging[side] && !out.mSwinging[side])
                        {
                            // Touchdown happened at the start of this step (before
                            // physics.Update moved the pelvis speed/60 past the planted foot).
                            landAheadSum += prevRelY[side];
                            ++landCount;
                        }
                        if (!out.mSwinging[side])
                        {
                            ++curStance[side];
                            if (!wasSwinging[side])
                            {
                                slideSum += static_cast<float>(std::abs(foot.GetY() - prevFootY[side])) * 60.0f;
                                ++slideSamples;
                            }
                        }
                    }
                    wasSwinging[side] = out.mSwinging[side];
                    prevFootY[side] = foot.GetY();
                    prevRelY[side] = relY;
                }
            }

            const float secs = static_cast<float>(frames) / 60.0f;
            const float stepsPerLeg = 0.5f * static_cast<float>(swingStarts[0] + swingStarts[1]) / secs;
            const int totalRuns = stanceRuns[0] + stanceRuns[1];
            const float stanceMs = totalRuns > 0
                ? (1000.0f / 60.0f) * static_cast<float>(stanceTicks[0] + stanceTicks[1]) / static_cast<float>(totalRuns)
                : 0.0f;
            const float slideSpeed = slideSamples > 0 ? slideSum / static_cast<float>(slideSamples) : 9999.0f;
            const float landAhead = landCount > 0 ? landAheadSum / static_cast<float>(landCount) : 0.0f;
            const float leaveBehind = leaveCount > 0 ? leaveBehindSum / static_cast<float>(leaveCount) : 0.0f;
            const float dualAirPct = 100.0f * static_cast<float>(dualAirFrames) / std::max(1, frames);
            float bounceMed = 0.0f;
            if (!strideBounces.empty())
            {
                std::sort(strideBounces.begin(), strideBounces.end());
                bounceMed = strideBounces[strideBounces.size() / 2];
            }
            const float meanTilt = tiltSum / std::max(1, frames);
            std::printf("SPRINT speed=%6.1f vel=%6.1f steps_leg=%.2f/s stance=%5.1fms (max=%4.1f) slide=%5.1f "
                        "land=+%.1f leave=-%.1f span=-%.1f..+%.1f air=%4.1f%% bounce=%.1f lean=%.1f(%.1f..%.1f) "
                        "thigh=%.0fdeg lift=%.1f low=%.3f\n",
                c.mSpeed, pelvisVelSum / std::max(1, frames), stepsPerLeg, stanceMs, 90000.0f / c.mSpeed,
                slideSpeed, landAhead, leaveBehind, maxBehind, maxAhead, dualAirPct, bounceMed,
                meanTilt, tiltMin, tiltMax, maxThighDeg, maxLift, pelvisLow / standing);

            EXPECT_LE(stanceMs, 90000.0f / c.mSpeed) << "speed=" << c.mSpeed;
            EXPECT_LE(slideSpeed, c.mMaxSlide) << "speed=" << c.mSpeed;
            EXPECT_GE(stepsPerLeg, 2.9f) << "speed=" << c.mSpeed;
            EXPECT_LE(stepsPerLeg, 3.5f) << "speed=" << c.mSpeed;
            EXPECT_GT(stepsPerLeg, prevStepsPerLeg) << "speed=" << c.mSpeed;
            prevStepsPerLeg = stepsPerLeg;
            EXPECT_GE(dualAirPct, 45.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(dualAirPct, 60.0f) << "speed=" << c.mSpeed;
            EXPECT_GE(landAhead, 30.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(landAhead, 42.0f) << "speed=" << c.mSpeed;
            // On scenario_humanoid's 59.5 u leg (~83% of Morrowind's 72 u leg) and
            // 49-52% dual flight, 30-35 u rear sweep (~0.51-0.59 * legReach) maps to
            // 37-43 u on Morrowind's skeleton while keeping max behind <= 54 u (no -63 trail).
            EXPECT_GE(leaveBehind, 28.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(leaveBehind, 48.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(maxBehind, 54.0f) << "speed=" << c.mSpeed;
            EXPECT_GE(bounceMed, 4.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(bounceMed, 8.0f) << "speed=" << c.mSpeed;
            EXPECT_GE(meanTilt, 12.0f) << "speed=" << c.mSpeed;
            EXPECT_LE(meanTilt, 22.0f) << "speed=" << c.mSpeed;
            EXPECT_GE(maxThighDeg, 72.0f) << "speed=" << c.mSpeed;
        }
    }

    // Verify 90 deg/s bends, 90-degree flicks, and 90-degree strafes at 860 and
    // 1,109 u/s stay upright with K2_FAST_SPRINT enabled (zero falls or collapses).
    TEST(RagdollCoreStrideSim, highSpeedSprintTurnsFlicksAndStrafesStayUpright)
    {
        // The sprinter's gait over its limit in the game too (_SPRINT_TOP, 1,010 u/s there).
        struct SprintTop
        {
            SprintTop()
            {
                setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", std::string("1350"));
                refreshTuning();
            }
            ~SprintTop()
            {
                setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", std::nullopt);
                refreshTuning();
            }
        } sprintTop;
        RagdollProfile gameProfile = makeScenarioHumanoidProfile();
        for (BodyProfile& body : gameProfile.mBodies)
        {
            if (!body.mConstraint)
                continue;
            if (body.mName == "left_thigh" || body.mName == "right_thigh")
            {
                body.mConstraint->mMotor.mFrequency = 16.0f;
                body.mConstraint->mMotor.mDamping = 6.0f;
            }
            else if (body.mName == "left_calf" || body.mName == "right_calf")
            {
                body.mConstraint->mMotor.mFrequency = 12.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
            }
            else if (body.mName == "left_foot" || body.mName == "right_foot")
            {
                body.mConstraint->mMotor.mFrequency = 8.0f;
                body.mConstraint->mMotor.mDamping = 2.0f;
            }
            else if (body.mName == "spine" || body.mName == "spine1" || body.mName == "spine2")
            {
                body.mConstraint->mMotor.mFrequency = 28.0f;
                body.mConstraint->mMotor.mDamping = 4.0f;
                body.mConstraint->mMotor.mMaximumTorque *= 3.0f;
            }
            else if (body.mName == "neck" || body.mName == "head")
            {
                body.mConstraint->mMotor.mFrequency = 80.0f;
                body.mConstraint->mMotor.mDamping = 8.0f;
                body.mConstraint->mMotor.mMaximumTorque *= 4.0f;
            }
        }
        struct Case
        {
            const char* mName;
            float mSpeed;
            float mYawRateDeg;
            float mFlickDeg;
            float mStrafeDeg;
        };
        const std::vector<Case> cases{
            { "bend90_860", 860.0f, 90.0f, 0.0f, 0.0f },
            { "bend90_1109", 1109.0f, 90.0f, 0.0f, 0.0f },
            { "flick90_860", 860.0f, 0.0f, 90.0f, 0.0f },
            { "flick90_1109", 1109.0f, 0.0f, 90.0f, 0.0f },
            { "strafe_860", 860.0f, 0.0f, 0.0f, 90.0f },
            { "strafe_1109", 1109.0f, 0.0f, 0.0f, 90.0f },
        };
        constexpr float degToRad = 3.14159265f / 180.0f;
        for (const Case& c : cases)
        {
            StrideSim::Settings settings;
            settings.mActiveBodyPath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/active-body.cfg";
            settings.mGaitTablePath = std::string(RAGDOLLCORE_TEST_DATA_DIR) + "/footfall-gaits.cfg";
            settings.mProfile = gameProfile;
            settings.mCapsuleAcceleration = std::max(1400.0f, c.mSpeed * 4.5f);
            settings.mGameFootGrip = true;
            settings.mGameContacts = true;
            settings.mGameRootSupport = true;
            settings.mSwingFeedForward = true;
            settings.mGameSwingSpringFrequency = 6.0f;
            settings.mGameStepHold = true;
            settings.mWalkSupport = 0.6f;
            settings.mRunBob = RunBobSettings{ 0.3f, 5.0f, 250.0f };
            settings.mFootfall = FootfallSettings::fromEnvironment();
            settings.mFootfall.mRunSwingDamping = 0.75f;
            settings.mFootfall.mRunSwingStiffness = 1.35f;
            settings.mFootfall.mFootLevel = 1.0f;
            settings.mFootfall.mCrouch = { 3.0f, 4.5f, 1.8f };
            settings.mFootfall.mCushion = { 2.5f, 0.16f, 0.22f };

            StrideSim sim(settings);
            ASSERT_TRUE(sim.valid()) << sim.error();
            for (int i = 0; i < 60; ++i)
                sim.step();
            const float standing = sim.standingPelvisHeight();
            float yaw = 0.0f;
            float pelvisLow = 1e9f;
            float tiltMax = 0.0f;
            int deepCross = 0;
            for (int i = 0; i < 420; ++i)
            {
                if (i >= 120)
                {
                    if (c.mYawRateDeg != 0.0f)
                        yaw += (c.mYawRateDeg * degToRad) / 60.0f;
                    else if (c.mFlickDeg != 0.0f && (i == 160 || i == 280))
                        yaw += c.mFlickDeg * degToRad;
                }
                const float moveYaw = yaw + c.mStrafeDeg * degToRad;
                const JPH::Vec3 moveDir(std::sin(moveYaw), std::cos(moveYaw), 0.0f);
                const JPH::Vec3 faceLeft(-std::cos(yaw), std::sin(yaw), 0.0f);
                sim.setFacing(yaw);
                sim.setRequestVelocity(moveDir * c.mSpeed);
                sim.step();
                if (i >= 120)
                {
                    const JPH::RVec3 pelvis = sim.bodyPosition(sim.pelvis());
                    pelvisLow = std::min(pelvisLow, static_cast<float>(pelvis.GetZ()));
                    const JPH::Vec3 up = JPH::Vec3(sim.bodyPosition(sim.head()) - pelvis).Normalized();
                    const float deg = std::acos(std::clamp(up.GetZ(), -1.0f, 1.0f)) * 57.2958f;
                    tiltMax = std::max(tiltMax, deg);
                    const auto footBodies = sim.feet();
                    const float sep = JPH::Vec3(sim.bodyPosition(footBodies[0]) - sim.bodyPosition(footBodies[1])).Dot(faceLeft);
                    if (sep < -6.0f)
                        ++deepCross;
                }
            }
            std::printf("SPRINT_MANEUVER %-12s low=%.3f tiltMax=%4.1f deepCross=%d\n",
                c.mName, pelvisLow / standing, tiltMax, deepCross);
            EXPECT_GT(pelvisLow, 0.55f * standing) << c.mName;
            EXPECT_LT(tiltMax, 52.0f) << c.mName;
        }
    }
}
