#include <ragdollcore/footfall.hpp>
#include <ragdollcore/tuning.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    // A pelvis and two legs (hip = thigh body, knee = shin body, foot) in
    // model space, standing on z = 0 with the pelvis at 75 units; the body
    // faces +y (yaw 0).
    enum Body : std::size_t
    {
        Pelvis,
        LeftHip,
        LeftKnee,
        LeftFoot,
        RightHip,
        RightKnee,
        RightFoot,
        Count
    };

    RagdollPose standingPose(JPH::Vec3Arg offset)
    {
        RagdollPose pose;
        pose.mBodyTransforms.resize(Count);
        const auto set = [&](Body body, float x, float z) {
            pose.mBodyTransforms[body].mTranslation = offset + JPH::Vec3(x, 0.0f, z);
        };
        set(Pelvis, 0.0f, 75.0f);
        set(LeftHip, -9.0f, 70.0f);
        set(LeftKnee, -9.0f, 38.0f);
        set(LeftFoot, -9.0f, 6.5f);
        set(RightHip, 9.0f, 70.0f);
        set(RightKnee, 9.0f, 38.0f);
        set(RightFoot, 9.0f, 6.5f);
        return pose;
    }

    struct Rig
    {
        FootfallController controller;
        RagdollPose physics = standingPose(JPH::Vec3::sZero());
        RagdollPose clip = standingPose(JPH::Vec3::sZero());
        FootfallInput input;

        Rig()
        {
            input.mDt = 1.0f / 60.0f;
            input.mEligible = true;
            input.mPelvis = Pelvis;
            input.mLegs[0] = FootfallLeg{ LeftHip, LeftKnee, LeftFoot, std::nullopt };
            input.mLegs[1] = FootfallLeg{ RightHip, RightKnee, RightFoot, std::nullopt };
            input.mPhysicsPose = &physics;
            input.mClipPose = &clip;
            input.mGround = [](const JPH::RVec3&, double) -> std::optional<double> { return 0.0; };
        }

        // One step with the body carried along at `velocity` (a perfectly
        // tracking root): the physical pose is the standing pose moved to
        // where the root is, and the feet are where Footfall drove them.
        FootfallOutput step(JPH::Vec3Arg velocity, JPH::Vec3& root, std::vector<RagdollPose>* drives = nullptr)
        {
            root += velocity * input.mDt;
            RagdollPose drive = standingPose(root);
            const auto previousLeft = physics.mBodyTransforms[LeftFoot].mTranslation;
            const auto previousRight = physics.mBodyTransforms[RightFoot].mTranslation;
            physics = standingPose(root);
            physics.mBodyTransforms[LeftFoot].mTranslation = previousLeft;
            physics.mBodyTransforms[RightFoot].mTranslation = previousRight;
            clip = standingPose(root);
            input.mCommandVelocity = velocity;
            FootfallOutput output;
            controller.step(input, drive, output);
            // The physical feet follow the driven feet exactly.
            physics.mBodyTransforms[LeftFoot].mTranslation = drive.mBodyTransforms[LeftFoot].mTranslation;
            physics.mBodyTransforms[RightFoot].mTranslation = drive.mBodyTransforms[RightFoot].mTranslation;
            if (drives)
                drives->push_back(drive);
            return output;
        }
    };

    TEST(RagdollCoreFootfall, anIneligibleBodyResets)
    {
        Rig rig;
        rig.input.mEligible = false;
        JPH::Vec3 root = JPH::Vec3::sZero();
        const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
        EXPECT_FALSE(output.mPinned[0] || output.mPinned[1] || output.mSwinging[0] || output.mSwinging[1]);
        EXPECT_FALSE(rig.controller.walking());
    }

    TEST(RagdollCoreFootfall, standingPinsBothFeetAndTakesNoStep)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 60; ++i)
        {
            const auto output = rig.step(JPH::Vec3::sZero(), root);
            EXPECT_TRUE(output.mPinned[0] && output.mPinned[1]) << i;
            EXPECT_FALSE(output.mSwinging[0] || output.mSwinging[1]) << i;
        }
        EXPECT_NEAR(rig.controller.pelvisDrop(), 0.0f, 1e-6f);
    }

    TEST(RagdollCoreFootfall, walkingAlternatesStepsThatLandAhead)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        const JPH::Vec3 velocity(0.0f, 60.0f, 0.0f);
        std::vector<std::size_t> lifts;
        std::vector<float> liftTimes;
        std::array<bool, 2> was{ false, false };
        int bothSwinging = 0;
        for (int i = 0; i < 240; ++i)
        {
            const auto output = rig.step(velocity, root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (output.mSwinging[side] && !was[side])
                {
                    lifts.push_back(side);
                    liftTimes.push_back(static_cast<float>(i) * rig.input.mDt);
                    // The step aims ahead of the pelvis along the travel.
                    const auto& foot = rig.controller.feet()[side];
                    EXPECT_GT(foot.mTarget.GetY(), root.GetY()) << i;
                    // On its own side (left foot at -x of the pelvis).
                    EXPECT_LT((side == 0 ? 1.0f : -1.0f) * (foot.mTarget.GetX() - root.GetX()), 0.0f) << i;
                }
                was[side] = output.mSwinging[side];
            }
            bothSwinging += output.mSwinging[0] && output.mSwinging[1];
        }
        EXPECT_TRUE(rig.controller.walking());
        ASSERT_GE(lifts.size(), 6u);
        for (std::size_t i = 1; i < lifts.size(); ++i)
            EXPECT_NE(lifts[i], lifts[i - 1]) << i;
        // A walk keeps a double support: never both feet up.
        EXPECT_EQ(bothSwinging, 0);
        // Steps come at a walking cadence (0.26-0.6 s per step).
        const float mean = (liftTimes.back() - liftTimes.front()) / static_cast<float>(liftTimes.size() - 1);
        EXPECT_GT(mean, 0.26f);
        EXPECT_LT(mean, 0.6f);
    }

    TEST(RagdollCoreFootfall, stoppingSettlesBackToStanding)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 120; ++i)
            rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
        FootfallOutput output;
        for (int i = 0; i < 120; ++i)
            output = rig.step(JPH::Vec3::sZero(), root);
        EXPECT_FALSE(rig.controller.walking());
        EXPECT_TRUE(output.mPinned[0] && output.mPinned[1]);
    }

    TEST(RagdollCoreFootfall, anEmptyCommandChangesNothing)
    {
        Rig plain, commanded;
        JPH::Vec3 rootA = JPH::Vec3::sZero(), rootB = JPH::Vec3::sZero();
        for (int i = 0; i < 200; ++i)
        {
            const JPH::Vec3 velocity = i < 30 ? JPH::Vec3::sZero() : JPH::Vec3(0.0f, 60.0f, 0.0f);
            const auto a = plain.step(velocity, rootA);
            commanded.controller.command({});
            const auto b = commanded.step(velocity, rootB);
            ASSERT_EQ(a.mSwinging, b.mSwinging) << i;
            for (std::size_t side = 0; side < 2; ++side)
            {
                EXPECT_EQ(plain.controller.feet()[side].mPin, commanded.controller.feet()[side].mPin) << i;
                EXPECT_EQ(plain.controller.feet()[side].mTarget, commanded.controller.feet()[side].mTarget) << i;
            }
        }
    }

    TEST(RagdollCoreFootfall, swingNowStepsFromAStandToTheGivenLanding)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        FootfallCommand command;
        command.mHoldClock = true;
        command.mSwingNow = 1;
        command.mSwingTime = 0.3f;
        command.mLanding[1] = JPH::RVec3(12.0, 25.0, 0.0);
        rig.controller.command(command);
        auto output = rig.step(JPH::Vec3::sZero(), root);
        EXPECT_TRUE(output.mSwinging[1]);
        EXPECT_TRUE(output.mPinned[0]);
        EXPECT_NEAR(rig.controller.feet()[1].mTarget.GetX(), 12.0, 1e-4);
        EXPECT_NEAR(rig.controller.feet()[1].mTarget.GetY(), 25.0, 1e-4);
        // It lands after about the swing time and Footfall takes no step of
        // its own while the clock is held.
        int swingSteps = 1, lifts = 0;
        for (int i = 0; i < 60; ++i)
        {
            FootfallCommand hold;
            hold.mHoldClock = true;
            rig.controller.command(hold);
            const bool was = output.mSwinging[0] || output.mSwinging[1];
            output = rig.step(JPH::Vec3::sZero(), root);
            swingSteps += output.mSwinging[1] ? 1 : 0;
            lifts += !was && (output.mSwinging[0] || output.mSwinging[1]) ? 1 : 0;
        }
        // Footfall's own rule: a foot still up at the end of its swing keeps
        // reaching down for up to 0.2 s more; it plants where it really is.
        EXPECT_GE(swingSteps * rig.input.mDt, 0.3f - 0.02f);
        EXPECT_LE(swingSteps * rig.input.mDt, 0.5f + 0.05f);
        EXPECT_EQ(lifts, 0);
        EXPECT_NEAR(rig.controller.feet()[1].mPin.GetY(), 25.0, 3.0);
    }

    TEST(RagdollCoreFootfall, aHeldClockTakesNoStepWhileWalking)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        int lifts = 0;
        std::array<bool, 2> was{ false, false };
        for (int i = 0; i < 120; ++i)
        {
            FootfallCommand hold;
            hold.mHoldClock = true;
            rig.controller.command(hold);
            const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                lifts += output.mSwinging[side] && !was[side] ? 1 : 0;
                was[side] = output.mSwinging[side];
            }
        }
        // Only a leg that runs out of reach would step (overrun is part of
        // the clock too, so nothing lifts).
        EXPECT_EQ(lifts, 0);
        EXPECT_FALSE(rig.controller.walking());
        // Released, Footfall walks again.
        for (int i = 0; i < 120; ++i)
        {
            const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                lifts += output.mSwinging[side] && !was[side] ? 1 : 0;
                was[side] = output.mSwinging[side];
            }
        }
        EXPECT_GE(lifts, 2);
        EXPECT_TRUE(rig.controller.walking());
    }

    TEST(RagdollCoreFootfall, anOverriddenLandingIsNotReAimed)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        std::optional<std::size_t> swinging;
        for (int i = 0; i < 240 && !swinging; ++i)
        {
            const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
                if (output.mSwinging[side])
                    swinging = side;
        }
        ASSERT_TRUE(swinging);
        const JPH::RVec3 landing(root.GetX() + (*swinging == 0 ? -20.0 : 20.0), root.GetY() + 40.0, 0.0);
        FootfallCommand command;
        command.mLanding[*swinging] = landing;
        rig.controller.command(command);
        rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
        for (int i = 0; i < 6 && rig.controller.feet()[*swinging].mSwinging; ++i)
        {
            EXPECT_NEAR(rig.controller.feet()[*swinging].mTarget.GetX(), landing.GetX(), 1e-4) << i;
            EXPECT_NEAR(rig.controller.feet()[*swinging].mTarget.GetY(), landing.GetY(), 1e-4) << i;
            rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
        }
    }

    // Stairs along +y: 40 u treads rising 16 u. With mTreadSnap the landing
    // targets keep the foot (half length 11) off the riser edges.
    struct StairLandings
    {
        int total = 0, nearEdge = 0;
        double closest = 1e9;
    };
    StairLandings walkUpStairs(float snap)
    {
        FootfallSettings settings;
        settings.mTreadSnap = snap;
        Rig rig;
        rig.controller = FootfallController(settings);
        rig.input.mGround = [](const JPH::RVec3& p, double) -> std::optional<double> {
            return 16.0 * std::floor(p.GetY() / 40.0);
        };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        StairLandings out;
        std::array<bool, 2> was{ false, false };
        std::array<double, 2> lastTarget{ 0.0, 0.0 };
        for (int i = 0; i < 360; ++i)
        {
            const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (was[side] && !output.mSwinging[side])
                {
                    const double y = lastTarget[side];
                    const double r = std::fmod(std::fmod(y, 40.0) + 40.0, 40.0);
                    const double edge = std::min(r, 40.0 - r);
                    ++out.total;
                    out.nearEdge += edge < 8.0;
                    out.closest = std::min(out.closest, edge);
                }
                if (output.mSwinging[side])
                    lastTarget[side] = rig.controller.feet()[side].mTarget.GetY();
                was[side] = output.mSwinging[side];
            }
        }
        return out;
    }

    TEST(RagdollCoreFootfall, stairLandingsKeepOffTheTreadEdges)
    {
        const auto plain = walkUpStairs(0.0f);
        const auto snapped = walkUpStairs(12.0f);
        ASSERT_GE(plain.total, 6);
        ASSERT_GE(snapped.total, 6);
        std::printf("tread edges: plain %d/%d near (closest %.1f), snapped %d/%d near (closest %.1f)%c",
            plain.nearEdge, plain.total, plain.closest, snapped.nearEdge, snapped.total, snapped.closest, 10);
        EXPECT_EQ(snapped.nearEdge, 0);
        EXPECT_GE(snapped.closest, 8.0); // the edges are found to the 4 u sampling
    }

    // K2_STRIDE_SIDE_RISE: strafing right up stairs (along +x, 32 u treads
    // rising 16 u, the game's test staircase), the steepest climb of a
    // landing over the other foot's ground while it stands (a trailing foot
    // may stay further below: it never comes closer than the feet's gap).
    double steepestSideStep(float rise)
    {
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        settings.mSideRise = { rise, 0.5f };
        Rig rig;
        rig.controller = FootfallController(settings);
        const auto stairs = [](double x) { return x < 20.0 ? 0.0 : 16.0 * std::floor((x - 20.0) / 32.0 + 1.0); };
        rig.input.mGround = [stairs](const JPH::RVec3& p, double) -> std::optional<double> { return stairs(p.GetX()); };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        double steepest = 0.0;
        int landings = 0;
        std::array<bool, 2> was{ false, false };
        for (int i = 0; i < 180; ++i)
        {
            const auto output = rig.step(JPH::Vec3(90.0f, 0.0f, 0.0f), root);
            const auto& feet = rig.controller.feet();
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (output.mSwinging[side] && !output.mSwinging[1 - side])
                    steepest = std::max(steepest,
                        stairs(feet[side].mTarget.GetX()) - stairs(feet[1 - side].mPin.GetX()));
                landings += was[side] && !output.mSwinging[side];
                was[side] = output.mSwinging[side];
            }
        }
        EXPECT_GE(landings, 4);
        return steepest;
    }

    // The lock: past `lock` of its phase a sideways swing's landing stays on
    // its tread (re-aims onto another tread per swing, counted).
    int lateTreadChanges(float lock)
    {
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        settings.mSideRise = { 20.0f, 0.5f, lock };
        Rig rig;
        rig.controller = FootfallController(settings);
        rig.input.mGround = [](const JPH::RVec3& p, double) -> std::optional<double> {
            return p.GetX() < 20.0 ? 0.0 : 16.0 * std::floor((p.GetX() - 20.0) / 32.0 + 1.0);
        };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        int changes = 0;
        std::array<double, 2> lastZ{ 0.0, 0.0 };
        for (int i = 0; i < 240; ++i)
        {
            // An uneven pace re-aims the landings (the game's capsule).
            const float pace = 90.0f + 85.0f * std::sin(static_cast<float>(i) * 0.9f);
            rig.step(JPH::Vec3(pace, 0.0f, 0.0f), root);
            const auto& feet = rig.controller.feet();
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& foot = feet[side];
                if (foot.mSwinging && foot.mPhase >= 0.35f && foot.mPhase < 0.75f
                    && std::abs(foot.mTarget.GetZ() - lastZ[side]) > 4.0)
                    ++changes;
                lastZ[side] = foot.mTarget.GetZ();
            }
        }
        return changes;
    }

    TEST(RagdollCoreFootfall, aSidewaysSwingKeepsItsTread)
    {
        const int off = lateTreadChanges(0.0f);
        const int on = lateTreadChanges(0.3f);
        std::printf("sideways swings: late tread changes %d unlocked, %d locked%c", off, on, 10);
        EXPECT_EQ(on, 0);
    }

    // K2_SIDE_STAIRS: strafing right up the staircase the feet take turns,
    // the leading foot a tread at a time, the trailing foot onto its tread.
    TEST(RagdollCoreFootfall, sideSteppingStairsTakesTurnsATreadAtATime)
    {
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        settings.mSideStairs = { 1.0f, 0.3f, 0.05f };
        Rig rig;
        rig.controller = FootfallController(settings);
        const auto stairs = [](double x) { return x < 20.0 ? 0.0 : 16.0 * std::floor((x - 20.0) / 32.0 + 1.0); };
        rig.input.mGround = [stairs](const JPH::RVec3& p, double) -> std::optional<double> { return stairs(p.GetX()); };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        std::vector<std::size_t> order;
        double steepest = 0.0;
        std::array<bool, 2> was{ false, false };
        for (int i = 0; i < 240; ++i)
        {
            // Paced as the game paces it (K2_STAIR_STRAFE): ~45 u/s.
            const auto output = rig.step(JPH::Vec3(45.0f, 0.0f, 0.0f), root);
            const auto& feet = rig.controller.feet();
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (!was[side] && output.mSwinging[side])
                {
                    order.push_back(side);
                    steepest = std::max(steepest,
                        stairs(feet[side].mTarget.GetX()) - stairs(feet[1 - side].mPin.GetX()));
                }
                was[side] = output.mSwinging[side];
            }
        }
        ASSERT_GE(order.size(), 6u);
        int repeats = 0;
        for (std::size_t k = 1; k < order.size(); ++k)
            repeats += order[k] == order[k - 1];
        std::printf("side-stepping stairs: %zu steps, %d repeats, steepest %.0f u over the other foot%c", order.size(),
            repeats, steepest, 10);
        EXPECT_EQ(order.front(), 1u); // strafing right: the right foot leads
        EXPECT_EQ(repeats, 0);
        EXPECT_LE(steepest, 16.0);
    }

    // K2_SIDE_STAIRS is for stairs: a slope has no riser. Strafing along a
    // hillside the feet step as they do with the switch off (play 11-23, a
    // guard circle-strafing on the Seyda Neen shore: any slope over 7 degrees
    // read as a staircase, the gait clock stood aside and the feet shuffled
    // 28 u at a time under a body carried at a run - "his legs stay together
    // and he takes no steps").
    TEST(RagdollCoreFootfall, sideSteppingStairsLeavesFlatGroundAndSlopesAlone)
    {
        for (const double grade : { 0.0, 0.15, -0.15, 0.3, -0.3, 0.6, -0.6 })
            for (const float pace : { 45.0f, 200.0f })
            {
                std::array<std::vector<RagdollPose>, 2> drives;
                std::array<int, 2> lifts{ 0, 0 };
                // The furthest a landing was aimed ahead of the pelvis, and
                // the furthest a planted foot was left behind it.
                std::array<float, 2> ahead{ 0.0f, 0.0f }, behind{ 0.0f, 0.0f };
                for (const bool on : { false, true })
                {
                    FootfallSettings settings;
                    settings.mTreadSnap = 12.0f;
                    if (on)
                        settings.mSideStairs = { 1.0f, 0.3f, 0.05f };
                    Rig rig;
                    rig.controller = FootfallController(settings);
                    rig.input.mGround = [grade](const JPH::RVec3& p, double) -> std::optional<double> {
                        return grade * p.GetX();
                    };
                    JPH::Vec3 root = JPH::Vec3::sZero();
                    std::array<bool, 2> was{ false, false };
                    for (int i = 0; i < 240; ++i)
                    {
                        root.SetZ(static_cast<float>(grade * root.GetX()));
                        rig.input.mActorZ = root.GetZ();
                        const auto output
                            = rig.step(JPH::Vec3(i < 20 ? 0.0f : pace, 0.0f, 0.0f), root, &drives[on ? 1 : 0]);
                        for (std::size_t side = 0; side < 2; ++side)
                        {
                            const auto& foot = rig.controller.feet()[side];
                            if (output.mSwinging[side] && !was[side])
                            {
                                ++lifts[on ? 1 : 0];
                                ahead[on ? 1 : 0] = std::max(
                                    ahead[on ? 1 : 0], static_cast<float>(foot.mTarget.GetX()) - root.GetX());
                            }
                            if (!output.mSwinging[side] && i >= 60)
                                behind[on ? 1 : 0] = std::max(
                                    behind[on ? 1 : 0], root.GetX() - static_cast<float>(foot.mPin.GetX()));
                            was[side] = output.mSwinging[side];
                        }
                    }
                }
                ASSERT_EQ(drives[0].size(), drives[1].size());
                int differing = 0;
                for (std::size_t i = 0; i < drives[0].size(); ++i)
                    for (std::size_t b = 0; b < Count; ++b)
                        differing
                            += drives[0][i].mBodyTransforms[b].mTranslation != drives[1][i].mBodyTransforms[b].mTranslation;
                std::printf("side stairs on a %.2f grade at %.0f u/s: off %d lifts, aimed %.0f u ahead, a foot %.0f u "
                            "behind; on %d lifts, %.0f ahead, %.0f behind%c",
                    grade, pace, lifts[0], ahead[0], behind[0], lifts[1], ahead[1], behind[1], 10);
                EXPECT_EQ(differing, 0) << "grade " << grade << " pace " << pace;
            }
    }

    TEST(RagdollCoreFootfall, aSidewaysStepClimbsATreadAtATime)
    {
        const double off = steepestSideStep(0.0f);
        const double on = steepestSideStep(20.0f);
        std::printf("sideways stairs: steepest landing %.0f u over the other foot off, %.0f on%c", off, on, 10);
        EXPECT_GT(off, 20.0);
        EXPECT_LE(on, 20.0);
    }

    // The stair gait (mStair): walking down tall stairs (24 u risers, 40 u
    // treads) along +y, the root riding the ground under it; the capsule
    // (mActorZ) one riser above it, and with `window` the ground probe sees
    // only 40 u under its reference (the engine's).
    struct StairDown
    {
        int heelClips = 0; // swing frames, phase < 0.45, sole under the ground at the heel
        int landings = 0;
        int nearEdge = 0;
        int lockRejects = 0;
    };

    StairDown walkDownStairs(bool stairGait, bool window)
    {
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        if (stairGait)
            settings.mStair = { 0.3f, 0.7f, 0.85f, 0.92f, 3.0f, 1.0f };
        Rig rig;
        rig.controller = FootfallController(settings);
        const auto stairs = [](double y) { return -24.0 * std::floor(y / 40.0); };
        rig.input.mGround = [stairs, window](const JPH::RVec3& p, double reference) -> std::optional<double> {
            const double g = stairs(p.GetY());
            if (window && (g < reference - 40.0 || g > reference + 30.0))
                return std::nullopt;
            return g;
        };
        StairDown out;
        rig.input.mTrace = [&out](const std::string& line) {
            if (line.find("lock_reject") != std::string::npos)
                ++out.lockRejects;
        };
        JPH::Vec3 root(0.0f, 20.0f, 0.0f);
        const auto ride = [&] {
            root.SetZ(static_cast<float>(stairs(root.GetY())));
            rig.input.mActorZ = root.GetZ() + 24.0;
        };
        for (int i = 0; i < 30; ++i)
        {
            ride();
            rig.step(JPH::Vec3::sZero(), root);
        }
        std::array<bool, 2> was{ false, false };
        std::array<double, 2> lastTarget{ 0.0, 0.0 };
        for (int i = 0; i < 480; ++i)
        {
            ride();
            std::vector<RagdollPose> drives;
            const auto output = rig.step(JPH::Vec3(0.0f, 60.0f, 0.0f), root, &drives);
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& foot = rig.controller.feet()[side];
                const Body body = side == 0 ? LeftFoot : RightFoot;
                // From the first landings on (the rig's first step still drives the
                // standing pose's foot).
                if (output.mSwinging[side] && foot.mPhase < 0.45f && i >= 60)
                {
                    const JPH::Vec3 at = drives.back().mBodyTransforms[body].mTranslation;
                    const double heel = stairs(at.GetY() - 11.0);
                    // The nosing: the heel still over a higher tread than the toe.
                    if (at.GetZ() - 6.5 < heel - 0.5 && heel > stairs(at.GetY()) + 4.0
                        && stairs(foot.mPin.GetY()) > stairs(foot.mTarget.GetY()) + 4.0)
                    {
                        ++out.heelClips;
                        if (std::getenv("STAIR_DEBUG"))
                            std::printf("clip i=%d side=%zu phase=%.2f down=%d stair=%d pinY=%.1f pinG=%.1f tgtY=%.1f tgtG=%.1f footY=%.1f soleZ=%.1f heelG=%.1f%c",
                                i, side, foot.mPhase, foot.mStepDown, foot.mStair, foot.mPin.GetY(), stairs(foot.mPin.GetY()),
                                foot.mTarget.GetY(), stairs(foot.mTarget.GetY()), at.GetY(), at.GetZ() - 6.5, heel, 10);
                    }
                }
                if (was[side] && !output.mSwinging[side])
                {
                    const double r = std::fmod(std::fmod(lastTarget[side], 40.0) + 40.0, 40.0);
                    ++out.landings;
                    out.nearEdge += std::min(r, 40.0 - r) < 8.0;
                }
                if (output.mSwinging[side])
                    lastTarget[side] = foot.mTarget.GetY();
                was[side] = output.mSwinging[side];
            }
        }
        return out;
    }

    TEST(RagdollCoreFootfall, stairDownSwingClearsTheNosing)
    {
        for (const bool window : { false, true })
        {
            const auto off = walkDownStairs(false, window);
            const auto on = walkDownStairs(true, window);
            std::printf("stairs down (window %d): off clips %d, edge %d/%d; on clips %d, edge %d/%d, locks %d%c", window,
                off.heelClips, off.nearEdge, off.landings, on.heelClips, on.nearEdge, on.landings, on.lockRejects, 10);
            ASSERT_GE(on.landings, 6);
            EXPECT_EQ(on.heelClips, 0);
            EXPECT_EQ(on.nearEdge, 0);
        }
    }

    TEST(RagdollCoreFootfall, theStairGaitLeavesFlatGroundAndSlopesAlone)
    {
        for (const double grade : { 0.0, -0.7, 0.7 })
        {
            std::array<std::vector<RagdollPose>, 2> drives;
            for (const bool on : { false, true })
            {
                FootfallSettings settings;
                settings.mTreadSnap = 12.0f;
                if (on)
                    settings.mStair = { 0.3f, 0.7f, 0.85f, 0.92f, 3.0f, 1.0f };
                Rig rig;
                rig.controller = FootfallController(settings);
                rig.input.mGround = [grade](const JPH::RVec3& p, double) -> std::optional<double> {
                    return grade * p.GetY();
                };
                JPH::Vec3 root = JPH::Vec3::sZero();
                for (int i = 0; i < 200; ++i)
                {
                    root.SetZ(static_cast<float>(grade * root.GetY()));
                    rig.input.mActorZ = root.GetZ();
                    rig.step(JPH::Vec3(0.0f, i < 20 ? 0.0f : 60.0f, 0.0f), root, &drives[on ? 1 : 0]);
                }
            }
            ASSERT_EQ(drives[0].size(), drives[1].size());
            int differing = 0;
            for (std::size_t i = 0; i < drives[0].size(); ++i)
                for (std::size_t b = 0; b < Count; ++b)
                    differing += drives[0][i].mBodyTransforms[b].mTranslation != drives[1][i].mBodyTransforms[b].mTranslation;
            EXPECT_EQ(differing, 0) << "grade " << grade;
        }
    }

    TEST(RagdollCoreFootfall, settingsReadTheStairGait)
    {
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_STAIR", "0.3,0.7,0.85,0.92,3,1");
#else
        setenv("OPENMW_RAGDOLL_FOOTFALL_STAIR", "0.3,0.7,0.85,0.92,3,1", 1);
#endif
        const auto settings = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(settings.mStair[0], 0.3f);
        EXPECT_FLOAT_EQ(settings.mStair[3], 0.92f);
        EXPECT_FLOAT_EQ(settings.mStair[5], 1.0f);
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_STAIR", "");
#else
        unsetenv("OPENMW_RAGDOLL_FOOTFALL_STAIR");
#endif
        EXPECT_FLOAT_EQ(FootfallSettings::fromEnvironment().mStair[0], 0.0f);
    }

    TEST(RagdollCoreFootfall, settingsReadTheAdaptersKnobs)
    {
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_GAIT", "0.4,1.2,0.9,70");
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_SETTLE", "-1");
#else
        setenv("OPENMW_RAGDOLL_FOOTFALL_GAIT", "0.4,1.2,0.9,70", 1);
        setenv("OPENMW_RAGDOLL_FOOTFALL_SETTLE", "-1", 1);
#endif
        const auto settings = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(settings.mGait[0], 0.4f);
        EXPECT_FLOAT_EQ(settings.mGait[3], 70.0f);
        // A negative single value keeps the default, like the adapter.
        EXPECT_FLOAT_EQ(settings.mSettle, 0.35f);
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_GAIT", "");
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_SETTLE", "");
#else
        unsetenv("OPENMW_RAGDOLL_FOOTFALL_GAIT");
        unsetenv("OPENMW_RAGDOLL_FOOTFALL_SETTLE");
#endif
    }

    // WALK-02: one step of the rig whose body moves at `command + drift`
    // while the gait is asked for `command` (a body carried off its course).
    void stepDrift(Rig& rig, JPH::Vec3Arg command, JPH::Vec3Arg drift, JPH::Vec3& root)
    {
        root += (command + drift) * rig.input.mDt;
        RagdollPose drive = standingPose(root);
        const auto left = rig.physics.mBodyTransforms[LeftFoot].mTranslation;
        const auto right = rig.physics.mBodyTransforms[RightFoot].mTranslation;
        rig.physics = standingPose(root);
        rig.physics.mBodyTransforms[LeftFoot].mTranslation = left;
        rig.physics.mBodyTransforms[RightFoot].mTranslation = right;
        rig.clip = standingPose(root);
        rig.input.mCommandVelocity = command;
        FootfallOutput output;
        rig.controller.step(rig.input, drive, output);
        rig.physics.mBodyTransforms[LeftFoot].mTranslation = drive.mBodyTransforms[LeftFoot].mTranslation;
        rig.physics.mBodyTransforms[RightFoot].mTranslation = drive.mBodyTransforms[RightFoot].mTranslation;
    }

    TEST(RagdollCoreFootfall, captureTakesNoExtraStepOnASteadyWalk)
    {
        FootfallSettings settings;
        settings.mCapture = { 1.0f, 12.0f, 0.5f };
        Rig rig;
        rig.controller = FootfallController(settings);
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 360; ++i)
            rig.step(JPH::Vec3(0.0f, i < 30 ? 0.0f : (i < 180 ? 60.0f : 150.0f), 0.0f), root);
        EXPECT_EQ(rig.controller.captureSteps(), 0u);
    }

    TEST(RagdollCoreFootfall, captureStepsUnderABodyCarriedSideways)
    {
        // Walking +y at 60; for 0.6 s the body is carried +x at 150 u/s.
        // Landings made in and just after it, measured across from the
        // pelvis toward the drift.
        std::array<float, 2> across{};
        std::array<unsigned, 2> captureSteps{};
        for (const bool on : { false, true })
        {
            FootfallSettings settings;
            if (on)
                settings.mCapture = { 1.0f, 12.0f, 0.5f };
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            std::array<bool, 2> was{ false, false };
            float sum = 0.0f;
            int count = 0;
            for (int i = 0; i < 240; ++i)
            {
                const bool drifting = i >= 90 && i < 126;
                stepDrift(rig, JPH::Vec3(0.0f, i < 30 ? 0.0f : 60.0f, 0.0f),
                    JPH::Vec3(drifting ? 150.0f : 0.0f, 0.0f, 0.0f), root);
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const auto& foot = rig.controller.feet()[side];
                    if (foot.mSwinging && !was[side] && i >= 90 && i < 160)
                    {
                        sum += static_cast<float>(foot.mTarget.GetX()) - root.GetX();
                        ++count;
                    }
                    was[side] = foot.mSwinging;
                }
            }
            ASSERT_GT(count, 0) << on;
            across[on ? 1 : 0] = sum / static_cast<float>(count);
            captureSteps[on ? 1 : 0] = rig.controller.captureSteps();
        }
        EXPECT_EQ(captureSteps[0], 0u);
        EXPECT_GE(captureSteps[1], 1u);
        // The landings do not go against the drift (the capture is off in play;
        // with Stride's event timing the steps in this window are the gait's own).
        EXPECT_GE(across[1], across[0] - 1e-3f) << across[0] << " " << across[1];
    }

    TEST(RagdollCoreFootfall, slopeTiltsThePlantedSoleOntoTheGround)
    {
        // A plane rising 0.5 per unit along +y (26.6 deg).
        const JPH::Vec3 normal = JPH::Vec3(0.0f, -0.5f, 1.0f).Normalized();
        for (const bool on : { false, true })
        {
            FootfallSettings settings;
            if (on)
                settings.mSlope = { 1.0f, 30.0f, 2.0f };
            Rig rig;
            rig.controller = FootfallController(settings);
            rig.input.mGround = [](const JPH::RVec3& p, double) -> std::optional<double> { return 0.5 * p.GetY(); };
            rig.input.mGroundNormal = [normal](const JPH::RVec3&, double) -> std::optional<JPH::Vec3> { return normal; };
            JPH::Vec3 root = JPH::Vec3::sZero();
            RagdollPose drive;
            for (int i = 0; i < 60; ++i)
            {
                drive = standingPose(root);
                rig.input.mCommandVelocity = JPH::Vec3::sZero();
                FootfallOutput output;
                rig.controller.step(rig.input, drive, output);
            }
            const JPH::Vec3 soleUp = drive.mBodyTransforms[LeftFoot].mRotation * JPH::Vec3::sAxisZ();
            if (on)
            {
                EXPECT_GT(soleUp.Dot(normal), std::cos(1.0f * 3.14159265f / 180.0f));
                // The centre rides higher for the tilt: 6.5 / cos(26.6 deg).
                EXPECT_NEAR(rig.controller.feet()[0].mPin.GetZ(), 6.5 / normal.GetZ(), 0.05);
            }
            else
            {
                EXPECT_GT(soleUp.GetZ(), 0.9999f);
                EXPECT_NEAR(rig.controller.feet()[0].mPin.GetZ(), 6.5, 0.05);
            }
        }
    }

    // K2_DESCENT: walking down a slope the pelvis comes down toward the
    // foothold ahead; on the flat and going up it does not.
    TEST(RagdollCoreFootfall, aDescentLowersThePelvisToTheFootholdAhead)
    {
        const auto deepest = [](float grade, bool on) {
            FootfallSettings settings;
            if (on)
                settings.mDescent = { 30.0f, 0.8f, 4.0f };
            Rig rig;
            rig.controller = FootfallController(settings);
            rig.input.mGround = [grade](const JPH::RVec3& p, double) -> std::optional<double> {
                return grade * p.GetY();
            };
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 30; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            float drop = 0.0f;
            for (int i = 0; i < 240; ++i)
            {
                // The capsule rides the ground: forward at 120 u/s, down (or up) with the slope.
                rig.input.mActorZ = root.GetZ() + grade * 120.0f * rig.input.mDt;
                rig.step(JPH::Vec3(0.0f, 120.0f, grade * 120.0f), root);
                drop = std::max(drop, rig.controller.pelvisDrop());
            }
            return drop;
        };
        const float down = deepest(-0.5f, true);
        EXPECT_GT(down, deepest(-0.5f, false) + 8.0f);
        EXPECT_LE(down, deepest(-0.5f, false) + 30.0f + 1e-3f);
        EXPECT_NEAR(deepest(0.0f, true), deepest(0.0f, false), 1e-4f);
        EXPECT_NEAR(deepest(0.5f, true), deepest(0.5f, false), 1e-4f);
    }

    TEST(RagdollCoreFootfall, slopeOffWithoutANormalProbe)
    {
        // mSlope on but no mGroundNormal: the old level feet, bit for bit.
        std::array<std::vector<RagdollPose>, 2> drives;
        for (const bool on : { false, true })
        {
            FootfallSettings settings;
            if (on)
                settings.mSlope = { 1.0f, 30.0f, 2.0f };
            Rig rig;
            rig.controller = FootfallController(settings);
            rig.input.mGround = [](const JPH::RVec3& p, double) -> std::optional<double> { return 0.3 * p.GetY(); };
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 120; ++i)
            {
                root.SetZ(0.3f * root.GetY());
                rig.input.mActorZ = root.GetZ();
                rig.step(JPH::Vec3(0.0f, i < 20 ? 0.0f : 60.0f, 0.0f), root, &drives[on ? 1 : 0]);
            }
        }
        ASSERT_EQ(drives[0].size(), drives[1].size());
        for (std::size_t i = 0; i < drives[0].size(); ++i)
            for (std::size_t b = 0; b < Count; ++b)
            {
                EXPECT_EQ(drives[0][i].mBodyTransforms[b].mTranslation, drives[1][i].mBodyTransforms[b].mTranslation);
                EXPECT_EQ(drives[0][i].mBodyTransforms[b].mRotation, drives[1][i].mBodyTransforms[b].mRotation);
            }
    }

    TEST(RagdollCoreFootfall, settingsReadCaptureAndSlope)
    {
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_CAPTURE", "1,10,0.4");
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_SLOPE", "0.7,25,2");
#else
        setenv("OPENMW_RAGDOLL_FOOTFALL_CAPTURE", "1,10,0.4", 1);
        setenv("OPENMW_RAGDOLL_FOOTFALL_SLOPE", "0.7,25,2", 1);
#endif
        const auto settings = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(settings.mCapture[0], 1.0f);
        EXPECT_FLOAT_EQ(settings.mCapture[1], 10.0f);
        EXPECT_FLOAT_EQ(settings.mCapture[2], 0.4f);
        EXPECT_FLOAT_EQ(settings.mSlope[0], 0.7f);
        EXPECT_FLOAT_EQ(settings.mSlope[1], 25.0f);
#ifdef _WIN32
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_CAPTURE", "");
        _putenv_s("OPENMW_RAGDOLL_FOOTFALL_SLOPE", "");
#else
        unsetenv("OPENMW_RAGDOLL_FOOTFALL_CAPTURE");
        unsetenv("OPENMW_RAGDOLL_FOOTFALL_SLOPE");
#endif
        EXPECT_FLOAT_EQ(FootfallSettings::fromEnvironment().mCapture[0], 0.0f);
        EXPECT_FLOAT_EQ(FootfallSettings::fromEnvironment().mSlope[0], 0.0f);
    }

    // STEPPING audit items 6, 9, 11: the landing trace, the phase lock, the stop lead.
    std::vector<float> liftAfterLanding(float phaseLock)
    {
        FootfallSettings settings;
        settings.mPhaseLock = phaseLock;
        Rig rig;
        rig.controller = FootfallController(settings);
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        std::vector<float> gaps;
        std::array<bool, 2> was{ false, false };
        int landedAt = -1;
        for (int i = 0; i < 360; ++i)
        {
            const auto output = rig.step(JPH::Vec3(0.0f, 90.0f, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (was[side] && !output.mSwinging[side])
                    landedAt = i;
                else if (!was[side] && output.mSwinging[side] && landedAt >= 0 && i > 120)
                    gaps.push_back(static_cast<float>(i - landedAt) * rig.input.mDt);
                was[side] = output.mSwinging[side];
            }
        }
        return gaps;
    }

    TEST(RagdollCoreFootfall, thePhaseLockTimesEachLiftFromTheLastLanding)
    {
        const auto locked = liftAfterLanding(1.0f);
        ASSERT_GE(locked.size(), 6u);
        float low = 1e9f, high = -1e9f;
        for (const float g : locked)
        {
            low = std::min(low, g);
            high = std::max(high, g);
        }
        // Every lift comes the same stance time after the other foot's landing.
        EXPECT_LT(high - low, 0.05f);
    }

    TEST(RagdollCoreFootfall, aStopLandsBesideWhereThePelvisComesToRest)
    {
        Rig rig;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        for (int i = 0; i < 90; ++i)
            rig.step(JPH::Vec3(0.0f, 150.0f, 0.0f), root);
        // Keys released: the capsule still moves for a moment, the stop is asked.
        rig.input.mStopping = true;
        bool checked = false;
        std::array<bool, 2> was{ rig.controller.feet()[0].mSwinging, rig.controller.feet()[1].mSwinging };
        for (int i = 0; i < 30 && !checked; ++i)
        {
            const float speed = std::max(0.0f, 150.0f * (1.0f - static_cast<float>(i) / 10.0f));
            const auto output = rig.step(JPH::Vec3(0.0f, speed, 0.0f), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (output.mSwinging[side] && !was[side])
                {
                    // Not a run's landing a stride ahead: beside the pelvis.
                    EXPECT_LT(std::abs(rig.controller.feet()[side].mTarget.GetY() - root.GetY()), 12.0f) << i;
                    checked = true;
                }
                was[side] = output.mSwinging[side];
            }
        }
        EXPECT_TRUE(checked);
    }

    // mTurnStep: every swing of a run of the rig (when it started, how long it
    // was given, how high the driven foot rose over its rest height, and
    // how long it lasted) and the trace.
    struct SwingSeen
    {
        float mAt = 0.0f, mGiven = 0.0f, mPeak = 0.0f, mLasted = 0.0f;
    };
    struct TurnRun
    {
        std::vector<SwingSeen> mSwings;
        std::vector<std::pair<float, std::string>> mLines;
    };
    // `commandAt(seconds)` is the body's velocity; the rig stands 0.5 s first.
    template <class Command>
    TurnRun turnRun(const FootfallSettings& settings, float seconds, Command commandAt)
    {
        Rig rig;
        rig.controller = FootfallController(settings);
        TurnRun run;
        float now = 0.0f;
        rig.input.mTrace = [&](const std::string& line) { run.mLines.emplace_back(now, line); };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        std::array<int, 2> open{ -1, -1 };
        const int steps = static_cast<int>(seconds / rig.input.mDt);
        for (int i = 0; i < steps; ++i)
        {
            now = static_cast<float>(i) * rig.input.mDt;
            const auto output = rig.step(commandAt(now), root);
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (output.mSwingStarted[side])
                {
                    open[side] = static_cast<int>(run.mSwings.size());
                    run.mSwings.push_back({ now, rig.controller.feet()[side].mDuration, 0.0f, 0.0f });
                }
                if (open[side] < 0)
                    continue;
                SwingSeen& swing = run.mSwings[static_cast<std::size_t>(open[side])];
                if (!output.mSwinging[side])
                {
                    swing.mLasted = now - swing.mAt;
                    open[side] = -1;
                    continue;
                }
                const Body foot = side == 0 ? LeftFoot : RightFoot;
                swing.mPeak = std::max(swing.mPeak, rig.physics.mBodyTransforms[foot].mTranslation.GetZ() - 6.5f);
            }
        }
        return run;
    }

    // A duel's keys: forward, left, back, right, a new one every 0.25 s.
    JPH::Vec3 duelKeys(float seconds)
    {
        static const JPH::Vec3 ways[4] = { JPH::Vec3(0.0f, 100.0f, 0.0f), JPH::Vec3(-100.0f, 0.0f, 0.0f),
            JPH::Vec3(0.0f, -100.0f, 0.0f), JPH::Vec3(100.0f, 0.0f, 0.0f) };
        return ways[static_cast<int>(seconds / 0.25f) % 4];
    }

    TEST(RagdollCoreFootfall, aDirectionChangeStepLiftsAndTakesItsTime)
    {
        FootfallSettings on;
        on.mTurnStep = { 14.0f, 0.3f, 0.3f };
        const TurnRun off = turnRun(FootfallSettings(), 4.0f, duelKeys);
        const TurnRun stepped = turnRun(on, 4.0f, duelKeys);
        ASSERT_GE(off.mSwings.size(), 6u);
        ASSERT_GE(stepped.mSwings.size(), 6u);
        float offLowest = 1e9f, offShortest = 1e9f;
        for (const auto& swing : off.mSwings)
        {
            if (swing.mLasted <= 0.0f)
                continue;
            offLowest = std::min(offLowest, swing.mPeak);
            offShortest = std::min(offShortest, swing.mGiven);
        }
        // Without it the gait's own step is lower and quicker than the turn step's.
        EXPECT_LT(offLowest, 12.0f);
        EXPECT_LT(offShortest, 0.29f);
        for (const auto& swing : stepped.mSwings)
        {
            if (swing.mLasted <= 0.0f)
                continue;
            EXPECT_GE(swing.mGiven, 0.3f - 1e-4f) << swing.mAt;
            EXPECT_GE(swing.mPeak, 13.0f) << swing.mAt;
        }
    }

    TEST(RagdollCoreFootfall, aSteadyWalkTakesNoTurnStep)
    {
        FootfallSettings on;
        on.mTurnStep = { 14.0f, 0.3f, 0.3f };
        const auto walk = [](float) { return JPH::Vec3(0.0f, 100.0f, 0.0f); };
        const TurnRun stepped = turnRun(on, 5.0f, walk);
        int early = 0, late = 0;
        for (const auto& [at, line] : stepped.mLines)
            if (line.rfind("RAGDOLL_FOOTFALL_TURN_STEP", 0) == 0)
                ++(at < 0.5f ? early : late);
        // The start from rest is a change; the walk after it is not.
        EXPECT_GE(early, 1);
        EXPECT_EQ(late, 0);
        const TurnRun off = turnRun(FootfallSettings(), 5.0f, walk);
        ASSERT_GE(stepped.mSwings.size(), 8u);
        ASSERT_EQ(stepped.mSwings.size(), off.mSwings.size());
        // From the third second the two walks step alike.
        for (std::size_t i = 0; i < off.mSwings.size(); ++i)
            if (off.mSwings[i].mAt > 2.0f && off.mSwings[i].mLasted > 0.0f)
            {
                EXPECT_NEAR(stepped.mSwings[i].mGiven, off.mSwings[i].mGiven, 1e-3f) << i;
                EXPECT_NEAR(stepped.mSwings[i].mPeak, off.mSwings[i].mPeak, 0.5f) << i;
            }
    }

    TEST(RagdollCoreFootfall, settingsReadTheTurnStep)
    {
        // The library's own default is off; the game's is the settled value
        // (K2_TURN_STEP, settled 2026-11-24: no longer a switch).
        EXPECT_FLOAT_EQ(FootfallSettings().mTurnStep[0], 0.0f);
        const auto settings = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(settings.mTurnStep[0], 14.0f);
        EXPECT_FLOAT_EQ(settings.mTurnStep[1], 0.3f);
        EXPECT_FLOAT_EQ(settings.mTurnStep[2], 0.3f);
    }

    TEST(RagdollCoreFootfall, everyLandingIsTracedWithItsMiss)
    {
        Rig rig;
        std::vector<std::string> lines;
        rig.input.mTrace = [&](const std::string& line) { lines.push_back(line); };
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 30; ++i)
            rig.step(JPH::Vec3::sZero(), root);
        for (int i = 0; i < 120; ++i)
            rig.step(JPH::Vec3(0.0f, 90.0f, 0.0f), root);
        int lands = 0;
        for (const auto& line : lines)
            if (line.rfind("RAGDOLL_FOOTFALL_LAND side=", 0) == 0)
            {
                ++lands;
                EXPECT_NE(line.find(" miss="), std::string::npos);
            }
        EXPECT_GE(lands, 3);
    }

    TEST(RagdollCoreFootfall, sprintOffACurbNeverLocksIntoATwoFootedGallop)
    {
        // Regression for 2026-12-01 23-02-40 (2:58-3:08): sprinting at ~290 u/s
        // (duty < 0.5) across a ~23 u Balmora curb previously allowed both feet
        // to lift on the same tick via hipOverrun and stay locked in a symmetric
        // two-footed gallop for the rest of the run.
        Rig rig;
        rig.input.mGround = [](const JPH::RVec3& p, double) -> std::optional<double> {
            return p.GetY() < 120.0 ? 23.0 : 0.0;
        };
        JPH::Vec3 root(0.0f, 0.0f, 23.0f);
        for (int i = 0; i < 15; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        int simultaneousStarts = 0;
        int leftStarts = 0;
        int rightStarts = 0;
        int sameSideConsecutive = 0;
        int lastStarted = -1;
        int lastStartStep = -100;
        int minGapSteps = 1000;

        for (int i = 0; i < 240; ++i)
        {
            root.SetZ(root.GetY() < 120.0f ? 23.0f : 0.0f);
            rig.input.mActorZ = root.GetZ();
            const FootfallOutput out = rig.step(JPH::Vec3(0.0f, 290.0f, 0.0f), root);
            if (out.mSwingStarted[0] && out.mSwingStarted[1])
                ++simultaneousStarts;
            for (int side = 0; side < 2; ++side)
            {
                if (!out.mSwingStarted[side])
                    continue;
                if (side == 0)
                    ++leftStarts;
                else
                    ++rightStarts;
                if (lastStarted != -1)
                {
                    if (side == lastStarted)
                        ++sameSideConsecutive;
                    minGapSteps = std::min(minGapSteps, i - lastStartStep);
                }
                lastStarted = side;
                lastStartStep = i;
            }
        }
        EXPECT_EQ(simultaneousStarts, 0);
        EXPECT_EQ(sameSideConsecutive, 0);
        EXPECT_GE(leftStarts, 4);
        EXPECT_GE(rightStarts, 4);
        // At 60 Hz, alternating sprint steps must stay well separated in time
        // (>= 8 ticks ~ 0.13 s apart, never bunched into a two-footed hop).
        EXPECT_GE(minGapSteps, 8);
    }

    TEST(RagdollCoreFootfall, runningStraightUpStairsReachesTreadsWithoutSplits)
    {
        // Shipped stair/step-up/tread-snap settings running straight up a
        // standard Morrowind staircase (32 u treads, 16 u risers starting at y=120).
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        settings.mStair = { 0.3f, 0.7f, 0.85f, 0.92f, 3.0f, 1.0f };
        settings.mStepUp = 0.55f;

        Rig rig;
        rig.controller = FootfallController(settings);
        const auto stairZ = [](double y) -> double {
            if (y < 120.0)
                return 0.0;
            const int tread = std::min(8, static_cast<int>((y - 120.0) / 32.0) + 1);
            return static_cast<double>(tread) * 16.0;
        };
        rig.input.mGround = [stairZ](const JPH::RVec3& p, double ref) -> std::optional<double> {
            const double z = stairZ(p.GetY());
            // Mirror Footfall's real probe window (+30 above, -40 below reference).
            if (z > ref + 30.0 || z < ref - 40.0)
                return std::nullopt;
            return z;
        };

        JPH::Vec3 root(0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 15; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        int stairLandings = 0;
        int alternating = 0;
        int sameSide = 0;
        int lastLanded = -1;
        std::array<bool, 2> wasSwinging{ false, false };
        float maxFootSpread = 0.0f;
        float maxSwingZAboveGround = 0.0f;

        for (int i = 0; i < 150; ++i)
        {
            root.SetZ(static_cast<float>(stairZ(root.GetY())));
            rig.input.mActorZ = root.GetZ();
            const FootfallOutput out = rig.step(JPH::Vec3(0.0f, 260.0f, 0.0f), root);
            const auto& leftF = rig.physics.mBodyTransforms[LeftFoot].mTranslation;
            const auto& rightF = rig.physics.mBodyTransforms[RightFoot].mTranslation;
            const float spread = std::hypot(leftF.GetX() - rightF.GetX(), leftF.GetY() - rightF.GetY());
            maxFootSpread = std::max(maxFootSpread, spread);
            for (int side = 0; side < 2; ++side)
            {
                const auto& f = rig.controller.feet()[side];
                if (f.mSwinging)
                {
                    const float fz = static_cast<float>(
                        rig.physics.mBodyTransforms[side == 0 ? LeftFoot : RightFoot].mTranslation.GetZ());
                    const float gz = static_cast<float>(stairZ(
                        rig.physics.mBodyTransforms[side == 0 ? LeftFoot : RightFoot].mTranslation.GetY()));
                    maxSwingZAboveGround = std::max(maxSwingZAboveGround, fz - gz);
                }
                if (wasSwinging[side] && !out.mSwinging[side])
                {
                    if (f.mPin.GetY() >= 120.0)
                        ++stairLandings;
                    if (lastLanded != -1)
                    {
                        if (lastLanded == side)
                            ++sameSide;
                        else
                            ++alternating;
                    }
                    lastLanded = side;
                }
                wasSwinging[side] = out.mSwinging[side];
            }
        }
        // Must climb onto the stairs smoothly with alternating feet, no splits,
        // and clean riser clearance.
        EXPECT_GE(stairLandings, 4);
        EXPECT_GE(alternating, 4);
        EXPECT_EQ(sameSide, 0);
        EXPECT_LT(maxFootSpread, 110.0f);
        EXPECT_GT(maxSwingZAboveGround, 8.0f);
    }

    TEST(RagdollCoreFootfall, runningStraightDownStairsKeepsRunningGaitWithoutSplits)
    {
        // Shipped stair/tread-snap/descent settings running straight down a
        // standard Morrowind staircase (32 u treads, 16 u drops starting at y=120).
        FootfallSettings settings;
        settings.mTreadSnap = 12.0f;
        settings.mStair = { 0.3f, 0.7f, 0.85f, 0.92f, 3.0f, 1.0f };
        settings.mStepUp = 0.55f;
        settings.mDescent = { 30.0f, 0.8f, 4.0f };

        Rig rig;
        rig.controller = FootfallController(settings);
        const auto stairZ = [](double y) -> double {
            if (y < 120.0)
                return 160.0;
            const int tread = std::min(8, static_cast<int>((y - 120.0) / 32.0) + 1);
            return 160.0 - static_cast<double>(tread) * 16.0;
        };
        rig.input.mGround = [stairZ](const JPH::RVec3& p, double ref) -> std::optional<double> {
            const double z = stairZ(p.GetY());
            if (z > ref + 30.0 || z < ref - 40.0)
                return std::nullopt;
            return z;
        };

        JPH::Vec3 root(0.0f, 0.0f, 160.0f);
        for (int i = 0; i < 15; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        int stairLandings = 0;
        int alternating = 0;
        int sameSide = 0;
        int lastLanded = -1;
        std::array<bool, 2> wasSwinging{ false, false };
        float maxFootSpread = 0.0f;

        for (int i = 0; i < 150; ++i)
        {
            root.SetZ(static_cast<float>(stairZ(root.GetY())));
            rig.input.mActorZ = root.GetZ();
            const FootfallOutput out = rig.step(JPH::Vec3(0.0f, 260.0f, 0.0f), root);
            const auto& leftF = rig.physics.mBodyTransforms[LeftFoot].mTranslation;
            const auto& rightF = rig.physics.mBodyTransforms[RightFoot].mTranslation;
            const float spread = std::hypot(leftF.GetX() - rightF.GetX(), leftF.GetY() - rightF.GetY());
            maxFootSpread = std::max(maxFootSpread, spread);
            for (int side = 0; side < 2; ++side)
            {
                const auto& f = rig.controller.feet()[side];
                if (wasSwinging[side] && !out.mSwinging[side])
                {
                    if (f.mPin.GetY() >= 120.0)
                        ++stairLandings;
                    if (lastLanded != -1)
                    {
                        if (lastLanded == side)
                            ++sameSide;
                        else
                            ++alternating;
                    }
                    lastLanded = side;
                }
                wasSwinging[side] = out.mSwinging[side];
            }
        }
        // Must descend smoothly with alternating feet, no splits, and no deep
        // pelvis squat (running descent drop stays bounded well below 30 u).
        EXPECT_GE(stairLandings, 4);
        EXPECT_GE(alternating, 4);
        EXPECT_EQ(sameSide, 0);
        EXPECT_LT(maxFootSpread, 110.0f);
        EXPECT_LT(rig.controller.pelvisDrop(), 16.0f);
    }

    TEST(RagdollCoreFootfall, sharpRunningTurnWithLaggingPelvisNeverCrossesOrSplits)
    {
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        Rig rig;
        rig.controller = FootfallController(settings);
        std::vector<std::string> traces;
        rig.input.mTrace = [&](const std::string& line) { traces.push_back(line); };

        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 20; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        constexpr float pi = 3.14159265f;
        float cameraYaw = 0.0f;
        float pelvisYaw = 0.0f;
        JPH::Vec3 bodyVel(0.0f, 320.0f, 0.0f);

        JPH::RVec3 leftFootWorld = rig.input.mFrame.worldPosition(rig.physics.mBodyTransforms[LeftFoot].mTranslation);
        JPH::RVec3 rightFootWorld = rig.input.mFrame.worldPosition(rig.physics.mBodyTransforms[RightFoot].mTranslation);

        int landingsAfterCut = 0;
        int crossedOwnHipSide = 0;
        int crossedPostPivotStance = 0;
        float maxPelvisLateralOffset = 0.0f;
        std::array<bool, 2> wasSwinging{ false, false };

        for (int i = 0; i < 120; ++i)
        {
            if (i == 45)
                cameraYaw = 135.0f * pi / 180.0f; // instant 135-deg mouse-flick cut at 320 u/s

            const float maxStepYaw = (240.0f * pi / 180.0f) * rig.input.mDt;
            const float yawDiff = cameraYaw - pelvisYaw;
            pelvisYaw += std::clamp(yawDiff, -maxStepYaw, maxStepYaw);

            const JPH::Vec3 command(std::sin(cameraYaw) * 320.0f, std::cos(cameraYaw) * 320.0f, 0.0f);
            const JPH::Vec3 dv = command - bodyVel;
            const float maxDv = 620.0f * rig.input.mDt;
            bodyVel += dv.Length() > maxDv ? dv.Normalized() * maxDv : dv;

            root += bodyVel * rig.input.mDt;
            rig.input.mYaw = cameraYaw;
            rig.input.mFrame.mReferencePosition = JPH::RVec3(root);
            // OpenMW yaw increases clockwise around +Z: world = Rz(-yaw) * model
            const JPH::Quat refRot = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -cameraYaw);
            rig.input.mFrame.mInverseReferenceRotation = refRot.Conjugated();

            RagdollPose drive = standingPose(JPH::Vec3::sZero());
            rig.physics = standingPose(JPH::Vec3::sZero());
            // Pelvis lags cameraYaw by (cameraYaw - pelvisYaw) in model space.
            const JPH::Quat lagRot = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), cameraYaw - pelvisYaw);
            rig.physics.mBodyTransforms[Pelvis].mRotation = lagRot;
            rig.physics.mBodyTransforms[LeftHip].mTranslation = lagRot * JPH::Vec3(-9.0f, 0.0f, 70.0f);
            rig.physics.mBodyTransforms[RightHip].mTranslation = lagRot * JPH::Vec3(9.0f, 0.0f, 70.0f);
            rig.physics.mBodyTransforms[LeftFoot].mTranslation = rig.input.mFrame.modelPosition(leftFootWorld);
            rig.physics.mBodyTransforms[RightFoot].mTranslation = rig.input.mFrame.modelPosition(rightFootWorld);
            rig.clip = standingPose(JPH::Vec3::sZero());
            rig.input.mCommandVelocity = command;

            FootfallOutput out;
            rig.controller.step(rig.input, drive, out);
            leftFootWorld = rig.input.mFrame.worldPosition(drive.mBodyTransforms[LeftFoot].mTranslation);
            rightFootWorld = rig.input.mFrame.worldPosition(drive.mBodyTransforms[RightFoot].mTranslation);
            rig.physics.mBodyTransforms[LeftFoot].mTranslation = drive.mBodyTransforms[LeftFoot].mTranslation;
            rig.physics.mBodyTransforms[RightFoot].mTranslation = drive.mBodyTransforms[RightFoot].mTranslation;

            if (i >= 45)
            {
                const JPH::Vec3 pelvisFwd(std::sin(pelvisYaw), std::cos(pelvisYaw), 0.0f);
                const JPH::Vec3 pelvisLeft(-pelvisFwd.GetY(), pelvisFwd.GetX(), 0.0f);
                const JPH::RVec3 pelvisWorld = rig.input.mFrame.worldPosition(rig.physics.mBodyTransforms[Pelvis].mTranslation);
                for (int side = 0; side < 2; ++side)
                {
                    if (wasSwinging[side] && !out.mSwinging[side])
                    {
                        ++landingsAfterCut;
                        const float sign = side == 0 ? 1.0f : -1.0f;
                        const JPH::RVec3 landedPin = rig.controller.feet()[side].mPin;
                        const float sideOfPelvis = sign * JPH::Vec3(landedPin - pelvisWorld).Dot(pelvisLeft);
                        if (std::getenv("TURN_SWEEP_TRACE"))
                            std::printf("  SHARP i=%d side=%d sideOfPelvis=%.1f pyaw=%.0f\n", i, side, sideOfPelvis,
                                pelvisYaw * 180.0f / pi);
                        if (sideOfPelvis < -1.0f)
                            ++crossedOwnHipSide;
                        maxPelvisLateralOffset = std::max(maxPelvisLateralOffset, std::abs(sideOfPelvis));
                        if (landingsAfterCut >= 2)
                        {
                            const float stanceWidth = JPH::Vec3(rig.controller.feet()[0].mPin - rig.controller.feet()[1].mPin)
                                                          .Dot(pelvisLeft);
                            if (stanceWidth < 0.0f)
                                ++crossedPostPivotStance;
                        }
                    }
                    wasSwinging[side] = out.mSwinging[side];
                }
            }
            else
            {
                wasSwinging = { out.mSwinging[0], out.mSwinging[1] };
            }
        }

        int runTurnSteps = 0;
        for (const auto& line : traces)
        {
            if (std::getenv("TURN_SWEEP_TRACE") && line.rfind("RAGDOLL_FOOTFALL ", 0) != 0)
                std::printf("  TRACE %s\n", line.c_str());
            if (line.rfind("RAGDOLL_FOOTFALL_TURN_STEP", 0) == 0 && line.find("speed=320.0") != std::string::npos)
                ++runTurnSteps;
        }

        EXPECT_GE(landingsAfterCut, 3);
        EXPECT_EQ(crossedOwnHipSide, 0);
        EXPECT_EQ(crossedPostPivotStance, 0);
        EXPECT_LT(maxPelvisLateralOffset, 50.0f);
        EXPECT_GE(runTurnSteps, 1);
    }

    TEST(RagdollCoreFootfall, sidewaysWalkStepsLeadFootFirstAndGathersWithoutSplits)
    {
        struct CaseResult
        {
            int firstSwingSide = -1;
            int leftStarts = 0;
            int rightStarts = 0;
            int crossedFeet = 0;
            float maxBehindPelvis = 0.0f;
            float maxSpread = 0.0f;
            float avgStanceDepth = 0.0f;
            float maxLeadToeYawDeg = 0.0f;
        };

        const auto runCase = [](JPH::Vec3 velocity, bool armedStance) {
            CaseResult res;
            FootfallSettings settings = FootfallSettings::fromEnvironment();
            Rig rig;
            rig.controller = FootfallController(settings);
            if (armedStance)
            {
                rig.input.mArmed = true;
                rig.input.mStanceShape = std::array<float, 2>{ 12.0f, 10.0f };
            }

            JPH::Vec3 root = JPH::Vec3::sZero();
            // Stand cleanly first so neutral foot rotation & width are learned.
            for (int i = 0; i < 24; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            const JPH::Vec3 travelDir = velocity.Normalized();
            const JPH::Vec3 leftDir(-1.0f, 0.0f, 0.0f);
            const std::size_t leadSide = velocity.Dot(leftDir) >= 0.0f ? 0 : 1;
            float depthSum = 0.0f;
            int depthSamples = 0;

            for (int i = 0; i < 180; ++i)
            {
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(velocity, root, &drives);
                for (int side = 0; side < 2; ++side)
                {
                    if (!out.mSwingStarted[side])
                        continue;
                    if (res.firstSwingSide == -1)
                        res.firstSwingSide = side;
                    if (side == 0)
                        ++res.leftStarts;
                    else
                        ++res.rightStarts;
                }

                if (i >= 15)
                {
                    const JPH::Vec3 pelvisPos = rig.physics.mBodyTransforms[Pelvis].mTranslation;
                    const JPH::Vec3 leftPos = rig.physics.mBodyTransforms[LeftFoot].mTranslation;
                    const JPH::Vec3 rightPos = rig.physics.mBodyTransforms[RightFoot].mTranslation;
                    const JPH::Vec3 diff = leftPos - rightPos;
                    const float flatSpread = std::hypot(diff.GetX(), diff.GetY());
                    res.maxSpread = std::max(res.maxSpread, flatSpread);
                    if (diff.Dot(leftDir) < 2.0f)
                        ++res.crossedFeet;

                    const float behind0 = -JPH::Vec3(leftPos - pelvisPos).Dot(travelDir);
                    const float behind1 = -JPH::Vec3(rightPos - pelvisPos).Dot(travelDir);
                    res.maxBehindPelvis = std::max(res.maxBehindPelvis, std::max(behind0, behind1));

                    depthSum += std::abs(diff.GetY());
                    ++depthSamples;

                    if (!drives.empty())
                    {
                        const Body leadFootBody = leadSide == 0 ? LeftFoot : RightFoot;
                        const JPH::Vec3 footFwd = drives.back().mBodyTransforms[leadFootBody].mRotation * JPH::Vec3::sAxisY();
                        const float yawDeg = std::atan2(-footFwd.GetX(), footFwd.GetY()) * 180.0f / 3.14159265f;
                        if (std::abs(yawDeg) > std::abs(res.maxLeadToeYawDeg))
                            res.maxLeadToeYawDeg = yawDeg;
                    }
                }
            }
            if (depthSamples > 0)
                res.avgStanceDepth = depthSum / static_cast<float>(depthSamples);
            return res;
        };

        // 1. Pure left sideways walk (-95 u/s along X = +left): Left foot (0) leads.
        const CaseResult leftWalk = runCase(JPH::Vec3(-95.0f, 0.0f, 0.0f), false);
        EXPECT_EQ(leftWalk.firstSwingSide, 0);
        EXPECT_GE(leftWalk.leftStarts, 4);
        EXPECT_GE(leftWalk.rightStarts, 4);
        EXPECT_EQ(leftWalk.crossedFeet, 0);
        EXPECT_LT(leftWalk.maxBehindPelvis, 40.0f);
        EXPECT_LT(leftWalk.maxSpread, 58.0f);
        EXPECT_GT(leftWalk.maxLeadToeYawDeg, 6.0f);

        // 2. Pure right sideways walk (+95 u/s along X = -left): Right foot (1) leads.
        const CaseResult rightWalk = runCase(JPH::Vec3(95.0f, 0.0f, 0.0f), false);
        EXPECT_EQ(rightWalk.firstSwingSide, 1);
        EXPECT_GE(rightWalk.leftStarts, 4);
        EXPECT_GE(rightWalk.rightStarts, 4);
        EXPECT_EQ(rightWalk.crossedFeet, 0);
        EXPECT_LT(rightWalk.maxBehindPelvis, 40.0f);
        EXPECT_LT(rightWalk.maxSpread, 58.0f);
        EXPECT_LT(rightWalk.maxLeadToeYawDeg, -6.0f);

        // 3. Armed bladed combat strafe (+110 u/s): retains bladed foot stagger depth.
        const CaseResult armedStrafe = runCase(JPH::Vec3(110.0f, 0.0f, 0.0f), true);
        EXPECT_EQ(armedStrafe.firstSwingSide, 1);
        EXPECT_EQ(armedStrafe.crossedFeet, 0);
        EXPECT_GT(armedStrafe.avgStanceDepth, 6.0f);
        EXPECT_LT(armedStrafe.maxSpread, 64.0f);

        // 4. Fast running strafe (+185 u/s): compact gather instead of 200+ u splits.
        const CaseResult fastStrafe = runCase(JPH::Vec3(185.0f, 0.0f, 0.0f), false);
        EXPECT_EQ(fastStrafe.firstSwingSide, 1);
        EXPECT_GE(fastStrafe.leftStarts, 5);
        EXPECT_GE(fastStrafe.rightStarts, 5);
        EXPECT_EQ(fastStrafe.crossedFeet, 0);
        EXPECT_LT(fastStrafe.maxBehindPelvis, 45.0f);
        EXPECT_LT(fastStrafe.maxSpread, 78.0f);
    }

    TEST(RagdollCoreFootfall, highSpeedSteepHillClimbClearsSlopeWithoutClipping)
    {
        // High-speed mountain scramble up a 40-deg hillside (grade = 0.84 starting at y=60)
        // with lowered scramble crouch: swing feet must clear the rising slope surface
        // instead of dropping mStepUp past 40 u rise or clamping maxSwingZ into the rock.
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        Rig rig;
        rig.controller = FootfallController(settings);

        constexpr double grade = 0.84; // ~40 deg Foyada hillside
        const JPH::Vec3 hillNormal
            = JPH::Vec3(0.0f, static_cast<float>(-grade), 1.0f).Normalized();
        const auto hillZ = [](double y) -> double {
            return y <= 60.0 ? 0.0 : (y - 60.0) * grade;
        };
        rig.input.mGround = [hillZ](const JPH::RVec3& p, double ref) -> std::optional<double> {
            const double z = hillZ(p.GetY());
            // Mirror widened uphill probe window (+110 above, -50 below reference).
            if (z > ref + 110.0 || z < ref - 50.0)
                return std::nullopt;
            return z;
        };
        rig.input.mGroundNormal = [hillNormal](const JPH::RVec3& p, double) -> std::optional<JPH::Vec3> {
            return p.GetY() <= 60.0 ? JPH::Vec3::sAxisZ() : hillNormal;
        };
        rig.input.mExtraCrouch = 15.0f;
        rig.input.mExtraKnee = 34.0f;

        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 18; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        int leftStarts = 0;
        int rightStarts = 0;
        int undergroundSwings = 0;
        float maxMidSwingClearance = 0.0f;

        for (int i = 0; i < 150; ++i)
        {
            const JPH::Vec3 cmd(0.0f, 340.0f, 0.0f);
            const double nextY = root.GetY() + cmd.GetY() * rig.input.mDt;
            root.SetZ(static_cast<float>(hillZ(nextY)));
            rig.input.mActorZ = root.GetZ();
            std::vector<RagdollPose> drives;
            const FootfallOutput out = rig.step(cmd, root, &drives);
            if (out.mSwingStarted[0])
                ++leftStarts;
            if (out.mSwingStarted[1])
                ++rightStarts;

            for (int side = 0; side < 2; ++side)
            {
                if (!out.mSwinging[side] || drives.empty())
                    continue;
                const Body footBody = side == 0 ? LeftFoot : RightFoot;
                const JPH::Vec3 footWorld = drives.back().mBodyTransforms[footBody].mTranslation;
                const float groundHere = static_cast<float>(hillZ(footWorld.GetY()));
                const float clearance = footWorld.GetZ() - groundHere;
                if (clearance < 1.5f)
                    ++undergroundSwings;
                const float phase = rig.controller.feet()[side].mPhase;
                if (phase > 0.35f && phase < 0.70f)
                    maxMidSwingClearance = std::max(maxMidSwingClearance, clearance);
            }
        }

        EXPECT_GE(leftStarts, 5);
        EXPECT_GE(rightStarts, 5);
        EXPECT_EQ(undergroundSwings, 0);
        EXPECT_GT(maxMidSwingClearance, 12.0f);
    }

    TEST(RagdollCoreFootfall, diagonalWalkAndRunMatchForwardCadenceWithoutCrossingLegs)
    {
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        settings.mSideGait = 1.0f;

        const auto measureSteps = [&](JPH::Vec3 cmd) {
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 18; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            int totalStarts = 0;
            int crossedFrames = 0;
            int closeFeetFrames = 0;
            float maxFootFromHip = 0.0f;
            for (int i = 0; i < 180; ++i) // 3.0 s
            {
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(cmd, root, &drives);
                if (out.mSwingStarted[0])
                    ++totalStarts;
                if (out.mSwingStarted[1])
                    ++totalStarts;
                if (!drives.empty())
                {
                    const auto& pose = drives.back().mBodyTransforms;
                    const JPH::Vec3 lFoot = pose[LeftFoot].mTranslation;
                    const JPH::Vec3 rFoot = pose[RightFoot].mTranslation;
                    // Facing +Y: left is -X, so uncrossed has lFoot.X < rFoot.X (within small deadband).
                    if (lFoot.GetX() > rFoot.GetX() + 1.5f)
                        ++crossedFrames;
                    const float footSep = std::hypot(lFoot.GetX() - rFoot.GetX(), lFoot.GetY() - rFoot.GetY());
                    if (footSep < 7.0f)
                        ++closeFeetFrames;
                    const JPH::Vec3 lHip = pose[LeftHip].mTranslation;
                    const JPH::Vec3 rHip = pose[RightHip].mTranslation;
                    maxFootFromHip = std::max(maxFootFromHip,
                        std::max(std::hypot(lFoot.GetX() - lHip.GetX(), lFoot.GetY() - lHip.GetY()),
                            std::hypot(rFoot.GetX() - rHip.GetX(), rFoot.GetY() - rHip.GetY())));
                }
            }
            return std::tuple<int, int, int, float>{ totalStarts, crossedFrames, closeFeetFrames, maxFootFromHip };
        };

        const auto [fwdWalkSteps, fwdWalkCrossed, _1c, _1] = measureSteps(JPH::Vec3(0.0f, 110.0f, 0.0f));
        const auto [diagWalkSteps, diagWalkCrossed, _2c, _2] = measureSteps(JPH::Vec3(77.78f, 77.78f, 0.0f));
        // 45-deg diagonal walk must stay close to straight-forward step count (never ~2x steps)
        // and never cross legs.
        EXPECT_LE(diagWalkSteps, fwdWalkSteps + 3);
        EXPECT_EQ(fwdWalkCrossed, 0);
        EXPECT_EQ(diagWalkCrossed, 0);

        // 45-deg diagonal run uses natural off-axis crossover gait (each foot tracks ahead of its own hip
        // along travel), keeping clear horizontal foot-to-foot spacing (>= 7 u in >= 95% of frames)
        // and staying within anatomical reach.
        const auto [diagRunSteps, _diagCross, diagRunClose, diagRunReach] = measureSteps(JPH::Vec3(198.0f, 198.0f, 0.0f));
        EXPECT_GE(diagRunSteps, 8);
        EXPECT_LE(diagRunClose, 9);
        EXPECT_LT(diagRunReach, 74.0f);

        const auto [fast220Steps, fast220Crossed, _3c, fast220Reach] = measureSteps(JPH::Vec3(0.0f, 568.0f, 0.0f));
        EXPECT_GE(fast220Steps, 14);
        EXPECT_EQ(fast220Crossed, 0);
        EXPECT_LT(fast220Reach, 74.0f);
    }

    // Bookmarks 1:32.8, 1:53.7, 2:33.3 (2026-12-06): running uphill aligns foot soles
    // upward with the hill instead of tip-toeing downward, preserves downhill running,
    // and keeps diagonal hill strides from being chopped short by mTurnCut.
    TEST(RagdollCoreFootfall, uphillRunAlignsFootSolesUpSlopeWithoutTipToeAndPreservesDownhill)
    {
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        settings.mSlope = { 0.85f, 30.0f, 2.0f };
        settings.mTurnCut = { 55.0f, 0.25f };

        const auto measureSlopeFootZ = [&](double grade, JPH::Vec3 cmd) {
            Rig rig;
            rig.controller = FootfallController(settings);
            const JPH::Vec3 normal = JPH::Vec3(0.0f, static_cast<float>(-grade), 1.0f).Normalized();
            const auto surfZ = [grade](double y) { return y * grade; };
            rig.input.mGround = [surfZ](const JPH::RVec3& p, double ref) -> std::optional<double> {
                const double z = surfZ(p.GetY());
                if (z > ref + 110.0 || z < ref - 90.0)
                    return std::nullopt;
                return z;
            };
            rig.input.mGroundNormal = [normal](const JPH::RVec3&, double) -> std::optional<JPH::Vec3> {
                return normal;
            };

            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 16; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            float sumStanceToeZ = 0.0f;
            int stanceSamples = 0;
            int swingStarts = 0;
            for (int i = 0; i < 120; ++i)
            {
                const double nextY = root.GetY() + cmd.GetY() * rig.input.mDt;
                root.SetZ(static_cast<float>(surfZ(nextY)));
                rig.input.mActorZ = root.GetZ();
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(cmd, root, &drives);
                if (out.mSwingStarted[0])
                    ++swingStarts;
                if (out.mSwingStarted[1])
                    ++swingStarts;
                if (i >= 24 && !drives.empty())
                {
                    for (int side = 0; side < 2; ++side)
                    {
                        if (out.mSwinging[side])
                            continue;
                        const Body fb = side == 0 ? LeftFoot : RightFoot;
                        const JPH::Vec3 footFwd = drives.back().mBodyTransforms[fb].mRotation * JPH::Vec3::sAxisY();
                        sumStanceToeZ += footFwd.GetZ();
                        ++stanceSamples;
                    }
                }
            }
            const float avgStanceToeZ = stanceSamples > 0 ? sumStanceToeZ / static_cast<float>(stanceSamples) : 0.0f;
            return std::pair<float, int>{ avgStanceToeZ, swingStarts };
        };

        // Uphill (+0.53 grade ~ 28 deg): stance toes pitch UP along the slope (footFwd.Z > +0.20), never tip-toeing down.
        const auto [uphillToeZ, uphillStarts] = measureSlopeFootZ(0.53, JPH::Vec3(0.0f, 260.0f, 0.0f));
        EXPECT_GT(uphillToeZ, 0.20f);
        EXPECT_GE(uphillStarts, 6);

        // Downhill (-0.40 grade ~ -22 deg): stance toes follow downhill slope cleanly (footFwd.Z < -0.10).
        const auto [downhillToeZ, downhillStarts] = measureSlopeFootZ(-0.40, JPH::Vec3(0.0f, 260.0f, 0.0f));
        EXPECT_LT(downhillToeZ, -0.10f);
        EXPECT_GE(downhillStarts, 6);

        // Diagonal uphill walk with mTurnCut enabled: steady diagonal steps are not chopped into rapid micro-stutters.
        const auto [diagHillToeZ, diagHillStarts] = measureSlopeFootZ(0.42, JPH::Vec3(85.0f, 85.0f, 0.0f));
        EXPECT_GT(diagHillToeZ, 0.10f);
        EXPECT_GE(diagHillStarts, 4);
        EXPECT_LE(diagHillStarts, 12);
    }

    // 10-29-44 high-speed sprint & 0:45.4 cross-slope left-leg bookmark:
    // at 600 u/s both feet cycle briskly into front-side reach ahead of the
    // moving pelvis, and a transient lateral velocity spike during forward
    // running never flings a landing target 35+ u sideways from the hip track.
    TEST(RagdollCoreFootfall, highSpeedSprintCompletesStridesAndBoundsCrossSlopeLateralFlare)
    {
        FootfallSettings settings;
        settings.mCapture = { 1.0f, 12.0f, 0.9f };
        settings.mMotorLead = { 0.06f, 0.03f };
        settings.mContactLand = { 0.65f, 0.20f, 0.45f };

        Rig rig;
        rig.controller = FootfallController(settings);
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 12; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        const JPH::Vec3 sprintCmd(0.0f, 600.0f, 0.0f);
        int leftSwings = 0;
        int rightSwings = 0;
        float bestLeftAhead = -100.0f;
        float bestRightAhead = -100.0f;
        for (int i = 0; i < 90; ++i)
        {
            std::vector<RagdollPose> drives;
            const FootfallOutput out = rig.step(sprintCmd, root, &drives);
            if (out.mSwingStarted[0])
                ++leftSwings;
            if (out.mSwingStarted[1])
                ++rightSwings;
            if (i >= 15 && !drives.empty())
            {
                const float pelvisY = drives.back().mBodyTransforms[Pelvis].mTranslation.GetY();
                const float leftFootY = drives.back().mBodyTransforms[LeftFoot].mTranslation.GetY();
                const float rightFootY = drives.back().mBodyTransforms[RightFoot].mTranslation.GetY();
                bestLeftAhead = std::max(bestLeftAhead, leftFootY - pelvisY);
                bestRightAhead = std::max(bestRightAhead, rightFootY - pelvisY);
            }
        }
        EXPECT_GE(leftSwings, 3);
        EXPECT_GE(rightSwings, 3);
        EXPECT_GT(bestLeftAhead, 16.0f);
        EXPECT_GT(bestRightAhead, 16.0f);

        // Cross-slope lateral surplus spike (+95 u/s sideways while running straight ahead at 320 u/s):
        // landing targets stay within natural lateral hip-track width (<= 22 u from pelvis).
        Rig slopeRig;
        slopeRig.controller = FootfallController(settings);
        JPH::Vec3 slopeRoot = JPH::Vec3::sZero();
        for (int i = 0; i < 12; ++i)
            slopeRig.step(JPH::Vec3::sZero(), slopeRoot);
        const JPH::Vec3 runCmd(0.0f, 320.0f, 0.0f);
        const JPH::Vec3 driftVel(-95.0f, 330.0f, 0.0f);
        float maxLateralTargetFromPelvis = 0.0f;
        for (int i = 0; i < 48; ++i)
        {
            slopeRoot += driftVel * slopeRig.input.mDt;
            RagdollPose drive = standingPose(slopeRoot);
            const auto prevL = slopeRig.physics.mBodyTransforms[LeftFoot].mTranslation;
            const auto prevR = slopeRig.physics.mBodyTransforms[RightFoot].mTranslation;
            slopeRig.physics = standingPose(slopeRoot);
            slopeRig.physics.mBodyTransforms[LeftFoot].mTranslation = prevL;
            slopeRig.physics.mBodyTransforms[RightFoot].mTranslation = prevR;
            slopeRig.clip = standingPose(slopeRoot);
            slopeRig.input.mCommandVelocity = runCmd;
            FootfallOutput out;
            slopeRig.controller.step(slopeRig.input, drive, out);
            slopeRig.physics.mBodyTransforms[LeftFoot].mTranslation = drive.mBodyTransforms[LeftFoot].mTranslation;
            slopeRig.physics.mBodyTransforms[RightFoot].mTranslation = drive.mBodyTransforms[RightFoot].mTranslation;

            const float pelvisX = drive.mBodyTransforms[Pelvis].mTranslation.GetX();
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (!out.mSwinging[side])
                    continue;
                const auto& foot = slopeRig.controller.feet()[side];
                const float rem = std::max(0.0f, 1.0f - foot.mPhase) * foot.mDuration;
                const float touchPelvisX = pelvisX + runCmd.GetX() * rem;
                maxLateralTargetFromPelvis = std::max(
                    maxLateralTargetFromPelvis, std::abs(static_cast<float>(foot.mTarget.GetX()) - touchPelvisX));
            }
        }
        EXPECT_GT(maxLateralTargetFromPelvis, 4.0f);
        EXPECT_LE(maxLateralTargetFromPelvis, 20.0f);
    }

    // Verify Footfall supports boosted and superhuman speeds up to 10000 u/s
    // with play defaults (mMotorLead = {0, 0}): both feet alternate cleanly,
    // reach well ahead of the pelvis, and never get dragged behind the hips.
    TEST(RagdollCoreFootfall, supportsSuperhumanSpeedsWithoutTrailingLegs)
    {
        for (const float speed : { 450.0f, 600.0f, 1100.0f, 3000.0f, 10000.0f })
        {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            // Play defaults leave mMotorLead at {0, 0}; verify without relying on it.
            settings.mMotorLead = { 0.0f, 0.0f };

            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            const JPH::Vec3 cmd(0.0f, speed, 0.0f);
            int leftSwings = 0;
            int rightSwings = 0;
            float bestLeftAhead = -100.0f;
            float bestRightAhead = -100.0f;
            float worstBehind = 0.0f;
            for (int i = 0; i < 120; ++i)
            {
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(cmd, root, &drives);
                if (out.mSwingStarted[0])
                    ++leftSwings;
                if (out.mSwingStarted[1])
                    ++rightSwings;
                if (i >= 20 && !drives.empty())
                {
                    const float pelvisY = drives.back().mBodyTransforms[Pelvis].mTranslation.GetY();
                    const float leftY = drives.back().mBodyTransforms[LeftFoot].mTranslation.GetY();
                    const float rightY = drives.back().mBodyTransforms[RightFoot].mTranslation.GetY();
                    bestLeftAhead = std::max(bestLeftAhead, leftY - pelvisY);
                    bestRightAhead = std::max(bestRightAhead, rightY - pelvisY);
                    worstBehind = std::max(worstBehind, std::max(pelvisY - leftY, pelvisY - rightY));
                }
            }
            EXPECT_GE(leftSwings, 4) << "speed=" << speed;
            EXPECT_GE(rightSwings, 4) << "speed=" << speed;
            EXPECT_GT(bestLeftAhead, 22.0f) << "speed=" << speed;
            EXPECT_GT(bestRightAhead, 22.0f) << "speed=" << speed;
            EXPECT_LT(worstBehind, 56.0f) << "speed=" << speed;
        }
    }

    // Across the 360..460 u/s hip-relative transition band (typical Speed 100..120
    // with Athletics), Footfall must keep world and hip-relative goals cleanly
    // separated before blending so swing targets never dip backward or overstretch.
    // By default the hip-relative target stays out of the run up to
    // sHipRelativeRunSpeed and comes in over the next 130 u/s.
    TEST(RagdollCoreFootfall, hipRelativeTargetComesInPastTheRunTablesCadence)
    {
        for (const float speed : { 300.0f, 532.0f, 850.0f, 1100.0f, 1165.0f, 1230.0f, 1500.0f })
        {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            settings.mMotorLead = { 0.0f, 0.0f };
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            float lastBlend = -1.0f;
            for (int i = 0; i < 30; ++i)
                lastBlend = rig.step(JPH::Vec3(0.0f, speed, 0.0f), root).mHighSpeedRelativeBlend;
            const float x = std::clamp((speed - sHipRelativeRunSpeed) / 130.0f, 0.0f, 1.0f);
            EXPECT_NEAR(lastBlend, x * x * (3.0f - 2.0f * x), 1e-4f) << "speed=" << speed;
        }
    }

    TEST(RagdollCoreFootfall, highSpeedTransitionBandReportsBlendAndKeepsForwardReach)
    {
        for (const float speed : { 375.0f, 397.3f, 415.0f, 437.0f })
        {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            settings.mMotorLead = { 0.0f, 0.0f };
            // The 360 u/s reshaping (_HIGH_SPEED), off by default since the run
            // rows are timed per speed.
            settings.mHighSpeedShaping = 1.0f;

            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            const JPH::Vec3 cmd(0.0f, speed, 0.0f);
            int leftSwings = 0;
            int rightSwings = 0;
            float bestLeftAhead = -100.0f;
            float bestRightAhead = -100.0f;
            float lastBlend = -1.0f;
            for (int i = 0; i < 120; ++i)
            {
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(cmd, root, &drives);
                lastBlend = out.mHighSpeedRelativeBlend;
                if (out.mSwingStarted[0])
                    ++leftSwings;
                if (out.mSwingStarted[1])
                    ++rightSwings;
                if (i >= 20 && !drives.empty())
                {
                    const float pelvisY = drives.back().mBodyTransforms[Pelvis].mTranslation.GetY();
                    const float leftY = drives.back().mBodyTransforms[LeftFoot].mTranslation.GetY();
                    const float rightY = drives.back().mBodyTransforms[RightFoot].mTranslation.GetY();
                    bestLeftAhead = std::max(bestLeftAhead, leftY - pelvisY);
                    bestRightAhead = std::max(bestRightAhead, rightY - pelvisY);
                }
            }
            const float x = std::clamp((speed - 360.0f) / 100.0f, 0.0f, 1.0f);
            const float expectedBlend = x * x * (3.0f - 2.0f * x);
            EXPECT_NEAR(lastBlend, expectedBlend, 1e-4f) << "speed=" << speed;
            EXPECT_GE(leftSwings, 4) << "speed=" << speed;
            EXPECT_GE(rightSwings, 4) << "speed=" << speed;
            EXPECT_GT(bestLeftAhead, 22.0f) << "speed=" << speed;
            EXPECT_GT(bestRightAhead, 22.0f) << "speed=" << speed;
        }
    }

    TEST(FootfallTest, CrouchWalkingTakesCompactStepsInsteadOfFullStandingStrides)
    {
        const auto measureForwardReach = [](bool sneaking) {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            Rig rig;
            rig.controller = FootfallController(settings);
            rig.input.mSneaking = sneaking;
            rig.input.mExtraCrouch = sneaking ? 25.5f : 0.0f;
            rig.input.mExtraKnee = sneaking ? 100.0f : 0.0f;
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            const JPH::Vec3 cmd(0.0f, 99.0f, 0.0f);
            float maxAhead = 0.0f;
            float maxBehind = 0.0f;
            int swings = 0;
            for (int i = 0; i < 120; ++i)
            {
                std::vector<RagdollPose> drives;
                const FootfallOutput out = rig.step(cmd, root, &drives);
                if (out.mSwingStarted[0] || out.mSwingStarted[1])
                    ++swings;
                if (i >= 25 && !drives.empty())
                {
                    const float pelvisY = drives.back().mBodyTransforms[Pelvis].mTranslation.GetY();
                    const float leftY = drives.back().mBodyTransforms[LeftFoot].mTranslation.GetY();
                    const float rightY = drives.back().mBodyTransforms[RightFoot].mTranslation.GetY();
                    maxAhead = std::max({ maxAhead, leftY - pelvisY, rightY - pelvisY });
                    maxBehind = std::max({ maxBehind, pelvisY - leftY, pelvisY - rightY });
                }
            }
            return std::tuple{ swings, maxAhead, maxBehind };
        };

        const auto [standSwings, standAhead, standBehind] = measureForwardReach(false);
        const auto [crouchSwings, crouchAhead, crouchBehind] = measureForwardReach(true);
        EXPECT_GE(crouchSwings, standSwings); // quicker, compact cadence when crouched
        EXPECT_LT(crouchAhead, standAhead);
        EXPECT_LT(crouchBehind, 30.0f);
    }

    // Balmora/Vivec stone staircases use smooth ~43.3 deg inclined collision ramps:
    // running from flat street -> up the 43.3 deg ramp -> exiting onto a flat top deck
    // must alternate cleanly without floating feet (no mStepUp + mSlope double-stack)
    // and without a 1-frame stride overshoot when exiting onto the flat deck.
    TEST(RagdollCoreFootfall, balmora43DegStairRampAvoidsFloatingFeetAndExitOvershoot)
    {
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        settings.mStepUp = 0.55f;
        settings.mSlope = { 0.7f, 25.0f, 2.0f };
        settings.mTreadSnap = 12.0f;
        settings.mStair = { 0.3f, 0.78f, 0.65f, 0.82f, 3.0f, 1.0f };

        Rig rig;
        rig.controller = FootfallController(settings);

        constexpr double rampStart = 120.0;
        constexpr double rampEnd = 340.0;
        constexpr double grade = 0.942; // tan(43.3 deg) — exact Balmora stone stair collision ramp
        const JPH::Vec3 rampNormal = JPH::Vec3(0.0f, static_cast<float>(-grade), 1.0f).Normalized();
        const auto surfaceZ = [=](double y) -> double {
            if (y <= rampStart)
                return 0.0;
            if (y >= rampEnd)
                return (rampEnd - rampStart) * grade;
            return (y - rampStart) * grade;
        };
        rig.input.mGround = [surfaceZ](const JPH::RVec3& p, double ref) -> std::optional<double> {
            const double z = surfaceZ(p.GetY());
            if (z > ref + 96.0 || z < ref - 70.0)
                return std::nullopt;
            return z;
        };
        rig.input.mGroundNormal = [=](const JPH::RVec3& p, double) -> std::optional<JPH::Vec3> {
            return (p.GetY() > rampStart && p.GetY() < rampEnd) ? rampNormal : JPH::Vec3::sAxisZ();
        };

        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 16; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        int rampLandings = 0;
        int sameSide = 0;
        int lastLanded = -1;
        int undergroundSwings = 0;
        float maxLateSwingHover = 0.0f;
        float maxExitOvershoot = 0.0f;
        std::array<bool, 2> wasSwinging{ false, false };

        for (int i = 0; i < 140; ++i)
        {
            const JPH::Vec3 cmd(0.0f, 315.0f, 0.0f);
            const double nextY = root.GetY() + cmd.GetY() * rig.input.mDt;
            root.SetZ(static_cast<float>(surfaceZ(nextY)));
            rig.input.mActorZ = root.GetZ();
            std::vector<RagdollPose> drives;
            const FootfallOutput out = rig.step(cmd, root, &drives);
            for (int side = 0; side < 2; ++side)
            {
                const auto& f = rig.controller.feet()[side];
                if (out.mSwinging[side] && !drives.empty())
                {
                    const Body fb = side == 0 ? LeftFoot : RightFoot;
                    const JPH::Vec3 footWorld = drives.back().mBodyTransforms[fb].mTranslation;
                    const float gz = static_cast<float>(surfaceZ(footWorld.GetY()));
                    const float clearance = footWorld.GetZ() - gz;
                    if (clearance < 1.5f)
                        ++undergroundSwings;
                    if (footWorld.GetY() > rampStart + 20.0f && footWorld.GetY() < rampEnd - 10.0f
                        && f.mPhase >= 0.85f && f.mPhase <= 1.0f)
                        maxLateSwingHover = std::max(maxLateSwingHover, clearance);
                }
                if (root.GetY() >= rampEnd && root.GetY() <= rampEnd + 160.0f && !drives.empty())
                {
                    const Body fb = side == 0 ? LeftFoot : RightFoot;
                    const float ahead = drives.back().mBodyTransforms[fb].mTranslation.GetY()
                        - drives.back().mBodyTransforms[Pelvis].mTranslation.GetY();
                    maxExitOvershoot = std::max(maxExitOvershoot, ahead);
                }
                if (wasSwinging[side] && !out.mSwinging[side])
                {
                    if (f.mPin.GetY() > rampStart && f.mPin.GetY() < rampEnd)
                        ++rampLandings;
                    if (lastLanded != -1 && lastLanded == side)
                        ++sameSide;
                    lastLanded = side;
                }
                wasSwinging[side] = out.mSwinging[side];
            }
        }
        EXPECT_GE(rampLandings, 3);
        EXPECT_EQ(sameSide, 0);
        EXPECT_EQ(undergroundSwings, 0);
        EXPECT_LT(maxLateSwingHover, 18.0f);
        EXPECT_LT(maxExitOvershoot, 58.0f);
    }

    TEST(RagdollCoreFootfall, combatReversalAndStanceMaintainGroundedBaseWithoutSplits)
    {
        // Reproduces the 0:23 / 0:55 guard reversal (+165 u/s -> -135 u/s -> +135 u/s)
        // in combat stance: feet must hold a widened combat base instead of collapsing
        // into a narrow pencil stance, and sharp velocity reversals must never command
        // 75-86 u gymnast splits.
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        Rig rig;
        rig.controller = FootfallController(settings);
        rig.input.mStanceShape = std::array<float, 2>{ 14.5f, 16.0f };
        rig.input.mExtraCrouch = 10.0f;
        rig.input.mExtraKnee = 36.0f;

        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 20; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        float maxReversalTargetSpan = 0.0f;
        float maxActualFootSpan = 0.0f;
        float maxCombatWidth = 0.0f;
        int crossedFrames = 0;
        for (int i = 0; i < 240; ++i)
        {
            const float vy = (i < 50) ? 165.0f : (i < 110) ? -135.0f : (i < 150) ? 135.0f : 45.0f;
            std::vector<RagdollPose> drives;
            rig.step(JPH::Vec3(0.0f, vy, 0.0f), root, &drives);
            const auto& feet = rig.controller.feet();
            const JPH::RVec3 p0 = feet[0].mSwinging ? feet[0].mTarget : feet[0].mPin;
            const JPH::RVec3 p1 = feet[1].mSwinging ? feet[1].mTarget : feet[1].mPin;
            const float span = static_cast<float>(std::hypot(p0.GetX() - p1.GetX(), p0.GetY() - p1.GetY()));
            if (i >= 50 && i < 150)
                maxReversalTargetSpan = std::max(maxReversalTargetSpan, span);
            if (!drives.empty())
            {
                const auto& pose = drives.back().mBodyTransforms;
                const JPH::Vec3 lFoot = pose[LeftFoot].mTranslation;
                const JPH::Vec3 rFoot = pose[RightFoot].mTranslation;
                const float actualSpan = std::hypot(lFoot.GetX() - rFoot.GetX(), lFoot.GetY() - rFoot.GetY());
                if (i >= 50 && i < 150)
                    maxActualFootSpan = std::max(maxActualFootSpan, actualSpan);
                if (i >= 200)
                    maxCombatWidth = std::max(maxCombatWidth, std::abs(rFoot.GetX() - lFoot.GetX()));
                if (lFoot.GetX() > rFoot.GetX() + 1.5f)
                    ++crossedFrames;
            }
        }
        EXPECT_LT(maxActualFootSpan, 62.0f);
        EXPECT_LT(maxReversalTargetSpan, 74.0f);
        EXPECT_GT(maxCombatWidth, 20.0f);
        EXPECT_EQ(crossedFrames, 0);
    }

    TEST(RagdollCoreFootfall, fastRunBandLeavesSub600RunsUntouchedAndFadesIn620To760)
    {
        const FootfallSettings envDefault = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(envDefault.mFastRunShaping[0], 620.0f);
        EXPECT_FLOAT_EQ(envDefault.mFastRunShaping[1], 760.0f);

        setTuningOverride("OPENMW_RAGDOLL_K2_FAST_RUN", std::string("0"));
        refreshTuning();
        const FootfallSettings envOff = FootfallSettings::fromEnvironment();
        EXPECT_FLOAT_EQ(envOff.mFastRunShaping[0], 0.0f);
        EXPECT_FLOAT_EQ(envOff.mFastRunShaping[1], 0.0f);
        setTuningOverride("OPENMW_RAGDOLL_K2_FAST_RUN", std::nullopt);
        refreshTuning();

        for (const float speed : { 360.0f, 450.0f, 542.0f, 600.0f, 620.0f, 690.0f, 745.0f, 760.0f, 790.0f })
        {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            settings.mMotorLead = { 0.0f, 0.0f };
            settings.mFastRunShaping = { 620.0f, 760.0f };
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            float lastBlend = -1.0f;
            for (int i = 0; i < 30; ++i)
                lastBlend = rig.step(JPH::Vec3(0.0f, speed, 0.0f), root).mHighSpeedRelativeBlend;
            const float x = std::clamp((speed - 620.0f) / 140.0f, 0.0f, 1.0f);
            EXPECT_NEAR(lastBlend, x * x * (3.0f - 2.0f * x), 1e-4f) << "speed=" << speed;
            if (speed <= 620.0f)
                EXPECT_FLOAT_EQ(lastBlend, 0.0f) << "speed=" << speed;
        }

        // Bit-for-bit parity at 542 u/s between fast-run band on and off.
        auto runDrive = [](std::array<float, 2> band) {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            settings.mFastRunShaping = band;
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            std::vector<RagdollPose> drives;
            for (int i = 0; i < 60; ++i)
                rig.step(JPH::Vec3(0.0f, 542.0f, 0.0f), root, &drives);
            return drives.back().mBodyTransforms[LeftFoot].mTranslation;
        };
        const JPH::Vec3 offFoot = runDrive({ 0.0f, 0.0f });
        const JPH::Vec3 onFoot = runDrive({ 620.0f, 760.0f });
        EXPECT_FLOAT_EQ(onFoot.GetX(), offFoot.GetX());
        EXPECT_FLOAT_EQ(onFoot.GetY(), offFoot.GetY());
        EXPECT_FLOAT_EQ(onFoot.GetZ(), offFoot.GetZ());
    }

    TEST(RagdollCoreFootfall, fastSprintSwitchAndPureLawsEnforceGroundedSprintAndSub600Parity)
    {
        // Switch defaults to 1 (registered in switchregistry.cpp) and 0 opts out cleanly.
        const FootfallSettings envDefault = FootfallSettings::fromEnvironment();
        EXPECT_TRUE(envDefault.mFastRunSprint);

        setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT", std::string("0"));
        refreshTuning();
        const FootfallSettings envOff = FootfallSettings::fromEnvironment();
        EXPECT_FALSE(envOff.mFastRunSprint);
        setTuningOverride("OPENMW_RAGDOLL_K2_FAST_SPRINT", std::nullopt);
        refreshTuning();

        // Smooth cadence & duty ramp across 560..800 u/s (no step jump) and
        // exact bit-for-bit identity below 620 u/s.
        const std::array<float, 2> band{ 620.0f, 760.0f };
        const float basePeriod = 0.234f; // 2.137 steps/leg/s from footfall-gaits.cfg
        const float baseDuty = 0.22f;
        float prevFreq = 0.5f / basePeriod;
        for (float speed = 560.0f; speed <= 800.0f; speed += 20.0f)
        {
            const FastSprintGait g = fastSprintGait(speed, basePeriod, baseDuty, band, 0.0f, 72.0f);
            const float freq = 0.5f / g.mPeriod;
            if (speed <= 620.0f)
            {
                EXPECT_FLOAT_EQ(g.mBlend, 0.0f) << "speed=" << speed;
                EXPECT_FLOAT_EQ(g.mPeriod, basePeriod) << "speed=" << speed;
                EXPECT_FLOAT_EQ(g.mDuty, baseDuty) << "speed=" << speed;
                EXPECT_FALSE(g.mGroundedStance) << "speed=" << speed;
            }
            else
            {
                EXPECT_GE(freq, prevFreq - 1e-4f) << "speed=" << speed;
                EXPECT_LE(freq - prevFreq, 0.25f) << "step jump at speed=" << speed;
            }
            prevFreq = freq;
        }

        // At 745, 980, 1109 u/s: cadence rises inside 2.9..3.5/s, stance <= 90/speed,
        // dual flight 45..60%, grounded stance active, hip-relative glide off.
        // Past 1300 u/s (e.g. 1450 u/s): cadence saturates and flight extends instead.
        float lastFreq = 0.0f;
        float lastAir = 0.0f;
        for (const float speed : { 745.0f, 980.0f, 1109.0f })
        {
            const FastSprintGait g = fastSprintGait(speed, basePeriod, baseDuty, band, 0.0f, 72.0f);
            const float freq = 0.5f / g.mPeriod;
            const float stanceSec = g.mDuty * 2.0f * g.mPeriod;
            const float dualAirPct = (1.0f - 2.0f * g.mDuty) * 100.0f;
            EXPECT_GT(g.mBlend, 0.90f) << "speed=" << speed;
            EXPECT_TRUE(g.mGroundedStance) << "speed=" << speed;
            EXPECT_FLOAT_EQ(g.mGlideBlend, 0.0f) << "speed=" << speed;
            EXPECT_GE(freq, 2.9f) << "speed=" << speed;
            EXPECT_LE(freq, 3.5f) << "speed=" << speed;
            EXPECT_GT(freq, lastFreq) << "speed=" << speed;
            EXPECT_LE(stanceSec, 90.0f / speed) << "speed=" << speed;
            EXPECT_GE(dualAirPct, 45.0f) << "speed=" << speed;
            EXPECT_LE(dualAirPct, 60.0f) << "speed=" << speed;
            lastFreq = freq;
            lastAir = dualAirPct;
        }
        const FastSprintGait superFast = fastSprintGait(1450.0f, basePeriod, baseDuty, band, 0.0f, 72.0f);
        EXPECT_LE(0.5f / superFast.mPeriod, 3.5f);
        EXPECT_GT((1.0f - 2.0f * superFast.mDuty) * 100.0f, lastAir);
        EXPECT_GT(superFast.mGlideBlend, 0.0f);

        // Sideways strafes yield fast sprint completely.
        const FastSprintGait strafe = fastSprintGait(980.0f, basePeriod, baseDuty, band, 0.60f, 72.0f);
        EXPECT_FLOAT_EQ(strafe.mBlend, 0.0f);
        EXPECT_FALSE(strafe.mGroundedStance);

        // Sprinter swing shape: tucked heel lift, high knee apex, backward paw-back onto floor.
        const FastSprintSwingSample heel = fastSprintSwing(0.22f, -42.0f, 30.0f, 6.0f, 70.0f, 0.22f);
        const FastSprintSwingSample knee = fastSprintSwing(0.42f, -42.0f, 30.0f, 6.0f, 70.0f, 0.22f);
        const FastSprintSwingSample apex = fastSprintSwing(0.56f, -42.0f, 30.0f, 6.0f, 70.0f, 0.22f);
        const FastSprintSwingSample touch = fastSprintSwing(1.00f, -42.0f, 30.0f, 6.0f, 70.0f, 0.22f);
        EXPECT_GT(heel.mLift, 8.0f);
        EXPECT_GT(knee.mLift, heel.mLift);
        EXPECT_GT(apex.mAlong, touch.mAlong);
        EXPECT_NEAR(touch.mAlong, 30.0f, 1e-3f);
        EXPECT_FLOAT_EQ(touch.mLift, 0.0f);
        EXPECT_LT(touch.mAlongVelocity, -40.0f);

        // Asymmetric sagittal hip cone & motor torque scaling: untouched when off,
        // rear stop preserved behind vertical, forward flexion opened ahead of vertical.
        EXPECT_FLOAT_EQ(fastSprintHipPlaneCone(0.90f, 0.8f, 0.0f), 0.90f);
        EXPECT_LE(fastSprintHipPlaneCone(0.90f, -0.3f, 1.0f), 0.80f);
        EXPECT_GE(fastSprintHipPlaneCone(0.90f, 0.6f, 1.0f), 1.40f);
        EXPECT_FLOAT_EQ(fastSprintMotorTorqueScale(980.0f, true, 0.0f), 1.0f);
        EXPECT_GT(fastSprintMotorTorqueScale(980.0f, true, 1.0f),
            fastSprintMotorTorqueScale(980.0f, false, 1.0f));
        EXPECT_GT(fastSprintMotorTorqueScale(980.0f, false, 1.0f), 1.0f);

        // Bit-for-bit controller parity at 542 and 600 u/s with mFastRunSprint on vs off, and at
        // 1,109 u/s: over mFastRunSprintTop the sprinter's gait stays out of it.
        auto runController = [](float speed, bool sprint, bool sideways = false) {
            FootfallSettings settings;
            settings.mCapture = { 1.0f, 12.0f, 0.9f };
            settings.mContactLand = { 0.65f, 0.20f, 0.45f };
            settings.mFastRunShaping = { 620.0f, 760.0f };
            settings.mFastRunSprint = sprint;
            if (sideways)
                settings.mSideGait = 1.0f; // as in play
            Rig rig;
            rig.controller = FootfallController(settings);
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 12; ++i)
                rig.step(JPH::Vec3::sZero(), root);
            std::vector<RagdollPose> drives;
            for (int i = 0; i < 60; ++i)
                rig.step(sideways ? JPH::Vec3(speed, 0.0f, 0.0f) : JPH::Vec3(0.0f, speed, 0.0f), root, &drives);
            return drives.back().mBodyTransforms[LeftFoot].mTranslation;
        };
        // Sideways at 900 u/s the sprinter's gait does not apply: the earlier fast run must stay (review 12-17).
        {
            const JPH::Vec3 offFoot = runController(900.0f, false, true);
            const JPH::Vec3 onFoot = runController(900.0f, true, true);
            EXPECT_FLOAT_EQ(onFoot.GetX(), offFoot.GetX());
            EXPECT_FLOAT_EQ(onFoot.GetY(), offFoot.GetY());
            EXPECT_FLOAT_EQ(onFoot.GetZ(), offFoot.GetZ());
        }
        for (const float speed : { 542.0f, 600.0f, 1109.0f })
        {
            const JPH::Vec3 offFoot = runController(speed, false);
            const JPH::Vec3 onFoot = runController(speed, true);
            EXPECT_FLOAT_EQ(onFoot.GetX(), offFoot.GetX()) << "speed=" << speed;
            EXPECT_FLOAT_EQ(onFoot.GetY(), offFoot.GetY()) << "speed=" << speed;
            EXPECT_FLOAT_EQ(onFoot.GetZ(), offFoot.GetZ()) << "speed=" << speed;
        }
    }

    TEST(RagdollCoreFootfall, airbornePinnedFootExtendsToFloorInsteadOfFoldingKnee)
    {
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        settings.mArmedStanceKnee = 0.8f;
        Rig rig;
        rig.controller = FootfallController(settings);
        rig.input.mArmed = true;
        rig.input.mExtraKnee = 45.0f;
        JPH::Vec3 root = JPH::Vec3::sZero();
        for (int i = 0; i < 16; ++i)
            rig.step(JPH::Vec3::sZero(), root);

        // Step into a walk so one foot swings and the other is pinned in stance.
        rig.step(JPH::Vec3(0.0f, 120.0f, 0.0f), root);
        const std::size_t pinnedSide = rig.controller.feet()[0].mSwinging ? 1 : 0;
        const Body pinnedBody = pinnedSide == 0 ? LeftFoot : RightFoot;

        // Simulate the pinned foot hovering 14 u off the floor with no contact:
        // knee shortening must release immediately so the drive target reaches down
        // to the ground pin instead of folding the knee up into midair levitation.
        rig.physics.mBodyTransforms[pinnedBody].mTranslation.SetZ(20.0f);
        rig.input.mFootContact = std::array<bool, 2>{ pinnedSide != 0, pinnedSide != 1 };
        rig.input.mCommandVelocity = JPH::Vec3(0.0f, 120.0f, 0.0f);
        RagdollPose drive = standingPose(root);
        FootfallOutput out;
        rig.controller.step(rig.input, drive, out);
        ASSERT_TRUE(out.mPinned[pinnedSide]);
        EXPECT_LT(drive.mBodyTransforms[pinnedBody].mTranslation.GetZ(), 10.0f);
    }

    // Dec 23 capture (10-03-08.mp4): Morrowind's vanilla sheathed walkleft/walkright
    // clips rotate Bip01 Pelvis +-90 deg into the travel direction while actor yaw stays 0.
    // Footfall must align its leg frame with the rotated drive hip line so knees bend
    // along travel and feet stay under their own hips instead of twisting 90 deg and kneeling.
    TEST(RagdollCoreFootfall, sheathedWalkLeftRightRotatedPelvisStepsForwardWithoutTwistingKnees)
    {
        constexpr float halfPi = 1.57079632679f;
        FootfallSettings settings = FootfallSettings::fromEnvironment();
        settings.mSideGait = 1.0f;

        const auto makeRotatedPose = [](JPH::Vec3Arg offset, float clipYaw) {
            RagdollPose pose = standingPose(JPH::Vec3::sZero());
            const JPH::Quat rot = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), clipYaw);
            for (auto& body : pose.mBodyTransforms)
            {
                body.mTranslation = offset + rot * body.mTranslation;
                body.mRotation = (rot * body.mRotation).Normalized();
            }
            return pose;
        };

        for (const bool walkLeft : { true, false })
        {
            const float clipYaw = walkLeft ? halfPi : -halfPi;
            const JPH::Vec3 cmd = walkLeft ? JPH::Vec3(-110.0f, 0.0f, 0.0f) : JPH::Vec3(110.0f, 0.0f, 0.0f);
            const JPH::Vec3 travelDir = cmd.Normalized();
            // In the rotated pelvis frame: left = (-travelDir.Y, travelDir.X, 0).
            const JPH::Vec3 rotatedLeft(-travelDir.GetY(), travelDir.GetX(), 0.0f);

            Rig rig;
            rig.controller = FootfallController(settings);
            rig.input.mArmed = false;
            rig.input.mYaw = 0.0f; // Actor yaw stays facing +Y while clip turns pelvis +-90 deg.
            JPH::Vec3 root = JPH::Vec3::sZero();
            for (int i = 0; i < 18; ++i)
                rig.step(JPH::Vec3::sZero(), root);

            int leftStarts = 0;
            int rightStarts = 0;
            int crossedInPelvisFrame = 0;
            int backwardKneeFrames = 0;
            float maxBehindPelvis = 0.0f;
            for (int i = 0; i < 150; ++i)
            {
                root += cmd * rig.input.mDt;
                RagdollPose drive = makeRotatedPose(root, clipYaw);
                const JPH::Vec3 prevL = rig.physics.mBodyTransforms[LeftFoot].mTranslation;
                const JPH::Vec3 prevR = rig.physics.mBodyTransforms[RightFoot].mTranslation;
                rig.physics = makeRotatedPose(root, clipYaw);
                rig.physics.mBodyTransforms[LeftFoot].mTranslation = prevL;
                rig.physics.mBodyTransforms[RightFoot].mTranslation = prevR;
                rig.clip = drive;
                rig.input.mCommandVelocity = cmd;

                FootfallOutput out;
                rig.controller.step(rig.input, drive, out);
                rig.physics.mBodyTransforms[LeftFoot].mTranslation = drive.mBodyTransforms[LeftFoot].mTranslation;
                rig.physics.mBodyTransforms[RightFoot].mTranslation = drive.mBodyTransforms[RightFoot].mTranslation;

                if (out.mSwingStarted[0])
                    ++leftStarts;
                if (out.mSwingStarted[1])
                    ++rightStarts;
                if (i >= 30)
                {
                    const auto& tf = drive.mBodyTransforms;
                    const JPH::Vec3 pel = tf[Pelvis].mTranslation;
                    const JPH::Vec3 lFoot = tf[LeftFoot].mTranslation;
                    const JPH::Vec3 rFoot = tf[RightFoot].mTranslation;
                    if ((lFoot - rFoot).Dot(rotatedLeft) < -1.5f)
                        ++crossedInPelvisFrame;
                    const float lBehind = -(lFoot - pel).Dot(travelDir);
                    const float rBehind = -(rFoot - pel).Dot(travelDir);
                    maxBehindPelvis = std::max({ maxBehindPelvis, lBehind, rBehind });

                    // Verify knee bends forward along the rotated pelvis heading, not 90 deg sideways.
                    for (const auto [hip, knee, foot] : { std::tuple{ LeftHip, LeftKnee, LeftFoot },
                             std::tuple{ RightHip, RightKnee, RightFoot } })
                    {
                        const JPH::Vec3 mid = 0.5f * (tf[hip].mTranslation + tf[foot].mTranslation);
                        const JPH::Vec3 kneeOff = tf[knee].mTranslation - mid;
                        if (kneeOff.LengthSq() > 4.0f && kneeOff.Dot(travelDir) < -1.0f)
                            ++backwardKneeFrames;
                    }
                }
            }
            EXPECT_GE(leftStarts, 2) << (walkLeft ? "walkleft" : "walkright");
            EXPECT_GE(rightStarts, 2) << (walkLeft ? "walkleft" : "walkright");
            EXPECT_EQ(crossedInPelvisFrame, 0) << (walkLeft ? "walkleft" : "walkright");
            EXPECT_EQ(backwardKneeFrames, 0) << (walkLeft ? "walkleft" : "walkright");
            EXPECT_LT(maxBehindPelvis, 40.0f) << (walkLeft ? "walkleft" : "walkright");
        }
    }
}
