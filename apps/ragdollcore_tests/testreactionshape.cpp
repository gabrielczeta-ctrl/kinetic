#include <ragdollcore/reactionshape.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>
#include <vector>

namespace
{
    using namespace RagdollCore;

    constexpr float sPi = 3.14159265f;

    // Standing at the origin, facing +Y: pelvis 100 u up, chest 30 u above
    // it, feet 20 u apart, arms hanging (elbows 28 u under the shoulders).
    ShapeFrame standing()
    {
        ShapeFrame f;
        f.mPelvis = JPH::RVec3(0, 0, 100);
        f.mChest = JPH::RVec3(0, 0, 130);
        f.mFoot = { JPH::RVec3(-10, 0, 0), JPH::RVec3(10, 0, 0) };
        f.mShoulder = { JPH::RVec3(-18, 0, 145), JPH::RVec3(18, 0, 145) };
        f.mElbow = { JPH::RVec3(-18, 0, 117), JPH::RVec3(18, 0, 117) };
        return f;
    }

    TEST(ReactionShapeTest, unchangedPoseMeasuresZero)
    {
        const ShapeFrame f = standing();
        const ShapeSample s = measureReactionShape(f, f, JPH::Vec3(0, 1, 0));
        EXPECT_NEAR(s.mSpineAlong, 0.0f, 1e-3f);
        EXPECT_NEAR(s.mSpineAcross, 0.0f, 1e-3f);
        EXPECT_NEAR(s.mHipAlong, 0.0f, 1e-3f);
        EXPECT_NEAR(s.mHeadLag, 0.0f, 1e-3f);
        EXPECT_NEAR(s.mArmRise[0], 0.0f, 1e-3f);
    }

    // A blow travelling +Y: the chest tipped 30 u along it over a 30 u spine
    // is 45 degrees along, none across; the same tip to the blow's left
    // (-X for a +Y blow) is 45 across.
    TEST(ReactionShapeTest, spineBendSplitsAlongAndAcross)
    {
        const ShapeFrame start = standing();
        ShapeFrame now = start;
        now.mChest = JPH::RVec3(0, 30, 130);
        ShapeSample s = measureReactionShape(start, now, JPH::Vec3(0, 5, 0));
        EXPECT_NEAR(s.mSpineAlong, 45.0f, 0.01f);
        EXPECT_NEAR(s.mSpineAcross, 0.0f, 0.01f);
        now.mChest = JPH::RVec3(-30, 0, 130);
        s = measureReactionShape(start, now, JPH::Vec3(0, 5, 0));
        EXPECT_NEAR(s.mSpineAlong, 0.0f, 0.01f);
        EXPECT_NEAR(s.mSpineAcross, 45.0f, 0.01f);
        // Bent against the blow reads negative; the blow's vertical part is ignored.
        now.mChest = JPH::RVec3(0, -30, 130);
        s = measureReactionShape(start, now, JPH::Vec3(0, 5, 3));
        EXPECT_NEAR(s.mSpineAlong, -45.0f, 0.01f);
    }

    // The pelvis's travel is counted against the feet's midpoint: a body
    // carried whole (feet with it) has no hip shift.
    TEST(ReactionShapeTest, hipShiftIsAgainstTheFeet)
    {
        const ShapeFrame start = standing();
        ShapeFrame now = start;
        now.mPelvis += JPH::RVec3(4, 12, -3);
        ShapeSample s = measureReactionShape(start, now, JPH::Vec3(0, 1, 0));
        EXPECT_NEAR(s.mHipAlong, 12.0f, 1e-3f);
        EXPECT_NEAR(s.mHipAcross, -4.0f, 1e-3f); // +X is the right of a +Y blow
        for (auto& foot : now.mFoot)
            foot += JPH::RVec3(4, 12, 0);
        s = measureReactionShape(start, now, JPH::Vec3(0, 1, 0));
        EXPECT_NEAR(s.mHipAlong, 0.0f, 1e-3f);
        EXPECT_NEAR(s.mHipAcross, 0.0f, 1e-3f);
    }

    // Head lag is the head's tilt against the chest since the blow: whatever
    // the bodies' own rotations at t = 0, turning both together is no lag,
    // the head alone by 20 degrees is 20.
    TEST(ReactionShapeTest, headLagIsRelativeToTheChestAndToTheStart)
    {
        ShapeFrame start = standing();
        start.mHeadRotation = JPH::Quat::sRotation(JPH::Vec3(1, 0, 0), 0.4f);
        start.mChestRotation = JPH::Quat::sRotation(JPH::Vec3(0, 1, 0), -1.2f);
        ShapeFrame now = start;
        const JPH::Quat bow = JPH::Quat::sRotation(JPH::Vec3(1, 0, 0), 0.5f);
        now.mHeadRotation = bow * start.mHeadRotation;
        now.mChestRotation = bow * start.mChestRotation;
        EXPECT_NEAR(measureReactionShape(start, now, JPH::Vec3(0, 1, 0)).mHeadLag, 0.0f, 0.05f);
        now.mHeadRotation = JPH::Quat::sRotation(JPH::Vec3(0, 1, 0), 20.0f * sPi / 180.0f) * start.mHeadRotation;
        now.mChestRotation = start.mChestRotation;
        EXPECT_NEAR(measureReactionShape(start, now, JPH::Vec3(0, 1, 0)).mHeadLag, 20.0f, 0.05f);
    }

    // The plan's arms-out posture: an arm from hanging to straight out to the
    // side rises 90 degrees.
    TEST(ReactionShapeTest, armRiseIsTheUpperArmsElevation)
    {
        const ShapeFrame start = standing();
        ShapeFrame now = start;
        now.mElbow[0] = JPH::RVec3(-46, 0, 145);
        const ShapeSample s = measureReactionShape(start, now, JPH::Vec3(0, 1, 0));
        EXPECT_NEAR(s.mArmRise[0], 90.0f, 0.01f);
        EXPECT_NEAR(s.mArmRise[1], 0.0f, 0.01f);
    }

    TEST(ReactionShapeTest, waitCausesInTheLegsOrder)
    {
        EXPECT_EQ(classifyShapeWait(true, true, true, false), ShapeWait::Catch);
        EXPECT_EQ(classifyShapeWait(false, true, true, false), ShapeWait::Brace);
        EXPECT_EQ(classifyShapeWait(false, false, true, true), ShapeWait::Swing);
        EXPECT_EQ(classifyShapeWait(false, false, false, false), ShapeWait::NoPlan);
        EXPECT_EQ(classifyShapeWait(false, false, false, true), ShapeWait::Gate);
    }

    // 100 Hz: samples at 0.1, 0.3 and 0.7 s; a foot in the air until 0.2 s,
    // the step issued at 0.25 s, its swing from the next step to 0.5 s.
    TEST(ReactionShapeTest, traceSamplesStepsAndWaits)
    {
        ReactionShapeTrace trace;
        const ShapeFrame f = standing();
        trace.begin(f, JPH::Vec3(0, 1, 0));
        const float dt = 0.01f;
        std::vector<float> sampled;
        for (int n = 1; n <= 70; ++n)
        {
            if (const auto due = trace.advance(dt))
            {
                trace.sample(*due, f, "none", "guard");
                sampled.push_back(trace.age());
            }
            const float t = n * dt;
            const bool issued = std::abs(t - 0.25f) < 1e-3f;
            const std::array<bool, 2> swinging{ t < 0.2f, t > 0.255f && t < 0.5f };
            trace.observeLegs(true, issued ? std::optional<int>(1) : std::nullopt, swinging,
                classifyShapeWait(false, false, swinging[0] || swinging[1], true), dt);
        }
        ASSERT_EQ(sampled.size(), 3u);
        EXPECT_NEAR(sampled[0], 0.1f, 0.006f);
        EXPECT_NEAR(sampled[2], 0.7f, 0.006f);
        EXPECT_TRUE(trace.complete());
        ASSERT_TRUE(trace.footOff());
        EXPECT_NEAR(*trace.footOff(), 0.25f, 0.006f);
        ASSERT_TRUE(trace.footDown());
        EXPECT_NEAR(*trace.footDown(), 0.5f, 0.006f);
        EXPECT_NEAR(trace.waited(ShapeWait::Swing), 0.19f, 0.015f);
        EXPECT_NEAR(trace.waited(ShapeWait::Gate), 0.05f, 0.015f);
        EXPECT_NEAR(trace.waited(ShapeWait::Brace), 0.0f, 1e-6f);

        std::ostringstream line;
        trace.write(line);
        const std::string text = line.str();
        EXPECT_NE(text.find("t=0.1 spine=0.0,0.0 hip=0.0,0.0 head=0.0 arm_l=0.0,none arm_r=0.0,guard"), std::string::npos)
            << text;
        EXPECT_NE(text.find("plan=1 step=0.25 down=0.50"), std::string::npos) << text;
        EXPECT_NE(text.find("cut=-"), std::string::npos) << text;
    }

    // A newer blow cuts the line short: the samples not reached read "-".
    TEST(ReactionShapeTest, cutLineMarksTheMissingSamples)
    {
        ReactionShapeTrace trace;
        trace.begin(standing(), JPH::Vec3(1, 0, 0));
        for (int n = 0; n < 15; ++n)
            if (const auto due = trace.advance(0.01f))
                trace.sample(*due, standing(), nullptr, nullptr);
        EXPECT_FALSE(trace.complete());
        std::ostringstream line;
        trace.write(line, trace.age());
        const std::string text = line.str();
        EXPECT_NE(text.find("arm_l=0.0,- arm_r=0.0,-"), std::string::npos) << text;
        EXPECT_NE(text.find("t=0.3 spine=- hip=- head=- arm_l=- arm_r=-"), std::string::npos) << text;
        EXPECT_NE(text.find("plan=0 step=- down=-"), std::string::npos) << text;
        EXPECT_NE(text.find("cut=0.15"), std::string::npos) << text;
    }
}
