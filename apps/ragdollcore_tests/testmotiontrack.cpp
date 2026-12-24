#include <ragdollcore/droproll.hpp>
#include <ragdollcore/motiontrack.hpp>
#include <ragdollcore/scenario.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    MotionTrackRig makeScenarioMotionTrackRig(const RagdollPose& standing)
    {
        MotionTrackRig rig;
        rig.mPelvis = 0;
        rig.mSpine = { 1, 2, 3 };
        rig.mNeck = 4;
        rig.mHead = 5;
        rig.mLeftClavicle = 6;
        rig.mLeftArm = MotionTrackRig::LimbChain{ 7, 8, 9, std::nullopt };
        rig.mRightClavicle = 10;
        rig.mRightArm = MotionTrackRig::LimbChain{ 11, 12, 13, std::nullopt };
        rig.mLeftLeg = MotionTrackRig::LimbChain{ 14, 15, 16, std::nullopt };
        rig.mRightLeg = MotionTrackRig::LimbChain{ 17, 18, 19, std::nullopt };
        calibrateMotionTrackRig(rig, standing);
        return rig;
    }

    RagdollPose makeScenarioStandingPose()
    {
        const auto skeleton = makeScenarioHumanoidSkeleton();
        RagdollPose standing;
        standing.mBodyTransforms.resize(skeleton.mBones.size());
        for (std::size_t i = 0; i < skeleton.mBones.size(); ++i)
            standing.mBodyTransforms[i] = skeleton.mBones[i].mModelTransform;
        return standing;
    }

    TEST(RagdollCoreMotionTrack, parsesCfgContractAndSamplesSmoothly)
    {
        const std::string cfg = R"(
# Sample motion track matching BOARD.md contract
source_leg 0.855

[track testroll]
duration 1.50
progress roll_theta
lead_cap 0.15
stall_timeout 0.35
abort_result fall
root 0.0 0.00 1.00 0.0 0.0 0.0 0.0 0.0 1.0
root 0.5 0.60 0.20 0.0 1.5 0.7071068 0.0 0.0 0.7071068
root 1.0 1.50 0.90 0.0 2.8 0.0 0.0 0.0 1.0
ball spine 0.0 0.0 1.0 0.0
ball spine 0.0 0.6 0.8 0.1
ball spine 0.0 0.0 1.0 0.0
hinge left_knee 0.3
hinge left_knee 1.8
hinge left_knee 0.4
mask 1.0 1.0 0.9 0.2 1.0
mask 1.0 1.0 0.9 0.2 1.0
mask 1.0 1.0 0.9 0.2 1.0
contact right_hand 0.25 0.75 0.15 0.35 -0.20
)";
        auto lib = MotionTrackLibrary::parse(cfg);
        ASSERT_TRUE(lib.has_value());
        EXPECT_NEAR(lib->sourceLegLength(), 0.855f, 1e-4f);
        const MotionTrack* track = lib->find("testroll");
        ASSERT_NE(track, nullptr);
        EXPECT_EQ(track->mProgress, MotionProgressSignal::RollTheta);
        EXPECT_EQ(track->mAbortResult, MotionAbortResult::Fall);

        const MotionTrackSample mid = track->sample(0.5f);
        EXPECT_NEAR(mid.mPelvisZ, 0.20f, 1e-4f);
        EXPECT_NEAR(mid.mTravel.GetY(), 1.5f, 1e-4f);
        EXPECT_NEAR(mid.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)], 1.8f, 1e-4f);
        EXPECT_NEAR(mid.mMasks[static_cast<std::size_t>(MotionLimbChannel::RightArm)], 0.2f, 1e-4f);
        // Non-uniform phase rate: first half covers ds=0.5 in 0.6s (0.833/s),
        // second half covers ds=0.5 in 0.9s (0.556/s).
        EXPECT_GT(track->sample(0.25f).mPhaseRate, track->sample(0.75f).mPhaseRate);

        const auto contactMid = mid.activeContact(MotionEffector::RightHand);
        ASSERT_TRUE(contactMid.has_value());
        EXPECT_NEAR(contactMid->mWeight, 1.0f, 1e-3f);
        EXPECT_FALSE(track->sample(0.05f).activeContact(MotionEffector::RightHand).has_value());
    }

    TEST(RagdollCoreMotionTrack, builtInDefaultsIncludeAllKimodoRollsAndGetUps)
    {
        const MotionTrackLibrary lib = MotionTrackLibrary::builtInDefaults();
        for (const char* name :
            { "rollcombat", "rollrun", "rolldrop", "rollleft", "rollright", "rollback", "getupfront", "getupback" })
        {
            const MotionTrack* track = lib.find(name);
            ASSERT_NE(track, nullptr) << name;
            EXPECT_TRUE(track->valid()) << name;
            const MotionTrackSample mid = track->sample(0.5f);
            EXPECT_TRUE(std::isfinite(mid.mPelvisZ)) << name;
            EXPECT_TRUE(mid.mRootOrientation.IsNormalized()) << name;
        }
    }

    TEST(RagdollCoreMotionTrack, progressGatedPlayerCapsLeadAndDetectsStall)
    {
        const MotionTrackLibrary lib = MotionTrackLibrary::builtInDefaults();
        const MotionTrack* roll = lib.find("rollcombat");
        ASSERT_NE(roll, nullptr);

        MotionTrackPlayer player;
        player.start(roll);
        // Freeze measured progress at 0.20 -> phase advances up to 0.20 + leadCap, then stalls.
        bool stalled = false;
        for (int i = 0; i < 60 && !stalled; ++i)
        {
            const MotionTrackStep step = player.step({ 1.0f / 60.0f, 0.20f, true, 1.0f });
            EXPECT_LE(step.mS, 0.20f + roll->mLeadCap + 1e-4f);
            stalled = step.mStalled;
        }
        EXPECT_TRUE(stalled);

        // Now advance measured progress smoothly to 1.0 -> finishes cleanly without stalling.
        player.start(roll);
        bool finished = false;
        for (int i = 0; i < 160 && !finished; ++i)
        {
            const float measured = std::min(1.0f, static_cast<float>(i) / 90.0f);
            const MotionTrackStep step = player.step({ 1.0f / 60.0f, measured, true, 1.0f });
            EXPECT_FALSE(step.mStalled);
            finished = step.mFinished;
        }
        EXPECT_TRUE(finished);
    }

    TEST(RagdollCoreMotionTrack, anatomicalFrameAndFallenOrientationClassifyCleanly)
    {
        const JPH::Quat frame = buildAnatomicalFrame(JPH::Vec3::sAxisX(), JPH::Vec3::sAxisZ());
        EXPECT_TRUE(frame.IsClose(JPH::Quat::sIdentity(), 1e-5f));

        EXPECT_EQ(classifyFallenOrientation(JPH::Vec3(0.0f, 0.0f, -1.0f), JPH::Vec3::sAxisX()), FallenOrientation::Prone);
        EXPECT_EQ(classifyFallenOrientation(JPH::Vec3(0.0f, 0.0f, 1.0f), JPH::Vec3::sAxisX()), FallenOrientation::Supine);
        EXPECT_EQ(classifyFallenOrientation(JPH::Vec3::sAxisY(), JPH::Vec3(0.0f, 0.0f, -1.0f)), FallenOrientation::RightSide);
        EXPECT_EQ(classifyFallenOrientation(JPH::Vec3::sAxisY(), JPH::Vec3(0.0f, 0.0f, 1.0f)), FallenOrientation::LeftSide);
    }

    TEST(RagdollCoreMotionTrack, applyToPoseRespectsArmedRightArmMask)
    {
        const RagdollPose standing = makeScenarioStandingPose();
        const MotionTrackRig rig = makeScenarioMotionTrackRig(standing);

        const MotionTrackLibrary lib = MotionTrackLibrary::builtInDefaults();
        const MotionTrackSample sample = lib.find("rollcombat")->sample(0.5f);

        RagdollPose pose = standing;
        // Mask out RightArm (weapon hand = 0.0f) while letting legs/trunk/left arm track.
        const std::array<float, sMotionLimbChannelCount> mask{ 1.0f, 1.0f, 1.0f, 0.0f, 1.0f };
        EXPECT_TRUE(applyMotionTrackToPose(pose, rig, sample, mask, 1.0f));

        // Weapon arm stays rigidly attached to the chest (its orientation relative to spine2
        // does not change toward the roll track), whereas the unmasked LeftArm moves cleanly.
        const JPH::Quat standingRRel = standing.mBodyTransforms[3].mRotation.Conjugated() * standing.mBodyTransforms[11].mRotation;
        const JPH::Quat posedRRel = pose.mBodyTransforms[3].mRotation.Conjugated() * pose.mBodyTransforms[11].mRotation;
        EXPECT_TRUE(posedRRel.IsClose(standingRRel, 1e-4f));

        const JPH::Quat standingLRel = standing.mBodyTransforms[3].mRotation.Conjugated() * standing.mBodyTransforms[7].mRotation;
        const JPH::Quat posedLRel = pose.mBodyTransforms[3].mRotation.Conjugated() * pose.mBodyTransforms[7].mRotation;
        EXPECT_FALSE(posedLRel.IsClose(standingLRel, 1e-2f));

        // Left leg moved into tuck.
        EXPECT_FALSE(pose.mBodyTransforms[16].mTranslation.IsClose(standing.mBodyTransforms[16].mTranslation, 1e-2f));
    }

    TEST(RagdollCoreMotionTrack, parsesStrikePhaseMarkersWarpsAndMirrorsCleanly)
    {
        const std::string cfg = R"(
source_leg 0.855

[track cut2hright]
duration 2.40
progress none
root 0.0 0.0 1.0 0.0 0.0 0.0 0.0 0.0 1.0
root 1.0 2.4 1.0 0.0 0.2 0.0 0.0 0.0 1.0
ball spine 0.15 0.10 0.98 0.35
ball spine -0.25 0.20 0.94 -0.45
ball left_upper_arm -0.40 0.30 -0.86 0.20
ball left_upper_arm -0.10 0.50 -0.86 0.10
ball right_upper_arm 0.50 0.10 -0.86 -0.30
ball right_upper_arm 0.20 0.60 -0.77 -0.15
hinge left_elbow 0.5
hinge left_elbow 0.7
hinge right_elbow 1.1
hinge right_elbow 0.4
phase wind_peak 0.42
phase cut_end 0.72
strike_hand right

[track heavycleave]
duration 3.30
progress none
root 0.0 0.0 1.0 0.0 0.0 0.0 0.0 0.0 1.0
root 1.0 3.3 1.0 0.0 0.2 0.0 0.0 0.0 1.0
phase wind_peak 0.45
phase cut_end 0.65
strike_hand left
)";
        auto lib = MotionTrackLibrary::parse(cfg);
        ASSERT_TRUE(lib.has_value());
        const MotionTrack* cut2h = lib->find("cut2hright");
        ASSERT_NE(cut2h, nullptr);
        ASSERT_TRUE(cut2h->mWindPeakS.has_value());
        ASSERT_TRUE(cut2h->mCutEndS.has_value());
        ASSERT_TRUE(cut2h->mStrikeHand.has_value());
        EXPECT_NEAR(*cut2h->mWindPeakS, 0.42f, 1e-4f);
        EXPECT_NEAR(*cut2h->mCutEndS, 0.72f, 1e-4f);
        EXPECT_EQ(*cut2h->mStrikeHand, 1u);

        // Phase warping maps Guard/Wind/Cut/Recover cleanly onto wind_peak / cut_end.
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Guard, 0.5f), 0.0f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Wind, 0.5f), 0.21f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Wind, 1.0f), 0.42f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Cut, 0.0f), 0.42f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Cut, 0.5f), 0.57f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Cut, 1.0f), 0.72f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Recover, 0.5f), 0.86f, 1e-5f);
        EXPECT_NEAR(cut2h->strikePhase(MotionStrikeStage::Recover, 1.0f), 1.0f, 1e-5f);

        // Track selection mirrors cut2hright for 2H backhand when cut2hleft is absent,
        // and auto-mirrors left-handed heavycleave fallback for right-handed fighters.
        const auto selRight = selectStrikeMotionTrack(*lib, true, "forehand", true);
        EXPECT_EQ(selRight.mTrack, cut2h);
        EXPECT_FALSE(selRight.mMirrorX);
        const auto selLeft = selectStrikeMotionTrack(*lib, true, "backhand", true);
        EXPECT_EQ(selLeft.mTrack, cut2h);
        EXPECT_TRUE(selLeft.mMirrorX);
        const auto selChopFallback = selectStrikeMotionTrack(*lib, true, "chop", true);
        EXPECT_EQ(selChopFallback.mTrack, lib->find("heavycleave"));
        EXPECT_TRUE(selChopFallback.mMirrorX);

        // Sagittal mirroring flips X direction + twist, swaps left/right limbs, and is involutive.
        const MotionTrackSample s0 = cut2h->sample(0.25f);
        const MotionTrackSample m1 = mirrorMotionTrackSampleX(s0);
        const MotionTrackSample m2 = mirrorMotionTrackSampleX(m1);
        EXPECT_NEAR(m1.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mDirection.GetX(),
            -s0.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mDirection.GetX(), 1e-5f);
        EXPECT_NEAR(m1.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mTwist,
            -s0.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mTwist, 1e-5f);
        EXPECT_NEAR(m1.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)],
            s0.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightElbow)], 1e-5f);
        EXPECT_NEAR(m2.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mDirection.GetX(),
            s0.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].mDirection.GetX(), 1e-5f);
        EXPECT_NEAR(m2.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)],
            s0.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)], 1e-5f);

        // Pre-mirrored `cut2hleft` carries `strike_hand left` from X-mirroring `cut2hright`;
        // selecting it for a right-handed fighter must NOT double-mirror it back to the right side.
        MotionTrack cut2hLeft = *cut2h;
        cut2hLeft.mName = "cut2hleft";
        cut2hLeft.mStrikeHand = 0;
        lib->insertOrReplace(cut2hLeft);
        const auto selPreMirroredLeft = selectStrikeMotionTrack(*lib, true, "backhand", true);
        ASSERT_NE(selPreMirroredLeft.mTrack, nullptr);
        EXPECT_EQ(selPreMirroredLeft.mTrack->mName, "cut2hleft");
        EXPECT_FALSE(selPreMirroredLeft.mMirrorX);
        const auto selPreMirroredLeftHanded = selectStrikeMotionTrack(*lib, true, "backhand", false);
        ASSERT_NE(selPreMirroredLeftHanded.mTrack, nullptr);
        EXPECT_EQ(selPreMirroredLeftHanded.mTrack->mName, "cut2hleft");
        EXPECT_TRUE(selPreMirroredLeftHanded.mMirrorX);

        // Rising roll-counter cuts (`risecut1h`/`risecut2h`) reject descending lines and mirror left-wound cuts.
        MotionTrack rise2h = *cut2h;
        rise2h.mName = "risecut2h";
        rise2h.mStrikeHand = 1;
        lib->insertOrReplace(rise2h);
        const auto riseFore = selectRisingStrikeMotionTrack(*lib, true, "forehand", true);
        ASSERT_NE(riseFore.mTrack, nullptr);
        EXPECT_EQ(riseFore.mTrack->mName, "risecut2h");
        EXPECT_FALSE(riseFore.mMirrorX);
        const auto riseBack = selectRisingStrikeMotionTrack(*lib, true, "backhand", true);
        ASSERT_NE(riseBack.mTrack, nullptr);
        EXPECT_TRUE(riseBack.mMirrorX);
        EXPECT_EQ(selectRisingStrikeMotionTrack(*lib, true, "chop", true).mTrack, nullptr);
        EXPECT_EQ(selectRisingStrikeMotionTrack(*lib, true, "down-left", true).mTrack, nullptr);
        EXPECT_EQ(selectRisingStrikeMotionTrack(*lib, true, "down-right", true).mTrack, nullptr);
    }

    TEST(RagdollCoreMotionTrack, tuckRollArmedSampleKeepsArmedArmsInFrontOfChest)
    {
        const std::filesystem::path cfgPath = std::filesystem::path(RAGDOLLCORE_TEST_DATA_DIR) / "motion-tracks.cfg";
        const auto lib = MotionTrackLibrary::load(cfgPath);
        ASSERT_TRUE(lib.has_value());
        const MotionTrack* rollback = lib->find("rollback");
        ASSERT_NE(rollback, nullptr);

        // Verify raw rollback indeed swings arms behind the torso (Y < 0) at mid-roll,
        // and tuckRollArmedSample keeps both arms forward (+Y) & tucked down (-Z) for 2H.
        bool sawRawBehind = false;
        for (int i = 0; i <= 20; ++i)
        {
            const float s = static_cast<float>(i) / 20.0f;
            MotionTrackSample raw = rollback->sample(s);
            const auto& rawL = raw.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftUpperArm)].mDirection;
            const auto& rawR = raw.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)].mDirection;
            if (rawL.GetY() < -0.1f || rawR.GetY() < -0.1f)
                sawRawBehind = true;

            MotionTrackSample tucked2h = raw;
            tuckRollArmedSample(tucked2h, true, true, true, false);
            const auto& l2h = tucked2h.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftUpperArm)].mDirection;
            const auto& r2h = tucked2h.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)].mDirection;
            EXPECT_GT(l2h.GetY(), 0.35f);
            EXPECT_GT(r2h.GetY(), 0.35f);
            EXPECT_LT(l2h.GetZ(), -0.60f);
            EXPECT_LT(r2h.GetZ(), -0.60f);
            EXPECT_GE(tucked2h.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)], 1.4f);
            EXPECT_GE(tucked2h.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightElbow)], 1.4f);
            EXPECT_FALSE(tucked2h.activeContact(MotionEffector::LeftHand).has_value());
            EXPECT_FALSE(tucked2h.activeContact(MotionEffector::RightHand).has_value());

            // Unarmed rolls must remain untouched.
            MotionTrackSample unarmed = raw;
            tuckRollArmedSample(unarmed, false, false, false, false);
            EXPECT_NEAR(unarmed.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)].mDirection.GetY(),
                rawR.GetY(), 1e-5f);
        }
        EXPECT_TRUE(sawRawBehind);
    }

    TEST(RagdollCoreMotionTrack, verifiesRealKimodoTracksAgainstExpectFixtures)
    {
        const std::filesystem::path cfgPath = std::filesystem::path(RAGDOLLCORE_TEST_DATA_DIR) / "motion-tracks.cfg";
        const auto lib = MotionTrackLibrary::load(cfgPath);
        ASSERT_TRUE(lib.has_value()) << "Failed to load " << cfgPath.string();
        EXPECT_GE(lib->size(), 109u);

        const RagdollPose standing = makeScenarioStandingPose();
        const MotionTrackRig rig = makeScenarioMotionTrackRig(standing);
        const JPH::Quat invBindPel = rig.mBindPelvisFrame.Conjugated();

        // Required core tracks across rolls, ukemi, get-ups, magic, deaths, balance,
        // and Run 5 hybrid combat strikes, stances, reactive blocks/parries, stealth, and roll counters.
        const char* const requiredTracks[] = {
            "rollfwd", "rollcombat", "rollback", "rollleft", "rollright",
            "rolldrop2", "rollrunfast", "rollleftcombat", "rollrightcombat",
            "ukemiback", "ukemiside", "getupfront", "getupback", "getupside",
            "getuparmed", "getuptired", "magicblast", "magicshock", "magicfrost",
            "magicdrain", "agonycollapse", "headshotdrop", "teeter", "runshoved",
            "dodgeleft2", "dodgeright2", "dodgeback2",
            "cut1hright", "cut1hleft", "cut1hchop", "cut1hthrust",
            "cut2hright", "cut2hleft", "cut2hchop", "cut2hthrust",
            "risecut1h", "risecut2h", "duckslip",
            "stance1hshield", "stance2hguard",
            "shieldblockhit", "parryrecoil", "casttarget",
            "crouchidle", "crouchdown",
        };
        for (const char* name : requiredTracks)
            EXPECT_NE(lib->find(name), nullptr) << "Missing required track " << name;
        const char* const phaseTaggedTracks[] = {
            "cut1hright", "cut1hleft", "cut1hchop", "cut1hthrust",
            "cut2hright", "cut2hleft", "cut2hchop", "cut2hthrust",
            "risecut1h", "risecut2h", "shieldblockhit", "parryrecoil", "casttarget",
        };
        for (const char* name : phaseTaggedTracks)
        {
            const MotionTrack* t = lib->find(name);
            ASSERT_NE(t, nullptr) << "Missing phase-tagged track " << name;
            EXPECT_TRUE(t->mWindPeakS.has_value()) << name;
            EXPECT_TRUE(t->mCutEndS.has_value()) << name;
            EXPECT_TRUE(t->mStrikeHand.has_value()) << name;
        }

        std::vector<float> allErrorsDeg;
        std::vector<std::pair<float, std::string>> worstCases;
        std::size_t checkedTracks = 0;

        for (const auto& [name, track] : lib->tracks())
        {
            ASSERT_TRUE(track.valid()) << name;
            ASSERT_FALSE(track.mExpects.empty()) << name;
            ++checkedTracks;

            for (const auto& check : track.mExpects)
            {
                const MotionTrackSample sample = track.sample(check.mS);
                RagdollPose pose = standing;
                ASSERT_TRUE(applyMotionTrackToPose(pose, rig, sample)) << name;

                std::size_t a = 0;
                std::size_t b = 0;
                if (check.mBone == "left_thigh")        { a = 14; b = 15; }
                else if (check.mBone == "left_calf")    { a = 15; b = 16; }
                else if (check.mBone == "right_thigh")  { a = 17; b = 18; }
                else if (check.mBone == "right_calf")   { a = 18; b = 19; }
                else if (check.mBone == "left_upper_arm")  { a = 7; b = 8; }
                else if (check.mBone == "left_forearm")    { a = 8; b = 9; }
                else if (check.mBone == "right_upper_arm") { a = 11; b = 12; }
                else if (check.mBone == "right_forearm")   { a = 12; b = 13; }
                else
                    continue;

                const JPH::Vec3 modelDir
                    = (pose.mBodyTransforms[b].mTranslation - pose.mBodyTransforms[a].mTranslation).Normalized();
                const JPH::Vec3 pelDir = (invBindPel * modelDir).Normalized();
                const JPH::Vec3 headingDir = (sample.mRootOrientation * pelDir).Normalized();
                const float dot = std::clamp(headingDir.Dot(check.mDirection.Normalized()), -1.0f, 1.0f);
                const float errDeg = std::acos(dot) * (180.0f / std::numbers::pi_v<float>);
                allErrorsDeg.push_back(errDeg);
                worstCases.emplace_back(errDeg, name + "@" + std::to_string(check.mS) + ":" + check.mBone);
            }
        }

        ASSERT_FALSE(allErrorsDeg.empty());
        std::sort(allErrorsDeg.begin(), allErrorsDeg.end());
        std::sort(worstCases.begin(), worstCases.end(),
            [](const auto& x, const auto& y) { return x.first > y.first; });
        const float medianDeg = allErrorsDeg[allErrorsDeg.size() / 2];
        const float p95Deg = allErrorsDeg[static_cast<std::size_t>(allErrorsDeg.size() * 0.95)];
        const float p99Deg = allErrorsDeg[static_cast<std::size_t>(allErrorsDeg.size() * 0.99)];
        const float maxErrorDeg = worstCases.front().first;
        std::cout << "[MotionTrack expect] tracks=" << checkedTracks << " checks=" << allErrorsDeg.size()
                  << " median=" << medianDeg << " deg, p95=" << p95Deg << " deg, p99=" << p99Deg
                  << " deg, max=" << maxErrorDeg << " deg (" << worstCases.front().second << ")\n";
        for (std::size_t i = 0; i < std::min<std::size_t>(5, worstCases.size()); ++i)
            std::cout << "  worst[" << i << "]: " << worstCases[i].first << " deg (" << worstCases[i].second << ")\n";
        // Gate on median and p95 (nearly straight limbs have weakly defined poles
        // up to ~15 deg, whereas frame/sign bugs cause 40-180 deg flips).
        EXPECT_LT(medianDeg, 3.0f);
        EXPECT_LT(p95Deg, 8.0f);
        EXPECT_LT(maxErrorDeg, 25.0f) << "worst=" << worstCases.front().second;
    }

    TEST(RagdollCoreMotionTrack, progressInversionMapsNonLinearRollProgressCleanly)
    {
        const std::filesystem::path cfgPath = std::filesystem::path(RAGDOLLCORE_TEST_DATA_DIR) / "motion-tracks.cfg";
        const auto lib = MotionTrackLibrary::load(cfgPath);
        ASSERT_TRUE(lib.has_value());
        const MotionTrack* roll = lib->find("rollcombat");
        ASSERT_NE(roll, nullptr);
        EXPECT_EQ(roll->mProgress, MotionProgressSignal::RollTheta);
        // At 50% of actual roll rotation (measured=0.5), phaseForProgress should map to a valid phase
        // whose sampled progress_at matches 0.5 within interpolation precision.
        const float s50 = roll->phaseForProgress(0.5f);
        EXPECT_GT(s50, 0.1f);
        EXPECT_LT(s50, 0.9f);
        EXPECT_NEAR(roll->sample(s50).mProgressAt, 0.5f, 0.05f);
    }

    TEST(RagdollCoreDropRollKimodo, combatRollUsesRealHandWindowAndNoSlowFallTrap)
    {
        const JPH::Vec3 axis = -JPH::Vec3::sAxisX();
        DropRollState state;
        state.mPhase = RootRollPhase::Absorb;
        DropRollInput in;
        in.mDt = 1.0f / 60.0f;
        in.mAxis = axis;
        in.mAlong = 5.0f; // stationary combat roll (< 20 u/s legacy slow-trap threshold!)
        in.mImpact = 0.0f;
        in.mFootSupported = true;
        DropRollSettings settings;
        settings.mUseKimodoProfile = true;
        settings.mStyle = RollStyle::ForwardCombat;

        float theta = 0.0f;
        bool plantedBefore60Deg = false;
        bool plantedInMidRoll = false;
        const char* end = nullptr;
        for (int i = 0; i < 240 && !end; ++i)
        {
            state.mPhaseTime += in.mDt;
            state.mTotal += in.mDt;
            theta += (state.mTarget - theta) * 0.45f;
            in.mPelvisUp = JPH::Vec3(0.0f, std::sin(theta), std::cos(theta));
            in.mTorsoUp = state.mPhase == RootRollPhase::Rise ? JPH::Vec3::sAxisZ() : in.mPelvisUp;
            const DropRollStep step = stepDropRoll(state, in, settings);
            if (step.mPlantHands && theta < 1.0f)
                plantedBefore60Deg = true;
            if (step.mPlantHands && theta >= 1.6f && theta <= 4.5f)
                plantedInMidRoll = true;
            end = step.mEnd;
            if (end)
                EXPECT_FALSE(step.mFall);
        }
        EXPECT_FALSE(plantedBefore60Deg);
        EXPECT_TRUE(plantedInMidRoll);
        ASSERT_NE(end, nullptr);
        EXPECT_STREQ(end, "stand");
        EXPECT_TRUE(state.mHandsReleased);
    }

    TEST(RagdollCoreDropRollKimodo, lowSideRollStaysLowAndTucked)
    {
        for (float theta = 0.0f; theta < 5.0f; theta += 0.1f)
        {
            EXPECT_LT(lowSideRollPelvisHeight(theta), 0.56f);
            EXPECT_GT(lowSideRollPelvisHeight(theta), 0.2f);
        }
        MotionTrackSample sample;
        sample.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)].mDirection = JPH::Vec3(0.0f, 0.0f, -1.0f);
        MotionTrackSample untouched = sample;
        tuckRollLegsSample(untouched, 0.0f);
        EXPECT_LT(untouched.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)].mDirection.GetZ(), -0.99f);
        tuckRollLegsSample(sample, 1.0f);
        EXPECT_GT(sample.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)].mDirection.GetY(), 0.9f);
        EXPECT_GE(sample.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightKnee)], 2.2f);
    }

    TEST(RagdollCoreDropRollKimodo, ukemiBreakfallGatesByAcrobaticsAndHeadTrauma)
    {
        UkemiInput in;
        in.mAcrobatics = 30.0f;
        in.mHorizontalSpeed = 160.0f;
        in.mFallDirection = JPH::Vec3(0.0f, -1.0f, 0.0f);
        in.mFacing = JPH::Vec3(0.0f, 1.0f, 0.0f);
        // Low Acrobatics without deliberate crouch does not auto-ukemi.
        EXPECT_FALSE(evaluateUkemiBreakfall(in).mTrigger);

        // Deliberate player crouch with Acrobatics 30 triggers backward ukemi.
        in.mPlayerCrouching = true;
        const auto crouchDecision = evaluateUkemiBreakfall(in);
        EXPECT_TRUE(crouchDecision.mTrigger);
        EXPECT_EQ(crouchDecision.mStyle, RollStyle::Backward);

        // A slow knock rolls only a nimble player.
        in.mPlayerCrouching = false;
        in.mAcrobatics = 75.0f;
        in.mHorizontalSpeed = 100.0f;
        EXPECT_FALSE(evaluateUkemiBreakfall(in).mTrigger);
        in.mNimblePlayer = true;
        EXPECT_TRUE(evaluateUkemiBreakfall(in).mTrigger);
        in.mNimblePlayer = false;
        in.mHorizontalSpeed = 160.0f;

        // High Acrobatics (75) auto-ukemis sideways knockback into Left/Right roll.
        in.mPlayerCrouching = false;
        in.mAcrobatics = 75.0f;
        in.mFallDirection = JPH::Vec3(1.0f, 0.0f, 0.0f);
        const auto sideDecision = evaluateUkemiBreakfall(in);
        EXPECT_TRUE(sideDecision.mTrigger);
        EXPECT_EQ(sideDecision.mStyle, RollStyle::Right);

        // Head trauma blocks ukemi completely.
        in.mHeadTrauma = true;
        EXPECT_FALSE(evaluateUkemiBreakfall(in).mTrigger);
    }

    TEST(RagdollCoreDropRollKimodo, combatRollPolicyHandlesPlayerDoubleTapAgileNpcAndDiagonalTracks)
    {
        // Player standing single-tap Alt stays a tight Half-Sword sidestep.
        CombatRollPolicyInput p;
        p.mIsPlayer = true;
        p.mSpeed = 90.0f;
        p.mFatigueRatio = 0.80f;
        p.mRollSpeedThreshold = 240.0f;
        auto singleTap = evaluateCombatRollPolicy(p);
        EXPECT_FALSE(singleTap.mRoll);
        EXPECT_TRUE(singleTap.mAllowAttackCancel);

        // Player double-tap Alt rolls in any direction right from duel-walking speed.
        p.mDoubleTap = true;
        p.mForwardDot = -0.5f;
        auto doubleTap = evaluateCombatRollPolicy(p);
        EXPECT_TRUE(doubleTap.mRoll);
        EXPECT_GE(doubleTap.mCounterWindowSeconds, 0.85f);

        // One tap sideways or back at a run side-steps, whatever the skill; forward it rolls.
        p.mDoubleTap = false;
        p.mSpeed = 350.0f;
        p.mAcrobatics = 100.0f;
        p.mForwardDot = 0.0f;
        EXPECT_FALSE(evaluateCombatRollPolicy(p).mRoll);
        p.mForwardDot = 1.0f;
        EXPECT_TRUE(evaluateCombatRollPolicy(p).mRoll);

        // Acrobatic unshielded NPCs roll; everyone else side-steps.
        CombatRollPolicyInput npc;
        npc.mIsPlayer = false;
        npc.mAcrobatics = 69.0f;
        npc.mFatigueRatio = 0.70f;
        npc.mEncumbranceRatio = 0.35f;
        EXPECT_FALSE(evaluateCombatRollPolicy(npc).mRoll);
        npc.mAcrobatics = 70.0f;
        EXPECT_TRUE(evaluateCombatRollPolicy(npc).mRoll);

        npc.mHasShield = true;
        EXPECT_FALSE(evaluateCombatRollPolicy(npc).mRoll);

        npc.mHasShield = false;
        npc.mEncumbranceRatio = 0.80f;
        EXPECT_FALSE(evaluateCombatRollPolicy(npc).mRoll);

        // Diagonal flanking rolls select rollfwdleft / rollfwdright cleanly.
        const JPH::Vec3 facing(0.0f, 1.0f, 0.0f);
        EXPECT_EQ(selectCombatRollTrackName(RollStyle::ForwardCombat, false, JPH::Vec3(0.7f, 0.7f, 0.0f), facing),
            "rollfwdright");
        EXPECT_EQ(selectCombatRollTrackName(RollStyle::ForwardCombat, false, JPH::Vec3(-0.7f, 0.7f, 0.0f), facing),
            "rollfwdleft");
        EXPECT_EQ(selectCombatRollTrackName(RollStyle::ForwardCombat, false, JPH::Vec3(0.0f, 1.0f, 0.0f), facing),
            "rollcombat");
        EXPECT_EQ(selectCombatRollTrackName(RollStyle::Left, true, JPH::Vec3(-1.0f, 0.0f, 0.0f), facing),
            "ukemiside");
    }

    // Dec 23 capture (10-15-09.mp4): Kimodo combat stance/strike tracks (`stance1hshield`,
    // `cut1h*`) carry large backward-compensating `ball head` pitch (+18..25 deg UP) and
    // sideways twist (+26..53 deg). Standing combat overlays pass `preserveHeadGaze = true`
    // so the spine still animates while the head keeps its live level gaze instead of
    // craning stiffly upward at the ceiling.
    TEST(RagdollCoreMotionTrack, combatOverlayPreservesLiveHeadGazeInsteadOfCraningUpward)
    {
        const std::filesystem::path cfgPath = std::filesystem::path(RAGDOLLCORE_TEST_DATA_DIR) / "motion-tracks.cfg";
        const auto lib = MotionTrackLibrary::load(cfgPath);
        ASSERT_TRUE(lib.has_value());
        const MotionTrack* stance = lib->find("stance1hshield");
        ASSERT_NE(stance, nullptr);

        const RagdollPose standing = makeScenarioStandingPose();
        const MotionTrackRig rig = makeScenarioMotionTrackRig(standing);
        const MotionTrackSample sample = stance->sample(0.1f);
        const std::array<float, sMotionLimbChannelCount> mask{ 0.0f, 0.0f, 0.46f, 0.0f, 0.42f };

        RagdollPose rawPose = standing;
        ASSERT_TRUE(applyMotionTrackToPose(rawPose, rig, sample, mask, 1.0f, /*preserveHeadGaze=*/false));
        RagdollPose gazePose = standing;
        ASSERT_TRUE(applyMotionTrackToPose(gazePose, rig, sample, mask, 1.0f, /*preserveHeadGaze=*/true));

        // Spine still bends identically in both modes.
        EXPECT_TRUE(gazePose.mBodyTransforms[3].mRotation.IsClose(rawPose.mBodyTransforms[3].mRotation, 1e-4f));

        // Incoming standing head forward is +Y (Z = 0). With preserveHeadGaze = true,
        // the head must not crane upward or twist stiffly sideways like the raw track.
        const JPH::Vec3 standingHeadFwd = standing.mBodyTransforms[5].mRotation * JPH::Vec3::sAxisY();
        const JPH::Vec3 rawHeadFwd = rawPose.mBodyTransforms[5].mRotation * JPH::Vec3::sAxisY();
        const JPH::Vec3 gazeHeadFwd = gazePose.mBodyTransforms[5].mRotation * JPH::Vec3::sAxisY();

        const float rawAngleDeg
            = std::acos(std::clamp(standingHeadFwd.Dot(rawHeadFwd), -1.0f, 1.0f)) * 180.0f / 3.14159265f;
        const float gazeAngleDeg
            = std::acos(std::clamp(standingHeadFwd.Dot(gazeHeadFwd), -1.0f, 1.0f)) * 180.0f / 3.14159265f;
        EXPECT_GT(rawAngleDeg, 8.0f);
        EXPECT_LT(gazeAngleDeg, 2.5f);
        EXPECT_LT(gazeHeadFwd.GetZ(), 0.05f);
    }
}
