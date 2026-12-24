#include <components/ragdollprofile/loader.hpp>
#include <components/vfs/filesystemarchive.hpp>
#include <components/vfs/manager.hpp>

#include <ragdollcore/profile.hpp>
#include <ragdollcore/replay.hpp>
#include <ragdollcore/scenario.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>

namespace
{
    RagdollCore::RagdollProfile loadAuthoredHumanoid()
    {
        const std::filesystem::path dataPath = std::filesystem::path{ OPENMW_PROJECT_SOURCE_DIR } / "files" / "data";
        VFS::Manager vfs;
        vfs.addArchive(std::make_unique<VFS::FileSystemArchive>(dataPath));
        vfs.buildIndex();
        const auto loaded = RagdollProfile::load(vfs, VFS::Path::NormalizedView("ragdoll/humanoid-v1.yaml"));
        EXPECT_TRUE(loaded.isValid());
        for (const RagdollProfile::LoadIssue& issue : loaded.mIssues)
            ADD_FAILURE() << issue.mPath << ": " << issue.mMessage;
        return loaded.mProfile.value_or(RagdollCore::RagdollProfile{});
    }

    // The offline scenario fixture is a code transcription of the authored
    // profile. Only two differences are permitted: the identifier and the
    // bone aliases (an adapter concern). After applying those substitutions
    // the canonical profile hash must match so any drift fails this test.
    TEST(RagdollProfileScenarioFixtureTest, codeDefinedHumanoidMatchesAuthoredProfile)
    {
        RagdollCore::RagdollProfile authored = loadAuthoredHumanoid();
        const RagdollCore::RagdollProfile fixture = RagdollCore::makeScenarioHumanoidProfile();
        ASSERT_EQ(authored.mBodies.size(), fixture.mBodies.size());
        for (std::size_t i = 0; i < authored.mBodies.size(); ++i)
        {
            EXPECT_EQ(authored.mBodies[i].mName, fixture.mBodies[i].mName) << "body " << i;
            EXPECT_EQ(authored.mBodies[i].mBone, fixture.mBodies[i].mBone) << "body " << i;
        }

        authored.mId = fixture.mId;
        authored.mBoneAliases.clear();
        EXPECT_EQ(RagdollCore::hashProfile(authored), RagdollCore::hashProfile(fixture))
            << "makeScenarioHumanoidProfile() has drifted from files/data/ragdoll/humanoid-v1.yaml";

        // Prove the gate is strict: a single changed field must be detected.
        RagdollCore::RagdollProfile drifted = fixture;
        drifted.mActiveController.mGait.mNominalStepDuration += 0.01f;
        EXPECT_NE(RagdollCore::hashProfile(authored), RagdollCore::hashProfile(drifted));
        drifted = fixture;
        drifted.mBodies[16].mShape.mHalfExtents += JPH::Vec3(0.0f, 0.0f, 0.1f);
        EXPECT_NE(RagdollCore::hashProfile(authored), RagdollCore::hashProfile(drifted));
    }

    TEST(RagdollProfileScenarioFixtureTest, syntheticSkeletonSatisfiesAuthoredProfile)
    {
        RagdollCore::RagdollProfile authored = loadAuthoredHumanoid();
        const auto skeleton = RagdollCore::makeScenarioHumanoidSkeleton();
        const auto validation = RagdollCore::validateProfile(authored, skeleton);
        for (const auto& issue : validation.mIssues)
            ADD_FAILURE() << issue.mPath << ": " << issue.mMessage;
        EXPECT_TRUE(validation.isValid());
    }
}
