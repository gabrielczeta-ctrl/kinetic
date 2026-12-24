#include <ragdollcore/kineticconfig.hpp>
#include <ragdollcore/tuning.hpp>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace
{
    using namespace RagdollCore;

    struct KineticConfigTest : ::testing::Test
    {
        std::vector<std::string> mOverrides;

        void set(const char* name, const char* value)
        {
            mOverrides.emplace_back(name);
            setTuningOverride(name, std::string(value));
            refreshTuning();
        }

        void clear(const char* name)
        {
            setTuningOverride(name, std::nullopt);
            refreshTuning();
        }

        void TearDown() override
        {
            for (const std::string& name : mOverrides)
                setTuningOverride(name, std::nullopt);
            refreshTuning();
        }
    };

    TEST_F(KineticConfigTest, tuningBoolParsesNumericAndTextTokensWithFallback)
    {
        EXPECT_TRUE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_UNSET", true));
        EXPECT_FALSE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_UNSET", false));

        set("OPENMW_RAGDOLL_TEST_BOOL_A", "0");
        EXPECT_FALSE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", true));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "1");
        EXPECT_TRUE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", false));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "0.5");
        EXPECT_TRUE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", false));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "  FALSE ");
        EXPECT_FALSE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", true));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "on");
        EXPECT_TRUE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", false));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "off");
        EXPECT_FALSE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", true));
        set("OPENMW_RAGDOLL_TEST_BOOL_A", "not_a_bool");
        EXPECT_TRUE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", true));
        EXPECT_FALSE(tuningBool("OPENMW_RAGDOLL_TEST_BOOL_A", false));
    }

    TEST_F(KineticConfigTest, tuningIntAndFloatClampAndRejectInvalidInput)
    {
        EXPECT_EQ(tuningInt("OPENMW_RAGDOLL_TEST_INT_UNSET", 7, 0, 10), 7);
        set("OPENMW_RAGDOLL_TEST_INT_A", "42");
        EXPECT_EQ(tuningInt("OPENMW_RAGDOLL_TEST_INT_A", 7, 0, 10), 10);
        set("OPENMW_RAGDOLL_TEST_INT_A", "-5");
        EXPECT_EQ(tuningInt("OPENMW_RAGDOLL_TEST_INT_A", 7, 0, 10), 0);
        set("OPENMW_RAGDOLL_TEST_INT_A", "abc");
        EXPECT_EQ(tuningInt("OPENMW_RAGDOLL_TEST_INT_A", 7, 0, 10), 7);

        EXPECT_FLOAT_EQ(tuningFloat("OPENMW_RAGDOLL_TEST_FLT_UNSET", 1.5f, 0.0f, 3.0f), 1.5f);
        set("OPENMW_RAGDOLL_TEST_FLT_A", "9.5");
        EXPECT_FLOAT_EQ(tuningFloat("OPENMW_RAGDOLL_TEST_FLT_A", 1.5f, 0.0f, 3.0f), 3.0f);
        set("OPENMW_RAGDOLL_TEST_FLT_A", "nan");
        EXPECT_FLOAT_EQ(tuningFloat("OPENMW_RAGDOLL_TEST_FLT_A", 1.5f, 0.0f, 3.0f), 1.5f);
        set("OPENMW_RAGDOLL_TEST_FLT_A", "inf");
        EXPECT_FLOAT_EQ(tuningFloat("OPENMW_RAGDOLL_TEST_FLT_A", 1.5f, 0.0f, 3.0f), 1.5f);

        set("OPENMW_RAGDOLL_TEST_POS_A", "0");
        EXPECT_FLOAT_EQ(tuningPositiveFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.08f), 0.08f);
        EXPECT_FLOAT_EQ(tuningNonNegativeFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.5f), 0.0f);
        set("OPENMW_RAGDOLL_TEST_POS_A", "-1.25");
        EXPECT_FLOAT_EQ(tuningPositiveFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.08f), 0.08f);
        EXPECT_FLOAT_EQ(tuningNonNegativeFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.5f), 0.5f);
        set("OPENMW_RAGDOLL_TEST_POS_A", "0.25");
        EXPECT_FLOAT_EQ(tuningPositiveFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.08f), 0.25f);
        EXPECT_FLOAT_EQ(tuningNonNegativeFloat("OPENMW_RAGDOLL_TEST_POS_A", 0.5f), 0.25f);
    }

    TEST_F(KineticConfigTest, domainConfigsRefreshLiveOnOverrides)
    {
        // Touch each domain singleton so its Tuned<T> dependency set is active.
        const KineticConfigSnapshot baseline = kineticConfigSnapshot();
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_REFRAME_IDLE"), 0u);
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_BALANCE_V3"), 0u);
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_WEAPON_MASS_SCALE"), 0u);
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_SPARKS"), 0u);
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_CORPSE_FOLLOW"), 0u);
        EXPECT_GT(tunedDependents("OPENMW_RAGDOLL_FOOTFALL_HIP_RANGE"), 0u);

        set("OPENMW_RAGDOLL_REFRAME_IDLE", "0");
        set("OPENMW_RAGDOLL_CORPSE_TRACE", "1");
        EXPECT_FALSE(diagnosticsConfig().mReframeIdleOnly);
        EXPECT_TRUE(diagnosticsConfig().mCorpseTrace);

        set("OPENMW_RAGDOLL_BALANCE_V3", "4");
        set("OPENMW_RAGDOLL_BALANCE_V3_SKIP", "3");
        set("OPENMW_RAGDOLL_FULL_PHYSICAL", "0");
        set("OPENMW_RAGDOLL_BAL7_CAPSULE", "2");
        EXPECT_EQ(balanceV3Config().mStage, 4);
        EXPECT_TRUE(balanceV3Config().at(2));
        EXPECT_FALSE(balanceV3Config().at(3));
        EXPECT_TRUE(balanceV3Config().at(4));
        EXPECT_FALSE(balanceV3Config().mFullPhysical);
        EXPECT_EQ(balanceV3Config().mBal7CapsuleMode, 2);

        set("OPENMW_RAGDOLL_SWING_RIG", "2");
        set("OPENMW_RAGDOLL_WEAPON_MASS_SCALE", "0.12");
        set("OPENMW_RAGDOLL_SWING_LOAD", "0.4,0.8");
        EXPECT_EQ(weaponRigConfig().mSwingRigVersion, 2);
        EXPECT_FLOAT_EQ(weaponRigConfig().mWeaponMassScale, 0.12f);
        EXPECT_FLOAT_EQ(weaponRigConfig().mSwingLoadExponent, 0.4f);
        EXPECT_FLOAT_EQ(weaponRigConfig().mSwingLoadDamping, 0.8f);

        set("OPENMW_RAGDOLL_CONNECT", "5,120,0.4,1.5,1");
        set("OPENMW_RAGDOLL_SPARKS", "0");
        set("OPENMW_RAGDOLL_K2_LOCKOUT", "0.45");
        set("OPENMW_RAGDOLL_K2_LODGE", "1,0,1");
        EXPECT_TRUE(combatTuningConfig().mConnect.mOn);
        EXPECT_EQ(combatTuningConfig().mConnect.mWindow, 5u);
        EXPECT_FLOAT_EQ(combatTuningConfig().mConnect.mApproach, 120.0f);
        EXPECT_TRUE(combatTuningConfig().mConnect.mWindCloses);
        EXPECT_FALSE(combatTuningConfig().mSparks);
        EXPECT_FLOAT_EQ(combatTuningConfig().mLockoutShare, 0.45f);
        EXPECT_TRUE(combatTuningConfig().mLodge.mStab);
        EXPECT_FALSE(combatTuningConfig().mLodge.mChop);
        EXPECT_TRUE(combatTuningConfig().mLodge.mPass);

        set("OPENMW_RAGDOLL_SOFT_ROOT", "1");
        set("OPENMW_RAGDOLL_SOFT_ROOT_YIELD", "6,0.5,180");
        set("OPENMW_RAGDOLL_CORPSE_FOLLOW", "0");
        EXPECT_TRUE(locomotionTuningConfig().mSoftRootEnabled);
        EXPECT_FLOAT_EQ(locomotionTuningConfig().mSoftRootYield.mDeadZone, 6.0f);
        EXPECT_FLOAT_EQ(locomotionTuningConfig().mSoftRootYield.mGain, 0.5f);
        EXPECT_FLOAT_EQ(locomotionTuningConfig().mSoftRootYield.mMaximumSpeed, 180.0f);
        EXPECT_FALSE(locomotionTuningConfig().mCorpseFollow);

        set("OPENMW_RAGDOLL_FOOTFALL_HIP_RANGE", "42");
        set("OPENMW_RAGDOLL_FOOTFALL_WIDTH_BLEND", "0");
        EXPECT_FLOAT_EQ(footfallTuningConfig().mHipRange, 42.0f);
        EXPECT_FALSE(footfallTuningConfig().mWidthBlend);

        // Snapshot reflects updated state and reverts cleanly when cleared.
        const KineticConfigSnapshot updated = kineticConfigSnapshot();
        EXPECT_FALSE(updated.mCombat.mSparks);
        EXPECT_FLOAT_EQ(updated.mFootfall.mHipRange, 42.0f);
        clear("OPENMW_RAGDOLL_SPARKS");
        EXPECT_EQ(combatTuningConfig().mSparks, baseline.mCombat.mSparks);
    }
}
