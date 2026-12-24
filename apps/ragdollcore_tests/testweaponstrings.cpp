#include <ragdollcore/weaponstrings.hpp>

#include <gtest/gtest.h>

#include <set>
#include <string_view>
#include <vector>

namespace
{
    using namespace RagdollCore;

    TEST(WeaponStringsTest, ClassifiesArchetypesAndRotatesLearnableStrings)
    {
        WeaponArchetypeTraits gs;
        gs.mTwoHanded = true;
        EXPECT_EQ(classifyWeaponArchetype(gs), WeaponArchetype::Greatsword);

        WeaponArchetypeTraits axe;
        axe.mTwoHanded = true;
        axe.mHeavyAxeOrHammer = true;
        EXPECT_EQ(classifyWeaponArchetype(axe), WeaponArchetype::HeavyAxeOrHammer);

        WeaponArchetypeTraits sb;
        sb.mHasShield = true;
        EXPECT_EQ(classifyWeaponArchetype(sb), WeaponArchetype::SwordAndShield);

        // Consecutive exchanges cycle through distinct authored openers so guards
        // never spam 88% center thrusts while keeping each string deterministic.
        const auto& s0 = selectWeaponString(WeaponArchetype::SwordAndShield, 42u, 0u);
        const auto& s1 = selectWeaponString(WeaponArchetype::SwordAndShield, 42u, 1u);
        const auto& s2 = selectWeaponString(WeaponArchetype::SwordAndShield, 42u, 2u);
        EXPECT_STRNE(s0.mName, s1.mName);
        EXPECT_STRNE(s1.mName, s2.mName);
        EXPECT_GE(weaponStringStepAt(s0, 0).mMinWindSeconds, 0.25f);
        EXPECT_GE(weaponStringStepAt(gs.mTwoHanded ? selectWeaponString(WeaponArchetype::Greatsword, 7u, 0u) : s0, 0).mMinWindSeconds, 0.38f);
    }

    TEST(WeaponStringsTest, RealCallerSequenceVisitsAllFourKeepsFollowUpsAndMatchesAttackType)
    {
        // Replay the real AiCombat -> strikes.cpp caller sequence:
        // stable fighter key at each opener + follow-up steps (including follow-ups
        // arriving with a different key, as aicombat used to pass), across 12 exchanges.
        const std::uint32_t fighterA = 0x811c9dc5u ^ 0x12345678u;
        const std::uint32_t fighterB = 0x811c9dc5u ^ 0x9abcdef0u;

        WeaponStringTracker trackerA;
        std::vector<std::string_view> openersA;
        for (int ex = 0; ex < 12; ++ex)
        {
            WeaponStringStep step0;
            const auto& seq0 = trackerA.next(WeaponArchetype::OneHandBlade, fighterA, true, step0);
            openersA.push_back(seq0.mName);
            EXPECT_EQ(weaponAttackTypeForAngle(step0.mWheelAngle), std::string_view(step0.mAttackType));
            if (ex > 0)
                EXPECT_STRNE(openersA[ex - 1].data(), openersA[ex].data())
                    << "same string repeated twice running at exchange " << ex;

            // Follow-ups keep the opener's string even if the caller passes another key.
            WeaponStringStep step1, step2;
            const auto& seq1 = trackerA.next(WeaponArchetype::OneHandBlade, fighterA ^ 0x5555u, false, step1);
            const auto& seq2 = trackerA.next(WeaponArchetype::OneHandBlade, fighterA ^ 0xaaaau, false, step2);
            EXPECT_STREQ(seq1.mName, seq0.mName);
            EXPECT_STREQ(seq2.mName, seq0.mName);
            EXPECT_FLOAT_EQ(step1.mWheelAngle, seq0.mSteps[1].mWheelAngle);
            EXPECT_FLOAT_EQ(step2.mWheelAngle, seq0.mSteps[2].mWheelAngle);
            EXPECT_EQ(weaponAttackTypeForAngle(step1.mWheelAngle), std::string_view(step1.mAttackType));
            EXPECT_EQ(weaponAttackTypeForAngle(step2.mWheelAngle), std::string_view(step2.mAttackType));
        }

        // Every 4 consecutive exchanges visit all 4 strings.
        for (std::size_t base = 0; base + 4 <= openersA.size(); base += 4)
        {
            std::set<std::string_view> visited(openersA.begin() + base, openersA.begin() + base + 4);
            EXPECT_EQ(visited.size(), 4u) << "window starting at exchange " << base;
        }

        // Even if a caller feeds the old +2654435761u per-opener key cadence,
        // consecutive exchanges never repeat the same string twice running.
        WeaponStringTracker legacyKeyTracker;
        std::string_view prev;
        for (std::uint32_t ex = 0; ex < 8; ++ex)
        {
            WeaponStringStep step;
            const auto& seq = legacyKeyTracker.next(
                WeaponArchetype::Greatsword, fighterA + ex * 2654435761u, true, step);
            if (ex > 0)
                EXPECT_NE(std::string_view(seq.mName), prev);
            prev = seq.mName;
        }

        // Two fighters with the same weapon differ in their sequence.
        WeaponStringTracker trackerA2, trackerB;
        std::vector<std::string_view> seqA, seqB;
        for (int ex = 0; ex < 4; ++ex)
        {
            WeaponStringStep sA, sB;
            seqA.push_back(trackerA2.next(WeaponArchetype::OneHandBlade, fighterA, true, sA).mName);
            seqB.push_back(trackerB.next(WeaponArchetype::OneHandBlade, fighterB, true, sB).mName);
        }
        EXPECT_NE(seqA, seqB);

        // Every step of every archetype matches weaponAttackTypeForAngle.
        for (WeaponArchetype arch : { WeaponArchetype::SwordAndShield, WeaponArchetype::OneHandBlade,
                 WeaponArchetype::BluntOneHand, WeaponArchetype::Greatsword, WeaponArchetype::HeavyAxeOrHammer,
                 WeaponArchetype::SpearOrStaff, WeaponArchetype::ShortBlade })
        {
            for (std::uint32_t ex = 0; ex < 4; ++ex)
            {
                const auto& str = selectWeaponString(arch, 17u, ex);
                for (int s = 0; s < str.mLength; ++s)
                {
                    const auto step = weaponStringStepAt(str, s);
                    EXPECT_EQ(weaponAttackTypeForAngle(step.mWheelAngle), std::string_view(step.mAttackType))
                        << str.mName << " step " << s;
                }
            }
        }
    }

    TEST(WeaponStringsTest, StrikeLungeStepsIntoSweetSpotAndStopsAtPointBlank)
    {
        StrikeLungeInput in;
        in.mArchetype = WeaponArchetype::Greatsword;
        in.mInCut = true;
        in.mCutProgress = 0.4f;
        in.mDistanceToFoe = 105.0f;
        in.mWeaponReach = 95.0f;

        const JPH::Vec3 lunge = computeStrikeLungeVelocity(in);
        EXPECT_GT(lunge.GetY(), 55.0f);

        // Point-blank (< 50 u): zero forward push so capsules never overlap.
        in.mDistanceToFoe = 42.0f;
        EXPECT_TRUE(computeStrikeLungeVelocity(in).IsNearZero());

        // Early windup (< 60%): still chambering, no step yet.
        in.mDistanceToFoe = 105.0f;
        in.mInCut = false;
        in.mInWind = true;
        in.mWindProgress = 0.3f;
        EXPECT_TRUE(computeStrikeLungeVelocity(in).IsNearZero());
    }

    TEST(WeaponStringsTest, UnarmedArchetypeUsesTightBoxingCloseFade)
    {
        WeaponArchetypeTraits fists;
        fists.mUnarmed = true;
        EXPECT_EQ(classifyWeaponArchetype(fists), WeaponArchetype::Unarmed);

        StrikeLungeInput in;
        in.mArchetype = WeaponArchetype::Unarmed;
        in.mInCut = true;
        in.mCutProgress = 0.35f;
        in.mDistanceToFoe = 62.0f;
        in.mWeaponReach = 50.0f;

        const JPH::Vec3 lunge = computeStrikeLungeVelocity(in);
        EXPECT_GT(lunge.GetY(), 40.0f);

        // Boxing stops smoothly inside 32 u so fighters stay nose-to-nose without colliding.
        in.mDistanceToFoe = 30.0f;
        EXPECT_TRUE(computeStrikeLungeVelocity(in).IsNearZero());
    }
}
