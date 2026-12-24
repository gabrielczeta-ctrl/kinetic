#include <ragdollcore/spellblow.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    SpellBlowSettings on()
    {
        SpellBlowSettings s;
        s.mSpeedPerPoint = 120.0f;
        return s;
    }

    TEST(SpellBlowTest, offMovesNothing)
    {
        const SpellBlowShape shape = spellBlowShape({ SpellFamily::Fire, 30.0f, 1.0f }, SpellBlowSettings{});
        EXPECT_FALSE(shape.moves());
        EXPECT_EQ(shape.mFamily, SpellFamily::None);
    }

    TEST(SpellBlowTest, fireOutpushesFrostAndShock)
    {
        const auto fire = spellBlowShape({ SpellFamily::Fire, 30.0f, 1.0f }, on());
        const auto frost = spellBlowShape({ SpellFamily::Frost, 30.0f, 1.0f }, on());
        const auto shock = spellBlowShape({ SpellFamily::Shock, 30.0f, 1.0f }, on());
        const auto harm = spellBlowShape({ SpellFamily::Harm, 30.0f, 1.0f }, on());
        EXPECT_FLOAT_EQ(fire.mApproachSpeed, 30.0f * 120.0f);
        EXPECT_FLOAT_EQ(frost.mApproachSpeed, 0.5f * fire.mApproachSpeed);
        EXPECT_LT(shock.mApproachSpeed, frost.mApproachSpeed);
        EXPECT_LT(harm.mApproachSpeed, shock.mApproachSpeed);
        // Shock slackens the body more than frost; fire gives no extra.
        EXPECT_GT(shock.mGive, frost.mGive);
        EXPECT_EQ(fire.mGive, 0.0f);
    }

    TEST(SpellBlowTest, familiesHaveTierCaps)
    {
        EXPECT_EQ(spellTierCap(SpellFamily::Fire), ReactionTier::Stagger);
        EXPECT_EQ(spellTierCap(SpellFamily::Frost), ReactionTier::Stagger);
        EXPECT_EQ(spellTierCap(SpellFamily::Shock), ReactionTier::Flinch);
        EXPECT_EQ(spellTierCap(SpellFamily::Harm), ReactionTier::Flinch);
        EXPECT_EQ(spellBlowShape({ SpellFamily::Shock, 50.0f, 1.0f }, on()).mTierCap, ReactionTier::Flinch);
    }

    TEST(SpellBlowTest, noneAndResistedMoveNothing)
    {
        EXPECT_FALSE(spellBlowShape({ SpellFamily::None, 30.0f, 1.0f }, on()).moves());
        EXPECT_FALSE(spellBlowShape({ SpellFamily::Fire, 0.0f, 1.0f }, on()).moves());
        EXPECT_FALSE(spellBlowShape({ SpellFamily::Fire, 30.0f, 0.0f }, on()).moves());
        EXPECT_FALSE(spellBlowShape({ SpellFamily::Fire, std::nanf(""), 1.0f }, on()).moves());
    }

    TEST(SpellBlowTest, speedIsCapped)
    {
        SpellBlowSettings s = on();
        s.mMostSpeed = 5000.0f;
        EXPECT_FLOAT_EQ(spellBlowShape({ SpellFamily::Fire, 500.0f, 1.0f }, s).mApproachSpeed, 5000.0f);
    }

    TEST(SpellBlowTest, burstFallsOffToTheEdge)
    {
        EXPECT_FLOAT_EQ(spellBurstFalloff(0.0f, 200.0f), 1.0f);
        EXPECT_FLOAT_EQ(spellBurstFalloff(100.0f, 200.0f), 0.5f);
        EXPECT_FLOAT_EQ(spellBurstFalloff(250.0f, 200.0f), 0.0f);
        EXPECT_FLOAT_EQ(spellBurstFalloff(80.0f, 0.0f), 1.0f);
        const auto centre = spellBlowShape({ SpellFamily::Fire, 30.0f, 1.0f }, on());
        const auto half = spellBlowShape({ SpellFamily::Fire, 30.0f, 0.5f }, on());
        EXPECT_FLOAT_EQ(half.mApproachSpeed, 0.5f * centre.mApproachSpeed);
    }

    TEST(SpellBlowTest, mergedEffectsAddAndKeepTheStrongerFamily)
    {
        const SpellBlowSettings s = on();
        SpellBlowShape merged = spellBlowShape({ SpellFamily::Shock, 20.0f, 1.0f }, s);
        mergeSpellBlow(merged, spellBlowShape({ SpellFamily::Fire, 20.0f, 1.0f }, s), s);
        EXPECT_EQ(merged.mFamily, SpellFamily::Fire);
        EXPECT_FLOAT_EQ(merged.mApproachSpeed, 20.0f * 120.0f * (1.0f + 0.15f));
        EXPECT_EQ(merged.mTierCap, ReactionTier::Stagger);
        EXPECT_FLOAT_EQ(merged.mGive, s.mShockGive);
        EXPECT_FLOAT_EQ(merged.mDamage, 40.0f);
    }

    TEST(SpellBlowTest, spoiledByMoreThanAStepOrAFall)
    {
        SpellCastSettings s;
        EXPECT_FALSE(spellCastSpoiled(ReactionTier::Stagger, 5.0f, true, s)); // off
        s.mSpoilSeverity = 2.0f;
        EXPECT_FALSE(spellCastSpoiled(ReactionTier::Flinch, 0.5f, false, s));
        EXPECT_FALSE(spellCastSpoiled(ReactionTier::Stagger, 1.2f, false, s)); // one step: goes on
        EXPECT_TRUE(spellCastSpoiled(ReactionTier::Stagger, 2.5f, false, s));
        EXPECT_TRUE(spellCastSpoiled(ReactionTier::Absorb, 0.0f, true, s));
        EXPECT_TRUE(spellCastSpoiled(ReactionTier::Down, 0.0f, false, s));
    }

    TEST(SpellBlowTest, aimIsPlainWithoutAnError)
    {
        SpellCastSettings s;
        s.mAimGain = 1.0f;
        const JPH::Vec3 aim = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3::sZero(), s);
        EXPECT_NEAR(aim.GetY(), 1.0f, 1e-5f);
    }

    TEST(SpellBlowTest, aHandKnockedSidewaysThrowsTheAimThatWay)
    {
        SpellCastSettings s;
        s.mAimGain = 1.0f;
        s.mArmLength = 55.0f;
        s.mErrorDeadBand = 0.0f; // the dead band is tested below
        // 10 u to the right: atan(10 / 55) = 10.3 degrees to the right.
        const JPH::Vec3 aim
            = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(10, 0, 0), s);
        EXPECT_GT(aim.GetX(), 0.0f);
        EXPECT_NEAR(std::atan2(aim.GetX(), aim.GetY()), std::atan(10.0f / 55.0f), 1e-4f);
        // An error along the line only moves the start.
        const JPH::Vec3 along
            = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(0, 20, 0), s);
        EXPECT_NEAR(along.GetY(), 1.0f, 1e-5f);
        // A large error is capped.
        const JPH::Vec3 large
            = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(0, 0, 500), s);
        EXPECT_NEAR(std::asin(large.GetZ()), s.mMostThrowDegrees * 3.14159265f / 180.0f, 1e-4f);
        // Off: the plain aim whatever the error.
        s.mAimGain = 0.0f;
        EXPECT_NEAR(
            spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(30, 0, 0), s).GetY(), 1.0f, 1e-5f);
    }

    // SPELL-01/02 (11-26): an unhit caster's hand trails its cast pose by
    // 20-24 u; that alone must not throw the bolt.
    TEST(SpellBlowTest, theHandsOrdinaryTrailDoesNotThrowTheAim)
    {
        SpellCastSettings s;
        s.mAimGain = 1.0f;
        s.mArmLength = 55.0f;
        ASSERT_EQ(s.mErrorDeadBand, 30.0f);
        const JPH::Vec3 trail
            = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(24, 0, 0), s);
        EXPECT_NEAR(trail.GetY(), 1.0f, 1e-5f);
        // A knock to 40 u throws it by what is beyond the band: atan(10 / 55).
        const JPH::Vec3 knocked
            = spellThrownAim(JPH::Vec3(0, 0, 100), JPH::Vec3(0, 1000, 100), JPH::Vec3(40, 0, 0), s);
        EXPECT_NEAR(std::atan2(knocked.GetX(), knocked.GetY()), std::atan(10.0f / 55.0f), 1e-4f);
    }

    TEST(SpellBlowTest, aShieldOnTheLastStretchOfFlightMeetsTheBolt)
    {
        const JPH::Vec3 hit(0, 0, 100);
        const JPH::Vec3 travel(0, -1, 0); // flying toward -y, struck at y = 0
        EXPECT_TRUE(spellPathMeetsShield(hit, travel, JPH::Vec3(5, 20, 100), 26.0f, 90.0f));
        EXPECT_FALSE(spellPathMeetsShield(hit, travel, JPH::Vec3(40, 20, 100), 26.0f, 90.0f)); // aside
        EXPECT_FALSE(spellPathMeetsShield(hit, travel, JPH::Vec3(0, 200, 100), 26.0f, 90.0f)); // too far back
        EXPECT_FALSE(spellPathMeetsShield(hit, JPH::Vec3::sZero(), JPH::Vec3(0, 20, 100), 26.0f, 90.0f));
    }

    TEST(SpellBlowTest, standingSpellHitPausesLocomotionAndAnchorsPlantedFeet)
    {
        // Blocked, felled, or negligible spells do not hold standing locomotion.
        EXPECT_FLOAT_EQ(spellHitMoveHold(0.0f, 0.0f, false, false), 0.0f);
        EXPECT_FLOAT_EQ(spellHitMoveHold(150.0f, 0.0f, true, false), 0.0f);
        EXPECT_FLOAT_EQ(spellHitMoveHold(450.0f, 0.0f, false, true), 0.0f);

        // Unblocked standing hits pause forward sprint drive proportionally to blast/shock.
        const float light = spellHitMoveHold(45.0f, 0.0f, false, false);
        const float heavy = spellHitMoveHold(210.0f, 0.0f, false, false);
        const float shock = spellHitMoveHold(20.0f, 0.75f, false, false);
        EXPECT_GT(light, 0.35f);
        EXPECT_GT(heavy, light);
        EXPECT_LE(heavy, 0.80f);
        EXPECT_GT(shock, 0.55f);

        // Standing blast wave pushes upper body/pelvis over grounded feet instead of yanking feet airborne.
        EXPECT_FLOAT_EQ(spellStandingWaveShare(AnatomicalRegion::LeftFoot), 0.0f);
        EXPECT_FLOAT_EQ(spellStandingWaveShare(AnatomicalRegion::RightFoot), 0.0f);
        EXPECT_LT(spellStandingWaveShare(AnatomicalRegion::LeftCalf), spellStandingWaveShare(AnatomicalRegion::LeftThigh));
        EXPECT_FLOAT_EQ(spellStandingWaveShare(AnatomicalRegion::Pelvis), 1.0f);
        EXPECT_FLOAT_EQ(spellStandingWaveShare(AnatomicalRegion::Chest), 1.0f);
        EXPECT_FLOAT_EQ(spellStandingWaveShare(AnatomicalRegion::Head), 1.0f);
    }

    TEST(SpellBlowTest, elementalMotorEffectsHaveDistinctBiomechanicalSignatures)
    {
        EXPECT_FALSE(evaluateElementalMotorEffect(SpellFamily::None, 30.0f, 1.0f, false).active());
        EXPECT_FALSE(evaluateElementalMotorEffect(SpellFamily::Fire, 0.0f, 1.0f, false).active());

        const auto fire = evaluateElementalMotorEffect(SpellFamily::Fire, 45.0f, 1.0f, false);
        const auto shock = evaluateElementalMotorEffect(SpellFamily::Shock, 45.0f, 1.0f, false);
        const auto frost = evaluateElementalMotorEffect(SpellFamily::Frost, 45.0f, 1.0f, false);
        const auto harm = evaluateElementalMotorEffect(SpellFamily::Harm, 45.0f, 1.0f, false);

        // Fire: capped blast launch + arms-up face-shield + backward arch.
        EXPECT_TRUE(fire.active());
        EXPECT_LE(fire.mMaxBlastDv, 550.0f);
        EXPECT_LE(fire.mMaxVerticalPop, 250.0f);
        EXPECT_GT(fire.mArmsUp, 0.8f);
        EXPECT_LT(fire.mTrunkPitchRad, -0.4f);

        // Shock: tetanic motor stiffening (> 1.0), spasm frequency strictly <= 12 Hz, post-lockup knee drop.
        EXPECT_GT(shock.mUpperTorqueScale, 1.25f);
        EXPECT_GT(shock.mSpringScale, 1.30f);
        EXPECT_GT(shock.mSpasmHz, 0.0f);
        EXPECT_LE(shock.mSpasmHz, 12.0f);
        EXPECT_GT(shock.mReleaseTailSeconds, 0.1f);

        // Frost: viscous damping boost, sluggish motors, icy sole-friction drop, hunched forward curl.
        EXPECT_GT(frost.mDampingScale, 1.8f);
        EXPECT_LT(frost.mSpringScale, 0.70f);
        EXPECT_LT(frost.mFootFrictionScale, 0.35f);
        EXPECT_GT(frost.mTrunkPitchRad, 0.35f);
        EXPECT_LE(frost.mSpasmHz, 12.0f);

        // Harm / Drain: sharp leg-strength dropout (knee buckle) + doubled-over trunk curl.
        EXPECT_LT(harm.mLegTorqueScale, 0.35f);
        EXPECT_GT(harm.mKneeBuckleRad, 0.8f);
        EXPECT_GT(harm.mTrunkPitchRad, 0.55f);

        // Shield block suppresses knee buckle, ice-slip, and launch.
        const auto blockedFrost = evaluateElementalMotorEffect(SpellFamily::Frost, 45.0f, 1.0f, true);
        EXPECT_FLOAT_EQ(blockedFrost.mFootFrictionScale, 1.0f);
        EXPECT_LT(blockedFrost.mStrength, frost.mStrength * 0.5f);
    }

    TEST(SpellBlowTest, elementalDiminishingReturnsPreventsShockStunlock)
    {
        ElementalDrState dr;
        const auto shock = evaluateElementalMotorEffect(SpellFamily::Shock, 35.0f, 1.0f, false);

        // Hit 1: full duration and strength.
        const auto h1 = applyElementalDiminishingReturns(dr, shock, false, SpellFamily::None, 0.0f);
        EXPECT_TRUE(h1.active());
        EXPECT_FLOAT_EQ(h1.mDuration, shock.mDuration);

        // Rapid spam while Shock is already active is refused completely.
        const auto spam = applyElementalDiminishingReturns(dr, shock, true, SpellFamily::Shock, h1.mStrength);
        EXPECT_FALSE(spam.active());

        // Hit 2 right after Hit 1 expires (within 2.5 s DR window): halved.
        stepElementalDr(dr, 0.7f);
        const auto h2 = applyElementalDiminishingReturns(dr, shock, false, SpellFamily::None, 0.0f);
        EXPECT_TRUE(h2.active());
        EXPECT_NEAR(h2.mDuration, shock.mDuration * 0.5f, 1e-4f);

        // Hit 3: quartered; Hit 4 within DR window: immune.
        const auto h3 = applyElementalDiminishingReturns(dr, shock, false, SpellFamily::None, 0.0f);
        EXPECT_TRUE(h3.active());
        EXPECT_NEAR(h3.mDuration, shock.mDuration * 0.25f, 1e-4f);
        const auto h4 = applyElementalDiminishingReturns(dr, shock, false, SpellFamily::None, 0.0f);
        EXPECT_FALSE(h4.active());

        // After 2.5 s without Shock hits, DR resets cleanly.
        stepElementalDr(dr, 2.6f);
        const auto reset = applyElementalDiminishingReturns(dr, shock, false, SpellFamily::None, 0.0f);
        EXPECT_TRUE(reset.active());
        EXPECT_FLOAT_EQ(reset.mDuration, shock.mDuration);
    }

    TEST(SpellBlowTest, casterTacticsBackpedalsEscapesCornersAndWeaves)
    {
        CasterTacticsState state;
        const CasterTacticsSettings s;

        // 1) Melee attacker rushing inside 260 u with open room behind: backpedals cleanly.
        CasterTacticsInput close;
        close.mDt = 0.05f;
        close.mDistance = 160.0f;
        close.mBackRoom = 150.0f;
        close.mLeftRoom = 120.0f;
        close.mRightRoom = 120.0f;
        const auto back = stepCasterTactics(state, close, s);
        EXPECT_TRUE(back.mOverrideMovement);
        EXPECT_LT(back.mForward, -0.8f);
        EXPECT_TRUE(back.mRun);

        // 2) Cornered against a wall behind (< 40 u) with open room on the left: escapes left!
        CasterTacticsInput cornered = close;
        cornered.mBackRoom = 18.0f;
        cornered.mRightRoom = 20.0f;
        cornered.mLeftRoom = 140.0f;
        const auto escape = stepCasterTactics(state, cornered, s);
        EXPECT_TRUE(escape.mOverrideMovement);
        EXPECT_LT(escape.mStrafe, -0.7f);

        // 3) Mid-range band (320 u), not mid-cast: weaves gently without retreating.
        CasterTacticsInput mid = close;
        mid.mDistance = 320.0f;
        const auto weave = stepCasterTactics(state, mid, s);
        EXPECT_TRUE(weave.mOverrideMovement);
        EXPECT_FLOAT_EQ(weave.mForward, 0.0f);
        EXPECT_GT(std::abs(weave.mStrafe), 0.4f);
        EXPECT_FALSE(weave.mRun);

        // 4) Ranged opponent at 180 u: weaves instead of backpedaling away.
        CasterTacticsInput duel = close;
        duel.mDistance = 180.0f;
        duel.mTargetUsesRanged = true;
        const auto ranged = stepCasterTactics(state, duel, s);
        EXPECT_FLOAT_EQ(ranged.mForward, 0.0f);

        // 5) Switch off disables override completely.
        CasterTacticsSettings off = s;
        off.mEnabled = false;
        const auto disabled = stepCasterTactics(state, close, off);
        EXPECT_FALSE(disabled.mOverrideMovement);
    }

    TEST(SpellBlowTest, spellKnockdownImmunityHoldsWhileDownAndLastsThreeSecondsAfterStanding)
    {
        float immunity = 0.0f;
        // Inactive stays zero.
        stepSpellKnockdownImmunity(immunity, true, 0.5f);
        EXPECT_FLOAT_EQ(immunity, 0.0f);

        // Armed on a spell knockdown: held at 3.0 s throughout falling, fallen, getting up, blend back.
        immunity = sSpellKnockdownImmunitySeconds;
        for (int i = 0; i < 180; ++i)
            stepSpellKnockdownImmunity(immunity, true, 1.0f / 60.0f);
        EXPECT_FLOAT_EQ(immunity, sSpellKnockdownImmunitySeconds);

        // Once standing: still immune at 2.5 s after standing.
        for (int i = 0; i < 150; ++i)
            stepSpellKnockdownImmunity(immunity, false, 1.0f / 60.0f);
        EXPECT_GT(immunity, 0.4f);

        // Expires cleanly after 3.0 s of standing.
        for (int i = 0; i < 36; ++i)
            stepSpellKnockdownImmunity(immunity, false, 1.0f / 60.0f);
        EXPECT_FLOAT_EQ(immunity, 0.0f);
    }

    // Dec 23 capture (10-15-09.mp4): low-level touch spells (~20-40 fire damage) previously
    // saturated the 520 u/s blast cap immediately so a lvl-1 Fire Bite launched just as far
    // as an endgame Firestorm. Verify progressive scaling from lvl-1 -> mid -> high level.
    TEST(SpellBlowTest, blastVelocityScalesProgressivelyFromLowToHighLevelSpells)
    {
        SpellBlowSettings playSettings;
        playSettings.mSpeedPerPoint = 1200.0f;
        playSettings.mMostSpeed = 30000.0f;

        const auto blastFor = [&](SpellFamily family, float mag, bool blocked = false) {
            const SpellBlowShape shape = spellBlowShape({ family, mag, 1.0f }, playSettings);
            const ElementalMotorEffect elem = evaluateElementalMotorEffect(family, mag, 1.0f, blocked);
            return std::pair{ spellBlastVelocity(shape, playSettings, elem.mMaxBlastDv, blocked), elem };
        };

        const auto [lvl1Low, elemLow] = blastFor(SpellFamily::Fire, 20.0f);
        const auto [lvl1High, elem35] = blastFor(SpellFamily::Fire, 35.0f);
        const auto [midFireball, elemMid] = blastFor(SpellFamily::Fire, 60.0f);
        const auto [highFirestorm, elemHigh] = blastFor(SpellFamily::Fire, 120.0f);
        const auto [masterNuke, elemMaster] = blastFor(SpellFamily::Fire, 180.0f);

        // Lvl-1 Fire Bite stays punchy (> 180 u/s) without instantly saturating cap or felling player.
        EXPECT_GT(lvl1Low, 180.0f);
        EXPECT_LT(lvl1Low, elemLow.mFellThresholdPlayer);
        EXPECT_GT(lvl1High, lvl1Low);
        EXPECT_LT(lvl1High, elem35.mFellThresholdPlayer);

        // Mid-level fireball crosses player knockdown threshold, and high-level spells launch further.
        EXPECT_GE(midFireball, elemMid.mFellThresholdPlayer);
        EXPECT_GT(highFirestorm, midFireball + 150.0f);
        EXPECT_GT(highFirestorm, 600.0f);
        EXPECT_GE(masterNuke, highFirestorm);
        EXPECT_LE(masterNuke, 725.0f);
        EXPECT_LE(elemMaster.mMaxVerticalPop, 280.0f);

        // Shield block cuts blast cleanly and off settings produce 0.
        const auto [blockedFire, _elemBlk] = blastFor(SpellFamily::Fire, 60.0f, true);
        EXPECT_LT(blockedFire, midFireball * 0.25f);
        EXPECT_FLOAT_EQ(spellBlastVelocity(spellBlowShape({ SpellFamily::Fire, 60.0f, 1.0f }, SpellBlowSettings{}),
            SpellBlowSettings{}, 520.0f, false), 0.0f);

        // Merging a large low-share Harm/Poison effect onto a small Fire tick must not inflate it
        // into a giant Fireball.
        SpellBlowShape merged = spellBlowShape({ SpellFamily::Fire, 10.0f, 1.0f }, playSettings);
        mergeSpellBlow(merged, spellBlowShape({ SpellFamily::Harm, 80.0f, 1.0f }, playSettings), playSettings);
        const float mergedDv = spellBlastVelocity(merged, playSettings, 520.0f, false);
        EXPECT_LT(mergedDv, 240.0f);
    }
}
