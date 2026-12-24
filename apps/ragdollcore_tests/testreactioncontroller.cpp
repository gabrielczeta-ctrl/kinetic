#include <ragdollcore/reactioncontroller.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    using namespace RagdollCore;

    constexpr float sDt = 1.0f / 60.0f;
    constexpr float sMass = 75.0f; // kg
    constexpr float sU = sReactionUnitsPerMetre;

    // A blow from the front (pushing the body back, -y; the body faces +y).
    Blow blowAt(AnatomicalRegion region, std::uint64_t id = 1, std::uint64_t attacker = 7)
    {
        Blow blow;
        blow.mId = id;
        blow.mAttacker = attacker;
        blow.mRegion = region;
        blow.mDirection = JPH::Vec3(0.0f, -1.0f, 0.0f);
        return blow;
    }

    // A disturbance with the COM dv and the part dv given in m/s.
    BlowDisturbance disturbance(float comDv, float partDv, JPH::Vec3 spin = JPH::Vec3::sZero())
    {
        BlowDisturbance d;
        d.mComVelocityChange = JPH::Vec3(0.0f, -comDv * sU, 0.0f);
        d.mPartVelocityChange = partDv * sU;
        d.mAngularMomentumChange = spin;
        return d;
    }

    ReactionStepOutput run(ReactionController& controller, float seconds, const ReactionVictim& victim = {})
    {
        ReactionStepOutput out;
        for (float t = 0.0f; t < seconds - 1e-6f; t += sDt)
            out = controller.step(sDt, victim);
        return out;
    }

    TEST(RagdollCoreReactionController, disturbanceIsTheMomentumChange)
    {
        const JPH::Vec3 impulse(0.0f, -150.0f * sMass, 0.0f);
        const auto d = blowDisturbance(impulse, JPH::Vec3(10.0f, 0.0f, 40.0f), sMass, 5.0f,
            JPH::Vec3(0.0f, 1.0f, 0.2f), JPH::Vec3::sAxisZ());
        EXPECT_NEAR(d.mComVelocityChange.GetY(), -150.0f, 1e-3f);
        EXPECT_NEAR(d.mPartVelocityChange, 150.0f * sMass / 5.0f, 1e-2f);
        const JPH::Vec3 spin = JPH::Vec3(10.0f, 0.0f, 40.0f).Cross(impulse);
        EXPECT_NEAR((d.mAngularMomentumChange - spin).Length(), 0.0f, 1e-2f);
        // The facing is flattened against the up axis.
        EXPECT_NEAR(d.mBodyForward.GetZ(), 0.0f, 1e-5f);
        EXPECT_NEAR(d.mBodyForward.Length(), 1.0f, 1e-5f);
    }

    TEST(RagdollCoreReactionController, tiersFollowTheComAndTheStruckPart)
    {
        ReactionController controller;
        EXPECT_EQ(controller.onBlow(blowAt(AnatomicalRegion::Chest, 1), disturbance(0.1f, 1.0f), {}).mTier,
            ReactionTier::Absorb);
        controller.reset();
        EXPECT_EQ(controller.onBlow(blowAt(AnatomicalRegion::Chest, 2), disturbance(0.5f, 2.0f), {}).mTier,
            ReactionTier::Flinch);
        controller.reset();
        EXPECT_EQ(controller.onBlow(blowAt(AnatomicalRegion::Chest, 3), disturbance(1.0f, 4.0f), {}).mTier,
            ReactionTier::Stagger);
        controller.reset();
        // A hand knocked hard flinches with no COM change; a head knocked
        // that hard staggers (a daze-strength blow).
        EXPECT_EQ(controller.onBlow(blowAt(AnatomicalRegion::RightHand, 4), disturbance(0.05f, 7.0f), {}).mTier,
            ReactionTier::Flinch);
        controller.reset();
        EXPECT_EQ(controller.onBlow(blowAt(AnatomicalRegion::Head, 5), disturbance(0.05f, 7.0f), {}).mTier,
            ReactionTier::Stagger);
    }

    TEST(RagdollCoreReactionController, aBlockedBlowIsAtMostAFlinch)
    {
        ReactionController controller;
        Blow blow = blowAt(AnatomicalRegion::Chest);
        blow.mBlocked = true;
        EXPECT_EQ(controller.onBlow(blow, disturbance(1.5f, 6.0f), {}).mTier, ReactionTier::Flinch);
    }

    // Magic (spellblow.hpp): a blow may carry a tier it cannot pass; the
    // measured tier and the balance severity stay what the push did.
    TEST(RagdollCoreReactionController, aTierCapHoldsTheTierDown)
    {
        ReactionController controller;
        Blow blow = blowAt(AnatomicalRegion::Chest, 1);
        blow.mKind = BlowKind::Magic;
        blow.mTierCap = static_cast<std::int8_t>(ReactionTier::Flinch);
        const auto capped = controller.onBlow(blow, disturbance(1.5f, 6.0f), {});
        EXPECT_EQ(capped.mTier, ReactionTier::Flinch);
        EXPECT_EQ(capped.mMeasuredTier, ReactionTier::Stagger);
        controller.reset();
        Blow open = blowAt(AnatomicalRegion::Chest, 2);
        EXPECT_EQ(open.mTierCap, -1);
        EXPECT_EQ(controller.onBlow(open, disturbance(1.5f, 6.0f), {}).mTier, ReactionTier::Stagger);
        EXPECT_STREQ(blowKindName(BlowKind::Magic), "magic");
    }

    TEST(RagdollCoreReactionController, balanceSeverityIsHarderBackwardThanSideways)
    {
        ReactionController controller;
        const auto back = controller.onBlow(blowAt(AnatomicalRegion::Chest, 1), disturbance(0.2f, 1.0f), {});
        BlowDisturbance side = disturbance(0.0f, 1.0f);
        side.mComVelocityChange = JPH::Vec3(0.2f * sU, 0.0f, 0.0f);
        const auto sideways = controller.onBlow(blowAt(AnatomicalRegion::Chest, 2), side, {});
        EXPECT_GT(back.mBalanceSeverity, 1.0f); // past the backward step threshold
        EXPECT_LT(sideways.mBalanceSeverity, 0.5f);
    }

    TEST(RagdollCoreReactionController, poiseLeaksAndRecovers)
    {
        ReactionController controller;
        float last = 1.0f;
        for (std::uint64_t i = 0; i < 6; ++i)
        {
            const auto event = controller.onBlow(blowAt(AnatomicalRegion::Chest, i + 1), disturbance(0.9f, 4.0f), {});
            EXPECT_LE(event.mScale, last + 1e-6f);
            last = event.mScale;
            controller.step(sDt, {});
        }
        EXPECT_LT(controller.leakage(), 0.4f);
        EXPECT_GE(controller.leakage(), controller.settings().mLeakageFloor - 1e-6f);
        run(controller, 2.0f);
        EXPECT_FLOAT_EQ(controller.leakage(), 1.0f);
        // Light touches do not drain it.
        for (std::uint64_t i = 0; i < 5; ++i)
            controller.onBlow(blowAt(AnatomicalRegion::Chest, 100 + i), disturbance(0.05f, 0.5f), {});
        EXPECT_FLOAT_EQ(controller.leakage(), 1.0f);
    }

    TEST(RagdollCoreReactionController, reflexesAreDebouncedUnlessTheTierRises)
    {
        ReactionController controller;
        EXPECT_TRUE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 1), disturbance(0.5f, 2.0f), {}).mReflex);
        run(controller, 0.1f);
        EXPECT_FALSE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 2), disturbance(0.5f, 2.0f), {}).mReflex);
        EXPECT_TRUE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 3), disturbance(1.0f, 4.0f), {}).mReflex);
        run(controller, 0.5f);
        EXPECT_TRUE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 4), disturbance(0.5f, 2.0f), {}).mReflex);
    }

    TEST(RagdollCoreReactionController, interruptsOnlyBreakWhatTheBlowBeats)
    {
        ReactionVictim winding;
        winding.mAttacking = true;
        winding.mWindShare = 0.3f;
        ReactionVictim committed = winding;
        committed.mCutting = true;
        ReactionVictim idle;

        ReactionController controller;
        EXPECT_FALSE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 1), disturbance(0.5f, 2.0f), idle).mInterrupt);
        controller.reset();
        EXPECT_TRUE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 2), disturbance(0.5f, 2.0f), winding).mInterrupt);
        EXPECT_TRUE(controller.step(sDt, winding).mInterrupt);
        EXPECT_FALSE(controller.step(sDt, winding).mInterrupt); // once
        controller.reset();
        // A committed cut carries through a flinch (hyper armour)...
        EXPECT_FALSE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 3), disturbance(0.5f, 2.0f), committed).mInterrupt);
        // ...but not a stagger.
        EXPECT_TRUE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 4), disturbance(1.0f, 4.0f), committed).mInterrupt);
        // The same attacker cannot stagger it again at once with a blow no stronger.
        EXPECT_FALSE(controller.onBlow(blowAt(AnatomicalRegion::Chest, 5), disturbance(1.0f, 4.0f), committed).mInterrupt);
    }

    TEST(RagdollCoreReactionController, reflexTimingFollowsHumanOnsets)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::Head), disturbance(0.6f, 6.0f), {});
        float peak = 0.0f, peakTime = 0.0f, firstMove = -1.0f, firstArms = -1.0f;
        for (int i = 0; i < 90; ++i)
        {
            const float t = i * sDt;
            const auto out = controller.step(sDt, {});
            const float head = out.mReflex.mHead.Length();
            if (head > 0.01f && firstMove < 0.0f)
                firstMove = t;
            if (out.mReflex.mArmsUp > 0.01f && firstArms < 0.0f)
                firstArms = t;
            if (head > peak)
            {
                peak = head;
                peakTime = t;
            }
        }
        EXPECT_GE(firstMove, 0.06f); // nothing voluntary before ~70 ms
        EXPECT_LE(firstMove, 0.12f);
        EXPECT_GE(firstArms, 0.1f);
        EXPECT_LE(firstArms, 0.2f);
        EXPECT_GT(peak, 0.2f);
        EXPECT_LT(peakTime, 0.4f);
        run(controller, 1.5f);
        EXPECT_EQ(controller.activeTracks(), 0u);
        EXPECT_LT(controller.step(sDt, {}).mReflex.mHead.Length(), 0.01f);
    }

    // Round 4 B1: with the cover raised to Stagger a flinching head blow
    // covers nothing; a staggering one still does.
    TEST(RagdollCoreReactionController, armsUpTierKeepsAFlinchesHandsDown)
    {
        const auto peakArmsUp = [](ReactionTier least, float comDv) {
            ReactionSettings settings;
            settings.mArmsUpTier = least;
            ReactionController controller(settings);
            const auto event = controller.onBlow(blowAt(AnatomicalRegion::Head), disturbance(comDv, 5.0f), {});
            float peak = 0.0f;
            for (int i = 0; i < 60; ++i)
                peak = std::max(peak, controller.step(sDt, {}).mReflex.mArmsUp);
            return std::make_pair(event.mTier, peak);
        };
        const auto [flinch, before] = peakArmsUp(ReactionTier::Flinch, 0.5f);
        ASSERT_EQ(flinch, ReactionTier::Flinch);
        EXPECT_GT(before, 0.5f);
        EXPECT_LT(peakArmsUp(ReactionTier::Stagger, 0.5f).second, 1e-4f);
        const auto [stagger, after] = peakArmsUp(ReactionTier::Stagger, 1.0f);
        ASSERT_EQ(stagger, ReactionTier::Stagger);
        EXPECT_GT(after, 0.5f);
    }

    // Round 4 B2: a slower trunk release keeps the chest's reflex longer and
    // still lets it go; the head's does not change.
    TEST(RagdollCoreReactionController, trunkReleaseSlowsOnlyTheTrunk)
    {
        const auto at = [](float release, float seconds) {
            ReactionSettings settings;
            settings.mTrunkRelease = release;
            ReactionController controller(settings);
            controller.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(1.0f, 4.0f), {});
            ReactionStepOutput out;
            for (float t = 0.0f; t < seconds; t += sDt)
                out = controller.step(sDt, {});
            return out.mReflex.mTrunk.Length();
        };
        EXPECT_GT(at(1.0f, 0.55f), 1.5f * at(0.0f, 0.55f) + 1e-3f);
        EXPECT_LT(at(1.0f, 2.5f), 0.01f);
    }

    // Round 4, RXN2_GUARD_FLING: a blocked blow's arm fling loses the cut;
    // a body hit's arm fling never does.
    TEST(RagdollCoreReactionController, guardFlingCutsOnlyABlockedBlowsFling)
    {
        EXPECT_EQ(guardFlingScale(false, 1.0f), 1.0f);
        EXPECT_EQ(guardFlingScale(true, 0.0f), 1.0f);
        EXPECT_NEAR(guardFlingScale(true, 0.7f), 0.3f, 1e-6f);
        EXPECT_EQ(guardFlingScale(true, 2.0f), 0.0f);
        EXPECT_EQ(guardFlingScale(true, -1.0f), 1.0f);
        const auto peakLeftArm = [](bool blocked, float cut) {
            ReactionSettings settings;
            settings.mGuardFlingCut = cut;
            ReactionController controller(settings);
            Blow blow = blowAt(AnatomicalRegion::LeftForearm);
            blow.mBlocked = blocked;
            blow.mGuardBeaten = true;
            controller.onBlow(blow, disturbance(1.0f, 6.0f), {});
            float peak = 0.0f;
            for (int i = 0; i < 60; ++i)
                peak = std::max(peak, controller.step(sDt, {}).mReflex.mArm[0].Length());
            return peak;
        };
        const float full = peakLeftArm(true, 0.0f);
        EXPECT_GT(full, 0.1f);
        EXPECT_NEAR(peakLeftArm(true, 0.75f), 0.25f * full, 0.02f * full);
        EXPECT_LT(peakLeftArm(true, 1.0f), 1e-4f);
        EXPECT_NEAR(peakLeftArm(false, 1.0f), full, 1e-4f);
    }

    // Round 4, RXN2_GUARD_TIER: a beaten guard's tier follows its push; off,
    // a beaten guard is always a stagger.
    TEST(RagdollCoreReactionController, guardTierFollowsTheBeatenGuardsPush)
    {
        EXPECT_FALSE(parseGuardTier(nullptr).on());
        EXPECT_FALSE(parseGuardTier("0,0").on());
        EXPECT_EQ(parseGuardTier("1,1").mBeaten, 1);
        EXPECT_TRUE(parseGuardTier("1,1").mHeld);
        EXPECT_EQ(parseGuardTier("2").mBeaten, 2);
        EXPECT_FALSE(parseGuardTier("2").mHeld);
        EXPECT_FALSE(parseGuardTier("0,1").mBeaten > 0);

        EXPECT_EQ(beatenGuardTier(ReactionTier::Absorb, 0), ReactionTier::Stagger);
        EXPECT_EQ(beatenGuardTier(ReactionTier::Absorb, 1), ReactionTier::Flinch);
        EXPECT_EQ(beatenGuardTier(ReactionTier::Flinch, 1), ReactionTier::Stagger);
        EXPECT_EQ(beatenGuardTier(ReactionTier::Stagger, 1), ReactionTier::Stagger);
        EXPECT_EQ(beatenGuardTier(ReactionTier::Absorb, 2), ReactionTier::Flinch);
        EXPECT_EQ(beatenGuardTier(ReactionTier::Flinch, 2), ReactionTier::Flinch);

        const auto tierOf = [](int mode, float comDv, bool beaten) {
            ReactionSettings settings;
            settings.mBearingsBase = 0.5f;
            settings.mGuardTierBeaten = mode;
            ReactionController controller(settings);
            Blow blow = blowAt(AnatomicalRegion::RightForearm);
            blow.mBlocked = true;
            blow.mGuardBeaten = beaten;
            return controller.onBlow(blow, disturbance(comDv, 0.5f), {});
        };
        // A light beaten blow (0.1 m/s, 7 u/s): measured absorb.
        EXPECT_EQ(tierOf(0, 0.1f, true).mTier, ReactionTier::Stagger);
        EXPECT_EQ(tierOf(1, 0.1f, true).mTier, ReactionTier::Flinch);
        EXPECT_EQ(tierOf(1, 0.1f, true).mMeasuredTier, ReactionTier::Absorb);
        EXPECT_EQ(tierOf(1, 0.5f, true).mTier, ReactionTier::Stagger);
        EXPECT_EQ(tierOf(2, 0.5f, true).mTier, ReactionTier::Flinch);
        EXPECT_EQ(tierOf(1, 1.2f, true).mTier, ReactionTier::Stagger);
        // A held block is still capped at a flinch; the measure is kept.
        EXPECT_EQ(tierOf(1, 1.2f, false).mTier, ReactionTier::Flinch);
        EXPECT_EQ(tierOf(1, 1.2f, false).mMeasuredTier, ReactionTier::Stagger);
    }

    // Round 4, RXN2_GUARD_PUSH: a held block pushes with its share; a beaten
    // guard's push turns toward the defender's right. Facing +Y: right is +X.
    TEST(RagdollCoreReactionController, guardPushSharesAndTurnsRight)
    {
        EXPECT_FALSE(parseGuardPush(nullptr).on());
        EXPECT_FALSE(parseGuardPush("0").on());
        auto s = parseGuardPush("0.5,0.5");
        EXPECT_NEAR(s.mHeldShare, 0.5f, 1e-6f);
        EXPECT_NEAR(s.mSideShare, 0.5f, 1e-6f);
        EXPECT_NEAR(parseGuardPush("3,-1").mHeldShare, 1.0f, 1e-6f);
        EXPECT_EQ(parseGuardPush("3,-1").mSideShare, 0.0f);

        EXPECT_EQ(guardPushMomentum(1000.0f, false, {}), 1000.0f);
        EXPECT_NEAR(guardPushMomentum(1000.0f, false, s), 500.0f, 1e-3f);
        EXPECT_EQ(guardPushMomentum(1000.0f, true, s), 1000.0f);

        const JPH::Vec3 right(1.0f, 0.0f, 0.0f);
        const JPH::Vec3 back(0.0f, -2.0f, 0.3f); // the blade's travel, from the front
        // Held, or off: unchanged.
        EXPECT_NEAR((guardPushDirection(back, right, false, s) - back).Length(), 0.0f, 1e-5f);
        EXPECT_NEAR((guardPushDirection(back, right, true, {}) - back).Length(), 0.0f, 1e-5f);
        // Beaten, half: 45 deg toward the right, same length on the ground, same rise.
        const JPH::Vec3 half = guardPushDirection(back, right, true, s);
        EXPECT_NEAR(half.GetX(), std::sqrt(2.0f), 1e-4f);
        EXPECT_NEAR(half.GetY(), -std::sqrt(2.0f), 1e-4f);
        EXPECT_NEAR(half.GetZ(), 0.3f, 1e-6f);
        // Full: straight to the right.
        GuardPushSettings full;
        full.mSideShare = 1.0f;
        const JPH::Vec3 turned = guardPushDirection(back, right, true, full);
        EXPECT_NEAR(turned.GetX(), 2.0f, 1e-4f);
        EXPECT_NEAR(turned.GetY(), 0.0f, 1e-4f);
    }

    // Round 4 B1: one step raises only the arm away from the fall; a stumble
    // both, unequal. Facing +Y, so +X is the right.
    TEST(RagdollCoreReactionController, staggerArmsByStepsAndSide)
    {
        const JPH::Vec3 facing(0, 1, 0);
        auto s = staggerArmShares(1, JPH::Vec3(1, 0, 0), facing); // falls right: left arm out
        EXPECT_NEAR(s[0], 1.0f, 1e-4f);
        EXPECT_EQ(s[1], 0.0f);
        s = staggerArmShares(1, JPH::Vec3(-1, 0.2f, 0), facing); // falls left: right arm out
        EXPECT_EQ(s[0], 0.0f);
        EXPECT_GT(s[1], 0.9f);
        s = staggerArmShares(1, JPH::Vec3(0, -1, 0), facing); // straight back: the left, part way
        EXPECT_NEAR(s[0], 0.6f, 1e-4f);
        EXPECT_EQ(s[1], 0.0f);
        s = staggerArmShares(3, JPH::Vec3(0, -1, 0), facing);
        EXPECT_EQ(s[0], 1.0f);
        EXPECT_EQ(s[1], 0.5f);
        s = staggerArmShares(0, JPH::Vec3(1, 0, 0), facing);
        EXPECT_EQ(s[0] + s[1], 0.0f);
    }

    TEST(RagdollCoreReactionController, theHeadIsPushedTheWayOfTheBlow)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::Head), disturbance(0.6f, 6.0f), {});
        const auto out = run(controller, 0.25f);
        // Blow toward -y: the head tips back - a rotation about +x in the
        // body frame (x right, y forward, z up: up x back = +x, which turns
        // the top of the head toward -y).
        EXPECT_GT(out.mReflex.mHead.GetX(), 0.1f);
    }

    TEST(RagdollCoreReactionController, onlyTheStruckChainGivesAndItRecovers)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::RightUpperArm), disturbance(0.4f, 5.0f), {});
        auto out = controller.step(sDt, {});
        EXPECT_LT(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::RightArm)], 0.5f);
        EXPECT_FLOAT_EQ(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::LeftLeg)], 1.0f);
        EXPECT_FLOAT_EQ(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::Trunk)], 1.0f);
        out = run(controller, 0.6f);
        EXPECT_NEAR(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::RightArm)], 1.0f, 1e-3f);
    }

    TEST(RagdollCoreReactionController, aStruckLegWeakensAfterADelayAndBends)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::LeftThigh), disturbance(0.4f, 4.0f), {});
        float bend = 0.0f, at045 = 1.0f, at075 = 0.0f;
        for (int i = 0; i < 60; ++i)
        {
            const float t = i * sDt;
            const auto out = controller.step(sDt, {});
            const float left = out.mTorqueScale[static_cast<std::size_t>(BodyChannel::LeftLeg)];
            if (std::abs(t - 0.45f) < 0.5f * sDt)
                at045 = left;
            if (std::abs(t - 0.75f) < 0.5f * sDt)
                at075 = left;
            bend = std::max(bend, out.mReflex.mKneeBend[0]);
            EXPECT_FLOAT_EQ(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::RightLeg)], 1.0f);
        }
        // The impact give has recovered by 0.45 s; the leg is weak then
        // (0.25-0.65 s) and strong again after.
        EXPECT_NEAR(at045, controller.settings().mLegWeakness, 1e-3f);
        EXPECT_NEAR(at075, 1.0f, 1e-3f);
        EXPECT_GT(bend, 0.05f);
    }

    // RXN-02 M5 leg give-out: injury (damage), not momentum.
    TEST(RagdollCoreReactionController, aDeepLegCutGivesTheLegOut)
    {
        ReactionSettings settings;
        settings.mLegInjuryDamage = 30.0f;
        ReactionController controller(settings);
        Blow blow = blowAt(AnatomicalRegion::RightCalf);
        blow.mDamage = 30.0f;
        const auto event = controller.onBlow(blow, disturbance(0.4f, 4.0f), {});
        EXPECT_FLOAT_EQ(event.mInjury, 1.0f);
        float weakest = 1.0f, giveOut = 0.0f, bend = 0.0f, at1 = 1.0f, at18 = 0.0f;
        for (int i = 0; i < 120; ++i)
        {
            const float t = i * sDt;
            const auto out = controller.step(sDt, {});
            const float right = out.mTorqueScale[static_cast<std::size_t>(BodyChannel::RightLeg)];
            weakest = std::min(weakest, right);
            giveOut = std::max(giveOut, out.mLegGiveOut[1]);
            bend = std::max(bend, out.mReflex.mKneeBend[1]);
            if (std::abs(t - 1.0f) < 0.5f * sDt)
                at1 = right;
            if (std::abs(t - 1.8f) < 0.5f * sDt)
                at18 = right;
            EXPECT_FLOAT_EQ(out.mLegGiveOut[0], 0.0f);
        }
        EXPECT_NEAR(weakest, settings.mLegGiveOutWeakness, 1e-3f);
        EXPECT_NEAR(giveOut, 1.0f, 1e-3f);
        EXPECT_GT(bend, 0.9f * settings.mLegGiveOutKnee);
        // Still weak a second in (an uninjured leg is back at 0.65 s); back by
        // the end of the window (0.25 + 1.2 s).
        EXPECT_LT(at1, 0.5f);
        EXPECT_NEAR(at18, 1.0f, 1e-3f);
    }

    TEST(RagdollCoreReactionController, legGiveOutScalesWithDamageAndIgnoresBlocksAndOtherParts)
    {
        ReactionSettings settings;
        settings.mLegInjuryDamage = 30.0f;
        const auto peak = [&](AnatomicalRegion region, float damage, bool blocked) {
            ReactionController controller(settings);
            Blow blow = blowAt(region);
            blow.mDamage = damage;
            blow.mBlocked = blocked;
            controller.onBlow(blow, disturbance(0.4f, 4.0f), {});
            float giveOut = 0.0f;
            for (int i = 0; i < 120; ++i)
            {
                const auto out = controller.step(sDt, {});
                giveOut = std::max({ giveOut, out.mLegGiveOut[0], out.mLegGiveOut[1] });
            }
            return giveOut;
        };
        EXPECT_NEAR(peak(AnatomicalRegion::LeftThigh, 15.0f, false), 0.5f, 1e-3f);
        EXPECT_FLOAT_EQ(peak(AnatomicalRegion::LeftThigh, 30.0f, true), 0.0f);
        EXPECT_FLOAT_EQ(peak(AnatomicalRegion::Chest, 30.0f, false), 0.0f);
        // Off by default.
        settings.mLegInjuryDamage = 0.0f;
        EXPECT_FLOAT_EQ(peak(AnatomicalRegion::LeftThigh, 30.0f, false), 0.0f);
    }

    // Bearings (user 10-07): a stagger's recovery window, longer when tired
    // or hurt, longer for a blunt blow; a tired body staggers sooner.
    TEST(RagdollCoreReactionController, aStaggerTakesBearingsLongerWhenTiredOrHurt)
    {
        ReactionSettings settings;
        settings.mBearingsBase = 0.5f;
        const auto window = [&](float fatigue, float health, BlowKind kind) {
            ReactionController controller(settings);
            ReactionVictim victim;
            victim.mFatigue = fatigue;
            victim.mHealth = health;
            Blow blow = blowAt(AnatomicalRegion::Chest);
            blow.mKind = kind;
            controller.onBlow(blow, disturbance(1.0f, 4.0f), victim);
            const auto out = controller.step(sDt, victim);
            EXPECT_EQ(out.mWeaponArmBusy, out.mBearings > 0.0f);
            if (out.mBearings > 0.0f)
                EXPECT_LT(out.mTorqueScale[static_cast<std::size_t>(BodyChannel::LeftLeg)], 0.9f);
            return out.mBearings;
        };
        const float fresh = window(1.0f, 1.0f, BlowKind::Edge);
        EXPECT_GT(fresh, 0.5f);
        EXPECT_GT(window(0.2f, 1.0f, BlowKind::Edge), 1.5f * fresh);
        EXPECT_GT(window(1.0f, 0.3f, BlowKind::Edge), 1.2f * fresh);
        EXPECT_GT(window(1.0f, 1.0f, BlowKind::Blunt), 1.2f * fresh);
        EXPECT_LE(window(0.0f, 0.0f, BlowKind::Blunt), settings.mBearingsMax + 1e-4f);
        // It runs out.
        ReactionController controller(settings);
        controller.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(1.0f, 4.0f), {});
        const auto later = run(controller, 3.0f);
        EXPECT_FLOAT_EQ(later.mBearings, 0.0f);
        EXPECT_FALSE(later.mWeaponArmBusy);
    }

    TEST(RagdollCoreReactionController, aTiredBodyStaggersSoonerAndBearingsAreOffByDefault)
    {
        // 0.6 m/s at the COM: a flinch for a fresh body, a stagger for a spent one.
        ReactionSettings settings;
        settings.mBearingsBase = 0.5f;
        ReactionController fresh(settings);
        EXPECT_EQ(fresh.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(0.6f, 2.0f), {}).mTier,
            ReactionTier::Flinch);
        ReactionController spent(settings);
        ReactionVictim tired;
        tired.mFatigue = 0.0f;
        EXPECT_EQ(spent.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(0.6f, 2.0f), tired).mTier,
            ReactionTier::Stagger);
        ReactionController off;
        EXPECT_EQ(off.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(0.6f, 2.0f), tired).mTier,
            ReactionTier::Flinch);
        off.onBlow(blowAt(AnatomicalRegion::Chest, 2), disturbance(1.0f, 4.0f), {});
        EXPECT_FLOAT_EQ(off.step(sDt, {}).mBearings, 0.0f);
    }

    TEST(RagdollCoreReactionController, aBeatenGuardStaggersAHeldOneFlinches)
    {
        ReactionController held;
        Blow blocked = blowAt(AnatomicalRegion::RightForearm);
        blocked.mBlocked = true;
        EXPECT_EQ(held.onBlow(blocked, disturbance(1.6f, 4.0f), {}).mTier, ReactionTier::Flinch);
        ReactionController beaten;
        blocked.mGuardBeaten = true;
        EXPECT_EQ(beaten.onBlow(blocked, disturbance(1.6f, 4.0f), {}).mTier, ReactionTier::Stagger);
    }

    TEST(RagdollCoreReactionController, snapThenReverseSnapOnHeavyBlowsOnly)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::Head), disturbance(0.9f, 9.0f), {});
        const auto first = controller.step(sDt, {});
        EXPECT_GT(first.mHeadSnap.Length(), 5.0f);
        EXPECT_LE(first.mHeadSnap.Length(), controller.settings().mHeadSpinCap + 1e-3f);
        JPH::Vec3 reverse = JPH::Vec3::sZero();
        for (int i = 0; i < 10; ++i)
            reverse += controller.step(sDt, {}).mHeadSnap;
        EXPECT_LT(reverse.Dot(first.mHeadSnap), 0.0f);
        EXPECT_NEAR(reverse.Length(), first.mHeadSnap.Length() * controller.settings().mUnsnapRatio, 0.5f);

        controller.reset();
        controller.onBlow(blowAt(AnatomicalRegion::Head, 2), disturbance(0.1f, 1.5f), {});
        controller.step(sDt, {});
        JPH::Vec3 none = JPH::Vec3::sZero();
        for (int i = 0; i < 10; ++i)
            none += controller.step(sDt, {}).mHeadSnap;
        EXPECT_LT(none.Length(), 1e-4f);
    }

    TEST(RagdollCoreReactionController, aDownedBodyGetsNoReflexOrSnap)
    {
        ReactionController controller;
        ReactionVictim down;
        down.mDown = true;
        const auto event = controller.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(1.0f, 5.0f), down);
        EXPECT_FALSE(event.mReflex);
        const auto out = controller.step(sDt, down);
        EXPECT_LT(out.mTrunkSnap.Length(), 1e-6f);
        EXPECT_FALSE(run(controller, 0.3f, down).mReflex.any());
    }

    TEST(RagdollCoreReactionController, aStaggerTakesTheWeaponArmForAWhile)
    {
        ReactionController controller;
        controller.onBlow(blowAt(AnatomicalRegion::Chest), disturbance(1.2f, 5.0f), {});
        bool busy = false;
        for (int i = 0; i < 30; ++i)
            busy = busy || controller.step(sDt, {}).mWeaponArmBusy;
        EXPECT_TRUE(busy);
        EXPECT_FALSE(run(controller, 1.5f).mWeaponArmBusy);
    }

    TEST(RagdollCoreReactionController, nonFiniteInputIsHarmless)
    {
        ReactionController controller;
        BlowDisturbance bad;
        bad.mComVelocityChange = JPH::Vec3(std::nanf(""), 0.0f, 0.0f);
        bad.mPartVelocityChange = std::nanf("");
        bad.mAngularMomentumChange = JPH::Vec3(0.0f, std::numeric_limits<float>::infinity(), 0.0f);
        Blow blow = blowAt(AnatomicalRegion::Chest);
        blow.mDirection = JPH::Vec3(std::nanf(""), 0.0f, 0.0f);
        const auto event = controller.onBlow(blow, bad, {});
        EXPECT_EQ(event.mTier, ReactionTier::Absorb);
        const auto out = controller.step(std::nanf(""), {});
        EXPECT_TRUE(std::isfinite(out.mHeadSnap.Length()));
        EXPECT_TRUE(std::isfinite(out.mReflex.mTrunk.Length()));
    }

    // Balance V3 stage 5: the tier is the severity's label, a blocked blow is
    // not capped, and a chop's knee give bends both knees.
    TEST(RagdollCoreReactionController, continuousSeverityLabelsTheTier)
    {
        ReactionController controller;
        auto d = disturbance(1.0f, 4.0f);
        d.mContinuous = true;
        d.mBodyMass = sMass;
        Blow blocked = blowAt(AnatomicalRegion::LeftForearm, 1);
        blocked.mBlocked = true;
        const auto event = controller.onBlow(blocked, d, {});
        EXPECT_EQ(event.mTier, ReactionTier::Stagger);
        EXPECT_GE(event.mSeverity, 0.6f);
        controller.reset();
        auto light = disturbance(0.35f, 0.5f);
        light.mContinuous = true;
        light.mBodyMass = sMass;
        const auto flinch = controller.onBlow(blowAt(AnatomicalRegion::Chest, 2), light, {});
        EXPECT_EQ(flinch.mTier, ReactionTier::Flinch);
        EXPECT_LT(flinch.mSeverity, 0.6f);
        controller.reset();
        auto chop = disturbance(0.1f, 0.5f);
        chop.mContinuous = true;
        chop.mBodyMass = sMass;
        chop.mKneeGive = 1.0f;
        controller.onBlow(blowAt(AnatomicalRegion::Chest, 3), chop, {});
        const auto out = run(controller, 0.25f);
        EXPECT_GT(out.mReflex.mKneeBend[0], 0.1f);
        EXPECT_GT(out.mReflex.mKneeBend[1], 0.1f);
    }

    // BM1 (30.2 s broken guard) & leg-injury limp persistence across knockdown:
    TEST(RagdollCoreReactionController, beatenGuardFullFlingAndDownedLegInjuryHold)
    {
        ReactionSettings settings;
        settings.mGuardFlingCut = 0.8f;
        settings.mBeatenGuardFullFling = true;
        settings.mLegInjuryDamage = 25.0f;

        const auto runArmPeak = [&](bool beaten) {
            ReactionController controller(settings);
            Blow blow = blowAt(AnatomicalRegion::RightForearm);
            blow.mBlocked = true;
            blow.mGuardBeaten = beaten;
            controller.onBlow(blow, disturbance(1.1f, 6.0f), {});
            float peak = 0.0f;
            for (int i = 0; i < 45; ++i)
                peak = std::max(peak, controller.step(sDt, {}).mReflex.mArm[1].Length());
            return peak;
        };
        const float heldPeak = runArmPeak(false);
        const float beatenPeak = runArmPeak(true);
        EXPECT_GT(beatenPeak, 3.5f * heldPeak);

        // A deep leg cut suffered right before falling preserves its give-out limp for when the fighter rises.
        ReactionController legCtrl(settings);
        Blow legBlow = blowAt(AnatomicalRegion::RightThigh);
        legBlow.mDamage = 25.0f;
        ReactionVictim down;
        down.mDown = true;
        legCtrl.onBlow(legBlow, disturbance(0.5f, 4.0f), down);
        for (int i = 0; i < 72; ++i) // 1.2 s on the floor
            legCtrl.step(sDt, down);
        float standingGiveOut = 0.0f;
        for (int i = 0; i < 30; ++i)
            standingGiveOut = std::max(standingGiveOut, legCtrl.step(sDt, {}).mLegGiveOut[1]);
        EXPECT_GT(standingGiveOut, 0.5f);
    }

    // Balance V3 stage 5 continuous severity must carry blunt concussion for bare-hand
    // fist strikes (especially headshots) just as blunt weapons do.
    TEST(RagdollCoreReactionController, continuousFistBlowsCarryConcussiveStagger)
    {
        auto measure = [](AnatomicalRegion region, BlowKind kind) {
            ReactionController controller;
            auto d = disturbance(0.32f, 2.2f);
            d.mContinuous = true;
            d.mBodyMass = sMass;
            Blow blow = blowAt(region, 1);
            blow.mKind = kind;
            return controller.onBlow(blow, d, {});
        };

        const auto fistHead = measure(AnatomicalRegion::Head, BlowKind::Fist);
        const auto edgeHead = measure(AnatomicalRegion::Head, BlowKind::Edge);
        const auto fistChest = measure(AnatomicalRegion::Chest, BlowKind::Fist);
        const auto edgeChest = measure(AnatomicalRegion::Chest, BlowKind::Edge);

        EXPECT_GT(fistHead.mSeverity, edgeHead.mSeverity);
        EXPECT_GT(fistChest.mSeverity, edgeChest.mSeverity);
        EXPECT_GT(fistHead.mSeverity, fistChest.mSeverity);
    }

    // Bare-hand staggers use brief bearings windows that decay on rapid chains
    // instead of permanently stunlocking armed opponents out of swinging back.
    TEST(RagdollCoreReactionController, fistStaggersUseBriefDiminishingBearingsInsteadOfStunlocking)
    {
        ReactionSettings settings;
        settings.mBearingsBase = 0.20f;
        settings.mBearingsPerSeverity = 0.35f;
        settings.mBearingsTired = 0.18f;
        settings.mBluntConcussion = 1.15f;

        ReactionController bluntCtrl(settings);
        Blow bluntBlow = blowAt(AnatomicalRegion::Chest, 1);
        bluntBlow.mKind = BlowKind::Blunt;
        bluntCtrl.onBlow(bluntBlow, disturbance(1.0f, 4.0f), {});
        const float bluntWindow = bluntCtrl.step(sDt, {}).mBearings;

        ReactionController fistCtrl(settings);
        Blow jab1 = blowAt(AnatomicalRegion::Chest, 2);
        jab1.mKind = BlowKind::Fist;
        fistCtrl.onBlow(jab1, disturbance(1.0f, 4.0f), {});
        const float firstFistWindow = fistCtrl.step(sDt, {}).mBearings;

        EXPECT_GT(firstFistWindow, 0.10f);
        EXPECT_LT(firstFistWindow, bluntWindow * 0.50f);

        // Drain the first brief lockout, then fire rapid follow-ups while poise
        // leakage is depressed: the lockout shrinks rather than staying pinned high.
        for (int i = 0; i < 16; ++i)
            fistCtrl.step(sDt, {});
        Blow jab2 = blowAt(AnatomicalRegion::Chest, 3);
        jab2.mKind = BlowKind::Fist;
        fistCtrl.onBlow(jab2, disturbance(1.0f, 4.0f), {});
        const float secondFistWindow = fistCtrl.step(sDt, {}).mBearings;
        EXPECT_LT(secondFistWindow, firstFistWindow);
    }

    // Light jabs flinch fresh fighters without canceling committed sword swings,
    // while charged power punches (and blows against winded foes) cross into Stagger.
    TEST(RagdollCoreReactionController, lightJabFlinchesWithoutCancelingCommittedSwingWhilePowerPunchStaggers)
    {
        ReactionController jabCtrl;
        auto jabDist = disturbance(0.46f, 2.0f); // ~32 u/s COM dv (no spin): fresh Flinch, winded Stagger
        jabDist.mContinuous = true;
        jabDist.mBodyMass = sMass;
        Blow jab = blowAt(AnatomicalRegion::Head, 1);
        jab.mKind = BlowKind::Fist;
        ReactionVictim swingingFresh;
        swingingFresh.mAttacking = true;
        swingingFresh.mCutting = true;
        swingingFresh.mFatigue = 1.0f;
        swingingFresh.mHealth = 1.0f;
        const auto jabEvent = jabCtrl.onBlow(jab, jabDist, swingingFresh);
        EXPECT_EQ(jabEvent.mTier, ReactionTier::Flinch);
        EXPECT_FALSE(jabEvent.mInterrupt);

        // Same jab against a winded opponent rocks them into Stagger.
        ReactionController windedCtrl;
        ReactionVictim swingingWinded = swingingFresh;
        swingingWinded.mFatigue = 0.0f;
        const auto windedEvent = windedCtrl.onBlow(jab, jabDist, swingingWinded);
        EXPECT_EQ(windedEvent.mTier, ReactionTier::Stagger);

        // Charged power hook/cross staggers and interrupts even a fresh committed swing.
        ReactionController powerCtrl;
        auto powerDist = disturbance(0.85f, 4.5f); // ~60 u/s COM dv (power hook / counter)
        powerDist.mContinuous = true;
        powerDist.mBodyMass = sMass;
        Blow power = blowAt(AnatomicalRegion::Head, 2);
        power.mKind = BlowKind::Fist;
        const auto powerEvent = powerCtrl.onBlow(power, powerDist, swingingFresh);
        EXPECT_EQ(powerEvent.mTier, ReactionTier::Stagger);
        EXPECT_TRUE(powerEvent.mInterrupt);
    }
}
