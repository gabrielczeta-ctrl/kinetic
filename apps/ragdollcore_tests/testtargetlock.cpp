#include <ragdollcore/targetlock.hpp>
#include <ragdollcore/switchregistry.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace
{
    using namespace RagdollCore;

    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kDeg = kPi / 180.0f;

    TargetLockStepInput makeBaseStepInput(const TargetVec3& chest, float yaw = 0.0f, float pitch = 0.0f)
    {
        TargetLockStepInput in;
        in.mDt = 1.0f / 60.0f;
        in.mEnabled = true;
        in.mTargetExists = true;
        in.mTargetChestPosition = chest;
        in.mTargetInSight = true;
        in.mView.mEyePosition = { 0.0f, 0.0f, 100.0f };
        in.mView.mYaw = yaw;
        in.mView.mPitch = pitch;
        return in;
    }

    TEST(TargetLockTest, ChoiceOrderPrioritizesHostileThenCrosshairAngleAndBounds)
    {
        const TargetLockView view{ { 0.0f, 0.0f, 100.0f }, 0.0f, 0.0f };
        const std::vector<TargetLockCandidate> candidates{
            // 0: dead hostile dead-center -> ineligible
            { 1, { 0.0f, 200.0f, 100.0f }, false, false, true, true, true },
            // 1: neutral dead-center at 200 u
            { 2, { 0.0f, 200.0f, 100.0f }, true, false, false, false, true },
            // 2: hostile at 35 deg right, 300 u -> beats neutral despite wider angle
            { 3, { 300.0f * std::sin(35.0f * kDeg), 300.0f * std::cos(35.0f * kDeg), 100.0f }, true, false, true, true,
                true },
            // 3: hostile at 15 deg left, 500 u -> beats candidate 2 (closer to crosshair)
            { 4, { -500.0f * std::sin(15.0f * kDeg), 500.0f * std::cos(15.0f * kDeg), 100.0f }, true, false, true,
                false, true },
            // 4: hostile at 5 deg, out of sight -> ineligible
            { 5, { 200.0f * std::sin(5.0f * kDeg), 200.0f * std::cos(5.0f * kDeg), 100.0f }, true, false, true, true,
                false },
            // 5: hostile dead-center at 1250 u (> 1200 u) -> ineligible
            { 6, { 0.0f, 1250.0f, 100.0f }, true, false, true, true, true },
            // 6: hostile at 50 deg (> 45 deg) -> ineligible
            { 7, { 250.0f * std::sin(50.0f * kDeg), 250.0f * std::cos(50.0f * kDeg), 100.0f }, true, false, true, true,
                true },
            // 7: hostile down for good dead-center -> ineligible
            { 8, { 0.0f, 180.0f, 100.0f }, true, true, true, true, true },
        };

        const auto pick = chooseTargetLockCandidate(view, candidates);
        ASSERT_TRUE(pick.has_value());
        EXPECT_EQ(*pick, 3u);

        // With only neutrals eligible, nearest to the crosshair wins.
        const std::vector<TargetLockCandidate> neutrals{
            { 10, { 300.0f * std::sin(20.0f * kDeg), 300.0f * std::cos(20.0f * kDeg), 100.0f }, true, false, false,
                false, true },
            { 11, { 600.0f * std::sin(6.0f * kDeg), 600.0f * std::cos(6.0f * kDeg), 100.0f }, true, false, false, false,
                true },
        };
        const auto neutralPick = chooseTargetLockCandidate(view, neutrals);
        ASSERT_TRUE(neutralPick.has_value());
        EXPECT_EQ(*neutralPick, 1u);

        // Nothing suitable returns nullopt.
        const std::vector<TargetLockCandidate> unsuitable{
            { 20, { 0.0f, 1400.0f, 100.0f }, true, false, true, true, true },
            { 21, { 300.0f, 100.0f, 100.0f }, true, false, true, true, true },
        };
        EXPECT_FALSE(chooseTargetLockCandidate(view, unsuitable).has_value());
    }

    TEST(TargetLockTest, CriticallyDampedTurnHasNoSnapNoOvershootAndRespectsRateCap)
    {
        // Target 120 deg to the right and slightly elevated.
        const float targetYaw = 120.0f * kDeg;
        const TargetVec3 chest{ 200.0f * std::sin(targetYaw), 200.0f * std::cos(targetYaw), 140.0f };
        const float targetPitch = -std::atan2(40.0f, 200.0f);

        TargetLockController ctrl;
        ctrl.lock(42, chest);

        float yaw = 0.0f;
        float pitch = 0.0f;
        float maxYawRateSeen = 0.0f;
        float firstStepYaw = 0.0f;

        for (int i = 0; i < 120; ++i)
        {
            const auto in = makeBaseStepInput(chest, yaw, pitch);
            const auto out = ctrl.step(in);
            ASSERT_TRUE(out.mLocked);
            if (i == 0)
                firstStepYaw = out.mDeltaYaw;
            const float stepRate = std::abs(out.mDeltaYaw) / in.mDt;
            maxYawRateSeen = std::max(maxYawRateSeen, stepRate);
            EXPECT_LE(stepRate, targetLockTuning().mMaxYawRateRad + 1e-3f);
            EXPECT_GE(out.mDeltaYaw, -1e-5f); // monotonic approach, never reverses

            yaw = wrapTargetAngle(yaw + out.mDeltaYaw);
            pitch += out.mDeltaPitch;
            // Strict zero overshoot past target yaw or target pitch.
            EXPECT_LE(yaw, targetYaw + 1e-4f);
            EXPECT_GE(pitch, targetPitch - 1e-4f);
        }

        // Starts smoothly from rest (no instant snap on frame 1), reaches within the dead zone.
        EXPECT_LT(firstStepYaw, 5.0f * kDeg);
        EXPECT_GT(maxYawRateSeen, 150.0f * kDeg);
        EXPECT_LE(std::abs(wrapTargetAngle(targetYaw - yaw)), sTargetLockDeadZoneRad + 0.2f * kDeg);
        EXPECT_LE(std::abs(targetPitch - pitch), sTargetLockDeadZoneRad + 0.2f * kDeg);
    }

    TEST(TargetLockTest, DeadZoneAndPointSmoothingSuppressStaggerShake)
    {
        const TargetVec3 baseChest{ 0.0f, 200.0f, 100.0f };
        TargetLockController ctrl;
        ctrl.lock(7, baseChest);

        float yaw = 0.0f;
        float pitch = 0.0f;
        // Oscillate chest +/- 7 units (~2.0 deg at 200 u) every frame like a stagger shiver.
        for (int i = 0; i < 60; ++i)
        {
            const float jitter = (i % 2 == 0 ? 7.0f : -7.0f);
            const TargetVec3 chest{ baseChest.mX + jitter, baseChest.mY, baseChest.mZ + 0.5f * jitter };
            const auto out = ctrl.step(makeBaseStepInput(chest, yaw, pitch));
            ASSERT_TRUE(out.mLocked);
            EXPECT_NEAR(out.mDeltaYaw, 0.0f, 1e-5f);
            EXPECT_NEAR(out.mDeltaPitch, 0.0f, 1e-5f);
            yaw += out.mDeltaYaw;
            pitch += out.mDeltaPitch;
        }
    }

    TEST(TargetLockTest, WalkingSidewaysCirclesInsteadOfDriftingOut)
    {
        const TargetVec3 chest{ 0.0f, 220.0f, 100.0f };
        TargetLockController ctrl;
        ctrl.lock(5, chest);
        float yaw = 0.0f, pitch = 0.0f, x = 0.0f, y = 0.0f;
        for (int i = 0; i < 180; ++i)
        {
            auto in = makeBaseStepInput(chest, yaw, pitch);
            in.mView.mEyePosition.mX = x;
            in.mView.mEyePosition.mY = y;
            const auto out = ctrl.step(in);
            yaw = wrapTargetAngle(yaw + out.mDeltaYaw);
            pitch += out.mDeltaPitch;
            x += 180.0f * in.mDt * std::cos(yaw); // to the player's right
            y -= 180.0f * in.mDt * std::sin(yaw);
        }
        const float gap = std::hypot(chest.mX - x, chest.mY - y);
        EXPECT_NEAR(gap, 220.0f, 30.0f);
    }

    TEST(TargetLockTest, FreeMouseLooksAwayUpTo25DegreesAndEasesBack)
    {
        const TargetVec3 chest{ 0.0f, 200.0f, 100.0f };
        TargetLockController ctrl;
        ctrl.lock(9, chest);

        float yaw = 0.0f;
        float pitch = 0.0f;
        // Slowly pan mouse right by 60 deg total over 30 frames (slow enough not to flick).
        for (int i = 0; i < 30; ++i)
        {
            auto in = makeBaseStepInput(chest, yaw, pitch);
            in.mFreeLookDeltaYaw = 2.0f * kDeg;
            const auto out = ctrl.step(in);
            ASSERT_TRUE(out.mLocked);
            EXPECT_EQ(out.mFlickDirection, 0);
            yaw += out.mDeltaYaw;
            pitch += out.mDeltaPitch;
        }
        // Capped at ~25 degrees.
        EXPECT_NEAR(yaw, targetLockTuning().mMaxLookAwayYawRad, 0.5f * kDeg);

        // Release mouse: eases back smoothly toward target without overshooting past 0.
        for (int i = 0; i < 180; ++i)
        {
            const auto out = ctrl.step(makeBaseStepInput(chest, yaw, pitch));
            ASSERT_TRUE(out.mLocked);
            yaw += out.mDeltaYaw;
            EXPECT_GE(yaw, -1e-4f);
        }
        EXPECT_LT(std::abs(yaw), 0.5f * kDeg);
    }

    TEST(TargetLockTest, QuickSidewaysFlickSwitchesToNextTargetOnThatSide)
    {
        const TargetLockView view{ { 0.0f, 0.0f, 100.0f }, 0.0f, 0.0f };
        const TargetVec3 currentPos{ 0.0f, 250.0f, 100.0f };
        const std::vector<TargetLockCandidate> candidates{
            { 1, currentPos, true, false, true, true, true },
            // Left hostile at -25 deg
            { 2, { -250.0f * std::sin(25.0f * kDeg), 250.0f * std::cos(25.0f * kDeg), 100.0f }, true, false, true, true,
                true },
            // Right neutral at +15 deg
            { 3, { 250.0f * std::sin(15.0f * kDeg), 250.0f * std::cos(15.0f * kDeg), 100.0f }, true, false, false,
                false, true },
            // Right hostile at +30 deg (beats neutral on right)
            { 4, { 250.0f * std::sin(30.0f * kDeg), 250.0f * std::cos(30.0f * kDeg), 100.0f }, true, false, true, true,
                true },
            // Farther right hostile at +65 deg
            { 5, { 250.0f * std::sin(65.0f * kDeg), 250.0f * std::cos(65.0f * kDeg), 100.0f }, true, false, true, true,
                true },
        };

        TargetLockController ctrl;
        ctrl.lock(1, currentPos);
        auto in = makeBaseStepInput(currentPos);
        in.mFreeLookDeltaYaw = 14.0f * kDeg; // quick single-frame flick right
        const auto out = ctrl.step(in);
        ASSERT_TRUE(out.mLocked);
        EXPECT_EQ(out.mFlickDirection, 1);

        const auto rightPick = chooseFlickTargetCandidate(1, currentPos, view, out.mFlickDirection, candidates);
        ASSERT_TRUE(rightPick.has_value());
        EXPECT_EQ(candidates[*rightPick].mId, 4u);

        // Cooldown prevents double-triggering on the immediate next frame.
        const auto outCooldown = ctrl.step(in);
        EXPECT_EQ(outCooldown.mFlickDirection, 0);

        const auto leftPick = chooseFlickTargetCandidate(1, currentPos, view, -1, candidates);
        ASSERT_TRUE(leftPick.has_value());
        EXPECT_EQ(candidates[*leftPick].mId, 2u);
    }

    TEST(TargetLockTest, ReleasesForEveryConfiguredReasonAndDeathRetargetsNearestFighter)
    {
        const TargetVec3 chest{ 0.0f, 300.0f, 100.0f };

        const auto expectImmediateRelease = [&](auto mutator, TargetLockReleaseReason expected, bool deathRetarget = false) {
            TargetLockController ctrl;
            ctrl.lock(1, chest);
            auto in = makeBaseStepInput(chest);
            mutator(in);
            const auto out = ctrl.step(in);
            EXPECT_FALSE(out.mLocked) << targetLockReleaseReasonName(expected);
            EXPECT_TRUE(out.mReleased) << targetLockReleaseReasonName(expected);
            EXPECT_EQ(out.mReleaseReason, expected);
            EXPECT_EQ(out.mWantDeathRetarget, deathRetarget);
        };

        expectImmediateRelease([](TargetLockStepInput& in) { in.mEnabled = false; }, TargetLockReleaseReason::SwitchDisabled);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mTargetDead = true; }, TargetLockReleaseReason::TargetDied, true);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mTargetDownForGood = true; }, TargetLockReleaseReason::TargetDownForGood);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mTargetChestPosition = { 0.0f, 1650.0f, 100.0f }; }, TargetLockReleaseReason::TooFar);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mMenuOpen = true; }, TargetLockReleaseReason::MenuOpen);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mPlayerCastAtOther = true; }, TargetLockReleaseReason::CastAtOther);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mPlayerSwimming = true; }, TargetLockReleaseReason::Swimming);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mPlayerFalling = true; }, TargetLockReleaseReason::Falling);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mCellChanged = true; }, TargetLockReleaseReason::CellChanged);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mLoaded = true; }, TargetLockReleaseReason::Loaded);
        expectImmediateRelease([](TargetLockStepInput& in) { in.mTargetExists = false; }, TargetLockReleaseReason::TargetMissing);

        // Out of sight holds for < 2 s, releases at 2 s.
        {
            TargetLockController ctrl;
            ctrl.lock(1, chest);
            auto in = makeBaseStepInput(chest);
            in.mTargetInSight = false;
            in.mDt = 0.5f;
            EXPECT_TRUE(ctrl.step(in).mLocked);
            EXPECT_TRUE(ctrl.step(in).mLocked);
            EXPECT_TRUE(ctrl.step(in).mLocked);
            const auto out = ctrl.step(in);
            EXPECT_FALSE(out.mLocked);
            EXPECT_EQ(out.mReleaseReason, TargetLockReleaseReason::OutOfSight);
        }

        // Knocked down holds up to 1 s, releases past 1 s.
        {
            TargetLockController ctrl;
            ctrl.lock(1, chest);
            auto in = makeBaseStepInput(chest);
            in.mPlayerKnockedDown = true;
            in.mDt = 0.4f;
            EXPECT_TRUE(ctrl.step(in).mLocked);
            EXPECT_TRUE(ctrl.step(in).mLocked);
            const auto out = ctrl.step(in);
            EXPECT_FALSE(out.mLocked);
            EXPECT_EQ(out.mReleaseReason, TargetLockReleaseReason::KnockedDown);
        }

        // Target death auto-retargets nearest fighting enemy within 600 u (even behind the view).
        const TargetVec3 eye{ 0.0f, 0.0f, 100.0f };
        const std::vector<TargetLockCandidate> others{
            { 1, { 0.0f, 150.0f, 100.0f }, false, false, true, true, true }, // dead target itself
            { 2, { 0.0f, 500.0f, 100.0f }, true, false, true, true, true }, // fighting at 500 u
            { 3, { 0.0f, -250.0f, 100.0f }, true, false, true, true, true }, // fighting behind at 250 u -> nearest!
            { 4, { 0.0f, 100.0f, 100.0f }, true, false, false, false, true }, // bystander, not fighting -> skip
            { 5, { 0.0f, 650.0f, 100.0f }, true, false, true, true, true }, // fighting > 600 u -> skip
        };
        const auto next = chooseDeathRetargetCandidate(1, eye, others);
        ASSERT_TRUE(next.has_value());
        EXPECT_EQ(others[*next].mId, 3u);
    }

    TEST(TargetLockTest, OrbitStepFollowsCircleAroundTargetWhileBackStepStaysStraight)
    {
        const TargetVec3 actor{ 0.0f, 0.0f, 0.0f };
        const TargetVec3 target{ 0.0f, 120.0f, 0.0f };
        const float stepLen = 75.0f;

        // Right tangent side-step turns inward by half the arc so the end stays at radius 120.
        const TargetVec3 rightCurved = orbitStepDirection(actor, target, { 1.0f, 0.0f, 0.0f }, stepLen);
        EXPECT_GT(rightCurved.mY, 0.25f);
        const float endRightX = actor.mX + rightCurved.mX * stepLen;
        const float endRightY = actor.mY + rightCurved.mY * stepLen;
        const float endRightDist = std::hypot(target.mX - endRightX, target.mY - endRightY);
        EXPECT_NEAR(endRightDist, 120.0f, 0.5f);

        // Left tangent side-step mirrors symmetrically and keeps radius 120.
        const TargetVec3 leftCurved = orbitStepDirection(actor, target, { -1.0f, 0.0f, 0.0f }, stepLen);
        EXPECT_NEAR(leftCurved.mX, -rightCurved.mX, 1e-4f);
        EXPECT_NEAR(leftCurved.mY, rightCurved.mY, 1e-4f);

        // Straight back-step (S) stays straight back.
        const TargetVec3 back = orbitStepDirection(actor, target, { 0.0f, -1.0f, 0.0f }, stepLen);
        EXPECT_NEAR(back.mX, 0.0f, 1e-5f);
        EXPECT_NEAR(back.mY, -1.0f, 1e-5f);
    }

    TEST(TargetLockTest, SwitchIsRegisteredWithDefaultOn)
    {
        const SwitchSpec* spec = findSwitch("OPENMW_RAGDOLL_K2_TARGET_LOCK");
        ASSERT_NE(spec, nullptr);
        EXPECT_EQ(spec->mDefault, "1");
    }
}
