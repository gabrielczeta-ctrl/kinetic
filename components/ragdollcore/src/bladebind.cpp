#include <ragdollcore/bladebind.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    BladeBindPlan planBladeBind(const BladeBindInput& input) noexcept
    {
        BladeBindPlan plan;
        const float speed = std::isfinite(input.mApproachSpeed) ? std::max(0.0f, input.mApproachSpeed) : 0.0f;
        if (speed < 140.0f)
            return plan;

        const float atkMass = std::max(0.3f, std::isfinite(input.mAttackerMass) ? input.mAttackerMass : 1.0f)
            * (input.mAttackerTwoHanded ? 1.45f : 1.0f);
        const float defMass = std::max(0.3f, std::isfinite(input.mDefenderMass) ? input.mDefenderMass : 1.0f)
            * (input.mDefenderTwoHanded ? 1.35f : (input.mDefenderShield ? 1.55f : 1.0f));
        const float armStr = std::clamp(std::isfinite(input.mDefenderArmStrength) ? input.mDefenderArmStrength : 1.0f, 0.25f, 1.0f);
        const float massRatio = std::clamp(atkMass / (defMass * armStr), 0.35f, 3.5f);

        plan.mActive = true;
        // Timed parries deflect crisply (80-110 ms); heavy 2H presses grind for 130-195 ms.
        const float rawDur = (input.mTimedParry ? 0.080f : 0.105f) + 0.032f * (massRatio - 0.5f)
            + 0.025f * std::clamp((speed - 300.0f) / 900.0f, 0.0f, 1.0f);
        plan.mDuration = std::clamp(rawDur, 0.080f, 0.195f);

        const float compressionScale = input.mTimedParry ? 0.45f : 1.0f;
        plan.mCompressionUnits = std::clamp((4.5f + 5.8f * massRatio) * compressionScale, 3.0f, 22.0f);
        plan.mSlideSpeed = std::clamp(speed * 0.28f * std::min(massRatio, 1.8f), 40.0f, 360.0f);

        const JPH::Vec3 back = (-input.mDefenderForward).NormalizedOr(-JPH::Vec3::sAxisY());
        const JPH::Vec3 atk = input.mAttackDirection.NormalizedOr(back);
        const JPH::Vec3 tang = input.mBladeTangent.NormalizedOr(JPH::Vec3::sZero());
        plan.mPushDirection = JPH::Vec3(back.GetX() * 0.70f + atk.GetX() * 0.30f,
            back.GetY() * 0.70f + atk.GetY() * 0.30f, 0.0f)
                                  .NormalizedOr(back);
        plan.mYieldDirection = (back * 0.58f + atk * 0.27f + tang * 0.15f + JPH::Vec3(0.0f, 0.0f, -0.35f))
                                   .NormalizedOr(back);

        // Continuous backward press impulse rate over the bind window (kg * u / s^2).
        const float totalPushImpulse = std::clamp(atkMass * speed * 0.55f * (input.mTimedParry ? 0.35f : 1.0f), 0.0f, 2600.0f);
        plan.mPushImpulseRate = totalPushImpulse / std::max(0.05f, plan.mDuration);
        plan.mSparkIntensity = std::clamp((speed - 280.0f) / 850.0f * std::min(1.2f, massRatio), 0.0f, 1.0f);
        return plan;
    }

    JPH::Vec3 guardStrainYieldOffset(float armStrength, JPH::Vec3Arg defenderForward, JPH::Vec3Arg worldUp) noexcept
    {
        const float s = std::clamp(std::isfinite(armStrength) ? armStrength : 1.0f, 0.0f, 1.0f);
        const float tired = 1.0f - s;
        if (tired <= 0.02f)
            return JPH::Vec3::sZero();
        const JPH::Vec3 fwd = defenderForward.NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 up = worldUp.NormalizedOr(JPH::Vec3::sAxisZ());
        // Tuck 0..7 u closer to chest and drop 0..11 u lower as strain grows.
        return (-fwd * (7.0f * tired)) - (up * (11.0f * tired));
    }

    void BladeBindState::begin(const BladeBindPlan& plan) noexcept
    {
        if (!plan.mActive || !(plan.mDuration > 0.0f))
            return;
        // Keep the stronger compression if overlapping clashes arrive cleanly.
        if (mActive && plan.mCompressionUnits < mPlan.mCompressionUnits * 0.8f)
            return;
        mPlan = plan;
        mElapsed = 0.0f;
        mRecoveryElapsed = 0.0f;
        mActive = true;
    }

    JPH::Vec3 BladeBindState::step(float dt, JPH::Vec3& bodyImpulseOut) noexcept
    {
        bodyImpulseOut = JPH::Vec3::sZero();
        const float d = std::isfinite(dt) ? std::max(0.0f, dt) : 0.0f;
        if (!mActive)
            return JPH::Vec3::sZero();

        if (mElapsed < mPlan.mDuration)
        {
            const float stepHold = std::min(d, mPlan.mDuration - mElapsed);
            mElapsed += d;
            const float phase = std::clamp(mElapsed / std::max(1e-3f, mPlan.mDuration), 0.0f, 1.0f);
            // Smooth critically-damped compression curve (rises quickly over first 35%, holds firm).
            const float rise = phase < 0.35f ? (phase / 0.35f) * (2.0f - phase / 0.35f) : 1.0f;
            bodyImpulseOut = mPlan.mPushDirection * (mPlan.mPushImpulseRate * stepHold);
            return mPlan.mYieldDirection * (mPlan.mCompressionUnits * rise);
        }

        // Critically-damped return (no sign reversal / zero ringing).
        constexpr float recoveryDuration = 0.22f;
        mRecoveryElapsed += d;
        if (mRecoveryElapsed >= recoveryDuration)
        {
            mActive = false;
            return JPH::Vec3::sZero();
        }
        const float u = std::clamp(mRecoveryElapsed / recoveryDuration, 0.0f, 1.0f);
        // (1 + 4u) * (1 - u)^3: monotonic C1 critically-damped decay from 1 -> 0 with zero overshoot.
        const float oneMinus = 1.0f - u;
        const float envelope = oneMinus * oneMinus * (1.0f + 2.0f * u) * (1.0f - u);
        return mPlan.mYieldDirection * (mPlan.mCompressionUnits * envelope);
    }
}
