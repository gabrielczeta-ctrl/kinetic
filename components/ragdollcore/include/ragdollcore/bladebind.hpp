#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_BLADEBIND_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_BLADEBIND_HPP

#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec3.h>

namespace RagdollCore
{
    // Phase 2: Heavy-steel BladeBind (80-200 ms grinding bind on heavy clashes)
    // and critical-damped guard-pose compression (yield the target pose toward
    // the body under mass/strain, never drop wrist damping below critical).
    struct BladeBindInput
    {
        float mAttackerMass = 1.5f;
        float mDefenderMass = 1.2f;
        float mApproachSpeed = 600.0f; // u/s
        float mDefenderArmStrength = 1.0f; // 0..1 (arm strain & fatigue)
        bool mAttackerTwoHanded = false;
        bool mDefenderTwoHanded = false;
        bool mDefenderShield = false;
        bool mTimedParry = false;
        JPH::Vec3 mAttackDirection = JPH::Vec3::sAxisY();
        JPH::Vec3 mDefenderForward = JPH::Vec3::sAxisY();
        JPH::Vec3 mBladeTangent = JPH::Vec3::sZero();
    };

    struct BladeBindPlan
    {
        bool mActive = false;
        float mDuration = 0.0f; // s (0.08 .. 0.20)
        float mCompressionUnits = 0.0f; // u inward/downward guard yield
        float mSlideSpeed = 0.0f; // u/s grinding fuller slide
        float mPushImpulseRate = 0.0f; // kg*u/s^2 continuous backward body press
        float mSparkIntensity = 0.0f; // 0..1
        JPH::Vec3 mYieldDirection = JPH::Vec3::sZero();
        JPH::Vec3 mPushDirection = JPH::Vec3::sZero();
    };

    BladeBindPlan planBladeBind(const BladeBindInput& input) noexcept;

    // Continuous posture yield for a strained/fatigued weapon arm: lowers and
    // tucks the guard closer to the torso where a tired arm can hold it firmly
    // with full critical damping, instead of saturating high in the air.
    JPH::Vec3 guardStrainYieldOffset(float armStrength, JPH::Vec3Arg defenderForward, JPH::Vec3Arg worldUp) noexcept;

    class BladeBindState
    {
    public:
        void begin(const BladeBindPlan& plan) noexcept;
        void reset() noexcept { *this = BladeBindState{}; }

        bool active() const noexcept { return mActive; }
        float sparkIntensity() const noexcept { return mActive ? mPlan.mSparkIntensity : 0.0f; }

        // Advances bind clock; returns world-space inward guard-goal offset for
        // this step and writes the defender's continuous backward body impulse.
        JPH::Vec3 step(float dt, JPH::Vec3& bodyImpulseOut) noexcept;

    private:
        BladeBindPlan mPlan{};
        float mElapsed = 0.0f;
        float mRecoveryElapsed = 0.0f;
        bool mActive = false;
    };
}

#endif
