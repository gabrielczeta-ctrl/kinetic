#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_BODYLIFECYCLE_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_BODYLIFECYCLE_HPP

#include <ragdollcore/controller.hpp>

#include <cstdint>
#include <optional>
#include <string_view>

namespace RagdollCore
{
    // Authoritative exclusive whole-body lifecycle state machine.
    // Single source of truth for whole-body posture ownership, permissions,
    // and mutual-exclusion transitions across locomotion, balance, fall
    // protection, rolls, mantling, paralysis, strikes, and death collapse.
    enum class BodyLifecycleState : std::uint8_t
    {
        Unpowered,
        DeadCorpse,
        DyingCrumple,
        Swimming,
        Flying,
        ParalyzedStiff,
        Rolling,
        Mantling,
        Fallen,
        GettingUp,
        FallingBrace,
        KneelExposed,
        StumbleCatch,
        CalmAnim,
        BalanceReacting,
        CombatStanding,
    };

    std::string_view bodyLifecycleStateName(BodyLifecycleState state) noexcept;

    struct BodyLifecycleInput
    {
        bool mPowered = false;
        bool mDying = false;
        bool mActorDead = false;
        bool mSwimming = false;
        bool mFlying = false;
        bool mParalyzedStiff = false;
        bool mRolling = false;
        bool mMantling = false;
        bool mCalmHeld = false;
        bool mSoftRootToppled = false;
        bool mStaggerGaveUp = false;
        bool mKneelExposed = false;
        bool mStumbleCatchActive = false;
        bool mBal3ReactionRunning = false;
        bool mHitStunActive = false;
        bool mStaggerPostureActive = false;
        bool mWeaponAttached = false;
        bool mClashLockedOut = false;
        bool mBearingsActive = false;
        bool mWeaponArmBusy = false;
        bool mFightThroughGranted = false;
        std::optional<ActiveControllerMode> mControllerMode;
    };

    struct BodyLifecyclePermissions
    {
        BodyLifecycleState mState = BodyLifecycleState::Unpowered;
        bool mAllowsBal3Steps = false;
        bool mAllowsLocomotionLead = false;
        bool mAllowsFallProtect = false;
        bool mAllowsStumbleCatch = false;
        bool mAllowsNewStrike = false;
        bool mWeaponContactArmed = false;
        bool mCapsuleFollowsBody = false;
        bool mVulnerableToExecution = false;
        // Derived whole-body capability flags computed exclusively from mState.
        bool mIsStandingControlled = false;
        bool mIsUprightStanding = false;
        bool mIsDownOrFalling = false;
        bool mIsAirborneOrFluid = false;
        bool mIsReacting = false;
        bool mAllowsUprightPush = false;
        bool mAllowsDodgeOrRoll = false;
        bool mAllowsRigRebuild = false;
        float mMotorComplianceCap = 1.0f;
    };

    struct BodyLifecycleTransition
    {
        bool mChanged = false;
        BodyLifecycleState mFrom = BodyLifecycleState::Unpowered;
        BodyLifecycleState mTo = BodyLifecycleState::Unpowered;
        bool mEnteredDeath = false;
        bool mEnteredFallOrDown = false;
        bool mEnteredRollOrMantle = false;
        bool mEnteredGettingUp = false;
        bool mExitedStanding = false;
    };

    BodyLifecycleState classifyBodyLifecycle(const BodyLifecycleInput& input) noexcept;
    BodyLifecyclePermissions evaluateBodyLifecycle(const BodyLifecycleInput& input, bool fullPhysical = true) noexcept;

    // Stateful tracker caching the step's authoritative permissions and
    // signaling exact entry/exit transitions so callers enforce mutual-exclusion
    // invariants in one place.
    class BodyLifecycleTracker
    {
    public:
        BodyLifecycleTransition update(const BodyLifecycleInput& input, bool fullPhysical, float dt) noexcept;

        const BodyLifecyclePermissions& current() const noexcept { return mCurrent; }
        BodyLifecycleState state() const noexcept { return mCurrent.mState; }
        BodyLifecycleState previous() const noexcept { return mPrevious; }
        float timeInState() const noexcept { return mTimeInState; }
        std::uint64_t transitionCount() const noexcept { return mTransitionCount; }
        bool initialized() const noexcept { return mInitialized; }

        void reset() noexcept;

    private:
        BodyLifecyclePermissions mCurrent;
        BodyLifecycleState mPrevious = BodyLifecycleState::Unpowered;
        float mTimeInState = 0.0f;
        std::uint64_t mTransitionCount = 0;
        bool mInitialized = false;
    };

    // Lightweight stagger reflex posture carrier (torso lean, head drop, arm
    // counter-spread) owned alongside Balance V3 reactions after retiring the
    // overlapping legacy StaggerPlan step planner.
    class StaggerPosture
    {
    public:
        void start(JPH::Vec3Arg direction, float armScale = 1.0f, float maxDuration = 3.0f) noexcept;
        // Advances posture envelope (0.08 s rise while active, 0.40 s ease-out
        // when stopped) and age clock. Returns true if active duration timed out.
        bool tick(float dt) noexcept;
        void easeOut(float dt) noexcept;
        // Ends active reaction while preserving current posture weight to ease out.
        void stop() noexcept;
        // Immediately clears active flag and posture weight.
        void reset() noexcept;
        void noteStep() noexcept
        {
            if (mActive)
                ++mStepsTaken;
        }

        bool active() const noexcept { return mActive; }
        float posture() const noexcept { return mPosture; }
        const JPH::Vec3& direction() const noexcept { return mDirection; }
        int stepsTaken() const noexcept { return mStepsTaken; }
        float armScale() const noexcept { return mArmScale; }
        float age() const noexcept { return mAge; }

    private:
        bool mActive = false;
        float mAge = 0.0f;
        float mMaxDuration = 3.0f;
        float mPosture = 0.0f;
        int mStepsTaken = 0;
        float mArmScale = 1.0f;
        JPH::Vec3 mDirection = JPH::Vec3::sAxisY();
    };
}

#endif
