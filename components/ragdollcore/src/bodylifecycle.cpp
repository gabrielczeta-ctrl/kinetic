#include <ragdollcore/bodylifecycle.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        bool isDeathState(BodyLifecycleState state) noexcept
        {
            return state == BodyLifecycleState::DyingCrumple || state == BodyLifecycleState::DeadCorpse;
        }

        bool isFallOrDownState(BodyLifecycleState state) noexcept
        {
            return state == BodyLifecycleState::FallingBrace || state == BodyLifecycleState::Fallen
                || state == BodyLifecycleState::ParalyzedStiff;
        }

        bool isRollOrMantleState(BodyLifecycleState state) noexcept
        {
            return state == BodyLifecycleState::Rolling || state == BodyLifecycleState::Mantling;
        }

        bool isStandingState(BodyLifecycleState state) noexcept
        {
            return state == BodyLifecycleState::CombatStanding || state == BodyLifecycleState::BalanceReacting
                || state == BodyLifecycleState::CalmAnim || state == BodyLifecycleState::StumbleCatch
                || state == BodyLifecycleState::KneelExposed;
        }
    }

    std::string_view bodyLifecycleStateName(BodyLifecycleState state) noexcept
    {
        switch (state)
        {
            case BodyLifecycleState::Unpowered:
                return "unpowered";
            case BodyLifecycleState::DeadCorpse:
                return "dead_corpse";
            case BodyLifecycleState::DyingCrumple:
                return "dying_crumple";
            case BodyLifecycleState::Swimming:
                return "swimming";
            case BodyLifecycleState::Flying:
                return "flying";
            case BodyLifecycleState::ParalyzedStiff:
                return "paralyzed_stiff";
            case BodyLifecycleState::Rolling:
                return "rolling";
            case BodyLifecycleState::Mantling:
                return "mantling";
            case BodyLifecycleState::Fallen:
                return "fallen";
            case BodyLifecycleState::GettingUp:
                return "getting_up";
            case BodyLifecycleState::FallingBrace:
                return "falling_brace";
            case BodyLifecycleState::KneelExposed:
                return "kneel_exposed";
            case BodyLifecycleState::StumbleCatch:
                return "stumble_catch";
            case BodyLifecycleState::CalmAnim:
                return "calm_anim";
            case BodyLifecycleState::BalanceReacting:
                return "balance_reacting";
            case BodyLifecycleState::CombatStanding:
                return "combat_standing";
        }
        return "unpowered";
    }

    BodyLifecycleState classifyBodyLifecycle(const BodyLifecycleInput& input) noexcept
    {
        if (!input.mPowered)
            return input.mActorDead ? BodyLifecycleState::DeadCorpse : BodyLifecycleState::Unpowered;

        if (input.mDying || input.mActorDead)
            return BodyLifecycleState::DyingCrumple;

        if (input.mSwimming)
            return BodyLifecycleState::Swimming;

        if (input.mFlying)
            return BodyLifecycleState::Flying;

        if (input.mParalyzedStiff)
            return BodyLifecycleState::ParalyzedStiff;

        if (input.mRolling)
            return BodyLifecycleState::Rolling;

        if (input.mMantling)
            return BodyLifecycleState::Mantling;

        if (input.mControllerMode)
        {
            switch (*input.mControllerMode)
            {
                case ActiveControllerMode::Fallen:
                    return BodyLifecycleState::Fallen;
                case ActiveControllerMode::GettingUp:
                case ActiveControllerMode::BlendBack:
                    return BodyLifecycleState::GettingUp;
                case ActiveControllerMode::Falling:
                    return BodyLifecycleState::FallingBrace;
                default:
                    break;
            }
        }

        if (input.mSoftRootToppled || input.mStaggerGaveUp)
            return BodyLifecycleState::FallingBrace;

        if (input.mKneelExposed)
            return BodyLifecycleState::KneelExposed;

        if (input.mStumbleCatchActive)
            return BodyLifecycleState::StumbleCatch;

        if (input.mCalmHeld)
            return BodyLifecycleState::CalmAnim;

        if (input.mBal3ReactionRunning || input.mHitStunActive || input.mStaggerPostureActive)
            return BodyLifecycleState::BalanceReacting;

        return BodyLifecycleState::CombatStanding;
    }

    BodyLifecyclePermissions evaluateBodyLifecycle(const BodyLifecycleInput& input, bool fullPhysical) noexcept
    {
        BodyLifecyclePermissions out;
        out.mState = classifyBodyLifecycle(input);

        switch (out.mState)
        {
            case BodyLifecycleState::Unpowered:
                out.mMotorComplianceCap = 0.0f;
                break;

            case BodyLifecycleState::DeadCorpse:
                out.mIsDownOrFalling = true;
                out.mMotorComplianceCap = 0.0f;
                break;

            case BodyLifecycleState::DyingCrumple:
                out.mIsDownOrFalling = true;
                out.mMotorComplianceCap = 0.16f;
                out.mCapsuleFollowsBody = true;
                break;

            case BodyLifecycleState::Swimming:
            case BodyLifecycleState::Flying:
                out.mIsAirborneOrFluid = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::ParalyzedStiff:
                out.mIsDownOrFalling = true;
                out.mCapsuleFollowsBody = true;
                break;

            case BodyLifecycleState::Rolling:
                out.mCapsuleFollowsBody = true;
                break;

            case BodyLifecycleState::Mantling:
                break;

            case BodyLifecycleState::Fallen:
                out.mIsDownOrFalling = true;
                out.mAllowsFallProtect = true;
                out.mCapsuleFollowsBody = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::GettingUp:
                out.mAllowsUprightPush = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::FallingBrace:
                out.mIsDownOrFalling = true;
                out.mAllowsFallProtect = true;
                out.mCapsuleFollowsBody = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::KneelExposed:
                out.mIsStandingControlled = true;
                out.mIsReacting = true;
                out.mAllowsUprightPush = true;
                out.mCapsuleFollowsBody = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                out.mVulnerableToExecution = true;
                out.mMotorComplianceCap = 0.65f;
                break;

            case BodyLifecycleState::StumbleCatch:
                out.mIsStandingControlled = true;
                out.mIsReacting = true;
                out.mAllowsUprightPush = true;
                out.mCapsuleFollowsBody = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::CalmAnim:
                out.mIsStandingControlled = true;
                out.mIsUprightStanding = true;
                out.mAllowsUprightPush = true;
                out.mAllowsDodgeOrRoll = true;
                out.mAllowsRigRebuild = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                break;

            case BodyLifecycleState::BalanceReacting:
                out.mIsStandingControlled = true;
                out.mIsUprightStanding = true;
                out.mIsReacting = true;
                out.mAllowsUprightPush = true;
                out.mAllowsDodgeOrRoll = true;
                out.mAllowsBal3Steps = true;
                out.mAllowsLocomotionLead = true;
                out.mAllowsStumbleCatch = true;
                out.mCapsuleFollowsBody = true;
                out.mWeaponContactArmed = input.mWeaponAttached;
                out.mAllowsNewStrike = !input.mClashLockedOut && !input.mBearingsActive
                    && (!input.mWeaponArmBusy || input.mFightThroughGranted);
                break;

            case BodyLifecycleState::CombatStanding:
                out.mIsStandingControlled = true;
                out.mIsUprightStanding = true;
                out.mAllowsUprightPush = true;
                out.mAllowsDodgeOrRoll = true;
                out.mAllowsRigRebuild = true;
                out.mAllowsBal3Steps = true;
                out.mAllowsLocomotionLead = true;
                out.mAllowsStumbleCatch = true;
                out.mCapsuleFollowsBody = fullPhysical;
                out.mWeaponContactArmed = input.mWeaponAttached;
                out.mAllowsNewStrike = !input.mClashLockedOut && !input.mBearingsActive
                    && (!input.mWeaponArmBusy || input.mFightThroughGranted);
                break;
        }
        return out;
    }

    BodyLifecycleTransition BodyLifecycleTracker::update(
        const BodyLifecycleInput& input, bool fullPhysical, float dt) noexcept
    {
        const BodyLifecyclePermissions next = evaluateBodyLifecycle(input, fullPhysical);
        BodyLifecycleTransition tr;
        tr.mFrom = mCurrent.mState;
        tr.mTo = next.mState;

        if (!mInitialized)
        {
            mInitialized = true;
            mPrevious = next.mState;
            mCurrent = next;
            mTimeInState = std::max(0.0f, dt);
            return tr;
        }

        if (next.mState != mCurrent.mState)
        {
            tr.mChanged = true;
            tr.mEnteredDeath = isDeathState(next.mState) && !isDeathState(mCurrent.mState);
            tr.mEnteredFallOrDown = isFallOrDownState(next.mState) && !isFallOrDownState(mCurrent.mState);
            tr.mEnteredRollOrMantle = isRollOrMantleState(next.mState) && !isRollOrMantleState(mCurrent.mState);
            tr.mEnteredGettingUp = next.mState == BodyLifecycleState::GettingUp
                && mCurrent.mState != BodyLifecycleState::GettingUp;
            tr.mExitedStanding = isStandingState(mCurrent.mState) && !isStandingState(next.mState);
            mPrevious = mCurrent.mState;
            mTimeInState = 0.0f;
            ++mTransitionCount;
        }
        else if (dt > 0.0f)
        {
            mTimeInState += dt;
        }

        mCurrent = next;
        return tr;
    }

    void BodyLifecycleTracker::reset() noexcept
    {
        mCurrent = {};
        mPrevious = BodyLifecycleState::Unpowered;
        mTimeInState = 0.0f;
        mTransitionCount = 0;
        mInitialized = false;
    }

    void StaggerPosture::start(JPH::Vec3Arg direction, float armScale, float maxDuration) noexcept
    {
        const JPH::Vec3 flat(direction.GetX(), direction.GetY(), 0.0f);
        if (flat.LengthSq() > 1e-6f)
            mDirection = flat.Normalized();
        if (!mActive)
        {
            mStepsTaken = 0;
            mArmScale = std::clamp(armScale, 0.0f, 1.0f);
        }
        else
        {
            mArmScale = std::max(mArmScale, std::clamp(armScale, 0.0f, 1.0f));
        }
        mActive = true;
        mAge = 0.0f;
        mMaxDuration = std::max(0.2f, maxDuration);
    }

    bool StaggerPosture::tick(float dt) noexcept
    {
        if (dt <= 0.0f)
            return false;
        const float wanted = mActive ? 1.0f : 0.0f;
        mPosture += std::clamp(wanted - mPosture, -dt / 0.4f, dt / 0.08f);
        if (!mActive)
            return false;
        mAge += dt;
        if (mAge <= mMaxDuration)
            return false;
        mActive = false;
        return true;
    }

    void StaggerPosture::easeOut(float dt) noexcept
    {
        if (!mActive && dt > 0.0f)
            mPosture = std::max(0.0f, mPosture - dt / 0.4f);
    }

    void StaggerPosture::stop() noexcept
    {
        mActive = false;
        mAge = 0.0f;
        mStepsTaken = 0;
    }

    void StaggerPosture::reset() noexcept
    {
        mActive = false;
        mAge = 0.0f;
        mPosture = 0.0f;
        mStepsTaken = 0;
        mArmScale = 1.0f;
    }
}
