#include <ragdollcore/rootstep.hpp>

namespace RagdollCore
{
    RootStepResult stepRootHold(RootStepPort& port, const RootHoldSettings& hold, const RootStrengthSettings& strength,
        bool routeMatches, bool powered, float dt)
    {
        RootStepResult result;

        // ---- 1. The retake ----------------------------------------------------
        {
            RootHoldInput input;
            RootHoldState state;
            port.measureHold(input, state);
            result.mRetake = judgeRootRetake(input, hold, state, dt);
            port.retakeDecided(result.mRetake, state);
        }
        result.mInterrupted = port.interrupted();

        // ---- 2. The soft root: strength, then the topple ---------------------
        result.mSoftRoot = port.softRoot();
        if (result.mSoftRoot)
        {
            RootHitRecovery hit;
            port.measureHitRecovery(hit);
            port.hitRecovered(
                recoverRootStrength(hit.mStrength, hit.mPerSecond, hit.mWeaponControl, hit.mRecoverySkill, dt));
            {
                RootStrengthInput input;
                RootStrengthState state;
                port.measureStrength(result.mRetake, dt, input, state);
                result.mStrength = updateRootStrength(input, strength, state, dt);
                port.strengthDecided(*result.mStrength, state, result.mRetake, dt);
            }
            {
                RootHoldInput input;
                RootHoldState state;
                port.measureHold(input, state);
                result.mTopple = judgeTopple(input, result.mRetake.mRecoveryOwns, hold, state, dt);
                port.toppleDecided(result.mTopple, state);
            }
        }

        // ---- 3. Who owns the body this step ----------------------------------
        {
            RootHoldInput input;
            RootHoldState state;
            port.measureHold(input, state);
            result.mHeld = rootHeld(result.mRetake, state, routeMatches, powered, result.mInterrupted);
        }
        return result;
    }

    RootTargetResult stepRootTarget(RootTargetPort& port, const RootTargetSettings& settings, float dt)
    {
        RootTargetResult result;

        // ---- 1. The drops ------------------------------------------------------
        float supportDrop = 0.0f;
        {
            RootGroundInput ground;
            port.measureGround(ground, supportDrop);
            supportDrop = stepSupportDrop(
                supportDrop, ground.mSupported, ground.mStill, ground.mOnGround, settings.mSupportDrop, dt);
            port.supportDropDecided(supportDrop);
        }
        RootRecoilState recoil;
        port.measureRecoil(recoil);
        stepRootRecoil(recoil, settings.mRecoil, dt);
        port.recoilDecided(recoil);

        // ---- 2. The pelvis offset ----------------------------------------------
        {
            RootOffsetInput input;
            std::optional<float> rise;
            RunBobState bob;
            port.measureOffset(input, rise, bob);
            result.mOffset = input.mOffset;
            result.mOffset.SetZ(capRootRise(rise, result.mOffset.GetZ(), settings.mRiseRate, dt));
            result.mOffset.SetZ(
                applyRunBob(bob, result.mOffset.GetZ(), input.mRequest, input.mFootfall, settings.mBob, dt));
            port.offsetDecided(result.mOffset, rise, bob);
        }

        // ---- 3. The target -----------------------------------------------------
        {
            RootTargetInput input;
            input.mOffset = result.mOffset;
            input.mDrop = supportDrop;
            input.mRecoil = recoil.mOffset;
            port.measureTarget(input);
            result.mPlanned = rootTargetPosition(input);
            JumpCrouchState crouch;
            port.measureJumpCrouch(crouch);
            stepJumpCrouch(crouch, dt);
            port.jumpCrouchDecided(crouch);
            result.mPlanned.SetZ(result.mPlanned.GetZ() - crouch.mCrouch);
        }
        port.targetPlanned(result.mOffset, result.mPlanned);
        result.mTarget = result.mPlanned;

        result.mSoftRoot = port.softRoot();
        if (!result.mSoftRoot)
        {
            port.feetUnrouted();
            return result;
        }

        // ---- 4. The weight, the feet it goes through, the give ---------------
        {
            RootSupportInput input;
            RootSupportState state;
            port.measureSupport(input, state);
            result.mSupport = updateRootSupport(input, settings.mSupport, state, dt);
            port.supportDecided(result.mSupport, state);
        }
        {
            FootRouteInput input;
            FootRouteState state;
            port.measureFeet(input, state);
            result.mRouted = routeRootFeet(input, settings.mRoute, state, dt);
            port.feetRouted(result.mRouted, state);
        }
        result.mYield = rootYieldVelocity(port.measurePelvis(), result.mPlanned, settings.mYieldDeadZone,
            settings.mYieldGain, settings.mYieldMaximumSpeed);
        port.yieldDecided(result.mYield);

        // ---- 5. The follow -----------------------------------------------------
        {
            RootFollowerState state;
            port.measureFollower(state);
            result.mTarget = followRootTarget(state, result.mPlanned, settings.mInertia, dt);
            port.followed(state);
        }

        // ---- 6. The caller's jump and landing ---------------------------------
        port.stepJump(dt);

        // ---- 7. The stop, and the swing's weight ------------------------------
        {
            StopAbsorbInput input;
            StopAbsorbState state;
            input.mTarget = result.mTarget;
            port.measureStop(input, state);
            result.mTarget = absorbStop(input, settings.mStop, state, dt);
            port.stopAbsorbed(state);
        }
        result.mTarget += JPH::RVec3(port.swingShift());
        port.softTargetDecided(result.mTarget);
        return result;
    }
    FootGripResult stepFootGrip(FootGripPort& port, const FootGripStepSettings& settings, float dt)
    {
        FootGripResult result;
        if (!port.feetKnown() || !(dt > 0.0f))
            return result;
        result.mRan = true;

        // ---- 1. The clip's feet ----------------------------------------------
        {
            std::optional<JPH::RVec3> left;
            std::optional<JPH::RVec3> right;
            ClipFeetState state;
            port.measureClipFeet(left, right, state);
            if (left && right)
            {
                trackClipFeet(state, *left, *right, dt);
                port.clipFeetTracked(state);
            }
        }
        if (!settings.mSwingFriction)
            return result;

        // ---- 2. The grip -------------------------------------------------------
        FootGripInput grip;
        {
            std::array<std::optional<JPH::Vec3>, 2> clip;
            std::array<ClipFootSample, 2> samples;
            JPH::Vec3 actorVelocity = JPH::Vec3::sZero();
            JPH::Quat actorRotation = JPH::Quat::sIdentity();
            port.measureSwing(clip, samples, actorVelocity, actorRotation);
            for (std::size_t side = 0; side < 2; ++side)
                grip.mClip[side] = clip[side]
                    ? swingFootFriction(samples[side], *clip[side], actorVelocity, actorRotation, settings.mSwing, dt)
                    : 1.0f;
            port.swingSampled(samples);
        }
        port.measureGrip(grip);
        result.mScale = footGripScales(grip, settings.mGrip);
        result.mGripped = true;
        port.gripDecided(result.mScale);

        std::array<StepHoldFoot, 2> feet;
        std::array<std::optional<JPH::RVec3>, 2> plants;
        float bodyMass = 0.0f;
        if (!port.measureStepHold(feet, plants, bodyMass))
        {
            port.stepHoldReleased();
            return result;
        }
        for (std::size_t side = 0; side < 2; ++side)
        {
            const StepHoldStep step = stepHoldFoot(plants[side], feet[side], bodyMass, settings.mStepHoldGrip, dt);
            port.stepHeld(side, step, plants[side], feet[side].mHeld);
        }
        return result;
    }
}
