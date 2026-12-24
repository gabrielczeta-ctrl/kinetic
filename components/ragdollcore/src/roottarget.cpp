#include <ragdollcore/roottarget.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace RagdollCore
{
    float applyRunBob(RunBobState& state, float z, JPH::Vec3Arg request, bool footfall, const RunBobSettings& settings,
        float dt)
    {
        if (!state.mMean)
            state.mMean = z;
        *state.mMean += (z - *state.mMean) * std::min(1.0f, dt / 0.35f);
        const JPH::Vec3 asked(request.GetX(), request.GetY(), 0.0f);
        const float run = settings.mSpeed > 0.0f && footfall
            ? std::clamp((asked.Length() - 0.6f * settings.mSpeed) / (0.4f * settings.mSpeed), 0.0f, 1.0f)
            : 0.0f;
        state.mShare += (run - state.mShare) * std::min(1.0f, dt * 6.0f);
        if (asked.Length() > 1.0f && dt > 0.0f)
        {
            const float heading = std::atan2(asked.GetX(), asked.GetY());
            if (state.mHeading)
            {
                float turn = heading - *state.mHeading;
                turn = std::atan2(std::sin(turn), std::cos(turn));
                const float rate = std::abs(turn) / dt;
                if (std::isfinite(rate))
                    state.mTurnRate += (rate - state.mTurnRate) * std::min(1.0f, dt * 4.0f);
            }
            state.mHeading = heading;
        }
        const float straight = std::clamp(1.0f - state.mTurnRate / 1.5f, 0.0f, 1.0f);
        if (state.mShare > 1e-3f && std::isfinite(*state.mMean))
            return *state.mMean + (z - *state.mMean) * (1.0f - (1.0f - settings.mKeep) * state.mShare)
                - settings.mSink * state.mShare * straight;
        return z;
    }

    JPH::RVec3 rootTargetPosition(const RootTargetInput& in)
    {
        return in.mActor + JPH::RVec3(in.mOffset) - JPH::RVec3(0.0f, 0.0f, in.mDrop)
            - JPH::RVec3(in.mTeeterToward * (in.mTeeter * in.mTeeterHips))
            - JPH::RVec3(0.0f, 0.0f, std::max(0.0f, in.mTeeter - 0.4f) * 20.0f) + JPH::RVec3(in.mRecoil);
    }

    JPH::RVec3 followRootTarget(RootFollowerState& state, JPH::RVec3Arg target, float maximumAcceleration, float dt)
    {
        JPH::Vec3 capsuleVelocity = JPH::Vec3::sZero();
        if (state.mPrevious && dt > 0.0f)
            capsuleVelocity = JPH::Vec3(target - *state.mPrevious) / dt;
        capsuleVelocity.SetZ(0.0f);
        state.mPrevious = target;
        if (!state.mFollower || capsuleVelocity.Length() > 25000.0f || maximumAcceleration <= 0.0f)
        {
            state.mFollower = target;
            state.mVelocity = capsuleVelocity;
        }
        else
        {
            JPH::Vec3 lag(target - *state.mFollower);
            lag.SetZ(0.0f);
            const JPH::Vec3 desired = capsuleVelocity + lag * 8.0f;
            JPH::Vec3 change = desired - state.mVelocity;
            const float limit = maximumAcceleration * dt;
            if (change.Length() > limit)
                change = change.Normalized() * limit;
            state.mVelocity += change;
            JPH::RVec3 next = *state.mFollower + JPH::RVec3(state.mVelocity * dt);
            next.SetZ(target.GetZ());
            state.mFollower = next;
        }
        return *state.mFollower;
    }

    JPH::Vec3 rootYieldVelocity(
        JPH::RVec3Arg pelvis, JPH::RVec3Arg target, float deadZone, float gain, float maximumSpeed)
    {
        JPH::Vec3 offset(pelvis - target);
        offset.SetZ(0.0f);
        const float excess = offset.Length() - deadZone;
        return excess > 0.0f ? offset.Normalized() * std::min(excess * gain, maximumSpeed) : JPH::Vec3::sZero();
    }

    float stepSupportDrop(
        float drop, bool supported, bool still, bool onGround, const SupportDropSettings& settings, float dt)
    {
        if (!supported && still && drop < settings.mMaximum && onGround)
            drop = std::min(settings.mMaximum, drop + settings.mRate * dt);
        if (supported && settings.mRecover > 0.0f && drop > 0.0f)
            drop = std::max(0.0f, drop - settings.mRecover * dt);
        return drop;
    }

    void stepRootRecoil(RootRecoilState& state, const RootRecoilSettings& settings, float dt)
    {
        state.mVelocity -= (state.mOffset * settings.mStiffness + state.mVelocity * settings.mDamping) * dt;
        state.mOffset += state.mVelocity * dt;
        const float length = state.mOffset.Length();
        if (length > settings.mLimit)
            state.mOffset *= settings.mLimit / length;
    }

    float capRootRise(std::optional<float>& last, float z, float rate, float dt)
    {
        if (rate > 0.0f && dt > 0.0f)
        {
            if (last && z > *last + rate * dt)
                z = *last + rate * dt;
            last = z;
        }
        return z;
    }

    void stepJumpCrouch(JumpCrouchState& state, float dt)
    {
        if (state.mAnticipation > 0.0f)
        {
            state.mAnticipation -= dt;
            state.mCrouch = std::min(state.mCrouch + 90.0f * dt, 14.0f);
            if (state.mAnticipation <= 0.0f)
                state.mReleasePending = true;
        }
        else if (!state.mReleasePending && state.mCrouch > 0.0f)
            state.mCrouch = std::max(0.0f, state.mCrouch - 70.0f * dt);
    }

    std::array<bool, 2> routeRootFeet(
        const FootRouteInput& in, const FootRouteSettings& settings, FootRouteState& state, float dt)
    {
        bool leftGrounded = in.mTouching[0];
        bool rightGrounded = in.mTouching[1];
        // The clip's swing foot, while the other is also down.
        if (settings.mSwingLift > 0.0f && leftGrounded && rightGrounded && in.mClipFeetKnown)
        {
            const float lift = in.mClipLeftOverRight;
            if (lift >= settings.mSwingLift)
                leftGrounded = false;
            else if (-lift >= settings.mSwingLift)
                rightGrounded = false;
        }
        // Footfall's own swing, standing.
        if (settings.mFootfallStanding && in.mRequestSpeed < 15.0f && leftGrounded && rightGrounded && in.mFootfall)
        {
            if (in.mSwinging[0] && !in.mSwinging[1])
                leftGrounded = false;
            else if (in.mSwinging[1] && !in.mSwinging[0])
                rightGrounded = false;
        }
        // Footfall's own swing, moving.
        if (settings.mFootfallMoving && in.mFootfall && in.mRequestSpeed >= 15.0f)
        {
            if (in.mSwinging[0])
                leftGrounded = false;
            if (in.mSwinging[1])
                rightGrounded = false;
        }
        // A foot the clip has lifted, also when it is the only one down.
        if (settings.mLift > 0.0f && in.mClipFeetKnown && !in.mJumpWindow)
        {
            // Actor-relative, so a stair step of the capsule is no lift.
            const float left = in.mClipFootHeight[0];
            const float right = in.mClipFootHeight[1];
            const float lowest = std::min(left, right);
            if (!state.mFloor || !state.mLowest || std::abs(lowest - *state.mLowest) > 3.0f)
                state.mFloor = lowest;
            else
                state.mFloor = std::min(lowest, *state.mFloor + settings.mLiftRise * dt);
            state.mLowest = lowest;
            const bool leftLifted = left - *state.mFloor >= settings.mLift;
            const bool rightLifted = right - *state.mFloor >= settings.mLift;
            bool left0 = leftGrounded && !leftLifted;
            bool right0 = rightGrounded && !rightLifted;
            const bool leftTouches = in.mTouching[0];
            const bool rightTouches = in.mTouching[1];
            if (left0 || right0 || (!leftTouches && !rightTouches))
                state.mNoneTimer = 0.0f;
            else if (rightTouches && !rightLifted)
            {
                right0 = true;
                state.mNoneTimer = 0.0f;
            }
            else if (leftTouches && !leftLifted)
            {
                left0 = true;
                state.mNoneTimer = 0.0f;
            }
            else
            {
                // Keeps running once past the hold, so the forced foot stays
                // routed until a foot is routed on its own or none touches.
                state.mNoneTimer += dt;
                if (state.mNoneTimer > settings.mLiftHold)
                {
                    if (leftTouches && (!rightTouches || left <= right))
                        left0 = true;
                    else
                        right0 = true;
                }
            }
            leftGrounded = left0;
            rightGrounded = right0;
        }
        else
            state = FootRouteState{};
        return { leftGrounded, rightGrounded };
    }

    JPH::RVec3 absorbStop(
        const StopAbsorbInput& in, const StopAbsorbSettings& settings, StopAbsorbState& state, float dt)
    {
        const bool stopCarry = settings.mCarry > 0.0f;
        if (!(settings.mAbsorb > 0.0f || stopCarry))
            return in.mTarget;
        JPH::Vec3 travel = in.mTravel;
        travel.SetZ(0.0f);
        const float speed = travel.Length();
        // A teleport is no stop.
        JPH::Vec3 jump = state.mPrevious ? JPH::Vec3(in.mTarget - *state.mPrevious) : JPH::Vec3::sZero();
        jump.SetZ(0.0f);
        state.mPrevious = in.mTarget;
        const float teleportJump = std::max(40.0f, std::max(speed, in.mCommanded.Length()) * std::max(dt, 0.0f) * 2.5f);
        if (jump.Length() > teleportJump || in.mRecovering || in.mCalmLegs)
        {
            state.mAbsorb = JPH::Vec3::sZero();
            state.mOpen = false;
            state.mBraking = false;
        }
        else if (speed > 20.0f)
        {
            state.mBraking = false;
            const JPH::Vec3 commanded(in.mCommanded.GetX(), in.mCommanded.GetY(), 0.0f);
            if (commanded.Length() > 20.0f)
                state.mOpen = true;
            state.mTravelDirection = travel / speed;
            state.mTravelSpeed = std::max(speed, state.mTravelSpeed - 200.0f * dt);
            const float length = state.mAbsorb.Length();
            const float bleed = 30.0f * dt;
            state.mAbsorb = length > bleed ? state.mAbsorb * ((length - bleed) / length) : JPH::Vec3::sZero();
        }
        else if (speed < 5.0f && state.mOpen)
        {
            // Measured from the capsule with the carry, where a standing
            // pelvis rests: the root target stands ~3 u ahead of it (the
            // clip's pelvis), and from there the capsule ended 3-4 u short.
            state.mBraking = true;
            const float ahead
                = JPH::Vec3(in.mPelvis - (stopCarry ? in.mActor : in.mTarget)).Dot(state.mTravelDirection);
            if (ahead > state.mAbsorb.Dot(state.mTravelDirection))
                state.mAbsorb = state.mTravelDirection * std::min(ahead, stopCarry ? settings.mCarry : settings.mAbsorb);
            const float pelvisSpeed = in.mPelvisVelocity.Dot(state.mTravelDirection);
            state.mCreepTime = pelvisSpeed < 10.0f ? state.mCreepTime + dt : 0.0f;
            if (pelvisSpeed <= 0.0f || (stopCarry && state.mCreepTime > 0.15f))
                state.mOpen = false;
        }
        else
            state.mBraking = false;
        // The camera's view of the absorb.
        {
            const float rate = settings.mCameraRate;
            if (rate > 0.0f && jump.Length() <= teleportJump && !in.mRecovering)
            {
                const JPH::Vec3 pull = (state.mAbsorb - state.mCameraAbsorb) * (rate * rate)
                    - state.mCameraVelocity * (2.0f * rate);
                state.mCameraVelocity += pull * dt;
                state.mCameraAbsorb += state.mCameraVelocity * dt;
            }
            else
            {
                state.mCameraAbsorb = state.mAbsorb;
                state.mCameraVelocity = JPH::Vec3::sZero();
            }
            state.mCameraOffsetPrevious = state.mCameraOffset;
            state.mCameraOffset = state.mCameraAbsorb - state.mAbsorb;
        }
        return in.mTarget + JPH::RVec3(state.mAbsorb);
    }

    GaitCapSettings gaitCapSettings()
    {
        std::array<float, 2> values{ 0.0f, 0.0f };
        tuningList("OPENMW_RAGDOLL_K2_GAIT_CAP", values);
        GaitCapSettings settings;
        settings.mSpeed = std::isfinite(values[0]) ? std::clamp(values[0], 0.0f, 5000.0f) : 0.0f;
        settings.mPlayer = std::isfinite(values[1]) && values[1] >= 0.5f;
        return settings;
    }

    NpcStartSettings npcStartSettings()
    {
        // K2_NPC_START, settled (was a switch, "350,6").
        NpcStartSettings settings;
        settings.mAcceleration = 350.0f;
        settings.mTurnRate = 6.0f;
        return settings;
    }

    MoveAccelSettings moveAccelSettings()
    {
        std::array<float, 2> values{ 0.0f, 0.0f };
        tuningList("OPENMW_RAGDOLL_K2_MOVE_ACCEL", values);
        MoveAccelSettings settings;
        settings.mLow = std::isfinite(values[0]) ? std::clamp(values[0], 0.0f, 20000.0f) : 0.0f;
        settings.mHigh = std::isfinite(values[1]) ? std::clamp(values[1], settings.mLow, 20000.0f) : settings.mLow;
        return settings;
    }

    float moveAcceleration(const MoveAccelSettings& settings, float base, float speedAttribute)
    {
        if (settings.mLow <= 0.0f || !std::isfinite(speedAttribute))
            return base;
        return settings.mLow + (settings.mHigh - settings.mLow) * std::clamp(speedAttribute / 100.0f, 0.0f, 1.0f);
    }

    float npcStartSpeed(float current, float target, bool moving, float acceleration, float dt)
    {
        if (!moving)
            return 0.0f;
        return std::min(target, std::max(0.0f, current) + acceleration * std::max(0.0f, dt));
    }

    ArmStepSettings armStepSettings()
    {
        // K2_ARM_STEP, settled (was a switch, "1,0.5").
        ArmStepSettings settings;
        settings.mOn = true;
        settings.mGain = 0.5f;
        return settings;
    }

    float stepArmStep(ArmStepState& state, float leftAhead, float cycle, float clock, float duty, float gain, float dt)
    {
        if (!(cycle > 0.0f) || !std::isfinite(leftAhead))
        {
            state = ArmStepState{};
            return 0.0f;
        }
        const float delta = leftAhead - state.mLastAhead;
        if (state.mHave)
        {
            // The clip's foot furthest ahead is that foot's landing; the
            // legs land the left at clock 1 - duty, the right half a cycle on.
            std::optional<float> at;
            if (state.mLastDelta > 0.0f && delta <= 0.0f && state.mLastAhead > 0.0f)
                at = 1.0f - duty;
            else if (state.mLastDelta < 0.0f && delta >= 0.0f && state.mLastAhead < 0.0f)
                at = 1.5f - duty;
            if (at)
            {
                float error = std::fmod(clock - *at + 2.0f, 1.0f);
                if (error > 0.5f)
                    error -= 1.0f;
                state.mError = error;
                state.mWanted = std::clamp(1.0f + gain * error, 0.75f, 1.25f);
                ++state.mEvents;
            }
            state.mLastDelta = delta;
        }
        state.mLastAhead = leftAhead;
        state.mHave = true;
        state.mFactor += (state.mWanted - state.mFactor) * std::min(1.0f, 6.0f * std::max(0.0f, dt));
        return cycle / state.mFactor;
    }

    float stepArmStepFromFeet(ArmStepState& state, float physLeftAhead, float clipLeftAhead, float nominalCycle,
        bool moving, float dt)
    {
        if (!moving || !std::isfinite(physLeftAhead) || !std::isfinite(clipLeftAhead) || !(dt > 0.0f))
        {
            state = ArmStepState{};
            return 0.0f;
        }
        const bool hasNominal = std::isfinite(nominalCycle) && nominalCycle > 0.2f;
        if (!(state.mMeasuredCycle > 0.0f))
            state.mMeasuredCycle = hasNominal ? std::clamp(nominalCycle, 0.24f, 1.8f) : 0.75f;
        else if (state.mEvents == 0 && hasNominal)
            state.mMeasuredCycle = std::clamp(nominalCycle, 0.24f, 1.8f);

        state.mSinceCross += dt;
        if (state.mHave)
        {
            const float alpha = std::min(1.0f, 18.0f * dt);
            const float rawPhysVel = (physLeftAhead - state.mLastPhysAhead) / dt;
            const float rawClipVel = (clipLeftAhead - state.mLastAhead) / dt;
            state.mPhysVel += (rawPhysVel - state.mPhysVel) * alpha;
            state.mClipVel += (rawClipVel - state.mClipVel) * alpha;

            // Measure the actual physical stride period directly from foot
            // passings (zero crossings of physLeftAhead) so cadence stays
            // exact even when Balance V3 holds Footfall's nominal clock.
            const bool crossed = (state.mLastPhysAhead <= 0.0f && physLeftAhead > 0.0f)
                || (state.mLastPhysAhead >= 0.0f && physLeftAhead < 0.0f);
            if (crossed && state.mSinceCross >= 0.11f && std::abs(state.mPhysVel) > 15.0f)
            {
                const float observed = std::clamp(2.0f * state.mSinceCross, 0.24f, 1.8f);
                state.mMeasuredCycle += (observed - state.mMeasuredCycle) * (state.mEvents == 0 ? 0.65f : 0.45f);
                state.mSinceCross = 0.0f;
                ++state.mEvents;
            }
            else if (state.mSinceCross > 1.5f && hasNominal)
            {
                const float clampedNominal = std::clamp(nominalCycle, 0.24f, 1.8f);
                state.mMeasuredCycle += (clampedNominal - state.mMeasuredCycle) * std::min(1.0f, 2.0f * dt);
            }

            constexpr float pi = 3.14159265359f;
            constexpr float twoPi = 6.28318530718f;
            const float omega = twoPi / state.mMeasuredCycle;
            const float physX = physLeftAhead;
            const float physY = -state.mPhysVel / omega;
            const float clipX = clipLeftAhead;
            const float clipY = -state.mClipVel / omega;
            if (std::hypot(physX, physY) > 6.0f && std::hypot(clipX, clipY) > 6.0f)
            {
                float diff = std::atan2(physY, physX) - std::atan2(clipY, clipX);
                while (diff > pi)
                    diff -= twoPi;
                while (diff < -pi)
                    diff += twoPi;
                float error = diff / twoPi; // cycles: > 0 means clip is late
                // Near 180 deg opposite phase, briskly speed up rather than
                // slowing the arms down so same-side desync resolves in ~1 step.
                if (error < -0.38f)
                    error += 1.0f;
                state.mError = error;
                state.mWanted = std::clamp(1.0f + 3.5f * error, 0.50f, 2.25f);
            }
        }
        state.mLastPhysAhead = physLeftAhead;
        state.mLastAhead = clipLeftAhead;
        state.mHave = true;
        state.mFactor += (state.mWanted - state.mFactor) * std::min(1.0f, 12.0f * dt);
        return state.mMeasuredCycle / std::max(0.25f, state.mFactor);
    }

    RootFieldSettings rootFieldSettings()
    {
        std::array<float, 2> values{ 0.0f, 0.0f };
        tuningList("OPENMW_RAGDOLL_K2_ROOT_FIELD", values);
        RootFieldSettings settings;
        settings.mFrom = std::isfinite(values[0]) ? std::clamp(values[0], 0.0f, 5000.0f) : 0.0f;
        settings.mFull = std::isfinite(values[1]) ? std::clamp(values[1], 0.0f, 5000.0f) : 0.0f;
        return settings;
    }

    float rootFieldShare(const RootFieldSettings& settings, float speed)
    {
        if (!(settings.mFrom > 0.0f) || !std::isfinite(speed))
            return 0.0f;
        if (settings.mFull <= settings.mFrom)
            return speed >= settings.mFrom ? 1.0f : 0.0f;
        const float k = std::clamp((speed - settings.mFrom) / (settings.mFull - settings.mFrom), 0.0f, 1.0f);
        return k * k * (3.0f - 2.0f * k);
    }

    JPH::Vec3 capGaitSpeed(JPH::Vec3Arg velocity, float cap)
    {
        const float speed = std::hypot(velocity.GetX(), velocity.GetY());
        if (cap <= 0.0f || speed <= cap)
            return velocity;
        const float share = cap / speed;
        return JPH::Vec3(velocity.GetX() * share, velocity.GetY() * share, velocity.GetZ());
    }
    void trackClipFeet(ClipFeetState& state, JPH::RVec3Arg left, JPH::RVec3Arg right, float dt)
    {
        const std::array<JPH::RVec3, 2> now{ left, right };
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (state.mSeeded)
            {
                JPH::Vec3 delta(now[side] - state.mFoot[side]);
                delta.SetZ(0.0f);
                state.mVelocity[side] = 0.5f * state.mVelocity[side] + 0.5f * delta / dt;
            }
            state.mFoot[side] = now[side];
        }
        state.mSeeded = true;
    }

    float swingFootFriction(ClipFootSample& sample, JPH::Vec3Arg clip, JPH::Vec3Arg actorVelocity,
        JPH::QuatArg actorRotation, const SwingFrictionSettings& settings, float dt)
    {
        if (!sample.mSeeded)
        {
            sample = ClipFootSample{ clip, JPH::Vec3::sZero(), 0.0f, true };
            return 1.0f;
        }
        sample.mAge += dt;
        if ((clip - sample.mPosition).LengthSq() > 1e-8f)
        {
            sample.mVelocity = (clip - sample.mPosition) / sample.mAge;
            sample.mPosition = clip;
            sample.mAge = 0.0f;
        }
        else if (sample.mAge > 0.1f)
            sample.mVelocity = JPH::Vec3::sZero();
        JPH::Vec3 ground = actorVelocity + actorRotation * sample.mVelocity;
        ground.SetZ(0.0f);
        sample.mGroundSpeed = ground.Length();
        const float swing = std::clamp((sample.mGroundSpeed - settings.mPlantedSpeed)
                / (settings.mSwingingSpeed - settings.mPlantedSpeed),
            0.0f, 1.0f);
        return 1.0f + (settings.mSwingingScale - 1.0f) * swing;
    }

    std::array<float, 2> footGripScales(const FootGripInput& in, const FootGripSettings& settings)
    {
        const bool staggering = settings.mStaggerGrip && in.mStaggering;
        const float slopeGrip = std::min(
            settings.mSlopeCap, settings.mPinned * (1.0f + (settings.mSlopeGrip - 1.0f) * in.mSlopeStance));
        std::array<float, 2> scale{};
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (in.mPinned[side])
                scale[side] = slopeGrip;
            else if (in.mSwinging[side])
                scale[side] = staggering && in.mDown[side] ? settings.mPinned : settings.mSwing;
            else
                scale[side] = in.mStepHold && in.mDown[side] ? std::max(in.mClip[side], settings.mPinned)
                                                             : in.mClip[side];
        }
        return scale;
    }

    StepHoldStep stepHoldFoot(
        std::optional<JPH::RVec3>& plant, const StepHoldFoot& foot, float bodyMass, float grip, float dt)
    {
        StepHoldStep step;
        if (!foot.mHeld)
        {
            step.mEnded = plant.has_value();
            plant.reset();
            return step;
        }
        if (!plant)
        {
            plant = foot.mAt;
            step.mBegan = true;
        }
        JPH::Vec3 error(*plant - foot.mAt);
        error.SetZ(0.0f);
        if (error.Length() > 8.0f)
        {
            plant = foot.mAt;
            error = JPH::Vec3::sZero();
            step.mSlipped = true;
        }
        JPH::Vec3 velocity = foot.mVelocity;
        velocity.SetZ(0.0f);
        constexpr float omega = 2.0f * 3.14159265f * 50.0f;
        // Stable PD (Tan et al.): implicit gains stay critically damped at any
        // fixed timestep (d_eff * dt < 1, zero 30 Hz buzz) while keeping tight
        // 2-3 u planted-foot grip against soft-root tow.
        float k = omega * omega;
        float d = 2.0f * omega;
        if (std::isfinite(dt) && dt > 0.0f)
        {
            const float den = 1.0f + d * dt + k * dt * dt;
            d = (d + k * dt) / den;
            k /= den;
        }
        step.mForce = (error * k - velocity * d) * foot.mMass;
        const float cap = grip * 0.5f * bodyMass * 627.2f;
        if (step.mForce.Length() > cap)
            step.mForce *= cap / step.mForce.Length();
        return step;
    }

    float matchStride(const StrideMatchInput& in, const StrideMatchSettings& settings, StrideMatchState& state, float dt)
    {
        const float travelSpeed = in.mTravel.Length();
        const float plantedSpeed = std::max(settings.mPlantedSpeed, settings.mPlantedShare * travelSpeed);
        if (!settings.mRunMatch && travelSpeed > settings.mRunSpeed)
            state.mFactor += (1.0f - state.mFactor) * std::min(1.0f, settings.mRetireRate * dt);
        else if (in.mSupportKnown && (in.mSupported[0] || in.mSupported[1]) && in.mTravel.LengthSq() > 1.0f)
        {
            const JPH::Vec3 travel = in.mTravel.Normalized();
            const auto clipStance = [&](std::size_t side) {
                std::optional<float>& floor = state.mStanceFloor[side];
                if (!(settings.mStanceLift > 0.0f))
                    return in.mSupported[side];
                if (!in.mClipFeetKnown)
                {
                    floor.reset();
                    return false;
                }
                const float lift = in.mClipFootZ[side] - in.mActorZ;
                const float rise = settings.mStanceRise > 0.0f ? std::min(1.0f, dt / settings.mStanceRise) : 1.0f;
                floor = floor ? std::min(lift, *floor + (lift - *floor) * rise) : lift;
                return lift - *floor < settings.mStanceLift;
            };
            // Both feet are measured every step, so neither floor goes stale.
            const std::array<bool, 2> stance{ clipStance(0), clipStance(1) };
            float slide = 0.0f;
            unsigned samples = 0;
            for (std::size_t side = 0; side < 2; ++side)
                if (stance[side] && in.mClipFootVelocity[side].Length() < plantedSpeed)
                {
                    slide += in.mClipFootVelocity[side].Dot(travel);
                    ++samples;
                }
            if (samples > 0)
            {
                slide /= static_cast<float>(samples);
                state.mFactor = std::clamp(
                    state.mFactor + settings.mGain * slide * dt, settings.mMinimum, settings.mMaximum);
            }
            if (travelSpeed > settings.mRunSpeed && state.mFactor > settings.mRunCap)
                state.mFactor = std::max(settings.mRunCap, settings.mMinimum);
        }
        return std::clamp(state.mFactor, settings.mAppliedMinimum, settings.mAppliedMaximum);
    }

    LandingRelease stepLandingRelease(
        const LandingReleaseInput& in, const LandingReleaseSettings& settings, LandingReleaseState& state, float dt)
    {
        LandingRelease result;
        if (!in.mActive)
        {
            state.mFalling = false;
            state.mPeak = 0.0f;
            state.mHasLastZ = false;
            state.mSmoothedFall = 0.0f;
            return result;
        }
        float verticalSpeed = 0.0f;
        if (state.mHasLastZ && dt > 0.0f)
            verticalSpeed = (in.mActorZ - state.mLastZ) / dt;
        state.mHasLastZ = true;
        state.mLastZ = in.mActorZ;
        state.mSmoothedFall = state.mSmoothedFall * 0.9f - verticalSpeed * 0.1f;
        if (!state.mReleased)
        {
            if (state.mSmoothedFall > settings.mHardSpeed && !in.mMantling)
            {
                state.mFalling = true;
                state.mPeak = std::max(state.mPeak, state.mSmoothedFall);
            }
            else if (state.mFalling && state.mSmoothedFall < settings.mHardSpeed * 0.4f)
            {
                result.mLanded = true;
                result.mPeak = state.mPeak;
                if (state.mPeak >= settings.mReleaseSpeed && in.mCanRelease)
                {
                    result.mRelease = true;
                    state.mReleased = true;
                    state.mCooldown = 0.0f;
                }
                state.mFalling = false;
                state.mPeak = 0.0f;
                state.mSmoothedFall = 0.0f;
            }
        }
        else
        {
            state.mCooldown += dt;
            if (in.mStanding && in.mComSpeed < settings.mRetakeSpeed && state.mCooldown > settings.mRetakeDelay)
                state.mReleased = false;
        }
        return result;
    }

    void startRootPickup(RootPickupState& state, JPH::RVec3Arg actor, JPH::QuatArg actorRotation,
        JPH::RVec3Arg pelvis, JPH::QuatArg pelvisRotation)
    {
        state.mOffset = actorRotation.Conjugated() * JPH::Vec3(pelvis - actor);
        state.mRotation = (actorRotation.Conjugated() * pelvisRotation).Normalized();
        state.mBlend = 0.0f;
    }

    bool clipOffsetJumped(const std::optional<JPH::Vec3>& last, JPH::Vec3Arg now, float jump)
    {
        return jump > 0.0f && last && (now - *last).Length() > jump;
    }

    void blendRootPickup(RootPickupState& state, JPH::Vec3Arg clipOffset, JPH::QuatArg clipRotation, float dt,
        JPH::Vec3& offset, JPH::Quat& rotation)
    {
        if (!state.mOffset || !state.mRotation || !(state.mBlend < 1.0f))
        {
            offset = clipOffset;
            rotation = clipRotation;
            return;
        }
        state.mBlend = std::min(1.0f, state.mBlend + dt / sRootPickupSeconds);
        const float t = state.mBlend;
        const float blend = t * t * (3.0f - 2.0f * t);
        offset = *state.mOffset * (1.0f - blend) + clipOffset * blend;
        rotation = state.mRotation->SLERP(clipRotation, blend).Normalized();
        if (blend >= 1.0f)
        {
            state.mOffset.reset();
            state.mRotation.reset();
        }
    }

    JPH::Quat boundRootYaw(
        JPH::QuatArg facing, const std::optional<JPH::Quat>& followed, float maximumRate, float dt)
    {
        if (!followed || !(dt > 0.0f) || !(maximumRate > 0.0f))
            return facing;
        const JPH::Quat delta = (facing * followed->Conjugated()).Normalized().EnsureWPositive();
        JPH::Vec3 axis;
        float angle = 0.0f;
        delta.GetAxisAngle(axis, angle);
        const float maximum = maximumRate * dt;
        if (angle > maximum)
            return followed->SLERP(facing, maximum / angle).Normalized();
        return facing;
    }

    void trackActorVelocity(ActorVelocityState& state, JPH::RVec3Arg actor, JPH::Vec3Arg leashPull, float dt)
    {
        if (state.mHasLast && dt > 0.0f)
        {
            JPH::Vec3 raw(actor - state.mLast);
            state.mVertical = state.mVertical * 0.65f + (raw.GetZ() / dt) * 0.35f;
            raw.SetZ(0.0f);
            if (!state.mHandoffPending.IsNearZero())
            {
                if (raw.Dot(state.mHandoffPending) > 0.5f * state.mHandoffPending.LengthSq())
                {
                    raw -= state.mHandoffPending;
                    state.mHandoffPending = JPH::Vec3::sZero();
                    state.mHandoffAge = 0.0f;
                }
                else if ((state.mHandoffAge += dt) > 0.2f)
                {
                    state.mHandoffPending = JPH::Vec3::sZero();
                    state.mHandoffAge = 0.0f;
                }
            }
            raw -= JPH::Vec3(leashPull.GetX(), leashPull.GetY(), 0.0f);
            raw /= dt;
            state.mVelocity = state.mVelocity * 0.65f + raw * 0.35f;
        }
        state.mHasLast = true;
        state.mLast = actor;
    }

    bool debounceGate(GateDebounceState& state, bool raw, float onDelay, float offDelay, float dt)
    {
        if (raw == state.mOn)
        {
            state.mHeld = 0.0f;
            return state.mOn;
        }
        state.mHeld += dt;
        if (state.mHeld >= (raw ? onDelay : offDelay))
        {
            state.mOn = raw;
            state.mHeld = 0.0f;
        }
        return state.mOn;
    }

    JPH::Vec3 capFollowStep(JPH::Vec3Arg move, float bodySpeed, float extraSpeed, float dt)
    {
        if (!(extraSpeed > 0.0f))
            return move;
        const float most = (std::max(0.0f, bodySpeed) + extraSpeed) * dt;
        const float length = move.Length();
        return length > most && length > 0.0f ? move * (most / length) : JPH::Vec3(move);
    }

    float capsuleLeashShare(const CapsuleLeashInput& in, const CapsuleLeashSettings& settings)
    {
        if (in.mOtherwiseFollowed)
            return 0.0f;
        const auto capped = [&](float share) {
            return settings.mMaxStep > 0.0f && in.mGap > 0.0f ? std::min(share, settings.mMaxStep / in.mGap) : share;
        };
        if (!(settings.mLeash > 0.0f) || !(in.mAsked > settings.mAsked))
        {
            const bool walking = settings.mWalkLeash > 0.0f && in.mAsked > 15.0f && in.mSupported && !in.mAirborne;
            return walking && in.mGap > settings.mWalkLeash ? capped((in.mGap - settings.mWalkLeash) / in.mGap) : 0.0f;
        }
        const bool flight = settings.mFlight > 0.0f && in.mAirborne && in.mAirTime <= settings.mFlight && !in.mRealDrop;
        if (!((in.mSupported && !in.mAirborne) || flight))
            return 0.0f;
        return in.mGap > settings.mLeash ? capped((in.mGap - settings.mLeash) / in.mGap) : 0.0f;
    }

    BodyBlockedJudgement judgeBodyBlocked(JPH::Vec3Arg asked, JPH::Vec3Arg capsule, JPH::Vec3Arg pelvis,
        const BodyBlockedSettings& settings, BodyBlockedState& state, float dt)
    {
        BodyBlockedJudgement j;
        if (!(settings.mSpeed > 0.0f) || !(dt > 0.0f))
            return j;
        state.mSince += dt;
        const auto flat = [](JPH::Vec3Arg v) { return JPH::Vec3(v.GetX(), v.GetY(), 0.0f); };
        const JPH::Vec3 reference = settings.mAgainstCapsule ? flat(capsule) : flat(asked);
        j.mReference = reference.Length();
        j.mDirection = j.mReference > 1.0f ? reference / j.mReference : JPH::Vec3::sZero();
        j.mPelvisAlong = flat(pelvis).Dot(j.mDirection);
        j.mCapsuleAlong = flat(capsule).Dot(j.mDirection);
        j.mAskedAlong = flat(asked).Dot(j.mDirection);
        const bool blocked = j.mReference > settings.mSpeed && j.mPelvisAlong < settings.mShare * j.mReference;
        state.mTime = blocked ? state.mTime + dt : 0.0f;
        if (blocked && state.mTime >= settings.mSeconds && state.mSince >= 1.0f)
        {
            state.mSince = 0.0f;
            j.mWrite = true;
        }
        return j;
    }
}
