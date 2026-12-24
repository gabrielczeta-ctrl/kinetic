#include <ragdollcore/locomotionsteering.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        bool isFinite(float value)
        {
            return std::isfinite(value);
        }

        bool isFinite(JPH::RVec3Arg value)
        {
            return std::isfinite(value.GetX()) && std::isfinite(value.GetY()) && std::isfinite(value.GetZ());
        }

        bool isFinite(JPH::Vec3Arg value)
        {
            return isFinite(value.GetX()) && isFinite(value.GetY()) && isFinite(value.GetZ());
        }

        bool isFinite(JPH::QuatArg value)
        {
            return isFinite(value.GetX()) && isFinite(value.GetY()) && isFinite(value.GetZ()) && isFinite(value.GetW());
        }

        JPH::Vec3 horizontal(JPH::Vec3Arg v)
        {
            return JPH::Vec3(v.GetX(), v.GetY(), 0.0f);
        }

        bool validProfile(const LocomotionSteeringProfile& p)
        {
            return isFinite(p.mSteeringTurnRate) && p.mSteeringTurnRate >= 0.0f
                && isFinite(p.mSteeringSpeedChangeRate) && p.mSteeringSpeedChangeRate >= 0.0f
                && isFinite(p.mSteeringStopDeceleration) && p.mSteeringStopDeceleration >= 0.0f
                && isFinite(p.mSteeringStopSpeed) && p.mSteeringStopSpeed >= 0.0f
                && isFinite(p.mSteeringTurnSlowdown) && p.mSteeringTurnSlowdown >= 0.0f && p.mSteeringTurnSlowdown <= 1.0f
                && isFinite(p.mSteeringStopTimeout) && p.mSteeringStopTimeout >= 0.0f
                && isFinite(p.mStandingHandoverDuration) && p.mStandingHandoverDuration >= 0.0f
                && isFinite(p.mHitStunMinimumImpulse) && p.mHitStunMinimumImpulse >= 0.0f
                && isFinite(p.mHitStunDuration) && p.mHitStunDuration >= 0.0f
                && isFinite(p.mHitStunReferenceImpulse) && p.mHitStunReferenceImpulse > 0.0f
                && isFinite(p.mHitStunStaggerImpulse) && p.mHitStunStaggerImpulse >= p.mHitStunMinimumImpulse
                && isFinite(p.mHitStunFallImpulse) && p.mHitStunFallImpulse >= p.mHitStunStaggerImpulse;
        }
    }

    void LocomotionSteering::stepFacing(
        JPH::Vec3Arg requestedFacing, float duration, const LocomotionSteeringProfile& profile)
    {
        if (!isFinite(requestedFacing) || !isFinite(duration) || duration <= 0.0f || !validProfile(profile))
            return;
        const JPH::Vec3 request = horizontal(requestedFacing);
        if (request.IsNearZero())
            return;
        const JPH::Vec3 target = request.Normalized();
        if (mFacing.IsNearZero() || profile.mSteeringTurnRate <= 0.0f)
        {
            mFacing = target;
            return;
        }
        const float cosine = std::clamp(mFacing.Dot(target), -1.0f, 1.0f);
        const float angle = std::acos(cosine);
        const float maximum = profile.mSteeringTurnRate * duration;
        if (angle <= maximum || angle <= 1e-4f)
        {
            mFacing = target;
            return;
        }
        const float cross = mFacing.GetX() * target.GetY() - mFacing.GetY() * target.GetX();
        const float rotation = (cross >= 0.0f ? 1.0f : -1.0f) * maximum;
        const float c = std::cos(rotation);
        const float s = std::sin(rotation);
        mFacing = JPH::Vec3(
            mFacing.GetX() * c - mFacing.GetY() * s, mFacing.GetX() * s + mFacing.GetY() * c, 0.0f)
                      .Normalized();
    }

    JPH::Vec3 LocomotionSteering::step(JPH::Vec3Arg rawRequest, float duration,
        const LocomotionSteeringProfile& profile, bool standingReady, bool standingReadyIgnoringSpeed,
        bool directTravel, std::optional<JPH::Vec3> measuredVelocity)
    {
        if (!isFinite(rawRequest) || !isFinite(duration) || duration <= 0.0f || !validProfile(profile))
            return mCommand;
        const JPH::Vec3 request = horizontal(rawRequest);
        const float requestedSpeed = request.Length();
        float commandSpeed = mCommand.Length();
        const float creep = profile.mSteeringStopSpeed + 1.0f;
        if (request.IsNearZero())
        {
            if (commandSpeed <= 1e-3f || profile.mSteeringStopDeceleration <= 0.0f)
            {
                mCommand = JPH::Vec3::sZero();
                mStopping = false;
                mStoppingTime = 0.0f;
                return mCommand;
            }
            if (!mStopping && measuredVelocity && isFinite(*measuredVelocity))
            {
                const float forwardSpeed = horizontal(*measuredVelocity).Dot(mCommand / commandSpeed);
                const float stoppingSpeed = std::min(commandSpeed, std::max(creep, forwardSpeed));
                mCommand *= stoppingSpeed / commandSpeed;
                commandSpeed = stoppingSpeed;
            }
            mStopping = true;
            mStoppingTime += duration;
            const bool timedOut = profile.mSteeringStopTimeout > 0.0f && mStoppingTime >= profile.mSteeringStopTimeout;
            if (commandSpeed <= creep + 1e-3f)
            {
                if (standingReady || (timedOut && standingReadyIgnoringSpeed))
                {
                    mCommand = JPH::Vec3::sZero();
                    mStopping = false;
                    mStoppingTime = 0.0f;
                }
                else
                    mCommand *= creep / commandSpeed;
            }
            else
                mCommand *= std::max(creep, commandSpeed - profile.mSteeringStopDeceleration * duration) / commandSpeed;
            return mCommand;
        }
        mStopping = false;
        mStoppingTime = 0.0f;
        if (commandSpeed <= profile.mSteeringStopSpeed)
        {
            float speed = requestedSpeed;
            if (profile.mSteeringSpeedChangeRate > 0.0f)
                speed = std::min(requestedSpeed,
                    std::max(profile.mSteeringStopSpeed, commandSpeed) + profile.mSteeringSpeedChangeRate * duration);
            JPH::Vec3 heading = request / requestedSpeed;
            if (profile.mSteeringTurnRate > 0.0f && !mLastHeading.IsNearZero())
                heading = mLastHeading;
            mCommand = heading * speed;
            mLastHeading = heading;
            return mCommand;
        }
        JPH::Vec3 heading = mCommand / commandSpeed;
        const JPH::Vec3 requestHeading = request / requestedSpeed;
        if (directTravel)
        {
            heading = requestHeading;
            static const auto snapBudget_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SNAP_BUDGET");
                if (!text)
                    return 0.0f;
                const float parsed = std::strtof(text, nullptr);
                return std::isfinite(parsed) && parsed > 0.0f ? parsed : 0.0f;
            });
            static const auto& snapBudget = snapBudget_tuned.get();
            if (snapBudget > 0.0f)
            {
                const JPH::Vec3 commandHeading = mCommand / commandSpeed;
                const float cosine = std::clamp(commandHeading.Dot(requestHeading), -1.0f, 1.0f);
                const float angle = std::acos(cosine);
                const float maximum = snapBudget / std::max(commandSpeed, 1.0f) * duration;
                if (angle > maximum && angle > 1e-4f)
                {
                    const float cross = commandHeading.GetX() * requestHeading.GetY()
                        - commandHeading.GetY() * requestHeading.GetX();
                    const float sign = cross >= 0.0f ? 1.0f : -1.0f;
                    const float rotation = sign * maximum;
                    const float c = std::cos(rotation);
                    const float s = std::sin(rotation);
                    heading = JPH::Vec3(commandHeading.GetX() * c - commandHeading.GetY() * s,
                        commandHeading.GetX() * s + commandHeading.GetY() * c, 0.0f);
                }
            }
        }
        else if (profile.mSteeringTurnRate > 0.0f)
        {
            const float cosine = std::clamp(heading.Dot(requestHeading), -1.0f, 1.0f);
            const float angle = std::acos(cosine);
            const float maximum = profile.mSteeringTurnRate * duration;
            if (angle > maximum && angle > 1e-4f)
            {
                const float cross = heading.GetX() * requestHeading.GetY() - heading.GetY() * requestHeading.GetX();
                const float sign = cross >= 0.0f ? 1.0f : -1.0f;
                const float rotation = sign * maximum;
                const float c = std::cos(rotation);
                const float s = std::sin(rotation);
                heading = JPH::Vec3(heading.GetX() * c - heading.GetY() * s,
                    heading.GetX() * s + heading.GetY() * c, 0.0f);
            }
            else
                heading = requestHeading;
        }
        else
            heading = requestHeading;
        float speed = requestedSpeed;
        if (profile.mSteeringTurnSlowdown > 0.0f)
        {
            const float remaining = std::acos(std::clamp(heading.Dot(requestHeading), -1.0f, 1.0f));
            const float fraction = std::min(1.0f, remaining / (0.5f * std::numbers::pi_v<float>));
            speed *= std::max(0.0f, 1.0f - profile.mSteeringTurnSlowdown * fraction);
        }
        if (profile.mSteeringSpeedChangeRate > 0.0f)
        {
            const float maximum = profile.mSteeringSpeedChangeRate * duration;
            speed = std::clamp(speed, commandSpeed - maximum, commandSpeed + maximum);
        }
        mCommand = heading * std::max(speed, creep);
        mLastHeading = heading;
        return mCommand;
    }

    void HitStunState::begin(float impulseMagnitude, const LocomotionSteeringProfile& profile)
    {
        if (!validProfile(profile) || profile.mHitStunDuration <= 0.0f || !std::isfinite(impulseMagnitude)
            || impulseMagnitude < profile.mHitStunMinimumImpulse)
            return;
        const float scale = std::clamp(impulseMagnitude / profile.mHitStunReferenceImpulse, 0.0f, 2.0f);
        mRemaining = std::max(mRemaining, profile.mHitStunDuration * scale);
    }

    void HitStunState::step(float duration)
    {
        if (!std::isfinite(duration) || duration <= 0.0f)
            return;
        mRemaining = std::max(0.0f, mRemaining - duration);
    }

    void StandingHandover::begin(const RagdollPose& measuredPose, float pelvisHeight,
        JPH::RVec3Arg centerOfMass, const LocomotionSteeringProfile& profile)
    {
        reset();
        if (!validProfile(profile) || profile.mStandingHandoverDuration <= 0.0f || !std::isfinite(pelvisHeight)
            || !isFinite(centerOfMass) || measuredPose.mBodyTransforms.empty())
            return;
        for (const Transform& transform : measuredPose.mBodyTransforms)
            if (!isFinite(transform.mTranslation) || !isFinite(transform.mRotation))
                return;
        mSourcePose = measuredPose;
        mSourcePelvisHeight = pelvisHeight;
        mSourceCenterOfMass = centerOfMass;
        mTime = 0.0f;
    }

    void StandingHandover::step(float duration, const LocomotionSteeringProfile& profile)
    {
        if (!active() || !std::isfinite(duration) || duration <= 0.0f)
            return;
        mTime += duration;
        if (mTime >= profile.mStandingHandoverDuration)
            reset();
    }

    float StandingHandover::factor(const LocomotionSteeringProfile& profile) const
    {
        if (!active() || profile.mStandingHandoverDuration <= 0.0f)
            return 1.0f;
        const float t = std::clamp(mTime / profile.mStandingHandoverDuration, 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    bool StandingHandover::blendPose(
        const RagdollPose& standing, const LocomotionSteeringProfile& profile, RagdollPose& out) const
    {
        if (!active())
            return false;
        return interpolateRagdollPoses(*mSourcePose, standing, factor(profile), out);
    }

    float StandingHandover::blendPelvisHeight(float standingTarget, const LocomotionSteeringProfile& profile) const
    {
        if (!active())
            return standingTarget;
        return mSourcePelvisHeight + (standingTarget - mSourcePelvisHeight) * factor(profile);
    }

    std::optional<SupportMotionReference> StandingHandover::supportReference(JPH::RVec3Arg supportCenter,
        JPH::Vec3Arg centerOfMassVelocity, const LocomotionSteeringProfile& profile) const
    {
        if (!active() || !isFinite(supportCenter) || !isFinite(centerOfMassVelocity))
            return std::nullopt;
        const float weight = factor(profile);
        SupportMotionReference reference;
        reference.mPosition = mSourceCenterOfMass + (supportCenter - mSourceCenterOfMass) * weight;
        reference.mPosition.SetZ(supportCenter.GetZ());
        reference.mVelocity = horizontal(centerOfMassVelocity) * (1.0f - weight);
        return reference;
    }
}
