#include <ragdollcore/targetlock.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace RagdollCore
{
    namespace
    {
        constexpr float kPi = 3.14159265358979323846f;
        constexpr float kTwoPi = 2.0f * kPi;
        constexpr float kDegToRad = kPi / 180.0f;
        constexpr float kMaxOrbitHalfArcRad = 40.0f * kDegToRad;

        TargetVec3 sub(const TargetVec3& a, const TargetVec3& b) noexcept
        {
            return { a.mX - b.mX, a.mY - b.mY, a.mZ - b.mZ };
        }

        float dot(const TargetVec3& a, const TargetVec3& b) noexcept
        {
            return a.mX * b.mX + a.mY * b.mY + a.mZ * b.mZ;
        }

        float length(const TargetVec3& v) noexcept
        {
            return std::sqrt(v.mX * v.mX + v.mY * v.mY + v.mZ * v.mZ);
        }

        TargetVec3 viewForward(const TargetLockView& view) noexcept
        {
            const float cosP = std::cos(view.mPitch);
            return { std::sin(view.mYaw) * cosP, std::cos(view.mYaw) * cosP, -std::sin(view.mPitch) };
        }

        float deadbandError(float error, float deadZone) noexcept
        {
            if (std::abs(error) <= deadZone)
                return 0.0f;
            return error > 0.0f ? (error - deadZone) : (error + deadZone);
        }

        // Exact analytical critically damped spring step with strict non-overshoot velocity guard
        // and maximum angular rate cap. Moves error toward 0 without snapping or ringing.
        float stepCriticallyDamped(
            float rawError, float& rate, float dt, float omega, float maxRate, float deadZone) noexcept
        {
            const float effError = deadbandError(rawError, deadZone);
            if (effError == 0.0f)
            {
                if (std::abs(rate) < 1e-4f)
                {
                    rate = 0.0f;
                    return 0.0f;
                }
                const float decay = std::exp(-2.0f * omega * dt);
                const float nextRate = rate * decay;
                float step = 0.5f * (rate + nextRate) * dt;
                // Never cross past rawError = 0 while coasting to a stop inside the dead zone.
                if (rawError > 0.0f && step > rawError)
                {
                    step = rawError;
                    rate = 0.0f;
                }
                else if (rawError < 0.0f && step < rawError)
                {
                    step = rawError;
                    rate = 0.0f;
                }
                else if (rawError == 0.0f)
                {
                    step = 0.0f;
                    rate = 0.0f;
                }
                else
                {
                    rate = nextRate;
                }
                const float maxStep = maxRate * dt;
                if (std::abs(step) > maxStep)
                {
                    step = std::copysign(maxStep, step);
                    rate = step / dt;
                }
                return step;
            }

            // Spring coordinate x = -effError (approaching 0 from x0).
            const float x0 = -effError;
            float v0 = rate;
            // For x(t) = (x0 + (v0 + omega*x0)*t)*exp(-omega*t), non-overshoot holds iff
            // sign(v0 + omega*x0) == sign(x0) (or zero), i.e., closing speed <= omega * |effError|.
            if (x0 < 0.0f && v0 > -omega * x0)
                v0 = -omega * x0;
            else if (x0 > 0.0f && v0 < -omega * x0)
                v0 = -omega * x0;

            const float decay = std::exp(-omega * dt);
            const float c = v0 + omega * x0;
            const float xNext = (x0 + c * dt) * decay;
            float vNext = (v0 - omega * c * dt) * decay;
            float step = xNext - x0;

            const float maxStep = maxRate * dt;
            if (std::abs(step) > maxStep)
            {
                step = std::copysign(maxStep, step);
                vNext = step / dt;
            }
            if ((effError > 0.0f && step > effError) || (effError < 0.0f && step < effError))
            {
                step = effError;
                vNext = 0.0f;
            }

            rate = vNext;
            return step;
        }
    }

    std::string_view targetLockReleaseReasonName(TargetLockReleaseReason reason) noexcept
    {
        switch (reason)
        {
            case TargetLockReleaseReason::None:
                return "none";
            case TargetLockReleaseReason::Toggled:
                return "toggled";
            case TargetLockReleaseReason::SwitchDisabled:
                return "switch_disabled";
            case TargetLockReleaseReason::TargetMissing:
                return "missing";
            case TargetLockReleaseReason::TargetDied:
                return "target_died";
            case TargetLockReleaseReason::TargetDownForGood:
                return "target_down_for_good";
            case TargetLockReleaseReason::OutOfSight:
                return "out_of_sight";
            case TargetLockReleaseReason::TooFar:
                return "too_far";
            case TargetLockReleaseReason::MenuOpen:
                return "menu_open";
            case TargetLockReleaseReason::CastAtOther:
                return "cast_at_other";
            case TargetLockReleaseReason::Swimming:
                return "swimming";
            case TargetLockReleaseReason::Falling:
                return "falling";
            case TargetLockReleaseReason::KnockedDown:
                return "knocked_down";
            case TargetLockReleaseReason::CellChanged:
                return "cell_changed";
            case TargetLockReleaseReason::Loaded:
                return "loaded";
        }
        return "none";
    }

    bool targetLockEnabled()
    {
        static const auto onTuned = tuned<bool>([] { return tuningBool("OPENMW_RAGDOLL_K2_TARGET_LOCK", true); });
        return onTuned.get();
    }

    TargetLockTuning targetLockTuningFor(float strength) noexcept
    {
        const float s = std::clamp(strength, 0.5f, 3.0f);
        TargetLockTuning t;
        t.mStrength = s;
        t.mYawOmega *= s;
        t.mPitchOmega *= s;
        t.mMaxYawRateRad *= s;
        t.mMaxPitchRateRad *= s;
        t.mMaxLookAwayYawRad /= s;
        t.mMaxLookAwayPitchRad /= s;
        t.mLookAwayEaseTau /= s;
        return t;
    }

    const TargetLockTuning& targetLockTuning()
    {
        static const auto value_tuned = tuned<TargetLockTuning>(
            [] { return targetLockTuningFor(tuningNonNegativeFloat("OPENMW_RAGDOLL_TARGET_LOCK_STRENGTH", 1.5f)); });
        return value_tuned.get();
    }

    float wrapTargetAngle(float radians) noexcept
    {
        if (!std::isfinite(radians))
            return 0.0f;
        float wrapped = std::fmod(radians + kPi, kTwoPi);
        if (wrapped < 0.0f)
            wrapped += kTwoPi;
        return wrapped - kPi;
    }

    std::optional<std::size_t> chooseTargetLockCandidate(
        const TargetLockView& view, std::span<const TargetLockCandidate> candidates) noexcept
    {
        const TargetVec3 fwd = viewForward(view);
        std::optional<std::size_t> bestIndex;
        bool bestHostile = false;
        float bestAngle = std::numeric_limits<float>::infinity();
        float bestDist = std::numeric_limits<float>::infinity();
        std::uint64_t bestId = std::numeric_limits<std::uint64_t>::max();

        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            const TargetLockCandidate& c = candidates[i];
            if (!c.mAlive || c.mDownForGood || !c.mInSight)
                continue;
            const TargetVec3 delta = sub(c.mChestPosition, view.mEyePosition);
            const float dist = length(delta);
            if (!(dist > 1e-3f) || dist > sTargetLockAcquireDistance)
                continue;
            const TargetVec3 dir{ delta.mX / dist, delta.mY / dist, delta.mZ / dist };
            const float cosAngle = std::clamp(dot(fwd, dir), -1.0f, 1.0f);
            const float angle = std::acos(cosAngle);
            if (angle > sTargetLockMaxAcquireAngleRad)
                continue;

            bool better = false;
            if (!bestIndex)
            {
                better = true;
            }
            else if (c.mHostileOrFighting != bestHostile)
            {
                better = c.mHostileOrFighting;
            }
            else if (std::abs(angle - bestAngle) > 1e-4f)
            {
                better = angle < bestAngle;
            }
            else if (std::abs(dist - bestDist) > 1e-3f)
            {
                better = dist < bestDist;
            }
            else
            {
                better = c.mId < bestId;
            }

            if (better)
            {
                bestIndex = i;
                bestHostile = c.mHostileOrFighting;
                bestAngle = angle;
                bestDist = dist;
                bestId = c.mId;
            }
        }
        return bestIndex;
    }

    std::optional<std::size_t> chooseDeathRetargetCandidate(
        std::uint64_t deadId, const TargetVec3& eyePosition, std::span<const TargetLockCandidate> candidates) noexcept
    {
        std::optional<std::size_t> bestIndex;
        float bestDist = std::numeric_limits<float>::infinity();
        std::uint64_t bestId = std::numeric_limits<std::uint64_t>::max();

        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            const TargetLockCandidate& c = candidates[i];
            if (c.mId == deadId || !c.mAlive || c.mDownForGood || !c.mFightingPlayer || !c.mInSight)
                continue;
            const float dist = length(sub(c.mChestPosition, eyePosition));
            if (!(dist > 1e-3f) || dist > sTargetLockDeathRetargetDistance)
                continue;

            if (!bestIndex || dist < bestDist - 1e-3f || (std::abs(dist - bestDist) <= 1e-3f && c.mId < bestId))
            {
                bestIndex = i;
                bestDist = dist;
                bestId = c.mId;
            }
        }
        return bestIndex;
    }

    std::optional<std::size_t> chooseFlickTargetCandidate(std::uint64_t currentId, const TargetVec3& currentTargetPos,
        const TargetLockView& view, int side, std::span<const TargetLockCandidate> candidates) noexcept
    {
        if (side == 0)
            return std::nullopt;
        const float dirSign = side > 0 ? 1.0f : -1.0f;
        const TargetVec3 toCurrent = sub(currentTargetPos, view.mEyePosition);
        const float baseYaw = (toCurrent.mX * toCurrent.mX + toCurrent.mY * toCurrent.mY) > 1e-4f
            ? std::atan2(toCurrent.mX, toCurrent.mY)
            : view.mYaw;

        std::optional<std::size_t> bestIndex;
        bool bestHostile = false;
        float bestSideAngle = std::numeric_limits<float>::infinity();
        float bestDist = std::numeric_limits<float>::infinity();
        std::uint64_t bestId = std::numeric_limits<std::uint64_t>::max();

        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            const TargetLockCandidate& c = candidates[i];
            if (c.mId == currentId || !c.mAlive || c.mDownForGood || !c.mInSight)
                continue;
            const TargetVec3 delta = sub(c.mChestPosition, view.mEyePosition);
            const float dist = length(delta);
            if (!(dist > 1e-3f) || dist > sTargetLockAcquireDistance)
                continue;

            const float candYaw = std::atan2(delta.mX, delta.mY);
            const float relYaw = wrapTargetAngle(candYaw - baseYaw);
            const float sideAngle = dirSign * relYaw;
            if (sideAngle <= 0.02f || sideAngle > sTargetLockFlickMaxAngleRad)
                continue;

            bool better = false;
            if (!bestIndex)
            {
                better = true;
            }
            else if (c.mHostileOrFighting != bestHostile)
            {
                better = c.mHostileOrFighting;
            }
            else if (std::abs(sideAngle - bestSideAngle) > 1e-4f)
            {
                better = sideAngle < bestSideAngle;
            }
            else if (std::abs(dist - bestDist) > 1e-3f)
            {
                better = dist < bestDist;
            }
            else
            {
                better = c.mId < bestId;
            }

            if (better)
            {
                bestIndex = i;
                bestHostile = c.mHostileOrFighting;
                bestSideAngle = sideAngle;
                bestDist = dist;
                bestId = c.mId;
            }
        }
        return bestIndex;
    }

    TargetVec3 orbitStepDirection(
        const TargetVec3& actorPos, const TargetVec3& targetPos, const TargetVec3& stepDir, float stepLength) noexcept
    {
        const float dirLen = std::hypot(stepDir.mX, stepDir.mY);
        if (!(dirLen > 1e-4f) || !(stepLength > 1e-3f))
            return stepDir;
        const float dx = stepDir.mX / dirLen;
        const float dy = stepDir.mY / dirLen;

        const float rx = targetPos.mX - actorPos.mX;
        const float ry = targetPos.mY - actorPos.mY;
        const float radius = std::hypot(rx, ry);
        if (radius <= 25.0f)
            return { dx, dy, 0.0f };

        // Unit radial vector toward target (u) and right-hand tangent (t = (uy, -ux)).
        const float ux = rx / radius;
        const float uy = ry / radius;
        const float tx = uy;
        const float ty = -ux;

        const float sideComp = dx * tx + dy * ty;
        const float fwdComp = dx * ux + dy * uy;
        const float sideAbs = std::abs(sideComp);
        if (sideAbs <= 1e-4f)
            return { dx, dy, 0.0f };

        // Exact chord half-arc: sin(alpha) = L / (2 * R), capped safely at close range so the step
        // curves onto the target's flank without driving directly into their torso.
        const float closeScale = std::clamp((radius - 25.0f) / 25.0f, 0.0f, 1.0f);
        const float maxSin = std::sin(kMaxOrbitHalfArcRad);
        const float halfArc = std::asin(std::clamp(stepLength / (2.0f * radius), 0.0f, maxSin)) * closeScale;
        const float signedArc = (sideComp >= 0.0f ? 1.0f : -1.0f) * halfArc * sideAbs;

        const float c = std::cos(signedArc);
        const float s = std::sin(signedArc);
        const float newSide = sideComp * c - fwdComp * s;
        const float newFwd = sideComp * s + fwdComp * c;
        const float outX = newSide * tx + newFwd * ux;
        const float outY = newSide * ty + newFwd * uy;
        const float outLen = std::hypot(outX, outY);
        if (!(outLen > 1e-4f))
            return { dx, dy, 0.0f };
        return { outX / outLen, outY / outLen, 0.0f };
    }

    void TargetLockController::lock(std::uint64_t targetId, const TargetVec3& targetChest, bool preserveRates) noexcept
    {
        mLocked = true;
        mTargetId = targetId;
        mSmoothedTarget = targetChest;
        mOutOfSightSeconds = 0.0f;
        mKnockedDownSeconds = 0.0f;
        mLookAwayYaw = 0.0f;
        mLookAwayPitch = 0.0f;
        mLookAwayHold = 0.0f;
        mFlickAccumYaw = 0.0f;
        mFlickAccumPitch = 0.0f;
        if (!preserveRates)
        {
            mYawRate = 0.0f;
            mPitchRate = 0.0f;
            mOrbitRate = 0.0f;
            mLastEye.reset();
        }
        mLastReleaseReason = TargetLockReleaseReason::None;
    }

    void TargetLockController::release(TargetLockReleaseReason reason) noexcept
    {
        mLocked = false;
        mTargetId = 0;
        mDistance = 0.0f;
        mYawRate = 0.0f;
        mPitchRate = 0.0f;
        mOrbitRate = 0.0f;
        mLastEye.reset();
        mLookAwayYaw = 0.0f;
        mLookAwayPitch = 0.0f;
        mLookAwayHold = 0.0f;
        mOutOfSightSeconds = 0.0f;
        mKnockedDownSeconds = 0.0f;
        mFlickAccumYaw = 0.0f;
        mFlickAccumPitch = 0.0f;
        mFlickCooldown = 0.0f;
        mLastReleaseReason = reason;
    }

    TargetLockStepOutput TargetLockController::step(const TargetLockStepInput& input) noexcept
    {
        TargetLockStepOutput out;
        if (!mLocked)
            return out;

        const auto drop = [&](TargetLockReleaseReason reason, bool deathRetarget = false) {
            release(reason);
            out.mLocked = false;
            out.mReleased = true;
            out.mReleaseReason = reason;
            out.mWantDeathRetarget = deathRetarget;
            return out;
        };

        if (!input.mEnabled)
            return drop(TargetLockReleaseReason::SwitchDisabled);
        if (input.mLoaded)
            return drop(TargetLockReleaseReason::Loaded);
        if (input.mCellChanged)
            return drop(TargetLockReleaseReason::CellChanged);
        if (input.mMenuOpen)
            return drop(TargetLockReleaseReason::MenuOpen);
        if (input.mPlayerCastAtOther)
            return drop(TargetLockReleaseReason::CastAtOther);
        if (input.mPlayerSwimming)
            return drop(TargetLockReleaseReason::Swimming);
        if (input.mPlayerFalling)
            return drop(TargetLockReleaseReason::Falling);
        if (!input.mTargetExists)
            return drop(TargetLockReleaseReason::TargetMissing);
        if (input.mTargetDead)
            return drop(TargetLockReleaseReason::TargetDied, true);
        if (input.mTargetDownForGood)
            return drop(TargetLockReleaseReason::TargetDownForGood);

        const float dt = std::isfinite(input.mDt) ? std::max(0.0f, input.mDt) : 0.0f;
        const TargetVec3 rawDelta = sub(input.mTargetChestPosition, input.mView.mEyePosition);
        const float rawDist = length(rawDelta);
        mDistance = rawDist;
        if (rawDist > sTargetLockReleaseDistance)
            return drop(TargetLockReleaseReason::TooFar);

        if (input.mTargetInSight)
            mOutOfSightSeconds = 0.0f;
        else
        {
            mOutOfSightSeconds += dt;
            if (mOutOfSightSeconds >= sTargetLockOutOfSightSeconds)
                return drop(TargetLockReleaseReason::OutOfSight);
        }

        if (input.mPlayerKnockedDown)
        {
            mKnockedDownSeconds += dt;
            if (mKnockedDownSeconds > sTargetLockKnockdownSeconds)
                return drop(TargetLockReleaseReason::KnockedDown);
        }
        else
        {
            mKnockedDownSeconds = 0.0f;
        }

        out.mLocked = true;
        out.mDistance = rawDist;
        if (!(dt > 0.0f))
        {
            out.mSmoothedTarget = mSmoothedTarget;
            return out;
        }

        // Smooth the followed chest point so stagger shivers do not shake the view.
        const float pointAlpha = 1.0f - std::exp(-dt / sTargetLockPointSmoothTau);
        mSmoothedTarget.mX += (input.mTargetChestPosition.mX - mSmoothedTarget.mX) * pointAlpha;
        mSmoothedTarget.mY += (input.mTargetChestPosition.mY - mSmoothedTarget.mY) * pointAlpha;
        mSmoothedTarget.mZ += (input.mTargetChestPosition.mZ - mSmoothedTarget.mZ) * pointAlpha;
        out.mSmoothedTarget = mSmoothedTarget;

        // Flick detector on free horizontal look input.
        mFlickCooldown = std::max(0.0f, mFlickCooldown - dt);
        const float flickDecay = std::exp(-dt / sTargetLockFlickWindowTau);
        mFlickAccumYaw = mFlickAccumYaw * flickDecay + input.mFreeLookDeltaYaw;
        mFlickAccumPitch = mFlickAccumPitch * flickDecay + input.mFreeLookDeltaPitch;
        if (mFlickCooldown <= 0.0f && std::abs(mFlickAccumYaw) >= sTargetLockFlickThresholdRad
            && std::abs(mFlickAccumYaw) > 1.8f * std::abs(mFlickAccumPitch))
        {
            out.mFlickDirection = mFlickAccumYaw > 0.0f ? 1 : -1;
            mFlickAccumYaw = 0.0f;
            mFlickAccumPitch = 0.0f;
            mFlickCooldown = sTargetLockFlickCooldownSeconds;
        }

        // Free mouse look-away (bounded to ~25 deg yaw, ~20 deg pitch over the lock's strength) with smooth ease-back.
        const TargetLockTuning& tuning = targetLockTuning();
        const float prevLookAwayYaw = mLookAwayYaw;
        const float prevLookAwayPitch = mLookAwayPitch;
        const bool userMovedLook
            = std::abs(input.mFreeLookDeltaYaw) > 1e-6f || std::abs(input.mFreeLookDeltaPitch) > 1e-6f;
        if (userMovedLook)
        {
            mLookAwayYaw = std::clamp(
                mLookAwayYaw + input.mFreeLookDeltaYaw, -tuning.mMaxLookAwayYawRad, tuning.mMaxLookAwayYawRad);
            mLookAwayPitch = std::clamp(mLookAwayPitch + input.mFreeLookDeltaPitch, -tuning.mMaxLookAwayPitchRad,
                tuning.mMaxLookAwayPitchRad);
            mLookAwayHold = sTargetLockLookAwayHoldSeconds;
        }
        else if (mLookAwayHold > 0.0f)
        {
            mLookAwayHold = std::max(0.0f, mLookAwayHold - dt);
        }
        else
        {
            const float ease = std::exp(-dt / tuning.mLookAwayEaseTau);
            mLookAwayYaw *= ease;
            mLookAwayPitch *= ease;
            if (std::abs(mLookAwayYaw) < 1e-4f)
                mLookAwayYaw = 0.0f;
            if (std::abs(mLookAwayPitch) < 1e-4f)
                mLookAwayPitch = 0.0f;
        }
        const float lookDeltaYaw = mLookAwayYaw - prevLookAwayYaw;
        const float lookDeltaPitch = mLookAwayPitch - prevLookAwayPitch;

        // While the player is briefly knocked down (< 1 s), pause view turning until upright or released.
        if (input.mPlayerKnockedDown)
        {
            mYawRate = 0.0f;
            mPitchRate = 0.0f;
            mOrbitRate = 0.0f;
            mLastEye.reset();
            return out;
        }

        const TargetVec3 smoothDelta = sub(mSmoothedTarget, input.mView.mEyePosition);
        const float horiz = std::hypot(smoothDelta.mX, smoothDelta.mY);
        const float targetYaw = horiz > 1e-3f ? std::atan2(smoothDelta.mX, smoothDelta.mY) : input.mView.mYaw;
        const float targetPitch = std::clamp(-std::atan2(smoothDelta.mZ, std::max(horiz, 40.0f)),
            -sTargetLockMaxPitchUpRad, sTargetLockMaxPitchDownRad);

        // Track base view (view without active look-away) toward smoothed chest using critically damped springs.
        const float baseYaw = wrapTargetAngle(input.mView.mYaw - prevLookAwayYaw);
        const float basePitch = input.mView.mPitch - prevLookAwayPitch;
        const float yawError = wrapTargetAngle(targetYaw - baseYaw);
        const float pitchError = targetPitch - basePitch;

        const float springDeltaYaw = stepCriticallyDamped(
            yawError, mYawRate, dt, tuning.mYawOmega, tuning.mMaxYawRateRad, sTargetLockDeadZoneRad);
        const float springDeltaPitch = stepCriticallyDamped(
            pitchError, mPitchRate, dt, tuning.mPitchOmega, tuning.mMaxPitchRateRad, sTargetLockDeadZoneRad);

        const TargetVec3 eye = input.mView.mEyePosition;
        float orbit = 0.0f;
        if (mLastEye && horiz > 40.0f && std::hypot(eye.mX - mLastEye->mX, eye.mY - mLastEye->mY) < 60.0f)
            orbit = wrapTargetAngle(
                        targetYaw - std::atan2(mSmoothedTarget.mX - mLastEye->mX, mSmoothedTarget.mY - mLastEye->mY))
                / dt;
        mLastEye = eye;
        mOrbitRate += (orbit - mOrbitRate) * (1.0f - std::exp(-dt / sTargetLockOrbitTau));
        // Nothing below half the dead rate, all of it from one and a half.
        const float share
            = std::clamp(std::abs(mOrbitRate) / sTargetLockOrbitDeadRateRad - 0.5f, 0.0f, 1.0f);
        const float orbitTurn
            = share * std::clamp(mOrbitRate, -tuning.mMaxYawRateRad, tuning.mMaxYawRateRad) * dt;

        out.mDeltaYaw = springDeltaYaw + orbitTurn + lookDeltaYaw;
        out.mDeltaPitch = springDeltaPitch + lookDeltaPitch;
        return out;
    }

    TargetLockSnapshot TargetLockController::snapshot(bool enabled) const noexcept
    {
        TargetLockSnapshot s;
        s.mLocked = mLocked;
        s.mEnabled = enabled;
        s.mTargetId = mTargetId;
        s.mDistance = mDistance;
        s.mOutOfSightSeconds = mOutOfSightSeconds;
        s.mLookAwayYaw = mLookAwayYaw;
        s.mLookAwayPitch = mLookAwayPitch;
        s.mLastReleaseReason = mLastReleaseReason;
        return s;
    }
}
