#include <ragdollcore/footwork.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = 3.14159265f;
        float share(float value, float full)
        {
            return std::isfinite(value) ? std::clamp(value / full, 0.0f, 1.0f) : 0.0f;
        }
        JPH::Vec3 flat(JPH::Vec3Arg v)
        {
            return JPH::Vec3(v.GetX(), v.GetY(), 0.0f);
        }
        FootworkStep make(const FootworkInput& in, float right, float forward, float length, float time)
        {
            FootworkStep step;
            const JPH::Vec3 fwd = flat(in.mForward).NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 side(fwd.GetY(), -fwd.GetX(), 0.0f);
            const float size = std::hypot(right, forward);
            if (!(size > 1e-3f) || !(length > 1.0f))
                return step;
            right /= size;
            forward /= size;
            float stepRight = right * length;
            float stepForward = forward * length;
            // Never through the foe: clamp forward advance, keeping any lateral cut round them.
            if (in.mDistance >= 0.0f && stepForward > 0.0f)
                stepForward = std::min(stepForward, std::max(0.0f, in.mDistance - 50.0f));
            const float clampedLength = std::hypot(stepRight, stepForward);
            if (!(clampedLength > 4.0f))
                return step;
            const float finalRight = stepRight / clampedLength;
            const float finalForward = stepForward / clampedLength;
            step.mOn = true;
            step.mDirection = fwd * finalForward + side * finalRight;
            step.mLength = clampedLength;
            step.mTime = time;
            step.mTurn = sidestepTurn(finalRight, in.mQuality);
            return step;
        }
    }

    float footworkQuality(const FootworkStats& s)
    {
        const float craft = 0.45f * share(s.mSkill, 100.0f) + 0.25f * share(s.mAgility, 100.0f)
            + 0.15f * share(s.mSpeed, 100.0f) + 0.15f * share(s.mLevel - 1.0f, 29.0f);
        const float wind = 0.45f + 0.55f * share(s.mFatigue, 1.0f);
        const float load = 1.0f - 0.5f * share(s.mEncumbrance - 0.3f, 0.7f);
        return std::clamp(craft * wind * load, 0.0f, 1.0f);
    }

    float sidestepTurn(float right, float quality)
    {
        return -std::clamp(right, -1.0f, 1.0f) * (0.16f + 0.16f * std::clamp(quality, 0.0f, 1.0f));
    }

    FootworkStep attackStep(const FootworkInput& in)
    {
        const float q = std::clamp(in.mQuality, 0.0f, 1.0f);
        const float length = 18.0f + 24.0f * q;
        const float time = 0.34f - 0.08f * q;
        if (in.mPlayer)
        {
            const float right = std::clamp(in.mAskRight, -1.0f, 1.0f);
            const float forward = std::clamp(in.mAskForward, -1.0f, 1.0f);
            if (std::hypot(right, forward) < 0.25f)
                return {};
            return make(in, right, forward, forward < -0.5f ? 0.7f * length : length, time);
        }
        if (in.mDistance < 0.0f || in.mRoll >= 0.10f + 0.65f * q)
            return {};
        const float side = std::abs(in.mAskRight) > 0.2f ? std::copysign(1.0f, in.mAskRight)
            : in.mSideRoll < 0.5f                        ? -1.0f
                                                         : 1.0f;
        // Crowded: out and round; else round with the cut.
        const float forward = in.mDistance < 58.0f ? -0.6f : in.mDistance > 85.0f ? 0.35f : 0.0f;
        return make(in, side, forward, length, time);
    }

    FootworkStep parryStep(const FootworkInput& in)
    {
        const float q = std::clamp(in.mQuality, 0.0f, 1.0f);
        const float length = 14.0f + 18.0f * q;
        const float time = 0.32f - 0.08f * q;
        if (in.mPlayer && std::hypot(in.mAskRight, in.mAskForward) >= 0.25f)
            return make(in, in.mAskRight, in.mAskForward, length, time);
        if (!in.mPlayer && in.mRoll >= 0.10f + 0.70f * q)
            return {};
        const float side = std::abs(in.mAskRight) > 0.2f ? std::copysign(1.0f, in.mAskRight)
            : in.mSideRoll < 0.5f                        ? -1.0f
                                                         : 1.0f;
        // The better the feet, the more round and the less back.
        return make(in, side * (0.35f + 0.65f * q), -0.8f + 0.5f * q, in.mPlayer ? 0.7f * length : length, time);
    }

    JPH::Vec3 footworkVelocity(const FootworkStep& step, float elapsed)
    {
        if (!step.mOn || !(step.mTime > 0.0f) || !(elapsed >= 0.0f) || elapsed >= step.mTime)
            return JPH::Vec3::sZero();
        // A half sine: its area is 2/pi of the box.
        return step.mDirection * (step.mLength / step.mTime * 0.5f * sPi * std::sin(sPi * elapsed / step.mTime));
    }

    JPH::Vec3 footworkEffectiveVelocity(const FootworkStep& step, float elapsed, JPH::Vec3Arg baseVelocity)
    {
        const JPH::Vec3 raw = footworkVelocity(step, elapsed);
        const float rawSpeed = raw.Length();
        if (!(rawSpeed > 1e-3f))
            return JPH::Vec3::sZero();
        const float baseAlong = std::max(0.0f, flat(baseVelocity).Dot(step.mDirection));
        const float ceiling = std::max(195.0f, baseAlong + 55.0f);
        const float headroom = std::max(0.0f, ceiling - baseAlong);
        return step.mDirection * std::min(rawSpeed, headroom);
    }

    JPH::Vec3 pivotLanding(
        JPH::Vec3Arg follow, JPH::Vec3Arg lead, JPH::Vec3Arg from, JPH::Vec3Arg to, JPH::Vec3Arg foe)
    {
        const JPH::Vec3 before = flat(foe - from), after = flat(foe - to);
        if (before.Length() < 20.0f || after.Length() < 20.0f)
            return follow;
        const float angle = std::clamp(std::atan2(before.GetX() * after.GetY() - before.GetY() * after.GetX(),
                                           before.GetX() * after.GetX() + before.GetY() * after.GetY()),
            -0.7f, 0.7f);
        const float c = std::cos(angle), s = std::sin(angle);
        const JPH::Vec3 arm = follow - lead;
        return lead + JPH::Vec3(c * arm.GetX() - s * arm.GetY(), s * arm.GetX() + c * arm.GetY(), arm.GetZ());
    }
}
