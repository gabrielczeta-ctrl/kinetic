#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_STANCEFADE_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_STANCEFADE_HPP

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    // Smoothed speed and eased allowance for the armed fighting stance fades.
    // Prevents per-step gait speed swings and one-step stagger/hit-stun toggles
    // from snapping the stance clip and shoulder turn in and out.
    //
    // Pure: no Jolt or engine types.
    class StanceFade
    {
    public:
        static constexpr float sDefaultSeconds = 0.35f;
        static constexpr float sAllowanceDownSeconds = 0.15f;
        static constexpr float sAllowanceUpSeconds = 0.35f;

        void step(float horizontalSpeed, bool allowed, float dt, float seconds = sDefaultSeconds)
        {
            const float rawSpeed
                = std::isfinite(horizontalSpeed) ? std::max(0.0f, horizontalSpeed) : 0.0f;
            const float tau = std::isfinite(seconds) ? std::max(0.0f, seconds) : 0.0f;
            mSteady = tau > 0.0f;
            if (tau <= 0.0f || !mSeeded)
            {
                mSpeed = rawSpeed;
                mAllowance = allowed ? 1.0f : 0.0f;
                mSeeded = true;
                return;
            }
            const float stepDt = std::isfinite(dt) && dt > 0.0f ? dt : 0.0f;
            if (stepDt <= 0.0f)
                return;
            const float alpha = 1.0f - std::exp(-stepDt / tau);
            mSpeed += (rawSpeed - mSpeed) * alpha;
            if (allowed)
                mAllowance = std::min(1.0f, mAllowance + stepDt / sAllowanceUpSeconds);
            else
                mAllowance = std::max(0.0f, mAllowance - stepDt / sAllowanceDownSeconds);
        }

        float share(float from, float width) const
        {
            const float band = width > 0.0f
                ? std::clamp(1.0f - (mSpeed - from) / width, 0.0f, 1.0f)
                : (mSpeed <= from ? 1.0f : 0.0f);
            return band * smooth01(mAllowance);
        }

        // The shoulders' turn never had the hard on/off: at seconds 0 a stagger leaves
        // it as it was, so that 0 is exactly the old behaviour.
        float turnShare(float from, float width) const
        {
            return mSteady ? share(from, width)
                           : width > 0.0f ? std::clamp(1.0f - (mSpeed - from) / width, 0.0f, 1.0f)
                                          : (mSpeed <= from ? 1.0f : 0.0f);
        }

        float speed() const { return mSpeed; }
        float allowance() const { return mAllowance; }
        bool seeded() const { return mSeeded; }
        void reset() { *this = StanceFade{}; }

    private:
        static float smooth01(float x)
        {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        }

        float mSpeed = 0.0f;
        float mAllowance = 0.0f;
        bool mSeeded = false;
        bool mSteady = false;
    };
}

#endif
