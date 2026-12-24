#include <ragdollcore/swingstats.hpp>

#include <algorithm>

namespace RagdollCore
{
    float attackTerm(float skill, float agility, float luck, float fatigueTerm, float fortifyAttack,
        float blind) noexcept
    {
        float term = skill + agility / 5.0f + luck / 10.0f;
        term *= fatigueTerm;
        return term + fortifyAttack - blind;
    }

    float fatigueRatio(float current, float base) noexcept
    {
        return base > 0.0f ? std::clamp(current / base, 0.0f, 1.0f) : 1.0f;
    }

    float tiredSwingScale(float fatigue, float floor) noexcept
    {
        const float f = std::clamp(fatigue, 0.0f, 1.0f);
        return f >= 0.5f ? 1.0f : floor + (1.0f - floor) * (f / 0.5f);
    }

    float weaponSkillCadenceScale(float skill) noexcept
    {
        const float s = std::clamp(skill, 0.0f, 100.0f);
        if (s <= 15.0f)
            return 0.46f + 0.04f * (s / 15.0f);
        if (s <= 30.0f)
            return 0.50f + 0.18f * ((s - 15.0f) / 15.0f);
        return 0.68f + 0.32f * ((s - 30.0f) / 70.0f);
    }

    float fatigueCadenceScale(float fatigue) noexcept
    {
        const float f = std::clamp(fatigue, 0.0f, 1.0f);
        if (f >= 0.45f)
            return 1.0f;
        const float u = f / 0.45f;
        const float smooth = u * u * (3.0f - 2.0f * u);
        return 0.62f + 0.38f * smooth;
    }

    float fatigueStrainMultiplier(float fatigue) noexcept
    {
        const float f = std::clamp(fatigue, 0.0f, 1.0f);
        if (f >= 0.40f)
            return 1.0f;
        return 1.0f + 0.75f * ((0.40f - f) / 0.40f);
    }

    float fatigueDodgeScale(float fatigue) noexcept
    {
        const float f = std::clamp(fatigue, 0.0f, 1.0f);
        if (f >= 0.30f)
            return 1.0f;
        return 0.55f + 0.45f * (f / 0.30f);
    }

    float strengthFactor(float strength) noexcept
    {
        return std::clamp(strength / 50.0f, 0.6f, 1.5f);
    }

    float shoveStrengthFactor(float strength) noexcept
    {
        return std::clamp(strength / 50.0f, 0.6f, 1.4f);
    }

    float clashGuardFreshness(float fatigue) noexcept
    {
        return 0.5f + 0.5f * fatigue;
    }

    float shieldFirmnessScale(float fatigue, float strength) noexcept
    {
        return (0.4f + 0.6f * fatigue) * strengthFactor(strength);
    }

    float controlInRange(float control) noexcept
    {
        return std::clamp(control, 0.2f, 1.0f);
    }

    float controlMissing(float control) noexcept
    {
        return 1.0f - controlInRange(control);
    }

    float knockSkillLoss(float control) noexcept
    {
        return std::clamp((1.0f - control) / 0.8f, 0.0f, 1.0f);
    }

    float controlRank(float control) noexcept
    {
        return std::clamp((control - 0.2f) / 0.8f, 0.0f, 1.0f);
    }

    float dragAccelerationScale(float control) noexcept
    {
        return 0.6f + 0.4f * controlInRange(control);
    }

    float dragTopSpeedScale(float control) noexcept
    {
        return 0.7f + 0.3f * controlInRange(control);
    }
}
