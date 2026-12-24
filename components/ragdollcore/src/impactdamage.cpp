#include <ragdollcore/impactdamage.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        bool validImpact(float relativeNormalSpeed, float effectiveMass,
            const PhysicalImpactDamageProfile& profile) noexcept
        {
            return std::isfinite(relativeNormalSpeed) && std::isfinite(effectiveMass)
                && std::isfinite(profile.mMinimumNormalSpeed) && std::isfinite(profile.mFullDamageMomentum)
                && relativeNormalSpeed >= profile.mMinimumNormalSpeed && effectiveMass > 0.0f
                && profile.mMinimumNormalSpeed >= 0.0f && profile.mFullDamageMomentum > 0.0f;
        }
    }

    float physicalImpactDamageFraction(float relativeNormalSpeed, float effectiveMass,
        const PhysicalImpactDamageProfile& profile) noexcept
    {
        if (!validImpact(relativeNormalSpeed, effectiveMass, profile))
            return 0.0f;
        return std::clamp(effectiveMass * relativeNormalSpeed / profile.mFullDamageMomentum, 0.0f, 1.0f);
    }

    float physicalImpactWeaponDamage(float minimumDamage, float maximumDamage,
        float relativeNormalSpeed, float effectiveMass, const PhysicalImpactDamageProfile& profile) noexcept
    {
        if (!std::isfinite(minimumDamage) || !std::isfinite(maximumDamage)
            || !validImpact(relativeNormalSpeed, effectiveMass, profile))
            return 0.0f;
        const float low = std::max(0.0f, std::min(minimumDamage, maximumDamage));
        const float high = std::max(low, std::max(minimumDamage, maximumDamage));
        return low + (high - low) * physicalImpactDamageFraction(relativeNormalSpeed, effectiveMass, profile);
    }

    float physicalContactWorkDamage(float minimumDamage, float maximumDamage, float workFraction) noexcept
    {
        if (!std::isfinite(minimumDamage) || !std::isfinite(maximumDamage) || !std::isfinite(workFraction)
            || workFraction <= 0.0f)
            return 0.0f;
        return std::max(0.0f, std::max(minimumDamage, maximumDamage)) * std::min(workFraction, 1.0f);
    }

    float physicalChargedWeaponDamage(
        float minimumDamage, float maximumDamage, float charge, float physicalFraction) noexcept
    {
        if (!std::isfinite(minimumDamage) || !std::isfinite(maximumDamage) || !std::isfinite(charge))
            return 0.0f;
        const float low = std::max(0.0f, std::min(minimumDamage, maximumDamage));
        const float high = std::max(low, std::max(minimumDamage, maximumDamage));
        const float budget = low + (high - low) * std::clamp(charge, 0.0f, 1.0f);
        return physicalContactWorkDamage(0.0f, budget, physicalFraction);
    }

    SwingQualityProfile swingQualityProfile(float weaponWeight, float referenceSpeed) noexcept
    {
        SwingQualityProfile profile;
        if (!std::isfinite(referenceSpeed) || !(referenceSpeed > profile.mMinimumSpeed))
            referenceSpeed = 320.0f;
        if (!std::isfinite(weaponWeight) || weaponWeight <= 0.0f)
            profile.mFullSpeed = 0.8f * referenceSpeed;
        else
            profile.mFullSpeed = referenceSpeed * std::clamp(std::sqrt(20.0f / weaponWeight), 0.7f, 1.3f);
        profile.mBonusStartSpeed = profile.mFullSpeed;
        profile.mBonusSpeed = profile.mFullSpeed * 1.5f;
        return profile;
    }

    SwingQualityProfile weaponSwingQualityProfile(
        float weaponWeight, SwingWeaponKind kind, float referenceSpeed) noexcept
    {
        SwingQualityProfile profile = swingQualityProfile(weaponWeight, referenceSpeed);
        const float ref = (std::isfinite(referenceSpeed) && referenceSpeed > profile.mMinimumSpeed)
            ? referenceSpeed
            : 320.0f;
        switch (kind)
        {
            case SwingWeaponKind::Standard:
                break;
            case SwingWeaponKind::Thrust:
                // Linear thrusts lack rotational tip leverage; cap full-swing speed
                // so a crisp forward spear/blade thrust reliably earns 100% band damage.
                profile.mFullSpeed = std::min(profile.mFullSpeed, 0.85f * ref);
                profile.mBonusStartSpeed = profile.mFullSpeed;
                profile.mBonusSpeed = profile.mFullSpeed * 1.5f;
                break;
            case SwingWeaponKind::StaffTwoHand:
                // Two-handed quarterstaves should not be penalized by light weight
                // clamping to 1.3x reference (416 u/s).
                profile.mFullSpeed = 0.90f * ref;
                profile.mBonusStartSpeed = profile.mFullSpeed;
                profile.mBonusSpeed = profile.mFullSpeed * 1.5f;
                break;
            case SwingWeaponKind::HeavyBluntTwoHand:
            {
                // Warhammers require a real committed swing for full damage and earn
                // no % bonus on ordinary swings — only on extreme high-speed hits
                // (running/jumping/plunging overhead crushes >= 2.15x full speed).
                const float w = (std::isfinite(weaponWeight) && weaponWeight > 0.0f) ? weaponWeight : 32.0f;
                profile.mFullSpeed = ref * std::clamp(std::sqrt(20.0f / w), 0.90f, 1.3f);
                profile.mBonusStartSpeed = profile.mFullSpeed * 2.15f;
                profile.mBonusSpeed = profile.mFullSpeed * 3.00f;
                profile.mMaximumBonus = 0.12f;
                break;
            }
        }
        return profile;
    }

    float swingQuality(float approachSpeed, const SwingQualityProfile& profile) noexcept
    {
        if (!std::isfinite(approachSpeed) || !(profile.mFullSpeed > profile.mMinimumSpeed))
            return 0.0f;
        return std::clamp(
            (approachSpeed - profile.mMinimumSpeed) / (profile.mFullSpeed - profile.mMinimumSpeed), 0.0f, 1.0f);
    }

    float fullSwingBonus(float approachSpeed, const SwingQualityProfile& profile) noexcept
    {
        const float bonusStart
            = (std::isfinite(profile.mBonusStartSpeed) && profile.mBonusStartSpeed > profile.mFullSpeed)
            ? profile.mBonusStartSpeed
            : profile.mFullSpeed;
        if (!std::isfinite(approachSpeed) || !(profile.mBonusSpeed > bonusStart)
            || !(profile.mMaximumBonus > 0.0f))
            return 1.0f;
        return 1.0f
            + profile.mMaximumBonus
            * std::clamp((approachSpeed - bonusStart) / (profile.mBonusSpeed - bonusStart), 0.0f,
                1.0f);
    }

    float morrowindBandDamage(float minimumDamage, float maximumDamage, float quality) noexcept
    {
        if (!std::isfinite(minimumDamage) || !std::isfinite(maximumDamage) || !std::isfinite(quality))
            return 0.0f;
        const float low = std::max(0.0f, std::min(minimumDamage, maximumDamage));
        const float high = std::max(low, std::max(minimumDamage, maximumDamage));
        return low + (high - low) * std::clamp(quality, 0.0f, 1.0f);
    }

    float staffControlFatigueDrain(
        float authoredDamage, float quality, float regionScale, float targetArmorHardness) noexcept
    {
        if (!std::isfinite(authoredDamage) || !(authoredDamage > 0.0f))
            return 0.0f;
        const float q = std::isfinite(quality) ? std::clamp(quality, 0.0f, 1.0f) : 0.5f;
        const float reg = std::isfinite(regionScale) ? std::clamp(regionScale, 0.7f, 1.4f) : 1.0f;
        const float hardness = std::isfinite(targetArmorHardness) ? std::clamp(targetArmorHardness, 0.0f, 1.0f) : 0.0f;
        const float armorPad = std::clamp(1.0f - 0.25f * hardness, 0.75f, 1.0f);
        return std::clamp(authoredDamage * (1.35f + 0.55f * q) * reg * armorPad, 0.0f, 45.0f);
    }

    float weaponKnockdownDamageScale(
        bool heavyBluntTwoHand, float victimFatigueRatio, bool vitalHeadHit, float blowMomentum) noexcept
    {
        if (!heavyBluntTwoHand)
            return 1.0f;
        if (vitalHeadHit)
            return 0.95f;
        if (std::isfinite(blowMomentum) && blowMomentum >= 2800.0f)
            return 0.95f;
        const float fat = std::isfinite(victimFatigueRatio) ? std::clamp(victimFatigueRatio, 0.0f, 1.0f) : 1.0f;
        if (fat <= 0.25f)
            return 1.0f;
        if (fat >= 0.60f)
            return 0.58f;
        const float t = (fat - 0.25f) / 0.35f;
        return 1.0f - 0.42f * t;
    }

    float weaponControl(float attackTerm) noexcept
    {
        if (!std::isfinite(attackTerm))
            return 1.0f;
        return std::clamp(attackTerm / 100.0f, 0.2f, 1.0f);
    }
}
