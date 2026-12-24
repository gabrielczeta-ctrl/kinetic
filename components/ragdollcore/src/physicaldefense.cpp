#include <ragdollcore/physicaldefense.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        bool validProfile(const PhysicalDefenseProfile& profile) noexcept
        {
            return std::isfinite(profile.mMinimumNormalSpeed) && profile.mMinimumNormalSpeed >= 0.0f
                && std::isfinite(profile.mMaximumGlancingAlignment)
                && profile.mMaximumGlancingAlignment >= 0.0f && profile.mMaximumGlancingAlignment <= 1.0f
                && std::isfinite(profile.mMinimumGuardFacingAlignment)
                && profile.mMinimumGuardFacingAlignment >= -1.0f && profile.mMinimumGuardFacingAlignment <= 1.0f
                && profile.mParryWindowSteps <= profile.mBlockWindowSteps
                && std::isfinite(profile.mGlancingDamageScale) && profile.mGlancingDamageScale >= 0.0f
                && profile.mGlancingDamageScale <= 1.0f
                && std::isfinite(profile.mGlancingImpulseScale) && profile.mGlancingImpulseScale >= 0.0f
                && profile.mGlancingImpulseScale <= 1.0f
                && std::isfinite(profile.mBlockRedirectScale) && profile.mBlockRedirectScale >= 0.0f
                && std::isfinite(profile.mParryRedirectScale) && profile.mParryRedirectScale >= 0.0f;
        }
    }

    PhysicalDefenseResult classifyPhysicalDefense(
        const PhysicalDefenseInput& input, const PhysicalDefenseProfile& profile) noexcept
    {
        PhysicalDefenseResult result;
        if (!input.mContactValid || !validProfile(profile) || !std::isfinite(input.mRelativeNormalSpeed)
            || !std::isfinite(input.mRelativeSpeed) || !std::isfinite(input.mGuardFacingAlignment)
            || input.mRelativeSpeed < 0.0f)
            return result;
        result.mGuardFacingAlignment = input.mGuardFacingAlignment;
        if (input.mFriendlyContact)
        {
            result.mDisposition = PhysicalContactDisposition::Friendly;
            return result;
        }
        if (input.mRelativeNormalSpeed < profile.mMinimumNormalSpeed || input.mRelativeSpeed <= 0.0f)
        {
            result.mDisposition = PhysicalContactDisposition::Rest;
            return result;
        }

        result.mApproachAlignment
            = std::clamp(input.mRelativeNormalSpeed / input.mRelativeSpeed, 0.0f, 1.0f);
        const bool glancing = result.mApproachAlignment < profile.mMaximumGlancingAlignment;
        result.mDisposition = glancing ? PhysicalContactDisposition::Glancing : PhysicalContactDisposition::Direct;

        const bool guardCoversContact = input.mGuardActive
            && input.mGuardFacingAlignment >= profile.mMinimumGuardFacingAlignment
            && input.mContactStep >= input.mGuardStartStep;
        if (guardCoversContact)
        {
            const std::uint64_t guardAge = input.mContactStep - input.mGuardStartStep;
            if (guardAge <= profile.mParryWindowSteps)
            {
                result.mOutcome = PhysicalDefenseOutcome::Parry;
                result.mRedirectScale = profile.mParryRedirectScale;
                return result;
            }
            if (guardAge <= profile.mBlockWindowSteps || profile.mHeldGuardBlocks)
            {
                result.mOutcome = PhysicalDefenseOutcome::Block;
                result.mRedirectScale = profile.mBlockRedirectScale;
                return result;
            }
        }

        result.mOutcome = PhysicalDefenseOutcome::Hit;
        result.mDamageScale = glancing ? profile.mGlancingDamageScale : 1.0f;
        result.mImpulseScale = glancing ? profile.mGlancingImpulseScale : 1.0f;
        return result;
    }

    std::string_view physicalDefenseOutcomeName(PhysicalDefenseOutcome outcome) noexcept
    {
        switch (outcome)
        {
            case PhysicalDefenseOutcome::None: return "none";
            case PhysicalDefenseOutcome::Hit: return "hit";
            case PhysicalDefenseOutcome::Block: return "block";
            case PhysicalDefenseOutcome::Parry: return "parry";
        }
        return "none";
    }

    std::string_view physicalContactDispositionName(PhysicalContactDisposition disposition) noexcept
    {
        switch (disposition)
        {
            case PhysicalContactDisposition::Invalid: return "invalid";
            case PhysicalContactDisposition::Rest: return "rest";
            case PhysicalContactDisposition::Friendly: return "friendly";
            case PhysicalContactDisposition::Glancing: return "glancing";
            case PhysicalContactDisposition::Direct: return "direct";
        }
        return "invalid";
    }

    ShieldSteerPose computeShieldSteerPose(float steerRight, float steerUp) noexcept
    {
        float sx = std::isfinite(steerRight) ? steerRight : 0.0f;
        float sy = std::isfinite(steerUp) ? steerUp : 0.0f;
        const float r = std::hypot(sx, sy);
        if (r > 1.0f)
        {
            sx /= r;
            sy /= r;
        }

        const float leftShare = std::max(0.0f, -sx);
        const float rightShare = std::max(0.0f, sx);
        const float highShare = std::max(0.0f, sy);
        const float lowShare = std::max(0.0f, -sy);

        ShieldSteerPose pose;
        // Keep the shield firmly in front of the torso across the full defensive
        // arc: left flank guards just outside the left shoulder (-0.14 L), center
        // covers the chest (+0.26 L), right flank crosses the sternum (+0.46 L),
        // and forward projection stays >= 0.42 L so the arm never flings sideways
        // or behind the back into an airplane-wing / ARM_BEHIND pose.
        pose.mHandRight = 0.26f - 0.40f * leftShare + 0.20f * rightShare;
        pose.mHandForward = 0.56f - 0.12f * leftShare * leftShare - 0.10f * rightShare * rightShare
            - 0.04f * highShare * highShare - 0.04f * lowShare * lowShare;
        pose.mHandUp = -0.04f + 0.14f * highShare - 0.22f * lowShare;

        // Keep the left elbow tucked naturally below the shoulder (poleU strongly
        // negative) so the forearm-strapped shield plate stays upright and vertical
        // rather than flipping flat horizontally above the head like a roof/wing.
        float poleR = -0.22f - 0.10f * highShare - 0.04f * leftShare + 0.24f * rightShare;
        float poleF = -0.24f + 0.32f * highShare - 0.16f * lowShare - 0.12f * leftShare + 0.22f * rightShare;
        float poleU = -1.18f + 0.16f * highShare - 0.12f * lowShare;
        const float poleLen = std::sqrt(poleR * poleR + poleF * poleF + poleU * poleU);
        if (poleLen > 1e-5f)
        {
            pose.mPoleRight = poleR / poleLen;
            pose.mPoleForward = poleF / poleLen;
            pose.mPoleUp = poleU / poleLen;
        }

        pose.mShieldAzimuth = sx < 0.0f ? sx * 0.78f : sx * 0.72f;
        pose.mShieldElevation = sy >= 0.0f ? sy * 0.40f : sy * 0.36f;
        pose.mSpineTwist = sx < 0.0f ? sx * 0.14f : sx * 0.18f;
        pose.mSpineRoll = -sy * 0.04f;
        return pose;
    }
}
