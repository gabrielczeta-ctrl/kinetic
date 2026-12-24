#include <ragdollcore/impulsereaction.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        float unit01(float v)
        {
            return std::isfinite(v) ? std::clamp(v, 0.0f, 1.0f) : 0.0f;
        }

        bool leftArm(AnatomicalRegion region)
        {
            return region == AnatomicalRegion::LeftUpperArm || region == AnatomicalRegion::LeftForearm
                || region == AnatomicalRegion::LeftHand;
        }

        bool rightArm(AnatomicalRegion region)
        {
            return region == AnatomicalRegion::RightUpperArm || region == AnatomicalRegion::RightForearm
                || region == AnatomicalRegion::RightHand;
        }
    }

    // A braced arm is one that holds against the blow: the guard arm while a
    // guard is held (the shield arm, else the weapon arm), the weapon arm part
    // way while it swings, the struck guard fully (a beaten guard is the arm
    // driven into the body). Its motors' strength scales it. The other parts
    // are not braced (their transfer is fixed by the joint, chainTransfer).
    float impulseBrace(AnatomicalRegion region, const ImpulseBrace& brace, const ImpulseReactionSettings& settings)
    {
        const bool left = leftArm(region);
        const bool right = rightArm(region);
        if (!left && !right)
            return 0.0f;
        const float strength = unit01(brace.mArmStrength);
        if (brace.mBlocked)
            return brace.mGuardBeaten ? 1.0f : strength;
        const bool guardArm = brace.mShield ? left : right;
        float held = 0.0f;
        if (brace.mGuarding && guardArm)
            held = 1.0f;
        if (brace.mAttacking && right)
            held = std::max(held, unit01(settings.mAttackBrace));
        return held * strength;
    }

    float chainTransfer(AnatomicalRegion region, float brace, const ImpulseReactionSettings& s)
    {
        const float b = unit01(brace);
        const auto between = [b](float loose, float braced) { return loose + (braced - loose) * b; };
        float transfer = s.mTrunk;
        switch (region)
        {
            case AnatomicalRegion::LeftHand:
            case AnatomicalRegion::RightHand:
                transfer = between(s.mHandLoose, s.mHandBraced);
                break;
            case AnatomicalRegion::LeftForearm:
            case AnatomicalRegion::RightForearm:
                transfer = between(s.mForearmLoose, s.mForearmBraced);
                break;
            case AnatomicalRegion::LeftUpperArm:
            case AnatomicalRegion::RightUpperArm:
                transfer = between(s.mUpperArmLoose, s.mUpperArmBraced);
                break;
            case AnatomicalRegion::Head:
                transfer = s.mHead;
                break;
            case AnatomicalRegion::Neck:
                transfer = s.mNeck;
                break;
            case AnatomicalRegion::LeftThigh:
            case AnatomicalRegion::RightThigh:
                transfer = s.mThigh;
                break;
            case AnatomicalRegion::LeftCalf:
            case AnatomicalRegion::RightCalf:
                transfer = s.mCalf;
                break;
            case AnatomicalRegion::LeftFoot:
            case AnatomicalRegion::RightFoot:
                transfer = s.mFoot;
                break;
            default:
                break;
        }
        return std::clamp(transfer, 0.0f, std::clamp(s.mMaxTransfer, 0.0f, 0.99f));
    }

    // The effective mass: the part keeps (1 - T) of what it is given, so it
    // moves as a mass m / (1 - T) (at most the body). The blow is a plastic
    // collision of the carried mass with it: the impulse is the momentum x
    // m_eff / (m_c + m_eff) (a light loose hand takes little of a heavy blade,
    // a braced trunk almost all), x the visibility scale. The upward part is
    // the caller's (lift-limited); the downward part is not pushed into the
    // floor but read as a knee give.
    ImpulsePush impulsePush(float momentum, float carriedMass, float scale, float partMass, float bodyMass,
        float transfer, JPH::Vec3Arg direction, const ImpulseReactionSettings& s)
    {
        ImpulsePush result;
        if (!std::isfinite(momentum) || !(momentum > 0.0f) || !std::isfinite(partMass) || !(partMass > 0.0f)
            || !std::isfinite(scale) || !(scale > 0.0f))
            return result;
        const float t = std::clamp(std::isfinite(transfer) ? transfer : 0.0f, 0.0f, 0.99f);
        float effective = partMass / (1.0f - t);
        if (std::isfinite(bodyMass) && bodyMass > partMass)
            effective = std::min(effective, bodyMass);
        const float carried = std::isfinite(carriedMass) && carriedMass > 0.0f ? carriedMass : 0.0f;
        result.mEffectiveMass = effective;
        result.mImpulse = scale * momentum * effective / (carried + effective);
        // The whole-body knee (settings): above it the impulse counts at the slope.
        if (std::isfinite(bodyMass) && bodyMass > 0.0f && s.mBodyKneeDv > 0.0f && s.mBodyKneeSlope < 1.0f)
        {
            const float dv = result.mImpulse / bodyMass;
            if (dv > s.mBodyKneeDv)
                result.mImpulse
                    = bodyMass * (s.mBodyKneeDv + (dv - s.mBodyKneeDv) * std::clamp(s.mBodyKneeSlope, 0.0f, 1.0f));
        }
        const JPH::Vec3 along = direction.IsNearZero() || !std::isfinite(direction.LengthSq()) ? JPH::Vec3::sAxisY()
                                                                                              : direction.Normalized();
        const float down = std::max(0.0f, -along.GetZ());
        const JPH::Vec3 kept(along.GetX(), along.GetY(), std::max(0.0f, along.GetZ()));
        result.mApplied = result.mImpulse * kept.Length();
        result.mDirection = kept.NormalizedOr(JPH::Vec3::sZero());
        result.mTransferred = result.mApplied * t;
        result.mLocal = result.mApplied - result.mTransferred;
        if (std::isfinite(bodyMass) && bodyMass > 0.0f)
        {
            result.mDownDv = result.mImpulse * down / bodyMass;
            result.mKneeGive = unit01(result.mDownDv / std::max(1.0f, s.mKneeFullDv));
        }
        return result;
    }

    // The capture point moves by dv / omega0: the severity is the horizontal
    // dv (plus the spin's share: an off-centre blow turns the trunk, which
    // carries the top with it) over the dv that empties the margin, x the
    // state (already moving, getting its bearings, tired or hurt reacts
    // more). The struck part's own dv (a hand or head knocked) is its floor;
    // only the head reaches a stagger from it.
    float impulseSeverity(JPH::Vec3Arg comDv, JPH::Vec3Arg angularMomentumChange, float bodyMass, float partDv,
        bool head, const ImpulseState& state, const ImpulseReactionSettings& s)
    {
        const auto finite = [](JPH::Vec3Arg v) {
            return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
        };
        const JPH::Vec3 dv = finite(comDv) ? comDv : JPH::Vec3::sZero();
        const JPH::Vec3 dl = finite(angularMomentumChange) ? angularMomentumChange : JPH::Vec3::sZero();
        const float dvFlat = std::hypot(dv.GetX(), dv.GetY());
        float spin = 0.0f;
        if (std::isfinite(bodyMass) && bodyMass > 0.0f)
            spin = std::hypot(dl.GetX(), dl.GetY()) / (bodyMass * s.mGyration * s.mGyration);
        const float effective = dvFlat + s.mSpinWeight * s.mComHeight * spin;
        float gain = 1.0f
            + s.mMovingGain * unit01((std::isfinite(state.mSpeed) ? state.mSpeed : 0.0f) / std::max(1.0f, s.mMovingFull));
        if (state.mStaggering)
            gain *= s.mStaggeringGain;
        const float fitness = std::min(std::isfinite(state.mFatigue) ? std::clamp(state.mFatigue, 0.0f, 1.0f) : 1.0f,
            std::isfinite(state.mHealth) ? std::clamp(state.mHealth, 0.0f, 1.0f) : 1.0f);
        gain /= std::max(0.1f, s.mPoiseFloor + (1.0f - s.mPoiseFloor) * fitness);
        const float balance = effective / std::max(1.0f, s.mFullDv);
        float local = gain * (std::isfinite(partDv) ? std::max(0.0f, partDv) : 0.0f) / 70.0f * s.mLocalPerMs;
        if (!head)
            local = std::min(local, s.mLocalLimbMax);
        return unit01(std::max(gain * balance, local));
    }

    int severityTierIndex(float severity, const ImpulseReactionSettings& s)
    {
        if (!std::isfinite(severity))
            return 0;
        if (severity >= s.mStaggerSeverity)
            return 2;
        if (severity >= s.mFlinchSeverity)
            return 1;
        return 0;
    }
}
