#include <ragdollcore/droproll.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = 3.14159265358979323846f;
        constexpr float sTwoPi = 6.28318530717958647692f;
        constexpr float sDegToRad = sPi / 180.0f;

        float smooth01(float x) noexcept
        {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        }

        float sampleTable9(const std::array<float, 9>& table, float thetaRad) noexcept
        {
            const float u = std::clamp(thetaRad / sTwoPi, 0.0f, 1.0f) * 8.0f;
            const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(u), 7);
            const float frac = u - static_cast<float>(i);
            return table[i] + (table[i + 1] - table[i]) * frac;
        }
    }

    std::string_view rollStyleName(RollStyle style) noexcept
    {
        switch (style)
        {
            case RollStyle::ForwardDrop: return "forward_drop";
            case RollStyle::ForwardCombat: return "forward_combat";
            case RollStyle::ForwardRun: return "forward_run";
            case RollStyle::Left: return "left";
            case RollStyle::Right: return "right";
            case RollStyle::Backward: return "backward";
        }
        return "forward_drop";
    }

    std::string_view rollStyleTrackName(RollStyle style) noexcept
    {
        switch (style)
        {
            case RollStyle::ForwardDrop: return "rolldrop";
            case RollStyle::ForwardCombat: return "rollcombat";
            case RollStyle::ForwardRun: return "rollrun";
            case RollStyle::Left: return "rollleft";
            case RollStyle::Right: return "rollright";
            case RollStyle::Backward: return "rollback";
        }
        return "rolldrop";
    }

    RollAgilityTuning evaluateRollAgilityTuning(const RollAgilityInput& input) noexcept
    {
        const float agi = std::isfinite(input.mAgility) ? std::clamp(input.mAgility, 0.0f, 150.0f) : 40.0f;
        const float acro = std::isfinite(input.mAcrobatics) ? std::clamp(input.mAcrobatics, 0.0f, 150.0f) : 30.0f;
        const float speed = std::isfinite(input.mSpeed) ? std::clamp(input.mSpeed, 0.0f, 150.0f) : 40.0f;
        const float fatTerm = std::isfinite(input.mFatigueTerm) ? std::clamp(input.mFatigueTerm, 0.5f, 1.35f) : 1.0f;
        const float enc = std::isfinite(input.mEncumbranceRatio) ? std::clamp(input.mEncumbranceRatio, 0.0f, 1.5f) : 0.0f;

        // Rested fighters keep 100% agility; exhausted fighters slow down gently.
        const float fatigueFactor = std::clamp((fatTerm - 0.45f) / 0.55f, 0.55f, 1.0f);
        // Light loads (<55%) roll freely; heavy loads (>55%) gently add weight.
        const float encFactor = 1.0f - 0.28f * smooth01((enc - 0.55f) / 0.45f);
        const float rawScore = 0.45f * agi + 0.55f * acro + (input.mBeastRace ? 8.0f : 0.0f);
        const float effScore = rawScore * fatigueFactor * encFactor;

        const float mastery = std::clamp((effScore - 20.0f) / 80.0f, 0.0f, 1.0f);
        const float demonFloor = input.mBeastRace ? 68.0f : 78.0f;
        const float speedBoost = smooth01((speed - 65.0f) / 45.0f);
        const float speedDemon = std::clamp(
            smooth01((effScore - demonFloor) / 24.0f) + (effScore >= demonFloor - 4.0f ? 0.15f * speedBoost : 0.0f),
            0.0f, 1.0f);

        RollAgilityTuning out;
        out.mMastery = mastery;
        out.mSpeedDemon = speedDemon;
        out.mAbsorbTime = std::clamp(0.115f - 0.035f * mastery - 0.025f * speedDemon, 0.05f, 0.12f);
        out.mRateCap = 6.8f + 3.4f * mastery + 3.3f * speedDemon;
        out.mMinRateScale = 0.92f + 0.38f * mastery + 0.35f * speedDemon;
        out.mRiseTime = std::clamp(0.48f - 0.17f * mastery - 0.12f * speedDemon, 0.18f, 0.50f);
        out.mMinGroundSpeed = (input.mFromCrouch ? 168.0f : 178.0f) + 62.0f * mastery + 55.0f * speedDemon;
        out.mMaxGroundSpeed
            = (input.mFromCrouch ? 215.0f : 235.0f) + 105.0f * mastery + 90.0f * speedDemon + 45.0f * speedBoost;
        out.mSpeedKeep = std::clamp(0.72f + 0.16f * mastery + 0.08f * speedDemon, 0.65f, 0.96f);
        out.mTrackRateScale = 0.95f + 0.35f * mastery + 0.35f * speedDemon;
        return out;
    }

    RollStyleProfile rollStyleProfile(RollStyle style) noexcept
    {
        // Medians distilled from tools/kimodo-gaits/out/round3rp/roll-profiles.txt (RP-v1.2).
        RollStyleProfile p;
        switch (style)
        {
            case RollStyle::ForwardDrop:
                p.mRadius = 36.0f;
                p.mPeakRateRad = 7.5f;
                p.mMinRateRad = 4.2f;
                p.mHandStartRad = 67.0f * sDegToRad;
                p.mHandEndRad = 266.0f * sDegToRad;
                p.mFootDownRad = 286.0f * sDegToRad;
                p.mRiseThetaRad = 290.0f * sDegToRad;
                p.mMinRiseAlong = 0.0f;
                p.mTimeout = 1.75f;
                p.mShoulderBias = 0.35f;
                break;
            case RollStyle::ForwardCombat:
                p.mRadius = 37.0f;
                p.mPeakRateRad = 7.9f;
                p.mMinRateRad = 4.5f;
                p.mHandStartRad = 92.0f * sDegToRad;
                p.mHandEndRad = 320.0f * sDegToRad;
                p.mFootDownRad = 295.0f * sDegToRad;
                p.mRiseThetaRad = 295.0f * sDegToRad;
                p.mMinRiseAlong = 0.0f;
                p.mTimeout = 1.95f;
                p.mShoulderBias = 0.32f;
                break;
            case RollStyle::ForwardRun:
                p.mRadius = 57.0f;
                p.mPeakRateRad = 9.1f;
                p.mMinRateRad = 5.0f;
                p.mHandStartRad = 135.0f * sDegToRad;
                p.mHandEndRad = 320.0f * sDegToRad;
                p.mFootDownRad = 315.0f * sDegToRad;
                p.mRiseThetaRad = 300.0f * sDegToRad;
                p.mMinRiseAlong = 0.0f;
                p.mTimeout = 1.85f;
                p.mShoulderBias = 0.32f;
                break;
            case RollStyle::Left:
            case RollStyle::Right:
                p.mRadius = 21.0f;
                p.mPeakRateRad = 7.2f;
                p.mMinRateRad = 4.2f;
                p.mHandStartRad = 55.0f * sDegToRad;
                p.mHandEndRad = 315.0f * sDegToRad;
                p.mFootDownRad = 280.0f * sDegToRad;
                p.mRiseThetaRad = 285.0f * sDegToRad;
                p.mMinRiseAlong = 0.0f;
                p.mTimeout = 2.15f;
                p.mShoulderBias = 0.18f;
                break;
            case RollStyle::Backward:
                p.mRadius = 26.0f;
                p.mPeakRateRad = 6.2f;
                p.mMinRateRad = 3.8f;
                p.mHandStartRad = 125.0f * sDegToRad;
                p.mHandEndRad = 320.0f * sDegToRad;
                p.mFootDownRad = 310.0f * sDegToRad;
                p.mRiseThetaRad = 295.0f * sDegToRad;
                p.mMinRiseAlong = 0.0f;
                p.mTimeout = 2.00f;
                p.mShoulderBias = 0.38f;
                break;
        }
        return p;
    }

    RollPoseSample sampleRollPoseProfile(RollStyle style, float thetaRad) noexcept
    {
        const float theta = std::clamp(std::isfinite(thetaRad) ? thetaRad : 0.0f, 0.0f, sTwoPi);
        const RollStyleProfile prof = rollStyleProfile(style);

        // 9-point Kimodo curves at theta = 0, 45, 90, 135, 180, 225, 270, 315, 360 deg.
        std::array<float, 9> hips{};
        std::array<float, 9> kneesDeg{};
        switch (style)
        {
            case RollStyle::ForwardDrop:
                hips = { 1.05f, 0.89f, 0.82f, 0.64f, 0.43f, 0.16f, 0.06f, 0.15f, 0.33f };
                kneesDeg = { 40.0f, 92.0f, 88.0f, 65.0f, 67.0f, 84.0f, 94.0f, 124.0f, 123.0f };
                break;
            case RollStyle::ForwardCombat:
                hips = { 1.04f, 0.88f, 0.78f, 0.71f, 0.46f, 0.23f, 0.11f, 0.15f, 0.31f };
                kneesDeg = { 35.0f, 76.0f, 73.0f, 41.0f, 74.0f, 85.0f, 94.0f, 100.0f, 126.0f };
                break;
            case RollStyle::ForwardRun:
                hips = { 1.01f, 0.87f, 0.94f, 0.96f, 0.64f, 0.36f, 0.13f, 0.15f, 0.36f };
                kneesDeg = { 56.0f, 88.0f, 58.0f, 37.0f, 61.0f, 70.0f, 98.0f, 108.0f, 118.0f };
                break;
            case RollStyle::Left:
            case RollStyle::Right:
                hips = { 0.89f, 0.48f, 0.34f, 0.20f, 0.15f, 0.16f, 0.22f, 0.36f, 0.60f };
                kneesDeg = { 71.0f, 99.0f, 88.0f, 89.0f, 98.0f, 104.0f, 94.0f, 106.0f, 115.0f };
                break;
            case RollStyle::Backward:
                hips = { 0.65f, 0.24f, 0.11f, 0.15f, 0.37f, 0.55f, 0.56f, 0.47f, 0.60f };
                kneesDeg = { 106.0f, 128.0f, 115.0f, 94.0f, 55.0f, 59.0f, 101.0f, 145.0f, 110.0f };
                break;
        }

        RollPoseSample out;
        out.mPelvisHeightShare = sampleTable9(hips, theta);
        const float baseKnee = sampleTable9(kneesDeg, theta) * sDegToRad;
        const float s = theta / sTwoPi;
        const float midTuck = std::sin(sPi * s);
        out.mFootLungeWeight = smooth01((theta - (prof.mFootDownRad - 0.45f)) / 0.70f);
        // Lead leg opens forward into a grounded lunge; trail leg tucks underneath.
        out.mLeadKneeRad = std::clamp(baseKnee - 0.32f * out.mFootLungeWeight, 0.15f, 2.05f);
        out.mTrailKneeRad = std::clamp(baseKnee + 0.18f * out.mFootLungeWeight, 0.15f, 2.05f);
        const float baseHip = (0.65f + 0.85f * midTuck);
        out.mLeadHipRad = std::clamp(baseHip + 0.30f * out.mFootLungeWeight, 0.25f, 1.90f);
        out.mTrailHipRad = std::clamp(baseHip - 0.35f * out.mFootLungeWeight, 0.20f, 1.75f);
        out.mTrunkCurlRad = (style == RollStyle::Backward ? 0.55f : 0.68f) * midTuck;
        out.mHandContactWeight = smooth01((theta - (prof.mHandStartRad - 0.30f)) / 0.35f)
            * (1.0f - smooth01((theta - (prof.mHandEndRad - 0.15f)) / 0.35f));
        // Kimodo non-uniform angular whip: controlled dive entry (0.78x), brisk
        // 1.30x whip across 90..260 deg over the back, controlled deceleration into rise.
        const float whipBell = std::sin(std::clamp((theta - 0.45f) / 4.45f, 0.0f, 1.0f) * sPi);
        out.mWhipRateScale = 0.78f + 0.56f * whipBell;
        return out;
    }

    float lowSideRollPelvisHeight(float thetaRad) noexcept
    {
        // rollrightcombat, rollleft and ukemiside at 0, 45 .. 360 deg.
        constexpr std::array<float, 9> height{ 0.55f, 0.40f, 0.27f, 0.27f, 0.31f, 0.34f, 0.34f, 0.42f, 0.62f };
        return sampleTable9(height, std::clamp(std::isfinite(thetaRad) ? thetaRad : 0.0f, 0.0f, sTwoPi));
    }

    RollStyle classifyRollStyle(JPH::Vec3Arg travelWorld, JPH::Vec3Arg facingWorld, float entrySpeed,
        bool fromDrop) noexcept
    {
        const JPH::Vec3 fwd(facingWorld.GetX(), facingWorld.GetY(), 0.0f);
        const JPH::Vec3 trav(travelWorld.GetX(), travelWorld.GetY(), 0.0f);
        if (fwd.IsNearZero() || trav.IsNearZero())
            return fromDrop ? RollStyle::ForwardDrop : RollStyle::ForwardCombat;
        const JPH::Vec3 f = fwd.Normalized();
        const JPH::Vec3 t = trav.Normalized();
        const JPH::Vec3 r(f.GetY(), -f.GetX(), 0.0f);
        const float along = t.Dot(f);
        const float across = t.Dot(r);
        if (along < -0.55f)
            return RollStyle::Backward;
        if (std::abs(across) > 0.62f && along < 0.60f)
            return across > 0.0f ? RollStyle::Right : RollStyle::Left;
        if (fromDrop)
            return RollStyle::ForwardDrop;
        return entrySpeed >= 210.0f ? RollStyle::ForwardRun : RollStyle::ForwardCombat;
    }

    UkemiDecision evaluateUkemiBreakfall(const UkemiInput& input) noexcept
    {
        UkemiDecision out;
        if (input.mParalyzedOrDying || input.mHeadTrauma || input.mFatigueRatio < 0.12f)
            return out;
        const float acro = std::isfinite(input.mAcrobatics) ? std::max(0.0f, input.mAcrobatics) : 0.0f;
        const float minAcro = input.mPlayerCrouching ? 25.0f : 55.0f;
        const float minSpeed = input.mPlayerCrouching || input.mNimblePlayer ? 85.0f : 120.0f;
        if (acro < minAcro || input.mHorizontalSpeed < minSpeed)
            return out;
        JPH::Vec3 dir(input.mFallDirection.GetX(), input.mFallDirection.GetY(), 0.0f);
        if (dir.IsNearZero())
            dir = -JPH::Vec3(input.mFacing.GetX(), input.mFacing.GetY(), 0.0f);
        if (dir.IsNearZero())
            return out;
        dir = dir.Normalized();
        out.mTrigger = true;
        out.mTravel = dir;
        out.mStyle = classifyRollStyle(dir, input.mFacing, input.mHorizontalSpeed, false);
        // Never convert a backward knockback into a forward dive roll.
        if (out.mStyle == RollStyle::ForwardCombat || out.mStyle == RollStyle::ForwardRun)
            out.mStyle = RollStyle::Backward;
        out.mSkillShare = std::clamp((acro - minAcro) / std::max(1.0f, 100.0f - minAcro), 0.0f, 1.0f);
        return out;
    }

    std::string_view selectCombatRollTrackName(
        RollStyle style, bool ukemi, JPH::Vec3Arg travelWorld, JPH::Vec3Arg facingWorld) noexcept
    {
        if (ukemi)
        {
            if (style == RollStyle::Backward)
                return "ukemiback";
            if (style == RollStyle::Left || style == RollStyle::Right)
                return "ukemiside";
        }
        if (style == RollStyle::ForwardCombat || style == RollStyle::ForwardRun)
        {
            const JPH::Vec3 fwd(facingWorld.GetX(), facingWorld.GetY(), 0.0f);
            const JPH::Vec3 trav(travelWorld.GetX(), travelWorld.GetY(), 0.0f);
            if (!fwd.IsNearZero() && !trav.IsNearZero())
            {
                const JPH::Vec3 f = fwd.Normalized();
                const JPH::Vec3 t = trav.Normalized();
                const JPH::Vec3 r(f.GetY(), -f.GetX(), 0.0f);
                const float along = t.Dot(f);
                const float across = t.Dot(r);
                if (along >= 0.25f && std::abs(across) >= 0.35f)
                    return across > 0.0f ? "rollfwdright" : "rollfwdleft";
            }
        }
        switch (style)
        {
            case RollStyle::ForwardCombat:
                return "rollcombat";
            case RollStyle::ForwardRun:
                return "rollrunfast";
            case RollStyle::ForwardDrop:
                return "rolldrop2";
            case RollStyle::Left:
                return "rollleftcombat";
            case RollStyle::Right:
                return "rollrightcombat";
            case RollStyle::Backward:
                return "rollback";
        }
        return "rollcombat";
    }

    CombatRollPolicyDecision evaluateCombatRollPolicy(const CombatRollPolicyInput& input) noexcept
    {
        CombatRollPolicyDecision out;
        const float fatigue = std::isfinite(input.mFatigueRatio) ? std::clamp(input.mFatigueRatio, 0.0f, 1.0f) : 0.0f;
        const float acro = std::isfinite(input.mAcrobatics) ? std::max(0.0f, input.mAcrobatics) : 0.0f;
        const float enc = std::isfinite(input.mEncumbranceRatio) ? std::clamp(input.mEncumbranceRatio, 0.0f, 2.0f) : 0.0f;
        const float speed = std::isfinite(input.mSpeed) ? std::max(0.0f, input.mSpeed) : 0.0f;

        if (input.mIsPlayer)
        {
            if (input.mFromCrouch)
            {
                out.mRoll = true;
                out.mAllowAttackCancel = true;
                out.mCounterWindowSeconds = 0.90f;
                return out;
            }
            if (input.mDoubleTap && fatigue >= 0.12f)
            {
                out.mRoll = true;
                out.mAllowAttackCancel = true;
                out.mCounterWindowSeconds = 0.90f;
                return out;
            }
            const float effThreshold = std::min(std::max(120.0f, input.mRollSpeedThreshold), 185.0f);
            // One tap rolls only when running forward; sideways and back it is a side-step (user 12-17).
            if (speed >= effThreshold && fatigue >= 0.15f && input.mForwardDot >= 0.55f)
            {
                out.mRoll = true;
                out.mAllowAttackCancel = true;
                out.mCounterWindowSeconds = 0.90f;
                return out;
            }
            out.mRoll = false;
            out.mAllowAttackCancel = true;
            out.mCounterWindowSeconds = 0.65f;
            return out;
        }

        // Acrobatic unshielded NPCs turn a dodge into a combat roll; Agility alone does not.
        if (acro >= sNpcRollAcrobatics && !input.mHasShield && fatigue >= 0.28f && enc < 0.65f)
        {
            out.mRoll = true;
            out.mAllowAttackCancel = true;
            out.mCounterWindowSeconds = 0.90f;
            return out;
        }
        return out;
    }

    float dropRollTheta(JPH::Vec3Arg axis, JPH::Vec3Arg v)
    {
        const JPH::Vec3 e = axis.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisY());
        return std::atan2(v.Dot(e), v.Dot(JPH::Vec3::sAxisZ()));
    }

    DropRollStep stepDropRoll(DropRollState& state, const DropRollInput& input, const DropRollSettings& settings)
    {
        DropRollStep out;
        const float dt = input.mDt;
        const auto ease = [dt](float& value, float wanted, float seconds) {
            value += std::clamp(wanted - value, -dt / seconds, dt / seconds);
        };
        // The measured angle, unwrapped.
        const float raw = dropRollTheta(input.mAxis, input.mPelvisUp);
        float delta = raw - state.mThetaRawLast;
        delta = std::remainder(delta, 6.2831853f);
        state.mThetaRawLast = raw;
        state.mTheta += delta;
        state.mRate = 0.5f * state.mRate + 0.5f * (dt > 0.0f ? delta / dt : 0.0f);
        state.mTwistTime = std::abs(input.mTorsoUp.Dot(input.mAxis)) > settings.mTwist ? state.mTwistTime + dt : 0.0f;
        state.mStallTime = state.mPhase == RootRollPhase::Roll && state.mRate < 1.0f && state.mTheta < 4.4f
            ? state.mStallTime + dt
            : 0.0f;

        const bool useKimodo = settings.mUseKimodoProfile;
        const RollStyleProfile prof = rollStyleProfile(settings.mStyle);
        const RollPoseSample poseSample = sampleRollPoseProfile(settings.mStyle, state.mTheta);
        const float rateScale = std::max(0.5f, settings.mMinRateScale);
        const float absorbTime = std::max(0.03f, settings.mAbsorbTime);
        const float effRadius = useKimodo ? prof.mRadius : settings.mRadius;
        const float effRateCap = useKimodo ? std::max(input.mRateCap, prof.mPeakRateRad * rateScale) : input.mRateCap;
        const float effMinRate = useKimodo ? prof.mMinRateRad * rateScale : 3.6f;
        const float effTimeout = useKimodo ? std::max(settings.mTimeout, prof.mTimeout) : settings.mTimeout;
        const float effRiseTheta = useKimodo ? prof.mRiseThetaRad : 5.06f;
        const float effMinRiseAlong = useKimodo ? prof.mMinRiseAlong : settings.mMinRiseAlong;

        // Weighty, readable rolling angular rate: in Kimodo mode, shape angular rate
        // with the real dive -> mid-roll whip -> lunge deceleration curve, and let
        // higher Agility/Acrobatics tuck tighter (higher rateScale -> snappier spin).
        float baseRate = (input.mAlong + 0.12f * std::max(0.0f, input.mImpact - 300.0f)) / std::max(effRadius, 1.0f);
        if (useKimodo)
            baseRate = std::max(baseRate * rateScale, effMinRate) * poseSample.mWhipRateScale;
        const float rate = std::clamp(baseRate, std::min(effMinRate, effRateCap), effRateCap);

        const float lead = settings.mLeadDeg * 3.14159265f / 180.0f;
        const float leadShare
            = state.mPhase == RootRollPhase::Absorb ? std::clamp(state.mPhaseTime / absorbTime, 0.0f, 1.0f) : 1.0f;
        float target = std::clamp(state.mTarget + rate * dt, state.mTheta, state.mTheta + lead * leadShare);
        if (input.mToBack)
            target = std::min(target, 2.62f);
        if (state.mPhase == RootRollPhase::Rise)
            target = std::min(target, 6.2831853f);
        state.mTarget = target;
        // The fades.
        if (state.mPhase == RootRollPhase::Rise)
        {
            if (settings.mRiseTime > 0.0f)
            {
                // The clip drives the rise; the stance takes over in the last of it.
                if (state.mPhaseTime > 0.55f * settings.mRiseTime)
                    ease(state.mTuck, 0.0f, 0.45f * settings.mRiseTime);
                ease(state.mPosture, 0.0f, settings.mRiseTime);
            }
            else
            {
                ease(state.mTuck, 0.0f, 0.2f);
                ease(state.mPosture, 0.0f, 0.3f);
            }
        }
        else
        {
            ease(state.mTuck, 1.0f, 0.1f);
            state.mPosture = 1.0f;
        }
        // Hand-plant window:
        // Legacy mode: hands down from 0 deg until 70 deg (1.22 rad).
        // Kimodo mode: hands touch down past mHandStartRad (~67-135 deg) and push off
        // until mHandEndRad (~266-320 deg), fixing the backwards 0->70 deg window.
        if (useKimodo)
        {
            if (!state.mHandsReleased && state.mTheta >= prof.mHandEndRad)
            {
                state.mHandsReleased = true;
                out.mReleaseHands = true;
            }
            else if (!state.mHandsReleased && state.mPhase != RootRollPhase::Rise
                && state.mTheta >= prof.mHandStartRad)
            {
                out.mPlantHands = true;
            }
        }
        else
        {
            if (!state.mHandsReleased && state.mTheta >= 1.22f)
            {
                state.mHandsReleased = true;
                out.mReleaseHands = true;
            }
            else if (!state.mHandsReleased && state.mPhase != RootRollPhase::Rise)
                out.mPlantHands = true;
        }
        // Transitions.
        switch (state.mPhase)
        {
            case RootRollPhase::Absorb:
                if (state.mPhaseTime >= absorbTime || state.mTheta >= 0.52f)
                {
                    state.mPhase = RootRollPhase::Roll;
                    state.mPhaseTime = 0.0f;
                    out.mToRoll = true;
                }
                break;
            case RootRollPhase::Roll:
                if (input.mToBack && (state.mTheta >= 2.44f || state.mPhaseTime > 0.6f))
                    out.mEnd = "back", out.mFall = true;
                else if (state.mStallTime >= 0.30f)
                    out.mEnd = "stalled", out.mFall = true;
                else if (state.mTwistTime >= 0.25f)
                    out.mEnd = "twist", out.mFall = true;
                else if (state.mTotal > effTimeout)
                    out.mEnd = "timeout", out.mFall = true;
                else if (state.mTheta >= effRiseTheta)
                {
                    if (input.mAlong >= effMinRiseAlong)
                    {
                        state.mPhase = RootRollPhase::Rise;
                        state.mPhaseTime = 0.0f;
                        out.mToRise = true;
                    }
                    else
                        out.mEnd = "slow", out.mFall = true;
                }
                break;
            case RootRollPhase::Rise:
                if (state.mPhaseTime >= std::max(0.14f, settings.mRiseTime) && input.mTorsoUp.GetZ() >= 0.8f
                    && input.mFootSupported)
                    out.mEnd = "stand", out.mFall = false;
                else if (state.mPhaseTime >= 0.6f + settings.mRiseTime)
                {
                    out.mEnd = input.mTorsoUp.GetZ() >= 0.6f ? "stand" : "rise";
                    out.mFall = input.mTorsoUp.GetZ() < 0.6f;
                }
                else if (state.mTotal > effTimeout + 0.6f + settings.mRiseTime)
                    out.mEnd = "timeout", out.mFall = true;
                break;
            default:
                break;
        }
        return out;
    }

    void dropRollRootPose(const DropRollRootInput& in, JPH::RVec3& position, JPH::Quat& rotation)
    {
        if (in.mPhase == RootRollPhase::Rise && in.mTarget >= 6.28f)
            rotation = in.mBase;
        else
            rotation = (JPH::Quat::sRotation(in.mAxis, in.mTarget) * in.mBase).Normalized();
        const auto smooth = [](float t) {
            t = std::clamp(t, 0.0f, 1.0f);
            return t * t * (3.0f - 2.0f * t);
        };
        if (in.mPhase == RootRollPhase::Absorb)
            position.SetZ(position.GetZ()
                - std::min(30.0f, 0.04f * in.mImpact) * smooth(in.mPhaseTime / std::max(0.03f, in.mAbsorbTime)));
        else if (in.mPhase == RootRollPhase::Roll && in.mPelvisZ)
            position.SetZ(*in.mPelvisZ);
        else if (in.mPhase == RootRollPhase::Rise)
            position.SetZ(in.mRiseZ + (position.GetZ() - in.mRiseZ) * smooth(in.mPhaseTime / std::max(0.1f, in.mRiseTime)));
        if (in.mKeep > 0.0f
            && (in.mPhase == RootRollPhase::Roll || (in.mPhase == RootRollPhase::Rise && in.mPhaseTime < 0.3f)))
        {
            const float lack = std::max(0.0f, in.mKeep * in.mEntrySpeed - in.mAlong);
            position += JPH::RVec3(in.mTravel * (0.15f * lack));
        }
    }
}

