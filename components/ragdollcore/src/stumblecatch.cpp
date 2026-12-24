#include <ragdollcore/stumblecatch.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    const char* stumbleSupportName(StumbleSupport support)
    {
        switch (support)
        {
            case StumbleSupport::Knee:
                return "knee";
            case StumbleSupport::Hand:
                return "hand";
            case StumbleSupport::KneeAndHand:
                return "knee_and_hand";
        }
        return "?";
    }

    const char* stumblePhaseName(StumblePhase phase)
    {
        switch (phase)
        {
            case StumblePhase::None:
                return "none";
            case StumblePhase::Down:
                return "down";
            case StumblePhase::Hold:
                return "hold";
            case StumblePhase::PushUp:
                return "push_up";
        }
        return "?";
    }

    namespace
    {
        JPH::Vec3 flat(JPH::Vec3Arg v)
        {
            return JPH::Vec3(v.GetX(), v.GetY(), 0.0f);
        }
        float smooth(float t)
        {
            t = std::clamp(t, 0.0f, 1.0f);
            return t * t * (3.0f - 2.0f * t);
        }
        // -1..1 from a seed and a salt (a 32-bit integer hash).
        float jitter(std::uint32_t seed, std::uint32_t salt)
        {
            std::uint32_t h = seed * 0x9E3779B1u + salt * 0x85EBCA77u;
            h ^= h >> 16;
            h *= 0x7FEB352Du;
            h ^= h >> 15;
            h *= 0x846CA68Bu;
            h ^= h >> 16;
            return static_cast<float>(h & 0xFFFFu) / 32767.5f - 1.0f;
        }
    }

    float stumbleOutside(JPH::Vec3Arg point, JPH::Vec3Arg left, JPH::Vec3Arg right)
    {
        const JPH::Vec3 p = flat(point), a = flat(left), b = flat(right);
        const JPH::Vec3 ab = b - a;
        const float l = ab.LengthSq();
        const float t = l > 1e-6f ? std::clamp((p - a).Dot(ab) / l, 0.0f, 1.0f) : 0.0f;
        return (p - (a + ab * t)).Length();
    }

    float stumbleLean(JPH::Vec3Arg centerOfMass, JPH::Vec3Arg left, JPH::Vec3Arg right)
    {
        const float height = centerOfMass.GetZ() - 0.5f * (left.GetZ() + right.GetZ());
        if (!(height > 1.0f))
            return 0.0f;
        return stumbleOutside(centerOfMass, left, right) / height;
    }

    std::optional<StumbleCatchChoice> judgeStumbleCatch(const StumbleCatchInput& in, const StumbleCatchSettings& s)
    {
        if (!s.mEnabled || !in.mOnGround)
            return std::nullopt;
        // Too far gone, or too spent: the fall goes on (a catch never
        // replaces a fall that was already coming by the topple line).
        if (in.mTorsoUpDot < s.mToppleUpDot || in.mLean >= s.mFallLean || in.mFatigue < s.mMinimumFatigue)
            return std::nullopt;
        const char* cause = nullptr;
        if (in.mStaggerGaveUp)
            cause = "gave_up";
        else if (!in.mAfterHit)
            return std::nullopt;
        else if (in.mLean >= s.mCatchLean && !in.mStepCanCatch)
            cause = "lean";
        else if (in.mTorsoUpDot < s.mCatchUpDot && !in.mStepCanCatch)
            cause = "tilt";
        else if (in.mCaptureOutside >= s.mCatchCapture && in.mLean >= s.mCaptureLean && !in.mStepCanCatch)
            cause = "capture";
        if (!cause)
            return std::nullopt;
        // The band where a catch does not land (catch-misses.md): the steps.
        if (s.mNoCatchHigh > s.mNoCatchLow)
        {
            const float speed = JPH::Vec3(in.mVelocity.GetX(), in.mVelocity.GetY(), 0.0f).Length();
            if (speed >= s.mNoCatchLow && speed < s.mNoCatchHigh && !in.mStaggerGaveUp)
                return std::nullopt;
        }

        StumbleCatchChoice c;
        c.mCause = cause;
        // Severity: the lean over the severity lean, or the tilt's share of the
        // way from the catch line to the topple line (the last fifth of the
        // way reads as the both-supports severity).
        float severity = s.mSeverityLean > 0.0f ? in.mLean / s.mSeverityLean : 1.0f;
        if (s.mCatchUpDot > s.mToppleUpDot)
            severity = std::max(severity,
                1.0f
                    + (s.mBothSeverity - 1.0f) * 1.25f * (s.mCatchUpDot - in.mTorsoUpDot)
                        / (s.mCatchUpDot - s.mToppleUpDot));
        c.mSeverity = std::max(1.0f, severity);

        const JPH::Vec3 facing = flat(in.mFacing).NormalizedOr(JPH::Vec3::sAxisY());
        c.mDirection = flat(in.mFallDirection).NormalizedOr(facing);
        const JPH::Vec3 rightward(facing.GetY(), -facing.GetX(), 0.0f);
        const float forward = c.mDirection.Dot(facing);
        const float sideways = c.mDirection.Dot(rightward);
        const bool both = c.mSeverity >= s.mBothSeverity;
        const int weaponSide = in.mWeaponRight ? 1 : 0;
        // The hand: on the fall's side; straight forward or back, the free
        // hand (not the weapon's) - with no weapon drawn, either, by the seed.
        if (std::abs(sideways) > 0.3f)
            c.mHandSide = sideways > 0.0f ? 1 : 0;
        else if (in.mWeaponDrawn)
            c.mHandSide = 1 - weaponSide;
        else
            c.mHandSide = jitter(in.mSeed, 1) >= 0.0f ? 1 : 0;
        // The knee: the leg whose foot is behind along the fall (the front
        // foot stays planted, a lunge); sideways, the fall's side.
        if (std::abs(forward) >= 0.7071f && s.mKneeUnderHips)
        {
            // Where the hips will be when the knee gets down (the lead,
            // capped as for the supports).
            JPH::Vec3 lead = flat(in.mVelocity) * (s.mDownTime * std::max(0.0f, s.mLead));
            if (const float length = lead.Length(); length > s.mMaxLead && s.mMaxLead >= 0.0f)
                lead *= s.mMaxLead / length;
            const JPH::Vec3 hips = flat(in.mCenterOfMass) + lead;
            c.mKneeSide = (flat(in.mRightFoot) - hips).LengthSq() < (flat(in.mLeftFoot) - hips).LengthSq() ? 1 : 0;
        }
        else if (std::abs(forward) >= 0.7071f)
        {
            const float alongGap = (flat(in.mRightFoot) - flat(in.mLeftFoot)).Dot(c.mDirection);
            c.mKneeSide = alongGap >= 0.0f ? 0 : 1;
        }
        else
            c.mKneeSide = sideways > 0.0f ? 1 : 0;
        if (forward >= 0.7071f)
            c.mSupport = both ? StumbleSupport::KneeAndHand : StumbleSupport::Knee; // falling forward: a knee
        else if (forward <= -0.7071f)
            c.mSupport = both ? StumbleSupport::KneeAndHand : StumbleSupport::Hand; // backward: a hand behind
        else
            c.mSupport = both ? StumbleSupport::KneeAndHand : StumbleSupport::Hand; // sideways: a hand out
        // A skilled fighter keeps the weapon hand up: a lone hand on the
        // weapon's side becomes the knee.
        if (c.mSupport == StumbleSupport::Hand && in.mWeaponDrawn && c.mHandSide == weaponSide
            && in.mWeaponControl >= s.mGuardControl)
        {
            c.mSupport = StumbleSupport::Knee;
            c.mKneeSide = weaponSide;
        }
        if (c.mSupport == StumbleSupport::Hand && !s.mHandAlone)
            c.mSupport = StumbleSupport::KneeAndHand;

        const float fatigue = std::clamp(in.mFatigue, 0.0f, 1.0f);
        const float control = std::clamp(in.mWeaponControl, 0.0f, 1.0f);
        const float slow = std::clamp(1.0f - in.mAgility / 100.0f, 0.0f, 1.0f);
        c.mDown = s.mDownTime * (c.mSupport == StumbleSupport::Hand ? s.mHandDownShare : 1.0f);
        c.mHold = (s.mHoldTime + s.mHoldTired * (1.0f - fatigue) + s.mHoldSevere * std::min(c.mSeverity - 1.0f, 1.0f))
            * (1.0f - s.mControlHold * control) * (in.mHealth < 0.4f ? s.mHurtHold : 1.0f);
        c.mPushUp = s.mPushTime + s.mPushSlow * slow + s.mPushTired * (1.0f - fatigue);
        const float v = std::clamp(s.mVariation, 0.0f, 0.5f);
        c.mDown *= 1.0f + v * jitter(in.mSeed, 2);
        c.mHold *= 1.0f + v * jitter(in.mSeed, 3);
        c.mPushUp *= 1.0f + v * jitter(in.mSeed, 4);
        c.mReach = 1.0f + v * jitter(in.mSeed, 5);

        // How far down: a soft loss dips, a hard one (fast along the fall,
        // or far off balance) goes fully down; a dip needs no contact.
        const JPH::Vec3 velocity = flat(in.mVelocity);
        const float speedShare
            = s.mFullDepthSpeed > 0.0f ? std::clamp(velocity.Dot(c.mDirection) / s.mFullDepthSpeed, 0.0f, 1.0f) : 1.0f;
        const float severeShare
            = s.mBothSeverity > 1.0f ? std::clamp((c.mSeverity - 1.0f) / (s.mBothSeverity - 1.0f), 0.0f, 1.0f) : 1.0f;
        const float dip = std::clamp(s.mDipShare, 0.0f, 1.0f);
        c.mDepthScale = in.mStaggerGaveUp ? 1.0f : dip + (1.0f - dip) * std::max(speedShare, severeShare);
        c.mNeedsContact = c.mDepthScale >= s.mContactDepth;
        if (!c.mNeedsContact && !s.mStartDips)
            return std::nullopt;
        if (!c.mNeedsContact)
            c.mHold *= c.mDepthScale; // a dip is brief
        else
            // A catch that must touch goes all the way down (trial 4: both
            // misses had depth 0.70-0.89 - the knee was sent only that share
            // of its way to the ground and could not touch).
            c.mDepthScale = 1.0f;

        // Where: the body's own travel over the down time leads both supports
        // (item 6's lead), the knee just ahead on its own side, the hand out
        // along the fall on its side.
        c.mLead = velocity * (c.mDown * std::max(0.0f, s.mLead));
        if (const float lead = c.mLead.Length(); lead > s.mMaxLead && s.mMaxLead >= 0.0f)
            c.mLead *= s.mMaxLead / lead;
        const JPH::Vec3 base = flat(in.mCenterOfMass) + c.mLead;
        // Each support on its own side of the body (the facing's right is +).
        const auto sideOf = [&](int side) { return rightward * (side == 1 ? 1.0f : -1.0f); };
        c.mKneePoint = base + c.mDirection * s.mKneeReach + sideOf(c.mKneeSide) * s.mKneeSide;
        c.mHandPoint = base + c.mDirection * (s.mHandReach * c.mReach) + sideOf(c.mHandSide) * s.mHandSide;
        return c;
    }

    void StumbleCatch::begin(const StumbleCatchChoice& choice, const StumbleCatchSettings& settings, float groundDrop)
    {
        mSettings = settings;
        mChoice = choice;
        mPhase = StumblePhase::Down;
        mPhaseTime = 0.0f;
        mTime = 0.0f;
        mDepth = 0.0f;
        mPushFrom = 1.0f;
        mContactTime = -1.0f;
        mBlowHold = 0.0f;
        mBroken = false;
        mMissed = false;
        const float drop = choice.knee() ? settings.mKneeDrop : settings.mHandDrop;
        // A hand reaches the ground by bending at the hips more than by
        // dropping (trial 5, 11-24 04:41: a 57 u hand drop sat the body down,
        // pelvis 13 u over the ground): a little deeper than 1.8 x only.
        const float most = choice.knee() ? 1.8f : 2.0f;
        mDropFull = groundDrop >= 0.0f ? std::clamp(groundDrop, 0.4f * drop, most * drop) : drop;
        mProbed = groundDrop >= 0.0f;
        mAtDepth = 0.0f;
    }

    void StumbleCatch::abort()
    {
        mPhase = StumblePhase::None;
        mDepth = 0.0f;
    }

    bool StumbleCatch::blow(float dv)
    {
        if (mPhase == StumblePhase::None || !(dv > 0.0f))
            return false;
        if (dv >= mSettings.mBreakDv)
        {
            mBroken = true;
            return true;
        }
        if (mPhase == StumblePhase::PushUp)
            return false;
        const float more = mSettings.mBlowHold * std::clamp(dv / std::max(mSettings.mBreakDv, 1.0f), 0.0f, 1.0f);
        mBlowHold = std::min(mSettings.mMaximumBlowHold, mBlowHold + more);
        return false;
    }

    StumbleCatchOutput StumbleCatch::finish(const char* outcome)
    {
        StumbleCatchOutput out;
        out.mToppleUpDot = mSettings.mToppleUpDot;
        out.mEnded = true;
        out.mOutcome = outcome;
        mPhase = StumblePhase::None;
        mDepth = 0.0f;
        return out;
    }

    StumbleCatchOutput StumbleCatch::step(float dt, bool supportTouching, float pelvisDrop)
    {
        StumbleCatchOutput out;
        out.mToppleUpDot = mSettings.mToppleUpDot;
        if (mPhase == StumblePhase::None)
            return out;
        if (mBroken)
            return finish("fell");
        mTime += dt;
        mPhaseTime += dt;
        if (mContactTime >= 0.0f)
            mContactTime += dt;
        else if (supportTouching && mChoice.mNeedsContact)
            mContactTime = 0.0f;
        const float down = std::max(mChoice.mDown, 1e-3f);
        switch (mPhase)
        {
            case StumblePhase::Down:
                if (!mChoice.mNeedsContact)
                {
                    // A dip: down on the clock.
                    mDepth = smooth(mPhaseTime / down);
                    if (mPhaseTime >= down)
                    {
                        mPhase = StumblePhase::Hold;
                        mPhaseTime = 0.0f;
                    }
                    break;
                }
            {
                // Down until the support is on the ground; without it the drop
                // goes on a little past its depth, but only while the pelvis
                // keeps up (trial 6: a lagging pelvis was handed 1.4 x and
                // then driven there), and then the catch has failed.
                const float asked = mDropFull * std::min(mDepth, 1.0f) * mChoice.mDepthScale;
                const bool following = pelvisDrop < 0.0f || asked < 4.0f
                    || pelvisDrop >= std::clamp(mSettings.mFollowShare, 0.0f, 1.0f) * asked;
                const float overshoot = std::max(mProbed ? std::min(mSettings.mProbedOvershoot, mSettings.mOvershoot)
                                                         : mSettings.mOvershoot,
                    1.0f);
                if (mPhaseTime <= down)
                    mDepth = smooth(mPhaseTime / down);
                else if (following)
                {
                    mDepth = std::min(overshoot, std::max(mDepth, 1.0f) + dt / down);
                    mAtDepth += dt;
                }
                if (mContactTime >= 0.0f)
                {
                    mPhase = StumblePhase::Hold;
                    mPhaseTime = 0.0f;
                }
                else if (mAtDepth >= std::max(mSettings.mDepthWait, dt)
                    || mPhaseTime >= std::max(down * std::max(mSettings.mDownTimeout, 1.0f), mSettings.mMinimumDownTimeout))
                {
                    // Missed: no knee or hand found the ground. The body rises
                    // again from where it got to; the catch never decides a
                    // fall itself (trial 2, 11-24 04:33: three missed hands
                    // became three falls of bodies still 35 deg from upright)
                    // - a body really going over is the topple's.
                    mMissed = true;
                    mPhase = StumblePhase::PushUp;
                    mPhaseTime = 0.0f;
                    mPushFrom = std::min(mDepth, 1.0f);
                }
                break;
            }
            case StumblePhase::Hold:
                // The depth stays where the support met the ground (an early
                // touch: higher ground; a late one: lower).
                if (mPhaseTime >= mChoice.mHold + mBlowHold)
                {
                    mPhase = StumblePhase::PushUp;
                    mPhaseTime = 0.0f;
                    mPushFrom = mDepth;
                }
                break;
            case StumblePhase::PushUp:
                mDepth = mPushFrom * (1.0f - smooth(mPhaseTime / std::max(mChoice.mPushUp, 1e-3f)));
                if (mPhaseTime >= mChoice.mPushUp)
                    return finish(mMissed ? "missed" : mChoice.mNeedsContact ? "up" : "dip");
                break;
            case StumblePhase::None:
                break;
        }
        out.mPhase = mPhase;
        // The depth the pose takes: the scale's share of the full drop.
        const float depth = mDepth * mChoice.mDepthScale;
        out.mDepth = depth;
        out.mDrop = mDropFull * depth;
        out.mHips = mChoice.mDirection * (mSettings.mHipsToward * mChoice.mReach * depth);
        out.mKneeDown = mChoice.knee() && mPhase != StumblePhase::PushUp;
        out.mHandReach = mChoice.hand()
            && (mPhase != StumblePhase::PushUp || mPhaseTime < mSettings.mHandRelease * mChoice.mPushUp);
        out.mToppleUpDot = std::min(mSettings.mHoldUpDot, mSettings.mToppleUpDot);
        out.mBodyLeads = true;
        // The root yields with the depth and comes back with the push up
        // only: the body is righted at the push up's pace.
        const float yield = std::clamp(
            mChoice.mSupport == StumbleSupport::Hand ? mSettings.mHandRootYield : mSettings.mRootYield, 0.0f, 1.0f);
        out.mRootStrength = 1.0f - (1.0f - yield) * std::min(depth, 1.0f);
        out.mStanceStrength
            = 1.0f - (1.0f - std::clamp(mSettings.mStanceYield, 0.0f, 1.0f)) * std::min(depth, 1.0f);
        out.mDirection = mChoice.mDirection;
        out.mTrunkLean = (mChoice.hand() ? mSettings.mHandTrunkLean : mSettings.mTrunkLean) * depth;
        out.mHeadUp = mSettings.mHeadUp * depth;
        out.mFreeArmOut = mSettings.mFreeArmOut * depth;
        // The supporting arm under load: stiff at the touch, the elbow
        // giving over the absorb window, straightening with the push up.
        if (mChoice.hand() && mContactTime >= 0.0f)
        {
            const float absorb = std::max(mSettings.mArmAbsorb, 1e-3f);
            const float k = std::clamp(mContactTime / absorb, 0.0f, 1.0f);
            out.mArmStiffness = mSettings.mArmImpact + (1.0f - mSettings.mArmImpact) * k;
            const float straighten = mPhase == StumblePhase::PushUp
                ? smooth(mPhaseTime / std::max(mSettings.mHandRelease * mChoice.mPushUp, 1e-3f))
                : 0.0f;
            out.mElbowBend = mSettings.mElbowGive * smooth(k) * (1.0f - straighten);
        }
        return out;
    }
}
