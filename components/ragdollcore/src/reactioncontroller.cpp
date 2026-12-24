#include <ragdollcore/reactioncontroller.hpp>

#include <ragdollcore/aithreat.hpp>
#include <ragdollcore/impulsereaction.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace RagdollCore
{
    namespace
    {
        float smooth(float x)
        {
            x = std::clamp(x, 0.0f, 1.0f);
            return x * x * (3.0f - 2.0f * x);
        }

        bool finite(JPH::Vec3Arg v)
        {
            return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
        }

        JPH::Vec3 unitOr(JPH::Vec3Arg v, JPH::Vec3Arg fallback)
        {
            return finite(v) && v.LengthSq() > 1e-12f ? v.Normalized() : fallback;
        }

        bool isHead(AnatomicalRegion region)
        {
            return region == AnatomicalRegion::Head || region == AnatomicalRegion::Neck;
        }

        bool isTrunk(AnatomicalRegion region)
        {
            return region == AnatomicalRegion::Chest || region == AnatomicalRegion::Abdomen
                || region == AnatomicalRegion::Pelvis;
        }

        bool isLow(AnatomicalRegion region)
        {
            return region == AnatomicalRegion::Abdomen || region == AnatomicalRegion::Pelvis;
        }

        // -1 none, 0 left, 1 right.
        int armSide(AnatomicalRegion region)
        {
            switch (region)
            {
                case AnatomicalRegion::LeftClavicle:
                case AnatomicalRegion::LeftUpperArm:
                case AnatomicalRegion::LeftForearm:
                case AnatomicalRegion::LeftHand:
                    return 0;
                case AnatomicalRegion::RightClavicle:
                case AnatomicalRegion::RightUpperArm:
                case AnatomicalRegion::RightForearm:
                case AnatomicalRegion::RightHand:
                    return 1;
                default:
                    return -1;
            }
        }

        int legSide(AnatomicalRegion region)
        {
            switch (region)
            {
                case AnatomicalRegion::LeftThigh:
                case AnatomicalRegion::LeftCalf:
                case AnatomicalRegion::LeftFoot:
                    return 0;
                case AnatomicalRegion::RightThigh:
                case AnatomicalRegion::RightCalf:
                case AnatomicalRegion::RightFoot:
                    return 1;
                default:
                    return -1;
            }
        }

        std::size_t channelIndex(BodyChannel channel)
        {
            return static_cast<std::size_t>(channel);
        }

        BodyChannel channelFor(AnatomicalRegion region)
        {
            if (isHead(region))
                return BodyChannel::Head;
            if (const int side = armSide(region); side >= 0)
                return side == 0 ? BodyChannel::LeftArm : BodyChannel::RightArm;
            if (const int side = legSide(region); side >= 0)
                return side == 0 ? BodyChannel::LeftLeg : BodyChannel::RightLeg;
            return BodyChannel::Trunk;
        }

        JPH::Vec3 clampLength(JPH::Vec3Arg v, float cap)
        {
            const float length = v.Length();
            return length > cap && length > 0.0f ? v * (cap / length) : JPH::Vec3(v);
        }
    }

    std::array<float, 2> staggerArmShares(int plannedSteps, JPH::Vec3Arg push, JPH::Vec3Arg facing)
    {
        if (plannedSteps <= 0)
            return { 0.0f, 0.0f };
        const JPH::Vec3 forward = JPH::Vec3(facing.GetX(), facing.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
        const JPH::Vec3 along = JPH::Vec3(push.GetX(), push.GetY(), 0.0f).NormalizedOr(forward);
        const float aside = along.Dot(right); // + the fall goes to the right
        // The arm away from the fall: the left on a fall to the right or
        // straight along the facing (it is also the free arm of an armed man).
        const std::size_t away = aside < -0.1f ? 1 : 0;
        std::array<float, 2> shares{ 0.0f, 0.0f };
        if (plannedSteps == 1)
            shares[away] = 0.6f + 0.4f * std::min(1.0f, std::abs(aside) / 0.7f);
        else
        {
            shares[away] = 1.0f;
            shares[1 - away] = 0.5f;
        }
        return shares;
    }

    float guardFlingScale(bool blocked, float cut)
    {
        if (!blocked || !std::isfinite(cut))
            return 1.0f;
        return 1.0f - std::clamp(cut, 0.0f, 1.0f);
    }

    GuardPushSettings parseGuardPush(const char* text)
    {
        GuardPushSettings settings;
        if (!text)
            return settings;
        float held = 0.0f;
        float side = 0.0f;
        const int read = std::sscanf(text, "%f,%f", &held, &side);
        if (read >= 1 && std::isfinite(held))
            settings.mHeldShare = std::clamp(held, 0.0f, 1.0f);
        if (read >= 2 && std::isfinite(side))
            settings.mSideShare = std::clamp(side, 0.0f, 1.0f);
        return settings;
    }

    float guardPushMomentum(float momentum, bool beaten, const GuardPushSettings& settings)
    {
        if (beaten || !(settings.mHeldShare > 0.0f))
            return momentum;
        return momentum * settings.mHeldShare;
    }

    JPH::Vec3 guardPushDirection(JPH::Vec3Arg travel, JPH::Vec3Arg right, bool beaten, const GuardPushSettings& settings)
    {
        if (!beaten || !(settings.mSideShare > 0.0f))
            return travel;
        const JPH::Vec3 side = JPH::Vec3(right.GetX(), right.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sZero());
        if (side.IsNearZero())
            return travel;
        const float flatLength = std::hypot(travel.GetX(), travel.GetY());
        // No heading (straight down or up, or none): straight to the right.
        if (flatLength < 1e-4f)
            return side * std::max(travel.Length(), 1.0f) * settings.mSideShare + travel * (1.0f - settings.mSideShare);
        const float from = std::atan2(travel.GetY(), travel.GetX());
        const float to = std::atan2(side.GetY(), side.GetX());
        float turn = to - from;
        while (turn > JPH::JPH_PI)
            turn -= 2.0f * JPH::JPH_PI;
        while (turn < -JPH::JPH_PI)
            turn += 2.0f * JPH::JPH_PI;
        const float heading = from + turn * settings.mSideShare;
        return JPH::Vec3(std::cos(heading) * flatLength, std::sin(heading) * flatLength, travel.GetZ());
    }

    GuardTierSettings parseGuardTier(const char* text)
    {
        GuardTierSettings settings;
        if (!text)
            return settings;
        float beaten = 0.0f;
        float held = 0.0f;
        const int read = std::sscanf(text, "%f,%f", &beaten, &held);
        if (read >= 1 && std::isfinite(beaten) && beaten >= 0.5f)
            settings.mBeaten = beaten >= 1.5f ? 2 : 1;
        settings.mHeld = read >= 2 && std::isfinite(held) && held > 0.0f;
        return settings;
    }

    ReactionTier beatenGuardTier(ReactionTier measured, int mode)
    {
        if (mode <= 0)
            return ReactionTier::Stagger;
        const int up = std::clamp(static_cast<int>(measured) + (mode == 1 ? 1 : 0),
            static_cast<int>(ReactionTier::Flinch), static_cast<int>(ReactionTier::Stagger));
        return static_cast<ReactionTier>(up);
    }

    const char* reactionTierName(ReactionTier tier)
    {
        switch (tier)
        {
            case ReactionTier::Absorb: return "absorb";
            case ReactionTier::Flinch: return "flinch";
            case ReactionTier::Stagger: return "stagger";
            case ReactionTier::Down: return "down";
        }
        return "absorb";
    }

    bool ReflexPose::any() const
    {
        const auto nonZero = [](JPH::Vec3Arg v) { return v.LengthSq() > 1e-8f; };
        return nonZero(mHead) || nonZero(mTrunk) || nonZero(mArm[0]) || nonZero(mArm[1]) || mArmsUp > 1e-4f
            || std::abs(mKneeBend[0]) > 1e-4f || std::abs(mKneeBend[1]) > 1e-4f;
    }

    BlowDisturbance blowDisturbance(JPH::Vec3Arg impulse, JPH::Vec3Arg leverFromCom, float totalMass,
        float partMass, JPH::Vec3Arg bodyForward, JPH::Vec3Arg bodyUp)
    {
        BlowDisturbance result;
        result.mBodyUp = unitOr(bodyUp, JPH::Vec3::sAxisZ());
        JPH::Vec3 forward = bodyForward - result.mBodyUp * bodyForward.Dot(result.mBodyUp);
        result.mBodyForward = unitOr(forward, JPH::Vec3::sAxisY());
        if (!finite(impulse) || !finite(leverFromCom))
            return result;
        if (std::isfinite(totalMass) && totalMass > 0.0f)
        {
            result.mComVelocityChange = impulse / totalMass;
            result.mBodyMass = totalMass;
        }
        result.mAngularMomentumChange = leverFromCom.Cross(impulse);
        if (std::isfinite(partMass) && partMass > 0.0f)
            result.mPartVelocityChange = impulse.Length() / partMass;
        return result;
    }

    void ReactionController::reset()
    {
        mTracks.clear();
        mLeakage = 1.0f;
        mSinceReflex = 1e9f;
        mReflexTier = ReactionTier::Absorb;
        mLastStaggerAttacker = 0;
        mSinceStagger = 1e9f;
        mLastStaggerSeverity = 0.0f;
        mFiltered = {};
        mPendingInterrupt = false;
        mBearingsLeft = 0.0f;
    }

    ReactionEvent ReactionController::onBlow(
        const Blow& blow, const BlowDisturbance& disturbance, const ReactionVictim& victim)
    {
        ReactionEvent event;
        event.mBlowId = blow.mId;
        const ReactionSettings& s = mSettings;
        const float toMetres = 1.0f / sReactionUnitsPerMetre;
        const JPH::Vec3 up = unitOr(disturbance.mBodyUp, JPH::Vec3::sAxisZ());
        const JPH::Vec3 forward = unitOr(disturbance.mBodyForward, JPH::Vec3::sAxisY());
        const JPH::Vec3 right = forward.Cross(up);
        const JPH::Vec3 dv = finite(disturbance.mComVelocityChange) ? disturbance.mComVelocityChange : JPH::Vec3::sZero();
        const float dvCom = dv.Length() * toMetres;
        float dvPart = std::isfinite(disturbance.mPartVelocityChange)
            ? std::max(0.0f, disturbance.mPartVelocityChange) * toMetres : 0.0f;
        // Bearings on: blunt blows concuss, and a tired or hurt body's
        // thresholds are lower.
        const bool bearings = s.mBearingsBase > 0.0f;
        const bool blunt = bearings && blow.mKind == BlowKind::Blunt;
        if (blunt)
            dvPart *= s.mBluntConcussion;
        else if (bearings && blow.mKind == BlowKind::Fist)
            dvPart *= 1.0f + (s.mBluntConcussion - 1.0f) * 0.85f;
        const auto share = [](float v) { return std::isfinite(v) ? std::clamp(v, 0.0f, 1.0f) : 1.0f; };
        const float poise = bearings
            ? s.mPoiseFloor + (1.0f - s.mPoiseFloor) * std::min(share(victim.mFatigue), share(victim.mHealth))
            : 1.0f;

        // Balance severity: the COM dv against the step threshold for its
        // direction (an ellipse: forward or backward, and sideways).
        const float along = dv.Dot(forward) * toMetres;
        const float across = dv.Dot(right) * toMetres;
        const float alongStep = along >= 0.0f ? s.mStepDvForward : s.mStepDvBack;
        event.mBalanceSeverity = std::sqrt((along / std::max(1e-3f, alongStep)) * (along / std::max(1e-3f, alongStep))
            + (across / std::max(1e-3f, s.mStepDvSide)) * (across / std::max(1e-3f, s.mStepDvSide)));
        event.mLocalSeverity = std::clamp(dvPart / std::max(1e-3f, s.mLocalStaggerDv), 0.0f, 1.0f);

        ReactionTier tier = ReactionTier::Absorb;
        // Balance V3 stage 5 (root-causes.md part 2 section 4: "one continuous
        // severity"): the severity from the impulse's effect on the capture
        // point and the trunk's spin, given the body's state, and the tier only
        // its label, so the reflex, give, recovery and every tier reader agree.
        // A blocked blow is the same impulse on the guard arm (the push already
        // read the brace): no guard cap, no beaten raise.
        const bool continuous = disturbance.mContinuous;
        if (continuous)
        {
            ImpulseState state;
            state.mSpeed = disturbance.mPriorSpeed;
            state.mStaggering = victim.mStaggering;
            state.mFatigue = victim.mFatigue;
            state.mHealth = victim.mHealth;
            const float concussScale = blunt ? s.mBluntConcussion
                : blow.mKind == BlowKind::Fist
                    ? (isHead(blow.mRegion) ? 1.08f * s.mBluntConcussion : 0.94f * s.mBluntConcussion)
                    : 1.0f;
            const float partDv = std::isfinite(disturbance.mPartVelocityChange)
                ? std::max(0.0f, disturbance.mPartVelocityChange) * concussScale : 0.0f;
            event.mSeverity = impulseSeverity(dv, disturbance.mAngularMomentumChange, disturbance.mBodyMass, partDv,
                isHead(blow.mRegion), state);
            const int index = severityTierIndex(event.mSeverity);
            tier = index >= 2 ? ReactionTier::Stagger : index == 1 ? ReactionTier::Flinch : ReactionTier::Absorb;
            event.mMeasuredTier = tier;
        }
        else
        {
        if (dvCom >= s.mFlinchDv * poise || dvPart >= s.mLocalFlinchDv * poise)
            tier = ReactionTier::Flinch;
        if (dvCom >= s.mStaggerDv * poise || (isHead(blow.mRegion) && dvPart >= s.mLocalStaggerDv * poise))
            tier = ReactionTier::Stagger;
        event.mMeasuredTier = tier;
        // A blocked or parried blow struck the guard: at most a flinch,
        // unless it beat the guard.
        if ((blow.mBlocked || blow.mParried) && !blow.mGuardBeaten && tier > ReactionTier::Flinch)
            tier = ReactionTier::Flinch;
        // A beaten guard (bearings on): the blow drove the guard into the
        // body - a stagger, whatever the push measured (RXN2_GUARD_TIER: the
        // measured tier one up).
        if (bearings && blow.mGuardBeaten)
            tier = beatenGuardTier(tier, s.mGuardTierBeaten);
        }
        // A blow that may not pass a tier (a spell's family: spellblow.hpp).
        if (blow.mTierCap >= 0 && static_cast<int>(tier) > blow.mTierCap)
            tier = static_cast<ReactionTier>(blow.mTierCap);
        event.mTier = tier;

        // Poise: this blow's reflex and interrupt at the current leakage;
        // the blow then drains it by its severity (light touches do not).
        event.mScale = mLeakage;
        if (tier >= ReactionTier::Flinch)
        {
            const float severity = continuous ? event.mSeverity
                                              : std::clamp(std::max(event.mLocalSeverity, event.mBalanceSeverity), 0.0f, 1.0f);
            mLeakage = std::max(s.mLeakageFloor, mLeakage * (1.0f - s.mLeakageReduction * severity));
        }

        // Debounce: a new reflex only after the gap, or a higher tier.
        if (tier >= ReactionTier::Flinch && !victim.mDown
            && (mSinceReflex >= s.mReflexGap || tier > mReflexTier))
        {
            event.mReflex = true;
            mSinceReflex = 0.0f;
            mReflexTier = tier;
        }

        // Interrupt: only the victim's own attack, only by a blow that beats
        // its poise. Committed swings (the cut, or past the wind-up share)
        // break only at Stagger; a stagger from the same attacker inside the
        // window needs a stronger blow.
        if (victim.mAttacking && tier >= ReactionTier::Flinch && event.mScale >= 0.4f)
        {
            ThreatInterruptInput interruptIn;
            interruptIn.mRank = victim.mThreatRank;
            interruptIn.mTierIndex = static_cast<int>(tier);
            interruptIn.mCutting = victim.mCutting;
            interruptIn.mWindShare = victim.mWindShare;
            interruptIn.mCommittedWindShare = s.mCommittedWindShare;
            interruptIn.mComDvMs = dvCom;
            interruptIn.mBalanceSeverity = event.mBalanceSeverity;
            interruptIn.mLocalSeverity = event.mLocalSeverity;
            interruptIn.mContinuousSeverity = continuous ? event.mSeverity : -1.0f;
            interruptIn.mHeadHit = isHead(blow.mRegion);
            interruptIn.mFatigue = victim.mFatigue;
            bool allowed = threatAllowsInterrupt(interruptIn);
            const float severity = continuous ? event.mSeverity : std::max(event.mLocalSeverity, event.mBalanceSeverity);
            if (allowed && tier == ReactionTier::Stagger && blow.mAttacker != 0 && blow.mAttacker == mLastStaggerAttacker
                && mSinceStagger < s.mStaggerWindow && severity <= mLastStaggerSeverity)
                allowed = false;
            event.mInterrupt = allowed;
            mPendingInterrupt = mPendingInterrupt || allowed;
            if (allowed && tier == ReactionTier::Stagger)
            {
                mLastStaggerAttacker = blow.mAttacker;
                mSinceStagger = 0.0f;
                mLastStaggerSeverity = severity;
            }
        }

        // Bearings: a stagger opens the window to get them back.
        if (bearings && tier >= ReactionTier::Stagger)
        {
            const float severity = continuous
                ? event.mSeverity
                : std::clamp(std::max(event.mLocalSeverity, event.mBalanceSeverity * 0.5f), 0.0f, 1.0f);
            float seconds = s.mBearingsBase + s.mBearingsPerSeverity * severity;
            seconds *= 1.0f + s.mBearingsTired * (1.0f - share(victim.mFatigue));
            seconds *= 1.0f + s.mBearingsHurt * (1.0f - share(victim.mHealth));
            if (blunt)
                seconds *= s.mBluntConcussion;
            else if (blow.mKind == BlowKind::Fist)
            {
                // Bare-hand punches still snap heads & trigger physical stagger steps,
                // without locking AI out of attacking for 0.65-0.85 s on every jab.
                // Scale by poise leakage (event.mScale) so rapid punch chains decay
                // instead of stunlocking armed opponents indefinitely.
                const float headFactor = isHead(blow.mRegion) ? 0.52f : 0.38f;
                seconds *= headFactor * std::clamp(event.mScale, 0.35f, 1.0f);
            }
            mBearingsLeft = std::max(mBearingsLeft, std::min(seconds, s.mBearingsMax));
        }
        // Injury (leg give-out): damage, not momentum, and not leakage - a
        // third deep cut takes the leg as surely as the first.
        if (legSide(blow.mRegion) >= 0 && s.mLegInjuryDamage > 0.0f && std::isfinite(blow.mDamage)
            && !blow.mBlocked && !blow.mParried)
            event.mInjury = std::clamp(blow.mDamage / s.mLegInjuryDamage, 0.0f, 1.0f);

        Track track;
        track.mBlowId = blow.mId;
        track.mInjury = event.mInjury;
        track.mAttacker = blow.mAttacker;
        track.mRegion = blow.mRegion;
        track.mTier = tier;
        track.mLocal = continuous ? event.mSeverity
                                  : std::max(event.mLocalSeverity, std::min(1.0f, event.mBalanceSeverity * 0.5f));
        track.mContinuous = continuous;
        track.mKnee = continuous && std::isfinite(disturbance.mKneeGive) ? std::clamp(disturbance.mKneeGive, 0.0f, 1.0f) : 0.0f;
        track.mScale = event.mScale;
        track.mReflex = event.mReflex;
        track.mBlocked = blow.mBlocked;
        track.mGuardBeaten = blow.mGuardBeaten;
        track.mDirection = unitOr(blow.mDirection, -forward);
        track.mBodyDirection = JPH::Vec3(track.mDirection.Dot(right), track.mDirection.Dot(forward), track.mDirection.Dot(up));
        const JPH::Vec3 spin = finite(disturbance.mAngularMomentumChange) ? disturbance.mAngularMomentumChange
                                                                           : JPH::Vec3::sZero();
        track.mWorldSpin = unitOr(spin, JPH::Vec3::sZero());
        track.mSpin = JPH::Vec3(track.mWorldSpin.Dot(right), track.mWorldSpin.Dot(forward), track.mWorldSpin.Dot(up));
        // Tracks are few (overlapping blows); the oldest goes first.
        if (mTracks.size() >= 8)
            mTracks.erase(mTracks.begin());
        mTracks.push_back(track);
        return event;
    }

    float ReactionController::envelope(float age, float onset, float hold, float release) const
    {
        const float t = age - onset;
        if (t <= 0.0f)
            return 0.0f;
        const float rise = std::max(1e-3f, mSettings.mReflexRise);
        if (t < rise)
            return smooth(t / rise);
        if (t < rise + hold)
            return 1.0f;
        return 1.0f - smooth((t - rise - hold) / std::max(1e-3f, release > 0.0f ? release : mSettings.mReflexRelease));
    }

    float ReactionController::legWeaknessTime(const Track& track) const
    {
        const ReactionSettings& s = mSettings;
        return s.mLegWeaknessTime + (std::max(s.mLegGiveOutTime, s.mLegWeaknessTime) - s.mLegWeaknessTime) * track.mInjury;
    }

    float ReactionController::lifetime(const Track& track) const
    {
        const ReactionSettings& s = mSettings;
        const float give = s.mGiveHold + s.mGiveRamp;
        const float reflex = s.mArmOnset + s.mReflexRise + std::max({ s.mReflexHold, s.mArmFlingHold, s.mArmsUpHold })
            + std::max(s.mReflexRelease, s.mTrunkRelease);
        const float leg = s.mLegWeaknessDelay + legWeaknessTime(track) + 0.1f;
        return std::max({ give * (track.mContinuous ? 1.5f : 1.0f), track.mReflex || track.mKnee > 0.0f ? reflex : 0.0f,
            legSide(track.mRegion) >= 0 ? leg : 0.0f,
            s.mUnsnapInterval + 0.05f });
    }

    ReactionStepOutput ReactionController::step(float dt, const ReactionVictim& victim)
    {
        ReactionStepOutput out;
        out.mTorqueScale.fill(1.0f);
        if (!std::isfinite(dt) || dt < 0.0f)
            dt = 0.0f;
        const ReactionSettings& s = mSettings;
        mLeakage = std::min(1.0f, mLeakage + s.mLeakageRecovery * dt);
        mSinceReflex += dt;
        // Bearings: busy, legs and neck loose while they last.
        if (mBearingsLeft > 0.0f && !victim.mDown)
        {
            out.mWeaponArmBusy = true;
            for (const BodyChannel leg : { BodyChannel::LeftLeg, BodyChannel::RightLeg })
            {
                float& scale = out.mTorqueScale[channelIndex(leg)];
                scale = std::min(scale, s.mBearingsLegs);
            }
            float& neck = out.mTorqueScale[channelIndex(BodyChannel::Head)];
            neck = std::min(neck, s.mBearingsNeck);
        }
        out.mBearings = mBearingsLeft;
        mBearingsLeft = std::max(0.0f, mBearingsLeft - dt);
        mSinceStagger += dt;

        ReflexPose target;
        std::array<float, 2> giveOutKnee{ 0.0f, 0.0f }; // the knee of a leg giving out (a floor, not a reflex)
        const JPH::Vec3 upBody = JPH::Vec3::sAxisZ();
        for (Track& track : mTracks)
        {
            // Snaps: once at the contact, the reverse at the interval.
            const JPH::Vec3 topAlong = JPH::Vec3::sAxisZ().Cross(track.mDirection); // world: tips the top along the blow
            const float snapScale = track.mLocal * track.mScale;
            const bool headBlow = isHead(track.mRegion);
            const bool legBlow = legSide(track.mRegion) >= 0;
            if (!track.mSnapped)
            {
                track.mSnapped = true;
                if (!legBlow && !victim.mDown)
                {
                    out.mTrunkSnap += topAlong * (s.mSnapTrunk * snapScale * (headBlow ? 0.4f : 1.0f));
                    out.mHeadSnap += topAlong * (s.mSnapHead * snapScale * (headBlow ? 1.0f : 0.25f));
                }
            }
            else if (!track.mUnsnapped && track.mAge >= s.mUnsnapInterval)
            {
                track.mUnsnapped = true;
                if (!legBlow && !victim.mDown && track.mLocal >= 0.6f)
                {
                    out.mTrunkSnap -= topAlong * (s.mSnapTrunk * snapScale * (headBlow ? 0.4f : 1.0f) * s.mUnsnapRatio);
                    out.mHeadSnap -= topAlong * (s.mSnapHead * snapScale * (headBlow ? 1.0f : 0.25f) * s.mUnsnapRatio);
                }
            }

            // Impact give: the struck channel softens, holds, recovers, and
            // spreads partial give to neighbouring channels so heavy hits bend
            // naturally instead of pivoting the whole body like a plank.
            // During staggers keep a higher floor (0.5) so limbs yield without
            // collapsing the stepping stance.
            if (!victim.mDown)
            {
                const float rawFloor = s.mGiveFloorLight + (s.mGiveFloorHeavy - s.mGiveFloorLight) * track.mLocal;
                const float floor = victim.mStaggering ? std::max(0.50f, rawFloor) : rawFloor;
                const float hold = s.mGiveHold * track.mLocal;
                // Stage 5: the recovery from the give lasts longer the more severe
                // the blow (x0.5 at none, x1.5 at full; today's at 0.5).
                const float ramp = s.mGiveRamp * (track.mContinuous ? 0.5f + track.mLocal : 1.0f);
                const float give = track.mAge < hold
                    ? floor : floor + (1.0f - floor) * smooth((track.mAge - hold) / std::max(1e-3f, ramp));
                const BodyChannel channel = channelFor(track.mRegion);
                float& scale = out.mTorqueScale[channelIndex(channel)];
                scale = std::min(scale, give);
                // Spread partial compliance along the kinematic chain on heavy
                // stagger hits (PuppetMaster pattern) so staggers bend instead
                // of pivoting like a plank while keeping light arm flinches isolated.
                if (track.mTier >= ReactionTier::Stagger)
                {
                    const float spreadTrunk = 1.0f - 0.45f * (1.0f - give);
                    const float spreadChild = 1.0f - 0.35f * (1.0f - give);
                    if (channel == BodyChannel::LeftArm || channel == BodyChannel::RightArm || channel == BodyChannel::Head)
                    {
                        float& trunk = out.mTorqueScale[channelIndex(BodyChannel::Trunk)];
                        trunk = std::min(trunk, spreadTrunk);
                    }
                    else if (channel == BodyChannel::Trunk)
                    {
                        for (const BodyChannel child : { BodyChannel::Head, BodyChannel::LeftArm, BodyChannel::RightArm })
                        {
                            float& c = out.mTorqueScale[channelIndex(child)];
                            c = std::min(c, spreadChild);
                        }
                    }
                }
                if (headBlow)
                {
                    const float neckFloor = victim.mStaggering ? std::max(0.45f, s.mNeckGiveFloor) : s.mNeckGiveFloor;
                    const float neck = neckFloor + (1.0f - neckFloor)
                        * smooth((track.mAge - hold) / std::max(1e-3f, s.mGiveRamp));
                    float& head = out.mTorqueScale[channelIndex(BodyChannel::Head)];
                    head = std::min(head, track.mAge < hold ? neckFloor : neck);
                }
            }
            // A struck leg loses strength for a while after a delay; an
            // injured one gives out (weaker, longer, the knee going), eased
            // back over the window's last third.
            if (const int side = legSide(track.mRegion);
                side >= 0 && (track.mTier >= ReactionTier::Flinch || track.mInjury > 0.0f))
            {
                const float t = track.mAge - s.mLegWeaknessDelay;
                const float window = legWeaknessTime(track);
                if (t >= 0.0f && t < window)
                {
                    const float weakness = s.mLegWeakness + (s.mLegGiveOutWeakness - s.mLegWeakness) * track.mInjury;
                    const float release = smooth((t - 0.67f * window) / std::max(1e-3f, 0.33f * window));
                    // (Uninjured: the flat weakness of before.)
                    const float e = track.mInjury > 0.0f ? smooth(t / 0.08f) * (1.0f - release) : 1.0f;
                    float& scale = out.mTorqueScale[channelIndex(side == 0 ? BodyChannel::LeftLeg : BodyChannel::RightLeg)];
                    scale = std::min(scale, 1.0f + (weakness - 1.0f) * e);
                    if (track.mInjury > 0.0f && !victim.mDown)
                    {
                        auto& giveOut = out.mLegGiveOut[static_cast<std::size_t>(side)];
                        giveOut = std::max(giveOut, track.mInjury * e);
                        auto& knee = giveOutKnee[static_cast<std::size_t>(side)];
                        knee = std::max(knee, s.mLegGiveOutKnee * track.mInjury * e);
                    }
                }
            }

            // Reflexes by region, in the body frame.
            if (track.mReflex && !victim.mDown)
            {
                // Stage 5: the reflex's size follows the severity continuously
                // (about today's flinch at the flinch label, full at the stagger label).
                const float k = track.mScale
                    * (track.mContinuous ? std::min(1.0f, 0.25f + 1.25f * track.mLocal)
                            : track.mTier >= ReactionTier::Stagger ? 1.0f : 0.5f + 0.5f * track.mLocal);
                const float e = envelope(track.mAge, s.mReflexOnset, s.mReflexHold);
                const float eArm = envelope(track.mAge, s.mArmOnset, s.mArmsUpHold);
                const JPH::Vec3 away = upBody.Cross(track.mBodyDirection); // tips the top along the blow
                if (headBlow)
                {
                    target.mHead += away * (s.mHeadAway * k * e);
                    if (track.mLocal >= 0.4f && track.mTier >= ReactionTier::Flinch && track.mTier >= s.mArmsUpTier)
                        target.mArmsUp = std::max(target.mArmsUp, k * eArm);
                }
                else if (isTrunk(track.mRegion) || track.mRegion == AnatomicalRegion::Unknown)
                {
                    const float eTrunk = envelope(track.mAge, s.mReflexOnset, s.mReflexHold, s.mTrunkRelease);
                    // Low: fold over the blow; high: drive back with a curled forward pain hunch.
                    target.mTrunk += away * ((isLow(track.mRegion) ? -1.0f : 1.0f) * s.mTrunkFold * k * eTrunk);
                    target.mTrunk += JPH::Vec3(-0.10f * k * eTrunk, 0.0f, track.mSpin.GetZ() * s.mTrunkTurn * k * eTrunk);
                    target.mHead += away * (0.22f * s.mHeadAway * k * eTrunk) + JPH::Vec3(-0.07f * k * eTrunk, 0.0f, 0.0f);
                    if (track.mTier >= ReactionTier::Stagger)
                        for (float& knee : target.mKneeBend)
                            knee += 0.16f * k * eTrunk;
                }
                else if (const int side = armSide(track.mRegion); side >= 0)
                {
                    const float fling = envelope(track.mAge, s.mArmOnset - 0.02f, s.mArmFlingHold);
                    const bool beatenFull = track.mGuardBeaten && s.mBeatenGuardFullFling;
                    const float flingScale = beatenFull ? 1.20f : guardFlingScale(track.mBlocked, s.mGuardFlingCut);
                    target.mArm[static_cast<std::size_t>(side)] += away * (s.mArmFling * k * fling * flingScale);
                    if (beatenFull)
                        target.mTrunk += away * (0.42f * s.mTrunkFold * k * e);
                    target.mTrunk += JPH::Vec3(0.0f, 0.0f, track.mSpin.GetZ()) * (0.5f * s.mTrunkTurn * k * e);
                    if (side == 1 && fling > 0.1f)
                        out.mWeaponArmBusy = true;
                }
                else if (const int side = legSide(track.mRegion); side >= 0)
                    target.mKneeBend[static_cast<std::size_t>(side)] += s.mKneeBend * k * e;
                if (track.mTier >= ReactionTier::Stagger && e > 0.1f)
                    out.mWeaponArmBusy = true;
            }
            // Stage 5 (root-causes.md 2:01.4, "downward chops lose their push"):
            // a blow's downward part bends both knees briefly instead of pushing
            // into the floor; with or without a reflex of its own.
            if (track.mKnee > 0.0f && !victim.mDown)
            {
                const float e = envelope(track.mAge, s.mReflexOnset, s.mReflexHold);
                for (float& knee : target.mKneeBend)
                    knee += s.mKneeBend * track.mKnee * e;
            }
            const float age = track.mAge;
            if (track.mReflex && age < lifetime(track))
                out.mTier = std::max(out.mTier, track.mTier);
            if (victim.mDown && track.mInjury > 0.0f && track.mAge >= s.mLegWeaknessDelay)
                track.mAge += dt * 0.15f; // preserve leg-injury limp until the fighter stands back up
            else
                track.mAge += dt;
        }
        std::erase_if(mTracks, [&](const Track& track) { return track.mAge > lifetime(track); });

        // Caps, then the output filter (overlapping blows must not twitch).
        target.mHead = clampLength(target.mHead, 1.2f * s.mHeadAway);
        target.mTrunk = clampLength(target.mTrunk, 1.2f * (s.mTrunkFold + s.mTrunkTurn));
        for (auto& arm : target.mArm)
            arm = clampLength(arm, 1.2f * s.mArmFling);
        target.mArmsUp = std::clamp(target.mArmsUp, 0.0f, 1.0f);
        for (std::size_t i = 0; i < 2; ++i)
            target.mKneeBend[i] = std::max(std::clamp(target.mKneeBend[i], 0.0f, 1.2f * s.mKneeBend), giveOutKnee[i]);
        const float a = std::clamp(s.mFilter, 0.0f, 1.0f);
        mFiltered.mHead += (target.mHead - mFiltered.mHead) * a;
        mFiltered.mTrunk += (target.mTrunk - mFiltered.mTrunk) * a;
        for (std::size_t i = 0; i < 2; ++i)
        {
            mFiltered.mArm[i] += (target.mArm[i] - mFiltered.mArm[i]) * a;
            mFiltered.mKneeBend[i] += (target.mKneeBend[i] - mFiltered.mKneeBend[i]) * a;
        }
        mFiltered.mArmsUp += (target.mArmsUp - mFiltered.mArmsUp) * a;
        out.mReflex = mFiltered;
        out.mHeadSnap = clampLength(out.mHeadSnap, s.mHeadSpinCap);
        out.mLeakage = mLeakage;
        out.mInterrupt = mPendingInterrupt;
        mPendingInterrupt = false;
        return out;
    }
}
