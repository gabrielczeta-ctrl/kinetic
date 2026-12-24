#include <ragdollcore/spellblow.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace RagdollCore
{
    namespace
    {
        float finiteOr(float value, float fallback)
        {
            return std::isfinite(value) ? value : fallback;
        }

        std::size_t familyIndex(SpellFamily family)
        {
            switch (family)
            {
                case SpellFamily::Fire: return 0;
                case SpellFamily::Frost: return 1;
                case SpellFamily::Shock: return 2;
                case SpellFamily::Harm: return 3;
                case SpellFamily::None: break;
            }
            return 4;
        }
    }

    const char* spellFamilyName(SpellFamily family)
    {
        switch (family)
        {
            case SpellFamily::None: return "none";
            case SpellFamily::Fire: return "fire";
            case SpellFamily::Frost: return "frost";
            case SpellFamily::Shock: return "shock";
            case SpellFamily::Harm: return "harm";
        }
        return "none";
    }

    SpellBlowSettings spellBlowSettings()
    {
        SpellBlowSettings s;
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_BLOW"))
        {
            float speed = 0.0f, most = s.mMostSpeed;
            const int read = std::sscanf(text, "%f,%f", &speed, &most);
            if (read >= 1)
                s.mSpeedPerPoint = std::max(0.0f, finiteOr(speed, 0.0f));
            if (read >= 2)
                s.mMostSpeed = std::max(0.0f, finiteOr(most, s.mMostSpeed));
        }
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_BLOW_SHARE"))
        {
            std::array<float, 4> share = s.mShare;
            const int read = std::sscanf(text, "%f,%f,%f,%f", &share[0], &share[1], &share[2], &share[3]);
            for (int i = 0; i < read && i < 4; ++i)
                s.mShare[static_cast<std::size_t>(i)] = std::max(0.0f, finiteOr(share[static_cast<std::size_t>(i)], 0.0f));
        }
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_BLOW_GIVE"))
        {
            float shock = s.mShockGive, frost = s.mFrostGive;
            const int read = std::sscanf(text, "%f,%f", &shock, &frost);
            if (read >= 1)
                s.mShockGive = std::max(0.0f, finiteOr(shock, 0.0f));
            if (read >= 2)
                s.mFrostGive = std::max(0.0f, finiteOr(frost, 0.0f));
        }
        return s;
    }

    ReactionTier spellTierCap(SpellFamily family)
    {
        switch (family)
        {
            case SpellFamily::Fire:
            case SpellFamily::Frost: return ReactionTier::Stagger;
            case SpellFamily::Shock:
            case SpellFamily::Harm: return ReactionTier::Flinch;
            case SpellFamily::None: break;
        }
        return ReactionTier::Absorb;
    }

    SpellBlowShape spellBlowShape(const SpellBlowInput& input, const SpellBlowSettings& settings)
    {
        SpellBlowShape out;
        const std::size_t index = familyIndex(input.mFamily);
        const float magnitude = std::max(0.0f, finiteOr(input.mMagnitude, 0.0f));
        const float falloff = std::clamp(finiteOr(input.mFalloff, 0.0f), 0.0f, 1.0f);
        if (!settings.on() || index >= settings.mShare.size() || magnitude <= 0.0f || falloff <= 0.0f)
            return out;
        const float share = settings.mShare[index];
        out.mFamily = input.mFamily;
        out.mApproachSpeed = std::min(settings.mMostSpeed, magnitude * share * falloff * settings.mSpeedPerPoint);
        out.mReactionShare = share * falloff;
        out.mDamage = magnitude * falloff;
        out.mEffectivePower = magnitude * share * falloff;
        out.mTierCap = spellTierCap(input.mFamily);
        if (input.mFamily == SpellFamily::Shock)
            out.mGive = settings.mShockGive * falloff;
        else if (input.mFamily == SpellFamily::Frost)
            out.mGive = settings.mFrostGive * falloff;
        return out;
    }

    void mergeSpellBlow(SpellBlowShape& into, const SpellBlowShape& add, const SpellBlowSettings& settings)
    {
        if (add.mFamily == SpellFamily::None)
            return;
        if (into.mFamily == SpellFamily::None || add.mApproachSpeed > into.mApproachSpeed)
            into.mFamily = add.mFamily;
        into.mApproachSpeed = std::min(settings.mMostSpeed, into.mApproachSpeed + add.mApproachSpeed);
        into.mReactionShare = std::max(into.mReactionShare, add.mReactionShare);
        into.mDamage += add.mDamage;
        into.mEffectivePower += add.mEffectivePower;
        into.mTierCap = std::max(into.mTierCap, add.mTierCap);
        into.mGive = std::max(into.mGive, add.mGive);
    }

    float spellBlastVelocity(const SpellBlowShape& shape, const SpellBlowSettings& settings,
        float maxBlastCap, bool shieldBurst) noexcept
    {
        if (!settings.on() || shape.mFamily == SpellFamily::None || !(shape.mApproachSpeed > 0.0f)
            || !(maxBlastCap > 0.0f))
            return 0.0f;
        const float tuningScale = std::max(0.0f, finiteOr(settings.mSpeedPerPoint, 0.0f)) / 1200.0f;
        const float power = shape.mEffectivePower > 0.0f
            ? shape.mEffectivePower
            : (shape.mApproachSpeed / std::max(settings.mSpeedPerPoint, 1.0f));
        const float eff = std::max(0.0f, finiteOr(power, 0.0f)) * tuningScale;
        if (!(eff > 0.0f))
            return 0.0f;
        const float rawDv = 24.0f * std::pow(eff, 0.70f);
        const float capped = std::clamp(rawDv, 0.0f, finiteOr(maxBlastCap, 0.0f));
        return capped * (shieldBurst ? 0.35f : 1.0f);
    }

    float spellBurstFalloff(float distance, float radius)
    {
        if (!(radius > 0.0f) || !std::isfinite(radius))
            return 1.0f;
        if (!std::isfinite(distance))
            return 0.0f;
        return std::clamp(1.0f - std::max(0.0f, distance) / radius, 0.0f, 1.0f);
    }

    SpellCastSettings spellCastSettings()
    {
        SpellCastSettings s;
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_SPOIL"))
            s.mSpoilSeverity = std::max(0.0f, finiteOr(static_cast<float>(std::atof(text)), 0.0f));
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_DOWN"))
            s.mNoCastDown = std::atof(text) != 0.0;
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_HAND"))
        {
            float gain = 0.0f, arm = s.mArmLength, most = s.mMostThrowDegrees, band = s.mErrorDeadBand;
            const int read = std::sscanf(text, "%f,%f,%f,%f", &gain, &arm, &most, &band);
            if (read >= 1)
                s.mAimGain = std::max(0.0f, finiteOr(gain, 0.0f));
            if (read >= 2 && std::isfinite(arm) && arm > 1.0f)
                s.mArmLength = arm;
            if (read >= 3 && std::isfinite(most))
                s.mMostThrowDegrees = std::clamp(most, 0.0f, 89.0f);
            if (read >= 4 && std::isfinite(band))
                s.mErrorDeadBand = std::max(0.0f, band);
        }
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_TOUCH"))
            s.mTouchReach = std::max(0.0f, finiteOr(static_cast<float>(std::atof(text)), 0.0f));
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_SHIELD"))
        {
            float on = 0.0f, radius = s.mShieldRadius, back = s.mShieldLookBack;
            const int read = std::sscanf(text, "%f,%f,%f", &on, &radius, &back);
            s.mShieldBurst = read >= 1 && on != 0.0f;
            if (read >= 2 && std::isfinite(radius))
                s.mShieldRadius = std::max(0.0f, radius);
            if (read >= 3 && std::isfinite(back))
                s.mShieldLookBack = std::max(0.0f, back);
        }
        return s;
    }

    bool spellCastSpoiled(ReactionTier tier, float balanceSeverity, bool fell, const SpellCastSettings& settings)
    {
        if (!(settings.mSpoilSeverity > 0.0f))
            return false;
        if (fell || tier >= ReactionTier::Down)
            return true;
        return std::isfinite(balanceSeverity) && balanceSeverity >= settings.mSpoilSeverity;
    }

    JPH::Vec3 spellThrownAim(JPH::Vec3Arg origin, JPH::Vec3Arg aimPoint, JPH::Vec3Arg handError,
        const SpellCastSettings& settings)
    {
        const JPH::Vec3 line = aimPoint - origin;
        const JPH::Vec3 aim = line.NormalizedOr(JPH::Vec3::sAxisY());
        if (!(settings.mAimGain > 0.0f) || !(settings.mArmLength > 0.0f) || handError.IsNaN())
            return aim;
        // The error across the aim line turns it; along the line it only
        // moves the start.
        const JPH::Vec3 across = handError - aim * handError.Dot(aim);
        const float size = across.Length();
        // Only what a blow added beyond the hand's ordinary trail counts.
        const float beyond = size - std::max(0.0f, settings.mErrorDeadBand);
        if (!(size > 1e-3f) || !std::isfinite(size) || !(beyond > 0.0f))
            return aim;
        const float most = settings.mMostThrowDegrees * 3.14159265f / 180.0f;
        const float angle = std::min(most, std::atan(beyond * settings.mAimGain / settings.mArmLength));
        return (aim * std::cos(angle) + (across / size) * std::sin(angle)).NormalizedOr(aim);
    }

    bool spellPathMeetsShield(JPH::Vec3Arg hitPoint, JPH::Vec3Arg travel, JPH::Vec3Arg shieldCentre, float radius,
        float lookBack)
    {
        if (!(radius > 0.0f) || !(lookBack >= 0.0f) || travel.IsNearZero())
            return false;
        const JPH::Vec3 along = travel.Normalized();
        const JPH::Vec3 start = hitPoint - along * lookBack;
        const float u = lookBack > 0.0f ? std::clamp((shieldCentre - start).Dot(along), 0.0f, lookBack) : 0.0f;
        const JPH::Vec3 nearest = start + along * u;
        return (shieldCentre - nearest).Length() <= radius;
    }

    float spellHitMoveHold(float totalBlastDv, float give, bool blocked, bool felled)
    {
        if (blocked || felled)
            return 0.0f;
        const float dv = std::max(0.0f, finiteOr(totalBlastDv, 0.0f));
        const float g = std::max(0.0f, finiteOr(give, 0.0f));
        if (!(dv >= 18.0f || g >= 0.25f))
            return 0.0f;
        const float blastShare = std::clamp(dv / 200.0f, 0.0f, 1.0f);
        const float shockShare = std::clamp(g, 0.0f, 1.0f);
        return 0.36f + 0.42f * std::max(blastShare, 0.85f * shockShare);
    }

    float spellStandingWaveShare(AnatomicalRegion region)
    {
        switch (region)
        {
            case AnatomicalRegion::LeftFoot:
            case AnatomicalRegion::RightFoot:
                return 0.0f;
            case AnatomicalRegion::LeftCalf:
            case AnatomicalRegion::RightCalf:
                return 0.25f;
            case AnatomicalRegion::LeftThigh:
            case AnatomicalRegion::RightThigh:
                return 0.65f;
            default:
                return 1.0f;
        }
    }

    void stepSpellKnockdownImmunity(float& immunitySeconds, bool downOrRising, float dt) noexcept
    {
        if (!(immunitySeconds > 0.0f) || !std::isfinite(immunitySeconds))
        {
            immunitySeconds = 0.0f;
            return;
        }
        if (downOrRising)
        {
            immunitySeconds = sSpellKnockdownImmunitySeconds;
            return;
        }
        if (std::isfinite(dt) && dt > 0.0f)
            immunitySeconds = std::max(0.0f, immunitySeconds - dt);
    }

    ElementalMotorEffect evaluateElementalMotorEffect(
        SpellFamily family, float magnitude, float falloff, bool blocked) noexcept
    {
        ElementalMotorEffect out;
        const float mag = std::max(0.0f, finiteOr(magnitude, 0.0f));
        const float fo = std::clamp(finiteOr(falloff, 0.0f), 0.0f, 1.0f);
        const float effective = mag * fo;
        if (family == SpellFamily::None || !(effective > 0.0f))
            return out;

        out.mFamily = family;
        const float s = std::clamp(effective / 45.0f, 0.18f, 1.0f);
        const float highTier = std::clamp((effective - 45.0f) / 105.0f, 0.0f, 1.0f);
        out.mStrength = blocked ? s * 0.30f : s;

        switch (family)
        {
            case SpellFamily::Fire:
                out.mDuration = (0.36f + 0.24f * s) * (blocked ? 0.40f : 1.0f);
                out.mTrunkPitchRad = -(0.28f + 0.26f * s) * (blocked ? 0.35f : 1.0f);
                out.mHeadPitchRad = -(0.22f + 0.18f * s) * (blocked ? 0.35f : 1.0f);
                out.mArmsUp = blocked ? 0.0f : (0.50f + 0.45f * s);
                out.mMaxBlastDv = blocked ? 180.0f : (520.0f + 200.0f * highTier);
                out.mMaxVerticalPop = blocked ? 60.0f : (230.0f + 45.0f * highTier);
                out.mLiftRatio = blocked ? 0.04f : 0.28f;
                out.mFellThresholdNpc = 285.0f;
                out.mFellThresholdPlayer = 410.0f;
                break;

            case SpellFamily::Shock:
                out.mDuration = (0.42f + 0.32f * s) * (blocked ? 0.40f : 1.0f);
                out.mReleaseTailSeconds = blocked ? 0.0f : 0.18f;
                out.mUpperTorqueScale = blocked ? 1.08f : (1.25f + 0.15f * s);
                out.mLegTorqueScale = blocked ? 1.0f : (1.15f + 0.15f * s);
                out.mSpringScale = blocked ? 1.10f : (1.30f + 0.15f * s);
                out.mDampingScale = blocked ? 1.05f : 1.15f;
                // Strictly <= 12 Hz (10 Hz = 6 ticks/cycle at 60 Hz) so Jolt resolves crisp spasms.
                out.mSpasmHz = 10.0f;
                out.mSpasmAmplitude = (3.8f + 4.8f * s) * (blocked ? 0.30f : 1.0f);
                out.mTrunkPitchRad = -(0.22f + 0.18f * s) * (blocked ? 0.30f : 1.0f);
                out.mHeadPitchRad = -(0.25f + 0.18f * s) * (blocked ? 0.30f : 1.0f);
                out.mKneeBuckleRad = blocked ? 0.0f : (0.50f + 0.30f * s);
                out.mArmsUp = blocked ? 0.0f : (0.45f + 0.30f * s);
                out.mMaxBlastDv = blocked ? 90.0f : (220.0f + 80.0f * highTier);
                out.mMaxVerticalPop = 90.0f;
                out.mLiftRatio = 0.05f;
                out.mFellThresholdNpc = 340.0f;
                out.mFellThresholdPlayer = 460.0f;
                break;

            case SpellFamily::Frost:
                out.mDuration = (0.80f + 0.70f * s) * (blocked ? 0.40f : 1.0f);
                out.mUpperTorqueScale = blocked ? 0.90f : (0.72f - 0.14f * s);
                out.mLegTorqueScale = blocked ? 0.95f : (0.78f - 0.14f * s);
                out.mSpringScale = blocked ? 0.90f : (0.72f - 0.14f * s);
                out.mDampingScale = blocked ? 1.20f : (1.65f + 0.45f * s);
                out.mFootFrictionScale = blocked ? 1.0f : (0.42f - 0.14f * s);
                out.mSpasmHz = 6.0f;
                out.mSpasmAmplitude = (1.4f + 1.6f * s) * (blocked ? 0.25f : 1.0f);
                out.mTrunkPitchRad = (0.24f + 0.20f * s) * (blocked ? 0.30f : 1.0f);
                out.mHeadPitchRad = (0.18f + 0.12f * s) * (blocked ? 0.30f : 1.0f);
                out.mArmsUp = blocked ? 0.0f : (0.35f + 0.25f * s);
                out.mMaxBlastDv = blocked ? 140.0f : (380.0f + 130.0f * highTier);
                out.mMaxVerticalPop = 140.0f;
                out.mLiftRatio = blocked ? 0.04f : 0.14f;
                out.mFellThresholdNpc = 340.0f;
                out.mFellThresholdPlayer = 460.0f;
                break;

            case SpellFamily::Harm:
                out.mDuration = (0.50f + 0.45f * s) * (blocked ? 0.35f : 1.0f);
                out.mUpperTorqueScale = blocked ? 0.90f : (0.62f - 0.16f * s);
                out.mLegTorqueScale = blocked ? 1.0f : (0.42f - 0.16f * s);
                out.mSpringScale = blocked ? 0.92f : 0.70f;
                out.mDampingScale = 1.20f;
                out.mTrunkPitchRad = (0.40f + 0.28f * s) * (blocked ? 0.25f : 1.0f);
                out.mHeadPitchRad = (0.30f + 0.18f * s) * (blocked ? 0.25f : 1.0f);
                out.mKneeBuckleRad = blocked ? 0.0f : (0.55f + 0.45f * s);
                out.mArmsUp = blocked ? 0.0f : (0.45f + 0.30f * s);
                out.mMaxBlastDv = blocked ? 100.0f : (260.0f + 90.0f * highTier);
                out.mMaxVerticalPop = 80.0f;
                out.mLiftRatio = 0.06f;
                out.mFellThresholdNpc = 380.0f;
                out.mFellThresholdPlayer = 500.0f;
                break;

            case SpellFamily::None:
                break;
        }
        return out;
    }

    void stepElementalDr(ElementalDrState& state, float dt) noexcept
    {
        if (!(dt > 0.0f) || !std::isfinite(dt))
            return;
        for (std::size_t i = 0; i < state.mCooldown.size(); ++i)
        {
            if (state.mCooldown[i] > 0.0f)
            {
                state.mCooldown[i] = std::max(0.0f, state.mCooldown[i] - dt);
                if (state.mCooldown[i] <= 0.0f)
                    state.mCount[i] = 0;
            }
        }
    }

    ElementalMotorEffect applyElementalDiminishingReturns(ElementalDrState& state, const ElementalMotorEffect& effect,
        bool currentlyActive, SpellFamily activeFamily, float activeStrength) noexcept
    {
        if (!effect.active())
            return ElementalMotorEffect{};
        const std::size_t idx = static_cast<std::size_t>(effect.mFamily);
        if (idx >= state.mCooldown.size())
            return ElementalMotorEffect{};

        // Refuse refreshing an already-running lock of the same family (anti-stunlock)
        // unless a dramatically stronger hit lands (> 1.35x).
        if (currentlyActive && activeFamily == effect.mFamily && effect.mStrength <= activeStrength * 1.35f)
            return ElementalMotorEffect{};

        const std::uint8_t prev = state.mCount[idx];
        // After 3 consecutive hits within the 2.5 s DR window, grant brief immunity
        // so spam spells cannot chain-lock forever.
        if (prev >= 3)
            return ElementalMotorEffect{};

        const float scale = prev == 0 ? 1.0f : (prev == 1 ? 0.5f : 0.25f);
        ElementalMotorEffect scaled = effect;
        scaled.mDuration *= scale;
        scaled.mStrength *= scale;
        scaled.mSpasmAmplitude *= scale;
        scaled.mReleaseTailSeconds = std::min(scaled.mReleaseTailSeconds, scaled.mDuration * 0.45f);
        scaled.mTrunkPitchRad *= scale;
        scaled.mHeadPitchRad *= scale;
        scaled.mKneeBuckleRad *= scale;
        scaled.mArmsUp *= scale;
        scaled.mUpperTorqueScale = 1.0f + (scaled.mUpperTorqueScale - 1.0f) * scale;
        scaled.mLegTorqueScale = 1.0f + (scaled.mLegTorqueScale - 1.0f) * scale;
        scaled.mSpringScale = 1.0f + (scaled.mSpringScale - 1.0f) * scale;
        scaled.mDampingScale = 1.0f + (scaled.mDampingScale - 1.0f) * scale;
        scaled.mFootFrictionScale = 1.0f + (scaled.mFootFrictionScale - 1.0f) * scale;

        state.mCount[idx] = static_cast<std::uint8_t>(std::min<int>(prev + 1, 3));
        state.mCooldown[idx] = 2.5f;
        return scaled;
    }

    CasterTacticsSettings casterTacticsSettings()
    {
        CasterTacticsSettings s;
        if (const char* text = tuningText("OPENMW_RAGDOLL_SPELL_AI"))
            s.mEnabled = std::atoi(text) != 0;
        return s;
    }

    CasterTacticsOutput stepCasterTactics(
        CasterTacticsState& state, const CasterTacticsInput& in, const CasterTacticsSettings& s) noexcept
    {
        CasterTacticsOutput out;
        if (!s.mEnabled || in.mSelfUnderwater)
            return out;

        const float dt = std::isfinite(in.mDt) && in.mDt > 0.0f ? in.mDt : 0.0f;
        if (state.mWeaveSign == 0.0f)
            state.mWeaveSign = 1.0f;
        state.mWeaveTimer += dt;
        if (state.mWeaveTimer >= s.mWeaveFlipSeconds)
        {
            state.mWeaveTimer = 0.0f;
            state.mWeaveSign = -state.mWeaveSign;
        }

        // Flip strafe direction before walking into a side wall/drop-off.
        const float chosenSideRoom = state.mWeaveSign > 0.0f ? in.mRightRoom : in.mLeftRoom;
        const float otherSideRoom = state.mWeaveSign > 0.0f ? in.mLeftRoom : in.mRightRoom;
        if (chosenSideRoom < s.mMinSideRoom && otherSideRoom > chosenSideRoom + 12.0f)
        {
            state.mWeaveSign = -state.mWeaveSign;
            state.mWeaveTimer = 0.0f;
        }

        // Close range against a non-ranged, upright attacker: backpedal to keep casting room!
        if (!in.mTargetUsesRanged && !in.mTargetDown && in.mDistance < s.mRetreatDistance)
        {
            out.mOverrideMovement = true;
            const float backShare = std::clamp((in.mBackRoom - 16.0f) / 64.0f, 0.0f, 1.0f);
            if (in.mBackRoom >= s.mMinBackRoom)
            {
                out.mForward = -backShare;
                // Gentle diagonal drift while backing off so the mage doesn't walk in a straight line.
                const float sideRoom = state.mWeaveSign > 0.0f ? in.mRightRoom : in.mLeftRoom;
                if (sideRoom >= s.mMinSideRoom)
                    out.mStrafe = state.mWeaveSign * (0.28f * backShare);
                out.mRun = !in.mSelfCasting && in.mDistance < s.mRetreatDistance * 0.72f;
            }
            else
            {
                // Cornered against a wall/cliff: sidestep cleanly toward the open flank!
                const float bestSideRoom = std::max(in.mLeftRoom, in.mRightRoom);
                if (bestSideRoom >= s.mMinSideRoom * 0.75f)
                {
                    const float dir = in.mRightRoom >= in.mLeftRoom ? 1.0f : -1.0f;
                    state.mWeaveSign = dir;
                    out.mStrafe = dir * s.mEscapeStrafe;
                    out.mForward = -0.20f * backShare;
                    out.mRun = !in.mSelfCasting;
                }
            }
            return out;
        }

        // Comfortable mid-range band: weave gently between casts (pause lateral sway while
        // mid-cast so bolt aim stays crisp).
        if (in.mDistance <= s.mPreferredMax && !in.mSelfCasting)
        {
            const float sideRoom = state.mWeaveSign > 0.0f ? in.mRightRoom : in.mLeftRoom;
            if (sideRoom >= s.mMinSideRoom)
            {
                out.mOverrideMovement = true;
                out.mStrafe = state.mWeaveSign * s.mWeaveSpeed;
                out.mForward = 0.0f;
                out.mRun = false;
            }
        }
        return out;
    }
}
