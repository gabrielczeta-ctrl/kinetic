#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_SPELLBLOW_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_SPELLBLOW_H

// Magic on a physical body (docs/ragdoll/MAGIC-DESIGN.md, agreed 2026-11-25:
// the user took the recommended answer to all five questions). Before it a
// fireball cost health and moved nothing, while a sword tap made a guard
// step; a bolt left the chest whatever the glowing hand did; a blow never
// stopped a cast; a touch spell landed by Morrowind's reach check.
//
// The rules here, applied by the engine:
// - A harmful spell is a blow of its own kind (BlowKind::Magic), sized from
//   the magnitude that landed (after resistance) and shaped by its family:
//   fire pushes, frost pushes half, shock barely pushes but slackens the
//   whole body, harm (damage, drain, absorb, poison) a small fold. Each
//   family has a reaction tier it cannot pass. An area burst falls off from
//   its centre to its edge.
// - A cast is spoiled by a blow that throws the caster off its feet (more
//   than about one step), or by a fall; a downed body cannot start one.
// - A bolt leaves the casting hand; a hand knocked off its pose throws the
//   aim, as if the arm were turned at the shoulder.
// - A bolt whose last stretch of flight passes the shield of a guarding
//   body bursts on the shield: the push goes into the shield arm (at most a
//   flinch); Morrowind's effects still apply in full.
//
// Pure: no Jolt bodies, engine or game types.

#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec3.h>

#include <ragdollcore/reactioncontroller.hpp>

#include <array>
#include <cstdint>

namespace RagdollCore
{
    enum class SpellFamily : std::uint8_t
    {
        None, // moves nothing (fatigue, attributes, paralysis, ...)
        Fire,
        Frost,
        Shock,
        Harm, // damage / drain / absorb health, poison
    };
    const char* spellFamilyName(SpellFamily family);

    struct SpellBlowSettings
    {
        // OPENMW_RAGDOLL_SPELL_BLOW = "speed per point, most speed": the
        // approach speed (u/s, 1 kg carried) a point of landed magnitude
        // gives at full share. 0 = off: a spell moves nothing (before).
        // 120: a 30-point fireball carries about a solid sword blow's
        // momentum (3-4 kg at 1000 u/s); the struck part's own cap still
        // applies (applyBlowReaction).
        float mSpeedPerPoint = 0.0f;
        float mMostSpeed = 12000.0f;
        // OPENMW_RAGDOLL_SPELL_BLOW_SHARE = "fire, frost, shock, harm".
        std::array<float, 4> mShare{ 1.0f, 0.5f, 0.15f, 0.08f };
        // OPENMW_RAGDOLL_SPELL_BLOW_GIVE = "shock, frost": the whole-body
        // strength loss, as the struck part's speed change (u/s) that the
        // hit give is sized by. Shock slackens the body for a moment; frost
        // a little. 0 = none.
        float mShockGive = 220.0f;
        float mFrostGive = 60.0f;
        bool on() const { return mSpeedPerPoint > 0.0f; }
    };
    SpellBlowSettings spellBlowSettings();

    struct SpellBlowInput
    {
        SpellFamily mFamily = SpellFamily::None;
        float mMagnitude = 0.0f; // landed, after resistance; per second for a burn
        float mFalloff = 1.0f; // an area burst's share at this body (spellBurstFalloff)
    };

    // What one landed spell (or several effects of one, merged) does to the
    // body it reached.
    struct SpellBlowShape
    {
        SpellFamily mFamily = SpellFamily::None; // the strongest contributor
        float mApproachSpeed = 0.0f; // u/s with mCarriedMass
        float mCarriedMass = 1.0f;
        float mReactionShare = 0.0f; // x damage x reaction-per-damage for the balance bands
        float mDamage = 0.0f; // the limb damage ledger
        float mEffectivePower = 0.0f; // uncapped share x falloff x magnitude for progressive blast scaling
        ReactionTier mTierCap = ReactionTier::Absorb;
        float mGive = 0.0f; // whole-body give, u/s (0 = none)
        bool moves() const { return mApproachSpeed > 0.0f || mGive > 0.0f; }
    };

    // The tier a family cannot pass: fire and frost a stagger (catch
    // steps), shock and harm a flinch. Down only by balance, as for blows.
    ReactionTier spellTierCap(SpellFamily family);
    SpellBlowShape spellBlowShape(const SpellBlowInput& input, const SpellBlowSettings& settings);
    // Adds `add` into `into`: speeds and damage add (speed capped), the
    // higher cap and give win, the family is the one with the larger push.
    void mergeSpellBlow(SpellBlowShape& into, const SpellBlowShape& add, const SpellBlowSettings& settings);
    // Progressive radial blast delta-v (u/s) for a landed spell: keeps low-level
    // spells punchy without saturating early, knocks targets down on mid-tier
    // casts, and scales monotonically higher on endgame/high-magnitude spells up
    // to `maxBlastCap`.
    float spellBlastVelocity(const SpellBlowShape& shape, const SpellBlowSettings& settings,
        float maxBlastCap, bool shieldBurst) noexcept;
    // An area burst's share at `distance` from its centre: 1 at the centre,
    // 0 at `radius`, linear. A radius of 0 (no area) gives 1.
    float spellBurstFalloff(float distance, float radius);

    struct SpellCastSettings
    {
        // OPENMW_RAGDOLL_SPELL_SPOIL = the balance severity (1 = a blow
        // that needs one step) from which a blow spoils a cast in its wind-up;
        // a decided fall always does. 0 = off (a blow never stops a cast).
        float mSpoilSeverity = 0.0f;
        // OPENMW_RAGDOLL_SPELL_DOWN = 1: a falling, lying or rising body
        // cannot start a cast (NPCs already could not, K2_DOWN_STILL).
        bool mNoCastDown = false;
        // OPENMW_RAGDOLL_SPELL_HAND = "aim gain, arm length u, most throw
        // deg, dead band u": a bolt leaves the casting hand, and the hand's
        // error from its pose beyond the dead band throws the aim by error x
        // gain / arm length radians. 0 = off (the bolt leaves the chest, as
        // before). The dead band: an unhit caster's hand trails its cast pose
        // by 20-24 u (SPELL-01/02, 11-26), which threw every bolt 10-13 deg.
        float mAimGain = 0.0f;
        float mArmLength = 55.0f;
        float mMostThrowDegrees = 25.0f;
        float mErrorDeadBand = 30.0f;
        // OPENMW_RAGDOLL_SPELL_TOUCH = "reach u": a touch spell lands on a
        // body only if a palm comes within this of it at the release. 0 =
        // Morrowind's reach check (before).
        float mTouchReach = 0.0f;
        // OPENMW_RAGDOLL_SPELL_SHIELD = "on, shield radius u, look back u":
        // a bolt whose flight passed a guarding body's shield bursts on it.
        bool mShieldBurst = false;
        float mShieldRadius = 26.0f;
        float mShieldLookBack = 90.0f;
    };
    SpellCastSettings spellCastSettings();

    // A blow during a wind-up: does it spoil the cast?
    bool spellCastSpoiled(ReactionTier tier, float balanceSeverity, bool fell, const SpellCastSettings& settings);

    // The bolt's direction from `origin` (the casting hand) toward
    // `aimPoint`, thrown by the hand's error from its pose (`handError` =
    // physical - posed): the part of the error across the aim line turns it
    // as an arm of mArmLength turned at the shoulder, x mAimGain, at most
    // mMostThrowDegrees. Unit length; the plain aim if the error is nil.
    JPH::Vec3 spellThrownAim(JPH::Vec3Arg origin, JPH::Vec3Arg aimPoint, JPH::Vec3Arg handError,
        const SpellCastSettings& settings);

    // Did a bolt that struck `hitPoint` travelling along `travel` (any
    // length) pass within `radius` of `shieldCentre` over the last
    // `lookBack` units of its flight?
    bool spellPathMeetsShield(JPH::Vec3Arg hitPoint, JPH::Vec3Arg travel, JPH::Vec3Arg shieldCentre, float radius,
        float lookBack);

    // Seconds a standing, unblocked victim pauses forward locomotion drive
    // after a spell impact so they recoil and step back under the blast
    // instead of pumping a forward sprint animation while sliding backward.
    float spellHitMoveHold(float totalBlastDv, float give, bool blocked, bool felled);

    // Per-region blast-wave velocity share on a standing, non-felled body:
    // trunk, head, and arms take the full wave while planted feet stay
    // grounded so BalanceController steps the feet back instead of sliding
    // both feet off the floor like a puck.
    float spellStandingWaveShare(AnatomicalRegion region);

    // Post-spell-knockdown grace: after a spell knocks an actor down, refuse a
    // second spell knockdown while down/rising and until 3 s after standing.
    inline constexpr float sSpellKnockdownImmunitySeconds = 3.0f;
    void stepSpellKnockdownImmunity(float& immunitySeconds, bool downOrRising, float dt) noexcept;

    // Visceral elemental neuromuscular modulation applied on magic impact:
    // - Fire: shockwave blowback, face-shield flinch, capped radial launch on heavy blasts.
    // - Shock: tetanic motor stiffening + controlled <= 12 Hz alternating pulse + release knee-drop.
    // - Frost: viscous joint damping, sluggish drive, hunched shiver, icy sole-friction drop.
    // - Harm (Drain/Absorb/Poison): leg-strength sap (knee-buckle) + doubled-over trunk curl.
    struct ElementalMotorEffect
    {
        SpellFamily mFamily = SpellFamily::None;
        float mDuration = 0.0f;
        float mStrength = 0.0f;
        float mUpperTorqueScale = 1.0f;
        float mLegTorqueScale = 1.0f;
        float mSpringScale = 1.0f;
        float mDampingScale = 1.0f;
        float mFootFrictionScale = 1.0f;
        float mSpasmHz = 0.0f; // strictly <= 12 Hz for 60 Hz Jolt stability
        float mSpasmAmplitude = 0.0f; // rad/s angular jolt amplitude
        float mReleaseTailSeconds = 0.0f; // post-lockup knee-buckle release window (Shock)
        float mTrunkPitchRad = 0.0f; // + forward curl, - backward arch
        float mHeadPitchRad = 0.0f; // + chin drop, - head snap back
        float mKneeBuckleRad = 0.0f; // extra bilateral knee bend
        float mArmsUp = 0.0f; // [0..1] face-shield flinch / gut-clutch
        float mMaxBlastDv = 460.0f; // capped radial blast delta-v (u/s)
        float mMaxVerticalPop = 220.0f; // capped vertical launch velocity (u/s)
        float mLiftRatio = 0.16f;
        float mFellThresholdNpc = 390.0f;
        float mFellThresholdPlayer = 520.0f;

        bool active() const noexcept { return mFamily != SpellFamily::None && mDuration > 0.0f && mStrength > 0.0f; }
    };

    ElementalMotorEffect evaluateElementalMotorEffect(
        SpellFamily family, float magnitude, float falloff, bool blocked) noexcept;

    // Diminishing returns tracker preventing cheap/rapid Shock or Harm spam
    // from holding an actor stun-locked indefinitely.
    struct ElementalDrState
    {
        std::array<float, 5> mCooldown{}; // seconds until DR resets for each SpellFamily
        std::array<std::uint8_t, 5> mCount{}; // consecutive applications within window
    };

    void stepElementalDr(ElementalDrState& state, float dt) noexcept;

    // Returns a DR-scaled copy of `effect` (or an inactive effect if refused while
    // already locked by the same family or past the 3-hit DR cap).
    ElementalMotorEffect applyElementalDiminishingReturns(ElementalDrState& state, const ElementalMotorEffect& effect,
        bool currentlyActive, SpellFamily activeFamily, float activeStrength) noexcept;

    // NPC ranged spellcaster spacing & footwork (MAGIC-DESIGN.md Rule 11,
    // OPENMW_RAGDOLL_SPELL_AI): keeps ranged mages at casting distance,
    // backpedals smoothly when rushed, escapes laterally if backed to a wall,
    // and weaves gently in the mid-range band instead of standing stationary.
    struct CasterTacticsSettings
    {
        bool mEnabled = true;
        float mRetreatDistance = 260.0f; // backpedal when a melee foe closes inside this
        float mPreferredMax = 430.0f; // weave gently inside retreat..preferredMax
        float mWeaveSpeed = 0.52f; // lateral weave share at mid-range
        float mEscapeStrafe = 0.85f; // lateral escape share when backed against a wall/cliff
        float mWeaveFlipSeconds = 1.6f; // cadence to reverse mid-range strafe
        float mMinBackRoom = 40.0f; // navmesh room behind below which lateral escape engages
        float mMinSideRoom = 44.0f; // navmesh room sideways below which weave flips
    };
    CasterTacticsSettings casterTacticsSettings();

    struct CasterTacticsState
    {
        float mWeaveTimer = 0.0f;
        float mWeaveSign = 1.0f;
    };

    struct CasterTacticsInput
    {
        float mDt = 0.0f;
        float mDistance = 0.0f;
        bool mTargetUsesRanged = false;
        bool mTargetDown = false;
        bool mSelfCasting = false;
        bool mSelfUnderwater = false;
        float mBackRoom = 200.0f;
        float mLeftRoom = 200.0f;
        float mRightRoom = 200.0f;
    };

    struct CasterTacticsOutput
    {
        bool mOverrideMovement = false;
        float mStrafe = 0.0f; // actor-local X (+ right, - left)
        float mForward = 0.0f; // actor-local Y (+ forward, - back)
        bool mRun = false;
    };

    CasterTacticsOutput stepCasterTactics(
        CasterTacticsState& state, const CasterTacticsInput& input, const CasterTacticsSettings& settings) noexcept;
}

#endif
