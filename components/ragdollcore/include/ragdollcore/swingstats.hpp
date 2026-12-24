#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_SWINGSTATS_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_SWINGSTATS_H

namespace RagdollCore
{
    // One place for how a character's stats reach a weapon swing (overnight
    // item 9, 2026-11-24). Until then about a dozen engine sites each read a
    // stat and applied their own formula. The engine fills this record once
    // per actor per frame; the sites read it and derive their factor with the
    // functions below. Every formula is the one the sites used, in the same
    // arithmetic order, so behaviour is unchanged.
    struct SwingStats
    {
        // weaponControl(attackTerm(...)), 0.2..1 (1 = full control, also the
        // player under "always hits").
        float mControl = 1.0f;
        // The raw skill of the item in the right hand (Hand-to-hand bare, 0
        // for a lockpick or probe).
        float mSkill = 0.0f;
        // Fatigue, current / base, 0..1 (1 when the base is 0).
        float mFatigue = 1.0f;
        // Modified Strength.
        float mStrength = 50.0f;
    };

    // Morrowind's attack term (getHitChance) without the victim's side:
    // (skill + Agility/5 + Luck/10) x fatigue term + Fortify Attack - Blind.
    // weaponControl (impactdamage.hpp) turns it into control.
    float attackTerm(float skill, float agility, float luck, float fatigueTerm, float fortifyAttack,
        float blind) noexcept;

    // Fatigue share: current / base within 0..1, 1 when the base is 0.
    float fatigueRatio(float current, float base) noexcept;

    // A tired swing: under half fatigue the swing's speed and the weapon
    // drive scale down linearly to `floor` at empty (OPENMW_RAGDOLL_TIRED_SWING).
    float tiredSwingScale(float fatigue, float floor) noexcept;

    // Weapon-skill attack cadence multiplier (0.46..1.0): full 1.0x speed is
    // reached at weapon skill 100+, skill 30 is ~0.68x (weighty but usable),
    // and skill <= 15 is ~0.46..0.50x (about half speed).
    float weaponSkillCadenceScale(float skill) noexcept;

    // Low-fatigue attack cadence multiplier (0.62..1.0): fresh above 45%
    // fatigue, smoothly dragging down to 0.62x at empty stamina.
    float fatigueCadenceScale(float fatigue) noexcept;

    // Low-fatigue clash/guard arm-strain amplifier (1.0..1.75): below 40%
    // fatigue, parrying or blocking heavy blows builds arm strain up to 1.75x
    // faster so an empty fatigue bar leaves guard vulnerable to guard-breaks.
    float fatigueStrainMultiplier(float fatigue) noexcept;

    // Low-fatigue dodge length/burst scale (0.55..1.0): below 30% fatigue,
    // dodges become noticeably shorter and heavier.
    float fatigueDodgeScale(float fatigue) noexcept;

    // Strength / 50 within 0.6..1.5: the arm behind a blade in a clash, a
    // shield's firmness and the whole-body push of blunt weapons and axes.
    float strengthFactor(float strength) noexcept;

    // Strength / 50 within 0.6..1.4: the shove. Not the same clamp as
    // strengthFactor; kept apart on purpose (the user decides).
    float shoveStrengthFactor(float strength) noexcept;

    // A guard's arm in a clash also by how fresh it is: 0.5 + 0.5 x fatigue.
    float clashGuardFreshness(float fatigue) noexcept;

    // A shield's firmness by fatigue and Strength: (0.4 + 0.6 x fatigue) x
    // strengthFactor.
    float shieldFirmnessScale(float fatigue, float strength) noexcept;

    // Control clamped to its range, 0.2..1.
    float controlInRange(float control) noexcept;

    // What control lacks of full: 1 - controlInRange (0..0.8): the aim's
    // wander and the self-stagger of a missed swing.
    float controlMissing(float control) noexcept;

    // Skill loss for the knock recovery: (1 - control) / 0.8 within 0..1.
    float knockSkillLoss(float control) noexcept;

    // Where control sits in its range: (control - 0.2) / 0.8 within 0..1
    // (an NPC's choice of line).
    float controlRank(float control) noexcept;

    // The drag swing's angular acceleration and top speed by control:
    // 0.6 + 0.4 x control and 0.7 + 0.3 x control (control in range).
    float dragAccelerationScale(float control) noexcept;
    float dragTopSpeedScale(float control) noexcept;
}

#endif
