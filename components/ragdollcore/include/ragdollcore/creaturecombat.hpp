#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_CREATURECOMBAT_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_CREATURECOMBAT_H

// Phase C — Creature physical materials, natural defenses/deflections,
// knockback/stagger responses, and player-vs-creature physical guard/parry.
// Pure math; speeds in u/s, masses in kg, angles as dot products in [-1, 1].

#include <ragdollcore/blow.hpp>
#include <ragdollcore/contactoutcome.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace RagdollCore
{
    enum class CreatureMaterial : std::uint8_t
    {
        Flesh = 0, // soft beasts, rats, scribs, netch, ash slaves
        Hide, // thick scaled/tough hide (guar, kagouti, alit, daedroth, ogrim, clannfear)
        Chitin, // hard carapace/shell (mudcrab, shalk, nix-hound, kwama warrior)
        Bone, // undead bone (bonewalker, bonelord, unarmored skeleton)
        Stone, // crystalline/rock/ice (frost atronach, storm atronach)
        Metal, // Dwemer brass/bronze constructs (spider, sphere, steam centurion)
        Ethereal, // ghosts, wraiths, specters
        Flame, // flame atronach / fire elemental
    };
    const char* creatureMaterialName(CreatureMaterial material) noexcept;

    enum class CreatureDefenseStyle : std::uint8_t
    {
        None = 0, // takes clean hits (rats, scribs, netch, ghosts)
        Carapace, // armored dorsal/frontal shell; mudcrab pincer parry on light frontal hits
        HornAndHide, // armored brow/frill deflects shallow frontal slashes; heavy charge hyper-armor
        ClawSwat, // active frontal forearm/claw swat deflects light frontal cuts
        BrassGuard, // Dwemer shield-arm / curled hull triggers metallic blade clash & sparks
        AgileEvade, // reactive side-skitter or hop-back on telegraphed player windups
        AerialSwoop, // flying bob/weave; mid-air clip knocks off dive line
    };
    const char* creatureDefenseStyleName(CreatureDefenseStyle style) noexcept;

    struct CreatureCombatProfile
    {
        CreatureMaterial mMaterial = CreatureMaterial::Flesh;
        CreatureDefenseStyle mDefense = CreatureDefenseStyle::None;
        float mBaseHardness = 0.05f; // unarmored/flank hardness [0..1]
        float mArmoredZoneHardness = 0.05f; // shell/brow/hull hardness [0..1]
        float mMassKg = 60.0f; // physical body mass for knockback/parry/ragdoll scaling
        float mDeflectStrength = 0.0f; // momentum (kg * u/s) an active natural deflect can turn
        float mPoiseThreshold = 350.0f; // impulse needed to stagger (higher on heavy beasts)
        float mDeflectCooldown = 1.6f; // minimum seconds between active creature deflects
        float mEvadeCooldown = 2.2f; // minimum seconds between agile reactive evades
        float mEvadeImpulse = 0.0f; // horizontal hop/skitter velocity (u/s) when evading
        bool mHasHyperArmorAttack = false; // resists stagger during committed lunge/slam
        bool mShockFeedback = false; // Storm Atronach shock recoil on metallic strikes
        bool mFireFeedback = false; // Flame Atronach ember burst on close strikes
    };

    // Data-driven creature combat profile rule loaded from VFS or local
    // `ragdoll/creatures/*.cfg` files (Tamriel Rebuilt, Project Tamriel, and
    // third-party creature mods). Later rules override earlier ones; exact IDs
    // beat substring matches, and both run before the built-in Morrowind table.
    struct CreatureProfileRule
    {
        std::string mName;
        std::vector<std::string> mExactIds; // case-insensitive exact ESM record IDs
        std::vector<std::string> mMatches; // case-insensitive substrings matched against "id model"
        std::optional<int> mCreatureType; // optional filter: 0=Creature, 1=Daedra, 2=Undead, 3=Humanoid
        std::optional<int> mBloodType; // optional filter: 0=red, 1=skeleton, 2=metal
        std::optional<bool> mFlies; // optional filter: true/false
        CreatureCombatProfile mProfile;
        bool mHasMass = false;
        bool mHasPoise = false;
    };

    struct CreatureConfigParseResult
    {
        std::vector<CreatureProfileRule> mRules;
        std::vector<std::string> mWarnings;
    };

    CreatureConfigParseResult parseCreatureProfileConfig(std::string_view text, std::string_view sourceName = {});
    void clearCustomCreatureProfileRules();
    void appendCustomCreatureProfileRules(std::vector<CreatureProfileRule> rules);
    std::size_t customCreatureProfileRuleCount();

    // Classify any Morrowind or modded creature from its record id, mesh path,
    // ESM creature type (0=Creature, 1=Daedra, 2=Undead, 3=Humanoid), blood
    // type (0=red, 1=skeleton/bone, 2=metal/sparks), flight flag, collision
    // radius (world units), and level.
    CreatureCombatProfile classifyCreatureProfile(std::string_view recordId, std::string_view modelPath,
        int creatureType, int bloodType, bool flies, float boundingRadius, int level);

    enum class CreatureImpactSoundTier : std::uint8_t
    {
        Flesh = 0, // soft flesh / default hit
        ChitinOrBone, // light armor / chitin clack / bone crack
        StoneOrHide, // medium armor thud / stone crunch
        Metal, // heavy armor clang + sparks
    };

    struct CreatureStrikeInput
    {
        CreatureCombatProfile mProfile;
        BlowKind mKind = BlowKind::Edge;
        float mNormalSpeed = 0.0f; // closing speed (u/s)
        float mTangentSpeed = 0.0f; // sliding speed (u/s)
        float mCarriedMass = 1.2f; // weapon + arm mass (kg)
        float mEdgeAlignment = 1.0f; // 1 = clean edge, 0.2 = flat
        float mHitHeightFraction = 0.5f; // 0 = base/feet, 1 = top/dorsal/head
        float mFrontDot = 1.0f; // +1 = directly in front of creature, -1 = behind
        bool mAttackFromAbove = false; // blade moving downward onto dorsal carapace
        bool mCreatureAttacking = false; // creature is currently mid-attack/charge
        bool mCreatureDeflectReady = false; // active deflect off cooldown & creature able to react
        bool mCreatureStaggered = false; // creature already in hit recovery/stagger
        bool mIsSilverOrMagic = false; // affects Ethereal creatures
    };

    struct CreatureStrikeResult
    {
        BodyContactResult mContact;
        bool mDeflected = false; // active natural deflect / pincer / claw / brass guard turned the blow
        bool mGuardBroken = false; // heavy/blunt blow overpowered an active natural deflect
        bool mHitArmoredZone = false; // hit landed on shell / brow / brass hull
        bool mStaggersCreature = false; // impulse beat creature poise (trigger hit recovery)
        bool mSpawnSparks = false; // metal/stone/chitin sparks at impact point
        bool mShockFeedback = false; // attacker takes shock recoil jolt (Storm Atronach)
        bool mFireFeedback = false; // fiery burst feedback (Flame Atronach)
        float mEffectiveHardness = 0.0f; // hardness used for weapon bounce/recoil
        float mDamageScale = 1.0f; // multiplier applied to RPG weapon damage
        float mWeaponFreeze = 0.0f; // hit-stop duration on attacker weapon (s)
        float mWeaponRecoil = 0.0f; // throw-back speed impulse on attacker weapon
        float mAttackerLockout = 0.0f; // lockout seconds if cleanly deflected by brass/heavy guard
        float mKnockbackSpeed = 0.0f; // horizontal push velocity imparted to creature (u/s)
        float mKnockbackLift = 0.0f; // upward pop velocity imparted to creature (u/s)
        CreatureImpactSoundTier mSoundTier = CreatureImpactSoundTier::Flesh;
        float mSoundPitch = 1.0f;
    };

    CreatureStrikeResult evaluateCreatureStrike(const CreatureStrikeInput& input);

    // Evaluate whether an agile/flying creature should trigger a reactive
    // evasive hop/skitter when an attacker winds up or commits a strike nearby.
    struct CreatureEvadeInput
    {
        CreatureCombatProfile mProfile;
        float mDistance = 0.0f; // planar distance to attacker (u)
        float mFrontDot = 1.0f; // +1 = attacker is in front of creature
        bool mAttackerWindingOrSwinging = false;
        bool mEvadeReady = false; // off cooldown
        bool mCreatureStaggered = false;
        bool mCreatureAttacking = false;
        // Weak creatures (level <= 5) evade rarely (~1 swing in 5, never two in a row);
        // default > 5 preserves existing high-level behavior when callers omit level.
        int mCreatureLevel = 10;
        bool mEvadedPreviousSwing = false;
        std::uint32_t mSwingRoll = 0; // per-swing deterministic roll (hashed by caller)
    };

    struct CreatureEvadeResult
    {
        bool mShouldEvade = false;
        float mBackSpeed = 0.0f; // away from attacker (u/s)
        float mLateralSpeed = 0.0f; // sideways strafe (u/s; caller picks +/- sign)
        float mUpSpeed = 0.0f; // hop/wing-beat lift (u/s)
    };

    CreatureEvadeResult evaluateCreatureEvade(const CreatureEvadeInput& input);

    // Bidirectional player physical guard/parry against an incoming unpowered
    // creature attack (claw, bite, horn charge, Centurion hammer, etc.).
    enum class PlayerCreatureBlockOutcome : std::uint8_t
    {
        Unblocked = 0, // player wasn't guarding or facing the creature
        Blocked, // guard held; damage negated, strain & pushback applied
        Parried, // active parry window or light creature vs solid guard; creature staggers!
        GuardBroken, // heavy monster (Ogrim/Centurion) crushed a light weapon guard; partial damage bleeds through
    };
    const char* playerCreatureBlockOutcomeName(PlayerCreatureBlockOutcome outcome) noexcept;

    struct PlayerVsCreatureBlockInput
    {
        CreatureCombatProfile mCreature;
        float mAttackStrength = 1.0f; // [0..1] creature swing strength
        float mRawDamage = 10.0f; // incoming authored damage before block
        bool mGuardActive = false; // player holding weapon or shield guard
        bool mActiveParryWindow = false; // guard raised recently or active parry motion
        bool mHasShield = false;
        bool mHasWeapon = false;
        bool mUnarmedGuard = false; // bare-handed forearm shell / timed palm deflect
        bool mTwoHandedWeapon = false;
        float mGuardItemWeight = 8.0f; // shield or weapon weight
        float mFacingDot = 1.0f; // dot(playerForward, dirToCreature)
        float mBlockSkill = 35.0f; // Block (shield) or Weapon skill (blade parry) [0..100]
        float mFatigueRatio = 1.0f; // [0..1]
        bool mPlayerKnockedDownOrStunned = false;
    };

    struct PlayerVsCreatureBlockResult
    {
        PlayerCreatureBlockOutcome mOutcome = PlayerCreatureBlockOutcome::Unblocked;
        float mDamageMultiplier = 1.0f; // 0 = full block/parry, 0.35 = guard broken, 1.0 = unblocked
        float mPlayerKnockback = 0.0f; // pushback impulse on player (u/s)
        float mArmStrainRatio = 0.0f; // ratio fed to ArmStrain::takeClash
        float mAttackerWeaponRecoil = 0.0f; // feedback bounce on player's held weapon/shield
        float mCreatureRecoilSpeed = 0.0f; // backward shove on the creature (u/s)
        bool mStaggersCreature = false; // opens creature to riposte (hit recovery)
        bool mBreaksPlayerGuard = false; // drops mGuardActive
        bool mSpawnSparks = false;
        CreatureImpactSoundTier mSoundTier = CreatureImpactSoundTier::StoneOrHide;
        float mSoundPitch = 1.0f;
    };

    PlayerVsCreatureBlockResult evaluatePlayerVsCreatureBlock(const PlayerVsCreatureBlockInput& input);
}

#endif
