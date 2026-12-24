#include <gtest/gtest.h>

#include <ragdollcore/creaturecombat.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>

using namespace RagdollCore;

TEST(CreatureCombatTest, ClassifiesCoreMorrowindCreatureRoster)
{
    const auto mudcrab = classifyCreatureProfile("mudcrab", "meshes\\r\\mudcrab.nif", 0, 0, false, 18.0f, 1);
    EXPECT_EQ(mudcrab.mMaterial, CreatureMaterial::Chitin);
    EXPECT_EQ(mudcrab.mDefense, CreatureDefenseStyle::Carapace);
    EXPECT_GT(mudcrab.mArmoredZoneHardness, mudcrab.mBaseHardness);

    const auto steam = classifyCreatureProfile("centurion_steam", "meshes\\r\\steam_centurion.nif", 0, 2, false, 40.0f, 10);
    EXPECT_EQ(steam.mMaterial, CreatureMaterial::Metal);
    EXPECT_EQ(steam.mDefense, CreatureDefenseStyle::BrassGuard);
    EXPECT_GE(steam.mArmoredZoneHardness, 0.90f);
    EXPECT_TRUE(steam.mHasHyperArmorAttack);

    const auto kagouti = classifyCreatureProfile("kagouti", "meshes\\r\\kagouti.nif", 0, 0, false, 32.0f, 4);
    EXPECT_EQ(kagouti.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(kagouti.mDefense, CreatureDefenseStyle::HornAndHide);
    EXPECT_TRUE(kagouti.mHasHyperArmorAttack);

    const auto racer = classifyCreatureProfile("cliff racer", "meshes\\r\\cliffracer.nif", 0, 0, true, 22.0f, 4);
    EXPECT_EQ(racer.mDefense, CreatureDefenseStyle::AerialSwoop);

    const auto storm = classifyCreatureProfile("atronach_storm", "meshes\\r\\atronach_storm.nif", 1, 0, false, 34.0f, 15);
    EXPECT_EQ(storm.mMaterial, CreatureMaterial::Stone);
    EXPECT_TRUE(storm.mShockFeedback);

    const auto ghost = classifyCreatureProfile("ancestor_ghost", "meshes\\r\\ancestorghost.nif", 2, 0, true, 20.0f, 1);
    EXPECT_EQ(ghost.mMaterial, CreatureMaterial::Ethereal);
    EXPECT_FLOAT_EQ(ghost.mBaseHardness, 0.0f);
}

TEST(CreatureCombatTest, MudcrabPincerDeflectsLightSlashButHeavyHammerCracksIt)
{
    const auto mudcrab = classifyCreatureProfile("mudcrab", "", 0, 0, false, 18.0f, 1);

    CreatureStrikeInput lightSlash;
    lightSlash.mProfile = mudcrab;
    lightSlash.mKind = BlowKind::Edge;
    lightSlash.mNormalSpeed = 240.0f;
    lightSlash.mCarriedMass = 1.0f; // momentum 240 < deflectStrength 440
    lightSlash.mFrontDot = 0.9f;
    lightSlash.mHitHeightFraction = 0.7f;
    lightSlash.mCreatureDeflectReady = true;

    const auto deflected = evaluateCreatureStrike(lightSlash);
    EXPECT_TRUE(deflected.mDeflected);
    EXPECT_TRUE(deflected.mSpawnSparks);
    EXPECT_GT(deflected.mWeaponRecoil, 100.0f);
    EXPECT_LT(deflected.mDamageScale, 0.25f);

    CreatureStrikeInput heavyHammer = lightSlash;
    heavyHammer.mKind = BlowKind::Blunt;
    heavyHammer.mNormalSpeed = 380.0f;
    heavyHammer.mCarriedMass = 2.8f; // momentum * 1.45 >> 440 * 1.35
    const auto crushed = evaluateCreatureStrike(heavyHammer);
    EXPECT_FALSE(crushed.mDeflected);
    EXPECT_TRUE(crushed.mGuardBroken);
    EXPECT_TRUE(crushed.mStaggersCreature);
    EXPECT_GT(crushed.mDamageScale, 1.0f);
}

TEST(CreatureCombatTest, SteamCenturionSparksAndReboundsLightEdgedStrikes)
{
    const auto steam = classifyCreatureProfile("centurion_steam", "", 0, 2, false, 40.0f, 10);

    CreatureStrikeInput slash;
    slash.mProfile = steam;
    slash.mKind = BlowKind::Edge;
    slash.mNormalSpeed = 280.0f;
    slash.mTangentSpeed = 400.0f;
    slash.mCarriedMass = 1.2f;
    slash.mFrontDot = 0.8f;
    slash.mCreatureDeflectReady = false; // even without active brass guard, hull is metal

    const auto res = evaluateCreatureStrike(slash);
    EXPECT_TRUE(res.mSpawnSparks);
    EXPECT_EQ(res.mSoundTier, CreatureImpactSoundTier::Metal);
    EXPECT_GT(res.mEffectiveHardness, 0.85f);
    EXPECT_GT(res.mWeaponRecoil, 50.0f);
}

TEST(CreatureCombatTest, HyperArmorChargeResistsLightStagger)
{
    const auto kagouti = classifyCreatureProfile("kagouti", "", 0, 0, false, 32.0f, 4);

    CreatureStrikeInput hit;
    hit.mProfile = kagouti;
    hit.mKind = BlowKind::Edge;
    hit.mNormalSpeed = 420.0f;
    hit.mCarriedMass = 1.5f; // impulse 630 > poise 520, < hyper-armor 520*2.15
    hit.mFrontDot = -0.5f; // flank/rear so no deflect
    hit.mCreatureAttacking = false;
    EXPECT_TRUE(evaluateCreatureStrike(hit).mStaggersCreature);

    hit.mCreatureAttacking = true;
    EXPECT_FALSE(evaluateCreatureStrike(hit).mStaggersCreature);
}

TEST(CreatureCombatTest, AgileCreatureEvadesTelegraphedFrontalWindup)
{
    const auto nix = classifyCreatureProfile("nix-hound", "", 0, 0, false, 22.0f, 2);
    CreatureEvadeInput in;
    in.mProfile = nix;
    in.mDistance = 95.0f;
    in.mFrontDot = 0.8f;
    in.mAttackerWindingOrSwinging = true;
    in.mEvadeReady = true;

    const auto ev = evaluateCreatureEvade(in);
    EXPECT_TRUE(ev.mShouldEvade);
    EXPECT_GT(ev.mBackSpeed, 100.0f);
    EXPECT_GT(ev.mLateralSpeed, 80.0f);
}

TEST(CreatureCombatTest, PlayerActiveParryStaggersKagoutiWhileDaggerPassiveGuardBreaksVsSteamCenturion)
{
    const auto kagouti = classifyCreatureProfile("kagouti", "", 0, 0, false, 32.0f, 4);
    PlayerVsCreatureBlockInput parryIn;
    parryIn.mCreature = kagouti;
    parryIn.mAttackStrength = 0.9f;
    parryIn.mRawDamage = 18.0f;
    parryIn.mGuardActive = true;
    parryIn.mActiveParryWindow = true;
    parryIn.mHasWeapon = true;
    parryIn.mGuardItemWeight = 16.0f;
    parryIn.mFacingDot = 0.9f;
    parryIn.mBlockSkill = 55.0f;

    const auto parryRes = evaluatePlayerVsCreatureBlock(parryIn);
    EXPECT_EQ(parryRes.mOutcome, PlayerCreatureBlockOutcome::Parried);
    EXPECT_FLOAT_EQ(parryRes.mDamageMultiplier, 0.0f);
    EXPECT_TRUE(parryRes.mStaggersCreature);
    EXPECT_GT(parryRes.mCreatureRecoilSpeed, 50.0f);

    const auto steam = classifyCreatureProfile("centurion_steam", "", 0, 2, false, 40.0f, 10);
    PlayerVsCreatureBlockInput crushIn;
    crushIn.mCreature = steam;
    crushIn.mAttackStrength = 1.0f;
    crushIn.mRawDamage = 35.0f;
    crushIn.mGuardActive = true;
    crushIn.mActiveParryWindow = false;
    crushIn.mHasWeapon = true;
    crushIn.mHasShield = false;
    crushIn.mGuardItemWeight = 3.0f; // light dagger
    crushIn.mFacingDot = 0.9f;
    crushIn.mBlockSkill = 20.0f;
    crushIn.mFatigueRatio = 0.3f;

    const auto crushRes = evaluatePlayerVsCreatureBlock(crushIn);
    EXPECT_EQ(crushRes.mOutcome, PlayerCreatureBlockOutcome::GuardBroken);
    EXPECT_TRUE(crushRes.mBreaksPlayerGuard);
    EXPECT_GT(crushRes.mDamageMultiplier, 0.2f);
}

TEST(CreatureCombatTest, HighSpeedBladeStrikeKeepsNixHoundKnockbackGrounded)
{
    const auto nix = classifyCreatureProfile("nix-hound", "", 0, 0, false, 22.0f, 2);
    EXPECT_GE(nix.mMassKg, 65.0f);

    CreatureStrikeInput heavyTwoHander;
    heavyTwoHander.mProfile = nix;
    heavyTwoHander.mKind = BlowKind::Edge;
    heavyTwoHander.mNormalSpeed = 1555.0f;
    heavyTwoHander.mTangentSpeed = 900.0f;
    heavyTwoHander.mCarriedMass = 2.4f;
    heavyTwoHander.mFrontDot = 0.8f;

    const auto res = evaluateCreatureStrike(heavyTwoHander);
    EXPECT_TRUE(res.mStaggersCreature);
    EXPECT_LE(res.mKnockbackSpeed, 125.0f);
    EXPECT_LE(res.mKnockbackLift, 12.0f);
}

TEST(CreatureCombatTest, TribunalAndBloodmoonCreaturesHaveDistinctProfiles)
{
    const auto verminous = classifyCreatureProfile("fabricant_verminous", "", 0, 2, false, 24.0f, 12);
    EXPECT_EQ(verminous.mMaterial, CreatureMaterial::Metal);
    EXPECT_EQ(verminous.mDefense, CreatureDefenseStyle::AgileEvade);
    EXPECT_GT(verminous.mEvadeImpulse, 180.0f);

    const auto imperfect = classifyCreatureProfile("fabricant_imperfect", "", 0, 2, false, 48.0f, 35);
    EXPECT_EQ(imperfect.mMaterial, CreatureMaterial::Metal);
    EXPECT_EQ(imperfect.mDefense, CreatureDefenseStyle::BrassGuard);
    EXPECT_TRUE(imperfect.mShockFeedback);
    EXPECT_GE(imperfect.mMassKg, 350.0f);

    const auto snowBear = classifyCreatureProfile("bm_bear_snow", "", 0, 0, false, 36.0f, 15);
    EXPECT_EQ(snowBear.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(snowBear.mDefense, CreatureDefenseStyle::ClawSwat);
    EXPECT_TRUE(snowBear.mHasHyperArmorAttack);
    EXPECT_GE(snowBear.mMassKg, 260.0f);

    const auto werewolf = classifyCreatureProfile("bm_werewolf_default", "", 0, 0, false, 28.0f, 20);
    EXPECT_EQ(werewolf.mDefense, CreatureDefenseStyle::ClawSwat);
    EXPECT_TRUE(werewolf.mHasHyperArmorAttack);

    const auto draugr = classifyCreatureProfile("bm_draugr", "", 2, 1, false, 26.0f, 14);
    EXPECT_EQ(draugr.mMaterial, CreatureMaterial::Bone);
    EXPECT_EQ(draugr.mDefense, CreatureDefenseStyle::ClawSwat);

    const auto spriggan = classifyCreatureProfile("bm_spriggan", "", 0, 0, false, 24.0f, 12);
    EXPECT_EQ(spriggan.mMaterial, CreatureMaterial::Stone);
    EXPECT_GT(spriggan.mBaseHardness, 0.5f);

    const auto durzog = classifyCreatureProfile("durzog_war", "", 0, 0, false, 28.0f, 14);
    EXPECT_EQ(durzog.mDefense, CreatureDefenseStyle::HornAndHide);
    EXPECT_GT(durzog.mArmoredZoneHardness, 0.65f);
}

TEST(CreatureCombatTest, UnarmedForearmShellAndPalmParryDefendAgainstCreatures)
{
    const auto wolf = classifyCreatureProfile("bm_wolf_grey", "", 0, 0, false, 22.0f, 5);

    PlayerVsCreatureBlockInput palmIn;
    palmIn.mCreature = wolf;
    palmIn.mAttackStrength = 0.8f;
    palmIn.mRawDamage = 12.0f;
    palmIn.mGuardActive = true;
    palmIn.mUnarmedGuard = true;
    palmIn.mActiveParryWindow = true;
    palmIn.mBlockSkill = 55.0f;
    palmIn.mFatigueRatio = 0.9f;
    palmIn.mFacingDot = 0.9f;

    const auto parryRes = evaluatePlayerVsCreatureBlock(palmIn);
    EXPECT_EQ(parryRes.mOutcome, PlayerCreatureBlockOutcome::Parried);
    EXPECT_FLOAT_EQ(parryRes.mDamageMultiplier, 0.0f);
    EXPECT_TRUE(parryRes.mStaggersCreature);
    EXPECT_FALSE(parryRes.mSpawnSparks);

    // Passive held forearm shell at moderate H2H absorbs nearly all damage; at master H2H absorbs 100%.
    palmIn.mActiveParryWindow = false;
    const auto shellMid = evaluatePlayerVsCreatureBlock(palmIn);
    EXPECT_EQ(shellMid.mOutcome, PlayerCreatureBlockOutcome::Blocked);
    EXPECT_LT(shellMid.mDamageMultiplier, 0.08f);

    palmIn.mBlockSkill = 90.0f;
    const auto shellMaster = evaluatePlayerVsCreatureBlock(palmIn);
    EXPECT_EQ(shellMaster.mOutcome, PlayerCreatureBlockOutcome::Blocked);
    EXPECT_FLOAT_EQ(shellMaster.mDamageMultiplier, 0.0f);

    // Exhausted novice bare-handed shell is broken by a heavy Steam Centurion slam.
    const auto steam = classifyCreatureProfile("centurion_steam", "", 0, 2, false, 40.0f, 10);
    palmIn.mCreature = steam;
    palmIn.mRawDamage = 38.0f;
    palmIn.mAttackStrength = 1.0f;
    palmIn.mBlockSkill = 20.0f;
    palmIn.mFatigueRatio = 0.35f;
    const auto crushed = evaluatePlayerVsCreatureBlock(palmIn);
    EXPECT_EQ(crushed.mOutcome, PlayerCreatureBlockOutcome::GuardBroken);
    EXPECT_TRUE(crushed.mBreaksPlayerGuard);
}

TEST(CreatureCombatTest, ParsesCustomCreatureConfigWithPrecedenceAndTolerance)
{
    struct RuleGuard
    {
        ~RuleGuard() { clearCustomCreatureProfileRules(); }
    } guard;

    clearCustomCreatureProfileRules();
    const char* cfg1 = R"(
# Mod pack 1
[custom_beetle]
match = glass_beetle, crystal_scarab
material = chitin
defense = carapace
base_hardness = 0.40
armored_hardness = 0.72
mass_kg = 88
deflect_strength = 470
poise = 350
deflect_cooldown = 1.9

[flying_imp_only]
match = _imp_
flies = true
material = flesh
defense = aerial_swoop
base_hardness = 0.14
armored_hardness = 0.24
mass_kg = 28
poise = 160

[bad_lines_tolerated]
match = bogus_test
bad_key = 123
material = invalid_mat
base_hardness = not_a_number
)";

    const auto p1 = parseCreatureProfileConfig(cfg1, "pack1.cfg");
    EXPECT_EQ(p1.mRules.size(), 3u);
    EXPECT_EQ(p1.mWarnings.size(), 3u); // unknown key, bad material, bad float
    appendCustomCreatureProfileRules(p1.mRules);

    const char* cfg2 = R"(
; Later pack overrides the substring rule and targets one exact boss ID
[override_beetle]
match = glass_beetle
material = stone
defense = claw_swat
base_hardness = 0.62
armored_hardness = 0.80
mass_kg = 140
poise = 490

[exact_boss]
id = glass_beetle_king
material = metal
defense = brass_guard
base_hardness = 0.76
armored_hardness = 0.90
mass_kg = 260
deflect_strength = 820
poise = 700
shock_feedback = true
)";
    const auto p2 = parseCreatureProfileConfig(cfg2, "pack2.cfg");
    EXPECT_EQ(p2.mRules.size(), 2u);
    EXPECT_TRUE(p2.mWarnings.empty());
    appendCustomCreatureProfileRules(p2.mRules);
    EXPECT_EQ(customCreatureProfileRuleCount(), 5u);

    // Later match rule overrides earlier match rule
    const auto beetle = classifyCreatureProfile("mod_glass_beetle_01", "", 0, 0, false, 28.0f, 8);
    EXPECT_EQ(beetle.mMaterial, CreatureMaterial::Stone);
    EXPECT_EQ(beetle.mDefense, CreatureDefenseStyle::ClawSwat);
    EXPECT_FLOAT_EQ(beetle.mMassKg, 140.0f);

    // Exact ID beats substring match
    const auto king = classifyCreatureProfile("GLASS_BEETLE_KING", "", 0, 0, false, 36.0f, 18);
    EXPECT_EQ(king.mMaterial, CreatureMaterial::Metal);
    EXPECT_EQ(king.mDefense, CreatureDefenseStyle::BrassGuard);
    EXPECT_TRUE(king.mShockFeedback);
    EXPECT_FLOAT_EQ(king.mPoiseThreshold, 700.0f);

    // `flies = true` filter matches flying imps but ignores non-flying ground creatures
    const auto flyingImp = classifyCreatureProfile("t_cyr_imp_01", "", 0, 0, true, 18.0f, 4);
    EXPECT_EQ(flyingImp.mDefense, CreatureDefenseStyle::AerialSwoop);
    EXPECT_FLOAT_EQ(flyingImp.mMassKg, 28.0f);

    const auto groundNonImp = classifyCreatureProfile("ground_imp_statue", "", 0, 0, false, 24.0f, 4);
    EXPECT_NE(groundNonImp.mDefense, CreatureDefenseStyle::AerialSwoop);
}

TEST(CreatureCombatTest, TamrielDataPackIsConservativeAndProtectsVanillaRoster)
{
    struct RuleGuard
    {
        ~RuleGuard() { clearCustomCreatureProfileRules(); }
    } guard;

    std::filesystem::path cfgPath;
    for (const char* candidate : { "files/data/ragdoll/creatures/tamriel_data.cfg",
             "../files/data/ragdoll/creatures/tamriel_data.cfg",
             "../../files/data/ragdoll/creatures/tamriel_data.cfg",
             "../../../files/data/ragdoll/creatures/tamriel_data.cfg" })
    {
        if (std::filesystem::is_regular_file(candidate))
        {
            cfgPath = candidate;
            break;
        }
    }
    ASSERT_FALSE(cfgPath.empty()) << "Could not locate files/data/ragdoll/creatures/tamriel_data.cfg";

    std::ifstream in(cfgPath, std::ios::binary);
    ASSERT_TRUE(in.good());
    std::ostringstream ss;
    ss << in.rdbuf();
    const auto parsed = parseCreatureProfileConfig(ss.str(), "tamriel_data.cfg");
    EXPECT_TRUE(parsed.mWarnings.empty());
    ASSERT_GE(parsed.mRules.size(), 20u);

    // Conservative balance invariants for blind Tamriel Rebuilt / Project Tamriel play:
    for (const auto& rule : parsed.mRules)
    {
        EXPECT_LE(rule.mProfile.mBaseHardness, 0.78f) << rule.mName;
        EXPECT_LE(rule.mProfile.mArmoredZoneHardness, 0.85f) << rule.mName;
        EXPECT_LE(rule.mProfile.mDeflectStrength, 900.0f) << rule.mName;
        EXPECT_LE(rule.mProfile.mPoiseThreshold, 800.0f) << rule.mName;
        EXPECT_LE(rule.mProfile.mMassKg, 400.0f) << rule.mName;
    }

    clearCustomCreatureProfileRules();
    const auto vanillaGiantNetch
        = classifyCreatureProfile("netch_bull_giant", "meshes\\r\\netch_bull.nif", 0, 0, true, 52.0f, 8);
    const auto vanillaMudcrab = classifyCreatureProfile("mudcrab", "meshes\\r\\mudcrab.nif", 0, 0, false, 18.0f, 1);
    const auto vanillaKagouti = classifyCreatureProfile("kagouti", "meshes\\r\\kagouti.nif", 0, 0, false, 32.0f, 4);
    const auto vanillaSteam
        = classifyCreatureProfile("centurion_steam", "meshes\\r\\steam_centurion.nif", 0, 2, false, 40.0f, 10);

    appendCustomCreatureProfileRules(parsed.mRules);

    const auto minotaur = classifyCreatureProfile("T_Cyr_Cre_Minotaur_01", "meshes\\tr\\cr\\tr_minotaur.nif", 0, 0, false, 38.0f, 12);
    EXPECT_EQ(minotaur.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(minotaur.mDefense, CreatureDefenseStyle::HornAndHide);
    EXPECT_TRUE(minotaur.mHasHyperArmorAttack);

    const auto armun = classifyCreatureProfile("T_Mw_Fau_Armun_01", "meshes\\tr\\cr\\tr_armun.nif", 0, 0, false, 28.0f, 6);
    EXPECT_EQ(armun.mMaterial, CreatureMaterial::Chitin);
    EXPECT_EQ(armun.mDefense, CreatureDefenseStyle::Carapace);

    const auto sabrecat = classifyCreatureProfile("T_Sky_Fau_Sabrecat_01", "meshes\\sky\\cr\\sabrecat.nif", 0, 0, false, 26.0f, 7);
    EXPECT_EQ(sabrecat.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(sabrecat.mDefense, CreatureDefenseStyle::AgileEvade);

    const auto iceWraith = classifyCreatureProfile("T_Sky_Und_IceWraith_01", "", 2, 0, true, 22.0f, 10);
    EXPECT_EQ(iceWraith.mMaterial, CreatureMaterial::Ethereal);
    EXPECT_FLOAT_EQ(iceWraith.mBaseHardness, 0.0f);

    const auto xivilai = classifyCreatureProfile("T_Dae_Cre_Xivilai_01", "", 1, 0, false, 32.0f, 16);
    EXPECT_EQ(xivilai.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(xivilai.mDefense, CreatureDefenseStyle::ClawSwat);

    const auto gargoyle = classifyCreatureProfile("T_Cyr_Cre_Gargoyle_01", "", 0, 0, false, 34.0f, 14);
    EXPECT_EQ(gargoyle.mMaterial, CreatureMaterial::Stone);

    const auto swampTroll = classifyCreatureProfile("T_Mw_Cre_SwampTroll_01", "", 0, 0, false, 34.0f, 10);
    EXPECT_EQ(swampTroll.mMaterial, CreatureMaterial::Hide);
    EXPECT_EQ(swampTroll.mDefense, CreatureDefenseStyle::ClawSwat);

    // Vanilla Morrowind creatures must remain bit-for-bit identical after loading TR pack!
    const auto giantNetch = classifyCreatureProfile("netch_bull_giant", "meshes\\r\\netch_bull.nif", 0, 0, true, 52.0f, 8);
    EXPECT_EQ(giantNetch.mMaterial, vanillaGiantNetch.mMaterial);
    EXPECT_EQ(giantNetch.mDefense, vanillaGiantNetch.mDefense);
    EXPECT_FLOAT_EQ(giantNetch.mMassKg, vanillaGiantNetch.mMassKg);

    const auto mudcrab = classifyCreatureProfile("mudcrab", "meshes\\r\\mudcrab.nif", 0, 0, false, 18.0f, 1);
    EXPECT_EQ(mudcrab.mMaterial, vanillaMudcrab.mMaterial);
    EXPECT_EQ(mudcrab.mDefense, vanillaMudcrab.mDefense);

    const auto kagouti = classifyCreatureProfile("kagouti", "meshes\\r\\kagouti.nif", 0, 0, false, 32.0f, 4);
    EXPECT_EQ(kagouti.mMaterial, vanillaKagouti.mMaterial);
    EXPECT_EQ(kagouti.mDefense, vanillaKagouti.mDefense);

    const auto steam = classifyCreatureProfile("centurion_steam", "meshes\\r\\steam_centurion.nif", 0, 2, false, 40.0f, 10);
    EXPECT_EQ(steam.mMaterial, vanillaSteam.mMaterial);
    EXPECT_EQ(steam.mDefense, vanillaSteam.mDefense);
}

TEST(CreatureCombatTest, LowLevelCreaturesEvadeRarelyAndNeverTwiceInARow)
{
    const auto rat = classifyCreatureProfile("rat", "", 0, 0, false, 14.0f, 1);
    ASSERT_EQ(rat.mDefense, CreatureDefenseStyle::AgileEvade);

    // Level <= 5 (rat L1 and L5): ~1 in 5 swings overall, strictly 0 consecutive evades.
    for (int level : { 1, 2, 5 })
    {
        bool prevEvaded = false;
        int evades = 0;
        int consecutive = 0;
        constexpr int totalSwings = 200;
        for (int s = 1; s <= totalSwings; ++s)
        {
            CreatureEvadeInput in;
            in.mProfile = rat;
            in.mDistance = 60.0f;
            in.mFrontDot = 0.9f;
            in.mAttackerWindingOrSwinging = true;
            in.mEvadeReady = true;
            in.mCreatureLevel = level;
            in.mEvadedPreviousSwing = prevEvaded;
            in.mSwingRoll = static_cast<std::uint32_t>(s) ^ 0x1234u;
            const auto res = evaluateCreatureEvade(in);
            if (res.mShouldEvade)
            {
                if (prevEvaded)
                    ++consecutive;
                ++evades;
            }
            prevEvaded = res.mShouldEvade;
        }
        EXPECT_EQ(consecutive, 0) << "level " << level;
        EXPECT_GE(evades, 25) << "level " << level; // ~40 expected (20%)
        EXPECT_LE(evades, 55) << "level " << level;
    }

    // Level > 5 (level 6 and hunger level 11): retains full reactive evade whenever ready.
    const auto hunger = classifyCreatureProfile("hunger", "", 1, 0, false, 28.0f, 11);
    ASSERT_EQ(hunger.mDefense, CreatureDefenseStyle::AgileEvade);
    for (int level : { 6, 11 })
    {
        int evades = 0;
        for (int s = 1; s <= 10; ++s)
        {
            CreatureEvadeInput in;
            in.mProfile = hunger;
            in.mDistance = 80.0f;
            in.mFrontDot = 0.9f;
            in.mAttackerWindingOrSwinging = true;
            in.mEvadeReady = true;
            in.mCreatureLevel = level;
            in.mEvadedPreviousSwing = (s > 1);
            in.mSwingRoll = static_cast<std::uint32_t>(s);
            if (evaluateCreatureEvade(in).mShouldEvade)
                ++evades;
        }
        EXPECT_EQ(evades, 10) << "level " << level;
    }
}
