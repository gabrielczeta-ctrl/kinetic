-- KINETIC test arena (user 11-26: "a test scenario on plain terrain and a menu
-- that allows me to change opponent (multiple levels/tiers) and settings so I
-- can test multiple player playstyles"). Shared data: the levels, the
-- playstyles, the gear, the menu's rows. Used by the global script (spawning,
-- items) and the player script (the menu, your own stats). No world access.
local core = require('openmw.core')
local types = require('openmw.types')

local data = {}

-- Levels, for you and for the opponents. `weapon` goes on the playstyle's
-- skill, `magic` on Destruction (and the other schools a little lower),
-- `armor` on the armor class worn, `block` on Block.
data.tiers = {
    { key = 'novice', label = 'Novice (level 2)', level = 2, health = 60, magicka = 80,
        attributes = { strength = 45, intelligence = 50, willpower = 45, agility = 45, speed = 45, endurance = 45,
            personality = 40, luck = 40 },
        weapon = 35, block = 30, armor = 30, magic = 35, athletics = 35 },
    { key = 'apprentice', label = 'Apprentice (level 8)', level = 8, health = 110, magicka = 120,
        attributes = { strength = 60, intelligence = 60, willpower = 55, agility = 55, speed = 50, endurance = 60,
            personality = 40, luck = 45 },
        weapon = 55, block = 45, armor = 45, magic = 55, athletics = 45 },
    { key = 'journeyman', label = 'Journeyman (level 18)', level = 18, health = 180, magicka = 170,
        attributes = { strength = 75, intelligence = 70, willpower = 65, agility = 70, speed = 60, endurance = 75,
            personality = 45, luck = 50 },
        weapon = 70, block = 60, armor = 60, magic = 70, athletics = 55 },
    { key = 'expert', label = 'Expert (level 30)', level = 30, health = 280, magicka = 230,
        attributes = { strength = 90, intelligence = 85, willpower = 80, agility = 85, speed = 70, endurance = 90,
            personality = 50, luck = 55 },
        weapon = 85, block = 75, armor = 75, magic = 85, athletics = 65 },
    { key = 'master', label = 'Master (level 50)', level = 50, health = 400, magicka = 320,
        attributes = { strength = 100, intelligence = 100, willpower = 100, agility = 100, speed = 75,
            endurance = 100, personality = 60, luck = 60 },
        weapon = 100, block = 100, armor = 100, magic = 100, athletics = 70 },
}

-- Playstyles, for you and for the opponents. `family` names the weapon as the
-- game's records do ('<material> <family>'); `type` finds one when the
-- material has no such weapon. A two-handed weapon takes no shield.
local T = types.Weapon.TYPE
data.styles = {
    { key = 'sword_shield', label = 'Sword and shield', family = 'longsword', type = T.LongBladeOneHand,
        shield = true, skill = 'longblade' },
    { key = 'axe_shield', label = 'Axe and shield', family = 'war axe', type = T.AxeOneHand, shield = true,
        skill = 'axe' },
    { key = 'mace_shield', label = 'Mace and shield', family = 'mace', type = T.BluntOneHand, shield = true,
        skill = 'bluntweapon' },
    { key = 'claymore', label = 'Claymore (two-handed)', family = 'claymore', type = T.LongBladeTwoHand,
        skill = 'longblade' },
    { key = 'battleaxe', label = 'Battle axe (two-handed)', family = 'battle axe', type = T.AxeTwoHand,
        skill = 'axe' },
    { key = 'warhammer', label = 'Warhammer (two-handed)', family = 'warhammer', type = T.BluntTwoClose,
        skill = 'bluntweapon' },
    { key = 'spear', label = 'Spear', family = 'spear', type = T.SpearTwoWide, skill = 'spear' },
    { key = 'staff', label = 'Staff', family = 'staff', type = T.BluntTwoWide, skill = 'bluntweapon' },
    { key = 'shortsword', label = 'Short sword', family = 'shortsword', type = T.ShortBladeOneHand,
        skill = 'shortblade' },
    { key = 'dagger', label = 'Dagger', family = 'dagger', type = T.ShortBladeOneHand, skill = 'shortblade' },
    { key = 'fists', label = 'Hand to hand', skill = 'handtohand' },
    { key = 'archer', label = 'Archer (bow)', family = 'long bow', type = T.MarksmanBow, ammo = T.Arrow,
        skill = 'marksman' },
    { key = 'mage', label = 'Destruction mage (spells only)', spells = true, skill = 'destruction' },
    { key = 'battlemage', label = 'Battlemage (sword and spells)', family = 'longsword',
        type = T.LongBladeOneHand, spells = true, skill = 'longblade' },
}

data.armors = {
    { key = 'none', label = 'None' },
    -- Per level (novice .. master): the material whose pieces are worn.
    { key = 'light', label = 'Light', skill = 'lightarmor',
        materials = { 'netch_leather', 'chitin', 'chitin', 'glass', 'glass' } },
    { key = 'medium', label = 'Medium', skill = 'mediumarmor',
        materials = { 'bonemold', 'bonemold', 'bonemold', 'orcish', 'orcish' } },
    { key = 'heavy', label = 'Heavy', skill = 'heavyarmor',
        materials = { 'iron', 'steel', 'steel', 'ebony', 'daedric' } },
}

-- Weapon materials; 'By level' takes the level's own.
data.materials = { 'iron', 'steel', 'silver', 'glass', 'ebony', 'daedric', 'enchanted (fire)', 'enchanted (frost)', 'enchanted (shock)' }
data.tierMaterials = { 'iron', 'steel', 'steel', 'ebony', 'daedric' }

-- Who the opponents are: game NPC records (their race, face and name; a
-- copy, without their own gear). 'By level' picks the one listed for it.
data.opponents = {
    { id = nil, label = 'By level' },
    { id = 'rostlogi', label = 'Rostlogi (Nord)' },
    { id = 'a shady smuggler', label = 'Shady Smuggler (Imperial)' },
    { id = 'a smuggler boss', label = 'Smuggler Boss (Imperial)' },
    { id = 'Melar Baram', label = 'Melar Baram (Dark Elf)' },
    { id = 'dura gra-bol', label = 'Dura gra-Bol (Orc)' },
    { id = 'Koffutto Gilgar', label = 'Koffutto Gilgar (Orc)' },
    { id = 'tralan', label = 'Tralan (Redguard)' },
    { id = 'bandit_scruffy_de_hrggh', label = 'Gaban Bandit (Breton)' },
    { id = 'alveleg', label = 'Alveleg (Wood Elf)' },
    { id = 'uulernil', label = 'Uulernil (High Elf)' },
    { id = "j'othri_dar", label = "Jo'Thri-Dar (Khajiit)" },
    { id = 'Onasha', label = 'Onasha (Argonian)' },
    -- Guards fight as Warriors so a copy never starts the arrest dialogue.
    { id = 'hlaalu guard', label = 'Hlaalu Guard (Dark Elf)', class = 'warrior' },
    { id = 'redoran guard male', label = 'Redoran Guard (Dark Elf)', class = 'warrior' },
    { id = 'telvanni guard', label = 'Telvanni Guard (Dark Elf)', class = 'warrior' },
    { id = 'ordinator wander', label = 'Temple Ordinator', class = 'warrior' },
    { id = 'Imperial Guard', label = 'Imperial Legion Guard', class = 'warrior' },
    { id = 'imperial archer', label = 'Imperial Archer', class = 'warrior' },
    { id = 'todd', label = "Todd's Super Tester Guy", class = 'warrior' },
    { id = 'player', label = 'A copy of you' },
}
data.tierOpponents = { 'rostlogi', 'a shady smuggler', 'hlaalu guard', 'ordinator wander', 'todd' }

-- Creatures from base Morrowind.esm, grouped by family so clicking through
-- the arena menu stays fast. `fly = true` spawns elevated in the air.
data.creatures = {
    beasts = {
        { id = nil, label = 'Random beast', creature = true },
        { id = 'mudcrab', label = 'Mudcrab (lvl 1)', creature = true },
        { id = 'Rat', label = 'Giant Rat (lvl 2)', creature = true },
        { id = 'scrib', label = 'Scrib (lvl 1)', creature = true },
        { id = 'kwama forager', label = 'Kwama Forager (lvl 2)', creature = true },
        { id = 'kwama warrior', label = 'Kwama Warrior (lvl 3)', creature = true },
        { id = 'nix-hound', label = 'Nix-Hound (lvl 2)', creature = true },
        { id = 'alit', label = 'Alit (lvl 3)', creature = true },
        { id = 'kagouti', label = 'Kagouti (lvl 4)', creature = true },
        { id = 'cliff racer', label = 'Cliff Racer (lvl 4, flying)', creature = true, fly = true },
        { id = 'shalk', label = 'Shalk (lvl 6)', creature = true },
        { id = 'netch_bull', label = 'Bull Netch (lvl 4, flying)', creature = true, fly = true },
    },
    undead = {
        { id = nil, label = 'Random undead / Sixth House', creature = true },
        { id = 'skeleton', label = 'Skeleton (lvl 3)', creature = true },
        { id = 'skeleton archer', label = 'Skeleton Archer (lvl 3)', creature = true },
        { id = 'skeleton warrior', label = 'Skeleton Warrior (lvl 7)', creature = true },
        { id = 'skeleton champion', label = 'Skeleton Champion (lvl 10)', creature = true },
        { id = 'bonewalker', label = 'Bonewalker (lvl 4)', creature = true },
        { id = 'Bonewalker_Greater', label = 'Greater Bonewalker (lvl 7)', creature = true },
        { id = 'bonelord', label = 'Bonelord (lvl 8)', creature = true },
        { id = 'ancestor_ghost', label = 'Ancestor Ghost (lvl 1)', creature = true, fly = true },
        { id = 'ash_slave', label = 'Ash Slave (lvl 5)', creature = true },
        { id = 'ash_zombie', label = 'Ash Zombie (lvl 8)', creature = true },
        { id = 'ash_ghoul', label = 'Ash Ghoul (lvl 15)', creature = true },
        { id = 'ascended_sleeper', label = 'Ascended Sleeper (lvl 25)', creature = true },
    },
    daedra = {
        { id = nil, label = 'Random Daedra / Atronach', creature = true },
        { id = 'scamp', label = 'Scamp (lvl 5)', creature = true },
        { id = 'clannfear', label = 'Clannfear (lvl 7)', creature = true },
        { id = 'atronach_flame', label = 'Flame Atronach (lvl 7)', creature = true },
        { id = 'atronach_frost', label = 'Frost Atronach (lvl 9)', creature = true },
        { id = 'atronach_storm', label = 'Storm Atronach (lvl 15)', creature = true },
        { id = 'dremora', label = 'Dremora (lvl 9)', creature = true },
        { id = 'dremora_lord', label = 'Dremora Lord (lvl 12)', creature = true },
        { id = 'daedroth', label = 'Daedroth (lvl 12)', creature = true },
        { id = 'hunger', label = 'Hunger (lvl 11)', creature = true },
        { id = 'ogrim', label = 'Ogrim (lvl 11)', creature = true },
        { id = 'ogrim titan', label = 'Ogrim Titan (lvl 15)', creature = true },
        { id = 'winged twilight', label = 'Winged Twilight (lvl 15)', creature = true, fly = true },
        { id = 'golden saint', label = 'Golden Saint (lvl 20)', creature = true },
    },
    dwemer = {
        { id = nil, label = 'Random Dwemer construct', creature = true },
        { id = 'centurion_spider', label = 'Centurion Spider (lvl 3)', creature = true },
        { id = 'centurion_sphere', label = 'Centurion Sphere (lvl 5)', creature = true },
        { id = 'centurion_steam', label = 'Steam Centurion (lvl 10)', creature = true },
    },
    starter = {
        { id = nil, label = 'Random starter creature', creature = true },
        { id = 'mudcrab', label = 'Mudcrab (lvl 1)', creature = true },
        { id = 'Rat', label = 'Giant Rat (lvl 2)', creature = true },
        { id = 'scrib', label = 'Scrib (lvl 1)', creature = true },
        { id = 'kwama forager', label = 'Kwama Forager (lvl 2)', creature = true },
        { id = 'kwama warrior', label = 'Kwama Warrior (lvl 3)', creature = true },
        { id = 'nix-hound', label = 'Nix-Hound (lvl 2)', creature = true },
        { id = 'alit', label = 'Alit (lvl 3)', creature = true },
        { id = 'kagouti', label = 'Kagouti (lvl 4)', creature = true },
        { id = 'cliff racer', label = 'Cliff Racer (lvl 4, flying)', creature = true, fly = true },
        { id = 'shalk', label = 'Shalk (lvl 6)', creature = true },
        { id = 'skeleton', label = 'Skeleton (lvl 3)', creature = true },
        { id = 'skeleton archer', label = 'Skeleton Archer (lvl 3)', creature = true },
        { id = 'ancestor_ghost', label = 'Ancestor Ghost (lvl 1)', creature = true, fly = true },
        { id = 'scamp', label = 'Scamp (lvl 5)', creature = true },
    },
}

data.allCreatures = {}
for _, groupName in ipairs({ 'beasts', 'undead', 'daedra', 'dwemer' }) do
    local list = data.creatures[groupName]
    for i = 2, #list do
        data.allCreatures[#data.allCreatures + 1] = list[i]
    end
end

data.enemyCategories = {
    { key = 'humanoids', label = 'Humanoids (all races & factions)', list = data.opponents },
    { key = 'beasts', label = 'Creatures: Beasts & Wildlife', list = data.creatures.beasts, isCreature = true },
    { key = 'undead', label = 'Creatures: Undead & Sixth House', list = data.creatures.undead, isCreature = true },
    { key = 'daedra', label = 'Creatures: Daedra & Atronachs', list = data.creatures.daedra, isCreature = true },
    { key = 'dwemer', label = 'Creatures: Dwemer Constructs', list = data.creatures.dwemer, isCreature = true },
    { key = 'all', label = 'Anything (NPCs + Creatures mix)', list = { { id = nil, label = 'Random NPC or creature', mixed = true } }, isMixed = true },
}

data.counts = { 1, 2, 3, 4 }
data.distances = { { 250, 'Close (250)' }, { 500, 'Medium (500)' }, { 1000, 'Far (1000)' } }

-- Playable arena venues selectable directly inside the Kinetic Arena menu.
-- Every exterior coordinate is verified against base Morrowind.esm terrain,
-- static architecture, and actor placement for wide unobstructed fights.
data.stages = {
    {
        key = 'colosseum',
        label = 'Colosseum Pit',
        tag = 'SAND PIT  |  TORCHLIT ARENA',
        cell = 'KINETIC Duel Arena',
        fallbackCell = 'Vivec, Arena Pit',
        isExterior = false,
        x = 14.0, y = -220.0, z = -440.0, yaw = 0.0,
    },
    {
        key = 'flat_floor',
        label = 'Proving Ground',
        tag = 'FLAT FLOOR  |  PURE PHYSICS',
        cell = 'OpenMW Ragdoll Test Floor',
        isExterior = false,
        x = 0.0, y = 0.0, z = 64.0, yaw = 0.0,
    },
    {
        key = 'vivec_temple',
        label = 'Vivec Temple Plaza',
        tag = 'VELOTHI PLAZA  |  UNDER BAAR DAU',
        cell = 'Vivec, Temple',
        isExterior = true,
        gridX = 4, gridY = -13,
        x = 33400.0, y = -101504.0, z = 1054.0, yaw = -1.57,
    },
    {
        key = 'shrine_of_azura',
        label = 'Shrine of Azura',
        tag = 'COASTAL CLIFFS  |  COLOSSAL STATUE',
        cell = "Azura's Coast",
        isExterior = true,
        gridX = 19, gridY = -8,
        x = 159644.0, y = -61018.0, z = 2146.0, yaw = 1.89,
    },
    {
        key = 'ghostgate',
        label = 'Ghostgate',
        tag = 'ASHLANDS  |  GLOWING GHOSTFENCE',
        cell = 'Ghostgate',
        isExterior = true,
        gridX = 2, gridY = 4,
        x = 21261.0, y = 38583.0, z = 1219.0, yaw = 0.0,
    },
    {
        key = 'tel_vos',
        label = 'Tel Vos',
        tag = 'GRAZELANDS  |  MUSHROOM CASTLE',
        cell = 'Tel Vos',
        isExterior = true,
        gridX = 10, gridY = 14,
        x = 82944.0, y = 119296.0, z = 3096.0, yaw = 1.63,
    },
    {
        key = 'red_mountain',
        label = 'Dagoth Ur Rim',
        tag = 'RED MOUNTAIN  |  VOLCANIC CALDERA',
        cell = 'Dagoth Ur',
        isExterior = true,
        gridX = 2, gridY = 8,
        x = 20250.0, y = 70220.0, z = 11639.0, yaw = -1.42,
    },
    {
        key = 'bal_fell',
        label = 'Bal Fell Ruins',
        tag = 'DAEDRIC RUINS  |  OBSIDIAN SPIRES',
        cell = 'Bal Fell',
        isExterior = true,
        gridX = 8, gridY = -12,
        x = 73450.0, y = -97700.0, z = 988.0, yaw = 1.08,
    },
    {
        key = 'dagon_fel',
        label = 'Dagon Fel Ridge',
        tag = 'SHEOGORAD  |  NORTHERN COAST',
        cell = 'Dagon Fel',
        isExterior = true,
        gridX = 7, gridY = 22,
        x = 64520.0, y = 183740.0, z = 514.0, yaw = -2.21,
    },
}

-- One-click encounter presets on the Arena & Presets landing tab.
-- Applying a preset configures the opponent side without wiping your loadout.
data.quickPresets = {
    {
        key = 'duel_steel',
        label = 'Duel of Steel',
        subtitle = '1v1  |  Hlaalu Guard  |  Sword & Shield',
        badge = '1v1',
        patch = { foeCategory = 1, foeRandom = 1, foe = 14, foeTier = 4, foeStyle = 1, foeArmor = 3, foeMaterial = 1, count = 1, distance = 1, behaviour = 1 },
    },
    {
        key = 'heavy_clash',
        label = 'Claymore Clash',
        subtitle = '1v1  |  Nord Warrior  |  2H Heavy',
        badge = 'HEAVY',
        patch = { foeCategory = 1, foeRandom = 1, foe = 2, foeTier = 5, foeStyle = 4, foeArmor = 4, foeMaterial = 1, count = 1, distance = 1, behaviour = 1 },
    },
    {
        key = 'guard_gauntlet',
        label = 'Guard Gauntlet',
        subtitle = '3v1  |  Mixed Arms  |  Journeyman',
        badge = '3v1',
        patch = { foeCategory = 1, foeRandom = 2, foe = 14, foeTier = 4, foeStyle = 1, foeArmor = 3, foeMaterial = 1, count = 3, distance = 2, behaviour = 1 },
    },
    {
        key = 'pit_brawler',
        label = 'Pit Brawler',
        subtitle = '1v1  |  Orc Hand-to-Hand  |  Unarmored',
        badge = 'FISTS',
        patch = { foeCategory = 1, foeRandom = 1, foe = 6, foeTier = 4, foeStyle = 11, foeArmor = 1, foeMaterial = 1, count = 1, distance = 1, behaviour = 1 },
    },
    {
        key = 'daedra_ambush',
        label = 'Daedra Ambush',
        subtitle = '2v1  |  Random Daedra & Atronachs',
        badge = 'DAEDRA',
        patch = { foeCategory = 4, foeRandom = 2, foe = 1, count = 2, distance = 2, behaviour = 1 },
    },
    {
        key = 'undead_crypt',
        label = 'Crypt Rising',
        subtitle = '3v1  |  Skeletons & Sixth House',
        badge = 'UNDEAD',
        patch = { foeCategory = 3, foeRandom = 2, foe = 1, count = 3, distance = 2, behaviour = 1 },
    },
    {
        key = 'arcane_duel',
        label = 'Arcane Duel',
        subtitle = '1v1  |  High Elf Destruction Mage',
        badge = 'MAGIC',
        patch = { foeCategory = 1, foeRandom = 1, foe = 11, foeTier = 5, foeStyle = 13, foeArmor = 1, foeMaterial = 1, count = 1, distance = 2, behaviour = 1 },
    },
    {
        key = 'training_dummy',
        label = 'Training Dummy',
        subtitle = '1x  |  Standing Guard  |  Test Moves',
        badge = 'DRILL',
        patch = { foeCategory = 1, foeRandom = 1, foe = 14, foeTier = 4, foeStyle = 1, foeArmor = 3, foeMaterial = 1, count = 1, distance = 1, behaviour = 2 },
    },
}

-- One-click player build archetypes on the Your Loadout tab.
data.playerPresets = {
    {
        key = 'knight',
        label = 'Knight',
        patch = { style = 1, tier = 4, armor = 4, material = 1, playerSpells = 1, moveStat = 1, acroStat = 1 },
    },
    {
        key = 'greatsword',
        label = '2H Claymore',
        patch = { style = 4, tier = 4, armor = 3, material = 1, playerSpells = 1, moveStat = 1, acroStat = 1 },
    },
    {
        key = 'spearmaster',
        label = 'Spear',
        patch = { style = 7, tier = 4, armor = 2, material = 1, playerSpells = 1, moveStat = 3, acroStat = 3 },
    },
    {
        key = 'brawler',
        label = 'Brawler',
        patch = { style = 11, tier = 4, armor = 1, material = 1, playerSpells = 2, moveStat = 3, acroStat = 3 },
    },
    {
        key = 'battlemage',
        label = 'Battlemage',
        patch = { style = 14, tier = 4, armor = 2, material = 8, playerSpells = 1, moveStat = 1, acroStat = 1 },
    },
    {
        key = 'acrobat',
        label = 'Acrobat 150',
        patch = { style = 9, tier = 4, armor = 2, material = 5, playerSpells = 1, moveStat = 5, acroStat = 5 },
    },
}

-- The menu: each row cycles through its values when clicked. `values` are
-- labels; the selection stores the index.
local function labels(list, field)
    local out = {}
    for i, item in ipairs(list) do out[i] = field and item[field] or tostring(item) end
    return out
end
local function withFirst(first, list)
    local out = { first }
    for _, item in ipairs(list) do out[#out + 1] = item end
    return out
end
local tierLabels = labels(data.tiers, 'label')
data.rows = {
    { section = 'Opponent' },
    { key = 'foeCategory', label = 'Enemy type', values = labels(data.enemyCategories, 'label') },
    { key = 'foeRandom', label = 'Randomize enemies', values = { 'Off', 'Random mix (each enemy)', 'Random squad (all same)' } },
    { key = 'foe', label = 'Who', dynamic = true, values = labels(data.opponents, 'label') },
    { key = 'foeTier', label = 'Level (NPC)', values = withFirst('Their own record', tierLabels) },
    { key = 'foeStyle', label = 'Style (NPC)', values = labels(data.styles, 'label') },
    { key = 'foeArmor', label = 'Armor (NPC)', values = labels(data.armors, 'label') },
    { key = 'foeMaterial', label = 'Weapon (NPC)', values = withFirst('By level', data.materials) },
    { key = 'count', label = 'How many', values = labels(data.counts) },
    { key = 'distance', label = 'Distance', values = labels(data.distances, 2) },
    { key = 'behaviour', label = 'Behaviour', values = { 'Fights', 'Training dummy (stands still)' } },
    { section = 'You' },
    { key = 'style', label = 'Style', values = labels(data.styles, 'label') },
    { key = 'tier', label = 'Level', values = tierLabels },
    { key = 'armor', label = 'Armor', values = labels(data.armors, 'label') },
    { key = 'material', label = 'Weapon', values = withFirst('By level', data.materials) },
    { key = 'playerSpells', label = 'Spells', values = { 'Full test spellbook', 'Style only', 'None' } },
    { key = 'moveStat', label = 'Speed / Athletics', values = { 'By level', 'Slow (40)', 'Fast (75)', 'Sprint (100)', 'Blazing (150)', 'Fantasy (200)' } },
    { key = 'acroStat', label = 'Acrobatics', values = { 'By level', 'Low (20)', 'Mid (55)', 'Master (100)', 'Superhuman (160)' } },
    { key = 'cantDie', label = "Can't die", values = { 'Health refills', 'God mode (no damage)', 'Off' } },
    { key = 'endless', label = 'Endless magicka and fatigue', values = { 'Off', 'On' } },
    { section = 'Settings' },
    { key = 'fullPhysical', label = 'Physical controller', values = { 'Full (legs drive)', 'Hybrid (Stage 4/7)' } },
    { key = 'magic', label = 'Magic rules', values = { 'On', 'Off' } },
    { key = 'spellPush', label = 'Spell push', values = { 'Normal (1200)', 'Light (480)', 'Massive (2400)' } },
    { key = 'reaction', label = 'Hit reaction size', values = { 'Launcher', 'Light (1)', 'Normal (1.6)',
        'Strong (2.2)' } },
    { key = 'speed', label = 'Game speed', values = { '100%', '50%', '25%' } },
}
data.moveStatValues = { nil, 40, 75, 100, 150, 200 }
data.acroStatValues = { nil, 20, 55, 100, 160 }
data.spellPushValues = { '1200,30000', '480,15000', '2400,45000' }
data.reactionValues = { nil, '1', '1.6', '2.2' }
data.speedValues = { 1, 0.5, 0.25 }

function data.defaults()
    return { stage = 1, foeCategory = 1, foeRandom = 1, foe = 1, foeTier = 4, foeStyle = 1, foeArmor = 3, foeMaterial = 1, count = 1, distance = 1,
        behaviour = 1, style = 1, tier = 3, armor = 3, material = 1, playerSpells = 1, moveStat = 1, acroStat = 1,
        cantDie = 1, endless = 1, fullPhysical = 1, magic = 1, spellPush = 1, reaction = 1, speed = 1 }
end

-- Limited In-Game Duel Arena (sparring mode launched from a normal Morrowind
-- playthrough via Options -> Scripts -> KINETIC -> Go to Duel Arena).
-- Keeps enemies at starter tiers & iron gear and avoids spoiling mid/late-game
-- gear, bosses, or progression while letting players test every KINETIC combat
-- mechanic against all 10 races AND starter Vvardenfell creatures!
data.duelOpponentIndices = { 1, 2, 3, 5, 6, 8, 9, 10, 11, 12, 13 } -- By level + all 10 playable races (script-free)
data.duelTierIndices = { 1, 2 } -- Novice (lvl 2), Apprentice (lvl 8)
data.duelStyleIndices = { 1, 4, 6, 7, 11, 12, 13 } -- Sword&shield, Claymore, Warhammer, Spear, Hand-to-hand, Archer, Destruction mage
data.duelArmorIndices = { 1, 2, 4 } -- None, Light (starter), Heavy (iron/steel)
data.duelCounts = { 1, 2 }
data.duelDistanceIndices = { 1, 2 } -- Close (250), Medium (500)

local duelHumanoids = {}
for i, idx in ipairs(data.duelOpponentIndices) do
    duelHumanoids[i] = data.opponents[idx]
end
data.duelEnemyCategories = {
    { key = 'humanoids', label = 'Sparring Humanoids (all 10 races)', list = duelHumanoids },
    { key = 'starter_creatures', label = 'Starter Creatures (beasts, undead, scamp)', list = data.creatures.starter, isCreature = true },
    { key = 'all', label = 'Random Mix (Humanoids + Creatures)', list = { { id = nil, label = 'Random NPC or starter creature', mixed = true } }, isMixed = true },
}

function data.rosterFor(sandboxMode, categoryIndex)
    local cats = sandboxMode and data.enemyCategories or data.duelEnemyCategories
    local cat = cats[categoryIndex or 1] or cats[1]
    return cat, cat.list
end

data.duelPracticeGear = {
    { key = 'own', label = 'My own gear (as-is)' },
    { key = 'sword_shield', label = 'Iron sword & shield (loaned)', styleIndex = 1 },
    { key = 'claymore', label = 'Iron claymore (loaned)', styleIndex = 4 },
    { key = 'warhammer', label = 'Iron warhammer (loaned)', styleIndex = 6 },
    { key = 'spear', label = 'Iron spear (loaned)', styleIndex = 7 },
    { key = 'fists', label = 'Hand to hand (unarmed)', styleIndex = 11 },
    { key = 'archer', label = 'Practice bow & arrows (loaned)', styleIndex = 12 },
    { key = 'mage', label = 'Novice spells (loaned)', styleIndex = 13 },
}

local function pickLabels(source, indices, field)
    local out = {}
    for i, idx in ipairs(indices) do
        local item = source[idx]
        out[i] = field and item[field] or tostring(item)
    end
    return out
end

data.duelRows = {
    { section = 'Sparring Opponent' },
    { key = 'foeCategory', label = 'Enemy type', values = labels(data.duelEnemyCategories, 'label') },
    { key = 'foeRandom', label = 'Randomize enemies', values = { 'Off', 'Random mix' } },
    { key = 'foe', label = 'Who', dynamic = true, values = labels(duelHumanoids, 'label') },
    { key = 'foeTier', label = 'Difficulty (NPC)', values = pickLabels(data.tiers, data.duelTierIndices, 'label') },
    { key = 'foeStyle', label = 'Style (NPC)', values = pickLabels(data.styles, data.duelStyleIndices, 'label') },
    { key = 'foeArmor', label = 'Armor (NPC)', values = { 'None', 'Light (starter)', 'Heavy (iron)' } },
    { key = 'count', label = 'How many', values = labels(data.duelCounts) },
    { key = 'distance', label = 'Distance', values = pickLabels(data.distances, data.duelDistanceIndices, 2) },
    { key = 'behaviour', label = 'Behaviour', values = { 'Fights', 'Training dummy (stands still)' } },
    { section = 'Your Practice Setup' },
    { key = 'practiceGear', label = 'Practice gear', values = labels(data.duelPracticeGear, 'label') },
    { key = 'sparringSafety', label = 'Sparring safety', values = { 'Health refills', 'Off (can die)' } },
}

function data.duelDefaults()
    return {
        foeCategory = 1, foeRandom = 1, foe = 1, foeTier = 1, foeStyle = 1, foeArmor = 2,
        count = 1, distance = 1, behaviour = 1,
        practiceGear = 1, sparringSafety = 1,
    }
end

-- Starter novice spells for Duel Arena magic practice: 1 basic bolt + 1 basic
-- touch spell (cheap Novice cost, never high-tier AoE/Paralyze/Levitate).
function data.novicePracticeSpells()
    local M = core.magic
    local bolt, touch = nil, nil
    for _, spell in pairs(M.spells.records) do
        local effects = spell.effects
        if spell.type == M.SPELL_TYPE.Spell and not spell.alwaysSucceedFlag and effects and #effects == 1
            and spell.cost and spell.cost > 0 and spell.cost <= 18 then
            local e = effects[1]
            local isDmg = e.id == 'firedamage' or e.id == 'frostdamage' or e.id == 'shockdamage'
            if isDmg and (e.area or 0) == 0 then
                if e.range == M.RANGE.Target then
                    if not bolt or spell.cost < bolt.cost or (spell.cost == bolt.cost and spell.id < bolt.id) then
                        bolt = spell
                    end
                elseif e.range == M.RANGE.Touch then
                    if not touch or spell.cost < touch.cost or (spell.cost == touch.cost and spell.id < touch.id) then
                        touch = spell
                    end
                end
            end
        end
    end
    local out = {}
    if touch then out[#out + 1] = touch.id end
    if bolt then out[#out + 1] = bolt.id end
    if #out == 0 then
        -- Fallback to lowest-tier Destruction spells if custom load order has no cheap plain ones.
        local fallback = data.spellsFor(data.tiers[1], false)
        for i = 1, math.min(2, #fallback) do out[#out + 1] = fallback[i] end
    end
    return out
end

-- The level of a side: the opponents' row has 'Their own record' first.
function data.foeTier(selection)
    return selection.foeTier > 1 and data.tiers[selection.foeTier - 1] or nil, selection.foeTier - 1
end

function data.material(choice, tierIndex)
    if choice and choice > 1 then return data.materials[choice - 1] end
    return data.tierMaterials[math.max(1, math.min(#data.tierMaterials, tierIndex or 3))]
end

local enchantElementEffects = {
    ['enchanted (fire)'] = 'firedamage',
    ['enchanted (frost)'] = 'frostdamage',
    ['enchanted (shock)'] = 'shockdamage',
}

function data.enchantElementFor(material)
    return enchantElementEffects[material]
end

-- Find a clean Cast-On-Strike elemental enchantment record in loaded content files.
function data.strikeEnchantmentId(effectId)
    local M = core.magic
    local best, bestCost
    for _, ench in pairs(M.enchantments.records) do
        if ench.type == M.ENCHANTMENT_TYPE.CastOnStrike and ench.effects and #ench.effects >= 1
            and ench.effects[1].id == effectId and (ench.cost or 0) > 0 then
            local cost = ench.cost or 0
            -- Prefer a moderate, repeatable on-strike enchantment (cost 8..35) with lots of charges.
            local score = math.abs(cost - 18)
            if not best or score < bestCost or (score == bestCost and ench.id < best) then
                best, bestCost = ench.id, score
            end
        end
    end
    return best
end

-- Find an existing enchanted weapon record matching style + elemental effect.
function data.enchantedWeaponRecordId(style, effectId)
    if not style or not style.type then return nil end
    local M = core.magic
    local best, bestScore
    for _, record in ipairs(types.Weapon.records) do
        if record.type == style.type and record.enchant and record.enchant ~= '' then
            local ench = M.enchantments.records[record.enchant]
            if ench and ench.type == M.ENCHANTMENT_TYPE.CastOnStrike and ench.effects and #ench.effects >= 1
                and ench.effects[1].id == effectId then
                local id = record.id:lower()
                local penalty = id:find('_uni') and 100000 or 0
                local score = penalty + math.abs((record.value or 0) - 800)
                if not best or score < bestScore or (score == bestScore and id < best) then
                    best, bestScore = record.id, score
                end
            end
        end
    end
    return best
end

-- A weapon record for a style in a material: '<material> <family>', then
-- steel, then iron, then the cheapest plain record of the style's type.
function data.weaponId(style, material)
    if not style.family then return nil end
    local effectId = data.enchantElementFor(material)
    if effectId then
        local existing = data.enchantedWeaponRecordId(style, effectId)
        if existing then return existing end
        -- Fallback to silver/steel base; global script can also forge a style-matched enchanted copy.
        material = 'silver'
    end
    local function exists(id)
        local ok, record = pcall(types.Weapon.record, id)
        return ok and record ~= nil
    end
    for _, m in ipairs({ material, 'steel', 'iron' }) do
        local id = m .. ' ' .. style.family
        if style.family == 'staff' and m == 'iron' then id = 'wooden staff' end
        if style.family == 'long bow' and m == 'iron' then id = 'long bow' end
        if exists(id) then return id end
    end
    local best, bestValue
    for _, record in ipairs(types.Weapon.records) do
        if record.type == style.type and (record.enchant == nil or record.enchant == '')
            and not record.id:find('_uni') and (not bestValue or record.value < bestValue) then
            best, bestValue = record.id, record.value
        end
    end
    return best
end

-- Ammunition for a bow: '<material> arrow', else the cheapest plain arrow.
function data.ammoId(material)
    for _, m in ipairs({ material, 'steel', 'iron' }) do
        local ok, record = pcall(types.Weapon.record, m .. ' arrow')
        if ok and record then return record.id end
    end
    local best, bestValue
    for _, record in ipairs(types.Weapon.records) do
        if record.type == T.Arrow and (record.enchant == nil or record.enchant == '')
            and (not bestValue or record.value < bestValue) then
            best, bestValue = record.id, record.value
        end
    end
    return best
end

-- One armor piece per slot whose id starts with the material, shield aside.
function data.armorSet(material)
    local A = types.Armor.TYPE
    local wanted = { [A.Helmet] = true, [A.Cuirass] = true, [A.LPauldron] = true, [A.RPauldron] = true,
        [A.Greaves] = true, [A.Boots] = true, [A.LGauntlet] = true, [A.RGauntlet] = true,
        [A.LBracer] = true, [A.RBracer] = true }
    local chosen = {}
    local prefix = material:lower()
    for _, record in ipairs(types.Armor.records) do
        local id = record.id:lower()
        if wanted[record.type] and id:sub(1, #prefix) == prefix and not id:find('_uni')
            and (record.enchant == nil or record.enchant == '') then
            if not chosen[record.type] or id < chosen[record.type] then chosen[record.type] = id end
        end
    end
    local list = {}
    for _, id in pairs(chosen) do list[#list + 1] = id end
    table.sort(list)
    return list
end

function data.shieldId(material)
    local prefix = material:lower()
    local best
    for _, record in ipairs(types.Armor.records) do
        local id = record.id:lower()
        if record.type == types.Armor.TYPE.Shield and id:sub(1, #prefix) == prefix and not id:find('_uni')
            and (record.enchant == nil or record.enchant == '') and (not best or id < best) then
            best = id
        end
    end
    return best
end

-- Destruction spells for a level, the strongest whose cost fits a third of
-- the level's magicka: a bolt of fire, frost and shock (one with no area
-- first, else the smallest area), a touch spell, and - for you only - an area
-- spell. Opponents get one only when they fight alone: the arena check (11-26) had two
-- battlemages kill each other with one. Spells that always succeed are the
-- game's traps (prox_mine_*), not spells to learn. The first is selected.
local damage = {
    firedamage = 'fire', frostdamage = 'frost', shockdamage = 'shock',
}
function data.spellsFor(tier, withArea)
    local budget = math.max(8, tier.magicka / 3)
    local bolts, touch, area = {}, nil, nil
    local M = core.magic
    local function better(a, b)
        -- a over b: stronger (dearer), then the smaller area, then by id.
        if not b then return true end
        local areaA, areaB = a.effects[1].area or 0, b.effects[1].area or 0
        if (areaA == 0) ~= (areaB == 0) then return areaA == 0 end
        if a.cost ~= b.cost then return a.cost > b.cost end
        return a.id < b.id
    end
    for _, spell in pairs(M.spells.records) do
        local effects = spell.effects
        if spell.type == M.SPELL_TYPE.Spell and not spell.alwaysSucceedFlag and effects and #effects >= 1
            and spell.cost and spell.cost > 0 and spell.cost <= budget then
            local first = effects[1]
            local element = damage[first.id]
            local same = element ~= nil
            for _, e in ipairs(effects) do
                if damage[e.id] == nil or e.range ~= first.range then same = false end
            end
            if same and first.range == M.RANGE.Target then
                -- Most of the game's affordable bolts burst in an area
                -- (firebloom, frostbloom): without area spells they go too.
                local plain = (first.area or 0) == 0
                if (withArea or plain) and better(spell, bolts[element]) then bolts[element] = spell end
                if (first.area or 0) > 0 and (not area or spell.cost > area.cost) then area = spell end
            elseif same and first.range == M.RANGE.Touch and (not touch or spell.cost > touch.cost) then
                touch = spell
            end
        end
    end
    local list, seen = {}, {}
    local function add(spell)
        if spell and not seen[spell.id] then
            seen[spell.id] = true
            list[#list + 1] = spell.id
        end
    end
    for _, element in ipairs({ 'fire', 'frost', 'shock' }) do add(bolts[element]) end
    add(touch)
    if withArea then add(area) end
    return list
end

-- Full player test spellbook: Destruction bolts/touch/AoE plus Paralyze,
-- Fatigue knockdown, Shield, Heal, Levitate, Slowfall, and Jump picked from
-- loaded game records so every spell id is valid in any Morrowind install.
function data.playerTestSpells(tier)
    local M = core.magic
    local list = data.spellsFor(tier, true)
    local seen = {}
    for _, id in ipairs(list) do seen[id] = true end
    local wanted = {
        { effect = 'paralyze', range = M.RANGE.Target, maxCost = 90 },
        { effect = 'damagefatigue', range = M.RANGE.Target, maxCost = 60 },
        { effect = 'shield', range = M.RANGE.Self, maxCost = 60 },
        { effect = 'restorehealth', range = M.RANGE.Self, maxCost = 50 },
        { effect = 'levitate', range = M.RANGE.Self, maxCost = 60 },
        { effect = 'slowfall', range = M.RANGE.Self, maxCost = 50 },
        { effect = 'jump', range = M.RANGE.Self, maxCost = 60 },
    }
    local picks = {}
    for _, spell in pairs(M.spells.records) do
        local effects = spell.effects
        if spell.type == M.SPELL_TYPE.Spell and not spell.alwaysSucceedFlag and effects and #effects == 1
            and spell.cost and spell.cost > 0 then
            local e = effects[1]
            for idx, w in ipairs(wanted) do
                if e.id == w.effect and e.range == w.range and spell.cost <= w.maxCost then
                    local cur = picks[idx]
                    if not cur or spell.cost > cur.cost or (spell.cost == cur.cost and spell.id < cur.id) then
                        picks[idx] = spell
                    end
                end
            end
        end
    end
    for idx = 1, #wanted do
        local sp = picks[idx]
        if sp and not seen[sp.id] then
            seen[sp.id] = true
            list[#list + 1] = sp.id
        end
    end
    return list
end

-- A level's skills for a playstyle and armor: the style's skill at the
-- level's weapon value; the rest of the weapons a step below; Block; the armor
-- class; the magic schools; Athletics.
function data.skillsFor(tier, style, armor)
    local skills = {}
    for _, name in ipairs({ 'longblade', 'shortblade', 'bluntweapon', 'axe', 'spear', 'handtohand', 'marksman' }) do
        skills[name] = math.max(10, tier.weapon - 25)
    end
    skills[style.skill] = tier.weapon
    if style.spells then skills.destruction = tier.magic end
    skills.destruction = math.max(skills.destruction or 0, math.max(10, tier.magic - 30))
    skills.alteration = math.max(10, tier.magic - 20)
    skills.restoration = math.max(10, tier.magic - 20)
    skills.block = tier.block
    for _, name in ipairs({ 'lightarmor', 'mediumarmor', 'heavyarmor', 'unarmored' }) do
        skills[name] = math.max(10, tier.armor - 30)
    end
    if armor and armor.skill then skills[armor.skill] = tier.armor else skills.unarmored = tier.armor end
    skills.athletics = tier.athletics
    return skills
end

-- Everything one side carries, as record ids: weapon, ammunition (with a
-- count), armor pieces, shield, spells.
function data.loadout(style, tierIndex, armor, materialChoice, withArea)
    local tier = data.tiers[tierIndex] or data.tiers[3]
    local material = data.material(materialChoice, tierIndex)
    local out = { equip = {}, spells = {} }
    out.weapon = data.weaponId(style, material)
    if style.ammo then out.ammo, out.ammoCount = data.ammoId(material), 80 end
    if armor and armor.materials then
        local armorMaterial = armor.materials[tierIndex] or armor.materials[3]
        for _, id in ipairs(data.armorSet(armorMaterial)) do out.equip[#out.equip + 1] = id end
        if style.shield then out.shield = data.shieldId(armorMaterial) end
    end
    if style.shield and not out.shield then out.shield = data.shieldId(material) or data.shieldId('iron') end
    if style.spells then out.spells = data.spellsFor(tier, withArea) end
    return out
end

return data
