-- KINETIC DUEL (NET-02): shared loadout, tier, spellbook, appearance and wire codec.
local core = require('openmw.core')
local types = require('openmw.types')

local data = {}

data.tiers = {
    { key = 'novice', label = 'Novice (Lv 2)', level = 2, health = 90, magicka = 100, fatigue = 240,
        attributes = { strength = 45, intelligence = 50, willpower = 45, agility = 45, speed = 50, endurance = 50,
            personality = 40, luck = 40 },
        weapon = 40, block = 35, armor = 35, magic = 40, athletics = 40 },
    { key = 'apprentice', label = 'Apprentice (Lv 8)', level = 8, health = 130, magicka = 140, fatigue = 280,
        attributes = { strength = 60, intelligence = 60, willpower = 55, agility = 55, speed = 55, endurance = 60,
            personality = 40, luck = 45 },
        weapon = 55, block = 45, armor = 45, magic = 55, athletics = 45 },
    { key = 'journeyman', label = 'Journeyman (Lv 18)', level = 18, health = 180, magicka = 180, fatigue = 320,
        attributes = { strength = 75, intelligence = 70, willpower = 65, agility = 70, speed = 60, endurance = 75,
            personality = 45, luck = 50 },
        weapon = 70, block = 60, armor = 60, magic = 70, athletics = 55 },
    { key = 'expert', label = 'Expert (Lv 30)', level = 30, health = 260, magicka = 240, fatigue = 380,
        attributes = { strength = 90, intelligence = 85, willpower = 80, agility = 85, speed = 70, endurance = 90,
            personality = 50, luck = 55 },
        weapon = 85, block = 75, armor = 75, magic = 85, athletics = 65 },
    { key = 'master', label = 'Master (Lv 50)', level = 50, health = 360, magicka = 320, fatigue = 440,
        attributes = { strength = 100, intelligence = 100, willpower = 100, agility = 100, speed = 75, endurance = 100,
            personality = 60, luck = 60 },
        weapon = 100, block = 100, armor = 100, magic = 100, athletics = 70 },
}

local T = types.Weapon.TYPE
data.styles = {
    { key = 'sword_shield', label = 'Sword & Shield', family = 'longsword', type = T.LongBladeOneHand,
        shield = true, skill = 'longblade', stance = 'weapon' },
    { key = 'axe_shield', label = 'Axe & Shield', family = 'war axe', type = T.AxeOneHand,
        shield = true, skill = 'axe', stance = 'weapon' },
    { key = 'mace_shield', label = 'Mace & Shield', family = 'mace', type = T.BluntOneHand,
        shield = true, skill = 'bluntweapon', stance = 'weapon' },
    { key = 'claymore', label = 'Claymore (2H)', family = 'claymore', type = T.LongBladeTwoHand,
        skill = 'longblade', stance = 'weapon' },
    { key = 'battleaxe', label = 'Battle Axe (2H)', family = 'battle axe', type = T.AxeTwoHand,
        skill = 'axe', stance = 'weapon' },
    { key = 'warhammer', label = 'Warhammer (2H)', family = 'warhammer', type = T.BluntTwoClose,
        skill = 'bluntweapon', stance = 'weapon' },
    { key = 'spear', label = 'Spear', family = 'spear', type = T.SpearTwoWide,
        skill = 'spear', stance = 'weapon' },
    { key = 'staff', label = 'Staff', family = 'staff', type = T.BluntTwoWide,
        skill = 'bluntweapon', stance = 'weapon' },
    { key = 'shortsword', label = 'Short Sword', family = 'shortsword', type = T.ShortBladeOneHand,
        skill = 'shortblade', stance = 'weapon' },
    { key = 'dagger', label = 'Dagger', family = 'dagger', type = T.ShortBladeOneHand,
        skill = 'shortblade', stance = 'weapon' },
    { key = 'fists', label = 'Hand to Hand', skill = 'handtohand', stance = 'weapon' },
    { key = 'archer', label = 'Archer (Bow)', family = 'long bow', type = T.MarksmanBow, ammo = T.Arrow,
        skill = 'marksman', stance = 'weapon' },
    { key = 'mage', label = 'Destruction Mage', spells = true, skill = 'destruction', stance = 'spell' },
    { key = 'battlemage', label = 'Battlemage (Sword + Spells)', family = 'longsword',
        type = T.LongBladeOneHand, spells = true, skill = 'longblade', stance = 'weapon' },
}

data.armors = {
    { key = 'none', label = 'None (Unarmored)' },
    { key = 'light', label = 'Light', skill = 'lightarmor',
        materials = { 'netch_leather', 'chitin', 'chitin', 'glass', 'glass' } },
    { key = 'medium', label = 'Medium', skill = 'mediumarmor',
        materials = { 'bonemold', 'bonemold', 'bonemold', 'orcish', 'orcish' } },
    { key = 'heavy', label = 'Heavy', skill = 'heavyarmor',
        materials = { 'iron', 'steel', 'steel', 'ebony', 'daedric' } },
}

data.materials = { 'iron', 'steel', 'glass', 'ebony', 'daedric' }
data.tierMaterials = { 'iron', 'steel', 'steel', 'ebony', 'daedric' }
data.materialLabels = { 'By Tier', 'Iron', 'Steel', 'Glass', 'Ebony', 'Daedric' }

-- Playable NPC templates for syncing distinct opponent looks cleanly across games.
data.appearances = {
    { id = '', label = 'Default Fighter' },
    { id = 'rostlogi', label = 'Nord Warrior' },
    { id = 'hlaalu guard', label = 'Dark Elf Guard' },
    { id = 'imperial guard', label = 'Imperial Soldier' },
    { id = 'redoran guard male', label = 'Redoran Knight' },
    { id = 'a shady smuggler', label = 'Rogue Smuggler' },
    { id = 'ordinator wander', label = 'Ordinator' },
}

function data.material(choice, tierIndex)
    if choice and choice > 1 then return data.materials[choice - 1] or 'steel' end
    return data.tierMaterials[math.max(1, math.min(#data.tierMaterials, tierIndex or 3))]
end

function data.weaponId(style, material)
    if not style or not style.family then return nil end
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

function data.armorSet(material)
    local A = types.Armor.TYPE
    local wanted = { [A.Helmet] = true, [A.Cuirass] = true, [A.LPauldron] = true, [A.RPauldron] = true,
        [A.Greaves] = true, [A.Boots] = true, [A.LGauntlet] = true, [A.RGauntlet] = true }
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

local damageEffects = { firedamage = 'fire', frostdamage = 'frost', shockdamage = 'shock' }
function data.spellsFor(tier, magicAllowed)
    if magicAllowed == false then return {} end
    local budget = math.max(8, (tier.magicka or 160) / 3)
    local bolts, touch = {}, nil
    local M = core.magic
    local function better(a, b)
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
            local element = damageEffects[first.id]
            local same = element ~= nil
            for _, e in ipairs(effects) do
                if damageEffects[e.id] == nil or e.range ~= first.range then same = false end
            end
            if same and first.range == M.RANGE.Target then
                if better(spell, bolts[element]) then bolts[element] = spell end
            elseif same and first.range == M.RANGE.Touch and (not touch or spell.cost > touch.cost) then
                touch = spell
            end
        end
    end
    local list, seen = {}, {}
    local function add(sp)
        if sp and not seen[sp.id] then
            seen[sp.id] = true
            list[#list + 1] = sp.id
        end
    end
    for _, el in ipairs({ 'fire', 'frost', 'shock' }) do add(bolts[el]) end
    add(touch)
    -- Add utility duel spells (shield, heal, paralyze)
    local utilWanted = {
        { effect = 'shield', range = M.RANGE.Self, maxCost = 50 },
        { effect = 'restorehealth', range = M.RANGE.Self, maxCost = 45 },
        { effect = 'paralyze', range = M.RANGE.Target, maxCost = 70 },
    }
    for _, w in ipairs(utilWanted) do
        local pick
        for _, spell in pairs(M.spells.records) do
            local eff = spell.effects
            if spell.type == M.SPELL_TYPE.Spell and not spell.alwaysSucceedFlag and eff and #eff == 1
                and spell.cost and spell.cost > 0 and spell.cost <= w.maxCost then
                if eff[1].id == w.effect and eff[1].range == w.range then
                    if not pick or spell.cost > pick.cost then pick = spell end
                end
            end
        end
        add(pick)
    end
    return list
end

function data.skillsFor(tier, style, armor)
    local skills = {}
    for _, name in ipairs({ 'longblade', 'shortblade', 'bluntweapon', 'axe', 'spear', 'handtohand', 'marksman' }) do
        skills[name] = math.max(15, tier.weapon - 20)
    end
    if style and style.skill then skills[style.skill] = tier.weapon end
    if style and style.spells then skills.destruction = tier.magic end
    skills.destruction = math.max(skills.destruction or 0, math.max(15, tier.magic - 25))
    skills.alteration = math.max(15, tier.magic - 20)
    skills.restoration = math.max(15, tier.magic - 20)
    skills.illusion = math.max(15, tier.magic - 20)
    skills.block = tier.block
    for _, name in ipairs({ 'lightarmor', 'mediumarmor', 'heavyarmor', 'unarmored' }) do
        skills[name] = math.max(15, tier.armor - 25)
    end
    if armor and armor.skill then skills[armor.skill] = tier.armor else skills.unarmored = tier.armor end
    skills.athletics = tier.athletics
    return skills
end

function data.loadout(styleIdx, tierIdx, armorIdx, materialChoice, magicAllowed)
    local style = data.styles[styleIdx] or data.styles[1]
    local tier = data.tiers[tierIdx] or data.tiers[3]
    local armor = data.armors[armorIdx] or data.armors[3]
    local material = data.material(materialChoice, tierIdx)
    local out = {
        styleIdx = styleIdx,
        tierIdx = tierIdx,
        armorIdx = armorIdx,
        materialChoice = materialChoice,
        style = style,
        tier = tier,
        armor = armor,
        equip = {},
        spells = {},
        stance = style.stance or 'weapon',
    }
    out.weapon = data.weaponId(style, material)
    if style.ammo then out.ammo, out.ammoCount = data.ammoId(material), 80 end
    if armor and armor.materials then
        local armorMat = armor.materials[tierIdx] or armor.materials[3]
        for _, id in ipairs(data.armorSet(armorMat)) do out.equip[#out.equip + 1] = id end
        if style.shield then out.shield = data.shieldId(armorMat) end
    end
    if style.shield and not out.shield then out.shield = data.shieldId(material) or data.shieldId('iron') end
    if style.spells and magicAllowed ~= false then
        out.spells = data.spellsFor(tier, true)
    end
    return out
end

function data.parseInitialLoadout(str)
    local s, a, m = tostring(str or ''):match('^(%d+),(%d+),(%d+)$')
    return {
        style = math.max(1, math.min(#data.styles, tonumber(s) or 1)),
        armor = math.max(1, math.min(#data.armors, tonumber(a) or 3)),
        material = math.max(1, math.min(#data.materialLabels, tonumber(m) or 1)),
        appearance = 1,
    }
end

-- Everything below reads text written by the other player's game, which may be
-- another build or a hostile one: numbers are bounded, names and ids checked.

-- Bumped whenever the text messages change: both games must match.
data.WIRE_VERSION = 3

function data.number(text, low, high, default)
    local value = tonumber(text)
    -- NaN fails every comparison.
    if not value or not (value >= low and value <= high) then return default end
    return value
end

function data.integer(text, low, high, default)
    return math.floor(data.number(text, low, high, default))
end

-- A name for the HUD: plain letters (also accented ones), 24 characters, no
-- line breaks and no '#' (MyGUI reads it as a colour code).
function data.cleanName(text)
    local out, count = {}, 0
    local i, size = 1, #tostring(text or '')
    text = tostring(text or '')
    while i <= size and count < 24 do
        local byte = text:byte(i)
        local following = text:byte(i + 1)
        if byte >= 0x20 and byte <= 0x7e then
            if byte ~= 0x23 and byte ~= 0x7c then
                out[#out + 1] = string.char(byte)
                count = count + 1
            end
            i = i + 1
        elseif byte == 0xc3 and following and following >= 0x80 and following <= 0xbf then
            out[#out + 1] = text:sub(i, i + 1)
            count = count + 1
            i = i + 2
        else
            i = i + 1
        end
    end
    local name = table.concat(out):match('^%s*(.-)%s*$')
    return name ~= '' and name or 'Opponent'
end

-- An NPC of a race this game does not have breaks every frame it is drawn in.
local function knownRace(id)
    if not id or id == '' or #id > 64 then return '' end
    local ok, record = pcall(types.NPC.races.record, id)
    return ok and record and record.id or ''
end

-- A plain record id (a body part); no "FormId:" or "Index:" forms.
local function plainId(id)
    if not id or #id > 64 or id:find('[^%w_ %-%.\']') then return '' end
    return id
end

-- Compact wire encoding for loadout + appearance sync:
-- "loadout|style|armor|material|appearance|race|isMale|head|hair"
function data.encodeLoadout(sel, record)
    local race = (record and record.race) or ''
    local male = (record and record.isMale) and '1' or '0'
    local head = (record and record.head) or ''
    local hair = (record and record.hair) or ''
    return string.format('loadout|%d|%d|%d|%d|%s|%s|%s|%s',
        sel.style or 1, sel.armor or 3, sel.material or 1, sel.appearance or 1,
        race, male, head, hair)
end

function data.decodeLoadout(parts)
    return {
        style = data.integer(parts[2], 1, #data.styles, 1),
        armor = data.integer(parts[3], 1, #data.armors, 3),
        material = data.integer(parts[4], 1, #data.materialLabels, 1),
        appearance = data.integer(parts[5], 1, #data.appearances, 1),
        race = knownRace(parts[6]),
        isMale = parts[7] ~= '0',
        head = plainId(parts[8]),
        hair = plainId(parts[9]),
    }
end

return data
