-- KINETIC Arena, player half: custom dark-obsidian & antique-brass command
-- interface (F8), stage switcher, matchup presets, player loadout & stats,
-- live physics rules, and combat status HUD.
-- In KINETIC-Arena-Proper.cmd (properMode), opens directly into the Kinetic
-- Arena menu on launch without intros or the Morrowind main menu.
-- In normal Morrowind playthroughs (Options -> Scripts -> KINETIC -> Go to
-- Duel Arena), opens the progression-safe Sparring Duel Arena with full
-- stat/XP/spell/equipment snapshot & restore on exit.
local ambient = require('openmw.ambient')
local async = require('openmw.async')
local core = require('openmw.core')
local debug = require('openmw.debug')
local input = require('openmw.input')
local I = require('openmw.interfaces')
local kinetic = require('openmw.kinetic')
local self = require('openmw.self')
local storage = require('openmw.storage')
local types = require('openmw.types')
local ui = require('openmw.ui')
local util = require('openmw.util')
local data = require('kinetic_arena_data')

local saved = storage.playerSection('KineticArena')
local selection = data.defaults()
local duelSelection = data.duelDefaults()

local function loadSavedTable(storageKey, target)
    local ok, previous = pcall(function() return saved:get(storageKey) end)
    if ok and type(previous) == 'table' then
        for key, value in pairs(previous) do
            if target[key] ~= nil and type(value) == 'number' then target[key] = value end
        end
    end
end
loadSavedTable('selection', selection)
loadSavedTable('duelSelection', duelSelection)

local sandboxMode = core.contentFiles.has('kinetic_arena_sandbox.omwscripts')
local properMode = core.contentFiles.has('kinetic_arena_proper.omwscripts')

local function activeSelection()
    return sandboxMode and selection or duelSelection
end

local function remember()
    local src = activeSelection()
    local keyName = sandboxMode and 'selection' or 'duelSelection'
    local copy = {}
    for key, value in pairs(src) do copy[key] = value end
    pcall(function() saved:set(keyName, copy) end)
end

local panel, hud
local hudLine1, hudLine2, hudBadgeText, hudBadgeFill
local ownsMode = false
local arenaActive = false
local inArenaCell = false
local currentStage = selection.stage or 1
local activeTab = 1 -- 1 = Arena & Presets, 2 = Opponents, 3 = Your Loadout, 4 = Physics & Controls
local activePresetKey = nil
local activeBuildKey = nil
local loadoutDirty = false
local menuGeneration = 0
local pendingOpenMenu = 0
local waitForInitialEquip = false
local status = { alive = 0, total = 0 }
local message = 'F8: open Kinetic Arena menu'
local pendingEquip, equipTries = nil, 0
local addedSpells = {}
local entrySnapshot = nil
local refillAt = 0

-- Visual Theme & Textures -----------------------------------------------------

local whiteTexture = ui.texture { path = 'white' }
local sigilTexture = nil
do
    local ok, tex = pcall(ui.texture, { path = 'textures/kinetic_brass_sigil_sun.png' })
    if ok and tex then sigilTexture = tex end
end

local C = {
    scrim         = util.color.rgb(0.02, 0.022, 0.03),
    bg            = util.color.rgb(0.055, 0.060, 0.078),
    bgHeader      = util.color.rgb(0.075, 0.080, 0.102),
    bgDock        = util.color.rgb(0.068, 0.072, 0.092),
    card          = util.color.rgb(0.090, 0.096, 0.122),
    cardHover     = util.color.rgb(0.135, 0.142, 0.178),
    cardPress     = util.color.rgb(0.070, 0.075, 0.096),
    cardActive    = util.color.rgb(0.165, 0.132, 0.082),
    cardActiveHov = util.color.rgb(0.205, 0.162, 0.098),
    cardDim       = util.color.rgb(0.070, 0.074, 0.092),
    stepBtn       = util.color.rgb(0.125, 0.132, 0.165),
    stepBtnHover  = util.color.rgb(0.220, 0.180, 0.105),
    stepBtnPress  = util.color.rgb(0.095, 0.080, 0.055),
    border        = util.color.rgb(0.30, 0.25, 0.18),
    borderSubtle  = util.color.rgb(0.18, 0.19, 0.24),
    borderGold    = util.color.rgb(0.86, 0.67, 0.30),
    borderBright  = util.color.rgb(0.98, 0.80, 0.40),
    gold          = util.color.rgb(0.96, 0.79, 0.40),
    goldSoft      = util.color.rgb(0.82, 0.67, 0.36),
    ivory         = util.color.rgb(0.94, 0.92, 0.87),
    silver        = util.color.rgb(0.68, 0.70, 0.75),
    muted         = util.color.rgb(0.47, 0.49, 0.55),
    shadow        = util.color.rgba(0.0, 0.0, 0.0, 0.88),
    -- Primary Crimson Fight CTA
    crimson       = util.color.rgb(0.56, 0.13, 0.10),
    crimsonHover  = util.color.rgb(0.70, 0.17, 0.13),
    crimsonPress  = util.color.rgb(0.42, 0.09, 0.07),
    crimsonBorder = util.color.rgb(0.94, 0.70, 0.32),
    -- Secondary Amber / Bronze CTA
    amber         = util.color.rgb(0.29, 0.19, 0.08),
    amberHover    = util.color.rgb(0.39, 0.26, 0.11),
    amberPress    = util.color.rgb(0.21, 0.14, 0.06),
    -- Emerald / Heal tint
    emerald       = util.color.rgb(0.10, 0.24, 0.18),
    emeraldHover  = util.color.rgb(0.14, 0.32, 0.24),
    emeraldPress  = util.color.rgb(0.07, 0.18, 0.13),
    emeraldBorder = util.color.rgb(0.32, 0.68, 0.48),
    emeraldText   = util.color.rgb(0.62, 0.94, 0.74),
    -- Subtle Quit / Danger
    danger        = util.color.rgb(0.24, 0.08, 0.08),
    dangerHover   = util.color.rgb(0.36, 0.11, 0.11),
    dangerPress   = util.color.rgb(0.17, 0.06, 0.06),
    dangerBorder  = util.color.rgb(0.68, 0.26, 0.22),
    dangerText    = util.color.rgb(0.96, 0.62, 0.56),
}

local frameBorderV = util.vector2(2, 2)
local obsidianFrameTemplate = {
    type = ui.TYPE.Container,
    content = ui.content {
        {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = C.borderGold,
                relativeSize = util.vector2(1, 1),
                size = frameBorderV * 2,
            },
        },
        {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = C.bg,
                alpha = 0.95,
                position = frameBorderV,
                relativeSize = util.vector2(1, 1),
            },
        },
        {
            external = { slot = true },
            props = {
                position = frameBorderV,
                relativeSize = util.vector2(1, 1),
            },
        },
    },
}

local function playClick()
    pcall(ambient.playSound, 'menu click')
end

-- Settings (sandbox mode only) ------------------------------------------------

local magicSwitches = { 'OPENMW_RAGDOLL_SPELL_HAND', 'OPENMW_RAGDOLL_SPELL_SPOIL', 'OPENMW_RAGDOLL_SPELL_DOWN',
    'OPENMW_RAGDOLL_SPELL_TOUCH', 'OPENMW_RAGDOLL_SPELL_SHIELD' }
local magicOn = { OPENMW_RAGDOLL_SPELL_HAND = '1', OPENMW_RAGDOLL_SPELL_SPOIL = '2',
    OPENMW_RAGDOLL_SPELL_DOWN = '1', OPENMW_RAGDOLL_SPELL_TOUCH = '36', OPENMW_RAGDOLL_SPELL_SHIELD = '1' }

local function setOverride(env, value)
    local ok, result = pcall(kinetic.setOverride, env, value)
    if not ok or result == false then print('KINETIC_ARENA could not set ' .. env .. ': ' .. tostring(result)) end
end

local function applySettings()
    if not sandboxMode then return end
    setOverride('OPENMW_RAGDOLL_FULL_PHYSICAL', selection.fullPhysical == 1 and '1' or '0')
    local on = selection.magic == 1
    setOverride('OPENMW_RAGDOLL_SPELL_BLOW', on and data.spellPushValues[selection.spellPush] or '0')
    for _, env in ipairs(magicSwitches) do setOverride(env, on and magicOn[env] or '0') end
    setOverride('OPENMW_RAGDOLL_REACTION_V2_VIS', data.reactionValues[selection.reaction])
    core.sendGlobalEvent('KineticArenaSpeed', data.speedValues[selection.speed] or 1)
    local wantGod = selection.cantDie == 2
    if debug.isGodMode() ~= wantGod then debug.toggleGodMode() end
    local moveVal = data.moveStatValues and data.moveStatValues[selection.moveStat]
    if moveVal then
        types.Actor.stats.attributes.speed(self).base = moveVal
        types.NPC.stats.skills.athletics(self).base = moveVal
    end
    local acroVal = data.acroStatValues and data.acroStatValues[selection.acroStat]
    if acroVal then
        types.NPC.stats.skills.acrobatics(self).base = acroVal
    end
end

-- Snapshot & restore for Duel Arena sparring mode -----------------------------

local function captureSnapshot()
    local snap = {
        attributes = {},
        skills = {},
        dynamic = {},
        equipment = {},
        level = {},
    }
    pcall(function()
        local lvl = types.Actor.stats.level(self)
        snap.level.current = lvl.current
        snap.level.progress = lvl.progress
        snap.level.attrIncreases = {}
        for name, _ in pairs(types.Actor.stats.attributes) do
            local ok, v = pcall(function() return lvl.skillIncreasesForAttribute[name] end)
            if ok and v ~= nil then snap.level.attrIncreases[name] = v end
        end
        snap.level.specIncreases = {}
        for _, spec in ipairs({ 'combat', 'magic', 'stealth' }) do
            local ok, v = pcall(function() return lvl.skillIncreasesForSpecialization[spec] end)
            if ok and v ~= nil then snap.level.specIncreases[spec] = v end
        end
    end)
    for name, getter in pairs(types.Actor.stats.attributes) do
        pcall(function() snap.attributes[name] = getter(self).base end)
    end
    for name, getter in pairs(types.NPC.stats.skills) do
        pcall(function()
            local st = getter(self)
            snap.skills[name] = { base = st.base, progress = st.progress }
        end)
    end
    for _, key in ipairs({ 'health', 'magicka', 'fatigue' }) do
        pcall(function()
            local st = types.Actor.stats.dynamic[key](self)
            snap.dynamic[key] = { base = st.base, current = st.current }
        end)
    end
    pcall(function()
        local sel = types.Actor.getSelectedSpell(self)
        snap.selectedSpell = sel and sel.id or nil
    end)
    pcall(function()
        for slot, item in pairs(types.Actor.getEquipment(self)) do
            if item then snap.equipment[slot] = item.recordId end
        end
    end)
    return snap
end

local function clearAddedSpells(keepList)
    local keep = {}
    for _, id in ipairs(keepList or {}) do keep[id] = true end
    local spells = types.Actor.spells(self)
    local retained = {}
    for _, id in ipairs(addedSpells) do
        if keep[id] then
            retained[#retained + 1] = id
        else
            pcall(function() spells:remove(id) end)
        end
    end
    addedSpells = retained
end

local function restoreStatsFromSnapshot(keepVitals)
    if not entrySnapshot then return end
    for name, value in pairs(entrySnapshot.attributes or {}) do
        pcall(function() types.Actor.stats.attributes[name](self).base = value end)
    end
    for name, savedSkill in pairs(entrySnapshot.skills or {}) do
        pcall(function()
            local st = types.NPC.stats.skills[name](self)
            st.base = savedSkill.base
            st.progress = savedSkill.progress
        end)
    end
    pcall(function()
        local lvl = types.Actor.stats.level(self)
        if entrySnapshot.level.current ~= nil then lvl.current = entrySnapshot.level.current end
        if entrySnapshot.level.progress ~= nil then lvl.progress = entrySnapshot.level.progress end
        for name, v in pairs(entrySnapshot.level.attrIncreases or {}) do
            pcall(function() lvl.skillIncreasesForAttribute[name] = v end)
        end
        for spec, v in pairs(entrySnapshot.level.specIncreases or {}) do
            pcall(function() lvl.skillIncreasesForSpecialization[spec] = v end)
        end
    end)
    for _, key in ipairs({ 'health', 'magicka', 'fatigue' }) do
        local savedDyn = entrySnapshot.dynamic and entrySnapshot.dynamic[key]
        if savedDyn then
            pcall(function()
                local st = types.Actor.stats.dynamic[key](self)
                st.base = savedDyn.base
                if not keepVitals then
                    st.current = savedDyn.current
                elseif st.current > st.base then
                    st.current = st.base
                end
            end)
        end
    end
end

local function restoreEquipmentFromSnapshot()
    if not entrySnapshot or not entrySnapshot.equipment then return end
    local inventory = types.Actor.inventory(self)
    local slots = {}
    for slot, recordId in pairs(entrySnapshot.equipment) do
        local item = inventory:find(recordId)
        if item then slots[slot] = item end
    end
    pcall(function() types.Actor.setEquipment(self, slots) end)
end

local function restoreAllFromSnapshot()
    clearAddedSpells()
    if entrySnapshot then
        restoreStatsFromSnapshot(false)
        restoreEquipmentFromSnapshot()
        if entrySnapshot.selectedSpell then
            pcall(types.Actor.setSelectedSpell, self, entrySnapshot.selectedSpell)
        else
            pcall(types.Actor.setSelectedSpell, self, nil)
        end
        entrySnapshot = nil
    end
end

-- Your own level, stats and gear (sandbox mode) -------------------------------

local function applyTier(e)
    local tier = data.tiers[e.tier] or data.tiers[3]
    local style, armor
    for _, s in ipairs(data.styles) do if s.key == e.style then style = s end end
    for _, a in ipairs(data.armors) do if a.key == e.armor then armor = a end end
    style = style or data.styles[1]
    pcall(function() types.Actor.stats.level(self).current = tier.level end)
    for name, value in pairs(tier.attributes) do types.Actor.stats.attributes[name](self).base = value end
    local skills = types.NPC.stats.skills
    for name, value in pairs(data.skillsFor(tier, style, armor)) do
        if skills[name] then skills[name](self).base = value end
    end
    if e.spells and #e.spells > 0 then
        for _, school in ipairs({ 'destruction', 'alteration', 'illusion', 'restoration', 'mysticism' }) do
            if skills[school] then skills[school](self).base = math.max(skills[school](self).base, tier.magic) end
        end
    end
    local moveVal = data.moveStatValues and data.moveStatValues[selection.moveStat]
    if moveVal then
        types.Actor.stats.attributes.speed(self).base = moveVal
        skills.athletics(self).base = moveVal
    end
    local acroVal = data.acroStatValues and data.acroStatValues[selection.acroStat]
    if acroVal then
        skills.acrobatics(self).base = acroVal
    end
    local a = tier.attributes
    local function fill(stat, value)
        stat.base = value
        stat.current = value
    end
    fill(types.Actor.stats.dynamic.health(self), tier.health)
    fill(types.Actor.stats.dynamic.fatigue(self), a.strength + a.willpower + a.agility + a.endurance)
    fill(types.Actor.stats.dynamic.magicka(self), (e.spells and #e.spells > 0) and math.max(tier.magicka, 280) or tier.magicka)
    clearAddedSpells(e.spells)
    local spells = types.Actor.spells(self)
    local addedFirst = false
    for idx, id in ipairs(e.spells or {}) do
        local alreadyHas = spells[id] ~= nil
        if not alreadyHas then
            local ok = pcall(function() spells:add(id) end)
            if ok then
                addedSpells[#addedSpells + 1] = id
                if idx == 1 then addedFirst = true end
            end
        elseif idx == 1 then
            addedFirst = true
        end
    end
    if e.spells and e.spells[1] and addedFirst then
        pcall(types.Actor.setSelectedSpell, self, e.spells[1])
    end
end

local function equipNow(e)
    local inventory = types.Actor.inventory(self)
    local S = types.Actor.EQUIPMENT_SLOT
    local slots = {}
    if e.practiceOnly then
        for slot, item in pairs(types.Actor.getEquipment(self)) do
            if slot ~= S.CarriedRight and slot ~= S.CarriedLeft and slot ~= S.Ammunition then
                slots[slot] = item
            end
        end
    else
        for slot, item in pairs(types.Actor.getEquipment(self)) do
            if types.Clothing.objectIsInstance(item) then slots[slot] = item end
        end
    end
    if e.weapon then slots[S.CarriedRight] = inventory:find(e.weapon) end
    if e.ammo then slots[S.Ammunition] = inventory:find(e.ammo) end
    if e.shield then slots[S.CarriedLeft] = inventory:find(e.shield) end
    if not e.practiceOnly then
        local A = types.Armor.TYPE
        local slotOf = { [A.Helmet] = S.Helmet, [A.Cuirass] = S.Cuirass, [A.LPauldron] = S.LeftPauldron,
            [A.RPauldron] = S.RightPauldron, [A.Greaves] = S.Greaves, [A.Boots] = S.Boots,
            [A.LGauntlet] = S.LeftGauntlet, [A.RGauntlet] = S.RightGauntlet, [A.LBracer] = S.LeftGauntlet,
            [A.RBracer] = S.RightGauntlet }
        for _, id in ipairs(e.equip or {}) do
            local item = inventory:find(id)
            if item then
                local slot = slotOf[types.Armor.record(item).type]
                if slot then slots[slot] = item end
            end
        end
    end
    types.Actor.setEquipment(self, slots)
    local held = types.Actor.getEquipment(self, S.CarriedRight)
    return (not e.weapon and not held) or (held ~= nil and held.recordId == e.weapon)
end

local function readyStance(e)
    if e.spells and e.spells[1] and types.Actor.spells(self)[e.spells[1]] ~= nil then
        local cur = types.Actor.getSelectedSpell(self)
        if not cur then pcall(types.Actor.setSelectedSpell, self, e.spells[1]) end
    end
    local stance = e.style == 'mage' and types.Actor.STANCE.Spell or types.Actor.STANCE.Weapon
    if types.Actor.getStance(self) == stance then return true end
    if e.style == 'mage' and e.spells and e.spells[1] and types.Actor.spells(self)[e.spells[1]] ~= nil then
        pcall(types.Actor.setSelectedSpell, self, e.spells[1])
    end
    types.Actor.setStance(self, stance)
    return false
end

-- Data Helpers ----------------------------------------------------------------

local closeMenu, openMenu

local function rebuildMenu()
    closeMenu(true)
    openMenu(true)
end

local function findRow(key)
    local rows = sandboxMode and data.rows or data.duelRows
    for _, r in ipairs(rows) do
        if r.key == key then return r end
    end
    return nil
end

local function rowValues(row)
    if row.dynamic and row.key == 'foe' then
        local sel = activeSelection()
        local _, roster = data.rosterFor(sandboxMode, sel.foeCategory)
        local vals = {}
        for i, item in ipairs(roster) do vals[i] = item.label end
        return vals
    end
    return row.values
end

local function currentValue(row)
    local sel = activeSelection()
    local vals = rowValues(row)
    local idx = sel[row.key] or 1
    if idx < 1 or idx > #vals then idx = 1; sel[row.key] = 1 end
    return vals[idx] or '?', idx, #vals
end

local settingKeys = {
    fullPhysical = true, magic = true, spellPush = true, reaction = true,
    speed = true, cantDie = true, moveStat = true, acroStat = true,
}
local loadoutKeys = {
    style = true, tier = true, armor = true, material = true,
    playerSpells = true, moveStat = true, acroStat = true,
}
local opponentKeys = {
    foeCategory = true, foeRandom = true, foe = true, foeTier = true,
    foeStyle = true, foeArmor = true, foeMaterial = true, count = true,
    distance = true, behaviour = true,
}

local function stepRow(row, delta)
    local sel = activeSelection()
    local vals = rowValues(row)
    local n = #vals
    if n < 1 then return end
    local cur = sel[row.key] or 1
    sel[row.key] = ((cur - 1 + delta) % n) + 1
    if row.key == 'foeCategory' then
        sel.foe = 1
    end
    if sandboxMode and loadoutKeys[row.key] then
        loadoutDirty = true
        activeBuildKey = nil
    end
    if opponentKeys[row.key] then
        activePresetKey = nil
    end
    remember()
    if sandboxMode and settingKeys[row.key] then applySettings() end
    rebuildMenu()
end

local function stageInfo()
    return data.stages[currentStage] or data.stages[1]
end

local function opponentSummary()
    local sel = activeSelection()
    local cnt = sandboxMode and (data.counts[sel.count] or 1) or (data.duelCounts[sel.count] or 1)
    local cat, roster = data.rosterFor(sandboxMode, sel.foeCategory)
    local countTag = tostring(cnt) .. 'x '
    local beh = (sel.behaviour == 2) and ' [Dummy]' or ''
    if sel.foeRandom == 2 or cat.isMixed then
        return countTag .. 'Random Mix (' .. cat.label .. ')' .. beh
    end
    if cat.isCreature then
        local pick = roster[sel.foe] or roster[1]
        return countTag .. (pick and pick.label or 'Creature') .. beh
    end
    local who = roster[sel.foe] or roster[1]
    local styleLabel = sandboxMode
        and ((data.styles[sel.foeStyle] or data.styles[1]).label)
        or ((data.styles[data.duelStyleIndices[sel.foeStyle] or 1] or data.styles[1]).label)
    local tierLabel
    if sandboxMode then
        local t = data.foeTier(sel)
        tierLabel = t and t.key:gsub('^%l', string.upper) or 'Own'
    else
        local t = data.tiers[data.duelTierIndices[sel.foeTier] or 1]
        tierLabel = t and t.key:gsub('^%l', string.upper) or 'Novice'
    end
    local whoName = (who and who.id) and who.label or ('By-level ' .. tierLabel)
    return countTag .. whoName .. '  |  ' .. styleLabel .. beh
end

local function playerSummary()
    if not sandboxMode then
        local gear = data.duelPracticeGear[duelSelection.practiceGear] or data.duelPracticeGear[1]
        return gear.label
    end
    local style = (data.styles[selection.style] or data.styles[1]).label
    local tier = (data.tiers[selection.tier] or data.tiers[3]).label
    local armor = (data.armors[selection.armor] or data.armors[1]).label
    local moveVal = data.moveStatValues[selection.moveStat]
    local acroVal = data.acroStatValues[selection.acroStat]
    local extras = ''
    if moveVal then extras = extras .. '  |  Spd ' .. tostring(moveVal) end
    if acroVal then extras = extras .. '  |  Acro ' .. tostring(acroVal) end
    return style .. '  |  ' .. tier .. '  |  ' .. armor .. ' armor' .. extras
end

-- Core Actions ----------------------------------------------------------------

local function launchFight(forceRandomMix)
    local sel = activeSelection()
    arenaActive = true
    if sandboxMode and loadoutDirty then
        loadoutDirty = false
        core.sendGlobalEvent('KineticArenaArm', sel)
    end
    if forceRandomMix then
        local copy = {}
        for key, value in pairs(sel) do copy[key] = value end
        copy.foeRandom = 2
        core.sendGlobalEvent('KineticArenaFight', copy)
        message = sandboxMode and 'Random Chaos wave incoming!' or 'Random sparring partner incoming!'
    else
        core.sendGlobalEvent('KineticArenaFight', sel)
        if sandboxMode then
            message = sel.foeRandom == 2 and 'Random mix incoming!'
                or (sel.foeRandom == 3 and 'Random squad incoming!' or 'Opponents entering the arena!')
        else
            message = sel.foeRandom == 2 and 'Random sparring partner incoming!' or 'Sparring opponent incoming!'
        end
    end
    closeMenu()
end

local function equipLoadoutAction(closeAfter)
    local sel = activeSelection()
    arenaActive = true
    loadoutDirty = false
    core.sendGlobalEvent('KineticArenaArm', sel)
    message = sandboxMode and 'Equipping your loadout...' or 'Updating practice gear...'
    if closeAfter then
        closeMenu()
    else
        rebuildMenu()
    end
end

local function clearAndHealAction()
    core.sendGlobalEvent('KineticArenaClear')
    for _, stat in ipairs({
        types.Actor.stats.dynamic.health(self),
        types.Actor.stats.dynamic.fatigue(self),
        types.Actor.stats.dynamic.magicka(self),
    }) do
        stat.current = stat.base
    end
    status = { alive = 0, total = 0 }
    message = 'Arena cleared and vitals fully restored.'
    closeMenu()
end

-- Custom Styled UI Primitives -------------------------------------------------

local function solidRect(color, alpha, extraProps)
    local props = {
        resource = whiteTexture,
        color = color,
        alpha = alpha or 1.0,
        relativeSize = util.vector2(1, 1),
    }
    if extraProps then
        for k, v in pairs(extraProps) do props[k] = v end
    end
    return { type = ui.TYPE.Image, props = props }
end

local function hRule(color, thickness, alpha)
    return {
        type = ui.TYPE.Image,
        props = {
            resource = whiteTexture,
            color = color,
            alpha = alpha or 1.0,
            relativeSize = util.vector2(1, 0),
            size = util.vector2(0, thickness or 1),
        },
    }
end

local function vRule(color, thickness, height, alpha)
    return {
        type = ui.TYPE.Image,
        props = {
            resource = whiteTexture,
            color = color,
            alpha = alpha or 1.0,
            size = util.vector2(thickness or 2, height),
        },
    }
end

local function spacer(w, h)
    return { type = ui.TYPE.Widget, props = { size = util.vector2(w or 0, h or 0) } }
end

local function makeText(str, size, color, opts)
    opts = opts or {}
    local props = {
        text = str,
        textSize = size or 14,
        textColor = color or C.ivory,
        textShadow = opts.shadow ~= false,
        textShadowColor = C.shadow,
        autoSize = opts.autoSize ~= false,
    }
    if opts.alignH then props.textAlignH = opts.alignH end
    if opts.alignV then props.textAlignV = opts.alignV end
    if opts.size then props.size = opts.size; props.autoSize = false end
    if opts.relativeSize then props.relativeSize = opts.relativeSize; props.autoSize = false end
    if opts.position then props.position = opts.position end
    if opts.multiline then props.multiline = true end
    if opts.wordWrap then props.wordWrap = true end
    return { type = ui.TYPE.Text, props = props }
end

-- Creates a bordered box (1px or 2px crisp outline via outer border + inset fill)
-- and returns { widget, borderNode, fillNode }.
local function framedBox(opts)
    local bw = opts.borderWidth or 1
    local borderNode = {
        type = ui.TYPE.Image,
        props = {
            resource = whiteTexture,
            color = opts.borderColor or C.border,
            alpha = opts.borderAlpha or 1.0,
            relativeSize = util.vector2(1, 1),
        },
    }
    local fillNode = {
        type = ui.TYPE.Image,
        props = {
            resource = whiteTexture,
            color = opts.bgColor or C.card,
            alpha = opts.bgAlpha or 0.96,
            relativeSize = util.vector2(1, 1),
            size = util.vector2(-bw * 2, -bw * 2),
            position = util.vector2(bw, bw),
        },
    }
    local children = { borderNode, fillNode }
    if opts.accentTopColor then
        children[#children + 1] = {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = opts.accentTopColor,
                relativeSize = util.vector2(1, 0),
                size = util.vector2(-bw * 2, opts.accentTopHeight or 2),
                position = util.vector2(bw, bw),
            },
        }
    end
    if opts.accentBottomColor then
        local h = opts.accentBottomHeight or 3
        children[#children + 1] = {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = opts.accentBottomColor,
                relativeSize = util.vector2(1, 0),
                relativePosition = util.vector2(0, 1),
                size = util.vector2(-bw * 2, h),
                position = util.vector2(bw, -h - bw),
            },
        }
    end
    if opts.accentLeftColor then
        children[#children + 1] = {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = opts.accentLeftColor,
                relativeSize = util.vector2(0, 1),
                size = util.vector2(opts.accentLeftWidth or 3, -bw * 2),
                position = util.vector2(bw, bw),
            },
        }
    end
    for _, child in ipairs(opts.children or {}) do
        children[#children + 1] = child
    end
    local widgetProps = {}
    if opts.size then widgetProps.size = opts.size end
    if opts.relativeSize then widgetProps.relativeSize = opts.relativeSize end
    if opts.position then widgetProps.position = opts.position end
    if opts.relativePosition then widgetProps.relativePosition = opts.relativePosition end
    if opts.anchor then widgetProps.anchor = opts.anchor end
    local widget = {
        type = ui.TYPE.Widget,
        props = widgetProps,
        external = opts.external,
        content = ui.content(children),
    }
    return widget, borderNode, fillNode
end

local function refreshInteractiveVisual(state)
    if state.gen ~= menuGeneration or not panel then return end
    local bg = state.bgNormal
    local bd = state.borderNormal
    local tx = state.textNormal
    if state.pressed then
        bg = state.bgPress or bg
        bd = state.borderHover or bd
        tx = state.textHover or tx
    elseif state.hovered then
        bg = state.bgHover or bg
        bd = state.borderHover or bd
        tx = state.textHover or tx
    end
    if state.fillNode then state.fillNode.props.color = bg end
    if state.borderNode then state.borderNode.props.color = bd end
    if state.textNode and tx then state.textNode.props.textColor = tx end
    pcall(function() panel:update() end)
end

local interactiveEvents = {
    focusGain = async:callback(function(_, layout)
        local st = layout.userData
        if st and st.gen == menuGeneration then
            st.hovered = true
            refreshInteractiveVisual(st)
        end
        return true
    end),
    focusLoss = async:callback(function(_, layout)
        local st = layout.userData
        if st and st.gen == menuGeneration then
            st.hovered = false
            st.pressed = false
            refreshInteractiveVisual(st)
        end
        return true
    end),
    mousePress = async:callback(function(_, layout)
        local st = layout.userData
        if st and st.gen == menuGeneration then
            st.pressed = true
            playClick()
            refreshInteractiveVisual(st)
        end
    end),
    mouseRelease = async:callback(function(_, layout)
        local st = layout.userData
        if st and st.gen == menuGeneration then
            st.pressed = false
            refreshInteractiveVisual(st)
        end
    end),
    mouseClick = async:callback(function(_, layout)
        local st = layout.userData
        if st and st.gen == menuGeneration and st.onClick then
            st.onClick()
        end
    end),
}

local function attachInteractive(widget, state)
    state.gen = menuGeneration
    widget.userData = state
    widget.events = interactiveEvents
    return widget
end

local function styledButton(opts)
    local textNode = makeText(opts.text, opts.textSize or 14, opts.textColor or C.ivory, {
        alignH = ui.ALIGNMENT.Center,
        alignV = ui.ALIGNMENT.Center,
        relativeSize = util.vector2(1, 1),
    })
    local widget, borderNode, fillNode = framedBox {
        size = opts.size,
        relativeSize = opts.relativeSize,
        external = opts.external,
        borderWidth = opts.borderWidth or 1,
        borderColor = opts.borderColor or C.border,
        bgColor = opts.bgColor or C.card,
        bgAlpha = opts.bgAlpha or 0.96,
        accentTopColor = opts.accentTopColor,
        accentBottomColor = opts.accentBottomColor,
        accentBottomHeight = opts.accentBottomHeight,
        children = { textNode },
    }
    return attachInteractive(widget, {
        fillNode = fillNode,
        borderNode = borderNode,
        textNode = textNode,
        bgNormal = opts.bgColor or C.card,
        bgHover = opts.bgHover or C.cardHover,
        bgPress = opts.bgPress or C.cardPress,
        borderNormal = opts.borderColor or C.border,
        borderHover = opts.borderHover or C.borderGold,
        textNormal = opts.textColor or C.ivory,
        textHover = opts.textHover or C.borderBright,
        onClick = opts.onClick,
    })
end

local function sectionHeading(title, rightHint, width)
    local children = {
        vRule(C.gold, 3, 15, 0.95),
        spacer(8, 1),
        makeText(title, 13, C.goldSoft, { autoSize = true }),
    }
    if rightHint then
        children[#children + 1] = { type = ui.TYPE.Widget, external = { grow = 1 }, props = { size = util.vector2(8, 1) } }
        children[#children + 1] = makeText(rightHint, 12, C.muted, { autoSize = true })
    end
    return {
        type = ui.TYPE.Flex,
        props = {
            horizontal = true,
            autoSize = false,
            size = util.vector2(width, 20),
            arrange = ui.ALIGNMENT.Center,
        },
        content = ui.content(children),
    }
end

local function stepperCard(row, width, height, dimmed)
    local valText, idx, total = currentValue(row)
    local labelColor = dimmed and C.muted or C.goldSoft
    local valueColor = dimmed and C.muted or C.ivory
    local cardBg = dimmed and C.cardDim or C.card
    local cardBorder = dimmed and C.borderSubtle or C.border
    local innerPad = 10
    local btnW = 28
    local btnH = math.max(22, height - 26)
    local midW = math.max(80, width - innerPad * 2 - btnW * 2 - 12)

    local prevBtn = styledButton {
        text = '<',
        textSize = 14,
        size = util.vector2(btnW, btnH),
        bgColor = C.stepBtn,
        bgHover = C.stepBtnHover,
        bgPress = C.stepBtnPress,
        borderColor = C.borderSubtle,
        borderHover = C.borderGold,
        textColor = dimmed and C.muted or C.gold,
        textHover = C.borderBright,
        onClick = function() stepRow(row, -1) end,
    }
    local midBtn = styledButton {
        text = dimmed and (valText .. '  (NPC only)') or valText,
        textSize = 13,
        size = util.vector2(midW, btnH),
        bgColor = cardBg,
        bgHover = C.cardHover,
        bgPress = C.cardPress,
        borderColor = C.borderSubtle,
        borderHover = C.borderGold,
        textColor = valueColor,
        textHover = C.borderBright,
        onClick = function() stepRow(row, 1) end,
    }
    local nextBtn = styledButton {
        text = '>',
        textSize = 14,
        size = util.vector2(btnW, btnH),
        bgColor = C.stepBtn,
        bgHover = C.stepBtnHover,
        bgPress = C.stepBtnPress,
        borderColor = C.borderSubtle,
        borderHover = C.borderGold,
        textColor = dimmed and C.muted or C.gold,
        textHover = C.borderBright,
        onClick = function() stepRow(row, 1) end,
    }

    local topBar = {
        type = ui.TYPE.Flex,
        props = {
            horizontal = true,
            autoSize = false,
            size = util.vector2(width - innerPad * 2, 16),
            position = util.vector2(innerPad, 5),
            arrange = ui.ALIGNMENT.Center,
        },
        content = ui.content {
            makeText(string.upper(row.label), 11, labelColor, { autoSize = true }),
            { type = ui.TYPE.Widget, external = { grow = 1 }, props = { size = util.vector2(4, 1) } },
            makeText(string.format('%d / %d', idx, total), 11, C.muted, { autoSize = true }),
        },
    }
    local controlBar = {
        type = ui.TYPE.Flex,
        props = {
            horizontal = true,
            autoSize = false,
            gap = 6,
            size = util.vector2(width - innerPad * 2, btnH),
            position = util.vector2(innerPad, height - btnH - 5),
            arrange = ui.ALIGNMENT.Center,
        },
        content = ui.content { prevBtn, midBtn, nextBtn },
    }
    local cardWidget = framedBox {
        size = util.vector2(width, height),
        borderWidth = 1,
        borderColor = cardBorder,
        bgColor = cardBg,
        bgAlpha = 0.96,
        children = { topBar, controlBar },
    }
    return cardWidget
end

-- Tab Content Builders --------------------------------------------------------

local function buildArenaPresetsTab(innerW, compact)
    local stageCardH = compact and 38 or 42
    local stageGap = 8
    local stageRowGap = compact and 4 or 5
    local stageCardW = math.floor((innerW - stageGap * 2) / 3)
    local stageLastW = innerW - (stageCardW + stageGap) * 2

    local function stageCard(idx, stage, cardW)
        local isCurrent = (currentStage == idx)
        local titleColor = isCurrent and C.borderBright or C.ivory
        local tagColor = isCurrent and C.goldSoft or C.muted
        local titleNode = makeText(
            isCurrent and (stage.label .. '  [ACTIVE]') or stage.label,
            compact and 12 or 13,
            titleColor,
            { position = util.vector2(12, compact and 4 or 5), autoSize = true }
        )
        local tagNode = makeText(
            stage.tag,
            11,
            tagColor,
            { position = util.vector2(12, compact and 21 or 23), autoSize = true }
        )
        local widget, borderNode, fillNode = framedBox {
            size = util.vector2(cardW, stageCardH),
            borderWidth = isCurrent and 2 or 1,
            borderColor = isCurrent and C.borderGold or C.borderSubtle,
            bgColor = isCurrent and C.cardActive or C.card,
            accentLeftColor = isCurrent and C.gold or nil,
            accentLeftWidth = 3,
            children = { titleNode, tagNode },
        }
        return attachInteractive(widget, {
            fillNode = fillNode,
            borderNode = borderNode,
            textNode = titleNode,
            bgNormal = isCurrent and C.cardActive or C.card,
            bgHover = isCurrent and C.cardActiveHov or C.cardHover,
            bgPress = C.cardPress,
            borderNormal = isCurrent and C.borderGold or C.borderSubtle,
            borderHover = C.borderBright,
            textNormal = titleColor,
            textHover = C.borderBright,
            onClick = function()
                if currentStage ~= idx then
                    currentStage = idx
                    selection.stage = idx
                    remember()
                    core.sendGlobalEvent('KineticArenaStage', idx)
                    message = 'Teleported to ' .. stage.label .. '.'
                    rebuildMenu()
                end
            end,
        })
    end

    local stageRows = {}
    for i = 1, #data.stages, 3 do
        local rowItems = {}
        for col = 0, 2 do
            local idx = i + col
            local st = data.stages[idx]
            if st then
                rowItems[#rowItems + 1] = stageCard(idx, st, (col == 2) and stageLastW or stageCardW)
            end
        end
        stageRows[#stageRows + 1] = {
            type = ui.TYPE.Flex,
            props = { horizontal = true, gap = stageGap, autoSize = true },
            content = ui.content(rowItems),
        }
    end

    local presetGap = 8
    local presetRowGap = compact and 4 or 5
    local presetW = math.floor((innerW - presetGap) / 2)
    local presetRightW = innerW - presetW - presetGap
    local presetH = compact and 35 or 39

    local function presetCard(preset, cardW)
        local isSelected = (activePresetKey == preset.key)
        local titleColor = isSelected and C.borderBright or C.ivory
        local subColor = isSelected and C.goldSoft or C.silver
        local badgeW = 62
        local badgeWidget = framedBox {
            size = util.vector2(badgeW, 20),
            position = util.vector2(cardW - badgeW - 10, math.floor((presetH - 20) / 2)),
            borderWidth = 1,
            borderColor = isSelected and C.borderBright or C.border,
            bgColor = isSelected and C.amber or C.bgHeader,
            children = {
                makeText(preset.badge, 11, isSelected and C.borderBright or C.gold, {
                    alignH = ui.ALIGNMENT.Center,
                    alignV = ui.ALIGNMENT.Center,
                    relativeSize = util.vector2(1, 1),
                }),
            },
        }
        local titleNode = makeText(preset.label, compact and 13 or 14, titleColor, {
            position = util.vector2(12, compact and 3 or 5),
            autoSize = true,
        })
        local subNode = makeText(preset.subtitle, 11, subColor, {
            position = util.vector2(12, compact and 19 or 22),
            autoSize = true,
        })
        local widget, borderNode, fillNode = framedBox {
            size = util.vector2(cardW, presetH),
            borderWidth = isSelected and 2 or 1,
            borderColor = isSelected and C.borderGold or C.borderSubtle,
            bgColor = isSelected and C.cardActive or C.card,
            accentLeftColor = isSelected and C.crimsonBorder or nil,
            accentLeftWidth = 3,
            children = { titleNode, subNode, badgeWidget },
        }
        return attachInteractive(widget, {
            fillNode = fillNode,
            borderNode = borderNode,
            textNode = titleNode,
            bgNormal = isSelected and C.cardActive or C.card,
            bgHover = isSelected and C.cardActiveHov or C.cardHover,
            bgPress = C.cardPress,
            borderNormal = isSelected and C.borderGold or C.borderSubtle,
            borderHover = C.borderBright,
            textNormal = titleColor,
            textHover = C.borderBright,
            onClick = function()
                local alreadySelected = (activePresetKey == preset.key)
                for k, v in pairs(preset.patch) do
                    selection[k] = v
                end
                activePresetKey = preset.key
                remember()
                if alreadySelected then
                    launchFight(false)
                else
                    message = 'Preset loaded: ' .. preset.label .. ' (click again or press START FIGHT).'
                    rebuildMenu()
                end
            end,
        })
    end

    local presetRows = {}
    for i = 1, #data.quickPresets, 2 do
        local rowItems = { presetCard(data.quickPresets[i], presetW) }
        if data.quickPresets[i + 1] then
            rowItems[#rowItems + 1] = presetCard(data.quickPresets[i + 1], presetRightW)
        end
        presetRows[#presetRows + 1] = {
            type = ui.TYPE.Flex,
            props = { horizontal = true, gap = presetGap, autoSize = true },
            content = ui.content(rowItems),
        }
    end

    -- Matchup Briefing Banner
    local briefH = compact and 54 or 62
    local briefGap = 12
    local vsW = 46
    local sideLeftW = math.floor((innerW - 24 - vsW - briefGap * 2) / 2)
    local sideRightW = innerW - 24 - vsW - briefGap * 2 - sideLeftW
    local vsEmblem = framedBox {
        size = util.vector2(vsW, 34),
        borderWidth = 1,
        borderColor = C.borderGold,
        bgColor = C.crimson,
        children = {
            makeText('VS', 15, C.borderBright, {
                alignH = ui.ALIGNMENT.Center,
                alignV = ui.ALIGNMENT.Center,
                relativeSize = util.vector2(1, 1),
            }),
        },
    }
    local oppBlock = {
        type = ui.TYPE.Flex,
        props = { autoSize = false, size = util.vector2(sideLeftW, briefH - 12), gap = 3 },
        content = ui.content {
            makeText('OPPONENT MATCHUP', 11, C.dangerText, { autoSize = true }),
            makeText(opponentSummary(), 12, C.ivory, { size = util.vector2(sideLeftW, briefH - 28), multiline = true, wordWrap = true }),
        },
    }
    local youBlock = {
        type = ui.TYPE.Flex,
        props = { autoSize = false, size = util.vector2(sideRightW, briefH - 12), gap = 3 },
        content = ui.content {
            makeText(loadoutDirty and 'YOUR BUILD  [WILL AUTO-EQUIP]' or 'YOUR BUILD', 11, C.gold, { autoSize = true }),
            makeText(playerSummary(), 12, C.ivory, { size = util.vector2(sideRightW, briefH - 28), multiline = true, wordWrap = true }),
        },
    }
    local briefingCard = framedBox {
        size = util.vector2(innerW, briefH),
        borderWidth = 1,
        borderColor = C.border,
        bgColor = C.bgHeader,
        accentTopColor = C.gold,
        accentTopHeight = 2,
        children = {
            {
                type = ui.TYPE.Flex,
                props = {
                    horizontal = true,
                    autoSize = false,
                    size = util.vector2(innerW - 24, briefH - 10),
                    position = util.vector2(12, 8),
                    gap = briefGap,
                    arrange = ui.ALIGNMENT.Center,
                },
                content = ui.content { oppBlock, vsEmblem, youBlock },
            },
        },
    }

    local bodyItems = {
        sectionHeading('ARENA STAGE', 'Instant teleport across Vvardenfell - clears current foes', innerW),
        spacer(1, compact and 4 or 6),
    }
    for idx, sr in ipairs(stageRows) do
        bodyItems[#bodyItems + 1] = sr
        if idx < #stageRows then bodyItems[#bodyItems + 1] = spacer(1, stageRowGap) end
    end
    bodyItems[#bodyItems + 1] = spacer(1, compact and 6 or 10)
    bodyItems[#bodyItems + 1] = sectionHeading('QUICK MATCHUP PRESETS', 'Click once to load  |  Click again to fight immediately', innerW)
    bodyItems[#bodyItems + 1] = spacer(1, compact and 4 or 6)
    for idx, pr in ipairs(presetRows) do
        bodyItems[#bodyItems + 1] = pr
        if idx < #presetRows then bodyItems[#bodyItems + 1] = spacer(1, presetRowGap) end
    end
    bodyItems[#bodyItems + 1] = spacer(1, compact and 6 or 10)
    bodyItems[#bodyItems + 1] = briefingCard

    return {
        type = ui.TYPE.Flex,
        props = { autoSize = true },
        content = ui.content(bodyItems),
    }
end

local function buildOpponentsTab(innerW, compact)
    local colGap = 14
    local colW = math.floor((innerW - colGap) / 2)
    local cardH = compact and 46 or 54
    local rowGap = compact and 6 or 9

    local cat = data.rosterFor(true, selection.foeCategory)
    local npcDimmed = (cat.isCreature == true)

    local leftKeys = { 'foeCategory', 'foeRandom', 'foe', 'count', 'distance' }
    local rightKeys = { 'foeTier', 'foeStyle', 'foeArmor', 'foeMaterial', 'behaviour' }
    local npcOnly = { foeTier = true, foeStyle = true, foeArmor = true, foeMaterial = true }

    local leftCards, rightCards = {}, {}
    for _, key in ipairs(leftKeys) do
        local row = findRow(key)
        if row then leftCards[#leftCards + 1] = stepperCard(row, colW, cardH, false) end
    end
    for _, key in ipairs(rightKeys) do
        local row = findRow(key)
        if row then rightCards[#rightCards + 1] = stepperCard(row, colW, cardH, npcDimmed and npcOnly[key]) end
    end

    local previewCard = framedBox {
        size = util.vector2(innerW, compact and 42 or 48),
        borderWidth = 1,
        borderColor = C.border,
        bgColor = C.bgHeader,
        accentLeftColor = C.dangerBorder,
        accentLeftWidth = 3,
        children = {
            makeText('NEXT WAVE PREVIEW', 11, C.dangerText, { position = util.vector2(14, 6), autoSize = true }),
            makeText(opponentSummary(), 13, C.ivory, { position = util.vector2(14, 22), autoSize = true }),
        },
    }

    return {
        type = ui.TYPE.Flex,
        props = { autoSize = true },
        content = ui.content {
            sectionHeading('OPPONENT ROSTER & ENCOUNTER', 'Click < / > to step or click center value to cycle', innerW),
            spacer(1, compact and 6 or 10),
            {
                type = ui.TYPE.Flex,
                props = { horizontal = true, gap = colGap, autoSize = true },
                content = ui.content {
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(leftCards) },
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(rightCards) },
                },
            },
            spacer(1, compact and 10 or 14),
            previewCard,
        },
    }
end

local function buildLoadoutTab(innerW, compact)
    local pillGap = 8
    local pillW = math.floor((innerW - pillGap * (#data.playerPresets - 1)) / #data.playerPresets)
    local pillLastW = innerW - (pillW + pillGap) * (#data.playerPresets - 1)
    local pillH = compact and 28 or 32
    local pills = {}
    for pIdx, build in ipairs(data.playerPresets) do
        local isAct = (activeBuildKey == build.key)
        pills[#pills + 1] = styledButton {
            text = build.label,
            textSize = 13,
            size = util.vector2(pIdx == #data.playerPresets and pillLastW or pillW, pillH),
            borderWidth = isAct and 2 or 1,
            bgColor = isAct and C.cardActive or C.card,
            bgHover = isAct and C.cardActiveHov or C.cardHover,
            bgPress = C.cardPress,
            borderColor = isAct and C.borderGold or C.borderSubtle,
            borderHover = C.borderBright,
            textColor = isAct and C.borderBright or C.ivory,
            textHover = C.borderBright,
            onClick = function()
                for k, v in pairs(build.patch) do
                    selection[k] = v
                end
                activeBuildKey = build.key
                loadoutDirty = true
                remember()
                applySettings()
                message = 'Archetype selected: ' .. build.label .. ' (click EQUIP LOADOUT or START FIGHT).'
                rebuildMenu()
            end,
        }
    end

    local colGap = 14
    local colW = math.floor((innerW - colGap) / 2)
    local cardH = compact and 44 or 50
    local rowGap = compact and 5 or 8

    local leftKeys = { 'style', 'tier', 'armor', 'material', 'playerSpells' }
    local rightKeys = { 'moveStat', 'acroStat', 'cantDie', 'endless' }

    local leftCards, rightCards = {}, {}
    for _, key in ipairs(leftKeys) do
        local row = findRow(key)
        if row then leftCards[#leftCards + 1] = stepperCard(row, colW, cardH, false) end
    end
    for _, key in ipairs(rightKeys) do
        local row = findRow(key)
        if row then rightCards[#rightCards + 1] = stepperCard(row, colW, cardH, false) end
    end

    rightCards[#rightCards + 1] = framedBox {
        size = util.vector2(colW, cardH),
        borderWidth = 1,
        borderColor = loadoutDirty and C.borderGold or C.borderSubtle,
        bgColor = loadoutDirty and C.cardActive or C.bgHeader,
        accentLeftColor = loadoutDirty and C.gold or C.emeraldBorder,
        accentLeftWidth = 3,
        children = {
            makeText(
                loadoutDirty and 'PENDING GEAR CHANGES' or 'LOADOUT SYNCHRONIZED',
                11,
                loadoutDirty and C.gold or C.emeraldText,
                { position = util.vector2(12, 6), autoSize = true }
            ),
            makeText(
                loadoutDirty and 'Auto-equips on START FIGHT, or click EQUIP LOADOUT.'
                    or 'Enchanted elemental backups included for Daedra/Ghosts.',
                11,
                C.silver,
                { position = util.vector2(12, 23), autoSize = true }
            ),
        },
    }

    return {
        type = ui.TYPE.Flex,
        props = { autoSize = true },
        content = ui.content {
            sectionHeading('QUICK BUILD ARCHETYPES', 'One-click presets for testing playstyles', innerW),
            spacer(1, compact and 4 or 6),
            { type = ui.TYPE.Flex, props = { horizontal = true, gap = pillGap, autoSize = true }, content = ui.content(pills) },
            spacer(1, compact and 8 or 12),
            sectionHeading('CUSTOMIZE YOUR FIGHTER', 'Speed up to 200  |  Acrobatics up to 160', innerW),
            spacer(1, compact and 5 or 8),
            {
                type = ui.TYPE.Flex,
                props = { horizontal = true, gap = colGap, autoSize = true },
                content = ui.content {
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(leftCards) },
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(rightCards) },
                },
            },
        },
    }
end

local function buildPhysicsTab(innerW, compact)
    local colGap = 16
    local leftW = math.floor((innerW - colGap) * 0.49)
    local rightW = innerW - colGap - leftW
    local cardH = compact and 46 or 54
    local rowGap = compact and 6 or 9

    local physKeys = { 'fullPhysical', 'magic', 'spellPush', 'reaction', 'speed' }
    local physCards = {}
    for _, key in ipairs(physKeys) do
        local row = findRow(key)
        if row then physCards[#physCards + 1] = stepperCard(row, leftW, cardH, false) end
    end

    local moves = {
        { key = 'LMB / DRAG',   desc = 'Physical directional swing, chop, or thrust' },
        { key = 'RMB HOLD',     desc = 'Active guard & directional shield parry' },
        { key = 'LEFT ALT',     desc = 'Quick dodge step  /  sprint dodge roll' },
        { key = 'CROUCH + E',   desc = 'Acrobatic shoulder combat roll' },
        { key = 'TAP / HOLD E', desc = 'Low controlled hop (tap) / high jump (hold)' },
        { key = 'X KEY',        desc = 'Physical push kick to break enemy guard' },
        { key = 'F / R',        desc = 'Draw weapon / ready destruction spell' },
        { key = 'F8 / ESC',     desc = 'Toggle Kinetic Arena / OpenMW Options menu' },
    }
    local moveRows = {}
    local rowH = compact and 26 or 30
    local badgeW = 112
    for _, m in ipairs(moves) do
        moveRows[#moveRows + 1] = {
            type = ui.TYPE.Flex,
            props = {
                horizontal = true,
                autoSize = false,
                size = util.vector2(rightW - 24, rowH),
                gap = 10,
                arrange = ui.ALIGNMENT.Center,
            },
            content = ui.content {
                framedBox {
                    size = util.vector2(badgeW, 22),
                    borderWidth = 1,
                    borderColor = C.borderGold,
                    bgColor = C.bgHeader,
                    children = {
                        makeText(m.key, 11, C.gold, {
                            alignH = ui.ALIGNMENT.Center,
                            alignV = ui.ALIGNMENT.Center,
                            relativeSize = util.vector2(1, 1),
                        }),
                    },
                },
                makeText(m.desc, 12, C.ivory, { autoSize = true }),
            },
        }
    end

    local movesetH = 5 * cardH + 4 * rowGap
    local movesetCard = framedBox {
        size = util.vector2(rightW, movesetH),
        borderWidth = 1,
        borderColor = C.border,
        bgColor = C.card,
        accentTopColor = C.gold,
        accentTopHeight = 2,
        children = {
            {
                type = ui.TYPE.Flex,
                props = {
                    autoSize = false,
                    size = util.vector2(rightW - 24, movesetH - 20),
                    position = util.vector2(12, 12),
                    gap = compact and 3 or 5,
                },
                content = ui.content(moveRows),
            },
        },
    }

    local footerNote = framedBox {
        size = util.vector2(innerW, compact and 38 or 44),
        borderWidth = 1,
        borderColor = C.borderSubtle,
        bgColor = C.bgHeader,
        accentLeftColor = C.gold,
        accentLeftWidth = 3,
        children = {
            makeText('LIVE ENGINE OVERRIDES', 11, C.goldSoft, { position = util.vector2(14, 5), autoSize = true }),
            makeText('Physics switches apply immediately to every active fighter. Slow-Mo (50% / 25%) is ideal for inspecting impacts.', 12, C.silver, { position = util.vector2(14, 20), autoSize = true }),
        },
    }

    return {
        type = ui.TYPE.Flex,
        props = { autoSize = true },
        content = ui.content {
            {
                type = ui.TYPE.Flex,
                props = { horizontal = true, gap = colGap, autoSize = true },
                content = ui.content {
                    {
                        type = ui.TYPE.Flex,
                        props = { autoSize = true },
                        content = ui.content {
                            sectionHeading('PHYSICS & SIMULATION', nil, leftW),
                            spacer(1, compact and 6 or 10),
                            { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(physCards) },
                        },
                    },
                    {
                        type = ui.TYPE.Flex,
                        props = { autoSize = true },
                        content = ui.content {
                            sectionHeading('KINETIC COMBAT MOVESET', 'Reference', rightW),
                            spacer(1, compact and 6 or 10),
                            movesetCard,
                        },
                    },
                },
            },
            spacer(1, compact and 10 or 14),
            footerNote,
        },
    }
end

local function buildSparringBody(innerW, compact)
    local colGap = 14
    local colW = math.floor((innerW - colGap) / 2)
    local cardH = compact and 44 or 48
    local rowGap = compact and 5 or 7
    local cat = data.rosterFor(false, duelSelection.foeCategory)
    local npcDimmed = (cat.isCreature == true)
    local npcOnly = { foeTier = true, foeStyle = true, foeArmor = true }

    local leftKeys = { 'foeCategory', 'foeRandom', 'foe', 'foeTier', 'foeStyle', 'foeArmor' }
    local rightKeys = { 'count', 'distance', 'behaviour', 'practiceGear', 'sparringSafety' }

    local leftCards, rightCards = {}, {}
    for _, key in ipairs(leftKeys) do
        local row = findRow(key)
        if row then leftCards[#leftCards + 1] = stepperCard(row, colW, cardH, npcDimmed and npcOnly[key]) end
    end
    for _, key in ipairs(rightKeys) do
        local row = findRow(key)
        if row then rightCards[#rightCards + 1] = stepperCard(row, colW, cardH, false) end
    end

    rightCards[#rightCards + 1] = framedBox {
        size = util.vector2(colW, cardH + 22),
        borderWidth = 1,
        borderColor = C.borderGold,
        bgColor = C.bgHeader,
        accentLeftColor = C.gold,
        accentLeftWidth = 3,
        children = {
            makeText('SPARRING PROTECTION', 11, C.gold, { position = util.vector2(12, 6), autoSize = true }),
            makeText(
                'All 10 races & starter creatures. Loaned Iron gear, XP & loot reset automatically when you leave.',
                11,
                C.silver,
                { position = util.vector2(12, 22), size = util.vector2(colW - 22, cardH), multiline = true, wordWrap = true }
            ),
        },
    }

    return {
        type = ui.TYPE.Flex,
        props = { autoSize = true },
        content = ui.content {
            sectionHeading('SPARRING MATCHUP & PRACTICE GEAR', 'Safe practice inside your playthrough', innerW),
            spacer(1, compact and 6 or 10),
            {
                type = ui.TYPE.Flex,
                props = { horizontal = true, gap = colGap, autoSize = true },
                content = ui.content {
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(leftCards) },
                    { type = ui.TYPE.Flex, props = { gap = rowGap, autoSize = true }, content = ui.content(rightCards) },
                },
            },
        },
    }
end

-- Main Command Interface ------------------------------------------------------

openMenu = function(isRebuild)
    if panel then return end
    if not sandboxMode and not inArenaCell then return end
    if not ownsMode then
        if I.UI.getMode() ~= nil then return end
        I.UI.addMode('Interface', { windows = {} })
        ownsMode = true
    end

    menuGeneration = menuGeneration + 1
    local screen = ui.screenSize()
    local compact = (screen.y < 700)
    local panelW = math.max(760, math.min(980, math.floor(screen.x - 56)))
    local padX = 20
    local innerW = panelW - padX * 2
    if not isRebuild then
        print(string.format('KINETIC_ARENA MENU opened (screen=%dx%d, panelW=%d, tab=%d, proper=%s)',
            math.floor(screen.x), math.floor(screen.y), panelW, activeTab, tostring(properMode)))
    end

    -- Header Banner
    local headerH = compact and 60 or 70
    local crestSize = compact and 32 or 38
    local crestWidget
    if sigilTexture then
        crestWidget = {
            type = ui.TYPE.Image,
            props = {
                resource = sigilTexture,
                color = C.gold,
                size = util.vector2(crestSize, crestSize),
            },
        }
    else
        crestWidget = framedBox {
            size = util.vector2(crestSize, crestSize),
            borderWidth = 2,
            borderColor = C.gold,
            bgColor = C.crimson,
            children = {
                makeText('K', 20, C.borderBright, {
                    alignH = ui.ALIGNMENT.Center,
                    alignV = ui.ALIGNMENT.Center,
                    relativeSize = util.vector2(1, 1),
                }),
            },
        }
    end

    local titleStr = sandboxMode and 'KINETIC ARENA' or 'KINETIC DUEL ARENA'
    local subtitleStr = sandboxMode
        and ('PHYSICAL COMBAT SANDBOX  |  STAGE: ' .. string.upper(stageInfo().label))
        or 'SPARRING MODE  |  PROGRESS & GEAR PROTECTED'

    local statusStr, statusBg, statusBorder, statusTextColor
    if status.alive > 0 then
        statusStr = string.format('IN COMBAT  %d / %d', status.alive, status.total)
        statusBg = C.crimson
        statusBorder = C.crimsonBorder
        statusTextColor = C.borderBright
    elseif status.total > 0 then
        statusStr = string.format('CLEARED  0 / %d', status.total)
        statusBg = C.emerald
        statusBorder = C.emeraldBorder
        statusTextColor = C.emeraldText
    else
        statusStr = 'ARENA READY'
        statusBg = C.card
        statusBorder = C.border
        statusTextColor = C.goldSoft
    end

    local statusPill = framedBox {
        size = util.vector2(142, 30),
        borderWidth = 1,
        borderColor = statusBorder,
        bgColor = statusBg,
        children = {
            makeText(statusStr, 12, statusTextColor, {
                alignH = ui.ALIGNMENT.Center,
                alignV = ui.ALIGNMENT.Center,
                relativeSize = util.vector2(1, 1),
            }),
        },
    }

    local headerRightItems = {
        statusPill,
        styledButton {
            text = 'RESUME',
            textSize = 12,
            size = util.vector2(78, 30),
            bgColor = C.card,
            bgHover = C.cardHover,
            bgPress = C.cardPress,
            borderColor = C.border,
            borderHover = C.borderGold,
            textColor = C.ivory,
            onClick = function() closeMenu() end,
        },
    }
    if properMode then
        headerRightItems[#headerRightItems + 1] = styledButton {
            text = 'QUIT',
            textSize = 12,
            size = util.vector2(62, 30),
            bgColor = C.danger,
            bgHover = C.dangerHover,
            bgPress = C.dangerPress,
            borderColor = C.dangerBorder,
            borderHover = C.dangerText,
            textColor = C.dangerText,
            textHover = C.ivory,
            onClick = function()
                closeMenu()
                core.quit()
            end,
        }
    end

    local headerWidget = {
        type = ui.TYPE.Widget,
        props = { size = util.vector2(panelW - 4, headerH) },
        content = ui.content {
            solidRect(C.bgHeader, 1.0),
            {
                type = ui.TYPE.Flex,
                props = {
                    horizontal = true,
                    autoSize = false,
                    size = util.vector2(innerW, headerH),
                    position = util.vector2(padX - 2, 0),
                    arrange = ui.ALIGNMENT.Center,
                },
                content = ui.content {
                    crestWidget,
                    spacer(12, 1),
                    {
                        type = ui.TYPE.Flex,
                        props = { autoSize = true, gap = 2 },
                        content = ui.content {
                            makeText(titleStr, compact and 20 or 24, C.gold, { autoSize = true }),
                            makeText(subtitleStr, 11, C.silver, { autoSize = true }),
                        },
                    },
                    { type = ui.TYPE.Widget, external = { grow = 1 }, props = { size = util.vector2(10, 1) } },
                    {
                        type = ui.TYPE.Flex,
                        props = { horizontal = true, gap = 8, autoSize = true, arrange = ui.ALIGNMENT.Center },
                        content = ui.content(headerRightItems),
                    },
                },
            },
            {
                type = ui.TYPE.Image,
                props = {
                    resource = whiteTexture,
                    color = C.border,
                    relativeSize = util.vector2(1, 0),
                    relativePosition = util.vector2(0, 1),
                    size = util.vector2(0, 1),
                    position = util.vector2(0, -1),
                },
            },
        },
    }

    -- Segmented Tab Bar (Sandbox Mode)
    local tabBarWidget = nil
    if sandboxMode then
        local tabNames = { 'ARENA & PRESETS', 'OPPONENTS', 'YOUR LOADOUT', 'PHYSICS & CONTROLS' }
        local tabGap = 6
        local tabW = math.floor((innerW - tabGap * (#tabNames - 1)) / #tabNames)
        local tabLastW = innerW - (tabW + tabGap) * (#tabNames - 1)
        local tabH = compact and 32 or 36
        local tabButtons = {}
        for idx, name in ipairs(tabNames) do
            local isAct = (activeTab == idx)
            local displayName = name
            if idx == 3 and loadoutDirty then displayName = name .. ' *' end
            tabButtons[#tabButtons + 1] = styledButton {
                text = displayName,
                textSize = compact and 12 or 13,
                size = util.vector2(idx == #tabNames and tabLastW or tabW, tabH),
                borderWidth = 1,
                bgColor = isAct and C.cardActive or C.bgHeader,
                bgHover = isAct and C.cardActiveHov or C.cardHover,
                bgPress = C.cardPress,
                borderColor = isAct and C.borderGold or C.borderSubtle,
                borderHover = C.borderBright,
                textColor = isAct and C.borderBright or C.silver,
                textHover = C.borderBright,
                accentBottomColor = isAct and C.gold or nil,
                accentBottomHeight = 3,
                onClick = function()
                    if activeTab ~= idx then
                        activeTab = idx
                        rebuildMenu()
                    end
                end,
            }
        end
        tabBarWidget = {
            type = ui.TYPE.Widget,
            props = { size = util.vector2(panelW - 4, tabH + 14) },
            content = ui.content {
                {
                    type = ui.TYPE.Flex,
                    props = {
                        horizontal = true,
                        gap = tabGap,
                        autoSize = true,
                        position = util.vector2(padX - 2, 10),
                    },
                    content = ui.content(tabButtons),
                },
            },
        }
    end

    -- Body Content
    local bodyContent
    if sandboxMode then
        if activeTab == 1 then
            bodyContent = buildArenaPresetsTab(innerW, compact)
        elseif activeTab == 2 then
            bodyContent = buildOpponentsTab(innerW, compact)
        elseif activeTab == 3 then
            bodyContent = buildLoadoutTab(innerW, compact)
        else
            bodyContent = buildPhysicsTab(innerW, compact)
        end
    else
        bodyContent = buildSparringBody(innerW, compact)
    end

    local bodyWrap = {
        type = ui.TYPE.Flex,
        props = { horizontal = true, autoSize = true },
        content = ui.content {
            spacer(padX - 2, 1),
            bodyContent,
            spacer(padX - 2, 1),
        },
    }

    -- Persistent Command Dock
    local dockBtnH = compact and 38 or 42
    local dockH = dockBtnH + 20
    local dockGap = 8
    local dockButtons
    if sandboxMode then
        dockButtons = {
            styledButton {
                text = 'START FIGHT',
                textSize = compact and 15 or 17,
                size = util.vector2(190, dockBtnH),
                external = { grow = 2.0 },
                borderWidth = 2,
                bgColor = C.crimson,
                bgHover = C.crimsonHover,
                bgPress = C.crimsonPress,
                borderColor = C.crimsonBorder,
                borderHover = C.borderBright,
                textColor = C.ivory,
                textHover = C.borderBright,
                onClick = function() launchFight(false) end,
            },
            styledButton {
                text = 'RANDOM CHAOS',
                textSize = 13,
                size = util.vector2(130, dockBtnH),
                external = { grow = 1.2 },
                borderWidth = 1,
                bgColor = C.amber,
                bgHover = C.amberHover,
                bgPress = C.amberPress,
                borderColor = C.borderGold,
                borderHover = C.borderBright,
                textColor = C.gold,
                textHover = C.borderBright,
                onClick = function() launchFight(true) end,
            },
            styledButton {
                text = loadoutDirty and '* EQUIP LOADOUT' or 'EQUIP LOADOUT',
                textSize = 13,
                size = util.vector2(130, dockBtnH),
                external = { grow = 1.1 },
                borderWidth = loadoutDirty and 2 or 1,
                bgColor = loadoutDirty and C.cardActive or C.card,
                bgHover = loadoutDirty and C.cardActiveHov or C.cardHover,
                bgPress = C.cardPress,
                borderColor = loadoutDirty and C.borderGold or C.border,
                borderHover = C.borderBright,
                textColor = loadoutDirty and C.borderBright or C.ivory,
                onClick = function() equipLoadoutAction(true) end,
            },
            styledButton {
                text = 'HEAL & CLEAR',
                textSize = 13,
                size = util.vector2(120, dockBtnH),
                external = { grow = 1.0 },
                borderWidth = 1,
                bgColor = C.emerald,
                bgHover = C.emeraldHover,
                bgPress = C.emeraldPress,
                borderColor = C.emeraldBorder,
                borderHover = C.emeraldText,
                textColor = C.emeraldText,
                textHover = C.ivory,
                onClick = clearAndHealAction,
            },
        }
        if not properMode then
            dockButtons[#dockButtons + 1] = styledButton {
                text = inArenaCell and 'RETURN' or 'COLOSSEUM',
                textSize = 12,
                size = util.vector2(94, dockBtnH),
                external = { grow = 0.8 },
                bgColor = C.card,
                bgHover = C.cardHover,
                bgPress = C.cardPress,
                borderColor = C.border,
                borderHover = C.borderGold,
                textColor = C.silver,
                onClick = function()
                    closeMenu()
                    core.sendGlobalEvent('KineticArenaToggle')
                end,
            }
        end
        dockButtons[#dockButtons + 1] = styledButton {
            text = 'CLOSE (F8)',
            textSize = 12,
            size = util.vector2(92, dockBtnH),
            external = { grow = 0.7 },
            bgColor = C.card,
            bgHover = C.cardHover,
            bgPress = C.cardPress,
            borderColor = C.borderSubtle,
            borderHover = C.borderGold,
            textColor = C.silver,
            onClick = function() closeMenu() end,
        }
    else
        dockButtons = {
            styledButton {
                text = 'START DUEL',
                textSize = 16,
                size = util.vector2(170, dockBtnH),
                external = { grow = 1.8 },
                borderWidth = 2,
                bgColor = C.crimson,
                bgHover = C.crimsonHover,
                bgPress = C.crimsonPress,
                borderColor = C.crimsonBorder,
                borderHover = C.borderBright,
                textColor = C.ivory,
                textHover = C.borderBright,
                onClick = function() launchFight(false) end,
            },
            styledButton {
                text = 'RANDOM SPAR',
                textSize = 13,
                size = util.vector2(124, dockBtnH),
                external = { grow = 1.1 },
                bgColor = C.amber,
                bgHover = C.amberHover,
                bgPress = C.amberPress,
                borderColor = C.borderGold,
                borderHover = C.borderBright,
                textColor = C.gold,
                onClick = function() launchFight(true) end,
            },
            styledButton {
                text = 'PRACTICE GEAR',
                textSize = 13,
                size = util.vector2(124, dockBtnH),
                external = { grow = 1.1 },
                bgColor = C.card,
                bgHover = C.cardHover,
                bgPress = C.cardPress,
                borderColor = C.border,
                borderHover = C.borderGold,
                textColor = C.ivory,
                onClick = function() equipLoadoutAction(true) end,
            },
            styledButton {
                text = 'CLEAR & HEAL',
                textSize = 13,
                size = util.vector2(114, dockBtnH),
                external = { grow = 1.0 },
                bgColor = C.emerald,
                bgHover = C.emeraldHover,
                bgPress = C.emeraldPress,
                borderColor = C.emeraldBorder,
                borderHover = C.emeraldText,
                textColor = C.emeraldText,
                onClick = clearAndHealAction,
            },
            styledButton {
                text = 'TAKE ME BACK',
                textSize = 12,
                size = util.vector2(114, dockBtnH),
                external = { grow = 1.0 },
                bgColor = C.danger,
                bgHover = C.dangerHover,
                bgPress = C.dangerPress,
                borderColor = C.dangerBorder,
                borderHover = C.dangerText,
                textColor = C.dangerText,
                onClick = function()
                    closeMenu()
                    core.sendGlobalEvent('KineticArenaToggle')
                end,
            },
        }
    end

    local dockWidget = {
        type = ui.TYPE.Widget,
        props = { size = util.vector2(panelW - 4, dockH) },
        content = ui.content {
            solidRect(C.bgDock, 1.0),
            hRule(C.border, 1, 1.0),
            {
                type = ui.TYPE.Flex,
                props = {
                    horizontal = true,
                    autoSize = false,
                    gap = dockGap,
                    size = util.vector2(innerW, dockBtnH),
                    position = util.vector2(padX - 2, 10),
                    arrange = ui.ALIGNMENT.Center,
                },
                content = ui.content(dockButtons),
            },
        },
    }

    local stackItems = {
        {
            type = ui.TYPE.Image,
            props = { resource = whiteTexture, color = C.gold, size = util.vector2(panelW - 4, 3) },
        },
        headerWidget,
    }
    if tabBarWidget then stackItems[#stackItems + 1] = tabBarWidget end
    stackItems[#stackItems + 1] = spacer(1, compact and 8 or 12)
    stackItems[#stackItems + 1] = bodyWrap
    stackItems[#stackItems + 1] = spacer(1, compact and 10 or 14)
    stackItems[#stackItems + 1] = dockWidget

    local modalFrame = {
        template = obsidianFrameTemplate,
        props = {
            relativePosition = util.vector2(0.5, 0.5),
            anchor = util.vector2(0.5, 0.5),
        },
        content = ui.content {
            {
                type = ui.TYPE.Flex,
                props = { autoSize = true },
                content = ui.content(stackItems),
            },
        },
    }

    -- Full-screen translucent dark scrim behind centered modal
    panel = ui.create {
        layer = 'Windows',
        type = ui.TYPE.Widget,
        props = { relativeSize = util.vector2(1, 1) },
        content = ui.content {
            solidRect(C.scrim, 0.44),
            modalFrame,
        },
    }
end

closeMenu = function(keepMode)
    menuGeneration = menuGeneration + 1
    if panel then
        panel:destroy()
        panel = nil
    end
    if ownsMode and not keepMode then
        ownsMode = false
        I.UI.removeMode('Interface')
    end
end

-- Sleek Top-Left Live Combat HUD Pill -----------------------------------------

local function hudLines()
    if sandboxMode then
        local style = (data.styles[selection.style] or data.styles[1]).label
        local line1 = string.format('KINETIC ARENA  |  %s  |  %s  |  [F8] Menu',
            stageInfo().label, style)
        return line1, message
    end
    local gearLabel = (data.duelPracticeGear[duelSelection.practiceGear] or data.duelPracticeGear[1]).label
    local line1 = string.format('KINETIC DUEL ARENA  |  %s  |  [F8] Menu', gearLabel)
    return line1, message
end

local function hudBadgeState()
    if status.alive > 0 then
        return string.format('FOES %d/%d', status.alive, status.total), C.crimson
    elseif status.total > 0 then
        return string.format('CLEAR %d', status.total), C.emerald
    end
    return 'READY', C.card
end

local function hideHud()
    if hud then
        hud:destroy()
        hud = nil
        hudLine1, hudLine2, hudBadgeText, hudBadgeFill = nil, nil, nil, nil
    end
end

local function updateHud()
    if not arenaActive or panel then
        hideHud()
        return
    end
    local l1, l2 = hudLines()
    local badgeStr, badgeCol = hudBadgeState()
    if not hud then
        if not ui.layers.indexOf('KineticArenaStatus') then
            ui.layers.insertAfter('HUD', 'KineticArenaStatus', { interactive = false })
        end
        local hudW = math.min(620, math.max(420, ui.screenSize().x - 32))
        local hudH = 48
        local badgeW = 86
        hudBadgeFill = {
            type = ui.TYPE.Image,
            props = {
                resource = whiteTexture,
                color = badgeCol,
                alpha = 0.92,
                relativeSize = util.vector2(1, 1),
                size = util.vector2(-2, -2),
                position = util.vector2(1, 1),
            },
        }
        hudBadgeText = makeText(badgeStr, 11, C.borderBright, {
            alignH = ui.ALIGNMENT.Center,
            alignV = ui.ALIGNMENT.Center,
            relativeSize = util.vector2(1, 1),
        })
        local badgeBox = {
            type = ui.TYPE.Widget,
            props = { size = util.vector2(badgeW, 24), position = util.vector2(hudW - badgeW - 10, 12) },
            content = ui.content {
                solidRect(C.borderGold, 0.9),
                hudBadgeFill,
                hudBadgeText,
            },
        }
        hudLine1 = makeText(l1, 13, C.gold, { position = util.vector2(14, 7), autoSize = true })
        hudLine2 = makeText(l2, 11, C.silver, { position = util.vector2(14, 26), autoSize = true })

        hud = ui.create {
            layer = 'KineticArenaStatus',
            type = ui.TYPE.Widget,
            props = { position = util.vector2(16, 12), size = util.vector2(hudW, hudH) },
            content = ui.content {
                solidRect(C.border, 0.85),
                {
                    type = ui.TYPE.Image,
                    props = {
                        resource = whiteTexture,
                        color = C.bg,
                        alpha = 0.80,
                        relativeSize = util.vector2(1, 1),
                        size = util.vector2(-2, -2),
                        position = util.vector2(1, 1),
                    },
                },
                {
                    type = ui.TYPE.Image,
                    props = {
                        resource = whiteTexture,
                        color = C.gold,
                        size = util.vector2(3, hudH - 2),
                        position = util.vector2(1, 1),
                    },
                },
                hudLine1,
                hudLine2,
                badgeBox,
            },
        }
    else
        local dirty = false
        if hudLine1.props.text ~= l1 then hudLine1.props.text = l1; dirty = true end
        if hudLine2.props.text ~= l2 then hudLine2.props.text = l2; dirty = true end
        if hudBadgeText.props.text ~= badgeStr then hudBadgeText.props.text = badgeStr; dirty = true end
        if hudBadgeFill.props.color ~= badgeCol then hudBadgeFill.props.color = badgeCol; dirty = true end
        if dirty then hud:update() end
    end
end

-- Engine & Event Handlers -----------------------------------------------------

return {
    engineHandlers = {
        onFrame = function()
            updateHud()
            if pendingOpenMenu > 0 then
                pendingOpenMenu = pendingOpenMenu - 1
                if (pendingOpenMenu == 0 or (waitForInitialEquip and pendingEquip == nil and pendingOpenMenu <= 10))
                    and not panel then
                    pendingOpenMenu = 0
                    waitForInitialEquip = false
                    openMenu()
                end
            end
        end,
        onUpdate = function(dt)
            if pendingEquip then
                equipTries = equipTries + 1
                if not pendingEquip.equipped then
                    if equipNow(pendingEquip) or equipTries > 40 then pendingEquip.equipped, equipTries = true, 0 end
                elseif readyStance(pendingEquip) or equipTries > 120 then
                    pendingEquip = nil
                end
            end
            if not arenaActive then return end
            local now = core.getRealTime()
            if now >= refillAt then
                refillAt = now + 0.25
                local health = types.Actor.stats.dynamic.health(self)
                if sandboxMode then
                    if selection.cantDie == 1 and health.current < health.base * 0.5 and health.current > 0 then
                        health.current = health.base
                        message = 'Health refilled (Can\'t die: Health refills).'
                    end
                    if selection.endless == 2 then
                        for _, stat in ipairs({
                            types.Actor.stats.dynamic.magicka(self),
                            types.Actor.stats.dynamic.fatigue(self),
                        }) do
                            stat.current = stat.base
                        end
                    end
                elseif inArenaCell and duelSelection.sparringSafety == 1 then
                    if health.current < health.base * 0.5 and health.current > 0 then
                        health.current = health.base
                        message = 'Sparring safety: health refilled.'
                    end
                end
            end
        end,
        onKeyPress = function(key)
            if key.code == input.KEY.F8 then
                if panel then
                    closeMenu()
                elseif sandboxMode or inArenaCell then
                    arenaActive = true
                    openMenu()
                end
            elseif key.code == input.KEY.Escape and panel then
                closeMenu()
            elseif panel and sandboxMode then
                local tabKeys = {
                    [input.KEY._1] = 1,
                    [input.KEY._2] = 2,
                    [input.KEY._3] = 3,
                    [input.KEY._4] = 4,
                }
                local targetTab = tabKeys[key.code]
                if targetTab and activeTab ~= targetTab then
                    activeTab = targetTab
                    playClick()
                    rebuildMenu()
                end
            end
        end,
        onSave = function()
            return {
                sandboxMode = sandboxMode,
                properMode = properMode,
                currentStage = currentStage,
                arenaActive = arenaActive,
                inArenaCell = inArenaCell,
                addedSpells = addedSpells,
                entrySnapshot = entrySnapshot,
            }
        end,
        onLoad = function(dataSaved)
            if not dataSaved then return end
            if dataSaved.sandboxMode ~= nil then sandboxMode = dataSaved.sandboxMode end
            if dataSaved.properMode ~= nil then properMode = dataSaved.properMode end
            if dataSaved.currentStage then currentStage = dataSaved.currentStage end
            arenaActive = dataSaved.arenaActive == true
            inArenaCell = dataSaved.inArenaCell == true
            addedSpells = dataSaved.addedSpells or {}
            entrySnapshot = dataSaved.entrySnapshot
        end,
    },
    eventHandlers = {
        KineticArenaWelcome = function(e)
            if e and e.sandbox ~= nil then sandboxMode = e.sandbox == true else sandboxMode = true end
            if e and e.proper ~= nil then properMode = e.proper == true end
            if e and e.stage then
                currentStage = e.stage
                selection.stage = e.stage
            end
            arenaActive = true
            inArenaCell = true
            loadoutDirty = false
            applySettings()
            core.sendGlobalEvent('KineticArenaArm', selection)
            if e and e.autoOpenMenu then
                activeTab = 1
                waitForInitialEquip = true
                pendingOpenMenu = 18
                message = 'Welcome to Kinetic Arena. Choose a stage or preset, then START FIGHT.'
                print('KINETIC_ARENA PROPER boot: auto-opening Kinetic Arena menu')
            else
                message = 'Welcome to Kinetic Arena. Press F8 for the command menu.'
            end
        end,
        KineticArenaStageChanged = function(e)
            if not e then return end
            if e.stage then
                currentStage = e.stage
                selection.stage = e.stage
                remember()
            end
            status = { alive = 0, total = 0 }
            if e.label then message = 'Stage active: ' .. tostring(e.label) .. '.' end
            if panel then rebuildMenu() end
        end,
        KineticArenaEntered = function(e)
            if e and e.sandbox ~= nil then sandboxMode = e.sandbox == true end
            arenaActive = true
            inArenaCell = true
            if not sandboxMode then
                if not entrySnapshot then entrySnapshot = captureSnapshot() end
                duelSelection.practiceGear = 1
                remember()
                message = 'Duel Arena (Sparring): pick an opponent & START DUEL, or TAKE ME BACK.'
            else
                message = 'Welcome to the Colosseum! Pick opponents & START FIGHT.'
            end
            if e and e.openMenu then
                pendingOpenMenu = 4
            end
        end,
        KineticArenaExited = function(e)
            if e and e.sandbox ~= nil then sandboxMode = e.sandbox == true end
            closeMenu()
            arenaActive = false
            inArenaCell = false
            pendingOpenMenu = 0
            waitForInitialEquip = false
            pendingEquip = nil
            hideHud()
            if not sandboxMode then
                restoreAllFromSnapshot()
            else
                clearAddedSpells()
                for _, stat in ipairs({
                    types.Actor.stats.dynamic.health(self),
                    types.Actor.stats.dynamic.fatigue(self),
                    types.Actor.stats.dynamic.magicka(self),
                }) do
                    stat.current = stat.base
                end
                if debug.isGodMode() and selection.cantDie == 2 then debug.toggleGodMode() end
            end
        end,
        KineticArenaState = function(e)
            if not e then return end
            inArenaCell = e.inArena == true
            if e.sandbox ~= nil then sandboxMode = e.sandbox == true end
        end,
        KineticArenaEquip = function(e)
            if not sandboxMode then return end
            applyTier(e)
            pendingEquip, equipTries = e, 0
            loadoutDirty = false
            message = string.format('Armed: %s%s%s', tostring(e.weapon or 'fists'),
                e.shield and (' + ' .. e.shield) or '', (e.spells and #e.spells > 0)
                    and (' | ' .. tostring(#e.spells) .. ' spells') or '')
        end,
        KineticArenaPracticeGear = function(e)
            if sandboxMode then return end
            clearAddedSpells(e and not e.own and e.spells or nil)
            restoreStatsFromSnapshot(true)
            if not e or e.own then
                pendingEquip = nil
                restoreEquipmentFromSnapshot()
                if entrySnapshot and entrySnapshot.selectedSpell then
                    pcall(types.Actor.setSelectedSpell, self, entrySnapshot.selectedSpell)
                end
                message = 'Using your own gear and stats.'
                return
            end
            local skills = types.NPC.stats.skills
            if e.skill and skills[e.skill] then
                local st = skills[e.skill](self)
                if st.base < 35 then st.base = 35 end
            end
            if e.spells and #e.spells > 0 then
                if skills.destruction then
                    local st = skills.destruction(self)
                    if st.base < 35 then st.base = 35 end
                end
                local mag = types.Actor.stats.dynamic.magicka(self)
                if mag.base < 80 then mag.base = 80 end
                mag.current = mag.base
                local spells = types.Actor.spells(self)
                local addedFirst = false
                for idx, id in ipairs(e.spells) do
                    if spells[id] == nil then
                        local ok = pcall(function() spells:add(id) end)
                        if ok then
                            addedSpells[#addedSpells + 1] = id
                            if idx == 1 then addedFirst = true end
                        end
                    elseif idx == 1 then
                        addedFirst = true
                    end
                end
                if addedFirst then
                    pcall(types.Actor.setSelectedSpell, self, e.spells[1])
                end
            end
            pendingEquip, equipTries = {
                practiceOnly = true,
                style = e.style,
                weapon = e.weapon,
                ammo = e.ammo,
                shield = e.shield,
                spells = e.spells,
            }, 0
            message = 'Practice loadout ready: ' .. tostring(e.label or e.style) .. ' (resets on exit).'
        end,
        KineticArenaStatus = function(s) status = s end,
        KineticArenaMenu = function(open)
            if open then openMenu() else closeMenu() end
        end,
        UiModeChanged = function(change)
            if ownsMode and change.newMode == nil then
                ownsMode = false
                menuGeneration = menuGeneration + 1
                if panel then panel:destroy(); panel = nil end
            end
        end,
    },
}
