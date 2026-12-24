-- KINETIC DUEL (NET-02): player HUD, F8 Loadout/Appearance menu, stats/equipment application,
-- countdown protection, and R to Ready / Rematch.
local async = require('openmw.async')
local core = require('openmw.core')
local I = require('openmw.interfaces')
local input = require('openmw.input')
local net = require('openmw.kineticnet')
local self = require('openmw.self')
local types = require('openmw.types')
local ui = require('openmw.ui')
local util = require('openmw.util')
local duelData = require('kinetic_duel_data')

local Actor = types.Actor
local Armor = types.Armor
local NPC = types.NPC

local ARMOR_SLOTS = {
    [Armor.TYPE.Helmet] = Actor.EQUIPMENT_SLOT.Helmet,
    [Armor.TYPE.Cuirass] = Actor.EQUIPMENT_SLOT.Cuirass,
    [Armor.TYPE.LPauldron] = Actor.EQUIPMENT_SLOT.LeftPauldron,
    [Armor.TYPE.RPauldron] = Actor.EQUIPMENT_SLOT.RightPauldron,
    [Armor.TYPE.Greaves] = Actor.EQUIPMENT_SLOT.Greaves,
    [Armor.TYPE.Boots] = Actor.EQUIPMENT_SLOT.Boots,
    [Armor.TYPE.LGauntlet] = Actor.EQUIPMENT_SLOT.LeftGauntlet,
    [Armor.TYPE.RGauntlet] = Actor.EQUIPMENT_SLOT.RightGauntlet,
    [Armor.TYPE.LBracer] = Actor.EQUIPMENT_SLOT.LeftGauntlet,
    [Armor.TYPE.RBracer] = Actor.EQUIPMENT_SLOT.RightGauntlet,
    [Armor.TYPE.Shield] = Actor.EQUIPMENT_SLOT.CarriedLeft,
}

local match = {
    phase = 'lobby',
    round = 0,
    bestOf = net.bestOf(),
    winsNeeded = math.floor(net.bestOf() / 2) + 1,
    score = { mine = 0, theirs = 0 },
    myReady = false,
    theirReady = false,
    tierIdx = net.tier(),
    magicAllowed = net.magicAllowed(),
}

local sel = duelData.parseInitialLoadout(net.initialLoadout())
local currentStyle = duelData.styles[sel.style] or duelData.styles[1]
local currentArmor = duelData.armors[sel.armor] or duelData.armors[3]
local opponentStyleLabel = ''
local opponentHealth
local banner = ''
local bannerUntil = 0
local countdownEnd = 0
local downSent = false
local healthSent = 0
local healthSentText = ''
local healthRepeat = 0
local lastHealth
local hitDamageSeen = 0
local pauseOff = false
local grantedSpells = {}

local hudEl
local menuEl
local menuOpen = false
local botNext = 0
local botRelease = false

local function applyStats(tierIdx, style, armor)
    local tier = duelData.tiers[tierIdx] or duelData.tiers[3]
    for name, value in pairs(tier.attributes) do
        NPC.stats.attributes[name](self).base = value
    end
    local skills = duelData.skillsFor(tier, style or currentStyle, armor or currentArmor)
    for name, value in pairs(skills) do
        if NPC.stats.skills[name] then
            NPC.stats.skills[name](self).base = value
        end
    end
    Actor.stats.dynamic.health(self).base = tier.health
    Actor.stats.dynamic.magicka(self).base = tier.magicka
    Actor.stats.dynamic.fatigue(self).base = tier.fatigue
end

-- Burning, poison or paralysis from the last round must not go on into the
-- next one, nor kill the fighter who is already down.
local function endSpellEffects()
    local active = Actor.activeSpells(self)
    local ids = {}
    for _, spell in pairs(active) do
        if spell.temporary then ids[#ids + 1] = spell.activeSpellId end
    end
    for _, id in ipairs(ids) do pcall(function() active:remove(id) end) end
end

local function underSpell()
    for _, spell in pairs(Actor.activeSpells(self)) do
        if spell.temporary then return true end
    end
    return false
end

local function restoreVitals(tierIdx)
    endSpellEffects()
    applyStats(tierIdx or match.tierIdx, currentStyle, currentArmor)
    for _, name in ipairs({ 'health', 'fatigue', 'magicka' }) do
        local stat = Actor.stats.dynamic[name](self)
        stat.current = stat.base
    end
    downSent = false
    lastHealth = nil
    hitDamageSeen = 0
end

local function applyLoadout(payload)
    if payload.sel then sel = payload.sel end
    currentStyle = duelData.styles[sel.style] or duelData.styles[1]
    currentArmor = duelData.armors[sel.armor] or duelData.armors[3]
    applyStats(payload.tierIdx or match.tierIdx, currentStyle, currentArmor)
    restoreVitals(payload.tierIdx or match.tierIdx)

    local inv = Actor.inventory(self)
    local eq = {}
    if payload.weapon then
        local w = inv:find(payload.weapon)
        if w then eq[Actor.EQUIPMENT_SLOT.CarriedRight] = w end
    end
    if payload.ammo then
        local a = inv:find(payload.ammo)
        if a then eq[Actor.EQUIPMENT_SLOT.Ammunition] = a end
    end
    if payload.shield then
        local s = inv:find(payload.shield)
        if s then eq[Actor.EQUIPMENT_SLOT.CarriedLeft] = s end
    end
    for _, id in ipairs(payload.equip or {}) do
        local item = inv:find(id)
        if item and Armor.objectIsInstance(item) then
            local slot = ARMOR_SLOTS[Armor.record(item).type]
            if slot then eq[slot] = item end
        end
    end
    for _, item in ipairs(inv:getAll()) do
        if types.Clothing.objectIsInstance(item) then
            local t = types.Clothing.record(item).type
            if t == types.Clothing.TYPE.Shirt then eq[Actor.EQUIPMENT_SLOT.Shirt] = item
            elseif t == types.Clothing.TYPE.Pants then eq[Actor.EQUIPMENT_SLOT.Pants] = item
            elseif t == types.Clothing.TYPE.Shoes and not eq[Actor.EQUIPMENT_SLOT.Boots] then
                eq[Actor.EQUIPMENT_SLOT.Boots] = item
            end
        end
    end
    Actor.setEquipment(self, eq)

    -- Replace duel spells cleanly
    local spells = Actor.spells(self)
    for _, oldId in ipairs(grantedSpells) do pcall(function() spells:remove(oldId) end) end
    grantedSpells = {}
    for _, spId in ipairs(payload.spells or {}) do
        if pcall(function() spells:add(spId) end) then
            grantedSpells[#grantedSpells + 1] = spId
        end
    end
    if grantedSpells[1] then
        pcall(function() Actor.setSelectedSpell(self, grantedSpells[1]) end)
    end

    local desired = payload.stance == 'spell' and Actor.STANCE.Spell or Actor.STANCE.Weapon
    async:newUnsavableSimulationTimer(0.2, function()
        Actor.setStance(self, desired)
    end)
end

local function modeTag()
    local m = net.mode()
    if m == 'punched' then return 'DIRECT-P2P'
    elseif m == 'relay' then return 'RELAY'
    else return 'DIRECT' end
end

local function buildHudText()
    local st = net.state()
    if st == 'waiting' then
        return string.format('KINETIC DUEL [%s] — Waiting for opponent (%s)\nF8: Loadout', modeTag(), net.endpoint())
    elseif st == 'connecting' then
        return string.format('KINETIC DUEL [%s] — Connecting to %s…', modeTag(), net.endpoint())
    elseif st == 'lost' then
        return 'KINETIC DUEL — Opponent disconnected (waiting / reconnecting…)'
    elseif st ~= 'connected' then
        return 'KINETIC DUEL — Not connected: ' .. (net.lastError() or '')
    end

    local theirName = duelData.cleanName(net.remoteName())
    if match.versionOk == false then
        return string.format('KINETIC DUEL — %s has another KINETIC version.\nBoth need the same download to fight.',
            theirName)
    end

    local ping = net.ping()
    local pingStr = ping >= 0 and string.format(' · %d ms [%s]', math.floor(ping + 0.5), modeTag()) or ''
    local oppHp = opponentHealth
        and string.format(' · Opp HP %d/%d', math.floor(opponentHealth.current + 0.5), math.floor(opponentHealth.base + 0.5))
        or ''
    local header = string.format('%s  %d — %d  %s   (Bo%d)%s%s',
        net.localName(), match.score.mine, match.score.theirs, theirName, match.bestOf, oppHp, pingStr)

    local sub = ''
    if match.phase == 'lobby' then
        local myR = match.myReady and 'READY' or 'Not Ready'
        local thR = match.theirReady and 'READY' or 'Not Ready'
        sub = string.format('\nYou (%s): %s   |   %s%s: %s\n[F8] Loadout & Appearance   ·   [R] Ready Up',
            currentStyle.label, myR, theirName,
            opponentStyleLabel ~= '' and (' (' .. opponentStyleLabel .. ')') or '', thR)
    elseif match.phase == 'countdown' then
        local rem = math.max(1, math.ceil(countdownEnd - core.getRealTime()))
        sub = string.format('\n\nROUND %d — FIGHT IN %d…', match.round, rem)
    elseif match.phase == 'match_over' then
        local myR = match.myReady and 'Waiting for opponent…' or 'Press [R] for Rematch · [F8] Change Loadout'
        sub = '\n' .. banner .. '\n' .. myR
    elseif banner ~= '' and core.getRealTime() < bannerUntil then
        sub = '\n\n' .. banner
    end
    return header .. sub
end

local function drawHud()
    local text = buildHudText()
    if hudEl then
        hudEl.layout.props.text = text
        hudEl:update()
        return
    end
    hudEl = ui.create({
        layer = 'HUD',
        type = ui.TYPE.Text,
        props = {
            relativePosition = util.vector2(0.5, 0.02),
            anchor = util.vector2(0.5, 0),
            text = text,
            textSize = 20,
            textColor = util.color.rgb(0.96, 0.86, 0.56),
            textShadow = true,
            textAlignH = ui.ALIGNMENT.Center,
            multiline = true,
        },
    })
end

local function closeMenu()
    if menuEl then
        menuEl:destroy()
        menuEl = nil
    end
    menuOpen = false
    I.UI.setMode()
end

local function openMenu()
    if menuEl then menuEl:destroy(); menuEl = nil end
    menuOpen = true
    I.UI.setMode('Interface', { windows = {} })

    local function cycleRow(label, valueText, onClick)
        return {
            type = ui.TYPE.Flex,
            props = { horizontal = true, arrange = ui.ALIGNMENT.Center },
            events = { mouseClick = async:callback(onClick) },
            content = ui.content({
                {
                    type = ui.TYPE.Text,
                    props = {
                        text = string.format('  %-14s  [ %s ]  ', label, valueText),
                        textSize = 18,
                        textColor = util.color.rgb(0.95, 0.92, 0.85),
                    },
                },
            }),
        }
    end

    local styleLabel = (duelData.styles[sel.style] or duelData.styles[1]).label
    local armorLabel = (duelData.armors[sel.armor] or duelData.armors[1]).label
    local matLabel = duelData.materialLabels[sel.material] or 'By Tier'
    local appLabel = (duelData.appearances[sel.appearance] or duelData.appearances[1]).label

    local function applyAndRedraw()
        core.sendGlobalEvent('KineticDuelSelectLoadout', sel)
        openMenu()
    end

    menuEl = ui.create({
        layer = 'Windows',
        type = ui.TYPE.Container,
        template = I.MWUI.templates.boxSolidThick,
        props = {
            relativePosition = util.vector2(0.5, 0.5),
            anchor = util.vector2(0.5, 0.5),
        },
        content = ui.content({
            {
                type = ui.TYPE.Flex,
                props = { horizontal = false, arrange = ui.ALIGNMENT.Center },
                content = ui.content({
                    {
                        type = ui.TYPE.Text,
                        props = {
                            text = '  KINETIC DUEL — LOADOUT & APPEARANCE  ',
                            textSize = 22,
                            textColor = util.color.rgb(0.96, 0.82, 0.42),
                        },
                    },
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 12) } },
                    cycleRow('Playstyle', styleLabel, function()
                        sel.style = (sel.style % #duelData.styles) + 1
                        applyAndRedraw()
                    end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 8) } },
                    cycleRow('Armor', armorLabel, function()
                        sel.armor = (sel.armor % #duelData.armors) + 1
                        applyAndRedraw()
                    end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 8) } },
                    cycleRow('Material', matLabel, function()
                        sel.material = (sel.material % #duelData.materialLabels) + 1
                        applyAndRedraw()
                    end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 8) } },
                    cycleRow('Appearance', appLabel, function()
                        sel.appearance = (sel.appearance % #duelData.appearances) + 1
                        applyAndRedraw()
                    end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 14) } },
                    cycleRow('Action', match.myReady and 'CANCEL READY' or 'READY UP (R)', function()
                        core.sendGlobalEvent('KineticDuelToggleReady', {})
                        closeMenu()
                    end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 8) } },
                    cycleRow('Close', 'F8 / Click', function() closeMenu() end),
                    { type = ui.TYPE.Widget, props = { size = util.vector2(10, 8) } },
                }),
            },
        }),
    })
end

-- Damage clamp: immune outside 'fighting' phase, and never fatally kills (ends round at 1 HP).
I.Combat.addOnHitHandler(function(attack)
    if net.state() == 'off' or not attack.damage or not attack.damage.health then return end
    if match.phase ~= 'fighting' then
        attack.damage.health = 0
        return
    end
    local health = Actor.stats.dynamic.health(self)
    -- The number may come from the other game: only a real, positive one costs health.
    local damage = attack.damage.health
    if not (damage > 0) then damage = 0 end
    -- The combat script pays at least 1 for a blow that costs anything, so
    -- below 2 health nothing more is taken (that is a knockdown already).
    local allowed = health.current - 1
    attack.damage.health = allowed >= 1 and math.min(damage, allowed) or 0
    -- One player's difficulty setting must not change the blows of a duel.
    attack.ignoreDifficulty = true
    hitDamageSeen = hitDamageSeen + attack.damage.health
end)

local function onKeyPress(key)
    if net.state() == 'off' then return end
    if key.code == input.KEY.F8 then
        if menuOpen then
            closeMenu()
        elseif match.phase ~= 'fighting' then
            openMenu()
        end
    elseif key.code == input.KEY.R and not menuOpen then
        if match.phase == 'lobby' or match.phase == 'match_over' then
            core.sendGlobalEvent('KineticDuelToggleReady', {})
        end
    elseif key.code == input.KEY.Escape and menuOpen then
        closeMenu()
    end
end

local function onUpdate()
    if net.state() == 'off' then return end
    if not pauseOff then
        -- The other player's game does not stop: an open menu must not freeze this one.
        pauseOff = true
        for _, mode in pairs(I.UI.MODE) do I.UI.setPauseOnMode(mode, false) end
    end
    drawHud()
    if net.state() ~= 'connected' then return end

    local health = Actor.stats.dynamic.health(self)
    -- Blows stop at 1 health (the hit handler above). Spell effects drain
    -- health outside it and would really kill: the round ends before the
    -- frame that would do it.
    local spellDrain = lastHealth and underSpell() and math.max(0, lastHealth - health.current - hitDamageSeen) or 0
    lastHealth = health.current
    hitDamageSeen = 0
    if match.phase == 'fighting' and not downSent and health.current < 2 + spellDrain * 1.5 then
        downSent = true
        endSpellEffects()
        health.current = math.max(1, health.current)
        core.sendGlobalEvent('KineticDuelDown', {})
    end

    if core.getRealTime() >= healthSent then
        local text = string.format('hp|%.1f|%.1f', health.current, health.base)
        healthSent = core.getRealTime() + 0.2
        if text ~= healthSentText or core.getRealTime() >= healthRepeat then
            healthSentText = text
            healthRepeat = core.getRealTime() + 1
            net.send(text)
        end
    end

    if net.bot() and match.phase == 'fighting' and Actor.getStance(self) == Actor.STANCE.Weapon then
        if botRelease then
            net.click(false)
            botRelease = false
        elseif core.getRealTime() >= botNext then
            botNext = core.getRealTime() + 2
            net.click(true)
            botRelease = true
        end
    end
end

return {
    engineHandlers = {
        onUpdate = onUpdate,
        onKeyPress = onKeyPress,
    },
    eventHandlers = {
        KineticDuelApplyLoadout = applyLoadout,
        KineticDuelRestore = function(data) restoreVitals(data.tierIdx) end,
        KineticDuelOpponentHealth = function(data) opponentHealth = data end,
        KineticDuelOpponentLoadout = function(data) opponentStyleLabel = data.styleLabel or '' end,
        KineticDuelState = function(data)
            local prevPhase = match.phase
            match = data
            if data.phase == 'countdown' then
                if menuOpen then closeMenu() end
                countdownEnd = core.getRealTime() + (data.countdown or 3)
                banner = ''
            elseif data.phase == 'fighting' and prevPhase ~= 'fighting' then
                if menuOpen then closeMenu() end
                banner = 'FIGHT!'
                bannerUntil = core.getRealTime() + 1.4
            elseif data.phase == 'round_over' then
                banner = data.roundDraw and 'BOTH DOWN — ROUND AGAIN' or data.roundWon and 'ROUND WON!' or 'ROUND LOST!'
                bannerUntil = core.getRealTime() + 4.0
            elseif data.phase == 'match_over' then
                banner = data.matchWon and '=== VICTORY! ===' or '=== DEFEAT ==='
                bannerUntil = core.getRealTime() + 60.0
            end
        end,
    },
}
