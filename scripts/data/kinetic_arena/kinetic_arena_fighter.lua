-- KINETIC test arena, one opponent: takes its level (or keeps its game
-- record), wears and holds its loadout (for NPCs), learns its spells, and then
-- fights the player to the end - or, as a training dummy, stands still.
-- Supports both NPCs and Creatures (beasts, undead, Daedra, Dwemer constructs).
local I = require('openmw.interfaces')
local self = require('openmw.self')
local types = require('openmw.types')

local config
local equipped, started = false, false
local tries = 0
local holdStance = 0 -- a training dummy keeps its weapon drawn this many updates

local function isCreature()
    return (config and config.isCreature) or types.Creature.objectIsInstance(self)
end

local function applyStats(c)
    if isCreature() then
        -- Creatures keep their authentic Morrowind stats, natural attacks,
        -- spells, and iconic weapons/shields (Skeletons, Dremora, Golden Saints).
        for name, value in pairs({ fight = 100, flee = 0, alarm = 0 }) do
            pcall(function() types.Actor.stats.ai[name](self).base = value end)
        end
        return
    end
    local skills = types.NPC.stats.skills
    local tier = c.tier
    if tier then
        pcall(function() types.Actor.stats.level(self).current = tier.level end)
        for name, value in pairs(tier.attributes) do types.Actor.stats.attributes[name](self).base = value end
        for name, value in pairs(c.skills or {}) do
            if skills[name] then skills[name](self).base = value end
        end
        local a = tier.attributes
        local health = types.Actor.stats.dynamic.health(self)
        health.base, health.current = tier.health, tier.health
        local fatigue = types.Actor.stats.dynamic.fatigue(self)
        fatigue.base = a.strength + a.willpower + a.agility + a.endurance
        fatigue.current = fatigue.base
        local magicka = types.Actor.stats.dynamic.magicka(self)
        magicka.base, magicka.current = tier.magicka, tier.magicka
    else
        -- Its own record: its best weapon skill goes on the weapon it holds.
        local best = 0
        for _, name in ipairs({ 'longblade', 'shortblade', 'bluntweapon', 'axe', 'spear', 'handtohand' }) do
            best = math.max(best, skills[name](self).base)
        end
        if c.skill and skills[c.skill] then skills[c.skill](self).base = math.max(best, skills[c.skill](self).base) end
    end
    for name, value in pairs({ fight = 100, flee = 0, alarm = 0 }) do
        pcall(function() types.Actor.stats.ai[name](self).base = value end)
    end
    local spells = types.Actor.spells(self)
    for _, id in ipairs(c.spells or {}) do pcall(function() spells:add(id) end) end
    if c.spells and c.spells[1] then pcall(types.Actor.setSelectedSpell, self, c.spells[1]) end
end

local function equip()
    if isCreature() then
        -- Armed creatures (Skeletons, Dremora, Golden Saints) equip their own
        -- native weapons automatically; beasts don't use equipment slots.
        return true
    end
    local inventory = types.Actor.inventory(self)
    local S = types.Actor.EQUIPMENT_SLOT
    local slots = {}
    if config.weapon then slots[S.CarriedRight] = inventory:find(config.weapon) end
    if config.ammo then slots[S.Ammunition] = inventory:find(config.ammo) end
    if config.shield then slots[S.CarriedLeft] = inventory:find(config.shield) end
    local A = types.Armor.TYPE
    local slotOf = { [A.Helmet] = S.Helmet, [A.Cuirass] = S.Cuirass, [A.LPauldron] = S.LeftPauldron,
        [A.RPauldron] = S.RightPauldron, [A.Greaves] = S.Greaves, [A.Boots] = S.Boots,
        [A.LGauntlet] = S.LeftGauntlet, [A.RGauntlet] = S.RightGauntlet, [A.LBracer] = S.LeftGauntlet,
        [A.RBracer] = S.RightGauntlet }
    for _, id in ipairs(config.equip or {}) do
        local item = inventory:find(id)
        if item then
            local slot = slotOf[types.Armor.record(item).type]
            if slot then slots[slot] = item end
        end
    end
    -- Clothes for an unarmored fighter.
    for _, item in ipairs(inventory:getAll(types.Clothing)) do
        local C = types.Clothing.TYPE
        local slot = ({ [C.Shirt] = S.Shirt, [C.Pants] = S.Pants, [C.Shoes] = S.Boots })[types.Clothing.record(item).type]
        if slot and not slots[slot] then slots[slot] = item end
    end
    types.Actor.setEquipment(self, slots)
    if config.weapon or config.style == 'fists' then
        types.Actor.setStance(self, types.Actor.STANCE.Weapon)
    end
    local held = types.Actor.getEquipment(self, S.CarriedRight)
    return (not config.weapon and not held) or (held ~= nil and held.recordId == config.weapon)
end

return {
    engineHandlers = {
        onInit = function(data)
            config = data
            applyStats(data)
            if isCreature() then
                print(string.format('KINETIC_ARENA CREATURE %s level %d health %d magicka %d %s',
                    tostring(self.recordId), types.Actor.stats.level(self).current,
                    types.Actor.stats.dynamic.health(self).base, types.Actor.stats.dynamic.magicka(self).base,
                    data.fights and 'fights' or 'training dummy'))
            else
                print(string.format('KINETIC_ARENA FIGHTER %s level %d %s %d health %d magicka %d spells %d %s',
                    tostring(self.recordId), types.Actor.stats.level(self).current, tostring(data.skill),
                    data.skill and types.NPC.stats.skills[data.skill] and types.NPC.stats.skills[data.skill](self).base or 0,
                    types.Actor.stats.dynamic.health(self).base, types.Actor.stats.dynamic.magicka(self).base,
                    #(data.spells or {}), data.fights and 'fights' or 'training dummy'))
            end
        end,
        onUpdate = function()
            if not config then return end
            if started then
                -- With its AI off nothing draws the weapon again: a training
                -- dummy that sheathed it (the arena check, 11-26) could not
                -- show a guard or a clash.
                if holdStance > 0 then
                    holdStance = holdStance - 1
                    if not isCreature() and (config.weapon or config.style == 'fists')
                        and types.Actor.getStance(self) ~= types.Actor.STANCE.Weapon then
                        types.Actor.setStance(self, types.Actor.STANCE.Weapon)
                    end
                end
                return
            end
            if not equipped then
                tries = tries + 1
                equipped = equip() or tries > 30
                return
            end
            started = true
            if config.fights and config.player and config.player:isValid() then
                I.AI.startPackage({ type = 'Combat', target = config.player })
            else
                self:enableAI(false)
                holdStance = 600
            end
        end,
    },
}
