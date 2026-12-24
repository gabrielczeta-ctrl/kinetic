-- KINETIC DUEL (NET-02): opponent puppet controller.
-- Replays remote poses while dynamically equipping the opponent's synced armor,
-- shield, weapon, ammo, and stance so physical bodies match 1-for-1.
local core = require('openmw.core')
local self = require('openmw.self')
local types = require('openmw.types')

local Actor = types.Actor
local Armor = types.Armor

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

local gear = { weapon = 'steel longsword', shield = nil, ammo = nil, equip = {}, stance = 'weapon' }
local stage = 0
local ticks = 0
local desiredStance = Actor.STANCE.Weapon
-- The opponent's own game says how much health is left; nothing that lands on
-- this copy here (a spell, a bleeding punch) may wound or kill it.
local told = { current = 1000, base = 1000 }

local function holdHealth()
    local health = Actor.stats.dynamic.health(self)
    if health.base ~= told.base then health.base = told.base end
    if health.current ~= told.current then health.current = told.current end
end

local function applyGear()
    local inv = Actor.inventory(self)
    local eq = {}
    if gear.weapon then
        local w = inv:find(gear.weapon)
        if w then eq[Actor.EQUIPMENT_SLOT.CarriedRight] = w end
    end
    if gear.ammo then
        local a = inv:find(gear.ammo)
        if a then eq[Actor.EQUIPMENT_SLOT.Ammunition] = a end
    end
    if gear.shield then
        local s = inv:find(gear.shield)
        if s then eq[Actor.EQUIPMENT_SLOT.CarriedLeft] = s end
    end
    for _, id in ipairs(gear.equip or {}) do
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
    desiredStance = gear.stance == 'spell' and Actor.STANCE.Spell or Actor.STANCE.Weapon
    stage = 1
    ticks = 0
end

local function onUpdate()
    self.controls.movement = 0
    self.controls.sideMovement = 0
    self.controls.use = 0
    holdHealth()
    if stage == 0 then
        self:enableAI(false)
        applyGear()
    elseif stage == 1 then
        Actor.setStance(self, desiredStance)
        ticks = ticks + 1
        if Actor.getStance(self) == desiredStance and ticks > 24 then
            stage = 2
            core.sendGlobalEvent('KineticDuelPuppetReady', { actor = self.object })
        elseif ticks > 75 then
            stage = 2
            core.sendGlobalEvent('KineticDuelPuppetReady', { actor = self.object })
        end
    elseif Actor.getStance(self) ~= desiredStance then
        Actor.setStance(self, desiredStance)
    end
end

return {
    engineHandlers = {
        onInit = function(initData)
            if initData then gear = initData end
        end,
        onUpdate = onUpdate,
    },
    eventHandlers = {
        KineticDuelPuppetGear = function(newGear)
            gear = newGear or gear
            stage = 0
            ticks = 0
        end,
        KineticDuelPuppetHealth = function(data)
            told.base = math.max(1, data.base or told.base)
            told.current = math.max(1, data.current or told.current)
        end,
    },
}
