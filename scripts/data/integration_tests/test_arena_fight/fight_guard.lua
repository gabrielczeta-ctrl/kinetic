local core = require('openmw.core')
local types = require('openmw.types')
local self = require('openmw.self')

-- The fight bench's guard: equips its weapon, takes the weapon stance and
-- leaves the fighting to the ordinary AI (a copy of test_duel's duelist.lua,
-- trimmed). Objects created at run time do not get omw/combat/local.lua, so
-- its Hit handler is repeated here (else the player's blows apply nothing).

local function configure(data)
    local weapon = types.Actor.inventory(self):find(data.weapon)
    if weapon then
        local equipment = types.Actor.getEquipment(self)
        equipment[types.Actor.EQUIPMENT_SLOT.CarriedRight] = weapon
        local shield = data.shield and types.Actor.inventory(self):find(data.shield)
        if shield then equipment[types.Actor.EQUIPMENT_SLOT.CarriedLeft] = shield end
        types.Actor.setEquipment(self, equipment)
    end
    types.Actor.setStance(self, types.Actor.STANCE.Weapon)
    if data.health then
        local health = types.Actor.stats.dynamic.health(self)
        health.base = data.health
        health.current = data.health
    end
end

return {
    eventHandlers = {
        fightGuardConfigure = configure,
        Hit = function(data)
            if data and data.successful and data.damage and (data.damage.health or 0) > 0 then
                print(string.format('FIGHT_GUARD_HIT damage=%.2f', data.damage.health))
                core.sound.playSound3d('Health Damage', self)
            end
            types.Actor._onHit(self, data)
        end,
    },
}
