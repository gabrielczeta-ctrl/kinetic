local camera = require('openmw.camera')
local interfaces = require('openmw.interfaces')
local nearby = require('openmw.nearby')
local self = require('openmw.self')
local testing = require('testing_util')
local types = require('openmw.types')
local util = require('openmw.util')

-- The fight bench's player (tools\body\analysis\fight_bench.ps1): the scripted
-- opponent of the AI guard. The global script sets its walk each phase
-- (fightMove: forward, side, both -1..1); every frame it faces the guard (the
-- nearest other actor) and holds those controls, as controls set once do not
-- hold. Also a fixed camera (fightCamera) and a refilled health bar.

local move = nil
local refill = nil

local function nearest()
    local best, distance
    for _, actor in ipairs(nearby.actors) do
        if actor.id ~= self.id then
            local d = (actor.position - self.position):length()
            if not distance or d < distance then best, distance = actor, d end
        end
    end
    return best
end

local function configure(data)
    local weapon = types.Actor.inventory(self):find(data.weapon)
    testing.expect(weapon ~= nil, 'FIGHT-01 player has no ' .. tostring(data.weapon))
    types.Actor.setEquipment(self, { [types.Actor.EQUIPMENT_SLOT.CarriedRight] = weapon })
    types.Actor.setStance(self, types.Actor.STANCE.Weapon)
end

local handlers = {}
for name, handler in pairs(testing.localEventHandlers) do handlers[name] = handler end
handlers.fightPlayerConfigure = configure
handlers.fightMove = function(data)
    if data then
        if not move then interfaces.Controls.overrideMovementControls(true) end
        move = { forward = data.forward or 0, side = data.side or 0 }
    else
        move = nil
        self.controls.movement = 0
        self.controls.sideMovement = 0
        interfaces.Controls.overrideMovementControls(false)
    end
end
handlers.fightCamera = function(data)
    if data and data.position then
        camera.setMode(camera.MODE.Static)
        camera.setStaticPosition(data.position)
        camera.setPitch(data.pitch or 0)
        camera.setYaw(data.yaw or 0)
        camera.setFieldOfView(math.rad(50))
    else
        camera.setMode(camera.MODE.ThirdPerson)
        camera.setFieldOfView(math.rad(75))
    end
end
handlers.fightPlayerHealth = function(value) refill = value end

return {
    eventHandlers = handlers,
    engineHandlers = {
        onUpdate = function()
            if refill then
                local health = types.Actor.stats.dynamic.health(self)
                health.base = refill
                health.current = refill
            end
            if not move then return end
            local target = nearest()
            if target then
                local d = target.position - self.position
                if d:length() > 0.001 then
                    self.controls.yawChange = util.normalizeAngle(math.atan2(d.x, d.y) - self.rotation:getYaw())
                end
            end
            self.controls.run = false
            self.controls.movement = move.forward
            self.controls.sideMovement = move.side
        end,
    },
}
