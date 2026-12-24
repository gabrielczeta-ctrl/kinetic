local camera = require('openmw.camera')
local self = require('openmw.self')
local testing = require('testing_util')
local types = require('openmw.types')

-- The reaction bench's player: a fixed side-on camera and a full health bar.
local handlers = {}
for name, handler in pairs(testing.localEventHandlers) do handlers[name] = handler end
handlers.benchCamera = function(data)
    if data.position then
        camera.setMode(camera.MODE.Static)
        camera.setStaticPosition(data.position)
        camera.setPitch(data.pitch or 0)
        camera.setYaw(data.yaw or 0)
        camera.setFieldOfView(math.rad(45))
    else
        camera.setMode(camera.MODE.ThirdPerson)
        camera.setFieldOfView(math.rad(75))
    end
end
local refill = nil
handlers.benchPlayerHealth = function(value) refill = value end

return {
    eventHandlers = handlers,
    engineHandlers = {
        onUpdate = function()
            if refill then
                local health = types.Actor.stats.dynamic.health(self)
                health.base = refill
                health.current = refill
            end
        end,
    },
}
