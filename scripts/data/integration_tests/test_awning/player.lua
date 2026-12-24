local camera = require('openmw.camera')
local core = require('openmw.core')
local nearby = require('openmw.nearby')
local self = require('openmw.self')
local testing = require('testing_util')
local types = require('openmw.types')
local util = require('openmw.util')
local I = require('openmw.interfaces')
local handlers = {}
for name, handler in pairs(testing.localEventHandlers) do handlers[name] = handler end
-- Every surface under a grid that slopes 30 to 75 degrees or faces down, with the normal a ray from above reads.
handlers.awningScan = function(data)
    local found = {}
    for x = data.x0, data.x1, data.step do
        for y = data.y0, data.y1, data.step do
            local z = data.top
            for _ = 1, 6 do
                local hit = nearby.castRay(util.vector3(x, y, z), util.vector3(x, y, data.bottom),
                    { collisionType = nearby.COLLISION_TYPE.World, ignore = self })
                if not hit.hit then break end
                local n = hit.hitNormal
                if n.z < 0.866 and (n.z > 0.25 or n.z < -0.25) then
                    found[#found + 1] = { x = x, y = y, z = hit.hitPos.z, nz = n.z, nx = n.x, ny = n.y }
                end
                z = hit.hitPos.z - 4
            end
        end
    end
    core.sendGlobalEvent('awningFound', found)
end
handlers.awningFatigue = function(data)
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    fatigue.current = data.value or fatigue.base
end
handlers.awningHealth = function(data)
    local health = types.Actor.stats.dynamic.health(self)
    health.base, health.current = data.value, data.value
end
local ownSpeed, ownAthletics
handlers.awningSprint = function(value)
    local speed = types.Actor.stats.attributes.speed(self)
    local athletics = types.NPC.stats.skills.athletics(self)
    ownSpeed = ownSpeed or speed.base
    ownAthletics = ownAthletics or athletics.base
    speed.base = value or ownSpeed
    athletics.base = value or ownAthletics
end
handlers.awningSpeedStats = function(data)
    local speed = types.Actor.stats.attributes.speed(self)
    local athletics = types.NPC.stats.skills.athletics(self)
    ownSpeed = ownSpeed or speed.base
    ownAthletics = ownAthletics or athletics.base
    if not data then
        speed.base = ownSpeed
        athletics.base = ownAthletics
    else
        speed.base = data.speed or ownSpeed
        athletics.base = data.athletics or ownAthletics
        if data.strength then
            types.Actor.stats.attributes.strength(self).base = data.strength
        end
    end
end
handlers.acrobatStats = function(data)
    types.NPC.stats.skills.acrobatics(self).base = data.acrobatics
    types.Actor.stats.attributes.agility(self).base = data.agility
end
-- A fixed camera at a point, looking at another.
handlers.filmCamera = function(data)
    local look = data.at - data.from
    camera.setMode(camera.MODE.Static)
    camera.setStaticPosition(data.from)
    camera.setYaw(math.atan2(look.x, look.y))
    camera.setPitch(math.atan2(-look.z, math.sqrt(look.x * look.x + look.y * look.y)))
end
handlers.awningCamera = function(data)
    if data and data.thirdPerson then
        camera.setMode(camera.MODE.ThirdPerson)
        camera.setPreferredThirdPersonDistance(data.distance or 260)
        camera.setPitch(data.pitch or 0.22)
    else
        camera.setMode(camera.MODE.FirstPerson)
    end
end
-- A scroll with a harmful touch effect, ready in the hand; the body then walks when told.
local walk, side, runOverride, jump, yawRate, yawActive = 0, 0, nil, false, 0, false
handlers.touchReady = function(data)
    local item = types.Actor.inventory(self):find(data.item)
    types.Actor.setSelectedEnchantedItem(self, item)
    types.Actor.setStance(self, types.Actor.STANCE.Spell)
end
handlers.targetSpellReady = function(data)
    for _, skill in ipairs({ 'destruction', 'restoration', 'alteration', 'illusion', 'mysticism', 'conjuration' }) do
        types.NPC.stats.skills[skill](self).base = 100
    end
    types.Actor.stats.attributes.willpower(self).base = 100
    types.Actor.stats.attributes.luck(self).base = 100
    local magicka = types.Actor.stats.dynamic.magicka(self)
    magicka.base, magicka.current = 500, 500
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    fatigue.current = fatigue.base
    types.Actor.spells(self):add(data.spell)
    types.Actor.setSelectedSpell(self, data.spell)
    types.Actor.setStance(self, types.Actor.STANCE.Spell)
end
handlers.touchWalk = function(data)
    walk, side = data.value or 0, data.side or 0
    runOverride = data.run
    jump = data.jump == true
    if data.yawRate == false then
        yawRate, yawActive = 0, false
        self.controls.yawChange = 0
    elseif data.yawRate ~= nil then
        yawRate, yawActive = data.yawRate, true
    end
end
handlers.threatArm = function(data)
    local equipment = types.Actor.getEquipment(self)
    equipment[types.Actor.EQUIPMENT_SLOT.CarriedRight] = types.Actor.inventory(self):find(data.weapon)
    equipment[types.Actor.EQUIPMENT_SLOT.CarriedLeft] = nil
    types.Actor.setEquipment(self, equipment)
    if data.skills then
        for skill, val in pairs(data.skills) do
            types.NPC.stats.skills[skill](self).base = val
        end
    end
    types.Actor.setStance(self, types.Actor.STANCE.Weapon)
end
handlers.questEquip = function(data)
    local equipment = types.Actor.getEquipment(self)
    if data.weapon ~= nil then
        equipment[types.Actor.EQUIPMENT_SLOT.CarriedRight] = data.weapon and types.Actor.inventory(self):find(data.weapon) or nil
    end
    if data.clearLeft then
        equipment[types.Actor.EQUIPMENT_SLOT.CarriedLeft] = nil
    end
    if data.rightGauntlet ~= nil then
        equipment[types.Actor.EQUIPMENT_SLOT.RightGauntlet] = data.rightGauntlet and types.Actor.inventory(self):find(data.rightGauntlet) or nil
    end
    types.Actor.setEquipment(self, equipment)
    if data.skills then
        for skill, val in pairs(data.skills) do
            types.NPC.stats.skills[skill](self).base = val
        end
    end
    if data.attributes then
        for attr, val in pairs(data.attributes) do
            types.Actor.stats.attributes[attr](self).base = val
        end
    end
    if data.level then
        types.Actor.stats.level(self).current = data.level
    end
    if data.stance ~= false then
        types.Actor.setStance(self, types.Actor.STANCE.Weapon)
    end
end
local mqCloseMenus = false
handlers.mqCloseMenus = function(on) mqCloseMenus = on == true end
handlers.mqClearUI = function()
    if I.UI.getMode() ~= nil then
        print('MQ_UI_CLOSE mode=' .. tostring(I.UI.getMode()))
        I.UI.setMode()
    end
end
handlers.mqFindPath = function(data)
    local dest = util.vector3(data.x, data.y, data.z)
    local status, path = nearby.findPath(self.position, dest, { destinationTolerance = data.tol or 30 })
    local pts = {}
    if path then
        for i, p in ipairs(path) do
            pts[i] = { x = p.x, y = p.y, z = p.z }
        end
    end
    core.sendGlobalEvent('mqPathResult', { status = tostring(status), points = pts })
end
handlers.mqCheckState = function()
    local spells = {}
    for _, sp in ipairs(types.Actor.spells(self)) do
        spells[#spells + 1] = sp.id
    end
    local active = {}
    for _, asp in pairs(types.Actor.activeSpells(self)) do
        active[#active + 1] = tostring(asp.id) .. ':' .. tostring(asp.name)
    end
    core.sendGlobalEvent('mqStateResult', {
        uiMode = I.UI.getMode() and tostring(I.UI.getMode()) or 'none',
        level = types.Actor.stats.level(self).current,
        spells = spells,
        activeSpells = active,
    })
end
handlers.questCamera = function(data)
    if data.thirdPerson then
        camera.setMode(camera.MODE.ThirdPerson)
        camera.setPreferredThirdPersonDistance(data.distance or 260)
    else
        camera.setMode(camera.MODE.FirstPerson)
    end
    if data.pitch ~= nil then camera.setPitch(data.pitch) end
    if data.yaw ~= nil then camera.setYaw(data.yaw) end
end
handlers.questScanGround = function(data)
    local results = {}
    local cx, cy, cz = data.cx, data.cy, data.cz
    local nAng = data.angles or 16
    for _, r in ipairs(data.radii or { 40, 60, 80, 100, 120, 150, 190 }) do
        for i = 0, nAng - 1 do
            local ang = (i / nAng) * 2 * math.pi
            local x = cx + r * math.sin(ang)
            local y = cy + r * math.cos(ang)
            local hit = nearby.castRay(util.vector3(x, y, cz + 250), util.vector3(x, y, cz - 700),
                { collisionType = nearby.COLLISION_TYPE.World, ignore = self })
            if hit.hit then
                results[#results + 1] = {
                    r = r, deg = math.floor(math.deg(ang) + 0.5),
                    x = x, y = y, z = hit.hitPos.z, nz = hit.hitNormal.z,
                }
            end
        end
    end
    core.sendGlobalEvent('questScanResult', results)
end
handlers.pursuitProbePoints = function(data)
    local results = {}
    for _, pt in ipairs(data.points or {}) do
        local hit = nearby.castRay(util.vector3(pt.x, pt.y, pt.top or 1600), util.vector3(pt.x, pt.y, pt.bottom or -400),
            { ignore = self })
        if hit.hit then
            results[#results + 1] = {
                tag = pt.tag, x = pt.x, y = pt.y, z = hit.hitPos.z, nz = hit.hitNormal.z,
            }
        else
            results[#results + 1] = { tag = pt.tag, x = pt.x, y = pt.y, z = -9999, nz = 0 }
        end
    end
    core.sendGlobalEvent('questScanResult', results)
end
return { eventHandlers = handlers, engineHandlers = {
    onFrame = function()
        if mqCloseMenus and I.UI.getMode() ~= nil then
            print('MQ_AUTO_CLOSE mode=' .. tostring(I.UI.getMode()))
            I.UI.setMode()
        end
    end,
    onUpdate = function(dt)
    I.Controls.overrideMovementControls(true)
    self.controls.movement, self.controls.sideMovement, self.controls.jump = walk, side, jump
    if runOverride ~= nil then
        self.controls.run = runOverride == true
    else
        self.controls.run = walk ~= 0 or side ~= 0
    end
    if yawActive then self.controls.yawChange = yawRate * dt end
end } }
