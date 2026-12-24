-- Stranded NPCs (build 59 bookmark 18: "I pushed 4-5 NPCs off the bridges in
-- Balmora into the water and they can't climb back up"). Physical pushes
-- put NPCs where Morrowind's walls and banks keep them: a canal, a ditch,
-- the foot of a ledge. An NPC that has been swimming for SWIM_SECONDS, or
-- that has stood LOW_DROP units or more below its starting spot for
-- LOW_SECONDS, goes back to its starting spot once the player is not
-- looking at it (or is far away). Exteriors only: an interior's starting
-- spot may be in another cell.
-- An NPC with its weapon or spell out near the player is fighting, not
-- stranded (11-03 bookmarks 9-11, "the enemy disappeared??": a guard who
-- chased the player 300 units down the hill from his post was sent home,
-- 2,600-2,900 units away, twice in one fight).
local types = require('openmw.types')
local util = require('openmw.util')
local world = require('openmw.world')

local SWIM_SECONDS = 20
local LOW_SECONDS = 30
local LOW_DROP = 300
local UNSEEN_DISTANCE = 1500
local NEAR_PLAYER_DISTANCE = 450
local MOVING_DISTANCE = 15
local CHECK_EVERY = 1.0

local stranded = {}
local escortNpcs = {}
local sinceCheck = 0

local function seenByPlayer(player, actor)
    local offset = actor.position - player.position
    local distance = offset:length()
    if distance > UNSEEN_DISTANCE then return false end
    if distance < 1 then return true end
    local forward = player.rotation * util.vector3(0, 1, 0)
    return forward:dot(offset / distance) > 0.2
end

local function check(dt)
    local player = world.players[1]
    if not player then return end
    local present = {}
    for _, actor in ipairs(world.activeActors) do
        if actor ~= player and types.NPC.objectIsInstance(actor) and not types.Actor.isDead(actor)
            and actor.cell and actor.cell.isExterior then
            local home = actor.startingPosition
            local key = actor.id
            present[key] = true
            local state = stranded[key] or { swim = 0, low = 0, lastPos = actor.position }
            local moved = state.lastPos and (actor.position - state.lastPos):length() or 0
            state.lastPos = actor.position
            local walking = moved >= MOVING_DISTANCE
            local playerDist = (actor.position - player.position):length()
            local nearPlayer = playerDist < NEAR_PLAYER_DISTANCE
            local isEscort = escortNpcs[key] == true
            -- (types.Actor.isSwimming takes local objects only: in water here is
            -- 50 units or more under the cell's water level.)
            local cell = actor.cell
            local swimming = cell.hasWater and cell.waterLevel ~= nil and actor.position.z < cell.waterLevel - 50
            -- Never teleport quest escort/follow NPCs, actively walking NPCs, or
            -- NPCs standing right next to the player back to startingPosition.
            local low = (not isEscort) and (not walking) and (not nearPlayer)
                and home and (home.z - actor.position.z) >= LOW_DROP
                and (util.vector2(home.x, home.y) - util.vector2(actor.position.x, actor.position.y)):length() < 4000
            local fighting = types.Actor.getStance(actor) ~= types.Actor.STANCE.Nothing
                and playerDist < UNSEEN_DISTANCE
            local stuckSwim = swimming and not fighting and not walking and not nearPlayer
            state.swim = stuckSwim and (state.swim + dt) or 0
            state.low = (low and not fighting) and (state.low + dt) or 0
            stranded[key] = state
            if home and (state.swim >= SWIM_SECONDS or state.low >= LOW_SECONDS) and not seenByPlayer(player, actor) then
                print(string.format('KINETIC_STRANDED npc=%s swim=%.0f low=%.0f home=%s', tostring(actor.recordId),
                    state.swim, state.low, tostring(home)))
                actor:teleport(actor.cell, home)
                stranded[key] = nil
            end
        end
    end
    for key in pairs(stranded) do
        if not present[key] then stranded[key] = nil end
    end
    for key in pairs(escortNpcs) do
        if not present[key] then escortNpcs[key] = nil end
    end
end

return {
    engineHandlers = {
        onUpdate = function(dt)
            sinceCheck = sinceCheck + dt
            if sinceCheck >= CHECK_EVERY then
                check(sinceCheck)
                sinceCheck = 0
            end
        end,
    },
    eventHandlers = {
        KineticNpcEscort = function(data)
            if not data or not data.actor or not data.actor:isValid() then return end
            local key = data.actor.id
            if data.escort then
                escortNpcs[key] = true
                if stranded[key] then stranded[key].low = 0 end
            else
                escortNpcs[key] = nil
            end
        end,
    },
}
