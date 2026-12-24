local core = require('openmw.core')
local ragdoll = require('openmw.ragdolltest')
local testing = require('testing_util')
local testArea = require('ragdoll_test_area')
local types = require('openmw.types')
local util = require('openmw.util')
local world = require('openmw.world')

-- FIGHT-01, the fight bench (Balance V3 overnight, 26 Nov; run it with
-- tools\body\analysis\fight_bench.ps1, read it with fight_bench_summary.py).
-- A repeatable fight on the flat test floor to judge the Balance V3 stages
-- (OPENMW_RAGDOLL_BALANCE_V3) on a real fight, not only single blows: a Hlaalu
-- guard (steel longsword, the ordinary AI, powered) against the player as a
-- scripted opponent (powered, iron longsword, always hits, DUEL-X01's mouse
-- attacks). Per round the player approaches, exchanges 6 blows, circles the
-- guard, backs off, and stands still while the guard closes in. Both are kept
-- alive. Lua's random seed is fixed; Morrowind's own dice (hit, knockdown) are
-- not seedable from Lua, so runs still differ: run it three times.
--
-- Log lines (time t = seconds since FIGHT_BEGIN; engine RAGDOLL_ lines take the
-- time of the FT line before them):
--   FIGHT_BEGIN guard=<record id> rounds=<n>
--   FIGHT_PHASE t= round= phase=approach|exchange|circle|backoff|hold
--   FT t= phase= round= dist= gap= gapz= width= mode= pgap=    (20 Hz)
--     dist: guard pelvis to player pelvis, flat (u). gap: the guard's
--     whole-body centre of mass (flat) from its actor position, the capsule
--     (u). width: the guard's right foot from its left across its facing (u,
--     below 0 crossed). mode: the guard's controller mode. pgap: the player's gap.
--   FIGHT_ATTACK t= n= kind=chop|cut   (the player's swings)
--   FIGHT_SHOT t= n=                    (one screenshot a second from t = 1 s, fixed camera)
--   FIGHT_END t= attacks=

local ROUNDS = tonumber(ragdoll.tuningText('OPENMW_RAGDOLL_FIGHT_ROUNDS') or '') or 2
local SHOTS = ragdoll.tuningText('OPENMW_RAGDOLL_FIGHT_SHOTS') ~= '0'
local START_GAP = 420 -- u between them at the start
-- OPENMW_RAGDOLL_FIGHT_PLAN=footwork (user 12-16, capture 22-41-08 at 0:58: "the guard on the
-- right starts shaking"): a guard with sword and shield, no blows, 12 s of walking at him,
-- round him and away from him, so only his own footwork moves his shoulders.
local FOOTWORK = ragdoll.tuningText('OPENMW_RAGDOLL_FIGHT_PLAN') == 'footwork'
local SHIELD = FOOTWORK and 'bonemold_shield' or nil
local REACH = 125     -- the player swings inside this pelvis distance

local handlers = {}
for name, handler in pairs(testing.globalEventHandlers) do handlers[name] = handler end

local function flat(v) return util.vector3(v.x, v.y, 0) end

local function body(state, name)
    if not state then return nil end
    for _, item in ipairs(state.bodies) do
        if item.name == name then return item end
    end
end

-- The whole-body centre of mass, the weapon body left out (reaction bench's stance()).
local function centreOfMass(state)
    if not state then return nil end
    local weaponBody = state.weapon and state.weapon.bodyIndex
    local mass, com = 0, util.vector3(0, 0, 0)
    for i, item in ipairs(state.bodies) do
        local m = item.mass or 0
        if i ~= weaponBody and m > 0 then
            mass = mass + m
            com = com + item.position * m
        end
    end
    if mass <= 0 then return nil end
    return com / mass
end

local function addItem(actor, recordId)
    local inventory = types.Actor.inventory(actor)
    if not inventory:find(recordId) then
        world.createObject(recordId, 1):moveInto(inventory)
        coroutine.yield()
    end
    testing.expect(inventory:find(recordId) ~= nil, 'FIGHT-01 could not add ' .. recordId)
end

local function waitFor(description, predicate, timeout)
    timeout = timeout or 10
    local deadline = core.getSimulationTime() + timeout
    local realDeadline = core.getRealTime() + math.max(timeout * 4, 15)
    repeat
        local value = predicate()
        if value then return value end
        coroutine.yield()
    until core.getSimulationTime() >= deadline or core.getRealTime() >= realDeadline
    error('FIGHT-01 timed out waiting for ' .. description)
end

testing.registerGlobalTest('FIGHT-01 guard against a scripted opponent', function()
    math.randomseed(926001)
    local guard
    local player = world.players[1]
    local ok, message = pcall(function()
        ragdoll.setAutomaticRecovery(true)
        ragdoll.setPlayerAlwaysHits(true)
        player:teleport(testArea.cell, testArea.player, { onGround = true, rotation = util.transform.rotateZ(0) })
        waitFor('player relocation', function()
            return player.cell.name == testArea.cell and flat(player.position - testArea.player):length() <= 2
        end)
        addItem(player, 'iron longsword')
        player:sendEvent('fightPlayerConfigure', { weapon = 'iron longsword' })
        player:sendEvent('fightPlayerHealth', 5000)
        waitFor('player weapon stance', function()
            return types.Actor.getStance(player) == types.Actor.STANCE.Weapon
        end)
        ragdoll.setPowered(player, true)
        local record = world.createRecord(types.NPC.createRecordDraft({
            template = types.NPC.record('hlaalu guard'), name = 'FIGHT-01 guard', isEssential = false,
            isPersistent = false, isRespawning = false,
        }))
        guard = world.createObject(record.id)
        addItem(guard, 'steel longsword')
        if SHIELD then addItem(guard, SHIELD) end
        guard:teleport(testArea.cell, testArea.player + util.vector3(0, START_GAP, 0),
            { onGround = true, rotation = util.transform.rotateZ(math.pi) })
        guard:addScript('fight_guard.lua')
        coroutine.yield()
        guard:sendEvent('fightGuardConfigure', { weapon = 'steel longsword', shield = SHIELD, health = 5000 })
        waitFor('guard weapon stance', function()
            return types.Actor.getStance(guard) == types.Actor.STANCE.Weapon
        end)
        ragdoll.setPowered(guard, true)
        waitFor('guard standing', function()
            local s = ragdoll.getState(guard)
            return s and s.controller and s.controller.mode == 'standing'
        end, 10)
        -- Let both settle before the clock starts.
        local settle = core.getSimulationTime() + 1.0
        repeat coroutine.yield() until core.getSimulationTime() >= settle
        ragdoll.prepareMouseInput()

        -- The fixed camera: square to the line the fighters start on, far
        -- enough back to keep the circling in frame.
        local centre = (player.position + guard.position) * 0.5
        player:sendEvent('fightCamera', { position = util.vector3(centre.x + 620, centre.y, centre.z + 140),
            yaw = -math.pi / 2, pitch = 0.12 })

        print(string.format('FIGHT_BEGIN guard=%s rounds=%d', tostring(guard.recordId), ROUNDS))
        local started = core.getSimulationTime()
        local frame, shot, lastRefresh = 0, 1, started
        local phase, round = 'setup', 0
        local dist = START_GAP

        -- One frame: the measures (every third frame printed, 20 Hz), the shots,
        -- the AI target refresh (DUEL-X01: the AI drops a target it cannot reach).
        local function tick()
            local now = core.getSimulationTime() - started
            local gs, ps = ragdoll.getState(guard), ragdoll.getState(player)
            local gp, pp = body(gs, 'pelvis'), body(ps, 'pelvis')
            dist = flat((gp and gp.position or guard.position) - (pp and pp.position or player.position)):length()
            if frame % 3 == 0 then
                local gap, gapz, pgap, width = 'nan', 'nan', 'nan', 'nan'
                local com = centreOfMass(gs)
                if com then
                    gap = string.format('%.2f', flat(com - guard.position):length())
                    gapz = string.format('%.2f', com.z - guard.position.z)
                end
                local pcom = centreOfMass(ps)
                if pcom then pgap = string.format('%.2f', flat(pcom - player.position):length()) end
                local lf, rf = body(gs, 'left_foot'), body(gs, 'right_foot')
                if lf and rf then
                    local yaw = guard.rotation:getYaw()
                    local right = util.vector3(math.cos(yaw), -math.sin(yaw), 0)
                    width = string.format('%.2f', (rf.position - lf.position):dot(right))
                end
                local mode = gs and gs.controller and gs.controller.mode or 'none'
                print(string.format('FT t=%.3f phase=%s round=%d dist=%.1f gap=%s gapz=%s width=%s mode=%s pgap=%s',
                    now, phase, round, dist, gap, gapz, width, mode, pgap))
            end
            if SHOTS and now >= shot then
                print(string.format('FIGHT_SHOT t=%.3f n=%d', now, shot))
                ragdoll.captureScreenshot()
                shot = shot + 1
            end
            if core.getSimulationTime() - lastRefresh >= 2 then
                lastRefresh = core.getSimulationTime()
                ragdoll.setCombatTarget(guard, player)
            end
            frame = frame + 1
            coroutine.yield()
        end
        local function wait(seconds, stop)
            local deadline = core.getSimulationTime() + seconds
            local realDeadline = core.getRealTime() + math.max(seconds * 6, 20)
            repeat
                if stop and stop() then return true end
                tick()
            until core.getSimulationTime() >= deadline or core.getRealTime() >= realDeadline
            return false
        end
        local function setPhase(name, forward, side)
            phase = name
            print(string.format('FIGHT_PHASE t=%.3f round=%d phase=%s', core.getSimulationTime() - started, round, name))
            player:sendEvent('fightMove', { forward = forward or 0, side = side or 0 })
        end
        -- The player's swings (DUEL-X01's hand control): a click chop or a
        -- dragged forehand cut in turn.
        local attacks = 0
        local function drag(x, seconds)
            local from, sent = core.getSimulationTime(), 0
            wait(seconds, function()
                local f = math.min(1, (core.getSimulationTime() - from) / seconds)
                local v = math.floor(x * f)
                ragdoll.injectMouseInput(v - sent, 0)
                sent = v
            end)
            ragdoll.injectMouseInput(x - sent, 0)
        end
        local function swing()
            attacks = attacks + 1
            local kind = attacks % 2 == 1 and 'chop' or 'cut'
            print(string.format('FIGHT_ATTACK t=%.3f n=%d kind=%s dist=%.1f', core.getSimulationTime() - started,
                attacks, kind, dist))
            if kind == 'chop' then
                ragdoll.injectMouseInput(0, 0, true, 1)
                wait(0.08)
                ragdoll.injectMouseInput(0, 0, false, 1)
                wait(1.1)
            else
                ragdoll.injectMouseInput(0, 0, true, 1)
                wait(0.2)
                drag(1800, 0.35)
                drag(-1200, 0.1)
                wait(0.05)
                ragdoll.injectMouseInput(0, 0, false, 1)
                wait(0.5)
            end
        end
        -- The player's walk while exchanging: hold the reach, not closer.
        local function keepRange()
            local forward = dist > 105 and 0.5 or (dist < 65 and -0.4 or 0)
            player:sendEvent('fightMove', { forward = forward, side = 0 })
        end

        ragdoll.setCombatTarget(guard, player)
        if FOOTWORK then
            for _, step in ipairs({ { 'approach', 0.8, 0, 3 }, { 'circle', 0, 0.8, 3 }, { 'backoff', -1, 0, 3 },
                { 'circle', 0, -0.8, 3 } }) do
                setPhase(step[1], step[2], step[3])
                wait(step[4])
            end
        end
        for r = 1, FOOTWORK and 0 or ROUNDS do
            round = r
            -- Approach: walk in until in reach (or 8 s).
            setPhase('approach', 0.6, 0)
            wait(8, function() return dist <= REACH - 10 end)
            -- Exchange: six swings inside reach (at most 14 s).
            setPhase('exchange', 0, 0)
            local deadline = core.getSimulationTime() + 14
            local swings = 0
            while swings < 6 and core.getSimulationTime() < deadline do
                keepRange()
                if dist <= REACH then
                    swing()
                    swings = swings + 1
                else
                    tick()
                end
            end
            -- Circle: strafe round the guard 5 s (right, then left the next round).
            setPhase('circle', 0, r % 2 == 1 and 0.8 or -0.8)
            wait(5)
            -- Back off: walk backward 3 s.
            setPhase('backoff', -1, 0)
            wait(3)
            -- Hold: stand still 5 s; the guard should close in and strike.
            setPhase('hold', 0, 0)
            wait(5)
        end
        print(string.format('FIGHT_END t=%.3f attacks=%d', core.getSimulationTime() - started, attacks))
    end)
    ragdoll.injectMouseInput(0, 0, false)
    player:sendEvent('fightMove', false)
    player:sendEvent('fightCamera', {})
    player:sendEvent('fightPlayerHealth', false)
    if guard and guard:isValid() then
        ragdoll.setPowered(guard, false)
        guard:remove()
    end
    ragdoll.setPlayerAlwaysHits(false)
    ragdoll.setPowered(player, false)
    if not ok then error(message, 0) end
end)

return {
    engineHandlers = { onUpdate = testing.updateGlobal },
    eventHandlers = handlers,
}
