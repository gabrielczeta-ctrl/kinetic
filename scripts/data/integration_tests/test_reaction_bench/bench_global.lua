local core = require('openmw.core')
local ragdoll = require('openmw.ragdolltest')
local testing = require('testing_util')
local testArea = require('ragdoll_test_area')
local types = require('openmw.types')
local util = require('openmw.util')
local world = require('openmw.world')

-- The reaction bench (round four, 25 Nov; build\overnight\ROUND4.md "Definitions").
-- Scripted blows of known momentum (ragdoll.applyBlow, the weapon blow's own
-- reaction entry point) on a fresh armed dummy per cell: region x direction x
-- strength x victim state. Per cell one RBENCH line with the measures of
-- "Definitions", RBT frame ticks (so the analysis can time the engine's
-- RAGDOLL_ lines), and screenshots at the gallery's fixed times from a side-on
-- static camera. Read by tools\body\analysis\reaction_bench.py; run with
-- tools\body\analysis\reaction_bench.ps1.

local REGIONS = {
    head = 'head', chest = 'spine2', abdomen = 'spine1',
    weapon_arm = 'right_upper_arm', off_arm = 'left_upper_arm',
    right_thigh = 'right_thigh', left_thigh = 'left_thigh',
}
local REGION_ORDER = { 'head', 'chest', 'abdomen', 'weapon_arm', 'off_arm', 'left_thigh', 'right_thigh' }
-- Weapon speed (u/s), mass (kg), damage: a tap to a blow that fells.
local STRENGTHS = {
    { name = 's1_tap', speed = 150, mass = 1.6, damage = 2 },
    { name = 's2_light', speed = 350, mass = 1.6, damage = 5 },
    { name = 's3_solid', speed = 800, mass = 1.6, damage = 12 },
    { name = 's4_heavy', speed = 1600, mass = 2.4, damage = 25 },
    { name = 's5_fell', speed = 2600, mass = 4.0, damage = 40 },
}
local SHOTS = { 0, 0.05, 0.1, 0.2, 0.35, 0.5, 0.8, 1.2 }
local ABS_TIMES = { 0, 0.3, 0.7, 1.5, 2.95 }
-- Round 4: OPENMW_RAGDOLL_BENCH_SHIELD=1 gives the dummy an iron shield on its
-- left arm and adds blows to the shield forearm and the sword forearm (rest cells).
local SHIELD = ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_SHIELD') == '1'
if SHIELD then
    REGIONS.shield_arm = 'left_forearm'
    REGIONS.sword_arm = 'right_forearm'
    REGION_ORDER[#REGION_ORDER + 1] = 'shield_arm'
    REGION_ORDER[#REGION_ORDER + 1] = 'sword_arm'
end
local WINDOW = 3.0 -- seconds measured after the blow
local DOWN = { falling = true, fallen = true, gettingUp = true, getting_up = true }

local readyActors = {}
local handlers = {}
for name, handler in pairs(testing.globalEventHandlers) do handlers[name] = handler end
handlers.fixActorReady = function(data) readyActors[data.id] = data end
handlers.fixActorRouteDone = function() end
handlers.fixActorRouteStart = function() end

local function waitFor(description, predicate, timeout)
    timeout = timeout or 10
    local deadline = core.getSimulationTime() + timeout
    local realDeadline = core.getRealTime() + math.max(timeout * 4, 15)
    repeat
        local value = predicate()
        if value then return value end
        coroutine.yield()
    until core.getSimulationTime() >= deadline or core.getRealTime() >= realDeadline
    error('timed out waiting for ' .. description)
end

local function waitSeconds(seconds, eachFrame)
    local deadline = core.getSimulationTime() + seconds
    local realDeadline = core.getRealTime() + math.max(seconds * 4, 10)
    repeat
        if eachFrame and eachFrame() then return end
        coroutine.yield()
    until core.getSimulationTime() >= deadline or core.getRealTime() >= realDeadline
end

local function body(state, name)
    for _, item in ipairs(state.bodies) do
        if item.name == name then return item end
    end
    error('ragdoll has no body named ' .. name)
end

-- shield: nil = OPENMW_RAGDOLL_BENCH_SHIELD; yaw: the facing (default pi, toward the player).
local function spawnDummy(name, offset, shield, yaw)
    if shield == nil then shield = SHIELD end
    local player = world.players[1]
    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player), name = name,
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local actor = world.createObject(record.id)
    world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(actor))
    actor:teleport(testArea.cell, testArea.player + offset, { onGround = true, rotation = util.transform.rotateZ(yaw or math.pi) })
    actor:addScript('stance.lua')
    coroutine.yield()
    if shield then world.createObject('iron_shield', 1):moveInto(types.Actor.inventory(actor)) end
    actor:sendEvent('fixActorConfigure', { weaponStance = 'iron longsword' })
    waitFor(name .. ' stance', function() return readyActors[actor.id] ~= nil end, 10)
    if shield then
        actor:sendEvent('fixActorWear', { CarriedRight = 'iron longsword', CarriedLeft = 'iron_shield' })
        local deadline = core.getSimulationTime() + 0.5
        repeat coroutine.yield() until core.getSimulationTime() >= deadline
        local left = types.Actor.getEquipment(actor, types.Actor.EQUIPMENT_SLOT.CarriedLeft)
        print('RBENCH_SHIELD ' .. name .. ' carried_left=' .. tostring(left and left.recordId))
    end
    return actor
end

local function flat(v) return util.vector3(v.x, v.y, 0) end
local function deg(r) return math.deg(r) end
-- The signed tilt of a line toward `axis` in the vertical plane holding it.
local function tiltToward(v, axis) return deg(math.atan2(v:dot(axis), v.z)) end
local function angleBetween(a, b)
    local d = math.max(-1, math.min(1, a:normalize():dot(b:normalize())))
    return deg(math.acos(d))
end
local function elevation(a, b)
    local d = b - a
    local len = d:length()
    if len < 1e-3 then return 0 end
    return deg(math.asin(math.max(-1, math.min(1, d.z / len))))
end

-- Per-frame measures relative to the t = 0 pose.
local SERIES = ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_SERIES') == '1'

local function measure(st, ref)
    local pelvis = body(st, 'pelvis')
    local spine = body(st, 'spine2').position - pelvis.position
    local feet = (body(st, 'left_foot').position + body(st, 'right_foot').position) * 0.5
    local hip = flat(pelvis.position - feet) - ref.hip0
    local head = body(st, 'head').rotation * util.vector3(0, 0, 1)
    local chest = body(st, 'spine2').rotation * util.vector3(0, 0, 1)
    local m = {
        bendAlong = tiltToward(spine, ref.along) - ref.bendAlong0,
        bendAcross = tiltToward(spine, ref.across) - ref.bendAcross0,
        bend = angleBetween(spine, ref.spine0),
        hipAlong = hip:dot(ref.along), hipAcross = hip:dot(ref.across),
        headLag = angleBetween(head, chest) - ref.headLag0,
        armL = elevation(body(st, 'left_upper_arm').position, body(st, 'left_forearm').position) - ref.armL0,
        armR = elevation(body(st, 'right_upper_arm').position, body(st, 'right_forearm').position) - ref.armR0,
        pelvisSpeed = pelvis.linearVelocity and pelvis.linearVelocity:length() or 0,
        ownerL = tostring(st.armOwnerLeft or '?'), ownerR = tostring(st.armOwnerRight or '?'),
        mode = st.controller and st.controller.mode or '?',
    }
    if st.weapon and st.weapon.bodyIndex and st.bodies[st.weapon.bodyIndex] then
        local w = st.bodies[st.weapon.bodyIndex]
        m.tip = w.position + (w.rotation * util.vector3(0, 0, 1)) * ((st.weapon.length or 0) * 0.5)
            - body(st, 'spine2').position
    end
    return m
end

-- RBENCH-10 (Balance V3, 26 Nov; build\overnight\bookmarks-1302\root-causes.md
-- "Bench changes needed"): the stance and the capture point, per frame.
-- width: the right foot's offset from the left across the facing (u; below 0
-- the feet are crossed, the 1:19.7 and 0:13.4 bookmarks). margin: how far the
-- capture point (whole-body COM + v * sqrt(h / g)) lies inside the support,
-- the segment between the feet widened by 6 u (the standing catch's foot
-- radius); below 0 it is outside and a step is needed.
local GRAVITY = 627.2 -- u/s^2 (8.96 m/s^2 x 70 u/m)
local FOOT_RADIUS = 6.0
local function stance(st, forward)
    local right = util.vector3(forward.y, -forward.x, 0)
    local l, r = body(st, 'left_foot').position, body(st, 'right_foot').position
    local width = (r - l):dot(right)
    local weaponBody = st.weapon and st.weapon.bodyIndex
    local mass, com, vel = 0, util.vector3(0, 0, 0), util.vector3(0, 0, 0)
    for i, item in ipairs(st.bodies) do
        local m = item.mass or 0
        if i ~= weaponBody and m > 0 then
            mass = mass + m
            com = com + item.position * m
            vel = vel + (item.linearVelocity or util.vector3(0, 0, 0)) * m
        end
    end
    if mass <= 0 then return width, nil end
    com, vel = com / mass, vel / mass
    local h = math.max(10, com.z - math.min(l.z, r.z))
    local cap = flat(com + vel * math.sqrt(h / GRAVITY))
    local a, b = flat(l), flat(r)
    local ab = b - a
    local s = ab:length2() > 1e-6 and math.max(0, math.min(1, (cap - a):dot(ab) / ab:length2())) or 0
    return width, FOOT_RADIUS - (cap - (a + ab * s)):length()
end

-- RBENCH-10: the start pose of the feet, by the test grab (PhysicsSystem's
-- manual grab spring: an external force on one body, which the balance
-- controller sees as a push; OPENMW_RAGDOLL_BENCH_FOOT_GRAB = its force cap,
-- default 60000: 12000 barely slid the foot). The left foot is dragged 0.2 s
-- per leg of the path, held 0.3 s, then let go: 'crossed' sends it 16 u ahead,
-- then to 8 u right of the right foot and 14 u ahead of it (a cross-over
-- landing; the planted foot is often shoved aside, so the start differs run to
-- run), 'narrow' slides it to feet.width from the right foot across the facing.
-- The lift asked for (10 u) is not reached: the stance leg holds the foot down.
-- RBENCH_FEET_SET reports the stance actually set. The bench has no engine call
-- that sets a foot plant, so whatever the controller does with the feet after
-- the release is the measure ("does anything uncross them").
local function placeFeet(index, victim, feet, forward)
    local right = util.vector3(forward.y, -forward.x, 0)
    -- A fresh dummy's feet are still spreading into its stance for a second or
    -- so after it stands (the grab then took nothing): let them settle first.
    waitSeconds(1.5)
    local st = ragdoll.getState(victim)
    local l0, r0 = body(st, 'left_foot').position, body(st, 'right_foot').position
    print(string.format('RBENCH_FEET_START cell=%d width=%.1f', index, (r0 - l0):dot(right)))
    local target, path
    local lift = util.vector3(0, 0, 10)
    if feet.kind == 'crossed' then
        target = util.vector3(r0.x, r0.y, l0.z) + right * 8 + forward * 14
        path = { l0 + lift, l0 + lift + forward * 16, target + lift + forward * 2, target }
    else
        local w = (r0 - l0):dot(right)
        target = l0 + right * (w - feet.width)
        path = { l0 + lift, target + lift, target }
    end
    local force = tonumber(ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_FOOT_GRAB') or '') or 60000
    ragdoll.grab(victim, l0 - forward * 40, forward, force)
    local from = l0
    for leg, to in ipairs(path) do
        local t0 = core.getSimulationTime()
        waitSeconds(0.2, function()
            local share = math.min(1, (core.getSimulationTime() - t0) / 0.2)
            ragdoll.updateGrab(victim, from + (to - from) * share)
        end)
        from = to
        -- Where the left foot got to on each leg of the path (from its start).
        local d = body(ragdoll.getState(victim), 'left_foot').position - l0
        local w = (to - l0)
        print(string.format('RBENCH_FEET_PATH cell=%d leg=%d along=%.1f/%.1f across=%.1f/%.1f up=%.1f/%.1f', index, leg,
            d:dot(forward), w:dot(forward), d:dot(right), w:dot(right), d.z, w.z))
    end
    ragdoll.updateGrab(victim, target)
    waitSeconds(0.3)
    ragdoll.releaseGrab(victim)
    coroutine.yield()
    local s = ragdoll.getState(victim)
    local width = stance(s, forward)
    local l = body(s, 'left_foot').position
    print(string.format('RBENCH_FEET_SET cell=%d kind=%s want=%.1f width=%.1f crossed=%s miss=%.1f force=%.0f', index,
        feet.kind, feet.kind == 'crossed' and -8 or feet.width, width, tostring(width < 0),
        flat(l - target):length(), force))
    return width
end

local function reference(st, along)
    local across = util.vector3(-along.y, along.x, 0)
    local pelvis = body(st, 'pelvis').position
    local spine = body(st, 'spine2').position - pelvis
    local feet = (body(st, 'left_foot').position + body(st, 'right_foot').position) * 0.5
    local head = body(st, 'head').rotation * util.vector3(0, 0, 1)
    local chest = body(st, 'spine2').rotation * util.vector3(0, 0, 1)
    return {
        along = along, across = across, spine0 = spine,
        bendAlong0 = tiltToward(spine, along), bendAcross0 = tiltToward(spine, across),
        hip0 = flat(pelvis - feet), headLag0 = angleBetween(head, chest),
        armL0 = elevation(body(st, 'left_upper_arm').position, body(st, 'left_forearm').position),
        armR0 = elevation(body(st, 'right_upper_arm').position, body(st, 'right_forearm').position),
        pelvisRot0 = body(st, 'pelvis').rotation, legs0 = tiltToward(pelvis - feet, along),
    }
end

-- One cell: a fresh dummy, the state, the blow, WINDOW seconds measured.
local function runCell(index, cell, player)
    -- A fighter starts within a step of reach so its attack comes soon.
    local guardBlow = cell.guardBlow
    local withShield = nil
    if guardBlow then withShield = guardBlow.kind == 'shield' end
    local victim = spawnDummy('RBENCH dummy', util.vector3(0, cell.state == 'attack' and 140 or 320, 0), withShield)
    -- A blocked hit (RBENCH-09) needs the striker's entry: an unpowered armed
    -- dummy 100 u away on the blow's side, facing the victim.
    local attacker
    local ok, message = pcall(function()
        if guardBlow then
            local side = cell.dir == 'left' and util.vector3(100, 0, 0) or util.vector3(0, -100, 0)
            attacker = spawnDummy('RBENCH attacker', util.vector3(0, 320, 0) + side, false,
                math.atan2(-side.x, -side.y))
        end
        victim:sendEvent('fixActorHealth', 100)
        ragdoll.setPowered(victim, true)
        waitFor('RBENCH powered standing', function()
            local s = ragdoll.getState(victim)
            return s and s.powered and s.controller and s.controller.mode == 'standing'
        end, 12)
        waitSeconds(0.8)
        local phase = 'none'
        if cell.state == 'guard' then
            ragdoll.setGuard(victim, true, util.vector3(0, -1, 0))
            waitSeconds(0.7)
        elseif cell.state == 'attack' then
            victim:sendEvent('fixActorFight', true)
            ragdoll.setCombatTarget(victim, player)
            -- Strike once its own attack is under way (repeatable by state, not by clock).
            -- (Its weapon's swing speed is reported only while it swings.)
            waitSeconds(12.0, function()
                local s = ragdoll.getState(victim)
                if s and s.attackPhase and s.attackPhase ~= 'idle' then phase = s.attackPhase return true end
                if ragdoll.getSwingSpeed(victim) ~= nil then phase = 'swing' return true end
            end)
            if phase == 'none' then phase = 'no_attack' end
            waitSeconds(0.1)
        end
        -- Facing: toward the player (the dummy faces it; a fighter turns to it).
        local forward = flat(player.position - victim.position)
        forward = forward:length() > 1 and forward:normalize() or util.vector3(0, -1, 0)
        local right = util.vector3(forward.y, -forward.x, 0)
        -- RBENCH-10: the feet placed before the measured window.
        local feetSet = cell.feet and placeFeet(index, victim, cell.feet, forward) or nil
        -- The blow's travel: from the front pushes backward, from the left pushes right
        -- ('none', a cell with no blow: measured as if from the front).
        local along = ({ front = -forward, back = forward, left = right, right = -right, none = -forward })[cell.dir]
        -- Side-on camera: on the dummy's right for front/back blows, in front for side blows.
        local s0 = ragdoll.getState(victim)
        local centre = body(s0, 'pelvis').position
        -- OPENMW_RAGDOLL_BENCH_CAMERA = "side, distance, height" (reaction_bench.ps1 -Camera):
        -- side 'left' puts it on the dummy's left for front/back blows (the free
        -- arm in view) and behind for side blows; default "right,260,60".
        local cam = { 'right', 260, 60 }
        local camText = ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_CAMERA')
        if camText and camText ~= '' then
            local i = 0
            for item in string.gmatch(camText, '[^,%s]+') do
                i = i + 1
                cam[i] = i == 1 and item or (tonumber(item) or cam[i])
            end
        end
        local flip = cam[1] == 'left' and -1 or 1
        local offset = ((cell.dir == 'front' or cell.dir == 'back') and right or forward) * (cam[2] * flip)
        local look = -offset
        player:sendEvent('benchCamera', { position = util.vector3(centre.x + offset.x, centre.y + offset.y, victim.position.z + cam[3]),
            yaw = math.atan2(look.x, look.y) })
        if cell.state == 'reacting' then
            -- Earlier solid chest blows from the front, 0.3 s apart, the last 0.3 s
            -- before the measured one: one, or OPENMW_RAGDOLL_BENCH_PRIOR of them
            -- (B4: 2 = blows at 0, 0.3 and 0.6 s).
            local prior = tonumber(ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_PRIOR') or '') or 1
            for _ = 1, math.max(1, prior) do
                ragdoll.applyBlow(victim, 'spine2', -forward, 800, 1.6, 12)
                print(string.format('RBENCH_FIRST cell=%d', index))
                waitSeconds(0.3)
            end
        elseif cell.rehit then
            -- RBENCH-10 re-hit (1:21.9, "repeated hits never add up"): the same
            -- blow again cell.rehit seconds after the first blow's stagger plan
            -- ended. Lua cannot see RAGDOLL_STAGGER_PLAN_END, so the end comes
            -- from OPENMW_RAGDOLL_BENCH_PLAN_END (seconds after the first blow,
            -- measured on the single-blow cell by reaction_bench.ps1's probe run;
            -- default 0.75). RBP ticks time the first plan's end in the log, and
            -- reaction_bench.py reports the real gap (rehit_gap).
            local planEnd = tonumber(ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_PLAN_END') or '')
            local strength = cell.strength
            ragdoll.applyBlow(victim, cell.part or REGIONS[cell.region], along, strength.speed, strength.mass,
                strength.damage)
            print(string.format('RBENCH_FIRST cell=%d', index))
            local t0 = core.getSimulationTime()
            waitSeconds((planEnd or 0.75) + cell.rehit, function()
                print(string.format('RBP %d %.4f', index, core.getSimulationTime() - t0))
            end)
            print(string.format('RBENCH_REHIT cell=%d t=%.4f plan_end=%s want_gap=%.2f', index,
                core.getSimulationTime() - t0, planEnd and string.format('%.3f', planEnd) or 'default', cell.rehit))
        else
            waitSeconds(0.05)
        end
        local st0 = ragdoll.getState(victim)
        if not st0 then error('no ragdoll state at the blow') end
        local ref = reference(st0, along)
        local part = cell.part or REGIONS[cell.region] or 'spine2'
        local part0 = body(st0, part).position
        local pelvis0 = body(st0, 'pelvis').position
        local strength = cell.strength
        -- RBENCH-10 knockdown (1:29.5: a neck blow just over the threshold on an
        -- upright body). hits.inl rollVanillaKnockdown: down when damage >=
        -- Agility x fKnockDownMult and d100 >= Agility x iKnockDownOddsMult / 100
        -- + iKnockDownOddsBase, rolled on the world's generator, which a test
        -- cannot seed or force (the odds never go under the base: 50 + Agility / 2,
        -- 65 for the bench dummy, so at best 1 in 2). So the damage is set 12% over
        -- this dummy's threshold (39.2 over 35 at 1:29.5) and the cell is repeated
        -- (kd_1..kd_6, about 9 in 10 that one or more go down); the analysis reads
        -- each roll from RAGDOLL_KNOCKDOWN (kd_rolled_down).
        if cell.knockdown then
            local agility = types.Actor.stats.attributes.agility(victim).modified
            local mult = core.getGMST('fKnockDownMult') or 0
            local odds = agility * (core.getGMST('iKnockDownOddsMult') or 0) * 0.01 + (core.getGMST('iKnockDownOddsBase') or 0)
            local threshold = agility * mult
            strength = { name = strength.name, speed = strength.speed, mass = strength.mass,
                damage = math.max(1, threshold * 1.12) }
            print(string.format('RBENCH_KD cell=%d agility=%.0f threshold=%.1f odds=%.1f damage=%.1f',
                index, agility, threshold, odds, strength.damage))
        end
        local started = core.getSimulationTime()
        if cell.noBlow then
            -- RBENCH-10: no blow; the window measures what the feet do by themselves.
        elseif guardBlow then
            -- The game's own guard blow (PhysicsSystem::applyGuardBlow); beaten nil = the shield rule.
            ragdoll.applyGuardBlow(victim, attacker, guardBlow.kind, guardBlow.beaten, along, guardBlow.momentum)
        else
            ragdoll.applyBlow(victim, part, along, strength.speed, strength.mass, strength.damage)
        end
        print(string.format('RBENCH_BLOW cell=%d state=%s region=%s dir=%s strength=%s phase=%s actor=%s', index,
            cell.state, cell.region, cell.dir, strength.name, phase, tostring(victim.recordId)))
        local frame, shot = 0, 1
        local partT, pelvisT, fell, settle, calmSince = nil, nil, false, nil, nil
        local peak = { bendAlong = 0, bendAcross = 0, hipAlong = 0, hipAcross = 0, headLag = 0, armL = 0, armR = 0 }
        local peakT = {}
        local ownerAtPeakL, ownerAtPeakR = '', ''
        local samples = {}
        local footFast, footOff, footDown, footSteps = { false, false }, nil, nil, 0
        local tipPrev, tipVzPrev, tipPath, tipRev, tipPeak = nil, nil, 0, 0, 0
        local nextSample = 1
        local sampleTimes = { 0.1, 0.3, 0.7 }
        local absNext = 1
        -- RBENCH-10 stance measures (see stance()): at the settle's start (or the
        -- window's end), the minimum, and the time spent crossed.
        local widthMin, widthCalm, widthEnd, crossedT, marginMin, marginCalm, marginEnd, prevNow = nil, nil, nil, 0, nil, nil, nil, 0
        waitSeconds(WINDOW + 0.01, function()
            local now = core.getSimulationTime() - started
            print(string.format('RBT %d %d %.4f', index, frame, now))
            frame = frame + 1
            if cell.shots and shot <= #SHOTS and now >= SHOTS[shot] - 0.004 then
                print(string.format('RBENCH_SHOT cell=%d n=%d t=%.3f', index, shot, now))
                ragdoll.captureScreenshot()
                shot = shot + 1
            end
            local st = ragdoll.getState(victim)
            if not st then return end
            local m = measure(st, ref)
            local width, margin = stance(st, forward)
            widthMin = widthMin and math.min(widthMin, width) or width
            if width < 0 then crossedT = crossedT + (now - prevNow) end
            prevNow = now
            widthEnd, marginEnd = width, margin
            if margin then marginMin = marginMin and math.min(marginMin, margin) or margin end
            -- Round 4: the arms' ABSOLUTE elevation (shoulder to elbow above the
            -- horizontal) at fixed times, for an arm already out at the blow.
            if absNext <= #ABS_TIMES and now >= ABS_TIMES[absNext] - 0.004 then
                print(string.format('RBENCH_ARMABS cell=%d t=%.2f l=%.1f r=%.1f owner_l=%s owner_r=%s', index, now,
                    m.armL + ref.armL0, m.armR + ref.armR0, tostring(m.ownerL), tostring(m.ownerR)))
                absNext = absNext + 1
            end
            -- B2: a 20 Hz series of the trunk for the log (OPENMW_RAGDOLL_BENCH_SERIES=1).
            if SERIES and frame % 3 == 0 then
                -- The pelvis's pitch along the blow (its axis that pointed up at the
                -- blow) and the feet-to-pelvis line's: tilt from the ankles or a bend.
                local pb = body(st, 'pelvis')
                local pUp = pb.rotation * (ref.pelvisRot0:inverse() * util.vector3(0, 0, 1))
                local mid = (body(st, 'left_foot').position + body(st, 'right_foot').position) * 0.5
                print(string.format('RBENCH_SERIES cell=%d t=%.3f along=%.1f across=%.1f hip=%.1f pelvis=%.1f pitch=%.1f legs=%.1f mode=%s',
                    index, now, m.bendAlong, m.bendAcross, m.hipAlong, m.pelvisSpeed, tiltToward(pUp, ref.along),
                    tiltToward(pb.position - mid, ref.along) - ref.legs0, m.mode))
            end
            if not partT and (body(st, part).position - part0):length() >= 2 then partT = now end
            if not pelvisT and (body(st, 'pelvis').position - pelvis0):length() >= 1 then pelvisT = now end
            if DOWN[m.mode] then fell = true end
            for key in pairs(peak) do
                local v = m[key]
                if math.abs(v) > math.abs(peak[key]) then
                    peak[key] = v
                    peakT[key] = now
                    if key == 'armL' then ownerAtPeakL = m.ownerL end
                    if key == 'armR' then ownerAtPeakR = m.ownerR end
                end
            end
            if nextSample <= #sampleTimes and now >= sampleTimes[nextSample] - 0.004 then
                samples[nextSample] = m
                nextSample = nextSample + 1
            end
            for i, foot in ipairs({ 'left_foot', 'right_foot' }) do
                local v = body(st, foot).linearVelocity
                local speed = v and flat(v):length() or 0
                if not footFast[i] and speed > 80 then
                    footFast[i] = true
                    footOff = footOff or now
                elseif footFast[i] and speed < 20 then
                    footFast[i] = false
                    footSteps = footSteps + 1
                    footDown = footDown or now
                end
            end
            -- Settle: pelvis under 15 u/s and spine bend under 3 deg, held 0.3 s.
            if not DOWN[m.mode] and m.pelvisSpeed < 15 and m.bend < 3 then
                if not calmSince then widthCalm, marginCalm = width, margin end
                calmSince = calmSince or now
                if not settle and now - calmSince >= 0.3 then settle = calmSince end
            else
                calmSince, settle = nil, nil
            end
            -- The weapon tip against the chest: path length and vertical reversals after 0.3 s.
            if m.tip then
                if tipPrev and now > 0.3 then
                    local d = m.tip - tipPrev
                    tipPath = tipPath + d:length()
                    tipPeak = math.max(tipPeak, d:length() * 60)
                    if tipVzPrev and math.abs(d.z) > 0.15 and math.abs(tipVzPrev) > 0.15 and (d.z > 0) ~= (tipVzPrev > 0) then
                        tipRev = tipRev + 1
                    end
                    if math.abs(d.z) > 0.15 then tipVzPrev = d.z end
                end
                tipPrev = m.tip
            end
        end)
        local function t(v) return v and string.format('%.3f', v) or 'none' end
        local function u(v) return v and string.format('%.1f', v) or 'none' end
        -- At the settle (its first calm frame), or at the window's end when it never settled.
        local widthSettle, marginSettle = widthEnd, marginEnd
        if settle then widthSettle, marginSettle = widthCalm, marginCalm end
        local function series(key)
            local out = {}
            for i = 1, #sampleTimes do out[i] = samples[i] and string.format('%.1f', samples[i][key]) or 'none' end
            return table.concat(out, ',')
        end
        local function owners(key)
            local out = {}
            for i = 1, #sampleTimes do out[i] = samples[i] and samples[i][key] or 'none' end
            return table.concat(out, ',')
        end
        print(string.format('RBENCH cell=%d state=%s region=%s dir=%s strength=%s phase=%s '
            .. 'part_t=%s pelvis_t=%s bend_along=%.1f bend_along_t=%s bend_across=%.1f bend_across_t=%s '
            .. 'hip_along=%.1f hip_along_t=%s hip_across=%.1f hip_across_t=%s head_lag=%.1f head_lag_t=%s '
            .. 'arm_l=%.1f arm_l_t=%s arm_l_owner=%s arm_r=%.1f arm_r_t=%s arm_r_owner=%s '
            .. 'bend_s=%s hip_s=%s lag_s=%s arm_l_s=%s arm_r_s=%s owner_l_s=%s owner_r_s=%s '
            .. 'foot_off_b=%s foot_down_b=%s steps_b=%d settle=%s fell=%s tip_path=%.0f tip_rev=%d tip_peak=%.0f '
            .. 'width_set=%s width_settle=%s width_min=%s width_end=%s crossed=%s crossed_t=%.3f '
            .. 'margin_settle=%s margin_min=%s margin_end=%s',
            index, cell.state, cell.region, cell.dir, strength.name, phase,
            t(partT), t(pelvisT), peak.bendAlong, t(peakT.bendAlong), peak.bendAcross, t(peakT.bendAcross),
            peak.hipAlong, t(peakT.hipAlong), peak.hipAcross, t(peakT.hipAcross), peak.headLag, t(peakT.headLag),
            peak.armL, t(peakT.armL), ownerAtPeakL, peak.armR, t(peakT.armR), ownerAtPeakR,
            series('bendAlong'), series('hipAlong'), series('headLag'), series('armL'), series('armR'),
            owners('ownerL'), owners('ownerR'),
            t(footOff), t(footDown), footSteps, t(settle), tostring(fell), tipPath, tipRev, tipPeak,
            u(feetSet), u(widthSettle), u(widthMin), u(widthEnd), tostring(crossedT > 0 or (feetSet or 1) < 0), crossedT,
            u(marginSettle), u(marginMin), u(marginEnd)))
        if cell.state == 'attack' and victim:isValid() then victim:sendEvent('fixActorFight', false) end
    end)
    if victim and victim:isValid() then victim:remove() end
    if attacker and attacker:isValid() then attacker:remove() end
    coroutine.yield()
    if not ok then error(message, 0) end
end

-- The grid, cut into cases so a slice reruns alone (-Filter 'RBENCH%-01').
-- core: front and back x head, chest, abdomen, weapon arm; rest: the other cells.
local CORE_REGIONS = { head = true, chest = true, abdomen = true, weapon_arm = true }
-- Frames (the gallery's strips) for the core cells and the standing grid; the
-- other states' rest is numbers only, to keep the gallery to a few hundred strips.
-- RBENCH-09, blocked hits (round4\blocked-hit.md): the game's guard blow on a
-- shield (held, or beaten by the game's rule; guard up or down) or a sword guard (held or
-- beaten as the clash table would say), all from the front but one, momenta
-- (kg u/s) from the 18:32 and 15:56 play logs. The measured part is the struck forearm.
local function guardCells()
    local list = {
        -- Held shields are held by hand: the bench dummy's shield rule (its
        -- strength) is beaten from about 760 (guard-off 25 Nov: 900 beaten),
        -- below the held blocks of dv 50-80 seen in play.
        { 'guard', 'shield', 'front', 400, false }, { 'guard', 'shield', 'front', 900, false },
        { 'standing', 'shield', 'front', 900, false }, { 'standing', 'shield', 'front', 1500, false },
        { 'guard', 'shield', 'front', 1900 }, { 'standing', 'shield', 'front', 2400 },
        { 'guard', 'shield', 'left', 1900 },
        { 'guard', 'blade', 'front', 500, false }, { 'guard', 'blade', 'front', 1100, false },
        { 'guard', 'blade', 'front', 650, true }, { 'guard', 'blade', 'front', 1900, true },
    }
    local cells = {}
    for _, c in ipairs(list) do
        local kind, beaten = c[2], c[5]
        local name = (beaten == nil and 'm' or beaten and 'beat' or 'held') .. c[4]
        cells[#cells + 1] = { state = c[1], region = kind, dir = c[3], strength = { name = name }, shots = true,
            part = kind == 'shield' and 'left_forearm' or 'right_forearm',
            guardBlow = { kind = kind, beaten = beaten, momentum = c[4] } }
    end
    return cells
end

-- RBENCH-10, balance (Balance V3 stages 1-3; root-causes.md "Bench changes
-- needed"): the faults of the 13:02 fight as scripted cells on a standing (and
-- where it makes sense guarding) dummy. Ids: state-region-dir-strength, as the
-- other slices ('none' = no blow).
local function balanceCells()
    local none = { name = 'none' }
    local s2, s3, s4 = STRENGTHS[2], STRENGTHS[3], STRENGTHS[4]
    local cells = {}
    local function add(c)
        c.shots = true
        cells[#cells + 1] = c
    end
    -- Feet crossed (0:13.4, 1:19.7), no blow: does anything uncross them.
    add({ state = 'standing', region = 'crossed', dir = 'none', strength = none, noBlow = true, feet = { kind = 'crossed' } })
    add({ state = 'guard', region = 'crossed', dir = 'none', strength = none, noBlow = true, feet = { kind = 'crossed' } })
    -- Feet 10 u apart (1:19.7-1:22.95), no blow and a light chest blow.
    add({ state = 'standing', region = 'narrow10', dir = 'none', strength = none, noBlow = true,
        feet = { kind = 'narrow', width = 10 } })
    add({ state = 'guard', region = 'narrow10', dir = 'none', strength = none, noBlow = true,
        feet = { kind = 'narrow', width = 10 } })
    add({ state = 'standing', region = 'narrow10', dir = 'front', strength = s2, part = 'spine2',
        feet = { kind = 'narrow', width = 10 } })
    -- A solid chest blow alone (the re-hits' reference and the probe that times its plan's end),
    -- then the same blow again 0.5 s and 1.0 s after that plan ended (1:21.9).
    add({ state = 'standing', region = 'chest', dir = 'front', strength = s3 })
    for _, gap in ipairs({ 0.5, 1.0 }) do
        add({ state = 'standing', region = 'chest', dir = 'front', rehit = gap,
            strength = { name = string.format('s3_rehit%02d', math.floor(gap * 10 + 0.5)), speed = s3.speed, mass = s3.mass,
                damage = s3.damage } })
    end
    -- Sideways pushes past the stance (1:21.9 "back and to his left"): the abdomen, solid and heavy.
    for _, dir in ipairs({ 'left', 'right' }) do
        for _, s in ipairs({ s3, s4 }) do add({ state = 'standing', region = 'abdomen', dir = dir, strength = s }) end
    end
    -- Held shield blocks at three strengths (slice 09's applyGuardBlow route; 0:03, 0:04.7).
    for _, momentum in ipairs({ 400, 900, 1500 }) do
        add({ state = 'guard', region = 'shield', dir = 'front', strength = { name = 'held' .. momentum },
            part = 'left_forearm', guardBlow = { kind = 'shield', beaten = false, momentum = momentum } })
    end
    -- A knockdown just over the threshold on an upright body (1:29.5: neck, damage 12% over),
    -- six times: the dice cannot be forced (see runCell).
    for n = 1, 6 do
        add({ state = 'standing', region = 'neck', dir = 'front', part = 'neck', knockdown = true,
            strength = { name = 'kd_' .. n, speed = s3.speed, mass = s3.mass, damage = 0 } })
    end
    return cells
end

local function cellsOf(state, core)
    if state == 'guardblow' then return guardCells() end
    if state == 'balance' then return balanceCells() end
    local shots = core or state == 'standing'
    local cells = {}
    for _, region in ipairs(REGION_ORDER) do
        for _, dir in ipairs({ 'front', 'back', 'left', 'right' }) do
            local isCore = CORE_REGIONS[region] == true and (dir == 'front' or dir == 'back')
            if isCore == core then
                for _, strength in ipairs(STRENGTHS) do
                    cells[#cells + 1] = { state = state, region = region, dir = dir, strength = strength, shots = shots }
                end
            end
        end
    end
    return cells
end

-- B0, a cell filter (reaction_bench.ps1 -Cells): OPENMW_RAGDOLL_BENCH_CELLS =
-- comma-separated patterns "region-dir-strength" or "state-region-dir-strength";
-- each part is '*', the name, or a prefix of the strength ("s3" = s3_solid).
-- Unset: every cell of the slice.
local function cellFilter()
    local text = ragdoll.tuningText('OPENMW_RAGDOLL_BENCH_CELLS')
    if not text or text == '' then return nil end
    local patterns = {}
    for token in string.gmatch(text, '[^,%s]+') do
        local parts = {}
        for part in string.gmatch(token, '[^-]+') do parts[#parts + 1] = part end
        if #parts == 3 then table.insert(parts, 1, '*') end
        if #parts == 4 then patterns[#patterns + 1] = parts end
    end
    return function(cell)
        local fields = { cell.state, cell.region, cell.dir, cell.strength.name }
        for _, parts in ipairs(patterns) do
            local all = true
            for i = 1, 4 do
                local p, f = parts[i], fields[i]
                if p ~= '*' and p ~= f and not (i == 4 and string.sub(f, 1, #p) == p) then all = false break end
            end
            if all then return true end
        end
        return false
    end
end

local function registerBench(name, seed, state, core_)
    testing.registerGlobalTest(name, function()
        core.sendGlobalEvent('ragdollManualControl', { action = 'duel_auto_off' })
        core.sendGlobalEvent('ragdollManualControl', { action = 'duel_restage' })
        coroutine.yield()
        coroutine.yield()
        -- Only through tools\body\analysis\reaction_bench.ps1, which fixes the
        -- 60 Hz timeline the shot times need; an all-suites run skips the
        -- bench (40-100 cells a case) instead of spending most of an hour.
        if ragdoll.tuningText('OPENMW_RAGDOLL_TEST_RENDER_FPS') ~= '60' then
            print('RBENCH_SKIPPED ' .. name .. ': run it with tools\\body\\analysis\\reaction_bench.ps1')
            return
        end
        local player = world.players[1]
        player:teleport(testArea.cell, testArea.player, { onGround = true, rotation = util.transform.rotateZ(0) })
        waitFor('player relocation', function()
            return player.cell.name == testArea.cell and flat(player.position - testArea.player):length() <= 2
        end)
        player:sendEvent('benchPlayerHealth', 1000)
        ragdoll.setAutomaticRecovery(true)
        local cells = cellsOf(state, core_)
        local keep = cellFilter()
        if keep then
            local kept = {}
            for _, cell in ipairs(cells) do if keep(cell) then kept[#kept + 1] = cell end end
            cells = kept
        end
        print(string.format('RBENCH_CASE name=%s cells=%d', name, #cells))
        local ok, message = pcall(function()
            for index, cell in ipairs(cells) do
                runCell(index, cell, player)
            end
        end)
        player:sendEvent('benchCamera', {})
        player:sendEvent('benchPlayerHealth', false)
        if not ok then error(message, 0) end
    end)
end

registerBench('RBENCH-01 standing core', 925001, 'standing', true)
registerBench('RBENCH-02 standing rest', 925002, 'standing', false)
registerBench('RBENCH-03 guarding core', 925003, 'guard', true)
registerBench('RBENCH-04 guarding rest', 925004, 'guard', false)
registerBench('RBENCH-05 attacking core', 925005, 'attack', true)
registerBench('RBENCH-06 attacking rest', 925006, 'attack', false)
registerBench('RBENCH-07 reacting core', 925007, 'reacting', true)
registerBench('RBENCH-08 reacting rest', 925008, 'reacting', false)
registerBench('RBENCH-09 guard blows', 925009, 'guardblow', true)
registerBench('RBENCH-10 balance', 925010, 'balance', true)

return {
    engineHandlers = { onUpdate = testing.updateGlobal },
    eventHandlers = handlers,
}
